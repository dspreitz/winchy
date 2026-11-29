//! GNSS (interim u-blox 7, NMEA at 9600 baud): fixed-base receiver setup,
//! cold-start aiding (cached position at boot, NTP time once), survey-in of
//! the parked winch from GGA, the system clock from RMC with defensive
//! adoption, and 1PPS discipline of that clock.

use std::sync::Mutex;

use esp_idf_svc::hal::delay::FreeRtos;
use esp_idf_svc::hal::uart::UartDriver;
use winchy_datalog::record::event;
use winchy_datalog_esp::Logger;
use winchy_geo::GeoPoint;
use winchy_gnss::clock::{STEP_TOLERANCE_US, step_us, utc_now_us};
use winchy_gnss::nmea::{Sentence, parse};
use winchy_gnss::time::{ClockSource, PpsDiscipline, TimeAction, TimeFix, gps_week_tow_ms};
use winchy_gnss::ublox7;
use winchy_rt::edge::{EdgeInput, Line};
use winchy_settings::NvsStore;
use winchy_winch_logic::aid::{self, AidPosition, AidSaver};
use winchy_winch_logic::rx_log::{self, POSITION_PERIOD_MS};

use crate::shared::{State, lock, now_ms, now_us, set_unix_us, unix_now_us};

/// Longest NMEA sentence kept (the standard allows 82 characters).
const MAX_LINE: usize = 120;
/// Idle poll interval of the UART, ms.
const POLL_MS: u32 = 10;
/// Pause between configuration messages, ms.
const CFG_GAP_MS: u32 = 80;

/// Tells the receiver it is a fixed base (Stationary + static hold, SBAS) and
/// saves that, as the MicroPython winch did.
fn configure(uart: &UartDriver<'static>) {
    let msgs: [&[u8]; 3] = [
        &ublox7::cfg_nav5_stationary(),
        &ublox7::cfg_sbas(),
        &ublox7::cfg_save(),
    ];
    for m in msgs {
        if let Err(e) = uart.write(m) {
            log::warn!("gnss: config write {e:?}");
        }
        FreeRtos::delay_ms(CFG_GAP_MS);
    }
    log::info!("gnss: Stationary model + static hold + SBAS set");
}

/// NVS key of the cached aiding position.
const AID_KEY: &str = "aid_pos";

fn write(uart: &UartDriver<'static>, frame: &[u8]) -> bool {
    match uart.write(frame) {
        Ok(_) => true,
        Err(e) => {
            log::warn!("gnss: write {e:?}");
            false
        }
    }
}

fn load_aid(store: &Mutex<NvsStore>) -> Option<AidPosition> {
    let mut buf = [0u8; 48];
    lock(store)
        .get_internal(AID_KEY, &mut buf)
        .ok()
        .flatten()
        .and_then(AidPosition::parse)
}

/// Hands the cached position to the receiver (boot).
fn aid_position(uart: &UartDriver<'static>, pos: AidPosition) {
    let frame = ublox7::aid_ini_position(pos.lat_e7, pos.lon_e7, pos.alt_cm, aid::POS_ACC_CM);
    if write(uart, &frame) {
        let p = pos.point();
        log::info!(
            "gnss: aiding position {:.6} {:.6} {:.0} m",
            p.lat_deg,
            p.lon_deg,
            f64::from(pos.alt_cm) / 100.0
        );
    }
}

/// Aiding across the session: NTP time once, cache updates.
struct Aiding {
    saver: AidSaver,
    time_done: bool,
}

impl Aiding {
    fn poll(&mut self, uart: &UartDriver<'static>, state: &State, store: &Mutex<NvsStore>) {
        let (clock, fix, pos) = {
            let s = lock(state);
            (s.clock, s.fix, AidPosition::from_survey(&s.survey))
        };
        if aid::time_aid_due(clock, fix, self.time_done) {
            self.time_done = true;
            if let Some((week, tow_ms)) = gps_week_tow_ms(unix_now_us().div_euclid(1_000_000)) {
                let frame = ublox7::aid_ini_time(week, tow_ms, aid::TIME_ACC_MS);
                if write(uart, &frame) {
                    log::info!("gnss: aiding time (GPS week {week})");
                }
            }
        }
        if let Some(p) = pos
            && self.saver.should_save(now_ms(), p)
        {
            match lock(store).set_internal(AID_KEY, &p.to_text()) {
                Ok(()) => log::info!("gnss: aiding position cached"),
                Err(e) => log::warn!("gnss: caching aiding position {e:?}"),
            }
        }
    }
}

/// Clock handling across RMC sentences and PPS edges.
struct Clock {
    fix: TimeFix,
    pps: PpsDiscipline,
    pps_locked: bool,
    log: Logger,
}

impl Clock {
    fn on_rmc_time(&mut self, utc_s: i64, state: &State) {
        let source = lock(state).clock;
        let clock_s = unix_now_us().div_euclid(1_000_000);
        // NMEA carries no time accuracy: 0 skips that gate.
        match self.fix.decide(source, utc_s, clock_s, 0) {
            TimeAction::Set => {
                set_unix_us(utc_s * 1_000_000);
                lock(state).clock = ClockSource::Gnss;
                self.pps_locked = false;
                self.log.event(event::CLOCK, event::CLOCK_GNSS);
                log::info!("clock: set from GNSS (was {source:?})");
            }
            TimeAction::Reject if source == ClockSource::Ntp => {
                log::warn!("clock: GNSS time rejected, {:+} s vs NTP", utc_s - clock_s);
            }
            _ => {}
        }
        if lock(state).clock == ClockSource::Gnss {
            // RMC time is the epoch's whole second (1 Hz): arm the next edge.
            self.pps.arm(utc_s, 0, now_ms());
        }
    }

    fn on_poll(&mut self, pps: &mut EdgeInput) {
        let Some(edge_us) = pps.poll() else {
            return;
        };
        let Some(second) = self
            .pps
            .on_edge(u64::try_from(edge_us / 1_000).unwrap_or(0))
        else {
            return;
        };
        let truth = utc_now_us(second, edge_us, now_us());
        if let Some(d) = step_us(unix_now_us(), truth, STEP_TOLERANCE_US) {
            set_unix_us(utc_now_us(second, edge_us, now_us()));
            if d.abs() > 50_000 {
                log::info!("clock: PPS step {d:+} us");
            }
        }
        if !self.pps_locked {
            self.pps_locked = true;
            self.log.event(event::CLOCK, event::CLOCK_PPS);
            log::info!("clock: locked to 1PPS");
        }
    }
}

/// Progress already reported (log lines) and logged (data log).
#[derive(Default)]
struct Reported {
    fix: bool,
    converged: bool,
    /// Last winch position record, ms.
    position_ms: Option<u64>,
}

/// Applies one sentence to the shared state.
fn on_sentence(sentence: Sentence, clock: &mut Clock, state: &State, logged: &mut Reported) {
    match sentence {
        Sentence::Gga(g) => {
            let fix = g.quality > 0;
            let now = now_ms();
            let mut s = lock(state);
            s.sats = g.sats;
            s.fix = fix;
            if let (true, Some(lat), Some(lon)) = (fix, g.lat_deg, g.lon_deg) {
                s.survey
                    .add(GeoPoint::new(lat, lon), f64::from(g.alt_m.unwrap_or(0.0)));
            }
            let converged = s.survey.is_converged();
            let (n, acc) = (s.survey.samples(), s.survey.accuracy_m());
            let due = logged
                .position_ms
                .is_none_or(|t| now.saturating_sub(t) >= POSITION_PERIOD_MS);
            let record = due
                .then(|| rx_log::position(&s.survey, fix, g.sats))
                .flatten();
            drop(s);
            if let Some(r) = record {
                clock.log.log_now(r);
                logged.position_ms = Some(now);
            }
            if fix != logged.fix {
                logged.fix = fix;
                log::info!(
                    "gnss: {} ({} sats)",
                    if fix { "fix" } else { "fix lost" },
                    g.sats
                );
            }
            if converged && !logged.converged {
                logged.converged = true;
                log::info!("gnss: survey converged (n={n}, {acc:.1} m)");
            }
        }
        Sentence::Rmc(r) => {
            if let Some(utc_s) = r.utc.and_then(|u| u.to_unix()) {
                clock.on_rmc_time(utc_s, state);
            }
        }
    }
}

/// Task body.
pub fn run(gnss: winchy_board::GnssPins, state: &State, store: &Mutex<NvsStore>, log: Logger) {
    let uart = gnss.uart;
    configure(&uart);
    let cached = load_aid(store);
    match cached {
        Some(pos) => aid_position(&uart, pos),
        None => log::info!("gnss: no cached position for aiding"),
    }
    let mut aiding = Aiding {
        saver: AidSaver::new(cached),
        time_done: false,
    };
    let mut pps = EdgeInput::start(gnss.pps, Line::Pps);
    let mut clock = Clock {
        fix: TimeFix::default(),
        pps: PpsDiscipline::new(),
        pps_locked: false,
        log,
    };
    let mut logged = Reported::default();
    let mut line = [0u8; MAX_LINE];
    let mut len = 0;
    let mut buf = [0u8; 128];
    loop {
        clock.on_poll(&mut pps);
        let n = uart.read(&mut buf, 0).unwrap_or(0);
        if n == 0 {
            FreeRtos::delay_ms(POLL_MS);
            continue;
        }
        for &b in &buf[..n] {
            if b == b'\n' {
                if let Some(s) = parse(&line[..len]) {
                    let gga = matches!(s, Sentence::Gga(_));
                    on_sentence(s, &mut clock, state, &mut logged);
                    if gga {
                        aiding.poll(&uart, state, store);
                    }
                }
                len = 0;
            } else if len < MAX_LINE {
                line[len] = b;
                len += 1;
            } else {
                len = 0; // overlong garbage: drop and resync on the next '\n'
            }
        }
    }
}
