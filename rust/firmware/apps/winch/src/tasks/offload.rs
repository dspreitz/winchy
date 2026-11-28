//! Log offload to GitHub: the receive log's new blocks go up as a fresh
//! release asset every 10 min while online, at once on the dashboard button
//! or the rope's cross-upload request, never during a launch. Only a
//! verified upload (stored size == sent size) advances the uploaded-up-to
//! mark kept in NVS. The dashboard address is announced on each WiFi join.

use std::sync::Mutex;
use std::time::Duration;

use esp_idf_svc::hal::delay::FreeRtos;
use winchy_datalog::block::BLOCK_SIZE;
use winchy_datalog::offload::pending;
use winchy_datalog_esp::{Blocks, Logger};
use winchy_github::{announce, asset};
use winchy_github_esp::Github;
use winchy_gnss::time::{ClockSource, UtcDateTime};
use winchy_provision::{Key, MAX_VALUE_LEN, Store};
use winchy_settings::NvsStore;
use winchy_winch_logic::upload::{Schedule, UploadStatus, launch_active};

use crate::shared::{State, lock, now_ms, unix_now_us};

/// This unit's name in asset names and the release description.
const UNIT: &str = "winch";
/// NVS key of the last uploaded block sequence number.
const CURSOR_KEY: &str = "up_seq";
/// Blocks per asset (512 KiB keeps one request well under a minute).
const BATCH: usize = 128;
/// Poll interval, ms.
const TICK_MS: u32 = 1_000;
/// Wait at most this long for the writer to flush the open block.
const FLUSH_TIMEOUT: Duration = Duration::from_secs(3);

fn token(store: &Mutex<NvsStore>) -> Option<String> {
    let mut buf = [0u8; MAX_VALUE_LEN];
    match lock(store).get(Key::GithubToken, &mut buf) {
        Ok(Some(t)) if !t.is_empty() => Some(t.to_owned()),
        _ => None,
    }
}

fn unix_s() -> i64 {
    unix_now_us().div_euclid(1_000_000)
}

/// Publishes the dashboard address in the log release (called by the net
/// task after each join).
pub fn announce_ip(store: &Mutex<NvsStore>, ip: &str, ssid: &str, clock_set: bool) {
    let Some(token) = token(store) else {
        return;
    };
    let stamp = clock_set
        .then(|| UtcDateTime::from_unix(unix_s()))
        .flatten()
        .map_or_else(
            || "?".to_owned(),
            |d| {
                format!(
                    "{:04}{:02}{:02}-{:02}{:02}",
                    d.year, d.month, d.day, d.hour, d.minute
                )
            },
        );
    let line = announce::line(UNIT, ip, ssid, &stamp);
    match Github::new(&token).announce(UNIT, &line) {
        Ok(()) => log::info!("offload: announced http://{ip}/ ({ssid})"),
        Err(e) => log::warn!("offload: IP announce {e:?}"),
    }
}

fn load_cursor(store: &Mutex<NvsStore>) -> Option<u32> {
    let mut buf = [0u8; 16];
    lock(store)
        .get_internal(CURSOR_KEY, &mut buf)
        .ok()
        .flatten()
        .and_then(|s| s.parse().ok())
}

fn save_cursor(store: &Mutex<NvsStore>, seq: u32) {
    if let Err(e) = lock(store).set_internal(CURSOR_KEY, &seq.to_string()) {
        log::warn!("offload: saving upload mark {e:?}");
    }
}

/// Uploads all pending blocks, batch by batch.
fn upload_pending(
    gh: &mut Github,
    blocks: &Blocks,
    store: &Mutex<NvsStore>,
    session: Option<i64>,
    clock_set: bool,
) -> UploadStatus {
    let mut status = UploadStatus::NoData;
    let mut batch = vec![(0u32, 0usize); BATCH];
    let mut buf = vec![0u8; BLOCK_SIZE];
    loop {
        let n = pending(&blocks.seqs(), load_cursor(store), &mut batch);
        if n == 0 {
            return status;
        }
        let name = asset::name(UNIT, session, clock_set.then(unix_s), now_ms());
        let len = n * BLOCK_SIZE;
        let mut next = batch[..n].iter();
        let result = gh.upload(&name, len, &mut buf, |out| {
            let Some(&(_, index)) = next.next() else {
                return 0;
            };
            let Ok(block): Result<&mut [u8; BLOCK_SIZE], _> = out.try_into() else {
                return 0;
            };
            if blocks.read(index, block).is_err() {
                block.fill(0xFF); // keeps the length; logdump skips it
            }
            BLOCK_SIZE
        });
        match result {
            Ok(stored) if usize::try_from(stored) == Ok(len) => {
                let last = batch[n - 1].0;
                save_cursor(store, last);
                log::info!("offload: {name} uploaded ({n} blocks, up to seq {last})");
                status = UploadStatus::Ok;
            }
            Ok(stored) => {
                log::warn!("offload: {name} stored {stored} of {len} B");
                return UploadStatus::Unverified;
            }
            Err(e) => {
                log::warn!("offload: {name} {e:?}");
                return UploadStatus::Fail;
            }
        }
        if n < BATCH {
            return status;
        }
    }
}

/// Task body.
pub fn run(state: &State, store: &Mutex<NvsStore>, logger: &Logger) {
    let blocks = match Blocks::open() {
        Ok(b) => b,
        Err(e) => {
            log::error!("offload: log partition {e:?}");
            return;
        }
    };
    let mut gh = token(store).map(|t| Github::new(&t));
    if gh.is_none() {
        log::warn!("offload: no github_token set, log uploads off (console: set github_token ...)");
    }
    let mut schedule = Schedule::new();
    let mut session = None;
    loop {
        FreeRtos::delay_ms(TICK_MS);
        let now = now_ms();
        let (online, manual, active, clock_set) = {
            let s = lock(state);
            (
                s.online,
                s.request.local,
                launch_active(&s, now),
                s.clock != ClockSource::Unset,
            )
        };
        if clock_set && session.is_none() {
            session = Some(unix_s());
        }
        if !schedule.due(now, manual) || active {
            continue;
        }
        let Some(gh) = gh.as_mut() else {
            if manual {
                let mut s = lock(state);
                s.upload = UploadStatus::Fail;
                s.request.local = false;
            }
            continue;
        };
        if !online {
            continue; // a manual request waits for the internet
        }
        lock(state).upload = UploadStatus::Uploading;
        if !logger.flush(FLUSH_TIMEOUT) {
            log::warn!("offload: log flush timed out");
        }
        let status = upload_pending(gh, &blocks, store, session, clock_set);
        log::info!("offload: upload -> {status:?}");
        schedule.done(now_ms());
        let mut s = lock(state);
        s.upload = status;
        s.request.local = false;
    }
}
