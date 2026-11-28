//! What the winch logs per received frame (its receive log for range tests
//! and launch replay): the telemetry as sent plus how it arrived.

use winchy_datalog::record::Record;
use winchy_gnss::survey::SurveyIn;
use winchy_protocol::Telemetry;
use winchy_protocol::fixed::{to_i32, to_u16};

/// Log the winch position this often, ms (it only moves when the winch is
/// repositioned; the survey refines it slowly).
pub const POSITION_PERIOD_MS: u64 = 15_000;

/// Log record of telemetry frame `seq` received at `rssi_dbm`/`snr_qdb`.
#[must_use]
pub fn record(seq: u16, t: &Telemetry, rssi_dbm: i16, snr_qdb: i8) -> Record {
    Record::Rx {
        seq,
        phase: t.phase as u8,
        flags: t.flags.0,
        force: t.force,
        rope_angle_cdeg: t.rope_angle_cdeg,
        altitude_dm: t.altitude_dm,
        climb_cms: t.climb_cms,
        glider_speed_cms: t.glider_speed_cms,
        battery_mv: t.battery_mv,
        battery_pct: t.battery_pct,
        tx_power_dbm: t.tx_power_dbm,
        rssi_dbm,
        snr_qdb,
    }
}

/// Log record of the surveyed winch position (`None` until the survey has
/// one): fix 3 while the receiver has a fix, accuracy saturated at 655 m.
#[must_use]
pub fn position(survey: &SurveyIn, fix: bool, sats: u8) -> Option<Record> {
    let (p, alt_m) = survey.position()?;
    Some(Record::Gnss {
        fix: if fix { 3 } else { 0 },
        sats,
        lat_e7: to_i32(p.lat_deg, 1e7),
        lon_e7: to_i32(p.lon_deg, 1e7),
        hmsl_mm: to_i32(alt_m, 1_000.0),
        hacc_cm: to_u16(survey.accuracy_m() as f32, 100.0),
        gspeed_cms: 0,
        climb_cms: 0,
        utc_ms: 0,
    })
}

#[cfg(test)]
mod tests;
