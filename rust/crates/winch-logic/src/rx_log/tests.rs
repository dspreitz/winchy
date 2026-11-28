use super::*;
use winchy_geo::GeoPoint;
use winchy_gnss::survey::SurveyConfig;
use winchy_protocol::{TelemetryFlags, TowPhase};

#[test]
fn every_field_is_kept_at_wire_resolution() {
    let t = Telemetry {
        phase: TowPhase::Climb,
        flags: TelemetryFlags(0x0B),
        force: -12_345,
        rope_angle_cdeg: 4_449,
        altitude_dm: 12_004,
        climb_cms: -250,
        glider_speed_cms: 2_890,
        battery_mv: 3_912,
        battery_pct: 87,
        tx_power_dbm: -9,
    };
    assert_eq!(
        record(4_711, &t, -118, -41),
        Record::Rx {
            seq: 4_711,
            phase: TowPhase::Climb as u8,
            flags: 0x0B,
            force: -12_345,
            rope_angle_cdeg: 4_449,
            altitude_dm: 12_004,
            climb_cms: -250,
            glider_speed_cms: 2_890,
            battery_mv: 3_912,
            battery_pct: 87,
            tx_power_dbm: -9,
            rssi_dbm: -118,
            snr_qdb: -41,
        }
    );
}

#[test]
fn no_position_before_the_survey_has_one() {
    let survey = SurveyIn::new(SurveyConfig::default());
    assert_eq!(position(&survey, false, 0), None);
}

#[test]
fn surveyed_position_as_gnss_record() {
    let mut survey = SurveyIn::new(SurveyConfig::default());
    survey.add(GeoPoint::new(48.746_73, 11.449_247), 362.123);
    let Some(Record::Gnss {
        fix,
        sats,
        lat_e7,
        lon_e7,
        hmsl_mm,
        hacc_cm,
        gspeed_cms,
        climb_cms,
        utc_ms,
    }) = position(&survey, true, 9)
    else {
        panic!("no record");
    };
    assert_eq!((fix, sats), (3, 9));
    assert_eq!(
        (lat_e7, lon_e7, hmsl_mm),
        (487_467_300, 114_492_470, 362_123)
    );
    assert_eq!(hacc_cm, u16::MAX, "one sample: accuracy unknown");
    assert_eq!((gspeed_cms, climb_cms, utc_ms), (0, 0, 0));
    assert_eq!(position(&survey, false, 2).map(|r| r.kind()), Some(4));
}
