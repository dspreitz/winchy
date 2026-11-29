use winchy_gnss::survey::SurveyConfig;

use super::*;

const HOME: AidPosition = AidPosition {
    lat_e7: 481_234_567,
    lon_e7: 117_654_321,
    alt_cm: 51_230,
};

#[test]
fn only_a_converged_survey_gives_a_position() {
    let mut s = SurveyIn::new(SurveyConfig::default());
    let p = GeoPoint::new(48.123_456_7, 11.765_432_1);
    s.add(p, 512.3);
    assert_eq!(AidPosition::from_survey(&s), None);
    for _ in 0..40 {
        s.add(p, 512.3);
    }
    assert!(s.is_converged());
    assert_eq!(AidPosition::from_survey(&s), Some(HOME));
}

#[test]
fn text_round_trip() {
    assert_eq!(HOME.to_text().as_str(), "481234567,117654321,51230");
    assert_eq!(AidPosition::parse(&HOME.to_text()), Some(HOME));
    let south_west = AidPosition {
        lat_e7: -337_000_000,
        lon_e7: -700_000_000,
        alt_cm: -100,
    };
    assert_eq!(AidPosition::parse(&south_west.to_text()), Some(south_west));
}

#[test]
fn garbage_and_implausible_values_are_rejected() {
    for bad in [
        "",
        "1,2",
        "1,2,3,4",
        "a,b,c",
        "900000001,0,0",
        "0,1800000001,0",
        "0,0,5800000",
    ] {
        assert_eq!(AidPosition::parse(bad), None, "{bad}");
    }
}

#[test]
fn saves_once_then_only_after_a_move_and_the_interval() {
    let mut s = AidSaver::new(None);
    assert!(s.should_save(1_000, HOME));
    assert!(!s.should_save(SAVE_INTERVAL_MS + 2_000, HOME), "not moved");
    let moved = AidPosition {
        lat_e7: HOME.lat_e7 + 1_000, // ~11 m north
        ..HOME
    };
    assert!(!s.should_save(10_000, moved), "too soon");
    assert!(s.should_save(SAVE_INTERVAL_MS + 1_000, moved));
}

#[test]
fn an_unchanged_cache_is_not_rewritten_after_boot() {
    let mut s = AidSaver::new(Some(HOME));
    assert!(!s.should_save(1_000, HOME));
    let close = AidPosition {
        lat_e7: HOME.lat_e7 + 300, // ~3 m
        ..HOME
    };
    assert!(!s.should_save(1_000_000, close));
}

#[test]
fn time_aid_once_from_ntp_without_fix() {
    assert!(time_aid_due(ClockSource::Ntp, false, false));
    assert!(!time_aid_due(ClockSource::Ntp, false, true), "once");
    assert!(!time_aid_due(ClockSource::Ntp, true, false), "has a fix");
    assert!(!time_aid_due(ClockSource::Gnss, false, false));
    assert!(!time_aid_due(ClockSource::Unset, false, false));
}
