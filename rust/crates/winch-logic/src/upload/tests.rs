use super::*;
use crate::state::RxTelemetry;
use winchy_protocol::{Telemetry, TelemetryFlags, TowPhase};

fn with_speed(cms: u16, at_ms: u64) -> WinchState {
    let mut s = WinchState::new();
    s.telemetry = Some(RxTelemetry {
        telemetry: Telemetry {
            phase: TowPhase::Climb,
            flags: TelemetryFlags(0),
            force: 0,
            rope_angle_cdeg: 0,
            altitude_dm: 0,
            climb_cms: 0,
            glider_speed_cms: cms,
            battery_mv: 0,
            battery_pct: 255,
            tx_power_dbm: 22,
        },
        rssi_dbm: -60,
        at_ms,
    });
    s
}

#[test]
fn dashboard_keys_match_the_page() {
    let keys = [
        UploadStatus::Idle,
        UploadStatus::Uploading,
        UploadStatus::Ok,
        UploadStatus::Unverified,
        UploadStatus::Fail,
        UploadStatus::NoData,
    ]
    .map(UploadStatus::as_str);
    assert_eq!(
        keys,
        ["", "uploading", "ok", "unverified", "fail", "nodata"]
    );
}

#[test]
fn a_launch_needs_fresh_telemetry_at_speed() {
    assert!(!launch_active(&WinchState::new(), 0));
    assert!(!launch_active(&with_speed(799, 1_000), 1_000));
    assert!(launch_active(&with_speed(800, 1_000), 1_500));
    assert!(!launch_active(&with_speed(2_000, 1_000), 10_000), "stale");
}

#[test]
fn periodic_uploads_start_one_period_after_boot() {
    let mut s = Schedule::new();
    assert!(!s.due(PERIOD_MS - 1, false));
    assert!(s.due(PERIOD_MS, false));
    s.done(PERIOD_MS + 5_000);
    assert!(!s.due(2 * PERIOD_MS, false));
    assert!(s.due(2 * PERIOD_MS + 5_000, false));
}

#[test]
fn a_manual_request_is_always_due() {
    assert!(Schedule::new().due(0, true));
}
