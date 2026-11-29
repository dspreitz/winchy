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
fn a_launch_needs_fresh_telemetry_at_speed() {
    assert!(!launch_active(&WinchState::new(), 0));
    assert!(!launch_active(&with_speed(799, 1_000), 1_000));
    assert!(launch_active(&with_speed(800, 1_000), 1_500));
    assert!(!launch_active(&with_speed(2_000, 1_000), 10_000), "stale");
}
