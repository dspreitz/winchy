use winchy_datalog::offload::PERIOD_MS;
use winchy_protocol::TowPhase;

use super::*;
use crate::erase_gate::STILL_FOR_MS;

fn online() -> RopeState {
    RopeState {
        online: true,
        ..RopeState::new(14)
    }
}

/// Feeds the state once per second from `from` to `to` (inclusive) and
/// returns the first time the policy fired.
fn first_due(p: &mut UploadPolicy, s: &RopeState, from: u64, to: u64) -> Option<u64> {
    (from..=to).step_by(1_000).find(|&t| p.due(t, s))
}

#[test]
fn periodic_upload_after_one_period_while_still_and_online() {
    let mut p = UploadPolicy::new();
    let t = first_due(&mut p, &online(), 0, 2 * PERIOD_MS).unwrap();
    assert_eq!(t, PERIOD_MS);
    p.done(t);
    assert!(!p.due(t + 1_000, &online()));
    let next = first_due(&mut p, &online(), t + 1_000, 3 * PERIOD_MS).unwrap();
    assert_eq!(next, 2 * PERIOD_MS);
}

#[test]
fn periodic_upload_waits_for_stillness() {
    let mut p = UploadPolicy::new();
    let mut moving = online();
    moving.attitude.gyro_dps = [0.0, 0.0, 20.0];
    assert_eq!(first_due(&mut p, &moving, 0, PERIOD_MS + 60_000), None);
    let t = first_due(&mut p, &online(), PERIOD_MS + 61_000, 2 * PERIOD_MS).unwrap();
    assert_eq!(t, PERIOD_MS + 61_000 + STILL_FOR_MS);
}

#[test]
fn a_winch_request_is_due_at_once_even_while_moving() {
    let mut p = UploadPolicy::new();
    let mut s = online();
    s.attitude.gyro_dps = [0.0, 30.0, 0.0];
    s.upload_requested = true;
    assert!(p.due(1_000, &s));
}

#[test]
fn nothing_offline_or_during_a_tow() {
    let mut p = UploadPolicy::new();
    let offline = RopeState {
        upload_requested: true,
        ..RopeState::new(14)
    };
    assert_eq!(first_due(&mut p, &offline, 0, 2 * PERIOD_MS), None);
    let towing = RopeState {
        phase: TowPhase::Climb,
        upload_requested: true,
        ..online()
    };
    assert_eq!(first_due(&mut p, &towing, 0, 2 * PERIOD_MS), None);
}
