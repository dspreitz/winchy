//! When the winch must not upload its receive log (shared upload bookkeeping
//! lives in [`winchy_datalog::offload`]).

use crate::screen::telemetry_fresh;
use crate::state::WinchState;

/// Received glider speed from which a launch counts as running, cm/s
/// (~29 km/h): no uploads and no flash erases then.
pub const PAUSE_SPEED_CMS: u16 = 800;

/// True while a launch runs: fresh telemetry with the glider moving.
#[must_use]
pub fn launch_active(state: &WinchState, now_ms: u64) -> bool {
    telemetry_fresh(state, now_ms)
        && state
            .telemetry
            .is_some_and(|t| t.telemetry.glider_speed_cms >= PAUSE_SPEED_CMS)
}

#[cfg(test)]
mod tests;
