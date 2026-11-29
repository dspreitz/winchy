//! When the rope uploads its data log: at once when the winch asks for it
//! (cross-upload), otherwise every [`PERIOD_MS`](winchy_datalog::offload::PERIOD_MS) while the unit lies still
//! (the [`EraseGate`] stillness test), never during a tow and only online.

use winchy_datalog::offload::Schedule;

use crate::erase_gate::EraseGate;
use crate::state::RopeState;

/// Upload timing of the rope.
#[derive(Debug, Clone, Default)]
pub struct UploadPolicy {
    schedule: Schedule,
    still: EraseGate,
}

impl UploadPolicy {
    /// First periodic upload [`PERIOD_MS`](winchy_datalog::offload::PERIOD_MS) after boot.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Feeds the current state (call about once per second); true if an
    /// upload should start now.
    pub fn due(&mut self, now_ms: u64, state: &RopeState) -> bool {
        let still = self
            .still
            .update(now_ms, state.attitude.gyro_dps, state.is_idle());
        state.online
            && state.is_idle()
            && (state.upload_requested || (still && self.schedule.due(now_ms, false)))
    }

    /// An upload attempt ended at `now_ms`.
    pub fn done(&mut self, now_ms: u64) {
        self.schedule.done(now_ms);
    }
}

#[cfg(test)]
mod tests;
