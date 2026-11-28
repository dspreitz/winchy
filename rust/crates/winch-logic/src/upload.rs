//! When the winch uploads its receive log, and how the last upload went.

use crate::screen::telemetry_fresh;
use crate::state::WinchState;

/// Periodic upload interval while online, ms.
pub const PERIOD_MS: u64 = 600_000;
/// Received glider speed from which a launch counts as running, cm/s
/// (~29 km/h): no uploads and no flash erases then.
pub const PAUSE_SPEED_CMS: u16 = 800;

/// Outcome of the last upload, shown on the dashboard.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum UploadStatus {
    /// None yet.
    #[default]
    Idle,
    /// Running.
    Uploading,
    /// Uploaded and the stored size matches.
    Ok,
    /// Uploaded, but the stored size differs.
    Unverified,
    /// Failed.
    Fail,
    /// Nothing new to upload.
    NoData,
}

impl UploadStatus {
    /// Dashboard key (`upstatus`).
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "",
            Self::Uploading => "uploading",
            Self::Ok => "ok",
            Self::Unverified => "unverified",
            Self::Fail => "fail",
            Self::NoData => "nodata",
        }
    }
}

/// True while a launch runs: fresh telemetry with the glider moving.
#[must_use]
pub fn launch_active(state: &WinchState, now_ms: u64) -> bool {
    telemetry_fresh(state, now_ms)
        && state
            .telemetry
            .is_some_and(|t| t.telemetry.glider_speed_cms >= PAUSE_SPEED_CMS)
}

/// Periodic upload timer.
#[derive(Debug, Clone, Default)]
pub struct Schedule {
    last_ms: u64,
}

impl Schedule {
    /// First periodic upload [`PERIOD_MS`] after boot.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// True if an upload is due (always for a manual request).
    #[must_use]
    pub fn due(&self, now_ms: u64, manual: bool) -> bool {
        manual || now_ms.saturating_sub(self.last_ms) >= PERIOD_MS
    }

    /// An upload attempt ended at `now_ms`.
    pub fn done(&mut self, now_ms: u64) {
        self.last_ms = now_ms;
    }
}

#[cfg(test)]
mod tests;
