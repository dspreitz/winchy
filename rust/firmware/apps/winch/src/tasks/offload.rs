//! When the winch uploads its receive log (mechanics in `winchy-offload-esp`):
//! every 10 min while online, at once on the dashboard button or the rope's
//! cross-upload request, never during a launch.

use std::sync::Mutex;

use esp_idf_svc::hal::delay::FreeRtos;
use winchy_datalog::offload::{Schedule, UploadStatus};
use winchy_datalog_esp::Logger;
use winchy_gnss::time::ClockSource;
use winchy_offload_esp::Uploader;
use winchy_settings::NvsStore;
use winchy_winch_logic::upload::launch_active;

use crate::shared::{State, lock, now_ms};

/// This unit's name in asset names and the release description.
pub const UNIT: &str = "winch";
/// Poll interval, ms.
const TICK_MS: u32 = 1_000;

/// Task body.
pub fn run(state: &State, store: &Mutex<NvsStore>, logger: &Logger) {
    let Some(mut uploader) = Uploader::open(UNIT, store) else {
        return;
    };
    let mut schedule = Schedule::new();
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
        uploader.note_clock(clock_set);
        if !schedule.due(now, manual) || active || !online {
            continue; // a manual request waits for the internet
        }
        lock(state).upload = UploadStatus::Uploading;
        let status = uploader.upload(store, logger, clock_set);
        schedule.done(now_ms());
        let mut s = lock(state);
        s.upload = status;
        s.request.local = false;
    }
}
