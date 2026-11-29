//! When the rope uploads its data log (mechanics in `winchy-offload-esp`,
//! timing in [`UploadPolicy`]): at once when the winch asks for it, otherwise
//! every 10 min while online and lying still, never during a tow.

use std::sync::Mutex;

use esp_idf_svc::hal::delay::FreeRtos;
use winchy_datalog_esp::Logger;
use winchy_gnss::time::ClockSource;
use winchy_offload_esp::Uploader;
use winchy_rope_logic::offload::UploadPolicy;
use winchy_settings::NvsStore;

use crate::shared::{State, lock, now_ms};

/// This unit's name in asset names.
const UNIT: &str = "rope";
/// Poll interval, ms.
const TICK_MS: u32 = 1_000;

/// Task body.
pub fn run(state: &State, store: &Mutex<NvsStore>, logger: &Logger) {
    let Some(mut uploader) = Uploader::open(UNIT, store) else {
        return;
    };
    let mut policy = UploadPolicy::new();
    loop {
        FreeRtos::delay_ms(TICK_MS);
        let now = now_ms();
        let (due, requested, clock_set) = {
            let mut s = lock(state);
            let due = policy.due(now, &s);
            // Taken at the start: a request arriving during the upload runs next.
            let requested = due && core::mem::take(&mut s.upload_requested);
            (due, requested, s.clock != ClockSource::Unset)
        };
        uploader.note_clock(clock_set);
        if !due {
            continue;
        }
        log::info!(
            "offload: {} upload",
            if requested { "requested" } else { "periodic" }
        );
        let _ = uploader.upload(store, logger, clock_set);
        policy.done(now_ms());
    }
}
