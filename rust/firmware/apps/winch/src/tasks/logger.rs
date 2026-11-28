//! Receive log (writer in `winchy-datalog-esp`): blocks are stamped with the
//! GNSS/PPS clock, and the erase reserve is refilled except during a launch.

use winchy_gnss::time::ClockSource;
use winchy_winch_logic::upload::launch_active;

pub use winchy_datalog_esp::{Sink, channel};

use winchy_rt::utc_offset_us;

use crate::shared::{State, lock, now_ms};

/// Task body.
pub fn run(sink: &Sink, state: &State) {
    winchy_datalog_esp::run(
        sink,
        || (lock(state).clock != ClockSource::Unset).then(utc_offset_us),
        || !launch_active(&lock(state), now_ms()),
    );
}
