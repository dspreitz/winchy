//! Flash data log (writer in `winchy-datalog-esp`): the rope stamps blocks
//! with the PPS-disciplined clock and refills the erase reserve only while
//! the unit lies still and no tow runs ([`EraseGate`]), so sector erases
//! never stall the IMU during a tow.

use winchy_gnss::time::ClockSource;
use winchy_rope_logic::erase_gate::EraseGate;

pub use winchy_datalog_esp::{Logger, Sink, channel};

use winchy_rt::utc_offset_us;

use crate::shared::{State, lock, now_ms};

/// Task body.
pub fn run(sink: &Sink, state: &State) {
    let mut gate = EraseGate::new();
    winchy_datalog_esp::run(
        sink,
        || (lock(state).clock != ClockSource::Unset).then(utc_offset_us),
        || {
            let (gyro, idle) = {
                let s = lock(state);
                (s.attitude.gyro_dps, s.is_idle())
            };
            gate.update(now_ms(), gyro, idle)
        },
    );
}
