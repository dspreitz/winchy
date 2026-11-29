//! Rising-edge capture with µs timestamps. The ISR only timestamps the edge
//! (low 32 bits of the µs clock, the widest atomic) and counts it; a task
//! polls for new edges. Used for the 1PPS input (labelled with a UTC second by
//! `winchy_gnss::time::PpsDiscipline`) and the LoRa radio's DIO1 (exact
//! `TX_DONE`/`RX_DONE` times for reply timing).

use std::sync::atomic::{AtomicU32, Ordering};

use esp_idf_svc::hal::gpio::{Input, InterruptType, PinDriver};

use crate::now_us;

/// Which input; each line has its own ISR slot, so each may be started once.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Line {
    /// GNSS 1PPS.
    Pps,
    /// SX1262 DIO1 (IRQ line).
    LoraDio1,
}

impl Line {
    const fn slot(self) -> usize {
        match self {
            Self::Pps => 0,
            Self::LoraDio1 => 1,
        }
    }
}

/// Edges seen per line (ISR).
static EDGES: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];
/// Low 32 bits of the monotonic µs timestamp of each line's last edge (ISR).
static EDGE_US: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

/// Low 32 bits of a µs timestamp (wraps every ~71 min; only differences of a
/// few ms are taken, so the wrap is harmless).
fn low32(us: i64) -> u32 {
    u32::try_from(us.rem_euclid(1 << 32)).unwrap_or(0)
}

/// An armed edge input.
pub struct EdgeInput {
    pin: PinDriver<'static, Input>,
    line: Line,
    seen: u32,
}

impl EdgeInput {
    /// Arms the rising-edge interrupt on `pin`.
    #[must_use]
    pub fn start(mut pin: PinDriver<'static, Input>, line: Line) -> Self {
        let slot = line.slot();
        let armed = pin
            .set_interrupt_type(InterruptType::PosEdge)
            .and_then(|()| {
                // SAFETY: the callback only touches atomics and esp_timer_get_time,
                // both ISR-safe; it lives as long as the pin driver (forever).
                unsafe {
                    pin.subscribe(move || {
                        EDGE_US[slot].store(low32(now_us()), Ordering::Release);
                        EDGES[slot].fetch_add(1, Ordering::AcqRel);
                    })
                }
            });
        match armed.and_then(|()| pin.enable_interrupt()) {
            Ok(()) => log::info!("edge: {line:?} interrupt armed"),
            Err(e) => log::error!("edge: {line:?} interrupt {e:?}"),
        }
        Self {
            pin,
            line,
            seen: EDGES[slot].load(Ordering::Acquire),
        }
    }

    /// Monotonic µs of the latest edge, if one came since the last call.
    pub fn poll(&mut self) -> Option<i64> {
        let slot = self.line.slot();
        let edges = EDGES[slot].load(Ordering::Acquire);
        if edges == self.seen {
            return None;
        }
        self.seen = edges;
        let _ = self.pin.enable_interrupt(); // the HAL disables it after each edge
        let now = now_us();
        let elapsed = low32(now).wrapping_sub(EDGE_US[slot].load(Ordering::Acquire));
        Some(now - i64::from(elapsed))
    }

    /// Current pin level.
    #[must_use]
    pub fn is_high(&self) -> bool {
        self.pin.is_high()
    }
}
