//! Bounded multi-producer queue on `Mutex` + `Condvar`.
//!
//! Why not `std::sync::mpsc::sync_channel`: its lock-free array channel lets
//! `try_send` spin (`Backoff::spin_heavy` -> `sched_yield`) while another
//! thread is half-way through the same slot. Under `FreeRTOS` a yield only
//! hands the CPU to tasks of equal or higher priority, so a high-priority
//! producer (rope IMU, prio 10) spinning on a slot held by a preempted
//! lower-priority task (logger, prio 6) never lets that task finish: livelock,
//! IDLE starves, the task watchdog resets the unit (seen on the rope). The
//! ESP-IDF pthread mutex behind `std::sync::Mutex` has priority inheritance,
//! so a waiting producer lifts the holder instead of spinning.

use std::collections::VecDeque;
use std::sync::{Condvar, Mutex, MutexGuard, PoisonError};
use std::time::Duration;

/// Fixed-capacity FIFO shared by reference (wrap in `Arc` to share).
#[derive(Debug)]
pub struct BoundedQueue<T> {
    items: Mutex<VecDeque<T>>,
    ready: Condvar,
    capacity: usize,
}

impl<T> BoundedQueue<T> {
    /// Empty queue holding at most `capacity` items (allocated up front).
    #[must_use]
    pub fn new(capacity: usize) -> Self {
        Self {
            items: Mutex::new(VecDeque::with_capacity(capacity)),
            ready: Condvar::new(),
            capacity,
        }
    }

    fn lock(&self) -> MutexGuard<'_, VecDeque<T>> {
        self.items.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Appends `item`; never blocks beyond the short lock. A full queue hands
    /// the item back.
    ///
    /// # Errors
    /// The rejected item when the queue is full.
    pub fn try_push(&self, item: T) -> Result<(), T> {
        let mut items = self.lock();
        if items.len() >= self.capacity {
            return Err(item);
        }
        items.push_back(item);
        drop(items);
        self.ready.notify_one();
        Ok(())
    }

    /// Takes the oldest item, waiting at most `timeout` for one.
    pub fn pop_timeout(&self, timeout: Duration) -> Option<T> {
        let items = self.lock();
        let (mut items, _) = self
            .ready
            .wait_timeout_while(items, timeout, |q| q.is_empty())
            .unwrap_or_else(PoisonError::into_inner);
        items.pop_front()
    }

    /// Items queued now.
    #[must_use]
    pub fn len(&self) -> usize {
        self.lock().len()
    }

    /// True if nothing is queued.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

#[cfg(test)]
mod tests;
