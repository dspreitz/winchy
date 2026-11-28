//! Asset names. Every upload is a new asset (none is ever overwritten):
//! `<session>_<suffix>_<unit>.wlog`, where the session is the UTC minute the
//! clock was first set this boot and the suffix the UTC time of the upload.

use core::fmt::Write as _;

use heapless::String;
use winchy_gnss::time::UtcDateTime;

/// Asset name capacity.
pub const NAME_LEN: usize = 48;

/// Name of an upload by `unit` (`winch`/`rope`). `session_unix_s` and
/// `now_unix_s` are `None` while the clock is unset; then the session reads
/// `nogps` and the suffix is `x` plus the low 24 bits of `uptime_ms` in hex.
#[must_use]
pub fn name(
    unit: &str,
    session_unix_s: Option<i64>,
    now_unix_s: Option<i64>,
    uptime_ms: u64,
) -> String<NAME_LEN> {
    let mut n = String::new();
    let _ = match session_unix_s.and_then(UtcDateTime::from_unix) {
        Some(d) => write!(
            n,
            "{:04}{:02}{:02}-{:02}{:02}_",
            d.year, d.month, d.day, d.hour, d.minute
        ),
        None => n.push_str("nogps_").map_err(|()| core::fmt::Error),
    };
    let _ = match now_unix_s.and_then(UtcDateTime::from_unix) {
        Some(d) => write!(n, "{:02}{:02}{:02}", d.hour, d.minute, d.second),
        None => write!(n, "x{:06x}", uptime_ms & 0xFF_FFFF),
    };
    let _ = write!(n, "_{unit}.wlog");
    n
}

#[cfg(test)]
mod tests;
