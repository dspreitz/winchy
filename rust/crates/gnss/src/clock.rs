//! System clock discipline from the GNSS 1PPS edge.
//!
//! The ISR only timestamps the edge (monotonic µs); the GNSS task later knows
//! which UTC second that edge marked and steps the clock if it is off.

/// Steps smaller than this are left alone (avoids churn), µs.
pub const STEP_TOLERANCE_US: i64 = 2_000;

/// UTC now, µs since the epoch, given that the edge at monotonic `edge_us`
/// marked UTC second `edge_utc_s` and the monotonic clock reads `now_us`.
#[must_use]
pub fn utc_now_us(edge_utc_s: i64, edge_us: i64, now_us: i64) -> i64 {
    edge_utc_s * 1_000_000 + (now_us - edge_us)
}

/// Correction to apply to the system clock (`truth - clock`), or None if it
/// is within `tolerance_us`.
#[must_use]
pub fn step_us(clock_us: i64, truth_us: i64, tolerance_us: i64) -> Option<i64> {
    let d = truth_us - clock_us;
    (d.abs() > tolerance_us).then_some(d)
}

/// Monotonic reads around a UTC read may lie at most this far apart, µs.
pub const OFFSET_READ_MAX_US: i64 = 200;

/// UTC minus monotonic time from a monotonic read before and after a UTC
/// read; `None` if the task was preempted in between (the reads lie too far
/// apart to pair them).
#[must_use]
pub fn utc_offset_us(mono_before_us: i64, unix_us: i64, mono_after_us: i64) -> Option<i64> {
    let gap = mono_after_us - mono_before_us;
    (0..=OFFSET_READ_MAX_US)
        .contains(&gap)
        .then(|| unix_us - (mono_before_us + gap / 2))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offset_pairs_the_utc_read_with_the_middle_of_the_monotonic_reads() {
        assert_eq!(utc_offset_us(1_000, 5_000_100, 1_200), Some(4_999_000));
    }

    #[test]
    fn a_preempted_read_gives_no_offset() {
        assert_eq!(utc_offset_us(1_000, 5_000_100, 1_201), None);
        assert_eq!(utc_offset_us(1_000, 5_000_100, 21_000), None);
        assert_eq!(utc_offset_us(1_000, 5_000_100, 900), None, "backwards");
    }

    #[test]
    fn utc_is_the_edge_second_plus_elapsed_time() {
        assert_eq!(
            utc_now_us(1_700_000_000, 5_000_000, 5_012_345),
            1_700_000_000_012_345
        );
    }

    #[test]
    fn small_errors_are_ignored_large_ones_corrected() {
        assert_eq!(step_us(1_000_000, 1_001_999, STEP_TOLERANCE_US), None);
        assert_eq!(step_us(1_000_000, 998_000, STEP_TOLERANCE_US), None);
        assert_eq!(
            step_us(1_000_000, 1_002_001, STEP_TOLERANCE_US),
            Some(2_001)
        );
        assert_eq!(
            step_us(5_000_000, 1_000_000, STEP_TOLERANCE_US),
            Some(-4_000_000)
        );
    }
}
