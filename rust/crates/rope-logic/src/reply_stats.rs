//! Reply timing as the rope sees it: time from the end of a telemetry
//! transmission (`TX_DONE`) to the end of the winch's answer (`RX_DONE`), and
//! how many requested link reports came back. Used to compare winch firmwares
//! (reply latency and jitter, loss under load) without touching the winch.

/// Histogram bin width, µs.
pub const BIN_US: u32 = 1_000;
/// Histogram bins; the last one also takes every longer latency.
pub const BINS: usize = 256;

/// Statistics over one reporting interval. Latencies in µs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Summary {
    /// Replies timed (first answer to each transmitted frame).
    pub replies: u32,
    /// Frames that asked for a link report.
    pub requests: u32,
    /// Of those, answered by a link report.
    pub reports: u32,
    /// Shortest latency.
    pub min_us: Option<u32>,
    /// Median, at histogram resolution (upper bin edge).
    pub p50_us: Option<u32>,
    /// 95th percentile, at histogram resolution (upper bin edge).
    pub p95_us: Option<u32>,
    /// Longest latency.
    pub max_us: Option<u32>,
    /// Mean latency.
    pub mean_us: Option<f64>,
    /// Standard deviation of the latency (the jitter).
    pub stddev_us: Option<f64>,
}

/// Accumulates reply timing between two [`ReplyStats::take`] calls.
#[derive(Debug, Clone)]
pub struct ReplyStats {
    tx_done_us: Option<i64>,
    report_requested: bool,
    report_seen: bool,
    hist: [u32; BINS],
    replies: u32,
    requests: u32,
    reports: u32,
    min_us: u32,
    max_us: u32,
    sum_us: u64,
    sum_sq_us: u128,
}

impl Default for ReplyStats {
    fn default() -> Self {
        Self::new()
    }
}

impl ReplyStats {
    /// Empty statistics.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            tx_done_us: None,
            report_requested: false,
            report_seen: false,
            hist: [0; BINS],
            replies: 0,
            requests: 0,
            reports: 0,
            min_us: u32::MAX,
            max_us: 0,
            sum_us: 0,
            sum_sq_us: 0,
        }
    }

    /// Our frame left the antenna at `t_us`; it asked for a link report or not.
    /// An unanswered request of the previous frame counts as missing now.
    pub fn on_tx_done(&mut self, t_us: i64, report_requested: bool) {
        if self.report_requested && !self.report_seen {
            self.requests += 1;
        }
        self.tx_done_us = Some(t_us);
        self.report_requested = report_requested;
        self.report_seen = false;
    }

    /// A frame from the winch ended at `t_us`. Returns the latency if this is
    /// the first answer to our last frame.
    pub fn on_reply(&mut self, t_us: i64, is_link_report: bool) -> Option<u32> {
        if is_link_report && self.report_requested && !self.report_seen {
            self.report_seen = true;
            self.requests += 1;
            self.reports += 1;
        }
        let t0 = self.tx_done_us.take()?;
        let latency = u32::try_from(t_us.saturating_sub(t0)).ok()?;
        self.record(latency);
        Some(latency)
    }

    fn record(&mut self, latency_us: u32) {
        let bin = usize::try_from(latency_us / BIN_US).map_or(BINS - 1, |b| b.min(BINS - 1));
        self.hist[bin] += 1;
        self.replies += 1;
        self.min_us = self.min_us.min(latency_us);
        self.max_us = self.max_us.max(latency_us);
        self.sum_us += u64::from(latency_us);
        self.sum_sq_us += u128::from(latency_us) * u128::from(latency_us);
    }

    /// Upper edge of the bin holding the `num/den` quantile; None while empty.
    fn quantile_us(&self, num: u32, den: u32) -> Option<u32> {
        let rank = (self.replies * num).div_ceil(den).max(1);
        let mut seen = 0;
        for (i, n) in self.hist.iter().enumerate() {
            seen += n;
            if seen >= rank {
                return u32::try_from(i + 1).ok().map(|b| b * BIN_US);
            }
        }
        None
    }

    /// Summary since the last call; starts a new interval. A request still
    /// waiting for its report counts in the next interval.
    pub fn take(&mut self) -> Summary {
        let timed = self.replies > 0;
        #[allow(clippy::cast_precision_loss)] // sums far below 2^52
        let (mean, stddev) = if timed {
            let n = f64::from(self.replies);
            let mean = self.sum_us as f64 / n;
            let var = (self.sum_sq_us as f64 / n - mean * mean).max(0.0);
            (Some(mean), Some(libm::sqrt(var)))
        } else {
            (None, None)
        };
        let summary = Summary {
            replies: self.replies,
            requests: self.requests,
            reports: self.reports,
            min_us: timed.then_some(self.min_us),
            p50_us: self.quantile_us(50, 100),
            p95_us: self.quantile_us(95, 100),
            max_us: timed.then_some(self.max_us),
            mean_us: mean,
            stddev_us: stddev,
        };
        *self = Self {
            tx_done_us: self.tx_done_us,
            report_requested: self.report_requested,
            report_seen: self.report_seen,
            ..Self::new()
        };
        summary
    }
}

#[cfg(test)]
mod tests;
