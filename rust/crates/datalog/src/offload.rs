//! Log upload bookkeeping shared by both units: which blocks go next (the
//! uploader remembers the sequence number of the last block it uploaded;
//! everything newer is pending), the periodic timer and the last outcome.

/// Periodic upload interval while online, ms.
pub const PERIOD_MS: u64 = 600_000;

/// Fills `out` with the oldest pending blocks as `(seq, slot index)`, oldest
/// first, and returns how many it found. `seqs` holds each slot's block
/// sequence number (`None` for erased or invalid slots); `after` is the last
/// uploaded sequence number. If every block on flash is older than `after`,
/// the partition was wiped and everything counts as pending again.
#[must_use]
pub fn pending(seqs: &[Option<u32>], after: Option<u32>, out: &mut [(u32, usize)]) -> usize {
    let newest = seqs.iter().flatten().max();
    let after = after.filter(|a| newest.is_some_and(|n| n >= a));
    let mut len = 0;
    for (index, seq) in seqs.iter().enumerate() {
        let Some(seq) = *seq else { continue };
        if after.is_some_and(|a| seq <= a) {
            continue;
        }
        // Insertion into the sorted batch; a full batch drops its newest.
        let at = out[..len].partition_point(|&(s, _)| s < seq);
        if at == out.len() {
            continue;
        }
        len = (len + 1).min(out.len());
        out.copy_within(at..len - 1, at + 1);
        out[at] = (seq, index);
    }
    len
}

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
