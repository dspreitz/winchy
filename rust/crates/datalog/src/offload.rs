//! Choosing which blocks to upload next. The uploader remembers the sequence
//! number of the last block it uploaded; everything newer is pending.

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

#[cfg(test)]
mod tests;
