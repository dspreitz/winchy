use super::*;

fn run(seqs: &[Option<u32>], after: Option<u32>, cap: usize) -> Vec<(u32, usize)> {
    let mut out = vec![(0, 0); cap];
    let n = pending(seqs, after, &mut out);
    out.truncate(n);
    out
}

#[test]
fn nothing_uploaded_yet_takes_everything_oldest_first() {
    let seqs = [Some(12), None, Some(10), Some(11)];
    assert_eq!(run(&seqs, None, 8), [(10, 2), (11, 3), (12, 0)]);
}

#[test]
fn only_blocks_after_the_last_upload_are_pending() {
    let seqs = [Some(12), Some(13), Some(10), Some(11)];
    assert_eq!(run(&seqs, Some(11), 8), [(12, 0), (13, 1)]);
}

#[test]
fn all_uploaded_leaves_nothing() {
    let seqs = [Some(12), Some(13), None];
    assert!(run(&seqs, Some(13), 8).is_empty());
}

#[test]
fn a_full_batch_holds_the_oldest_pending() {
    let seqs = [Some(5), Some(9), Some(7), Some(6), Some(8)];
    assert_eq!(run(&seqs, Some(5), 2), [(6, 3), (7, 2)]);
}

#[test]
fn a_wiped_partition_starts_over() {
    let seqs = [Some(0), Some(1), None];
    assert_eq!(run(&seqs, Some(500), 8), [(0, 0), (1, 1)]);
}

#[test]
fn empty_partition_or_batch() {
    assert!(run(&[None, None], Some(3), 8).is_empty());
    assert!(run(&[Some(4)], None, 0).is_empty());
}
