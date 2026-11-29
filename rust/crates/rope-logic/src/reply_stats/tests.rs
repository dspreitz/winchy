use super::*;

#[test]
fn times_the_first_reply_to_each_frame() {
    let mut s = ReplyStats::new();
    s.on_tx_done(1_000_000, false);
    assert_eq!(s.on_reply(1_045_500, false), Some(45_500));
    assert_eq!(
        s.on_reply(1_090_000, false),
        None,
        "second frame in the same cycle"
    );
    let sum = s.take();
    assert_eq!(sum.replies, 1);
    assert_eq!(sum.min_us, Some(45_500));
    assert_eq!(sum.max_us, Some(45_500));
}

#[test]
fn ignores_frames_before_any_transmission() {
    let mut s = ReplyStats::new();
    assert_eq!(s.on_reply(5_000, true), None);
    assert_eq!(s.take().replies, 0);
}

#[test]
fn counts_requested_and_answered_link_reports() {
    let mut s = ReplyStats::new();
    s.on_tx_done(0, true);
    s.on_reply(40_000, true);
    s.on_tx_done(500_000, true); // unanswered
    s.on_tx_done(1_000_000, false);
    s.on_reply(1_040_000, true); // not asked for: no answer counted
    s.on_tx_done(1_500_000, true);
    s.on_reply(1_530_000, false); // winch position first ...
    s.on_reply(1_560_000, true); // ... the report still counts
    let sum = s.take();
    assert_eq!(sum.requests, 3);
    assert_eq!(sum.reports, 2);
    assert_eq!(sum.replies, 3);
}

#[test]
fn summarises_latency_distribution() {
    let mut s = ReplyStats::new();
    for (i, ms) in [30u32, 32, 34, 36, 38].iter().enumerate() {
        let t0 = i64::try_from(i).unwrap() * 500_000;
        s.on_tx_done(t0, false);
        s.on_reply(t0 + i64::from(*ms) * 1_000 + 200, false);
    }
    let sum = s.take();
    assert_eq!(sum.min_us, Some(30_200));
    assert_eq!(sum.max_us, Some(38_200));
    assert_eq!(
        sum.p50_us,
        Some(35_000),
        "34.2 ms lies in the 34..35 ms bin"
    );
    assert_eq!(sum.p95_us, Some(39_000));
    assert!((sum.mean_us.unwrap() - 34_200.0).abs() < 1e-6);
    // population stddev of 30,32,34,36,38 ms = sqrt(8) ms
    assert!((sum.stddev_us.unwrap() - 8f64.sqrt() * 1_000.0).abs() < 1e-3);
}

#[test]
fn long_latencies_land_in_the_last_bin_but_keep_the_exact_maximum() {
    let mut s = ReplyStats::new();
    s.on_tx_done(0, false);
    s.on_reply(400_000, false);
    let sum = s.take();
    assert_eq!(sum.max_us, Some(400_000));
    assert_eq!(sum.p95_us, Some(u32::try_from(BINS).unwrap() * BIN_US));
}

#[test]
fn take_starts_a_fresh_interval() {
    let mut s = ReplyStats::new();
    s.on_tx_done(0, true);
    s.on_reply(40_000, true);
    s.take();
    let sum = s.take();
    assert_eq!(sum.replies, 0);
    assert_eq!(sum.requests, 0);
    assert_eq!(sum.min_us, None);
    assert_eq!(sum.mean_us, None);
    assert_eq!(sum.stddev_us, None);
}

#[test]
fn a_pending_request_at_take_counts_in_the_next_interval() {
    let mut s = ReplyStats::new();
    s.on_tx_done(0, true);
    let first = s.take();
    assert_eq!(first.requests, 0, "still waiting for the report");
    s.on_reply(40_000, true);
    let second = s.take();
    assert_eq!((second.requests, second.reports, second.replies), (1, 1, 1));
}
