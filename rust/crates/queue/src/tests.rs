use std::sync::Arc;
use std::thread;
use std::time::Instant;

use super::*;

#[test]
fn delivers_in_fifo_order() {
    let q = BoundedQueue::new(4);
    for i in 0..3 {
        q.try_push(i).unwrap();
    }
    assert_eq!(q.len(), 3);
    let got: Vec<_> = (0..3)
        .map(|_| q.pop_timeout(Duration::ZERO).unwrap())
        .collect();
    assert_eq!(got, [0, 1, 2]);
    assert!(q.is_empty());
}

#[test]
fn a_full_queue_hands_the_item_back() {
    let q = BoundedQueue::new(2);
    q.try_push('a').unwrap();
    q.try_push('b').unwrap();
    assert_eq!(q.try_push('c'), Err('c'));
    assert_eq!(q.pop_timeout(Duration::ZERO), Some('a'));
    q.try_push('d').unwrap();
    assert_eq!(q.len(), 2);
}

#[test]
fn pop_gives_up_after_the_timeout() {
    let q = BoundedQueue::<u8>::new(1);
    let start = Instant::now();
    assert_eq!(q.pop_timeout(Duration::from_millis(30)), None);
    assert!(start.elapsed() >= Duration::from_millis(30));
}

#[test]
fn pop_wakes_when_a_producer_pushes() {
    let q = Arc::new(BoundedQueue::new(1));
    let producer = {
        let q = Arc::clone(&q);
        thread::spawn(move || {
            thread::sleep(Duration::from_millis(20));
            q.try_push(7u32).unwrap();
        })
    };
    let start = Instant::now();
    assert_eq!(q.pop_timeout(Duration::from_secs(5)), Some(7));
    assert!(start.elapsed() < Duration::from_secs(1));
    producer.join().unwrap();
}

#[test]
fn many_producers_lose_nothing_that_fit() {
    let q = Arc::new(BoundedQueue::new(10_000));
    let producers: Vec<_> = (0..4u32)
        .map(|p| {
            let q = Arc::clone(&q);
            thread::spawn(move || {
                for i in 0..1_000 {
                    q.try_push(p * 1_000 + i).unwrap();
                }
            })
        })
        .collect();
    for p in producers {
        p.join().unwrap();
    }
    let mut got = Vec::new();
    while let Some(v) = q.pop_timeout(Duration::ZERO) {
        got.push(v);
    }
    got.sort_unstable();
    assert_eq!(got, (0..4_000).collect::<Vec<_>>());
}
