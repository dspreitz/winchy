use super::*;

fn cmd(m: Option<Message>) -> Option<u8> {
    match m {
        Some(Message::UploadCmd { nonce }) => Some(nonce),
        _ => None,
    }
}

#[test]
fn idle_sends_nothing() {
    assert_eq!(CrossUpload::new().next(0), None);
}

#[test]
fn a_request_is_sent_at_once_then_spaced_and_limited() {
    let mut c = CrossUpload::new();
    c.request();
    let nonce = cmd(c.next(10_000)).unwrap();
    assert_eq!(c.next(10_500), None, "resend spaced by CMD_RETRY_MS");
    let mut sent = 1;
    let mut t = 10_000;
    while t < 30_000 {
        t += CMD_RETRY_MS;
        if let Some(n) = cmd(c.next(t)) {
            assert_eq!(n, nonce);
            sent += 1;
        }
    }
    assert_eq!(sent, usize::from(CMD_TRIES));
}

#[test]
fn the_ack_stops_resending_only_for_our_nonce() {
    let mut c = CrossUpload::new();
    c.request();
    let nonce = cmd(c.next(0)).unwrap();
    c.on_ack(nonce.wrapping_add(1));
    assert_eq!(cmd(c.next(CMD_RETRY_MS)), Some(nonce));
    c.on_ack(nonce);
    assert_eq!(c.next(10 * CMD_RETRY_MS), None);
}

#[test]
fn each_request_uses_a_new_nonce() {
    let mut c = CrossUpload::new();
    c.request();
    let a = cmd(c.next(0)).unwrap();
    c.request();
    let b = cmd(c.next(1)).unwrap();
    assert_ne!(a, b);
}

#[test]
fn every_cmd_is_acked_but_triggers_once() {
    let mut c = CrossUpload::new();
    assert!(c.on_cmd(4, 1_000));
    assert_eq!(c.next(1_000), Some(Message::UploadAck { nonce: 4 }));
    assert_eq!(c.next(1_001), None, "one ack per received cmd");
    assert!(!c.on_cmd(4, 2_000), "resend of the same request");
    assert_eq!(c.next(2_000), Some(Message::UploadAck { nonce: 4 }));
    assert!(c.on_cmd(5, 3_000), "a new request");
}

#[test]
fn a_seen_nonce_expires() {
    let mut c = CrossUpload::new();
    assert!(c.on_cmd(0, 1_000));
    assert!(!c.on_cmd(0, 1_000 + DEDUP_EXPIRY_MS));
    assert!(c.on_cmd(0, 2_001 + 2 * DEDUP_EXPIRY_MS));
}

#[test]
fn the_ack_goes_before_our_own_request() {
    let mut c = CrossUpload::new();
    c.request();
    c.on_cmd(9, 0);
    assert_eq!(c.next(0), Some(Message::UploadAck { nonce: 9 }));
    assert!(cmd(c.next(1)).is_some());
}
