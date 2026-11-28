use super::*;

// 2026-11-28 17:05:09 UTC.
const T: i64 = 1_795_885_509;

#[test]
fn session_minute_and_upload_time() {
    assert_eq!(
        name("winch", Some(T), Some(T + 3_600), 0).as_str(),
        "20261128-1705_180509_winch.wlog"
    );
}

#[test]
fn without_a_clock_the_uptime_keeps_names_apart() {
    assert_eq!(
        name("winch", None, None, 0x1AB_CDEF).as_str(),
        "nogps_xabcdef_winch.wlog"
    );
}
