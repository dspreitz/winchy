use super::*;

#[test]
fn line_is_a_tappable_link() {
    assert_eq!(
        line("winch", "192.168.178.127", "home", "20261128-1705").as_str(),
        "winch: [http://192.168.178.127/](http://192.168.178.127/) (home, 20261128-1705)"
    );
}

#[test]
fn merge_replaces_only_our_line_and_sorts() {
    let old = "winch: old\n\nrope: [http://a/](http://a/) (x, y)\nnotes\n";
    assert_eq!(
        merge(old, "winch", "winch: new").unwrap().as_str(),
        "notes\nrope: [http://a/](http://a/) (x, y)\nwinch: new"
    );
    assert_eq!(
        merge("", "winch", "winch: new").unwrap().as_str(),
        "winch: new"
    );
}

#[test]
fn merge_keeps_other_units_that_share_a_prefix() {
    assert_eq!(
        merge("winch2: other", "winch", "winch: new")
            .unwrap()
            .as_str(),
        "winch2: other\nwinch: new"
    );
}

#[test]
fn merge_refuses_what_does_not_fit() {
    let old = "x".repeat(BODY_LEN - 3);
    assert!(merge(&old, "winch", "winch: new").is_none());
}

#[test]
fn patch_json_escapes() {
    assert_eq!(
        patch_json("a\"b\\c\nd\te\u{1}").unwrap().as_str(),
        r#"{"body":"a\"b\\c\nd\te\u0001"}"#
    );
}
