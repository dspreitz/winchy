use super::*;

const RELEASE: &str = r#"{"url":"https://api.github.com/repos/x/y/releases/1","assets_url":"a","id":123456789,"author":{"login":"x","id":42},"node_id":"RE_x","tag_name":"logs","assets":[{"id":7,"name":"a\"id\":9.wlog","size":4096,"uploader":{"id":42}},{"id":8,"size":1}],"body":"rope: [http://10.0.0.2/](http://10.0.0.2/) (net, ?)\nwinch: \u0041 \"q\" \\ x","reactions":{"total_count":0}}"#;

fn scan_in_chunks(doc: &str, chunk: usize) -> TopLevel {
    let mut s = TopLevel::new();
    for c in doc.as_bytes().chunks(chunk) {
        s.feed(c);
    }
    s
}

#[test]
fn release_fields_whole_and_in_any_chunking() {
    for chunk in [1, 2, 3, 7, 64, RELEASE.len()] {
        let s = scan_in_chunks(RELEASE, chunk);
        assert_eq!(s.id(), Some(123_456_789), "chunk {chunk}");
        assert_eq!(s.size(), None);
        assert_eq!(
            s.body(),
            Some("rope: [http://10.0.0.2/](http://10.0.0.2/) (net, ?)\nwinch: A \"q\" \\ x"),
            "chunk {chunk}"
        );
    }
}

#[test]
fn asset_response_size() {
    let s = scan_in_chunks(
        r#"{ "url" : "u", "id" : 99, "uploader": {"id": 1, "size": 5}, "size" : 524288, "state":"uploaded"}"#,
        5,
    );
    assert_eq!((s.id(), s.size()), (Some(99), Some(524_288)));
}

#[test]
fn null_body_is_empty_and_missing_body_is_none() {
    assert_eq!(
        scan_in_chunks(r#"{"id":1,"body":null}"#, 3).body(),
        Some("")
    );
    assert_eq!(scan_in_chunks(r#"{"id":1}"#, 3).body(), None);
}

#[test]
fn an_overlong_body_is_refused() {
    let doc = format!(r#"{{"body":"{}"}}"#, "x".repeat(BODY_LEN + 1));
    assert_eq!(scan_in_chunks(&doc, 100).body(), None);
}

#[test]
fn non_ascii_escapes_become_question_marks() {
    let s = scan_in_chunks(r#"{"body":"a\u00e4b"}"#, 4);
    assert_eq!(s.body(), Some("a?b"));
}

#[test]
fn raw_utf8_passes_through() {
    let s = scan_in_chunks(r#"{"body":"Gr\u00fc\u00dfe ä ✓"}"#, 1);
    assert_eq!(s.body(), Some("Gr??e ä ✓"));
}
