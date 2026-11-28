//! Streaming scan of a JSON object for the top-level fields the uploader
//! needs: `id` (release), `size` (created asset) and `body` (release
//! description). Nested objects and arrays (assets, author) are skipped, so
//! their own `id`s never match. Fed chunk by chunk; constant memory.

use heapless::Vec;

/// Longest release description kept, bytes.
pub const BODY_LEN: usize = 1024;
/// Longest key that can match.
const KEY_LEN: usize = 4;

/// What a top-level key's value is wanted for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Target {
    #[default]
    None,
    Id,
    Size,
    Body,
}

/// Where the characters of the current string go.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Sink {
    #[default]
    Skip,
    Key,
    Body,
}

/// Escape state inside a string.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Escape {
    No,
    Backslash,
}

/// What was seen of the body.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Body {
    #[default]
    Absent,
    Seen,
    Truncated,
}

/// Top-level field scanner.
#[derive(Debug, Default)]
pub struct TopLevel {
    id: Option<u64>,
    size: Option<u64>,
    body: Vec<u8, BODY_LEN>,
    body_state: Body,
    depth: u32,
    /// At depth 1, the next string is a key.
    expect_key: bool,
    /// At depth 1, past the key's colon.
    in_value: bool,
    target: Target,
    key: Vec<u8, KEY_LEN>,
    key_overflow: bool,
    /// Inside a string (`Some`), and whether a backslash came last.
    string: Option<Escape>,
    sink: Sink,
    /// `\u` escape: digits read and value so far.
    unicode: Option<(u8, u32)>,
    number: Option<u64>,
}

impl TopLevel {
    /// Fresh scanner.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Feeds the next chunk of the document.
    pub fn feed(&mut self, chunk: &[u8]) {
        for &b in chunk {
            if let Some(escape) = self.string {
                self.string_byte(b, escape);
            } else {
                self.structural(b);
            }
        }
    }

    fn structural(&mut self, b: u8) {
        if !b.is_ascii_digit() {
            self.finish_number();
        }
        let top = self.depth == 1;
        match b {
            b'"' => {
                self.string = Some(Escape::No);
                self.sink = if top && self.expect_key {
                    self.key.clear();
                    self.key_overflow = false;
                    Sink::Key
                } else if top && self.in_value && self.target == Target::Body {
                    self.body.clear();
                    self.body_state = Body::Seen;
                    Sink::Body
                } else {
                    Sink::Skip
                };
            }
            b'{' | b'[' => {
                self.depth += 1;
                if self.depth == 1 {
                    self.expect_key = b == b'{';
                }
            }
            b'}' | b']' => self.depth = self.depth.saturating_sub(1),
            b':' if top => self.in_value = true,
            b',' if top => {
                self.expect_key = true;
                self.in_value = false;
                self.target = Target::None;
            }
            b'0'..=b'9' if top && self.in_value => {
                if matches!(self.target, Target::Id | Target::Size) {
                    let n = self.number.unwrap_or(0);
                    self.number = Some(n.saturating_mul(10).saturating_add(u64::from(b - b'0')));
                }
            }
            b'n' if top && self.in_value && self.target == Target::Body => {
                self.body.clear();
                self.body_state = Body::Seen;
            }
            _ => {}
        }
    }

    fn finish_number(&mut self) {
        let Some(n) = self.number.take() else {
            return;
        };
        let slot = match self.target {
            Target::Id => &mut self.id,
            Target::Size => &mut self.size,
            _ => return,
        };
        slot.get_or_insert(n);
    }

    fn string_byte(&mut self, b: u8, escape: Escape) {
        if let Some((n, v)) = self.unicode {
            match char::from(b).to_digit(16) {
                Some(h) if n == 3 => {
                    self.unicode = None;
                    let v = v * 16 + h;
                    self.emit(u8::try_from(v).ok().filter(u8::is_ascii).unwrap_or(b'?'));
                }
                Some(h) => self.unicode = Some((n + 1, v * 16 + h)),
                None => self.unicode = None,
            }
            return;
        }
        if escape == Escape::Backslash {
            self.string = Some(Escape::No);
            match b {
                b'u' => self.unicode = Some((0, 0)),
                b'n' => self.emit(b'\n'),
                b't' => self.emit(b'\t'),
                b'r' => self.emit(b'\r'),
                b'b' => self.emit(0x08),
                b'f' => self.emit(0x0C),
                other => self.emit(other),
            }
            return;
        }
        match b {
            b'\\' => self.string = Some(Escape::Backslash),
            b'"' => self.end_string(),
            other => self.emit(other),
        }
    }

    fn emit(&mut self, b: u8) {
        match self.sink {
            Sink::Skip => {}
            Sink::Key => self.key_overflow |= self.key.push(b).is_err(),
            Sink::Body => {
                if self.body.push(b).is_err() {
                    self.body_state = Body::Truncated;
                }
            }
        }
    }

    fn end_string(&mut self) {
        self.string = None;
        if self.sink == Sink::Key {
            self.expect_key = false;
            self.in_value = false;
            self.target = match (self.key_overflow, self.key.as_slice()) {
                (false, b"id") => Target::Id,
                (false, b"size") => Target::Size,
                (false, b"body") => Target::Body,
                _ => Target::None,
            };
        }
        self.sink = Sink::Skip;
    }

    /// Top-level `id`.
    #[must_use]
    pub fn id(&self) -> Option<u64> {
        self.id
    }

    /// Top-level `size`.
    #[must_use]
    pub fn size(&self) -> Option<u64> {
        self.size
    }

    /// Top-level `body` string (`Some("")` for `null`), or `None` if absent
    /// or longer than [`BODY_LEN`].
    #[must_use]
    pub fn body(&self) -> Option<&str> {
        if self.body_state != Body::Seen {
            return None;
        }
        core::str::from_utf8(&self.body).ok()
    }
}

#[cfg(test)]
mod tests;
