//! The dashboard address in the log release's description: one markdown
//! line per unit (`rope: ...`, `winch: ...`), so the address can be tapped
//! on the phone. Each unit replaces only its own line.

use core::fmt::Write as _;

use heapless::String;

use crate::scan::BODY_LEN;

/// Line capacity.
pub const LINE_LEN: usize = 160;
/// `PATCH` body capacity (escaping can double the description).
pub const PATCH_LEN: usize = 2 * BODY_LEN + 16;

/// `unit: [http://ip/](http://ip/) (ssid, stamp)`.
#[must_use]
pub fn line(unit: &str, ip: &str, ssid: &str, stamp: &str) -> String<LINE_LEN> {
    let mut l = String::new();
    let _ = write!(l, "{unit}: [http://{ip}/](http://{ip}/) ({ssid}, {stamp})");
    l
}

/// New description: the non-empty lines of `old` that are not `unit`'s,
/// plus `line`, sorted. `None` if it does not fit.
#[must_use]
pub fn merge(old: &str, unit: &str, line: &str) -> Option<String<BODY_LEN>> {
    let mut lines: heapless::Vec<&str, 64> = heapless::Vec::new();
    for l in old.split('\n') {
        let ours = l
            .strip_prefix(unit)
            .is_some_and(|rest| rest.starts_with(':'));
        if !l.trim().is_empty() && !ours {
            lines.push(l).ok()?;
        }
    }
    lines.push(line).ok()?;
    lines.sort_unstable();
    let mut body = String::new();
    for (i, l) in lines.iter().enumerate() {
        if i > 0 {
            body.push('\n').ok()?;
        }
        body.push_str(l).ok()?;
    }
    Some(body)
}

/// JSON body of the `PATCH` that sets the description to `body`.
#[must_use]
pub fn patch_json(body: &str) -> Option<String<PATCH_LEN>> {
    let mut j = String::new();
    j.push_str(r#"{"body":""#).ok()?;
    for c in body.chars() {
        match c {
            '"' => j.push_str("\\\"").ok()?,
            '\\' => j.push_str("\\\\").ok()?,
            '\n' => j.push_str("\\n").ok()?,
            '\r' => j.push_str("\\r").ok()?,
            '\t' => j.push_str("\\t").ok()?,
            c if u32::from(c) < 0x20 => write!(j, "\\u{:04x}", u32::from(c)).ok()?,
            c => j.push(c).ok()?,
        }
    }
    j.push_str("\"}").ok()?;
    Some(j)
}

#[cfg(test)]
mod tests;
