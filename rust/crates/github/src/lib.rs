//! Offloading logs to GitHub, free of HTTP and TLS: the units upload their
//! data-log blocks as assets of one release in the log repository and
//! publish their dashboard address in that release's description. Release
//! JSON can be hundreds of KB (one entry per asset), so it is scanned as a
//! stream instead of parsed.
#![cfg_attr(not(test), no_std)]

pub mod announce;
pub mod asset;
pub mod scan;

use core::fmt::Write as _;

use heapless::String;

/// Repository that holds the logs.
pub const LOG_REPO: &str = "dspreitz/winchy-logs";
/// Tag of the release the logs are attached to.
pub const RELEASE_TAG: &str = "logs";
/// API URL capacity.
pub const URL_LEN: usize = 160;

/// `GET` URL of the log release.
#[must_use]
pub fn release_by_tag_url() -> String<URL_LEN> {
    let mut u = String::new();
    let _ = write!(
        u,
        "https://api.github.com/repos/{LOG_REPO}/releases/tags/{RELEASE_TAG}"
    );
    u
}

/// `PATCH` URL of release `id`.
#[must_use]
pub fn release_url(id: u64) -> String<URL_LEN> {
    let mut u = String::new();
    let _ = write!(u, "https://api.github.com/repos/{LOG_REPO}/releases/{id}");
    u
}

/// `POST` URL that adds asset `name` to release `id`.
#[must_use]
pub fn upload_url(id: u64, name: &str) -> String<URL_LEN> {
    let mut u = String::new();
    let _ = write!(
        u,
        "https://uploads.github.com/repos/{LOG_REPO}/releases/{id}/assets?name={name}"
    );
    u
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn urls() {
        assert_eq!(
            release_by_tag_url().as_str(),
            "https://api.github.com/repos/dspreitz/winchy-logs/releases/tags/logs"
        );
        assert_eq!(
            release_url(123).as_str(),
            "https://api.github.com/repos/dspreitz/winchy-logs/releases/123"
        );
        assert_eq!(
            upload_url(123, "20261128-1705_170509_winch.wlog").as_str(),
            "https://uploads.github.com/repos/dspreitz/winchy-logs/releases/123/assets?name=20261128-1705_170509_winch.wlog"
        );
    }
}
