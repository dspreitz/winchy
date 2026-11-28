//! GitHub log offload over HTTPS (server certificates checked against the
//! ESP-IDF CA bundle). Request and response bodies are streamed: uploads are
//! sent block by block and the (large) release JSON is scanned on the fly,
//! so memory use does not grow with the log or the number of assets.

use std::time::Duration;

use esp_idf_svc::http::Method;
use esp_idf_svc::http::client::{Configuration, EspHttpConnection};
use esp_idf_svc::sys::EspError;
use winchy_github::scan::TopLevel;
use winchy_github::{announce, release_by_tag_url, release_url, upload_url};

/// Timeout of each network operation.
const TIMEOUT: Duration = Duration::from_secs(30);
/// Response read chunk.
const CHUNK: usize = 1024;

/// Offload error.
#[derive(Debug)]
pub enum GithubError {
    /// ESP-IDF / transport error.
    Esp(EspError),
    /// Unexpected HTTP status.
    Status(u16),
    /// Response lacks a field that must be there.
    Malformed,
    /// Release description too long to rewrite safely.
    BodyTooLong,
}

impl From<EspError> for GithubError {
    fn from(e: EspError) -> Self {
        Self::Esp(e)
    }
}

/// Authenticated client for the log release.
pub struct Github {
    auth: String,
    release: Option<u64>,
}

impl Github {
    /// Client with a token that may write to the log repository.
    #[must_use]
    pub fn new(token: &str) -> Self {
        Self {
            auth: format!("Bearer {token}"),
            release: None,
        }
    }

    fn connect() -> Result<EspHttpConnection, GithubError> {
        Ok(EspHttpConnection::new(&Configuration {
            crt_bundle_attach: Some(esp_idf_svc::sys::esp_crt_bundle_attach),
            timeout: Some(TIMEOUT),
            ..Default::default()
        })?)
    }

    /// Sends a request whose body `write` produces (`len` bytes in total)
    /// and scans the JSON response. Returns the status and the scan.
    fn exchange(
        &self,
        method: Method,
        url: &str,
        content_type: Option<&str>,
        len: usize,
        write: impl FnOnce(&mut EspHttpConnection) -> Result<(), GithubError>,
    ) -> Result<(u16, Box<TopLevel>), GithubError> {
        let mut conn = Self::connect()?;
        let len_s = len.to_string();
        let mut headers = vec![
            ("Authorization", self.auth.as_str()),
            ("User-Agent", "winchy"),
            ("Accept", "application/vnd.github+json"),
        ];
        if method != Method::Get {
            headers.push(("Content-Length", len_s.as_str()));
        }
        if let Some(ct) = content_type {
            headers.push(("Content-Type", ct));
        }
        conn.initiate_request(method, url, &headers)?;
        write(&mut conn)?;
        conn.initiate_response()?;
        let status = conn.status();
        let mut scan = Box::new(TopLevel::new());
        let mut chunk = [0u8; CHUNK];
        loop {
            let n = conn.read(&mut chunk)?;
            if n == 0 {
                break;
            }
            scan.feed(&chunk[..n]);
        }
        Ok((status, scan))
    }

    fn release(&self) -> Result<Box<TopLevel>, GithubError> {
        let (status, scan) =
            self.exchange(Method::Get, &release_by_tag_url(), None, 0, |_| Ok(()))?;
        if status != 200 {
            return Err(GithubError::Status(status));
        }
        Ok(scan)
    }

    /// Id of the log release (looked up once, then cached).
    ///
    /// # Errors
    /// [`GithubError`].
    pub fn release_id(&mut self) -> Result<u64, GithubError> {
        if let Some(id) = self.release {
            return Ok(id);
        }
        let id = self.release()?.id().ok_or(GithubError::Malformed)?;
        self.release = Some(id);
        Ok(id)
    }

    /// Uploads a new asset `name` of `len` bytes; `fill` fills the buffer
    /// with the next part of it and returns how much it wrote (it is called
    /// until `len` bytes went out). Returns the size GitHub stored.
    ///
    /// # Errors
    /// [`GithubError`]; a 404 also forgets the cached release id (the
    /// release was recreated).
    pub fn upload(
        &mut self,
        name: &str,
        len: usize,
        buf: &mut [u8],
        mut fill: impl FnMut(&mut [u8]) -> usize,
    ) -> Result<u64, GithubError> {
        let id = self.release_id()?;
        let (status, scan) = self.exchange(
            Method::Post,
            &upload_url(id, name),
            Some("application/octet-stream"),
            len,
            |conn| {
                let mut sent = 0;
                while sent < len {
                    let n = fill(buf).min(len - sent);
                    if n == 0 {
                        return Err(GithubError::Malformed);
                    }
                    let mut off = 0;
                    while off < n {
                        off += conn.write(&buf[off..n])?;
                    }
                    sent += n;
                }
                Ok(())
            },
        )?;
        if status == 404 {
            self.release = None;
        }
        if !(200..300).contains(&status) {
            return Err(GithubError::Status(status));
        }
        scan.size().ok_or(GithubError::Malformed)
    }

    /// Replaces `unit`'s line of the release description with `line`
    /// (other lines are kept).
    ///
    /// # Errors
    /// [`GithubError`].
    pub fn announce(&mut self, unit: &str, line: &str) -> Result<(), GithubError> {
        let release = self.release()?;
        let id = release.id().ok_or(GithubError::Malformed)?;
        self.release = Some(id);
        let old = release.body().ok_or(GithubError::BodyTooLong)?;
        let body = announce::merge(old, unit, line).ok_or(GithubError::BodyTooLong)?;
        let json = announce::patch_json(&body).ok_or(GithubError::BodyTooLong)?;
        let (status, _) = self.exchange(
            Method::Patch,
            &release_url(id),
            Some("application/json"),
            json.len(),
            |conn| {
                let mut off = 0;
                while off < json.len() {
                    off += conn.write(&json.as_bytes()[off..])?;
                }
                Ok(())
            },
        )?;
        if (200..300).contains(&status) {
            Ok(())
        } else {
            Err(GithubError::Status(status))
        }
    }
}
