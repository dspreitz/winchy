//! Data-log upload to GitHub, shared by both units: the log's blocks newer
//! than the uploaded-up-to mark (kept in NVS) go up as fresh release assets,
//! [`BATCH`] blocks each. Only a verified upload (stored size == sent size)
//! advances the mark. [`announce_ip`] publishes a unit's address in the
//! release description. When to upload is the app's decision.

use std::sync::Mutex;
use std::time::Duration;

use winchy_datalog::block::BLOCK_SIZE;
use winchy_datalog::offload::{UploadStatus, pending};
use winchy_datalog_esp::{Blocks, Logger};
use winchy_github::{announce, asset};
use winchy_github_esp::Github;
use winchy_gnss::time::UtcDateTime;
use winchy_provision::{Key, MAX_VALUE_LEN, Store};
use winchy_rt::{lock, now_ms, unix_now_us};
use winchy_settings::NvsStore;

/// NVS key of the last uploaded block sequence number.
const CURSOR_KEY: &str = "up_seq";
/// Blocks per asset (512 KiB keeps one request well under a minute).
pub const BATCH: usize = 128;
/// Wait at most this long for the writer to flush the open block.
const FLUSH_TIMEOUT: Duration = Duration::from_secs(3);

/// The GitHub token from NVS, if provisioned.
#[must_use]
pub fn token(store: &Mutex<NvsStore>) -> Option<String> {
    let mut buf = [0u8; MAX_VALUE_LEN];
    match lock(store).get(Key::GithubToken, &mut buf) {
        Ok(Some(t)) if !t.is_empty() => Some(t.to_owned()),
        _ => None,
    }
}

fn unix_s() -> i64 {
    unix_now_us().div_euclid(1_000_000)
}

/// Publishes `unit`'s address (`http://ip/` on `ssid`) in the log release.
pub fn announce_ip(store: &Mutex<NvsStore>, unit: &str, ip: &str, ssid: &str, clock_set: bool) {
    let Some(token) = token(store) else {
        return;
    };
    let stamp = clock_set
        .then(|| UtcDateTime::from_unix(unix_s()))
        .flatten()
        .map_or_else(
            || "?".to_owned(),
            |d| {
                format!(
                    "{:04}{:02}{:02}-{:02}{:02}",
                    d.year, d.month, d.day, d.hour, d.minute
                )
            },
        );
    let line = announce::line(unit, ip, ssid, &stamp);
    match Github::new(&token).announce(unit, &line) {
        Ok(()) => log::info!("offload: announced http://{ip}/ ({ssid})"),
        Err(e) => log::warn!("offload: IP announce {e:?}"),
    }
}

fn load_cursor(store: &Mutex<NvsStore>) -> Option<u32> {
    let mut buf = [0u8; 16];
    lock(store)
        .get_internal(CURSOR_KEY, &mut buf)
        .ok()
        .flatten()
        .and_then(|s| s.parse().ok())
}

fn save_cursor(store: &Mutex<NvsStore>, seq: u32) {
    if let Err(e) = lock(store).set_internal(CURSOR_KEY, &seq.to_string()) {
        log::warn!("offload: saving upload mark {e:?}");
    }
}

/// Uploader of one unit's data log.
pub struct Uploader {
    unit: &'static str,
    blocks: Blocks,
    gh: Option<Github>,
    session: Option<i64>,
}

impl Uploader {
    /// Opens the log partition; `unit` names the assets. None if the
    /// partition is missing.
    #[must_use]
    pub fn open(unit: &'static str, store: &Mutex<NvsStore>) -> Option<Self> {
        let blocks = match Blocks::open() {
            Ok(b) => b,
            Err(e) => {
                log::error!("offload: log partition {e:?}");
                return None;
            }
        };
        let gh = token(store).map(|t| Github::new(&t));
        if gh.is_none() {
            log::warn!(
                "offload: no github_token set, log uploads off (console: set github_token ...)"
            );
        }
        Some(Self {
            unit,
            blocks,
            gh,
            session: None,
        })
    }

    /// Call regularly: the first time the clock is set fixes the session
    /// stamp in the asset names.
    pub fn note_clock(&mut self, clock_set: bool) {
        if clock_set && self.session.is_none() {
            self.session = Some(unix_s());
        }
    }

    /// Flushes the open block and uploads everything pending (needs WiFi).
    pub fn upload(
        &mut self,
        store: &Mutex<NvsStore>,
        logger: &Logger,
        clock_set: bool,
    ) -> UploadStatus {
        let Some(gh) = self.gh.as_mut() else {
            return UploadStatus::Fail;
        };
        if !logger.flush(FLUSH_TIMEOUT) {
            log::warn!("offload: log flush timed out");
        }
        let status = upload_pending(gh, &self.blocks, store, self.unit, self.session, clock_set);
        log::info!("offload: upload -> {status:?}");
        status
    }
}

/// Uploads all pending blocks, batch by batch.
fn upload_pending(
    gh: &mut Github,
    blocks: &Blocks,
    store: &Mutex<NvsStore>,
    unit: &str,
    session: Option<i64>,
    clock_set: bool,
) -> UploadStatus {
    let mut status = UploadStatus::NoData;
    let mut batch = vec![(0u32, 0usize); BATCH];
    let mut buf = vec![0u8; BLOCK_SIZE];
    loop {
        let n = pending(&blocks.seqs(), load_cursor(store), &mut batch);
        if n == 0 {
            return status;
        }
        let name = asset::name(unit, session, clock_set.then(unix_s), now_ms());
        let len = n * BLOCK_SIZE;
        let mut next = batch[..n].iter();
        let result = gh.upload(&name, len, &mut buf, |out| {
            let Some(&(_, index)) = next.next() else {
                return 0;
            };
            let Ok(block): Result<&mut [u8; BLOCK_SIZE], _> = out.try_into() else {
                return 0;
            };
            if blocks.read(index, block).is_err() {
                block.fill(0xFF); // keeps the length; logdump skips it
            }
            BLOCK_SIZE
        });
        match result {
            Ok(stored) if usize::try_from(stored) == Ok(len) => {
                let last = batch[n - 1].0;
                save_cursor(store, last);
                log::info!("offload: {name} uploaded ({n} blocks, up to seq {last})");
                status = UploadStatus::Ok;
            }
            Ok(stored) => {
                log::warn!("offload: {name} stored {stored} of {len} B");
                return UploadStatus::Unverified;
            }
            Err(e) => {
                log::warn!("offload: {name} {e:?}");
                return UploadStatus::Fail;
            }
        }
        if n < BATCH {
            return status;
        }
    }
}
