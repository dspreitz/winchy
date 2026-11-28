//! Cross-upload: an "Upload log" click on one unit asks the other unit, over
//! the radio, to upload too. `UploadCmd` is resent until the peer answers with
//! `UploadAck`; every received `UploadCmd` is acknowledged, but only the first
//! copy of a nonce starts an upload. Port of the MicroPython `crossupload.py`.

use winchy_protocol::Message;

/// Gap between `UploadCmd` resends, ms.
pub const CMD_RETRY_MS: u64 = 1_000;
/// `UploadCmd` sends per request.
pub const CMD_TRIES: u8 = 5;
/// A seen nonce is forgotten after this, ms: a rebooted peer restarts its
/// nonce counter, so a reused nonce must start an upload again once the
/// resend burst is long over.
pub const DEDUP_EXPIRY_MS: u64 = 30_000;

/// Cross-upload bookkeeping of one unit.
#[derive(Debug, Clone, Default)]
pub struct CrossUpload {
    /// Received `UploadCmd` nonce still to acknowledge.
    ack: Option<u8>,
    /// Our own pending request.
    cmd: Option<u8>,
    tries: u8,
    last_cmd_ms: Option<u64>,
    next_nonce: u8,
    /// Last accepted peer nonce and when.
    seen: Option<(u8, u64)>,
}

impl CrossUpload {
    /// Nothing pending.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Asks the peer to upload (a new nonce, [`CMD_TRIES`] sends, the first
    /// one due at once).
    pub fn request(&mut self) {
        self.cmd = Some(self.next_nonce);
        self.next_nonce = self.next_nonce.wrapping_add(1);
        self.tries = CMD_TRIES;
        self.last_cmd_ms = None;
    }

    /// A received `UploadCmd`: queues its acknowledgement and returns true if
    /// it should start an upload here.
    pub fn on_cmd(&mut self, nonce: u8, now_ms: u64) -> bool {
        self.ack = Some(nonce);
        let fresh = self
            .seen
            .is_none_or(|(seen, at)| seen != nonce || now_ms.saturating_sub(at) > DEDUP_EXPIRY_MS);
        if fresh {
            self.seen = Some((nonce, now_ms));
        }
        fresh
    }

    /// A received `UploadAck`: stops resending if it answers our request.
    pub fn on_ack(&mut self, nonce: u8) {
        if self.cmd == Some(nonce) {
            self.cmd = None;
        }
    }

    /// The cross-upload frame to send in this reply slot, if any: a pending
    /// acknowledgement first, else our request when a send is due.
    pub fn next(&mut self, now_ms: u64) -> Option<Message> {
        if let Some(nonce) = self.ack.take() {
            return Some(Message::UploadAck { nonce });
        }
        let nonce = self.cmd?;
        let due = self
            .last_cmd_ms
            .is_none_or(|at| now_ms.saturating_sub(at) >= CMD_RETRY_MS);
        if !due {
            return None;
        }
        self.last_cmd_ms = Some(now_ms);
        self.tries = self.tries.saturating_sub(1);
        if self.tries == 0 {
            self.cmd = None;
        }
        Some(Message::UploadCmd { nonce })
    }
}

#[cfg(test)]
mod tests;
