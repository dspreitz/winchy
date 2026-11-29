//! Dashboard server: the page at `/`, the JSON snapshot at `/data` (curl,
//! debugging), `POST /upload` (log upload here and on the rope) and a
//! WebSocket at `/ws` to which the snapshot is pushed every [`PUSH_MS`] ms
//! (content and page in `winch-logic::dashboard`).

use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};

use esp_idf_svc::hal::delay::FreeRtos;
use esp_idf_svc::http::Method;
use esp_idf_svc::http::server::ws::EspHttpWsDetachedSender;
use esp_idf_svc::http::server::{Configuration, EspHttpServer};
use esp_idf_svc::io::{EspIOError, Write as _};
use esp_idf_svc::sys::EspError;
use esp_idf_svc::ws::FrameType;
use winchy_datalog::offload::UploadStatus;
use winchy_gnss::time::ClockSource;
use winchy_winch_logic::dashboard::{PAGE, PUSH_MS, TimeOfDay, json};

use crate::shared::{State, lock, now_ms, spawn, unix_now_us};

/// Server task stack, bytes (JSON + TLS-free HTTP fits comfortably).
const SERVER_STACK: usize = 10 * 1024;
/// Open HTTP sockets (page, `/data`, web sockets); with fewer, the LRU purge
/// closes dashboard web sockets whenever a few phones poll at once. Needs
/// `CONFIG_LWIP_MAX_SOCKETS` >= this + 3 (httpd) + SNTP/DNS/HTTPS.
const MAX_SOCKETS: usize = 8;

/// A registered dashboard WebSocket. The id tells a reused socket number
/// apart from the client that had it before.
#[derive(Clone)]
struct Client {
    id: u32,
    tx: EspHttpWsDetachedSender,
}

/// Current snapshot.
fn snapshot(state: &State) -> heapless::String<640> {
    let s = lock(state);
    let time = (s.clock != ClockSource::Unset)
        .then(|| TimeOfDay::from_unix(unix_now_us().div_euclid(1_000_000)));
    json(&s, now_ms(), time)
}

/// Starts the server and the WebSocket pusher.
///
/// # Errors
/// ESP-IDF errors while registering the handlers.
pub fn start(state: &State) -> Result<EspHttpServer<'static>, EspIOError> {
    let mut server = EspHttpServer::new(&Configuration {
        stack_size: SERVER_STACK,
        max_open_sockets: MAX_SOCKETS,
        ..Configuration::default()
    })?;
    server.fn_handler("/", Method::Get, |req| {
        req.into_response(200, None, &[("Content-Type", "text/html")])?
            .write_all(PAGE.as_bytes())
    })?;
    let s = state.clone();
    server.fn_handler("/data", Method::Get, move |req| {
        let j = snapshot(&s);
        req.into_response(200, None, &[("Content-Type", "application/json")])?
            .write_all(j.as_bytes())
    })?;
    let s = state.clone();
    server.fn_handler("/upload", Method::Post, move |req| {
        {
            let mut st = lock(&s);
            // A click while an upload runs is ignored.
            if st.upload != UploadStatus::Uploading {
                st.request.local = true;
                st.request.ask_rope = true;
                st.upload = UploadStatus::Uploading;
            }
        }
        log::info!("web: log upload requested");
        req.into_response(200, None, &[("Content-Type", "text/plain")])?
            .write_all(b"upload queued")
    })?;
    let clients: Arc<Mutex<Vec<Client>>> = Arc::default();
    let c = clients.clone();
    let next_id = AtomicU32::new(0);
    // ESP-IDF 5.5 does not call this for the handshake, only per received
    // frame: the page sends "hello" on open, which registers it (once per
    // socket); later frames are drained.
    server.ws_handler("/ws", None, move |ws| {
        if ws.is_closed() {
            return Ok::<(), EspError>(());
        }
        let (_, len) = ws.recv(&mut [])?;
        let mut buf = [0u8; 64];
        if len > 0 && len <= buf.len() {
            ws.recv(&mut buf[..len])?;
        }
        let mut list = lock(&c);
        // A closed client's socket number is reused by the next one: drop
        // closed senders first, or the newcomer looks registered already.
        list.retain(|s| !s.tx.is_closed());
        if !list.iter().any(|s| s.tx.session() == ws.session()) {
            list.push(Client {
                id: next_id.fetch_add(1, Ordering::Relaxed),
                tx: ws.create_detached_sender()?,
            });
            log::info!("web: dashboard client {} connected", ws.session());
        }
        Ok(())
    })?;
    let s = state.clone();
    // A detached send blocks until the httpd task has run it, and the httpd
    // task takes the client lock in the handler above: never send while
    // holding the lock (that deadlocked the whole server under load).
    spawn(c"ws-push", 6 * 1024, 4, move || {
        loop {
            FreeRtos::delay_ms(PUSH_MS);
            let targets = lock(&clients).clone();
            if targets.is_empty() {
                continue;
            }
            let j = snapshot(&s);
            let failed: Vec<u32> = targets
                .into_iter()
                .filter_map(|mut c| {
                    let ok = !c.tx.is_closed()
                        && c.tx.send(FrameType::Text(false), j.as_bytes()).is_ok();
                    (!ok).then_some(c.id)
                })
                .collect();
            if !failed.is_empty() {
                lock(&clients).retain(|c| !failed.contains(&c.id));
            }
        }
    });
    log::info!("web: dashboard up");
    Ok(server)
}
