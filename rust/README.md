# Winchy — Rust firmware

Rewrite of the MicroPython firmware in Rust (branch `rust`). Two workspaces:

| Path | Toolchain | Contents |
|------|-----------|----------|
| `rust/` | stable | Pure `no_std` logic crates + host tests |
| `rust/firmware/` | `esp` (Xtensa) | ESP-IDF firmware binaries (`apps/*`) |

## Crates

| Crate | What it does | Depends on |
|-------|--------------|------------|
| `winchy-protocol` | Versioned LoRa frames (encode/decode, fixed-point), `decode_any`; `v6` = codec for MicroPython units (both directions) | — |
| `winchy-geo` | Winch↔rope geometry on the local tangent plane | — |
| `winchy-gnss` | UBX framing/NAV-PVT/CFG-VALSET, u-blox 7 CFG + AID-INI messages, GPS week/TOW, NMEA, survey-in, GNSS time trust, PPS edge labelling + clock maths (incl. preemption-safe UTC offset), baud discovery state machine | geo |
| `winchy-fusion` | Gravity + vertical Kalman, rope angle, ISA altitude, glider speed, gyro bias | — |
| `winchy-link` | Adaptive TX power (ADR), cross-upload request/ack (port of `crossupload.py`) | protocol |
| `winchy-axp2101` | AXP2101 PMU driver: rails, charger, gauge, IRQ mask | embedded-hal |
| `winchy-bmp280` | BMP280/BME280 barometer, bit-exact integer compensation | embedded-hal |
| `winchy-qmi8658` | QMI8658 IMU over SPI, burst read (FIFO supported, lossy) | embedded-hal |
| `winchy-ads1232` | ADS1232 force ADC, bit-banged | embedded-hal |
| `winchy-sx126x` | SX1262 LoRa radio: init/calibration, TX, continuous RX, IRQ, packet status | embedded-hal |
| `winchy-tbeam` | T-Beam S3 Supreme (rope) pin map + power profile | axp2101 |
| `winchy-t3s3` | T3S3 V1.2 (winch) pin map | — |
| `winchy-rope-logic` | Rope app decisions: shared state, telemetry, battery warning, QNH, ADR feedback, radio cycle (incl. cross-upload frames), reply timing (latency/jitter, answered reports), erase gate, upload timing | protocol, link, geo, gnss, fusion, datalog |
| `winchy-winch-logic` | Winch app decisions: link statistics/report, reply planning, winch position, receive-log records, GPS aiding cache, launch-active upload pause, OLED screen model, dashboard page + JSON | protocol, link, gnss, geo, datalog |
| `winchy-winch-ui` | Draws the winch screens on a 128x64 monochrome display | embedded-graphics |
| `winchy-datalog` | Flash data-log format: timestamped records (incl. the winch's received frames), CRC'd 4 KiB blocks with UTC offset, ring resume, upload selection, upload timer + status | — |
| `winchy-github` | Log offload to GitHub without HTTP: release/upload URLs, asset names, streaming top-level JSON scan, IP-announce line merge | gnss |
| `winchy-provision` | Settings/secret key registry + USB console commands (secrets never echoed) | — |
| `winchy-queue` | Bounded multi-producer queue on `Mutex` + `Condvar` (std); replaces `sync_channel`, whose spinning `try_send` livelocked under FreeRTOS priorities | — |
| `winchy-testkit` | Seeded PRNG for simulation tests (dev only) | — |

Firmware workspace: `winchy-settings` stores provisioned values in NVS and
runs the USB console; `winchy-board` turns the board crates' pin numbers into
ESP-IDF drivers (`RopeBoard`, `WinchBoard`); `winchy-rt` holds clocks, task
spawning and the µs edge capture (1PPS, LoRa DIO1); `winchy-net-esp` does WiFi/HTTPS/SNTP;
`winchy-storage` keeps the AssistNow blob on a raw partition;
`winchy-datalog-esp` is the data-log writer task and block reader both apps
use; `winchy-github-esp` streams uploads to and release JSON from GitHub;
`winchy-offload-esp` uploads a unit's pending log blocks as release assets
(upload mark in NVS) and announces IP addresses.

`apps/rope` runs one task per sensor rate, all writing one shared
`RopeState` (decisions live in `winchy-rope-logic`):

| Task | Rate | Prio | Does |
|------|------|------|------|
| `imu` | 50 Hz | 10 | gyro bias, gravity Kalman, rope angle + rate, glider speed |
| `radio` | 2 Hz | 9 | ADR, telemetry (a pending `UploadAck` replaces one frame), listens for link reports / winch position / `UploadCmd`; logs the reply timing every 60 s (`reply:` line) |
| `force` | 10 SPS | 8 | offset calibration + tare, periodic recalibration while idle |
| `logger` | — | 6 | packs every measurement into the flash data log (`storage` partition) |
| `gnss` | 10 Hz | 7 | baud discovery, NAV-PVT, GNSS time, 1PPS clock discipline, winch geometry |
| `baro` | 1 Hz | 5 | QNH (seeded from stored field elevation, then GNSS), vertical Kalman |
| `power` | 0.2 Hz | 4 | battery/charging, low-battery warning, status log line |
| `net` | 1/min | 3 | WiFi join/roam/zombie check, SNTP fallback, AssistNow refresh |
| `offload` | 1 Hz | 2 | uploads new log blocks as `<session>_<hhmmss>_rope.wlog` at once on the winch's `UploadCmd`, else every 10 min while online and lying still; never during a tow |

### Data log

Every measurement (IMU, force, baro, GNSS, power, link report, events) is
stored with the monotonic time of the measurement (µs since boot); each 4 KiB
block header holds the UTC offset of the PPS-disciplined system clock, so every
sample has an exact UTC time. The 4.7 MB `storage` partition is a ring
(~1 h at ~1.3 kB/s); the oldest blocks are overwritten. Read it out with

```sh
espflash read-flash --port /dev/cu.usbmodemXXXX 0x350000 0x4B0000 dump.bin
cd rust && cargo run -p winchy-logdump -- dump.bin out/   # imu.csv, force.csv, gnss.csv, ...
```

`winchy-logdump` gives samples from before the clock was set the UTC time of
their boot (preferring the offset after the 1PPS lock).

A flash sector erase stalls all tasks for up to ~80 ms (the IMU loses 2-3
samples; timestamps stay exact). The logger therefore keeps a reserve of 64
erased sectors (~3 min) and refills it only while the unit lies still and no
tow runs (`rope-logic::erase_gate`), so towing writes without erasing.
Rejected alternatives, measured on the rope: the QMI8658A FIFO drops ~0.2
samples per read, unreported (see `winchy-qmi8658` docs); ESP-IDF flash
auto-suspend made the stalls longer (erases up to ~1 s, 5x more IMU gaps).

The main thread serves the USB console. Telemetry goes out in the current
protocol (`RadioConfig::wire`; `Wire::LegacyV6` only for a winch reflashed to
MicroPython); received frames are accepted in both formats.

### Winch (`apps/winch`, LilyGo T3S3, 4 MB flash)

| Task | Rate | Prio | Does |
|------|------|------|------|
| `radio` | on RX | 9 | continuous receive; logs every telemetry frame; answers it (20 ms guard) with a link report when asked, else a cross-upload frame, else the winch position every 15 s; replies at 22 dBm |
| `gnss` | 1 Hz | 7 | u-blox 7 NMEA: Stationary + SBAS setup, AID-INI aiding (cached position at boot, NTP time once without fix; converged position cached in NVS `aid_pos`), survey-in from GGA (position logged every 15 s), clock from RMC, 1PPS discipline |
| `logger` | on data | 6 | receive log on the 2 MB `storage` ring (same writer as the rope); erase reserve refilled except during a launch |
| `display` | 2 Hz | 5 | SSD1306: telemetry screen while the rope talks, GPS/survey screen after 3 s silence |
| `ws-push` | 2 Hz | 4 | pushes the dashboard snapshot to every connected WebSocket client |
| `net` | 1/30 s | 3 | WiFi join/roam/zombie check as DHCP host `winchy`, starts the dashboard, SNTP until GNSS time, IP announce on each join, internet check (OLED "I") |
| `offload` | 1 Hz | 2 | uploads new log blocks to GitHub every 10 min while online, at once on the dashboard button or the rope's request, never during a launch |

Dashboard: `http://<winch-ip>/` (or `http://winchy.fritz.box/` where the
router resolves DHCP names) — the MicroPython page, fed by a WebSocket at
`/ws`; `/data` returns the same JSON snapshot. Up to 8 HTTP sockets are open
at once (`CONFIG_LWIP_MAX_SOCKETS=16`); the pusher never sends while holding
the client list, because a detached WebSocket send waits for the httpd task. ESP-IDF 5.5 does not call the
URI handler for the WebSocket handshake, so the page says "hello" on open and
the winch registers a client on its first frame.

The winch has its own partition table and flash size:

```sh
cd rust/firmware
cargo build --release -p winchy-winch
espflash flash --port /dev/cu.usbmodemXXXX --flash-size 4mb \
    --partition-table partitions-winch.csv target/xtensa-esp32s3-espidf/release/winchy-winch
```

Log offload: new blocks go up as a fresh asset
`<session>_<hhmmss>_winch.wlog` (128 blocks = 512 KiB per asset) on the
`logs` release of `dspreitz/winchy-logs`; only a verified upload (stored size
== sent size) advances the uploaded-up-to mark (NVS `up_seq`). Assets are
plain data-log blocks: `cat *_winch.wlog > winch.bin` and run
`winchy-logdump winch.bin out/` (`rx.csv`, `gnss.csv`, `events.csv`). Each
WiFi join rewrites the `winch:` line of the release description with a
tappable dashboard link. The dashboard button also asks the rope to upload
(`UploadCmd`, resent until `UploadAck`); an `UploadCmd` from the rope starts
an upload here. Needs `github_token` (console).

GPS aiding was the last feature only the MicroPython winch had (its HTTP
Date time fallback for networks that block NTP is not ported).

## Measurements: Rust vs MicroPython winch (2026-11-29)

Reply time as the rope measures it (`reply:` log line): from the end of its
telemetry frame (`TX_DONE`, DIO1 edge) to the end of the winch's answer
(`RX_DONE`). Units side by side, same rope firmware (v6 wire for the
MicroPython winch). WiFi load: 3 WebSocket clients, 2 threads hammering
`/data`, a page load per second.

| | Rust quiet | Rust WiFi load | MicroPython quiet | MicroPython WiFi load |
|---|---|---|---|---|
| reply p50 | 48 ms | 50-51 ms | 87-88 ms | 127-145 ms |
| reply p95 | 49-61 ms | 61-66 ms | >= 255 ms | >= 245 ms |
| reply max | 68-76 ms | 74-85 ms | 361-542 ms | 386-435 ms |
| jitter (sd) | 4-5 ms | 5-7 ms | 53-94 ms | 53-83 ms |
| link reports answered | 100 % | 100 % | 94-98 % | 87-94 % |
| `/data` under load | — | 28.8/s, p50 59 ms | — | 6.0/s, p50 269 ms |

(p95 >= 255 ms: beyond the histogram range. Rust's 48 ms include the
intentional 20 ms reply guard.) One-hour soak of both Rust units: no reset,
3138/3173 link reports (98.9 %), reply p50 47-48 ms, max 88 ms, 121/121
dashboard polls, 5 rope and 6 winch log uploads.

The measurements found two bugs (both fixed): `sync_channel`'s spinning
`try_send` livelocked the rope's IMU task against the logger (task-watchdog
reset, see `winchy-queue`), and the winch's WebSocket pusher deadlocked the
HTTP server under load.

Layering: logic crates never touch hardware. Drivers only see
`embedded-hal` traits; only a board crate knows pins and PMU rails; the
firmware apps just wire things together.

## Workflow

Test first: every function gets its failing test before the implementation.

```sh
# host crates
cd rust
cargo test            # all host tests
cargo lint            # clippy, warnings are errors (same gate as CI)
cargo fmt

# firmware (once per shell: . ~/export-esp.sh)
cd rust/firmware
cargo build --release
cargo run --release   # flash + serial monitor via espflash
```

## Provisioning secrets (WiFi, AssistNow token, GitHub token)

Secrets are never compiled into the image. They are typed once into the USB
console and stored in NVS (namespace `winchy`); they survive reflashing the app.

Use the bundled console (it keeps DTR/RTS low - with DTR asserted the
native USB port stays silent, which is why `espflash monitor`'s interactive
mode shows nothing):

```sh
cd rust
cargo run -p winchy-console -- /dev/cu.usbmodemXXXX   # no port: lists Espressif ports
> set wifi1_ssid My Network
> set wifi1_pass                 # no value: asks with hidden input
wifi1_pass (hidden):
> set ztp_token                  # Thingstream AssistNow device-profile token
ztp_token (hidden):
> list                           # secrets show only their length
> exit
```

Keys: `ztp_token`, `ztp_url` (optional override), `github_token`,
`wifi1_ssid`/`wifi1_pass` ... `wifi4_*` (slot number = priority).

Toolchain setup (once): `cargo install espup espflash ldproxy --locked && espup install --targets esp32s3`.
