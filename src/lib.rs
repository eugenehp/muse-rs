//! # muse-rs
//!
//! Async Rust library and terminal UI for streaming EEG data from
//! [Muse](https://choosemuse.com/) headsets over Bluetooth Low Energy.
//!
//! ## Supported hardware
//!
//! | Model | Firmware | EEG ch | PPG | Notes |
//! |---|---|---|---|---|
//! | Muse 1 (2014) | Classic | 4 | ✗ | baseline feature set |
//! | Muse 2 | Classic | 4 + AUX | ✓ | PPG requires `enable_ppg: true` |
//! | Muse S | Classic | 4 + AUX | ✓ | same protocol as Muse 2 |
//! | Muse S | **Athena** | **8** | **✓** | auto-detected; optics always on: `p1041` (16 lanes) or `p1045` (4) |
//!
//! Classic PPG arrives as [`types::MuseEvent::Ppg`]. Athena optical data is
//! decoded from 20-bit LE packed samples (tags `0x34`–`0x36`) into
//! [`types::MuseEvent::Optics`] — 4, 8 or 16 lanes at 64 Hz depending on the
//! preset ([`types::OpticsLayout`]).
//!
//! Firmware is detected automatically at connect time — no configuration is
//! required.  See the [README](https://github.com/eugenehp/muse-rs#firmware-variants-classic-vs-athena)
//! for a full protocol comparison.
//!
//! ## Quick start
//!
//! ```no_run
//! use muse_rs::prelude::*;
//!
//! #[tokio::main]
//! async fn main() -> anyhow::Result<()> {
//!     let client = MuseClient::new(MuseClientConfig::default());
//!     let (mut rx, handle) = client.connect().await?;
//!     handle.start(false, false).await?;
//!
//!     while let Some(event) = rx.recv().await {
//!         match event {
//!             MuseEvent::Eeg(r) => println!("EEG ch{}: {:?}", r.electrode, r.samples),
//!             MuseEvent::Disconnected => break,
//!             _ => {}
//!         }
//!     }
//!     Ok(())
//! }
//! ```
//!
//! ## Using as a library dependency
//!
//! Add to your `Cargo.toml`:
//!
//! ```toml
//! [dependencies]
//! # Full build (includes the ratatui TUI feature):
//! muse-rs = "0.3"
//!
//! # Library only — skips ratatui / crossterm, keeps the BLE version:
//! muse-rs = { version = "0.3", default-features = false, features = ["wb-006"] }
//! ```
//!
//! ## Features
//!
//! | Feature | Default | What it does |
//! |---|---|---|
//! | `tui` | ✓ | the ratatui terminal UI binary |
//! | `wb-006` | ✓ | builds the BLE layer against `webbluetooth` / `webbluetooth-wasm` 0.0.6 |
//!
//! One `wb-*` feature is required; with several, the newest wins. Reach
//! `webbluetooth` through [`muse_rs::webbluetooth`](webbluetooth) (and, in a
//! browser, `webbluetooth_wasm`) rather than depending on it yourself, so
//! there is only ever the one copy.
//!
//! ## Module overview
//!
//! | Module | Purpose |
//! |---|---|
//! | [`prelude`] | One-line glob import of the most commonly needed types |
//! | [`muse_client`] | BLE scanning, connecting, and the [`muse_client::MuseHandle`] command API |
//! | [`types`] | All event and data types produced by the client |
//! | [`protocol`] | GATT UUIDs, sampling constants, and BLE wire-format helpers |
//! | [`parse`] | Low-level byte-to-sample decoders for EEG, IMU, PPG, and Athena packets |

pub mod muse_client;
pub mod parse;
pub mod protocol;
pub mod types;

/// BGAPI over a BLED112 dongle (`bled` feature, native only).
#[cfg(all(feature = "bled", not(target_arch = "wasm32")))]
pub mod bgapi;
/// Muse through a BLED112 dongle (`bled` feature, native only).
#[cfg(all(feature = "bled", not(target_arch = "wasm32")))]
pub mod bled;

// Spawning and timers differ between a native runtime and a browser event
// loop. Internal: which one is in use is not something a caller chooses.
mod platform;

// The Bluetooth layer: the one module that names a `webbluetooth` version,
// chosen by a `wb-*` feature. Internal; see its docs for the contract.
mod ble;

// ── The Bluetooth crates, re-exported ────────────────────────────────────────

/// The `webbluetooth` this crate is built against, for what a caller needs of
/// it directly (e.g. `Bluetooth::set_shared` before anything opens Bluetooth).
///
/// Use it from here rather than depending on `webbluetooth` yourself. Cargo
/// treats each 0.0.x release as incompatible with the next, so a caller pinned
/// to a different one than this crate resolves to *two* copies — and its
/// `Bluetooth::shared()` memoises into a `OnceLock`, so two copies are two BLE
/// sessions, and devices found through one will not connect through the other.
/// Through this path there is only ever the one.
///
/// Which version it is follows the `wb-*` feature (`wb-006`: 0.0.6), so a
/// change of version is a change of this crate's minor version.
#[cfg(feature = "wb-006")]
pub use webbluetooth;

/// The `webbluetooth-wasm` this crate is built against (browser only): spawn
/// your top-level task with its `exec::spawn`, and ship its `SHIM_JS`.
///
/// From here for the same reason as [`webbluetooth`](mod@webbluetooth),
/// more sharply: `exec` and `host` keep their task table and pending requests
/// in module-level state, so a second copy is an executor nothing drives.
#[cfg(all(feature = "wb-006", target_arch = "wasm32"))]
pub use webbluetooth_wasm;

// ── Prelude ───────────────────────────────────────────────────────────────────

/// Convenience re-exports for downstream crates.
///
/// A single glob import covers the entire surface area needed to scan,
/// connect, and process events from a Muse headset:
///
/// ```no_run
/// use muse_rs::prelude::*;
///
/// # #[tokio::main]
/// # async fn main() -> anyhow::Result<()> {
/// let devices = MuseClient::new(MuseClientConfig::default()).scan_all().await?;
/// let (mut rx, handle) = MuseClient::new(MuseClientConfig::default())
///     .connect_to(devices.into_iter().next().unwrap()).await?;
/// handle.start(false, false).await?;
///
/// while let Some(ev) = rx.recv().await {
///     if let MuseEvent::Eeg(r) = ev {
///         println!("{:?}", r.samples);
///     }
/// }
/// # Ok(())
/// # }
/// ```
pub mod prelude {
    // ── Client ────────────────────────────────────────────────────────────────
    pub use crate::muse_client::{MuseClient, MuseClientConfig, MuseDevice, MuseHandle};

    // ── Events and data types ─────────────────────────────────────────────────
    pub use crate::types::{
        ControlResponse, DataGap, DrlRefData, EegReading, EegSample, ImuData, MuseEvent,
        PpgReading, Sensor, TelemetryData, XyzSample,
    };

    // ── Protocol constants ────────────────────────────────────────────────────
    pub use crate::protocol::{
        ATHENA_EEG_CHANNEL_NAMES, ATHENA_PPG_CHANNELS, ATHENA_PPG_CHANNEL_NAMES,
        ATHENA_PPG_FREQUENCY, ATHENA_PPG_SAMPLES_PER_PKT, EEG_CHANNEL_NAMES, EEG_FREQUENCY,
        EEG_SAMPLES_PER_READING, PPG_CHANNEL_NAMES, PPG_FREQUENCY, PPG_SAMPLES_PER_READING,
    };

    // ── Naming helpers ────────────────────────────────────────────────────────
    // Prefer these to indexing the tables directly: the Classic and Athena
    // electrode orders diverge at index 4, so one table applied to the other
    // firmware's data prints a wrong name rather than no name.
    pub use crate::protocol::{eeg_channel_name, ppg_channel_name};
}
