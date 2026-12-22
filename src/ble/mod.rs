//! The Bluetooth layer: the one place that names `webbluetooth`.
//!
//! [`crate::muse_client`] talks to a headset only through what this module
//! exports, so moving to another `webbluetooth` version means writing one file
//! here, not editing the client. Which file is built is a Cargo feature —
//! `wb-006` for `webbluetooth` 0.0.6 — and in this crate's own unit tests it is
//! `fake`, a headset in memory, so the client's sequences can be checked
//! without one.
//!
//! # The contract
//!
//! Every implementation exports the same names with the same signatures. The
//! compiler holds them to it: the client is built against whichever one is
//! selected.
//!
//! | Item | What it is |
//! |---|---|
//! | `ready()` | waits for the adapter's first report; errors if Bluetooth is unusable |
//! | `scan(prefix, window, service)` | every device named `prefix*` seen in `window`, each granted `service` |
//! | `request_first(prefix, service, timeout)` | the first device named `prefix*`, granted `service` |
//! | `adopt(id, service)` | a device known by id, without a scan |
//! | `restored()` | devices the system kept across the app's termination (iOS) |
//! | `enable_restoration(identifier, service)` | turns that on; false if Bluetooth was already opened |
//! | `Device` | `Clone + Debug`; `id`, `name`, `connected`, `disconnect`, `connect`, `link`, `disconnects` |
//! | `Link` | the GATT connection: `connected`, `disconnect`, `primary_service` |
//! | `Service` | `characteristics` |
//! | `Char` | `uuid`, `notifications`, `write_without_response` |
//! | `Notifications` | `(Uuid, Vec<u8>)` from one or several characteristics: `next`, `merge` |
//! | `Disconnects` | `()` per link drop: `next` |
//! | `spawn_local(task)`, `sleep(d)` | wasm only: the page's executor and timer, for [`crate::platform`] |
//!
//! UUIDs cross the boundary as [`uuid::Uuid`], values as `Vec<u8>`, errors as
//! [`anyhow::Error`]: nothing of a particular `webbluetooth` version does.

// ── Selection ─────────────────────────────────────────────────────────────────
//
// Newest first, each excluding the ones above it, so that enabling two `wb-*`
// features builds the newer rather than failing: Cargo unifies features across
// a dependency graph, and two crates asking for different ones is normal.
// A new version goes at the top, e.g.
//
//     #[cfg(all(not(test), feature = "wb-007"))]
//     #[path = "wb007.rs"]
//     mod imp;
//
// and the `wb-006` arm below gains `not(feature = "wb-007")`.

#[cfg(all(not(test), feature = "wb-006"))]
#[path = "wb006.rs"]
mod imp;

#[cfg(test)]
pub(crate) mod fake;
#[cfg(test)]
use fake as imp;

#[cfg(not(any(test, feature = "wb-006")))]
compile_error!(
    "muse-rs needs a webbluetooth version to build against: enable the `wb-006` \
     feature (it is on by default; `default-features = false` turns it off too)"
);

// `Service` and `Disconnects` are only reached through methods, so they are
// not re-exported; they are still part of the contract.
pub(crate) use imp::{
    adopt, enable_restoration, ready, request_first, restored, scan, Char, Device, Link,
    Notifications,
};
#[cfg(target_arch = "wasm32")]
pub(crate) use imp::{sleep, spawn_local};

/// A device a scan saw, already granted the service it was scanned for.
#[derive(Debug)]
pub(crate) struct Found {
    /// The advertised name, or the id when it advertised none.
    pub name: String,
    /// The platform's id for it (see [`crate::muse_client::MuseDevice::id`]).
    pub id: String,
    pub device: Device,
}
