//! The Bluetooth layer over `webbluetooth` (and, in a browser,
//! `webbluetooth-wasm`) 0.0.6. See [`super`] for the contract.

use std::collections::BTreeMap;
use std::time::Duration;

use anyhow::{Context, Result};
use log::{info, warn};
use uuid::Uuid;
use webbluetooth::chooser::{Candidate, FirstMatch};
use webbluetooth::stream::{select_all, BoxStream, StreamExt};
use webbluetooth::{
    Bluetooth, BluetoothDevice, DeviceFilter, DisconnectEvents, Grant, LeScanOptions,
    RemoteGattCharacteristic, RemoteGattServer, RemoteGattService, RequestDeviceOptions,
};

use super::Found;
use crate::platform;

// The adapter session is `Bluetooth::shared()`: one per process, cloned by
// every caller. It has to be shared, because a device is only usable through
// the session that found it and the TUI scans with one `MuseClient` and
// connects with another.
//
// `Uuid`s are passed to webbluetooth as they are, without conversion, through
// its `uuid` feature.

/// What a grant covers: the one service, and no manufacturer data.
///
/// A Web Bluetooth grant covers exactly the services it lists, and
/// `get_primary_service` refuses everything else.
fn grant(service: Uuid) -> Result<Grant> {
    Ok(Grant::new().service(service)?)
}

// ── Adapter ───────────────────────────────────────────────────────────────────

/// Waits for the adapter's first state report — what the old macOS "wait for
/// poweredOn" polling loop was doing by hand.
pub(crate) async fn ready() -> Result<()> {
    Bluetooth::shared()
        .availability()
        .await
        .context("Bluetooth is not usable")?;
    Ok(())
}

/// Every device named `prefix*` that advertises within `window`, each adopted
/// with a grant for `service`.
pub(crate) async fn scan(prefix: &str, window: Duration, service: Uuid) -> Result<Vec<Found>> {
    let bluetooth = Bluetooth::shared();
    // A scan grants nothing, so there is no service to name here — only what
    // should be reported.
    let options = LeScanOptions::new().filter(DeviceFilter::new().name_prefix(prefix));
    let mut scan = bluetooth.request_le_scan(options).await?;

    // A scan reports advertisements, and a headset advertises repeatedly;
    // keyed by id, each one is kept once.
    let mut seen: BTreeMap<String, Candidate> = BTreeMap::new();
    let _ = platform::timeout(window, async {
        while let Some(candidate) = scan.next().await {
            if !seen.contains_key(&candidate.id) {
                info!("scan: found {}  id={}", candidate.label(), candidate.id);
            }
            seen.insert(candidate.id.clone(), candidate);
        }
    })
    .await;
    scan.stop(); // stop the radio before connecting to anything

    // A scan grants nothing, so each sighting is adopted into a device with
    // the grant it will need once connected.
    let grant = grant(service)?;
    let mut found = vec![];
    for (id, candidate) in seen {
        let name = candidate.label().to_owned();
        match bluetooth.adopt_candidate(&candidate, grant.clone()).await {
            Ok(device) => found.push(Found {
                name,
                id,
                device: Device(device),
            }),
            Err(e) => warn!("scan: {name} ({id}) could not be adopted: {e}"),
        }
    }
    Ok(found)
}

/// The first device named `prefix*` to advertise, granted `service`.
///
/// `FirstMatch` returns as soon as something matching advertises, so
/// `timeout` is a deadline rather than a fixed scan window. In a browser this
/// is the page's device chooser.
pub(crate) async fn request_first(
    prefix: &str,
    service: Uuid,
    timeout: Duration,
) -> Result<Device> {
    let options = RequestDeviceOptions::new()
        .filter(DeviceFilter::new().name_prefix(prefix))
        .optional_service(service)?;
    let chooser = FirstMatch::with_timeout(timeout);
    let device = Bluetooth::shared()
        .request_device_with(options, &chooser)
        .await?;
    Ok(Device(device))
}

/// A device known by its id, found again without a scan.
pub(crate) async fn adopt(id: &str, service: Uuid) -> Result<Device> {
    let device = Bluetooth::shared()
        .adopt_device(id, grant(service)?)
        .await?;
    Ok(Device(device))
}

/// The devices the system kept for this app across its termination.
pub(crate) async fn restored() -> Vec<Device> {
    match Bluetooth::shared().restored_session().await {
        Some(session) => session.devices.into_iter().map(Device).collect(),
        None => vec![],
    }
}

/// Turns on state preservation and restoration for `service`. False if
/// Bluetooth was opened already.
pub(crate) fn enable_restoration(identifier: &str, service: Uuid) -> Result<bool> {
    let restoration = webbluetooth::Restoration::new(identifier).allow_service(service)?;
    let restoring = Bluetooth::with_restoration(restoration, FirstMatch::default());
    Ok(Bluetooth::set_shared(restoring).is_ok())
}

// ── Device and GATT ───────────────────────────────────────────────────────────

#[derive(Clone, Debug)]
pub(crate) struct Device(BluetoothDevice);

impl Device {
    pub fn id(&self) -> String {
        self.0.id().to_owned()
    }

    pub fn name(&self) -> Option<String> {
        self.0.name()
    }

    pub fn connected(&self) -> bool {
        self.0.gatt().connected()
    }

    /// Drops the link, or withdraws a connection still pending.
    pub fn disconnect(&self) {
        self.0.gatt().disconnect();
    }

    /// No deadline of its own: it waits for the device to come into range for
    /// as long as that takes. Dropping the future leaves the connection asked
    /// for; [`Device::disconnect`] withdraws it.
    pub async fn connect(&self) -> Result<()> {
        Ok(self.0.gatt().connect().await?)
    }

    pub fn link(&self) -> Link {
        Link(self.0.gatt())
    }

    /// Fires when the link drops — often sooner than the notification streams
    /// close.
    pub fn disconnects(&self) -> Disconnects {
        Disconnects(self.0.watch_disconnect())
    }
}

pub(crate) struct Link(RemoteGattServer);

impl Link {
    pub fn connected(&self) -> bool {
        self.0.connected()
    }

    pub fn disconnect(&self) {
        self.0.disconnect();
    }

    pub async fn primary_service(&self, uuid: Uuid) -> Result<Service> {
        Ok(Service(self.0.get_primary_service(uuid).await?))
    }
}

pub(crate) struct Service(RemoteGattService);

impl Service {
    pub async fn characteristics(&self) -> Result<Vec<Char>> {
        let chars = self.0.get_characteristics(None).await?;
        Ok(chars.into_iter().map(Char).collect())
    }
}

#[derive(Clone)]
pub(crate) struct Char(RemoteGattCharacteristic);

impl Char {
    pub fn uuid(&self) -> Uuid {
        Uuid::from(*self.0.uuid())
    }

    /// Subscribes, and tags each value with this characteristic's UUID.
    ///
    /// Web Bluetooth subscribes per characteristic and yields bare values, so
    /// the UUID is attached here and [`Notifications::merge`] merges the
    /// tagged streams back into the single stream the dispatch loops read.
    pub async fn notifications(&self) -> Result<Notifications> {
        let uuid = self.uuid();
        let values = self.0.start_notifications().await?;
        Ok(Notifications(
            values.map(move |value| (uuid, value)).boxed(),
        ))
    }

    pub async fn write_without_response(&self, value: &[u8]) -> Result<()> {
        Ok(self.0.write_value_without_response(value).await?)
    }
}

pub(crate) struct Notifications(BoxStream<'static, (Uuid, Vec<u8>)>);

impl Notifications {
    pub async fn next(&mut self) -> Option<(Uuid, Vec<u8>)> {
        self.0.next().await
    }

    /// One stream of everything `streams` carry, ending when all of them have.
    pub fn merge(streams: Vec<Notifications>) -> Notifications {
        Notifications(select_all(streams.into_iter().map(|s| s.0)).boxed())
    }
}

pub(crate) struct Disconnects(DisconnectEvents);

impl Disconnects {
    pub async fn next(&mut self) -> Option<()> {
        self.0.next().await
    }
}

// ── Browser runtime ───────────────────────────────────────────────────────────
//
// A page has no tokio. What it has is the event loop `webbluetooth-wasm`
// already speaks to: `exec::spawn` polls a task whenever something wakes it,
// and the shim's `SET_TIMEOUT` operation is `setTimeout` reached over the same
// request/settle path as every BLE call. They live here rather than in
// `platform` because both are this version's ABI: `exec` and `host` keep their
// task table and pending-request map in module-level state, so they have to be
// the copy the BLE calls go through.

/// Run `task` on the page's event loop.
#[cfg(target_arch = "wasm32")]
pub(crate) fn spawn_local(task: impl std::future::Future<Output = ()> + 'static) {
    webbluetooth_wasm::exec::spawn(task);
}

#[cfg(target_arch = "wasm32")]
pub(crate) async fn sleep(duration: Duration) {
    use webbluetooth_wasm::codec::Writer;
    use webbluetooth_wasm::host::{call, Op};

    // The shim reads one `u32` of milliseconds, then settles the call from a
    // `setTimeout`. Saturating rather than truncating: a wrapped delay is a
    // sleep that returns immediately, and as a retry backoff that is a busy
    // loop against the headset.
    let ms = u32::try_from(duration.as_millis()).unwrap_or(u32::MAX);
    let mut message = Writer::new();
    message.u32(ms);

    // An error here means the page never called back. There is no recovery
    // finer than carrying on: the caller asked to wait, not to hear about the
    // host.
    let _ = call(Op::SetTimeout, &message.finish()).await;
}
