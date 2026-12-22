use std::time::{Duration, SystemTime, UNIX_EPOCH};

use anyhow::{anyhow, Context, Result};
use log::{debug, info, warn};
use tokio::sync::{broadcast, mpsc, Mutex};
use uuid::Uuid;

use crate::ble::{self, Char, Notifications};
use crate::parse::{
    decode_eeg_samples, parse_accelerometer, parse_gyroscope, parse_ppg_reading, parse_telemetry,
    AthenaDecoder, ControlAccumulator,
};
use crate::platform;
use crate::protocol::{
    athena_preset_layout, decode_response, encode_command, ACCELEROMETER_CHARACTERISTIC,
    ATHENA_DEFAULT_PRESET, ATHENA_SENSOR_CHARACTERISTIC, CONTROL_CHARACTERISTIC,
    EEG_CHARACTERISTICS, EEG_FREQUENCY, EEG_SAMPLES_PER_READING, GYROSCOPE_CHARACTERISTIC,
    MUSE_SERVICE_UUID, PPG_CHARACTERISTICS, PPG_FREQUENCY, PPG_SAMPLES_PER_READING,
    TELEMETRY_CHARACTERISTIC,
};
use crate::types::{ControlResponse, EegReading, MuseEvent};

// ── GATT helpers ──────────────────────────────────────────────────────────────
//
// Everything Bluetooth goes through `crate::ble`, which is the one module that
// names a `webbluetooth` version.

/// Pick one characteristic out of a service's discovered set.
fn find_char(chars: &[Char], uuid: Uuid) -> Result<Char> {
    chars
        .iter()
        .find(|c| c.uuid() == uuid)
        .cloned()
        .ok_or_else(|| anyhow!("Characteristic {uuid} not found"))
}

/// Subscribe to a characteristic; its values arrive tagged with its UUID, so
/// several can be merged into the one stream a dispatch loop reads.
async fn subscribe(chars: &[Char], uuid: Uuid) -> Result<Notifications> {
    find_char(chars, uuid)?.notifications().await
}

/// Feed one control-characteristic notification to the accumulator, and
/// deliver any JSON object it completes: to the event channel, and to whoever
/// is waiting on a command's reply.
async fn handle_control(
    data: &[u8],
    acc: &mut ControlAccumulator,
    tx: &mpsc::Sender<MuseEvent>,
    replies: &broadcast::Sender<ControlResponse>,
) {
    let fragment = decode_response(data);
    debug!("Control fragment: {:?}", fragment);
    let Some(json_str) = acc.push(&fragment) else {
        return;
    };
    match serde_json::from_str::<serde_json::Value>(&json_str) {
        Ok(serde_json::Value::Object(fields)) => {
            let response = ControlResponse {
                raw: json_str,
                fields,
            };
            // No receiver is the normal case — nobody is waiting on a reply.
            let _ = replies.send(response.clone());
            // Not waited for: with the event channel full (a caller not
            // draining it while it waits on a command), waiting here held
            // back every reply after this one until the commands timed out.
            // The waiting command has its reply already.
            let _ = tx.try_send(MuseEvent::Control(response));
        }
        Ok(_) => {}
        Err(e) => warn!("Control JSON parse error: {e} | raw: {json_str}"),
    }
}

/// Lowercase hex with no separators, for trace logs that are meant to be
/// parsed back into bytes.
fn hex(data: &[u8]) -> String {
    data.iter().map(|b| format!("{b:02x}")).collect()
}

// ── Timestamp helper ──────────────────────────────────────────────────────────

fn now_ms() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .expect("system clock is before Unix epoch")
        .as_secs_f64()
        * 1000.0
}

// ── Per-channel timestamp tracker (mirrors JS getTimestamp) ──────────────────

/// Reconstructs a wall-clock timestamp for each BLE EEG/PPG notification
/// using the device's monotonic packet index.
///
/// The Muse headset does not embed absolute timestamps in its BLE packets.
/// Instead, each notification carries a 16-bit sequence counter that
/// increments by 1 per packet.  This tracker anchors the first packet to
/// `now()` and then extrapolates all subsequent timestamps from the index
/// delta and the known sample rate, mirroring the TypeScript `getTimestamp`
/// helper in `muse-utils.ts`.
///
/// Benefits over simply calling `now()` on every packet:
/// * Handles short bursts of late delivery (jitter) without skewing timestamps.
/// * Preserves the correct inter-packet spacing even when the event loop is
///   briefly busy.
/// * Correctly back-dates packets that arrive with an index already behind
///   the current anchor.
///
/// One `TimestampTracker` should be created per logical channel (electrode or
/// PPG channel) and reused for the lifetime of that connection.
struct TimestampTracker {
    /// The packet index seen in the most recently *forwarded* packet, or
    /// `None` before the first packet is received.
    last_index: Option<u16>,
    /// Wall-clock timestamp (ms since epoch) that corresponds to `last_index`,
    /// or `None` before the first packet is received.
    last_timestamp: Option<f64>,
}

impl TimestampTracker {
    /// Create a new tracker with no anchor.  The first call to [`get`] will
    /// anchor it to the current wall clock.
    fn new() -> Self {
        Self {
            last_index: None,
            last_timestamp: None,
        }
    }

    /// Return the wall-clock timestamp in milliseconds since Unix epoch for the
    /// notification identified by `event_index`.
    ///
    /// `samples_per_reading` and `frequency` are used to compute the duration
    /// of one reading: `reading_delta_ms = 1000 × samples_per_reading / frequency`.
    ///
    /// On the first call the anchor is set to `now() − reading_delta` so that
    /// the returned timestamp represents the *start* of the reading window
    /// rather than the moment the packet arrived.
    ///
    /// 16-bit counter wrap-around (0xFFFF → 0x0000) is handled by detecting
    /// when the raw delta would be larger than 0x1000 and adjusting accordingly.
    fn get(&mut self, event_index: u16, samples_per_reading: usize, frequency: f64) -> f64 {
        let reading_delta = 1000.0 * (1.0 / frequency) * samples_per_reading as f64;

        if self.last_index.is_none() || self.last_timestamp.is_none() {
            self.last_index = Some(event_index);
            self.last_timestamp = Some(now_ms() - reading_delta);
        }

        let mut idx = event_index as i32;
        let last = self.last_index.unwrap() as i32;

        // Handle 16-bit wrap-around: if the apparent backward delta is larger
        // than half the counter space, assume the counter has wrapped.
        while last - idx > 0x1000 {
            idx += 0x10000;
        }

        let ts = self.last_timestamp.unwrap();

        if idx == last {
            // Duplicate or re-delivered packet — return the existing anchor.
            ts
        } else if idx > last {
            // Normal forward progress: advance the anchor.
            let new_ts = ts + reading_delta * (idx - last) as f64;
            self.last_index = Some(event_index);
            self.last_timestamp = Some(new_ts);
            new_ts
        } else {
            // Packet arrived with an index behind the anchor (late delivery or
            // out-of-order).  Back-date without updating the anchor so future
            // packets continue to be stamped correctly.
            ts - reading_delta * (last - idx) as f64
        }
    }

    /// Reset the tracker.  The next call to [`get`] will re-anchor to the
    /// current wall clock, as if the tracker were freshly constructed.
    ///
    /// Call this when re-connecting or after a detected stream gap.
    fn reset(&mut self) {
        self.last_index = None;
        self.last_timestamp = None;
    }
}

// ── MuseDevice ────────────────────────────────────────────────────────────────

/// A Muse headset discovered during a BLE scan.
///
/// Returned by [`MuseClient::scan_all`]; pass to [`MuseClient::connect_to`]
/// to establish a streaming connection.
#[derive(Clone, Debug)]
pub struct MuseDevice {
    /// Advertised device name (e.g. `"Muse-AB12"`).
    pub name: String,
    /// Platform BLE identifier.
    /// • macOS / iOS — a per-host UUID the system assigns; the same headset
    ///   has a different one on a different machine, because Apple never
    ///   exposes the hardware address
    /// • elsewhere — the Bluetooth address (`AA:BB:CC:DD:EE:FF`)
    pub id: String,
    pub(crate) device: ble::Device,
}

impl MuseDevice {
    /// Whether the link to it is up now — for one from
    /// [`MuseClient::adopt`], whether the system still holds it connected
    /// (connecting it is then immediate; it is not advertising).
    pub fn connected(&self) -> bool {
        self.device.connected()
    }

    /// Drops the link, or withdraws a connection still pending
    /// ([`MuseClient::connect_to_when_in_range`], whose future dropped
    /// leaves it asked for).
    pub fn disconnect(&self) {
        self.device.disconnect();
    }
}

// ── MuseClientConfig ──────────────────────────────────────────────────────────

/// Configuration for [`MuseClient`].
///
/// The same config is used for both Classic and Athena firmware.
/// Fields that are firmware-specific are noted below.
#[derive(Debug, Clone)]
pub struct MuseClientConfig {
    /// Subscribe to the AUX (5th) EEG channel.
    ///
    /// **Classic firmware only** — changes the startup preset from `p21` to
    /// `p50`, the only preset that streams the 5th channel (`p20` leaves it
    /// off). `p50` also turns PPG on at the headset.
    /// No effect on Athena, whose eight channels already include the auxiliary
    /// inputs — see [`crate::protocol::ATHENA_EEG_CHANNEL_NAMES`].
    /// Default: `false`.
    pub enable_aux: bool,
    /// Subscribe to the optical (PPG) channels.
    ///
    /// **Classic** — changes the startup preset to `p50`, giving three
    /// channels.
    ///
    /// **Athena** — no effect: unless [`MuseClientConfig::athena_preset`] is
    /// set, the preset comes from the `enable_ppg` argument of
    /// [`MuseHandle::start`] (`p1041`, sixteen optical channels, when true;
    /// `p1045`, four, when false — Athena always streams some optical). Its
    /// optical data is decoded into [`crate::types::MuseEvent::Optics`];
    /// every lane the mode carries is reported.
    ///
    /// Default: `false`.
    pub enable_ppg: bool,
    /// BLE scan duration in seconds before giving up. Default: `15`.
    pub scan_timeout_secs: u64,
    /// Match devices whose advertised name starts with this string.
    ///
    /// The default `"Muse"` matches all known Muse models.  Use a more
    /// specific prefix (e.g. `"Muse-AB"`) to connect to a particular headset
    /// in a multi-device environment.  Default: `"Muse"`.
    pub name_prefix: String,
    /// How many times a refused GATT connection is tried, a second apart,
    /// before [`MuseClient::connect`] or [`MuseClient::connect_to`] gives up.
    /// A timeout is never retried. Set `1` when the caller retries itself
    /// (re-scanning between tries), so the two do not multiply. Default: `3`,
    /// what BrainFlow does for the Muse.
    pub connect_attempts: u32,
    /// The preset [`MuseHandle::start`] sends on Athena, in place of the one
    /// it picks from `enable_ppg` (e.g. `"p1044"` for eight optical lanes).
    /// [`crate::protocol::athena_preset_layout`] says which optical layout a
    /// known preset streams. No effect on Classic. Default: `None`.
    pub athena_preset: Option<String>,
}

impl Default for MuseClientConfig {
    fn default() -> Self {
        Self {
            enable_aux: false,
            enable_ppg: false,
            scan_timeout_secs: 15,
            name_prefix: "Muse".into(),
            connect_attempts: 3,
            athena_preset: None,
        }
    }
}

// ── MuseClient ────────────────────────────────────────────────────────────────

/// BLE client for Muse EEG headsets.
///
/// Handles scanning, connecting, GATT subscription, and notification dispatch
/// for all supported Muse models.  Firmware is detected automatically at
/// connect time by checking for the presence of the Athena universal sensor
/// characteristic (`273e0013-…`):
///
/// * **Classic** (Muse 1, Muse 2, Muse S ≤ fw 3.x) — subscribes to one
///   characteristic per sensor and dispatches typed notifications.
/// * **Athena** (Muse S fw ≥ 4.x) — subscribes to the single universal
///   characteristic and demultiplexes tag-based packets.
///
/// No configuration change is needed to switch between firmware variants;
/// the same `MuseClientConfig` and event stream work for both.
pub struct MuseClient {
    config: MuseClientConfig,
}

/// How long a connection is waited for, but by
/// [`MuseClient::connect_to_when_in_range`].
const CONNECT_DEADLINE: Duration = Duration::from_secs(10);

/// Turns on Bluetooth state preservation and restoration for Muse headsets:
/// iOS relaunches an app it terminated (for memory, not a user's force
/// quit) when a headset it had connected, or was waiting to connect, needs it
/// — data from it, or it coming back in range — and
/// [`MuseClient::restored`] hands them back.
///
/// Call it first thing at launch, with the same `identifier` every time,
/// before anything opens Bluetooth: restoration is a property of the
/// system's manager from its creation. False if Bluetooth was opened
/// already (restoration is then off). Inert but on iOS; the app needs the
/// `bluetooth-central` background mode.
pub fn enable_restoration(identifier: &str) -> Result<bool> {
    ble::enable_restoration(identifier, MUSE_SERVICE_UUID)
}

impl MuseClient {
    pub fn new(config: MuseClientConfig) -> Self {
        Self { config }
    }

    // ── Public: scan ─────────────────────────────────────────────────────────

    /// Scan for **all** nearby Muse devices and return them.
    ///
    /// The scan runs for `config.scan_timeout_secs` seconds so that multiple
    /// devices in range can all be discovered before the function returns.
    ///
    /// Every device returned has already been granted access to the Muse
    /// service, so [`MuseClient::connect_to`] does not have to scan again.
    pub async fn scan_all(&self) -> Result<Vec<MuseDevice>> {
        ble::ready().await?;
        info!(
            "scan_all: scanning for {} s …",
            self.config.scan_timeout_secs
        );
        let window = Duration::from_secs(self.config.scan_timeout_secs);
        let found: Vec<MuseDevice> = ble::scan(&self.config.name_prefix, window, MUSE_SERVICE_UUID)
            .await?
            .into_iter()
            .map(|f| MuseDevice {
                name: f.name,
                id: f.id,
                device: f.device,
            })
            .collect();
        info!("scan_all: {} device(s) found", found.len());
        Ok(found)
    }

    // ── Public: adopt ────────────────────────────────────────────────────────

    /// A headset known by its [`MuseDevice::id`] (from an earlier
    /// [`MuseClient::scan_all`], kept across runs), found again without a
    /// scan.
    ///
    /// This is how to reach a headset that does not advertise: one the system
    /// still holds connected, as when the app was restarted while it was
    /// streaming. iOS and macOS keep the link up a while, and a connected Muse
    /// stops advertising, so a scan never sees it. Whether it is still
    /// connected is [`MuseDevice::connected`]; either way
    /// [`MuseClient::connect_to`] connects it, at once if it is connected,
    /// otherwise if it is in range.
    ///
    /// Fails if the platform knows no peripheral by that id (on Apple an id
    /// is per host, so one from another machine does not resolve).
    pub async fn adopt(&self, id: &str) -> Result<MuseDevice> {
        ble::ready().await?;
        let device = ble::adopt(id, MUSE_SERVICE_UUID).await?;
        let name = device.name().unwrap_or_else(|| id.to_owned());
        info!("adopt: {name}  id={id}  connected={}", device.connected());
        Ok(MuseDevice {
            name,
            id: id.to_owned(),
            device,
        })
    }

    // ── Public: connect_to ────────────────────────────────────────────────────

    /// Connect to a specific device returned by [`MuseClient::scan_all`], subscribe to
    /// all enabled characteristics, and start the notification dispatch task.
    ///
    /// Returns an event receiver and a [`MuseHandle`] for sending commands.
    pub async fn connect_to(
        &self,
        device: MuseDevice,
    ) -> Result<(mpsc::Receiver<MuseEvent>, MuseHandle)> {
        self.setup_device(device.device, device.name, Some(CONNECT_DEADLINE))
            .await
    }

    /// [`MuseClient::connect_to`], waiting as long as it takes for the headset
    /// to be in range: no deadline on the connection.
    ///
    /// On Apple a connection asked for stays pending in the system — with the
    /// app in the background too (given the `bluetooth-central` background
    /// mode), when a scan finds nothing (a backgrounded app's scans are
    /// filtered to the services it names, and a Muse is found by name), and
    /// even after the app is terminated, given [`enable_restoration`]. It
    /// completes when the headset next advertises: turned on, back in range.
    /// So reconnecting a known headset ([`MuseClient::adopt`]) is this, not
    /// a scan again and again. Dropping the future does not withdraw the
    /// request: disconnect the device for that.
    pub async fn connect_to_when_in_range(
        &self,
        device: MuseDevice,
    ) -> Result<(mpsc::Receiver<MuseEvent>, MuseHandle)> {
        self.setup_device(device.device, device.name, None).await
    }

    /// The headsets the system kept for this app across its termination, if
    /// [`enable_restoration`] was on and iOS relaunched the app for them
    /// (connected, or a connection pending, when it was terminated). Connect
    /// each with [`MuseClient::connect_to`] (one connected is immediate) or
    /// [`MuseClient::connect_to_when_in_range`]. Empty everywhere else.
    pub async fn restored(&self) -> Vec<MuseDevice> {
        ble::restored()
            .await
            .into_iter()
            .map(|device| {
                let id = device.id();
                let name = device.name().unwrap_or_else(|| id.clone());
                info!(
                    "restored: {name}  id={id}  connected={}",
                    device.connected()
                );
                MuseDevice { name, id, device }
            })
            .collect()
    }

    // ── Public: connect (convenience) ────────────────────────────────────────

    /// Scan for the first Muse device, connect, and start streaming.
    ///
    /// Equivalent to calling [`MuseClient::scan_all`] and then [`MuseClient::connect_to`]
    /// on the first result. Useful when only one headset is expected.
    pub async fn connect(&self) -> Result<(mpsc::Receiver<MuseEvent>, MuseHandle)> {
        ble::ready().await?;

        info!(
            "Scanning for Muse devices (timeout: {} s) …",
            self.config.scan_timeout_secs
        );
        // Returns as soon as something matching advertises, so the timeout is
        // a deadline rather than a fixed scan window.
        let timeout = Duration::from_secs(self.config.scan_timeout_secs);
        let device = ble::request_first(&self.config.name_prefix, MUSE_SERVICE_UUID, timeout)
            .await
            .map_err(|e| {
                anyhow!(
                    "No Muse device found within {} s: {e}",
                    self.config.scan_timeout_secs
                )
            })?;

        let device_name = device.name().unwrap_or_else(|| device.id());
        info!("Found device: {device_name}");

        self.setup_device(device, device_name, Some(CONNECT_DEADLINE))
            .await
    }

    // ── Private: setup_device ─────────────────────────────────────────────────

    /// Connect a device, subscribe to all enabled GATT characteristics, spawn
    /// the notification dispatch task, and return the event channel.
    async fn setup_device(
        &self,
        device: ble::Device,
        device_name: String,
        deadline: Option<Duration>,
    ) -> Result<(mpsc::Receiver<MuseEvent>, MuseHandle)> {
        // `connect()` has no deadline of its own — it waits for the peripheral
        // to come into range for as long as that takes — so one is imposed
        // here, unless waiting is the point
        // ([`MuseClient::connect_to_when_in_range`]). Ten seconds is generous
        // for a BLE connection that usually takes under two.
        //
        // A refusal (not a timeout) is retried: a headset just found by a scan
        // can turn the first connection down while it is still advertising,
        // and Windows in particular fails it outright rather than waiting.
        // `connect_attempts` tries, a second apart (three by default, as
        // BrainFlow does for the Muse).
        let attempts = self.config.connect_attempts.max(1);
        match deadline {
            Some(deadline) => {
                let mut attempt = 1;
                loop {
                    match platform::timeout(deadline, device.connect()).await {
                        Ok(Ok(())) => break,
                        Ok(Err(e)) if attempt < attempts => {
                            warn!("{device_name}: GATT connect attempt {attempt}/{attempts} failed: {e}");
                            attempt += 1;
                            platform::sleep(Duration::from_secs(1)).await;
                        }
                        Ok(Err(e)) => {
                            return Err(e).with_context(|| {
                                format!("GATT connect failed after {attempts} attempt(s)")
                            })
                        }
                        Err(_) => {
                            // Dropping the connect future leaves the connection
                            // asked for; withdraw it so the next attempt does not
                            // find one already in progress.
                            device.disconnect();
                            platform::sleep(Duration::from_millis(500)).await;
                            return Err(anyhow!(
                                "BLE connect() timed out after {} s",
                                deadline.as_secs()
                            ));
                        }
                    }
                }
            }
            None => device.connect().await.context("GATT connect")?,
        }
        let link = device.link();

        // Every Muse characteristic lives under the one vendor service, so a
        // single discovery pass produces the whole set.
        let service = platform::timeout(
            Duration::from_secs(15),
            link.primary_service(MUSE_SERVICE_UUID),
        )
        .await
        .map_err(|_| anyhow!("service discovery timed out after 15 s"))?
        .context("Muse service discovery")?;
        let chars = service
            .characteristics()
            .await
            .context("Muse characteristic discovery")?;
        info!("Connected and services discovered: {device_name}");

        // ── Detect Athena firmware ─────────────────────────────────────────────
        // Athena (new Muse S) exposes a universal sensor char (0x273e0013…)
        // that carries all data in tag-based packets.  Classic Muse devices do
        // not have this characteristic.
        let is_athena = chars
            .iter()
            .any(|c| c.uuid() == ATHENA_SENSOR_CHARACTERISTIC);
        info!(
            "{device_name}: firmware detected as {}",
            if is_athena { "Athena" } else { "Classic" }
        );

        // ── Common control characteristic ──────────────────────────────────────
        let control_char = find_char(&chars, CONTROL_CHARACTERISTIC)?;
        let mut control = subscribe(&chars, CONTROL_CHARACTERISTIC).await?;
        let mut streams = vec![];

        // ── Event channel ─────────────────────────────────────────────────────
        let (tx, rx) = mpsc::channel::<MuseEvent>(256);
        // Replies to commands, for `MuseHandle::command`. Small: a reply is
        // either taken at once by the command waiting on it, or by no one.
        let (replies, _) = broadcast::channel::<ControlResponse>(16);
        let _ = tx.send(MuseEvent::Connected(device_name.clone())).await;

        // ── Control replies: a task of their own ─────────────────────────────
        // Read apart from the sensor data, which waits on the event channel
        // when it is full. Read together, a caller awaiting a command (a
        // preset switch) while not draining the channel got no reply at all:
        // measured on a Muse S Athena, every command of a switch timed out,
        // and their replies came together 20 s later.
        {
            let tx = tx.clone();
            let replies = replies.clone();
            platform::spawn(async move {
                let mut acc = ControlAccumulator::new();
                while let Some((_, data)) = control.next().await {
                    handle_control(&data[..], &mut acc, &tx, &replies).await;
                }
            });
        }

        // ── Disconnect watcher ──────────────────────────────────────────────
        // Fires when the BLE link drops (headset powered off, out of range,
        // and so on) — often sooner than the notification streams close.
        let disconnect_tx = tx.clone();
        let device_id = device.id();
        let mut disconnects = device.disconnects();
        platform::spawn(async move {
            if disconnects.next().await.is_some() {
                info!("Disconnect watcher: device {device_id} disconnected.");
                let _ = disconnect_tx.send(MuseEvent::Disconnected).await;
            }
        });

        // Sensor notifications received (not control replies): whether data
        // is flowing, which a connection that answers commands does not say.
        let received = std::sync::Arc::new(std::sync::atomic::AtomicU64::new(0));

        if is_athena {
            // ── Athena: subscribe to the single universal sensor characteristic ─
            streams.push(subscribe(&chars, ATHENA_SENSOR_CHARACTERISTIC).await?);
            let mut notifications = Notifications::merge(streams);

            let replies = replies.clone();
            let counted = received.clone();
            platform::spawn(async move {
                info!("Athena: notification stream subscribed, waiting for data…");
                let mut ctrl_acc = ControlAccumulator::new();
                let mut decoder = AthenaDecoder::new();
                let mut sensor_count: u64 = 0;

                while let Some((uuid, data)) = notifications.next().await {
                    let data = &data[..];

                    if uuid == CONTROL_CHARACTERISTIC {
                        handle_control(data, &mut ctrl_acc, &tx, &replies).await;
                        continue;
                    }

                    // All sensor data arrives on ATHENA_SENSOR_CHARACTERISTIC
                    sensor_count += 1;
                    counted.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    log::trace!("Athena raw: {}", hex(data));
                    let events = decoder.decode(data);
                    if sensor_count <= 3 || sensor_count.is_multiple_of(500) {
                        info!(
                            "Athena sensor: notification #{sensor_count} len={} events={}",
                            data.len(),
                            events.len(),
                        );
                    }
                    for event in events {
                        if let MuseEvent::Gap(gap) = &event {
                            debug!("Athena: {gap:?}");
                        }
                        let _ = tx.send(event).await;
                    }
                }

                info!("Athena notification stream ended – device disconnected.");
                let _ = tx.send(MuseEvent::Disconnected).await;
            });
        } else {
            // ── Classic Muse: separate characteristic per sensor ───────────────
            streams.push(subscribe(&chars, TELEMETRY_CHARACTERISTIC).await?);
            streams.push(subscribe(&chars, ACCELEROMETER_CHARACTERISTIC).await?);
            streams.push(subscribe(&chars, GYROSCOPE_CHARACTERISTIC).await?);

            let num_eeg = if self.config.enable_aux { 5 } else { 4 };
            for &eeg_uuid in &EEG_CHARACTERISTICS[..num_eeg] {
                match subscribe(&chars, eeg_uuid).await {
                    Ok(s) => streams.push(s),
                    Err(e) => warn!("EEG char {eeg_uuid}: {e}"),
                }
            }

            if self.config.enable_ppg {
                for &ppg_uuid in &PPG_CHARACTERISTICS {
                    match subscribe(&chars, ppg_uuid).await {
                        Ok(s) => streams.push(s),
                        Err(e) => warn!("PPG char {ppg_uuid}: {e}"),
                    }
                }
            }

            let enable_ppg = self.config.enable_ppg;
            let enable_aux = self.config.enable_aux;
            let mut notifications = Notifications::merge(streams);
            let replies = replies.clone();
            let counted = received.clone();

            platform::spawn(async move {
                info!("Classic: notification stream subscribed, waiting for data…");
                let mut notif_count: u64 = 0;

                let mut eeg_ts: Vec<TimestampTracker> =
                    (0..5).map(|_| TimestampTracker::new()).collect();
                let mut ppg_ts: Vec<TimestampTracker> =
                    (0..3).map(|_| TimestampTracker::new()).collect();
                let mut ctrl_acc = ControlAccumulator::new();

                while let Some((uuid, data)) = notifications.next().await {
                    let data = &data[..];
                    notif_count += 1;
                    if notif_count <= 5 || notif_count.is_multiple_of(500) {
                        info!(
                            "Classic: notif #{notif_count} uuid={uuid} len={}",
                            data.len()
                        );
                    }

                    if uuid == CONTROL_CHARACTERISTIC {
                        handle_control(data, &mut ctrl_acc, &tx, &replies).await;
                        continue;
                    }
                    counted.fetch_add(1, std::sync::atomic::Ordering::Relaxed);

                    if uuid == TELEMETRY_CHARACTERISTIC {
                        if let Some(t) = parse_telemetry(data) {
                            let _ = tx.send(MuseEvent::Telemetry(t)).await;
                        }
                        continue;
                    }

                    if uuid == ACCELEROMETER_CHARACTERISTIC {
                        if let Some(a) = parse_accelerometer(data) {
                            let _ = tx.send(MuseEvent::Accelerometer(a)).await;
                        }
                        continue;
                    }

                    if uuid == GYROSCOPE_CHARACTERISTIC {
                        if let Some(g) = parse_gyroscope(data) {
                            let _ = tx.send(MuseEvent::Gyroscope(g)).await;
                        }
                        continue;
                    }

                    let num_eeg_chars = if enable_aux { 5 } else { 4 };
                    if let Some(electrode) = EEG_CHARACTERISTICS[..num_eeg_chars]
                        .iter()
                        .position(|&u| u == uuid)
                    {
                        if data.len() >= 2 {
                            let index = u16::from_be_bytes([data[0], data[1]]);
                            let timestamp = eeg_ts[electrode].get(
                                index,
                                EEG_SAMPLES_PER_READING,
                                EEG_FREQUENCY,
                            );
                            let samples = decode_eeg_samples(&data[2..]);
                            let _ = tx
                                .send(MuseEvent::Eeg(EegReading {
                                    index,
                                    electrode,
                                    timestamp,
                                    samples,
                                }))
                                .await;
                        }
                        continue;
                    }

                    if enable_ppg {
                        if let Some(ppg_channel) =
                            PPG_CHARACTERISTICS.iter().position(|&u| u == uuid)
                        {
                            if data.len() >= 2 {
                                let index = u16::from_be_bytes([data[0], data[1]]);
                                let timestamp = ppg_ts[ppg_channel].get(
                                    index,
                                    PPG_SAMPLES_PER_READING,
                                    PPG_FREQUENCY,
                                );
                                if let Some(reading) =
                                    parse_ppg_reading(data, ppg_channel, timestamp)
                                {
                                    let _ = tx.send(MuseEvent::Ppg(reading)).await;
                                }
                            }
                            continue;
                        }
                    }

                    debug!("Unknown notification from {uuid}");
                }

                info!("Classic notification stream ended – device disconnected.");
                let _ = tx.send(MuseEvent::Disconnected).await;
                for t in &mut eeg_ts {
                    t.reset();
                }
                for t in &mut ppg_ts {
                    t.reset();
                }
            });
        }

        let handle = MuseHandle {
            link,
            control_char,
            is_athena,
            replies,
            command_lock: Mutex::new(()),
            received,
            athena_preset: self.config.athena_preset.clone(),
        };

        Ok((rx, handle))
    }
}

// ── MuseHandle ────────────────────────────────────────────────────────────────

/// A handle to an active Muse connection that lets you send control commands.
pub struct MuseHandle {
    link: ble::Link,
    control_char: Char,
    /// `true` when the connected device runs the Athena firmware (new Muse S).
    pub is_athena: bool,
    /// Every complete control-channel JSON object, as the dispatch task
    /// assembles it.
    replies: broadcast::Sender<ControlResponse>,
    /// Held across a command and its reply. A reply names no command, so with
    /// two in flight there is no telling whose is whose.
    command_lock: Mutex<()>,
    /// Sensor notifications received so far ([`MuseHandle::data_received`]).
    received: std::sync::Arc<std::sync::atomic::AtomicU64>,
    /// [`MuseClientConfig::athena_preset`], for [`MuseHandle::start`].
    athena_preset: Option<String>,
}

/// What [`MuseHandle::set_preset`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PresetSwitch {
    /// The headset answered the preset with `rc:0`. Refused (or unanswered),
    /// it carries on in the preset it had.
    pub accepted: bool,
    /// Data came in again after the switch, within [`DATA_WAIT`].
    pub streaming: bool,
}

/// How long a start or a switch waits for data before calling it stuck.
pub const DATA_WAIT: Duration = Duration::from_secs(4);

/// How long [`MuseHandle::command`] waits for a reply.
///
/// Replies normally arrive within one or two connection intervals — tens of
/// milliseconds — so this only bounds a command the headset ignores.
const COMMAND_REPLY_TIMEOUT: Duration = Duration::from_secs(2);

/// The longest command the control characteristic takes.
///
/// A write is one 20-byte frame: a length byte, the command, and `\n`. It
/// refuses anything longer (`Detected payload larger than 19 bytes`) rather
/// than split it, and so does this.
pub const MAX_COMMAND_LEN: usize = 18;

impl MuseHandle {
    /// Send a raw command string (e.g. `"h"`, `"d"`, `"p21"`) without waiting
    /// for the reply. See [`MuseHandle::command`] for the version that does.
    pub async fn send_command(&self, cmd: &str) -> Result<()> {
        if cmd.len() > MAX_COMMAND_LEN {
            return Err(anyhow!(
                "command {cmd:?} is {} bytes; the headset takes at most {MAX_COMMAND_LEN}",
                cmd.len()
            ));
        }
        let payload = encode_command(cmd);
        self.control_char.write_without_response(&payload).await?;
        Ok(())
    }

    /// Send a command and wait for the headset's reply.
    ///
    /// The headset answers every command it accepts with a JSON object
    /// carrying `rc` — `{"rc":0}` alone, or alongside the data asked for, as
    /// `v4` and `s` do — and [`ControlResponse::rc`] is the result. The reply
    /// also arrives as a [`MuseEvent::Control`] as usual.
    ///
    /// Commands are taken one at a time: a reply names no command, so this
    /// holds the next one back until the current one is answered, as it
    /// does. A reply still owed to an earlier [`MuseHandle::send_command`] can
    /// be taken for this command's; don't mix the two in flight.
    ///
    /// Errors if the write fails or no reply comes within two seconds.
    pub async fn command(&self, cmd: &str) -> Result<ControlResponse> {
        let _turn = self.command_lock.lock().await;
        // Subscribed before writing, so a fast reply cannot be missed.
        let mut replies = self.replies.subscribe();
        self.send_command(cmd).await?;
        platform::timeout(COMMAND_REPLY_TIMEOUT, async {
            loop {
                match replies.recv().await {
                    Ok(reply) if reply.rc().is_some() => return Ok(reply),
                    // Unsolicited JSON, not a reply.
                    Ok(_) | Err(broadcast::error::RecvError::Lagged(_)) => continue,
                    Err(broadcast::error::RecvError::Closed) => {
                        return Err(anyhow!("connection closed waiting for reply to {cmd:?}"))
                    }
                }
            }
        })
        .await
        .map_err(|_| {
            anyhow!(
                "no reply to {cmd:?} within {} s",
                COMMAND_REPLY_TIMEOUT.as_secs()
            )
        })?
    }

    /// One step of a startup sequence: send `cmd`, wait for its reply, and
    /// return its `rc`.
    ///
    /// A missing or non-zero reply is logged rather than fatal, because the
    /// sequences below are built to tolerate a command the firmware does not
    /// know. A failed write is fatal: the link is gone.
    async fn step(&self, cmd: &str) -> Result<Option<i64>> {
        match self.command(cmd).await {
            Ok(reply) => {
                let rc = reply.rc();
                if rc == Some(0) {
                    debug!("{cmd}: ok");
                } else {
                    warn!("{cmd}: rejected, {}", reply.raw);
                }
                Ok(rc)
            }
            Err(e) if self.link.connected() => {
                warn!("{cmd}: {e}");
                Ok(None)
            }
            Err(e) => Err(e),
        }
    }

    /// Sensor notifications received since connecting: growing while data
    /// flows. A headset that answers commands but sends nothing (on its
    /// charger, or left paused) shows here as a count that stands still.
    pub fn data_received(&self) -> u64 {
        self.received.load(std::sync::atomic::Ordering::Relaxed)
    }

    /// Whether more than `since` notifications have come within `wait`.
    async fn data_after(&self, since: u64, wait: Duration) -> bool {
        let step = Duration::from_millis(100);
        let mut waited = Duration::ZERO;
        while waited < wait {
            if self.data_received() > since {
                return true;
            }
            platform::sleep(step).await;
            waited += step;
        }
        self.data_received() > since
    }

    /// Switches to `preset` while connected: paused (`h`), the preset sent,
    /// resumed (`dc001`, or `d`), then waits up to [`DATA_WAIT`] for data to
    /// come again.
    ///
    /// Measured on a Muse S Athena (fw 3.1.19), switching p1045 → p1041 →
    /// p1033 → p1035 → p1041, each differing in its EEG or optical channels:
    /// every preset accepted and streaming its own channels at once, each
    /// command answered in about 30 ms, a switch taking 0.1 s. (Earlier
    /// measurements, of presets taking one switch late or refused, were of
    /// replies held back behind unread sensor data, since fixed: see the
    /// note on draining below.)
    ///
    /// **Keep draining the event receiver while this runs** (select on both):
    /// sensor data is only read as fast as the receiver is, so with the
    /// channel full nothing more is read and [`PresetSwitch::streaming`]
    /// says no data came, though it was there. Replies to the commands are
    /// read apart, and arrive either way.
    pub async fn set_preset(&self, preset: &str) -> Result<PresetSwitch> {
        self.pause().await?;
        let accepted = self.step(preset).await? == Some(0);
        self.resume().await?;
        let since = self.data_received();
        let streaming = self.data_after(since, DATA_WAIT).await;
        if !streaming {
            warn!("{preset}: no data after the switch");
        }
        Ok(PresetSwitch {
            accepted,
            streaming,
        })
    }

    /// Pause data streaming.
    ///
    /// Sends `h` to both Classic and Athena firmware.
    pub async fn pause(&self) -> Result<()> {
        self.step("h").await.map(drop)
    }

    /// Resume data streaming after a pause.
    ///
    /// On Athena, `dc001` first, and the Classic `d` only if that is refused —
    /// some Athena firmware answers `dc001` with `rc:69` and takes `d`
    /// instead. On Classic devices only `d` is sent.
    pub async fn resume(&self) -> Result<()> {
        if self.is_athena && self.step("dc001").await? == Some(0) {
            return Ok(());
        }
        self.step("d").await.map(drop)
    }

    /// Initialise the headset and begin streaming sensor data.
    ///
    /// # Classic startup sequence
    ///
    /// `h` → `s` → *preset* → `d`
    ///
    /// | `enable_ppg` | `enable_aux` | Preset |
    /// |---|---|---|
    /// | false | false | `p21` (4 EEG; AUX off) |
    /// | false | true  | `p50` (5 EEG and PPG) |
    /// | true  | either | `p50` (5 EEG and PPG) |
    ///
    /// The AUX channel streams only on `p50`, which also turns PPG on; the
    /// PPG characteristics are subscribed only with `enable_ppg`.
    ///
    /// # Athena startup sequence
    ///
    /// `v4` → `s` → `h` → *preset* → `dc001` (→ `d` if refused) → `L1` →
    /// **2 s wait**
    ///
    /// Each command but `L1`, which the headset never answers, waits for its
    /// reply before the next is sent — see [`MuseHandle::command`]. A refused
    /// or unanswered command is logged and the sequence carries on.
    ///
    /// Measured on a Muse S Athena (fw 3.1.19): replies in 30–100 ms, `dc001`
    /// accepted, and data flowing 0.4 s after connecting. `d` is refused with
    /// `rc:255` there, which is why it is only a fallback.
    ///
    /// | `enable_ppg` | Preset | Streams |
    /// |---|---|---|
    /// | true (default) | `p1041` | 8-channel EEG + 16-channel optical |
    /// | false | `p1045` | 8-channel EEG + 4-channel optical |
    ///
    /// [`MuseClientConfig::athena_preset`], when set, is sent instead.
    ///
    /// `enable_aux` has no effect here: Athena's eight channels already
    /// include the auxiliary inputs, which is what AUX selects on Classic.
    ///
    /// **Optical cannot be switched off on Athena.** Every preset tried
    /// carries it, so `enable_ppg: false` selects the narrowest mode rather
    /// than silence. Only the Classic presets (`p21`) have none, and they drop
    /// EEG to four channels.
    ///
    /// The whole table is measurement, not documentation — every preset
    /// it names, switched on a Muse S Athena (fw 3.1.11, and again on
    /// 3.1.19), counting the tags that arrived:
    ///
    /// | preset | EEG | optical | IMU | DRL/REF |
    /// |---|---|---|---|---|
    /// | `p1025`, `p1026`, `p1041`, `p1042` | 8ch | 16ch (`0x36`) | ✓ | ✓ |
    /// | `p1027`, `p1028`, `p1043`, `p1044` | 8ch | 8ch (`0x35`) | ✓ | ✓ |
    /// | `p1029`, `p102A`, `p1045`, `p1046` | 8ch | 4ch (`0x34`) | ✓ | ✓ |
    /// | `p1031`, `p1032` | 4ch | 16ch (`0x36`) | ✓ | ✓ |
    /// | `p1033`, `p1034` | 4ch | 8ch (`0x35`) | ✓ | ✓ |
    /// | `p1035`, `p1036` | 4ch | 4ch (`0x34`) | ✓ | ✓ |
    /// | `p1022` | 8ch | none | none | ✓ |
    /// | `p1023` | a trickle | none | none | none |
    /// | `p1024` | none | none | ✓ | none |
    /// | `p21` | 4ch | none | ✓ | ✓ |
    ///
    /// `p1021` is the preset the headset powers up in (`"ps":4129` in the
    /// status reply — the field is the preset in hex). What separates the
    /// pairs sharing a row is not visible in which tags arrive.
    ///
    /// Not this headset's: `p408C`, `p407C` and the Classic presets other than
    /// `p21` (`p10`–`p55` tried) get no reply at all, and the previous preset
    /// carries on — which is why [`MuseHandle::command`] reports a timeout
    /// rather than a refusal for them.
    ///
    /// Per-channel rate is the same across optical modes — 16 channels carry
    /// one sample per packet where 8 carry two — so the wider mode is more
    /// data rather than the same data rearranged. The previous default,
    /// `p1045`, asked for the *narrowest* optical mode of the three.
    ///
    /// The 2-second wait at the end is required by the Athena firmware before
    /// packets actually start flowing.
    pub async fn start(&self, enable_ppg: bool, enable_aux: bool) -> Result<()> {
        self.start_with(enable_ppg, enable_aux, true).await
    }

    /// [`MuseHandle::start`], with Athena's closing `L1` sent or not.
    ///
    /// `L1` is muse-jsx's, and the headset never answers it. Whether it is
    /// needed, and whether commands are still answered after it (preset
    /// switching relies on them), is what leaving it out measures.
    pub async fn start_with(
        &self,
        enable_ppg: bool,
        enable_aux: bool,
        send_l1: bool,
    ) -> Result<()> {
        let since = self.data_received();
        if self.is_athena {
            // Athena startup — the order of MuseAthenaClient.start() in
            // muse-jsx, with each command answered before the next is sent,
            // as it does.
            let answered = [
                self.step("v4").await?,
                self.step("s").await?,
                self.step("h").await?,
            ];
            // a headset that answers none of them is not listening: a
            // start that went on regardless claimed a stream there was not
            if answered.iter().all(Option::is_none) {
                return Err(anyhow!(
                    "the headset answered none of its start commands (v4, s, h)"
                ));
            }
            // The richest mode the device offers, rather than a fixed preset:
            // `p1041` carries sixteen optical channels where `p1045` carries
            // four, at the same per-channel rate.
            let preset = match &self.athena_preset {
                Some(preset) => {
                    if athena_preset_layout(preset).is_none() {
                        warn!("{preset}: not a preset with a known optical layout");
                    }
                    preset.as_str()
                }
                None if enable_ppg => ATHENA_DEFAULT_PRESET,
                None => "p1045",
            };
            self.step(preset).await?;
            // `dc001` starts data on Athena; some firmware (e.g. Muse S fw 3.x
            // on Athena_RevE) refuses it with rc:69 and takes the Classic `d`.
            // `resume` sends `d` only when `dc001` was refused.
            self.resume().await?;
            // The one command that goes unanswered (fw 3.1.19), so it is not
            // waited on.
            if send_l1 {
                self.send_command("L1").await?;
            }
            // Firmware needs ~2 s to settle before packets arrive; then
            // some must have (none: on its charger, or stuck)
            platform::sleep(Duration::from_millis(2100)).await;
            if !self.data_after(since, DATA_WAIT).await {
                return Err(anyhow!("the headset started but sends no data (on its charger, or stuck: turn it off and on)"));
            }
            Ok(())
        } else {
            // Classic startup
            self.pause().await?;
            // The 5th (AUX) channel only streams on `p50`; `p20` leaves it off.
            let preset = if enable_ppg || enable_aux {
                "p50"
            } else {
                "p21"
            };
            self.step("s").await?;
            self.step(preset).await?;
            self.resume().await?;
            Ok(())
        }
    }

    /// Request firmware / hardware info (`v1` command).
    pub async fn request_device_info(&self) -> Result<()> {
        self.send_command("v1").await
    }

    /// Check if the peripheral is still connected at the BLE adapter level.
    /// Useful for implementing a connection watchdog — poll this periodically
    /// to detect disconnects faster than waiting for the notification stream
    /// to close.
    pub async fn is_connected(&self) -> bool {
        self.link.connected()
    }

    /// Gracefully disconnect.
    pub async fn disconnect(&self) -> Result<()> {
        self.link.disconnect();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::{
        EEG_FREQUENCY, EEG_SAMPLES_PER_READING, PPG_FREQUENCY, PPG_SAMPLES_PER_READING,
    };

    fn reading_delta(samples_per_reading: usize, frequency: f64) -> f64 {
        1000.0 * (1.0 / frequency) * samples_per_reading as f64
    }

    fn assert_close(got: f64, expected: f64) {
        let tol = 1e-6_f64.max(expected.abs() * 1e-9);
        assert!(
            (got - expected).abs() <= tol,
            "f64 {got} != {expected} (tol {tol})"
        );
    }

    #[test]
    fn timestamp_first_packet_is_one_window_behind_now() {
        let mut t = TimestampTracker::new();
        let delta = reading_delta(EEG_SAMPLES_PER_READING, EEG_FREQUENCY);
        let before = now_ms();
        let ts = t.get(10, EEG_SAMPLES_PER_READING, EEG_FREQUENCY);
        let after = now_ms();
        assert!(
            ts >= before - delta - 1.0 && ts <= after - delta + 1.0,
            "first timestamp {ts} not in [{}, {}]",
            before - delta,
            after - delta
        );
        assert_eq!(delta, 46.875);
    }

    #[test]
    fn timestamp_duplicate_index_returns_the_anchor() {
        let mut t = TimestampTracker::new();
        let a = t.get(3, EEG_SAMPLES_PER_READING, EEG_FREQUENCY);
        let b = t.get(3, EEG_SAMPLES_PER_READING, EEG_FREQUENCY);
        assert_close(a, b);
    }

    #[test]
    fn timestamp_forward_progress_uses_index_delta() {
        let mut t = TimestampTracker::new();
        let delta = reading_delta(EEG_SAMPLES_PER_READING, EEG_FREQUENCY);
        let first = t.get(0, EEG_SAMPLES_PER_READING, EEG_FREQUENCY);
        let later = t.get(4, EEG_SAMPLES_PER_READING, EEG_FREQUENCY);
        assert_close(later, first + 4.0 * delta);
    }

    #[test]
    fn timestamp_late_packet_is_backdated_without_moving_the_anchor() {
        let mut t = TimestampTracker::new();
        let delta = reading_delta(EEG_SAMPLES_PER_READING, EEG_FREQUENCY);
        let first = t.get(10, EEG_SAMPLES_PER_READING, EEG_FREQUENCY);
        let late = t.get(8, EEG_SAMPLES_PER_READING, EEG_FREQUENCY);
        assert_close(late, first - 2.0 * delta);
        let next = t.get(11, EEG_SAMPLES_PER_READING, EEG_FREQUENCY);
        assert_close(next, first + delta);
    }

    #[test]
    fn timestamp_handles_16bit_wrap() {
        let mut t = TimestampTracker::new();
        let delta = reading_delta(PPG_SAMPLES_PER_READING, PPG_FREQUENCY);
        assert_eq!(delta, 93.75);
        let last = t.get(0xFFFF, PPG_SAMPLES_PER_READING, PPG_FREQUENCY);
        let wrapped = t.get(0, PPG_SAMPLES_PER_READING, PPG_FREQUENCY);
        assert_close(wrapped, last + delta);
    }

    #[test]
    fn timestamp_reset_reanchors_to_the_clock() {
        let mut t = TimestampTracker::new();
        let delta = reading_delta(EEG_SAMPLES_PER_READING, EEG_FREQUENCY);
        let first = t.get(0, EEG_SAMPLES_PER_READING, EEG_FREQUENCY);
        let _ = t.get(20, EEG_SAMPLES_PER_READING, EEG_FREQUENCY);
        t.reset();
        let after = t.get(0, EEG_SAMPLES_PER_READING, EEG_FREQUENCY);
        assert!(
            (after - first).abs() < 5.0 * delta,
            "reset timestamp {after} drifted too far from first {first}"
        );
        let continued = first + 20.0 * delta;
        assert!(
            (after - continued).abs() > 10.0 * delta,
            "reset appeared to keep the old anchor"
        );
    }

    #[test]
    fn client_config_defaults() {
        let cfg = MuseClientConfig::default();
        assert!(!cfg.enable_aux);
        assert!(!cfg.enable_ppg);
        assert_eq!(cfg.athena_preset, None);
        assert_eq!(cfg.scan_timeout_secs, 15);
        assert_eq!(cfg.name_prefix, "Muse");
        let _ = MuseClient::new(cfg);
    }

    // ── Against a headset in memory (`crate::ble::fake`) ─────────────────────
    //
    // The clock is paused (`start_paused`), so the connect deadline, the start
    // sequence's two-second wait and `DATA_WAIT` pass as soon as nothing else
    // is runnable.

    use crate::ble::fake::{Connect, Script};

    /// The recorded Athena traffic `tests/athena.rs` decodes (fw 3.1.19, p1041).
    fn athena_fixture() -> Vec<Vec<u8>> {
        include_str!("../tests/fixtures/athena_fw3.1.19_p1041.hex")
            .lines()
            .filter(|l| !l.trim().is_empty())
            .map(|l| {
                (0..l.trim().len())
                    .step_by(2)
                    .map(|i| u8::from_str_radix(&l.trim()[i..i + 2], 16).unwrap())
                    .collect()
            })
            .collect()
    }

    /// One Classic EEG notification: a 16-bit index, then 12 × 12-bit samples.
    fn classic_eeg(index: u16) -> Vec<u8> {
        let mut value = index.to_be_bytes().to_vec();
        value.extend([0x80, 0x08, 0x00].repeat(6));
        value
    }

    fn headset(script: Script) -> (MuseDevice, ble::Device) {
        let fake = ble::Device::new(script);
        let device = MuseDevice {
            name: "Muse-FAKE".into(),
            id: fake.id(),
            device: fake.clone(),
        };
        (device, fake)
    }

    fn client(config: MuseClientConfig) -> MuseClient {
        MuseClient::new(config)
    }

    /// Events until the channel is quiet for a second (of paused time).
    async fn drain(rx: &mut mpsc::Receiver<MuseEvent>) -> Vec<MuseEvent> {
        let mut events = vec![];
        while let Ok(Some(event)) = platform::timeout(Duration::from_secs(1), rx.recv()).await {
            events.push(event);
        }
        events
    }

    #[tokio::test(start_paused = true)]
    async fn connect_timeout_withdraws_the_pending_connection() {
        let (device, fake) = headset(Script {
            connect: Connect::Hang,
            ..Script::athena(vec![])
        });
        let error = client(MuseClientConfig::default())
            .connect_to(device)
            .await
            .err()
            .expect("a connection that never completes must time out");
        assert!(format!("{error:#}").contains("timed out"), "{error:#}");
        assert_eq!(fake.connect_calls(), 1, "a timeout is not retried");
        assert_eq!(
            fake.disconnect_calls(),
            1,
            "the pending connect is withdrawn"
        );
    }

    #[tokio::test(start_paused = true)]
    async fn refused_connect_is_retried_up_to_connect_attempts() {
        let (device, fake) = headset(Script {
            connect: Connect::Refuse(2),
            ..Script::athena(vec![])
        });
        client(MuseClientConfig::default())
            .connect_to(device)
            .await
            .expect("the third attempt connects");
        assert_eq!(fake.connect_calls(), 3);

        let (device, fake) = headset(Script {
            connect: Connect::Refuse(5),
            ..Script::athena(vec![])
        });
        let error = client(MuseClientConfig::default())
            .connect_to(device)
            .await
            .err()
            .expect("refused every time");
        assert!(
            format!("{error:#}").contains("after 3 attempt(s)"),
            "{error:#}"
        );
        assert_eq!(fake.connect_calls(), 3);
    }

    #[tokio::test(start_paused = true)]
    async fn athena_start_sends_its_sequence_and_streams_optics() {
        let (device, fake) = headset(Script::athena(athena_fixture()));
        let (mut rx, handle) = client(MuseClientConfig::default())
            .connect_to(device)
            .await
            .unwrap();
        assert!(handle.is_athena);
        handle.start(true, false).await.unwrap();
        assert_eq!(fake.written(), ["v4", "s", "h", "p1041", "dc001", "L1"]);

        let events = drain(&mut rx).await;
        assert!(matches!(events[0], MuseEvent::Connected(ref n) if n == "Muse-FAKE"));
        let optics = events
            .iter()
            .filter(|e| matches!(e, MuseEvent::Optics(_)))
            .count();
        let eeg = events
            .iter()
            .filter(|e| matches!(e, MuseEvent::Eeg(_)))
            .count();
        assert!(optics > 0 && eeg > 0, "optics {optics}, eeg {eeg}");
        assert!(!events.iter().any(|e| matches!(e, MuseEvent::Ppg(_))));
        assert!(handle.data_received() > 0);
    }

    #[tokio::test(start_paused = true)]
    async fn athena_preset_follows_enable_ppg_and_the_config() {
        for (config, enable_ppg, preset) in [
            (MuseClientConfig::default(), false, "p1045"),
            (
                MuseClientConfig {
                    athena_preset: Some("p1044".into()),
                    ..Default::default()
                },
                true,
                "p1044",
            ),
        ] {
            let (device, fake) = headset(Script::athena(athena_fixture()));
            let (_rx, handle) = client(config).connect_to(device).await.unwrap();
            handle.start(enable_ppg, false).await.unwrap();
            assert_eq!(fake.written()[3], preset);
        }
    }

    #[tokio::test(start_paused = true)]
    async fn athena_resume_falls_back_to_d_when_dc001_is_refused() {
        let (device, fake) = headset(Script {
            refused: vec!["dc001"],
            ..Script::athena(athena_fixture())
        });
        let (_rx, handle) = client(MuseClientConfig::default())
            .connect_to(device)
            .await
            .unwrap();
        handle.start(true, false).await.unwrap();
        assert_eq!(
            fake.written(),
            ["v4", "s", "h", "p1041", "dc001", "d", "L1"]
        );
    }

    #[tokio::test(start_paused = true)]
    async fn start_fails_when_no_data_comes() {
        let (device, _fake) = headset(Script::athena(vec![]));
        let (_rx, handle) = client(MuseClientConfig::default())
            .connect_to(device)
            .await
            .unwrap();
        let error = handle.start(true, false).await.expect_err("no data");
        assert!(error.to_string().contains("sends no data"), "{error}");
    }

    #[tokio::test(start_paused = true)]
    async fn classic_aux_starts_on_p50_and_streams_five_channels() {
        let data = EEG_CHARACTERISTICS
            .iter()
            .map(|&uuid| (uuid, classic_eeg(7)))
            .collect();
        let (device, fake) = headset(Script::classic(data));
        let (mut rx, handle) = client(MuseClientConfig {
            enable_aux: true,
            ..Default::default()
        })
        .connect_to(device)
        .await
        .unwrap();
        assert!(!handle.is_athena);
        handle.start(false, true).await.unwrap();
        assert_eq!(fake.written(), ["h", "s", "p50", "d"]);

        let electrodes: std::collections::BTreeSet<usize> = drain(&mut rx)
            .await
            .into_iter()
            .filter_map(|e| match e {
                MuseEvent::Eeg(r) => Some(r.electrode),
                _ => None,
            })
            .collect();
        assert_eq!(electrodes, (0..5).collect());
    }

    #[tokio::test(start_paused = true)]
    async fn set_preset_reports_a_refusal() {
        let (device, _fake) = headset(Script {
            refused: vec!["p9999"],
            ..Script::athena(athena_fixture())
        });
        let (mut rx, handle) = client(MuseClientConfig::default())
            .connect_to(device)
            .await
            .unwrap();
        // Drained throughout, as `set_preset` asks: with the channel full,
        // nothing more is read, and a switch looks like one that brought no
        // data.
        tokio::spawn(async move { while rx.recv().await.is_some() {} });
        handle.start(true, false).await.unwrap();
        let switch = handle.set_preset("p9999").await.unwrap();
        assert!(!switch.accepted);
        let switch = handle.set_preset("p1044").await.unwrap();
        assert!(switch.accepted && switch.streaming);
    }

    #[tokio::test(start_paused = true)]
    async fn a_headset_going_away_is_reported() {
        let (device, fake) = headset(Script::athena(athena_fixture()));
        let (mut rx, handle) = client(MuseClientConfig::default())
            .connect_to(device)
            .await
            .unwrap();
        handle.start(true, false).await.unwrap();
        fake.power_off();
        let events = drain(&mut rx).await;
        assert!(events.iter().any(|e| matches!(e, MuseEvent::Disconnected)));
        assert!(!handle.is_connected().await);
    }
}
