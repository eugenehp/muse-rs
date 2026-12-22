//! A headset in memory: the Bluetooth layer this crate's unit tests build
//! against, in place of a `webbluetooth` version.
//!
//! It answers what a Muse answers — the vendor service, its characteristics,
//! a `{"rc":…}` reply to each command, in length-prefixed fragments as the
//! control characteristic sends them — and streams what its [`Script`] gives
//! it each time it is resumed (`dc001`, or `d`), 50 ms after the reply. Everything written to it is
//! recorded, so a test can check the sequence the client sent.
//!
//! There is no adapter: [`scan`], [`request_first`], [`adopt`] find nothing.
//! Tests make a [`Device`] from a [`Script`] and hand it to
//! [`crate::muse_client::MuseClient::connect_to`].

use std::sync::{Arc, Mutex};
use std::task::Poll;
use std::time::Duration;

use anyhow::{anyhow, bail, Result};
use tokio::sync::mpsc::{unbounded_channel, UnboundedReceiver, UnboundedSender};
use uuid::Uuid;

use super::Found;
use crate::protocol::{
    ACCELEROMETER_CHARACTERISTIC, ATHENA_SENSOR_CHARACTERISTIC, CONTROL_CHARACTERISTIC,
    EEG_CHARACTERISTICS, GYROSCOPE_CHARACTERISTIC, MUSE_SERVICE_UUID, PPG_CHARACTERISTICS,
    TELEMETRY_CHARACTERISTIC,
};

// ── What the headset does ─────────────────────────────────────────────────────

/// How a connection attempt goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Connect {
    /// Connects at once.
    Accept,
    /// Refuses the first `n` attempts, then connects.
    Refuse(u32),
    /// Never completes: out of range, or a stack that is stuck.
    Hang,
}

/// The headset's behaviour.
#[derive(Clone, Debug)]
pub(crate) struct Script {
    /// Athena (one multiplexed sensor characteristic) or Classic.
    pub athena: bool,
    pub connect: Connect,
    /// Commands answered with `rc:69`, as a headset answers one it lacks.
    pub refused: Vec<&'static str>,
    /// Commands not answered at all (`L1` never is).
    pub silent: Vec<&'static str>,
    /// Notifications sent each time it is resumed, characteristic by value.
    pub data: Vec<(Uuid, Vec<u8>)>,
}

impl Script {
    pub fn athena(data: Vec<Vec<u8>>) -> Self {
        Self {
            athena: true,
            connect: Connect::Accept,
            refused: vec![],
            silent: vec![],
            data: data
                .into_iter()
                .map(|value| (ATHENA_SENSOR_CHARACTERISTIC, value))
                .collect(),
        }
    }

    pub fn classic(data: Vec<(Uuid, Vec<u8>)>) -> Self {
        Self {
            athena: false,
            connect: Connect::Accept,
            refused: vec![],
            silent: vec![],
            data,
        }
    }

    fn characteristics(&self) -> Vec<Uuid> {
        let mut uuids = vec![CONTROL_CHARACTERISTIC];
        if self.athena {
            uuids.push(ATHENA_SENSOR_CHARACTERISTIC);
        } else {
            uuids.extend([
                TELEMETRY_CHARACTERISTIC,
                ACCELEROMETER_CHARACTERISTIC,
                GYROSCOPE_CHARACTERISTIC,
            ]);
            uuids.extend(EEG_CHARACTERISTICS);
            uuids.extend(PPG_CHARACTERISTICS);
        }
        uuids
    }
}

/// A subscription: values for one characteristic, tagged with its UUID.
type Subscriber = (Uuid, UnboundedSender<(Uuid, Vec<u8>)>);

#[derive(Default)]
struct State {
    connected: bool,
    connect_calls: u32,
    disconnect_calls: u32,
    written: Vec<String>,
    subscribers: Vec<Subscriber>,
    watchers: Vec<UnboundedSender<()>>,
}

impl State {
    fn notify(&mut self, uuid: Uuid, value: &[u8]) {
        self.subscribers
            .retain(|(u, tx)| *u != uuid || tx.send((uuid, value.to_vec())).is_ok());
    }

    /// The link drops: every stream ends and every watcher hears of it.
    fn drop_link(&mut self) {
        self.connected = false;
        self.subscribers.clear();
        for watcher in self.watchers.drain(..) {
            let _ = watcher.send(());
        }
    }
}

// ── Adapter: none ─────────────────────────────────────────────────────────────

pub(crate) async fn ready() -> Result<()> {
    Ok(())
}

pub(crate) async fn scan(_prefix: &str, _window: Duration, _service: Uuid) -> Result<Vec<Found>> {
    Ok(vec![])
}

pub(crate) async fn request_first(
    _prefix: &str,
    _service: Uuid,
    _timeout: Duration,
) -> Result<Device> {
    bail!("fake: no adapter to request a device from")
}

pub(crate) async fn adopt(id: &str, _service: Uuid) -> Result<Device> {
    bail!("fake: no device {id}")
}

pub(crate) async fn restored() -> Vec<Device> {
    vec![]
}

pub(crate) fn enable_restoration(_identifier: &str, _service: Uuid) -> Result<bool> {
    Ok(false)
}

// ── Device and GATT ───────────────────────────────────────────────────────────

#[derive(Clone)]
pub(crate) struct Device {
    script: Arc<Script>,
    state: Arc<Mutex<State>>,
}

impl std::fmt::Debug for Device {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("fake::Device")
            .field("athena", &self.script.athena)
            .finish()
    }
}

impl Device {
    pub fn new(script: Script) -> Self {
        Self {
            script: Arc::new(script),
            state: Arc::default(),
        }
    }

    // What a test inspects.

    /// Every command written, in order, without its framing.
    pub fn written(&self) -> Vec<String> {
        self.state.lock().unwrap().written.clone()
    }

    pub fn connect_calls(&self) -> u32 {
        self.state.lock().unwrap().connect_calls
    }

    pub fn disconnect_calls(&self) -> u32 {
        self.state.lock().unwrap().disconnect_calls
    }

    /// The headset goes away on its own: turned off, out of range.
    pub fn power_off(&self) {
        self.state.lock().unwrap().drop_link();
    }

    // The contract.

    pub fn id(&self) -> String {
        "00:55:DA:00:00:01".into()
    }

    pub fn name(&self) -> Option<String> {
        Some("Muse-FAKE".into())
    }

    pub fn connected(&self) -> bool {
        self.state.lock().unwrap().connected
    }

    pub fn disconnect(&self) {
        let mut state = self.state.lock().unwrap();
        state.disconnect_calls += 1;
        state.drop_link();
    }

    pub async fn connect(&self) -> Result<()> {
        let attempt = {
            let mut state = self.state.lock().unwrap();
            state.connect_calls += 1;
            state.connect_calls
        };
        match self.script.connect {
            Connect::Refuse(n) if attempt <= n => bail!("fake: connection refused"),
            Connect::Hang => std::future::pending::<Result<()>>().await,
            Connect::Accept | Connect::Refuse(_) => {
                self.state.lock().unwrap().connected = true;
                Ok(())
            }
        }
    }

    pub fn link(&self) -> Link {
        Link(self.clone())
    }

    pub fn disconnects(&self) -> Disconnects {
        let (tx, rx) = unbounded_channel();
        self.state.lock().unwrap().watchers.push(tx);
        Disconnects(rx)
    }

    /// What the headset does with a command written to it.
    fn command(&self, frame: &[u8]) -> Result<()> {
        let mut state = self.state.lock().unwrap();
        if !state.connected {
            bail!("fake: not connected");
        }
        let cmd = String::from_utf8_lossy(frame.get(1..).unwrap_or_default())
            .trim_end_matches('\n')
            .to_owned();
        state.written.push(cmd.clone());

        if cmd == "L1" || self.script.silent.contains(&cmd.as_str()) {
            return Ok(());
        }
        let rc = if self.script.refused.contains(&cmd.as_str()) {
            69
        } else {
            0
        };
        // As the control characteristic sends it: at most 19 bytes a
        // notification, each prefixed with its length.
        let reply = format!(r#"{{"rc":{rc}}}"#);
        for chunk in reply.as_bytes().chunks(19) {
            let mut fragment = vec![chunk.len() as u8];
            fragment.extend_from_slice(chunk);
            state.notify(CONTROL_CHARACTERISTIC, &fragment);
        }
        if rc == 0 && (cmd == "dc001" || cmd == "d") && !self.script.data.is_empty() {
            // A little after the reply, as a headset's first packets are.
            let (script, state) = (self.script.clone(), self.state.clone());
            tokio::spawn(async move {
                tokio::time::sleep(Duration::from_millis(50)).await;
                let mut state = state.lock().unwrap();
                for (uuid, value) in &script.data {
                    state.notify(*uuid, value);
                }
            });
        }
        Ok(())
    }
}

pub(crate) struct Link(Device);

impl Link {
    pub fn connected(&self) -> bool {
        self.0.connected()
    }

    pub fn disconnect(&self) {
        self.0.disconnect();
    }

    pub async fn primary_service(&self, uuid: Uuid) -> Result<Service> {
        if !self.0.connected() {
            bail!("fake: not connected");
        }
        if uuid != MUSE_SERVICE_UUID {
            bail!("fake: no service {uuid}");
        }
        Ok(Service(self.0.clone()))
    }
}

pub(crate) struct Service(Device);

impl Service {
    pub async fn characteristics(&self) -> Result<Vec<Char>> {
        Ok(self
            .0
            .script
            .characteristics()
            .into_iter()
            .map(|uuid| Char {
                device: self.0.clone(),
                uuid,
            })
            .collect())
    }
}

#[derive(Clone)]
pub(crate) struct Char {
    device: Device,
    uuid: Uuid,
}

impl Char {
    pub fn uuid(&self) -> Uuid {
        self.uuid
    }

    pub async fn notifications(&self) -> Result<Notifications> {
        let (tx, rx) = unbounded_channel();
        self.device
            .state
            .lock()
            .unwrap()
            .subscribers
            .push((self.uuid, tx));
        Ok(Notifications(vec![rx]))
    }

    pub async fn write_without_response(&self, value: &[u8]) -> Result<()> {
        if self.uuid != CONTROL_CHARACTERISTIC {
            return Err(anyhow!("fake: {} is not writable", self.uuid));
        }
        self.device.command(value)
    }
}

/// Several channels read as one, in the order they are ready; ends when all
/// have.
pub(crate) struct Notifications(Vec<UnboundedReceiver<(Uuid, Vec<u8>)>>);

impl Notifications {
    pub async fn next(&mut self) -> Option<(Uuid, Vec<u8>)> {
        std::future::poll_fn(|cx| {
            let mut i = 0;
            while i < self.0.len() {
                match self.0[i].poll_recv(cx) {
                    Poll::Ready(Some(item)) => return Poll::Ready(Some(item)),
                    Poll::Ready(None) => {
                        self.0.swap_remove(i);
                    }
                    Poll::Pending => i += 1,
                }
            }
            if self.0.is_empty() {
                Poll::Ready(None)
            } else {
                Poll::Pending
            }
        })
        .await
    }

    pub fn merge(streams: Vec<Notifications>) -> Notifications {
        Notifications(streams.into_iter().flat_map(|s| s.0).collect())
    }
}

pub(crate) struct Disconnects(UnboundedReceiver<()>);

impl Disconnects {
    pub async fn next(&mut self) -> Option<()> {
        self.0.recv().await
    }
}
