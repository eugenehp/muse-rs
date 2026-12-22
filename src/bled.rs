//! Muse S, Muse 2 and Muse 2016 through a Silicon Labs BLED112 dongle (board
//! ids 21, 22 and 42).
//!
//! The dongle is a serial port speaking BGAPI (see [`crate::bgapi`]); no
//! system Bluetooth stack is involved. [`MuseBled::prepare`] resets the
//! dongle, scans for the headset (named exactly
//! [`MuseBledConfig::serial_number`], or else anything containing `Muse`),
//! connects, finds the classic Muse characteristics, enables notifications
//! and selects the preset; [`MuseBled::start_stream`] sends `d` and returns
//! three presets as [`MuseBledRow`]s:
//!
//! - [`MuseBledRow::Eeg`] — 256 Hz, twelve rows per round of TP9, AF7, AF8,
//!   TP10 and right-AUX notifications, timestamps spread evenly between
//!   rounds;
//! - [`MuseBledRow::Imu`] — accelerometer and gyroscope, three rows per gyro
//!   notification;
//! - [`MuseBledRow::Ppg`] — Muse 2 and S only, six rows per round.
//!
//! The first round of each is dropped, having no earlier one to time from.
//! This is for machines whose Bluetooth cannot reach a Muse; otherwise use
//! [`crate::muse_client`].

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, SyncSender};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

use crate::bgapi::{uuid_string, BledError, Options, Profile, Session};

const MUSE_SERVICE_UUID: u16 = 0xFE8D;
const STREAM_TOGGLE: &str = "273e0001-4c4d-454d-96be-f03bac821358";
const MUSE_GYRO_SCALE_FACTOR: f64 = 0.007476;

/// Which Muse.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MuseBledModel {
    /// Muse 2016 (board id 42): no PPG.
    Muse2016,
    /// Muse 2 (board id 22).
    Muse2,
    /// Muse S (board id 21).
    MuseS,
}

impl MuseBledModel {
    /// The board id.
    pub fn board_id(self) -> i32 {
        match self {
            Self::MuseS => 21,
            Self::Muse2 => 22,
            Self::Muse2016 => 42,
        }
    }

    /// The model for a board id.
    pub fn from_board_id(id: i32) -> Option<Self> {
        match id {
            21 => Some(Self::MuseS),
            22 => Some(Self::Muse2),
            42 => Some(Self::Muse2016),
            _ => None,
        }
    }

    fn has_ppg(self) -> bool {
        self != Self::Muse2016
    }
}

/// Is `preset` one this model takes?
pub fn is_valid_preset(model: MuseBledModel, preset: &str) -> bool {
    match preset {
        "p20" | "p21" => true,
        "p50" | "p51" => model != MuseBledModel::Muse2016,
        "p60" | "p61" => model == MuseBledModel::MuseS,
        _ => false,
    }
}

/// The preset option string: empty (`p21`), a bare preset
/// (`p50`), or `preset=p50` options separated by `;`.
pub fn parse_preset(model: MuseBledModel, other_info: &str) -> Result<String, String> {
    let trimmed = other_info.trim();
    if trimmed.is_empty() {
        return Ok("p21".into());
    }
    if !trimmed.contains('=') && !trimmed.contains(';') {
        let p = trimmed.to_lowercase();
        return if is_valid_preset(model, &p) { Ok(p) } else { Err(format!("invalid Muse preset: {trimmed}")) };
    }
    let mut preset = None;
    for token in trimmed.split(';').map(str::trim).filter(|t| !t.is_empty()) {
        let mut kv = token.split('=');
        let (Some(k), Some(v), None) = (kv.next(), kv.next(), kv.next()) else {
            return Err(format!("invalid Muse other_info option: {token}. Expected key=value"));
        };
        let (k, v) = (k.trim().to_lowercase(), v.trim());
        if k.is_empty() || v.is_empty() {
            return Err(format!("invalid Muse other_info option: {token}. Empty key or value"));
        }
        if k != "preset" {
            return Err(format!("unknown Muse other_info option: {k}"));
        }
        let v = v.to_lowercase();
        if !is_valid_preset(model, &v) {
            return Err(format!("invalid Muse preset: {v}"));
        }
        preset = Some(v);
    }
    preset.ok_or_else(|| "empty Muse other_info".into())
}

/// How to reach the headset.
#[derive(Debug, Clone)]
pub struct MuseBledConfig {
    /// The dongle's serial port (`COM3`, `/dev/ttyACM0`, …).
    pub serial_port: String,
    /// Which Muse.
    pub model: MuseBledModel,
    /// The headset's exact advertised name; empty takes any `Muse`.
    pub serial_number: String,
    /// The preset option string (`p21` when empty; see [`parse_preset`]).
    pub other_info: String,
    /// How long each step waits (0 means 5 s).
    pub timeout_secs: u64,
}

/// One row of one of the three presets.
#[derive(Debug, Clone, PartialEq)]
pub enum MuseBledRow {
    /// The default preset.
    Eeg {
        /// The last notification's 16-bit counter.
        package_num: u16,
        /// TP9, AF7, AF8, TP10 in µV.
        eeg: [f64; 4],
        /// Right AUX in µV.
        right_aux: f64,
        /// Seconds since the Unix epoch.
        timestamp: f64,
    },
    /// The auxiliary preset.
    Imu {
        /// The gyroscope notification's counter.
        package_num: u16,
        /// g.
        accel: [f64; 3],
        /// °/s.
        gyro: [f64; 3],
        /// Seconds since the Unix epoch.
        timestamp: f64,
    },
    /// The ancillary preset (Muse 2 / S).
    Ppg {
        /// The last PPG notification's counter.
        package_num: u16,
        /// PPG 0, 1, 2 (raw 24-bit).
        ppg: [f64; 3],
        /// Seconds since the Unix epoch.
        timestamp: f64,
    },
}

/// What this driver fails with.
#[derive(Debug)]
pub enum MuseBledError {
    /// The dongle.
    Bled(BledError),
    /// A bad argument.
    InvalidArguments(String),
    /// Not prepared, or already / not streaming.
    State(&'static str),
    /// No data within the timeout.
    SyncTimeout,
}

impl std::fmt::Display for MuseBledError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Bled(e) => e.fmt(f),
            Self::InvalidArguments(m) => f.write_str(m),
            Self::State(m) => f.write_str(m),
            Self::SyncTimeout => f.write_str("no data received in time"),
        }
    }
}

impl std::error::Error for MuseBledError {}

impl From<BledError> for MuseBledError {
    fn from(e: BledError) -> Self {
        Self::Bled(e)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Char {
    Tp9,
    Af7,
    Af8,
    Tp10,
    RightAux,
    Accel,
    Gyro,
    Ppg(usize),
}

fn char_for(uuid: &str) -> Option<Char> {
    let id = uuid.strip_prefix("273e00")?.strip_suffix("-4c4d-454d-96be-f03bac821358")?;
    Some(match id {
        "03" => Char::Tp9,
        "04" => Char::Af7,
        "05" => Char::Af8,
        "06" => Char::Tp10,
        "07" => Char::RightAux,
        "0a" => Char::Accel,
        "09" => Char::Gyro,
        "0f" => Char::Ppg(0),
        "10" => Char::Ppg(1),
        "11" => Char::Ppg(2),
        _ => return None,
    })
}

fn be16(b: &[u8]) -> f64 {
    f64::from(i16::from_be_bytes([b[0], b[1]]))
}

fn be24(b: &[u8]) -> f64 {
    let v = (i32::from(b[0]) << 16) | (i32::from(b[1]) << 8) | i32::from(b[2]);
    f64::from(if v & 0x80_0000 != 0 { v | !0xFF_FFFF } else { v })
}

/// The Muse half of the BGAPI session.
struct MuseProfile {
    model: MuseBledModel,
    serial_number: String,
    control: u16,
    chars: BTreeMap<u16, Char>,
    eeg: [[f64; 5]; 12],
    eeg_num: u16,
    new_eeg: [bool; 5],
    accel: [[f64; 3]; 3],
    ppg: [[f64; 3]; 6],
    ppg_num: u16,
    new_ppg: [bool; 3],
    last_fifth: f64,
    last_eeg: f64,
    last_aux: f64,
    last_ppg: f64,
    rows: Vec<MuseBledRow>,
}

impl MuseProfile {
    fn new(model: MuseBledModel, serial_number: String) -> Self {
        Self {
            model,
            serial_number,
            control: 0,
            chars: BTreeMap::new(),
            eeg: [[0.0; 5]; 12],
            eeg_num: 0,
            new_eeg: [false; 5],
            accel: [[0.0; 3]; 3],
            ppg: [[0.0; 3]; 6],
            ppg_num: 0,
            new_ppg: [false; 3],
            last_fifth: -1.0,
            last_eeg: -1.0,
            last_aux: -1.0,
            last_ppg: -1.0,
            rows: Vec::new(),
        }
    }

    fn reset_times(&mut self) {
        self.last_fifth = -1.0;
        self.last_eeg = -1.0;
        self.last_aux = -1.0;
        self.last_ppg = -1.0;
    }
}

impl Profile for MuseProfile {
    fn scan(&mut self, _sender: [u8; 6], _target: Option<[u8; 6]>, name: Option<&str>, _data: &[u8]) -> bool {
        let Some(name) = name else { return false };
        if self.serial_number.is_empty() {
            name.contains("Muse")
        } else {
            name == self.serial_number
        }
    }

    fn is_service(&self, uuid: &[u8]) -> bool {
        uuid.len() >= 2 && u16::from_le_bytes([uuid[0], uuid[1]]) == MUSE_SERVICE_UUID
    }

    fn characteristic(&mut self, handle: u16, uuid: &[u8]) {
        let s = uuid_string(uuid);
        if s == STREAM_TOGGLE {
            self.control = handle;
        }
        if let Some(c) = char_for(&s) {
            self.chars.insert(handle, c);
        }
    }

    fn discovered(&self, ccids: usize) -> bool {
        // Exactly this many characteristics, at least this many CCCDs.
        let (chars, ccids_needed) = if self.model.has_ppg() { (10, 14) } else { (6, 10) };
        self.chars.len() == chars && ccids >= ccids_needed
    }

    fn value(&mut self, handle: u16, d: &[u8], now: f64) {
        if d.len() != 20 {
            return;
        }
        let Some(&c) = self.chars.get(&handle) else { return };
        let package_num = u16::from(d[0]) * 256 + u16::from(d[1]);
        match c {
            Char::Accel => {
                for (i, a) in self.accel.iter_mut().enumerate() {
                    for (k, v) in a.iter_mut().enumerate() {
                        *v = be16(&d[2 + i * 6 + k * 2..]) / 16384.0;
                    }
                }
            }
            Char::Gyro => {
                let gyro: Vec<[f64; 3]> = (0..3)
                    .map(|i| std::array::from_fn(|k| be16(&d[2 + i * 6 + k * 2..]) * MUSE_GYRO_SCALE_FACTOR))
                    .collect();
                if self.last_aux > 0.0 {
                    let step = (now - self.last_aux) / 3.0;
                    for (i, g) in gyro.iter().enumerate() {
                        self.rows.push(MuseBledRow::Imu {
                            package_num,
                            accel: self.accel[i],
                            gyro: *g,
                            timestamp: self.last_aux + step * (i + 1) as f64,
                        });
                    }
                }
                self.last_aux = now;
            }
            Char::Ppg(ch) => {
                if !self.model.has_ppg() {
                    return;
                }
                self.new_ppg[ch] = true;
                self.ppg_num = package_num;
                for (i, row) in self.ppg.iter_mut().enumerate() {
                    row[ch] = be24(&d[2 + i * 3..]);
                }
                // The device streams only 2 of the 3 PPG channels.
                if self.new_ppg.iter().filter(|b| **b).count() == 2 {
                    if self.last_ppg > 0.0 {
                        let step = (now - self.last_ppg) / 6.0;
                        for (i, p) in self.ppg.iter().enumerate() {
                            self.rows.push(MuseBledRow::Ppg {
                                package_num: self.ppg_num,
                                ppg: *p,
                                timestamp: self.last_ppg + step * (i + 1) as f64,
                            });
                        }
                    }
                    self.last_ppg = now;
                    self.new_ppg = [false; 3];
                }
            }
            eeg => {
                let pos = match eeg {
                    Char::Tp9 => 0,
                    Char::Af7 => 1,
                    Char::Af8 => 2,
                    Char::Tp10 => 3,
                    _ => {
                        self.last_fifth = now;
                        4
                    }
                };
                self.new_eeg[pos] = true;
                self.eeg_num = package_num;
                for (k, i) in (2..20).step_by(3).enumerate() {
                    let v1 = f64::from(u16::from(d[i]) << 4 | u16::from(d[i + 1]) >> 4);
                    let v2 = f64::from((u16::from(d[i + 1]) & 0xF) << 8 | u16::from(d[i + 2]));
                    self.eeg[2 * k][pos] = (v1 - 2048.0) * 125.0 / 256.0;
                    self.eeg[2 * k + 1][pos] = (v2 - 2048.0) * 125.0 / 256.0;
                }
                let n = self.new_eeg.iter().filter(|b| **b).count();
                if n == 5 || (n == 4 && now - self.last_fifth > 1.0) {
                    if self.last_eeg > 0.0 {
                        let step = (now - self.last_eeg) / 12.0;
                        for (i, r) in self.eeg.iter().enumerate() {
                            self.rows.push(MuseBledRow::Eeg {
                                package_num: self.eeg_num,
                                eeg: [r[0], r[1], r[2], r[3]],
                                right_aux: r[4],
                                timestamp: self.last_eeg + step * (i + 1) as f64,
                            });
                        }
                    }
                    self.last_eeg = now;
                    self.new_eeg = [false; 5];
                }
            }
        }
    }
}

/// `config_device`: the command, length-prefixed and newline-terminated.
pub fn frame_command(config: &str) -> Vec<u8> {
    let mut v = vec![config.len() as u8 + 1];
    v.extend_from_slice(config.as_bytes());
    v.push(b'\n');
    v
}

type Shared = Arc<Mutex<Session<MuseProfile>>>;

#[derive(Default)]
struct FirstData {
    got: Mutex<bool>,
    cv: Condvar,
}

/// A Muse through a BLED112 dongle.
pub struct MuseBled {
    config: MuseBledConfig,
    preset: String,
    session: Option<Shared>,
    streaming: bool,
    keep_alive: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl MuseBled {
    /// A driver for `config`; nothing is opened until [`prepare`](Self::prepare).
    pub fn new(config: MuseBledConfig) -> Self {
        Self { config, preset: "p21".into(), session: None, streaming: false, keep_alive: Arc::new(AtomicBool::new(false)), thread: None }
    }

    fn timeout(&self) -> Duration {
        Duration::from_secs(if self.config.timeout_secs == 0 { 5 } else { self.config.timeout_secs })
    }

    fn session(&self) -> Result<&Shared, MuseBledError> {
        self.session.as_ref().ok_or(MuseBledError::State("board is not prepared"))
    }

    /// Whether [`prepare`](Self::prepare) has connected.
    pub fn is_prepared(&self) -> bool {
        self.session.is_some()
    }

    /// The preset in use.
    pub fn preset(&self) -> &str {
        &self.preset
    }

    /// Finds, connects and configures the headset.
    pub fn prepare(&mut self) -> Result<(), MuseBledError> {
        if self.session.is_some() {
            return Ok(());
        }
        log::info!(
            "Muse over a BLED112 dongle (board id {})",
            self.config.model.board_id()
        );
        if self.config.serial_port.is_empty() {
            return Err(MuseBledError::InvalidArguments("the BLED112 serial port is required".into()));
        }
        self.preset = parse_preset(self.config.model, &self.config.other_info).map_err(MuseBledError::InvalidArguments)?;
        let options = Options {
            address_type: 0,
            reset_delay: Duration::from_millis(1000),
            reset_settle: Duration::from_millis(100),
        };
        let profile = MuseProfile::new(self.config.model, self.config.serial_number.clone());
        let mut s = Session::open(&self.config.serial_port, "", self.timeout(), options, profile)?;
        s.enable_notifications(true, false)?;
        let control = s.profile.control;
        s.write_command(control, &frame_command(&self.preset))?;
        self.session = Some(Arc::new(Mutex::new(s)));
        Ok(())
    }

    /// Notifications on, `d`, and the rows — once the first EEG arrives
    /// within the timeout.
    pub fn start_stream(&mut self) -> Result<Receiver<MuseBledRow>, MuseBledError> {
        if self.streaming {
            return Err(MuseBledError::State("stream is already running"));
        }
        let session = Arc::clone(self.session()?);
        {
            let mut s = session.lock().expect("session");
            s.enable_notifications(true, true)?;
            let control = s.profile.control;
            s.write_command(control, &frame_command("d"))?;
            s.streaming();
            s.profile.rows.clear();
        }
        let (tx, rx): (SyncSender<MuseBledRow>, _) = std::sync::mpsc::sync_channel(4096);
        let keep_alive = Arc::clone(&self.keep_alive);
        let first = Arc::new(FirstData::default());
        let first_t = Arc::clone(&first);
        keep_alive.store(true, Ordering::Release);
        self.thread = Some(std::thread::spawn(move || {
            while keep_alive.load(Ordering::Acquire) {
                let rows = {
                    let mut s = session.lock().expect("session");
                    if s.read_message(Duration::from_millis(100)).is_err() {
                        break;
                    }
                    std::mem::take(&mut s.profile.rows)
                };
                for r in rows {
                    if matches!(r, MuseBledRow::Eeg { .. }) {
                        let mut g = first_t.got.lock().expect("first");
                        if !*g {
                            *g = true;
                            first_t.cv.notify_all();
                        }
                    }
                    if tx.send(r).is_err() {
                        return;
                    }
                }
            }
        }));
        self.streaming = true;
        let g = first.got.lock().expect("first");
        let (g, _) = first.cv.wait_timeout_while(g, self.timeout(), |got| !*got).expect("first");
        if !*g {
            drop(g);
            log::error!("no data received in {} sec, stopping thread", self.timeout().as_secs());
            let _ = self.stop_stream();
            return Err(MuseBledError::SyncTimeout);
        }
        Ok(rx)
    }

    /// Stops the reader and sends `h` five times.
    pub fn stop_stream(&mut self) -> Result<(), MuseBledError> {
        if !self.streaming {
            return Err(MuseBledError::State("stream thread is not running"));
        }
        self.keep_alive.store(false, Ordering::Release);
        self.streaming = false;
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
        let mut s = self.session()?.lock().expect("session");
        let control = s.profile.control;
        let mut r = Ok(());
        for _ in 0..5 {
            r = s.write_command(control, &frame_command("h"));
        }
        s.profile.reset_times();
        Ok(r?)
    }

    /// `config_board`: the command, written to the control characteristic.
    pub fn config_board(&mut self, config: &str) -> Result<(), MuseBledError> {
        if config.len() > 14 {
            return Err(MuseBledError::InvalidArguments("command is longer than 14 bytes".into()));
        }
        let mut s = self.session()?.lock().expect("session");
        let control = s.profile.control;
        Ok(s.write_command(control, &frame_command(config))?)
    }

    /// Stops and closes.
    pub fn release(&mut self) -> Result<(), MuseBledError> {
        if self.streaming {
            let _ = self.stop_stream();
        }
        if let Some(s) = self.session.take() {
            s.lock().expect("session").close();
        }
        Ok(())
    }
}

impl Drop for MuseBled {
    fn drop(&mut self) {
        let _ = self.release();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn uuid_bytes(s: &str) -> Vec<u8> {
        let h: String = s.chars().filter(|c| *c != '-').collect();
        let mut v: Vec<u8> = (0..16).map(|i| u8::from_str_radix(&h[2 * i..2 * i + 2], 16).unwrap()).collect();
        v.reverse();
        v
    }

    #[test]
    fn presets() {
        assert_eq!(parse_preset(MuseBledModel::Muse2, "").unwrap(), "p21");
        assert_eq!(parse_preset(MuseBledModel::Muse2, "P50").unwrap(), "p50");
        assert!(parse_preset(MuseBledModel::Muse2016, "p50").is_err());
        assert_eq!(parse_preset(MuseBledModel::MuseS, "preset=p61;").unwrap(), "p61");
        assert!(parse_preset(MuseBledModel::MuseS, "low_latency=1").is_err());
        assert_eq!(frame_command("p21"), [4, b'p', b'2', b'1', b'\n']);
    }

    #[test]
    fn decodes_eeg_rounds() {
        let mut p = MuseProfile::new(MuseBledModel::Muse2016, String::new());
        for (h, id) in [(1, "03"), (2, "04"), (3, "05"), (4, "06"), (5, "0a"), (6, "09")] {
            p.characteristic(h, &uuid_bytes(&format!("273e00{id}-4c4d-454d-96be-f03bac821358")));
        }
        p.characteristic(9, &uuid_bytes(STREAM_TOGGLE));
        assert_eq!(p.control, 9);
        assert!(p.discovered(10) && !p.discovered(9));
        let mut d = [0u8; 20];
        d[1] = 7;
        d[2..5].copy_from_slice(&[0x80, 0x08, 0x01]); // 0x800, 0x801
        for round in [1.0, 2.0] {
            for h in 1..=4 {
                p.value(h, &d, round);
            }
        }
        // No right AUX on a 2016, so a round is four channels; the first is
        // dropped.
        assert_eq!(p.rows.len(), 12);
        let MuseBledRow::Eeg { eeg, package_num, timestamp, .. } = &p.rows[1] else { panic!() };
        assert_eq!((eeg[0], *package_num, *timestamp), (125.0 / 256.0, 7, 1.0 + 2.0 / 12.0));
        d[2..4].copy_from_slice(&[0x40, 0x00]);
        p.value(5, &d, 3.0);
        p.value(6, &d, 3.0);
        p.value(6, &d, 3.3);
        let MuseBledRow::Imu { accel, gyro, .. } = p.rows.last().unwrap() else { panic!() };
        assert_eq!((accel[0], gyro[0]), (0.0, 0.0));
        let MuseBledRow::Imu { accel, gyro, .. } = &p.rows[12] else { panic!() };
        assert_eq!((accel[0], gyro[0]), (1.0, 16384.0 * MUSE_GYRO_SCALE_FACTOR));
    }
}
