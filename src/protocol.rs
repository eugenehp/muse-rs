//! GATT UUIDs, sampling constants, and BLE wire-format helpers for Muse headsets.
//!
//! All UUIDs belong to the Muse vendor namespace
//! `273eXXXX-4c4d-454d-96be-f03bac821358`.

use uuid::Uuid;

// ── Service ──────────────────────────────────────────────────────────────────

/// Primary GATT service UUID advertised by all Muse devices.
///
/// Every Muse characteristic lives under this service, and it is the service
/// the Web Bluetooth grant covers — `get_primary_service` refuses any other.
pub const MUSE_SERVICE_UUID: Uuid = Uuid::from_u128(0x0000fe8d_0000_1000_8000_00805f9b34fb);

// ── Characteristics ───────────────────────────────────────────────────────────

/// Bidirectional control channel.
///
/// The host writes length-prefixed ASCII commands (e.g. `"d"`, `"h"`, `"p21"`)
/// and receives JSON status fragments in response notifications.
/// See [`encode_command`] and [`decode_response`] for the wire format.
pub const CONTROL_CHARACTERISTIC: Uuid = Uuid::from_u128(0x273e0001_4c4d_454d_96be_f03bac821358);

/// Telemetry characteristic (battery level, temperature, fuel-gauge voltage).
///
/// Notified approximately once per second on classic Muse devices.
pub const TELEMETRY_CHARACTERISTIC: Uuid = Uuid::from_u128(0x273e000b_4c4d_454d_96be_f03bac821358);

/// Gyroscope characteristic — 3 × XYZ samples per notification at ~52 Hz.
pub const GYROSCOPE_CHARACTERISTIC: Uuid = Uuid::from_u128(0x273e0009_4c4d_454d_96be_f03bac821358);

/// Accelerometer characteristic — 3 × XYZ samples per notification at ~52 Hz.
pub const ACCELEROMETER_CHARACTERISTIC: Uuid =
    Uuid::from_u128(0x273e000a_4c4d_454d_96be_f03bac821358);

/// EEG per-channel characteristics, indexed by electrode:
///
/// | Index | UUID suffix | Electrode |
/// |-------|-------------|-----------|
/// | 0     | 0003        | TP9       |
/// | 1     | 0004        | AF7       |
/// | 2     | 0005        | AF8       |
/// | 3     | 0006        | TP10      |
/// | 4     | 0007        | AUX       |
///
/// Subscribe to the first 4 for standard 4-channel EEG; add index 4 for the
/// auxiliary input (enabled via [`crate::muse_client::MuseClientConfig::enable_aux`]).
pub const EEG_CHARACTERISTICS: [Uuid; 5] = [
    Uuid::from_u128(0x273e0003_4c4d_454d_96be_f03bac821358), // TP9
    Uuid::from_u128(0x273e0004_4c4d_454d_96be_f03bac821358), // AF7
    Uuid::from_u128(0x273e0005_4c4d_454d_96be_f03bac821358), // AF8
    Uuid::from_u128(0x273e0006_4c4d_454d_96be_f03bac821358), // TP10
    Uuid::from_u128(0x273e0007_4c4d_454d_96be_f03bac821358), // AUX
];

/// Athena (new Muse S firmware) universal sensor characteristic.
///
/// All sensor data (EEG, IMU, optical, battery) is multiplexed on this single
/// characteristic using tag-based binary packets.  Classic Muse devices do not
/// expose this characteristic; its presence is used as the Athena detector in
/// [`crate::muse_client::MuseClient`].
pub const ATHENA_SENSOR_CHARACTERISTIC: Uuid =
    Uuid::from_u128(0x273e0013_4c4d_454d_96be_f03bac821358);

/// PPG (optical heart-rate) characteristics, indexed by channel:
///
/// | Index | UUID suffix | Channel    |
/// |-------|-------------|------------|
/// | 0     | 000f        | ambient    |
/// | 1     | 0010        | infrared   |
/// | 2     | 0011        | red        |
///
/// Available on Muse 2 and Muse S only.  Enable via
/// [`crate::muse_client::MuseClientConfig::enable_ppg`].
pub const PPG_CHARACTERISTICS: [Uuid; 3] = [
    Uuid::from_u128(0x273e000f_4c4d_454d_96be_f03bac821358), // ambient
    Uuid::from_u128(0x273e0010_4c4d_454d_96be_f03bac821358), // infrared
    Uuid::from_u128(0x273e0011_4c4d_454d_96be_f03bac821358), // red
];

// ── Sampling constants ────────────────────────────────────────────────────────

/// EEG sample rate in Hz (256 samples per second per channel).
pub const EEG_FREQUENCY: f64 = 256.0;

/// Number of EEG voltage samples packed into one classic Muse BLE notification.
///
/// At 256 Hz, 12 samples represent ≈ 46.9 ms of signal per packet.
pub const EEG_SAMPLES_PER_READING: usize = 12;

/// PPG sample rate in Hz (64 samples per second per optical channel).
pub const PPG_FREQUENCY: f64 = 64.0;

/// Number of raw 24-bit PPG values packed into one BLE notification.
///
/// At 64 Hz, 6 samples represent ≈ 93.75 ms of signal per packet.
pub const PPG_SAMPLES_PER_READING: usize = 6;

// ── Human-readable labels ─────────────────────────────────────────────────────

/// Electrode names in [`EEG_CHARACTERISTICS`] index order.
///
/// Index 4 (`"AUX"`) is only populated when
/// [`crate::muse_client::MuseClientConfig::enable_aux`] is `true`.
pub const EEG_CHANNEL_NAMES: [&str; 5] = ["TP9", "AF7", "AF8", "TP10", "AUX"];

/// Optical channel names in [`PPG_CHARACTERISTICS`] index order.
pub const PPG_CHANNEL_NAMES: [&str; 3] = ["ambient", "infrared", "red"];

/// Athena electrode names, indexed by [`crate::types::EegReading::electrode`].
///
/// Athena streams eight channels, and the order is *not* the Classic one with
/// more appended: indices 4–7 are four amplified auxiliary inputs, named as
/// OpenMuse's decoder names them (`AUX_1`…`AUX_4`), where Classic's index 4
/// is its single AUX. There is no FPz electrode among them. With nothing
/// plugged in they float: on a Muse S Athena (fw 3.1.19) they read about
/// 200 µV of spread around offsets of up to 550 µV, ten to twenty times the
/// head's four, and the four of them are one signal, not four: correlated
/// 0.94–1.00 with each other (and about 0 with the head's), swinging over
/// most of the ADC's range, `AUX_4` pinned at full scale (16383) for half its
/// samples. They carry data only with an electrode plugged in.
pub const ATHENA_EEG_CHANNEL_NAMES: [&str; 8] = [
    "TP9", "AF7", "AF8", "TP10", "AUX_1", "AUX_2", "AUX_3", "AUX_4",
];

/// Optical channel names for Athena's wider modes.
///
/// The first three are the sensor's documented roles. Beyond them the physical
/// mapping is not documented anywhere this crate can cite, so they are named by
/// index rather than guessed at — the data is real (each channel carries its
/// own DC level and variation, measured on a Muse S Athena), only its meaning
/// is unknown.
pub const ATHENA_PPG_CHANNEL_NAMES: [&str; 16] = [
    "ambient", "infrared", "red", "opt3", "opt4", "opt5", "opt6", "opt7", "opt8", "opt9", "opt10",
    "opt11", "opt12", "opt13", "opt14", "opt15",
];

/// The electrode name for `electrode`, from whichever firmware produced it.
///
/// Takes the firmware because the two mappings diverge rather than extend;
/// [`crate::muse_client::MuseHandle::is_athena`] is what to pass.
pub fn eeg_channel_name(electrode: usize, is_athena: bool) -> &'static str {
    let names: &[&'static str] = if is_athena {
        &ATHENA_EEG_CHANNEL_NAMES
    } else {
        &EEG_CHANNEL_NAMES
    };
    names.get(electrode).copied().unwrap_or("?")
}

/// The optical channel name for `channel`, in any mode.
///
/// For Classic PPG this is the three [`PPG_CHANNEL_NAMES`]. For Athena lanes
/// prefer [`optics_channel_name`].
pub fn ppg_channel_name(channel: usize) -> &'static str {
    ATHENA_PPG_CHANNEL_NAMES
        .get(channel)
        .copied()
        .unwrap_or("?")
}

/// Labels for Athena optical lanes (same strings as [`ATHENA_PPG_CHANNEL_NAMES`]).
///
/// These are names, not measured wavelengths. Lanes past `red` are numbered
/// because no source this crate can cite documents their physical mapping.
pub const OPTICS_CHANNEL_NAMES: [&str; 16] = ATHENA_PPG_CHANNEL_NAMES;

/// The Athena optical lane name for `lane` (`0..15`), or `"?"`.
pub fn optics_channel_name(lane: usize) -> &'static str {
    OPTICS_CHANNEL_NAMES.get(lane).copied().unwrap_or("?")
}

/// Athena preset sent when PPG is wanted and no preset is configured:
/// 8-channel EEG + 16-lane optics.
pub const ATHENA_DEFAULT_PRESET: &str = "p1041";

/// Optical layout selected by a known Athena preset, if this is one.
///
/// Measured on a Muse S Athena (fw 3.1.11 / 3.1.19). Presets that share a
/// row differ in ways not visible from which tags arrive.
pub fn athena_preset_layout(preset: &str) -> Option<crate::types::OpticsLayout> {
    use crate::types::OpticsLayout;
    match preset {
        "p1029" | "p102A" | "p1035" | "p1036" | "p1045" | "p1046" => Some(OpticsLayout::Ch4),
        "p1027" | "p1028" | "p1033" | "p1034" | "p1043" | "p1044" => Some(OpticsLayout::Ch8),
        "p1025" | "p1026" | "p1031" | "p1032" | "p1041" | "p1042" => Some(OpticsLayout::Ch16),
        _ => None,
    }
}

// ── Athena-specific constants ─────────────────────────────────────────────────

/// Number of EEG channels carried in a single Athena EEG notification.
///
/// Channel order: TP9, AF7, AF8, TP10, AUX\_1, AUX\_2, AUX\_3, AUX\_4.
/// Only the first 4 map to the standard Muse electrode positions shared with
/// Classic firmware.  Channels 4–7 are Athena-only extended inputs.
pub const ATHENA_EEG_CHANNELS: usize = 8;

/// EEG samples per channel per Athena notification (14-bit LE, channel-major).
///
/// Each notification contains `ATHENA_EEG_CHANNELS × ATHENA_EEG_SAMPLES_PER_PKT`
/// = 16 values packed into 28 bytes (16 × 14 bits = 224 bits = 28 bytes exactly).
///
/// Compare to Classic firmware: 12 samples per notification per channel using
/// 12-bit big-endian packing (18 bytes of payload per characteristic).
pub const ATHENA_EEG_SAMPLES_PER_PKT: usize = 2;

/// Number of optical channels in Athena's widest *observed* optical mode.
///
/// Athena has more than one. Measured on a Muse S Athena (fw 3.1.11) by
/// switching presets and counting what arrived:
///
/// | preset | optical |
/// |---|---|
/// | `p1035`, `p1045`, `p1046` | 4 channels (tag `0x34`) |
/// | `p1034`, `p1043`, `p1044` | 8 channels (tag `0x35`) |
/// | `p1041`, `p1042` | 16 channels (tag `0x36`) |
///
/// `p1041` and `p1042` appeared to carry no optical data at all until `0x36`
/// was decoded rather than skipped — they carry the most of any preset. Every
/// channel in every mode holds real signal, which is why none are discarded.
pub const ATHENA_PPG_CHANNELS: usize = 16;

/// Samples per channel per Athena optical (PPG) notification.
///
/// Each tag-0x_4/0x_5 entry carries `ATHENA_PPG_CHANNELS × ATHENA_PPG_SAMPLES_PER_PKT`
/// = 12 values packed as 20-bit LE unsigned integers into 30 bytes.
pub const ATHENA_PPG_SAMPLES_PER_PKT: usize = 3;

/// Athena PPG sample rate in Hz (same as Classic PPG).
pub const ATHENA_PPG_FREQUENCY: f64 = 64.0;

/// EEG voltage scale factor for Athena firmware in µV per raw LSB.
///
/// `µV = (raw₁₄ − 8192) × ATHENA_EEG_SCALE`
///
/// Contrast with Classic firmware which uses a 12-bit ADC centred at 2048
/// with a scale of 0.48828125 µV/LSB.  The two scales differ by ~5.5×,
/// reflecting the different ADC resolution and gain settings.
pub const ATHENA_EEG_SCALE: f64 = 0.0885;

// ── Control commands ──────────────────────────────────────────────────────────

/// Encode a text command for the Muse control characteristic.
///
/// The Muse expects a length-prefixed frame:
/// ```text
/// byte 0     : payload length (= command.len() + 1 for the trailing '\n')
/// bytes 1..N : ASCII command string
/// byte N+1   : '\n' terminator
/// ```
///
/// This is equivalent to the TypeScript `encodeCommand` in `muse-utils.ts`.
///
/// # Example
///
/// ```
/// # use muse_rs::protocol::encode_command;
/// assert_eq!(encode_command("d"), &[0x02, b'd', b'\n']);
/// ```
pub fn encode_command(cmd: &str) -> Vec<u8> {
    // Build "X{cmd}\n", then replace the leading 'X' with (total_len - 1).
    let body = format!("X{cmd}\n");
    let mut bytes = body.into_bytes();
    bytes[0] = (bytes.len() - 1) as u8;
    bytes
}

/// Decode a raw BLE notification from the control characteristic into a string.
///
/// The headset uses the same length-prefix framing for responses:
/// ```text
/// byte 0     : payload length
/// bytes 1..N : UTF-8 (or lossy) response fragment
/// ```
///
/// Partial or multi-packet JSON responses should be assembled with
/// [`crate::parse::ControlAccumulator`].
///
/// Returns an empty string if `bytes` is empty.
pub fn decode_response(bytes: &[u8]) -> String {
    if bytes.is_empty() {
        return String::new();
    }
    let len = bytes[0] as usize;
    let end = (1 + len).min(bytes.len());
    String::from_utf8_lossy(&bytes[1..end]).into_owned()
}
