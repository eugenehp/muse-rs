# Unreleased

The Bluetooth layer is one module, so a `webbluetooth` version is one file.

## Changed

- **Breaking for `default-features = false`: the `webbluetooth` version is a
  feature, `wb-006`** (on by default). Library-only builds add it:
  `muse-rs = { version = "…", default-features = false, features = ["wb-006"] }`.
  Without any `wb-*` feature the build stops and says which to enable. With
  several, the newest wins, as Cargo's features have to add up.
- **`src/ble/`**: every `webbluetooth` call now goes through it, and
  `muse_client` names no `webbluetooth` type. `ble/mod.rs` states the contract
  and picks the implementation; `ble/wb006.rs` is 0.0.6. A new version is a
  `wb-*` feature, renamed dependencies, and one new file, with the compiler
  checking it against the client.
- **`platform` no longer reaches into `webbluetooth-wasm`'s host ABI.** The
  page's executor and `setTimeout` are the selected version's (in
  `ble/wb006.rs`), and the wasm `timeout` is a plain two-future race rather
  than `webbluetooth::future::select`.

## Added

- **`muse_rs::webbluetooth`**, and in a browser **`muse_rs::webbluetooth_wasm`**:
  the crates this one is built against, re-exported. Use them rather than a
  dependency of your own, so there is only ever one copy and one BLE session.
  `examples/web` spawns through `muse_rs::webbluetooth_wasm::exec::spawn`.
- **Client tests against a headset in memory** (`ble/fake.rs`, unit tests
  only): the connect timeout withdrawing its connection, refused connects
  retried, the Athena and Classic start sequences (`p1041`, `p1045`,
  `athena_preset`, `dc001` → `d`, `p50` for AUX), a start with no data
  failing, `set_preset` reporting a refusal, and a headset going away. The
  clock is paused (tokio `test-util`, a dev-dependency), so they take
  milliseconds.

# v0.3.0 — 2026-12-21

Athena optics get their own event and a configurable preset; Classic AUX
streams on `p50`. Breaking: Athena optical data moves from `Ppg` to `Optics`.

## Changed

- **Breaking: Athena optics are `MuseEvent::Optics`.** Athena optical data
  is no longer emitted as `MuseEvent::Ppg`; each lane is an `OpticsReading`
  carrying its `OpticsLayout` (`Ch4`, `Ch8`, `Ch16`, from tags `0x34`–`0x36`).
  `Ppg` is Classic only. The CLI prints `[OPTICS]` lines, the TUI's PPG view
  shows the first three lanes, and `examples/switching.rs` counts both.
- **Classic `enable_aux` sends `p50`**, not `p20`: the 5th EEG channel
  (`273e0007`) only streams on `p50` (`p20` leaves it off). `p50` also turns
  PPG on at the headset; PPG events still need `enable_ppg`.
- **A connect that times out is withdrawn** before the error is returned,
  so the next attempt does not find one still in progress (from
  windwerfer/muse-rs).
- The TUI creates `muse-tui.log` with `tokio::fs`, inside the runtime
  (tokio's `fs` feature, native only).
- **Dependencies refreshed** (`cargo update`): off the yanked `serde`,
  `serde_core` and `serde_derive` 1.0.229 (now 1.0.230); tokio 1.55,
  uuid 1.29, serde_json 1.0.157, ratatui 0.30.2 among the rest.

## Added

- **`MuseClientConfig::athena_preset`**: the preset `MuseHandle::start` sends
  on Athena in place of `p1041` / `p1045`. A preset with no known optical
  layout is logged and sent anyway.
- **`protocol::athena_preset_layout`**, `ATHENA_DEFAULT_PRESET` (`p1041`),
  `OPTICS_CHANNEL_NAMES` and `optics_channel_name`.
- **Tests** for the Classic and Athena decoders, command framing, channel
  names, presets and `TimestampTracker` (`tests/parse_classic.rs`,
  `tests/parse_sensors.rs`, `tests/protocol.rs`; adapted from
  windwerfer/muse-rs).

# v0.2.5 — 2026-12-07

`webbluetooth` 0.0.5 → 0.0.6.

## Changed

- **`webbluetooth` and `webbluetooth-wasm` 0.0.6.** Brings
  `Bluetooth::set_shared`, which `enable_restoration` needs, and on Windows
  a connect that no longer fails with `CO_E_NOTINITIALIZED` when it runs on
  a thread other than the one that opened the session, as an async executor
  does (NeuroSkill-com/skill#112). Service and characteristic discovery on
  Windows now ask the device rather than its cache.

## Added

- **`MuseHandle::set_preset`**: switches preset while connected — paused,
  sent, resumed — and waits up to `DATA_WAIT` for data; says whether the
  preset was accepted and whether data came back (`PresetSwitch`). The CLI's
  `--preset` uses it. On a Muse S Athena (fw 3.1.19), p1045 → p1041 → p1033
  → p1035 → p1041: each accepted and streaming its own EEG and optical
  channels at once, a switch taking 0.1 s. Keep draining the event receiver
  while it runs, or it finds no data came.
- **`MuseHandle::start_with`**: `start`, with Athena's closing `L1` left out
  or not. Without it, data and replies came the same (fw 3.1.19).
- **`MuseClient::adopt`** and **`MuseDevice::connected`**: a headset found
  again by its id, without a scan. When an app restarts while streaming, the
  system keeps the headset connected and it stops advertising, so
  `scan_all` finds nothing ("no Muse headset found nearby" until it is
  turned off and on). Keep `MuseDevice::id`, adopt it on the next run, and
  connect it (`connect_to`) when `connected()` says the system still holds it.
  The CLI's `--device <ID>` does. `examples/switching.rs` checks both against
  a headset: adopted by id, then each preset switched to and what streams
  after measured.
- **Reconnecting in the background** (iOS, with the `bluetooth-central`
  background mode):
  - **`MuseClient::connect_to_when_in_range`**: `connect_to` with no
    deadline. The system keeps the connection pending, with the app in the
    background too, and completes it when the headset is next on and in
    range. A backgrounded app's scans only report the services they name,
    and a Muse is found by name, so for a known headset this replaces
    scanning again and again. `MuseDevice::disconnect` withdraws it.
  - **`enable_restoration`** and **`MuseClient::restored`**: state
    preservation and restoration for the Muse service. Call it first at
    launch. iOS then relaunches an app it ended, whether for memory or
    killed by a signal, but not one force-quit by the user, for a headset it
    had connected. `restored()` hands the headset back still connected.
    Measured on an iPad (iOS 26), app killed while streaming: relaunched in
    the background within 0.5 s, the headset connected, and streaming again
    0.3 s later. iOS gave no `UIApplicationLaunchOptionsBluetoothCentralsKey`
    in that relaunch, so check `restored()` at every launch, not only for
    that key. Needs webbluetooth 0.0.6's `Bluetooth::set_shared`.
- **`MuseHandle::data_received`**: sensor notifications so far — a count
  that stands still is a headset answering commands but sending nothing.

## Fixed

- **Command replies no longer wait behind unread sensor data**: control
  notifications were read in the same task as sensor data, which waits when
  the event channel is full. A caller awaiting a command while not draining
  the channel, as an app switching preset from its event loop does, got no
  reply at all: every command of the switch timed out, their replies came
  together 20 s later, and `data_received` stood still. That was the
  "accepted but one switch late" and "refused" seen switching presets
  before. Replies now have a task of their own, and their
  `MuseEvent::Control` is not waited on when the channel is full.

- **`start` fails rather than claim a stream that is not there**: when the
  headset answers none of `v4`, `s`, `h` (Athena), or sends no data within
  `DATA_WAIT` after starting (on its charger, or stuck after many preset
  switches). It used to log each unanswered command and return `Ok`.

- **Athena's channels 4–7 are named `AUX_1`–`AUX_4`**, as OpenMuse's
  decoder names them (`protocol::ATHENA_EEG_CHANNEL_NAMES`,
  `eeg_channel_name`), not `FPz`, `AUX_R`, `AUX_L`, `AUX`: the headset has
  four amplified auxiliary inputs there and no FPz electrode. With nothing
  plugged in they float (about 200 µV of spread on a Muse S Athena, fw
  3.1.19, against the head's 10–20) and are one signal, not four: correlated
  0.94–1.00 with each other, `AUX_4` at full scale half the time. The decoding itself —
  14-bit, sample-major — is unchanged: checked against the fw 3.1.19
  capture, channel-major reading roughens every channel (step/spread 1.5–1.9
  where sample-major gives 0.5–1.0).

- A refused GATT connection is retried, `MuseClientConfig::connect_attempts`
  times (default 3) a second apart
  (a timeout is not), as BrainFlow does for the Muse. Errors now say which
  step failed: `GATT connect`, `Muse service discovery` or `Muse
  characteristic discovery` (NeuroSkill-com/skill#112).

# v0.2.4 — 2026-11-17

`webbluetooth` 0.0.4 → 0.0.5. The public API is unchanged.

## Changed

- **`webbluetooth` and `webbluetooth-wasm` 0.0.5.** On Apple platforms a
  write without response could wait for ever for CoreBluetooth to report it
  ready, a few times in a thousand writes; 0.0.5 bounds that wait at 250 ms.
  Every headset command goes out as a write without response, so a `start`,
  `pause` or `resume` on macOS or iOS can no longer hang there.
- The unused `serde` dependency is dropped; `serde_json` stays.

# v0.2.3 — 2026-11-07

## Fixed

- **Notifications holding more than one packet.** Each Athena packet opens
  with its own length, and a notification can carry several back to back. The
  parser read on past the first packet's end and took the next one's header
  for subpackets: any header byte equal to a sensor tag produced a reading made
  of header bytes — eight channels of EEG, typically — and the second packet's
  real data was lost. Packets are now split on their length, as
  OpenMuse does. macOS has been seen delivering one packet per notification, so
  the bug may not have shown there.
- **Unknown tags no longer trigger a byte-by-byte scan.** Searching forward for
  something that looks like a tag finds payload bytes as often as tags; an
  unknown tag now ends its packet.

## Added

- **`MuseEvent::Gap`** — data the headset counted out but never delivered.
  Every Athena sensor numbers its subpackets with its own 8-bit counter, and
  on real hardware the EEG counter skips about once every 140 subpackets,
  optical a little more often, while the packets carrying them never do — the
  loss is on the headset. Each gap reports its sensor and size in packets and
  in samples per channel. `parse::AthenaDecoder` is the stateful decoder that
  finds them; `parse_athena_notification` stays stateless.
- **`MuseEvent::DrlRef`** — the DRL/REF electrode levels (tag `0x53`), which
  were skipped. Two channels × six samples of `u16` LE, as real data
  confirms; raw values, since the units are not known.
- **Athena counters in `index` / `sequence_id`.** Previously always `0`.
- **`MuseHandle::command`** — sends a command and waits for the headset's
  reply. Every command is answered with JSON carrying `rc`, now readable as
  `ControlResponse::rc()`. Commands are taken one at a time.
- **`MAX_COMMAND_LEN`** — `send_command` refuses commands longer than the
  18 bytes a single control write carries, rather than send a frame the
  headset truncates.
- The CLI shows lost samples in the streaming summary and in `info`, and
  prints `[GAP]` and `[DRL/REF]` lines with `--raw`.

## Changed

- **`start`, `pause` and `resume` wait for each command's reply** instead of
  firing on fixed delays, and log refusals. On Athena, `dc001` is sent once and
  the Classic `d` only if `dc001` is refused, rather than both always — fw
  3.1.19 accepts `dc001` and refuses `d` with `rc:255`. `L1` is the one
  command the headset never answers, so it is still sent without waiting.
- `MuseEvent` is `#[non_exhaustive]`, so the next stream decoded is not another
  breaking change.

# v0.2.2 — 2026-10-15

`webbluetooth` 0.0.3 → 0.0.4. The public API is unchanged.

## Changed

- **`webbluetooth` and `webbluetooth-wasm` 0.0.4.** In 0.0.4 a notification
  stream ends when its device disconnects; in 0.0.3 it stayed open and silent.
  So when the link drops, the notification task's `MuseEvent::Disconnected`
  now arrives reliably, alongside the one from the disconnect watcher. A
  consumer that stops at the first `Disconnected`, as the TUI does, sees no
  difference.

# v0.2.1 — 2026-09-28

**The library now runs in a browser.** `webbluetooth` 0.0.1 → 0.0.3, and the
crate builds and works on `wasm32-unknown-unknown` — with a web front end in
`examples/web` alongside the TUI and the console streamer. The public API is
unchanged on every existing target.

## Added

- **Browser support, end to end.** `cargo build --target
  wasm32-unknown-unknown` now produces a working library, with no feature flags
  to remember. The decoding, firmware detection and electrode mapping are the
  same code the TUI runs.

  Spawning and timers are the part that could not be shared: tokio's timer is
  not implemented for `wasm32-unknown-unknown` — tokio's own suite marks
  building a runtime with `time` enabled `#[should_panic]` there — and its
  multi-threaded scheduler has no threads. The new internal `platform` module
  routes both per target: tokio natively, and in a browser
  `webbluetooth-wasm`'s `exec::spawn` and the shim's `SET_TIMEOUT`, which is
  `setTimeout` over the same request/settle path as every BLE call. No new
  third-party dependency; internal, so nothing is added to the public API.

- **`examples/web`** — a page that streams from a headset over the browser's
  own Web Bluetooth. One row per electrode plus accelerometer and gyroscope,
  a smoothing overlay matching the TUI's 9-sample window, and all drawing in a
  web worker on an `OffscreenCanvas` so streaming does not stall the main
  thread. `examples/web/build.sh` builds it and lays out a directory to serve.

  Every row covers the same four seconds. The streams do not share a rate — EEG
  is 256 Hz, the IMU about 52 — so the module declares each row's rate and the
  view sizes that row's buffer to `rate × 4 s` rather than to a fixed number of
  samples, which would have shown five times as much history for the IMU on the
  same x axis.

## Changed

- **`tokio` is no longer pulled in with `full`.** It was enabling
  `net`/`process`/`signal`, which drag in mio, which has no wasm backend at
  all. The features actually used are named instead: `sync` everywhere, and
  `rt`/`rt-multi-thread`/`time`/`macros` on native targets only. Visible to
  dependents through feature unification — anything that was implicitly getting
  `tokio::fs` or `tokio::net` by way of this crate must now ask for it.

- **`env_logger`, `ratatui` and `crossterm` are native-only**, gated by target
  rather than only by feature. `tui` is on by default, so before this the
  default feature set alone made the crate unbuildable for the browser; asking
  for it on wasm is now inert. `env_logger` is reachable only from the
  binaries, so it no longer enters a browser bundle.

- **`uuid` no longer enables `v4`.** Every UUID in `protocol` is a `from_u128`
  constant, and the random generator was the one thing forcing a randomness
  backend to be configured on wasm.

- **The two binaries are native by construction.** Each one's body moved into a
  module behind a single `cfg` (`src/cli.rs`, `src/tui.rs`), so a wasm build
  compiles them away instead of failing on a terminal that a page does not
  have. Both binaries are unchanged in behaviour.

## Fixed

- **Notifications never arrived in the browser.** `webbluetooth-wasm` 0.0.2
  reported a notification's characteristic by UUID, while its own backend keys
  subscribers and the value cache by handle path — so every notification was
  decoded and then dropped. A page could scan, connect, discover, write, and
  see `startNotifications()` succeed while receiving nothing. Fixed in
  `webbluetooth` 0.0.3, which this release requires.

- **Windows targets could not link.** `webbluetooth-windows` 0.0.1 declared
  `#[link(name = "combase")]`, but the Windows SDK ships no `combase.lib`: the
  WinRT string and activation exports it wants (`WindowsCreateString`,
  `RoGetActivationFactory`, and four more) live in `combase.dll` at run time but
  are imported from `runtimeobject.lib`. Any Windows build that reached this
  crate died at the final link with `LNK1181: cannot open input file
  'combase.lib'`. Fixed in `webbluetooth` 0.0.2.

  The requirement had to move here, not only in the consumer. Cargo treats
  0.0.x releases as mutually incompatible, so a consumer asking for
  `webbluetooth` 0.0.2 while this crate still asked for 0.0.1 resolved to *two*
  copies of the crate. That both left the unfixed 0.0.1 Windows backend in the
  graph — so the link failed anyway — and, because `Bluetooth::shared()`
  memoises into a `OnceLock`, meant two BLE sessions and devices that would not
  connect.

# v0.2.0 — 2026-09-21

**If you decode Athena data, read "Fixed" first: this release changes what
arrives.** More optical channels, more IMU samples, and one electrode that was
labelled wrongly. The `MuseClient` / `MuseDevice` / `MuseHandle` API itself is
unchanged.

## Fixed

Every one of these was found by running against a Muse S Athena (fw 3.1.11) and
comparing what the device sent with what the library emitted. None were visible
from a green test suite — the data was arriving and being discarded at the last
step.

- **Optical channels were being thrown away.** The 4- and 8-channel optical
  handlers ended in `for ch in 0..n_ch.min(3)`: the count was decoded
  correctly, then everything past the third channel was dropped before an event
  was built. The clamp was sized to `PPG_CHANNEL_NAMES`, so a naming table was
  silently constraining the data. In 8-channel mode that discarded 5 of 8
  channels; all of them carry real signal, each with its own DC level.
- **The 16-channel optical mode was skipped entirely** (`0x36`), which made
  presets `p1041` and `p1042` look like they carried no optical data at all.
  They carry the most of any preset. Decoding is confirmed by the result's
  shape: de-interleaved this way each of the sixteen channels holds a steady
  level of its own, where a wrong stride smears them together.
- **Two thirds of the IMU data was discarded.** An Athena IMU packet is 36
  bytes — three accelerometer and gyroscope triples — and only the first was
  decoded; the other two slots were filled by *copying* it, so `samples`
  reported three readings and carried one. Measured rate goes from an apparent
  26 Hz to the documented 52 Hz, and the samples are now distinct.
- **Athena's fifth electrode was labelled wrongly.** `EEG_CHANNEL_NAMES` is the
  Classic mapping, where index 4 is AUX; on Athena it is FPz. Applied to Athena
  data it did not run out of names, it printed a wrong one. Use the new
  firmware-aware `protocol::eeg_channel_name`.

## Changed

- **Athena's startup preset is now `p1041`, not `p1045`.** Measured across every
  preset the firmware accepts, `p1045` selects the *narrowest* optical mode —
  four channels — while `p1041` carries sixteen at the same per-channel rate.
  `enable_ppg: false` now selects `p1045` rather than being ignored. Optical
  cannot be switched off on Athena; no preset has none.
- **BLE backend is now [webbluetooth](https://github.com/eugenehp/webbluetooth)**

 instead of the btleplug fork — a Rust port of the Web Bluetooth API, talking to CoreBluetooth, BlueZ, WinRT, Android and the browser through one surface.
  - The macOS "wait for `CBCentralManager` to reach poweredOn" polling loops are gone; `Bluetooth::availability()` waits for the adapter's first state report, and reports *why* it is unusable when it is not.
  - Disconnects come from `BluetoothDevice::watch_disconnect()` — per device, rather than filtering an adapter-wide event stream.
  - Notifications are subscribed per characteristic and merged, so a missing EEG or PPG characteristic no longer silently joins the same stream as everything else.
  - Access is scoped to the Muse vendor service `0000fe8d-…` by the Web Bluetooth grant model; the GATT blocklist is enforced.
  - The `[patch.crates-io]` override of `btleplug` is gone.
  - One adapter session per process, via `Bluetooth::shared()`. A device is
    only usable through the session that found it, and the TUI scans with one
    `MuseClient` and connects with another — so this is load-bearing rather
    than tidiness.
  - The `Uuid` constants in `protocol` are passed to webbluetooth unconverted,
    through its `uuid` feature. There is no conversion helper in this crate any
    more, and no `expect` for a value that cannot be wrong.

## Added

- **`muse-rs scan` and `muse-rs info`.** The CLI took no arguments at all: it
  connected to whichever device answered first and printed every event. `scan`
  lists what is in range; `info` connects and reports the firmware, battery,
  preset and — the point — the channels that actually arrived, by name and
  rate. On an Athena headset that is 8 EEG channels and 16 optical ones, which
  was previously discoverable only by reading 50,000 lines of output.
- **Arguments**: `--device`, `--prefix`, `--timeout`, `--no-ppg`, `--aux`,
  `--preset`, `--raw`, `--help`.
- **`stream` summarises by default**, once a second, with per-channel rates and
  live values. Athena sends ~1,400 events a second across 24 channels; a line
  each is not output, it is a denial of service. `--raw` restores the old dump.
- **Electrode contact.** `info` reports, per electrode, the share of samples
  pinned at the converter's range limit — which is clipping rather than a
  voltage, and is what an electrode not touching skin does. `stream` names the
  offenders live. The threshold comes from each firmware's own decode
  arithmetic: ±725 µV on Athena, ±1000 µV on Classic.
- `protocol::ATHENA_EEG_CHANNEL_NAMES`, `eeg_channel_name`, `ppg_channel_name`.

## Removed

- The `futures` dependency. It was one import — `stream::{self, BoxStream,
  StreamExt}` — and `webbluetooth::stream` re-exports all of it, so the
  notification-merging code is unchanged and the dependency is gone from
  `cargo tree` entirely.

# v0.1.0

First feature-complete release of `muse-rs` — an async Rust library and terminal UI for streaming real-time sensor data from Muse EEG headsets over Bluetooth Low Energy.

## Highlights

- **Full Athena firmware support** — automatic protocol detection for Muse S devices running the newer Athena firmware (tag-based multiplexed packets on a single BLE characteristic)
- **PPG (optical) decoding** — both Classic (24-bit BE) and Athena (20-bit LE packed) PPG data decoded into `MuseEvent::Ppg` events with 3 channels (ambient, infrared, red) at 64 Hz
- **Real-time TUI** with EEG and PPG views, device picker, smooth overlay, and auto-reconnect
- **Cross-platform** — Linux (BlueZ), macOS (CoreBluetooth), Windows (WinRT)

## What's included

### Library (`muse-rs`)

| Sensor | Classic | Athena |
|---|---|---|
| EEG (4ch / 8ch) | ✓ 12-bit BE, 256 Hz | ✓ 14-bit LE, 256 Hz |
| PPG / Optical | ✓ 24-bit BE, 64 Hz | ✓ 20-bit LE, 64 Hz |
| Accelerometer | ✓ | ✓ |
| Gyroscope | ✓ | ✓ |
| Battery | ✓ u16 BE / 512 | ✓ u16 LE / 256 |
| Control JSON | ✓ | ✓ (fragment reassembly) |
| Disconnect detection | ✓ | ✓ (adapter event stream) |

### TUI (`cargo run --bin tui`)

- **EEG view** — 4-channel scrolling braille waveforms (TP9, AF7, AF8, TP10) with per-channel min/max/RMS stats, clipping indicator, and configurable ±µV scale
- **PPG view** — 3-channel optical waveforms (ambient, infrared, red) with auto-scaling Y axis
- **Smooth overlay** — dim raw trace + bright 9-sample moving average (toggle with `v`)
- **Device picker** — scan, select, and switch between multiple Muse devices
- **Auto-reconnect** — automatic rescan after unexpected disconnect
- **Simulator** — `--simulate` flag for UI development without hardware

### Console streamer (`cargo run`)

- Prints all decoded events (EEG, PPG, IMU, battery, control) to stdout
- Interactive commands: pause, resume, device info, raw command passthrough

## Athena protocol support

The Athena decoder handles the full tag-based packet format documented by the [OpenMuse](https://github.com/DominiqueMakowski/OpenMuse) project:

| Tag | Sensor | Payload |
|---|---|---|
| `0x11` | EEG 4ch (4 samples) | 28 B |
| `0x12` | EEG 8ch (2 samples) | 28 B |
| `0x34` | Optical 4ch (3 samples) | 30 B |
| `0x35` | Optical 8ch (2 samples) | 40 B |
| `0x36` | Optical 16ch (1 sample) | 40 B |
| `0x47` | IMU accel+gyro (3 samples) | 36 B |
| `0x53` | DRL/REF | 24 B |
| `0x88` | Battery (new fw, variable) | 188–230 B |
| `0x98` | Battery (old fw) | 20 B |

### Transitional firmware compatibility

Muse S devices with firmware 3.x on Athena hardware expose the Athena sensor characteristic but reject the `dc001` data-start command (rc:69). The library sends both `dc001` and the Classic `d` command as fallback, ensuring streaming starts regardless of firmware version.

## macOS improvements

Uses a [fork of btleplug](https://github.com/eugenehp/btleplug/tree/imrpoved_mac_version) with:

- Reliable disconnect detection via `CentralEvent::DeviceDisconnected`
- Expanded broadcast channel buffers (16 → 256)
- Null-safety improvements preventing hangs on unreachable peripherals
- Single adapter instance reuse (avoids duplicate `CBCentralManager` creation)

## Quick start

```rust
use muse_rs::prelude::*;

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let client = MuseClient::new(MuseClientConfig::default());
    let (mut rx, handle) = client.connect().await?;
    handle.start(false, false).await?;

    while let Some(event) = rx.recv().await {
        match event {
            MuseEvent::Eeg(r) => println!("EEG ch{}: {:.2} µV", r.electrode, r.samples[0]),
            MuseEvent::Ppg(r) => println!("PPG ch{}: {:?}", r.ppg_channel, r.samples),
            MuseEvent::Disconnected => break,
            _ => {}
        }
    }
    Ok(())
}
```

## Install

```shell
cargo add muse-rs
```

Or as a git dependency:

```toml
[dependencies]
muse-rs = { git = "https://github.com/eugenehp/muse-rs.git", tag = "v0.1.0" }
```

## Acknowledgments

- [OpenMuse](https://github.com/DominiqueMakowski/OpenMuse) by Dominique Makowski — Python Athena decoder used as reference for packet structure, payload sizes, and battery scaling
- [muse-js](https://github.com/urish/muse-js) by Uri Shaked — original Muse Web Bluetooth implementation
- [btleplug](https://github.com/deviceplug/btleplug) — cross-platform BLE for Rust

**Full Changelog**: https://github.com/eugenehp/muse-rs/commits/v0.1.0
