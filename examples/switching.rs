//! Checks, against a real headset, the two things an app restarting and
//! switching modes relies on:
//!
//! * **finding it again without a scan** — with an id (from a run before),
//!   it is adopted ([`MuseClient::adopt`]); said is whether the system still
//!   held it connected, and it is connected whether or not it advertises;
//! * **preset switching** ([`MuseHandle::set_preset`]) — each preset in turn,
//!   each differing from the one before in its channels, and what streams
//!   after the switch measured: the EEG and optical channels that arrive, and
//!   how soon the new set came. A preset taking one switch late shows as the
//!   counts of the one before.
//!
//! ```text
//! cargo run --release --example switching            # scan, then switch
//! cargo run --release --example switching -- <ID>    # adopt by id first
//! ```
//!
//! Run it twice, the second time with the id the first printed, and quit
//! the first with ^C while it streams: the second finds the headset whether
//! or not the system let it go.

use std::collections::BTreeSet;
use std::time::{Duration, Instant};

use anyhow::{anyhow, Result};
use muse_rs::muse_client::{MuseClient, MuseClientConfig};
use muse_rs::protocol::athena_preset_layout;
use muse_rs::types::MuseEvent;
use tokio::sync::mpsc::Receiver;

/// Presets switched through, with the EEG channels each carries (as measured
/// on a Muse S Athena, fw 3.1.19); the optical lanes expected come from
/// [`athena_preset_layout`]. Each differs from the one before.
const SEQUENCE: [(&str, usize); 5] = [
    ("p1045", 8),
    ("p1041", 8),
    ("p1033", 4),
    ("p1035", 4),
    ("p1041", 8),
];

/// How long what streams is watched after each switch.
const WATCH: Duration = Duration::from_secs(6);

#[tokio::main]
async fn main() -> Result<()> {
    env_logger::init();
    let client = MuseClient::new(MuseClientConfig {
        enable_ppg: true,
        scan_timeout_secs: 10,
        ..Default::default()
    });

    // ── Found: adopted by id, else scanned for ───────────────────────────────
    let id = std::env::args().nth(1);
    let adopted = match &id {
        Some(id) => match client.adopt(id).await {
            Ok(d) => {
                println!(
                    "adopted {} ({}): the system holds it {}",
                    d.name,
                    d.id,
                    if d.connected() {
                        "connected"
                    } else {
                        "disconnected"
                    }
                );
                Some(d)
            }
            Err(e) => {
                println!("could not adopt {id}: {e:#}");
                None
            }
        },
        None => None,
    };
    let device = match adopted {
        Some(d) if d.connected() => d,
        adopted => {
            println!("scanning …");
            let found = client.scan_all().await?;
            println!("scan found {}", found.len());
            found
                .into_iter()
                .next()
                .or(adopted)
                .ok_or_else(|| anyhow!("no Muse headset found"))?
        }
    };
    println!("connecting {} — id {}", device.name, device.id);
    let t = Instant::now();
    let (mut rx, handle) = client.connect_to(device).await?;
    println!(
        "connected in {:.1} s ({})",
        t.elapsed().as_secs_f64(),
        if handle.is_athena {
            "Athena"
        } else {
            "Classic"
        }
    );
    handle.start(true, false).await?;
    let (eeg, optical, _) = watch(&mut rx, WATCH).await;
    println!("streaming after start: {eeg} EEG, {optical} optical\n");
    if !handle.is_athena {
        return Ok(());
    }

    // ── Switched: each preset, what streams after ────────────────────────────
    println!(
        "{:<7} {:<9} {:<10} {:<10} {:<10} new set at",
        "asked", "accepted", "data back", "expected", "streaming"
    );
    let mut took = 0;
    for (preset, want_eeg) in SEQUENCE {
        let want_optical = athena_preset_layout(preset).map_or(0, |l| l.channel_count());
        let t = Instant::now();
        let switch = handle.set_preset(preset).await?;
        let switched = t.elapsed();
        let (eeg, optical, at) = watch_for(&mut rx, WATCH, (want_eeg, want_optical)).await;
        let matches = (eeg, optical) == (want_eeg, want_optical);
        took += matches as usize;
        println!(
            "{preset:<7} {:<9} {:<10} {:<10} {:<10} {}",
            switch.accepted,
            switch.streaming,
            format!("{want_eeg}/{want_optical}"),
            format!("{eeg}/{optical}"),
            at.map_or("—".into(), |at| format!(
                "{:.1} s after asking",
                (switched + at).as_secs_f64()
            ))
        );
    }
    println!("\n{took} of {} presets streamed as asked", SEQUENCE.len());
    handle.disconnect().await.ok();
    Ok(())
}

/// The EEG and optical channels that arrive in `window` (the backlog of
/// before dropped), and when the set first was `want`.
async fn watch_for(
    rx: &mut Receiver<MuseEvent>,
    window: Duration,
    want: (usize, usize),
) -> (usize, usize, Option<Duration>) {
    while rx.try_recv().is_ok() {}
    let start = Instant::now();
    // channels per second: the set now is the last second's
    let (mut eeg, mut optical) = (BTreeSet::new(), BTreeSet::new());
    let (mut all_eeg, mut all_optical) = (BTreeSet::new(), BTreeSet::new());
    let mut second = start;
    let mut at = None;
    while start.elapsed() < window {
        let left = window.saturating_sub(start.elapsed());
        let Ok(Some(event)) = tokio::time::timeout(left, rx.recv()).await else {
            break;
        };
        match event {
            MuseEvent::Eeg(r) => {
                eeg.insert(r.electrode);
                all_eeg.insert(r.electrode);
            }
            // Athena lanes, or Classic's three PPG channels
            MuseEvent::Optics(r) => {
                optical.insert(r.lane);
                all_optical.insert(r.lane);
            }
            MuseEvent::Ppg(r) => {
                optical.insert(r.ppg_channel);
                all_optical.insert(r.ppg_channel);
            }
            _ => {}
        }
        if second.elapsed() >= Duration::from_secs(1) {
            if at.is_none() && (eeg.len(), optical.len()) == want {
                at = Some(second - start);
            }
            (eeg, optical) = (BTreeSet::new(), BTreeSet::new());
            second = Instant::now();
        }
    }
    // the last second's set, else everything seen
    let last = (eeg.len(), optical.len());
    let counts = if last.0 + last.1 > 0 {
        last
    } else {
        (all_eeg.len(), all_optical.len())
    };
    (counts.0, counts.1, at)
}

async fn watch(rx: &mut Receiver<MuseEvent>, window: Duration) -> (usize, usize, Option<Duration>) {
    watch_for(rx, window, (usize::MAX, usize::MAX)).await
}
