//! Decoded analog FPV frames on stdout, for the vision program.
//!
//!     video-bridge MHZ [GAIN_DB]    receive with the RTL8812BU
//!     video-bridge --test-card      a moving pattern at 59.94 Hz, no hardware
//!
//! Each frame: "FPV1", u32 sequence number, f64 time (CLOCK_UPTIME_RAW seconds, the same clock as Python's
//! time.monotonic on a Mac), f32 share of lines locked, u32 width, u32 height, then RGBX rows. Little endian.
//! Only the newest frame is kept for a slow reader. Quits when stdin closes, so it can't outlive its parent.

use fpv_dsp::{DecoderOpts, Frame, FrontEndOpts};
use fpv_radio::{Antennas, Live, LiveConfig, RadioState};
use std::io::{Read, Write};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

#[derive(Default)]
struct Latest {
    seq: u32,
    head: Vec<u8>,
    data: Vec<u8>,
    fresh: bool,
}

type Slot = Arc<(Mutex<Latest>, Condvar)>;

fn now() -> f64 {
    let mut t = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    unsafe { libc::clock_gettime(libc::CLOCK_UPTIME_RAW, &mut t) };
    t.tv_sec as f64 + t.tv_nsec as f64 * 1e-9
}

fn put(slot: &Slot, lock: f32, width: usize, height: usize, data: &[u8]) {
    let t = now();
    let mut l = slot.0.lock().unwrap();
    l.seq = l.seq.wrapping_add(1);
    let seq = l.seq;
    l.head.clear();
    l.head.extend(b"FPV1");
    l.head.extend(seq.to_le_bytes());
    l.head.extend(t.to_le_bytes());
    l.head.extend(lock.to_le_bytes());
    l.head.extend((width as u32).to_le_bytes());
    l.head.extend((height as u32).to_le_bytes());
    l.data.clear();
    l.data.extend_from_slice(data);
    l.fresh = true;
    slot.1.notify_one();
}

fn write_frames(slot: &Slot) -> std::io::Result<()> {
    let mut out = std::io::stdout().lock();
    let (mut head, mut data) = (Vec::new(), Vec::new());
    loop {
        {
            let mut l = slot.1.wait_while(slot.0.lock().unwrap(), |l| !l.fresh).unwrap();
            l.fresh = false;
            std::mem::swap(&mut l.head, &mut head);
            std::mem::swap(&mut l.data, &mut data);
        }
        out.write_all(&head)?;
        out.write_all(&data)?;
        out.flush()?;
    }
}

fn test_card(slot: &Slot, stop: &AtomicBool) {
    const W: usize = 720;
    const H: usize = 480;
    let (start, mut n) = (Instant::now(), 0u32);
    let mut data = vec![255u8; W * H * 4];
    while !stop.load(Ordering::Relaxed) {
        for (i, px) in data.chunks_exact_mut(4).enumerate() {
            let (x, y) = ((i % W) as u32 + 2 * n, (i / W) as u32);
            let cell = (x / 24).wrapping_mul(2_654_435_761) ^ (y / 24).wrapping_mul(1_103_515_245);
            px[0] = (cell >> 16) as u8;
            px[1] = (cell >> 20) as u8;
            px[2] = n as u8;
        }
        put(slot, 1.0, W, H, &data);
        n += 1;
        std::thread::sleep(Duration::from_secs_f64(f64::from(n) / 59.94).saturating_sub(start.elapsed()));
    }
}

fn receive(slot: &Slot, stop: &AtomicBool, mhz: u32, gain_db: u32) {
    let lock = Arc::new(AtomicU32::new(0));
    let (frames, frame_lock) = (slot.clone(), lock.clone());
    let live = Live::start(
        LiveConfig {
            tx_mhz: mhz,
            gain_db,
            antennas: Antennas::Both,
            // no noise reduction or still weave: both mix in the previous picture, which would hide motion
            decoder: DecoderOpts { repair: true, smooth_lines: true, ..Default::default() },
            frontend: FrontEndOpts { channel_filter: true },
            on_lines: None,
        },
        Arc::new(move |f: &Frame| {
            put(&frames, f32::from_bits(frame_lock.load(Ordering::Relaxed)), f.width, f.height, f.data);
        }),
    );
    let (mut state, mut reported) = (None, Instant::now());
    while !stop.load(Ordering::Relaxed) {
        let s = live.status();
        let good = s.state == RadioState::Streaming && !s.decoder.acquiring;
        lock.store(if good { s.decoder.lock_recent } else { 0.0 }.to_bits(), Ordering::Relaxed);
        if state.as_ref() != Some(&s.state) {
            log::info!("{:?}", s.state);
            state = Some(s.state.clone());
            // after too many stalls the receiver waits for someone to press a key, which nobody can do here
            if matches!(&s.state, RadioState::Error(e) if e.contains("keeps failing")) {
                drop(live);
                std::process::exit(3);
            }
        }
        if reported.elapsed() > Duration::from_secs(5) {
            reported = Instant::now();
            log::info!(
                "lock {:.2}, snr {:?} dB, {:.1} dBFS, {} frames, {} losses, load {:.0}%",
                s.decoder.lock_recent, s.snr_db, s.power_dbfs, s.decoder.frames, s.decoder.losses, s.dsp_load * 100.0
            );
        }
        std::thread::sleep(Duration::from_millis(10));
    }
}

fn main() {
    env_logger::Builder::new().filter_level(log::LevelFilter::Warn).filter_module("video_bridge", log::LevelFilter::Info).init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let card = args.first().is_some_and(|a| a == "--test-card");
    let number = |i: usize| args.get(i).and_then(|a| a.parse::<u32>().ok());
    let mhz = number(0).filter(|m| (5300..=6000).contains(m));
    if !card && mhz.is_none() {
        eprintln!("usage: video-bridge MHZ [GAIN_DB] | --test-card");
        std::process::exit(2);
    }
    let slot = Slot::default();
    let stop = Arc::new(AtomicBool::new(false));
    let (writer, writer_stop) = (slot.clone(), stop.clone());
    std::thread::spawn(move || {
        let _ = write_frames(&writer);
        writer_stop.store(true, Ordering::Relaxed);
    });
    let stdin_stop = stop.clone();
    std::thread::spawn(move || {
        let _ = std::io::stdin().read_to_end(&mut Vec::new());
        stdin_stop.store(true, Ordering::Relaxed);
    });
    match mhz {
        Some(m) if !card => receive(&slot, &stop, m, number(1).unwrap_or(30)),
        _ => test_card(&slot, &stop),
    }
}
