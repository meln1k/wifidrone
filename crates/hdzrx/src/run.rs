//! The receiver's modes: watching live, replaying a recording, scanning the channels. Each runs on a worker thread
//! while the main thread runs the window (or waits for Ctrl-C).
//!
//! Live and replay are one loop (`watch_loop`) over a `Source` of banks: the adapter, which also follows the
//! signal's level with its gain, or a recording, which paces itself.

use std::io::Write;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use anyhow::{bail, Context, Result};
use hdz::{Aspect, Band, Cf};

use crate::display::Screen;
use crate::gain::{AutoGain, HdzGain, HdzLevel, Looked};
use crate::queue::{Empty, Full, Pool, Queue};
use crate::recording::{self, Cs16Reader, Recorder};
use crate::watch::{self, FrameSink, Samples, Watch, AVG_CYCLES};
use crate::{channels, Antennas, Picture};

use hdz::FS;

/// Where pictures and status go, and the stop flag every mode watches (Ctrl-C and the window's closing set it).
pub struct Out {
    pub screen: Option<Arc<Screen>>,
    frames: Option<Mutex<Box<dyn Write + Send>>>,
    pub stop: Arc<AtomicBool>,
    pub settings: Arc<watch::Settings>,
    show_osd: bool,
}

impl Out {
    pub fn new(
        p: &Picture,
        screen: Option<Arc<Screen>>,
        stop: Arc<AtomicBool>,
    ) -> Result<Arc<Out>> {
        let frames: Option<Mutex<Box<dyn Write + Send>>> = match &p.frames_out {
            None => None,
            Some(path) if path.as_os_str() == "-" => Some(Mutex::new(Box::new(std::io::stdout()))),
            Some(path) => Some(Mutex::new(Box::new(std::io::BufWriter::new(
                std::fs::File::create(path)
                    .with_context(|| format!("creating {}", path.display()))?,
            )))),
        };
        Ok(Arc::new(Out {
            screen,
            frames,
            stop,
            settings: Arc::new(watch::Settings {
                strips: AtomicBool::new(p.strips),
                hide: AtomicBool::new(!p.no_hide),
            }),
            show_osd: !p.no_osd,
        }))
    }

    fn stopped(&self) -> bool {
        self.stop.load(Relaxed)
    }

    fn sink(self: &Arc<Self>) -> FrameSink {
        let out = self.clone();
        Arc::new(move |f: &watch::Frame| {
            let (w, h) = (f.mode.w as usize, f.mode.h as usize);
            if let Some(s) = &out.screen {
                s.rows(w, h, f.y0, f.y1, &f.rgbx[f.y0 * w * 4..f.y1 * w * 4]);
            }
            if f.finished {
                if let Some(fr) = &out.frames {
                    let mut fr = fr.lock().unwrap();
                    if fr.write_all(f.rgbx).and_then(|_| fr.flush()).is_err() {
                        out.stop.store(true, Relaxed); // (the reader went away)
                    }
                }
            }
        })
    }

    /// The watch's status to the window (title, OSD, shape) and, when `print`, to stderr.
    fn show(&self, what: &str, st: &watch::Status, extra: &str, print: bool) {
        let line = status_line(what, st, extra);
        if let Some(s) = &self.screen {
            s.set_title(format!("hdzrx: {line}"));
            s.set_aspect(st.aspect().and_then(Aspect::ratio));
            let o = &st.osd;
            s.set_osd((self.show_osd && st.fe.locked && o.cols > 0).then_some(o));
        }
        if print {
            eprintln!("{line}");
        }
    }
}

fn status_line(what: &str, st: &watch::Status, extra: &str) -> String {
    let fe = &st.fe;
    let mut s = format!("{what} | ");
    if fe.locked {
        s += &format!("locked {}", st.mode_name());
        if let Some(a) = st.aspect().and_then(Aspect::name) {
            s += &format!(" {a}");
        }
        if st.undecoded().is_some() {
            s += " (a mode the decoder does not take)";
        }
        s += &format!(" | {:.1} fps | EVM {:.1} dB | SNR", st.fps, fe.evm_db);
        match st.antennas {
            Antennas::Off => s += &format!(" {:.1} dB", fe.ant_snr_db[0]),
            _ => s += &format!(" A {:.1} B {:.1} dB", fe.ant_snr_db[0], fe.ant_snr_db[1]),
        }
        if let Some(a) = st.active {
            s += &format!(
                " (on {}, {} switches)",
                if a == 0 { 'A' } else { 'B' },
                st.switches
            );
        }
        s += &format!(
            " | carrier {:+.0} Hz clock {:+.1} ppm",
            fe.carrier_hz, fe.clock_ppm
        );
    } else {
        s += "searching";
        if st.band == Band::Narrow {
            s += " (narrow band, 540p60)";
        }
    }
    s += &format!(" | level {:.0}", st.level.rms());
    s += &format!(" | frames {} lost {}", fe.frames, fe.dropped);
    let [a, b, c] = st.dropped;
    if a + b + c > 0 {
        s += &format!(" | queues dropped {a}/{b}/{c}");
    }
    let l = st.load;
    s += &format!(
        " | load resample {:.0}%{} front end {:.0}% equalize {:.0}% decode {:.0}%",
        l[0] * 100.0,
        if st.antennas == Antennas::Combine {
            format!(" B {:.0}%", l[1] * 100.0)
        } else {
            String::new()
        },
        l[2] * 100.0,
        l[3] * 100.0,
        l[4] * 100.0
    );
    let fc = st.fc();
    if !fc.is_empty() {
        s += &format!(" | FC {fc}");
    }
    s + extra
}

// ---- the watch, from any source ----

/// Where a bank was taken.
#[derive(Clone, Copy)]
struct Tuning {
    centre_hz: f64,
    /// where the carrier is from the centre
    shift_hz: f64,
    gain_db: f64,
}

/// Where a watch's banks come from: the adapter or a recording.
trait Source {
    /// What the status line calls it.
    fn name(&self) -> String;
    /// Its banks carry antenna B too (said once for the stream: the adapter's paths or the recording's B file, and
    /// the user's choice of antennas).
    fn two(&self) -> bool;
    /// The next bank's samples into `a` (and `b` when `two`). None: the stream ended, or the receiver stops.
    fn next(&mut self, a: &mut Vec<i16>, b: &mut Vec<i16>) -> Result<Option<Tuning>>;
    /// The levels the watch read in the bank just given (the adapter's auto gain follows them).
    fn looked(&mut self, _: &Looked) -> Result<()> {
        Ok(())
    }
    /// More for the status line.
    fn extra(&self) -> String {
        String::new()
    }
}

struct Record {
    prefix: PathBuf,
    seconds: f64,
}

/// When to show the status: every 100 ms, printed every second.
struct Ticker {
    shown: Instant,
    printed: Instant,
}

impl Ticker {
    fn new() -> Self {
        Ticker {
            shown: Instant::now(),
            printed: Instant::now(),
        }
    }

    /// None: not yet; else whether to print it too.
    fn due(&mut self) -> Option<bool> {
        if self.shown.elapsed() < Duration::from_millis(100) {
            return None;
        }
        self.shown = Instant::now();
        let print = self.printed.elapsed() >= Duration::from_secs(1);
        if print {
            self.printed = Instant::now();
        }
        Some(print)
    }
}

/// Watches `src` until it ends or the receiver stops, recording its banks as they go when asked. A watch is made
/// again whenever its carrier offset or band has to change.
fn watch_loop(
    src: &mut dyn Source,
    antennas: Antennas,
    full: Full,
    mut record: Option<Record>,
    out: &Arc<Out>,
) -> Result<()> {
    let two = src.two();
    let antennas = if two { antennas } else { Antennas::Off };
    let name = src.name();
    let mut watch: Option<Watch> = None;
    let mut band = Band::Wide;
    let mut rec: Option<Recorder> = None;
    let (mut a, mut b) = (Vec::new(), Vec::new());
    let mut ticker = Ticker::new();
    while let Some(t) = src.next(&mut a, &mut b)? {
        if let Some(r) = record.take() {
            rec = Some(Recorder::create(
                &r.prefix,
                two,
                FS,
                t.centre_hz,
                t.shift_hz,
                r.seconds,
            )?);
            eprintln!(
                "hdzrx: recording to {}",
                r.prefix.with_extension("cs16").display()
            );
        }
        if let Some(r) = &mut rec {
            if !r.bank(&a, two.then_some(&b[..]), t.gain_db)? {
                eprintln!(
                    "hdzrx: recorded {}",
                    rec.take().unwrap().finish()?.display()
                );
            }
        }
        let w = match &mut watch {
            Some(w) if w.setup().shift_hz == t.shift_hz && w.setup().band == band => w,
            _ => {
                watch = None; // (its threads end first)
                eprintln!(
                    "hdzrx: decoding, carrier {:+.3} MHz from the centre, {}, {} band",
                    t.shift_hz / 1e6,
                    match antennas {
                        Antennas::Off => "one antenna",
                        Antennas::Combine => "two antennas combined",
                        Antennas::Best => "the better antenna at a time",
                    },
                    hdz::band::band_name(band)
                );
                let setup = watch::Setup {
                    shift_hz: t.shift_hz,
                    antennas,
                    band,
                    full,
                };
                watch.insert(Watch::new(setup, out.settings.clone(), out.sink()))
            }
        };
        let looked = w.bank(if two {
            Samples::Two(&mut a, &mut b)
        } else {
            Samples::One(&mut a)
        });
        if w.band() != band {
            band = w.band();
            eprintln!(
                "hdzrx: the VTX is in the {} band",
                hdz::band::band_name(band)
            );
        }
        src.looked(&looked)?;
        if let Some(print) = ticker.due() {
            out.show(&name, &w.status(), &src.extra(), print);
        }
    }
    if let Some(r) = rec {
        eprintln!("hdzrx: recorded {}", r.finish()?.display());
    }
    match watch {
        // the end of the stream: what is queued decoded, the last status shown
        Some(w) if !out.stopped() => {
            out.show(&name, &w.finish(), " | the end", true);
        }
        _ => {}
    }
    Ok(())
}

// ---- the adapter ----

/// The adapter, streaming. The stream thread only copies each bank into a queue (a stall there misses the chip's
/// deadline); the banks are taken from it on the caller's thread.
struct Adapter {
    rx: wsdr::Receiver,
    s: wsdr::RxSettings,
    q: Arc<Queue<Bank>>,
    bufs: Arc<Pool<Vec<u8>>>,
    /// banks lost to a full queue
    late: Arc<AtomicU64>,
}

struct Bank {
    data: Vec<u8>,
    meta: wsdr::BankMeta,
}

impl Adapter {
    /// Found, put on USB 3 and opened at 40 MS/s (the stream not yet started).
    fn open(bus: Option<i32>, port: Option<&str>, s: wsdr::RxSettings) -> Result<Adapter> {
        let found = wsdr::list_adapters().context("listing USB devices")?;
        let pick = found
            .iter()
            .find(|a| bus.is_none_or(|b| a.bus as i32 == b) && port.is_none_or(|p| a.port == p))
            .cloned();
        let Some(a) = pick else {
            bail!(
                "no supported adapter found{} (an RTL8812BU: TP-Link Archer T4U v3, T3U, T3U Plus, or Realtek's \
                 own 0bda:b812)",
                if found.is_empty() { "" } else { " at that bus/port" }
            );
        };
        eprintln!(
            "hdzrx: adapter {:04x}:{:04x} on bus {} port {} ({:?})",
            a.vid, a.pid, a.bus, a.port, a.speed
        );
        let a = if a.superspeed() {
            a
        } else {
            eprintln!("hdzrx: switching the adapter to USB 3 ...");
            wsdr::ensure_usb3(&a, Duration::from_secs(8)).context(
                "the adapter would not switch to USB 3: plug it into a USB 3 port (HDZero needs 160 MB/s)",
            )?
        };
        let rx = wsdr::Receiver::open(a.rtl_pid, &s, Some(a.bus), Some(&a.port)).map_err(|e| {
            let hint = match e.kind {
                wsdr::OpenErrorKind::PermissionDenied => {
                    "\n  install the udev rule (udev/70-hdzrx.rules; on NixOS: programs.hdzrx.enable) and replug \
                     the adapter"
                }
                wsdr::OpenErrorKind::Busy => {
                    "\n  another program or the rtw88_8822bu driver holds it: `sudo modprobe -r rtw88_8822bu` (or \
                     blacklist it)"
                }
                _ => "",
            };
            anyhow::anyhow!("opening the adapter: {}{hint}", e.message)
        })?;
        let caps = rx.caps();
        eprintln!(
            "hdzrx: {} on USB {}, {} path{}, gain up to {:.1} dB",
            caps.chip,
            if caps.superspeed { 3 } else { 2 },
            caps.paths,
            if caps.paths == 1 { "" } else { "s" },
            caps.gain_max
        );
        if !caps.superspeed {
            bail!("the adapter is on USB 2: HDZero's 40 MS/s needs USB 3 (a USB 3 port and cable, no USB 2 hub)");
        }
        Ok(Adapter {
            rx,
            s,
            q: Arc::new(Queue::new(256, Full::DropOldest)),
            bufs: Arc::new(Pool::new(256)),
            late: Arc::default(),
        })
    }

    /// The chip at 40 MS/s, wide, on `hz` at `gain_db`, never with its own gain control.
    fn settings(hz: f64, gain_db: f64, depth: i32) -> wsdr::RxSettings {
        wsdr::RxSettings {
            freq: hz,
            rate_sel: 1, // 40 MS/s
            wide: true,
            agc: false,
            gain_db,
            depth,
            ..Default::default()
        }
    }

    fn start(&mut self) -> Result<()> {
        let (q, bufs, late) = (self.q.clone(), self.bufs.clone(), self.late.clone());
        self.rx.start(move |data, meta| {
            let mut d = bufs.take();
            d.clear();
            d.extend_from_slice(data);
            q.push(
                Bank {
                    data: d,
                    meta: *meta,
                },
                |lost, _| {
                    late.fetch_add(1, Relaxed);
                    bufs.give(lost.data);
                },
            )
        })?;
        Ok(())
    }

    fn set(&mut self, f: impl FnOnce(&mut wsdr::RxSettings)) -> Result<()> {
        f(&mut self.s);
        Ok(self.rx.set(&self.s)?)
    }

    /// The next bank of the tuning set, waiting for one up to `wait` (banks of an earlier tuning, or before the
    /// chip came to 40 MS/s, go). None: none came. Give it back with `give`.
    fn bank(&mut self, wait: Duration) -> Result<Option<Bank>> {
        let t = Instant::now();
        while let Some(left) = wait.checked_sub(t.elapsed()) {
            let bank = match self.q.pop(Some(left)) {
                Ok(bank) => bank,
                Err(Empty::Timeout) => break,
                Err(Empty::Closed) => unreachable!("the adapter's queue is never closed"),
            };
            let m = &bank.meta;
            if m.fs == FS && (m.centre_hz + m.shift_hz - self.s.freq).abs() <= 1.0 {
                return Ok(Some(bank));
            }
            self.give(bank);
        }
        let st = self.rx.status()?;
        if matches!(st.state, wsdr::RxState::Lost | wsdr::RxState::Error) {
            bail!("the adapter stopped: {:?} {}", st.state, st.error);
        }
        Ok(None)
    }

    fn give(&self, bank: Bank) {
        self.bufs.give(bank.data);
    }

    fn stop(mut self) -> Result<()> {
        Ok(self.rx.stop()?)
    }
}

/// One bank of 64-bit LA words -> int16 I, Q (the 12-bit value × 16) of path A, and of path B when asked for.
fn unpack(bank: &[u8], cu: bool, a: &mut Vec<i16>, b: Option<&mut Vec<i16>>) {
    a.clear();
    match b {
        None => {
            for w in wsdr::words(bank) {
                a.extend_from_slice(&[wsdr::la_i(w) * 16, wsdr::la_q(w) * 16]);
            }
        }
        Some(b) => {
            b.clear();
            for w in wsdr::words(bank) {
                a.extend_from_slice(&[wsdr::la_i(w) * 16, wsdr::la_q(w) * 16]);
                b.extend_from_slice(&[wsdr::path_b_i(w, cu) * 16, wsdr::path_b_q(w, cu) * 16]);
            }
        }
    }
}

// ---- live ----

pub struct LiveOpts {
    pub hz: f64,
    pub gain: Option<f64>,
    pub record: Option<PathBuf>,
    pub record_seconds: f64,
    pub bus: Option<i32>,
    pub port: Option<String>,
    pub antennas: Antennas,
}

struct Live {
    ad: Adapter,
    two: bool,
    /// None: the gain given
    auto: Option<AutoGain>,
    /// the gain the last bank was taken at (-1 while a change is under way)
    bank_gain_db: f64,
    stop: Arc<AtomicBool>,
}

impl Source for Live {
    fn name(&self) -> String {
        let hz = self.ad.s.freq;
        let name = channels::name_of(hz).map_or(String::new(), |n| format!("{n} "));
        format!("{name}{:.0} MHz", hz / 1e6)
    }

    fn two(&self) -> bool {
        self.two
    }

    fn next(&mut self, a: &mut Vec<i16>, b: &mut Vec<i16>) -> Result<Option<Tuning>> {
        while !self.stop.load(Relaxed) {
            let Some(bank) = self.ad.bank(Duration::from_millis(200))? else {
                continue;
            };
            let m = bank.meta;
            unpack(&bank.data, m.cu, a, self.two.then_some(b));
            self.ad.give(bank);
            self.bank_gain_db = m.gain_db;
            return Ok(Some(Tuning {
                centre_hz: m.centre_hz,
                shift_hz: m.shift_hz,
                gain_db: self.ad.s.gain_db,
            }));
        }
        Ok(None)
    }

    fn looked(&mut self, l: &Looked) -> Result<()> {
        let Some(auto) = &mut self.auto else {
            return Ok(());
        };
        if let Some(db) = auto.bank(self.bank_gain_db, l, FS) {
            eprintln!(
                "hdzrx: gain {:.0} -> {db:.0} dB (level {:.0})",
                self.ad.s.gain_db,
                auto.read()
            );
            self.ad.set(|s| s.gain_db = db)?;
        }
        Ok(())
    }

    fn extra(&self) -> String {
        let mut extra = format!(" | gain {:.0} dB", self.ad.s.gain_db);
        if let Ok(rs) = self.ad.rx.status() {
            let lost = self.ad.late.load(Relaxed) + rs.mid_drops;
            if lost > 0 || rs.restarts > 0 {
                extra += &format!(" | banks lost {lost} restarts {}", rs.restarts);
            }
        }
        extra
    }
}

pub fn live(o: LiveOpts, out: Arc<Out>) -> Result<()> {
    // 31 ms of transfers posted: rides out a busy host (fpvDROID's for a 40 MS/s watch)
    let s = Adapter::settings(o.hz, o.gain.unwrap_or(HdzGain::START), 768);
    let mut ad = Adapter::open(o.bus, o.port.as_deref(), s)?;
    let caps = ad.rx.caps();
    let auto = o
        .gain
        .is_none()
        .then(|| AutoGain::new(caps.gain_max, caps.gain_step));
    if let Some(g) = &auto {
        ad.set(|s| s.gain_db = g.gain())?;
    }
    ad.start()?;
    let mut src = Live {
        ad,
        two: caps.paths >= 2 && o.antennas != Antennas::Off,
        auto,
        bank_gain_db: -1.0,
        stop: out.stop.clone(),
    };
    let record = o.record.map(|prefix| Record {
        prefix,
        seconds: o.record_seconds,
    });
    watch_loop(&mut src, o.antennas, Full::DropOldest, record, &out)?;
    src.ad.stop()
}

// ---- replay ----

pub struct ReplayOpts {
    pub file: PathBuf,
    pub b: Option<PathBuf>,
    pub offset: Option<f64>,
    pub fs: Option<f64>,
    pub fast: bool,
    pub repeat: bool,
    pub antennas: Antennas,
}

/// A recording, a bank at a time: in real time, or as fast as the watch takes it.
struct Replay {
    o: ReplayOpts,
    b: Option<PathBuf>,
    tuning: Tuning,
    ra: Cs16Reader,
    rb: Option<Cs16Reader>,
    t0: Instant,
    banks: u64,
    stop: Arc<AtomicBool>,
}

impl Replay {
    const PAIRS: usize = wsdr::BANK_SAMPLES;

    /// From the start.
    fn rewind(&mut self) -> Result<()> {
        self.ra = Cs16Reader::open(&self.o.file)?;
        self.rb = self.b.as_deref().map(Cs16Reader::open).transpose()?;
        (self.t0, self.banks) = (Instant::now(), 0);
        Ok(())
    }
}

impl Source for Replay {
    fn name(&self) -> String {
        self.o
            .file
            .file_name()
            .unwrap_or_default()
            .to_string_lossy()
            .into_owned()
    }

    fn two(&self) -> bool {
        self.b.is_some()
    }

    fn next(&mut self, a: &mut Vec<i16>, b: &mut Vec<i16>) -> Result<Option<Tuning>> {
        loop {
            if self.stop.load(Relaxed) {
                return Ok(None);
            }
            let more = self.ra.read(Self::PAIRS, a)?
                && match &mut self.rb {
                    Some(r) => r.read(Self::PAIRS, b)? && b.len() == a.len(),
                    None => true,
                };
            if more {
                break;
            }
            if !self.o.repeat {
                return Ok(None);
            }
            self.rewind()?;
        }
        self.banks += 1;
        if !self.o.fast {
            let due =
                self.t0 + Duration::from_secs_f64(self.banks as f64 * Self::PAIRS as f64 / FS);
            if let Some(wait) = due.checked_duration_since(Instant::now()) {
                std::thread::sleep(wait);
            }
        }
        Ok(Some(self.tuning))
    }
}

pub fn replay(o: ReplayOpts, out: Arc<Out>) -> Result<()> {
    let meta = recording::read_meta(&o.file);
    let fs = match (o.fs, &meta) {
        (Some(fs), _) => fs,
        (None, Ok(m)) => m.sample_rate,
        (None, Err(e)) => bail!("{e:#}: give --fs and --offset"),
    };
    if fs != FS {
        bail!(
            "the recording is at {:.1} MS/s: the HDZero decoder needs 40 MS/s",
            fs / 1e6
        );
    }
    let shift_hz = match (o.offset, &meta) {
        (Some(x), _) => x,
        (None, Ok(m)) => m.shift_hz,
        (None, Err(e)) => bail!("{e:#}: give --offset"),
    };
    let b = (o.antennas != Antennas::Off)
        .then(|| {
            o.b.clone()
                .or_else(|| meta.as_ref().ok().and_then(|m| m.path_b.clone()))
        })
        .flatten();
    let tuning = Tuning {
        centre_hz: meta.as_ref().map_or(0.0, |m| m.centre_hz),
        shift_hz,
        gain_db: 0.0,
    };
    let ra = Cs16Reader::open(&o.file)?;
    let rb = b.as_deref().map(Cs16Reader::open).transpose()?;
    // as fast as the decoder goes: nothing lost to the watch's queues
    let full = if o.fast { Full::Wait } else { Full::DropOldest };
    let antennas = o.antennas;
    let mut src = Replay {
        o,
        b,
        tuning,
        ra,
        rb,
        t0: Instant::now(),
        banks: 0,
        stop: out.stop.clone(),
    };
    watch_loop(&mut src, antennas, full, None, &out)
}

// ---- scan ----

/// Each HDZero channel in turn: 30 ms of its samples through a fresh front end, listed if that locks (fpvDROID
/// radio/hdz_scan.cpp try_hdz).
pub fn scan(bus: Option<i32>, port: Option<String>, stop: Arc<AtomicBool>) -> Result<()> {
    const CAPTURE: usize = (0.03 * FS) as usize;
    let s = Adapter::settings(
        channels::CHANNELS[0].hz,
        24.0,
        wsdr::RxSettings::default().depth,
    );
    let mut ad = Adapter::open(bus, port.as_deref(), s)?;
    ad.start()?;
    let mut found = Vec::new();
    let (mut a, mut iq) = (Vec::new(), Vec::new());
    for ch in &channels::CHANNELS {
        if stop.load(Relaxed) {
            break;
        }
        ad.set(|s| s.freq = ch.hz)?;
        let t0 = Instant::now();
        let (mut skip, mut centre, mut shift) = (4, 0.0, 0.0);
        iq.clear();
        while iq.len() / 2 < CAPTURE && t0.elapsed() < Duration::from_secs(3) && !stop.load(Relaxed)
        {
            let Some(bank) = ad.bank(Duration::from_millis(100))? else {
                continue;
            };
            if skip > 0 {
                skip -= 1; // the chip settling on the new channel
            } else {
                let m = &bank.meta;
                (centre, shift) = (m.centre_hz, m.shift_hz);
                unpack(&bank.data, m.cu, &mut a, None);
                iq.extend_from_slice(&a);
            }
            ad.give(bank);
        }
        if iq.len() / 2 < CAPTURE {
            eprintln!("{:3} {:.0} MHz: no samples", ch.name, ch.hz / 1e6);
            continue;
        }
        let pairs = iq.len() / 2;
        let probe = pairs.min(hdz::BandProbe::PAIRS);
        let band = hdz::band_shown(probe, |i| {
            Cf::new(iq[2 * i] as f32 / 16.0, iq[2 * i + 1] as f32 / 16.0)
        })
        .unwrap_or(Band::Wide);
        let mut fe = hdz::FrontEnd::new(shift, AVG_CYCLES, hdz::Antennas::One, band);
        fe.push(&iq, pairs, &mut |_, _, _, _| {}, None);
        let st = fe.status();
        let level = HdzLevel::look(&iq, None).read().a;
        eprintln!(
            "{:3} {:.0} MHz (centre {:.0}): {} (level {level:.0})",
            ch.name,
            ch.hz / 1e6,
            centre / 1e6,
            if st.locked {
                format!(
                    "HDZero, EVM {:.1} dB{}",
                    st.evm_db,
                    if band == Band::Narrow {
                        ", narrow band (540p60)"
                    } else {
                        ""
                    }
                )
            } else {
                "nothing".into()
            },
        );
        if st.locked {
            found.push(format!(
                "{} ({:.0} MHz, EVM {:.1} dB)",
                ch.name,
                ch.hz / 1e6,
                st.evm_db
            ));
        }
    }
    ad.stop()?;
    if found.is_empty() {
        println!("no HDZero VTX found");
    } else {
        println!("HDZero on: {}", found.join(", "));
    }
    Ok(())
}
