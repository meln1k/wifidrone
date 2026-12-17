//! The receiver's modes: watching live, replaying a recording, scanning the channels. Each runs on a worker thread
//! while the main thread runs the window (or waits for Ctrl-C).

use std::io::Write;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use anyhow::{bail, Context, Result};
use hdz::Band;

use crate::display::{OsdScreen, Screen};
use crate::gain::AutoGain;
use crate::queue::Queue;
use crate::recording::{self, Cs16Reader, Recorder};
use crate::watch::{self, FrameSink, Watch};
use crate::{channels, Antennas, Picture};

const FS: f64 = 40e6;

/// Where pictures and status go, and the stop flag every mode watches.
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

    pub fn stopped(&self) -> bool {
        self.stop.load(Relaxed) || self.screen.as_ref().is_some_and(|s| s.closed())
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

    /// The watch's status to the window (title, OSD, shape) and, once a second, to stderr.
    fn show(&self, what: &str, st: &watch::Status, extra: &str, print: bool) {
        let line = status_line(what, st, extra);
        if let Some(s) = &self.screen {
            s.set_title(format!("hdzrx: {line}"));
            s.set_aspect(
                st.aspect()
                    .map(|a| if a == "16:9" { 16.0 / 9.0 } else { 4.0 / 3.0 }),
            );
            let o = &st.osd;
            s.set_osd((self.show_osd && st.fe.locked && o.cols > 0).then(|| {
                OsdScreen {
                    cols: o.cols as usize,
                    rows: o.rows as usize,
                    cells: (0..o.rows as usize)
                        .flat_map(|r| o.cell[r][..o.cols as usize].to_vec())
                        .collect(),
                }
            }));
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
        if let Some(a) = st.aspect() {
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
    s += &format!(" | level {:.0}", st.level_a.max(st.level_b));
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

/// A watch made again whenever its carrier offset, band or use of the antennas has to change.
struct Watching {
    watch: Option<Watch>,
    band: Band,
    antennas: Antennas,
    out: Arc<Out>,
}

impl Watching {
    fn new(antennas: Antennas, out: &Arc<Out>) -> Self {
        Watching {
            watch: None,
            band: Band::Wide,
            antennas,
            out: out.clone(),
        }
    }

    /// The watch for a bank of a stream with this carrier offset (and two paths or one).
    fn for_bank(&mut self, shift_hz: f64, two_paths: bool) -> &mut Watch {
        let antennas = if two_paths {
            self.antennas
        } else {
            Antennas::Off
        };
        let stale = self.watch.as_ref().is_none_or(|w| {
            let s = w.setup();
            s.shift_hz != shift_hz || s.band != self.band || s.antennas != antennas
        });
        if stale {
            self.watch = None; // (its threads end first)
            eprintln!(
                "hdzrx: decoding, carrier {:+.3} MHz from the centre, {}, {} band",
                shift_hz / 1e6,
                match antennas {
                    Antennas::Off => "one antenna",
                    Antennas::Combine => "two antennas combined",
                    Antennas::Best => "the better antenna at a time",
                },
                hdz::band::band_name(self.band)
            );
            let setup = watch::Setup {
                shift_hz,
                antennas,
                band: self.band,
            };
            self.watch = Some(Watch::new(
                setup,
                self.out.settings.clone(),
                self.out.sink(),
            ));
        }
        self.watch.as_mut().unwrap()
    }

    /// After a bank: the VTX turned out to be in the other band.
    fn check_band(&mut self) {
        if let Some(w) = &self.watch {
            if w.band() != self.band {
                eprintln!(
                    "hdzrx: the VTX is in the {} band",
                    hdz::band::band_name(w.band())
                );
                self.band = w.band();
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

/// The adapter, found, put on USB 3 and opened at 40 MS/s.
fn open_adapter(
    bus: Option<i32>,
    port: Option<&str>,
    s: &wsdr::RxSettings,
) -> Result<wsdr::Receiver> {
    let found =
        wsdr::list_adapters().map_err(|e| anyhow::anyhow!("listing USB devices: {}", e.0))?;
    let pick = found
        .iter()
        .find(|a| bus.is_none_or(|b| a.bus as i32 == b) && port.is_none_or(|p| a.port == p))
        .cloned();
    let Some(a) = pick else {
        bail!(
            "no supported adapter found{} (an RTL8812BU: TP-Link Archer T4U v3, T3U, T3U Plus, or Realtek's own \
             0bda:b812)",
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
        wsdr::ensure_usb3(&a, Duration::from_secs(8))
            .map_err(|e| anyhow::anyhow!("{e}"))
            .context("the adapter would not switch to USB 3: plug it into a USB 3 port (HDZero needs 160 MB/s)")?
    };
    let rx = wsdr::Receiver::open(a.rtl_pid, s, Some(a.bus), Some(&a.port)).map_err(|e| {
        let hint = match e.kind {
            wsdr::OpenErrorKind::PermissionDenied => {
                "\n  install the udev rule (udev/70-hdzrx.rules; on NixOS: programs.hdzrx.enable) and replug the adapter"
            }
            wsdr::OpenErrorKind::Busy => {
                "\n  another program or the rtw88_8822bu driver holds it: `sudo modprobe -r rtw88_8822bu` (or blacklist it)"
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
    Ok(rx)
}

struct Bank {
    data: Vec<u8>,
    meta: wsdr::BankMeta,
}

pub fn live(o: LiveOpts, out: Arc<Out>) -> Result<()> {
    let mut s = wsdr::RxSettings {
        freq: o.hz,
        rate_sel: 1, // 40 MS/s
        wide: true,
        agc: false, // never the chip's own gain control
        gain_db: o.gain.unwrap_or(crate::gain::HdzGain::START),
        // 31 ms of transfers posted: rides out a busy host (fpvDROID's for a 40 MS/s watch)
        depth: 768,
        ..Default::default()
    };
    let mut rx = open_adapter(o.bus, o.port.as_deref(), &s)?;
    let caps = rx.caps();
    let mut gain = AutoGain::new(caps.gain_max, caps.gain_step);
    if o.gain.is_none() {
        s.gain_db = gain.gain();
    }
    rx.set(&s).map_err(|e| anyhow::anyhow!("{}", e.0))?;

    // The stream thread only copies (a stall there misses the chip's deadline); the rest is this thread's.
    let q = Arc::new(Queue::<Bank>::new(256));
    let late = Arc::new(AtomicU64::new(0));
    {
        let (q, late) = (q.clone(), late.clone());
        rx.start(move |data, meta| {
            q.push(
                Bank {
                    data: data.to_vec(),
                    meta: *meta,
                },
                |_, _| {
                    late.fetch_add(1, Relaxed);
                },
            )
        })
        .map_err(|e| anyhow::anyhow!("{}", e.0))?;
    }

    let name = channels::name_of(o.hz).map_or(String::new(), |n| format!("{n} "));
    let what = format!("{name}{:.0} MHz", o.hz / 1e6);
    let mut watching = Watching::new(o.antennas, &out);
    let mut rec: Option<Recorder> = None;
    let mut rec_wanted = o.record.clone();
    let (mut a, mut b) = (Vec::new(), Vec::new());
    let mut t_status = Instant::now();
    let mut t_print = Instant::now();
    while !out.stopped() {
        let Some(bank) = q.pop(Duration::from_millis(200), &out.stop) else {
            let st = rx.status();
            if matches!(st.state, wsdr::RxState::Lost | wsdr::RxState::Error) {
                bail!("the adapter stopped: {:?} {}", st.state, st.error);
            }
            continue;
        };
        let m = &bank.meta;
        // banks of an earlier tuning, or before the chip came to 40 MS/s
        if m.fs != FS || (m.centre_hz + m.shift_hz - o.hz).abs() > 1.0 {
            continue;
        }
        let two = m.paths >= 2 && o.antennas != Antennas::Off;
        unpack(&bank.data, m.cu, &mut a, two.then_some(&mut b));
        if let Some(prefix) = rec_wanted.take() {
            rec = Some(Recorder::create(
                &prefix,
                two,
                FS,
                m.centre_hz,
                m.shift_hz,
                o.record_seconds,
            )?);
            eprintln!(
                "hdzrx: recording to {}",
                prefix.with_extension("cs16").display()
            );
        }
        if let Some(r) = &mut rec {
            if !r.bank(&a, two.then_some(&b[..]), s.gain_db)? {
                let path = rec.take().unwrap().finish()?;
                eprintln!("hdzrx: recorded {}", path.display());
            }
        }
        let w = watching.for_bank(m.shift_hz, two);
        let looked = w.bank(&mut a, two.then_some(&mut b[..]));
        if o.gain.is_none() {
            if let Some(db) = gain.bank(m.gain_db, &looked, FS) {
                eprintln!(
                    "hdzrx: gain {:.0} -> {db:.0} dB (level {:.0})",
                    s.gain_db,
                    gain.read()
                );
                s.gain_db = db;
                rx.set(&s).map_err(|e| anyhow::anyhow!("{}", e.0))?;
            }
        }
        watching.check_band();
        if t_status.elapsed() >= Duration::from_millis(100) {
            t_status = Instant::now();
            let print = t_print.elapsed() >= Duration::from_secs(1);
            if print {
                t_print = Instant::now();
            }
            if let Some(w) = &watching.watch {
                let rs = rx.status();
                let mut extra = format!(" | gain {:.0} dB", s.gain_db);
                let lost = late.load(Relaxed) + rs.mid_drops;
                if lost > 0 || rs.restarts > 0 {
                    extra += &format!(" | banks lost {lost} restarts {}", rs.restarts);
                }
                out.show(&what, &w.status(), &extra, print);
            }
        }
    }
    if let Some(r) = rec.take() {
        eprintln!("hdzrx: recorded {}", r.finish()?.display());
    }
    drop(watching);
    rx.stop().map_err(|e| anyhow::anyhow!("{}", e.0))?;
    Ok(())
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
    let shift = match (o.offset, &meta) {
        (Some(x), _) => x,
        (None, Ok(m)) => m.shift_hz,
        (None, Err(e)) => bail!("{e:#}: give --offset"),
    };
    let b_path =
        o.b.clone()
            .or_else(|| meta.as_ref().ok().and_then(|m| m.path_b.clone()));
    let b_path = b_path.filter(|_| o.antennas != Antennas::Off);
    let what = o
        .file
        .file_name()
        .unwrap_or_default()
        .to_string_lossy()
        .into_owned();
    let mut watching = Watching::new(o.antennas, &out);
    const PAIRS: usize = wsdr::BANK_SAMPLES;
    let bank_s = PAIRS as f64 / FS;
    let (mut a, mut b) = (Vec::new(), Vec::new());
    let mut t_print = Instant::now();
    let mut t_status = Instant::now();
    'play: loop {
        let mut ra = Cs16Reader::open(&o.file)?;
        let mut rb = b_path.as_deref().map(Cs16Reader::open).transpose()?;
        let t0 = Instant::now();
        let mut banks = 0u64;
        while ra.read(PAIRS, &mut a)? {
            if out.stopped() {
                break 'play;
            }
            let two = match &mut rb {
                Some(r) => r.read(PAIRS, &mut b)? && b.len() == a.len(),
                None => false,
            };
            let w = watching.for_bank(shift, two);
            w.bank(&mut a, two.then_some(&mut b[..]));
            watching.check_band();
            banks += 1;
            if o.fast {
                // as fast as the decoder goes, without losing anything to its queues
                while watching.watch.as_ref().is_some_and(|w| w.backlog() > 8) {
                    std::thread::sleep(Duration::from_micros(200));
                }
            } else {
                let due = t0 + Duration::from_secs_f64(banks as f64 * bank_s);
                if let Some(wait) = due.checked_duration_since(Instant::now()) {
                    std::thread::sleep(wait);
                }
            }
            if t_status.elapsed() >= Duration::from_millis(100) {
                t_status = Instant::now();
                let print = t_print.elapsed() >= Duration::from_secs(1);
                if print {
                    t_print = Instant::now();
                }
                if let Some(w) = &watching.watch {
                    out.show(&what, &w.status(), "", print);
                }
            }
        }
        if !o.repeat {
            break;
        }
    }
    if let Some(w) = &watching.watch {
        w.drain();
        // (before the front end, with no samples for a while, lets its status go)
        out.show(&what, &w.status(), " | end of the recording", true);
    }
    // the window stays open on the last picture until it is closed
    while out.screen.is_some() && !out.stopped() {
        std::thread::sleep(Duration::from_millis(100));
    }
    Ok(())
}

// ---- scan ----

/// Each HDZero channel in turn: 30 ms of its samples through a fresh front end, listed if that locks (fpvDROID
/// radio/hdz_scan.cpp try_hdz).
pub fn scan(bus: Option<i32>, port: Option<String>, stop: Arc<AtomicBool>) -> Result<()> {
    const CAPTURE: usize = (0.03 * FS) as usize;
    let mut s = wsdr::RxSettings {
        freq: channels::CHANNELS[0].hz,
        rate_sel: 1,
        wide: true,
        agc: false,
        gain_db: 24.0,
        ..Default::default()
    };
    let mut rx = open_adapter(bus, port.as_deref(), &s)?;
    let q = Arc::new(Queue::<Bank>::new(512));
    {
        let q = q.clone();
        rx.start(move |data, meta| {
            q.push(
                Bank {
                    data: data.to_vec(),
                    meta: *meta,
                },
                |_, _| {},
            )
        })
        .map_err(|e| anyhow::anyhow!("{}", e.0))?;
    }
    let mut found = Vec::new();
    let (mut a, mut iq) = (Vec::new(), Vec::new());
    for ch in &channels::CHANNELS {
        if stop.load(Relaxed) {
            break;
        }
        s.freq = ch.hz;
        rx.set(&s).map_err(|e| anyhow::anyhow!("{}", e.0))?;
        let t0 = Instant::now();
        let (mut skip, mut centre, mut shift) = (4, 0.0, 0.0);
        iq.clear();
        while iq.len() / 2 < CAPTURE && t0.elapsed() < Duration::from_secs(3) {
            let Some(bank) = q.pop(Duration::from_millis(100), &stop) else {
                continue;
            };
            let m = &bank.meta;
            if m.fs != FS || (m.centre_hz + m.shift_hz - ch.hz).abs() > 1.0 {
                continue;
            }
            if skip > 0 {
                skip -= 1; // the chip settling on the new channel
                continue;
            }
            (centre, shift) = (m.centre_hz, m.shift_hz);
            unpack(&bank.data, m.cu, &mut a, None);
            iq.extend_from_slice(&a);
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
        let mut fe = hdz::FrontEnd::new(shift, 8, 1, band);
        fe.push(&iq, pairs, &mut |_, _, _, _| {}, None);
        let st = fe.status();
        let looked = crate::gain::HdzLevel::look(&iq, None);
        let level = (looked.power_a / (pairs / crate::gain::HdzLevel::STRIDE) as f64).sqrt();
        eprintln!(
            "{:3} {:.0} MHz (centre {:.0}): {} (level {:.0})",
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
            level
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
    rx.stop().map_err(|e| anyhow::anyhow!("{}", e.0))?;
    if found.is_empty() {
        println!("no HDZero VTX found");
    } else {
        println!("HDZero on: {}", found.join(", "));
    }
    Ok(())
}

use hdz::Cf;
