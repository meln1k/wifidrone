//! One HDZero watch's decoder on its own threads (fpvDROID radio/hdz_watch.cpp). No single core keeps up with the
//! whole decoder on slower machines, so it runs as a pipeline:
//!
//! ```text
//! caller (bank)   unpacked samples: the level, the antenna (Best), the band while unlocked, resampled 40 -> 27 MS/s
//! antenna B       with Combine: B's delay and resampler (the caller waits for it: both must see the same banks)
//! front end       finds and corrects each symbol (FrontEndSync::push_sync)
//! equalizer       each frame's picture cells from the symbols, and the data link (OSD)
//! decode          the cells to an RGBX picture of the VTX's mode, a frame or a strip at a time
//! ```
//!
//! Each queue loses its oldest entry when full and never waits (but B's), so a slow stage costs pictures, never the
//! adapter's deadline. A watch is made for one carrier offset, band and use of the antennas: the caller makes another
//! when one of those changes.

use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU64, AtomicUsize, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use hdz::{
    AntennaPrep, AntennaSelect, Band, BandProbe, Cf, EqBatch, Equalizer, FrontEnd, HideState, Mode,
    Osd, Resampler,
};

use crate::gain::{HdzLevel, Looked};
use crate::queue::Queue;
use crate::Antennas;

const FS: f64 = 40e6;
/// scattered-pilot cycles the front end's channel estimate averages
const AVG_CYCLES: i32 = 8;
/// picture rows (8 lines each) of a strip, ~2 ms of picture
pub const STRIP_ROWS: i32 = 10;
const POP: Duration = Duration::from_millis(200);
/// room ahead of antenna B's samples for its delay (AntennaPrep::process_ahead)
const B_LEAD: usize = 2 * AntennaPrep::SKEW;

/// What the watch's owner may change while it runs.
pub struct Settings {
    pub strips: AtomicBool,
    pub hide: AtomicBool,
}

#[derive(Clone, Copy, Debug)]
pub struct Setup {
    /// where the carrier is from the stream's centre
    pub shift_hz: f64,
    pub antennas: Antennas,
    pub band: Band,
}

/// Lines y0..y1 of the picture are new (the whole picture is there, the lines below as the frames before left them).
pub struct Frame<'a> {
    pub rgbx: &'a [u8],
    pub mode: &'static Mode,
    pub y0: usize,
    pub y1: usize,
    /// these are the picture's last lines: a whole frame is in
    pub finished: bool,
}

pub type FrameSink = Arc<dyn Fn(&Frame) + Send + Sync>;

/// The watch as the status shows it.
#[derive(Clone, Debug)]
pub struct Status {
    pub fe: hdz::Status,
    pub band: Band,
    pub antennas: Antennas,
    /// Best: the antenna receiving (0 = A, 1 = B)
    pub active: Option<usize>,
    pub switches: u64,
    pub level_a: f64,
    pub level_b: f64,
    pub fps: f32,
    pub osd: Osd,
    /// lost to full queues: blocks of samples, batches of symbols, frames
    pub dropped: [u64; 3],
    /// each thread's share of its time spent working, over the last second: the caller (resampling), antenna B,
    /// front end, equalizer, decode
    pub load: [f32; 5],
}

impl Status {
    /// The VTX's mode where its status packet names one the decoder does not take (no frame comes then).
    pub fn undecoded(&self) -> Option<&'static str> {
        hdz::undecoded_mode(&self.osd).map(|m| m.name)
    }
    pub fn mode_name(&self) -> &'static str {
        self.undecoded().unwrap_or(self.fe.mode.name)
    }
    /// "4:3" or "16:9" as the VTX says it, once known
    pub fn aspect(&self) -> Option<&'static str> {
        hdz::picture_aspect(self.fe.mode, &self.osd)
    }
    /// The flight controller's name ("BTFL"), from the VTX's status packet.
    pub fn fc(&self) -> String {
        if !self.osd.have_status {
            return String::new();
        }
        self.osd.status[1..5]
            .iter()
            .filter(|c| c.is_ascii_graphic())
            .map(|&c| c as char)
            .collect()
    }
}

struct Block {
    y: Vec<Cf>,
    y_b: Vec<Cf>,
    /// antenna B's bank on its way to its resampler: B_LEAD values of room, then the bank
    iq_b: Vec<i16>,
}

struct Batch {
    /// a new front end's equalizer, with its first batch
    eq: Option<Equalizer>,
    syms: EqBatch,
    /// batches before this one were lost: the frame in progress is lost
    gap: bool,
}

struct Cells {
    cells: Vec<u8>,
    mode: &'static Mode,
    row0: i32,
    row1: i32,
}

/// What the threads share.
struct Shared {
    setup: Setup,
    settings: Arc<Settings>,
    stop: AtomicBool,
    bq: Queue<Block>,
    fq: Queue<Block>,
    eq: Queue<Batch>,
    dq: Queue<Cells>,
    batches: Mutex<Vec<EqBatch>>,
    fe_locked: AtomicBool,
    fe_reading: Mutex<f32>,
    stat: Mutex<hdz::Status>,
    osd: Mutex<Osd>,
    level: Mutex<(f64, f64)>,
    active: AtomicUsize,
    switches: AtomicU64,
    decoded: AtomicU64,
    fps: Mutex<f32>,
    last_frame_ms: AtomicI64,
    /// busy nanoseconds of each thread (Status::load's order) since the watch began
    busy: [AtomicU64; 5],
    born: Instant,
    load: Mutex<([u64; 5], Instant, [f32; 5])>,
}

/// Counts a thread's busy time.
fn busy<T>(sh: &Shared, i: usize, f: impl FnOnce() -> T) -> T {
    let t = Instant::now();
    let r = f();
    sh.busy[i].fetch_add(t.elapsed().as_nanos() as u64, Relaxed);
    r
}

pub struct Watch {
    sh: Arc<Shared>,
    threads: Vec<JoinHandle<()>>,
    // the caller's (bank)
    rs: Resampler,
    sel: AntennaSelect,
    probe: BandProbe,
    band: Band,
    lv: HdzLevel,
}

impl Watch {
    pub fn new(setup: Setup, settings: Arc<Settings>, sink: FrameSink) -> Watch {
        let sh = Arc::new(Shared {
            setup,
            settings,
            stop: AtomicBool::new(false),
            bq: Queue::new(16),
            fq: Queue::new(256),
            eq: Queue::new(256),
            dq: Queue::new(4),
            batches: Mutex::new(Vec::new()),
            fe_locked: AtomicBool::new(false),
            fe_reading: Mutex::new(0.0),
            stat: Mutex::new(hdz::Status::default()),
            osd: Mutex::new(Osd::default()),
            level: Mutex::new((0.0, 0.0)),
            active: AtomicUsize::new(0),
            switches: AtomicU64::new(0),
            decoded: AtomicU64::new(0),
            fps: Mutex::new(0.0),
            last_frame_ms: AtomicI64::new(-1),
            busy: Default::default(),
            born: Instant::now(),
            load: Mutex::new(([0; 5], Instant::now(), [0.0; 5])),
        });
        let mut threads = Vec::new();
        let spawn = |name: &str, f: Box<dyn FnOnce() + Send>| {
            std::thread::Builder::new()
                .name(name.into())
                .spawn(f)
                .expect("a watch thread")
        };
        if setup.antennas == Antennas::Combine {
            let s = sh.clone();
            threads.push(spawn(
                "hdz antenna b",
                Box::new(move || resample_b_loop(&s)),
            ));
        }
        let s = sh.clone();
        threads.push(spawn("hdz front end", Box::new(move || frontend_loop(&s))));
        let s = sh.clone();
        threads.push(spawn("hdz equalizer", Box::new(move || equalize_loop(&s))));
        let s = sh.clone();
        threads.push(spawn("hdz decode", Box::new(move || decode_loop(&s, sink))));
        Watch {
            sh,
            threads,
            rs: Resampler::new(setup.shift_hz, setup.band),
            sel: AntennaSelect::new(),
            probe: BandProbe::new(),
            band: setup.band,
            lv: HdzLevel::default(),
        }
    }

    pub fn setup(&self) -> Setup {
        self.sh.setup
    }

    /// One bank of the watch: interleaved int16 I, Q (the 12-bit value × 16) of antenna A, and of B when the watch
    /// uses it. Returns the bank's level sums, for the gain.
    pub fn bank(&mut self, a: &mut [i16], b: Option<&mut [i16]>) -> Looked {
        let t = Instant::now();
        let looked = self.bank_in(a, b);
        self.sh.busy[0].fetch_add(t.elapsed().as_nanos() as u64, Relaxed);
        looked
    }

    fn bank_in(&mut self, a: &mut [i16], b: Option<&mut [i16]>) -> Looked {
        let setup = self.sh.setup;
        let pairs = a.len() / 2;
        let b = if setup.antennas == Antennas::Off {
            None
        } else {
            b
        };
        let looked = HdzLevel::look(a, b.as_deref());
        self.lv.add(&looked);
        if let Some(r) = self.lv.stretch(FS) {
            *self.sh.level.lock().unwrap() = (r.a, r.b);
        }
        let locked = self.sh.fe_locked.load(Relaxed);
        let mut b = b;
        if setup.antennas == Antennas::Best {
            if let Some(b) = b.as_deref_mut() {
                let reading = *self.sh.fe_reading.lock().unwrap();
                self.sel.process(a, b, pairs, locked, reading);
                self.sh.active.store(self.sel.active(), Relaxed);
                self.sh.switches.store(self.sel.switches(), Relaxed);
            }
        }
        // A front end locks only to its own band's symbols: while it has none, the band the samples show
        if locked {
            self.probe.locked();
        } else {
            let b_for_probe = if setup.antennas == Antennas::Best {
                None
            } else {
                b.as_deref()
            };
            self.band = self.probe.push(self.band, a, b_for_probe, pairs);
        }
        let mut y = vec![Cf::default(); self.rs.capacity(pairs)];
        let n = self.rs.process(a, pairs, &mut y);
        y.truncate(n);
        match (setup.antennas, b) {
            (Antennas::Combine, Some(b)) => {
                let mut iq_b = Vec::with_capacity(B_LEAD + b.len());
                iq_b.resize(B_LEAD, 0);
                iq_b.extend_from_slice(b);
                self.sh.bq.push_waiting(
                    Block {
                        y,
                        y_b: Vec::new(),
                        iq_b,
                    },
                    &self.sh.stop,
                );
            }
            _ => to_front_end(
                &self.sh,
                Block {
                    y,
                    y_b: Vec::new(),
                    iq_b: Vec::new(),
                },
            ),
        }
        looked
    }

    /// The band the samples show while the front end has no lock: another than `setup().band` means the watch must
    /// be made again for it.
    pub fn band(&self) -> Band {
        self.band
    }

    /// Waits until every queue is empty (for a recording played faster than real time, so nothing is dropped).
    pub fn drain(&self) {
        let sh = &self.sh;
        while !(sh.bq.is_empty() && sh.fq.is_empty() && sh.eq.is_empty() && sh.dq.is_empty()) {
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    /// How deep the front end's queue is (a recording played fast waits while it is long).
    pub fn backlog(&self) -> usize {
        self.sh.bq.len() + self.sh.fq.len() + self.sh.eq.len()
    }

    /// Each thread's load, renewed once a second.
    fn load(&self) -> [f32; 5] {
        let mut l = self.sh.load.lock().unwrap();
        let dt = l.1.elapsed().as_secs_f64();
        if dt >= 1.0 || l.1 <= self.sh.born {
            let now: [u64; 5] = std::array::from_fn(|i| self.sh.busy[i].load(Relaxed));
            for i in 0..5 {
                l.2[i] = ((now[i] - l.0[i]) as f64 / 1e9 / dt.max(1e-3)) as f32;
            }
            l.0 = now;
            l.1 = Instant::now();
        }
        l.2
    }

    pub fn status(&self) -> Status {
        let sh = &self.sh;
        let (level_a, level_b) = *sh.level.lock().unwrap();
        Status {
            fe: *sh.stat.lock().unwrap(),
            band: sh.setup.band,
            antennas: sh.setup.antennas,
            active: (sh.setup.antennas == Antennas::Best).then(|| sh.active.load(Relaxed)),
            switches: sh.switches.load(Relaxed),
            level_a,
            level_b,
            fps: *sh.fps.lock().unwrap(),
            osd: sh.osd.lock().unwrap().clone(),
            dropped: [sh.fq.dropped(), sh.eq.dropped(), sh.dq.dropped()],
            load: self.load(),
        }
    }
}

impl Drop for Watch {
    fn drop(&mut self) {
        self.sh.stop.store(true, Relaxed);
        for q in [
            &self.sh.bq as &dyn Wake,
            &self.sh.fq,
            &self.sh.eq,
            &self.sh.dq,
        ] {
            q.wake_all();
        }
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

trait Wake {
    fn wake_all(&self);
}
impl<T> Wake for Queue<T> {
    fn wake_all(&self) {
        self.wake();
    }
}

fn to_front_end(sh: &Shared, blk: Block) {
    // the front end is behind: its oldest block goes (it locks again), the writer never waits
    sh.fq.push(blk, |_, _| {});
}

fn resample_b_loop(sh: &Shared) {
    let mut rs = Resampler::new(sh.setup.shift_hz, sh.setup.band);
    let mut prep = AntennaPrep::new();
    while !sh.stop.load(Relaxed) {
        let Some(mut blk) = sh.bq.pop(POP, &sh.stop) else {
            continue;
        };
        busy(sh, 1, || {
            let pairs = (blk.iq_b.len() - B_LEAD) / 2;
            let at = prep.process_ahead(&mut blk.iq_b, pairs);
            let mut y_b = vec![Cf::default(); rs.capacity(pairs)];
            rs.process(&blk.iq_b[at..], pairs, &mut y_b);
            // the same count as A's by construction: both resamplers see the same banks
            y_b.resize(blk.y.len(), Cf::default());
            blk.y_b = y_b;
        });
        blk.iq_b = Vec::new();
        to_front_end(sh, blk);
    }
}

fn frontend_loop(sh: &Shared) {
    let mut fe: Option<hdz::FrontEndSync> = None;
    let mut new_eq: Option<Equalizer> = None;
    let publish = |st: hdz::Status| {
        *sh.stat.lock().unwrap() = st;
        sh.fe_locked.store(st.locked, Relaxed);
        *sh.fe_reading.lock().unwrap() = st.ant_snr_db[0];
    };
    while !sh.stop.load(Relaxed) {
        let Some(blk) = sh.fq.pop(POP, &sh.stop) else {
            // no samples for a while (the stream stalled): the old front end and its status go
            if fe.take().is_some() {
                publish(hdz::Status::default());
            }
            continue;
        };
        let two = !blk.y_b.is_empty();
        let sync = fe.get_or_insert_with(|| {
            let (sync, eq) = FrontEnd::new(
                sh.setup.shift_hz,
                AVG_CYCLES,
                if two { 2 } else { 1 },
                sh.setup.band,
            )
            .split();
            new_eq = Some(eq);
            sync
        });
        let mut syms = sh.batches.lock().unwrap().pop().unwrap_or_default();
        syms.clear();
        busy(sh, 2, || {
            sync.push_sync(&blk.y, &mut syms, two.then_some(&blk.y_b[..]))
        });
        publish(sync.status());
        if syms.is_empty() {
            sh.batches.lock().unwrap().push(syms);
            continue;
        }
        // the equalizer is behind: its oldest batch goes, and the one after it knows that symbols are missing
        sh.eq.push(
            Batch {
                eq: new_eq.take(),
                syms,
                gap: false,
            },
            |lost, next| {
                if next.eq.is_none() {
                    next.eq = lost.eq;
                }
                next.gap = true;
                sh.batches.lock().unwrap().push(lost.syms);
            },
        );
    }
}

fn equalize_loop(sh: &Shared) {
    let mut eq: Option<Equalizer> = None;
    let mut link_packets = u64::MAX;
    let mut done: Vec<EqBatch> = Vec::new();
    let mut on_cells = |cells: &[u8], mode: &'static Mode, row0: i32, row1: i32| {
        let f = Cells {
            cells: cells.to_vec(),
            mode,
            row0,
            row1,
        };
        // the decoder is behind: a strip joins the one before it while that is still queued
        sh.dq.push_merging(
            f,
            |ahead, next| {
                if ahead.mode != next.mode || ahead.row1 != next.row0 {
                    return Some(next);
                }
                ahead.cells.extend_from_slice(&next.cells);
                ahead.row1 = next.row1;
                None
            },
            |_, _| {},
        );
    };
    while !sh.stop.load(Relaxed) {
        let Some(b) = sh.eq.pop(POP, &sh.stop) else {
            continue;
        };
        if let Some(new) = b.eq {
            eq = Some(new);
            link_packets = u64::MAX;
        }
        let Some(e) = eq.as_mut() else { continue };
        if b.gap {
            e.equalize_gap();
        }
        e.set_strips(if sh.settings.strips.load(Relaxed) {
            STRIP_ROWS
        } else {
            0
        });
        e.set_doubt(sh.settings.hide.load(Relaxed));
        busy(sh, 3, || e.equalize(b.syms, &mut on_cells, &mut done));
        if e.osd().packets != link_packets {
            link_packets = e.osd().packets;
            *sh.osd.lock().unwrap() = e.osd().clone();
        }
        sh.batches.lock().unwrap().append(&mut done);
    }
}

fn decode_loop(sh: &Shared, sink: FrameSink) {
    let mut pic = vec![0u8; hdz::mode::MAX_W as usize * hdz::mode::MAX_H as usize * 4];
    let mut shape: Option<&'static Mode> = None;
    let mut hidden = HideState::new();
    let mut hiding = false;
    let mut t_fps = Instant::now();
    let mut decoded_then = 0;
    while !sh.stop.load(Relaxed) {
        if let Some(f) = sh.dq.pop(POP, &sh.stop) {
            let t = Instant::now();
            let m = f.mode;
            let line = m.w as usize * 4;
            if shape != Some(m) {
                // another mode: black until its rows come
                pic[..line * m.h as usize].fill(0);
                shape = Some(m);
            }
            let (y0, y1) = (8 * f.row0 as usize, 8 * f.row1 as usize);
            let hide = sh.settings.hide.load(Relaxed);
            if hide && !hiding {
                hidden.clear(); // what it kept is of pictures long gone
            }
            hiding = hide;
            let rows = f.row1 - f.row0;
            let into = &mut pic[y0 * line..y1 * line];
            if hide {
                let mut h =
                    hidden.from(m, f.row0, hdz::blocks::HIDE_LIMIT, hdz::blocks::HIDE_COLOUR);
                hdz::decode_rows(m, &f.cells, into, 0, rows, None, Some(&mut h));
            } else {
                hdz::decode_rows(m, &f.cells, into, 0, rows, None, None);
            }
            let finished = f.row1 == m.rows;
            sink(&Frame {
                rgbx: &pic[..line * m.h as usize],
                mode: m,
                y0,
                y1,
                finished,
            });
            if finished {
                sh.decoded.fetch_add(1, Relaxed);
                sh.last_frame_ms.store(now_ms(), Relaxed);
            }
            sh.busy[4].fetch_add(t.elapsed().as_nanos() as u64, Relaxed);
        }
        let dt = t_fps.elapsed().as_secs_f64();
        if dt >= 1.0 {
            let decoded = sh.decoded.load(Relaxed);
            *sh.fps.lock().unwrap() = ((decoded - decoded_then) as f64 / dt) as f32;
            decoded_then = decoded;
            t_fps = Instant::now();
        }
    }
}

fn now_ms() -> i64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_millis() as i64)
}
