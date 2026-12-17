//! One HDZero watch's decoder on its own threads (fpvDROID radio/hdz_watch.cpp). No single core keeps up with the
//! whole decoder on slower machines, so it runs as a pipeline:
//!
//! ```text
//! caller (bank)   the level, the antenna (Best), the band while unlocked, resampled 40 -> 27 MS/s
//! antenna B       with Combine: B's delay and resampler (the caller waits for it: both must see the same banks)
//! front end       finds and corrects each symbol (FrontEndSync::push_sync)
//! equalizer       each frame's picture cells from the symbols, and the data link (OSD)
//! decode          the cells to an RGBX picture of the VTX's mode, a frame or a strip at a time
//! ```
//!
//! What a full queue does is the watch's `Full`: a live watch drops the oldest entry, so a slow stage costs pictures
//! and never the adapter's deadline; a recording decoded as fast as it goes waits, and loses nothing. A watch is made
//! for one carrier offset, band and use of the antennas: the caller makes another when one of those changes.

use std::num::NonZeroUsize;
use std::ops::Range;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use hdz::{
    AntennaPrep, AntennaSelect, Aspect, Band, BandProbe, Cf, EqBatch, Equalizer, FrontEnd,
    FrontEndSync, HideState, Mode, Osd, Resampler,
};

use crate::gain::{HdzLevel, Looked, Read};
use crate::queue::{Empty, Full, Pool, Queue};
use crate::Antennas;

use hdz::FS;
/// scattered-pilot cycles the front end's channel estimate averages
pub const AVG_CYCLES: i32 = 8;
/// picture rows (8 lines each) of a strip, ~2 ms of picture
const STRIP_ROWS: NonZeroUsize = NonZeroUsize::new(10).unwrap();
/// no samples for this long: the stream stalled, and the front end starts again with the next ones
const STALL: Duration = Duration::from_millis(200);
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
    /// Off: one antenna's samples come; Combine or Best: both
    pub antennas: Antennas,
    pub band: Band,
    pub full: Full,
}

/// A bank's samples: interleaved int16 I, Q (the 12-bit value × 16), of one antenna or of both (as `Setup::antennas`
/// says). Both are changed: the antenna in use is taken out of them in place.
pub enum Samples<'a> {
    One(&'a mut [i16]),
    Two(&'a mut [i16], &'a mut [i16]),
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

/// The watch's threads, for their loads.
#[derive(Clone, Copy)]
enum Stage {
    Resample,
    AntennaB,
    FrontEnd,
    Equalize,
    Decode,
}
const STAGES: usize = 5;

/// The watch as the status shows it.
#[derive(Clone, Debug)]
pub struct Status {
    pub fe: hdz::Status,
    pub band: Band,
    pub antennas: Antennas,
    /// Best: the antenna receiving (0 = A, 1 = B)
    pub active: Option<usize>,
    pub switches: u64,
    pub level: Read,
    /// whole frames decoded a second, over the last second
    pub fps: f32,
    pub osd: Osd,
    /// lost to full queues: blocks of samples, batches of symbols, frames
    pub dropped: [u64; 3],
    /// each thread's share of its time spent working, over the last second: the caller (resampling), antenna B,
    /// front end, equalizer, decode
    pub load: [f32; STAGES],
}

impl Status {
    /// The VTX's mode where its status packet names one the decoder does not take (no frame comes then).
    pub fn undecoded(&self) -> Option<&'static str> {
        hdz::undecoded_mode(&self.osd).map(|m| m.name)
    }
    pub fn mode_name(&self) -> &'static str {
        self.undecoded().unwrap_or(self.fe.mode.name)
    }
    /// The picture's shape as the VTX says it, once known.
    pub fn aspect(&self) -> Option<Aspect> {
        hdz::picture_aspect(self.fe.mode, &self.osd)
    }
    /// The flight controller's name ("BTFL"), from the VTX's status packet.
    pub fn fc(&self) -> String {
        let Some(status) = self.osd.status else {
            return String::new();
        };
        status[1..5]
            .iter()
            .filter(|c| c.is_ascii_graphic())
            .map(|&c| c as char)
            .collect()
    }
}

/// A bank's samples resampled for the front end, and antenna B's on their way.
struct Block {
    y: Vec<Cf>,
    b: BlockB,
}

enum BlockB {
    None,
    /// to B's resampler: B_LEAD values of room, then the bank
    Raw(Vec<i16>),
    Resampled(Vec<Cf>),
}

/// Symbols from the front end of generation `gen` (a new front end after a stall is the next one).
struct Batch {
    gen: u64,
    syms: EqBatch,
    /// batches before this one were lost: the frame in progress is lost
    gap: bool,
}

struct Cells {
    cells: Vec<u8>,
    mode: &'static Mode,
    rows: Range<usize>,
}

/// How busy each thread is, and the frames decoded: both read over the last second.
struct Meters {
    busy_ns: [AtomicU64; STAGES],
    decoded: AtomicU64,
    window: Mutex<Window>,
}

struct Window {
    t: Instant,
    busy_ns: [u64; STAGES],
    decoded: u64,
    load: [f32; STAGES],
    fps: f32,
}

impl Meters {
    fn new() -> Self {
        Meters {
            busy_ns: Default::default(),
            decoded: AtomicU64::new(0),
            window: Mutex::new(Window {
                t: Instant::now(),
                busy_ns: [0; STAGES],
                decoded: 0,
                load: [0.0; STAGES],
                fps: 0.0,
            }),
        }
    }

    /// `stage` worked from `since` until now.
    fn worked(&self, stage: Stage, since: Instant) {
        self.busy_ns[stage as usize].fetch_add(since.elapsed().as_nanos() as u64, Relaxed);
    }

    /// The loads and the frame rate, renewed once a second.
    fn read(&self) -> ([f32; STAGES], f32) {
        let mut w = self.window.lock().unwrap();
        let dt = w.t.elapsed().as_secs_f64();
        if dt >= 1.0 {
            for i in 0..STAGES {
                let now = self.busy_ns[i].load(Relaxed);
                w.load[i] = ((now - w.busy_ns[i]) as f64 / 1e9 / dt) as f32;
                w.busy_ns[i] = now;
            }
            let decoded = self.decoded.load(Relaxed);
            w.fps = ((decoded - w.decoded) as f64 / dt) as f32;
            w.decoded = decoded;
            w.t = Instant::now();
        }
        (w.load, w.fps)
    }
}

/// What the threads share.
struct Shared {
    setup: Setup,
    settings: Arc<Settings>,
    bq: Queue<Block>,
    fq: Queue<Block>,
    eq: Queue<Batch>,
    dq: Queue<Cells>,
    ys: Pool<Vec<Cf>>,
    iqs: Pool<Vec<i16>>,
    cells: Pool<Vec<u8>>,
    batches: Pool<EqBatch>,
    /// a new front end's equalizer, for the equalizer thread to take with that front end's first batch
    next_eq: Mutex<Option<(u64, Equalizer)>>,
    /// the front end's, after its last block
    stat: Mutex<hdz::Status>,
    osd: Mutex<Osd>,
    level: Mutex<Read>,
    active: AtomicUsize,
    switches: AtomicU64,
    meters: Meters,
}

impl Shared {
    fn recycle(&self, blk: Block) {
        self.ys.give(blk.y);
        match blk.b {
            BlockB::None => {}
            BlockB::Raw(iq) => self.iqs.give(iq),
            BlockB::Resampled(y) => self.ys.give(y),
        }
    }
}

struct Threads {
    b: Option<JoinHandle<()>>,
    fe: JoinHandle<()>,
    eq: JoinHandle<()>,
    decode: JoinHandle<()>,
}

pub struct Watch {
    sh: Arc<Shared>,
    threads: Option<Threads>,
    // the caller's (bank)
    rs: Resampler,
    sel: AntennaSelect,
    probe: BandProbe,
    band: Band,
    level: HdzLevel,
}

impl Watch {
    pub fn new(setup: Setup, settings: Arc<Settings>, sink: FrameSink) -> Watch {
        let sh = Arc::new(Shared {
            setup,
            settings,
            // B's resampler must see every bank A's does
            bq: Queue::new(16, Full::Wait),
            fq: Queue::new(256, setup.full),
            eq: Queue::new(256, setup.full),
            dq: Queue::new(4, setup.full),
            ys: Pool::new(2 * 256),
            iqs: Pool::new(16),
            cells: Pool::new(8),
            batches: Pool::new(256),
            next_eq: Mutex::new(None),
            stat: Mutex::new(hdz::Status::default()),
            osd: Mutex::new(Osd::default()),
            level: Mutex::new(Read::default()),
            active: AtomicUsize::new(0),
            switches: AtomicU64::new(0),
            meters: Meters::new(),
        });
        let spawn = |name: &str, f: fn(&Shared)| {
            let s = sh.clone();
            std::thread::Builder::new()
                .name(name.into())
                .spawn(move || f(&s))
                .expect("a watch thread")
        };
        let threads = Threads {
            b: (setup.antennas == Antennas::Combine)
                .then(|| spawn("hdz antenna b", resample_b_loop)),
            fe: spawn("hdz front end", frontend_loop),
            eq: spawn("hdz equalizer", equalize_loop),
            decode: {
                let s = sh.clone();
                std::thread::Builder::new()
                    .name("hdz decode".into())
                    .spawn(move || decode_loop(&s, sink))
                    .expect("a watch thread")
            },
        };
        Watch {
            sh,
            threads: Some(threads),
            rs: Resampler::new(setup.shift_hz, setup.band),
            sel: AntennaSelect::new(),
            probe: BandProbe::new(),
            band: setup.band,
            level: HdzLevel::default(),
        }
    }

    pub fn setup(&self) -> Setup {
        self.sh.setup
    }

    /// One bank of the watch. Returns its level sums, for the gain.
    pub fn bank(&mut self, samples: Samples) -> Looked {
        let t = Instant::now();
        let sh = self.sh.clone();
        let (a, b) = match samples {
            Samples::One(a) => (a, None),
            Samples::Two(a, b) => (a, Some(b)),
        };
        assert_eq!(
            b.is_some(),
            sh.setup.antennas != Antennas::Off,
            "a watch of {:?} takes {} antenna's samples",
            sh.setup.antennas,
            if b.is_some() { "one" } else { "each" }
        );
        let pairs = a.len() / 2;
        let looked = HdzLevel::look(a, b.as_deref());
        self.level.add(&looked);
        if let Some(r) = self.level.stretch(FS) {
            *sh.level.lock().unwrap() = r;
        }
        let st = *sh.stat.lock().unwrap();
        // Best: from here on one antenna, the one in use, left in `a`
        let b = match (sh.setup.antennas, b) {
            (Antennas::Best, Some(b)) => {
                self.sel.process(a, b, pairs, st.locked, st.ant_snr_db[0]);
                sh.active.store(self.sel.active(), Relaxed);
                sh.switches.store(self.sel.switches(), Relaxed);
                None
            }
            (_, b) => b,
        };
        // A front end locks only to its own band's symbols: while it has none, the band the samples show
        if st.locked {
            self.probe.locked();
        } else {
            self.band = self.probe.push(self.band, a, b.as_deref(), pairs);
        }
        let mut y = sh.ys.take();
        y.resize(self.rs.capacity(pairs), Cf::default());
        let n = self.rs.process(a, pairs, &mut y);
        y.truncate(n);
        match b {
            Some(b) => {
                let mut iq_b = sh.iqs.take();
                iq_b.clear();
                iq_b.resize(B_LEAD, 0);
                iq_b.extend_from_slice(b);
                let blk = Block {
                    y,
                    b: BlockB::Raw(iq_b),
                };
                sh.bq
                    .push(blk, |_, _| unreachable!("antenna B's queue waits"));
            }
            None => sh
                .fq
                .push(Block { y, b: BlockB::None }, |lost, _| sh.recycle(lost)),
        }
        sh.meters.worked(Stage::Resample, t);
        looked
    }

    /// The band the samples show while the front end has no lock: another than `setup().band` means the watch must
    /// be made again for it.
    pub fn band(&self) -> Band {
        self.band
    }

    pub fn status(&self) -> Status {
        let sh = &self.sh;
        let (load, fps) = sh.meters.read();
        Status {
            fe: *sh.stat.lock().unwrap(),
            band: sh.setup.band,
            antennas: sh.setup.antennas,
            active: (sh.setup.antennas == Antennas::Best).then(|| sh.active.load(Relaxed)),
            switches: sh.switches.load(Relaxed),
            level: *sh.level.lock().unwrap(),
            fps,
            osd: sh.osd.lock().unwrap().clone(),
            dropped: [sh.fq.dropped(), sh.eq.dropped(), sh.dq.dropped()],
            load,
        }
    }

    /// Everything given to `bank` decoded, then the threads ended. Returns the status at the end.
    pub fn finish(mut self) -> Status {
        let t = self.threads.take().expect("a watch's threads");
        let sh = &self.sh;
        // each queue closed once the thread that writes into it has ended, so what it holds is decoded
        sh.bq.close();
        if let Some(b) = t.b {
            b.join().expect("antenna B's thread");
        }
        sh.fq.close();
        t.fe.join().expect("the front end's thread");
        sh.eq.close();
        t.eq.join().expect("the equalizer's thread");
        sh.dq.close();
        t.decode.join().expect("the decode thread");
        self.status()
    }
}

impl Drop for Watch {
    /// The threads end at once, what is queued is not decoded.
    fn drop(&mut self) {
        let Some(t) = self.threads.take() else { return };
        let sh = &self.sh;
        sh.bq.abort();
        sh.fq.abort();
        sh.eq.abort();
        sh.dq.abort();
        for h in [t.b, Some(t.fe), Some(t.eq), Some(t.decode)]
            .into_iter()
            .flatten()
        {
            let _ = h.join();
        }
    }
}

fn resample_b_loop(sh: &Shared) {
    let mut rs = Resampler::new(sh.setup.shift_hz, sh.setup.band);
    let mut prep = AntennaPrep::new();
    while let Ok(mut blk) = sh.bq.pop(None) {
        let t = Instant::now();
        let BlockB::Raw(mut iq_b) = std::mem::replace(&mut blk.b, BlockB::None) else {
            unreachable!("antenna B's queue holds B's raw samples")
        };
        let pairs = (iq_b.len() - B_LEAD) / 2;
        let at = prep.process_ahead(&mut iq_b, pairs);
        let mut y_b = sh.ys.take();
        y_b.resize(rs.capacity(pairs), Cf::default());
        rs.process(&iq_b[at..], pairs, &mut y_b);
        // the same count as A's by construction: both resamplers see the same banks
        y_b.resize(blk.y.len(), Cf::default());
        sh.iqs.give(iq_b);
        blk.b = BlockB::Resampled(y_b);
        sh.meters.worked(Stage::AntennaB, t);
        sh.fq.push(blk, |lost, _| sh.recycle(lost));
    }
}

fn frontend_loop(sh: &Shared) {
    let mut fe: Option<FrontEndSync> = None;
    let mut gen = 0;
    loop {
        let blk = match sh.fq.pop(Some(STALL)) {
            Ok(blk) => blk,
            Err(Empty::Closed) => return,
            Err(Empty::Timeout) => {
                // the stream stalled: the old front end and its status go
                if fe.take().is_some() {
                    *sh.stat.lock().unwrap() = hdz::Status::default();
                }
                continue;
            }
        };
        let t = Instant::now();
        let y_b = match &blk.b {
            BlockB::Resampled(y) => Some(&y[..]),
            _ => None,
        };
        let sync = fe.get_or_insert_with(|| {
            let ants = if y_b.is_some() {
                hdz::Antennas::Two
            } else {
                hdz::Antennas::One
            };
            let (sync, eq) =
                FrontEnd::new(sh.setup.shift_hz, AVG_CYCLES, ants, sh.setup.band).split();
            gen += 1;
            *sh.next_eq.lock().unwrap() = Some((gen, eq));
            sync
        });
        let mut syms = sh.batches.take();
        syms.clear();
        sync.push_sync(&blk.y, &mut syms, y_b);
        *sh.stat.lock().unwrap() = sync.status();
        sh.recycle(blk);
        sh.meters.worked(Stage::FrontEnd, t);
        if syms.is_empty() {
            sh.batches.give(syms);
            continue;
        }
        // the equalizer is behind: its oldest batch goes, and the one after it knows that symbols are missing
        let batch = Batch {
            gen,
            syms,
            gap: false,
        };
        sh.eq.push(batch, |lost, next| {
            next.gap = true;
            sh.batches.give(lost.syms);
        });
    }
}

fn equalize_loop(sh: &Shared) {
    let mut eq: Option<(u64, Equalizer)> = None;
    let mut link_packets = u64::MAX;
    let mut done: Vec<EqBatch> = Vec::new();
    let mut on_cells = |cells: &[u8], mode: &'static Mode, rows: Range<usize>| {
        let mut c = sh.cells.take();
        c.clear();
        c.extend_from_slice(cells);
        // the decoder is behind: a strip joins the one before it while that is still queued
        sh.dq.push_merging(
            Cells {
                cells: c,
                mode,
                rows,
            },
            |ahead, next| {
                if ahead.mode != next.mode || ahead.rows.end != next.rows.start {
                    return Err(next);
                }
                ahead.cells.extend_from_slice(&next.cells);
                ahead.rows.end = next.rows.end;
                sh.cells.give(next.cells);
                Ok(())
            },
            |lost, _| sh.cells.give(lost.cells),
        );
    };
    while let Ok(b) = sh.eq.pop(None) {
        if eq.as_ref().map(|(g, _)| *g) != Some(b.gen) {
            // a new front end's first batch: its equalizer with it (batches of a front end gone are let go)
            let next = sh.next_eq.lock().unwrap().take_if(|(g, _)| *g == b.gen);
            if next.is_none() {
                sh.batches.give(b.syms);
                continue;
            }
            eq = next;
            link_packets = u64::MAX;
        }
        let e = &mut eq.as_mut().expect("the batch's equalizer").1;
        let t = Instant::now();
        if b.gap {
            e.equalize_gap();
        }
        e.set_strips(sh.settings.strips.load(Relaxed).then_some(STRIP_ROWS));
        e.set_doubt(sh.settings.hide.load(Relaxed));
        e.equalize(b.syms, &mut on_cells, &mut done);
        if e.osd().packets != link_packets {
            link_packets = e.osd().packets;
            *sh.osd.lock().unwrap() = e.osd().clone();
        }
        for d in done.drain(..) {
            sh.batches.give(d);
        }
        sh.meters.worked(Stage::Equalize, t);
    }
}

fn decode_loop(sh: &Shared, sink: FrameSink) {
    let mut pic = vec![0u8; hdz::mode::MAX_W * hdz::mode::MAX_H * 4];
    let mut shape: Option<&'static Mode> = None;
    let mut hidden = HideState::new();
    let mut hiding = false;
    while let Ok(f) = sh.dq.pop(None) {
        let t = Instant::now();
        let m = f.mode;
        let line = m.w * 4;
        if shape != Some(m) {
            // another mode: black until its rows come
            pic[..line * m.h].fill(0);
            shape = Some(m);
        }
        let (y0, y1) = (8 * f.rows.start, 8 * f.rows.end);
        let hide = sh.settings.hide.load(Relaxed);
        if hide && !hiding {
            hidden.clear(); // what it kept is of pictures long gone
        }
        hiding = hide;
        let into = &mut pic[y0 * line..y1 * line];
        let mut h = hide.then(|| {
            hidden.from(
                m,
                f.rows.start,
                hdz::blocks::HIDE_LIMIT,
                hdz::blocks::HIDE_COLOUR,
            )
        });
        // the strip's cells begin at its first row
        hdz::decode_rows(m, &f.cells, into, 0..f.rows.len(), None, h.as_mut());
        let finished = f.rows.end == m.rows;
        sink(&Frame {
            rgbx: &pic[..line * m.h],
            mode: m,
            y0,
            y1,
            finished,
        });
        if finished {
            sh.meters.decoded.fetch_add(1, Relaxed);
        }
        sh.cells.give(f.cells);
        sh.meters.worked(Stage::Decode, t);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hdz::tx::{Options, Transmitter};

    /// The transmitter's signal through a lossless watch, on its threads, and through the one-thread `Decoder`:
    /// the same frames, byte for byte.
    fn same_frames_as_the_decoder(antennas: Antennas) {
        const PAIRS: usize = 16384;
        let o = Options {
            offset_hz: -2e6,
            snr_db: 25.0,
            b_gain: 0.8,
            b_phase: 1.0,
            ..Options::default()
        };
        let mut tx = Transmitter::new(o);
        let two = antennas != Antennas::Off;
        let frames: Arc<Mutex<Vec<Vec<u8>>>> = Arc::default();
        let sink: FrameSink = {
            let frames = frames.clone();
            Arc::new(move |f: &Frame| {
                if f.finished {
                    frames.lock().unwrap().push(f.rgbx.to_vec());
                }
            })
        };
        let settings = Arc::new(Settings {
            strips: AtomicBool::new(true),
            hide: AtomicBool::new(false),
        });
        let setup = Setup {
            shift_hz: -2e6,
            antennas,
            band: Band::Wide,
            full: Full::Wait,
        };
        let mut watch = Watch::new(setup, settings, sink);
        let mut dec = hdz::Decoder::new(hdz::DecoderOptions {
            offset_hz: -2e6,
            antennas: if antennas == Antennas::Combine {
                hdz::Antennas::Two
            } else {
                hdz::Antennas::One
            },
            ..Default::default()
        });
        let mut want = Vec::new();
        let mut prep = AntennaPrep::new();
        let (mut a, mut b) = (vec![0i16; 2 * PAIRS], vec![0i16; 2 * PAIRS]);
        for _ in 0..(0.4 * FS) as usize / PAIRS {
            tx.next(&mut a, two.then_some(&mut b[..]), PAIRS);
            // the decoder's copy (the watch changes its samples in place), with B delayed as the watch delays it
            let (da, mut db) = (a.clone(), b.clone());
            prep.process(&mut db, PAIRS);
            let iq_b = (antennas == Antennas::Combine).then_some(&db[..]);
            dec.push(
                &da,
                PAIRS,
                &mut |rgbx: &[u8], _: &'static Mode| want.push(rgbx.to_vec()),
                iq_b,
            );
            watch.bank(if two {
                Samples::Two(&mut a, &mut b)
            } else {
                Samples::One(&mut a)
            });
        }
        let st = watch.finish();
        let got = frames.lock().unwrap();
        assert!(
            st.fe.locked && want.len() >= 20,
            "{} frames from the decoder",
            want.len()
        );
        assert_eq!(got.len(), want.len());
        assert!(
            got.iter().zip(&want).all(|(g, w)| g == w),
            "a frame differs"
        );
    }

    #[test]
    fn one_antenna_gives_the_decoders_frames() {
        same_frames_as_the_decoder(Antennas::Off);
    }

    #[test]
    fn two_antennas_combined_give_the_decoders_frames() {
        same_frames_as_the_decoder(Antennas::Combine);
    }
}
