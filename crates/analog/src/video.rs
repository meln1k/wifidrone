//! The analog decoder (fpvDROID video.h, video.cpp): discriminator output (MHz) in, frames out. It finds the sync
//! pulses (a line PLL that freewheels and re-phases, the field starts by the broad pulses' run); for the rest it runs
//! the modules: acquisition, the sync levels, the line hold for a weak signal, the vertical flywheel, the picture
//! filters into the sample rings, the burst lock, the line drawers and the deinterlacer.
//!
//! `FrontEnd` = `Demod` (IQ to discriminator output; its own thread in the app) + `Decode` (the decoder).

use crate::acquire::{acquire_by_fold, score_pulses, FoldLock, UpsideDown, ACQ_PARTS, ACQ_S};
use crate::burst_lock::{Burst, BurstLock, LineColour};
use crate::channel_filter::{channel_filter, ChannelSteer, Shape, Shared, Sync};
use crate::cmath::{clamp, min, remainder};
use crate::demod::Demod;
use crate::field_picture::FieldPicture;
use crate::field_rhythm::{FieldRhythm, FieldStart, Signal};
use crate::filter_colour::FilterColour;
use crate::line_draw::{DrawParams, LineDrawer, LineInfo};
use crate::line_hold::{FoldRephase, Line, LineHold, Pulses};
use crate::line_separator::{LineSeparator, Place};
use crate::picture_filters::PictureFilters;
use crate::rings::{SampleRings, SyncRing, SyncSamples};
use crate::sync_levels::{LevelPair, LineLevels, SyncLevels};
use crate::sync_noise::SyncNoise;
use crate::vert_sync::VertSync;
use crate::video_std::{VideoStd, NTSC, PAL};
use dsp::Cf;
use std::collections::VecDeque;
use std::fmt;
use std::sync::atomic::{AtomicU8, Ordering::Relaxed};
use std::sync::Arc;

/// When the samples a frame's new lines were drawn from were taken: of the first and the last of them drawn (the
/// clock decode() is given; 0: not known).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LineTimes {
    pub t_first: f64,
    pub t_last: f64,
}

/// The picture, RGBX words (bytes R, G, B, 0xff), with its lines [y0, y1) new since the frame before. Normally every
/// frame is a finished picture with all of its lines new; with strips a field goes out as several frames.
pub struct Frame<'a> {
    pub data: &'a [u32],
    pub width: usize,
    pub height: usize,
    pub y0: usize,
    pub y1: usize,
    pub times: LineTimes,
}

impl Frame<'_> {
    pub fn finished(&self) -> bool {
        self.y1 >= self.height
    }
    /// The picture as bytes, R, G, B, X a pixel.
    pub fn bytes(&self) -> &[u8] {
        as_bytes(self.data)
    }
}

pub type FrameSink = Box<dyn FnMut(&Frame) + Send>;

/// RGBX words as their bytes.
pub fn as_bytes(v: &[u32]) -> &[u8] {
    // SAFETY: u8 has no alignment and every bit pattern; the slice covers exactly the words' bytes.
    unsafe { std::slice::from_raw_parts(v.as_ptr().cast(), std::mem::size_of_val(v)) }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct DecoderStats {
    pub acquiring: bool,
    pub sign: f32,
    pub tip: f32,
    pub blank: f32,
    pub lines: u64,
    pub lines_locked: u64,
    pub fields: u64,
    pub frames: u64,
    pub acquisitions: u64,
    pub losses: u64,
    pub rephases: u64,
    pub level_jumps: u64,
    pub fields_coasted: u64,
    pub starts_put_right: u64,
    pub line_us: f64,
    pub lock_recent: f32,
    pub colour: bool,
    pub burst_err: f32,
    pub std_name: &'static str,
    pub holding: bool,
    pub holds: u64,
    pub sync_snr: f32,
    pub depth_ref: f32,
    pub filter_mhz: f32,
    pub filter_centre: f32,
    pub filter_changes: u64,
}

#[derive(Clone, Copy, Debug)]
pub struct DecoderOpts {
    pub width: usize,
    /// true: every field, line-doubled (60/50 Hz); false: woven frames
    pub fields: bool,
    /// 0 auto, 1 NTSC, 2 PAL
    pub std_force: i32,
    /// only try sync at the high-frequency end
    pub force_invert: bool,
    /// decode colour (falls back to grey when there is no usable burst)
    pub colour: bool,
    /// the sync levels follow a signal that jumps or slides
    pub follow_levels: bool,
    /// a field begins where the fields before say, when its vertical sync is not found
    pub flywheel: bool,
    /// the line grid is held through a weak signal by the fold of many lines
    pub hold: bool,
    /// ... and through a dropout, for as long as the lock had lasted, coast_s at most
    pub coast: bool,
    pub coast_s: f64,
    /// a channel filter ahead of the discriminator while the sync is noisy (needs the hold)
    pub channel_filter: bool,
    /// the colour the filter takes at some brightnesses is given back
    pub filter_colour: bool,
    /// the channel filter in whatever the sync's noise (the bench)
    pub channel_filter_in: bool,
}

impl Default for DecoderOpts {
    fn default() -> Self {
        DecoderOpts {
            width: 720,
            fields: true,
            std_force: 0,
            force_invert: false,
            colour: true,
            follow_levels: true,
            flywheel: true,
            hold: true,
            coast: true,
            coast_s: 5.0,
            channel_filter: true,
            filter_colour: true,
            channel_filter_in: false,
        }
    }
}

/// The picture switches; a new set takes effect within a line of video.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PictureOpts {
    /// Comb filter: the whole-line separator, fine detail kept without rainbow fringes; drawn a line or two late.
    pub comb: bool,
    /// Smooth lines: each field's lines in their own place, the lines between interpolated along edges.
    pub smooth_lines: bool,
    /// Low latency: each field goes out in strips of about STRIP_ROWS lines as they are drawn.
    pub strips: bool,
}

impl PictureOpts {
    fn bits(self) -> u8 {
        self.comb as u8 | (self.smooth_lines as u8) << 1 | (self.strips as u8) << 2
    }
    fn of_bits(b: u8) -> Self {
        PictureOpts {
            comb: b & 1 != 0,
            smooth_lines: b & 2 != 0,
            strips: b & 4 != 0,
        }
    }
}

/// The switches, shared: any thread may set them.
#[derive(Default)]
pub struct PictureSwitch(AtomicU8);

impl PictureSwitch {
    pub fn new(p: PictureOpts) -> Self {
        PictureSwitch(AtomicU8::new(p.bits()))
    }
    pub fn set(&self, p: PictureOpts) {
        self.0.store(p.bits(), Relaxed);
    }
    pub fn get(&self) -> PictureOpts {
        PictureOpts::of_bits(self.0.load(Relaxed))
    }
}

pub const STRIP_ROWS: usize = 32;

/// What the decoder tells of itself, as fpvDROID logs it: a lock found or lost, the line grid moved. Shown, it is the
/// C++'s log line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Event {
    /// acquired by its pulses: the sync at the low end of the band (or the high), the levels (MHz), the line period
    /// and the standard by it, and the share of the pulses a line apart
    Acquired {
        low_end: bool,
        tip: f32,
        blank: f32,
        line_us: f64,
        std: &'static str,
        score: f32,
    },
    /// acquired by the fold of the lines, in `parts` of the stretch's ACQ_PARTS
    AcquiredByFold {
        parts: i32,
        tip: f32,
        blank: f32,
        line_us: f64,
        std: &'static str,
    },
    /// lost: nothing has shown the line grid right for so long, the fold holding it or not
    LostUnsure { seconds: f64, held: bool },
    /// lost (without the hold): so few of the recent lines found their hsync
    LostRecent { locked: usize, of: usize },
    /// lost: the signal is plainly the other way up from how it was acquired (its pulses' scores both ways)
    LostUpsideDown { other: f32, own: f32 },
    /// the line grid moved by `us` at a line of the field (-1: none in hand), after so many lines without an hsync
    Rephased { us: f64, line: i64, missed: i32 },
    /// ... or by the fold of the whole line, which had something at the grid that was no hsync, or nothing
    RephasedByFold { us: f64, line: i64, had_one: bool },
}

impl fmt::Display for Event {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match *self {
            Event::Acquired { low_end, tip, blank, line_us, std, score } => write!(
                f,
                "video: acquired, sync {} end, tip {tip:.2} blank {blank:.2} MHz, line {line_us:.3} us -> {std}, \
                 score {score:.2}",
                if low_end { "low" } else { "high" }
            ),
            Event::AcquiredByFold { parts, tip, blank, line_us, std } => write!(
                f,
                "video: acquired by the fold of the lines ({parts} of {ACQ_PARTS} parts), tip {tip:.2} blank \
                 {blank:.2} MHz, line {line_us:.4} us -> {std}"
            ),
            Event::LostUnsure { seconds, held } => write!(
                f,
                "video: lost lock (nothing has shown the line grid right for {seconds:.1} s, {}), re-acquiring",
                if held { "held by the fold" } else { "not held" }
            ),
            Event::LostRecent { locked, of } => write!(f, "video: lost lock ({locked}/{of} recent lines), re-acquiring"),
            Event::LostUpsideDown { other, own } => write!(
                f,
                "video: lost lock (upside down: the signal scores {other:.2} the other way up, {own:.2} the way it was \
                 acquired), re-acquiring"
            ),
            Event::Rephased { us, line, missed } => write!(
                f,
                "video: re-phased the line grid by {us:+.2} us at line {line} of the field, after {missed} lines \
                 without an hsync"
            ),
            Event::RephasedByFold { us, line, had_one } => write!(
                f,
                "video: re-phased the line grid by {us:+.2} us at line {line} of the field, by the fold of the lines \
                 ({})",
                if had_one { "what it had at the grid was no hsync" } else { "no hsync at the grid" }
            ),
        }
    }
}

/// Events not taken yet are kept up to so many, the oldest dropped.
const EVENTS_KEPT: usize = 64;

const PIECE: usize = PictureFilters::PIECE;
const HS_MIN_US: f64 = 3.0;
const HS_MAX_US: f64 = 6.5;
const RECENT: usize = 1024;

#[derive(Clone, Copy, PartialEq, Eq)]
enum StartBy {
    Run,
    Halves,
}

/// How many of the last RECENT lines found their hsync.
struct Recent {
    found: [bool; RECENT],
    pos: usize,
    /// lines counted (RECENT at most), and how many of them found it
    n: usize,
    locked: usize,
}

impl Default for Recent {
    fn default() -> Self {
        Recent {
            found: [false; RECENT],
            pos: 0,
            n: 0,
            locked: 0,
        }
    }
}

impl Recent {
    fn count(&mut self, locked: bool) {
        if self.n == RECENT {
            self.locked -= self.found[self.pos] as usize;
        } else {
            self.n += 1;
        }
        self.found[self.pos] = locked;
        self.locked += locked as usize;
        self.pos = (self.pos + 1) % RECENT;
    }
    fn share(&self) -> f32 {
        if self.n > 0 {
            self.locked as f32 / self.n as f32
        } else {
            0.0
        }
    }
}

/// What the decoder has of a lock, and starts without at every acquisition.
struct Lock {
    /// lines since the acquisition, and how many of them found their hsync; the last RECENT of them
    lines: u64,
    lines_locked: u64,
    recent: Recent,
    /// where the line in hand began (samples; -1: not yet), and how long hsyncs are (0: not known)
    line_start: f64,
    hs_len: f64,
    /// the field being drawn (-1: none), and a field start found, taken up as the next line ends
    cur_field: i32,
    pending_start: Option<FieldStart>,
    /// lines that ended without an hsync, in a row; hsync-like pulses off the grid a line apart, in a row, and the
    /// last of them (-1: none)
    miss_run: i32,
    stray_run: i32,
    last_stray: f64,
    /// the sync's snr over the last few lines (0: not known)
    snr_now: f32,
}

impl Default for Lock {
    fn default() -> Self {
        Lock {
            lines: 0,
            lines_locked: 0,
            recent: Recent::default(),
            line_start: -1.0,
            hs_len: 0.0,
            cur_field: -1,
            pending_start: None,
            miss_run: 0,
            stray_run: 0,
            last_stray: -1.0,
            snr_now: 0.0,
        }
    }
}

/// The runs of samples under the sync threshold: the one in hand, and what the line in hand has had of them.
#[derive(Default)]
struct LowRuns {
    /// a run is in hand, since `start`; it has lasted 0.3 of a line (a broad pulse's, not an hsync's)
    on: bool,
    start: u64,
    long: bool,
    /// the line's samples under the threshold, and where its first long run began
    line_samples: u64,
    line_long_start: Option<u64>,
    /// the line before had a vertical sync's worth of them
    prev_vsync: bool,
}

impl LowRuns {
    /// The line in hand has ended; vs: it had a vertical sync's worth.
    fn next_line(&mut self, vs: bool) {
        self.prev_vsync = vs;
        self.forget_line();
    }
    fn forget_line(&mut self) {
        self.line_samples = 0;
        self.line_long_start = None;
    }
}

/// The first sample past which the line in hand is overdue (8 % of a line late), worked out again only when its
/// start or the line period has changed.
struct Overdue {
    of: Option<(f64, f64)>,
    at: u64,
}

impl Default for Overdue {
    fn default() -> Self {
        Overdue {
            of: None,
            at: u64::MAX,
        }
    }
}

impl Overdue {
    fn at(&mut self, line_start: f64, t: f64) -> u64 {
        if self.of != Some((line_start, t)) {
            self.of = Some((line_start, t));
            let x = line_start + t * 1.08;
            self.at = if line_start < 0.0 || !(x < 1.8e19) {
                u64::MAX
            } else {
                x.floor() as u64
            };
        }
        self.at
    }
}

struct Decoder {
    fs: f64,
    o: DecoderOpts,
    picture: Arc<PictureSwitch>,
    pic: PictureOpts,
    std_: &'static VideoStd,
    levels: SyncLevels,
    n: u64,
    piece: [f32; PIECE],
    piece_n0: u64,
    piece_rings: bool,
    r: SampleRings,
    filter_colour: FilterColour,
    drawer: LineDrawer,
    sep: LineSeparator,
    comb: bool,
    stream_epoch: u64,
    burst: BurstLock,
    filt: PictureFilters,
    snap: PictureFilters,
    snap_at: u64,
    t: f64,
    acquisitions: u64,
    losses: u64,
    line_idx: i64,
    rhythm: FieldRhythm,
    fields_coasted: u64,
    starts_put_right: u64,
    acq: Vec<f32>,
    acq_n: usize,
    acquiring: bool,
    acq_missed: u64,
    acq_mean: f32,
    flip: UpsideDown,
    /// the picture being built
    out: FieldPicture,
    lock: Lock,
    low: LowRuns,
    events: VecDeque<Event>,
    overdue: Overdue,
    field_line0: i64,
    /// the sample after the block in hand, and when its last sample was taken (0: not known)
    blk_end: u64,
    blk_t: f64,
    fields_seen: u64,
    rephases: u64,
    sync_ring: SyncRing,
    hold: LineHold,
    vert: VertSync,
    noise: SyncNoise,
    depth_ref: f32,
}

impl Decoder {
    fn new(fs: f64, sink: FrameSink, o: DecoderOpts, picture: Arc<PictureSwitch>) -> Self {
        let filt = PictureFilters::new(fs, o.colour);
        let mut d = Decoder {
            fs,
            o,
            picture,
            pic: PictureOpts::default(),
            std_: &NTSC,
            levels: SyncLevels::new(fs, o.follow_levels),
            n: 0,
            piece: [0.0; PIECE],
            piece_n0: 0,
            piece_rings: true,
            r: SampleRings::new(),
            filter_colour: FilterColour::new(fs),
            drawer: LineDrawer::new(o.width, fs),
            sep: LineSeparator::new(fs, o.width),
            comb: false,
            stream_epoch: 0,
            burst: BurstLock::new(o.hold),
            filt,
            snap: filt,
            snap_at: 0,
            t: 0.0,
            acquisitions: 0,
            losses: 0,
            line_idx: 0,
            rhythm: FieldRhythm::default(),
            fields_coasted: 0,
            starts_put_right: 0,
            acq: vec![0.0; (fs * ACQ_S) as usize],
            acq_n: 0,
            acquiring: true,
            acq_missed: 0,
            acq_mean: 0.0,
            flip: UpsideDown::new(fs),
            out: FieldPicture::new(sink, o.width, o.fields),
            lock: Lock::default(),
            events: VecDeque::new(),
            low: LowRuns::default(),
            overdue: Overdue::default(),
            field_line0: 0,
            blk_end: 0,
            blk_t: 0.0,
            fields_seen: 0,
            rephases: 0,
            sync_ring: SyncRing::new(),
            hold: LineHold::new(fs, if o.coast { o.coast_s } else { 0.0 }),
            vert: VertSync::default(),
            noise: SyncNoise::default(),
            depth_ref: 0.0,
        };
        d.set_std(if o.std_force == 2 { &PAL } else { &NTSC });
        d.refresh_switches();
        d
    }

    fn stats(&self) -> DecoderStats {
        DecoderStats {
            acquiring: self.acquiring,
            sign: self.levels.sign,
            tip: self.levels.tip,
            blank: self.levels.blank,
            lines: self.lock.lines,
            lines_locked: self.lock.lines_locked,
            fields: self.fields_seen,
            frames: self.out.frames(),
            acquisitions: self.acquisitions,
            losses: self.losses,
            line_us: self.t / self.fs * 1e6,
            lock_recent: self.lock.recent.share(),
            std_name: self.std_.name,
            rephases: self.rephases,
            level_jumps: self.levels.jumps,
            fields_coasted: self.fields_coasted,
            starts_put_right: self.starts_put_right,
            colour: self.burst.on(),
            burst_err: self.burst.err(),
            holding: self.hold.holding(),
            holds: self.hold.holds(),
            sync_snr: self.sync_snr(),
            depth_ref: self.depth_ref,
            ..Default::default()
        }
    }

    /// The sync as the front end's channel filter steers by it.
    fn sync(&self) -> Sync {
        Sync {
            acquiring: self.acquiring,
            snr: self.sync_snr(),
            tip: self.levels.tip,
            blank: self.levels.blank,
            depth_ref: self.depth_ref,
            sign: self.levels.sign,
            missed: self.acq_missed,
            missed_mean: self.acq_mean,
        }
    }

    /// ... and that filter as the samples about to come went through it.
    fn filtered_by(&mut self, f: Shape) {
        self.filter_colour.set_filter(if self.o.filter_colour {
            f
        } else {
            Shape::default()
        });
    }

    /// A block of discriminator output, MHz, a piece at a time: first the filters over the whole piece into the
    /// rings (and the sync path), then the pulse tracking a sample at a time. t_end: when its last sample was taken
    /// (0: not known).
    fn push_block(&mut self, d: &[f32], t_end: f64) {
        self.blk_end = self.n + d.len() as u64;
        self.blk_t = t_end;
        let mut mb = [0f32; PIECE];
        for piece in d.chunks(PIECE) {
            let pn = piece.len();
            self.piece[..pn].copy_from_slice(piece);
            self.piece_n0 = self.n;
            self.snap = self.filt;
            self.snap_at = self.n;
            self.piece_rings = self.rings_due(pn);
            self.filt.run(
                &mut self.r,
                piece,
                &mut mb[..pn],
                self.comb,
                self.piece_rings,
            );
            if self.o.hold && self.piece_rings {
                self.sync_ring.put(self.n, &mb[..pn]);
            }
            if !self.o.force_invert {
                let poor = self.poor();
                if let Some(s) = self.flip.feed(&mb[..pn], poor, self.levels.sign) {
                    self.tell(Event::LostUpsideDown {
                        other: s.other,
                        own: s.own,
                    });
                    self.restart_acquisition();
                }
            }
            let mut k = 0;
            while k < pn {
                k += if self.acquiring {
                    self.stretch_run(&mb[k..pn])
                } else {
                    self.quiet_run(&mb[k..pn])
                };
                if k < pn {
                    self.track(mb[k]);
                    k += 1;
                }
            }
        }
    }

    /// The pulse tracking for the next sample (m: its sync-path value).
    #[inline]
    fn track(&mut self, m: f32) {
        let now = self.n;
        self.n += 1;
        if self.acquiring {
            self.r.n = self.n;
            self.acquire();
            return;
        }
        if !self.levels.settled() {
            self.levels.track(m);
        }
        let w = self.levels.sign * m;
        let thr = self.levels.thr;
        let low = &mut self.low;
        if !low.on && w < thr {
            (low.on, low.start, low.long) = (true, now, false);
        } else if low.on {
            if !low.long && (now - low.start) as f64 > 0.3 * self.t {
                low.long = true;
                low.line_long_start.get_or_insert(low.start);
            }
            if w >= thr {
                low.on = false;
                let (start, len) = (low.start, now - low.start);
                let wid = len as f64 / self.fs * 1e6;
                if wid > HS_MIN_US && wid < HS_MAX_US {
                    self.r.n = self.n;
                    self.on_hsync(start as f64, len as f64);
                }
            }
            // (after the hsync: a line it ended counts this sample as its next one's)
            self.low.line_samples += 1;
        }
        // freewheel: line overdue by > 8 % with no edge (a pulse low now that may yet be an hsync counts as one)
        let overdue = self.overdue.at(self.lock.line_start, self.t);
        if now > overdue
            && !(self.low.on && (now - self.low.start) as f64 / self.fs * 1e6 < HS_MAX_US)
        {
            self.r.n = self.n;
            self.lock.miss_run += 1;
            self.end_line(self.lock.line_start + self.t, false);
        }
    }

    /// The line in hand has ended, and the next begins at next_start.
    fn end_line(&mut self, next_start: f64, locked: bool) {
        let ls = self.lock.line_start;
        self.count_line(locked);
        let mut sync = LineLevels::default();
        if !self.hold.holding() {
            sync = self.levels.look(&self.r, ls);
            if sync.jumped {
                self.lock.pending_start = None;
            }
        }
        self.render_line(ls, locked, sync.own);
        self.close_line(next_start, sync.own.is_some());
        self.check_lost();
    }

    /// How many of the next samples track() would do nothing with: passed over, n moved on past them.
    fn quiet_run(&mut self, m: &[f32]) -> usize {
        if self.acquiring || !self.levels.settled() || self.low.on {
            return 0;
        }
        let od = self.overdue.at(self.lock.line_start, self.t);
        if od < self.n {
            return 0;
        }
        let mut cnt = m.len();
        if od - self.n < cnt as u64 {
            cnt = (od - self.n) as usize + 1;
        }
        let (s, t) = (self.levels.sign, self.levels.thr);
        let j = m[..cnt].iter().position(|&x| s * x < t).unwrap_or(cnt);
        self.n += j as u64;
        j
    }

    /// Do the next pn samples go into the rings? Not while acquiring, but for the last ones before it acquires.
    fn rings_due(&self, pn: usize) -> bool {
        !self.acquiring || self.acq.len() - self.acq_n < pn + SampleRings::KLOOK + 1
    }

    /// While acquiring: as many of the next samples as acquisition's stretch still has room for go into it.
    fn stretch_run(&mut self, m: &[f32]) -> usize {
        let j = min(m.len(), self.acq.len() - self.acq_n);
        self.acq[self.acq_n..self.acq_n + j].copy_from_slice(&m[..j]);
        self.acq_n += j;
        self.n += j as u64;
        j
    }

    /// A change to the filters takes effect at the sample in hand: they are taken back to n from their snapshot,
    /// changed, and run on to the piece's end again. The sync path is left as it was.
    fn filters_change(&mut self, change: impl FnOnce(&mut Self)) {
        let end = self.r.w;
        let sync = self.filt.sync_path();
        if end > self.n {
            self.filt = self.snap;
            self.refilter(self.snap_at, self.n);
        }
        change(self);
        self.snap = self.filt;
        self.snap_at = self.n;
        if end > self.n {
            self.refilter(self.n, end);
        }
        self.filt.set_sync_path(sync);
    }

    fn refilter(&mut self, from: u64, to: u64) {
        let mut unused = [0f32; PIECE];
        self.r.w = from;
        let s = (from - self.piece_n0) as usize;
        let cnt = (to - from) as usize;
        self.filt.run(
            &mut self.r,
            &self.piece[s..s + cnt],
            &mut unused[..cnt],
            self.comb,
            self.piece_rings,
        );
    }

    fn set_std(&mut self, s: &'static VideoStd) {
        self.std_ = s;
        self.rhythm.reset();
        self.t = s.t_us * 1e-6 * self.fs;
        self.hold.set_std(self.t);
        self.out.set_std(&s.window);
        self.filters_change(|d| d.filt.set_std(s));
        self.sep.set_std(s);
        self.stream_epoch += 1;
        self.drawer.set_std(s);
        self.burst.set_std(s.pal);
        self.filter_colour.set_std(s);
    }

    /// The picture switches as they now stand, for the line that begins.
    fn refresh_switches(&mut self) {
        self.pic = self.picture.get();
        if self.comb == self.pic.comb {
            return;
        }
        self.filters_change(|d| d.comb = d.pic.comb);
        self.stream_epoch += 1;
        self.sep.forget();
    }

    fn count_line(&mut self, locked: bool) {
        self.lock.lines += 1;
        if locked {
            self.lock.lines_locked += 1;
        }
        self.lock.recent.count(locked);
        self.hold.count(locked);
    }

    fn check_lost(&mut self) {
        if self.o.hold {
            if self.hold.lost(self.t, self.lock.lines) {
                let (seconds, held) = (self.hold.unsure_s(self.t), self.hold.holding());
                self.tell(Event::LostUnsure { seconds, held });
                self.restart_acquisition();
            }
            return;
        }
        let (locked, of) = (self.lock.recent.locked, self.lock.recent.n);
        if of >= min(RECENT, 2 * self.std_.field_lines as usize) && locked * 10 < of * 4 {
            self.tell(Event::LostRecent { locked, of });
            self.restart_acquisition();
        }
    }

    /// The lock is poor: fewer than half of the lines lately found their hsync.
    fn poor(&self) -> bool {
        self.lock.recent.n >= 256 && 2 * self.lock.recent.locked < self.lock.recent.n
    }

    fn tell(&mut self, e: Event) {
        if self.events.len() == EVENTS_KEPT {
            self.events.pop_front();
        }
        self.events.push_back(e);
    }

    /// The line in hand's number in its field (-1: no field in hand).
    fn line_in_field(&self) -> i64 {
        if self.lock.cur_field < 0 {
            -1
        } else {
            self.line_idx - self.field_line0
        }
    }

    /// The lock is lost: acquisition begins again, from nothing the lock had.
    fn restart_acquisition(&mut self) {
        self.losses += 1;
        self.acquiring = true;
        self.acq_n = 0;
        self.flip.restart();
        self.lock = Lock::default();
        self.out.forget();
        self.levels.restart();
        self.rhythm.reset();
        self.stream_epoch += 1;
        self.hold.restart();
        self.vert.reset();
        self.noise.restart();
    }

    /// Acquisition: polarity, levels and line period from the stretch.
    fn acquire(&mut self) {
        let (mut best, mut bs) = (0f32, 0f32);
        let mut bl = LevelPair::default();
        for sgn in [1.0f32, -1.0] {
            if self.o.force_invert && sgn > 0.0 {
                continue;
            }
            let Some(ps) = score_pulses(&self.acq[..self.acq_n], self.fs, sgn) else {
                continue;
            };
            if ps.score > best {
                best = ps.score;
                bs = sgn;
                bl = ps.levels;
                let tus = ps.t_us;
                if self.o.std_force == 0 {
                    let s: &'static VideoStd = if (tus - NTSC.t_us).abs() < (tus - PAL.t_us).abs() {
                        &NTSC
                    } else {
                        &PAL
                    };
                    if !std::ptr::eq(s, self.std_) {
                        self.set_std(s);
                    }
                }
                self.t = tus * 1e-6 * self.fs;
            }
        }
        if best > 0.3 {
            self.levels.acquired(bs, bl.tip, bl.blank);
            self.acquiring = false;
            self.lock.line_start = -1.0;
            self.acquisitions += 1;
            // the transmitter's line period is what it was before, and known far better than from this buffer
            let known = if self.o.hold {
                self.hold.period()
            } else {
                None
            };
            match known {
                Some(k) if (self.t - k).abs() < 0.25 => self.t = k,
                _ => self.hold.forget_period(),
            }
            let (low_end, line_us, std) = (bs > 0.0, self.t / self.fs * 1e6, self.std_.name);
            self.tell(Event::Acquired {
                low_end,
                tip: bl.tip,
                blank: bl.blank,
                line_us,
                std,
                score: best,
            });
        }
        if self.acquiring && self.o.hold {
            if let Some(got) = acquire_by_fold(
                &self.acq[..self.acq_n],
                self.fs,
                self.levels.sign,
                self.o.std_force,
                self.std_,
                self.hold.period(),
            ) {
                self.acquired_by_fold(got);
            }
        }
        if self.acquiring {
            let mut sum = 0f64;
            let mut k = 0usize;
            for i in (0..self.acq_n).step_by(4) {
                sum += self.acq[i] as f64;
                k += 1;
            }
            self.acq_mean = if k > 0 { (sum / k as f64) as f32 } else { 0.0 };
            self.acq_missed += 1;
        }
        self.acq_n = 0;
    }

    fn acquired_by_fold(&mut self, got: FoldLock) {
        if !std::ptr::eq(got.std, self.std_) {
            self.set_std(got.std);
        }
        self.t = got.t;
        self.levels.set(got.tip, got.blank);
        self.acquiring = false;
        self.acquisitions += 1;
        // sample j of the buffer is sample n - 1 - acq_n + j of the signal
        self.lock.line_start =
            (self.n - 1 - self.acq_n as u64) as f64 + got.edge - self.hold.reference();
        self.hold.acquired();
        self.tell(Event::AcquiredByFold {
            parts: got.parts,
            tip: self.levels.tip,
            blank: self.levels.blank,
            line_us: self.t / self.fs * 1e6,
            std: self.std_.name,
        });
    }

    fn in_picture(&self, k: i64) -> bool {
        k >= 0 && k < self.std_.window.lines as i64
    }

    /// A line has ended: levels are measured on it, then its burst, and it is drawn.
    fn render_line(&mut self, ls: f64, locked: bool, own: Option<LevelPair>) {
        if self.lock.cur_field < 0 {
            return;
        }
        let l = LineInfo {
            ls,
            k: self.line_idx - self.field_line0 - self.std_.window.first_line,
            field: self.lock.cur_field,
            colour: LineColour::default(),
            own,
        };
        let picture = self.in_picture(l.k);
        if picture && locked && own.is_none() && !self.hold.holding() {
            self.levels.measure(&self.r, ls);
        }
        if self.comb {
            self.comb_line(&l, picture, locked);
        } else if picture {
            self.notch_line(l, locked);
        }
    }

    fn notch_line(&mut self, mut l: LineInfo, locked: bool) {
        let b = self.filt.burst(&self.r, l.ls);
        l.colour = self.colour(b, locked);
        let lv = self.drawn_against(&l);
        let p = DrawParams {
            sign: self.levels.sign,
            tip: lv.tip,
            blank: lv.blank,
            cdel: self.filt.cdel(),
        };
        let row = self.out.row(self.lock.cur_field, l.k as usize);
        self.drawer.draw(row, &self.r, &l, &p, &self.filter_colour);
        self.row_drawn(l.k);
    }

    fn comb_line(&mut self, l: &LineInfo, picture: bool, locked: bool) {
        let at = Place {
            field: l.field,
            k: l.k,
            epoch: self.stream_epoch,
        };
        if picture {
            let lv = self.drawn_against(l);
            let b = self.sep.take(&self.r, l.ls, at, self.levels.sign, lv);
            let c = self.colour(b, locked);
            self.sep.refer(&c);
        } else {
            self.sep.pass(at);
        }
        let above = l.k - self.sep.lag() as i64;
        if self.in_picture(above) {
            let row = self.out.row(self.lock.cur_field, above as usize);
            if self.sep.draw(row, &self.filter_colour) {
                self.row_drawn(above);
            }
        }
    }

    /// What the burst lock makes of a line's burst.
    fn colour(&mut self, b: Option<Burst>, locked: bool) -> LineColour {
        let wanted = self.o.colour && (locked || (self.hold.holding() && self.burst.averaging()));
        let mut c = LineColour::default();
        if wanted {
            if let Some(b) = b {
                let (on, v) =
                    self.burst
                        .line(&b, self.line_idx, self.levels.blank - self.levels.tip);
                c.on = on;
                c.v_switched = v;
            }
        }
        c.phase = self.burst.phase();
        c.size = self.burst.size();
        if c.on {
            c.calm = self.burst.calm();
        }
        c
    }

    fn drawn_against(&self, l: &LineInfo) -> LevelPair {
        l.own.unwrap_or(LevelPair {
            tip: self.levels.tip,
            blank: self.levels.blank,
        })
    }

    /// Row k of the field has been drawn: the newest sample it was drawn from is the newest taken, that far before
    /// the end of the block in hand.
    fn row_drawn(&mut self, k: i64) {
        let t = if self.blk_t > 0.0 {
            self.blk_t - (self.blk_end - self.n) as f64 / self.fs
        } else {
            0.0
        };
        self.out
            .row_drawn(self.lock.cur_field, k as usize, t, self.pic.smooth_lines);
    }

    /// The line in hand is closed, and the next begins at next_start. moved: its sync was at other levels.
    fn close_line(&mut self, next_start: f64, moved: bool) {
        let vs = self.low.line_samples as f64 > 0.5 * self.t;
        if self.o.hold {
            if self.hold.coasting() && self.rhythm.knows(self.lock.cur_field) {
                self.vert.reset();
            } else {
                let s = SyncSamples {
                    ring: &self.sync_ring,
                    n: self.n,
                };
                let lv = LevelPair {
                    tip: self.levels.tip,
                    blank: self.levels.blank,
                };
                let found = self.vert.line(
                    &s,
                    self.lock.line_start,
                    self.t,
                    self.fs,
                    self.levels.sign,
                    lv,
                    self.std_.pal,
                    self.line_idx,
                );
                if let Some(st) = found {
                    self.found_start(st, StartBy::Halves);
                }
            }
        }
        if self.hold.holding() {
            self.lock.pending_start = None;
        } else if !moved {
            if let Some(p) = self.lock.pending_start.take() {
                self.found_start(p, StartBy::Run);
            } else if let Some(broad) = self
                .low
                .line_long_start
                .filter(|_| vs && !self.low.prev_vsync)
            {
                // field start: phase of the broad-pulse start inside this line
                let mut ph = (broad as f64 - self.lock.line_start) / self.t;
                ph -= (ph + 0.25).floor();
                self.lock.pending_start = Some(FieldStart {
                    kind: if ph.abs() < 0.25 { 0 } else { 1 },
                    line: self.line_idx,
                });
            }
        }
        if self.lock.pending_start.is_none() {
            let in_hand = FieldStart {
                kind: self.lock.cur_field,
                line: self.field_line0,
            };
            let wait = if self.hold.holding() {
                VertSync::WAIT
            } else {
                0
            };
            if let Some(due) = self.rhythm.overdue(in_hand, self.line_idx - wait) {
                self.fields_coasted += 1;
                self.start_field(due);
            }
        }
        let mut next_start = next_start;
        if self.o.hold {
            let broad = vs || self.vert.broad();
            next_start = self.held_line(next_start, broad);
        }
        self.low.next_line(vs);
        self.line_idx += 1;
        self.lock.line_start = next_start;
        self.refresh_switches();
    }

    fn faint(&self) -> bool {
        self.o.hold && self.hold.lately(2 * self.std_.field_lines as i32)
    }

    fn signal(&self) -> Signal {
        if self.hold.holding() {
            Signal::Held
        } else if self.faint() {
            Signal::Faint
        } else {
            Signal::Steady
        }
    }

    /// A field start has been found: the field begins there, or where the rhythm says, or not at all.
    fn found_start(&mut self, s: FieldStart, by: StartBy) {
        let in_hand = FieldStart {
            kind: self.lock.cur_field,
            line: self.field_line0,
        };
        let fl = self.std_.field_lines;
        let at = if self.o.flywheel {
            if by == StartBy::Run {
                self.rhythm.found(in_hand, s, fl)
            } else {
                let sig = self.signal();
                self.rhythm.seen(in_hand, s, fl, sig)
            }
        } else if by == StartBy::Halves && in_hand == s {
            return;
        } else {
            Some(s)
        };
        let Some(at) = at else { return };
        if at != s {
            self.starts_put_right += 1;
        }
        self.start_field(at);
    }

    fn sync_snr(&self) -> f32 {
        if !self.acquiring && self.levels.settled() {
            self.noise
                .snr(self.levels.blank - self.levels.tip, SyncNoise::LINES)
        } else {
            0.0
        }
    }

    /// The line in hand has ended (with the hold): how noisy its sync is, and the line into the fold. Returns where
    /// the next line begins.
    fn held_line(&mut self, next: f64, broad: bool) -> f64 {
        let s = SyncSamples {
            ring: &self.sync_ring,
            n: self.n,
        };
        if self
            .noise
            .line(&s, self.lock.line_start, self.fs, self.std_.fsc)
        {
            let depth = self.levels.blank - self.levels.tip;
            if self.noise.round() {
                let snr = self.noise.snr(depth, SyncNoise::LINES);
                if snr > 0.0 {
                    self.burst.sync_snr(snr);
                    self.sep.sync_snr(snr);
                }
                self.lock.snr_now = self.noise.snr(depth, SyncNoise::EVERY);
            }
            if self.hold.clean() && self.lock.lines >= 128 && depth > 0.2 {
                self.depth_ref += (if self.depth_ref > 0.0 {
                    1.0 / 16.0
                } else {
                    1.0
                }) * (depth - self.depth_ref);
            }
        }
        let line = Line {
            start: self.lock.line_start,
            next,
            idx: self.line_idx,
            lines: self.lock.lines,
            broad,
            t: self.t,
            sign: self.levels.sign,
            levels: LevelPair {
                tip: self.levels.tip,
                blank: self.levels.blank,
            },
            snr: self.lock.snr_now,
        };
        let v = self.hold.line(&s, &line);
        self.t = v.t;
        if let Some(lv) = v.levels {
            self.levels.set(lv.tip, lv.blank);
        }
        if let Some(FoldRephase { by, had_one }) = v.rephased {
            let (us, line) = (by / self.fs * 1e6, self.line_in_field());
            self.tell(Event::RephasedByFold { us, line, had_one });
            self.rephases += 1;
            self.stream_epoch += 1;
            self.rhythm.doubt();
            self.vert.reset();
        }
        v.next
    }

    /// A field begins, at line s.line: the one before it is done.
    fn start_field(&mut self, s: FieldStart) {
        self.out.next_field(
            self.lock.cur_field,
            s.kind,
            self.pic.smooth_lines,
            self.pic.strips,
        );
        self.lock.cur_field = s.kind;
        self.field_line0 = s.line;
        self.fields_seen += 1;
    }

    fn in_a_run(&self, edge: f64) -> bool {
        self.lock.stray_run >= 2
            && self.lock.last_stray >= 0.0
            && (edge - self.lock.last_stray - self.t).abs() < 0.03 * self.t
    }

    /// An hsync-width pulse has ended: it began at edge and was len samples long.
    fn on_hsync(&mut self, edge: f64, len: f64) {
        if self.lock.line_start < 0.0 {
            self.lock.line_start = edge;
            return;
        }
        let pred = self.lock.line_start + self.t;
        // where the hsync began: by its start, or by its end less how long hsyncs are, whichever is nearer
        let by_end = edge + len - self.lock.hs_len;
        let odd = self.lock.hs_len > 0.0 && (len - self.lock.hs_len).abs() > 0.1e-6 * self.fs;
        let at = if odd && (by_end - pred).abs() < (edge - pred).abs() {
            by_end
        } else {
            edge
        };
        let say = self.hold.pulses();
        let held = say == Pulses::Counted;
        let window = if held {
            LineHold::TIGHT_US * 1e-6 * self.fs
        } else if say == Pulses::Guarded && !self.in_a_run(edge) {
            LineHold::NEAR_US * 1e-6 * self.fs
        } else {
            0.08 * self.t
        };
        if (at - pred).abs() <= window {
            let mut ns = pred;
            if !held {
                self.lock.hs_len = if self.lock.hs_len > 0.0 {
                    self.lock.hs_len + clamp(len - self.lock.hs_len, -1.0, 1.0) * (1.0 / 16.0)
                } else {
                    len
                };
                ns = 0.6 * at + 0.4 * pred;
                self.t = 0.995 * self.t + 0.005 * (ns - self.lock.line_start);
            }
            self.lock.miss_run = 0;
            self.lock.stray_run = 0;
            self.end_line(ns, true);
            return;
        }
        // an hsync-width pulse off the grid: noise, an equalising pulse, or the picture has jumped
        if self.lock.last_stray >= 0.0
            && (edge - self.lock.last_stray - self.t).abs() < 0.03 * self.t
        {
            self.lock.stray_run += 1;
        } else {
            self.lock.stray_run = 1;
        }
        self.lock.last_stray = edge;
        if self.lock.stray_run >= 6 && self.lock.miss_run >= 4 {
            let us = remainder(edge - self.lock.line_start, self.t) / self.fs * 1e6;
            let (line, missed) = (self.line_in_field(), self.lock.miss_run);
            self.tell(Event::Rephased { us, line, missed });
            self.rephases += 1;
            self.stream_epoch += 1;
            if self.faint() {
                self.rhythm.doubt();
            } else {
                self.rhythm.forget();
            }
            self.lock.line_start = edge;
            self.low.forget_line();
            self.lock.stray_run = 0;
            self.lock.miss_run = 0;
            self.hold.jumped();
            self.vert.reset();
        }
    }
}

/// The decode half: discriminator output in, frames out; and the channel filter's steering.
pub struct Decode {
    dec: Decoder,
    chan: Option<ChannelSteer>,
    fs: f64,
}

impl Decode {
    /// d: the block of discriminator output demod() gave; t_end: when the adapter took its last sample (steady
    /// clock, s; 0: not known), for the frames' LineTimes.
    pub fn decode(&mut self, d: &[f32], t_end: f64) {
        if let Some(chan) = &self.chan {
            self.dec.filtered_by(chan.shared().in_use());
        }
        self.dec.push_block(d, t_end);
        if let Some(chan) = &mut self.chan {
            chan.steer(&self.dec.sync(), d.len() as f64 / self.fs);
        }
    }
    /// What the decoder has told of itself since this was last asked (EVENTS_KEPT of it at most), oldest first.
    pub fn events(&mut self) -> impl Iterator<Item = Event> + '_ {
        self.dec.events.drain(..)
    }
    pub fn stats(&self) -> DecoderStats {
        let mut s = self.dec.stats();
        if let Some(chan) = &self.chan {
            add_filter(&mut s, chan.shared());
        }
        s
    }
}

fn add_filter(s: &mut DecoderStats, sh: &Shared) {
    s.filter_mhz = sh.width();
    s.filter_centre = sh.in_use().centre;
    s.filter_changes = sh.changes();
}

/// IQ (at fs_in) -> DC removal -> NCO -> [halfband /2 at 40 MS/s] -> [channel filter, while the sync is noisy] ->
/// FM discriminator -> decoder. One thread; or split() for two.
pub struct FrontEnd {
    pub demod: Demod,
    pub decode: Decode,
    picture: Arc<PictureSwitch>,
    dbuf: Vec<f32>,
}

impl FrontEnd {
    /// fs_in: 40e6 or 20e6; shift_hz: the carrier's offset from the stream centre.
    pub fn new(fs_in: f64, shift_hz: f64, sink: FrameSink, o: DecoderOpts, p: PictureOpts) -> Self {
        let fs_out = if fs_in >= 40e6 { fs_in / 2.0 } else { fs_in };
        let picture = Arc::new(PictureSwitch::new(p));
        let (run, steer) = if o.channel_filter && o.hold {
            let (r, s) = channel_filter(fs_out, fs_in, shift_hz, o.channel_filter_in);
            (Some(r), Some(s))
        } else {
            (None, None)
        };
        FrontEnd {
            demod: Demod::new(fs_in, shift_hz, run),
            decode: Decode {
                dec: Decoder::new(fs_out, sink, o, picture.clone()),
                chan: steer,
                fs: fs_out,
            },
            picture,
            dbuf: Vec::new(),
        }
    }
    /// The switches, which any thread may set; the decoder takes the new set at the next line.
    pub fn picture(&self) -> Arc<PictureSwitch> {
        self.picture.clone()
    }
    pub fn fs_demod(&self) -> f64 {
        self.demod.fs_out()
    }
    /// demod + decode; t_end as decode()'s
    pub fn feed(&mut self, x: &[Cf], t_end: f64) {
        let mut d = std::mem::take(&mut self.dbuf);
        self.demod.demod(x, &mut d);
        self.decode.decode(&d, t_end);
        self.dbuf = d;
    }
    pub fn stats(&self) -> DecoderStats {
        self.decode.stats()
    }
    /// The two halves, for two threads.
    pub fn split(self) -> (Demod, Decode) {
        (self.demod, self.decode)
    }
}
