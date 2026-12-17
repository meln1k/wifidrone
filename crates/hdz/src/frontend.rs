//! Front end: 40 MS/s IQ samples -> the picture stream of each video frame. Streaming port of kepyur's
//! spike/ofdm.py and thumb.picture_symbols / stream_bits, as fpvDROID's native/dsp/hdz/frontend.cpp and prefix.cpp.
//!
//! It is two halves. The sync side (`FrontEndSync`) finds and corrects each symbol: acquisition by the cyclic prefix,
//! then per symbol the FFT, the continual pilots' phase and timing, the scattered pilots' sums over the channel
//! window. The equalizer side (`Equalizer`) equalizes each symbol half a channel window later, tells its kind, lays
//! out the frames and gives their picture cells. `FrontEnd` runs both on one thread; `FrontEnd::split` gives the two
//! halves for two threads (as fpvDROID's radio runs `push_sync` and `equalize`), joined by `EqBatch`es of `EqIn`.

use crate::band::{msps, Band};
use crate::channel::channel_gain;
use crate::complex::{Cd, Cf};
use crate::datalink::{DataLink, Osd};
use crate::doubt::{add_doubts, CarrierNoise};
use crate::fft::fft1024;
use crate::mode::{
    told_mode, undecoded_mode, Mode, PictureStart, VtxMode, HEADER_SPAN, MAX_STREAM, MODES,
    TAIL_END,
};
use crate::mrc::Mrc;
use crate::resample::{ramp, Resampler};
use crate::symbol_kind::{Place, Shares, SymbolKinds};
use crate::tables::{CP, DATA_CELL, N, PILOTS, PILOT_SIGNS, T, XOR_PATTERN};
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::atomic::{AtomicU32, AtomicU64, AtomicU8, Ordering::Relaxed};
use std::sync::{Arc, OnceLock};
use std::time::Instant;

/// The band's carriers (-444 .. 444) and its comb carriers.
pub const NB: usize = 889;
pub const NC: usize = 112;

/// What the equalizer is given for a frame's picture rows row0 <= r < row1: their cells (one byte each: the four
/// stream bits, doubt.rs's doubts above them), the VTX's mode, row0, row1.
pub type FrameFn<'a> = dyn FnMut(&[u8], &'static Mode, i32, i32) + 'a;

#[derive(Clone, Copy, Debug)]
pub struct Status {
    pub locked: bool,
    /// Relative to the tuned centre.
    pub carrier_hz: f64,
    /// The VTX's sample clock against ours.
    pub clock_ppm: f64,
    /// Constellation error, as ofdm.py prints it.
    pub evm_db: f64,
    /// Whole frames; frames begun and lost.
    pub frames: u64,
    pub dropped: u64,
    /// Of `frames`, those not given: the VTX said it was in a mode the decoder does not take.
    pub held: u64,
    /// Per antenna: channel power over the noise on the empty carriers (0: none yet, or unlocked).
    pub ant_snr_db: [f32; 2],
    /// 1 or 2: how many of ant_snr_db are set.
    pub ants: i32,
    /// The VTX's mode, as its frames settled it.
    pub mode: &'static Mode,
}

impl Default for Status {
    fn default() -> Self {
        Status {
            locked: false,
            carrier_hz: 0.0,
            clock_ppm: 0.0,
            evm_db: 0.0,
            frames: 0,
            dropped: 0,
            held: 0,
            ant_snr_db: [0.0; 2],
            ants: 1,
            mode: MODES[0],
        }
    }
}

/// Seconds spent per stage. Only `FrontEnd::push` / `push_resampled` (one thread) and the block decoder count; the two
/// halves apart count none.
#[derive(Clone, Copy, Debug, Default)]
pub struct Profile {
    pub resample: f64,
    pub sync_fft: f64,
    pub equalize: f64,
    pub blocks: f64,
    pub colour: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum EqKind {
    #[default]
    Symbol,
    Lock,
    Unlock,
    /// The window moved onto the symbols again after missing samples (`sym`: the how-manyth time).
    Moved,
}

/// What the equalizer takes per symbol: the band of symbol `sym` as the sync side wrote it, and for the symbol half a
/// channel window before it (the one equalized now) the scattered pilots' sums over the window around it and its
/// pilot phase. Or a lock / unlock / move, in order with the symbols. With two antennas the second's band and sums too.
#[derive(Clone)]
pub struct EqIn {
    pub kind: EqKind,
    pub ph: u8,
    pub sym: u64,
    pub h2r: [f32; NC],
    pub h2i: [f32; NC],
    pub cnt: [f32; NC],
    pub band: [Cf; NB],
    pub ants: u8,
    /// The samples' 0 Hz (the adapter's DC) as a carrier of the band.
    pub dc: f32,
    /// Per antenna: power on the empty centre carriers, a running mean.
    pub noise: [f32; 2],
    pub h2r_b: [f32; NC],
    pub h2i_b: [f32; NC],
    pub band_b: [Cf; NB],
}

impl Default for EqIn {
    fn default() -> Self {
        EqIn {
            kind: EqKind::Symbol,
            ph: 0,
            sym: 0,
            h2r: [0.0; NC],
            h2i: [0.0; NC],
            cnt: [0.0; NC],
            band: [Cf::default(); NB],
            ants: 1,
            dc: 0.0,
            noise: [0.0; 2],
            h2r_b: [0.0; NC],
            h2i_b: [0.0; NC],
            band_b: [Cf::default(); NB],
        }
    }
}

/// A batch of `EqIn` from `FrontEndSync::push_sync` to `Equalizer::equalize`. Its entries are kept when it is cleared
/// and written over when it is filled again, so a batch that goes round costs no allocation and no zeroing.
#[derive(Default)]
pub struct EqBatch {
    syms: Vec<EqIn>,
    len: usize,
}

impl EqBatch {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn clear(&mut self) {
        self.len = 0;
    }
    pub fn len(&self) -> usize {
        self.len
    }
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
    pub fn as_slice(&self) -> &[EqIn] {
        &self.syms[..self.len]
    }
    fn next(&mut self) -> &mut EqIn {
        if self.len == self.syms.len() {
            self.syms.push(EqIn::default());
        }
        self.len += 1;
        &mut self.syms[self.len - 1]
    }
}

// ---- constants ----

const RING: u64 = 1 << 19; // samples kept: 19 ms (31 narrow), more than the 200 symbols acquire reads
const BACK: i32 = 8; // the FFT window starts this many samples inside the prefix
const ACQ_SYMS: i32 = 200; // symbols a lock's cp_start averages
const NO_FRAME: u64 = 12800; // symbols (0.5 s) locked without a picture: unlock
const SEARCH_SYMS: i32 = 64; // symbols whose power lines the band up with the mask
const HOLD: i32 = 512; // symbols (20 ms) without pilot coherence before the lock is given up
const FLY_MAX: i32 = 30; // frames started on schedule without their header being seen
const UNREAD: i32 = 8; // symbols in a row the equalizer cannot read before the cyclic prefix is asked ...
const UNREAD_EVERY: i32 = 64; // ... and again every so many while that goes on
const MOVES_UNREAD: u32 = 3; // window moves in a row the equalizer did not read after: then lock again
const GAIN_EVERY: u64 = 4; // symbols equalized by one working-out of the channel's gains (a pilot cycle)
const BAD_SYM: f32 = 0.016; // constellation error (-18 dB) of a symbol that is noise
const KP: f64 = 0.1;
const KI: f64 = 0.0025;
const KF: f64 = 0.02;
const PREFIX_LINE: f64 = 0.5;
const LOOK_LINE: f64 = 0.49;
const PIECE: usize = 32;

const fn carrier(j: i32) -> i32 {
    j - 513
}
const fn bin(k: i32) -> i32 {
    k + 513
}
const B0: usize = bin(-444) as usize;
const MID: usize = bin(0) as usize;
const END: usize = B0 + NB;

fn any_cycle(m: &Mode) -> u32 {
    (1u32 << m.long_every) - 1
}

/// `gap` symbols as frames of mode m: how many they are, and the symbols over (one per long frame among them).
fn frames_in(m: &Mode, gap: u64) -> (i64, i64) {
    let cyc = m.cycle() as u64;
    let n = ((gap * m.long_every as u64 + cyc / 2) / cyc) as i64;
    (n, gap as i64 - n * m.frame as i64)
}
fn whole_frames_of(m: &Mode, gap: u64) -> bool {
    let (n, longs) = frames_in(m, gap);
    n >= 1 && longs >= 0 && longs <= n / m.long_every as i64 + 1
}
fn whole_frames(gap: u64, band: Band) -> bool {
    MODES
        .iter()
        .any(|m| m.band == band && whole_frames_of(m, gap))
}
/// A header `gap` symbols after a frame's start, late against whole frames of m by no more than a header can be seen
/// late.
fn late_header(m: &Mode, gap: u64) -> bool {
    let (n, longs) = frames_in(m, gap);
    let late = longs - (n / m.long_every as i64 + 1);
    n >= 1 && late > 0 && late <= (m.picture_from - 16) as i64
}

/// Carrier sets of ofdm.py, as bin lists / masks.
struct Layout {
    pil: [usize; 24],
    comb: [usize; 112],
    all_data: [u8; N],
    scale_f: [f32; N],
    all_data_f: [f32; N],
    occupied: Vec<i32>,
    hole: Vec<i32>,
    n_scale: i32,
    n_all_data: i32,
    gx: [[u8; N]; 4],
    n_cell: [usize; 4],
    /// Pieces of at most PIECE cells whose carriers are next to each other, with the decisions laid out from the
    /// highest carrier down: (from, len).
    piece: [Vec<(u16, u8)>; 4],
}

fn lay() -> &'static Layout {
    static L: OnceLock<Layout> = OnceLock::new();
    L.get_or_init(|| {
        let mut l = Layout {
            pil: [0; 24],
            comb: [0; 112],
            all_data: [0; N],
            scale_f: [0.0; N],
            all_data_f: [0.0; N],
            occupied: vec![],
            hole: vec![],
            n_scale: 0,
            n_all_data: 0,
            gx: [[0; N]; 4],
            n_cell: [0; 4],
            piece: Default::default(),
        };
        for i in 0..24 {
            l.pil[i] = bin(PILOTS[i] as i32) as usize;
        }
        let mut n = 0;
        for j in 0..N {
            let k = carrier(j as i32);
            let is_pil = PILOTS.contains(&(k as i16));
            let band = k.abs() <= 444;
            if band && k.rem_euclid(8) == 4 {
                l.comb[n] = j;
                n += 1;
            }
            let data = band && k.abs() >= 12 && !is_pil;
            let scale = data && k.rem_euclid(8) != 4;
            let all = DATA_CELL[0][j] & DATA_CELL[1][j] & DATA_CELL[2][j] & DATA_CELL[3][j];
            l.all_data[j] = all;
            if band && !(-8..=3).contains(&k) {
                l.occupied.push(k);
            }
            l.n_scale += scale as i32;
            l.n_all_data += all as i32;
            l.scale_f[j] = scale as i32 as f32;
            l.all_data_f[j] = all as f32;
            if (-8..=3).contains(&k) && k != 0 {
                l.hole.push(k);
            }
        }
        for ph in 0..4 {
            let mut cell = vec![];
            for j in (0..N).rev() {
                let fi = XOR_PATTERN[ph][j] >> 2;
                let fq = XOR_PATTERN[ph][j] & 3;
                l.gx[ph][j] = (fi >= 2) as u8
                    | ((fq >= 2) as u8) << 1
                    | ((fi == 0 || fi == 3) as u8) << 2
                    | ((fq == 0 || fq == 3) as u8) << 3;
                let k = carrier(j as i32);
                if DATA_CELL[ph][j] != 0 && k.abs() <= 444 {
                    cell.push(j);
                }
            }
            l.n_cell[ph] = cell.len();
            let mut i = 0;
            while i < cell.len() {
                let mut len = 1;
                while i + len < cell.len() && len < PIECE && cell[i + len] == cell[i] - len {
                    len += 1;
                }
                l.piece[ph].push(((END - 1 - cell[i]) as u16, len as u8));
                i += len;
            }
        }
        l
    })
}

fn wrap(a: f64) -> f64 {
    a - 2.0 * PI * ((a + PI) / (2.0 * PI)).floor()
}

/// atan2 within 1e-6 rad, an angle wrapped to +-pi, and sin / cos within 1e-7: polynomials without branches.
#[inline(always)]
fn atan2_fast(y: f32, x: f32) -> f32 {
    let (ax, ay) = (x.abs(), y.abs());
    let t = ax.min(ay) / (ax.max(ay) + 1e-30);
    let u = t * t;
    let mut r = t
        * (0.999_999_33
            + u * (-0.333_263_74
                + u * (0.198_798_72
                    + u * (-0.134_804_06
                        + u * (0.083_741_55 + u * (-0.036_898_628 + u * 0.007_825_483))))));
    r = if ay > ax { (PI / 2.0) as f32 - r } else { r };
    r = if x < 0.0 { PI as f32 - r } else { r };
    r.copysign(y)
}
#[inline(always)]
fn wrap_fast(a: f32) -> f32 {
    a - (2.0 * PI) as f32
        * ((a * (1.0 / (2.0 * PI)) as f32 + if a < 0.0 { -0.5 } else { 0.5 }) as i32 as f32)
}
#[inline(always)]
fn sincos_fast(a: f32) -> (f32, f32) {
    // through the half angle, where short polynomials do
    let h = a / 2.0;
    let u = h * h;
    let sh = h
        * (0.999_999_996
            + u * (-0.166_666_58
                + u * (0.008_333_051 + u * (-0.000_198_090_46 + u * 2.605_166_2e-6))));
    let ch = 0.999_999_95
        + u * (-0.499_999_05 + u * (0.041_663_58 + u * (-0.001_385_366_7 + u * 2.315_317_4e-5)));
    (2.0 * sh * ch, 1.0 - 2.0 * sh * sh)
}

/// (fr, fi)[i] += x[i] conj(y[i]); returns the sum of |x[i]|^2.
#[inline(always)]
fn corr_add(x: &[Cf], y: &[Cf], fr: &mut [f32], fi: &mut [f32]) -> f32 {
    let n = x.len();
    let (y, fr, fi) = (&y[..n], &mut fr[..n], &mut fi[..n]);
    let mut pw = 0f32;
    for i in 0..n {
        let (xr, xi, yr, yi) = (x[i].re, x[i].im, y[i].re, y[i].im);
        fr[i] += xr * yr + xi * yi;
        fi[i] += xi * yr - xr * yi;
        pw += xr * xr + xi * xi;
    }
    pw
}

#[derive(Clone)]
struct PrefixSums {
    re: Box<[f32; T]>,
    im: Box<[f32; T]>,
    power: f64,
    syms: i32,
    at: u64,
}
const PS_NONE: u64 = u64::MAX;

impl PrefixSums {
    fn new() -> Self {
        PrefixSums {
            re: Box::new([0.0; T]),
            im: Box::new([0.0; T]),
            power: 0.0,
            syms: 0,
            at: PS_NONE,
        }
    }
    fn add(&mut self, next: &PrefixSums) {
        for n in 0..T {
            self.re[n] += next.re[n];
            self.im[n] += next.im[n];
        }
        self.power += next.power;
        self.syms += next.syms;
    }
    /// The place in the period from which the CP places agree best (and their sum). None when that is under `line` of
    /// the samples' power.
    fn search(&self, line: f64) -> (bool, usize, Cd) {
        let p = self.power / (self.syms as f64 * T as f64);
        let f: Vec<Cd> = (0..T)
            .map(|n| Cd::new(self.re[n] as f64, self.im[n] as f64))
            .collect();
        let mut w = Cd::default();
        let (mut best_w, mut best_i) = (Cd::default(), 0);
        let n2 = |z: Cd| z.re * z.re + z.im * z.im;
        for &fm in &f[..CP] {
            w += fm;
        }
        for i in 0..T {
            if n2(w) > n2(best_w) {
                best_w = w;
                best_i = i;
            }
            w += f[(i + CP) % T] - f[i];
        }
        (
            n2(best_w).sqrt() >= line * (CP as f64 * self.syms as f64 * p + 1e-30),
            best_i,
            best_w,
        )
    }
}

/// The values the two halves share (the equalizer writes, the sync side reads).
struct Shared {
    frames: AtomicU64,
    dropped: AtomicU64,
    held: AtomicU64,
    evm_acc: AtomicU64,
    signal: [AtomicU32; 2],
    shown_mode: AtomicU8,
    prefix_asks: AtomicU32,
    moves_read: AtomicU32,
}

impl Shared {
    fn new(mode: &Mode) -> Self {
        Shared {
            frames: AtomicU64::new(0),
            dropped: AtomicU64::new(0),
            held: AtomicU64::new(0),
            evm_acc: AtomicU64::new((-1f64).to_bits()),
            signal: [AtomicU32::new(0), AtomicU32::new(0)],
            shown_mode: AtomicU8::new(mode.id),
            prefix_asks: AtomicU32::new(0),
            moves_read: AtomicU32::new(0),
        }
    }
    fn signal(&self, x: usize) -> f32 {
        f32::from_bits(self.signal[x].load(Relaxed))
    }
    fn set_signal(&self, x: usize, v: f32) {
        self.signal[x].store(v.to_bits(), Relaxed)
    }
}

// ---------------------------------------------------------------------------------------------- the sync side

/// Where the sync side puts each symbol (and lock, unlock, move): into a batch, or straight to the equalizer.
trait Sink {
    const OWN: bool;
    fn event(&mut self, k: EqKind, n: u32);
    fn slot(&mut self, sym: u64) -> &mut EqIn;
    fn done(&mut self, sym: u64);
}

struct BatchSink<'a>(&'a mut EqBatch);
impl Sink for BatchSink<'_> {
    const OWN: bool = false;
    fn event(&mut self, k: EqKind, n: u32) {
        let e = self.0.next();
        e.kind = k;
        e.sym = n as u64;
    }
    fn slot(&mut self, _sym: u64) -> &mut EqIn {
        self.0.next()
    }
    fn done(&mut self, _sym: u64) {}
}

struct OwnSink<'a, 'f> {
    eq: &'a mut Equalizer,
    own: &'a mut Vec<EqIn>,
    on_frame: &'a mut FrameFn<'f>,
}
impl Sink for OwnSink<'_, '_> {
    const OWN: bool = true;
    fn event(&mut self, k: EqKind, n: u32) {
        self.eq.eq_apply(k, n);
    }
    fn slot(&mut self, sym: u64) -> &mut EqIn {
        let n = self.own.len() as u64;
        &mut self.own[(sym % n) as usize]
    }
    fn done(&mut self, sym: u64) {
        let n = self.own.len() as u64;
        let here = Loc {
            seq: OWN_SEQ,
            idx: (sym % n) as u32,
        };
        let own = &*self.own;
        self.eq.equalize_in(
            &own[here.idx as usize],
            here,
            &|l: Loc| &own[l.idx as usize],
            self.on_frame,
            true,
        );
    }
}

/// The front end's sync side: symbols found, corrected and FFT'd, to the equalizer (`push_sync`). Its `status` is the
/// front end's.
pub struct FrontEndSync {
    fs: f64,
    sp: f64,
    offset_hz: f64,
    avg: usize,
    ants: usize,
    look: usize,
    rs: Resampler,
    rs_b: Resampler,
    rs_out: Vec<Cf>,
    rs_out_b: Vec<Cf>,
    /// Samples a piece of `push_into` (one resampler output of 4096 inputs), so the ring never laps what run() needs.
    piece: usize,
    ring: [Vec<Cf>; 2],
    ny: u64,
    acq_from: u64,
    locked: bool,
    sym_t: f64,
    drift: f64,
    cfo: f64,
    nco_phase: f64,
    nco_at: f64,
    last_c: f64,
    last_w: f64,
    have_ref: bool,
    pref: [[Cf; 24]; 2],
    bad: i32,
    sym_in: u64,
    sq: [Vec<Cf>; 2],
    win_ph: Vec<u8>,
    ph_votes: [f32; 4],
    h2_sum: [[Cd; 112]; 2],
    h2_cnt: [i32; 112],
    noise: [f32; 2],
    fft_buf: Vec<Cf>,
    fr: Vec<f32>,
    fi: Vec<f32>,
    tr: [Vec<f32>; 2],
    ti: [Vec<f32>; 2],
    cr: Vec<f32>,
    ci: Vec<f32>,
    pow_bins: Vec<f64>,
    last_frame_sym: u64,
    seen_frames: u64,
    asks_seen: u32,
    moves: u32,
    lock_moves: u32,
    kept: PrefixSums,
    prof: Profile,
    shared: Arc<Shared>,
}

impl FrontEndSync {
    fn new(
        offset_hz: f64,
        avg_cycles: i32,
        antennas: i32,
        band: Band,
        shared: Arc<Shared>,
    ) -> Self {
        let fs = msps(band) as f64 * 1e6;
        let avg = 4 * avg_cycles.max(1) as usize;
        let ants = if antennas == 2 { 2 } else { 1 };
        let rs = Resampler::new(offset_hz, band);
        let cap = rs.capacity(4096);
        let two = |n: usize| if ants == 2 { n } else { 0 };
        FrontEndSync {
            fs,
            sp: fs / N as f64,
            offset_hz,
            avg,
            ants,
            look: avg / 2 - 1,
            rs,
            rs_b: Resampler::new(offset_hz, band),
            rs_out: vec![Cf::default(); cap],
            piece: cap,
            rs_out_b: vec![Cf::default(); two(cap)],
            ring: [
                vec![Cf::default(); RING as usize],
                vec![Cf::default(); two(RING as usize)],
            ],
            ny: 0,
            acq_from: 0,
            locked: false,
            sym_t: 0.0,
            drift: 0.0,
            cfo: 0.0,
            nco_phase: 0.0,
            nco_at: 0.0,
            last_c: 0.0,
            last_w: 0.0,
            have_ref: false,
            pref: [[Cf::default(); 24]; 2],
            bad: 0,
            sym_in: 0,
            sq: [
                vec![Cf::default(); avg * 28],
                vec![Cf::default(); two(avg * 28)],
            ],
            win_ph: vec![0; avg],
            ph_votes: [0.0; 4],
            h2_sum: [[Cd::default(); 112]; 2],
            h2_cnt: [0; 112],
            noise: [0.0; 2],
            fft_buf: vec![Cf::default(); N],
            fr: vec![0.0; N],
            fi: vec![0.0; N],
            tr: [vec![0.0; N], vec![0.0; two(N)]],
            ti: [vec![0.0; N], vec![0.0; two(N)]],
            cr: vec![0.0; N],
            ci: vec![0.0; N],
            pow_bins: vec![0.0; N],
            last_frame_sym: 0,
            seen_frames: 0,
            asks_seen: 0,
            moves: 0,
            lock_moves: 0,
            kept: PrefixSums::new(),
            prof: Profile::default(),
            shared,
        }
    }

    pub fn antennas(&self) -> i32 {
        self.ants as i32
    }

    /// The band's samples (27 MS/s, 17 narrow) with the carrier at 0 Hz, as a `Resampler` of the band writes them:
    /// everything up to the channel window, each symbol appended to `out` for `Equalizer::equalize` (on one other
    /// thread, batches in the same order). `y_b`: the second antenna's, as many, with two antennas.
    pub fn push_sync(&mut self, y: &[Cf], out: &mut EqBatch, y_b: Option<&[Cf]>) {
        self.push_into(y, y_b, &mut BatchSink(out));
    }

    fn push_into<S: Sink>(&mut self, mut y: &[Cf], mut y_b: Option<&[Cf]>, sink: &mut S) {
        assert_eq!(
            y_b.is_some(),
            self.ants == 2,
            "the second antenna's samples, with two antennas only"
        );
        // in pieces push's size, so the ring never laps what run() still needs
        while !y.is_empty() {
            let m = y.len().min(self.piece);
            let at = (self.ny & (RING - 1)) as usize;
            let first = m.min(RING as usize - at);
            self.ring[0][at..at + first].copy_from_slice(&y[..first]);
            self.ring[0][..m - first].copy_from_slice(&y[first..m]);
            if let Some(b) = y_b {
                self.ring[1][at..at + first].copy_from_slice(&b[..first]);
                self.ring[1][..m - first].copy_from_slice(&b[first..m]);
                y_b = Some(&b[m..]);
            }
            self.ny += m as u64;
            y = &y[m..];
            self.run(sink);
        }
    }

    fn run<S: Sink>(&mut self, sink: &mut S) {
        loop {
            if !self.locked && !self.acquire(sink) {
                return;
            }
            if self.locked {
                self.track(sink);
                if self.locked {
                    return; // waiting for samples
                }
            }
        }
    }

    fn carrier_hz(&self) -> f64 {
        self.offset_hz + self.cfo + self.sp
    }

    /// ofdm.cp_start's sums of `syms` symbols of samples from `at` on (two antennas: one sum).
    fn prefix_sums(&self, at: u64, syms: i32) -> PrefixSums {
        let mut s = PrefixSums::new();
        s.syms = syms;
        s.at = at;
        for x in 0..self.ants {
            let ring = &self.ring[x];
            for k in 0..syms as u64 {
                let mut n = 0usize;
                while n < T {
                    let i = (at.wrapping_add(k * T as u64).wrapping_add(n as u64)) & (RING - 1);
                    let j = (i + N as u64) & (RING - 1);
                    let len = ((T - n) as u64).min(RING - i.max(j)) as usize;
                    let (i, j) = (i as usize, j as usize);
                    s.power += corr_add(
                        &ring[i..i + len],
                        &ring[j..j + len],
                        &mut s.re[n..],
                        &mut s.im[n..],
                    ) as f64;
                    n += len;
                }
            }
        }
        s
    }

    fn cp_start(&self, a: u64, syms: i32) -> (bool, usize, Cd) {
        self.prefix_sums(a, syms).search(PREFIX_LINE)
    }

    /// cp_start over acquire's 200 symbols at `a`, looked at first: a try that finds no prefix keeps its second
    /// half's sums, and the next try, whose first half that is, sums its own second half alone and looks at the two
    /// before asking cp_start (with no signal, tries come 100 symbols apart and cp_start summed every sample twice).
    fn acq_prefix(&mut self, a: u64) -> (bool, usize, Cd) {
        let second = a + (ACQ_SYMS / 2) as u64 * T as u64;
        if self.kept.at == a {
            let mut both = std::mem::replace(&mut self.kept, PrefixSums::new());
            self.kept = self.prefix_sums(second, ACQ_SYMS / 2);
            both.add(&self.kept);
            if !both.search(LOOK_LINE).0 {
                return (false, 0, Cd::default());
            }
        }
        let r = self.cp_start(a, ACQ_SYMS);
        if r.0 {
            self.kept.at = PS_NONE;
            return r;
        }
        if self.kept.at != second {
            self.kept = self.prefix_sums(second, ACQ_SYMS / 2);
        }
        (false, 0, Cd::default())
    }

    /// acq_prefix, then ofdm.symbols' whole-carrier search. True when locked.
    fn acquire<S: Sink>(&mut self, sink: &mut S) -> bool {
        let need = ACQ_SYMS as u64 * T as u64 + (N + CP) as u64;
        if self.ny > RING / 2 && self.acq_from < self.ny - RING / 2 {
            self.acq_from = self.ny - RING / 2; // stale: start from recent samples
        }
        if self.ny < self.acq_from + need {
            return false;
        }
        let a = self.acq_from;
        let (found, best_i, best_w) = self.acq_prefix(a);
        if !found {
            // no cyclic prefix: not an HDZero signal (at this offset)
            self.acq_from += (ACQ_SYMS / 2) as u64 * T as u64;
            return false;
        }
        let fine = -best_w.arg() / (2.0 * PI) * self.fs / N as f64;
        // power per FFT bin over SEARCH_SYMS symbols, then the whole-carrier shift that lines the occupied band and
        // the empty centre carriers up with the mask
        let mut p = std::mem::take(&mut self.pow_bins);
        p.iter_mut().for_each(|v| *v = 0.0);
        let cfo_before = self.cfo;
        self.cfo = fine;
        self.nco_at = a as f64;
        self.nco_phase = 0.0;
        for s in 0..SEARCH_SYMS as u64 {
            self.fft_symbol((a + best_i as u64 + s * T as u64) as f64);
            for x in 0..self.ants {
                for n in 0..N {
                    p[n] += (self.tr[x][n] * self.tr[x][n] + self.ti[x][n] * self.ti[x][n]) as f64;
                }
            }
        }
        self.cfo = cfo_before;
        let l = lay();
        let (mut best_d, mut best_score, mut occ, mut hole) = (0, -1e300, 0.0, 0.0);
        for d in -6..=6 {
            let mut o = 0.0;
            let mut h = 0.0;
            for &k in &l.occupied {
                o += p[((k + 1 + d) & (N as i32 - 1)) as usize];
            }
            for &k in &l.hole {
                h += p[((k + 1 + d) & (N as i32 - 1)) as usize];
            }
            o /= l.occupied.len() as f64;
            h /= l.hole.len() as f64;
            if o - h > best_score {
                best_score = o - h;
                best_d = d;
                occ = o;
                hole = h;
            }
        }
        self.pow_bins = p;
        if !(hole < 0.25 * occ) {
            // no empty centre where the mask puts it: wrong offset, or not HDZero
            self.acq_from += (ACQ_SYMS / 2) as u64 * T as u64;
            return false;
        }
        self.locked = true;
        self.cfo = fine + best_d as f64 * self.sp;
        self.sym_t = (a + best_i as u64) as f64;
        self.drift = 0.0;
        self.nco_at = a as f64;
        self.nco_phase = 0.0;
        self.fresh_symbols();
        self.noise = [-1.0; 2];
        self.lock_moves = self.moves;
        sink.event(EqKind::Lock, 0);
        true
    }

    /// What the sync side learns of the symbols from the window's place on, started afresh (a lock, a move).
    fn fresh_symbols(&mut self) {
        self.have_ref = false;
        self.ph_votes = [0.0; 4];
        self.bad = 0;
        self.sym_in = 0;
        self.last_frame_sym = 0;
        self.seen_frames = self.shared.frames.load(Relaxed);
        self.h2_sum = [[Cd::default(); 112]; 2];
        self.h2_cnt = [0; 112];
    }

    /// Missing samples moved the symbols: the window onto them there (the carrier, clock and channel kept), unless
    /// the equalizer could not read the symbols after the last MOVES_UNREAD moves: false, and the caller locks again.
    fn move_window<S: Sink>(&mut self, mv: i32, sink: &mut S) -> bool {
        if self.moves - self.lock_moves.max(self.shared.moves_read.load(Relaxed)) >= MOVES_UNREAD {
            return false;
        }
        self.sym_t = self.sym_t.floor() + mv as f64;
        self.fresh_symbols();
        self.moves += 1;
        sink.event(EqKind::Moved, self.moves);
        true
    }

    fn unlock<S: Sink>(&mut self, sink: &mut S) {
        sink.event(EqKind::Unlock, 0);
        self.locked = false;
        self.acq_from = self.sym_t.max(0.0) as u64;
    }

    /// The symbol whose cyclic prefix starts at `start`, carrier removed, to (tr, ti) of each antenna: natural FFT
    /// order, before the window's phase ramp, whose slope per carrier is returned.
    fn fft_symbol(&mut self, start: f64) -> f64 {
        let w = start + (CP as i32 - BACK) as f64;
        let i = w.floor() as u64;
        let frac = w - i as f64;
        self.nco_phase =
            wrap(self.nco_phase + 2.0 * PI * self.cfo * (i as f64 - self.nco_at) / self.fs);
        self.nco_at = i as f64;
        let at0 = (i & (RING - 1)) as usize;
        ramp(
            &mut self.cr,
            &mut self.ci,
            N,
            -self.nco_phase,
            -2.0 * PI * self.cfo / self.fs,
        );
        for a in 0..self.ants {
            let ring = &self.ring[a];
            let x: &[Cf] = if at0 + N > RING as usize {
                // the ring wraps inside the symbol
                let first = RING as usize - at0;
                self.fft_buf[..first].copy_from_slice(&ring[at0..]);
                self.fft_buf[first..].copy_from_slice(&ring[..N - first]);
                &self.fft_buf
            } else {
                &ring[at0..at0 + N]
            };
            let (cr, ci, fr, fi) = (
                &self.cr[..N],
                &self.ci[..N],
                &mut self.fr[..N],
                &mut self.fi[..N],
            );
            for k in 0..N {
                fr[k] = x[k].re * cr[k] - x[k].im * ci[k];
                fi[k] = x[k].re * ci[k] + x[k].im * cr[k];
            }
            fft1024(&mut self.fr, &mut self.fi, &mut self.tr[a], &mut self.ti[a]);
        }
        2.0 * PI * (frac - BACK as f64) / N as f64 // the window is `frac - BACK` samples off the prefix's end
    }

    /// Where the cyclic prefix puts the symbols' start, by the 8 symbols before the one at sym_t: `move` samples from
    /// the window's place. None: no prefix.
    fn prefix_move(&self) -> Option<i32> {
        let (ok, at, _) = self.cp_start((self.sym_t as u64).wrapping_sub(8 * T as u64), 8);
        ok.then(|| {
            if at <= T / 2 {
                at as i32
            } else {
                at as i32 - T as i32
            }
        })
    }

    fn track<S: Sink>(&mut self, sink: &mut S) {
        let l = lay();
        while self.locked {
            let w = self.sym_t + (CP as i32 - BACK) as f64;
            if (self.ny as f64) < w + N as f64 + 1.0 {
                return;
            }
            let t0 = if S::OWN { Some(Instant::now()) } else { None };
            let sqb = (self.sym_in % self.avg as u64) as usize * 28;
            if self.sym_in >= self.avg as u64 {
                // the symbol leaving the window takes its pilots with it
                let ph = self.win_ph[(self.sym_in % self.avg as u64) as usize] as usize;
                for x in 0..self.ants {
                    for n in (ph..112).step_by(4) {
                        let q = self.sq[x][sqb + n / 4];
                        self.h2_sum[x][n] = self.h2_sum[x][n] - Cd::new(q.re as f64, q.im as f64);
                    }
                }
                for n in (ph..112).step_by(4) {
                    self.h2_cnt[n] -= 1;
                }
            }
            // bin j (carrier j - 513) is the FFT's (j + 512) mod N times exp(i wph (j - 512)), the window's ramp
            let wph = self.fft_symbol(self.sym_t);

            // common phase and timing slope from the continual pilots against their running reference (two antennas:
            // each over its own antenna's reference, the two added: phase and timing are common)
            let mut mg = [0f32; 24];
            let mut phi = [0f32; 24];
            if !self.have_ref {
                for x in 0..self.ants {
                    for i in 0..24 {
                        let j = l.pil[i] as i64;
                        let f = ((j + (N / 2) as i64) & (N as i64 - 1)) as usize;
                        self.pref[x][i] = Cf::new(self.tr[x][f], self.ti[x][f])
                            * Cf::polar(1.0, (wph * (j - (N / 2) as i64) as f64) as f32);
                    }
                }
                self.have_ref = true;
            }
            for i in 0..24 {
                let j = l.pil[i] as i64;
                let f = ((j + (N / 2) as i64) & (N as i64 - 1)) as usize;
                let (pr, pi) = (self.pref[0][i].re, self.pref[0][i].im);
                let (t0r, t0i) = (self.tr[0][f], self.ti[0][f]);
                let mut zr = t0r * pr + t0i * pi;
                let mut zi = t0i * pr - t0r * pi;
                let mut pp = pr * pr + pi * pi;
                if self.ants == 2 {
                    let (qr, qi) = (self.pref[1][i].re, self.pref[1][i].im);
                    let (t1r, t1i) = (self.tr[1][f], self.ti[1][f]);
                    zr += t1r * qr + t1i * qi;
                    zi += t1i * qr - t1r * qi;
                    pp += qr * qr + qi * qi;
                }
                mg[i] = (zr * zr + zi * zi).sqrt() / (pp + 1e-30);
                phi[i] = atan2_fast(zi, zr) + wph as f32 * (j - (N / 2) as i64) as f32;
            }
            let mut num = 0f32;
            for i in 0..23 {
                num += wrap_fast(phi[i + 1] - phi[i]);
            }
            let g0 = num / (PILOTS[23] - PILOTS[0]) as f32;
            let (mut sre, mut sim, mut mag) = (0f32, 0f32, 0f32);
            for i in 0..24 {
                phi[i] = wrap_fast(phi[i] - g0 * PILOTS[i] as f32);
                let (sn, cs) = sincos_fast(phi[i]);
                sre += mg[i] * cs;
                sim += mg[i] * sn;
                mag += mg[i];
            }
            let c0 = atan2_fast(sim, sre);
            let coherence = (sre * sre + sim * sim).sqrt() / (mag + 1e-30);
            let (mut sk, mut sa, mut skk, mut ska) = (0f32, 0f32, 0f32, 0f32);
            for i in 0..24 {
                let k = PILOTS[i] as f32;
                let an = wrap_fast(phi[i] - c0);
                sk += k;
                sa += an;
                skk += k * k;
                ska += k * an;
            }
            let g1 = (24.0 * ska - sk * sa) / (24.0 * skk - sk * sk);
            let c1 = (sa - g1 * sk) / 24.0;
            let c = c0 as f64 + c1 as f64;
            let g = g0 as f64 + g1 as f64;
            // The pilots lose coherence with their reference when the channel changes faster than it follows (the
            // loops hold, the symbols go on) or when samples went missing (the window onto the symbols again at once).
            // The cyclic prefix tells which: after 8 such symbols and every 64 while it cannot, and when the equalizer
            // says it cannot read the symbols. HOLD symbols without an answer is a lost signal.
            let good = coherence >= 0.5;
            let was_good = self.bad == 0;
            self.bad = if good { 0 } else { self.bad + 1 };
            let asks = self.shared.prefix_asks.load(Relaxed);
            let pilots_ask = self.bad >= 8 && self.bad % 64 == 8;
            let eq_asks = asks != self.asks_seen && self.sym_in >= 8;
            self.asks_seen = asks;
            if pilots_ask || eq_asks {
                if let Some(mv) = self.prefix_move() {
                    if mv.abs() > if pilots_ask { 8 } else { CP as i32 } {
                        // the symbols start somewhere else
                        if self.move_window(mv, sink) {
                            continue;
                        }
                        self.unlock(sink);
                        return;
                    }
                    if pilots_ask {
                        self.have_ref = false; // in place
                    }
                }
            }
            if self.bad >= HOLD {
                self.unlock(sink);
                return;
            }
            // the band, with the ramp and exp(-i (c + g K)) in one turn: exp(i (A + B j)), straight into the EqIn
            let sym_in = self.sym_in;
            let ants = self.ants;
            let inp = sink.slot(sym_in);
            inp.kind = EqKind::Symbol;
            inp.sym = sym_in;
            inp.ants = ants as u8;
            {
                let lo = N / 2 - B0; // bins below the FFT's middle
                let bb = wph - g;
                let aa = -wph * (N / 2) as f64 - c - g * carrier(0) as f64;
                ramp(&mut self.cr, &mut self.ci, NB, aa + bb * B0 as f64, bb);
                for x in 0..ants {
                    let o: &mut [Cf; NB] = if x == 0 {
                        &mut inp.band
                    } else {
                        &mut inp.band_b
                    };
                    let (tr, ti) = (&self.tr[x], &self.ti[x]);
                    let (cr, ci) = (&self.cr[..NB], &self.ci[..NB]);
                    let (xr, xi) = (&tr[N - lo..N], &ti[N - lo..N]);
                    for k in 0..lo {
                        o[k] =
                            Cf::new(xr[k] * cr[k] - xi[k] * ci[k], xr[k] * ci[k] + xi[k] * cr[k]);
                    }
                    let (xr, xi) = (&tr[..NB - lo], &ti[..NB - lo]);
                    let (cr, ci) = (&cr[lo..], &ci[lo..]);
                    let o = &mut o[lo..];
                    for k in 0..NB - lo {
                        o[k] =
                            Cf::new(xr[k] * cr[k] - xi[k] * ci[k], xr[k] * ci[k] + xi[k] * cr[k]);
                    }
                }
            }
            let ex = |x: usize| if x == 0 { &inp.band } else { &inp.band_b };
            if good {
                for x in 0..ants {
                    for i in 0..24 {
                        let p = self.pref[x][i];
                        self.pref[x][i] = p + (ex(x)[l.pil[i] - B0] - p).scale(1.0 / 64.0);
                    }
                }
            }
            // each antenna's noise, from the carriers that carry nothing: for the status, and the weights
            for x in 0..ants {
                let mut pw = 0f32;
                for &k in &l.hole {
                    pw += ex(x)[bin(k) as usize - B0].norm();
                }
                pw /= l.hole.len() as f32;
                let nz = self.noise[x];
                self.noise[x] = if nz < 0.0 {
                    pw
                } else {
                    nz + (pw - nz) * (1.0 / 64.0)
                };
            }
            // the transmitter's centre sits one carrier above ours, so the pilots turn by 2 pi (window advance) / N
            // per symbol even with the carrier exact: only what is left over is a carrier error
            if self.sym_in > 0 && good && was_good {
                self.cfo += KF * wrap(c - self.last_c - 2.0 * PI * (w - self.last_w) / N as f64)
                    / (2.0 * PI)
                    * self.fs
                    / T as f64;
            }
            if good {
                self.last_c = c;
                self.last_w = w;
            }
            // window timing loop: slope g = 2 pi delta / N, the window is delta samples late
            let delta = if good { g * N as f64 / (2.0 * PI) } else { 0.0 };
            self.drift -= KI * delta;
            self.sym_t += T as f64 + self.drift - KP * delta;
            // ofdm.pilot_phase as a vote only (the quarter of the comb whose median power is largest): the scattered
            // pilots step one quarter down the comb every symbol; asked of every symbol for the first 64, then of one
            // in 8
            let ask = self.sym_in < 64 || self.sym_in.is_multiple_of(8);
            let mut meas = 0;
            let mut best = -1f32;
            if ask {
                for b in 0..4 {
                    let mut pw = [0f32; 28];
                    for n in 0..28 {
                        pw[n] = inp.band[l.comb[b + 4 * n] - B0].norm();
                    }
                    if ants == 2 {
                        for n in 0..28 {
                            pw[n] += inp.band_b[l.comb[b + 4 * n] - B0].norm();
                        }
                    }
                    let mut med = 0f32;
                    for i in 0..28 {
                        let mut rank = 0;
                        for j in 0..28 {
                            rank += (pw[j] < pw[i]) as i32;
                        }
                        med += if rank == 13 || rank == 14 { pw[i] } else { 0.0 };
                    }
                    if med > best {
                        best = med;
                        meas = b;
                    }
                }
            }
            let off = ((meas as u64 + self.sym_in) % 4) as usize;
            if good && ask {
                for o in 0..4 {
                    self.ph_votes[o] = self.ph_votes[o] * 0.98 + (o == off) as i32 as f32;
                }
            }
            let mut best_off = 0;
            for o in 1..4 {
                if self.ph_votes[o] > self.ph_votes[best_off] {
                    best_off = o;
                }
            }
            let ph = ((best_off as i32 - (self.sym_in % 4) as i32) % 4 + 4) % 4;
            self.win_ph[(self.sym_in % self.avg as u64) as usize] = ph as u8;
            for x in 0..ants {
                for n in (ph as usize..112).step_by(4) {
                    let z = ex(x)[l.comb[n] - B0];
                    let q = z * z;
                    self.sq[x][sqb + n / 4] = q;
                    self.h2_sum[x][n] += Cd::new(q.re as f64, q.im as f64);
                }
            }
            for n in (ph as usize..112).step_by(4) {
                self.h2_cnt[n] += 1;
            }
            self.sym_in += 1;
            // the window holds symbols sym_in - avg .. sym_in - 1: the equalizer takes the one at its centre
            let mut out = 0u64;
            if self.sym_in > self.look as u64 {
                out = self.sym_in - self.look as u64;
                inp.ph = self.win_ph[((out - 1) % self.avg as u64) as usize];
                inp.dc = (-(self.offset_hz + self.cfo + self.sp) / self.sp) as f32;
                for n in 0..112 {
                    inp.h2r[n] = self.h2_sum[0][n].re as f32;
                    inp.h2i[n] = self.h2_sum[0][n].im as f32;
                    inp.cnt[n] = self.h2_cnt[n] as f32;
                }
                if ants == 2 {
                    for n in 0..112 {
                        inp.h2r_b[n] = self.h2_sum[1][n].re as f32;
                        inp.h2i_b[n] = self.h2_sum[1][n].im as f32;
                    }
                    inp.noise = self.noise;
                }
            }
            if let Some(t0) = t0 {
                self.prof.sync_fft += t0.elapsed().as_secs_f64();
            }
            sink.done(sym_in);
            // locked but no picture for 0.5 s: a lock taken across gaps in the samples can settle with the window off
            // the symbols while the continual pilots still look coherent; start over
            let f = self.shared.frames.load(Relaxed);
            if f != self.seen_frames {
                self.seen_frames = f;
                self.last_frame_sym = if out > 0 { out - 1 } else { 0 };
            }
            if out > self.last_frame_sym + NO_FRAME {
                self.unlock(sink);
                return;
            }
        }
    }

    /// The front end's status (the sync side's thread).
    pub fn status(&self) -> Status {
        let evm = f64::from_bits(self.shared.evm_acc.load(Relaxed));
        let mut st = Status {
            locked: self.locked,
            carrier_hz: self.carrier_hz(),
            clock_ppm: self.drift / T as f64 * 1e6,
            evm_db: if evm >= 0.0 { 10.0 * evm.log10() } else { 0.0 },
            frames: self.shared.frames.load(Relaxed),
            dropped: self.shared.dropped.load(Relaxed),
            held: self.shared.held.load(Relaxed),
            ant_snr_db: [0.0; 2],
            ants: self.ants as i32,
            mode: MODES[self.shared.shown_mode.load(Relaxed) as usize],
        };
        for x in 0..self.ants {
            let (sg, n) = (self.shared.signal(x), self.noise[x]);
            st.ant_snr_db[x] = if self.locked && sg > 0.0 && n > 0.0 {
                10.0 * (sg / n).log10()
            } else {
                0.0
            };
        }
        st
    }
}

// ---------------------------------------------------------------------------------------------- the equalizer

/// Where an `EqIn` the equalizer still reads is: in a batch it holds (its sequence number) or in the one-thread
/// front end's own ring (OWN_SEQ).
#[derive(Clone, Copy)]
struct Loc {
    seq: u64,
    idx: u32,
}
const OWN_SEQ: u64 = u64::MAX;

#[derive(Clone, Copy)]
struct Seen {
    loc: Option<Loc>,
    sym: u64,
}

struct Equalized {
    /// What eq's carriers below and above the centre are still to be multiplied by (its sign: the half's 180 degrees).
    scale: [f32; 2],
    /// Of the cells every pilot phase carries: their squared error to the nearest point, summed ...
    err: f32,
    /// ... and where they lie.
    shares: Shares,
    /// The inner points' bound after the scale by the symbol's own power (own_share).
    t_own: f32,
}

#[derive(Clone, Copy, Default)]
struct Rows {
    from: i32,
    to: i32,
}

/// One antenna's channel as channel_gain leaves it, kept between the symbols that share it.
struct Gain {
    amp: [f32; 113],
    ur: [f32; 112],
    ui: [f32; 112],
    g_re: [f32; 896],
    g_im: [f32; 896],
    a2: [f32; 896],
}
impl Default for Gain {
    fn default() -> Self {
        Gain {
            amp: [0.0; 113],
            ur: [0.0; 112],
            ui: [0.0; 112],
            g_re: [0.0; 896],
            g_im: [0.0; 896],
            a2: [0.0; 896],
        }
    }
}

/// The front end's equalizer side: the frames' picture streams from the symbols (`equalize`), and the data link.
pub struct Equalizer {
    band: Band,
    look: usize,
    eq: Vec<Cf>,
    pow_avg: f64,
    kinds: SymbolKinds,
    special_run: i32,
    seen: Vec<Seen>,
    held: VecDeque<(u64, EqBatch)>,
    next_seq: u64,
    gain_ok: bool,
    in_frame: bool,
    doubt: bool,
    frame_start: u64,
    have_start: bool,
    vtx_mode: VtxMode,
    picture: PictureStart,
    cycle: u32,
    fly: i32,
    rhythm: bool,
    have_odd: bool,
    odd_start: u64,
    frame_sched: bool,
    frame_syms: i32,
    frame_bad: i32,
    frame_noise: i32,
    told_packets: u64,
    gain: Box<[Gain; 2]>,
    cells: Vec<u8>,
    n_cells: usize,
    strip_rows: i32,
    row_out: i32,
    strip_syms: i32,
    strip_noise: i32,
    dl: DataLink,
    prof: Profile,
    unread: i32,
    eq_move: u32,
    read_run: i32,
    unread_from: u64,
    carriers: CarrierNoise,
    mrc: Box<Mrc>,
    shared: Arc<Shared>,
}

impl Equalizer {
    fn new(avg_cycles: i32, band: Band, shared: Arc<Shared>) -> Self {
        let avg = 4 * avg_cycles.max(1) as usize;
        let look = avg / 2 - 1;
        let vtx_mode = VtxMode::new(band);
        let picture = PictureStart::new(vtx_mode.mode());
        Equalizer {
            band,
            look,
            eq: vec![Cf::default(); N],
            pow_avg: 0.0,
            kinds: SymbolKinds::new(look),
            special_run: 0,
            seen: vec![Seen { loc: None, sym: 0 }; look + 1],
            held: VecDeque::new(),
            next_seq: 0,
            gain_ok: false,
            in_frame: false,
            doubt: false,
            frame_start: 0,
            have_start: false,
            vtx_mode,
            picture,
            cycle: 0x7f,
            fly: 0,
            rhythm: false,
            have_odd: false,
            odd_start: 0,
            frame_sched: false,
            frame_syms: 0,
            frame_bad: 0,
            frame_noise: 0,
            told_packets: 0,
            gain: Box::default(),
            cells: vec![0; MAX_STREAM + PIECE],
            n_cells: 0,
            strip_rows: 0,
            row_out: 0,
            strip_syms: 0,
            strip_noise: 0,
            dl: DataLink::new(),
            prof: Profile::default(),
            unread: 0,
            eq_move: 0,
            read_run: 0,
            unread_from: 0,
            carriers: CarrierNoise::default(),
            mrc: Box::default(),
            shared,
        }
    }

    /// Low latency: a frame's rows go to on_frame every `rows` of them, with the symbol that completes them, and what
    /// is left with its last; 0 (the default): the whole frame then. A frame started on schedule comes whole.
    pub fn set_strips(&mut self, rows: i32) {
        self.strip_rows = rows;
    }
    /// Each cell's doubts worked out and given with it (doubt.rs; for `blocks::Hide`), from the next picture symbol.
    /// They cost the equalizer about a fifth more.
    pub fn set_doubt(&mut self, on: bool) {
        self.doubt = on;
    }
    /// The data link's state.
    pub fn osd(&self) -> &Osd {
        self.dl.osd()
    }
    pub fn profile(&self) -> Profile {
        self.prof
    }

    /// The batches from `FrontEndSync::push_sync`, in order. It reads a symbol's band again half a window later, so it
    /// keeps the batch until then; those it is done with are appended to `done`, for reuse.
    pub fn equalize(
        &mut self,
        batch: EqBatch,
        on_frame: &mut FrameFn<'_>,
        done: &mut Vec<EqBatch>,
    ) {
        let seq = self.next_seq;
        self.next_seq += 1;
        self.held.push_back((seq, batch));
        let held = std::mem::take(&mut self.held);
        {
            let get = |l: Loc| -> &EqIn {
                let (s0, _) = held[0];
                &held[(l.seq - s0) as usize].1.as_slice()[l.idx as usize]
            };
            let cur = &held.back().unwrap().1;
            for (i, inp) in cur.as_slice().iter().enumerate() {
                self.equalize_in(inp, Loc { seq, idx: i as u32 }, &get, on_frame, false);
            }
        }
        self.held = held;
        // the next symbol's partner is among the last look entries: the batches before those are done with
        let (mut n, mut keep) = (0usize, self.held.len());
        while keep > 0 && n < self.look {
            keep -= 1;
            n += self.held[keep].1.len();
        }
        for _ in 0..keep {
            done.push(self.held.pop_front().unwrap().1);
        }
    }

    /// Batches were lost on the way: the frame in progress goes, the next start is awaited.
    pub fn equalize_gap(&mut self) {
        self.eq_apply(EqKind::Unlock, 0);
    }

    fn eq_apply(&mut self, k: EqKind, n: u32) {
        if k != EqKind::Lock && self.in_frame {
            self.shared.dropped.fetch_add(1, Relaxed); // (a move: the frame the missing samples cut)
        }
        self.in_frame = false;
        self.special_run = 0;
        self.unread = 0;
        self.have_start = false;
        self.have_odd = false;
        self.rhythm = false;
        self.cycle = any_cycle(self.vtx_mode.mode());
        self.fly = 0;
        self.kinds.reset();
        self.vtx_mode.stream_broken();
        for s in &mut self.seen {
            s.loc = None;
        }
        self.gain_ok = false;
        self.dl.reset();
        if k == EqKind::Lock {
            self.shared.set_signal(0, 0.0);
            self.shared.set_signal(1, 0.0);
        }
        // the equalizer's word that it cannot read the symbols: from a lock's 100th symbol on, from a move's first
        self.unread_from = if k == EqKind::Moved {
            0
        } else {
            (ACQ_SYMS / 2) as u64
        };
        self.eq_move = n;
        self.read_run = 0;
    }

    /// One EqIn: its band noted for later, and the symbol look before it equalized with the sums it brings, then put
    /// to the frames.
    fn equalize_in<'s>(
        &mut self,
        inp: &'s EqIn,
        here: Loc,
        get: &dyn Fn(Loc) -> &'s EqIn,
        on_frame: &mut FrameFn<'_>,
        timed: bool,
    ) {
        if inp.kind != EqKind::Symbol {
            return self.eq_apply(inp.kind, inp.sym as u32);
        }
        let ns = self.seen.len() as u64;
        self.seen[(inp.sym % ns) as usize] = Seen {
            loc: Some(here),
            sym: inp.sym,
        };
        let mut p = 0f32;
        for z in &inp.band {
            p += z.norm();
        }
        if inp.ants == 2 {
            for z in &inp.band_b {
                p += z.norm();
            }
        }
        self.kinds.came(inp.sym, p);
        if inp.sym < self.look as u64 {
            return;
        }
        let s = inp.sym - self.look as u64;
        let then = self.seen[(s % ns) as usize];
        let Some(loc) = then.loc.filter(|_| then.sym == s) else {
            return;
        }; // its band was lost on the way
        let then = get(loc);
        let t0 = timed.then(Instant::now);
        let sec = (inp.ants == 2).then_some((&then.band_b, &inp.h2r_b, &inp.h2i_b, inp.noise));
        let e = self.equalize_symbol(s, &then.band, &inp.h2r, &inp.h2i, &inp.cnt, sec, inp.dc);
        self.count_unread(s, &e.shares);
        let rows = self.frame_symbol(s, inp.ph as usize, &e);
        if let Some(t0) = t0 {
            self.prof.equalize += t0.elapsed().as_secs_f64();
        }
        if self.told_by_status() || rows.from == rows.to {
            return;
        }
        // a strip, or the frame whole: given on, unless the VTX itself says it is in a mode the decoder does not take
        let m = self.vtx_mode.mode();
        let from = rows.from as usize * m.row_cells();
        let to = self.n_cells.min(rows.to as usize * m.row_cells());
        if undecoded_mode(self.dl.osd()).is_none() {
            on_frame(&self.cells[from..to.max(from)], m, rows.from, rows.to);
        } else if rows.to == m.rows {
            self.shared.held.fetch_add(1, Relaxed);
        }
    }

    /// Begins the frame that starts 15 symbols before s, if one does: s ends its header (a run of 13 of the header's
    /// kind), or no header shows and a frame is due there on schedule (one place left in the mode's cycle of long
    /// frames, FLY_MAX frames in a row at most, the last frame read having said the mode). A header that ends a symbol
    /// after a frame was begun on schedule is that frame's. Once the frames' rhythm is known, a header where no frame
    /// can begin begins nothing unless the header before it was such one too and this one is whole frames after it;
    /// one late against the rhythm by no more than a header can be seen late is its frame's own.
    fn start_frame(&mut self, s: u64, picture: bool) {
        self.special_run = if picture { 0 } else { self.special_run + 1 };
        let m = self.vtx_mode.mode();
        let (le, cyc) = (m.long_every, m.cycle());
        let start = s.wrapping_sub(15);
        let gap = if self.have_start {
            start.wrapping_sub(self.frame_start)
        } else {
            0
        };
        let mut seen = self.special_run == 13 && s >= 15;
        if seen && self.have_start && gap < self.own_span() {
            // that frame's own
            if gap == 1 && self.in_frame && self.frame_sched {
                self.frame_sched = false;
                self.fly = 0;
            }
            return;
        }
        let fits = whole_frames(gap, self.band);
        let mut moved = false;
        if seen && self.rhythm && !fits && gap < 64 * cyc as u64 {
            if late_header(m, gap) {
                seen = false;
            } else {
                moved =
                    self.have_odd && whole_frames(start.wrapping_sub(self.odd_start), self.band);
                seen = moved;
                self.have_odd = true;
                self.odd_start = start;
            }
        }
        let known = self.cycle & self.cycle.wrapping_sub(1) == 0;
        let due = !seen
            && known
            && self.vtx_mode.agreed()
            && self.fly < FLY_MAX
            && s == self.frame_start
                + m.frame as u64
                + (self.cycle == 1u32 << (le - 1)) as u64
                + 15;
        if !seen && !due {
            return;
        }
        if self.vtx_mode.frame_begins(seen, gap) {
            // the VTX's mode is another now, and this frame the first laid out by it
            self.mode_changed();
        } else {
            let (n, longs) = frames_in(m, gap);
            let mut next = 0u32;
            for c in 0..le {
                if (self.cycle >> c) & 1 != 0 && (c as i64 + n) / le as i64 == longs {
                    next |= 1u32 << ((c as i64 + n) % le as i64);
                }
            }
            self.cycle = if self.have_start && gap < 64 * cyc as u64 && next != 0 {
                next
            } else {
                any_cycle(m)
            };
        }
        self.have_odd = false;
        if !due {
            self.rhythm = fits || moved;
        }
        self.fly = if due { self.fly + 1 } else { 0 };
        self.frame_sched = due;
        self.frame_syms = 0;
        self.frame_bad = 0;
        self.frame_noise = 0;
        self.picture.frame_begins(seen);
        if self.in_frame {
            self.shared.dropped.fetch_add(1, Relaxed);
        }
        self.in_frame = true;
        self.have_start = true;
        self.frame_start = start;
        self.n_cells = 0;
        self.row_out = 0;
        self.strip_syms = 0;
        self.strip_noise = 0;
    }

    /// The symbols after the last frame's start within which a header seen is that frame's own: HEADER_SPAN, or all
    /// its picture when the frame has said the VTX's mode by the run of the header's kind after its header.
    fn own_span(&self) -> u64 {
        let m = self.vtx_mode.mode();
        if self.vtx_mode.frame_says_long_header() {
            (m.frame - (m.picture_from - 16)) as u64
        } else {
            HEADER_SPAN as u64
        }
    }

    /// The VTX's status packets name its mode: the frames go by it from the first two in a row on. True when they
    /// changed the mode. (Looked at once a packet.)
    fn told_by_status(&mut self) -> bool {
        let o = self.dl.osd();
        if o.packets == self.told_packets {
            return false;
        }
        self.told_packets = o.packets;
        let Some(t) = told_mode(o, self.band) else {
            return false;
        };
        if !self.vtx_mode.told(t) {
            return false;
        }
        if self.in_frame {
            self.in_frame = false;
            self.shared.dropped.fetch_add(1, Relaxed);
        }
        self.mode_changed();
        true
    }

    fn mode_changed(&mut self) {
        let m = self.vtx_mode.mode();
        self.cycle = any_cycle(m);
        self.shared.shown_mode.store(m.id, Relaxed);
        self.picture.mode(m);
    }

    #[allow(clippy::type_complexity)]
    fn equalize_symbol(
        &mut self,
        s: u64,
        band: &[Cf; NB],
        h2r: &[f32; NC],
        h2i: &[f32; NC],
        cnt: &[f32; NC],
        sec: Option<(&[Cf; NB], &[f32; NC], &[f32; NC], [f32; 2])>,
        dc: f32,
    ) -> Equalized {
        let l = lay();
        // the channel's gains once per pilot cycle: the window's sums gain and lose one pilot in 8 per comb carrier
        // over a cycle, and working them out was over half the equalizer's time
        let fresh = !self.gain_ok || s.is_multiple_of(GAIN_EVERY);
        self.gain_ok = true;
        const DL_N: usize = ((-12 + 444) / 8) as usize; // the comb carrier next to the data link's cells
        let mut dl = [Cf::default(); 3];
        let mut pw = 0f32;
        let sf = &l.scale_f[B0..B0 + NB];
        match sec {
            None => {
                let g = &mut self.gain[0];
                if fresh {
                    channel_gain(
                        h2r,
                        h2i,
                        cnt,
                        dc,
                        self.band,
                        &mut g.amp,
                        &mut g.ur,
                        &mut g.ui,
                        &mut g.g_re,
                        &mut g.g_im,
                        None,
                    );
                }
                let o = &mut self.eq[B0..B0 + NB];
                let (gr, gi) = (&g.g_re[..NB], &g.g_im[..NB]);
                for j in 0..NB {
                    let (a, b) = (band[j].re, band[j].im);
                    let re = a * gr[j] - b * gi[j];
                    let im = a * gi[j] + b * gr[j];
                    o[j] = Cf::new(re, im);
                    pw += sf[j] * (re * re + im * im);
                }
                let d = g.amp[DL_N] + 1e-30;
                let h = Cf::new(g.ur[DL_N] / d, -g.ui[DL_N] / d);
                for (i, v) in dl.iter_mut().enumerate() {
                    *v = band[bin(-9 - i as i32) as usize - B0] * h;
                }
            }
            Some((band_b, h2r_b, h2i_b, noise)) => {
                // two antennas: combined carrier by carrier, each weighted by its signal over its noise there
                let [g0, g1] = &mut *self.gain;
                if fresh {
                    channel_gain(
                        h2r,
                        h2i,
                        cnt,
                        dc,
                        self.band,
                        &mut g0.amp,
                        &mut g0.ur,
                        &mut g0.ui,
                        &mut g0.g_re,
                        &mut g0.g_im,
                        Some(&mut g0.a2),
                    );
                    channel_gain(
                        h2r_b,
                        h2i_b,
                        cnt,
                        dc,
                        self.band,
                        &mut g1.amp,
                        &mut g1.ur,
                        &mut g1.ui,
                        &mut g1.g_re,
                        &mut g1.g_im,
                        Some(&mut g1.a2),
                    );
                    self.mrc.weigh(
                        [&g0.g_re, &g1.g_re],
                        [&g0.g_im, &g1.g_im],
                        [&g0.a2, &g1.a2],
                        noise,
                    );
                }
                let mut agree = [0f32; 2];
                pw = self.mrc.symbol(
                    band,
                    band_b,
                    sf,
                    MID - B0,
                    NB,
                    &mut self.eq[B0..B0 + NB],
                    &mut agree,
                );
                let (w0, w1) = (self.mrc.w[0], self.mrc.w[1]);
                let k0 = g0.amp[DL_N] * g0.amp[DL_N] * w0;
                let k1 = g1.amp[DL_N] * g1.amp[DL_N] * w1 * agree[0];
                let inv = 1.0 / (k0.abs() + k1.abs() + 1e-30);
                let h0 =
                    Cf::new(g0.ur[DL_N], -g0.ui[DL_N]).scale(k0 * inv / (g0.amp[DL_N] + 1e-30));
                let h1 =
                    Cf::new(g1.ur[DL_N], -g1.ui[DL_N]).scale(k1 * inv / (g1.amp[DL_N] + 1e-30));
                for (i, v) in dl.iter_mut().enumerate() {
                    let at = bin(-9 - i as i32) as usize - B0;
                    *v = band[at] * h0 + band_b[at] * h1;
                }
            }
        }
        if fresh {
            // each antenna's signal for the status: its channel's mean power over the comb carriers
            for x in 0..if sec.is_some() { 2 } else { 1 } {
                let mut p = 0f32;
                for &a in &self.gain[x].amp[..112] {
                    p += a * a;
                }
                p /= 112.0;
                let m = self.shared.signal(x);
                self.shared.set_signal(
                    x,
                    if m <= 0.0 {
                        p
                    } else {
                        m + (p - m) * (1.0 / 64.0)
                    },
                );
            }
        }
        pw /= l.n_scale as f32;
        self.pow_avg = if s == 0 {
            pw as f64
        } else {
            self.pow_avg + (pw as f64 - self.pow_avg) / 64.0
        };
        // the scale, and the 180 degrees by the continual pilots' signs, below and above the centre
        let mut sc = [0f32; 2];
        for (half, scv) in sc.iter_mut().enumerate() {
            let mut vote = 0;
            for i in half * 12..half * 12 + 12 {
                vote += PILOT_SIGNS[i] as i32 * if self.eq[l.pil[i]].re > 0.0 { 1 } else { -1 };
            }
            *scv = ((if vote < 0 { -1.0 } else { 1.0 }) / self.pow_avg.sqrt()) as f32;
        }
        // the data link's cells, carriers -9, -10, -11: by the channel of the comb carrier next to them, -12
        self.dl
            .push(&[dl[0].scale(sc[0]), dl[1].scale(sc[0]), dl[2].scale(sc[0])]);
        // per symbol: inner-point share, error to the nearest point, and how the cells lie, over the cells every
        // pilot phase carries (no branches, so it vectorises)
        let (mut innerf, mut err, mut axesf) = (0f32, 0f32, 0f32);
        for (half, &k) in sc.iter().enumerate() {
            let (a, b) = if half == 1 { (MID, END) } else { (B0, MID) };
            let (z, md) = (&self.eq[a..b], &l.all_data_f[a..b]);
            for j in 0..b - a {
                let (re, im) = (z[j].re * k, z[j].im * k);
                let m = md[j];
                let (ar, ai) = (re.abs(), im.abs());
                let (hi, lo) = (ar.max(ai), ar.min(ai));
                innerf += if (hi <= 0.67) & (re.min(im) != -0.67) {
                    m
                } else {
                    0.0
                }; // level 1 or 2
                axesf += if lo < 0.414_213_57 * hi { m } else { 0.0 };
                let er = ar - if ar > 0.67 { 0.894 } else { 0.447 };
                let ei = ai - if ai > 0.67 { 0.894 } else { 0.447 };
                err += m * (er * er + ei * ei);
            }
        }
        let n = l.n_all_data as f32;
        Equalized {
            scale: sc,
            err,
            shares: Shares {
                inner: innerf / n,
                axes: 2.0 * axesf / n - 1.0,
            },
            t_own: 0.67 * ((pw as f64 / self.pow_avg) as f32).sqrt(),
        }
    }

    /// The share of the cells every phase carries on the inner points by the symbol's own power.
    fn own_share(&self, e: &Equalized) -> f32 {
        let l = lay();
        let mut n = 0i32;
        for (half, &k) in e.scale.iter().enumerate() {
            let (a, b) = if half == 1 { (MID, END) } else { (B0, MID) };
            for j in a..b {
                let ar = (self.eq[j].re * k).abs();
                let ai = (self.eq[j].im * k).abs();
                n += ((ar.max(ai) <= e.t_own) as u8 & l.all_data[j]) as i32;
            }
        }
        n as f32 / l.n_all_data as f32
    }

    /// Symbols the equalizer cannot read, one after the other (their cells lie as neither kind's): after UNREAD of
    /// them, and every UNREAD_EVERY while that goes on, it asks the sync side to ask the cyclic prefix. After a move,
    /// 8 symbols it can read in a row are its word that the move was right.
    fn count_unread(&mut self, s: u64, c: &Shares) {
        let unread = SymbolKinds::neither(c);
        self.unread = if s >= self.unread_from && unread {
            self.unread + 1
        } else {
            0
        };
        if self.unread % UNREAD_EVERY == UNREAD {
            self.shared.prefix_asks.fetch_add(1, Relaxed);
        }
        if self.eq_move != 0 {
            self.read_run = if unread { 0 } else { self.read_run + 1 };
            if self.read_run == UNREAD {
                self.shared.moves_read.store(self.eq_move, Relaxed);
                self.eq_move = 0;
            }
        }
    }

    fn frame_symbol(&mut self, s: u64, ph: usize, e: &Equalized) -> Rows {
        let na = lay().n_all_data;
        let picture = self.kinds.picture(s, &e.shares);
        if picture {
            // the picture symbols' constellation error
            let err = e.err as f64 / na as f64;
            let a = f64::from_bits(self.shared.evm_acc.load(Relaxed));
            let v = if a >= 0.0 { a + (err - a) / 256.0 } else { err };
            self.shared.evm_acc.store(v.to_bits(), Relaxed);
        }
        // frames: each from its header, then the picture symbols' cells, on into the next frame's picture symbols
        // before its header
        self.start_frame(s, picture);
        // a frame whose header was seen says its mode by its symbol 26 or 50: one that says another is given up there
        if self.in_frame
            && !self.frame_sched
            && !self.vtx_mode.symbol((s - self.frame_start) as i32, picture)
        {
            self.in_frame = false;
            self.shared.dropped.fetch_add(1, Relaxed);
        }
        let m = self.vtx_mode.mode();
        if !self.in_frame || s < self.frame_start + m.picture_from as u64 {
            return Rows::default();
        }
        let noise = SymbolKinds::noise_alone(&e.shares);
        self.frame_syms += 1;
        self.frame_bad += (e.err > BAD_SYM * na as f32) as i32;
        self.frame_noise += noise as i32;
        self.strip_syms += 1;
        self.strip_noise += noise as i32;
        self.picture
            .symbol((s - self.frame_start) as i32, picture, self.kinds.quiet());
        // cells from a picture symbol, and from one a fade has pushed under the line, inside the frame's own picture
        let at = if !self.picture.begun() {
            Place::Before
        } else if s + 2 < self.frame_start + m.frame as u64 {
            Place::Inside
        } else {
            Place::End
        };
        if s >= self.frame_start + self.picture.from() as u64
            && self
                .kinds
                .picture_cells(s, &e.shares, at, || self.own_share(e))
        {
            if self.doubt {
                self.take_cells::<true>(ph, &e.scale, e.err);
            } else {
                self.take_cells::<false>(ph, &e.scale, e.err);
            }
        }
        // the frame is whole when its stream is, normally in the next frame's symbol TAIL_END; one whose cells a fade
        // cut short goes when that one is past, the rest of its stream zero
        if self.n_cells < m.stream() && s != self.frame_start + (m.frame + TAIL_END + 1) as u64 {
            // strips: the rows whose cells are all here, once there are enough and the frame has said its mode; a
            // strip of mostly noise is passed over
            let rows = (self.n_cells / m.row_cells()) as i32;
            if self.strip_rows <= 0
                || !self.vtx_mode.frame_said()
                || rows - self.row_out < self.strip_rows
            {
                return Rows::default();
            }
            let passed_over = 2 * self.strip_noise > self.strip_syms;
            self.strip_syms = 0;
            self.strip_noise = 0;
            let from = std::mem::replace(&mut self.row_out, rows);
            return if passed_over {
                Rows::default()
            } else {
                Rows { from, to: rows }
            };
        }
        self.in_frame = false;
        // started without a header and mostly noise, or noise alone with a header: the last picture stays instead
        if (self.frame_sched && 2 * self.frame_bad > self.frame_syms)
            || 2 * self.frame_noise > self.frame_syms
        {
            self.shared.dropped.fetch_add(1, Relaxed);
            return Rows::default();
        }
        self.shared.frames.fetch_add(1, Relaxed);
        Rows {
            from: self.row_out,
            to: m.rows,
        }
    }

    /// The symbol in eq is a picture symbol: its cells onto the frame's. Decisions as the four stream bits, XORed
    /// with the pattern, for every carrier (no branches), with set_doubt each cell's doubts above its bits; then this
    /// pilot phase's data cells of them, from the highest carrier down, a piece of neighbouring carriers at a time.
    fn take_cells<const DOUBT: bool>(&mut self, ph: usize, scale: &[f32; 2], err: f32) {
        let l = lay();
        let mut c = [0u8; NB + PIECE]; // carrier j's at [END - 1 - j]; the last piece is read on past them
        let gx = &l.gx[ph];
        for (half, &k) in scale.iter().enumerate() {
            let (a, b) = if half == 1 { (MID, END) } else { (B0, MID) };
            for j in a..b {
                let (re, im) = (self.eq[j].re * k, self.eq[j].im * k);
                c[END - 1 - j] = ((re > 0.0) as u8
                    | ((im > 0.0) as u8) << 1
                    | (((re <= -0.67) | (re > 0.67)) as u8) << 2
                    | (((im <= -0.67) | (im > 0.67)) as u8) << 3)
                    ^ gx[j];
            }
        }
        if DOUBT {
            // each cell's doubts above its stream bits, half by half, by the symbol's noise, then by its carrier's
            let inv_mean = l.n_all_data as f32 / err.max(1e-9);
            let u = 0.447 * inv_mean;
            add_doubts(&self.eq[B0..], MID - B0, scale[0], u, &mut c[END - MID..]);
            add_doubts(&self.eq[MID..], END - MID, scale[1], u, &mut c);
            self.carriers.add_doubts(
                &self.eq[B0..],
                scale,
                &DATA_CELL[ph][B0..],
                inv_mean,
                u,
                &mut c,
            );
        }
        let n = l.n_cell[ph].min(self.vtx_mode.mode().stream() - self.n_cells);
        let out = &mut self.cells[self.n_cells..];
        let mut done = 0;
        for &(from, len) in &l.piece[ph] {
            if done >= n {
                break;
            }
            out[done..done + PIECE].copy_from_slice(&c[from as usize..from as usize + PIECE]);
            done += len as usize;
        }
        self.n_cells += n;
    }
}

// ---------------------------------------------------------------------------------------------- one thread

/// The front end on one thread: samples in (`push`, or `push_resampled`), picture cells out.
pub struct FrontEnd {
    sync: FrontEndSync,
    eq: Equalizer,
    own: Vec<EqIn>,
}

impl FrontEnd {
    /// offset_hz: where the carrier sits in the input; avg_cycles: scattered-pilot cycles (4 symbols each) the channel
    /// estimate averages, centred on the symbol it equalizes (8 in the radio); antennas: 1, or 2 for the adapter's two
    /// paths combined carrier by carrier (every push then takes the second antenna's samples too, as `AntennaPrep`
    /// leaves them); band: the wide (every mode but one) or the narrow (540p60).
    pub fn new(offset_hz: f64, avg_cycles: i32, antennas: i32, band: Band) -> Self {
        let shared = Arc::new(Shared::new(VtxMode::new(band).mode()));
        let sync = FrontEndSync::new(offset_hz, avg_cycles, antennas, band, shared.clone());
        let eq = Equalizer::new(avg_cycles, band, shared);
        let own = vec![EqIn::default(); sync.look + 1];
        FrontEnd { sync, eq, own }
    }

    /// The two halves, for two threads: `FrontEndSync::push_sync` on one, `Equalizer::equalize` on the other.
    pub fn split(self) -> (FrontEndSync, Equalizer) {
        (self.sync, self.eq)
    }

    /// 40 MS/s int16 I, Q (the 12-bit value x 16, as a .cs16 recording has them) of `pairs` pairs; with two antennas
    /// `iq_b` too, as many. on_frame gets the picture cells of every frame (or strip) whose preamble and picture were
    /// received while locked, in the VTX's mode.
    pub fn push(
        &mut self,
        mut iq: &[i16],
        mut pairs: usize,
        on_frame: &mut FrameFn<'_>,
        mut iq_b: Option<&[i16]>,
    ) {
        assert_eq!(
            iq_b.is_some(),
            self.sync.ants == 2,
            "the second antenna's samples, with two antennas only"
        );
        let mut out = std::mem::take(&mut self.sync.rs_out);
        let mut out_b = std::mem::take(&mut self.sync.rs_out_b);
        while pairs > 0 {
            let n = pairs.min(4096);
            let t0 = Instant::now();
            let got = self.sync.rs.process(iq, n, &mut out);
            if let Some(b) = iq_b {
                self.sync.rs_b.process(b, n, &mut out_b); // the same count: the same state and input length
                iq_b = Some(&b[2 * n..]);
            }
            self.sync.prof.resample += t0.elapsed().as_secs_f64();
            iq = &iq[2 * n..];
            pairs -= n;
            let y_b = if self.sync.ants == 2 {
                Some(&out_b[..got])
            } else {
                None
            };
            let mut sink = OwnSink {
                eq: &mut self.eq,
                own: &mut self.own,
                on_frame: &mut *on_frame,
            };
            self.sync.push_into(&out[..got], y_b, &mut sink);
        }
        self.sync.rs_out = out;
        self.sync.rs_out_b = out_b;
    }

    /// The same after the resampler: the band's samples with the carrier at 0 Hz, as a `Resampler` of the band writes
    /// them (so the resampler can run on another thread).
    pub fn push_resampled(&mut self, y: &[Cf], on_frame: &mut FrameFn<'_>, y_b: Option<&[Cf]>) {
        let mut sink = OwnSink {
            eq: &mut self.eq,
            own: &mut self.own,
            on_frame,
        };
        self.sync.push_into(y, y_b, &mut sink);
    }

    pub fn antennas(&self) -> i32 {
        self.sync.antennas()
    }
    pub fn set_strips(&mut self, rows: i32) {
        self.eq.set_strips(rows);
    }
    pub fn set_doubt(&mut self, on: bool) {
        self.eq.set_doubt(on);
    }
    pub fn status(&self) -> Status {
        self.sync.status()
    }
    pub fn osd(&self) -> &Osd {
        self.eq.osd()
    }
    pub fn profile(&self) -> Profile {
        let mut p = self.sync.prof;
        p.equalize = self.eq.prof.equalize;
        p
    }
}
