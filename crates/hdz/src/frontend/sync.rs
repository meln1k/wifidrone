use super::equalizer::{Equalizer, Loc};
use super::fastmath::{atan2_fast, sincos_fast, wrap, wrap_fast};
use super::layout::lay;
use super::prefix::{corr_add, PrefixSums};
use super::{EqBatch, EqIn, EqKind, FrameFn, Profile, Shared, Status, ACQ_SYMS, PUSH_PAIRS};
use crate::band::{msps, Band};
use crate::carriers::{bin, carrier, B0, N_BAND as NB, N_COMB as NC, N_PILOTS, QUARTER};
use crate::complex::{Cd, Cf};
use crate::fft::fft1024;
use crate::mode::MODES;
use crate::resample::{ramp, Resampler};
use crate::tables::{CP, N, PILOTS, T};
use std::f64::consts::PI;
use std::sync::atomic::Ordering::Relaxed;
use std::sync::Arc;
use std::time::Instant;

const RING: u64 = 1 << 19; // samples kept: 19 ms (31 narrow), more than the 200 symbols acquire reads
const BACK: i32 = 8; // the FFT window starts this many samples inside the prefix
const NO_FRAME: u64 = 12800; // symbols (0.5 s) locked without a picture: unlock
const SEARCH_SYMS: i32 = 64; // symbols whose power lines the band up with the mask
const HOLD: i32 = 512; // symbols (20 ms) without pilot coherence before the lock is given up
const MOVES_UNREAD: u32 = 3; // window moves in a row the equalizer did not read after: then lock again
const KP: f64 = 0.1;
const KI: f64 = 0.0025;
const KF: f64 = 0.02;
const PREFIX_LINE: f64 = 0.5;
const LOOK_LINE: f64 = 0.49;

/// The continual pilots' fit of a symbol: its phase c and slope g per carrier, and how coherent they are.
struct PilotFit {
    c: f64,
    g: f64,
    coherence: f32,
}

/// What the cyclic prefix said when asked.
enum Prefix {
    /// the window is where the symbols are (or it could not tell)
    Here,
    /// the window moved onto them
    Moved,
    /// they are lost: lock again
    Lost,
}

/// Antenna x's band of an EqIn.
fn band_of(inp: &EqIn, x: usize) -> &[Cf; NB] {
    if x == 0 {
        &inp.band
    } else {
        &inp.band_b
    }
}

/// Where the sync side puts each symbol (and lock, unlock, move): into a batch, or straight to the equalizer.
pub(super) trait Sink {
    const OWN: bool;
    fn event(&mut self, k: EqKind);
    fn slot(&mut self, sym: u64) -> &mut EqIn;
    fn done(&mut self, sym: u64);
}

struct BatchSink<'a>(&'a mut EqBatch);
impl Sink for BatchSink<'_> {
    const OWN: bool = false;
    fn event(&mut self, k: EqKind) {
        self.0.next().kind = k;
    }
    fn slot(&mut self, _sym: u64) -> &mut EqIn {
        self.0.next()
    }
    fn done(&mut self, _sym: u64) {}
}

pub(super) struct OwnSink<'a, 'f> {
    pub eq: &'a mut Equalizer,
    pub own: &'a mut Vec<EqIn>,
    pub on_frame: &'a mut FrameFn<'f>,
}
impl Sink for OwnSink<'_, '_> {
    const OWN: bool = true;
    fn event(&mut self, k: EqKind) {
        self.eq.eq_apply(k);
    }
    fn slot(&mut self, sym: u64) -> &mut EqIn {
        let n = self.own.len() as u64;
        &mut self.own[(sym % n) as usize]
    }
    fn done(&mut self, sym: u64) {
        let n = self.own.len() as u64;
        let here = Loc {
            seq: 0, // (one ring: no batches)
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
    pub(super) ants: usize,
    pub(super) look: usize,
    /// Samples a piece of `push_into` (one resampler output of PUSH_PAIRS inputs), so the ring never laps what run()
    /// needs.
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
    pref: [[Cf; N_PILOTS]; 2],
    bad: i32,
    sym_in: u64,
    sq: [Vec<Cf>; 2],
    win_ph: Vec<u8>,
    ph_votes: [f32; 4],
    h2_sum: [[Cd; NC]; 2],
    h2_cnt: [i32; NC],
    /// Each antenna's noise on the empty carriers, a running mean (None: none yet).
    noise: [Option<f32>; 2],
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
    pub(super) prof: Profile,
    shared: Arc<Shared>,
}

impl FrontEndSync {
    pub(super) fn new(
        offset_hz: f64,
        avg_cycles: i32,
        antennas: i32,
        band: Band,
        shared: Arc<Shared>,
    ) -> Self {
        let fs = msps(band) as f64 * 1e6;
        let avg = 4 * avg_cycles.max(1) as usize;
        let ants = if antennas == 2 { 2 } else { 1 };
        let piece = Resampler::new(offset_hz, band).capacity(PUSH_PAIRS);
        let two = |n: usize| if ants == 2 { n } else { 0 };
        FrontEndSync {
            fs,
            sp: fs / N as f64,
            offset_hz,
            avg,
            ants,
            look: avg / 2 - 1,
            piece,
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
            pref: [[Cf::default(); N_PILOTS]; 2],
            bad: 0,
            sym_in: 0,
            sq: [
                vec![Cf::default(); avg * QUARTER],
                vec![Cf::default(); two(avg * QUARTER)],
            ],
            win_ph: vec![0; avg],
            ph_votes: [0.0; 4],
            h2_sum: [[Cd::default(); NC]; 2],
            h2_cnt: [0; NC],
            noise: [None; 2],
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

    pub(super) fn push_into<S: Sink>(
        &mut self,
        mut y: &[Cf],
        mut y_b: Option<&[Cf]>,
        sink: &mut S,
    ) {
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
        s.at = Some(at);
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

    fn cp_start(&self, a: u64, syms: i32) -> Option<(usize, Cd)> {
        self.prefix_sums(a, syms).search(PREFIX_LINE)
    }

    /// cp_start over acquire's 200 symbols at `a`, looked at first: a try that finds no prefix keeps its second
    /// half's sums, and the next try, whose first half that is, sums its own second half alone and looks at the two
    /// before asking cp_start (with no signal, tries come 100 symbols apart and cp_start summed every sample twice).
    fn acq_prefix(&mut self, a: u64) -> Option<(usize, Cd)> {
        let second = a + (ACQ_SYMS / 2) as u64 * T as u64;
        if self.kept.at == Some(a) {
            let mut both = std::mem::replace(&mut self.kept, PrefixSums::new());
            self.kept = self.prefix_sums(second, ACQ_SYMS / 2);
            both.add(&self.kept);
            both.search(LOOK_LINE)?;
        }
        let r = self.cp_start(a, ACQ_SYMS);
        if r.is_some() {
            self.kept.at = None;
        } else if self.kept.at != Some(second) {
            self.kept = self.prefix_sums(second, ACQ_SYMS / 2);
        }
        r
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
        let Some((best_i, best_w)) = self.acq_prefix(a) else {
            // no cyclic prefix: not an HDZero signal (at this offset)
            self.acq_from += (ACQ_SYMS / 2) as u64 * T as u64;
            return false;
        };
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
                #[allow(clippy::needless_range_loop)] // several arrays in step, as the C++ has it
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
            for &k in &l.empty {
                h += p[((k + 1 + d) & (N as i32 - 1)) as usize];
            }
            o /= l.occupied.len() as f64;
            h /= l.empty.len() as f64;
            if o - h > best_score {
                best_score = o - h;
                best_d = d;
                occ = o;
                hole = h;
            }
        }
        self.pow_bins = p;
        #[allow(clippy::neg_cmp_op_on_partial_ord)] // !(a < b): true for NaN, unlike a >= b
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
        self.noise = [None; 2];
        self.lock_moves = self.moves;
        sink.event(EqKind::Lock);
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
        self.h2_sum = [[Cd::default(); NC]; 2];
        self.h2_cnt = [0; NC];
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
        sink.event(EqKind::Moved(self.moves));
        true
    }

    fn unlock<S: Sink>(&mut self, sink: &mut S) {
        sink.event(EqKind::Unlock);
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
        let (at, _) = self.cp_start((self.sym_t as u64).wrapping_sub(8 * T as u64), 8)?;
        Some({
            if at <= T / 2 {
                at as i32
            } else {
                at as i32 - T as i32
            }
        })
    }

    /// Symbol after symbol while locked and the samples are there: the pilots fitted, the cyclic prefix asked when
    /// they or the equalizer say so, the band to the equalizer, the loops steered, the channel window slid on.
    fn track<S: Sink>(&mut self, sink: &mut S) {
        while self.locked {
            let w = self.sym_t + (CP as i32 - BACK) as f64;
            if (self.ny as f64) < w + N as f64 + 1.0 {
                return;
            }
            let t0 = if S::OWN { Some(Instant::now()) } else { None };
            self.slide_window();
            // bin j (carrier j - 513) is the FFT's (j + 512) mod N times exp(i wph (j - 512)), the window's ramp
            let wph = self.fft_symbol(self.sym_t);
            let fit = self.pilot_fit(wph);
            // The pilots lose coherence with their reference when the channel changes faster than it follows (the
            // loops hold, the symbols go on) or when samples went missing (the window onto the symbols again at once).
            // The cyclic prefix tells which: after 8 such symbols and every 64 while it cannot, and when the equalizer
            // says it cannot read the symbols. HOLD symbols without an answer is a lost signal.
            let good = fit.coherence >= 0.5;
            let was_good = self.bad == 0;
            self.bad = if good { 0 } else { self.bad + 1 };
            match self.ask_prefix(sink) {
                Prefix::Here => {}
                Prefix::Moved => continue,
                Prefix::Lost => {
                    self.unlock(sink);
                    return;
                }
            }
            if self.bad >= HOLD {
                self.unlock(sink);
                return;
            }
            let sym_in = self.sym_in;
            let inp = sink.slot(sym_in);
            self.write_band(inp, wph, &fit);
            if good {
                self.follow_pilots(inp);
            }
            self.update_noise(inp);
            self.steer(&fit, w, good, was_good);
            let ph = self.vote_quarter(inp, good);
            self.add_pilots(inp, ph);
            self.sym_in += 1;
            let out = self.hand_out(inp);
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

    /// The symbol leaving the channel window takes its pilots with it.
    fn slide_window(&mut self) {
        if self.sym_in < self.avg as u64 {
            return;
        }
        let at = (self.sym_in % self.avg as u64) as usize;
        let (ph, sqb) = (self.win_ph[at] as usize, at * QUARTER);
        for x in 0..self.ants {
            for n in (ph..NC).step_by(4) {
                let q = self.sq[x][sqb + n / 4];
                self.h2_sum[x][n] = self.h2_sum[x][n] - Cd::new(q.re as f64, q.im as f64);
            }
        }
        for n in (ph..NC).step_by(4) {
            self.h2_cnt[n] -= 1;
        }
    }

    /// Common phase and timing slope from the continual pilots against their running reference (two antennas: each
    /// over its own antenna's reference, the two added: phase and timing are common).
    fn pilot_fit(&mut self, wph: f64) -> PilotFit {
        let l = lay();
        let mut mg = [0f32; N_PILOTS];
        let mut phi = [0f32; N_PILOTS];
        if !self.have_ref {
            for x in 0..self.ants {
                for i in 0..N_PILOTS {
                    let j = l.c.pil[i] as i64;
                    let f = ((j + (N / 2) as i64) & (N as i64 - 1)) as usize;
                    self.pref[x][i] = Cf::new(self.tr[x][f], self.ti[x][f])
                        * Cf::polar(1.0, (wph * (j - (N / 2) as i64) as f64) as f32);
                }
            }
            self.have_ref = true;
        }
        for i in 0..N_PILOTS {
            let j = l.c.pil[i] as i64;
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
        for i in 0..N_PILOTS - 1 {
            num += wrap_fast(phi[i + 1] - phi[i]);
        }
        let g0 = num / (PILOTS[N_PILOTS - 1] - PILOTS[0]) as f32;
        let (mut sre, mut sim, mut mag) = (0f32, 0f32, 0f32);
        for i in 0..N_PILOTS {
            phi[i] = wrap_fast(phi[i] - g0 * PILOTS[i] as f32);
            let (sn, cs) = sincos_fast(phi[i]);
            sre += mg[i] * cs;
            sim += mg[i] * sn;
            mag += mg[i];
        }
        let c0 = atan2_fast(sim, sre);
        let coherence = (sre * sre + sim * sim).sqrt() / (mag + 1e-30);
        let (mut sk, mut sa, mut skk, mut ska) = (0f32, 0f32, 0f32, 0f32);
        for i in 0..N_PILOTS {
            let k = PILOTS[i] as f32;
            let an = wrap_fast(phi[i] - c0);
            sk += k;
            sa += an;
            skk += k * k;
            ska += k * an;
        }
        let g1 = (N_PILOTS as f32 * ska - sk * sa) / (N_PILOTS as f32 * skk - sk * sk);
        let c1 = (sa - g1 * sk) / N_PILOTS as f32;
        PilotFit {
            c: c0 as f64 + c1 as f64,
            g: g0 as f64 + g1 as f64,
            coherence,
        }
    }

    /// The cyclic prefix asked where the symbols start, when the pilots (after 8 symbols out of coherence, and every
    /// 64 while that goes on) or the equalizer ask.
    fn ask_prefix<S: Sink>(&mut self, sink: &mut S) -> Prefix {
        let asks = self.shared.prefix_asks.load(Relaxed);
        let pilots_ask = self.bad >= 8 && self.bad % 64 == 8;
        let eq_asks = asks != self.asks_seen && self.sym_in >= 8;
        self.asks_seen = asks;
        if !(pilots_ask || eq_asks) {
            return Prefix::Here;
        }
        let Some(mv) = self.prefix_move() else {
            return Prefix::Here;
        };
        if mv.abs() > if pilots_ask { 8 } else { CP as i32 } {
            // the symbols start somewhere else
            return if self.move_window(mv, sink) {
                Prefix::Moved
            } else {
                Prefix::Lost
            };
        }
        if pilots_ask {
            self.have_ref = false; // in place
        }
        Prefix::Here
    }

    /// The band into the EqIn, with the ramp and exp(-i (c + g K)) in one turn: exp(i (A + B j)).
    fn write_band(&mut self, inp: &mut EqIn, wph: f64, fit: &PilotFit) {
        inp.kind = EqKind::Symbol;
        inp.sym = self.sym_in;
        inp.ants = self.ants as u8;
        let lo = N / 2 - B0; // bins below the FFT's middle
        let bb = wph - fit.g;
        let aa = -wph * (N / 2) as f64 - fit.c - fit.g * carrier(0) as f64;
        ramp(&mut self.cr, &mut self.ci, NB, aa + bb * B0 as f64, bb);
        for x in 0..self.ants {
            let o: &mut [Cf; NB] = if x == 0 {
                &mut inp.band
            } else {
                &mut inp.band_b
            };
            let (tr, ti) = (&self.tr[x], &self.ti[x]);
            let (cr, ci) = (&self.cr[..NB], &self.ci[..NB]);
            let (xr, xi) = (&tr[N - lo..N], &ti[N - lo..N]);
            for k in 0..lo {
                o[k] = Cf::new(xr[k] * cr[k] - xi[k] * ci[k], xr[k] * ci[k] + xi[k] * cr[k]);
            }
            let (xr, xi) = (&tr[..NB - lo], &ti[..NB - lo]);
            let (cr, ci) = (&cr[lo..], &ci[lo..]);
            let o = &mut o[lo..];
            for k in 0..NB - lo {
                o[k] = Cf::new(xr[k] * cr[k] - xi[k] * ci[k], xr[k] * ci[k] + xi[k] * cr[k]);
            }
        }
    }

    /// The continual pilots' reference follows a coherent symbol's.
    fn follow_pilots(&mut self, inp: &EqIn) {
        let l = lay();
        for x in 0..self.ants {
            for i in 0..N_PILOTS {
                let p = self.pref[x][i];
                self.pref[x][i] = p + (band_of(inp, x)[l.c.pil[i] - B0] - p).scale(1.0 / 64.0);
            }
        }
    }

    /// Each antenna's noise, from the carriers that carry nothing: for the status, and the weights.
    fn update_noise(&mut self, inp: &EqIn) {
        let l = lay();
        for x in 0..self.ants {
            let mut pw = 0f32;
            for &k in &l.empty {
                pw += band_of(inp, x)[bin(k) as usize - B0].norm();
            }
            pw /= l.empty.len() as f32;
            self.noise[x] = Some(match self.noise[x] {
                None => pw,
                Some(nz) => nz + (pw - nz) * (1.0 / 64.0),
            });
        }
    }

    /// The carrier and window timing loops, by the pilots' fit of a symbol whose window was at `w`.
    fn steer(&mut self, fit: &PilotFit, w: f64, good: bool, was_good: bool) {
        // the transmitter's centre sits one carrier above ours, so the pilots turn by 2 pi (window advance) / N per
        // symbol even with the carrier exact: only what is left over is a carrier error
        if self.sym_in > 0 && good && was_good {
            self.cfo += KF * wrap(fit.c - self.last_c - 2.0 * PI * (w - self.last_w) / N as f64)
                / (2.0 * PI)
                * self.fs
                / T as f64;
        }
        if good {
            self.last_c = fit.c;
            self.last_w = w;
        }
        // window timing loop: slope g = 2 pi delta / N, the window is delta samples late
        let delta = if good {
            fit.g * N as f64 / (2.0 * PI)
        } else {
            0.0
        };
        self.drift -= KI * delta;
        self.sym_t += T as f64 + self.drift - KP * delta;
    }

    /// ofdm.pilot_phase as a vote only (the quarter of the comb whose median power is largest): the scattered pilots
    /// step one quarter down the comb every symbol; asked of every symbol for the first 64, then of one in 8. Returns
    /// the symbol's quarter by the votes.
    fn vote_quarter(&mut self, inp: &EqIn, good: bool) -> usize {
        let l = lay();
        let ask = self.sym_in < 64 || self.sym_in.is_multiple_of(8);
        let mut meas = 0;
        let mut best = -1f32;
        if ask {
            for b in 0..4 {
                let mut pw = [0f32; QUARTER];
                #[allow(clippy::needless_range_loop)] // several arrays in step, as the C++ has it
                for n in 0..QUARTER {
                    pw[n] = inp.band[l.c.comb[b + 4 * n] - B0].norm();
                }
                if self.ants == 2 {
                    #[allow(clippy::needless_range_loop)]
                    // several arrays in step, as the C++ has it
                    for n in 0..QUARTER {
                        pw[n] += inp.band_b[l.c.comb[b + 4 * n] - B0].norm();
                    }
                }
                let mut med = 0f32;
                for i in 0..QUARTER {
                    let mut rank = 0;
                    for j in 0..QUARTER {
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
        (((best_off as i32 - (self.sym_in % 4) as i32) % 4 + 4) % 4) as usize
    }

    /// The symbol's scattered pilots (quarter ph), squared, into the channel window.
    fn add_pilots(&mut self, inp: &EqIn, ph: usize) {
        let l = lay();
        let at = (self.sym_in % self.avg as u64) as usize;
        let sqb = at * QUARTER;
        self.win_ph[at] = ph as u8;
        for x in 0..self.ants {
            for n in (ph..NC).step_by(4) {
                let z = band_of(inp, x)[l.c.comb[n] - B0];
                let q = z * z;
                self.sq[x][sqb + n / 4] = q;
                self.h2_sum[x][n] += Cd::new(q.re as f64, q.im as f64);
            }
        }
        for n in (ph..NC).step_by(4) {
            self.h2_cnt[n] += 1;
        }
    }

    /// The window holds symbols sym_in - avg .. sym_in - 1: the equalizer takes the one at its centre, with the
    /// window's sums, from this EqIn. Returns its number + 1 (0: none yet).
    fn hand_out(&self, inp: &mut EqIn) -> u64 {
        if self.sym_in <= self.look as u64 {
            return 0;
        }
        let out = self.sym_in - self.look as u64;
        inp.ph = self.win_ph[((out - 1) % self.avg as u64) as usize];
        inp.dc = (-(self.offset_hz + self.cfo + self.sp) / self.sp) as f32;
        for n in 0..NC {
            inp.h2r[n] = self.h2_sum[0][n].re as f32;
            inp.h2i[n] = self.h2_sum[0][n].im as f32;
            inp.cnt[n] = self.h2_cnt[n] as f32;
        }
        if self.ants == 2 {
            for n in 0..NC {
                inp.h2r_b[n] = self.h2_sum[1][n].re as f32;
                inp.h2i_b[n] = self.h2_sum[1][n].im as f32;
            }
            inp.noise = self.noise.map(|n| n.unwrap_or(0.0)); // (both set by now: update_noise came first)
        }
        out
    }

    /// The front end's status (the sync side's thread).
    pub fn status(&self) -> Status {
        let evm = *self.shared.evm.lock().unwrap();
        let mut st = Status {
            locked: self.locked,
            carrier_hz: self.carrier_hz(),
            clock_ppm: self.drift / T as f64 * 1e6,
            evm_db: evm.map_or(0.0, |e| 10.0 * e.log10()),
            frames: self.shared.frames.load(Relaxed),
            dropped: self.shared.dropped.load(Relaxed),
            held: self.shared.held.load(Relaxed),
            ant_snr_db: [0.0; 2],
            ants: self.ants as i32,
            mode: MODES[self.shared.shown_mode.load(Relaxed) as usize],
        };
        for x in 0..self.ants {
            let sg = self.shared.signal(x);
            st.ant_snr_db[x] = match self.noise[x] {
                Some(n) if self.locked && sg > 0.0 && n > 0.0 => 10.0 * (sg / n).log10(),
                _ => 0.0,
            };
        }
        st
    }
}
