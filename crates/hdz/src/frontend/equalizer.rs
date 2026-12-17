use super::framing::{Framer, Rows, Within};
use super::layout::{lay, PIECE};
use super::{EqBatch, EqIn, EqKind, FrameFn, Profile, Shared, ACQ_SYMS};
use crate::band::Band;
use crate::carriers::{
    bin, decision_bits, B0, COMB_STEP, EDGE, END, LINK, MID, N_BAND as NB, N_COMB as NC, N_GAINS,
    N_PILOTS,
};
use crate::channel::channel_gain;
use crate::complex::Cf;
use crate::datalink::{DataLink, Osd};
use crate::doubt::{add_doubts, CarrierNoise};
use crate::mode::undecoded_mode;
use crate::mrc::Mrc;
use crate::symbol_kind::{Shares, SymbolKinds};
use crate::tables::{DATA_CELL, N, PILOT_SIGNS};
use std::collections::VecDeque;
use std::sync::atomic::Ordering::Relaxed;
use std::sync::Arc;
use std::time::Instant;

const UNREAD: i32 = 8; // symbols in a row the equalizer cannot read before the cyclic prefix is asked ...
const UNREAD_EVERY: i32 = 64; // ... and again every so many while that goes on
const GAIN_EVERY: u64 = 4; // symbols equalized by one working-out of the channel's gains (a pilot cycle)
const BAD_SYM: f32 = 0.016; // constellation error (-18 dB) of a symbol that is noise

/// Where an `EqIn` the equalizer still reads is: in a batch it holds (its sequence number) or in the one-thread
/// front end's own ring (OWN_SEQ).
#[derive(Clone, Copy)]
pub(super) struct Loc {
    pub seq: u64,
    pub idx: u32,
}
pub(super) const OWN_SEQ: u64 = u64::MAX;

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

/// One antenna's channel as channel_gain leaves it, kept between the symbols that share it.
struct Gain {
    amp: [f32; NC + 1],
    ur: [f32; NC],
    ui: [f32; NC],
    g_re: [f32; N_GAINS],
    g_im: [f32; N_GAINS],
    a2: [f32; N_GAINS],
}
impl Default for Gain {
    fn default() -> Self {
        Gain {
            amp: [0.0; NC + 1],
            ur: [0.0; NC],
            ui: [0.0; NC],
            g_re: [0.0; N_GAINS],
            g_im: [0.0; N_GAINS],
            a2: [0.0; N_GAINS],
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
    framer: Framer,
    seen: Vec<Seen>,
    held: VecDeque<(u64, EqBatch)>,
    next_seq: u64,
    gain_ok: bool,
    doubt: bool,
    gain: Box<[Gain; 2]>,
    dl: DataLink,
    pub(super) prof: Profile,
    unread: i32,
    eq_move: u32,
    read_run: i32,
    unread_from: u64,
    carriers: CarrierNoise,
    mrc: Box<Mrc>,
    shared: Arc<Shared>,
}

impl Equalizer {
    pub(super) fn new(avg_cycles: i32, band: Band, shared: Arc<Shared>) -> Self {
        let avg = 4 * avg_cycles.max(1) as usize;
        let look = avg / 2 - 1;
        Equalizer {
            band,
            look,
            eq: vec![Cf::default(); N],
            pow_avg: 0.0,
            kinds: SymbolKinds::new(look),
            framer: Framer::new(band, shared.clone()),
            seen: vec![Seen { loc: None, sym: 0 }; look + 1],
            held: VecDeque::new(),
            next_seq: 0,
            gain_ok: false,
            doubt: false,
            gain: Box::default(),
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
        self.framer.set_strips(rows);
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

    pub(super) fn eq_apply(&mut self, k: EqKind, n: u32) {
        self.framer.broken(k != EqKind::Lock); // (a move: the frame the missing samples cut is lost)
        self.unread = 0;
        self.kinds.reset();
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
    pub(super) fn equalize_in<'s>(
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
        if self.framer.told(self.dl.osd()) || rows.from == rows.to {
            return;
        }
        // a strip, or the frame whole: given on, unless the VTX itself says it is in a mode the decoder does not take
        let (cells, m) = self.framer.cells(rows);
        if undecoded_mode(self.dl.osd()).is_none() {
            on_frame(cells, m, rows.from, rows.to);
        } else if rows.to == m.rows {
            self.shared.held.fetch_add(1, Relaxed);
        }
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
        const DL_N: usize = ((*LINK.start() - 1 + EDGE) / COMB_STEP) as usize; // the comb carrier next to the link's cells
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
                    let at = bin(*LINK.end() - i as i32) as usize - B0;
                    *v = band[at] * h0 + band_b[at] * h1;
                }
            }
        }
        if fresh {
            // each antenna's signal for the status: its channel's mean power over the comb carriers
            for x in 0..if sec.is_some() { 2 } else { 1 } {
                let mut p = 0f32;
                for &a in &self.gain[x].amp[..NC] {
                    p += a * a;
                }
                p /= NC as f32;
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
            for i in half * N_PILOTS / 2..(half + 1) * N_PILOTS / 2 {
                vote += PILOT_SIGNS[i] as i32 * if self.eq[l.c.pil[i]].re > 0.0 { 1 } else { -1 };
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

    /// The equalized symbol s (of pilot phase ph) to the frames: its cells taken when they are the frame's. Returns
    /// the rows it makes ready.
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
        let noise = SymbolKinds::noise_alone(&e.shares);
        let bad = e.err > BAD_SYM * na as f32;
        let Within::Picture(at) = self
            .framer
            .symbol(s, picture, self.kinds.quiet(), noise, bad)
        else {
            return Rows::default();
        };
        if let Some(at) = at {
            if self
                .kinds
                .picture_cells(s, &e.shares, at, || self.own_share(e))
            {
                if self.doubt {
                    self.take_cells::<true>(ph, &e.scale, e.err);
                } else {
                    self.take_cells::<false>(ph, &e.scale, e.err);
                }
            }
        }
        self.framer.end_symbol(s)
    }

    /// The symbol in eq is a picture symbol: its cells onto the frame's. Decisions as the four stream bits, XORed
    /// with the pattern, for every carrier (no branches), with set_doubt each cell's doubts above its bits; then the
    /// framer takes this pilot phase's data cells of them.
    fn take_cells<const DOUBT: bool>(&mut self, ph: usize, scale: &[f32; 2], err: f32) {
        let l = lay();
        let mut c = [0u8; NB + PIECE]; // carrier j's at [END - 1 - j]; the last piece is read on past them
        let gx = &l.c.gx[ph];
        for (half, &k) in scale.iter().enumerate() {
            let (a, b) = if half == 1 { (MID, END) } else { (B0, MID) };
            for j in a..b {
                let (re, im) = (self.eq[j].re * k, self.eq[j].im * k);
                c[END - 1 - j] = decision_bits(re, im) ^ gx[j];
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
        self.framer.take(ph, &c);
    }
}
