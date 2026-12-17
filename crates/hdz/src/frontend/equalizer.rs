use super::framing::{any_cycle, frames_in, late_header, whole_frames};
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
use crate::mode::{
    told_mode, undecoded_mode, PictureStart, VtxMode, HEADER_SPAN, MAX_STREAM, TAIL_END,
};
use crate::mrc::Mrc;
use crate::symbol_kind::{Place, Shares, SymbolKinds};
use crate::tables::{DATA_CELL, N, PILOT_SIGNS};
use std::collections::VecDeque;
use std::sync::atomic::Ordering::Relaxed;
use std::sync::Arc;
use std::time::Instant;

const FLY_MAX: i32 = 30; // frames started on schedule without their header being seen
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

#[derive(Clone, Copy, Default)]
struct Rows {
    from: i32,
    to: i32,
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

    pub(super) fn eq_apply(&mut self, k: EqKind, n: u32) {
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
        let n = l.c.n_cell[ph].min(self.vtx_mode.mode().stream() - self.n_cells);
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
