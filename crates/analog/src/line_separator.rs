//! A colour separator that works on whole lines: how a line becomes a row of pixels with the comb filter on (fpvDROID
//! line_separator.h). Each picture line is taken off the discriminator's output onto the pixel grid at its own start;
//! then, in passes over the whole line: the line against the subcarrier and low-passed (colour at baseband), turned
//! onto the burst's reference; a 3-line comb with the lines above and below, each as far as its brightness below the
//! colour band matches; brightness = the line less that colour put back on the subcarrier; to RGB. PAL combs with
//! the lines two away, its V-switched lines mirrored back, and draws the mean of the line's and the line above's
//! colour. A line is drawn once the line it is combed with below it is in: one line late (NTSC) or two (PAL).
//!
//! The C++ writes the passes four pixels at a time; each pixel's arithmetic is its own, so here one at a time.

use crate::burst_lock::{Burst, Calm, LineColour};
use crate::cmath::{lround, max, min, remainder};
use crate::filter_colour::FilterColour;
use crate::pixels::{grey_px, yuv_px};
use crate::rings::SampleRings;
use crate::sync_levels::LevelPair;
use crate::video_std::VideoStd;
use dsp::Cf;
use dsp::F4;
use std::f64::consts::PI;

/// Where a line is: its field, its row in the field's picture, and which stretch of unbroken stream it is in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Place {
    pub field: i32,
    pub k: i64,
    pub epoch: u64,
}

impl Default for Place {
    fn default() -> Self {
        Place {
            field: -1,
            k: -1,
            epoch: 0,
        }
    }
}

const LATE_US: f64 = 0.17;
const EDGE_MHZ: f32 = 5.8;
const PRE: usize = 72;
const POST: usize = 24;
const TAPS: usize = 16;
const PHASES: usize = 64;
const CT: usize = 25;
const YT: usize = 17;
const LT: usize = 15;
const PAD: usize = 16;
const FULL: f32 = 0.10;
const NONE: f32 = 0.30;
const NEAR: f32 = 0.03;
const CALM_CELL: i32 = 4;
const KEPT: usize = 5;
const BLACK: u32 = 0xff00_0000;

fn bessel_i0(x: f64) -> f64 {
    let (mut s, mut t) = (1f64, 1f64);
    for k in 1..60 {
        t *= (x / (2 * k) as f64) * (x / (2 * k) as f64);
        s += t;
        if t < 1e-14 * s {
            break;
        }
    }
    s
}

fn sinc(x: f64) -> f64 {
    if x == 0.0 {
        1.0
    } else {
        (PI * x).sin() / (PI * x)
    }
}

/// A tap of a Kaiser-windowed sinc low-pass, -6 dB at fc cycles a sample: the one tau samples from the middle of a
/// kernel that reaches `half` samples either side.
fn tap(tau: f64, half: f64, fc: f64, beta: f64) -> f64 {
    let r = tau / half;
    2.0 * fc * sinc(2.0 * fc * tau) * bessel_i0(beta * max(0.0, 1.0 - r * r).sqrt())
        / bessel_i0(beta)
}

/// Taps as floats, scaled to add up to 1.
fn normalised(v: &[f64], h: &mut [f32]) {
    let mut sum = 0f64;
    for &x in v {
        sum += x;
    }
    for (hi, &x) in h.iter_mut().zip(v) {
        *hi = (x / sum) as f32;
    }
}

/// The gain of the taps at w rad a sample.
fn gain_at(h: &[f32], w: f64) -> f64 {
    let (mut re, mut im) = (0f64, 0f64);
    for (t, &ht) in h.iter().enumerate() {
        let a = -w * t as f64;
        re += ht as f64 * a.cos();
        im += ht as f64 * a.sin();
    }
    re.hypot(im)
}

/// An odd-length low-pass of such taps.
fn lowpass(h: &mut [f32], fc: f64) {
    let taps = h.len();
    let v: Vec<f64> = (0..taps)
        .map(|i| tap(i as f64 - (taps / 2) as f64, (taps / 2) as f64, fc, 5.0))
        .collect();
    normalised(&v, h);
}

/// p[at .. at + n) with its ends held for k entries either side.
fn hold_ends(p: &mut [f32], at: usize, n: usize, k: usize) {
    let (first, last) = (p[at], p[at + n - 1]);
    for i in 0..k {
        p[at - 1 - i] = first;
        p[at + n + i] = last;
    }
}

/// out[x] = sum of h[t] in[x + t - TAPS / 2], x in [0, n), n a multiple of 4: in[x] is inp[off + x], which has
/// TAPS / 2 entries before it and after the last. h is the same from either end, so each pair of taps is one product.
/// Four outputs at a time, two fours side by side, each through the same arithmetic as one alone.
fn fir(inp: &[f32], off: usize, out: &mut [f32], h: &[f32], n: usize) {
    let k = h.len() / 2;
    let one = |c: usize| {
        let w = &inp[c - k..c + k + 4];
        let mut acc = F4::splat(h[k]) * F4::load(&w[k..]);
        for t in 0..k {
            acc += F4::splat(h[t]) * (F4::load(&w[t..]) + F4::load(&w[2 * k - t..]));
        }
        acc
    };
    let mut x = 0;
    while x + 8 <= n {
        let (a, b) = (one(off + x), one(off + x + 4));
        a.store(&mut out[x..]);
        b.store(&mut out[x + 4..]);
        x += 8;
    }
    while x < n {
        one(off + x).store(&mut out[x..]);
        x += 4;
    }
}

/// A line on the pixel grid, as take() and refer() leave it.
#[derive(Clone, Default)]
struct Line {
    at: Place,
    /// the line: 0 blanking, 1 white (from s[PAD] on, its ends held either side)
    s: Vec<f32>,
    /// its colour band at baseband: against the oscillator (take), on the burst's reference (refer)
    qr: Vec<f32>,
    qi: Vec<f32>,
    /// its brightness below the colour band
    yl: Vec<f32>,
    /// the oscillator's phase at the line's first sample, rad
    ph0: f64,
    depth: f32,
    sign: f32,
    blank: f32,
    rr: f32,
    ri: f32,
    vr: f32,
    vi: f32,
    k_uv: f32,
    calm: Calm,
    col: bool,
    have: bool,
}

#[derive(Clone, Copy)]
struct Drawn {
    field: i32,
    k: i64,
    col: bool,
    calm: bool,
}

impl Default for Drawn {
    fn default() -> Self {
        Drawn {
            field: -1,
            k: -1,
            col: false,
            calm: false,
        }
    }
}

pub struct LineSeparator {
    fs: f64,
    w: usize,
    n: usize,
    pal: bool,
    lag: usize,
    a0: f64,
    step: f64,
    wsc: f64,
    b0: usize,
    b1: usize,
    kept: f32,
    h: Vec<[f32; TAPS]>,
    ec: Vec<f32>,
    es: Vec<f32>,
    hc: [f32; CT],
    hy: [f32; YT],
    hl: [f32; LT],
    h3: [f32; LT],
    roll: bool,
    roll_mhz: f32,
    line: [Line; KEPT],
    last: usize,
    was_col: bool,
    inbuf: Vec<f32>,
    mr: Vec<f32>,
    mi: Vec<f32>,
    y: Vec<f32>,
    u: Vec<f32>,
    v: Vec<f32>,
    su: Vec<f32>,
    sv: Vec<f32>,
    cu: Vec<f32>,
    cv: Vec<f32>,
    yr: Vec<f32>,
    pu: Vec<f32>,
    pv: Vec<f32>,
    drawn: Drawn,
}

impl LineSeparator {
    pub fn new(fs: f64, width: usize) -> Self {
        LineSeparator {
            fs,
            w: width,
            n: (PRE + width + POST + 3) & !3,
            pal: false,
            lag: 1,
            a0: 0.0,
            step: 1.0,
            wsc: 0.0,
            b0: 0,
            b1: 0,
            kept: 1.0,
            h: Vec::new(),
            ec: Vec::new(),
            es: Vec::new(),
            hc: [0.0; CT],
            hy: [0.0; YT],
            hl: [0.0; LT],
            h3: [0.0; LT],
            roll: false,
            roll_mhz: 0.0,
            line: Default::default(),
            last: 0,
            was_col: false,
            inbuf: Vec::new(),
            mr: Vec::new(),
            mi: Vec::new(),
            y: Vec::new(),
            u: Vec::new(),
            v: Vec::new(),
            su: Vec::new(),
            sv: Vec::new(),
            cu: Vec::new(),
            cv: Vec::new(),
            yr: Vec::new(),
            pu: Vec::new(),
            pv: Vec::new(),
            drawn: Drawn::default(),
        }
    }

    pub fn set_std(&mut self, s: &VideoStd) {
        let us = self.fs * 1e-6;
        let (w, n) = (self.w, self.n);
        self.pal = s.pal;
        self.lag = if self.pal { 2 } else { 1 };
        self.a0 = (s.window.start_us - LATE_US) * us;
        self.step = s.window.width_us * us / w as f64;
        self.wsc = 2.0 * PI * s.fsc / self.fs;
        let fg = self.fs / self.step;
        self.b0 = PRE
            + lround((5.8 + LATE_US - s.window.start_us) / s.window.width_us * w as f64) as usize;
        self.b1 = PRE
            + lround((7.4 + LATE_US - s.window.start_us) / s.window.width_us * w as f64) as usize;
        // the resampler: a low-pass with its edge at EDGE_MHZ, for each of PHASES + 1 points between two samples
        let fc = EDGE_MHZ as f64 * 1e6 / self.fs;
        let half = (TAPS / 2) as f64;
        self.h = vec![[0.0; TAPS]; PHASES + 1];
        let mut kept = 0f64;
        for ph in 0..=PHASES {
            let v: Vec<f64> = (0..TAPS)
                .map(|t| {
                    tap(
                        t as f64 - (half - 1.0) - ph as f64 / PHASES as f64,
                        half,
                        fc,
                        6.0,
                    )
                })
                .collect();
            normalised(&v, &mut self.h[ph]);
            kept += gain_at(&self.h[ph], self.wsc);
        }
        self.kept = (kept / (PHASES + 1) as f64) as f32;
        self.ec = (0..n)
            .map(|x| (self.wsc * self.step * x as f64).cos() as f32)
            .collect();
        self.es = (0..n)
            .map(|x| (self.wsc * self.step * x as f64).sin() as f32)
            .collect();
        lowpass(&mut self.hc, 1.3e6 / fg);
        lowpass(&mut self.hy, 1.0e6 / fg);
        lowpass(&mut self.h3, 3.0e6 / fg);
        let padded = n + 2 * PAD;
        let calm_room = 4;
        for a in [&mut self.yr, &mut self.mr, &mut self.mi, &mut self.y] {
            *a = vec![0.0; padded];
        }
        for a in [&mut self.su, &mut self.sv] {
            *a = vec![0.0; padded + calm_room];
        }
        for a in [
            &mut self.u,
            &mut self.v,
            &mut self.cu,
            &mut self.cv,
            &mut self.pu,
            &mut self.pv,
        ] {
            *a = vec![0.0; n];
        }
        self.inbuf = vec![0.0; (n as f64 * self.step) as usize + 4 * TAPS];
        for l in self.line.iter_mut() {
            l.s = vec![0.0; padded];
            l.qr = vec![0.0; n];
            l.qi = vec![0.0; n];
            l.yl = vec![0.0; n];
        }
        self.forget();
        self.roll = false;
        self.set_luma_mhz(self.roll_mhz);
    }

    /// How clean the sync reads now: the noisier, the less of the brightness's fine detail is kept.
    pub fn sync_snr(&mut self, snr: f32) {
        self.set_luma_mhz(Self::roll_off(snr));
    }

    /// From where the brightness is rolled off (MHz; 0: not at all) for a signal whose sync reads this clean.
    pub fn roll_off(snr: f32) -> f32 {
        if snr <= 0.0 || snr >= 130.0 {
            return 0.0;
        }
        if snr >= 70.0 {
            return 5.0 + (EDGE_MHZ - 5.0) * (snr - 70.0) / 60.0;
        }
        if snr >= 15.0 {
            3.0 + 2.0 * (snr - 15.0) / 55.0
        } else {
            3.0
        }
    }

    fn set_luma_mhz(&mut self, mhz: f32) {
        if mhz > 0.0 && self.roll && (mhz - self.roll_mhz).abs() < 0.1 {
            return;
        }
        self.roll = mhz > 0.0;
        self.roll_mhz = mhz;
        if self.roll {
            lowpass(&mut self.hl, mhz as f64 * 1e6 / (self.fs / self.step));
        }
    }

    /// The lines kept are forgotten: none of them is drawn, or combed with.
    pub fn forget(&mut self) {
        for l in self.line.iter_mut() {
            l.at = Place::default();
            l.have = false;
            l.col = false;
        }
        self.drawn = Drawn::default();
    }

    /// How many lines apart the lines combed with each other are: 1 (NTSC), 2 (PAL).
    pub fn lag(&self) -> usize {
        self.lag
    }

    fn next(&mut self, at: Place) -> usize {
        self.last = (self.last + 1) % KEPT;
        let l = &mut self.line[self.last];
        l.at = at;
        l.have = false;
        l.col = false;
        self.last
    }

    /// A line that is not picture: nothing of it is kept but its place.
    pub fn pass(&mut self, at: Place) {
        self.next(at);
    }

    /// One of the picture's lines: the line that starts at ls, off the ring of the discriminator's output onto the
    /// pixel grid, against these levels. Its burst comes back; nothing when the line is not in the ring.
    pub fn take(
        &mut self,
        r: &SampleRings,
        ls: f64,
        at: Place,
        sign: f32,
        lv: LevelPair,
    ) -> Option<Burst> {
        let li = self.next(at);
        let n = self.n;
        {
            let l = &mut self.line[li];
            l.depth = lv.blank - lv.tip;
            l.sign = sign;
            l.blank = sign * lv.blank;
        }
        let base = ls + self.a0 - PRE as f64 * self.step;
        let first = base.floor() as i64 - (TAPS / 2 - 1) as i64;
        let last = (base + (n - 1) as f64 * self.step).floor() as i64 + (TAPS / 2 + 1) as i64;
        if first < 0 || !r.has(first, last, 0) || self.line[li].depth <= 0.0 {
            return None;
        }
        let span = (last - first + 1) as usize;
        let from = first as usize & SampleRings::MASK;
        let inp: &[f32] = if from + span > SampleRings::KSIZE {
            if self.inbuf.len() < span {
                self.inbuf.resize(span, 0.0);
            }
            r.read(first, &mut self.inbuf[..span]);
            &self.inbuf[..span]
        } else {
            &r.luma[from..from + span]
        };
        Self::onto_grid(&mut self.line[li], inp, &self.h, base, first, self.step, n);
        if self.was_col {
            self.bands(li);
        } else {
            let x0 = self.b0 & !3;
            let x1 = min((self.b1 + 3) & !3, n);
            let reach = (CT / 2 + 3) & !3;
            self.mix(li, x0.saturating_sub(reach), min(x1 + reach, n));
            let l = &mut self.line[li];
            fir(&self.mr, PAD + x0, &mut l.qr[x0..], &self.hc, x1 - x0);
            fir(&self.mi, PAD + x0, &mut l.qi[x0..], &self.hc, x1 - x0);
        }
        let l = &mut self.line[li];
        l.ph0 = remainder(self.wsc * base, 2.0 * PI);
        l.have = true;
        Some(self.burst_of(li))
    }

    /// The line against the subcarrier, pixels [x0, x1) of it, into mr and mi, the rows' ends held.
    fn mix(&mut self, li: usize, x0: usize, x1: usize) {
        let s = &self.line[li].s;
        for x in x0..x1 {
            let sv = s[PAD + x];
            self.mr[PAD + x] = sv * self.ec[x];
            self.mi[PAD + x] = -sv * self.es[x];
        }
        hold_ends(&mut self.mr, PAD, self.n, PAD);
        hold_ends(&mut self.mi, PAD, self.n, PAD);
    }

    /// The line's colour band at baseband, whole, and its brightness below the colour band.
    fn bands(&mut self, li: usize) {
        let n = self.n;
        self.mix(li, 0, n);
        let l = &mut self.line[li];
        fir(&self.mr, PAD, &mut l.qr, &self.hc, n);
        fir(&self.mi, PAD, &mut l.qi, &self.hc, n);
        fir(&l.s, PAD, &mut l.yl, &self.hy, n);
    }

    /// The stream's samples (inp[0] is sample `first`) onto the pixel grid, 0 at blanking and 1 at white.
    fn onto_grid(
        l: &mut Line,
        inp: &[f32],
        h: &[[f32; TAPS]],
        base: f64,
        first: i64,
        step: f64,
        n: usize,
    ) {
        let kn = l.sign / (2.5 * l.depth);
        let off = l.blank;
        let off0 = first + (TAPS / 2 - 1) as i64;
        for x in 0..n {
            let p = base + x as f64 * step;
            let i0 = p as i64;
            let between = p - i0 as f64;
            let i = (i0 - off0) as usize;
            let ph = (between * PHASES as f64 + 0.5) as i64 as usize;
            let (t, s) = (&h[ph], &inp[i..i + TAPS]);
            let a = F4::load(&t[0..]) * F4::load(&s[0..])
                + F4::load(&t[4..]) * F4::load(&s[4..])
                + F4::load(&t[8..]) * F4::load(&s[8..])
                + F4::load(&t[12..]) * F4::load(&s[12..]);
            l.s[PAD + x] = (a.sum() - off) * kn;
        }
        hold_ends(&mut l.s, PAD, n, PAD);
    }

    /// The line's burst as the burst lock takes it: against an oscillator whose phase is 0 at sample 0 of the stream,
    /// in MHz, at its size in the signal.
    fn burst_of(&self, li: usize) -> Burst {
        let l = &self.line[li];
        let (mut br, mut bi) = (0f32, 0f32);
        for x in self.b0..self.b1 {
            br += l.qr[x];
            bi += l.qi[x];
        }
        let cnt = (self.b1 - self.b0) as f32;
        br /= cnt;
        bi /= cnt;
        let mut var = 0f32;
        for x in self.b0..self.b1 {
            var += (l.qr[x] - br) * (l.qr[x] - br) + (l.qi[x] - bi) * (l.qi[x] - bi);
        }
        let c = l.ph0.cos() as f32;
        let sn = l.ph0.sin() as f32;
        let mhz = 2.5 * l.depth / self.kept;
        Burst {
            mean: Cf::new(br * c + bi * sn, bi * c - br * sn) * mhz,
            noise: var / cnt * mhz * mhz,
        }
    }

    /// ... what the burst lock made of that burst.
    pub fn refer(&mut self, c: &LineColour) {
        let li = self.last;
        let kept = self.kept;
        let whole = self.was_col;
        {
            let l = &mut self.line[li];
            l.col = c.on && l.have;
            l.calm = c.calm;
            let a = -(l.ph0 + c.phase);
            l.rr = a.cos() as f32;
            l.ri = a.sin() as f32;
            l.vr = if c.v_switched { -l.ri } else { l.ri };
            l.vi = if c.v_switched { -l.rr } else { l.rr };
            l.k_uv = 0.215f32 * 2.5f32 * l.depth / max(kept * c.size, 1e-6);
        }
        self.was_col = self.line[li].col;
        if !self.line[li].col {
            return;
        }
        if !whole {
            self.bands(li);
        }
        let l = &mut self.line[li];
        for x in 0..self.n {
            let (r, i) = (l.qr[x], l.qi[x]);
            l.qr[x] = r * l.rr - i * l.ri;
            l.qi[x] = r * l.vr + i * l.vi;
        }
    }

    /// The line lag() lines before the one that ended last, into a row of `width` RGBX pixels. False, and nothing
    /// drawn: it is not lag() rows above the one that ended last.
    pub fn draw(&mut self, row: &mut [u32], filter: &FilterColour) -> bool {
        let lag = self.lag;
        let ci = self.last;
        let mi = (self.last + KEPT - lag) % KEPT;
        let ui = (self.last + KEPT - 2 * lag) % KEPT;
        let (cur, mid) = (&self.line[ci], &self.line[mi]);
        if mid.at.field != cur.at.field || mid.at.k != cur.at.k - lag as i64 {
            return false;
        }
        let calm = mid.col && mid.calm.share > 0.0;
        let below = mid.at.field == self.drawn.field && mid.at.k == self.drawn.k + 1;
        let above_col = below && mid.col && self.drawn.col;
        let runs_on = below && calm && self.drawn.calm;
        self.drawn = Drawn {
            field: mid.at.field,
            k: mid.at.k,
            col: mid.col,
            calm,
        };
        if !mid.have {
            row[..self.w].fill(BLACK);
        } else if !mid.col {
            self.grey(row, mi);
        } else {
            let beside = |x: &Line, k: i64| {
                x.col && x.at.field == mid.at.field && x.at.k == k && x.at.epoch == mid.at.epoch
            };
            let up = beside(&self.line[ui], mid.at.k - lag as i64).then_some(ui);
            let dn = beside(cur, mid.at.k + lag as i64).then_some(ci);
            self.separate(up, mi, dn);
            if self.pal {
                self.mean_with_above(above_col);
            }
            if calm {
                self.calm_colour(mi, runs_on);
            }
            if filter.on() {
                self.size_by_brightness(mi, filter);
            }
            let k_uv = self.line[mi].k_uv;
            if self.roll {
                hold_ends(&mut self.y, PAD, self.n, PAD);
                fir(&self.y, PAD, &mut self.yr, &self.hl, self.n);
                Self::paint(row, &self.yr, 0, &self.u, &self.v, k_uv, self.w);
            } else {
                Self::paint(row, &self.y, PAD, &self.u, &self.v, k_uv, self.w);
            }
        }
        true
    }

    /// A line without colour: through 3 MHz, grey.
    fn grey(&mut self, row: &mut [u32], li: usize) {
        fir(&self.line[li].s, PAD, &mut self.y[PAD..], &self.h3, self.n);
        for x in 0..self.w {
            row[x] = grey_px(self.y[PAD + PRE + x]);
        }
    }

    /// The 3-line comb: mid with up and dn where they are given. Its brightness into y, its colour into u and v.
    fn separate(&mut self, up: Option<usize>, mi: usize, dn: Option<usize>) {
        let mid = &self.line[mi];
        let upl = &self.line[up.unwrap_or(mi)];
        let dnl = &self.line[dn.unwrap_or(mi)];
        let gu = if up.is_some() { 1f32 } else { 0.0 };
        let gd = if dn.is_some() { 1f32 } else { 0.0 };
        let inv = 1.0f32 / (NONE - FULL);
        let near2 = NEAR * NEAR;
        let (rr, ri, vr, vi) = (mid.rr, mid.ri, mid.vr, mid.vi);
        let calm = mid.calm.share > 0.0;
        let sp = |v: f32| F4::splat(v);
        let (gu, gd, inv, near2) = (sp(gu), sp(gd), sp(inv), sp(near2));
        let (rr, ri, vr, vi) = (sp(rr), sp(ri), sp(vr), sp(vi));
        let (zero, one, half, two, tiny, none) =
            (sp(0.0), sp(1.0), sp(0.5), sp(2.0), sp(1e-12), sp(NONE));
        let ld = |v: &[f32], x: usize| F4::load(&v[x..]);
        for x in (0..self.n).step_by(4) {
            let (l, cr, ci) = (ld(&mid.yl, x), ld(&mid.qr, x), ld(&mid.qi, x));
            let wu = gu * (((none - (l - ld(&upl.yl, x)).abs4()) * inv).max(zero)).min(one);
            let wd = gd * (((none - (l - ld(&dnl.yl, x)).abs4()) * inv).max(zero)).min(one);
            let m = wu.max(wd);
            let (ur, ui, dr, di) = (
                ld(&upl.qr, x),
                ld(&upl.qi, x),
                ld(&dnl.qr, x),
                ld(&dnl.qi, x),
            );
            let eu = ((cr - ur) * (cr - ur) + (ci - ui) * (ci - ui))
                .min((cr + ur) * (cr + ur) + (ci + ui) * (ci + ui));
            let ed = ((cr - dr) * (cr - dr) + (ci - di) * (ci - di))
                .min((cr + dr) * (cr + dr) + (ci + di) * (ci + di));
            let pu = wu * (ed + near2);
            let pd = wd * (eu + near2);
            let ws = one / (pu + pd).max(tiny);
            let nr = (pu * ur + pd * dr) * ws;
            let ni = (pu * ui + pd * di) * ws;
            let hr = cr - half * m * (cr - nr);
            let hi = ci - half * m * (ci - ni);
            let ar = hi * vr + hr * rr;
            let ai = hi * vi - hr * ri;
            (ld(&mid.s, PAD + x) - two * (ar * ld(&self.ec, x) - ai * ld(&self.es, x)))
                .store(&mut self.y[PAD + x..]);
            let g = if calm { one } else { m };
            (hr * g).store(&mut self.u[x..]);
            (hi * g).store(&mut self.v[x..]);
        }
    }

    /// PAL: the colour drawn is the mean of this line's and the line above's, where that is at hand.
    fn mean_with_above(&mut self, there: bool) {
        let share = if there { 0.5f32 } else { 0.0 };
        for x in 0..self.n {
            let (nu, nv) = (self.u[x], self.v[x]);
            self.u[x] = nu + share * (self.pu[x] - nu);
            self.v[x] = nv + share * (self.pv[x] - nv);
            self.pu[x] = nu;
            self.pv[x] = nv;
        }
    }

    /// A noisy signal's colour: the mean over some pixels either side, and of that only the line's share is this
    /// line's, the rest what the rows above had. runs_on: there are such rows.
    fn calm_colour(&mut self, li: usize, runs_on: bool) {
        let n = self.n;
        let calm = self.line[li].calm;
        let hw = min((calm.cells * CALM_CELL + CALM_CELL / 2) as usize, PAD);
        self.su[PAD..PAD + n].copy_from_slice(&self.u);
        hold_ends(&mut self.su, PAD, n, PAD);
        self.sv[PAD..PAD + n].copy_from_slice(&self.v);
        hold_ends(&mut self.sv, PAD, n, PAD);
        let k = 1.0 / (2 * hw + 1) as f32;
        let share = if runs_on { calm.share } else { 1.0 };
        let (mut au, mut av) = (0f32, 0f32);
        for i in PAD - hw..=PAD + hw {
            au += self.su[i];
            av += self.sv[i];
        }
        let (inp, out) = (PAD + hw + 1, PAD - hw);
        for x in 0..n {
            let (ou, ov) = (self.cu[x], self.cv[x]);
            let nu = ou + share * (au * k - ou);
            let nv = ov + share * (av * k - ov);
            self.cu[x] = nu;
            self.cv[x] = nv;
            self.u[x] = nu;
            self.v[x] = nv;
            au += self.su[inp + x] - self.su[out + x];
            av += self.sv[inp + x] - self.sv[out + x];
        }
    }

    /// Behind the channel filter: the picture's colour sized for the brightness it lies on, a stretch at a time.
    fn size_by_brightness(&mut self, li: usize, filter: &FilterColour) {
        const STRETCH: usize = FilterColour::STRETCH;
        let l = &self.line[li];
        let white = 2.5 * l.depth * l.sign;
        let blank = l.blank;
        let k = 1.0 / filter.gain(blank);
        let yl = &l.yl[PRE..];
        let mut x = 0;
        while x < self.w {
            let mut sum = [0f32; 4];
            for (j, sj) in sum.iter_mut().enumerate() {
                *sj = yl[x + j];
                for i in (4..STRETCH).step_by(4) {
                    *sj += yl[x + i + j];
                }
            }
            let y = ((sum[0] + sum[1]) + (sum[2] + sum[3])) * (1.0 / STRETCH as f32);
            let size = k * filter.gain(blank + y * white);
            for i in 0..STRETCH {
                self.u[PRE + x + i] *= size;
                self.v[PRE + x + i] *= size;
            }
            x += STRETCH;
        }
    }

    /// The picture's pixels: brightness y (y[off] is the line's first), and the colour in u and v by k_uv.
    fn paint(row: &mut [u32], y: &[f32], off: usize, u: &[f32], v: &[f32], k_uv: f32, w: usize) {
        let k = -k_uv;
        for x in 0..w {
            row[x] = yuv_px(y[off + PRE + x], u[PRE + x] * k, v[PRE + x] * k);
        }
    }
}
