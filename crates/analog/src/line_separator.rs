//! A colour separator that works on whole lines: how a line becomes a row of pixels with the comb filter on (fpvDROID
//! line_separator.h). Each picture line is taken off the discriminator's output onto the pixel grid at its own start;
//! then, in passes over the whole line: the line against the subcarrier and low-passed (colour at baseband), turned
//! onto the burst's reference; a 3-line comb with the lines above and below, each as far as its brightness below the
//! colour band matches; brightness = the line less that colour put back on the subcarrier; to RGB. PAL combs with
//! the lines two away, its V-switched lines mirrored back, and draws the mean of the line's and the line above's
//! colour. A line is drawn once the line it is combed with below it is in: one line late (NTSC) or two (PAL).
//!
//! The resampler, the low-passes and the comb go four pixels at a time in F4 lanes, as the C++'s passes do; each
//! pixel's arithmetic is what it would have alone. The rest goes a pixel at a time.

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
    /// the burst's reference against the oscillator, for U (rr, ri) and V (vr, vi: switched on PAL's lines)
    rr: f32,
    ri: f32,
    vr: f32,
    vi: f32,
    /// the colour's scale, by the burst's size
    k_uv: f32,
    calm: Calm,
    /// in colour; taken off the ring (have)
    col: bool,
    have: bool,
}

/// The last KEPT lines, the newest last: those a line is combed with, and those waiting to be drawn.
#[derive(Default)]
struct Kept {
    line: [Line; KEPT],
    last: usize,
}

impl Kept {
    /// The next line, at `at`: nothing of it taken yet.
    fn next(&mut self, at: Place) -> &mut Line {
        self.last = (self.last + 1) % KEPT;
        let l = &mut self.line[self.last];
        l.at = at;
        l.have = false;
        l.col = false;
        l
    }
    fn newest(&mut self) -> &mut Line {
        &mut self.line[self.last]
    }
    /// The line k before the newest (k < KEPT).
    fn back(&self, k: usize) -> &Line {
        &self.line[(self.last + KEPT - k) % KEPT]
    }
}

/// The pixel grid a standard's lines are taken onto, at the decoder's width, and the filters on it.
#[derive(Default)]
struct Grid {
    /// pixels on a line: PRE before the picture, the picture, POST after it, to a multiple of 4
    n: usize,
    /// where pixel 0 lies after a line's start, and how many of the stream's samples one pixel is
    a0: f64,
    step: f64,
    /// the subcarrier, rad a sample of the stream
    wsc: f64,
    /// the burst's pixels [b0, b1)
    b0: usize,
    b1: usize,
    /// how much of the subcarrier the resampler keeps
    kept: f32,
    /// the resampler's taps, for each of PHASES + 1 points between two samples
    h: Vec<[f32; TAPS]>,
    /// the subcarrier at each pixel, phase 0 at pixel 0
    ec: Vec<f32>,
    es: Vec<f32>,
    /// low-passes: the colour band at baseband, the brightness below it, a line without colour
    hc: [f32; CT],
    hy: [f32; YT],
    h3: [f32; LT],
}

impl Grid {
    fn new(fs: f64, w: usize, s: &VideoStd) -> Grid {
        let us = fs * 1e-6;
        let n = (PRE + w + POST + 3) & !3;
        let step = s.window.width_us * us / w as f64;
        let wsc = 2.0 * PI * s.fsc / fs;
        let fg = fs / step;
        let burst_px = |us: f64| {
            PRE + lround((us + LATE_US - s.window.start_us) / s.window.width_us * w as f64) as usize
        };
        // the resampler: a low-pass with its edge at EDGE_MHZ, for each of PHASES + 1 points between two samples
        let fc = EDGE_MHZ as f64 * 1e6 / fs;
        let half = (TAPS / 2) as f64;
        let mut h = vec![[0.0; TAPS]; PHASES + 1];
        let mut kept = 0f64;
        for (ph, hp) in h.iter_mut().enumerate() {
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
            normalised(&v, hp);
            kept += gain_at(hp, wsc);
        }
        let mut g = Grid {
            n,
            a0: (s.window.start_us - LATE_US) * us,
            step,
            wsc,
            b0: burst_px(5.8),
            b1: burst_px(7.4),
            kept: (kept / (PHASES + 1) as f64) as f32,
            h,
            ec: (0..n)
                .map(|x| (wsc * step * x as f64).cos() as f32)
                .collect(),
            es: (0..n)
                .map(|x| (wsc * step * x as f64).sin() as f32)
                .collect(),
            ..Default::default()
        };
        lowpass(&mut g.hc, 1.3e6 / fg);
        lowpass(&mut g.hy, 1.0e6 / fg);
        lowpass(&mut g.h3, 3.0e6 / fg);
        g
    }

    /// The stream's samples (inp[0] is sample `first`) onto the pixel grid from `base` on, into l.s: 0 at blanking
    /// and 1 at white, by l's levels.
    fn onto(&self, l: &mut Line, inp: &[f32], base: f64, first: i64) {
        let kn = l.sign / (2.5 * l.depth);
        let off = l.blank;
        let off0 = first + (TAPS / 2 - 1) as i64;
        for x in 0..self.n {
            let p = base + x as f64 * self.step;
            let i0 = p as i64;
            let between = p - i0 as f64;
            let i = (i0 - off0) as usize;
            let ph = (between * PHASES as f64 + 0.5) as i64 as usize;
            let (t, s) = (&self.h[ph], &inp[i..i + TAPS]);
            let a = F4::load(&t[0..]) * F4::load(&s[0..])
                + F4::load(&t[4..]) * F4::load(&s[4..])
                + F4::load(&t[8..]) * F4::load(&s[8..])
                + F4::load(&t[12..]) * F4::load(&s[12..]);
            l.s[PAD + x] = (a.sum() - off) * kn;
        }
        hold_ends(&mut l.s, PAD, self.n, PAD);
    }

    /// The line s against the subcarrier, pixels [x0, x1) of it, into w.mr and w.mi, the rows' ends held.
    fn mix(&self, s: &[f32], w: &mut Work, x0: usize, x1: usize) {
        for x in x0..x1 {
            let sv = s[PAD + x];
            w.mr[PAD + x] = sv * self.ec[x];
            w.mi[PAD + x] = -sv * self.es[x];
        }
        hold_ends(&mut w.mr, PAD, self.n, PAD);
        hold_ends(&mut w.mi, PAD, self.n, PAD);
    }

    /// The line's colour band at baseband, whole, and its brightness below the colour band.
    fn bands(&self, l: &mut Line, w: &mut Work) {
        let n = self.n;
        self.mix(&l.s, w, 0, n);
        fir(&w.mr, PAD, &mut l.qr, &self.hc, n);
        fir(&w.mi, PAD, &mut l.qi, &self.hc, n);
        fir(&l.s, PAD, &mut l.yl, &self.hy, n);
    }

    /// ... and only as much of the colour band as its burst needs.
    fn burst_band(&self, l: &mut Line, w: &mut Work) {
        let x0 = self.b0 & !3;
        let x1 = min((self.b1 + 3) & !3, self.n);
        let reach = (CT / 2 + 3) & !3;
        self.mix(&l.s, w, x0.saturating_sub(reach), min(x1 + reach, self.n));
        fir(&w.mr, PAD + x0, &mut l.qr[x0..], &self.hc, x1 - x0);
        fir(&w.mi, PAD + x0, &mut l.qi[x0..], &self.hc, x1 - x0);
    }

    /// The line's burst as the burst lock takes it: against an oscillator whose phase is 0 at sample 0 of the stream,
    /// in MHz, at its size in the signal.
    fn burst_of(&self, l: &Line) -> Burst {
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
}

/// Where a line is taken off the ring and mixed down: scratch, nothing kept from one line to the next.
#[derive(Default)]
struct Work {
    inbuf: Vec<f32>,
    mr: Vec<f32>,
    mi: Vec<f32>,
}

/// The brightness's fine detail rolled off, for a noisy signal: from `mhz` on.
#[derive(Default)]
struct Roll {
    on: bool,
    mhz: f32,
    h: [f32; LT],
}

/// The line being drawn: its brightness (y; yr rolled off) and its colour (u, v), with what runs on from row to row:
/// the calm colour (cu, cv) and, for PAL, the row above's (pu, pv).
#[derive(Default)]
struct Drawing {
    y: Vec<f32>,
    yr: Vec<f32>,
    u: Vec<f32>,
    v: Vec<f32>,
    su: Vec<f32>,
    sv: Vec<f32>,
    cu: Vec<f32>,
    cv: Vec<f32>,
    pu: Vec<f32>,
    pv: Vec<f32>,
}

impl Drawing {
    fn new(n: usize) -> Drawing {
        let padded = n + 2 * PAD;
        let calm_room = 4;
        Drawing {
            y: vec![0.0; padded],
            yr: vec![0.0; padded],
            u: vec![0.0; n],
            v: vec![0.0; n],
            su: vec![0.0; padded + calm_room],
            sv: vec![0.0; padded + calm_room],
            cu: vec![0.0; n],
            cv: vec![0.0; n],
            pu: vec![0.0; n],
            pv: vec![0.0; n],
        }
    }

    /// A line without colour: through 3 MHz, grey.
    fn grey(&mut self, g: &Grid, row: &mut [u32], l: &Line, w: usize) {
        fir(&l.s, PAD, &mut self.y[PAD..], &g.h3, g.n);
        for (px, &y) in row[..w].iter_mut().zip(&self.y[PAD + PRE..]) {
            *px = grey_px(y);
        }
    }

    /// The 3-line comb: mid with the lines up and down from it, where they are given. Its brightness into y, its
    /// colour into u and v.
    fn separate(&mut self, g: &Grid, up: Option<&Line>, mid: &Line, dn: Option<&Line>) {
        // (a line not given is mid itself, at no weight)
        let (upl, dnl) = (up.unwrap_or(mid), dn.unwrap_or(mid));
        let gu = if up.is_some() { 1f32 } else { 0.0 };
        let gd = if dn.is_some() { 1f32 } else { 0.0 };
        let inv = 1.0f32 / (NONE - FULL);
        let near2 = NEAR * NEAR;
        let calm = mid.calm.share > 0.0;
        let sp = |v: f32| F4::splat(v);
        let (gu, gd, inv, near2) = (sp(gu), sp(gd), sp(inv), sp(near2));
        let (rr, ri, vr, vi) = (sp(mid.rr), sp(mid.ri), sp(mid.vr), sp(mid.vi));
        let (zero, one, half, two, tiny, none) =
            (sp(0.0), sp(1.0), sp(0.5), sp(2.0), sp(1e-12), sp(NONE));
        let ld = |v: &[f32], x: usize| F4::load(&v[x..]);
        for x in (0..g.n).step_by(4) {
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
            (ld(&mid.s, PAD + x) - two * (ar * ld(&g.ec, x) - ai * ld(&g.es, x)))
                .store(&mut self.y[PAD + x..]);
            let gc = if calm { one } else { m };
            (hr * gc).store(&mut self.u[x..]);
            (hi * gc).store(&mut self.v[x..]);
        }
    }

    /// PAL: the colour drawn is the mean of this line's and the line above's, where that is at hand.
    fn mean_with_above(&mut self, there: bool) {
        let share = if there { 0.5f32 } else { 0.0 };
        for x in 0..self.u.len() {
            let (nu, nv) = (self.u[x], self.v[x]);
            self.u[x] = nu + share * (self.pu[x] - nu);
            self.v[x] = nv + share * (self.pv[x] - nv);
            self.pu[x] = nu;
            self.pv[x] = nv;
        }
    }

    /// A noisy signal's colour: the mean over some pixels either side, and of that only the line's share is this
    /// line's, the rest what the rows above had. runs_on: there are such rows.
    fn calm_colour(&mut self, calm: Calm, runs_on: bool) {
        let n = self.u.len();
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

    /// Behind the channel filter: the picture's colour sized for the brightness it lies on (l's), a stretch at a time,
    /// across the w pixels of the picture.
    fn size_by_brightness(&mut self, l: &Line, filter: &FilterColour, w: usize) {
        const STRETCH: usize = FilterColour::STRETCH;
        let white = 2.5 * l.depth * l.sign;
        let blank = l.blank;
        let k = 1.0 / filter.gain(blank);
        let yl = &l.yl[PRE..];
        let mut x = 0;
        while x < w {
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

    /// The picture's w pixels into row: the brightness (rolled off where roll is on), and the colour by k_uv.
    fn paint(&mut self, row: &mut [u32], roll: &Roll, k_uv: f32, w: usize) {
        let n = self.u.len();
        let (y, off) = if roll.on {
            hold_ends(&mut self.y, PAD, n, PAD);
            fir(&self.y, PAD, &mut self.yr, &roll.h, n);
            (&self.yr, 0)
        } else {
            (&self.y, PAD)
        };
        let k = -k_uv;
        for x in 0..w {
            row[x] = yuv_px(y[off + PRE + x], self.u[PRE + x] * k, self.v[PRE + x] * k);
        }
    }
}

/// The last line drawn: where it was, in colour, calm.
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
    pal: bool,
    lag: usize,
    grid: Grid,
    roll: Roll,
    lines: Kept,
    /// the line before was in colour: the next is taken whole
    was_col: bool,
    work: Work,
    out: Drawing,
    drawn: Drawn,
}

impl LineSeparator {
    pub fn new(fs: f64, width: usize) -> Self {
        LineSeparator {
            fs,
            w: width,
            pal: false,
            lag: 1,
            grid: Grid::default(),
            roll: Roll::default(),
            lines: Kept::default(),
            was_col: false,
            work: Work::default(),
            out: Drawing::default(),
            drawn: Drawn::default(),
        }
    }

    pub fn set_std(&mut self, s: &VideoStd) {
        self.pal = s.pal;
        self.lag = if self.pal { 2 } else { 1 };
        self.grid = Grid::new(self.fs, self.w, s);
        let n = self.grid.n;
        let padded = n + 2 * PAD;
        self.work.mr = vec![0.0; padded];
        self.work.mi = vec![0.0; padded];
        self.work.inbuf = vec![0.0; (n as f64 * self.grid.step) as usize + 4 * TAPS];
        self.out = Drawing::new(n);
        for l in self.lines.line.iter_mut() {
            l.s = vec![0.0; padded];
            l.qr = vec![0.0; n];
            l.qi = vec![0.0; n];
            l.yl = vec![0.0; n];
        }
        self.forget();
        self.roll.on = false;
        self.set_luma_mhz(self.roll.mhz);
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
        let r = &mut self.roll;
        if mhz > 0.0 && r.on && (mhz - r.mhz).abs() < 0.1 {
            return;
        }
        r.on = mhz > 0.0;
        r.mhz = mhz;
        if r.on {
            lowpass(&mut r.h, mhz as f64 * 1e6 / (self.fs / self.grid.step));
        }
    }

    /// The lines kept are forgotten: none of them is drawn, or combed with.
    pub fn forget(&mut self) {
        for l in self.lines.line.iter_mut() {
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

    /// A line that is not picture: nothing of it is kept but its place.
    pub fn pass(&mut self, at: Place) {
        self.lines.next(at);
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
        let g = &self.grid;
        let l = self.lines.next(at);
        l.depth = lv.blank - lv.tip;
        l.sign = sign;
        l.blank = sign * lv.blank;
        let base = ls + g.a0 - PRE as f64 * g.step;
        let first = base.floor() as i64 - (TAPS / 2 - 1) as i64;
        let last = (base + (g.n - 1) as f64 * g.step).floor() as i64 + (TAPS / 2 + 1) as i64;
        if first < 0 || !r.has(first, last, 0) || l.depth <= 0.0 {
            return None;
        }
        let span = (last - first + 1) as usize;
        let from = first as usize & SampleRings::MASK;
        let inp: &[f32] = if from + span > SampleRings::KSIZE {
            let buf = &mut self.work.inbuf;
            if buf.len() < span {
                buf.resize(span, 0.0);
            }
            r.read(first, &mut buf[..span]);
            &buf[..span]
        } else {
            &r.luma[from..from + span]
        };
        g.onto(l, inp, base, first);
        // (a line after one in colour is taken whole: it is likely to be drawn in colour too)
        if self.was_col {
            g.bands(l, &mut self.work);
        } else {
            g.burst_band(l, &mut self.work);
        }
        l.ph0 = remainder(g.wsc * base, 2.0 * PI);
        l.have = true;
        Some(g.burst_of(l))
    }

    /// ... what the burst lock made of that burst.
    pub fn refer(&mut self, c: &LineColour) {
        let g = &self.grid;
        let l = self.lines.newest();
        l.col = c.on && l.have;
        l.calm = c.calm;
        let a = -(l.ph0 + c.phase);
        l.rr = a.cos() as f32;
        l.ri = a.sin() as f32;
        l.vr = if c.v_switched { -l.ri } else { l.ri };
        l.vi = if c.v_switched { -l.rr } else { l.rr };
        l.k_uv = 0.215f32 * 2.5f32 * l.depth / max(g.kept * c.size, 1e-6);
        let whole = std::mem::replace(&mut self.was_col, l.col);
        if !l.col {
            return;
        }
        if !whole {
            g.bands(l, &mut self.work);
        }
        for x in 0..g.n {
            let (r, i) = (l.qr[x], l.qi[x]);
            l.qr[x] = r * l.rr - i * l.ri;
            l.qi[x] = r * l.vr + i * l.vi;
        }
    }

    /// The line lag() lines before the one that ended last, into a row of `width` RGBX pixels. False, and nothing
    /// drawn: it is not lag() rows above the one that ended last.
    pub fn draw(&mut self, row: &mut [u32], filter: &FilterColour) -> bool {
        let lag = self.lag;
        let (cur, mid, above) = (
            self.lines.back(0),
            self.lines.back(lag),
            self.lines.back(2 * lag),
        );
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
        let out = &mut self.out;
        if !mid.have {
            row[..self.w].fill(BLACK);
        } else if !mid.col {
            out.grey(&self.grid, row, mid, self.w);
        } else {
            let beside = |x: &Line, k: i64| {
                x.col && x.at.field == mid.at.field && x.at.k == k && x.at.epoch == mid.at.epoch
            };
            let up = Some(above).filter(|x| beside(x, mid.at.k - lag as i64));
            let dn = Some(cur).filter(|x| beside(x, mid.at.k + lag as i64));
            out.separate(&self.grid, up, mid, dn);
            if self.pal {
                out.mean_with_above(above_col);
            }
            if calm {
                out.calm_colour(mid.calm, runs_on);
            }
            if filter.on() {
                out.size_by_brightness(mid, filter, self.w);
            }
            out.paint(row, &self.roll, mid.k_uv, self.w);
        }
        true
    }
}
