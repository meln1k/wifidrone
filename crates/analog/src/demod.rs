//! The front end's demod half (fpvDROID demod.cpp): IQ at the stream's rate in, discriminator output (MHz) out. Per
//! chunk of up to TAB samples: DC removal (block mean, smoothed), mix by a precomputed rotation table, at 40 MS/s a
//! halfband /2 over the even and the odd places of the mixed samples, the channel filter while the sync is noisy, and
//! a branch-free polynomial atan2 for the discriminator.

use crate::channel_filter::ChannelRun;
use dsp::Cf;
use dsp::F4;
use std::f64::consts::PI;
use std::ops::{Add, Mul, Sub};

const HB: usize = 23;
const TAB: usize = 4096;
/// the halfband's history: so many even places before a chunk, and as many odd ones
const E: usize = HB / 2;
/// the halfband takes so many groups of four outputs a pass
const GROUPS: usize = 4;

// The polynomial atan2 (max error ~1e-4 rad), in three steps as the C++ has it.
const P3: f32 = -0.0464964749;
const P2: f32 = 0.15931422;
const P1: f32 = -0.327622764;
const HALF_PI: f32 = 1.57079637;
const PI_F: f32 = 3.14159274;
const TINY: f32 = 1e-20;

#[inline(always)]
fn atan_ratio(y: f32, x: f32) -> f32 {
    let (ax, ay) = (x.abs(), y.abs());
    let mx = if ax > ay { ax } else { ay };
    let mn = if ax > ay { ay } else { ax };
    mn / (mx + TINY)
}
#[inline(always)]
fn atan_small(a: f32) -> f32 {
    let s = a * a;
    ((P3 * s + P2) * s + P1) * s * a + a
}
#[inline(always)]
fn atan_place(r: f32, y: f32, x: f32, k: f32) -> f32 {
    let r = if y.abs() > x.abs() { HALF_PI - r } else { r };
    let r = if x < 0.0 { PI_F - r } else { r };
    r * if y < 0.0 { -k } else { k }
}
#[inline(always)]
fn atan2_bf(y: f32, x: f32, k: f32) -> f32 {
    atan_place(atan_small(atan_ratio(y, x)), y, x, k)
}

/// Complex samples as their floats: re, im, re, im ...
fn as_floats(x: &[Cf]) -> &[f32] {
    // SAFETY: Cf is repr(C), two f32 with no padding.
    unsafe { std::slice::from_raw_parts(x.as_ptr().cast(), 2 * x.len()) }
}

/// The mixer: the sample x (re, im) less the DC d, turned by p times the table's rotation t. The one arithmetic for
/// a sample (f32) and for four side by side (F4), so that the two always agree.
#[inline(always)]
fn mixed<T>(x: (T, T), d: (T, T), p: (T, T), t: (T, T)) -> (T, T)
where
    T: Copy + Add<Output = T> + Sub<Output = T> + Mul<Output = T>,
{
    let (xr, xi) = (x.0 - d.0, x.1 - d.1);
    let c = p.0 * t.0 - p.1 * t.1;
    let s = p.0 * t.1 + p.1 * t.0;
    (xr * c - xi * s, xr * s + xi * c)
}

/// The mixer's rotation for each place in a chunk, and the same split by parity (the mixer at 40 MS/s takes four of
/// the even places, or of the odd ones, at a time).
struct Rotations {
    r: Vec<f32>,
    i: Vec<f32>,
    by_parity: [(Vec<f32>, Vec<f32>); 2],
}

impl Rotations {
    /// Bringing hz to 0 at fs.
    fn new(hz: f64, fs: f64) -> Self {
        let a = |i: usize| -2.0 * PI * hz / fs * i as f64;
        let r: Vec<f32> = (0..TAB).map(|i| a(i).cos() as f32).collect();
        let i: Vec<f32> = (0..TAB).map(|i| a(i).sin() as f32).collect();
        let parity = |p: usize| {
            let pick = |v: &[f32]| {
                (0..TAB / 2 + 4)
                    .map(|k| if k < TAB / 2 { v[2 * k + p] } else { 0.0 })
                    .collect()
            };
            (pick(&r), pick(&i))
        };
        let by_parity = [parity(0), parity(1)];
        Rotations { r, i, by_parity }
    }
    /// Those of places i, i + 2, i + 4 ... (re, im).
    fn every_other(&self, i: usize) -> (&[f32], &[f32]) {
        let (r, q) = &self.by_parity[i % 2];
        (&r[i / 2..], &q[i / 2..])
    }
}

pub struct Demod {
    fs_in: f64,
    fs_out: f64,
    shift: f64,
    decimate: bool,
    h: [f32; HB],
    table: Rotations,
    /// the rotation from one chunk's start to the next's, and the one at this chunk's
    step_n: Cf,
    rot: Cf,
    dc: Cf,
    /// the last sample the discriminator had
    prev: Cf,
    /// at 20 MS/s: the mixed samples
    wr: Vec<f32>,
    wi: Vec<f32>,
    /// at 40 MS/s: the even places (er, ei) and half the odd ones (cr, ci), each with E places of history in front,
    /// and the halfband's output (yr, yi)
    er: Vec<f32>,
    ei: Vec<f32>,
    cr: Vec<f32>,
    ci: Vec<f32>,
    yr: Vec<f32>,
    yi: Vec<f32>,
    phase: usize,
    chan: Option<ChannelRun>,
}

impl Demod {
    /// fs_in: 40e6 (halfband to 20 MS/s) or 20e6; shift_hz: the carrier's offset from the stream centre, brought to 0.
    pub fn new(fs_in: f64, shift_hz: f64, chan: Option<ChannelRun>) -> Self {
        let decimate = fs_in >= 40e6;
        let mut h = [0f32; HB];
        for (i, hi) in h.iter_mut().enumerate() {
            let k = i as i32 - (HB / 2) as i32;
            let w = 0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / HB as f64).cos();
            *hi = if k == 0 {
                0.5
            } else {
                ((PI * k as f64 / 2.0).sin() / (PI * k as f64) * w) as f32
            };
        }
        let room = TAB / 2 + 2 * HB + 4 * GROUPS;
        let c = chan.as_ref().map_or(0.0, |c| c.centre());
        let mut d = Demod {
            fs_in,
            fs_out: if decimate { fs_in / 2.0 } else { fs_in },
            shift: shift_hz,
            decimate,
            h,
            table: Rotations::new(0.0, fs_in),
            step_n: Cf::new(1.0, 0.0),
            rot: Cf::new(1.0, 0.0),
            dc: Cf::default(),
            prev: Cf::new(1.0, 0.0),
            wr: vec![0.0; TAB],
            wi: vec![0.0; TAB],
            er: vec![0.0; room],
            ei: vec![0.0; room],
            cr: vec![0.0; room],
            ci: vec![0.0; room],
            yr: vec![0.0; room],
            yi: vec![0.0; room],
            phase: 0,
            chan,
        };
        d.tune(shift_hz + c as f64 * 1e6);
        d
    }

    /// The discriminator's output rate.
    pub fn fs_out(&self) -> f64 {
        self.fs_out
    }
    /// The carrier offset from the stream centre (Hz) brought to 0.
    pub fn shift(&self) -> f64 {
        self.shift
    }

    /// The mixer brings hz to 0.
    fn tune(&mut self, hz: f64) {
        self.table = Rotations::new(hz, self.fs_in);
        let a = -2.0 * PI * hz / self.fs_in * TAB as f64;
        self.step_n = Cf::new(a.cos() as f32, a.sin() as f32);
        self.rot = Cf::new(1.0, 0.0);
    }

    /// IQ in, discriminator output (MHz at fs_out) out.
    pub fn demod(&mut self, xs: &[Cf], out: &mut Vec<f32>) {
        let total = if self.decimate {
            (xs.len() + 1 - self.phase) / 2
        } else {
            xs.len()
        };
        out.resize(total, 0.0);
        if let Some(chan) = self.chan.as_mut() {
            if chan.retune() {
                let c = chan.centre();
                self.tune(self.shift + c as f64 * 1e6);
            }
        }
        let centre = self.chan.as_ref().map_or(0.0, |c| c.centre());
        let k = (self.fs_out / (2.0 * PI) / 1e6) as f32;
        let mut done = 0;
        for chunk in xs.chunks(TAB) {
            let m = chunk.len();
            // DC: block mean, smoothed across blocks (the adapter's DC line)
            let (mut sr, mut si) = (0f32, 0f32);
            for x in chunk {
                sr += x.re;
                si += x.im;
            }
            self.dc += (Cf::new(sr / m as f32, si / m as f32) - self.dc) * 0.3;
            let d = (self.dc.re, self.dc.im);
            let p = (self.rot.re, self.rot.im);
            let t = &self.table;
            // place i by the rotation q times the table's
            let one =
                |i: usize, q: (f32, f32)| mixed((chunk[i].re, chunk[i].im), d, q, (t.r[i], t.i[i]));
            let ny;
            let decimated = self.decimate;
            if !decimated {
                for i in 0..m {
                    (self.wr[i], self.wi[i]) = one(i, p);
                }
                ny = m;
            } else {
                let j0 = self.phase;
                let h = (0.5 * p.0, 0.5 * p.1);
                // (a chunk that starts at an odd place: that sample is the last of the odd places in front)
                if j0 != 0 {
                    (self.cr[E - 1], self.ci[E - 1]) = one(0, h);
                }
                let pairs = (m - j0) / 2;
                // Four pairs at a time: their 16 floats, transposed, are the even places' I and Q and the odd
                // places' (vectors of four), with their rotations four at a time from the table split by parity.
                let flat: &[f32] = as_floats(&chunk[j0..]);
                let ((ter, tei), (tor, toi)) = (t.every_other(j0), t.every_other(j0 + 1));
                let four = |v: (f32, f32)| (F4::splat(v.0), F4::splat(v.1));
                let (d4, p4, h4) = (four(d), four(p), four(h));
                let fours = pairs / 4;
                for q in 0..fours {
                    let e = 4 * q;
                    let w: &[f32; 16] = flat[4 * e..4 * e + 16].try_into().unwrap();
                    let [xr, xi, zr, zi] = F4::transpose([
                        F4::load(&w[0..]),
                        F4::load(&w[4..]),
                        F4::load(&w[8..]),
                        F4::load(&w[12..]),
                    ]);
                    let (er, ei) =
                        mixed((xr, xi), d4, p4, (F4::load(&ter[e..]), F4::load(&tei[e..])));
                    er.store(&mut self.er[E + e..]);
                    ei.store(&mut self.ei[E + e..]);
                    let (cr, ci) =
                        mixed((zr, zi), d4, h4, (F4::load(&tor[e..]), F4::load(&toi[e..])));
                    cr.store(&mut self.cr[E + e..]);
                    ci.store(&mut self.ci[E + e..]);
                }
                for e in 4 * fours..pairs {
                    (self.er[E + e], self.ei[E + e]) = one(j0 + 2 * e, p);
                    (self.cr[E + e], self.ci[E + e]) = one(j0 + 2 * e + 1, h);
                }
                if (m - j0) & 1 != 0 {
                    (self.er[E + pairs], self.ei[E + pairs]) = one(m - 1, p);
                }
                ny = (m - j0).div_ceil(2);
                let h = &self.h;
                // GROUPS groups of four outputs a pass, each output through the same arithmetic as one alone: the
                // groups' sums go side by side, where one group's twelve adds would wait on each other. (The arrays
                // have room for the last pass's overrun past ny, which is not used.)
                let half = |e: &[f32], c: &[f32], f: &mut [f32]| {
                    for j in (0..ny).step_by(4 * GROUPS) {
                        let ew: &[f32; E + 4 * GROUPS] =
                            e[j..j + E + 4 * GROUPS].try_into().unwrap();
                        let cw: &[f32; 4 * GROUPS] =
                            c[j + HB / 4..j + HB / 4 + 4 * GROUPS].try_into().unwrap();
                        let mut a: [F4; GROUPS] = std::array::from_fn(|g| F4::load(&cw[4 * g..]));
                        for t in 0..=HB / 2 {
                            let ht = F4::splat(h[2 * t]);
                            for (g, ag) in a.iter_mut().enumerate() {
                                *ag += ht * F4::load(&ew[4 * g + t..]);
                            }
                        }
                        for (g, ag) in a.iter().enumerate() {
                            ag.store(&mut f[j + 4 * g..]);
                        }
                    }
                };
                half(&self.er, &self.cr, &mut self.yr);
                half(&self.ei, &self.ci, &mut self.yi);
                self.phase = j0 + 2 * ny - m;
                for v in [&mut self.er, &mut self.ei, &mut self.cr, &mut self.ci] {
                    v.copy_within(ny..ny + E, 0);
                }
            }
            self.rot *= self.step_n;
            if m < TAB {
                // a short chunk: the next one starts at step^m, not step^TAB
                self.rot = Cf::new(p.0, p.1) * Cf::new(self.table.r[m], self.table.i[m]);
            }
            self.rot = self.rot / self.rot.abs();
            let (fr, fq) = if decimated {
                (&self.yr[..ny], &self.yi[..ny])
            } else {
                (&self.wr[..ny], &self.wi[..ny])
            };
            let (yr, yi) = match self.chan.as_mut() {
                Some(chan) if ny > 0 => {
                    chan.look(fr, fq);
                    chan.run(fr, fq)
                }
                _ => (fr, fq),
            };
            let d = &mut out[done..done + ny];
            if ny > 0 {
                let (lr, li) = (self.prev.re, self.prev.im);
                d[0] = atan2_bf(yi[0] * lr - yr[0] * li, yr[0] * lr + yi[0] * li, k);
                for i in 1..ny {
                    let re = yr[i] * yr[i - 1] + yi[i] * yi[i - 1];
                    let im = yi[i] * yr[i - 1] - yr[i] * yi[i - 1];
                    d[i] = atan2_bf(im, re, k);
                }
                self.prev = Cf::new(yr[ny - 1], yi[ny - 1]);
                if centre != 0.0 {
                    for v in d.iter_mut() {
                        *v += centre;
                    }
                }
            }
            done += ny;
        }
    }
}
