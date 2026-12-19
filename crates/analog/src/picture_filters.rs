//! The notch chain, the luma and colour paths a piece ahead of the pulse tracking for a line that is not combed, and
//! the sync path's low-pass (fpvDROID picture_filters.h). Every sample of discriminator output (MHz) goes through it
//! into the sample rings: brightness through a 3 MHz low-pass (two sections) and a notch at the subcarrier; colour
//! mixed down by a free-running oscillator at the nominal subcarrier, whose phase belongs to the absolute sample index
//! (burst and picture share it), then a 4th-order Butterworth low-pass at 1.2 MHz for each of U and V.
//!
//! The C++ steps the sections side by side in vector lanes, each a step behind the one before; each lane's arithmetic
//! is Biquad::run's on the same numbers in the same order, so here each sample goes down the chain in turn.

use crate::biquad::{Biquad, Biquad4, FourAhead};
use crate::burst_lock::Burst;
use crate::cmath::Cf;
use crate::f4::F4;
use crate::rings::SampleRings;
use crate::video_std::VideoStd;
use std::f64::consts::PI;

/// The sync path: its low-pass, and the last two samples it gave (a: the later), for the median.
#[derive(Clone, Copy, Debug)]
pub struct SyncPath {
    lp: Biquad,
    a: f32,
    b: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct PictureFilters {
    fs: f64,
    colour: bool,
    sync: SyncPath,
    lp_luma: Biquad,
    lp_luma2: Biquad,
    luma_notch: Biquad,
    cl_r1: Biquad,
    cl_r2: Biquad,
    cl_i1: Biquad,
    cl_i2: Biquad,
    lo: Cf,
    lo_step: Cf,
    sync_four: FourAhead,
}

/// The middle one of three by value: max(min(a, b), min(max(a, b), s)), each choice the one std::min / max makes.
#[inline(always)]
fn median3(a: f32, b: f32, s: f32) -> f32 {
    let lo = if b < a { b } else { a };
    let hi = if a < b { b } else { a };
    let t = if s < hi { s } else { hi };
    if lo < t {
        t
    } else {
        lo
    }
}

impl PictureFilters {
    /// The most samples run() takes at a time (the decoder's pieces).
    pub const PIECE: usize = 512;

    pub fn new(fs: f64, colour: bool) -> Self {
        let lp = Biquad::lowpass(1.0e6, fs, 0.7071);
        let mut four = FourAhead::default();
        four.design(&lp);
        PictureFilters {
            fs,
            colour,
            sync: SyncPath { lp, a: 0.0, b: 0.0 },
            lp_luma: Biquad::lowpass(3.0e6, fs, 0.54),
            lp_luma2: Biquad::lowpass(3.0e6, fs, 1.31),
            luma_notch: Biquad::default(),
            cl_r1: Biquad::lowpass(1.2e6, fs, 0.54),
            cl_i1: Biquad::lowpass(1.2e6, fs, 0.54),
            cl_r2: Biquad::lowpass(1.2e6, fs, 1.31),
            cl_i2: Biquad::lowpass(1.2e6, fs, 1.31),
            lo: Cf::new(1.0, 0.0),
            lo_step: Cf::new(1.0, 0.0),
            sync_four: four,
        }
    }

    pub fn set_std(&mut self, s: &VideoStd) {
        let a = 2.0 * PI * s.fsc / self.fs;
        self.lo_step = Cf::new(a.cos() as f32, a.sin() as f32);
        // the subcarrier out of the picture (also the B/W herringbone)
        self.luma_notch.notch(s.fsc, self.fs, 1.5);
    }

    /// The sync path as it stands, to be put back after samples have gone through again for the rings alone.
    pub fn sync_path(&self) -> SyncPath {
        self.sync
    }
    pub fn set_sync_path(&mut self, p: SyncPath) {
        self.sync = p;
    }

    /// The chroma filter delay minus the luma filter delay, samples (aligned by hand: 0.21 us).
    pub fn cdel(&self) -> f64 {
        0.21e-6 * self.fs
    }

    /// The next d.len() (<= PIECE) samples into the rings (R.w moves on by as many): through the notch chain, or with
    /// raw (the comb filter) as they are. And the sync path's value of each into sync: a 1 MHz low-pass, then the
    /// middle one of the last three. Without rings, raw samples are not put there; R.w moves on all the same.
    pub fn run(
        &mut self,
        r: &mut SampleRings,
        d: &[f32],
        sync: &mut [f32],
        raw: bool,
        rings: bool,
    ) {
        let cnt = d.len();
        let mut lp = [0f32; Self::PIECE + 2];
        lp[0] = self.sync.b;
        lp[1] = self.sync.a;
        if raw {
            let mut ls = self.sync.lp;
            self.sync_four.run(&mut ls, d, &mut lp[2..2 + cnt], r.w);
            self.sync.lp = ls;
            if rings {
                r.put_raw(d);
            } else {
                r.w += cnt as u64;
            }
        } else {
            self.notch(r, d, &mut lp[2..2 + cnt]);
        }
        for k in 0..cnt {
            sync[k] = median3(lp[k + 1], lp[k], lp[k + 2]);
        }
        self.sync.b = lp[cnt];
        self.sync.a = lp[cnt + 1];
    }

    /// The samples through the notch chain into the rings, and the sync path's low-pass of each into lp. The first
    /// sections of luma, U and V and the sync path's low-pass (all fed the sample, or its colour) go side by side in
    /// one vector, the second sections in another, the notch on its own: each lane through Biquad::run's arithmetic.
    fn notch(&mut self, r: &mut SampleRings, d: &[f32], lp: &mut [f32]) {
        let mask = SampleRings::MASK;
        let mut idx = r.w;
        let col = self.colour;
        let step = self.lo_step;
        let mut osc = self.lo;
        // (without colour its filters are fed zeros and not stored: they stay as they were)
        let mut a = Biquad4::of([self.lp_luma, self.cl_r1, self.cl_i1, self.sync.lp]);
        let mut b = Biquad4::of([self.lp_luma2, self.cl_r2, self.cl_i2, Biquad::default()]);
        let mut notch = self.luma_notch;
        for (k, &x) in d.iter().enumerate() {
            let at = idx as usize & mask;
            let mut c = Cf::default();
            if col {
                c = osc.conj() * x;
                osc *= step;
                // (the oscillator back to length 1 at every 4096th sample of the stream)
                if idx & 4095 == 0 {
                    osc = osc / osc.abs();
                }
            }
            let ya = a.run(F4::new([x, c.re, c.im, x]));
            let yb = b.run(ya).to_array();
            r.luma[at] = notch.run(yb[0]);
            if col {
                r.chroma[at] = Cf::new(yb[1], yb[2]);
            }
            lp[k] = ya.to_array()[3];
            idx += 1;
        }
        r.w = idx;
        self.luma_notch = notch;
        a.store(0, &mut self.lp_luma);
        a.store(3, &mut self.sync.lp);
        b.store(0, &mut self.lp_luma2);
        if col {
            a.store(1, &mut self.cl_r1);
            a.store(2, &mut self.cl_i1);
            b.store(1, &mut self.cl_r2);
            b.store(2, &mut self.cl_i2);
            self.lo = osc;
        }
    }

    /// The burst of the line that began at ls, out of the colour ring (6.0 to 7.8 us after the hsync edge: the
    /// chroma filter delays it ~0.35 us). None when it is not in the rings.
    pub fn burst(&self, r: &SampleRings, ls: f64) -> Option<Burst> {
        let us = 1e-6 * self.fs;
        let i0 = (ls + 6.0 * us) as i64;
        let i1 = (ls + 7.8 * us) as i64;
        if !r.has(i0, i1, 0) {
            return None;
        }
        let mut b = Cf::default();
        for i in i0..i1 {
            b += r.chroma_at(i);
        }
        b = b / (i1 - i0) as f32;
        let mut nv = 0f32;
        for i in i0..i1 {
            nv += (r.chroma_at(i) - b).norm();
        }
        Some(Burst {
            mean: b,
            noise: nv / (i1 - i0) as f32,
        })
    }
}
