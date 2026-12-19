//! The notch chain, the luma and colour paths a piece ahead of the pulse tracking for a line that is not combed, and
//! the sync path's low-pass (fpvDROID picture_filters.h). Every sample of discriminator output (MHz) goes through it
//! into the sample rings: brightness through a 3 MHz low-pass (two sections) and a notch at the subcarrier; colour
//! mixed down by a free-running oscillator at the nominal subcarrier, whose phase belongs to the absolute sample index
//! (burst and picture share it), then a 4th-order Butterworth low-pass at 1.2 MHz for each of U and V.
//!
//! The first sections a sample goes through (brightness, colour I and Q, the sync path's low-pass) step side by side
//! in the lanes of one F4 (Biquad4), and the second ones likewise, as in the C++; each lane's arithmetic is
//! Biquad::run's, on the same numbers in the same order. With the comb filter the samples go into the rings as they
//! are, and only the sync path's low-pass runs, four samples a step (FourAhead).

use crate::biquad::{Biquad, Biquad4, FourAhead};
use crate::burst_lock::Burst;
use crate::rings::SampleRings;
use crate::video_std::VideoStd;
use dsp::Cf;
use dsp::F4;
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::biquad::{Biquad, FourAhead};

    /// With the comb filter the sync path's low-pass goes four samples a step (FourAhead): the same filter in another
    /// order of arithmetic. Its outputs are the section's own, a sample at a time, to 5 millionths of a MHz at 20 MS/s
    /// (22 at 40 MS/s), with a state the section's own steps go on from; and through PictureFilters the sync path is
    /// that low-pass and the middle one of three, the same to the last bit however the samples are cut into pieces
    /// where a four ends, and as near as that cut anywhere. (fpvDROID decoder_tests.cpp,
    /// the_sync_path_four_samples_a_step)
    #[test]
    fn the_sync_path_four_samples_a_step() {
        // discriminator output as the sync path has it: a level, a pulse every so often, noise as large as both (MHz)
        let mut seed = 12345u32;
        let d: Vec<f32> = (0..200000)
            .map(|i| {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (if i % 1271 < 94 { -3.3f32 } else { -1.2 })
                    + 5.0 * ((seed >> 8) as f32 / 16777216.0 - 0.5)
            })
            .collect();
        const NEAR: f32 = 2e-5;
        const NEAR_ANY_RATE: f32 = 1e-4;
        for fs in [10e6, 20e6, 40e6] {
            let mut one = Biquad::lowpass(1.0e6, fs, 0.7071);
            let mut four = one;
            let mut ahead = FourAhead::default();
            ahead.design(&one);
            let y1: Vec<f32> = d.iter().map(|&x| one.run(x)).collect();
            let mut y4 = vec![0f32; d.len()];
            // (in pieces of every length from 1 to 511: the samples before a piece's first four and behind its last
            // go through the section's own steps)
            let (mut at, mut piece) = (0, 1);
            while at < d.len() {
                let n = piece.min(d.len() - at);
                ahead.run(&mut four, &d[at..at + n], &mut y4[at..at + n], at as u64);
                at += piece;
                piece = piece % 511 + 1;
            }
            let worst = y1
                .iter()
                .zip(&y4)
                .map(|(a, b)| (a - b).abs())
                .fold(0f32, f32::max);
            eprintln!(
                "  {:.0} MS/s: four samples a step, {worst:.2e} MHz from one at a time at most",
                fs / 1e6
            );
            assert!(worst < if fs == 20e6 { NEAR } else { NEAR_ANY_RATE });
        }
        // through the filters, raw: in pieces of 512, of 300 (a four ends where each does) and of 301
        let sync_of = |piece: usize| {
            let mut f = PictureFilters::new(20e6, true);
            let mut r = SampleRings::new();
            let mut m = vec![0f32; d.len()];
            for (x, y) in d.chunks(piece).zip(m.chunks_mut(piece)) {
                f.run(&mut r, x, y, true, true);
            }
            m
        };
        let (m512, m300, m301) = (sync_of(512), sync_of(300), sync_of(301));
        assert!(m512 == m300);
        let mut lp = Biquad::lowpass(1.0e6, 20e6, 0.7071);
        let (mut a, mut b, mut worst, mut worst301) = (0f32, 0f32, 0f32, 0f32); // the last two of the low-pass
        for i in 0..d.len() {
            let y = lp.run(d[i]);
            let mid = a.min(b).max(a.max(b).min(y));
            (b, a) = (a, y);
            worst = worst.max((m512[i] - mid).abs());
            worst301 = worst301.max((m301[i] - mid).abs());
        }
        eprintln!(
            "  the sync path with the comb filter: {worst:.2e} MHz from a sample at a time at most (pieces of 301: \
             {worst301:.2e})"
        );
        assert!(worst < NEAR && worst301 < NEAR);
    }
}
