//! A fold of the lines, and the hsync in it (fpvDROID fold.h): the sync path's samples of many lines laid on top of
//! each other, a mean for each place along the line, in which the hsync stands out of the noise as in no one line.

use crate::cmath::{lround, max, min};

/// An hsync as a fold shows it.
#[derive(Clone, Copy, Debug)]
pub struct FoldPulse {
    /// its leading edge, in bins from the fold's first, to a fraction
    pub edge: f64,
    /// its level, and the back porch's
    pub tip: f32,
    pub blank: f32,
    /// how far it lies under what is before it and behind it
    pub depth: f32,
    /// the lowest stretch as long as a sync tip, of all the places looked at
    pub lowest: f32,
}

impl FoldPulse {
    /// Is it the lowest thing in all that was looked at? In a whole line the hsync is.
    pub fn lowest_there(&self) -> bool {
        self.tip <= self.lowest + 0.25 * self.depth
    }
}

#[derive(Default)]
pub struct Fold {
    /// each place's mean: whoever folds, writes these ...
    pub v: Vec<f32>,
    /// ... or its sum, of so many samples (empty: v holds the means)
    pub n: Vec<i32>,
    us: f64,
    step: i32,
    wraps: bool,
    o: usize,
    ps: Vec<f32>,
    front: [i32; 2],
    tip: [i32; 2],
    back: [i32; 2],
    e_half: i32,
    e_from: i32,
    e_to: i32,
    e_before: i32,
    e_low: i32,
    lead: i32,
    trail: i32,
}

const MIN_DEPTH: f32 = 0.02; // MHz

impl Fold {
    /// bins: how many places; fs: the sample rate; step: samples to a bin; wraps: the fold is a whole line, its last
    /// bin followed by its first.
    pub fn shape(&mut self, bins_n: usize, fs: f64, step: i32, wraps: bool) {
        self.us = 1e-6 * fs;
        self.step = step;
        self.wraps = wraps;
        self.v.clear();
        self.v.resize(bins_n, 0.0);
        self.n.clear();
        self.o = if wraps { bins_n } else { 0 };
        self.ps.clear();
        self.ps
            .resize((if wraps { 3 } else { 1 }) * bins_n + 1, 0.0);
        self.front = [self.bins(-0.9), self.bins(-0.3)];
        self.tip = [self.bins(0.8), self.bins(4.0)];
        self.back = [self.bins(5.6), self.bins(8.6)];
        self.e_half = max(1, self.bins(0.15));
        self.e_from = self.bins(-1.5);
        self.e_to = self.bins(1.0);
        self.e_before = self.bins(-0.7);
        self.e_low = self.bins(2.1);
        self.lead = -min(self.front[0], self.e_from + self.e_before);
        self.trail = max(self.back[1], self.e_to + max(2 * self.e_half, self.e_low));
    }

    /// So many microseconds, in bins
    pub fn bins(&self, us: f64) -> i32 {
        lround(us * self.us / self.step as f64) as i32
    }

    fn has(&self, a: i32, b: i32) -> bool {
        self.wraps || (a >= 0 && b <= self.v.len() as i32)
    }

    #[inline(always)]
    fn mean(&self, a: i32, b: i32) -> f32 {
        let o = self.o as isize;
        (self.ps[(o + b as isize) as usize] - self.ps[(o + a as isize) as usize]) / (b - a) as f32
    }

    /// The likeliest hsync that begins in bins [k0, k1], where there is one by its shape as deep as MIN_DEPTH.
    pub fn pulse(&mut self, mut k0: i32, mut k1: i32) -> Option<FoldPulse> {
        let kk = self.v.len();
        let laps = if self.wraps { 3 } else { 1 };
        if self.n.is_empty() {
            for k in 0..laps * kk {
                self.ps[k + 1] = self.ps[k] + self.v[k % kk];
            }
        } else {
            for k in 0..laps * kk {
                let j = k % kk;
                self.ps[k + 1] = self.ps[k] + self.v[j] / max(self.n[j], 1) as f32;
            }
        }
        if !self.wraps {
            k0 = max(k0, self.lead);
            k1 = min(k1, kk as i32 - self.trail);
        }
        let (mut best, mut lowest, mut tp, mut bk) = (0f32, 1e30f32, 0f32, 0f32);
        let mut e = -1;
        for k in k0..=k1 {
            let (r, t, b) = self.pulse_at(k);
            lowest = min(lowest, t);
            if r > best {
                best = r;
                e = k;
                tp = t;
                bk = b;
            }
        }
        if e < 0 || best < MIN_DEPTH {
            return None;
        }
        let edge = self.edge_of(e, tp, bk)?;
        Some(FoldPulse {
            edge,
            tip: tp,
            blank: bk,
            depth: best,
            lowest,
        })
    }

    /// How much like an hsync that begins at bin k the fold looks there: how far most of a sync tip lies under what
    /// is before it and behind it; with its level and the back porch's.
    fn pulse_at(&self, k: i32) -> (f32, f32, f32) {
        let front = self.mean(k + self.front[0], k + self.front[1]);
        let tip = self.mean(k + self.tip[0], k + self.tip[1]);
        let blank = self.mean(k + self.back[0], k + self.back[1]);
        (min(front, blank) - tip, tip, blank)
    }

    /// ... and where that hsync's leading edge is (bins, to a fraction): first the bin where the fold goes under half
    /// way between the two levels, then by area, twice.
    fn edge_of(&self, e: i32, tip: f32, blank: f32) -> Option<f64> {
        let mid = 0.5 * (tip + blank);
        let w = self.e_half;
        let mut c = e + self.e_from;
        let end = e + self.e_to;
        while c < end && !(self.mean(c, c + w) < mid && self.mean(c + w, c + 2 * w) < mid) {
            c += 1;
        }
        if c >= end {
            return None;
        }
        let mut edge = 0.0;
        for pass in 0..2 {
            let l0 = c + self.e_before;
            let l1 = c + self.e_to;
            let low = self.mean(l1, c + self.e_low);
            if blank - low < 0.5 * (blank - tip) {
                return None;
            }
            edge = l0 as f64
                + (self.mean(l0, l1) - low) as f64 / (blank - low) as f64 * (l1 - l0) as f64;
            let again = lround(edge) as i32;
            if again == c || (again - c).abs() > self.e_to {
                break;
            }
            if pass == 0 && !self.has(again + self.e_before, again + self.e_low) {
                return None;
            }
            c = again;
        }
        Some(edge)
    }
}
