//! The discriminator's output kept for the last KLOOK + 1 samples, by absolute sample index (fpvDROID rings.h): what
//! the notch chain made of it, or with the comb filter the output as it is. The decoder draws each line a line or so
//! after it arrives, so everything that reads a line reads it from here.

use crate::cmath::Cf;

/// cnt floats (no more than the ring holds) into a ring of mask + 1, the first of them at index `at`.
fn ring_put(ring: &mut [f32], mask: usize, at: u64, src: &[f32]) {
    let i = at as usize & mask;
    let first = src.len().min(mask + 1 - i);
    ring[i..i + first].copy_from_slice(&src[..first]);
    ring[..src.len() - first].copy_from_slice(&src[first..]);
}

/// ... and as many out of it again, in one piece.
fn ring_get(ring: &[f32], mask: usize, at: u64, dst: &mut [f32]) {
    let i = at as usize & mask;
    let first = dst.len().min(mask + 1 - i);
    let cnt = dst.len();
    dst[..first].copy_from_slice(&ring[i..i + first]);
    dst[first..].copy_from_slice(&ring[..cnt - first]);
}

pub struct SampleRings {
    /// Samples the decoder has: [n - KLOOK - 1, n) are there to read.
    pub n: u64,
    /// Samples written so far (n <= w <= n + a piece).
    pub w: u64,
    /// The notch chain's brightness (MHz of discriminator output), or with the comb filter the output as it is.
    pub luma: Vec<f32>,
    /// The notch chain's colour at baseband (U/V before the burst rotation).
    pub chroma: Vec<Cf>,
}

impl SampleRings {
    /// How far back of n is read at most: 6.4 lines at 20 MS/s.
    pub const KLOOK: usize = 8191;
    /// Twice what is read back: nothing the filters write a piece ahead lands on a sample still to be read.
    pub const KSIZE: usize = 2 * (Self::KLOOK + 1);
    pub const MASK: usize = Self::KSIZE - 1;

    pub fn new() -> Self {
        SampleRings {
            n: 0,
            w: 0,
            luma: vec![0.0; Self::KSIZE],
            chroma: vec![Cf::default(); Self::KSIZE],
        }
    }
    /// The next samples as they are; w moves on by as many.
    pub fn put_raw(&mut self, d: &[f32]) {
        ring_put(&mut self.luma, Self::MASK, self.w, d);
        self.w += d.len() as u64;
    }
    /// dst.len() samples of `luma` from sample `from` on, in one piece.
    pub fn read(&self, from: i64, dst: &mut [f32]) {
        ring_get(&self.luma, Self::MASK, from as u64, dst);
    }
    #[inline(always)]
    pub fn luma_at(&self, i: i64) -> f32 {
        self.luma[i as usize & Self::MASK]
    }
    #[inline(always)]
    pub fn chroma_at(&self, i: i64) -> Cf {
        self.chroma[i as usize & Self::MASK]
    }
    /// Sample i has been written.
    pub fn written(&self, i: i64) -> bool {
        i < self.n as i64
    }
    /// Sample i has not been written over, nor will it be within the next `slack` samples.
    pub fn kept(&self, i: i64, slack: i64) -> bool {
        self.n as i64 - i <= Self::KLOOK as i64 - slack
    }
    /// Samples from..to are all there to read.
    pub fn has(&self, from: i64, to: i64, slack: i64) -> bool {
        self.written(to) && self.kept(from, slack)
    }
}

/// The sync path's samples (the decoder's 1 MHz low-pass and 3-point median), the last KMASK + 1 of them by absolute
/// index: for what looks at a line's sync once the line has ended.
pub struct SyncRing {
    pub v: Vec<f32>,
}

impl SyncRing {
    pub const KMASK: usize = 8191;
    pub fn new() -> Self {
        SyncRing {
            v: vec![0.0; Self::KMASK + 1],
        }
    }
    /// m (no more than the ring holds), the first being sample `at`
    pub fn put(&mut self, at: u64, m: &[f32]) {
        ring_put(&mut self.v, Self::KMASK, at, m);
    }
}

/// ... as the pulse tracking has them: it is behind what has been put, and has taken n. What it has not had yet is
/// not to be read.
#[derive(Clone, Copy)]
pub struct SyncSamples<'a> {
    pub ring: &'a SyncRing,
    pub n: u64,
}

impl SyncSamples<'_> {
    #[inline(always)]
    pub fn at(&self, i: i64) -> f32 {
        self.ring.v[i as usize & SyncRing::KMASK]
    }
    /// Sample i0 has not been written over.
    pub fn kept(&self, i0: i64) -> bool {
        i0 >= 0 && self.n as i64 - i0 <= SyncRing::KMASK as i64
    }
    /// Samples [i0, i1) are all there to read.
    pub fn has(&self, i0: i64, i1: i64) -> bool {
        self.kept(i0) && i1 <= self.n as i64
    }
}
