//! How sure the front end is of each picture cell it gives (`FrontEnd::set_doubt`), for `blocks::Hide`.
//!
//! A cell's byte has its four stream bits in the low half (`CELL_BITS`) and above them its doubts: `SIGN_DOUBT` when
//! its less sure sign bit's log-likelihood ratio is under `DOUBT_T` (a chance of being wrong over 1 in 21),
//! `LEVEL_DOUBT` the same of its less sure level bit; `SIGN_DOUBT_CARRIER` and `LEVEL_DOUBT_CARRIER` the same two
//! with the cell's own carrier's noise counted, where that carrier runs clearly worse than its symbols (those at the
//! adapter's own centre stay 6 to 9 dB noisier). `Hide` takes the carrier's doubts for a colour block kept by itself
//! only: a block kept on them would be kept again and again.

use crate::carriers::N_BAND as NB;
use crate::complex::Cf;

pub const CELL_BITS: u8 = 0x0f;
pub const SIGN_DOUBT: u8 = 0x10;
pub const LEVEL_DOUBT: u8 = 0x20;
pub const SIGN_DOUBT_CARRIER: u8 = 0x40;
pub const LEVEL_DOUBT_CARRIER: u8 = 0x80;
pub const DOUBT_T: f32 = 3.0;
/// Every so many picture symbols a carrier's noise is measured (odd: every pilot phase's cells are counted).
pub const CARRIER_EVERY: u32 = 9;
pub const CARRIER_RATE: f32 = 1.0 / 64.0;
pub const CARRIER_WORSE: f32 = 1.5;

/// The doubts of n cells of a picture symbol, added over their stream bits. z: their equalized points (re, im pairs)
/// from the lowest carrier up, but for the scale k; c: their stream bits from the highest carrier down (z's first
/// cell's at c[n - 1]). u: a / 2 s2, from the symbol's error. No branches: vectorises.
pub fn add_doubts(z: &[Cf], n: usize, k: f32, u: f32, c: &mut [u8]) {
    let (ks, kl) = (4.0 * u, 2.0 * u);
    let z = &z[..n];
    let c = &mut c[..n];
    for i in 0..n {
        let ar = (z[i].re * k).abs();
        let ai = (z[i].im * k).abs();
        let s = ar.min(ai) * ks < DOUBT_T; // the less sure sign bit's t ...
        let l = (ar - 0.67).abs().min((ai - 0.67).abs()) * kl < DOUBT_T; // ... and level bit's
        let f = ((s as u8) * SIGN_DOUBT) | ((l as u8) * LEVEL_DOUBT);
        c[n - 1 - i] |= f | (f << 2); // (the carrier's are where the symbol's are)
    }
}

const HALF: usize = NB / 2;

/// The running mean of each carrier's squared error to the nearest point over the symbol's mean (inv_mean: 1 over
/// it), towards this picture symbol's where the carrier has a cell. No branches.
fn measure(z: &[Cf], scale: &[f32; 2], cell: &[u8], inv_mean: f32, rel: &mut [f32]) {
    #[allow(clippy::needless_range_loop)] // several arrays in step, as the C++ has it
    for half in 0..2 {
        let k = scale[half];
        let (a, b) = if half == 1 { (HALF, NB) } else { (0, HALF) };
        for i in a..b {
            let ar = (z[i].re * k).abs();
            let ai = (z[i].im * k).abs();
            let er = ar - if ar > 0.67 { 0.894 } else { 0.447 };
            let ei = ai - if ai > 0.67 { 0.894 } else { 0.447 };
            rel[i] += if cell[i] != 0 {
                CARRIER_RATE * ((er * er + ei * ei) * inv_mean - rel[i])
            } else {
                0.0
            };
        }
    }
}

/// Each carrier's own noise against its symbols', and the carrier's doubts of the cells of those that run worse.
#[derive(Default)]
pub struct CarrierNoise {
    err: Vec<f32>,
    worse: Vec<u16>,
    worse_w: Vec<f32>,
    tick: u32,
}

impl CarrierNoise {
    /// After `add_doubts`, of a picture symbol's band (NB carriers): z the whole band, its centre carrier and those
    /// above it on scale[1]; cell: 1 for each carrier with a cell in the symbol's pilot phase; inv_mean: 1 over the
    /// symbol's squared error a cell. Every `CARRIER_EVERY`-th symbol it measures, the rest only add.
    pub fn add_doubts(
        &mut self,
        z: &[Cf],
        scale: &[f32; 2],
        cell: &[u8],
        inv_mean: f32,
        u: f32,
        c: &mut [u8],
    ) {
        let t = self.tick;
        self.tick = self.tick.wrapping_add(1);
        if t.is_multiple_of(CARRIER_EVERY) {
            if self.err.is_empty() {
                self.err = vec![1.0; NB];
                self.worse.reserve(NB);
                self.worse_w.reserve(NB);
            }
            measure(z, scale, cell, inv_mean, &mut self.err);
            self.worse.clear();
            self.worse_w.clear();
            for i in 0..NB {
                if self.err[i] > CARRIER_WORSE {
                    self.worse.push(i as u16);
                    self.worse_w.push(1.0 / self.err[i]);
                }
            }
        }
        for (n, &i) in self.worse.iter().enumerate() {
            let i = i as usize;
            let k = scale[(i >= HALF) as usize];
            let ar = (z[i].re * k).abs();
            let ai = (z[i].im * k).abs();
            let w = self.worse_w[n];
            let s = ar.min(ai) * (4.0 * u) * w < DOUBT_T;
            let l = (ar - 0.67).abs().min((ai - 0.67).abs()) * (2.0 * u) * w < DOUBT_T;
            c[NB - 1 - i] |= ((s as u8) * SIGN_DOUBT_CARRIER) | ((l as u8) * LEVEL_DOUBT_CARRIER);
        }
    }
}
