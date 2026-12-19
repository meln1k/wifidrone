//! The cyclic prefix: where in the symbol period the samples agree with those a FFT length later (ofdm.cp_start).

use crate::complex::Cd;
use crate::tables::{CP, T};
use dsp::Cf;

/// (fr, fi)[i] += x[i] conj(y[i]); returns the sum of |x[i]|^2.
#[inline(always)]
pub(super) fn corr_add(x: &[Cf], y: &[Cf], fr: &mut [f32], fi: &mut [f32]) -> f32 {
    let n = x.len();
    let (y, fr, fi) = (&y[..n], &mut fr[..n], &mut fi[..n]);
    let mut pw = 0f32;
    for i in 0..n {
        let (xr, xi, yr, yi) = (x[i].re, x[i].im, y[i].re, y[i].im);
        fr[i] += xr * yr + xi * yi;
        fi[i] += xi * yr - xr * yi;
        pw += xr * xr + xi * xi;
    }
    pw
}

/// cp_start's sums over `syms` symbols of samples from `at` on (None: not taken yet).
#[derive(Clone)]
pub(super) struct PrefixSums {
    pub re: Box<[f32; T]>,
    pub im: Box<[f32; T]>,
    pub power: f64,
    pub syms: i32,
    pub at: Option<u64>,
}

impl PrefixSums {
    pub fn new() -> Self {
        PrefixSums {
            re: Box::new([0.0; T]),
            im: Box::new([0.0; T]),
            power: 0.0,
            syms: 0,
            at: None,
        }
    }
    pub fn add(&mut self, next: &PrefixSums) {
        for n in 0..T {
            self.re[n] += next.re[n];
            self.im[n] += next.im[n];
        }
        self.power += next.power;
        self.syms += next.syms;
    }
    /// The place in the period from which the CP places agree best (and their sum). None when that is under `line` of
    /// the samples' power.
    pub fn search(&self, line: f64) -> Option<(usize, Cd)> {
        let p = self.power / (self.syms as f64 * T as f64);
        let f: Vec<Cd> = (0..T)
            .map(|n| Cd::new(self.re[n] as f64, self.im[n] as f64))
            .collect();
        let mut w = Cd::default();
        let (mut best_w, mut best_i) = (Cd::default(), 0);
        let n2 = |z: Cd| z.re * z.re + z.im * z.im;
        for &fm in &f[..CP] {
            w += fm;
        }
        for i in 0..T {
            if n2(w) > n2(best_w) {
                best_w = w;
                best_i = i;
            }
            w += f[(i + CP) % T] - f[i];
        }
        (n2(best_w).sqrt() >= line * (CP as f64 * self.syms as f64 * p + 1e-30))
            .then_some((best_i, best_w))
    }
}
