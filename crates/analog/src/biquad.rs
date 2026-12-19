//! Second-order filter sections (RBJ designs), one at a time (Biquad), and one section four samples a step
//! (FourAhead) (fpvDROID biquad.h). The C++'s side-by-side sections (BiquadN) go through each lane's arithmetic as
//! Biquad::run does, so here they are Biquads one after the other.

use crate::f4::F4;
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug)]
pub struct Biquad {
    pub b0: f32,
    pub b1: f32,
    pub b2: f32,
    pub a1: f32,
    pub a2: f32,
    pub z1: f32,
    pub z2: f32,
}

impl Default for Biquad {
    fn default() -> Self {
        Biquad {
            b0: 1.0,
            b1: 0.0,
            b2: 0.0,
            a1: 0.0,
            a2: 0.0,
            z1: 0.0,
            z2: 0.0,
        }
    }
}

impl Biquad {
    /// A low-pass.
    pub fn design(&mut self, fc: f64, fs: f64, q: f64) {
        let w = 2.0 * PI * fc / fs;
        let (c, s) = (w.cos(), w.sin());
        let al = s / (2.0 * q);
        let a0 = 1.0 + al;
        self.b0 = ((1.0 - c) / 2.0 / a0) as f32;
        self.b1 = ((1.0 - c) / a0) as f32;
        self.b2 = self.b0;
        self.a1 = (-2.0 * c / a0) as f32;
        self.a2 = ((1.0 - al) / a0) as f32;
    }
    pub fn lowpass(fc: f64, fs: f64, q: f64) -> Biquad {
        let mut b = Biquad::default();
        b.design(fc, fs, q);
        b
    }
    pub fn notch(&mut self, fc: f64, fs: f64, q: f64) {
        let w = 2.0 * PI * fc / fs;
        let c = w.cos();
        let al = w.sin() / (2.0 * q);
        let a0 = 1.0 + al;
        self.b0 = (1.0 / a0) as f32;
        self.b1 = (-2.0 * c / a0) as f32;
        self.b2 = self.b0;
        self.a1 = self.b1;
        self.a2 = ((1.0 - al) / a0) as f32;
    }
    #[inline(always)]
    pub fn run(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
}

/// Four Biquads side by side, one a lane (fpvDROID's BiquadN): each lane through exactly Biquad::run's arithmetic.
pub struct Biquad4 {
    b0: F4,
    b1: F4,
    b2: F4,
    a1: F4,
    a2: F4,
    z1: F4,
    z2: F4,
}

impl Biquad4 {
    pub fn of(q: [Biquad; 4]) -> Self {
        let f = |g: fn(&Biquad) -> f32| F4::new(q.map(|b| g(&b)));
        Biquad4 {
            b0: f(|b| b.b0),
            b1: f(|b| b.b1),
            b2: f(|b| b.b2),
            a1: f(|b| b.a1),
            a2: f(|b| b.a2),
            z1: f(|b| b.z1),
            z2: f(|b| b.z2),
        }
    }
    /// Lane i's state back into q.
    pub fn store(&self, i: usize, q: &mut Biquad) {
        q.z1 = self.z1.to_array()[i];
        q.z2 = self.z2.to_array()[i];
    }
    #[inline(always)]
    pub fn run(&mut self, x: F4) -> F4 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
}

/// A Biquad four samples a step: the four outputs and the state after them, straight from the state before them and
/// the four inputs (the section's own recursion written out over four samples, the factors found by running the
/// section itself in doubles). Only the state's step from one four to the next waits; the rest is vectors' work. Its
/// outputs are Biquad::run's to a few millionths, not to the last bit. The state is Biquad's own, so samples may go
/// through either way in turn.
#[derive(Clone, Copy, Debug, Default)]
pub struct FourAhead {
    /// lane k of hx[j]: input j's share of output k; hz[0], hz[1]: z1's and z2's
    hx: [[f32; 4]; 4],
    hz: [[f32; 4]; 2],
    /// the state after them, z1 in lane 0 and z2 in lane 1: input j's share ...
    sx: [[f32; 2]; 4],
    /// ... and sz[i][k]: the share of half i of the state before in half k of the state after
    sz: [[f32; 2]; 2],
}

impl FourAhead {
    pub fn design(&mut self, q: &Biquad) {
        // what the section makes of four inputs x from the state (z1, z2): y, and the state it is left in
        let four = |x: [f64; 4], mut z1: f64, mut z2: f64| -> ([f32; 4], [f32; 2]) {
            let mut y = [0f32; 4];
            for k in 0..4 {
                let yk = q.b0 as f64 * x[k] + z1;
                z1 = q.b1 as f64 * x[k] - q.a1 as f64 * yk + z2;
                z2 = q.b2 as f64 * x[k] - q.a2 as f64 * yk;
                y[k] = yk as f32;
            }
            (y, [z1 as f32, z2 as f32])
        };
        for j in 0..4 {
            let mut x = [0.0; 4];
            x[j] = 1.0;
            let (y, z) = four(x, 0.0, 0.0);
            self.hx[j] = y;
            self.sx[j] = z;
        }
        for i in 0..2 {
            let (y, z) = four([0.0; 4], (i == 0) as i32 as f64, (i == 1) as i32 as f64);
            self.sz[i] = z;
            self.hz[i] = y;
        }
    }

    /// The next x.len() samples of x into y, from q's state and on to it; x[0] is sample `at` of the stream. The
    /// fours are counted from the stream's first sample; what a piece has before its first four or behind its last
    /// goes a sample at a time.
    pub fn run(&self, q: &mut Biquad, x: &[f32], y: &mut [f32], at: u64) {
        let cnt = x.len();
        let head = cnt.min((at.wrapping_neg() & 3) as usize);
        let tail = (cnt - head) & 3;
        for k in 0..head {
            y[k] = q.run(x[k]);
        }
        self.fours(q, &x[head..cnt - tail], &mut y[head..cnt - tail]);
        for k in cnt - tail..cnt {
            y[k] = q.run(x[k]);
        }
    }

    fn fours(&self, q: &mut Biquad, x: &[f32], y: &mut [f32]) {
        let (h, s) = (&self.hx, &self.sx);
        let (a11, a12, a21, a22) = (self.sz[0][0], self.sz[0][1], self.sz[1][0], self.sz[1][1]);
        let (mut z1, mut z2) = (q.z1, q.z2);
        for (xs, ys) in x.chunks_exact(4).zip(y.chunks_exact_mut(4)) {
            for k in 0..4 {
                let ys_k =
                    (h[0][k] * xs[0] + h[1][k] * xs[1]) + (h[2][k] * xs[2] + h[3][k] * xs[3]);
                ys[k] = ys_k + (self.hz[0][k] * z1 + self.hz[1][k] * z2);
            }
            let zs = |k: usize| {
                (s[0][k] * xs[0] + s[1][k] * xs[1]) + (s[2][k] * xs[2] + s[3][k] * xs[3])
            };
            // (a * b + c: no fused multiply-add on x86-64 without -mfma, which the C++ is not built with)
            let n1 = a21 * z2 + (a11 * z1 + zs(0));
            let n2 = a22 * z2 + (a12 * z1 + zs(1));
            z1 = n1;
            z2 = n2;
        }
        q.z1 = z1;
        q.z2 = z2;
    }
}
