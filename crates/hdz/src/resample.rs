//! Mixer and resampler: 40 MS/s int16 I, Q -> the band's 27 (or 17) MS/s complex with the HDZero carrier at 0 Hz.
//!
//! Only the 32-bit float arithmetic is ported: fpvDROID's 16-bit \"half\" path exists for phones with ARMv8.2 FP16.

use crate::band::{msps, Band};
use crate::complex::{Cd, Cf};
use crate::f4::F4;

/// cr[i] + i ci[i] = exp(i (a + b i)) for i < n (n >= 32): two sin / cos, the rest by multiplying, each value from the
/// one 32 before it (8 chains of 4 side by side: plain loops that vectorise). Re-seed within a few thousand values:
/// float rounding grows by 6e-8 a step.
pub fn ramp(cr: &mut [f32], ci: &mut [f32], n: usize, a: f64, b: f64) {
    let w = Cd::polar(1.0, b);
    let w2 = w * w;
    let w4 = w2 * w2;
    let w8 = w4 * w4;
    let w16 = w8 * w8;
    let mut r = Cd::polar(1.0, a);
    for l in 0..8 {
        cr[l] = r.re as f32;
        ci[l] = r.im as f32;
        r *= w;
    }
    let extend = |cr: &mut [f32], ci: &mut [f32], from: usize, to: usize, d: usize, s: Cd| {
        let (sr, si) = (s.re as f32, s.im as f32);
        for i in from..to {
            let (pr, pi) = (cr[i - d], ci[i - d]);
            cr[i] = pr * sr - pi * si;
            ci[i] = pr * si + pi * sr;
        }
    };
    extend(cr, ci, 8, 16, 8, w8);
    extend(cr, ci, 16, 32, 16, w16);
    // (in pieces of 32: each value from the one 32 before, so a piece reads only the last)
    let s = w16 * w16;
    let (sr, si) = (s.re as f32, s.im as f32);
    let mut i = 32;
    while i < n {
        let m = (n - i).min(32);
        let (pr, nr) = cr[i - 32..i + m].split_at_mut(32);
        let (pi, ni) = ci[i - 32..i + m].split_at_mut(32);
        for k in 0..m {
            nr[k] = pr[k] * sr - pi[k] * si;
            ni[k] = pr[k] * si + pi[k] * sr;
        }
        i += m;
    }
}

fn bessel_i0(x: f64) -> f64 {
    let (mut s, mut t) = (1.0, 1.0);
    for k in 1..40 {
        let q = x / (2 * k) as f64;
        t *= q * q;
        s += t;
    }
    s
}

/// The input's rate, MS/s; taps per polyphase branch.
pub const DOWN: i32 = 40;
pub const TAPS: usize = 24;
/// Inputs per oscillator table; it is rebuilt at multiples of it.
const BLOCK: usize = 4096;

pub struct Resampler {
    up: i32,
    /// up x TAPS, branch-major, oldest input first.
    h: Vec<f32>,
    osc_r: Vec<f32>,
    osc_i: Vec<f32>,
    /// The mixed input: TAPS - 1 of history, then up to BLOCK new.
    mix_r: Vec<f32>,
    mix_i: Vec<f32>,
    fill: usize,
    /// Next output: up x (index of its newest input) + its phase.
    t: i64,
    cycles_per_sample: f64,
    n: u64,
    sum_i: i32,
    sum_q: i32,
    mean_i: f64,
    mean_q: f64,
    dc_blocks: i32,
}

/// (xr, xi)[i] = (iq[i] - (di, dq)) * (cr, ci)[i], and the input's I and Q added to si, sq.
#[inline(always)]
fn mix(
    iq: &[i16],
    cr: &[f32],
    ci: &[f32],
    xr: &mut [f32],
    xi: &mut [f32],
    di: f32,
    dq: f32,
    si: &mut i32,
    sq: &mut i32,
) {
    let n = xr.len();
    let (iq, cr, ci, xi) = (&iq[..2 * n], &cr[..n], &ci[..n], &mut xi[..n]);
    let (mut sa, mut sb) = (0i32, 0i32);
    for i in 0..n {
        let (ia, ib) = (iq[2 * i] as i32, iq[2 * i + 1] as i32);
        sa += ia;
        sb += ib;
        let (a, b) = (ia as f32 - di, ib as f32 - dq);
        xr[i] = a * cr[i] - b * ci[i];
        xi[i] = a * ci[i] + b * cr[i];
    }
    *si += sa;
    *sq += sb;
}

/// The adapter's sample rate: the decoder's input.
pub const FS: f64 = 40e6;

impl Resampler {
    /// offset_hz: where the carrier sits in the input; the output has it at 0 Hz, at the band's rate.
    ///
    /// The filter: a Kaiser-windowed sinc at UP x 40 MS/s, cutoff 12.9 MHz (8.12 narrow), beta 4: at least 46 dB down
    /// from 15.25 MHz, where what would alias onto the occupied band starts; -1.3 dB at the outermost carrier, which
    /// the equalizer takes out with the channel. 24 taps for 40.
    pub fn new(offset_hz: f64, band: Band) -> Self {
        let up = msps(band);
        let len = up as usize * TAPS;
        let fs = FS * up as f64;
        let fc = (if band == Band::Narrow { 8.12e6 } else { 12.9e6 }) / fs;
        let beta = 4.0;
        let mid = (len - 1) as f64 / 2.0;
        let mut p = vec![0f64; len];
        let mut sum = 0.0;
        for (j, pj) in p.iter_mut().enumerate() {
            let t = j as f64 - mid;
            let r = t / mid;
            let s = if t == 0.0 {
                2.0 * fc
            } else {
                (2.0 * std::f64::consts::PI * fc * t).sin() / (std::f64::consts::PI * t)
            };
            *pj = s * bessel_i0(beta * (1.0 - r * r).max(0.0).sqrt()) / bessel_i0(beta);
            sum += *pj;
        }
        // branch ph, tap k = prototype[ph + up k], stored so tap k multiplies the input k samples before the newest,
        // reversed to the delay line's oldest-first order; gain up (zero stuffing); the int16 scale in the taps
        let mut h = vec![0f32; len];
        for ph in 0..up as usize {
            for k in 0..TAPS {
                h[ph * TAPS + (TAPS - 1 - k)] =
                    (p[ph + up as usize * k] * up as f64 / sum / 32768.0) as f32;
            }
        }
        Resampler {
            up,
            h,
            osc_r: vec![0.0; BLOCK],
            osc_i: vec![0.0; BLOCK],
            mix_r: vec![0.0; BLOCK + TAPS - 1],
            mix_i: vec![0.0; BLOCK + TAPS - 1],
            fill: TAPS - 1,
            t: up as i64 * (TAPS as i64 - 1),
            cycles_per_sample: -offset_hz / FS,
            n: 0,
            sum_i: 0,
            sum_q: 0,
            mean_i: 0.0,
            mean_q: 0.0,
            dc_blocks: 0,
        }
    }

    /// The most `process` writes for `pairs`.
    pub fn capacity(&self, pairs: usize) -> usize {
        pairs * self.up as usize / DOWN as usize + 2
    }

    /// Take the input's own offset out (the adapter's LO leak: the mean of each whole BLOCK of inputs, as a running
    /// mean of the last 64, off the blocks after it), shift by -offset_hz, scale by 1 / 32768, resample. `out` must
    /// hold capacity(pairs) values. State carries across calls: any chunking gives the same output. Returns the
    /// number of values written.
    pub fn process(&mut self, iq: &[i16], pairs: usize, out: &mut [Cf]) -> usize {
        if self.up == msps(Band::Narrow) {
            self.process_at::<17>(iq, pairs, out)
        } else {
            self.process_at::<27>(iq, pairs, out)
        }
    }

    fn process_at<const UP: i64>(
        &mut self,
        mut iq: &[i16],
        mut pairs: usize,
        out: &mut [Cf],
    ) -> usize {
        let mut n_out = 0;
        while pairs > 0 {
            // mix up to the next multiple of BLOCK (absolute), so any chunking gives the same numbers
            let at = (self.n % BLOCK as u64) as usize;
            let m = pairs.min(BLOCK - at).min(TAPS - 1 + BLOCK - self.fill);
            if at == 0 {
                // a BLOCK begins: the oscillator for its inputs, from the exact phase (it does not drift)
                let tau = 2.0 * std::f64::consts::PI;
                ramp(
                    &mut self.osc_r,
                    &mut self.osc_i,
                    BLOCK,
                    tau * (self.cycles_per_sample * self.n as f64 % 1.0),
                    tau * self.cycles_per_sample,
                );
                if self.n > 0 {
                    // and the mean of the one before into the offset
                    self.dc_blocks = (self.dc_blocks + 1).min(64);
                    let k = self.dc_blocks as f64;
                    self.mean_i += (self.sum_i as f64 / BLOCK as f64 - self.mean_i) / k;
                    self.mean_q += (self.sum_q as f64 / BLOCK as f64 - self.mean_q) / k;
                    self.sum_i = 0;
                    self.sum_q = 0;
                }
            }
            let f = self.fill;
            mix(
                iq,
                &self.osc_r[at..],
                &self.osc_i[at..],
                &mut self.mix_r[f..f + m],
                &mut self.mix_i[f..f + m],
                self.mean_i as f32,
                self.mean_q as f32,
                &mut self.sum_i,
                &mut self.sum_q,
            );
            self.fill += m;
            self.n += m as u64;
            iq = &iq[2 * m..];
            pairs -= m;
            // every output whose newest input has arrived: TAPS inputs ending there, through its polyphase branch. b:
            // its newest input, ph: its branch; the next output is DOWN / UP inputs and DOWN % UP branches on
            let fill = self.fill as i64;
            let (mut b, mut ph) = (self.t / UP, self.t % UP);
            let (hs, xr_all, xi_all) = (&self.h[..], &self.mix_r[..], &self.mix_i[..]);
            while b < fill {
                let h: &[f32; TAPS] = hs[ph as usize * TAPS..][..TAPS].try_into().unwrap();
                let s0 = (b - (TAPS as i64 - 1)) as usize;
                let xr: &[f32; TAPS] = xr_all[s0..][..TAPS].try_into().unwrap();
                let xi: &[f32; TAPS] = xi_all[s0..][..TAPS].try_into().unwrap();
                // four taps at a time into two sums each, as fpvDROID's vector code adds them
                let (mut re, mut im, mut re2, mut im2) =
                    (F4::default(), F4::default(), F4::default(), F4::default());
                for k in (0..TAPS).step_by(8) {
                    let (hk, hk2) = (F4::load(&h[k..]), F4::load(&h[k + 4..]));
                    re += hk * F4::load(&xr[k..]);
                    im += hk * F4::load(&xi[k..]);
                    re2 += hk2 * F4::load(&xr[k + 4..]);
                    im2 += hk2 * F4::load(&xi[k + 4..]);
                }
                out[n_out] = Cf::new((re + re2).sum(), (im + im2).sum());
                n_out += 1;
                b += (DOWN as i64) / UP;
                ph += (DOWN as i64) % UP;
                if ph >= UP {
                    ph -= UP;
                    b += 1;
                }
            }
            self.t = b * UP + ph;
            if self.fill == TAPS - 1 + BLOCK {
                // a BLOCK's inputs all mixed: its last TAPS - 1 kept as the next one's history
                self.mix_r.copy_within(BLOCK..BLOCK + TAPS - 1, 0);
                self.mix_i.copy_within(BLOCK..BLOCK + TAPS - 1, 0);
                self.t -= self.up as i64 * BLOCK as i64;
                self.fill = TAPS - 1;
            }
        }
        n_out
    }
}

/// Two-antenna input (the 8812BU's path A and path B): B delayed to line up with A.
#[derive(Default, Clone)]
pub struct AntennaPrep {
    held: [i16; 2 * AntennaPrep::SKEW],
}

impl AntennaPrep {
    /// Samples B leads A at 40 MS/s (wifi-sdr FINDINGS: 5.9).
    pub const SKEW: usize = 6;

    pub fn new() -> Self {
        Self::default()
    }

    /// In place, int16 I, Q pairs of antenna B. State carries across calls: any chunking gives the same output.
    pub fn process(&mut self, b: &mut [i16], pairs: usize) {
        const S: usize = 2 * AntennaPrep::SKEW;
        let b = &mut b[..2 * pairs];
        if pairs >= Self::SKEW {
            let mut tail = [0i16; S];
            tail.copy_from_slice(&b[2 * pairs - S..]);
            b.copy_within(0..2 * pairs - S, S);
            b[..S].copy_from_slice(&self.held);
            self.held = tail;
        } else {
            let n = 2 * pairs;
            let mut tail = [0i16; S];
            tail[..n].copy_from_slice(b);
            b.copy_from_slice(&self.held[..n]);
            self.held.copy_within(n.., 0);
            self.held[S - n..].copy_from_slice(&tail[..n]);
        }
    }

    /// The same for a chunk with room for SKEW pairs ahead of it: `buf[..2 * SKEW]` is the room, the chunk of
    /// `pairs` pairs follows. The pairs held go into the room and the chunk stays where it is. Returns where the
    /// delayed chunk begins in `buf` (0, or 2 * SKEW for a chunk shorter than SKEW pairs, moved as `process` moves
    /// it). For a bank at a time: `process` moves all of it.
    pub fn process_ahead(&mut self, buf: &mut [i16], pairs: usize) -> usize {
        const S: usize = 2 * AntennaPrep::SKEW;
        if pairs < Self::SKEW {
            self.process(&mut buf[S..], pairs);
            return S;
        }
        buf[..S].copy_from_slice(&self.held);
        self.held
            .copy_from_slice(&buf[S + 2 * (pairs - Self::SKEW)..S + 2 * pairs]);
        0
    }
}
