//! Where an analog carrier goes, as its spectrum shows it (fpvDROID carrier_span.h), for the channel filter's width:
//! a weak signal's levels are pulled towards the middle of the band, but the spectrum shows the sync tip where it is.
//! Stretches of N samples (Hann), one every EVERY, WINDOWS of them summed; from the strongest bin outwards, the last
//! bin over the noise on that side, then the strongest within PEAK_MHZ back in from it.

use crate::cmath::{max, min};
use dsp::Cf;
use std::f64::consts::PI;

/// The chip's DC filter digs a notch this wide either side of a retune's centre: left out of what is measured there.
pub const DC_NOTCH_HZ: f64 = 0.75e6;

/// A forward radix-2 FFT of one size, its bit-reversed order and twiddles worked out once (fpvDROID spectrum.h Fft).
pub struct Fft {
    n: usize,
    rev: Vec<usize>,
    tw: Vec<Cf>,
}

impl Fft {
    pub fn new(n: usize) -> Self {
        let mut rev = vec![0usize; n];
        let mut j = 0usize;
        for r in rev.iter_mut() {
            *r = j;
            let mut bit = n >> 1;
            while j & bit != 0 {
                j ^= bit;
                bit >>= 1;
            }
            j ^= bit;
        }
        let mut tw = vec![Cf::default(); max(1, n - 1)];
        let mut h = 1;
        while h < n {
            for k in 0..h {
                let a = -PI * k as f64 / h as f64;
                tw[h - 1 + k] = Cf::new(a.cos() as f32, a.sin() as f32);
            }
            h <<= 1;
        }
        Fft { n, rev, tw }
    }

    fn butterflies(&self, x: &mut [Cf]) {
        let n = self.n;
        let mut i = 0;
        while i + 1 < n {
            let (u, v) = (x[i], x[i + 1]);
            x[i] = u + v;
            x[i + 1] = u - v;
            i += 2;
        }
        let mut h = 2;
        while h < n {
            let w = &self.tw[h - 1..];
            let mut i = 0;
            while i < n {
                for k in 0..h {
                    let u = x[i + k];
                    let v = x[i + k + h] * w[k];
                    x[i + k] = u + v;
                    x[i + k + h] = u - v;
                }
                i += 2 * h;
            }
            h <<= 1;
        }
    }

    /// out = the FFT of inp[i] * win[i]
    pub fn run(&self, inp: &[Cf], win: &[f32], out: &mut [Cf]) {
        for i in 0..self.n {
            out[self.rev[i]] = inp[i] * win[i];
        }
        self.butterflies(out);
    }
}

/// The Hann window of n points (periodic).
pub fn hann(n: usize) -> Vec<f32> {
    (0..n)
        .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
        .collect()
}

/// Where the carrier goes, MHz of discriminator output (the stream's frame): lo > hi: no carrier stands out.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Span {
    pub lo: f32,
    pub hi: f32,
}

impl Default for Span {
    fn default() -> Self {
        Span { lo: 1.0, hi: 0.0 }
    }
}

impl Span {
    pub fn found(&self) -> bool {
        self.lo <= self.hi
    }
}

const N: usize = 128;
const EVERY: i32 = 8192;
const WINDOWS: i32 = 256;
const MIN_BINS: usize = 8;
const OVER: f64 = 0.5;
const FOUND: f64 = 1.0;
const REL: f64 = 0.03;
const NOISE_SHARE: f64 = 0.2;
const GAP_MHZ: f64 = 2.0;
const PEAK_MHZ: f64 = 0.75;

pub struct CarrierSpan {
    fs: f64,
    fs_in: f64,
    shift_mhz: f64,
    dc: f32,
    fft: Fft,
    win: Vec<f32>,
    pow: [f64; N],
    windows: i32,
    fill: usize,
    skip: i32,
    buf: [Cf; N],
    bins: [Cf; N],
    span: Span,
}

/// The k-th smallest of v (std::nth_element's value).
fn nth(v: &mut [f32], k: usize) -> f32 {
    *v.select_nth_unstable_by(k, |a, b| a.total_cmp(b)).1
}

impl CarrierSpan {
    /// fs: the rate of the stream looked at; fs_in: its rate as it came; shift_hz: how far its own 0 Hz lies under
    /// the carrier.
    pub fn new(fs: f64, fs_in: f64, shift_hz: f64) -> Self {
        let shift_mhz = shift_hz / 1e6;
        CarrierSpan {
            fs,
            fs_in,
            shift_mhz,
            dc: (-shift_mhz) as f32,
            fft: Fft::new(N),
            win: hann(N),
            pow: [0.0; N],
            windows: 0,
            fill: 0,
            skip: 0,
            buf: [Cf::default(); N],
            bins: [Cf::default(); N],
            span: Span::default(),
        }
    }

    pub fn restart(&mut self) {
        self.pow = [0.0; N];
        self.windows = 0;
        self.fill = 0;
    }

    pub fn span(&self) -> Span {
        self.span
    }
    /// Where the adapter's DC is, MHz of discriminator output.
    pub fn dc(&self) -> f32 {
        self.dc
    }

    /// A chunk of the mixed samples, the mixer's middle `centre` MHz above the carrier.
    pub fn look(&mut self, r: &[f32], q: &[f32], centre: f32) {
        let n = r.len();
        let mut i = 0;
        while i < n {
            if self.skip > 0 {
                let s = min(self.skip as usize, n - i);
                self.skip -= s as i32;
                i += s;
                continue;
            }
            let t = min(N - self.fill, n - i);
            for j in 0..t {
                self.buf[self.fill + j] = Cf::new(r[i + j], q[i + j]);
            }
            self.fill += t;
            i += t;
            if self.fill < N {
                continue;
            }
            self.fill = 0;
            self.skip = EVERY - N as i32;
            self.fft.run(&self.buf, &self.win, &mut self.bins);
            for k in 0..N {
                self.pow[k] += self.bins[k].norm() as f64;
            }
            self.windows += 1;
            if self.windows == WINDOWS {
                self.read(centre);
            }
        }
    }

    fn read(&mut self, centre: f32) {
        let step = self.fs / N as f64 / 1e6;
        let mut f = [0f32; N];
        let mut p = [0f32; N];
        let mut e = [0f32; N];
        let mut m = 0usize;
        for j in 0..N {
            let fm = (j as f64 - (N / 2) as f64) * step;
            let own = fm + self.shift_mhz + centre as f64;
            if own.abs() <= DC_NOTCH_HZ / 1e6
                || own.abs() >= 0.4e-6 * self.fs_in
                || fm.abs() >= 0.4e-6 * self.fs
            {
                continue;
            }
            f[m] = (fm + centre as f64) as f32;
            p[m] = self.pow[(j + N / 2) % N] as f32;
            m += 1;
        }
        self.pow = [0.0; N];
        self.windows = 0;
        let mut sp = Span::default();
        if m >= MIN_BINS {
            let noise_among = |from: usize, to: usize| {
                let mut s = [0f32; N];
                s[..to - from].copy_from_slice(&p[from..to]);
                let at = (NOISE_SHARE * (to - from) as f64) as usize;
                max(nth(&mut s[..to - from], at), 1e-30)
            };
            for (i, ei) in e[..m].iter_mut().enumerate() {
                // the median of the bins within two of it
                let near = &p[i.saturating_sub(2)..=min(m - 1, i + 2)];
                let mut w = [0f32; 5];
                w[..near.len()].copy_from_slice(near);
                *ei = nth(&mut w[..near.len()], near.len() / 2);
            }
            let mut b = 0;
            for i in 1..m {
                if e[i] > e[b] {
                    b = i;
                }
            }
            let noise = noise_among(0, m);
            let top = e[b] / noise - 1.0;
            if top as f64 >= FOUND {
                let over = max(OVER as f32, REL as f32 * top);
                let end = |d: i64| -> f32 {
                    let own_noise = if d < 0 {
                        b >= MIN_BINS
                    } else {
                        m - b > MIN_BINS
                    };
                    let side = max(
                        noise,
                        if own_noise {
                            if d < 0 {
                                noise_among(0, b)
                            } else {
                                noise_among(b + 1, m)
                            }
                        } else {
                            noise
                        },
                    );
                    let mut last = b as i64;
                    let mut gap = 0f64;
                    let mut i = b as i64 + d;
                    while i >= 0 && i < m as i64 {
                        if e[i as usize] / side - 1.0 >= over {
                            last = i;
                            gap = 0.0;
                        } else {
                            gap += step;
                            if gap > GAP_MHZ {
                                break;
                            }
                        }
                        i += d;
                    }
                    let mut peak = last;
                    let mut i = last - d;
                    while (i - b as i64) * d >= 0
                        && (f[i as usize] - f[last as usize]).abs() as f64 <= PEAK_MHZ
                    {
                        if e[i as usize] > e[peak as usize] {
                            peak = i;
                        }
                        i -= d;
                    }
                    f[peak as usize]
                };
                sp = Span {
                    lo: end(-1),
                    hi: end(1),
                };
            }
        }
        self.span = sp;
    }
}
