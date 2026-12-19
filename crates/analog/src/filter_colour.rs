//! The colour through the channel filter, evened out (fpvDROID filter_colour.h). The filter is a narrow low-pass
//! round the middle of the signal's swing, and a colour's two sidebands, a subcarrier either side of the carrier at
//! the picture's brightness, lie on its slopes by how bright the picture is there: the discriminator gives back
//! G(f) = (H(f + fsc) + H(f - fsc)) / (2 H(f)) of a colour f MHz from the filter's middle. The decoder sizes the
//! colour by the burst, which rides at blanking, so the colour drawn is multiplied by gain(its brightness) /
//! gain(blanking), gain being 1 / G: a table, made again when the filter's width changes.

use crate::channel_filter::{taps, Shape, HISTORY};
use crate::cmath::clamp;
use crate::video_std::VideoStd;
use std::f64::consts::PI;

const N: usize = 256;
/// table entries a MHz: it reaches 6.4 MHz from the filter's middle
const PER_MHZ: f32 = 40.0;
const MOST: f64 = 8.0;
/// Where the filter lets less than this of the carrier itself through, the gain stays what it was.
const LEAST_CARRIER: f64 = 0.1;

pub struct FilterColour {
    fs: f64,
    fsc: f64,
    filter: Shape,
    gain: [f32; N],
}

impl FilterColour {
    /// Pixels whose colour is sized together, by their mean brightness.
    pub const STRETCH: usize = 16;

    /// fs: the sample rate where the channel filter sits
    pub fn new(fs: f64) -> Self {
        FilterColour {
            fs,
            fsc: 0.0,
            filter: Shape::default(),
            gain: [1.0; N],
        }
    }

    /// The standard: its subcarrier.
    pub fn set_std(&mut self, s: &VideoStd) {
        if s.fsc == self.fsc {
            return;
        }
        self.fsc = s.fsc;
        self.make();
    }

    /// The filter that the samples now coming went through (width 0: none).
    pub fn set_filter(&mut self, filter: Shape) {
        let reshaped = filter.width != self.filter.width;
        self.filter = filter;
        if reshaped {
            self.make();
        }
    }

    /// There is a filter in: the colour has something to be evened out for.
    pub fn on(&self) -> bool {
        self.filter.width > 0.0
    }

    /// 1 / G for a colour on a carrier at `mhz`.
    #[inline]
    pub fn gain(&self, mhz: f32) -> f32 {
        let x = (mhz - self.filter.centre).abs() * PER_MHZ;
        self.gain[if x < (N - 1) as f32 {
            x as usize
        } else {
            N - 1
        }]
    }

    fn make(&mut self) {
        if self.filter.width <= 0.0 {
            return;
        }
        let h = taps(self.filter.width, self.fs);
        let fs = self.fs;
        let resp = |mhz: f64| {
            const D: usize = HISTORY / 2;
            let w = 2.0 * PI * mhz * 1e6 / fs;
            let mut acc = h[D] as f64;
            for (t, &ht) in h.iter().enumerate().take(D) {
                acc += 2.0 * ht as f64 * (w * (D - t) as f64).cos();
            }
            acc
        };
        let sc = self.fsc * 1e-6;
        let mut gain = 1f32;
        for i in 0..N {
            let f = (i as f64 + 0.5) / PER_MHZ as f64;
            let carrier = resp(f);
            if carrier >= LEAST_CARRIER {
                let g = (resp(f + sc) + resp(f - sc)) / (2.0 * carrier);
                gain = (1.0 / clamp(g, 1.0 / MOST, MOST)) as f32;
            }
            self.gain[i] = gain;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::channel_filter::{channel_filter, ChannelRun, Sync};
    use crate::video_std::{NTSC, PAL};

    const FS: f64 = 20e6;

    /// How much of a wobble at fsc (Hz) on a carrier at `level` MHz above the tuned one is left through the filter and
    /// a discriminator, against the same without the filter (mixed as demod() mixes: the filter's middle at 0).
    fn left_of(f: &mut ChannelRun, centre: f32, level: f64, fsc: f64) -> f64 {
        const N: usize = 4096;
        let (mut r, mut q) = (vec![0f32; N + HISTORY], vec![0f32; N + HISTORY]);
        let w = 2.0 * PI * fsc / FS;
        let mut ph = 0.0;
        for i in 0..N {
            ph += 2.0 * PI * (level - centre as f64 + 0.3 * (w * i as f64).cos()) * 1e6 / FS;
            r[HISTORY + i] = ph.cos() as f32;
            q[HISTORY + i] = ph.sin() as f32;
        }
        // the wobble's size in what a discriminator makes of N samples (the first 64 left out: the filter fills)
        let size = |yr: &[f32], yi: &[f32]| {
            let d: Vec<f64> = (65..N)
                .map(|i| {
                    let re = (yr[i] * yr[i - 1] + yi[i] * yi[i - 1]) as f64;
                    let im = (yi[i] * yr[i - 1] - yr[i] * yi[i - 1]) as f64;
                    im.atan2(re)
                })
                .collect();
            let mean = d.iter().sum::<f64>() / d.len() as f64;
            let (mut ar, mut ai) = (0.0, 0.0);
            for (i, v) in d.iter().enumerate() {
                ar += (v - mean) * (-w * i as f64).cos();
                ai += (v - mean) * (-w * i as f64).sin();
            }
            ar.hypot(ai)
        };
        let plain = size(&r[HISTORY..], &q[HISTORY..]);
        let (mut yr, mut yi) = (Vec::new(), Vec::new());
        f.run(&mut r, &mut q, N, &mut yr, &mut yi);
        size(&yr, &yi) / plain
    }

    /// What the channel filter takes of a colour, measured on the filter itself: a carrier at one level with a small
    /// wobble at the subcarrier's rate, through the filter and a discriminator. FilterColour::gain is one over that to
    /// 3 %, for both standards' subcarriers, a narrow filter and a wide one, at every level from the sync tip to white.
    /// And what is taken is not the same at every level. With the filter out there is nothing. (fpvDROID
    /// weak_signal_tests.cpp, the_filter_takes_of_a_colour_by_its_brightness)
    #[test]
    fn the_filter_takes_of_a_colour_by_its_brightness() {
        for std in [&NTSC, &PAL] {
            for depth in [1.3f32, 2.0] {
                // a noisy sync brings the filter in: six sync depths wide, its middle 1.75 depths above the tip (0.5)
                let (mut f, mut steer) = channel_filter(FS, FS, 0.0, false);
                let tip = 0.5 - 1.75 * depth;
                let s = Sync {
                    snr: 15.0,
                    tip,
                    blank: tip + depth,
                    depth_ref: depth,
                    sign: 1.0,
                    ..Default::default()
                };
                for _ in 0..100 {
                    steer.steer(&s, 65536.0 / FS);
                }
                f.retune();
                let shape = f.shared().in_use();
                let mut colour = FilterColour::new(FS);
                colour.set_std(std);
                colour.set_filter(shape);
                let (mut least, mut most, mut worst) = (1e9f64, 0f64, 0f64);
                for k in 0..=14 {
                    // tip .. white, 3.5 depths above it
                    let level = tip + 0.25 * depth * k as f32;
                    let left = left_of(&mut f, shape.centre, level as f64, std.fsc);
                    least = least.min(left);
                    most = most.max(left);
                    worst = worst.max((left * colour.gain(level) as f64 - 1.0).abs());
                }
                eprintln!(
                    "  {}, filter {:.0} MHz wide at {:+.2} MHz: {least:.2} to {most:.2} of a colour left between tip \
                     and white, the gain off by {:.1} % at worst",
                    std.name,
                    shape.width,
                    shape.centre,
                    100.0 * worst
                );
                assert!(shape.width == (6.0 * depth).round() && shape.centre == 0.5 && colour.on());
                assert!(worst < 0.03 && most > 1.1 * least);
            }
        }
        let mut none = FilterColour::new(FS);
        none.set_std(&NTSC);
        none.set_filter(Shape::default());
        assert!(!none.on());
    }
}
