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
