//! One line of video out of the sample rings into a row of pixels: what the notch chain made of it, with the comb
//! filter off (fpvDROID line_draw.h). The C++ goes four pixels at a time; each pixel's arithmetic is its own, so here
//! one at a time, in the same order.

use crate::burst_lock::{Calm, LineColour};
use crate::cmath::{lround, max, min};
use crate::filter_colour::FilterColour;
use crate::pixels::{grey_px, yuv_px};
use crate::rings::SampleRings;
use crate::sync_levels::LevelPair;
use crate::video_std::VideoStd;
use dsp::Cf;

const BLACK: u32 = 0xff00_0000;

/// A line of video between the decoder's sync tracking and the picture: where it is and what was measured on it.
#[derive(Clone, Copy, Debug)]
pub struct LineInfo {
    /// its start (the hsync's leading edge), in samples
    pub ls: f64,
    /// its row in the field's picture; outside 0 .. lines - 1 it is not picture
    pub k: i64,
    pub field: i32,
    pub colour: LineColour,
    /// its sync was at other levels than the decoder's: it is drawn against these, its own
    pub own: Option<LevelPair>,
}

/// What a line is drawn with besides itself: the decoder's levels and timing as of now.
#[derive(Clone, Copy, Debug)]
pub struct DrawParams {
    pub sign: f32,
    pub tip: f32,
    pub blank: f32,
    /// chroma filter delay minus luma filter delay, samples
    pub cdel: f64,
}

/// entries past the row's end in what the draw loops read per pixel
const PAD: usize = 3;
/// draw_colour_calm: U and V at every so many pixels (a cell)
const CALM_STEP: usize = 4;
/// size_by_brightness: a stretch's brightness from so many samples across it
const SIZED_TAPS: usize = 4;

pub struct LineDrawer {
    w: usize,
    fs: f64,
    a0: f64,
    aw: f64,
    pal: bool,
    px_off: Vec<f64>,
    prev_u: Vec<f32>,
    prev_v: Vec<f32>,
    sized_at: [i64; SIZED_TAPS],
    sized: Vec<f32>,
    sum_u: Vec<f32>,
    sum_v: Vec<f32>,
    calm_u: Vec<f32>,
    calm_v: Vec<f32>,
    calm_k: i64,
    calm_field: i32,
}

/// Brightness between the two samples either side of `at`: (a + (b - a) f - blank) by the polarity and scale.
#[inline(always)]
fn luma(r: &SampleRings, at: f64, sg: f32, sb: f32, yscale: f32) -> f32 {
    let i0 = at as i64;
    let f = (at - i0 as f64) as f32;
    let a = r.luma_at(i0);
    let b = r.luma_at(i0 + 1);
    sg * (a + (b - a) * f - sb) * yscale
}

/// Colour between the two samples either side of `pc`.
#[inline(always)]
fn chroma(r: &SampleRings, pc: f64) -> (f32, f32) {
    let j0 = pc as i64;
    let fc = (pc - j0 as f64) as f32;
    let c0 = r.chroma_at(j0);
    let c1 = r.chroma_at(j0 + 1);
    (c0.re + (c1.re - c0.re) * fc, c0.im + (c1.im - c0.im) * fc)
}

impl LineDrawer {
    pub fn new(width: usize, fs: f64) -> Self {
        LineDrawer {
            w: width,
            fs,
            a0: 0.0,
            aw: 0.0,
            pal: false,
            px_off: Vec::new(),
            prev_u: Vec::new(),
            prev_v: Vec::new(),
            sized_at: [0; SIZED_TAPS],
            sized: Vec::new(),
            sum_u: Vec::new(),
            sum_v: Vec::new(),
            calm_u: Vec::new(),
            calm_v: Vec::new(),
            calm_k: -2,
            calm_field: -1,
        }
    }

    /// Forgets the line before (PAL-D).
    pub fn set_std(&mut self, s: &VideoStd) {
        let w = self.w;
        self.a0 = s.window.start_us * 1e-6 * self.fs;
        self.aw = s.window.width_us * 1e-6 * self.fs;
        self.pal = s.pal;
        self.prev_u = vec![0.0; w + PAD];
        self.prev_v = vec![0.0; w + PAD];
        let cells = w / CALM_STEP + 2;
        self.sum_u = vec![0.0; cells];
        self.sum_v = vec![0.0; cells];
        self.calm_u = vec![0.0; cells];
        self.calm_v = vec![0.0; cells];
        self.calm_k = -2;
        self.px_off = (0..w + PAD)
            .map(|x| self.aw * x as f64 / w as f64)
            .collect();
        const STRETCH: usize = FilterColour::STRETCH;
        self.sized = vec![1.0; w / 4 + STRETCH / 4 + 1];
        for q in 0..SIZED_TAPS {
            self.sized_at[q] = lround(
                self.aw * STRETCH as f64 / w as f64 * (2 * q + 1) as f64 / (2 * SIZED_TAPS) as f64,
            );
        }
    }

    /// The line into row (`width` RGBX pixels). Pixels whose samples are not in the rings are black.
    pub fn draw(
        &mut self,
        row: &mut [u32],
        r: &SampleRings,
        l: &LineInfo,
        p: &DrawParams,
        filter: &FilterColour,
    ) {
        let white = p.blank + 2.5 * (p.blank - p.tip);
        let yscale = 1.0 / (white - p.blank);
        // chroma -> U/V in luma units: the burst is 0.15/0.7 (NTSC 20/92.5) of black-to-white, and demodulated chroma
        // comes out as -(U + jV)/2 against a burst of +1/2
        let c = &l.colour;
        let k_uv = 0.215 / max(c.size, 1e-6);
        let rot = Cf::polar(1.0, -c.phase as f32);
        let base = l.ls + self.a0;
        let first = |x: usize| (base + self.px_off[x]) as i64;
        let w = self.w;
        let (mut x0, mut x1) = (0, w);
        while x0 < w && !r.kept(first(x0), 8) {
            row[x0] = BLACK;
            x0 += 1;
        }
        while x1 > x0 && !r.written(first(x1 - 1) + 8) {
            x1 -= 1;
            row[x1] = BLACK;
        }
        let sized = c.on && filter.on() && x1 > x0;
        if sized {
            self.size_by_brightness(r, base, x0, x1, p, filter);
        }
        if c.on && c.calm.share > 0.0 {
            let next = l.field == self.calm_field && l.k == self.calm_k + 1;
            self.calm_field = l.field;
            self.calm_k = l.k;
            let calm = Calm {
                share: if next { c.calm.share } else { 1.0 },
                cells: c.calm.cells,
            };
            self.draw_colour_calm(row, r, base, yscale, rot, k_uv, sized, calm, x0, x1, p);
        } else if c.on {
            self.draw_colour(
                row,
                r,
                base,
                yscale,
                rot,
                k_uv,
                sized,
                c.v_switched,
                x0,
                x1,
                p,
            );
        } else {
            self.draw_grey(row, r, base, yscale, x0, x1, p);
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn draw_grey(
        &self,
        row: &mut [u32],
        r: &SampleRings,
        base: f64,
        yscale: f32,
        x0: usize,
        x1: usize,
        p: &DrawParams,
    ) {
        let (sg, sb) = (p.sign, p.sign * p.blank);
        for x in x0..x1 {
            row[x] = grey_px(luma(r, base + self.px_off[x], sg, sb, yscale));
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn draw_colour(
        &mut self,
        row: &mut [u32],
        r: &SampleRings,
        base: f64,
        yscale: f32,
        rot: Cf,
        k_uv: f32,
        sized: bool,
        pal_v: bool,
        x0: usize,
        x1: usize,
        p: &DrawParams,
    ) {
        let (sg, sb, rr, ri) = (p.sign, p.sign * p.blank, rot.re, rot.im);
        let mut x = x0;
        while x < x1 {
            // the sizes go by the four pixels as the C++ takes them, from x0 on
            let k = if sized {
                k_uv * self.sized[x / 4]
            } else {
                k_uv
            };
            for q in 0..min(4, x1 - x) {
                let at = base + self.px_off[x + q];
                let y = luma(r, at, sg, sb, yscale);
                let (cre, cim) = chroma(r, at + p.cdel);
                let mut u = -((cre * rr - cim * ri) * k);
                let mut v = -((cre * ri + cim * rr) * k);
                if self.pal {
                    if pal_v {
                        v = -v;
                    }
                    let (lu, lv) = (self.prev_u[x + q], self.prev_v[x + q]);
                    self.prev_u[x + q] = u;
                    self.prev_v[x + q] = v;
                    u = 0.5 * (u + lu);
                    v = 0.5 * (v + lv);
                }
                row[x + q] = yuv_px(y, u, v);
            }
            x += 4;
        }
    }

    /// A noisy signal's colour: U and V at every CALM_STEP-th pixel (a cell), each the mean over calm.cells cells
    /// either side, and of that only calm.share this line's: the rest is what the lines above it had.
    #[allow(clippy::too_many_arguments)]
    fn draw_colour_calm(
        &mut self,
        row: &mut [u32],
        r: &SampleRings,
        base: f64,
        yscale: f32,
        rot: Cf,
        k_uv: f32,
        sized: bool,
        calm: Calm,
        x0: usize,
        x1: usize,
        p: &DrawParams,
    ) {
        if x1 <= x0 {
            return;
        }
        let (rr, ri) = (rot.re * k_uv, rot.im * k_uv);
        let (g0, g1) = (x0 / CALM_STEP, (x1 - 1) / CALM_STEP);
        let (su, sv) = (&mut self.sum_u, &mut self.sum_v);
        let (mut au, mut av) = (0f32, 0f32);
        for g in g0..=g1 {
            su[g - g0] = au;
            sv[g - g0] = av;
            let (cr, ci) = chroma(
                r,
                base + self.px_off[g * CALM_STEP + CALM_STEP / 2] + p.cdel,
            );
            au -= cr * rr - ci * ri;
            av -= cr * ri + ci * rr;
        }
        su[g1 + 1 - g0] = au;
        sv[g1 + 1 - g0] = av;
        let (pu, pv) = (&mut self.calm_u, &mut self.calm_v);
        let cells = calm.cells as isize;
        for g in g0..=g1 {
            let a = max(g0 as isize, g as isize - cells) as usize;
            let b = min(g1 as isize + 1, g as isize + cells + 1) as usize;
            let inv = 1.0 / (b - a) as f32;
            pu[g] += calm.share * ((su[b - g0] - su[a - g0]) * inv - pu[g]);
            pv[g] += calm.share * ((sv[b - g0] - sv[a - g0]) * inv - pv[g]);
        }
        // what is drawn: the cells as they are, or sized (into the sums' arrays, which are done with)
        if sized {
            for g in 0..=g1 - g0 {
                su[g] = pu[g0 + g] * self.sized[g0 + g];
                sv[g] = pv[g0 + g] * self.sized[g0 + g];
            }
        }
        let (du, dv): (&[f32], &[f32]) = if sized {
            (&su[..], &sv[..])
        } else {
            (&pu[g0..], &pv[g0..])
        };
        let (sg, sb) = (p.sign, p.sign * p.blank);
        for x in x0..x1 {
            let y = luma(r, base + self.px_off[x], sg, sb, yscale);
            let g = min(x / CALM_STEP, g1) - g0;
            row[x] = yuv_px(y, du[g], dv[g]);
        }
    }

    /// Behind the channel filter: what the colour of each stretch of [x0, x1) is to be multiplied by on top of
    /// k_uv, an entry for every four pixels.
    fn size_by_brightness(
        &mut self,
        r: &SampleRings,
        base: f64,
        x0: usize,
        x1: usize,
        p: &DrawParams,
        filter: &FilterColour,
    ) {
        const STRETCH: usize = FilterColour::STRETCH;
        let k = 1.0 / filter.gain(p.sign * p.blank);
        for c in x0 / STRETCH..=(x1 - 1) / STRETCH {
            let i = (base + self.px_off[min(c * STRETCH, self.w - 1)]) as i64;
            let mut y = 0f32;
            for &at in &self.sized_at {
                y += r.luma_at(i + at);
            }
            let size = k * filter.gain(y * (1.0 / SIZED_TAPS as f32));
            self.sized[c * (STRETCH / 4)..(c + 1) * (STRETCH / 4)].fill(size);
        }
    }
}
