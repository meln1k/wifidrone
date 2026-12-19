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
    pal: bool,
    /// each pixel's place after the picture's left edge, samples
    px_off: Vec<f64>,
    sizes: Sizes,
    above: Above,
    calm: CalmCells,
}

/// A line's pixels [x0, x1), all in the rings: where each one's samples are, and how they become brightness.
struct Span<'a> {
    r: &'a SampleRings,
    /// each pixel's place after base (px_off)
    px: &'a [f64],
    base: f64,
    x0: usize,
    x1: usize,
    /// the polarity, blanking by it, and the scale to 0..1 of black to white
    sg: f32,
    sb: f32,
    yscale: f32,
    /// chroma filter delay minus luma filter delay, samples
    cdel: f64,
}

impl Span<'_> {
    /// Pixel x's place in the stream.
    #[inline(always)]
    fn at(&self, x: usize) -> f64 {
        self.base + self.px[x]
    }
    /// Brightness between the two samples either side of `at`.
    #[inline(always)]
    fn luma(&self, at: f64) -> f32 {
        let i0 = at as i64;
        let f = (at - i0 as f64) as f32;
        let a = self.r.luma_at(i0);
        let b = self.r.luma_at(i0 + 1);
        self.sg * (a + (b - a) * f - self.sb) * self.yscale
    }
    /// Colour between the two samples either side of `at`, by the chroma filter's delay.
    #[inline(always)]
    fn chroma(&self, at: f64) -> (f32, f32) {
        let pc = at + self.cdel;
        let j0 = pc as i64;
        let fc = (pc - j0 as f64) as f32;
        let c0 = self.r.chroma_at(j0);
        let c1 = self.r.chroma_at(j0 + 1);
        (c0.re + (c1.re - c0.re) * fc, c0.im + (c1.im - c0.im) * fc)
    }
}

/// Behind the channel filter: what the colour is multiplied by on top of k_uv, an entry for every four pixels.
#[derive(Default)]
struct Sizes {
    /// a stretch's brightness from the samples this far into it
    at: [i64; SIZED_TAPS],
    size: Vec<f32>,
}

impl Sizes {
    /// The sizes for span, a stretch at a time, by the brightness each stretch lies on.
    fn of(&mut self, s: &Span, filter: &FilterColour, w: usize) -> &[f32] {
        const STRETCH: usize = FilterColour::STRETCH;
        let k = 1.0 / filter.gain(s.sb);
        for c in s.x0 / STRETCH..=(s.x1 - 1) / STRETCH {
            let i = s.at(min(c * STRETCH, w - 1)) as i64;
            let mut y = 0f32;
            for &at in &self.at {
                y += s.r.luma_at(i + at);
            }
            let size = k * filter.gain(y * (1.0 / SIZED_TAPS as f32));
            self.size[c * (STRETCH / 4)..(c + 1) * (STRETCH / 4)].fill(size);
        }
        &self.size
    }
}

/// PAL-D: the line above's colour, which each line's is the mean with.
#[derive(Default)]
struct Above {
    u: Vec<f32>,
    v: Vec<f32>,
}

/// A noisy signal's colour, at every CALM_STEP-th pixel (a cell): the sums along the line, and the cells as the lines
/// above left them, with where the last of those lines was.
struct CalmCells {
    sum_u: Vec<f32>,
    sum_v: Vec<f32>,
    u: Vec<f32>,
    v: Vec<f32>,
    k: i64,
    field: i32,
}

impl CalmCells {
    fn new(w: usize) -> Self {
        let cells = w / CALM_STEP + 2;
        CalmCells {
            sum_u: vec![0.0; cells],
            sum_v: vec![0.0; cells],
            u: vec![0.0; cells],
            v: vec![0.0; cells],
            k: -2,
            field: -1,
        }
    }

    /// The line drawn calm is row k of field: does it follow the last one drawn so?
    fn follows(&mut self, field: i32, k: i64) -> bool {
        let next = field == self.field && k == self.k + 1;
        self.field = field;
        self.k = k;
        next
    }

    /// U and V of each cell, the mean over calm.cells cells either side, and of that only calm.share this line's;
    /// drawn with each pixel's own brightness.
    fn draw(
        &mut self,
        row: &mut [u32],
        s: &Span,
        rot: Cf,
        k_uv: f32,
        sized: Option<&[f32]>,
        calm: Calm,
    ) {
        let (x0, x1) = (s.x0, s.x1);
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
            let (cr, ci) = s.chroma(s.at(g * CALM_STEP + CALM_STEP / 2));
            au -= cr * rr - ci * ri;
            av -= cr * ri + ci * rr;
        }
        su[g1 + 1 - g0] = au;
        sv[g1 + 1 - g0] = av;
        let (pu, pv) = (&mut self.u, &mut self.v);
        let cells = calm.cells as isize;
        for g in g0..=g1 {
            let a = max(g0 as isize, g as isize - cells) as usize;
            let b = min(g1 as isize + 1, g as isize + cells + 1) as usize;
            let inv = 1.0 / (b - a) as f32;
            pu[g] += calm.share * ((su[b - g0] - su[a - g0]) * inv - pu[g]);
            pv[g] += calm.share * ((sv[b - g0] - sv[a - g0]) * inv - pv[g]);
        }
        // what is drawn: the cells as they are, or sized (into the sums' arrays, which are done with)
        let (du, dv): (&[f32], &[f32]) = match sized {
            Some(size) => {
                for g in 0..=g1 - g0 {
                    su[g] = pu[g0 + g] * size[g0 + g];
                    sv[g] = pv[g0 + g] * size[g0 + g];
                }
                (&su[..], &sv[..])
            }
            None => (&pu[g0..], &pv[g0..]),
        };
        for (x, px) in row.iter_mut().enumerate().take(x1).skip(x0) {
            let g = min(x / CALM_STEP, g1) - g0;
            *px = yuv_px(s.luma(s.at(x)), du[g], dv[g]);
        }
    }
}

fn draw_grey(row: &mut [u32], s: &Span) {
    for (x, px) in row.iter_mut().enumerate().take(s.x1).skip(s.x0) {
        *px = grey_px(s.luma(s.at(x)));
    }
}

/// Each pixel's own colour. pal: PAL-D, the line above's colour, and whether this line's V is switched.
fn draw_colour(
    row: &mut [u32],
    s: &Span,
    rot: Cf,
    k_uv: f32,
    sized: Option<&[f32]>,
    pal: Option<(&mut Above, bool)>,
) {
    let (rr, ri) = (rot.re, rot.im);
    let mut pal = pal;
    let mut x = s.x0;
    while x < s.x1 {
        // the sizes go by the four pixels as the C++ takes them, from x0 on
        let k = sized.map_or(k_uv, |size| k_uv * size[x / 4]);
        for q in 0..min(4, s.x1 - x) {
            let at = s.at(x + q);
            let y = s.luma(at);
            let (cre, cim) = s.chroma(at);
            let mut u = -((cre * rr - cim * ri) * k);
            let mut v = -((cre * ri + cim * rr) * k);
            if let Some((above, v_switched)) = pal.as_mut() {
                if *v_switched {
                    v = -v;
                }
                let (lu, lv) = (above.u[x + q], above.v[x + q]);
                above.u[x + q] = u;
                above.v[x + q] = v;
                u = 0.5 * (u + lu);
                v = 0.5 * (v + lv);
            }
            row[x + q] = yuv_px(y, u, v);
        }
        x += 4;
    }
}

impl LineDrawer {
    pub fn new(width: usize, fs: f64) -> Self {
        LineDrawer {
            w: width,
            fs,
            a0: 0.0,
            pal: false,
            px_off: Vec::new(),
            sizes: Sizes::default(),
            above: Above::default(),
            calm: CalmCells::new(width),
        }
    }

    /// Forgets the line before (PAL-D).
    pub fn set_std(&mut self, s: &VideoStd) {
        const STRETCH: usize = FilterColour::STRETCH;
        let w = self.w;
        let aw = s.window.width_us * 1e-6 * self.fs;
        self.a0 = s.window.start_us * 1e-6 * self.fs;
        self.pal = s.pal;
        self.above = Above {
            u: vec![0.0; w + PAD],
            v: vec![0.0; w + PAD],
        };
        self.calm = CalmCells::new(w);
        self.px_off = (0..w + PAD).map(|x| aw * x as f64 / w as f64).collect();
        self.sizes.size = vec![1.0; w / 4 + STRETCH / 4 + 1];
        for q in 0..SIZED_TAPS {
            self.sizes.at[q] = lround(
                aw * STRETCH as f64 / w as f64 * (2 * q + 1) as f64 / (2 * SIZED_TAPS) as f64,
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
        let s = Span {
            r,
            px: &self.px_off,
            base,
            x0,
            x1,
            sg: p.sign,
            sb: p.sign * p.blank,
            yscale,
            cdel: p.cdel,
        };
        let sized = (c.on && filter.on() && x1 > x0).then(|| self.sizes.of(&s, filter, w));
        if c.on && c.calm.share > 0.0 {
            let share = if self.calm.follows(l.field, l.k) {
                c.calm.share
            } else {
                1.0
            };
            self.calm.draw(
                row,
                &s,
                rot,
                k_uv,
                sized,
                Calm {
                    share,
                    cells: c.calm.cells,
                },
            );
        } else if c.on {
            let pal = self.pal.then_some((&mut self.above, c.v_switched));
            draw_colour(row, &s, rot, k_uv, sized, pal);
        } else {
            draw_grey(row, &s);
        }
    }
}
