//! Fields into frames (fpvDROID deinterlace.h). A field is every other line of the picture: W x A pixels (RGBX),
//! into a frame of W x 2A.

use crate::cmath::{max, min};

/// Field a on the frame's even lines and b on the odd ones.
pub fn weave(a: &[u8], b: &[u8], w: usize, lines: usize, frame: &mut [u8]) {
    let rowb = w * 4;
    for r in 0..lines {
        frame[2 * r * rowb..(2 * r + 1) * rowb].copy_from_slice(&a[r * rowb..(r + 1) * rowb]);
        frame[(2 * r + 1) * rowb..(2 * r + 2) * rowb].copy_from_slice(&b[r * rowb..(r + 1) * rowb]);
    }
}

/// Lines [y0, y1) of the frame made from one field with each of its lines twice.
pub fn double_lines(f: &[u8], w: usize, lines: usize, frame: &mut [u8], y0: usize, y1: usize) {
    let rowb = w * 4;
    for y in y0..min(y1, 2 * lines) {
        frame[y * rowb..(y + 1) * rowb].copy_from_slice(&f[(y >> 1) * rowb..((y >> 1) + 1) * rowb]);
    }
}

/// Smooth lines: one field into the frame at its own lines (the even ones when upper), the lines between interpolated
/// along whichever of 5 directions matches best, each pixel kept between the pixels straight above and below it.
#[derive(Default)]
pub struct Deinterlacer {
    lum: Vec<u16>,
    dir: Vec<i8>,
}

impl Deinterlacer {
    /// Lines [y0, y1) of the frame. Line y reads field rows up to y / 2 + 1 (upper) or (y + 1) / 2 (lower), so a
    /// field still being drawn can go out in parts, each the same as in the whole frame.
    #[allow(clippy::too_many_arguments)]
    pub fn smooth(
        &mut self,
        f: &[u8],
        upper: bool,
        w: usize,
        a: usize,
        out: &mut [u8],
        y0: usize,
        y1: usize,
    ) {
        let rowb = w * 4;
        let y1 = min(y1, 2 * a);
        if y0 >= y1 || a == 0 {
            return;
        }
        let own = if upper { 0 } else { 1 };
        let mut y = y0 + ((y0 & 1) != own) as usize;
        while y < y1 {
            out[y * rowb..(y + 1) * rowb]
                .copy_from_slice(&f[(y >> 1) * rowb..((y >> 1) + 1) * rowb]);
            y += 2;
        }
        let r_lo = (y0 >> 1).saturating_sub(1);
        let r_hi = min(a - 1, ((y1 - 1) >> 1) + 1);
        self.lum.resize(w * a, 0);
        for i in r_lo * w..(r_hi + 1) * w {
            let px = &f[i * 4..i * 4 + 4];
            self.lum[i] = px[0] as u16 + 2 * px[1] as u16 + px[2] as u16;
        }
        self.dir.resize(w, 0);
        let wi = w as i32;
        let mut line = y0 + ((y0 & 1) == own) as usize;
        while line < y1 {
            let r = line >> 1;
            let rp = if upper { r } else { r.saturating_sub(1) };
            let rq = if upper { min(r + 1, a - 1) } else { r };
            let lp = &self.lum[rp * w..(rp + 1) * w];
            let lq = &self.lum[rq * w..(rq + 1) * w];
            // the direction d (p at x + d against q at x - d) with the lowest cost, straight down preferred; ties go
            // to the first of -2, -1, 0, 1, 2
            for x in 0..wi {
                let (mut b, mut bc) = (0i32, 1i32 << 30);
                let lo = max(-2, max(-x, x - (wi - 1)));
                let hi = min(2, min(x, wi - 1 - x));
                for d in lo..=hi {
                    let c = (lp[(x + d) as usize] as i32 - lq[(x - d) as usize] as i32).abs()
                        + if d != 0 { 24 + 8 * d.abs() } else { 0 };
                    if c < bc {
                        bc = c;
                        b = d;
                    }
                }
                self.dir[x as usize] = b as i8;
            }
            let p = &f[rp * rowb..(rp + 1) * rowb];
            let q = &f[rq * rowb..(rq + 1) * rowb];
            let dst = &mut out[line * rowb..(line + 1) * rowb];
            for x in 0..w {
                let d = self.dir[x] as isize * 4;
                for i in x * 4..x * 4 + 4 {
                    let m = ((p[(i as isize + d) as usize] as u16
                        + q[(i as isize - d) as usize] as u16
                        + 1)
                        >> 1) as u8;
                    dst[i] = min(max(m, min(p[i], q[i])), max(p[i], q[i]));
                }
            }
            line += 2;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_noise::Noise;

    /// A pixel made up between two field rows stays between the pixels straight above and below it, colour by
    /// colour, whichever of its five directions the search took (in fine texture and in noise it takes chance ones,
    /// which would bring values in from across an edge). A clean diagonal edge is still drawn along the diagonal.
    /// (fpvDROID decoder_tests.cpp, smooth_lines_stay_between_their_neighbours)
    #[test]
    fn smooth_lines_stay_between_their_neighbours() {
        const W: usize = 64;
        const A: usize = 16;
        const ROWB: usize = W * 4;
        let mut deint = Deinterlacer::default();
        let mut field = vec![0u8; ROWB * A];
        let mut frame = vec![0u8; ROWB * 2 * A];
        // The frame smooth lines makes of the field; true when the field's own rows are in it as they are
        let mut smooth = |field: &[u8], frame: &mut [u8], upper: bool| {
            deint.smooth(field, upper, W, A, frame, 0, 2 * A);
            (if upper { 0 } else { 1 }..2 * A)
                .step_by(2)
                .all(|y| frame[y * ROWB..][..ROWB] == field[(y >> 1) * ROWB..][..ROWB])
        };
        // The bytes of the lines made up that are outside the frame lines above and below them
        let outside = |frame: &[u8], upper: bool| {
            let line = |y: usize| &frame[y * ROWB..][..ROWB];
            let mut n = 0;
            for y in (if upper { 1 } else { 0 }..2 * A).step_by(2) {
                let above = line(if y > 0 { y - 1 } else { y + 1 });
                let below = line(if y < 2 * A - 1 { y + 1 } else { y - 1 });
                n += (0..ROWB)
                    .filter(|&i| {
                        line(y)[i] < above[i].min(below[i]) || line(y)[i] > above[i].max(below[i])
                    })
                    .count();
            }
            n
        };
        let mut nz = Noise(0x9e3779b97f4a7c15);
        for v in field.iter_mut() {
            *v = (nz.uniform() * 256.0) as u8; // texture as fine as it gets
        }
        for upper in [true, false] {
            assert!(smooth(&field, &mut frame, upper));
            assert_eq!(outside(&frame, upper), 0);
        }
        // A clean diagonal edge, dark to bright, 2 pixels further left at each field row: each line made up between
        // two rows has it halfway between theirs, at full contrast.
        for r in 0..A {
            for x in 0..W {
                field[r * ROWB + x * 4..][..4].fill(if x + 2 * r < 48 { 30 } else { 220 });
            }
        }
        for upper in [true, false] {
            assert!(smooth(&field, &mut frame, upper));
            let line = |y: usize| &frame[y * ROWB..][..ROWB];
            let edge = |y: usize| (0..W).find(|&x| line(y)[x * 4] != 30).unwrap_or(W); // the first bright pixel
            for y in (if upper { 1 } else { 2 }..2 * A - 1).step_by(2) {
                let e = (edge(y - 1) + edge(y + 1)) / 2;
                for x in 0..W {
                    assert!(
                        line(y)[x * 4..][..4]
                            .iter()
                            .all(|&v| v == if x < e { 30 } else { 220 }),
                        "y {y} x {x}"
                    );
                }
            }
        }
    }

    /// Smooth lines against the same frame worked out one pixel at a time: for each pixel of a line made up, the
    /// direction of the five (those that stay inside the row) whose two brightnesses (R + 2 G + B) are nearest,
    /// straight down at an advantage, the first of them in a tie; per byte the mean of the two pixels that way, kept
    /// between the pixels straight above and below. Byte for byte, for noise, a soft slope, a slope with noise and
    /// edges in it, rows shorter and longer than the passes of 16 and of 4 pixels, both fields, and a frame put
    /// together in parts. (fpvDROID decoder_tests.cpp, smooth_lines_pixel_by_pixel)
    #[test]
    fn smooth_lines_pixel_by_pixel() {
        let reference = |f: &[u8], upper: bool, w: usize, a: usize| {
            let mut out = vec![0u8; w * 4 * 2 * a];
            let px = |r: usize, x: usize| &f[(r * w + x) * 4..][..4];
            let lum = |r: usize, x: usize| {
                px(r, x)[0] as i32 + 2 * px(r, x)[1] as i32 + px(r, x)[2] as i32
            };
            for y in 0..2 * a {
                let o = &mut out[y * w * 4..][..w * 4];
                let r = y >> 1;
                if (y & 1) == if upper { 0 } else { 1 } {
                    o.copy_from_slice(&f[r * w * 4..][..w * 4]); // one of the field's own rows
                    continue;
                }
                let (rp, rq) = if upper {
                    (r, (r + 1).min(a - 1))
                } else {
                    (r.saturating_sub(1), r)
                };
                for x in 0..w as i32 {
                    let (mut best, mut cost) = (0i32, 1i32 << 30);
                    for d in -2i32..=2 {
                        if x + d < 0 || x + d >= w as i32 || x - d < 0 || x - d >= w as i32 {
                            continue;
                        }
                        let c = (lum(rp, (x + d) as usize) - lum(rq, (x - d) as usize)).abs()
                            + if d != 0 { 24 + 8 * d.abs() } else { 0 };
                        if c < cost {
                            (cost, best) = (c, d);
                        }
                    }
                    for c in 0..4 {
                        let (above, below) =
                            (px(rp, x as usize)[c] as i32, px(rq, x as usize)[c] as i32);
                        let mean = (px(rp, (x + best) as usize)[c] as i32
                            + px(rq, (x - best) as usize)[c] as i32
                            + 1)
                            / 2;
                        o[x as usize * 4 + c] =
                            mean.clamp(above.min(below), above.max(below)) as u8;
                    }
                }
            }
            out
        };
        let mut nz = Noise(0x2545f4914f6cdd1d);
        let mut deint = Deinterlacer::default();
        let (mut frames, mut off, mut parts_off) = (0, 0, 0);
        for w in [1, 2, 3, 4, 5, 6, 7, 9, 17, 18, 19, 21, 22, 23, 37, 64, 720] {
            for a in [1, 2, 7] {
                for kind in 0..4 {
                    let mut field = vec![0u8; w * 4 * a];
                    for r in 0..a {
                        for x in 0..w {
                            let noisy = kind == 0
                                || (kind == 2 && x % 48 >= 24)
                                || (kind == 3 && nz.uniform() < 0.03);
                            let edge = kind >= 2 && (x + 2 * r) % 40 < 3;
                            for c in 0..4 {
                                let slope = 40.0
                                    + 150.0 * x as f64 / w as f64
                                    + 6.0 * r as f64
                                    + 10.0 * c as f64;
                                field[(r * w + x) * 4 + c] = if noisy {
                                    (nz.uniform() * 256.0) as u8
                                } else if edge {
                                    (250 - 60 * c) as u8
                                } else {
                                    slope as u8
                                };
                            }
                        }
                    }
                    for upper in [true, false] {
                        let want = reference(&field, upper, w, a);
                        let (mut whole, mut parts) =
                            (vec![0x55u8; want.len()], vec![0xaau8; want.len()]);
                        deint.smooth(&field, upper, w, a, &mut whole, 0, 2 * a);
                        for y in (0..2 * a).step_by(3) {
                            deint.smooth(&field, upper, w, a, &mut parts, y, y + 3);
                        }
                        frames += 1;
                        off += (whole != want) as i32;
                        parts_off += (parts != want) as i32;
                    }
                }
            }
        }
        eprintln!("  smooth lines: {frames} frames, {off} differ from the pixel-by-pixel frame, {parts_off} in strips");
        assert!(frames == 17 * 3 * 4 * 2 && off == 0 && parts_off == 0);
    }
}
