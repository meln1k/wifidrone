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
