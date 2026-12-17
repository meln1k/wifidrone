//! The inverse DCT, in fpvDROID's x86-64 build's float order.

use super::*;

/// thumb's orthonormal 8-point DCT basis d[k][n]; d2: the same patterns at the luma's width for the colour (its 8
/// samples a row span 16 pixels), each pixel's value at its place, so the colour runs smoothly across a unit.
pub(super) struct Dct {
    pub(super) d: [[f32; 8]; 8],
    pub(super) d2: [[f32; 16]; 8],
}
pub(super) fn dct() -> &'static Dct {
    static D: OnceLock<Dct> = OnceLock::new();
    D.get_or_init(|| {
        let basis = |k: usize, n: f64| {
            ((2.0f64 / 8.0).sqrt() * (std::f64::consts::PI * (n + 0.5) * k as f64 / 8.0).cos()
                / if k != 0 { 1.0 } else { 2f64.sqrt() }) as f32
        };
        let mut t = Dct {
            d: [[0.0; 8]; 8],
            d2: [[0.0; 16]; 8],
        };
        for k in 0..8 {
            for n in 0..8 {
                t.d[k][n] = basis(k, n as f64);
            }
            for m in 0..16 {
                t.d2[k][m] = basis(k, (m as f64 - 0.5) / 2.0);
            }
        }
        t
    })
}

/// The zigzag place of vertical frequency v, horizontal u.
pub(super) const ZIGZAG_AT: [[u8; 8]; 8] = {
    let mut at = [[0u8; 8]; 8];
    let mut k = 0;
    while k < 64 {
        at[ZIGZAG[k].v as usize][ZIGZAG[k].u as usize] = k as u8;
        k += 1;
    }
    at
};

/// thumb._idct of a block's first SENT zigzag coefficients x scale, to 8 lines of WD values at column `col` of `o`
/// (WD = 8, or 16 for the colour at the luma's width). The coefficients sit in the corner horizontal + vertical
/// frequency <= DIAG, vertical <= VMAX. Along the lines first (per vertical frequency the sum of its coefficients'
/// patterns), then down: line i and line 7 - i are the even vertical frequencies' sum plus and minus the odd ones'.
/// Every coefficient sent is done, zero or not (skipping zeros costs more in mispredicted branches).
#[inline(always)]
pub(super) fn idct<
    const WD: usize,
    const SENT: usize,
    const DIAG: usize,
    const VMAX: usize,
    const W: usize,
>(
    coef: &[i32],
    scale: f32,
    o: &mut [[f32; W]; 8],
    col: usize,
    t: &Dct,
) {
    let h: &[f32] = if WD == 8 {
        t.d.as_flattened()
    } else {
        t.d2.as_flattened()
    };
    let mut c = [0f32; 32];
    for k in 0..SENT {
        c[k] = coef[k] as f32 * scale;
    }
    let nv = WD / 4;
    // along the lines: vertical frequency v's sum on columns 4n to 4n + 3
    let mut sum = [[[0f32; 4]; 7]; 4]; // [n][v][lane]
    for v in 0..=VMAX {
        for (n, sn) in sum.iter_mut().enumerate().take(nv) {
            let k0 = ZIGZAG_AT[v][0] as usize;
            let mut acc = [0f32; 4];
            for l in 0..4 {
                acc[l] = h[4 * n + l] * c[k0];
            }
            for u in 1..=DIAG - v.min(DIAG) {
                let k = ZIGZAG_AT[v][u] as usize;
                if k < SENT {
                    for l in 0..4 {
                        acc[l] += h[u * WD + 4 * n + l] * c[k];
                    }
                }
            }
            sn[v] = acc;
        }
    }
    // down: lines i and 7 - i of columns 4n to 4n + 3
    for i in 0..4 {
        for (n, s) in sum.iter().enumerate().take(nv) {
            let mut even = [0f32; 4];
            let mut odd = [0f32; 4];
            for l in 0..4 {
                even[l] = s[0][l] * t.d[0][i];
                odd[l] = s[1][l] * t.d[1][i];
            }
            let mut v = 2;
            while v <= VMAX {
                for l in 0..4 {
                    even[l] += s[v][l] * t.d[v][i];
                }
                v += 2;
            }
            let mut v = 3;
            while v <= VMAX {
                for l in 0..4 {
                    odd[l] += s[v][l] * t.d[v][i];
                }
                v += 2;
            }
            let top: &mut [f32; 4] = (&mut o[i][col + 4 * n..col + 4 * n + 4])
                .try_into()
                .unwrap();
            for l in 0..4 {
                top[l] = even[l] + odd[l];
            }
            let bottom: &mut [f32; 4] = (&mut o[7 - i][col + 4 * n..col + 4 * n + 4])
                .try_into()
                .unwrap();
            for l in 0..4 {
                bottom[l] = even[l] - odd[l];
            }
        }
    }
}
