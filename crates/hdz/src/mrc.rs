//! Two antennas combined carrier by carrier: each equalized by its own channel, then the two averaged, each weighted
//! by |h|^2 / noise (maximal-ratio combining). Either channel comes from squared pilots, so its sign is its own: the
//! second antenna's sign against the first, per band half, is the one that makes the two halves agree.
//!
//! The weights are worked out with the gains, once per pilot cycle, and kept in them: a symbol is then two multiplies
//! and a sum per carrier. The noise is a running mean of 64 symbols, so a cycle's weights are as good as a symbol's.

use crate::carriers::N_GAINS;
use crate::complex::Cf;

const MRC_N: usize = N_GAINS;

pub struct Mrc {
    /// Each antenna's gain times its share of the weights, q / (q0 + q1).
    pub g_re: [[f32; MRC_N]; 2],
    pub g_im: [[f32; MRC_N]; 2],
    /// The two weights' sum, squared.
    pub sum2: [f32; MRC_N],
    /// 1 / noise of each antenna, as it was then.
    pub w: [f32; 2],
    y0r: [f32; MRC_N],
    y0i: [f32; MRC_N],
    y1r: [f32; MRC_N],
    y1i: [f32; MRC_N],
}

impl Default for Mrc {
    fn default() -> Self {
        Mrc {
            g_re: [[0.0; MRC_N]; 2],
            g_im: [[0.0; MRC_N]; 2],
            sum2: [0.0; MRC_N],
            w: [0.0; 2],
            y0r: [0.0; MRC_N],
            y0i: [0.0; MRC_N],
            y1r: [0.0; MRC_N],
            y1i: [0.0; MRC_N],
        }
    }
}

impl Mrc {
    /// The weights from the gains just worked out (antenna x's g: gr[x], gi[x]; its |h|^2: a2[x]) and each antenna's
    /// noise (its power on the empty carriers, a running mean).
    pub fn weigh(&mut self, gr: [&[f32]; 2], gi: [&[f32]; 2], a2: [&[f32]; 2], noise: [f32; 2]) {
        // an antenna without noise (a dead input: all zeros) has no signal either and its weight is 0 x a large number
        let (n0, n1) = (noise[0], noise[1]);
        let big = 1e9 / (n0.max(n1) + 1e-30);
        let w0 = if n0 > 0.0 { (1.0 / n0).min(big) } else { big };
        let w1 = if n1 > 0.0 { (1.0 / n1).min(big) } else { big };
        self.w = [w0, w1];
        let (g0r, g0i, g1r, g1i) = (
            &gr[0][..MRC_N],
            &gi[0][..MRC_N],
            &gr[1][..MRC_N],
            &gi[1][..MRC_N],
        );
        let (a20, a21) = (&a2[0][..MRC_N], &a2[1][..MRC_N]);
        let [o0r, o1r] = &mut self.g_re;
        let [o0i, o1i] = &mut self.g_im;
        for j in 0..MRC_N {
            let q0 = a20[j] * w0;
            let q1 = a21[j] * w1;
            let inv = 1.0 / (q0 + q1 + 1e-30);
            let (k0, k1) = (q0 * inv, q1 * inv);
            o0r[j] = g0r[j] * k0;
            o0i[j] = g0i[j] * k0;
            o1r[j] = g1r[j] * k1;
            o1i[j] = g1i[j] * k1;
            self.sum2[j] = (q0 + q1) * (q0 + q1);
        }
    }

    /// One symbol: the antennas' carriers x0 and x1 (nb of them, re / im in turn; the band's halves [0, mid) and
    /// [mid, nb)) combined into o, and `agree`, each half's sign of the second antenna against the first. Returns the
    /// sum of the combined carriers' power, each times sf.
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    pub fn symbol(
        &mut self,
        x0: &[Cf],
        x1: &[Cf],
        sf: &[f32],
        mid: usize,
        nb: usize,
        o: &mut [Cf],
        agree: &mut [f32; 2],
    ) -> f32 {
        let (p0r, p0i, p1r, p1i) = (&self.g_re[0], &self.g_im[0], &self.g_re[1], &self.g_im[1]);
        let s2 = &self.sum2;
        let (y0r, y0i, y1r, y1i) = (&mut self.y0r, &mut self.y0i, &mut self.y1r, &mut self.y1i);
        #[allow(clippy::needless_range_loop)] // several arrays in step, as the C++ has it
        for half in 0..2 {
            let mut c = 0f32;
            let (a, b) = if half == 1 { (mid, nb) } else { (0, mid) };
            for j in a..b {
                let (ar, ai, br, bi) = (x0[j].re, x0[j].im, x1[j].re, x1[j].im);
                y0r[j] = ar * p0r[j] - ai * p0i[j];
                y0i[j] = ar * p0i[j] + ai * p0r[j];
                y1r[j] = br * p1r[j] - bi * p1i[j];
                y1i[j] = br * p1i[j] + bi * p1r[j];
                c += (y0r[j] * y1r[j] + y0i[j] * y1i[j]) * s2[j];
            }
            agree[half] = if c < 0.0 { -1.0 } else { 1.0 };
        }
        let mut pw = 0f32;
        #[allow(clippy::needless_range_loop)] // several arrays in step, as the C++ has it
        for half in 0..2 {
            let sg = agree[half];
            let (a, b) = if half == 1 { (mid, nb) } else { (0, mid) };
            for j in a..b {
                let re = y0r[j] + sg * y1r[j];
                let im = y0i[j] + sg * y1i[j];
                o[j] = Cf::new(re, im);
                pw += sf[j] * (re * re + im * im);
            }
        }
        pw
    }
}
