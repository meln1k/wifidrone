//! 1024-point forward FFT, X[k] = sum x[n] exp(-2 pi i k n / 1024), natural order in and out: five radix-4 Stockham
//! passes (decimation in frequency, self-sorting) on split real / imaginary arrays, written as plain loops over
//! straight slices so that they vectorise. Every value is worked out by the same expression as fpvDROID's fft.cpp,
//! so the numbers are the C++ decoder's.

#[cfg(feature = "tx")]
use crate::complex::Cf;
use std::sync::OnceLock;

const N: usize = 1024;
const TW_LEN: usize = 256 + 64 + 16 + 4;

/// Twiddles of the passes of length n = 1024, 256, 64, 16: w^p, w^2p, w^3p for p < n / 4, w = exp(-2 pi i / n), one
/// pass after the other; real and imaginary parts apart.
struct Twiddles {
    r: [[f32; TW_LEN]; 3],
    i: [[f32; TW_LEN]; 3],
}

fn twiddles() -> &'static Twiddles {
    static TW: OnceLock<Twiddles> = OnceLock::new();
    TW.get_or_init(|| {
        let mut t = Twiddles {
            r: [[0.0; TW_LEN]; 3],
            i: [[0.0; TW_LEN]; 3],
        };
        let mut at = 0;
        let mut n = N;
        while n >= 16 {
            for p in 0..n / 4 {
                for k in 0..3 {
                    let a = -2.0 * std::f64::consts::PI * (k + 1) as f64 * p as f64 / n as f64;
                    t.r[k][at] = a.cos() as f32;
                    t.i[k][at] = a.sin() as f32;
                }
                at += 1;
            }
            n /= 4;
        }
        t
    })
}

/// One radix-4 pass of n points at stride S >= 4, x -> y; tw: where the pass's twiddles start.
#[inline(always)]
fn pass<const NN: usize, const S: usize>(
    xr: &[f32],
    xi: &[f32],
    yr: &mut [f32],
    yi: &mut [f32],
    tw: usize,
    t: &Twiddles,
) {
    let m = NN / 4;
    for p in 0..m {
        let (w1r, w1i, w2r, w2i) = (
            t.r[0][tw + p],
            t.i[0][tw + p],
            t.r[1][tw + p],
            t.i[1][tw + p],
        );
        let (w3r, w3i) = (t.r[2][tw + p], t.i[2][tw + p]);
        let i0 = S * p;
        let (ar, ai) = (&xr[i0..i0 + S], &xi[i0..i0 + S]);
        let (br, bi) = (
            &xr[i0 + S * m..i0 + S * m + S],
            &xi[i0 + S * m..i0 + S * m + S],
        );
        let (cr, ci) = (
            &xr[i0 + 2 * S * m..i0 + 2 * S * m + S],
            &xi[i0 + 2 * S * m..i0 + 2 * S * m + S],
        );
        let (dr, di) = (
            &xr[i0 + 3 * S * m..i0 + 3 * S * m + S],
            &xi[i0 + 3 * S * m..i0 + 3 * S * m + S],
        );
        let o = 4 * S * p;
        let (y0r, rest) = yr[o..o + 4 * S].split_at_mut(S);
        let (y1r, rest) = rest.split_at_mut(S);
        let (y2r, y3r) = rest.split_at_mut(S);
        let (y0i, rest) = yi[o..o + 4 * S].split_at_mut(S);
        let (y1i, rest) = rest.split_at_mut(S);
        let (y2i, y3i) = rest.split_at_mut(S);
        for q in 0..S {
            let (apcr, apci, amcr, amci) =
                (ar[q] + cr[q], ai[q] + ci[q], ar[q] - cr[q], ai[q] - ci[q]);
            let (bpdr, bpdi, bmdr, bmdi) =
                (br[q] + dr[q], bi[q] + di[q], br[q] - dr[q], bi[q] - di[q]);
            // a + c + b + d;  w1 (a - c - i (b - d));  w2 (a + c - b - d);  w3 (a - c + i (b - d))
            let (t1r, t1i, t2r, t2i) = (amcr + bmdi, amci - bmdr, apcr - bpdr, apci - bpdi);
            let (t3r, t3i) = (amcr - bmdi, amci + bmdr);
            y0r[q] = apcr + bpdr;
            y0i[q] = apci + bpdi;
            if NN == 4 {
                // the last pass: every twiddle is 1
                y1r[q] = t1r;
                y1i[q] = t1i;
                y2r[q] = t2r;
                y2i[q] = t2i;
                y3r[q] = t3r;
                y3i[q] = t3i;
            } else {
                y1r[q] = w1r * t1r - w1i * t1i;
                y1i[q] = w1r * t1i + w1i * t1r;
                y2r[q] = w2r * t2r - w2i * t2i;
                y2i[q] = w2r * t2i + w2i * t2r;
                y3r[q] = w3r * t3r - w3i * t3i;
                y3i[q] = w3r * t3i + w3i * t3r;
            }
        }
    }
}

/// The first pass (n = 1024, stride 1): its four outputs per p interleave (y[4 p .. 4 p + 3]).
#[inline(always)]
fn pass_first(xr: &[f32], xi: &[f32], yr: &mut [f32], yi: &mut [f32], t: &Twiddles) {
    const M: usize = N / 4;
    let (ar, br, cr, dr) = (
        &xr[0..M],
        &xr[M..2 * M],
        &xr[2 * M..3 * M],
        &xr[3 * M..4 * M],
    );
    let (ai, bi, ci, di) = (
        &xi[0..M],
        &xi[M..2 * M],
        &xi[2 * M..3 * M],
        &xi[3 * M..4 * M],
    );
    let (w1r, w1i, w2r) = (&t.r[0][..M], &t.i[0][..M], &t.r[1][..M]);
    let (w2i, w3r, w3i) = (&t.i[1][..M], &t.r[2][..M], &t.i[2][..M]);
    for (p, (or, oi)) in yr[..N]
        .as_chunks_mut::<4>()
        .0
        .iter_mut()
        .zip(yi[..N].as_chunks_mut::<4>().0.iter_mut())
        .enumerate()
    {
        let (apcr, apci, amcr, amci) = (ar[p] + cr[p], ai[p] + ci[p], ar[p] - cr[p], ai[p] - ci[p]);
        let (bpdr, bpdi, bmdr, bmdi) = (br[p] + dr[p], bi[p] + di[p], br[p] - dr[p], bi[p] - di[p]);
        let (t1r, t1i, t2r, t2i) = (amcr + bmdi, amci - bmdr, apcr - bpdr, apci - bpdi);
        let (t3r, t3i) = (amcr - bmdi, amci + bmdr);
        or[0] = apcr + bpdr;
        or[1] = w1r[p] * t1r - w1i[p] * t1i;
        or[2] = w2r[p] * t2r - w2i[p] * t2i;
        or[3] = w3r[p] * t3r - w3i[p] * t3i;
        oi[0] = apci + bpdi;
        oi[1] = w1r[p] * t1i + w1i[p] * t1r;
        oi[2] = w2r[p] * t2i + w2i[p] * t2r;
        oi[3] = w3r[p] * t3i + w3i[p] * t3r;
    }
}

/// On split real / imaginary arrays of 1024: the result is left in (tr, ti); (re, im) is overwritten.
pub fn fft1024(re: &mut [f32], im: &mut [f32], tr: &mut [f32], ti: &mut [f32]) {
    let t = twiddles();
    let (re, im, tr, ti) = (&mut re[..N], &mut im[..N], &mut tr[..N], &mut ti[..N]);
    pass_first(re, im, tr, ti, t);
    pass::<256, 4>(tr, ti, re, im, 256, t);
    pass::<64, 16>(re, im, tr, ti, 256 + 64, t);
    pass::<16, 64>(tr, ti, re, im, 256 + 64 + 16, t);
    pass::<4, 256>(re, im, tr, ti, 0, t);
}

/// The same on one array, in place.
#[cfg(feature = "tx")] // the transmitter's alone
pub fn fft1024_complex(x: &mut [Cf]) {
    let mut re = [0f32; N];
    let mut im = [0f32; N];
    let mut tr = [0f32; N];
    let mut ti = [0f32; N];
    for i in 0..N {
        re[i] = x[i].re;
        im[i] = x[i].im;
    }
    fft1024(&mut re, &mut im, &mut tr, &mut ti);
    for i in 0..N {
        x[i] = Cf::new(tr[i], ti[i]);
    }
}
