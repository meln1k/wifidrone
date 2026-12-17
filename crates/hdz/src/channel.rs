//! The channel of one antenna as the equalizer's gains, from its scattered pilots: kepyur's estimate, with the comb
//! carrier next to the adapter's DC taken from its neighbours and, in the narrow band, the rotations unwrapped along
//! the channel's mean turn (fpvDROID's: the adapter's DC canceller leaves a notch that turns a comb carrier within a
//! carrier of it by up to 90 degrees, and unwrapping through it took the wrong root now and then).

use crate::band::Band;
use crate::carriers::{comb_carrier, COMB_STEP, EDGE, N_COMB, N_GAINS};

/// The comb carrier with a neighbour each side (1..110) within 1.5 carriers of the adapter's DC at carrier dc.
fn dc_comb(dc: f32) -> Option<usize> {
    let n = ((dc + EDGE as f32) / COMB_STEP as f32).round() as i32;
    (n > 0 && n < N_COMB as i32 - 1 && (comb_carrier(n as usize) as f32 - dc).abs() <= 1.5)
        .then_some(n as usize)
}

/// exp(i t)
#[derive(Clone, Copy)]
struct Turn {
    r: f32,
    i: f32,
}
const NO_TURN: Turn = Turn { r: 1.0, i: 0.0 };

#[inline(always)]
fn half_angle(c: f32, sign_of: f32) -> (f32, f32) {
    (
        (0f32).max((1.0 + c) / 2.0).sqrt(),
        (0f32).max((1.0 - c) / 2.0).sqrt().copysign(sign_of),
    )
}

/// The channel's turn from one comb carrier to the next over the band: the rotations' turns squared (their roots'
/// signs drop out) summed, and its half angle. Mostly the FFT window's place in the prefix.
fn mean_turn(ur: &[f32], ui: &[f32]) -> Turn {
    let (mut sr, mut si) = (0f32, 0f32);
    for n in 0..N_COMB - 1 {
        let ar = ur[n + 1] * ur[n] + ui[n + 1] * ui[n];
        let ai = ui[n + 1] * ur[n] - ur[n + 1] * ui[n];
        sr += ar * ar - ai * ai;
        si += 2.0 * ar * ai;
    }
    let m = (sr * sr + si * si).sqrt();
    let c = if m > 0.0 { sr / m } else { 1.0 };
    let (r, i) = half_angle(c, si);
    Turn { r, i }
}

/// Comb carrier n taken from its two neighbours, each turned one gap towards it by the mean turn t; its amplitude
/// theirs.
fn fill_from_neighbours(n: usize, t: Turn, amp: &mut [f32], ur: &mut [f32], ui: &mut [f32]) {
    let (a, b) = (n - 1, n + 1);
    let (tr, ti) = (t.r, t.i);
    let (t2r, t2i) = (tr * tr - ti * ti, 2.0 * tr * ti);
    let s = if ur[b] * (ur[a] * t2r - ui[a] * t2i) + ui[b] * (ur[a] * t2i + ui[a] * t2r) < 0.0 {
        -1.0
    } else {
        1.0
    };
    let rr = ur[a] * tr - ui[a] * ti + s * (ur[b] * tr + ui[b] * ti);
    let ri = ur[a] * ti + ui[a] * tr + s * (ui[b] * tr - ur[b] * ti);
    let m = (rr * rr + ri * ri).sqrt();
    if m > 0.0 {
        ur[n] = rr / m;
        ui[n] = ri / m;
    }
    amp[n] = (amp[a] + amp[b]) / 2.0;
}

/// The rotations unwrapped over the comb carriers: of each carrier's two roots, the one within pi / 2 of the last one
/// turned on by t.
fn unwrap(ur: &mut [f32], ui: &mut [f32], t: Turn) {
    let (mut pr, mut pi, mut sign) = (ur[0], ui[0], 1f32);
    for n in 1..N_COMB {
        let d = (ur[n] * pr + ui[n] * pi) * t.r + (ui[n] * pr - ur[n] * pi) * t.i;
        pr = ur[n];
        pi = ui[n];
        sign = if d < 0.0 { -sign } else { sign };
        ur[n] *= sign;
        ui[n] *= sign;
    }
}

/// One antenna's channel as channel_gain leaves it, kept between the symbols that share it: per comb carrier the
/// amplitude (one more, the last repeated) and the rotation (ur, ui); per gain (N_GAINS) g = exp(-i rot) / amplitude,
/// and a2, the amplitude squared (worked out only when asked for).
pub struct Gain {
    pub amp: [f32; N_COMB + 1],
    pub ur: [f32; N_COMB],
    pub ui: [f32; N_COMB],
    pub g_re: [f32; N_GAINS],
    pub g_im: [f32; N_GAINS],
    pub a2: [f32; N_GAINS],
}
impl Default for Gain {
    fn default() -> Self {
        Gain {
            amp: [0.0; N_COMB + 1],
            ur: [0.0; N_COMB],
            ui: [0.0; N_COMB],
            g_re: [0.0; N_GAINS],
            g_im: [0.0; N_GAINS],
            a2: [0.0; N_GAINS],
        }
    }
}

/// From the scattered pilots' sums over the channel window (per comb carrier: h2, the pilots squared, summed, and cnt,
/// how many), in `band`, the samples' 0 Hz at carrier dc: the antenna's `Gain`, with its a2 when `with_a2`.
pub fn channel_gain(
    h2r: &[f32],
    h2i: &[f32],
    cnt: &[f32],
    dc: f32,
    band: Band,
    g: &mut Gain,
    with_a2: bool,
) {
    let Gain {
        amp,
        ur,
        ui,
        g_re,
        g_im,
        a2,
    } = g;
    // amplitude sqrt |h2| and rotation exp(i a / 2), a = arg h2 unwrapped over the carriers, without atan2: of the two
    // square roots of h2 / |h2|, the one nearer the last
    let (h2r, h2i, cnt) = (&h2r[..N_COMB], &h2i[..N_COMB], &cnt[..N_COMB]);
    for n in 0..N_COMB {
        let hr = if cnt[n] > 0.0 { h2r[n] / cnt[n] } else { 1.0 };
        let hi = if cnt[n] > 0.0 { h2i[n] / cnt[n] } else { 0.0 };
        let m = (hr * hr + hi * hi).sqrt();
        let c = if m > 0.0 { hr / m } else { 1.0 };
        amp[n] = m.sqrt();
        (ur[n], ui[n]) = half_angle(c, hi);
    }
    let fill = dc_comb(dc);
    let along = band == Band::Narrow;
    let turn = if along || fill.is_some() {
        mean_turn(ur, ui)
    } else {
        NO_TURN
    };
    if let Some(f) = fill {
        fill_from_neighbours(f, turn, amp, ur, ui);
    }
    amp[N_COMB] = amp[N_COMB - 1];
    unwrap(ur, ui, if along { turn } else { NO_TURN });
    // linear in between comb carriers: carrier i of a gap of 8 is multiplied by exp(-i rot) x step^i / amplitude,
    // step the 8th root of the turn to the next comb carrier (three half angles)
    let (mut sr, mut si) = ([0f32; N_COMB], [0f32; N_COMB]);
    for n in 0..N_COMB - 1 {
        sr[n] = ur[n + 1] * ur[n] + ui[n + 1] * ui[n];
        si[n] = ui[n + 1] * ur[n] - ur[n + 1] * ui[n];
    }
    sr[N_COMB - 1] = 1.0;
    si[N_COMB - 1] = 0.0;
    for _ in 0..3 {
        for n in 0..N_COMB {
            (sr[n], si[n]) = half_angle(sr[n], si[n]);
        }
    }
    // the gains of carriers 0-3 and 4-7 of every gap (the second four are the first times step^4)
    for n in 0..N_COMB {
        let da = (amp[n + 1] - amp[n]) / 8.0;
        let (s1r, s1i) = (sr[n], -si[n]);
        let (s2r, s2i) = (s1r * s1r - s1i * s1i, 2.0 * s1r * s1i);
        let (s4r, s4i) = (s2r * s2r - s2i * s2i, 2.0 * s2r * s2i);
        let (mut pr, mut pi) = (ur[n], -ui[n]);
        for i in 0..4 {
            let (qr, qi) = (pr * s4r - pi * s4i, pr * s4i + pi * s4r);
            let inv = 1.0 / (amp[n] + da * i as f32 + 1e-30);
            let inv4 = 1.0 / (amp[n] + da * (i + 4) as f32 + 1e-30);
            g_re[8 * n + i] = pr * inv;
            g_im[8 * n + i] = pi * inv;
            g_re[8 * n + 4 + i] = qr * inv4;
            g_im[8 * n + 4 + i] = qi * inv4;
            let t = pr * s1r - pi * s1i;
            pi = pr * s1i + pi * s1r;
            pr = t;
        }
    }
    if with_a2 {
        for n in 0..N_COMB {
            let da = (amp[n + 1] - amp[n]) / 8.0;
            for i in 0..8 {
                let a = amp[n] + da * i as f32;
                a2[8 * n + i] = a * a;
            }
        }
    }
}
