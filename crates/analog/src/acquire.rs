//! Acquisition (fpvDROID acquire.h): what a buffer of the sync path's samples says of the signal, by its pulses
//! (score_pulses: levels from a histogram, pulses of an hsync's length, how many come a line apart) or, for a signal
//! too weak for that, by the fold of its lines (acquire_by_fold). And later, while the lock is poor, whether the
//! signal is plainly the other way up from how it was acquired (UpsideDown).

use crate::cmath::{frexp_exp, lround, max, min, remainder};
use crate::fold::Fold;
use crate::sync_levels::{LevelPair, SyncLevels};
use crate::video_std::{VideoStd, NTSC, PAL};

/// How long a stretch of the sync path acquisition looks at.
pub const ACQ_S: f64 = 0.06;

pub struct PulseScore {
    /// the levels, from a histogram of the buffer
    pub levels: LevelPair,
    /// the share of them that came a line after the one before
    pub score: f32,
    /// ... and the line period by those: the one in the middle (0: none did)
    pub t_us: f64,
}

/// buf read with the polarity sgn. None: no levels, or fewer than 30 such pulses.
pub fn score_pulses(buf: &[f32], fs: f64, sgn: f32) -> Option<PulseScore> {
    let lv = SyncLevels::survey(buf, sgn)?;
    let thr = 0.5 * (lv.tip + lv.blank);
    // each run of samples under the threshold as long as an hsync, by its first sample (none is under before the
    // first; a run still under at the end does not end)
    let mut edges: Vec<f64> = Vec::new();
    let mut ls = 0usize;
    let mut before = false;
    for (i, &x) in buf.iter().enumerate() {
        let under = sgn * x < thr;
        if under && !before {
            ls = i;
        } else if !under && before {
            let w = (i - ls) as f64 / fs * 1e6;
            if w > 3.0 && w < 6.5 {
                edges.push(ls as f64);
            }
        }
        before = under;
    }
    if edges.len() < 30 {
        return None;
    }
    let mut good: Vec<f64> = Vec::new();
    for k in 1..edges.len() {
        let iv = (edges[k] - edges[k - 1]) / fs * 1e6;
        if iv > 62.5 && iv < 65.0 {
            good.push(iv);
        }
    }
    let mut s = PulseScore {
        levels: lv,
        score: good.len() as f32 / (edges.len() - 1) as f32,
        t_us: 0.0,
    };
    if !good.is_empty() {
        good.sort_by(|a, b| a.total_cmp(b));
        s.t_us = good[good.len() / 2];
    }
    Some(s)
}

/// Every step-th sample of buf[from, to) into a fold of K bins (v: each bin's sum, n: of how many).
#[allow(clippy::too_many_arguments)]
fn fold_part(
    v: &mut [f32],
    n: &mut [i32],
    kk: i32,
    buf: &[f32],
    from: usize,
    to: usize,
    step: i32,
    sign: f32,
    t0: f64,
) {
    let mut ph = from as f64 % t0;
    let e = frexp_exp(t0);
    if (step & (step - 1)) != 0 || !(t0 + step as f64 <= 2f64.powi(e)) {
        let mut i = from;
        while i < to {
            let k = min(kk - 1, (ph / step as f64) as i32) as usize;
            v[k] += sign * buf[i];
            n[k] += 1;
            ph += step as f64;
            if ph >= t0 {
                ph -= t0;
            }
            i += step as usize;
        }
        return;
    }
    let st = step as usize;
    let bins = kk as usize;
    let mut i = from;
    while i < to {
        let k0 = (ph / step as f64) as usize;
        let run = min(
            (to - i).div_ceil(st),
            ((t0 - ph) / step as f64).ceil() as usize,
        );
        let own = if k0 < bins { min(run, bins - k0) } else { 0 };
        for j in 0..own {
            v[k0 + j] += sign * buf[i + j * st];
            n[k0 + j] += 1;
        }
        for j in own..run {
            v[bins - 1] += sign * buf[i + j * st];
            n[bins - 1] += 1;
        }
        i += run * st;
        ph += (run * st) as f64;
        ph -= t0;
    }
}

pub const ACQ_PARTS: usize = 8;

pub struct FoldLock {
    /// the standard whose lines fold
    pub std: &'static VideoStd,
    /// how many of the ACQ_PARTS parts have the hsync on one line
    pub parts: i32,
    /// the line period, samples
    pub t: f64,
    /// where the fold has the last hsync in the buffer, samples from its start
    pub edge: f64,
    /// the levels, by the polarity
    pub tip: f32,
    pub blank: f32,
}

/// buf folded, with the polarity sign. std_force: DecoderOpts::std_force. t_known: the line period of the standard
/// std_now's transmitter, where it is known from before.
pub fn acquire_by_fold(
    buf: &[f32],
    fs: f64,
    sign: f32,
    std_force: i32,
    std_now: &'static VideoStd,
    t_known: Option<f64>,
) -> Option<FoldLock> {
    const NEED: i32 = 5;
    let cnt = buf.len();
    let us = 1e-6 * fs;
    let step = max(1, lround(0.2 * us) as i32);
    let part = cnt / ACQ_PARTS;
    let mut got: Option<FoldLock> = None;
    let mut fold = Fold::default();
    for cand in [&NTSC, &PAL] {
        if (std_force == 1 && !std::ptr::eq(cand, &NTSC))
            || (std_force == 2 && !std::ptr::eq(cand, &PAL))
        {
            continue;
        }
        let t0 = match t_known {
            Some(t) if std::ptr::eq(cand, std_now) => t,
            _ => cand.t_us * us,
        };
        let kk = (t0 / step as f64) as i32;
        fold.shape(max(kk, 0) as usize, fs, step, true);
        if kk < fold.bins(40.0) || (part as f64) < 32.0 * t0 {
            continue;
        }
        let mut pos = [0f64; ACQ_PARTS];
        let mut tips = [0f32; ACQ_PARTS];
        let mut blanks = [0f32; ACQ_PARTS];
        let mut ok = [false; ACQ_PARTS];
        for p in 0..ACQ_PARTS {
            fold.v.clear();
            fold.v.resize(kk as usize, 0.0);
            fold.n.clear();
            fold.n.resize(kk as usize, 0);
            fold_part(
                &mut fold.v,
                &mut fold.n,
                kk,
                buf,
                p * part,
                (p + 1) * part,
                step,
                sign,
                t0,
            );
            let hs = fold.pulse(0, kk - 1);
            ok[p] = hs.is_some_and(|h| h.lowest_there());
            if let (true, Some(h)) = (ok[p], hs) {
                pos[p] = h.edge * step as f64;
                tips[p] = h.tip;
                blanks[p] = h.blank;
            }
        }
        // the pulse's place from part to part, unwrapped, and the straight line through it
        let mut u = [0f64; ACQ_PARTS];
        let (mut last, mut sx, mut sy, mut sxx, mut sxy) = (0f64, 0f64, 0f64, 0f64, 0f64);
        let mut n_ok = 0i32;
        let mut prev: Option<usize> = None;
        for p in 0..ACQ_PARTS {
            if !ok[p] {
                continue;
            }
            last = match prev {
                None => pos[p],
                Some(q) => last + remainder(pos[p] - pos[q], t0),
            };
            u[p] = last;
            prev = Some(p);
            n_ok += 1;
            let pf = p as f64;
            sx += pf;
            sy += last;
            sxx += pf * pf;
            sxy += pf * last;
        }
        if n_ok < NEED {
            continue;
        }
        let nf = n_ok as f64;
        let den = nf * sxx - sx * sx;
        let slope = if den > 0.0 {
            (nf * sxy - sx * sy) / den
        } else {
            0.0
        };
        let at0 = (sy - slope * sx) / nf;
        let mut inn = 0i32;
        let (mut tip_m, mut blank_m) = (0f32, 0f32);
        for p in 0..ACQ_PARTS {
            if !ok[p] || (u[p] - (at0 + slope * p as f64)).abs() > 0.5 * us {
                continue;
            }
            inn += 1;
            tip_m += tips[p];
            blank_m += blanks[p];
        }
        if inn < NEED || inn <= got.as_ref().map_or(0, |g| g.parts) || slope.abs() > 1.5 * us {
            continue;
        }
        // each part's place is its middle's: the line through them, on to the buffer's end
        let at_end = at0 + slope * (ACQ_PARTS as f64 - 0.5);
        got = Some(FoldLock {
            std: cand,
            parts: inn,
            t: t0 + slope * t0 / part as f64,
            edge: at_end + t0 * ((cnt as f64 - at_end) / t0).floor(),
            tip: tip_m / inn as f32,
            blank: blank_m / inn as f32,
        });
    }
    got
}

/// A signal acquired upside down: while the lock is poor, a stretch of the sync path is scored both ways up every
/// EVERY_S; when the other way up scores PLAIN or more and better, it is acquired again.
pub struct UpsideDown {
    fs: f64,
    buf: Vec<f32>,
    n: usize,
    skip: usize,
    wait: u64,
}

#[derive(Clone, Copy, Debug)]
pub struct Scores {
    pub own: f32,
    pub other: f32,
}

impl UpsideDown {
    const PLAIN: f32 = 0.8;
    const EVERY_S: f64 = 0.5;
    const STEP: usize = 4;

    pub fn new(fs: f64) -> Self {
        UpsideDown {
            fs: fs / Self::STEP as f64,
            buf: vec![0.0; (ACQ_S * fs / Self::STEP as f64) as usize],
            n: 0,
            skip: 0,
            wait: 0,
        }
    }
    pub fn restart(&mut self) {
        self.n = 0;
    }
    /// The sync path's next samples. poor: the lock is poor now; sign: the polarity the decoder has.
    pub fn feed(&mut self, m: &[f32], poor: bool, sign: f32) -> Option<Scores> {
        let cnt = m.len();
        let waited = min(self.wait, cnt as u64) as usize;
        self.wait -= waited as u64;
        if !poor {
            self.n = 0;
            return None;
        }
        let mut i = waited + if self.n > 0 { self.skip } else { 0 };
        while i < cnt && self.n < self.buf.len() {
            self.buf[self.n] = m[i];
            self.n += 1;
            i += Self::STEP;
        }
        self.skip = i - min(i, cnt);
        if self.n < self.buf.len() {
            return None;
        }
        self.n = 0;
        self.wait = (Self::EVERY_S * self.fs * Self::STEP as f64) as u64;
        let score = |sgn: f32| score_pulses(&self.buf, self.fs, sgn).map_or(0.0, |p| p.score);
        let s = Scores {
            own: score(sign),
            other: score(-sign),
        };
        if s.other >= Self::PLAIN && s.other > s.own {
            return Some(s);
        }
        None
    }
}
