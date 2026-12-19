//! The sync levels (fpvDROID sync_levels.h): where the signal's sync tip and its blanking level are, in MHz of
//! discriminator output, and so the threshold its sync pulses are found by. From a histogram of the samples at
//! acquisition (survey) and until the next way has settled (track); sync-gated, on locked picture lines, smoothed
//! over ~64 lines or over 4 while they slide (measure); and after a jump of the whole signal, which an AC-coupled
//! transmitter makes when the picture's brightness changes (look).

use crate::cmath::max;
use crate::rings::SampleRings;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LevelPair {
    /// sync tip and blanking, MHz of discriminator output (by the polarity)
    pub tip: f32,
    pub blank: f32,
}

/// What one line's sync says of the levels (SyncLevels::look).
#[derive(Clone, Copy, Debug, Default)]
pub struct LineLevels {
    /// It is at other levels than the kept ones: these, which the line is drawn against ...
    pub own: Option<LevelPair>,
    /// ... and with this line the kept levels have gone there.
    pub jumped: bool,
}

pub struct SyncLevels {
    /// The polarity: +1 with the sync at the low-frequency end.
    pub sign: f32,
    /// The kept levels, and the threshold half way between them.
    pub tip: f32,
    pub blank: f32,
    pub thr: f32,
    /// Times they have gone to a signal that jumped.
    pub jumps: u64,
    fs: f64,
    follow: bool,
    hist: Vec<u32>,
    hdec: i32,
    hist_count: u64,
    gated: u64,
    fast: i32,
    drift: f32,
    scatter: f32,
    run: i32,
    gap: i32,
    run_tip: f32,
    run_blank: f32,
}

const SETTLE: u64 = 64;
const JUMP_LINES: i32 = 3;
const FAST_LINES: i32 = 128;
const DRIFT_LINES: i32 = 8;
const SCATTER_LINES: i32 = 32;
const SLIDE_SIGMAS: f32 = 3.0;
const BINS: i32 = 800;
const LO: f64 = -8.0;
const HI: f64 = 8.0;

/// Where a line's sync is read, in us from its hsync's leading edge: the tip inside the pulse and the back porch
/// behind it, each with its middle for look()'s two halves, and the front porch ahead of the edge.
pub const TIP_US: [f64; 3] = [1.2, 2.4, 3.6];
pub const PORCH_US: [f64; 3] = [5.8, 7.0, 8.2];
pub const FRONT_US: [f64; 2] = [1.1, 0.4];

impl SyncLevels {
    /// follow: the kept levels go after a signal that jumps (look) and follow one that slides fast (measure).
    pub fn new(fs: f64, follow: bool) -> Self {
        SyncLevels {
            sign: 1.0,
            tip: -1.0,
            blank: 0.0,
            thr: -0.5,
            jumps: 0,
            fs,
            follow,
            hist: vec![0; BINS as usize],
            hdec: 0,
            hist_count: 0,
            gated: 0,
            fast: 0,
            drift: 0.0,
            scatter: 0.0,
            run: 0,
            gap: 0,
            run_tip: 0.0,
            run_blank: 0.0,
        }
    }

    /// The mean of R.luma over [from, to), by the polarity; None when that stretch is not in the ring.
    fn mean(&self, r: &SampleRings, from: f64, to: f64) -> Option<f32> {
        let (i0, i1) = (from as i64, to as i64);
        if !r.has(i0, i1, 0) {
            return None;
        }
        let mut s = 0f32;
        for i in i0..i1 {
            s += r.luma_at(i);
        }
        Some(self.sign * s / (i1 - i0) as f32)
    }

    /// Acquisition: the levels in buf read with the polarity sgn; none when it shows none. Of the buffer alone.
    pub fn survey(buf: &[f32], sgn: f32) -> Option<LevelPair> {
        // (a bin more than the histogram has: a sample outside it is counted there)
        let mut hist = vec![0u32; BINS as usize + 1];
        for &x in buf.iter().step_by(4) {
            let v = sgn * x;
            let b = ((v as f64 - LO) / (HI - LO) * BINS as f64) as i32;
            hist[(b as u32).min(BINS as u32) as usize] += 1; // (under 0: far over, as unsigned)
        }
        let mut total = 0u32;
        for &h in &hist[..BINS as usize] {
            total = total.wrapping_add(h);
        }
        Self::from_hist(&hist, total)
    }

    /// ... and what acquisition settled on.
    pub fn acquired(&mut self, sgn: f32, tip: f32, blank: f32) {
        self.sign = sgn;
        self.tip = tip;
        self.blank = blank;
        self.thr = 0.5 * (self.tip + self.blank);
    }

    /// The levels as measured another way (the fold of many lines). They are the kept ones now, and the sync-gated
    /// measurement counts as settled.
    pub fn set(&mut self, tip: f32, blank: f32) {
        self.tip = tip;
        self.blank = blank;
        self.thr = 0.5 * (self.tip + self.blank);
        self.gated = max(self.gated, SETTLE);
    }

    /// The lock is lost: the sync-gated measurement starts over, and a jump half seen is forgotten.
    pub fn restart(&mut self) {
        self.gated = 0;
        self.run = 0;
        self.gap = 0;
        self.fast = 0;
        self.drift = 0.0;
        self.scatter = 0.0;
        self.hist.fill(0);
    }

    /// The sync-gated measurement has settled. Until it has, every sample of the sync path goes to track().
    pub fn settled(&self) -> bool {
        self.gated >= SETTLE
    }

    pub fn track(&mut self, m: f32) {
        // level tracking histogram (every 8th sample), refreshed every ~40 ms
        self.hdec = self.hdec.wrapping_add(1);
        if self.hdec & 7 != 0 {
            return;
        }
        let v = self.sign * m;
        let b = ((v as f64 - LO) / (HI - LO) * BINS as f64) as i32;
        if (0..BINS).contains(&b) {
            self.hist[b as usize] += 1;
            self.hist_count += 1;
        }
        if self.hist_count >= (self.fs * 0.04 / 8.0) as u64 {
            if let Some(lv) = Self::from_hist(&self.hist, self.hist_count as u32) {
                self.tip = 0.8 * self.tip + 0.2 * lv.tip;
                self.blank = 0.8 * self.blank + 0.2 * lv.blank;
                self.thr = 0.5 * (self.tip + self.blank);
            }
            self.hist.fill(0);
            self.hist_count = 0;
        }
    }

    /// The two levels in the histogram: its lowest peak, and the next one far enough above it.
    fn from_hist(hist: &[u32], total: u32) -> Option<LevelPair> {
        let nb = BINS;
        if total < 1000 {
            return None;
        }
        let mut c = 0u32;
        let (mut p0, mut p1) = (0i32, nb - 1);
        for i in 0..nb {
            c += hist[i as usize];
            if c as f64 >= total as f64 * 0.005 {
                p0 = i;
                break;
            }
        }
        c = 0;
        for i in (0..nb).rev() {
            c += hist[i as usize];
            if c as f64 >= total as f64 * 0.005 {
                p1 = i;
                break;
            }
        }
        if p1 - p0 < 20 {
            return None;
        }
        let mut sm = vec![0f32; nb as usize];
        for i in 0..nb {
            let mut s = 0f32;
            for k in -4..=4 {
                let j = i + k;
                if j >= 0 && j < nb {
                    s += hist[j as usize] as f32;
                }
            }
            sm[i as usize] = s / 9.0;
        }
        let mut mx = 0f32;
        for i in p0..=p1 {
            mx = max(mx, sm[i as usize]);
        }
        let mut peaks: Vec<i32> = Vec::new();
        let dist = max(3, (p1 - p0) / 40);
        for i in p0..=p1 {
            if (sm[i as usize] as f64) < mx as f64 * 0.02 {
                continue;
            }
            let mut ok = true;
            let mut k = -dist;
            while k <= dist && ok {
                let j = i + k;
                if k != 0 && j >= 0 && j < nb && sm[j as usize] > sm[i as usize] {
                    ok = false;
                }
                k += 1;
            }
            if ok && (peaks.is_empty() || i - peaks[peaks.len() - 1] > dist) {
                peaks.push(i);
            }
        }
        if peaks.len() < 2 {
            return None;
        }
        let bw = ((HI - LO) / nb as f64) as f32;
        let tipv = LO as f32 + (peaks[0] as f32 + 0.5) * bw;
        let span = (p1 - p0) as f32 * bw;
        for &pk in &peaks[1..] {
            let v = LO as f32 + (pk as f32 + 0.5) * bw;
            if v - tipv > 0.12 * span {
                return Some(LevelPair {
                    tip: tipv,
                    blank: v,
                });
            }
        }
        None
    }

    /// The lines lately were off the kept levels one way, by more than their scatter makes of their average, by more
    /// than a hundredth of the sync depth, and agree with each other to a tenth of the depth.
    fn sliding(&self) -> bool {
        let d = self.drift.abs();
        let depth = self.blank - self.tip;
        d > 0.01 * depth
            && d * d > SLIDE_SIGMAS * SLIDE_SIGMAS / (2 * DRIFT_LINES - 1) as f32 * self.scatter
            && self.scatter < 0.01 * depth * depth
    }

    /// A locked picture line began at ls, with its sync at the kept levels: they follow it, fast while they slide.
    pub fn measure(&mut self, r: &SampleRings, ls: f64) {
        let us = 1e-6 * self.fs;
        let Some(t) = self.mean(r, ls + TIP_US[0] * us, ls + TIP_US[2] * us) else {
            return;
        };
        let Some(b) = self.mean(r, ls + PORCH_US[0] * us, ls + PORCH_US[2] * us) else {
            return;
        };
        if b - t < 0.05 {
            return;
        }
        let et = t - self.tip;
        let eb = b - self.blank;
        let e = 0.5 * (et + eb);
        let a = if !self.settled() {
            0.1
        } else if self.fast > 0 || (self.follow && self.sliding()) {
            0.25
        } else {
            1.0 / 64.0
        };
        if self.fast > 0 {
            self.fast -= 1;
        }
        self.tip += a * et;
        self.blank += a * eb;
        self.thr = 0.5 * (self.tip + self.blank);
        self.gated += 1;
        // this line into what the next ones go by
        self.scatter += ((e - self.drift) * (e - self.drift) - self.scatter) / SCATTER_LINES as f32;
        self.drift += (e - self.drift) / DRIFT_LINES as f32;
    }

    /// The levels around the hsync of the line that starts at ls: the front porch, the tip's two halves and the back
    /// porch's. None: some of them are not in the rings.
    fn sync_shape(&self, r: &SampleRings, ls: f64) -> Option<[f32; 5]> {
        let us = 1e-6 * self.fs;
        let read = |from: f64, to: f64| self.mean(r, ls + from * us, ls + to * us);
        Some([
            read(-FRONT_US[0], -FRONT_US[1])?,
            read(TIP_US[0], TIP_US[1])?,
            read(TIP_US[1], TIP_US[2])?,
            read(PORCH_US[0], PORCH_US[1])?,
            read(PORCH_US[1], PORCH_US[2])?,
        ])
    }

    /// Does the line that began at ls have its sync at other levels than the kept ones? It does when there is an
    /// hsync at ls by its shape and both its levels are off the kept ones the same way by more than a quarter of the
    /// depth. The JUMP_LINES-th such line in a row at the same new levels moves the kept levels onto them.
    pub fn look(&mut self, r: &SampleRings, ls: f64) -> LineLevels {
        if !self.follow {
            return LineLevels::default();
        }
        let depth = self.blank - self.tip;
        let got = if depth < 0.2 {
            None
        } else {
            self.sync_shape(r, ls)
        };
        let Some([front, t0, t1, b0, b1]) = got else {
            self.run = 0;
            return LineLevels::default();
        };
        let t = 0.5 * (t0 + t1);
        let b = 0.5 * (b0 + b1);
        let pulse = (t1 - t0).abs() < 0.2 * depth
            && (b1 - b0).abs() < 0.2 * depth
            && (front - b).abs() < 0.3 * depth
            && (b - t - depth).abs() < 0.3 * depth;
        if !pulse || (t - self.tip).abs() <= 0.25 * depth || (b - self.blank).abs() <= 0.25 * depth
        {
            if pulse {
                self.run = 0;
            } else {
                self.gap += 1;
                if self.gap > 4 {
                    self.run = 0;
                }
            }
            return LineLevels::default();
        }
        self.gap = 0;
        if self.run > 0
            && (t - self.run_tip).abs() < 0.25 * depth
            && (b - self.run_blank).abs() < 0.25 * depth
        {
            self.run += 1;
            self.run_tip += (t - self.run_tip) / self.run as f32;
            self.run_blank += (b - self.run_blank) / self.run as f32;
        } else {
            self.run = 1;
            self.run_tip = t;
            self.run_blank = b;
        }
        let mut line = LineLevels {
            own: Some(LevelPair { tip: t, blank: b }),
            jumped: false,
        };
        if self.run >= JUMP_LINES {
            self.tip = self.run_tip;
            self.blank = self.run_blank;
            self.thr = 0.5 * (self.tip + self.blank);
            self.run = 0;
            self.fast = FAST_LINES;
            self.drift = 0.0;
            self.jumps += 1;
            line.jumped = true;
        }
        line
    }
}
