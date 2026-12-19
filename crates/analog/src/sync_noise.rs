//! How noisy the sync is (fpvDROID sync_noise.h): the sync path's samples about their own mean where a line is flat,
//! mean square, on the sync tip and on the back porch (the porch as the means of samples half a subcarrier cycle
//! apart, which have next to none of the burst), the smaller of the two, and of the last LINES lines' the one in the
//! middle. Against the sync depth that is the sync's snr, which the colour and the front end's channel filter go by,
//! each through a NoisyLatch of its own.

use crate::cmath::{lround, max, min};
use crate::rings::SyncSamples;

pub struct SyncNoise {
    var: [f32; Self::LINES],
    /// var's last n readings, in order
    sorted: [f32; Self::LINES],
    n: usize,
    at: usize,
}

impl Default for SyncNoise {
    fn default() -> Self {
        SyncNoise {
            var: [0.0; Self::LINES],
            sorted: [0.0; Self::LINES],
            n: 0,
            at: 0,
        }
    }
}

impl SyncNoise {
    /// Of the last LINES lines' readings, the middle one; judged on every EVERY lines.
    pub const LINES: usize = 256;
    pub const EVERY: usize = 32;
    /// The porch's pairs lose some of the noise with the burst: put back, so that the same noise reads as before.
    const SCALE: f32 = 1.25 * 1.25;

    /// The lock is lost: the measure starts over.
    pub fn restart(&mut self) {
        self.n = 0;
    }

    /// The line that began at ls has ended: its sync tip and back porch are measured (fsc: the colour subcarrier,
    /// Hz). False: it is not in the ring.
    pub fn line(&mut self, s: &SyncSamples, ls: f64, fs: f64, fsc: f64) -> bool {
        let us = 1e-6 * fs;
        let half = lround(fs / (2.0 * fsc));
        let (Some(tip), Some(porch)) = (
            Self::flat(s, ls + 1.5 * us, ls + 4.2 * us, 0),
            Self::flat(s, ls + 5.6 * us, ls + 8.0 * us, half),
        ) else {
            return false;
        };
        let v = Self::SCALE * min(tip, porch);
        let mut n = self.n;
        if n == Self::LINES {
            // the ring is full: the reading this one replaces leaves the order
            let old = self.var[self.at];
            let i = min(self.sorted[..n].partition_point(|&x| x < old), n - 1);
            self.sorted.copy_within(i + 1..n, i);
            n -= 1;
        }
        let j = self.sorted[..n].partition_point(|&x| !(v < x));
        self.sorted.copy_within(j..n, j + 1);
        self.sorted[j] = v;
        self.var[self.at] = v;
        self.at = (self.at + 1) % Self::LINES;
        self.n = min(self.n + 1, Self::LINES);
        true
    }

    /// Another EVERY lines are in since this was last true: time to judge by snr().
    pub fn round(&self) -> bool {
        self.at.is_multiple_of(Self::EVERY)
    }

    /// The sync depth over the noise; 0: not known. window: of how many of the last lines (at most LINES).
    pub fn snr(&self, depth: f32, window: usize) -> f32 {
        if self.n < Self::EVERY || !(depth > 0.05) {
            return 0.0;
        }
        let m = min(min(self.n, window), Self::LINES);
        let mid = if m == self.n {
            self.sorted[m / 2]
        } else {
            self.median_of_last(m)
        };
        depth / max(mid, 1e-6).sqrt()
    }

    /// The middle one of the last m readings, fewer than all of them: taken afresh.
    fn median_of_last(&self, m: usize) -> f32 {
        let mut v = [0f32; Self::LINES];
        for (k, x) in v[..m].iter_mut().enumerate() {
            *x = self.var[(self.at + Self::LINES - 1 - k) % Self::LINES];
        }
        let v = &mut v[..m];
        v.sort_by(|a, b| a.total_cmp(b));
        v[m / 2]
    }

    /// The mean square of the samples [from, to) about their mean; gap > 0: of the means of two samples that far apart.
    fn flat(s: &SyncSamples, from: f64, to: f64, gap: i64) -> Option<f32> {
        let i0 = lround(from);
        let i1 = lround(to) - gap;
        if i1 <= i0 || !s.has(i0, i1 + gap) {
            return None;
        }
        let (mut sum, mut sq) = (0f32, 0f32);
        for i in i0..i1 {
            let x = if gap > 0 {
                0.5 * (s.at(i) + s.at(i + gap))
            } else {
                s.at(i)
            };
            sum += x;
            sq += x * x;
        }
        let cnt = (i1 - i0) as f32;
        Some(max(0.0, sq / cnt - (sum / cnt) * (sum / cnt)))
    }
}

/// Is the sync noisy? By how much of the time lately: noisy once the snr has been under `on` for more than half of
/// it; clean again once it has been over `off` for four fifths.
#[derive(Clone, Copy, Debug)]
pub struct NoisyLatch {
    pub on: f32,
    pub off: f32,
    pub noisy: bool,
    under_on: f32,
    under_off: f32,
}

impl NoisyLatch {
    pub const fn new(on: f32, off: f32) -> Self {
        NoisyLatch {
            on,
            off,
            noisy: false,
            under_on: 0.0,
            under_off: 0.0,
        }
    }
    /// a: this measurement's share of "lately"; a_clean: its share of the "lately" for being clean again.
    pub fn update(&mut self, snr: f32, a: f32, a_clean: f32) -> bool {
        self.under_on += a * ((if snr < self.on { 1.0 } else { 0.0 }) - self.under_on);
        self.under_off += a_clean * ((if snr < self.off { 1.0 } else { 0.0 }) - self.under_off);
        let was = self.noisy;
        self.noisy = if self.noisy {
            !(self.under_off < 0.2)
        } else {
            self.under_on > 0.5
        };
        if self.noisy && !was {
            self.under_off = max(self.under_off, self.under_on);
        }
        self.noisy
    }
    pub fn reset(&mut self) {
        self.noisy = false;
        self.under_on = 0.0;
        self.under_off = 0.0;
    }
    /// Noisy, as if it had been all along.
    pub fn set_noisy(&mut self) {
        self.noisy = true;
        self.under_on = 1.0;
        self.under_off = 1.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Noisy or not goes by how much of the time (fpvDROID weak_signal_tests.cpp, noisy_by_how_much_of_the_time): one
    /// noisy moment in ten is not noise; noisy most of the time is, after some thirty measurements at a fiftieth each;
    /// between the two limits it stays what it was; and it is clean again once it has been over the upper one for
    /// four fifths of the time.
    #[test]
    fn noisy_by_how_much_of_the_time() {
        let mut l = NoisyLatch::new(12.0, 16.0);
        let update = |l: &mut NoisyLatch, snr: f32| l.update(snr, 0.02, 0.02);
        for i in 0..300 {
            update(&mut l, if i % 10 == 0 { 5.0 } else { 30.0 });
        }
        assert!(!l.noisy);
        let mut n = 0;
        while !l.noisy && n < 1000 {
            update(&mut l, 5.0);
            n += 1;
        }
        assert!(l.noisy && n > 20 && n < 40, "{n}");
        for _ in 0..300 {
            update(&mut l, 14.0);
        }
        assert!(l.noisy);
        n = 0;
        while l.noisy && n < 1000 {
            update(&mut l, 30.0);
            n += 1;
        }
        assert!(!l.noisy && n > 60 && n < 100, "{n}");
    }
}
