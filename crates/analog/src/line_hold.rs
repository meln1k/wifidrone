//! Holding the line grid through a weak signal (fpvDROID line_hold.h). The lines are folded around where each line's
//! hsync is due; when fewer than WEAK of the last 64 lines find their own hsync the fold takes over and steers the
//! grid and the levels. While the fold shows nothing either the grid runs on at the line period known from a long
//! stretch of lines, coasting through a dropout; the whole line is folded coarsely too, to follow a signal that has
//! moved (a block of samples lost on the way).

use crate::cmath::{clamp, lround, max, min, remainder};
use crate::fold::Fold;
use crate::rings::{SyncRing, SyncSamples};
use crate::sync_levels::LevelPair;

pub struct Line {
    /// where the line that has ended began, and where the one after it begins
    pub start: f64,
    pub next: f64,
    /// which line it is, as the decoder counts them
    pub idx: i64,
    /// lines since the acquisition
    pub lines: u64,
    /// a line of broad pulses: it stays out of the fold
    pub broad: bool,
    /// the line period, samples
    pub t: f64,
    pub sign: f32,
    pub levels: LevelPair,
    /// the sync's depth over its noise, the last SyncNoise::EVERY lines'; 0: not known
    pub snr: f32,
}

pub struct Verdict {
    pub next: f64,
    pub t: f64,
    pub levels: Option<LevelPair>,
    /// the grid was put where the fold of the whole line has the hsync
    pub rephased: Option<FoldRephase>,
}

/// The line grid moved by the fold of the whole line: by so many samples; whether the fold had what it took for an
/// hsync at the grid (which was none), or nothing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FoldRephase {
    pub by: f64,
    pub had_one: bool,
}

/// What a pulse of an hsync's length is to the grid now.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pulses {
    /// the line's hsync, anywhere in the line PLL's window: the grid follows it
    Steer,
    /// the same, but one further than NEAR_US from the grid is no hsync
    Guarded,
    /// held: within TIGHT_US of the grid it counts as the line's, and steers nothing
    Counted,
}

#[derive(Clone, Copy)]
struct Seen {
    pos: f64,
    tip: f32,
    blank: f32,
}

const FOLD_LINES: i32 = 64;
const FOLD_MIN: i32 = 16;
const FOLD_BEFORE_US: f64 = 7.0;
const FOLD_US: f64 = 21.0;
const LOOK_US: f64 = 4.5;
const HOLD_S: f64 = 0.5;
const STEER: f64 = 1.0 / 16.0;
const WEAK: u32 = 32;
const SURE: u32 = 52;
const CLEAN: u32 = 58;
const STRONG: u32 = 60;
const REF_US: f64 = 0.2;
const REF_MIN_US: f64 = -0.1;
const REF_MAX_US: f64 = 0.5;
const WIDE_STEP: i32 = 4;
const LONG_MIN: u64 = 2000;
const LONG_SPAN: u64 = 65536;
const NEVER: i32 = 1 << 30;
const COAST_LINES: i32 = 128;
const SINGLE_SNR: f32 = 3.0;

pub struct LineHold {
    fs: f64,
    coast_s: f64,
    found: u64,
    grace: u64,
    weak: bool,
    weak_lines: i32,
    weak_ago: i32,
    unseen: i32,
    unsure: i32,
    holds: u64,
    fold: Fold,
    before: i32,
    fold_n: i32,
    fold_due: i32,
    fold_var: f32,
    rf: f64,
    ref_n: i32,
    carry: f64,
    fold_good: bool,
    wide: Fold,
    wide_n: i32,
    wide_at: f64,
    wide_line: i64,
    sure_start: f64,
    base_start: f64,
    mid_start: f64,
    sure_idx: u64,
    base_idx: u64,
    mid_idx: u64,
    t_long: f64,
    long_ok: bool,
}

impl LineHold {
    pub const TIGHT_US: f64 = 1.0;
    pub const NEAR_US: f64 = 1.5;

    /// coast_s: coasting through a dropout, for so many seconds at most; 0: no coasting.
    pub fn new(fs: f64, coast_s: f64) -> Self {
        let mut fold = Fold::default();
        fold.shape(lround(FOLD_US * 1e-6 * fs) as usize, fs, 1, false);
        LineHold {
            fs,
            coast_s,
            found: 0,
            grace: !0,
            weak: false,
            weak_lines: 0,
            weak_ago: NEVER,
            unseen: 0,
            unsure: 0,
            holds: 0,
            fold,
            before: lround(FOLD_BEFORE_US * 1e-6 * fs) as i32,
            fold_n: 0,
            fold_due: 0,
            fold_var: 0.0,
            rf: REF_US * 1e-6 * fs,
            ref_n: 0,
            carry: 0.0,
            fold_good: false,
            wide: Fold::default(),
            wide_n: 0,
            wide_at: 0.0,
            wide_line: 0,
            sure_start: -1.0,
            base_start: -1.0,
            mid_start: -1.0,
            sure_idx: 0,
            base_idx: 0,
            mid_idx: 0,
            t_long: 0.0,
            long_ok: false,
        }
    }

    /// A new standard, with its line period T (samples).
    pub fn set_std(&mut self, t: f64) {
        self.long_ok = false;
        self.wide
            .shape((t / WIDE_STEP as f64) as usize, self.fs, WIDE_STEP, true);
        self.wide_n = 0;
    }

    fn stale(&mut self) {
        self.fold_n = 0;
        self.fold_due = 0;
        self.sure_start = -1.0;
        self.base_start = -1.0;
    }

    fn enter(&mut self) {
        self.weak = true;
        self.holds += 1;
        self.weak_lines = 0;
        self.unseen = 0;
        self.fold_due = 0;
        self.carry = 0.0;
        self.wide_n = 0;
        self.wide_line = 0;
    }

    /// The signal was acquired by the fold of its lines: held from its first line on.
    pub fn acquired(&mut self) {
        self.enter();
        self.grace = 0;
        self.fold_n = 0;
    }

    /// The decoder has moved the grid onto a run of hsyncs somewhere else.
    pub fn jumped(&mut self) {
        self.stale();
        self.weak = false;
        self.grace = !0;
        self.fold_good = false;
        self.unseen = 0;
    }

    pub fn restart(&mut self) {
        self.jumped();
        self.weak_ago = NEVER;
        self.unsure = 0;
        self.found = 0;
    }

    /// A line has ended, its own hsync found or not.
    pub fn count(&mut self, found: bool) {
        self.found = (self.found << 1) | found as u64;
        self.grace <<= 1;
    }

    pub fn pulses(&self) -> Pulses {
        if self.weak {
            Pulses::Counted
        } else if self.fold_good && !self.clean() {
            Pulses::Guarded
        } else {
            Pulses::Steer
        }
    }
    pub fn holding(&self) -> bool {
        self.weak
    }
    pub fn holds(&self) -> u64 {
        self.holds
    }
    /// Holding, or within the last `lines` lines.
    pub fn lately(&self, lines: i32) -> bool {
        self.weak || self.weak_ago < lines
    }
    /// Nearly every line finds its own hsync.
    pub fn clean(&self) -> bool {
        !self.weak && self.found64() >= CLEAN
    }
    /// Nothing has shown the grid to be right for as long as the lock had lasted (between HOLD_S and coast_s): lost.
    /// For how long nothing has shown the grid to be right (seconds), at line period t.
    pub fn unsure_s(&self, t: f64) -> f64 {
        self.unsure as f64 * t / self.fs
    }

    pub fn lost(&self, t: f64, lines: u64) -> bool {
        let lasted = (lines as f64 - self.unsure as f64) * t;
        self.unsure as f64 * t
            > clamp(
                lasted,
                HOLD_S * self.fs,
                max(HOLD_S, self.coast_s) * self.fs,
            )
    }
    /// A dropout: holding, and the fold has shown nothing of the hsync for COAST_LINES lines.
    pub fn coasting(&self) -> bool {
        self.coast_s > 0.0 && self.weak && self.unseen >= COAST_LINES
    }
    /// The transmitter's line period, where a long stretch of lines has shown it (samples).
    pub fn period(&self) -> Option<f64> {
        self.long_ok.then_some(self.t_long)
    }
    pub fn forget_period(&mut self) {
        self.long_ok = false;
    }
    /// How far behind an hsync as the pulses find it the fold has its edge (samples).
    pub fn reference(&self) -> f64 {
        self.rf
    }

    fn single_lines_can(&self, l: &Line) -> bool {
        !(self.coast_s > 0.0) || !(l.snr > 0.0) || l.snr >= SINGLE_SNR
    }
    fn own64(&self) -> u32 {
        self.found.count_ones()
    }
    fn found64(&self) -> u32 {
        (self.found | self.grace).count_ones()
    }

    /// The line goes into the fold, and with a weak signal the fold steers.
    pub fn line(&mut self, s: &SyncSamples, l: &Line) -> Verdict {
        let mut v = Verdict {
            next: l.next,
            t: l.t,
            levels: None,
            rephased: None,
        };
        let found = self.found & 1 != 0;
        if found && !self.weak && self.found64() >= SURE {
            self.sure(l.next, l.idx as u64 + 1);
        }
        self.unsure = if found && self.own64() >= SURE {
            0
        } else {
            min(self.unsure + 1, NEVER)
        };
        if !l.broad {
            self.fold_line(s, l.start, l.sign);
        }
        self.weak_ago = if self.weak {
            0
        } else {
            min(self.weak_ago + 1, NEVER)
        };
        if !self.weak {
            if l.lines >= 64 && self.found64() < WEAK {
                self.go_weak(l, &mut v);
                return v;
            }
            self.fold_due += 1;
            if self.fold_due >= 16 {
                self.fold_due = 0;
                let seen = self.look();
                let us = 1e-6 * self.fs;
                if let Some(sn) = seen {
                    if self.found64() >= CLEAN
                        && sn.pos > REF_MIN_US * us
                        && sn.pos < REF_MAX_US * us
                    {
                        self.ref_n += 1;
                        self.rf += max(0.05, 1.0 / self.ref_n as f64) * (sn.pos - self.rf);
                    }
                }
                self.fold_good = seen.is_some_and(|sn| (sn.pos - self.rf).abs() < 0.5 * us);
                if self.fold_good {
                    self.unsure = 0;
                }
            }
            return v;
        }
        if self.found64() >= STRONG && !self.coasting() && self.single_lines_can(l) {
            self.weak = false;
            self.fold_due = 0;
            self.fold_good = false;
            return v;
        }
        self.weak_lines += 1;
        self.unseen += 1;
        self.wide_fold(s, l.start, l.sign);
        self.fold_due += 1;
        if self.fold_due < 4 {
            return v;
        }
        self.fold_due = 0;
        let seen = self.look();
        let look_wide = if seen.is_some() {
            self.weak_lines % 64 == 0
        } else {
            self.unseen >= 128 && self.unseen % 16 == 0
        };
        if look_wide {
            let off = self.wide_look(l.t);
            match off {
                Some(off) if off.abs() >= LOOK_US * 1e-6 * self.fs => {
                    if self.wide_line != 0
                        && l.idx - self.wide_line >= 32
                        && (off - self.wide_at).abs() < 0.5e-6 * self.fs
                    {
                        self.stale();
                        self.wide_n = 0;
                        self.unseen = 0;
                        self.wide_line = 0;
                        v.rephased = Some(FoldRephase {
                            by: off,
                            had_one: seen.is_some(),
                        });
                        v.next = l.next + off;
                        return v;
                    }
                    if self.wide_line == 0 || (off - self.wide_at).abs() >= 0.5e-6 * self.fs {
                        self.wide_at = off;
                        self.wide_line = l.idx;
                    }
                }
                _ => {
                    if seen.is_some() {
                        self.wide_line = 0;
                    }
                }
            }
        }
        let Some(seen) = seen else { return v };
        self.unseen = 0;
        self.unsure = 0;
        let err = seen.pos - self.rf;
        let c = STEER * err;
        if err.abs() < 0.5e-6 * self.fs {
            self.sure(l.next + c, l.idx as u64 + 1);
        }
        v.t = if self.long_ok {
            self.t_long
        } else {
            l.t + err * (1.0 / 8192.0)
        };
        self.fold_moved(c);
        v.levels = Some(LevelPair {
            tip: l.levels.tip + 0.5 * (seen.tip - l.levels.tip),
            blank: l.levels.blank + 0.5 * (seen.blank - l.levels.blank),
        });
        v.next = l.next + c;
        v
    }

    /// Fewer than half of the lines find their hsync: the fold steers from here on, and the grid and the period go
    /// back to what they were when most lines still found theirs, if that is not long ago.
    fn go_weak(&mut self, l: &Line, v: &mut Verdict) {
        self.enter();
        if self.long_ok {
            v.t = self.t_long;
        }
        let at = l.idx as u64 + 1;
        let mut back =
            self.long_ok && self.sure_start >= 0.0 && at.wrapping_sub(self.sure_idx) <= 256;
        if back {
            let seen = self.look();
            back = !seen.is_some_and(|sn| (sn.pos - self.rf).abs() < 3e-6 * self.fs);
        }
        if back {
            v.next = self.sure_start + at.wrapping_sub(self.sure_idx) as f64 * v.t;
            self.fold_n = 0;
        }
    }

    fn sure(&mut self, start: f64, idx: u64) {
        self.sure_start = start;
        self.sure_idx = idx;
        if self.base_start < 0.0 || idx <= self.base_idx {
            self.base_start = start;
            self.base_idx = idx;
            self.mid_start = -1.0;
            return;
        }
        let span = idx - self.base_idx;
        if span >= LONG_MIN {
            self.t_long = (start - self.base_start) / span as f64;
            self.long_ok = true;
        }
        if self.mid_start < 0.0 && span >= LONG_SPAN / 2 {
            self.mid_start = start;
            self.mid_idx = idx;
        }
        if span >= LONG_SPAN {
            self.base_start = self.mid_start;
            self.base_idx = self.mid_idx;
            self.mid_start = start;
            self.mid_idx = idx;
        }
    }

    fn fold_line(&mut self, s: &SyncSamples, ls: f64, sign: f32) {
        let i0 = lround(ls) - self.before as i64;
        let len = self.fold.v.len();
        if !s.kept(i0) {
            return;
        }
        let a = 1.0 / min(self.fold_n + 1, FOLD_LINES) as f32;
        let mut sq = 0f32;
        let at = i0 as usize & SyncRing::KMASK;
        let ring = &s.ring.v;
        let f = &mut self.fold.v;
        for j in 0..len {
            let d = sign * ring[(at + j) & SyncRing::KMASK] - f[j];
            sq += d * d;
            f[j] += a * d;
        }
        sq /= len as f32;
        self.fold_var = if self.fold_n == 0 {
            0.0
        } else if self.fold_n == 1 {
            sq
        } else {
            self.fold_var + max(a, 1.0 / 16.0) * (sq - self.fold_var)
        };
        self.fold_n = min(self.fold_n + 1, FOLD_LINES);
    }

    fn look(&mut self) -> Option<Seen> {
        if self.fold_n < FOLD_MIN {
            return None;
        }
        let us = 1e-6 * self.fs;
        let w = self.fold.bins(LOOK_US);
        let p = self.fold.pulse(self.before - w, self.before + w);
        let noise = self.fold_noise();
        let p = p?;
        if p.depth < 2.5 * noise {
            return None;
        }
        let pos = p.edge - self.before as f64;
        if (pos - self.rf).abs() > Self::TIGHT_US * us && p.depth < 4.0 * noise {
            return None;
        }
        Some(Seen {
            pos,
            tip: p.tip,
            blank: p.blank,
        })
    }

    fn fold_noise(&self) -> f32 {
        let d = if self.fold_n < FOLD_LINES {
            max(self.fold_n, 1)
        } else {
            2 * FOLD_LINES
        };
        (self.fold_var / d as f32).sqrt()
    }

    /// The grid has been moved by c samples: so has where the fold has everything, the other way.
    fn fold_moved(&mut self, c: f64) {
        self.carry += c;
        let k = self.carry as i32;
        if k == 0 {
            return;
        }
        self.carry -= k as f64;
        let fold = &mut self.fold.v;
        let len = fold.len() as i32;
        if k.abs() >= len {
            self.fold_n = 0;
        } else if k > 0 {
            let k = k as usize;
            let len = len as usize;
            fold.copy_within(k..len, 0);
            let fill = fold[len - k - 1];
            fold[len - k..].fill(fill);
        } else {
            let k = (-k) as usize;
            let len = len as usize;
            fold.copy_within(0..len - k, k);
            let fill = fold[k];
            fold[..k].fill(fill);
        }
    }

    fn wide_fold(&mut self, s: &SyncSamples, ls: f64, sign: f32) {
        let kk = self.wide.v.len();
        let i0 = lround(ls);
        if !s.has(i0, i0 + kk as i64 * WIDE_STEP as i64) {
            return;
        }
        let a = 1.0 / min(self.wide_n + 1, FOLD_LINES) as f32;
        for k in 0..kk {
            let x = s.ring.v[(i0 + k as i64 * WIDE_STEP as i64) as usize & SyncRing::KMASK];
            let w = &mut self.wide.v[k];
            *w += a * (sign * x - *w);
        }
        self.wide_n = min(self.wide_n + 1, FOLD_LINES);
    }

    /// How far from the grid the whole line's fold has an hsync, samples (the nearer way round).
    fn wide_look(&mut self, t: f64) -> Option<f64> {
        if self.wide_n < FOLD_LINES / 2 {
            return None;
        }
        let k1 = self.wide.v.len() as i32 - 1;
        let p = self.wide.pulse(0, k1);
        let noise = (self.fold_var / (2 * FOLD_LINES) as f32).sqrt();
        let p = p?;
        if p.depth < 4.0 * noise || !p.lowest_there() {
            return None;
        }
        Some(remainder(p.edge * WIDE_STEP as f64 - self.rf, t))
    }
}
