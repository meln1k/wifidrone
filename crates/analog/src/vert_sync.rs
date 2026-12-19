//! The vertical sync of a weak signal (fpvDROID vert_sync.h): each line's two half lines measured by their mean (0:
//! the tip's level, 1: blanking's); a vertical sync is the standard's six half lines (PAL five) nearer the tip, with
//! one nearer blanking either side. Known three lines after the line it began in.

use crate::field_rhythm::FieldStart;
use crate::rings::SyncSamples;
use crate::sync_levels::LevelPair;

#[derive(Default)]
pub struct VertSync {
    q: [f32; 16],
    n: u64,
}

impl VertSync {
    /// So many lines after a field was due is a vertical sync known this way.
    pub const WAIT: i64 = 4;

    pub fn reset(&mut self) {
        self.n = 0;
    }

    #[allow(clippy::too_many_arguments)]
    pub fn line(
        &mut self,
        s: &SyncSamples,
        ls: f64,
        t: f64,
        fs: f64,
        sign: f32,
        levels: LevelPair,
        pal: bool,
        line: i64,
    ) -> Option<FieldStart> {
        let us = 1e-6 * fs;
        let depth = levels.blank - levels.tip;
        for half in 0..2 {
            let h0 = ls + half as f64 * 0.5 * t;
            let i0 = (h0 + 5.5 * us).round() as i64;
            let i1 = (h0 + 26.0 * us).round() as i64;
            let mut q = 1f32;
            if s.has(i0, i1) && depth > 0.02 {
                let mut sum = 0f32;
                let mut c = 0i32;
                let mut i = i0;
                while i < i1 {
                    sum += s.at(i);
                    i += 4;
                    c += 1;
                }
                q = (sign * sum / c as f32 - levels.tip) / depth;
            }
            self.q[(self.n & 15) as usize] = q;
            self.n += 1;
        }
        if self.n < 12 {
            return None;
        }
        let nb: u64 = if pal { 5 } else { 6 };
        let broad = |back: u64| self.q[((self.n - 1 - back) & 15) as usize] < 0.5;
        for even in 0..2u64 {
            let first = 7 - even;
            let mut ok = !broad(first + 1) && !broad(first - nb);
            let mut k = 0;
            while k < nb && ok {
                ok = broad(first - k);
                k += 1;
            }
            if ok {
                return Some(FieldStart {
                    kind: even as i32,
                    line: line - 3,
                });
            }
        }
        None
    }

    /// One of the last line's half lines was a broad pulse.
    pub fn broad(&self) -> bool {
        self.n >= 2
            && (self.q[((self.n - 1) & 15) as usize] < 0.5
                || self.q[((self.n - 2) & 15) as usize] < 0.5)
    }
}
