//! Diversity "Best": of the adapter's two antennas, one at a time through the one-antenna decoder.
//!
//! A change of antenna damages the frame it falls in (the equalizer's channel is the old antenna's for 32 symbols
//! around it), so the antenna in use is kept while the front end reads it clean, however strong the other is; while
//! it is weak, or nothing is locked, the stronger one is taken, with no minimum time on either.

use crate::resample::AntennaPrep;

#[derive(Default)]
pub struct AntennaSelect {
    prep: AntennaPrep,
    fill: usize,
    sel: usize,
    switches: u64,
    blocks: i32,
    si: [i64; 2],
    sq: [i64; 2],
    sp: [i64; 2],
    mi: [f64; 2],
    mq: [f64; 2],
    di: [i32; 2],
    dq: [i32; 2],
    pw: [f64; 2],
}

impl AntennaSelect {
    /// Pairs per decision (0.1 ms); pairs of each block measured.
    pub const BLOCK: usize = 4096;
    pub const STAT: usize = Self::BLOCK / 8;
    /// The reading under which the antenna may be left, dB; how much more power the other must have, dB; the power's
    /// smoothing per block (0.8 ms).
    pub const WEAK_DB: f32 = 20.0;
    pub const STEP_DB: f32 = 1.5;
    pub const SMOOTH: f64 = 1.0 / 8.0;

    pub fn new() -> Self {
        Self::default()
    }

    /// a, b: the same `pairs` instants of each antenna as the adapter sent them (B not yet delayed), int16 I, Q.
    /// Leaves in `a` the receiving antenna's samples, its own offset taken out; `b` is used as scratch. locked,
    /// reading_db: the front end's state now (`Status::locked`, `Status::ant_snr_db[0]`).
    pub fn process(
        &mut self,
        a: &mut [i16],
        b: &mut [i16],
        pairs: usize,
        locked: bool,
        reading_db: f32,
    ) {
        self.prep.process(b, pairs);
        let mut at = 0;
        let mut left = pairs;
        while left > 0 {
            let m = left.min(Self::BLOCK - self.fill);
            for t in 0..2 {
                let x: &[i16] = if t == 0 {
                    &a[2 * at..2 * (at + m)]
                } else {
                    &b[2 * at..2 * (at + m)]
                };
                let (mut si, mut sq, mut sp) = (0i32, 0i32, 0i64);
                let ms = Self::STAT.saturating_sub(self.fill).min(m);
                for i in 0..ms {
                    let (xi, xq) = (x[2 * i] as i32, x[2 * i + 1] as i32);
                    si += xi;
                    sq += xq;
                    sp += (xi as i64) * (xi as i64) + (xq as i64) * (xq as i64);
                }
                self.si[t] += si as i64;
                self.sq[t] += sq as i64;
                self.sp[t] += sp;
            }
            let (di, dq) = (self.di[self.sel], self.dq[self.sel]);
            let clamp = |v: i32| v.clamp(-32768, 32767) as i16;
            if self.sel == 0 {
                for v in a[2 * at..2 * (at + m)].as_chunks_mut::<2>().0 {
                    v[0] = clamp(v[0] as i32 - di);
                    v[1] = clamp(v[1] as i32 - dq);
                }
            } else {
                for (o, x) in a[2 * at..2 * (at + m)]
                    .as_chunks_mut::<2>()
                    .0
                    .iter_mut()
                    .zip(b[2 * at..2 * (at + m)].as_chunks::<2>().0.iter())
                {
                    o[0] = clamp(x[0] as i32 - di);
                    o[1] = clamp(x[1] as i32 - dq);
                }
            }
            self.fill += m;
            if self.fill == Self::BLOCK {
                self.block_done(locked, reading_db);
            }
            at += m;
            left -= m;
        }
    }

    /// 0 = A, 1 = B.
    pub fn active(&self) -> usize {
        self.sel
    }
    pub fn switches(&self) -> u64 {
        self.switches
    }

    fn block_done(&mut self, locked: bool, reading_db: f32) {
        let first = self.blocks == 0;
        self.blocks = (self.blocks + 1).min(64);
        let k = self.blocks as f64;
        for t in 0..2 {
            let mean_i = self.si[t] as f64 / Self::STAT as f64;
            let mean_q = self.sq[t] as f64 / Self::STAT as f64;
            let p = self.sp[t] as f64 / Self::STAT as f64 - mean_i * mean_i - mean_q * mean_q;
            self.mi[t] += (mean_i - self.mi[t]) / k;
            self.mq[t] += (mean_q - self.mq[t]) / k;
            self.di[t] = self.mi[t].round() as i32;
            self.dq[t] = self.mq[t].round() as i32;
            self.pw[t] = if first {
                p
            } else {
                self.pw[t] + Self::SMOOTH * (p - self.pw[t])
            };
            self.si[t] = 0;
            self.sq[t] = 0;
            self.sp[t] = 0;
        }
        let step = 10f64.powf(Self::STEP_DB as f64 / 10.0);
        if (!locked || reading_db < Self::WEAK_DB)
            && self.pw[1 - self.sel] > step * self.pw[self.sel]
        {
            self.sel = 1 - self.sel;
            self.switches += 1;
        }
        self.fill = 0;
    }
}
