//! The colour reference (fpvDROID burst_lock.h): a per-line PLL on the burst tracks the transmitter's subcarrier
//! phase against the free-running oscillator the bursts are measured with, and a colour killer says whether there is
//! colour to decode. PAL: the burst's +-45 degree swing gives each line's V switch. A noisy NTSC signal's bursts are
//! averaged over many lines instead (Way::Mean), its colour drawn calm and paler.

use crate::cmath::{lround, max, min, remainder};
use crate::sync_noise::NoisyLatch;
use dsp::Cf;
use std::f64::consts::PI;

/// A line's burst: its mean against the free-running oscillator, MHz, and the colour path's noise over it.
#[derive(Clone, Copy, Debug, Default)]
pub struct Burst {
    pub mean: Cf,
    pub noise: f32,
}

/// How calm a noisy signal's colour is drawn: U and V smoothed down the field (share: the line's own share; 0: not
/// calm) and along the line (cells either side).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Calm {
    pub share: f32,
    pub cells: i32,
}

/// What the burst lock makes of a line: whether it is in colour, and the reference its colour is drawn against.
#[derive(Clone, Copy, Debug, Default)]
pub struct LineColour {
    pub on: bool,
    /// PAL: its V is switched
    pub v_switched: bool,
    /// the reference phase after its burst, rad ...
    pub phase: f64,
    /// ... and the burst amplitude its colour is drawn against, MHz
    pub size: f32,
    pub calm: Calm,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Way {
    Each,
    Cut,
    Mean,
}

const SNR_OFF: f32 = 12.0;
const SNR_ON: f32 = 16.0;
const LINES: i32 = 128;
const MIN: i32 = 32;
const ON: f32 = 0.4;
const OFF: f32 = 0.25;
const STEP: f64 = 0.05;
const DRIFT: f64 = 0.0005;
const NOISE: f32 = 0.3;
const BURST_ON: f32 = 3.0;
const BURST_OFF: f32 = 2.0;
const MEAN_CALM: Calm = Calm {
    share: 0.1,
    cells: 3,
};
const EACH_CALM: Calm = Calm {
    share: 0.3,
    cells: 2,
};
const EACH_HI: f32 = 50.0;
const EACH_LO: f32 = 30.0;

#[derive(Clone, Copy)]
struct BurstsOverNoise {
    power: f32,
    noise: f32,
    lines: i32,
    clean: bool,
}

impl BurstsOverNoise {
    const fn new() -> Self {
        BurstsOverNoise {
            power: 0.0,
            noise: 0.0,
            lines: 0,
            clean: true,
        }
    }
    fn add(&mut self, b: Cf, line_noise: f32) {
        self.lines = min(self.lines + 1, LINES);
        let a = 1.0 / self.lines as f32;
        self.power += a * (b.norm() - self.power);
        self.noise += a * (line_noise - self.noise);
        if self.lines >= MIN {
            self.clean = self.power >= (if self.clean { BURST_OFF } else { BURST_ON }) * self.noise;
        }
    }
}

pub struct BurstLock {
    can_average: bool,
    pal: bool,
    noise: NoisyLatch,
    phase: f64,
    dphi: f64,
    last_line: i64,
    mag: f32,
    err: f32,
    size: f32,
    snr: f32,
    on: bool,
    good: i32,
    bursts: BurstsOverNoise,
    mean: bool,
    z: Cf,
    zmag: f32,
    nvar: f32,
    zn: i32,
}

impl BurstLock {
    /// can_average: the decoder has every line's start, found or not (DecoderOpts::hold).
    pub fn new(can_average: bool) -> Self {
        BurstLock {
            can_average,
            pal: false,
            noise: NoisyLatch::new(SNR_OFF, SNR_ON),
            phase: 0.0,
            dphi: 0.0,
            last_line: -1,
            mag: 0.0,
            err: 1.0,
            size: 0.0,
            snr: 0.0,
            on: false,
            good: 0,
            bursts: BurstsOverNoise::new(),
            mean: false,
            z: Cf::default(),
            zmag: 0.0,
            nvar: 0.0,
            zn: 0,
        }
    }

    /// A new standard: no colour until its bursts say so, and no reference yet.
    pub fn set_std(&mut self, pal: bool) {
        self.pal = pal;
        self.on = false;
        self.good = 0;
        self.last_line = -1;
        self.snr = 0.0;
        self.bursts = BurstsOverNoise::new();
    }

    /// How noisy the sync is now (SyncNoise::snr).
    pub fn sync_snr(&mut self, snr: f32) {
        self.noise.update(snr, 0.02, 0.02);
        self.snr = if self.snr > 0.0 {
            self.snr + 0.1 * (snr - self.snr)
        } else {
            snr
        };
    }

    /// The bursts are averaged: a line whose hsync was not found has colour too, if the decoder has its start.
    pub fn averaging(&self) -> bool {
        self.way() == Way::Mean
    }

    fn way(&self) -> Way {
        let can_mean = self.can_average && !self.pal;
        let each = !self.noise.noisy && (!can_mean || self.bursts.clean);
        if each {
            Way::Each
        } else if can_mean {
            Way::Mean
        } else {
            Way::Cut
        }
    }

    pub fn on(&self) -> bool {
        self.on
    }
    pub fn phase(&self) -> f64 {
        self.phase
    }
    pub fn size(&self) -> f32 {
        self.size
    }
    pub fn err(&self) -> f32 {
        self.err
    }

    /// The burst of line `li`: the reference follows it. depth: the sync depth. Is the line in colour, and (PAL) its
    /// V switch.
    pub fn line(&mut self, burst: &Burst, li: i64, depth: f32) -> (bool, bool) {
        let b = burst.mean;
        let mag = b.abs();
        let pred = if self.last_line < 0 {
            b.arg() as f64
        } else {
            self.phase + self.dphi * (li - self.last_line) as f64
        };
        self.bursts.add(b, burst.noise);
        let now = self.way();
        let mean = now == Way::Mean;
        if mean != self.mean {
            self.mean = mean;
            self.z = Cf::default();
            self.zn = 0;
            self.zmag = 0.0;
            self.nvar = 0.0;
        }
        if mean {
            return (self.follow_mean(b, mag, burst.noise, pred, li), false);
        }
        let mut pal_v = false;
        let mut e = (b * Cf::polar(1.0, -pred as f32)).arg() as f64;
        if self.pal {
            // a normal line's burst lands at -45 degrees, a V-switched line's at +45
            pal_v = e > 0.0;
            e += if pal_v { -PI / 4.0 } else { PI / 4.0 };
        }
        if self.last_line < 0 {
            self.phase = pred + e;
            self.dphi = 0.0;
        } else {
            self.phase = pred + 0.2 * e;
            self.dphi += 0.01 * e / max(1, li - self.last_line) as f64;
        }
        self.phase = remainder(self.phase, 2.0 * PI);
        self.note(li, mag, e.abs() as f32);
        self.size = self.mag;
        let ok = now == Way::Each && self.mag > 0.08 * depth && self.err < 0.5;
        (self.killer(ok), pal_v)
    }

    fn follow_mean(&mut self, b: Cf, mag: f32, nv: f32, pred: f64, li: i64) -> bool {
        let d = b * Cf::polar(1.0, -pred as f32);
        self.zn = min(self.zn + 1, LINES);
        let a = 1.0 / self.zn as f32;
        self.z += (d - self.z) * a;
        self.zmag += a * (mag - self.zmag);
        self.nvar += a * (nv - self.nvar);
        let ez = self.z.arg() as f64;
        let step = STEP * ez;
        self.dphi += DRIFT * ez / max(1, li - self.last_line) as f64;
        self.phase = remainder(pred + step, 2.0 * PI);
        self.z *= Cf::polar(1.0, -step as f32);
        self.note(li, mag, d.arg().abs());
        if self.zn < MIN {
            return self.on;
        }
        let coh = if self.zmag > 0.0 {
            min(1.0, self.z.abs() / self.zmag)
        } else {
            0.0
        };
        let on = self.killer(coh > if self.on { OFF } else { ON });
        let s = self.z.norm();
        let share = s / max(s + NOISE * self.nvar, 1e-12);
        self.size = self.z.abs() / max(share, 0.02);
        on
    }

    /// How calm the colour is drawn.
    pub fn calm(&self) -> Calm {
        if self.mean {
            return MEAN_CALM;
        }
        if self.pal || self.snr <= 0.0 || self.snr >= EACH_HI {
            return Calm::default();
        }
        let t = min(1.0, (EACH_HI - self.snr) / (EACH_HI - EACH_LO));
        Calm {
            share: 1.0 - t * (1.0 - EACH_CALM.share),
            cells: lround((t * EACH_CALM.cells as f32) as f64) as i32,
        }
    }

    fn note(&mut self, li: i64, mag: f32, e: f32) {
        self.last_line = li;
        self.mag += 0.05 * (mag - self.mag);
        self.err += 0.05 * (e - self.err);
    }

    /// The colour killer, with hysteresis: on at 40 good bursts' count, off at 0.
    fn killer(&mut self, ok: bool) -> bool {
        self.good = if ok {
            min(self.good + 1, 60)
        } else {
            max(self.good - 2, 0)
        };
        if !self.on && self.good >= 40 {
            self.on = true;
        }
        if self.on && self.good == 0 {
            self.on = false;
        }
        self.on
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The calm after these sync snrs, NTSC or PAL.
    fn calm_at(snrs: &[f32], pal: bool) -> Calm {
        let mut b = BurstLock::new(true);
        b.set_std(pal);
        for &snr in snrs {
            b.sync_snr(snr);
        }
        b.calm()
    }

    /// A moderately noisy signal's colour is still taken line by line, and drawn calm, the more the noisier its sync:
    /// as it comes while the sync's snr is not known and at 50 and over, three tenths of each line's own down the field
    /// and 2 cells either side along it at 30 and under, half way there at 40. By the snr of the last ten judgements
    /// or so: one noisy one does not blur a clean signal's colour. NTSC only. (fpvDROID weak_signal_tests.cpp,
    /// a_moderately_noisy_signal_has_calm_colour)
    #[test]
    fn a_moderately_noisy_signal_has_calm_colour() {
        let at = |snrs: &[f32]| calm_at(snrs, false);
        let (unknown, clean, mid, most, under) =
            (at(&[]), at(&[57.0]), at(&[40.0]), at(&[30.0]), at(&[20.0]));
        assert!(unknown.share == 0.0 && clean.share == 0.0);
        assert!((mid.share - 0.65).abs() < 1e-3 && mid.cells == 1);
        assert!((most.share - 0.3).abs() < 1e-3 && most.cells == 2);
        assert_eq!(under, most);
        assert!(at(&[57.0, 30.0]).share == 0.0 && at(&[57.0, 30.0, 30.0, 30.0, 30.0]).share > 0.5);
        assert_eq!(calm_at(&[30.0], true).share, 0.0);
    }

    /// Line by line wants the bursts themselves clean too, not only the sync. A sync clean enough for line by line,
    /// and bursts of 0.25 MHz: with a thirtieth of their power as the colour path's noise over them, line by line; as
    /// much noise as burst, averaged; 2.5 times the noise, line by line still, having begun so. PAL keeps line by
    /// line. (fpvDROID weak_signal_tests.cpp, the_colour_goes_by_its_bursts_as_well)
    #[test]
    fn the_colour_goes_by_its_bursts_as_well() {
        let averaged = |noise: f32, pal: bool| {
            let mut b = BurstLock::new(true);
            b.set_std(pal);
            for _ in 0..20 {
                b.sync_snr(40.0);
            }
            for li in 0..200 {
                b.line(
                    &Burst {
                        mean: Cf::new(0.25, 0.0),
                        noise,
                    },
                    li,
                    1.5,
                );
            }
            b.averaging()
        };
        let way = |a: bool| if a { "averaged" } else { "line by line" };
        let (clean, snowy, between, pal) = (
            averaged(0.002, false),
            averaged(0.0625, false),
            averaged(0.025, false),
            averaged(0.0625, true),
        );
        eprintln!(
            "  bursts 31 times the noise: {}; as much as the noise: {}; 2.5 times: {}; PAL as much: {}",
            way(clean),
            way(snowy),
            way(between),
            way(pal)
        );
        assert!(!clean && snowy && !between && !pal);
    }
}
