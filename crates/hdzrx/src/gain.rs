//! The adapter's gain during an HDZero watch (fpvDROID radio/hdz_gain.h, measured by kepyur on the T4U).
//!
//! With too little gain a weak signal sits under the ADC's own noise (about 2.4 rms at any gain); with too much the
//! receiver overloads (clean at rms 411, overloaded at 810). So the gain follows the level of the samples (rms in
//! 12-bit ADC units): every 100 ms stretch outside `LOW..HIGH` moves it towards `TARGET` in whole dB, at most `UP`
//! up and `DOWN` down. Every watch starts at `START` and never goes above `TOP`: above about 30 dB the receiver's
//! own noise grows with the gain, and a high gain overloads when a strong signal comes back.

pub struct HdzGain {
    gain: f64,
    max: f64,
}

impl HdzGain {
    pub const TARGET: f64 = 150.0;
    pub const LOW: f64 = 85.0;
    pub const HIGH: f64 = 260.0;
    pub const UP: f64 = 6.0;
    pub const DOWN: f64 = 18.0;
    pub const START: f64 = 12.0;
    pub const TOP: f64 = 36.0;
    pub const STRETCH_S: f64 = 0.1;

    /// `max_db`: the receiver's top gain (`RxCaps::gain_max`).
    pub fn new(max_db: f64) -> Self {
        Self {
            gain: Self::START.min(max_db),
            max: Self::TOP.min(max_db),
        }
    }

    /// One stretch's level; returns the gain to use from now on.
    pub fn update(&mut self, rms: f64) -> f64 {
        if (Self::LOW..=Self::HIGH).contains(&rms) {
            return self.gain;
        }
        let want = 20.0 * (Self::TARGET / rms.max(1e-3)).log10();
        self.gain = (self.gain + want.clamp(-Self::DOWN, Self::UP).round()).clamp(0.0, self.max);
        self.gain
    }

    pub fn gain(&self) -> f64 {
        self.gain
    }
}

/// A bank's level sums: each antenna's I² + Q² over every `STRIDE`-th pair.
#[derive(Clone, Copy, Default, Debug)]
pub struct Looked {
    pub power_a: f64,
    pub power_b: f64,
    pub samples: usize,
}

impl Looked {
    /// The level of the samples summed.
    pub fn read(&self) -> Read {
        let n = self.samples as f64 / HdzLevel::STRIDE as f64;
        Read {
            a: (self.power_a / n).sqrt(),
            b: (self.power_b / n).sqrt(),
        }
    }
}

/// A stretch's level: each antenna's rms. The gain follows the stronger, or that one would overload.
#[derive(Clone, Copy, Default, Debug)]
pub struct Read {
    pub a: f64,
    pub b: f64,
}

impl Read {
    pub fn rms(&self) -> f64 {
        self.a.max(self.b)
    }
}

/// HDZero's level a stretch at a time, summed bank by bank.
#[derive(Default)]
pub struct HdzLevel {
    sum: Looked,
}

impl HdzLevel {
    /// Every so many pairs are looked at (the chip's DC is far under `HdzGain::LOW`).
    pub const STRIDE: usize = 16;

    /// A bank's sums: interleaved I, Q pairs of antenna A and (if used) B, as int16 of the 12-bit value × 16.
    pub fn look(a: &[i16], b: Option<&[i16]>) -> Looked {
        Looked {
            power_a: power(a),
            power_b: b.map_or(0.0, power),
            samples: a.len() / 2,
        }
    }

    pub fn add(&mut self, l: &Looked) {
        self.sum.power_a += l.power_a;
        self.sum.power_b += l.power_b;
        self.sum.samples += l.samples;
    }

    /// The stretch, once `STRETCH_S` of samples at `fs` are in; the next one begins.
    pub fn stretch(&mut self, fs: f64) -> Option<Read> {
        if (self.sum.samples as f64) < HdzGain::STRETCH_S * fs {
            return None;
        }
        let r = self.sum.read();
        self.sum = Looked::default();
        Some(r)
    }
}

/// Auto gain for a watch: `HdzGain` fed only by stretches the chip took wholly at the gain in use. Each bank carries
/// the gain it was taken at (`BankMeta::gain_db`, -1 while a change is under way), so a level read across a change
/// does not count (fpvDROID gain_control.cpp `hdz_bank`).
pub struct AutoGain {
    pick: HdzGain,
    level: HdzLevel,
    step_db: f64,
    read: f64,
}

impl AutoGain {
    /// `max_db`, `step_db`: the receiver's top gain and its step (`RxCaps::gain_max`, `gain_step`).
    pub fn new(max_db: f64, step_db: f64) -> Self {
        Self {
            pick: HdzGain::new(max_db),
            level: HdzLevel::default(),
            step_db,
            read: 0.0,
        }
    }

    pub fn gain(&self) -> f64 {
        self.pick.gain()
    }

    /// The last stretch's level (rms).
    pub fn read(&self) -> f64 {
        self.read
    }

    /// One bank, taken at `bank_db`: the new gain when it should change.
    pub fn bank(&mut self, bank_db: f64, looked: &Looked, fs: f64) -> Option<f64> {
        if bank_db < 0.0 || (bank_db - self.pick.gain()).abs() > self.step_db / 2.0 + 1e-6 {
            return None;
        }
        self.level.add(looked);
        let r = self.level.stretch(fs)?;
        self.read = r.rms();
        let before = self.pick.gain();
        let now = self.pick.update(self.read);
        (now != before).then_some(now)
    }
}

fn power(iq: &[i16]) -> f64 {
    iq.as_chunks::<2>()
        .0
        .iter()
        .step_by(HdzLevel::STRIDE)
        .map(|p| {
            let (i, q) = (p[0] as f64 / 16.0, p[1] as f64 / 16.0);
            i * i + q * q
        })
        .sum()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_gain_moves_towards_the_target_in_bounded_whole_steps() {
        let mut g = HdzGain::new(49.4);
        assert_eq!(g.gain(), 12.0);
        // inside LOW..HIGH: left alone
        assert_eq!(g.update(150.0), 12.0);
        // far too weak: up by UP at most, then stops at TOP
        assert_eq!(g.update(1.0), 18.0);
        for _ in 0..10 {
            g.update(1.0);
        }
        assert_eq!(g.gain(), 36.0);
        // overloaded (rms 1200, 18 dB over the target): down by the whole 18
        assert_eq!(g.update(1200.0), 18.0);
        // 300 rms: 6.02 dB over, rounded to 6
        assert_eq!(g.update(300.0), 12.0);
    }

    #[test]
    fn a_receiver_with_less_range_caps_the_gain() {
        let mut g = HdzGain::new(10.0);
        assert_eq!(g.gain(), 10.0);
        assert_eq!(g.update(1.0), 10.0);
    }

    #[test]
    fn a_stretch_reads_the_rms_of_the_12_bit_values() {
        let mut lv = HdzLevel::default();
        // a constant 100 + 0j on A (×16 as unpacked), 50 + 50j on B: rms 100 and 70.7
        let a: Vec<i16> = (0..2048).flat_map(|_| [1600, 0]).collect();
        let b: Vec<i16> = (0..2048).flat_map(|_| [800, 800]).collect();
        let fs = 2048.0 / HdzGain::STRETCH_S;
        lv.add(&HdzLevel::look(&a, Some(&b)));
        let r = lv.stretch(fs).expect("a whole stretch");
        assert!((r.a - 100.0).abs() < 1e-9);
        assert!((r.b - 50.0 * 2f64.sqrt()).abs() < 1e-9);
        assert!(lv.stretch(fs).is_none());
    }
}
