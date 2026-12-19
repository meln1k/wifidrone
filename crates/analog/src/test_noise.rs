//! Noise that is the same from run to run, for the unit tests (fpvDROID native/tests/decoder_tests.h): numbers spread
//! evenly over [0, 1) (xorshift), and pairs of normal ones with the standard deviation sd (Box-Muller).

pub struct Noise(pub u64);

impl Noise {
    pub fn uniform(&mut self) -> f64 {
        let x = &mut self.0;
        *x ^= *x << 13;
        *x ^= *x >> 7;
        *x ^= *x << 17;
        (*x >> 11) as f64 * (1.0 / 9007199254740992.0)
    }
    pub fn normal2(&mut self, sd: f64) -> (f64, f64) {
        let r = sd * (-2.0 * (1.0 - self.uniform()).ln()).sqrt();
        let ph = 2.0 * std::f64::consts::PI * self.uniform();
        (r * ph.cos(), r * ph.sin())
    }
}
