//! The transmitter's random numbers: its noise and its random points (and the tests' and the replay tool's noise).

/// xoshiro256** seeded by splitmix64: the transmitter's noise and random points (not the C++ tool's mt19937_64).
pub struct Rng {
    s: [u64; 4],
    spare: Option<f64>,
}
impl Rng {
    pub fn new(seed: u64) -> Self {
        let mut z = seed;
        let mut s = [0u64; 4];
        for v in &mut s {
            z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut x = z;
            x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            *v = x ^ (x >> 31);
        }
        Rng { s, spare: None }
    }
    pub fn next_u64(&mut self) -> u64 {
        let r = self.s[1].wrapping_mul(5).rotate_left(7).wrapping_mul(9);
        let t = self.s[1] << 17;
        self.s[2] ^= self.s[0];
        self.s[3] ^= self.s[1];
        self.s[1] ^= self.s[2];
        self.s[0] ^= self.s[3];
        self.s[2] ^= t;
        self.s[3] = self.s[3].rotate_left(45);
        r
    }
    pub fn bits4(&mut self) -> u32 {
        (self.next_u64() >> 60) as u32
    }
    pub fn coin(&mut self) -> bool {
        self.next_u64() >> 63 != 0
    }
    /// Uniform in (-1, 1).
    pub fn unit(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) * (2.0 / (1u64 << 53) as f64) - 1.0
    }
    /// A standard normal value (Marsaglia's polar method, two at a time).
    pub fn normal(&mut self) -> f64 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        loop {
            let (x, y) = (self.unit(), self.unit());
            let r2 = x * x + y * y;
            if r2 > 0.0 && r2 < 1.0 {
                let k = (-2.0 * r2.ln() / r2).sqrt();
                self.spare = Some(y * k);
                return x * k;
            }
        }
    }
}
