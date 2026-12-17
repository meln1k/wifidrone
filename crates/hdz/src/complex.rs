//! A complex float, laid out as C++'s `std::complex<float>` (re, im), with the arithmetic `-ffast-math` gives it
//! (no NaN checks in the multiply).

use std::ops::{Add, AddAssign, Mul, MulAssign, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct Cf {
    pub re: f32,
    pub im: f32,
}

impl Cf {
    #[inline(always)]
    pub const fn new(re: f32, im: f32) -> Self {
        Cf { re, im }
    }
    /// |z|^2
    #[inline(always)]
    pub fn norm(self) -> f32 {
        self.re * self.re + self.im * self.im
    }
    #[inline(always)]
    pub fn conj(self) -> Self {
        Cf::new(self.re, -self.im)
    }
    #[inline(always)]
    pub fn scale(self, k: f32) -> Self {
        Cf::new(self.re * k, self.im * k)
    }
    /// r exp(i theta)
    #[inline(always)]
    pub fn polar(r: f32, theta: f32) -> Self {
        Cf::new(r * theta.cos(), r * theta.sin())
    }
}

impl Add for Cf {
    type Output = Cf;
    #[inline(always)]
    fn add(self, o: Cf) -> Cf {
        Cf::new(self.re + o.re, self.im + o.im)
    }
}
impl AddAssign for Cf {
    #[inline(always)]
    fn add_assign(&mut self, o: Cf) {
        *self = *self + o;
    }
}
impl Sub for Cf {
    type Output = Cf;
    #[inline(always)]
    fn sub(self, o: Cf) -> Cf {
        Cf::new(self.re - o.re, self.im - o.im)
    }
}
impl Mul for Cf {
    type Output = Cf;
    #[inline(always)]
    fn mul(self, o: Cf) -> Cf {
        Cf::new(
            self.re * o.re - self.im * o.im,
            self.re * o.im + self.im * o.re,
        )
    }
}
impl MulAssign for Cf {
    #[inline(always)]
    fn mul_assign(&mut self, o: Cf) {
        *self = *self * o;
    }
}

/// A complex double (the front end's sums, the ramp's seeds).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Cd {
    pub re: f64,
    pub im: f64,
}

impl Cd {
    #[inline(always)]
    pub const fn new(re: f64, im: f64) -> Self {
        Cd { re, im }
    }
    #[inline(always)]
    pub fn polar(r: f64, theta: f64) -> Self {
        Cd::new(r * theta.cos(), r * theta.sin())
    }
    #[inline(always)]
    pub fn abs(self) -> f64 {
        self.re.hypot(self.im)
    }
    #[inline(always)]
    pub fn arg(self) -> f64 {
        self.im.atan2(self.re)
    }
}
impl Add for Cd {
    type Output = Cd;
    #[inline(always)]
    fn add(self, o: Cd) -> Cd {
        Cd::new(self.re + o.re, self.im + o.im)
    }
}
impl AddAssign for Cd {
    #[inline(always)]
    fn add_assign(&mut self, o: Cd) {
        *self = *self + o;
    }
}
impl Sub for Cd {
    type Output = Cd;
    #[inline(always)]
    fn sub(self, o: Cd) -> Cd {
        Cd::new(self.re - o.re, self.im - o.im)
    }
}
impl Mul for Cd {
    type Output = Cd;
    #[inline(always)]
    fn mul(self, o: Cd) -> Cd {
        Cd::new(
            self.re * o.re - self.im * o.im,
            self.re * o.im + self.im * o.re,
        )
    }
}
impl MulAssign for Cd {
    #[inline(always)]
    fn mul_assign(&mut self, o: Cd) {
        *self = *self * o;
    }
}
