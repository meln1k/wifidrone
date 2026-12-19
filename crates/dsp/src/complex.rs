//! A complex float, laid out as C++'s `std::complex<float>` (re, im). Complex times complex is (ac - bd, ad + bc), as
//! libstdc++ gives it for finite values (and always under -ffast-math); times or over a float, each part on its own.

use std::ops::{Add, AddAssign, Div, Mul, MulAssign, Neg, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct Cf {
    pub re: f32,
    pub im: f32,
}

impl Cf {
    #[inline(always)]
    pub const fn new(re: f32, im: f32) -> Cf {
        Cf { re, im }
    }
    /// r exp(i theta): std::polar
    #[inline(always)]
    pub fn polar(r: f32, theta: f32) -> Cf {
        Cf::new(r * theta.cos(), r * theta.sin())
    }
    /// |z|^2: std::norm
    #[inline(always)]
    pub fn norm(self) -> f32 {
        self.re * self.re + self.im * self.im
    }
    /// std::abs (cabsf: hypotf)
    #[inline(always)]
    pub fn abs(self) -> f32 {
        self.re.hypot(self.im)
    }
    /// std::arg
    #[inline(always)]
    pub fn arg(self) -> f32 {
        self.im.atan2(self.re)
    }
    #[inline(always)]
    pub fn conj(self) -> Cf {
        Cf::new(self.re, -self.im)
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
impl Neg for Cf {
    type Output = Cf;
    #[inline(always)]
    fn neg(self) -> Cf {
        Cf::new(-self.re, -self.im)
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
impl Mul<f32> for Cf {
    type Output = Cf;
    #[inline(always)]
    fn mul(self, k: f32) -> Cf {
        Cf::new(self.re * k, self.im * k)
    }
}
impl Div<f32> for Cf {
    type Output = Cf;
    #[inline(always)]
    fn div(self, k: f32) -> Cf {
        Cf::new(self.re / k, self.im / k)
    }
}
