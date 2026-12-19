//! What the C++ decoder takes from its library and Rust's std has otherwise or not at all: C's IEEE remainder and
//! frexp, std::min / max / clamp with their own way round (which of two is taken where neither is less, and NaN),
//! and std::complex<float> with libstdc++'s arithmetic. Each to the bit, so that the port's pictures are the C++'s.

use std::ops::{Add, AddAssign, Div, Mul, MulAssign, Neg, Sub};

mod c {
    extern "C" {
        pub fn remainder(x: f64, y: f64) -> f64;
        pub fn frexp(x: f64, e: *mut std::ffi::c_int) -> f64;
    }
}

/// C's remainder(x, y): x less the multiple of y nearest to it (ties to even), in -y/2 ..= y/2.
#[inline]
pub fn remainder(x: f64, y: f64) -> f64 {
    // SAFETY: a pure libm function of two doubles.
    unsafe { c::remainder(x, y) }
}

/// The exponent C's frexp gives: x = m 2^e with m in [0.5, 1).
#[inline]
pub fn frexp_exp(x: f64) -> i32 {
    let mut e: std::ffi::c_int = 0;
    // SAFETY: e is a local the call writes.
    unsafe { c::frexp(x, &mut e) };
    e
}

/// std::min(a, b): b where b < a, else a.
#[inline(always)]
pub fn min<T: PartialOrd>(a: T, b: T) -> T {
    if b < a {
        b
    } else {
        a
    }
}

/// std::max(a, b): b where a < b, else a.
#[inline(always)]
pub fn max<T: PartialOrd>(a: T, b: T) -> T {
    if a < b {
        b
    } else {
        a
    }
}

/// std::clamp(v, lo, hi)
#[inline(always)]
pub fn clamp<T: PartialOrd>(v: T, lo: T, hi: T) -> T {
    if v < lo {
        lo
    } else if hi < v {
        hi
    } else {
        v
    }
}

/// std::lround of a double (half away from zero)
#[inline(always)]
pub fn lround(x: f64) -> i64 {
    x.round() as i64
}

/// std::complex<float>, laid out as it (re, im). Products and quotients as libstdc++ makes them: complex times
/// complex is (ac - bd, ad + bc), times or over a float each part on its own.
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
    /// std::norm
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
    /// std::polar(1.f, theta)
    #[inline(always)]
    pub fn unit(theta: f32) -> Cf {
        Cf::new(theta.cos(), theta.sin())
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
