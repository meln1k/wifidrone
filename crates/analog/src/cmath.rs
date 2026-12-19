//! What the C++ decoder takes from its library and Rust's std has otherwise or not at all: C's IEEE remainder and
//! frexp, and std::min / max / clamp with their own way round (which of two is taken where neither is less, and NaN).
//! Each to the bit, so that the port's pictures are the C++'s. (std::complex<float> is dsp's Cf.)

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
