//! Four floats as one value (fpvDROID's vec.h v4f / f4), kept in one SSE register on x86-64: written as `[f32; 4]` lanes,
//! LLVM left the resampler's taps scalar (it may not reorder float sums, and its SLP pass gave up), 3x slower than the
//! C++. Lane-wise arithmetic only, so the sums keep the C++'s order. Elsewhere a plain array.

use std::ops::{Add, AddAssign, Mul, Sub};

#[cfg(target_arch = "x86_64")]
mod imp {
    // SAFETY (every `unsafe` here): SSE and SSE2 are part of x86-64 itself, so their intrinsics are always there; the
    // two stores write 16 bytes into a local array of 16, which storeu needs no alignment for.
    use std::arch::x86_64::*;

    #[derive(Clone, Copy, Debug)]
    pub struct F4(pub(super) __m128);

    impl F4 {
        #[inline(always)]
        pub fn new(a: [f32; 4]) -> F4 {
            F4(unsafe { _mm_set_ps(a[3], a[2], a[1], a[0]) })
        }
        #[inline(always)]
        pub fn splat(v: f32) -> F4 {
            F4(unsafe { _mm_set1_ps(v) })
        }
        #[inline(always)]
        pub fn to_array(self) -> [f32; 4] {
            let mut o = [0f32; 4];
            unsafe { _mm_storeu_ps(o.as_mut_ptr(), self.0) };
            o
        }
        #[inline(always)]
        pub(crate) fn add(self, o: F4) -> F4 {
            F4(unsafe { _mm_add_ps(self.0, o.0) })
        }
        #[inline(always)]
        pub(crate) fn sub(self, o: F4) -> F4 {
            F4(unsafe { _mm_sub_ps(self.0, o.0) })
        }
        #[inline(always)]
        pub(crate) fn mul(self, o: F4) -> F4 {
            F4(unsafe { _mm_mul_ps(self.0, o.0) })
        }
        #[inline(always)]
        pub fn min(self, o: F4) -> F4 {
            F4(unsafe { _mm_min_ps(self.0, o.0) })
        }
        #[inline(always)]
        pub fn max(self, o: F4) -> F4 {
            F4(unsafe { _mm_max_ps(self.0, o.0) })
        }
        /// Each lane truncated to an integer (in range: the caller clips first).
        #[inline(always)]
        pub fn trunc_i32(self) -> [i32; 4] {
            let v = unsafe { _mm_cvttps_epi32(self.0) };
            let mut o = [0i32; 4];
            unsafe { _mm_storeu_si128(o.as_mut_ptr().cast(), v) };
            o
        }
        #[inline(always)]
        pub(crate) fn div(self, o: F4) -> F4 {
            F4(unsafe { _mm_div_ps(self.0, o.0) })
        }
        /// Four rows of four into four columns.
        #[inline(always)]
        pub fn transpose(r: [F4; 4]) -> [F4; 4] {
            unsafe {
                let t0 = _mm_unpacklo_ps(r[0].0, r[1].0);
                let t1 = _mm_unpacklo_ps(r[2].0, r[3].0);
                let t2 = _mm_unpackhi_ps(r[0].0, r[1].0);
                let t3 = _mm_unpackhi_ps(r[2].0, r[3].0);
                [
                    F4(_mm_movelh_ps(t0, t1)),
                    F4(_mm_movehl_ps(t1, t0)),
                    F4(_mm_movelh_ps(t2, t3)),
                    F4(_mm_movehl_ps(t3, t2)),
                ]
            }
        }
    }
}

#[cfg(not(target_arch = "x86_64"))]
mod imp {
    #[derive(Clone, Copy, Debug)]
    pub struct F4(pub(super) [f32; 4]);

    impl F4 {
        #[inline(always)]
        pub fn new(a: [f32; 4]) -> F4 {
            F4(a)
        }
        #[inline(always)]
        pub fn splat(v: f32) -> F4 {
            F4([v; 4])
        }
        #[inline(always)]
        pub fn to_array(self) -> [f32; 4] {
            self.0
        }
        #[inline(always)]
        fn zip(self, o: F4, f: impl Fn(f32, f32) -> f32) -> F4 {
            F4([
                f(self.0[0], o.0[0]),
                f(self.0[1], o.0[1]),
                f(self.0[2], o.0[2]),
                f(self.0[3], o.0[3]),
            ])
        }
        #[inline(always)]
        pub(crate) fn add(self, o: F4) -> F4 {
            self.zip(o, |a, b| a + b)
        }
        #[inline(always)]
        pub(crate) fn sub(self, o: F4) -> F4 {
            self.zip(o, |a, b| a - b)
        }
        #[inline(always)]
        pub(crate) fn mul(self, o: F4) -> F4 {
            self.zip(o, |a, b| a * b)
        }
        #[inline(always)]
        pub fn min(self, o: F4) -> F4 {
            self.zip(o, |a, b| if a < b { a } else { b })
        }
        #[inline(always)]
        pub fn max(self, o: F4) -> F4 {
            self.zip(o, |a, b| if a > b { a } else { b })
        }
        #[inline(always)]
        pub fn trunc_i32(self) -> [i32; 4] {
            self.0.map(|v| v as i32)
        }
        #[inline(always)]
        pub(crate) fn div(self, o: F4) -> F4 {
            self.zip(o, |a, b| a / b)
        }
        #[inline(always)]
        pub fn transpose(r: [F4; 4]) -> [F4; 4] {
            std::array::from_fn(|c| F4(std::array::from_fn(|k| r[k].0[c])))
        }
    }
}

pub use imp::F4;

impl Default for F4 {
    #[inline(always)]
    fn default() -> Self {
        F4::splat(0.0)
    }
}

impl F4 {
    #[inline(always)]
    pub fn load(s: &[f32]) -> F4 {
        F4::new(s[..4].try_into().unwrap())
    }
    #[inline(always)]
    pub fn store(self, d: &mut [f32]) {
        d[..4].copy_from_slice(&self.to_array());
    }
    /// max(x, -x), each lane (the C++'s vabs)
    #[inline(always)]
    pub fn abs4(self) -> F4 {
        self.max(-self)
    }
    /// (v0 + v1) + (v2 + v3)
    #[inline(always)]
    pub fn sum(self) -> f32 {
        let a = self.to_array();
        (a[0] + a[1]) + (a[2] + a[3])
    }
}

impl Add for F4 {
    type Output = F4;
    #[inline(always)]
    fn add(self, o: F4) -> F4 {
        F4::add(self, o)
    }
}
impl AddAssign for F4 {
    #[inline(always)]
    fn add_assign(&mut self, o: F4) {
        *self = F4::add(*self, o);
    }
}
impl Sub for F4 {
    type Output = F4;
    #[inline(always)]
    fn sub(self, o: F4) -> F4 {
        F4::sub(self, o)
    }
}
impl Mul for F4 {
    type Output = F4;
    #[inline(always)]
    fn mul(self, o: F4) -> F4 {
        F4::mul(self, o)
    }
}
impl std::ops::Div for F4 {
    type Output = F4;
    #[inline(always)]
    fn div(self, o: F4) -> F4 {
        F4::div(self, o)
    }
}
impl std::ops::Neg for F4 {
    type Output = F4;
    #[inline(always)]
    fn neg(self) -> F4 {
        F4::new(self.to_array().map(|v| -v))
    }
}
impl Mul<f32> for F4 {
    type Output = F4;
    #[inline(always)]
    fn mul(self, k: f32) -> F4 {
        F4::mul(self, F4::splat(k))
    }
}
