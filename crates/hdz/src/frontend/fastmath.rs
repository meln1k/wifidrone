//! Angles without branches, so the loops over carriers vectorise.

use std::f64::consts::PI;

pub(super) fn wrap(a: f64) -> f64 {
    a - 2.0 * PI * ((a + PI) / (2.0 * PI)).floor()
}

/// atan2 within 1e-6 rad, an angle wrapped to +-pi, and sin / cos within 1e-7: polynomials without branches.
#[inline(always)]
pub(super) fn atan2_fast(y: f32, x: f32) -> f32 {
    let (ax, ay) = (x.abs(), y.abs());
    let t = ax.min(ay) / (ax.max(ay) + 1e-30);
    let u = t * t;
    let mut r = t
        * (0.999_999_33
            + u * (-0.333_263_74
                + u * (0.198_798_72
                    + u * (-0.134_804_06
                        + u * (0.083_741_55 + u * (-0.036_898_628 + u * 0.007_825_483))))));
    r = if ay > ax { (PI / 2.0) as f32 - r } else { r };
    r = if x < 0.0 { PI as f32 - r } else { r };
    r.copysign(y)
}
#[inline(always)]
pub(super) fn wrap_fast(a: f32) -> f32 {
    a - (2.0 * PI) as f32
        * ((a * (1.0 / (2.0 * PI)) as f32 + if a < 0.0 { -0.5 } else { 0.5 }) as i32 as f32)
}
#[inline(always)]
pub(super) fn sincos_fast(a: f32) -> (f32, f32) {
    // through the half angle, where short polynomials do
    let h = a / 2.0;
    let u = h * h;
    let sh = h
        * (0.999_999_996
            + u * (-0.166_666_58
                + u * (0.008_333_051 + u * (-0.000_198_090_46 + u * 2.605_166_2e-6))));
    let ch = 0.999_999_95
        + u * (-0.499_999_05 + u * (0.041_663_58 + u * (-0.001_385_366_7 + u * 2.315_317_4e-5)));
    (2.0 * sh * ch, 1.0 - 2.0 * sh * sh)
}
