//! Pixels as RGBX words (bytes R, G, B, X from the low end): the conversion at the end of the loops that draw a line
//! (fpvDROID pixels.h). The C++ takes four at a time; every step is the same for each, so here one at a time.

/// A value (0..1) to clamp(z * 255, 0, 255) truncated to a byte.
#[inline(always)]
pub fn byte_of(z: f32) -> u32 {
    let mut z = z * 255.0;
    z = if z < 0.0 { 0.0 } else { z };
    z = if 255.0 < z { 255.0 } else { z };
    z as u32
}

#[inline(always)]
pub fn rgb_px(r: f32, g: f32, b: f32) -> u32 {
    0xff00_0000 | byte_of(b) << 16 | byte_of(g) << 8 | byte_of(r)
}

#[inline(always)]
pub fn grey_px(y: f32) -> u32 {
    let q = byte_of(y);
    0xff00_0000 | q << 16 | q << 8 | q
}

/// ... from brightness and colour: Y, U and V in black-to-white units.
#[inline(always)]
pub fn yuv_px(y: f32, u: f32, v: f32) -> u32 {
    rgb_px(y + 1.140 * v, y - 0.395 * u - 0.581 * v, y + 2.032 * u)
}
