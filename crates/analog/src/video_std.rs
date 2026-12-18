//! The two analog standards the decoder knows, and what it keeps of each line and field (fpvDROID video_std.h).

/// The part of each field that the decoder draws, which is also the frame's size: the whole picture, with a sliver
/// of blanking round it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PictureWindow {
    /// Its left edge after the hsync's leading edge ...
    pub start_us: f64,
    /// ... and its width.
    pub width_us: f64,
    /// Its top line, counted from the line of the field's first broad pulse ...
    pub first_line: i64,
    /// ... and how many lines it takes from each field.
    pub lines: usize,
}

impl PictureWindow {
    /// A frame's height: both fields' lines.
    pub const fn frame_lines(&self) -> usize {
        2 * self.lines
    }
}

#[derive(Debug, PartialEq)]
pub struct VideoStd {
    /// Line period.
    pub t_us: f64,
    /// Whole lines in an odd field; an even one has one more.
    pub field_lines: i64,
    /// Colour subcarrier, Hz.
    pub fsc: f64,
    pub window: PictureWindow,
    pub name: &'static str,
    pub pal: bool,
}

impl VideoStd {
    /// Fields a second.
    pub fn field_hz(&self) -> f64 {
        1e6 / (self.t_us * (self.field_lines as f64 + 0.5))
    }
}

/// Across, BT.601's line (720 samples at 13.5 MHz from `lead` samples after the hsync) and a sliver either side:
/// what an FPV camera and its OSD fill. The sliver ahead keeps the camera's first pixels and begins after the colour
/// burst; the one after ends ahead of the next hsync and of the low-pass's ringing before it.
const fn bt601_window(lead: i32, first_line: i64, lines: usize) -> PictureWindow {
    const AHEAD_US: f64 = 0.49;
    const AFTER_US: f64 = 0.28;
    PictureWindow {
        start_us: lead as f64 / 13.5 - AHEAD_US,
        width_us: 720.0 / 13.5 + AHEAD_US + AFTER_US,
        first_line,
        lines,
    }
}

/// NTSC keeps lines 18-259 after the line of the first broad pulse: 720 x 484, the whole picture at 4:3.
pub static NTSC: VideoStd = VideoStd {
    t_us: 63.5556,
    field_lines: 262,
    fsc: 315e6 / 88.0,
    window: bt601_window(122, 18, 242),
    name: "NTSC",
    pal: false,
};
/// PAL keeps the standard's lines, 22-309: 720 x 576.
pub static PAL: VideoStd = VideoStd {
    t_us: 64.0,
    field_lines: 312,
    fsc: 4.43361875e6,
    window: bt601_window(132, 22, 288),
    name: "PAL",
    pal: true,
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn field_rates() {
        assert!(NTSC.field_hz() > 59.9395 && NTSC.field_hz() < 59.9405);
        assert_eq!(PAL.field_hz(), 50.0);
    }
}
