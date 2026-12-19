//! The picture being built (fpvDROID video.cpp's fields and frame): each field's rows as the line drawers draw them,
//! and the frames made of them for the sink: every field line-doubled or smoothed, whole or in strips, or two fields
//! woven into one frame.

use crate::cmath::min;
use crate::deinterlace::{double_lines, weave, Deinterlacer};
use crate::video::{Frame, FrameSink, LineTimes, STRIP_ROWS};
use crate::video_std::PictureWindow;

pub struct FieldPicture {
    sink: FrameSink,
    width: usize,
    /// every field, line-doubled or smoothed (DecoderOpts::fields); else frames woven from two
    every_field: bool,
    /// a field's rows
    lines: usize,
    /// the two kinds of field (0: odd, 1: even), as drawn; whether each is whole since the last frame woven
    field: [Vec<u32>; 2],
    have: [bool; 2],
    frame: Vec<u32>,
    deint: Deinterlacer,
    /// the field being drawn goes out in strips; the frame lines out of it so far
    strips: bool,
    part_y: usize,
    /// when the samples each of the field's rows was drawn from were taken (LineTimes)
    row_t: Vec<f64>,
    frames_out: u64,
}

impl FieldPicture {
    pub fn new(sink: FrameSink, width: usize, every_field: bool) -> Self {
        FieldPicture {
            sink,
            width,
            every_field,
            lines: 0,
            field: [Vec::new(), Vec::new()],
            have: [false; 2],
            frame: Vec::new(),
            deint: Deinterlacer::default(),
            strips: false,
            part_y: 0,
            row_t: Vec::new(),
            frames_out: 0,
        }
    }

    /// A standard's picture window: the fields and the frame at its size, blank.
    pub fn set_std(&mut self, window: &PictureWindow) {
        self.lines = window.lines;
        self.field = [
            vec![0; self.width * self.lines],
            vec![0; self.width * self.lines],
        ];
        self.frame = vec![0; self.width * window.frame_lines()];
        self.row_t = vec![0.0; self.lines];
        self.part_y = 0;
    }

    /// Finished pictures out so far.
    pub fn frames(&self) -> u64 {
        self.frames_out
    }

    /// Row k of a field (kind 0 or 1), to draw into.
    pub fn row(&mut self, kind: i32, k: usize) -> &mut [u32] {
        &mut self.field[kind as usize][k * self.width..(k + 1) * self.width]
    }

    /// Row k of the field being drawn (kind) has been drawn, the newest of its samples taken at t (0: not known).
    /// With strips the frame lines now final go out a strip at a time; final: with smooth lines the frame line below
    /// an even field's row is made with the row after it too.
    pub fn row_drawn(&mut self, kind: i32, k: usize, t: f64, smooth: bool) {
        self.row_t[k] = t;
        if !self.strips {
            return;
        }
        let y1 = if smooth && kind == 1 {
            2 * k + 1
        } else {
            2 * k + 2
        };
        if y1 >= self.part_y + 2 * STRIP_ROWS {
            self.put_part(kind, y1, smooth);
        }
    }

    /// The field being drawn (kind; -1: none) is over, and one of kind `next` begins: what is not out yet of the one
    /// that ended goes out (every field), or the two fields woven once both are whole. strips: the new one goes out
    /// in strips.
    pub fn next_field(&mut self, kind: i32, next: i32, smooth: bool, strips: bool) {
        if kind >= 0 {
            self.have[kind as usize] = true;
            if self.every_field {
                self.put_part(kind, 2 * self.lines, smooth);
            }
        }
        if !self.every_field && self.have[0] && self.have[1] {
            weave(
                as_bytes(&self.field[0]),
                as_bytes(&self.field[1]),
                self.width,
                self.lines,
                as_bytes_mut(&mut self.frame),
            );
            self.emit(0, 2 * self.lines, LineTimes::default());
            self.have = [false; 2];
        }
        if next == 0 {
            self.have[1] = false;
        }
        self.strips = self.every_field && strips;
        self.part_y = 0;
        self.row_t.fill(0.0);
    }

    /// The lock is lost: no field is in hand.
    pub fn forget(&mut self) {
        self.strips = false;
        self.have = [false; 2];
    }

    /// Frame lines [part_y, y1) of the field being drawn into the frame, interpolated (smooth lines) or each of the
    /// field's rows twice, and the frame to the sink with those lines new.
    fn put_part(&mut self, kind: i32, y1: usize, smooth: bool) {
        let y1 = min(y1, 2 * self.lines);
        if y1 <= self.part_y {
            return;
        }
        let upper = kind == 1;
        let (w, a) = (self.width, self.lines);
        let f = as_bytes(&self.field[kind as usize]);
        let out = as_bytes_mut(&mut self.frame);
        if smooth {
            self.deint.smooth(f, upper, w, a, out, self.part_y, y1);
        } else {
            double_lines(f, w, a, out, self.part_y, y1);
        }
        let y0 = self.part_y;
        self.part_y = y1;
        let times = self.times_of(y0, y1);
        self.emit(y0, y1, times);
    }

    /// When the field rows in frame lines [y0, y1) were taken: the first and the last of them drawn.
    fn times_of(&self, y0: usize, y1: usize) -> LineTimes {
        let rows = &self.row_t[y0 / 2..=min((y1 - 1) / 2, self.lines - 1)];
        LineTimes {
            t_first: rows.iter().copied().find(|&r| r > 0.0).unwrap_or(0.0),
            t_last: rows.iter().copied().rev().find(|&r| r > 0.0).unwrap_or(0.0),
        }
    }

    /// The frame to the sink, its lines [y0, y1) new.
    fn emit(&mut self, y0: usize, y1: usize, times: LineTimes) {
        let height = 2 * self.lines;
        if y1 >= height {
            self.frames_out += 1;
        }
        (self.sink)(&Frame {
            data: &self.frame,
            width: self.width,
            height,
            y0,
            y1,
            times,
        });
    }
}

/// RGBX words as their bytes.
pub(crate) fn as_bytes(v: &[u32]) -> &[u8] {
    // SAFETY: u8 has no alignment and every bit pattern; the slice covers exactly the words' bytes.
    unsafe { std::slice::from_raw_parts(v.as_ptr().cast(), std::mem::size_of_val(v)) }
}

fn as_bytes_mut(v: &mut [u32]) -> &mut [u8] {
    // SAFETY: as as_bytes; any bytes written make valid words.
    unsafe { std::slice::from_raw_parts_mut(v.as_mut_ptr().cast(), std::mem::size_of_val(v)) }
}
