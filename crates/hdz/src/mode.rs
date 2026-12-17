//! The VTX's video modes the decoder takes.
//!
//! A mode is what its frames look like on the air: how far apart the frames start (symbols of 1056 samples at the
//! band's rate), where in a frame the picture begins, the picture's size and how many cells its blocks take. The
//! carriers, pilots, header, cells and block coding are the same in all. The decoder tells three modes from the
//! symbols after the frames' headers (`VtxMode`: `ModeReader`, `ModeVote`); the others share their frames' timing with
//! one of those and are told by the VTX's status byte alone (`VtxMode::told`), which also keeps back the frames of a
//! mode the decoder does not take (`undecoded_mode`).
//!
//! A frame's stream does not end with its own symbols: the rest comes in the next frame's symbols before its header
//! (`TAIL_END`), so the front end keeps a frame open until its stream is whole. The measurements behind every number
//! here are in fpvDROID's native/dsp/hdz/mode.h.

use crate::band::{msps, Band};
use crate::datalink::Osd;

/// The next frame's symbol that brings a frame's last cells.
pub const TAIL_END: i32 = 2;

/// A kind of unit (16 x 8 pixels): its cells, two luma blocks of `luma` (8 x 8 pixels each), then its colour's two
/// halves (Cb, Cr) of `chroma`. A block's stream bits are 4 a cell; what its fields ask past them reads as zeros.
///
/// By its cells: 62 (720p60, 540p90 crop, 540p60), 54 (1080p30), 56 (960x720p60), 66 (540p90); the VTX's encoder
/// register 0x21 is half a unit's cells.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unit {
    Cells62,
    Cells54,
    Cells56,
    Cells66,
}
impl Unit {
    pub const fn luma(self) -> i32 {
        match self {
            Unit::Cells62 => 22,
            Unit::Cells54 => 19,
            Unit::Cells56 => 20,
            Unit::Cells66 => 23,
        }
    }
    pub const fn chroma(self) -> i32 {
        match self {
            Unit::Cells62 => 9,
            Unit::Cells54 | Unit::Cells56 => 8,
            Unit::Cells66 => 10,
        }
    }
    pub const fn cells(self) -> i32 {
        2 * (self.luma() + self.chroma())
    }
}

/// The shape the goggles show a mode's picture at: the camera's (by the status packet), 4:3 or 16:9.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Aspect {
    Camera,
    Standard,
    Wide,
}

impl Aspect {
    /// "4:3" or "16:9" (None: the camera's, not known yet).
    pub fn name(self) -> Option<&'static str> {
        match self {
            Aspect::Standard => Some("4:3"),
            Aspect::Wide => Some("16:9"),
            Aspect::Camera => None,
        }
    }
    /// Width over height (None: the camera's, not known yet).
    pub fn ratio(self) -> Option<f32> {
        match self {
            Aspect::Standard => Some(4.0 / 3.0),
            Aspect::Wide => Some(16.0 / 9.0),
            Aspect::Camera => None,
        }
    }
}

/// The modes are `MODES`' (equal by `id`): one cannot be made outside this crate.
#[derive(Debug)]
#[non_exhaustive]
pub struct Mode {
    /// Index in `MODES` (what makes two modes the same).
    pub id: u8,
    pub name: &'static str,
    /// Symbols from one frame's start to the next ...
    pub frame: i32,
    /// ... and every long_every-th frame one more.
    pub long_every: i32,
    /// The frame's first picture symbol (the header is its symbols 3 to 15) ...
    pub picture_from: i32,
    /// ... measured on a real VTX's frames; if not, the first it may be (`PictureStart` learns the rest).
    pub measured: bool,
    pub w: i32,
    pub h: i32,
    /// Its rows of 8 lines, and units of 16 pixels in a row.
    pub rows: i32,
    pub units: i32,
    pub unit: Unit,
    pub band: Band,
    pub shown: Aspect,
}

impl PartialEq for Mode {
    fn eq(&self, o: &Mode) -> bool {
        self.id == o.id
    }
}
impl Eq for Mode {}

impl Mode {
    /// Cells of a picture row.
    pub const fn row_cells(&self) -> usize {
        self.units as usize * self.unit.cells() as usize
    }
    /// Cells of a frame's picture.
    pub const fn stream(&self) -> usize {
        self.rows as usize * self.row_cells()
    }
    /// Symbols in long_every frames.
    pub const fn cycle(&self) -> i32 {
        self.long_every * self.frame + 1
    }
    /// The symbols from the first that carries the picture's cells to the one that brings its last.
    pub const fn picture_symbols(&self) -> i32 {
        self.frame + TAIL_END - self.picture_from
    }
    /// Frames a second.
    pub fn fps(&self) -> f64 {
        msps(self.band) as f64 * 1e6 / 1056.0 * self.long_every as f64 / self.cycle() as f64
    }
    /// A symbol's time, s.
    pub fn symbol_s(&self) -> f64 {
        1056.0 / (msps(self.band) as f64 * 1e6)
    }
}

pub static K720P60: Mode = Mode {
    id: 0,
    name: "720p60",
    frame: 426,
    long_every: 7,
    picture_from: 17,
    measured: true,
    w: 960,
    h: 720,
    rows: 90,
    units: 60,
    unit: Unit::Cells62,
    band: Band::Wide,
    shown: Aspect::Camera,
};
pub static K540P90CROP: Mode = Mode {
    id: 1,
    name: "540p90 crop",
    frame: 284,
    long_every: 11,
    picture_from: 55,
    measured: true,
    w: 720,
    h: 536,
    rows: 67,
    units: 45,
    unit: Unit::Cells62,
    band: Band::Wide,
    shown: Aspect::Standard,
};
pub static K1080P30: Mode = Mode {
    id: 2,
    name: "1080p30",
    frame: 852,
    long_every: 4,
    picture_from: 34,
    measured: true,
    w: 1440,
    h: 1080,
    rows: 135,
    units: 90,
    unit: Unit::Cells54,
    band: Band::Wide,
    shown: Aspect::Wide,
};
pub static K960X720P60: Mode = Mode {
    id: 3,
    name: "960x720p60",
    frame: 426,
    long_every: 12,
    picture_from: 19,
    measured: false,
    w: 960,
    h: 720,
    rows: 90,
    units: 60,
    unit: Unit::Cells56,
    band: Band::Wide,
    shown: Aspect::Camera,
};
pub static K540P90: Mode = Mode {
    id: 4,
    name: "540p90",
    frame: 284,
    long_every: 11,
    picture_from: 38,
    measured: true,
    w: 720,
    h: 536,
    rows: 67,
    units: 45,
    unit: Unit::Cells66,
    band: Band::Wide,
    shown: Aspect::Standard,
};
pub static K540P60: Mode = Mode {
    id: 5,
    name: "540p60",
    frame: 268,
    long_every: 3,
    picture_from: 38,
    measured: true,
    w: 720,
    h: 536,
    rows: 67,
    units: 45,
    unit: Unit::Cells62,
    band: Band::Narrow,
    shown: Aspect::Standard,
};
pub static MODES: [&Mode; 6] = [
    &K720P60,
    &K540P90CROP,
    &K1080P30,
    &K960X720P60,
    &K540P90,
    &K540P60,
];

/// What holds a picture of any mode.
pub const MAX_W: i32 = 1440;
pub const MAX_H: i32 = 1080;
pub const MAX_ROWS: i32 = 135;
pub const MAX_STREAM: usize = 656_100;

/// The one mode a front end of the band sees, when there is one (the narrow band's 540p60), else None.
pub fn only_mode(band: Band) -> Option<&'static Mode> {
    let mut it = MODES.iter().filter(|m| m.band == band);
    let first = it.next()?;
    if it.next().is_some() {
        None
    } else {
        Some(first)
    }
}

/// A frame's mode from the symbols after its header, read one at a time (the frame's symbol s from 0: a picture
/// symbol, or one of the header's kind). Fewer than 5 of symbols 19 to 26 of the header's kind is 720p60, told at 26;
/// else 4 or more picture symbols in 43 to 50 is 1080p30 and fewer 540p90 crop, told at 50.
#[derive(Clone, Copy, Default)]
pub struct ModeReader {
    header_like: i32,
    picture: i32,
}
impl ModeReader {
    pub const SHORT_FROM: i32 = 19;
    pub const SHORT_TO: i32 = 26;
    pub const LONG_FROM: i32 = 43;
    pub const LONG_TO: i32 = 50;
    /// The frame's mode once symbol s tells it (once a frame).
    pub fn symbol(&mut self, s: i32, picture: bool) -> Option<&'static Mode> {
        if (Self::SHORT_FROM..=Self::SHORT_TO).contains(&s) {
            self.header_like += !picture as i32;
        }
        if s == Self::SHORT_TO && self.header_like < 5 {
            return Some(&K720P60);
        }
        if (Self::LONG_FROM..=Self::LONG_TO).contains(&s) {
            self.picture += picture as i32;
        }
        if s == Self::LONG_TO && self.header_like >= 5 {
            return Some(if self.picture >= 4 {
                &K1080P30
            } else {
                &K540P90CROP
            });
        }
        None
    }
    /// Whether the symbols after its headers tell the mode m.
    pub fn tells(m: &Mode) -> bool {
        *m == K720P60 || *m == K1080P30 || *m == K540P90CROP
    }
}

/// The longest stretch at a frame's start that holds symbols of the header's kind (540p90 crop: 3 to 54): a header
/// seen within this many symbols of a frame's start is that frame's.
pub const HEADER_SPAN: i32 = 55;

/// Frames in a row that settle a fresh mode, and frames more for another mode than for the settled one.
pub const MODE_FIRST: i32 = 3;
pub const MODE_CHANGE: i32 = 60;

/// The VTX's mode, settled from what its frames say. No single frame is believed: a VTX changes mode on the ground,
/// and a 540p90 crop header reads as 720p60 when a fade cuts its run short.
#[derive(Clone)]
pub struct ModeVote {
    mode: &'static Mode,
    settled: bool,
    agree: i32,
    other: [i32; 6],
}
impl Default for ModeVote {
    fn default() -> Self {
        ModeVote {
            mode: &K720P60,
            settled: false,
            agree: 0,
            other: [0; 6],
        }
    }
}
impl ModeVote {
    pub fn mode(&self) -> &'static Mode {
        self.mode
    }
    /// A frame said m. True when that made m the mode.
    pub fn told(&mut self, m: &'static Mode) -> bool {
        if m == self.mode {
            for o in &mut self.other {
                *o = (*o - 1).max(0);
            }
            if !self.settled {
                self.agree += 1;
                if self.agree >= MODE_FIRST {
                    self.settled = true;
                }
            }
            return false;
        }
        self.agree = 0;
        let o = &mut self.other[m.id as usize];
        *o += 1;
        if *o
            < (if self.settled {
                MODE_CHANGE
            } else {
                MODE_FIRST
            })
        {
            return false;
        }
        self.mode = m;
        self.settled = true;
        self.other = [0; 6];
        true
    }
    /// The frames stopped coming one after the other: frames "in a row" start anew.
    pub fn stream_broken(&mut self) {
        self.agree = 0;
    }
}

/// The VTX's mode as the front end follows it, frame by frame: what a frame whose header was seen said is a vote only
/// once the next header shows that it ended where a frame of that mode ends.
#[derive(Clone)]
pub struct VtxMode {
    vote: ModeVote,
    told: Option<&'static Mode>,
    reader: ModeReader,
    said: Option<&'static Mode>,
    agreed: bool,
}
impl VtxMode {
    /// band: the front end's. A narrow front end's one mode is its mode from the start.
    pub fn new(band: Band) -> Self {
        VtxMode {
            vote: ModeVote::default(),
            told: only_mode(band),
            reader: ModeReader::default(),
            said: None,
            agreed: false,
        }
    }
    pub fn mode(&self) -> &'static Mode {
        self.told.unwrap_or_else(|| self.vote.mode())
    }
    /// The VTX's status packet names m: from then on the frames go by m. True when that changed the mode.
    pub fn told(&mut self, m: &'static Mode) -> bool {
        let other = m != self.mode();
        self.told = Some(m);
        if other {
            self.said = None;
        }
        other
    }
    /// A frame begins, `gap` symbols after the one before (0: the first since the stream broke). True when that made
    /// what the frame before said the mode.
    pub fn frame_begins(&mut self, header_seen: bool, gap: u64) -> bool {
        let said = self.said.take();
        self.reader = ModeReader::default();
        let Some(said) = said else { return false };
        if !header_seen || self.told.is_some() {
            return false;
        }
        let frame = said.frame as u64;
        (gap == frame || gap == frame + 1) && self.vote.told(said)
    }
    /// That frame's symbol s: false when with it the frame says another mode than mode().
    pub fn symbol(&mut self, s: i32, picture: bool) -> bool {
        let Some(said) = self.reader.symbol(s, picture) else {
            return true;
        };
        self.said = Some(said);
        self.agreed = said == self.mode() || self.told.is_some_and(|t| !ModeReader::tells(t));
        self.agreed
    }
    /// The frame under way has said its mode.
    pub fn frame_said(&self) -> bool {
        self.said.is_some()
    }
    /// ... and said mode() itself, a mode whose run of the header's kind goes on past the symbols its reading begins
    /// with (540p90 crop, 1080p30).
    pub fn frame_says_long_header(&self) -> bool {
        self.said.is_some_and(|s| s == self.mode())
            && self.mode().picture_from > ModeReader::SHORT_TO
    }
    /// The last frame read said mode(): only then may frames be started on schedule.
    pub fn agreed(&self) -> bool {
        self.agreed
    }
    pub fn stream_broken(&mut self) {
        self.vote.stream_broken();
        self.said = None;
        self.agreed = false;
    }
}

/// Where the frames' pictures begin, and whether the frame under way's has begun: at its first three picture symbols
/// in a row from the mode's picture_from. A measured mode's pictures are taken from its picture_from; one not measured
/// (960x720p60) learns the earliest symbol a share of its frames' pictures began at, from frames begun at their
/// header in a clean signal, and keeps it for as long as the mode stands.
#[derive(Clone)]
pub struct PictureStart {
    began: [u16; Self::SPAN],
    learn: bool,
    header: bool,
    first: i32,
    from: i32,
    run: i32,
    n: u32,
}
impl PictureStart {
    /// Symbols from picture_from on a start is counted at (later: as the last).
    pub const SPAN: usize = 64;
    /// Frames learned from before the pictures are taken from a later symbol.
    pub const ENOUGH: u32 = 256;
    /// A start counts when a 256th of those frames began there (two at least).
    pub const SHARE: u32 = 256;
    /// Frames at which the counts are halved (the shares stay).
    pub const FULL: u32 = 4096;

    pub fn new(m: &Mode) -> Self {
        let mut p = PictureStart {
            began: [0; Self::SPAN],
            learn: false,
            header: false,
            first: 0,
            from: 0,
            run: 0,
            n: 0,
        };
        p.mode(m);
        p
    }
    /// The frames go by m from now on: what was learned of another mode goes.
    pub fn mode(&mut self, m: &Mode) {
        self.first = m.picture_from;
        self.from = m.picture_from;
        self.learn = !m.measured;
        self.n = 0;
        self.began = [0; Self::SPAN];
    }
    /// A frame begins, its picture has not: at its header, or on schedule (`header` false).
    pub fn frame_begins(&mut self, header: bool) {
        self.run = 0;
        self.header = header;
    }
    /// The frame's symbol s (from the mode's picture_from on): a picture symbol or not; `quiet`: the signal is clean.
    pub fn symbol(&mut self, s: i32, picture: bool, quiet: bool) {
        if self.run >= 3 {
            return;
        }
        self.run = if picture { self.run + 1 } else { 0 };
        if self.run == 3 && self.header && quiet && self.learn {
            self.began(s - 2);
        }
    }
    pub fn begun(&self) -> bool {
        self.run >= 3
    }
    /// The first symbol of a frame its cells are taken from.
    pub fn from(&self) -> i32 {
        self.from
    }

    fn began(&mut self, at: i32) {
        self.began[((at - self.first).max(0) as usize).min(Self::SPAN - 1)] += 1;
        self.n += 1;
        if self.n == Self::FULL {
            self.n = 0;
            for c in &mut self.began {
                *c /= 2;
                self.n += *c as u32;
            }
        }
        if self.n < Self::ENOUGH {
            return;
        }
        let least = 2u32.max(self.n / Self::SHARE);
        let mut i = 0;
        while (self.began[i] as u32) < least {
            i += 1;
        }
        // the first start learned, at the ENOUGH-th frame; after it an earlier one at once (a frame cut is static
        // for certain), a later one only once the start it has is down to half a share
        if self.n == Self::ENOUGH
            || self.first + (i as i32) < self.from
            || (self.began[(self.from - self.first) as usize] as u32) < least / 2
        {
            self.from = self.first + i as i32;
        }
    }
}

/// The VTX's own word on its mode: the first byte of its status packet, as the goggles read it.
#[derive(Debug)]
pub struct StatusMode {
    pub code: u8,
    pub name: &'static str,
}
pub static STATUS_MODES: [StatusMode; 10] = [
    StatusMode {
        code: 0xAA,
        name: "720p60",
    },
    StatusMode {
        code: 0x99,
        name: "720p60",
    },
    StatusMode {
        code: 0x66,
        name: "720p50",
    },
    StatusMode {
        code: 0xCC,
        name: "720p30",
    },
    StatusMode {
        code: 0xEE,
        name: "540p90",
    },
    StatusMode {
        code: 0x55,
        name: "960x720p60",
    },
    StatusMode {
        code: 0x44,
        name: "540p90 crop",
    },
    StatusMode {
        code: 0x33,
        name: "540p60",
    },
    StatusMode {
        code: 0x77,
        name: "1080p30",
    },
    StatusMode {
        code: 0xBB,
        name: "1080p24",
    },
];

/// Whether the decoder takes the mode the goggles call `name`.
pub fn decoder_takes(name: &str) -> bool {
    MODES.iter().any(|m| m.name == name)
}
/// The mode a status packet's first byte names; None: a byte the goggles do not know.
pub fn status_mode(code: u8) -> Option<&'static StatusMode> {
    STATUS_MODES.iter().find(|m| m.code == code)
}
/// The mode the VTX says it is in, when that is one the decoder does not take: then the front end gives none of its
/// frames. None otherwise.
pub fn undecoded_mode(link: &Osd) -> Option<&'static StatusMode> {
    if !link.have_status {
        return None;
    }
    status_mode(link.status[0]).filter(|m| !decoder_takes(m.name))
}
/// The decoder's mode the VTX says it is in, once two status packets in a row have said it, if it is of a front end
/// of the band.
pub fn told_mode(link: &Osd, band: Band) -> Option<&'static Mode> {
    if !link.have_status || link.status_repeats < 2 {
        return None;
    }
    let said = status_mode(link.status[0])?;
    MODES
        .iter()
        .copied()
        .find(|m| m.name == said.name && m.band == band)
}
/// The shape the goggles would show a picture of the mode m at: Standard (4:3) or Wide (16:9); None while not known.
pub fn picture_aspect(m: &Mode, link: &Osd) -> Option<Aspect> {
    let mut a = m.shown;
    if a == Aspect::Camera && link.have_status {
        if link.status[11] == 0xAA {
            a = Aspect::Standard;
        }
        if link.status[11] == 0x55 {
            a = Aspect::Wide;
        }
    }
    (a != Aspect::Camera).then_some(a)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn largest() {
        assert_eq!(MODES.iter().map(|m| m.w).max(), Some(MAX_W));
        assert_eq!(MODES.iter().map(|m| m.h).max(), Some(MAX_H));
        assert_eq!(MODES.iter().map(|m| m.rows).max(), Some(MAX_ROWS));
        assert_eq!(MODES.iter().map(|m| m.stream()).max(), Some(MAX_STREAM));
        assert_eq!(
            MODES.iter().map(|m| m.picture_from).max(),
            Some(HEADER_SPAN)
        );
        for (i, m) in MODES.iter().enumerate() {
            assert_eq!(m.id as usize, i);
            assert!(decoder_takes(m.name));
        }
        assert_eq!(only_mode(Band::Narrow), Some(&K540P60));
        assert!(only_mode(Band::Wide).is_none());
    }
}
