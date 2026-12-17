//! A synthetic HDZero transmitter as 40 MS/s IQ (port of fpvDROID's native/tools/hdz_tx.h), for test signals.
//!
//! It is built from what the decoder takes, not from the VTX's firmware: a signal the decoder locks to and decodes.
//! What it shares with the real thing is what the decoder reads:
//! - OFDM at 27 MS/s (the narrow band's 540p60: 17): 1024 carriers, a cyclic prefix of 32, carriers -444..444 in
//!   use, the centre ones (-8..3) empty.
//! - 24 continual pilots, and scattered pilots on every 8th carrier (4 mod 8), a quarter of them in each symbol,
//!   stepping one quarter down the comb each symbol.
//! - Frames of the mode's length: 3 symbols, 13 of four points on the axes (the header), then more of the header's
//!   kind as a real VTX sends them (`header_end`, `header_late`), then the picture: its cells on each symbol's data
//!   carriers from the highest down, XORed with the pattern, as 16QAM. Some picture symbols are of the header's kind
//!   and carry no cells, as the real VTX's were seen to (`carries_cells`); the rest of a frame's cells go in the next
//!   frame's first symbols.
//! - The picture's blocks: only each block's mean is sent, so the picture is flat 8 x 8 blocks of brightness and
//!   16 x 8 of colour.
//! - The data link (carriers -9..-11), when `Options::status` asks for it: the VTX's status packet over and over
//!   (`StatusLink`). Without it those carriers hold random points.
//!
//! Not sent: the OSD's packets beyond one character, and the VTX's modes the decoder does not take. The noise and
//! random points come from a generator of this crate's own, so the samples are not the C++ tool's.

use crate::band::msps;
use crate::complex::Cf;
use crate::fft::fft1024_complex;
use crate::mode::{
    Mode, K1080P30, K540P60, K540P90, K540P90CROP, K720P60, K960X720P60, MAX_ROWS, MAX_W, TAIL_END,
};
use crate::tables::{CP, DATA_CELL, DL_IDLE, DL_PERM, N, PILOTS, PILOT_SIGNS, T, XOR_PATTERN};
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::OnceLock;

/// The adapter's sample rate.
pub const FS: f64 = 40e6;

/// The status byte a VTX sends in the mode (hdzero-vtx msp_displayport.c video_format_lut).
pub fn vtx_byte(m: &Mode) -> u8 {
    if *m == K720P60 {
        0x99
    } else if *m == K540P90CROP {
        0x44
    } else if *m == K1080P30 {
        0x77
    } else if *m == K960X720P60 {
        0x55
    } else if *m == K540P90 {
        0xEE
    } else {
        0x33 // 540p60
    }
}

// ---- the picture ----

const PR: usize = MAX_ROWS as usize;
const PY: usize = MAX_W as usize / 8;
const PC: usize = MAX_W as usize / 16;

/// A picture of any mode's size (its mode.rows x mode.w are used).
#[derive(Clone)]
pub struct Picture {
    /// Brightness 0..255 of each 8 x 8 block.
    pub y: Vec<[f32; PY]>,
    /// Colour differences -128..127 of each 16 x 8 block (R = Y + 1.402 Cr, G = Y - 0.344 Cb - 0.714 Cr,
    /// B = Y + 1.772 Cb, as decode_frame has them).
    pub cb: Vec<[f32; PC]>,
    pub cr: Vec<[f32; PC]>,
}

impl Default for Picture {
    fn default() -> Self {
        Picture {
            y: vec![[0.0; PY]; PR],
            cb: vec![[0.0; PC]; PR],
            cr: vec![[0.0; PC]; PR],
        }
    }
}

#[derive(Clone, Copy)]
struct Ycc {
    y: f32,
    cb: f32,
    cr: f32,
}
fn ycc(r: f32, g: f32, b: f32) -> Ycc {
    let y = 0.299 * r + 0.587 * g + 0.114 * b;
    Ycc {
        y,
        cb: (b - y) / 1.772,
        cr: (r - y) / 1.402,
    }
}

/// 75 % colour bars over the top two thirds, a grey ramp under them, and a white box that moves across the ramp a
/// block a frame (so a frozen picture shows). In 720p60 the bars are 60 rows of 8 and the box rows 70 to 77.
pub fn test_card(frame: i32, m: &Mode) -> Picture {
    const BARS: [[f32; 3]; 8] = [
        [191.0, 191.0, 191.0],
        [191.0, 191.0, 0.0],
        [0.0, 191.0, 191.0],
        [0.0, 191.0, 0.0],
        [191.0, 0.0, 191.0],
        [191.0, 0.0, 0.0],
        [0.0, 0.0, 191.0],
        [0.0, 0.0, 0.0],
    ];
    let mut p = Picture::default();
    let (w, bar_rows, box_row) = (m.w, m.rows * 2 / 3, m.rows * 7 / 9);
    let bx = (frame * 16) % (w - 64); // the box's left edge, px (on a colour block's edge)
    for r in 0..m.rows {
        let mut x = 0;
        while x < w {
            let c = if r < bar_rows {
                let rgb = BARS[7.min((x + 4) / (w / 8)) as usize];
                ycc(rgb[0], rgb[1], rgb[2])
            } else {
                let in_box = r >= box_row && r < box_row + 8 && x >= bx && x < bx + 64;
                Ycc {
                    y: if in_box {
                        235.0
                    } else {
                        16.0 + 220.0 * x as f32 / (w - 8) as f32
                    },
                    cb: 0.0,
                    cr: 0.0,
                }
            };
            p.y[r as usize][(x / 8) as usize] = c.y;
            if x % 16 == 0 {
                // the colour of a 16 px block: its two halves' mean (a bar's edge falls inside some)
                let c2 = if r < bar_rows {
                    let rgb = BARS[7.min((x + 12) / (w / 8)) as usize];
                    ycc(rgb[0], rgb[1], rgb[2])
                } else {
                    c
                };
                p.cb[r as usize][(x / 16) as usize] = (c.cb + c2.cb) / 2.0;
                p.cr[r as usize][(x / 16) as usize] = (c.cr + c2.cr) / 2.0;
            }
            x += 8;
        }
    }
    p
}

fn put(bits: &mut [u8], at: usize, width: usize, v: u32) {
    for i in 0..width {
        bits[at + i] = ((v >> (width - 1 - i)) & 1) as u8;
    }
}
/// A luma block's stream bits (92, the most a mode's block has): code 40 (an 8-bit mean, ripples 0 bits wide),
/// nothing in the groups, the mean's sign and size. Its value in the picture: 128 +- size x 2/3.
fn luma_bits(y: f32, bits: &mut [u8; 92]) {
    bits.fill(0);
    put(bits, 0, 6, 40);
    bits[21] = (y < 128.0) as u8;
    put(
        bits,
        25,
        8,
        ((y - 128.0).abs() as f64 * 1.5).round().clamp(0.0, 255.0) as u32,
    );
}
/// A chroma block's 40: code 22, the mean's sign and size, each step 256 x 127 / 1920 / 8.
fn chroma_bits(c: f32, bits: &mut [u8; 40]) {
    bits.fill(0);
    put(bits, 0, 5, 22);
    bits[10] = (c < 0.0) as u8;
    put(
        bits,
        14,
        6,
        (c.abs() as f64 / (256.0 * 127.0 / 1920.0 / 8.0))
            .round()
            .clamp(0.0, 63.0) as u32,
    );
}
/// A block of n cells from its stream bits: cell c = sign bits 2c, 2c + 1 and inner/outer bits 2n + 2c, 2n + 2c + 1.
fn put_block(bits: &[u8], n: usize, to: &mut [u8]) {
    for c in 0..n {
        to[c] = bits[2 * c]
            | bits[2 * c + 1] << 1
            | bits[2 * n + 2 * c] << 2
            | bits[2 * n + 2 * c + 1] << 3;
    }
}

/// The picture as its frame's stream of cells (m.stream(), 4 bits each), as the decoder's block parse reads them.
pub fn encode(p: &Picture, m: &Mode, cells: &mut Vec<u8>) {
    cells.clear();
    cells.resize(m.stream(), 0);
    let (luma, chroma, uc) = (
        m.unit.luma as usize,
        m.unit.chroma as usize,
        m.unit.cells() as usize,
    );
    let mut lb = [0u8; 92];
    let mut cb = [0u8; 40];
    for r in 0..m.rows as usize {
        for u in 0..m.units as usize {
            let unit = &mut cells[(r * m.units as usize + u) * uc..][..uc];
            for j in 0..2 {
                luma_bits(p.y[r][2 * u + j], &mut lb);
                put_block(&lb, luma, &mut unit[luma * j..]);
            }
            for h in 0..2 {
                chroma_bits(if h == 1 { p.cr[r][u] } else { p.cb[r][u] }, &mut cb);
                put_block(&cb, chroma, &mut unit[2 * luma + chroma * h..]);
            }
        }
    }
}

// ---- the carriers ----

/// Which carriers carry what, as the decoder's front end lays them out. Bin j (fftshifted) is carrier j - 513.
pub struct Layout {
    pub band: [bool; N],
    pub pilot: [bool; N],
    pub data: [bool; N],
    pub hole: [bool; N],
    pub comb: [usize; 112],
    /// Per pilot phase: the XOR pattern as the decoder's four decision bits.
    pub gx: [[u8; N]; 4],
    /// Per pilot phase: the bins with a picture cell, from the highest down.
    pub cell: [[u16; N]; 4],
    pub n_cell: [usize; 4],
}

impl Layout {
    fn new() -> Self {
        let mut l = Layout {
            band: [false; N],
            pilot: [false; N],
            data: [false; N],
            hole: [false; N],
            comb: [0; 112],
            gx: [[0; N]; 4],
            cell: [[0; N]; 4],
            n_cell: [0; 4],
        };
        let mut n = 0;
        for j in 0..N {
            let k = j as i32 - 513;
            l.band[j] = k.abs() <= 444;
            l.pilot[j] = PILOTS.contains(&(k as i16));
            l.data[j] = l.band[j] && k.abs() >= 12 && !l.pilot[j];
            l.hole[j] = (-8..=3).contains(&k);
            if l.band[j] && k.rem_euclid(8) == 4 {
                l.comb[n] = j;
                n += 1;
            }
        }
        for ph in 0..4 {
            for j in (0..N).rev() {
                let (fi, fq) = (XOR_PATTERN[ph][j] >> 2, XOR_PATTERN[ph][j] & 3);
                l.gx[ph][j] = (fi >= 2) as u8
                    | ((fq >= 2) as u8) << 1
                    | ((fi == 0 || fi == 3) as u8) << 2
                    | ((fq == 0 || fq == 3) as u8) << 3;
                if DATA_CELL[ph][j] != 0 && l.band[j] {
                    l.cell[ph][l.n_cell[ph]] = j as u16;
                    l.n_cell[ph] += 1;
                }
            }
        }
        l
    }
}

pub fn layout() -> &'static Layout {
    static L: OnceLock<Box<Layout>> = OnceLock::new();
    L.get_or_init(|| Box::new(Layout::new()))
}

/// The 16QAM point whose decision bits (re > 0, im > 0, |re| outer, |im| outer) are `bits`: levels 0.447 and 0.894,
/// a mean power of 1.
pub fn qam(bits: u32) -> Cf {
    let re = if bits & 4 != 0 { 0.894 } else { 0.447 } * if bits & 1 != 0 { 1.0 } else { -1.0 };
    let im = if bits & 8 != 0 { 0.894 } else { 0.447 } * if bits & 2 != 0 { 1.0 } else { -1.0 };
    Cf::new(re, im)
}
/// A point of a symbol of the header's kind, two bits: one of four on the axes at 1.3 the 16QAM's mean power (as a
/// real VTX's are measured).
pub fn axis_point(bits: u32) -> Cf {
    const A: f32 = 1.14; // sqrt(1.3)
    let s = if bits & 2 != 0 { A } else { -A };
    if bits & 1 != 0 {
        Cf::new(s, 0.0)
    } else {
        Cf::new(0.0, s)
    }
}

// ---- the frame ----

/// The scattered pilots' quarter in symbol number sym (among all the transmitter has sent).
pub fn pilot_phase(sym: u64) -> usize {
    ((4 - sym % 4) % 4) as usize
}

/// Symbols in frame number `frame`: every long_every-th is one longer.
pub fn frame_length(m: &Mode, frame: i32) -> i32 {
    m.frame + (frame % m.long_every == m.long_every - 1) as i32
}

/// Where a transmitter is: its frame's number, and how many symbols into it.
#[derive(Clone, Copy, Debug)]
pub struct Place {
    pub frame: i32,
    pub symbol: f64,
}
/// Where a transmitter is `t` seconds after its first sample (clock_ppm 0). For a fade over given symbols.
pub fn place_at(m: &Mode, t: f64) -> Place {
    let sym = t / m.symbol_s();
    let in_cycle = sym % m.cycle() as f64;
    let cycles = ((sym - in_cycle) / m.cycle() as f64) as i32; // whole cycles: each one's last frame is long
    let f = ((in_cycle / m.frame as f64) as i32).min(m.long_every - 1);
    Place {
        frame: cycles * m.long_every + f,
        symbol: in_cycle - f as f64 * m.frame as f64,
    }
}

/// Frame number `frame`'s first symbol of its own picture (960x720p60, not measured: as many as leave its last cells
/// to the next frame's first symbols).
pub fn header_end(m: &Mode, frame: i32) -> i32 {
    if *m == K720P60 {
        19
    } else if *m == K960X720P60 {
        58
    } else if *m == K540P90 {
        if frame % m.long_every < 4 {
            38
        } else {
            39
        }
    } else if *m == K540P60 {
        if frame % 30 == 12 {
            38
        } else {
            39
        }
    } else if *m == K1080P30 {
        35
    } else {
        m.picture_from
    }
}

/// Whether frame number `frame`'s header comes a symbol late, as a real 1080p30 VTX's does through stretches of
/// frames in the long frame of each cycle: here through every other three cycles, the first three without.
pub fn header_late(m: &Mode, frame: i32) -> bool {
    *m == K1080P30
        && frame % m.long_every == m.long_every - 1
        && frame / (3 * m.long_every) % 2 == 1
}

/// Whether frame number `frame`'s symbol fsym carries cells of the picture stream; the others are of the header's
/// kind. sym: the symbol's number among all sent; late: the frame's header comes a symbol late.
pub fn carries_cells(m: &Mode, frame: i32, fsym: i32, sym: u64, late: bool) -> bool {
    let as_crop90 = *m == K540P90CROP || *m == K540P60;
    let tail = TAIL_END + late as i32;
    if fsym <= tail {
        return as_crop90 || fsym == tail; // the frame before's last cells
    }
    let from = header_end(m, frame);
    if fsym < from {
        return false; // the header
    }
    if *m == K540P90 {
        // as many odd symbols as leave the frame 241 symbols of cells, a long frame's last among those with cells
        let odd = frame_length(m, frame) - from - 241;
        let k = fsym - from - 3;
        return !(k >= 0 && k % 55 == 0 && k / 55 < odd);
    }
    if fsym >= m.frame {
        return false; // a long frame's last symbol
    }
    if as_crop90 {
        return !sym.is_multiple_of(62);
    }
    if *m == K1080P30 {
        return fsym < 40 || (fsym - 40) % 39 != 0;
    }
    fsym != if *m == K960X720P60 { 200 } else { 23 }
}

// ---- the data link ----

/// The VTX's status packet sent over and over as the data link's cells (what datalink reads, backwards); with an OSD
/// character, also an OSD row (type 20, row 0) holding it in its first column. 15 bytes to a block of 128 bits: the
/// block's first byte marks it in use and holds the sync word of its place in the cycle of 8, the 15 bytes' bits
/// follow, permuted (DL_PERM) and XORed with the idle block's. Every bit goes through the convolutional code (K = 7),
/// whose two outputs are the signs of a cell's two axes.
pub struct StatusLink {
    bits: Vec<u8>, // the cycle's 8 blocks
    at: usize,
    coder: u32,
}

impl StatusLink {
    /// status: the packet's first byte (the VTX's mode as the goggles read it); ratio: its byte 15, the camera's
    /// shape (0xAA 4:3, 0x55 16:9). osd_char: a character code (+ 256: the font's second page) at the OSD's top
    /// left; 0: no OSD row.
    pub fn new(status: u8, ratio: u8, osd_char: i32) -> Self {
        let mut packet = [0u8; 4 * 15];
        packet[..5].copy_from_slice(&[0x56, 0x80, 0xFF, 15, status]);
        packet[15] = ratio;
        let seal = |p: &mut [u8], n: usize| {
            // the checksums after n bytes (the firmware's crc8)
            let (mut sum, mut crc) = (p[n], p[n + 1]);
            for &b in &p[..n] {
                sum ^= b;
                crc ^= b;
                for _ in 0..8 {
                    crc = if crc & 0x80 != 0 {
                        crc << 1 ^ 0xD5
                    } else {
                        crc << 1
                    };
                }
            }
            p[n] = sum;
            p[n + 1] = crc;
        };
        seal(&mut packet, 19);
        if osd_char != 0 {
            // the next block's: 56 80 20 9, the columns' mask (7 bytes: column 0), the character, its page
            let head = [
                0x56,
                0x80,
                0x20,
                9,
                1,
                0,
                0,
                0,
                0,
                0,
                0,
                osd_char as u8,
                (osd_char >> 8 & 1) as u8,
            ];
            packet[30..30 + head.len()].copy_from_slice(&head);
            seal(&mut packet[30..], 13);
        }
        let halves = if osd_char != 0 { 4 } else { 2 };
        let mut bits = vec![0u8; 8 * 128];
        for place in 0..8 {
            let bytes = &packet[15 * (place % halves)..];
            let idle = &DL_IDLE[place];
            let b = &mut bits[128 * place..][..128];
            let mut payload = [0u8; 120];
            for i in 0..120 {
                payload[DL_PERM[i] as usize] = bytes[i / 8] >> (7 - i % 8) & 1;
            }
            for (i, bi) in b.iter_mut().enumerate().take(8) {
                *bi = (idle[0] | 0xC0) >> (7 - i) & 1;
            }
            for i in 0..120 {
                b[8 + i] = payload[i] ^ (idle[1 + i / 8] >> (7 - i % 8) & 1);
            }
        }
        StatusLink {
            bits,
            at: 0,
            coder: 0,
        }
    }
    /// The next cell (three a symbol: carriers -9, -10, -11), at the 16QAM points' mean power.
    pub fn next_cell(&mut self) -> Cf {
        self.coder = (self.coder << 1 | self.bits[self.at] as u32) & 0x7f;
        self.at = (self.at + 1) % self.bits.len();
        let out = |taps: u32| {
            if (self.coder & taps).count_ones() & 1 != 0 {
                0.707
            } else {
                -0.707
            }
        };
        Cf::new(out(0b1001111), out(0b1101101))
    }
}

// ---- the random numbers ----

/// xoshiro256** seeded by splitmix64: the transmitter's noise and random points (not the C++ tool's mt19937_64).
struct Rng {
    s: [u64; 4],
    spare: Option<f64>,
}
impl Rng {
    fn new(seed: u64) -> Self {
        let mut z = seed;
        let mut s = [0u64; 4];
        for v in &mut s {
            z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut x = z;
            x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            *v = x ^ (x >> 31);
        }
        Rng { s, spare: None }
    }
    fn next_u64(&mut self) -> u64 {
        let r = self.s[1].wrapping_mul(5).rotate_left(7).wrapping_mul(9);
        let t = self.s[1] << 17;
        self.s[2] ^= self.s[0];
        self.s[3] ^= self.s[1];
        self.s[1] ^= self.s[2];
        self.s[0] ^= self.s[3];
        self.s[2] ^= t;
        self.s[3] = self.s[3].rotate_left(45);
        r
    }
    fn bits4(&mut self) -> u32 {
        (self.next_u64() >> 60) as u32
    }
    fn coin(&mut self) -> bool {
        self.next_u64() >> 63 != 0
    }
    /// Uniform in (-1, 1).
    fn unit(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) * (2.0 / (1u64 << 53) as f64) - 1.0
    }
    /// A standard normal value (Marsaglia's polar method, two at a time).
    fn normal(&mut self) -> f64 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        loop {
            let (x, y) = (self.unit(), self.unit());
            let r2 = x * x + y * y;
            if r2 > 0.0 && r2 < 1.0 {
                let k = (-2.0 * r2.ln() / r2).sqrt();
                self.spare = Some(y * k);
                return x * k;
            }
        }
    }
}

// ---- the transmitter ----

/// A function of time (s) to an antenna's amplitude.
pub type Fade = Box<dyn Fn(f64) -> f64 + Send>;

pub struct Options {
    /// Its video mode.
    pub mode: &'static Mode,
    /// The mode it says it is in: the status packet's first byte on its data link (need not be `mode`'s: the decoder
    /// holds back the frames of a VTX that says a mode it does not take). None: no data link.
    pub status: Option<u8>,
    /// The camera's shape its status packet gives (0xAA 4:3, 0x55 16:9).
    pub ratio: u8,
    /// With the data link, an OSD character it sends at the screen's top left; 0: none.
    pub osd_char: i32,
    /// Its centre (the channel) from the samples' centre, Hz.
    pub offset_hz: f64,
    /// The signal's rms in 12-bit ADC units (the radio's gain aims at 150).
    pub level: f64,
    /// Its power density over the noise's: what the decoder reads as an antenna's signal over noise.
    pub snr_db: f64,
    /// Its sample clock against the adapter's, as the decoder reads it (+ = slower).
    pub clock_ppm: f64,
    /// The second antenna (path B), when `next` is asked for it: the same signal b_gain as strong, turned by b_phase
    /// (radians), b_lead samples ahead of A (the 8812BU's B leads A by 5.9 at 40 MS/s), with noise of its own.
    pub b_gain: f64,
    pub b_phase: f64,
    pub b_lead: usize,
    /// B's input dead: its samples all zeros (its noise is drawn all the same, so A's is as with B live).
    pub b_dead: bool,
    /// Each antenna's amplitude against time (s from the first sample), for fades; None: 1.
    pub fade_a: Option<Fade>,
    pub fade_b: Option<Fade>,
    /// The adapter's own offset on each antenna's samples (its LO leak past the DC canceller): I, Q in ADC units.
    pub leak_a: (f64, f64),
    pub leak_b: (f64, f64),
    /// The adapter's DC canceller as a one-pole high pass at this corner, Hz; 0: none.
    pub dc_notch_hz: f64,
    /// Symbols sent of the header's kind in place of picture symbols, by frame and symbol in it (a fade's turned
    /// symbols). They carry no cells; the frame's last cells are then not sent. None: none.
    pub header_kind: Option<Box<dyn Fn(i32, i32) -> bool + Send>>,
    /// The picture of each frame; None: `test_card` of the mode.
    pub picture: Option<Box<dyn Fn(i32) -> Picture + Send>>,
    /// The frames whose header comes a symbol late; None: `header_late`.
    pub late: Option<Box<dyn Fn(i32) -> bool + Send>>,
    pub seed: u64,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            mode: &K720P60,
            status: None,
            ratio: 0xAA,
            osd_char: 0,
            offset_hz: 0.0,
            level: 150.0,
            snr_db: 30.0,
            clock_ppm: 0.0,
            b_gain: 1.0,
            b_phase: 0.7,
            b_lead: 6,
            b_dead: false,
            fade_a: None,
            fade_b: None,
            leak_a: (0.0, 0.0),
            leak_b: (0.0, 0.0),
            dc_notch_hz: 0.0,
            header_kind: None,
            picture: None,
            late: None,
            seed: 1,
        }
    }
}

/// The 27 (17) -> 40 MS/s interpolator: phases, taps per phase.
const PHASES: usize = 512;
const TAPS: usize = 32;

pub struct Transmitter {
    o: Options,
    rng: Rng,
    link: Option<StatusLink>,
    h: Vec<f32>, // interpolator taps, (PHASES + 1) x TAPS
    sigma: f64,
    step: f64,
    /// The OFDM-rate stream from sample in0 on (silence before its first sample).
    inp: Vec<Cf>,
    in0: i64,
    /// 40 MS/s samples of the signal made ahead (path B's lead).
    clean: VecDeque<Cf>,
    k: u64,
    k_clean: u64,
    osc: (f64, f64),
    dc_a: (f64, f64),
    dc_b: (f64, f64),
    sym: u64,
    frame: i32,
    fsym: i32,
    /// The picture stream being sent and how much of it is.
    cells: Vec<u8>,
    ncell: usize,
}

impl Transmitter {
    pub fn new(o: Options) -> Self {
        let link = o.status.map(|s| StatusLink::new(s, o.ratio, o.osd_char));
        // windowed sinc cut off at the OFDM's Nyquist: flat to the outermost carrier, 60 dB down where the images of
        // the OFDM samples start (Kaiser, beta 5.65)
        let bessel0 = |x: f64| {
            let (mut s, mut t) = (1.0, 1.0);
            for k in 1..30 {
                let q = x / (2 * k) as f64;
                t *= q * q;
                s += t;
            }
            s
        };
        let (beta, half) = (5.65, TAPS as f64 / 2.0);
        let mut h = vec![0f32; (PHASES + 1) * TAPS];
        for ph in 0..=PHASES {
            let mut sum = 0f64;
            for t in 0..TAPS {
                let u = (t as f64 - (TAPS / 2 - 1) as f64) - ph as f64 / PHASES as f64;
                let sinc = if u.abs() < 1e-12 {
                    1.0
                } else {
                    (PI * u).sin() / (PI * u)
                };
                let r = u / half;
                let w = if r.abs() >= 1.0 {
                    0.0
                } else {
                    bessel0(beta * (1.0 - r * r).sqrt()) / bessel0(beta)
                };
                let v = (sinc * w) as f32;
                h[ph * TAPS + t] = v;
                sum += v as f64;
            }
            for t in 0..TAPS {
                h[ph * TAPS + t] /= sum as f32;
            }
        }
        let fs_ofdm = msps(o.mode.band) as f64 * 1e6;
        let band = 889.0 * fs_ofdm / N as f64; // Hz the carriers take
        let sigma = o.level * (FS / band / 10f64.powf(o.snr_db / 10.0) / 2.0).sqrt(); // per component
        let step = fs_ofdm / FS * (1.0 - o.clock_ppm * 1e-6);
        Transmitter {
            rng: Rng::new(o.seed),
            link,
            h,
            sigma,
            step,
            inp: vec![Cf::default(); TAPS / 2 - 1],
            in0: -((TAPS / 2 - 1) as i64),
            clean: VecDeque::new(),
            k: 0,
            k_clean: 0,
            osc: (1.0, 0.0),
            dc_a: (0.0, 0.0),
            dc_b: (0.0, 0.0),
            sym: 0,
            frame: 0,
            fsym: 0,
            cells: Vec::new(),
            ncell: 0,
            o,
        }
    }

    /// The next `pairs` samples of antenna A, and of B when given: int16 I, Q, the 12-bit value x 16, as a .cs16
    /// recording has them.
    pub fn next(&mut self, a: &mut [i16], mut b: Option<&mut [i16]>, pairs: usize) {
        let quant = |v: f64| (v.round().clamp(-2047.0, 2047.0) as i16) * 16;
        let w = 2.0 * PI * self.o.offset_hz / FS;
        let (sw, cw) = w.sin_cos();
        // B is the signal b_lead samples on: at the mixer's phase that far on too
        let turn_b = Cf::polar(
            self.o.b_gain as f32,
            (self.o.b_phase + w * self.o.b_lead as f64) as f32,
        );
        let (mut ga, mut gb) = (1f32, 1f32);
        let notch = 2.0 * PI * self.o.dc_notch_hz / FS; // the DC canceller's step towards each sample
        let sigma = self.sigma;
        // an antenna's sample with its noise, through the DC canceller, with the adapter's leak, quantized into iq
        let put = |rng: &mut Rng, s: Cf, dc: &mut (f64, f64), leak: (f64, f64), iq: &mut [i16]| {
            let (ni, nq) = (rng.normal() * sigma, rng.normal() * sigma);
            let (mut xr, mut xi) = (s.re as f64 + ni, s.im as f64 + nq);
            if notch > 0.0 {
                dc.0 += notch * (xr - dc.0);
                dc.1 += notch * (xi - dc.1);
                xr -= dc.0;
                xi -= dc.1;
            }
            iq[0] = quant(xr + leak.0);
            iq[1] = quant(xi + leak.1);
        };
        for i in 0..pairs {
            while self.clean.len() < self.o.b_lead + 1 {
                let s = self.clean_sample();
                self.clean.push_back(s);
            }
            if self.k.is_multiple_of(4096) {
                // the oscillator re-seeded from its exact phase
                let (s, c) = (w * self.k as f64).sin_cos();
                self.osc = (c, s);
            }
            if self.k.is_multiple_of(256) {
                // fades are slow: their amplitude every 6.4 us
                let t = self.k as f64 / FS;
                ga = self.o.fade_a.as_ref().map_or(1.0, |f| f(t) as f32);
                gb = self
                    .o
                    .fade_b
                    .as_ref()
                    .map_or(1.0, |f| f(t + self.o.b_lead as f64 / FS) as f32);
            }
            let osc = Cf::new(self.osc.0 as f32, self.osc.1 as f32);
            put(
                &mut self.rng,
                (self.clean[0] * osc).scale(ga),
                &mut self.dc_a,
                self.o.leak_a,
                &mut a[2 * i..2 * i + 2],
            );
            if let Some(b) = b.as_deref_mut() {
                let s = (self.clean[self.o.b_lead] * osc * turn_b).scale(gb);
                put(
                    &mut self.rng,
                    s,
                    &mut self.dc_b,
                    self.o.leak_b,
                    &mut b[2 * i..2 * i + 2],
                );
                if self.o.b_dead {
                    b[2 * i] = 0;
                    b[2 * i + 1] = 0;
                }
            }
            self.clean.pop_front();
            let (or, oi) = self.osc;
            self.osc = (or * cw - oi * sw, or * sw + oi * cw);
            self.k += 1;
        }
    }

    /// Frames begun so far.
    pub fn frames_begun(&self) -> i32 {
        self.frame + (self.fsym > 0) as i32
    }
    /// The cells of frame f as sent (`encode` of its picture), to compare the decoder's frames with.
    pub fn cells_of(&self, f: i32) -> Vec<u8> {
        let mut c = Vec::new();
        encode(&self.picture(f), self.o.mode, &mut c);
        c
    }
    pub fn mode(&self) -> &'static Mode {
        self.o.mode
    }

    fn picture(&self, f: i32) -> Picture {
        match &self.o.picture {
            Some(p) => p(f),
            None => test_card(f, self.o.mode),
        }
    }

    /// One 40 MS/s sample of the signal at the transmitter's centre, before the channel.
    fn clean_sample(&mut self) -> Cf {
        let p = self.k_clean as f64 * self.step; // its place in the OFDM-rate stream
        self.k_clean += 1;
        let base = p.floor() as i64;
        let ph = ((p - base as f64) * PHASES as f64).round() as usize;
        let first = base - (TAPS / 2 - 1) as i64;
        while self.in0 + (self.inp.len() as i64) < first + TAPS as i64 {
            self.add_symbol();
        }
        if first - self.in0 > 1 << 16 {
            // what is behind every tap from here on
            self.inp.drain(..(first - self.in0) as usize);
            self.in0 = first;
        }
        let x = &self.inp[(first - self.in0) as usize..][..TAPS];
        let h = &self.h[ph * TAPS..][..TAPS];
        let (mut re, mut im) = (0f32, 0f32);
        for t in 0..TAPS {
            re += x[t].re * h[t];
            im += x[t].im * h[t];
        }
        Cf::new(re, im)
    }

    /// The next symbol of the frame under way, with its prefix, onto the OFDM-rate stream.
    fn add_symbol(&mut self) {
        let l = layout();
        let m = self.o.mode;
        // One stream of cells, a picture after the other: until a frame's own picture symbols the stream is still the
        // frame before's.
        if self.fsym == header_end(m, self.frame) {
            let p = self.picture(self.frame);
            encode(&p, m, &mut self.cells);
            self.ncell = 0;
        }
        let late = match &self.o.late {
            Some(f) => f(self.frame),
            None => header_late(m, self.frame),
        };
        let header_kind = self
            .o
            .header_kind
            .as_ref()
            .is_some_and(|f| f(self.frame, self.fsym));
        let cells = carries_cells(m, self.frame, self.fsym, self.sym, late) && !header_kind;
        let mut v = [Cf::default(); N];
        let ph = pilot_phase(self.sym);
        let mut scattered = [false; N];
        let mut n = ph;
        while n < 112 {
            let j = l.comb[n];
            n += 4;
            if l.hole[j] {
                continue; // carrier -4: in the empty centre, which the decoder reads its noise from
            }
            // stronger than the data: the decoder finds the quarter by power
            v[j] = Cf::new(
                if self.rng.coin() {
                    4.0 / 3.0
                } else {
                    -4.0 / 3.0
                },
                0.0,
            );
            scattered[j] = true;
        }
        for i in 0..24 {
            v[(PILOTS[i] as i32 + 513) as usize] = Cf::new(PILOT_SIGNS[i] as f32, 0.0);
        }
        for j in 0..N {
            if !l.band[j] || l.pilot[j] || scattered[j] || l.hole[j] {
                continue;
            }
            // a symbol of the header's kind: its points on the axes
            let r = self.rng.bits4();
            v[j] = if !cells && l.data[j] {
                axis_point(r)
            } else {
                qam(r)
            };
        }
        if cells {
            for i in 0..l.n_cell[ph] {
                let j = l.cell[ph][i] as usize;
                let c = if self.ncell < self.cells.len() {
                    self.ncell += 1;
                    self.cells[self.ncell - 1] as u32
                } else {
                    self.rng.bits4() // past the stream's end: any
                };
                v[j] = qam(c ^ l.gx[ph][j] as u32);
            }
        }
        if let Some(link) = &mut self.link {
            for k in (-11..=-9).rev() {
                v[(k + 513) as usize] = link.next_cell();
            }
        }
        // the symbol in time: carrier K at FFT index K (an inverse FFT by the forward one, conjugated)
        let mut x = [Cf::default(); N];
        let mut used = 0;
        for j in 0..N {
            x[(j + N - 513) % N] = v[j].conj();
            used += (v[j].norm() > 0.0) as i32;
        }
        fft1024_complex(&mut x);
        // one scale for every symbol: the mean power of a symbol's points (1, the scattered pilots 16/9) in use
        let g = (self.o.level / (used as f64 + 28.0 * (16.0 / 9.0 - 1.0)).sqrt()) as f32;
        self.inp
            .extend((0..T).map(|i| x[(i + N - CP) % N].conj().scale(g)));
        self.sym += 1;
        self.fsym += 1;
        if self.fsym == frame_length(m, self.frame) {
            self.fsym = 0;
            self.frame += 1;
        }
    }
}
