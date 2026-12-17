//! The data link: what the VTX sends beside the picture (its status, the flight controller's OSD characters), on
//! carriers -9, -10, -11. A Viterbi decoder (K = 7, 133 / 171 octal, decided 64 cells back), the 128-bit blocks by
//! their sync words, the bit permutation and idle XOR, the firmware's packets with their two checksums, and the
//! goggles' screen. Streaming port of kepyur's spike/osd.py.

use crate::complex::Cf;
use crate::tables::{DL_IDLE, DL_PERM};
use std::sync::OnceLock;

/// The OSD screen and the VTX's status as the data link has them.
#[derive(Clone, Debug)]
pub struct Osd {
    /// Changes whenever the screen (cols, rows, cell) does.
    pub serial: u32,
    /// 0 x 0 until an OSD row arrives, then the goggles' 50 x 18 (a 30 x 16 grid is laid out on it as they do) or
    /// 53 x 20.
    pub cols: i32,
    pub rows: i32,
    /// Character code, + 256 for the second font page; 0 = empty.
    pub cell: [[u16; Osd::COLS]; Osd::ROWS],
    pub have_status: bool,
    /// The status packet: video format, FC name (4), counter, 0x80 + temperature level, font, 0, camera id, fc lock,
    /// ratio (0xaa = 4:3), firmware version (3).
    pub status: [u8; 15],
    /// Status packets in a row whose video format byte was the same, since a reset.
    pub status_repeats: u32,
    /// Packets with both checksums right; headers that failed.
    pub packets: u64,
    pub bad: u64,
}

impl Osd {
    /// The largest screen.
    pub const COLS: usize = 53;
    pub const ROWS: usize = 20;
}

impl Default for Osd {
    fn default() -> Self {
        Osd {
            serial: 0,
            cols: 0,
            rows: 0,
            cell: [[0; Osd::COLS]; Osd::ROWS],
            have_status: false,
            status: [0; 15],
            status_repeats: 0,
            packets: 0,
            bad: 0,
        }
    }
}

/// state = the last 6 input bits, newest in bit 0. For a state reached with input b = s & 1 from p0 = s >> 1 or
/// p1 = p0 | 32: the two outputs as +-1.
struct Code {
    eu: [[f32; 64]; 2],
    ev: [[f32; 64]; 2],
    /// The firmware's crc8 table: polynomial 0xD5.
    crc8: [u8; 256],
}

fn code() -> &'static Code {
    static C: OnceLock<Code> = OnceLock::new();
    C.get_or_init(|| {
        let mut c = Code {
            eu: [[0.0; 64]; 2],
            ev: [[0.0; 64]; 2],
            crc8: [0; 256],
        };
        for s in 0..64 {
            for hi in 0..2 {
                let reg = (((s >> 1) | if hi == 1 { 32 } else { 0 }) << 1) | (s & 1);
                let tap = |mask: i32| {
                    if (reg & mask).count_ones() & 1 == 1 {
                        1.0f32
                    } else {
                        -1.0
                    }
                };
                c.eu[hi as usize][s as usize] = tap(0b1101101);
                c.ev[hi as usize][s as usize] = tap(0b1001111);
            }
        }
        for i in 0..256 {
            let mut v = i as i32;
            for _ in 0..8 {
                v = if v & 0x80 != 0 {
                    ((v << 1) ^ 0xD5) & 0xFF
                } else {
                    (v << 1) & 0xFF
                };
            }
            c.crc8[i] = v as u8;
        }
        c
    })
}

/// Bits 2..7 of a block; inverted in place 0 of the 8-block cycle.
const SYNC: [u8; 6] = [1, 0, 0, 1, 1, 1];
const HIST: usize = 256;
const LAG: u64 = 64;

pub struct DataLink {
    pm: [f32; 64],
    /// Per cell: bit s = state s was reached from its upper predecessor.
    hist: [u64; HIST],
    n: u64,
    synced: bool,
    ring: [u8; 1024],
    nb: u64,
    blk: [u8; 128],
    fill: usize,
    place: i32,
    pol: u8,
    bad_sync: i32,
    buf: [u8; 128],
    nbuf: usize,
    osd: Osd,
}

impl Default for DataLink {
    fn default() -> Self {
        Self::new()
    }
}

impl DataLink {
    pub fn new() -> Self {
        let mut d = DataLink {
            pm: [0.0; 64],
            hist: [0; HIST],
            n: 0,
            synced: false,
            ring: [0; 1024],
            nb: 0,
            blk: [0; 128],
            fill: 0,
            place: 0,
            pol: 0,
            bad_sync: 0,
            buf: [0; 128],
            nbuf: 0,
            osd: Osd::default(),
        };
        d.reset();
        d
    }

    /// Lock lost or found: forget the stream. The screen stays (every row is sent again within a second).
    pub fn reset(&mut self) {
        self.pm = [0.0; 64];
        self.n = 0;
        self.synced = false;
        self.nb = 0;
        self.fill = 0;
        self.bad_sync = 0;
        self.nbuf = 0;
        self.osd.status_repeats = 0;
    }

    /// Carriers -9, -10, -11 of one symbol, equalized as the picture's cells are (points on the diagonals).
    pub fn push(&mut self, c: &[Cf; 3]) {
        // the picture's grid has these cells at 45 degrees + a quarter turn each; u and v are the two axes
        for z in c {
            self.cell(z.im, z.re);
        }
    }

    pub fn osd(&self) -> &Osd {
        &self.osd
    }

    fn cell(&mut self, su: f32, sv: f32) {
        let code = code();
        let mut nm = [0f32; 64];
        let mut dec = 0u64;
        #[allow(clippy::needless_range_loop)] // several arrays in step, as the C++ has it
        for s in 0..64 {
            let m0 = self.pm[s >> 1] + su * code.eu[0][s] + sv * code.ev[0][s];
            let m1 = self.pm[(s >> 1) | 32] + su * code.eu[1][s] + sv * code.ev[1][s];
            nm[s] = if m0 < m1 { m1 } else { m0 };
            dec |= ((m1 > m0) as u64) << s;
        }
        self.pm = nm;
        self.hist[(self.n % HIST as u64) as usize] = dec;
        self.n += 1;
        if self.n < 128 + LAG || !(self.n - LAG).is_multiple_of(128) {
            return;
        }
        // decide the 128 cells that are now LAG back, from the best state
        let mut best = 0;
        for s in 1..64 {
            if self.pm[s] > self.pm[best] {
                best = s;
            }
        }
        let top = self.pm[best];
        for m in &mut self.pm {
            *m -= top;
        }
        let mut out = [0u8; 128 + LAG as usize];
        let mut s = best;
        for i in 0..(128 + LAG) as usize {
            out[128 + LAG as usize - 1 - i] = (s & 1) as u8;
            let h = self.hist[((self.n - 1 - i as u64) % HIST as u64) as usize];
            s = (s >> 1) | if (h >> s) & 1 != 0 { 32 } else { 0 };
        }
        for &b in &out[..128] {
            self.bit(b);
        }
    }

    fn bit(&mut self, b: u8) {
        if self.synced {
            self.blk[self.fill] = b ^ self.pol;
            self.fill += 1;
            if self.fill == 128 {
                self.block();
                self.fill = 0;
            }
            return;
        }
        // 8 blocks back to back whose sync words are all right, one of them (place 0) inverted; the bits may all be
        // inverted too: the 7 alike give the polarity
        self.ring[(self.nb % 1024) as usize] = b;
        self.nb += 1;
        if self.nb < 1024 {
            return;
        }
        let mut odd = -1i32;
        let mut ones = 0;
        for j in 0..8u64 {
            let at = self.nb - 1024 + 128 * j + 2;
            let x = self.ring[(at % 1024) as usize] ^ SYNC[0];
            for (i, &sy) in SYNC.iter().enumerate().skip(1) {
                if self.ring[((at + i as u64) % 1024) as usize] ^ sy != x {
                    return;
                }
            }
            ones += x as i32;
            if x != 0 {
                odd = j as i32;
            }
        }
        if ones != 1 && ones != 7 {
            return;
        }
        self.pol = (ones == 7) as u8;
        if self.pol != 0 {
            for j in 0..8u64 {
                if self.ring[((self.nb - 1024 + 128 * j + 2) % 1024) as usize] == SYNC[0] {
                    odd = j as i32; // the one that is not inverted
                }
            }
        }
        self.synced = true;
        self.fill = 0;
        self.bad_sync = 0;
        self.nb = 0;
        self.place = (8 - odd) % 8;
    }

    fn block(&mut self) {
        let place = self.place;
        self.place = (self.place + 1) % 8;
        #[allow(clippy::needless_range_loop)] // several arrays in step, as the C++ has it
        for i in 0..6 {
            if self.blk[2 + i] != (SYNC[i] ^ (place == 0) as u8) {
                self.bad_sync += 1;
                if self.bad_sync == 4 {
                    self.synced = false;
                }
                return;
            }
        }
        self.bad_sync = 0;
        if !(self.blk[0] != 0 && self.blk[1] != 0) {
            return; // idle
        }
        let idle = &DL_IDLE[place as usize];
        let mut pay = [0u8; 120];
        for (i, p) in pay.iter_mut().enumerate() {
            *p = self.blk[8 + i] ^ ((idle[1 + i / 8] >> (7 - i % 8)) & 1);
        }
        for d in 0..15 {
            let mut v = 0u8;
            for i in 0..8 {
                v = (v << 1) | pay[DL_PERM[8 * d + i] as usize];
            }
            self.byte(v);
        }
    }

    fn drop_front(&mut self, k: usize) {
        self.nbuf -= k;
        self.buf.copy_within(k..k + self.nbuf, 0);
    }

    fn byte(&mut self, v: u8) {
        self.buf[self.nbuf] = v;
        self.nbuf += 1;
        let crc8 = &code().crc8;
        // 56 80 type len data[len] crc0 crc1; the firmware's longest packet is 74 bytes
        loop {
            if self.nbuf > 0 && self.buf[0] != 0x56 {
                self.drop_front(1);
                continue;
            }
            if self.nbuf >= 2 && self.buf[1] != 0x80 {
                self.drop_front(1);
                continue;
            }
            if self.nbuf < 4 {
                return;
            }
            let len = self.buf[3] as usize;
            let all = len + 6;
            if all > 74 {
                self.osd.bad += 1;
                self.drop_front(2);
                continue;
            }
            if self.nbuf < all {
                return;
            }
            let (mut c0, mut c1) = (0u8, 0u8);
            for &b in &self.buf[..all - 2] {
                c0 ^= b;
                c1 = crc8[(c1 ^ b) as usize];
            }
            if c0 != self.buf[all - 2] || c1 != self.buf[all - 1] {
                self.osd.bad += 1;
                self.drop_front(2);
                continue;
            }
            self.osd.packets += 1;
            let mut d = [0u8; 128];
            d[..len].copy_from_slice(&self.buf[4..4 + len]);
            self.packet(self.buf[2], &d[..len]);
            self.drop_front(all);
        }
    }

    fn packet(&mut self, ty: u8, d: &[u8]) {
        let n = d.len();
        let o = &mut self.osd;
        if ty == 0xFF {
            if n == 15 {
                o.status_repeats = if o.have_status && o.status[0] == d[0] {
                    (o.status_repeats + 1).min(1000)
                } else {
                    1
                };
                o.status.copy_from_slice(d);
                o.have_status = true;
            }
            return;
        }
        // an OSD row: a mask of the columns that hold a character, (30 x 16 only: 4 bytes marking where strings
        // start,) the characters, a bit per character for the second font page. The screen is the goggles': 50 x 18
        // whatever the VTX's grid (hdzero-goggle msp_displayport.c parser_osd); 53 x 20 is kept as it is.
        let res = ((ty >> 5) & 3) as i32;
        let row = (ty & 31) as usize;
        let hd = res == 1 || res == 3;
        let in_cols = match res {
            1 => 50,
            3 => 53,
            _ => 30,
        };
        let in_rows = match res {
            1 => 18,
            3 => 20,
            _ => 16,
        };
        let text = if hd { 7 } else { 8 };
        let (cols, rows) = if res == 3 { (53, 20) } else { (50, 18) };
        if ty >> 7 != 0 || row >= in_rows || n < text {
            return;
        }
        let mut on = 0;
        for c in 0..in_cols {
            on += ((d[c >> 3] >> (c & 7)) & 1) as usize;
        }
        if text + on > n {
            return;
        }
        let loc = if res == 0 {
            d[4] as u32 | (d[5] as u32) << 8 | (d[6] as u32) << 16 | (d[7] as u32) << 24
        } else {
            0
        };
        let mut line = [0u16; Osd::COLS];
        let (mut k, mut w) = (0usize, 0usize);
        for c in 0..in_cols {
            let mut ch = 0u16;
            if (d[c >> 3] >> (c & 7)) & 1 != 0 {
                let at = text + on + (k >> 3);
                ch = d[text + k] as u16
                    + if at < n && (d[at] >> (k & 7)) & 1 != 0 {
                        256
                    } else {
                        0
                    };
                k += 1;
            }
            if res == 0 {
                if (loc >> c) & 1 != 0 {
                    w = (c * 427) >> 8;
                }
                line[w] = ch;
                w = if w + 1 < 50 { w + 1 } else { 0 };
            } else {
                line[if res == 2 { c + 10 } else { c }] = ch;
            }
        }
        let to = if res == 2 { row + 1 } else { row };
        if o.cols != cols || o.rows != rows {
            o.cell = [[0; Osd::COLS]; Osd::ROWS];
            o.cols = cols;
            o.rows = rows;
            o.serial = o.serial.wrapping_add(1);
        }
        if o.cell[to] != line {
            o.cell[to] = line;
            o.serial = o.serial.wrapping_add(1);
        }
    }
}
