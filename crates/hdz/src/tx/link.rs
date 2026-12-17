//! The data link: the VTX's status packet over and over on carriers -11..-9.

use super::*;

/// The VTX's status packet sent over and over as the data link's cells (what datalink reads, backwards); with an OSD
/// character, also an OSD row (type 20, row 0) holding it in its first column. 15 bytes to a block of 128 bits: the
/// block's first byte marks it in use and holds the sync word of its place in the cycle of 8, the 15 bytes' bits
/// follow, permuted (DL_PERM) and XORed with the idle block's. Every bit goes through the convolutional code (K = 7),
/// whose two outputs are the signs of a cell's two axes.
pub struct StatusLink {
    pub(super) bits: Vec<u8>, // the cycle's 8 blocks
    pub(super) at: usize,
    pub(super) coder: u32,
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
