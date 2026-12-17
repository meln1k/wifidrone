use std::sync::OnceLock;

use crate::carriers::{self, carrier, COMB_STEP, END};
use crate::tables::{DATA_CELL, N};

pub(super) const PIECE: usize = 32;
/// What the decoder reads off the carriers' roles (`carriers::layout`), as bin lists and masks.
pub(super) struct Layout {
    pub c: &'static carriers::Layout,
    /// the cells every pilot phase carries
    pub all_data: [u8; N],
    pub all_data_f: [f32; N],
    pub n_all_data: i32,
    /// the data carriers off the comb: the symbol's power is read on them
    pub scale_f: [f32; N],
    pub n_scale: i32,
    /// carriers of the band but its empty centre, and those of the centre but carrier 0
    pub occupied: Vec<i32>,
    pub empty: Vec<i32>,
    /// Pieces of at most PIECE cells whose carriers are next to each other, with the decisions laid out from the
    /// highest carrier down: (from, len).
    pub piece: [Vec<(u16, u8)>; 4],
}

pub(super) fn lay() -> &'static Layout {
    static L: OnceLock<Layout> = OnceLock::new();
    L.get_or_init(|| {
        let c = carriers::layout();
        let mut l = Layout {
            c,
            all_data: [0; N],
            all_data_f: [0.0; N],
            n_all_data: 0,
            scale_f: [0.0; N],
            n_scale: 0,
            occupied: vec![],
            empty: vec![],
            piece: Default::default(),
        };
        #[allow(clippy::needless_range_loop)] // several arrays in step, as the C++ has it
        for j in 0..N {
            let k = carrier(j as i32);
            let scale = c.data[j] && k.rem_euclid(COMB_STEP) != 4;
            let all = DATA_CELL[0][j] & DATA_CELL[1][j] & DATA_CELL[2][j] & DATA_CELL[3][j];
            l.all_data[j] = all;
            l.all_data_f[j] = all as f32;
            l.n_all_data += all as i32;
            l.scale_f[j] = scale as i32 as f32;
            l.n_scale += scale as i32;
            if c.band[j] && !c.hole[j] {
                l.occupied.push(k);
            }
            if c.hole[j] && k != 0 {
                l.empty.push(k);
            }
        }
        for ph in 0..4 {
            let cell = &c.cell[ph][..c.n_cell[ph]];
            let mut i = 0;
            while i < cell.len() {
                let mut len = 1;
                while i + len < cell.len()
                    && len < PIECE
                    && cell[i + len] as usize == cell[i] as usize - len
                {
                    len += 1;
                }
                l.piece[ph].push(((END - 1 - cell[i] as usize) as u16, len as u8));
                i += len;
            }
        }
        l
    })
}
