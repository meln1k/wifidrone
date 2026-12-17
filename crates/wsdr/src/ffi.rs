//! The C ABI of src/shim.cpp. The `#[repr(C)]` structs here (and [`RxSettings`], [`BankMeta`]) mirror the shim's;
//! `layout!` asserts the same sizes and offsets as its `LAYOUT_SIZE` / `AT` lines, so a change on one side alone
//! does not compile.
use std::ffi::{c_char, c_void};

use crate::{BankMeta, RxSettings};

pub const OK: i32 = 0;
pub const E_NOT_FOUND: i32 = 1;
pub const E_PERMISSION: i32 = 2;
pub const E_BUSY: i32 = 3;

/// Size of the message buffers handed to the shim.
pub const ERR_LEN: usize = 512;

#[repr(C)]
pub struct Rx {
    _p: [u8; 0],
}

#[repr(C)]
pub struct Caps {
    pub pid: u16,
    pub cu: bool,
    pub superspeed: bool,
    pub chip: [c_char; 64],
    pub min_rate_sel: i32,
    pub gapped_min_rate_sel: i32,
    pub paths: i32,
    pub gain_max: f64,
    pub gain_step: f64,
}

#[repr(C)]
#[derive(Default)]
pub struct Status {
    pub state: i32,
    pub gave_up: i32,
    pub banks: u64,
    pub restarts: u64,
    pub channel: i32,
    pub width: i32,
    pub centre_hz: f64,
    pub fs: f64,
    pub gen: u32,
    pub cfg: u32,
    pub running: bool,
    pub settling: bool,
    pub gapped: bool,
    pub start_retries: u32,
    pub reopens: u64,
    pub gain_retries: u32,
    pub step: i32,
    pub pass: u32,
    pub start_late_skips: u64,
    pub mid_drops: u64,
    pub unwedged: u64,
    pub stale: u64,
    pub polls: u64,
    pub submit_ns: u64,
    pub pass_ns: u64,
}

#[repr(C)]
pub struct Adapter {
    pub vid: u16,
    pub pid: u16,
    pub rtl_pid: u16,
    pub bus: u8,
    pub speed: i32,
    pub port: [c_char; 32],
}

macro_rules! layout {
    ($t:ty, $size:expr; $($f:ident @ $off:expr),* $(,)?) => {
        const _: () = {
            assert!(std::mem::size_of::<$t>() == $size);
            $(assert!(std::mem::offset_of!($t, $f) == $off);)*
        };
    };
}

layout!(RxSettings, 40; freq @ 0, centre @ 8, rate_sel @ 16, wide @ 20, agc @ 21, gain_db @ 24,
        allow_gapped @ 32, depth @ 36);
layout!(BankMeta, 72; seq @ 0, gen @ 8, cfg @ 12, fs @ 16, centre_hz @ 24, shift_hz @ 32, paths @ 40, cu @ 44,
        gapped @ 45, step @ 48, pass @ 52, gain_db @ 56, end_us @ 64);
layout!(Caps, 96; pid @ 0, cu @ 2, superspeed @ 3, chip @ 4, min_rate_sel @ 68, gapped_min_rate_sel @ 72,
        paths @ 76, gain_max @ 80, gain_step @ 88);
layout!(Status, 144; state @ 0, gave_up @ 4, banks @ 8, restarts @ 16, channel @ 24, width @ 28, centre_hz @ 32,
        fs @ 40, gen @ 48, cfg @ 52, running @ 56, settling @ 57, gapped @ 58, start_retries @ 60, reopens @ 64,
        gain_retries @ 72, step @ 76, pass @ 80, start_late_skips @ 88, mid_drops @ 96, unwedged @ 104,
        stale @ 112, polls @ 120, submit_ns @ 128, pass_ns @ 136);
layout!(Adapter, 44; vid @ 0, pid @ 2, rtl_pid @ 4, bus @ 6, speed @ 8, port @ 12);

pub type BankFn = unsafe extern "C" fn(*mut c_void, *const u8, usize, *const BankMeta);
pub type FreeFn = unsafe extern "C" fn(*mut c_void);

extern "C" {
    pub fn wsdr_rx_new(log_level: i32) -> *mut Rx;
    pub fn wsdr_rx_free(r: *mut Rx);
    pub fn wsdr_rx_open(
        r: *mut Rx,
        pid: u16,
        s: *const RxSettings,
        bus: i32,
        port: *const c_char,
        err: *mut c_char,
        err_len: usize,
    ) -> i32;
    pub fn wsdr_rx_caps(r: *const Rx, out: *mut Caps, err: *mut c_char, err_len: usize) -> i32;
    pub fn wsdr_rx_start(
        r: *mut Rx,
        f: BankFn,
        user: *mut c_void,
        free_user: FreeFn,
        err: *mut c_char,
        err_len: usize,
    ) -> i32;
    pub fn wsdr_rx_stop(r: *mut Rx, err: *mut c_char, err_len: usize) -> i32;
    pub fn wsdr_rx_set(r: *mut Rx, s: *const RxSettings, err: *mut c_char, err_len: usize) -> i32;
    pub fn wsdr_rx_settings(
        r: *const Rx,
        out: *mut RxSettings,
        err: *mut c_char,
        err_len: usize,
    ) -> i32;
    pub fn wsdr_rx_normalized(r: *const Rx, s: *const RxSettings, out: *mut RxSettings);
    #[allow(clippy::too_many_arguments)]
    pub fn wsdr_rx_status(
        r: *const Rx,
        out: *mut Status,
        error: *mut c_char,
        error_len: usize,
        last_fault: *mut c_char,
        last_fault_len: usize,
        err: *mut c_char,
        err_len: usize,
    ) -> i32;
    pub fn wsdr_rx_sweep(
        r: *mut Rx,
        centres: *const f64,
        n: usize,
        dwell_s: f64,
        gap_s: f64,
        err: *mut c_char,
        err_len: usize,
    ) -> i32;
    pub fn wsdr_rx_sweeping(r: *const Rx, out: *mut bool, err: *mut c_char, err_len: usize) -> i32;

    pub fn wsdr_rate_of(rate_sel: i32) -> f64;
    pub fn wsdr_width_of(s: *const RxSettings, cu: bool) -> i32;
    pub fn wsdr_centre_for(s: *const RxSettings, cu: bool) -> f64;
    pub fn wsdr_in_reach(s: *const RxSettings, cu: bool) -> bool;
    pub fn wsdr_full_width(s: *const RxSettings, cu: bool) -> bool;
    pub fn wsdr_channel_for(freq: f64, width: i32) -> i32;
    pub fn wsdr_centre_of(centre: i32) -> f64;
    pub fn wsdr_igi_for(db: f64, cu: bool) -> i32;
    pub fn wsdr_gain_step(cu: bool) -> f64;
    pub fn wsdr_gain_of(igi: i32, cu: bool) -> f64;
    pub fn wsdr_gain_max(cu: bool) -> f64;

    pub fn wsdr_list_adapters(
        out: *mut Adapter,
        max: usize,
        err: *mut c_char,
        err_len: usize,
    ) -> i32;
    pub fn wsdr_request_usb_mode(
        pid: u16,
        bus: i32,
        port: *const c_char,
        to: i32,
        force: bool,
        detail: *mut c_char,
        detail_len: usize,
    ) -> i32;
}

/// The text the shim wrote into a buffer (it always terminates it; a zeroed buffer reads as "").
pub fn c_str(buf: &[c_char]) -> String {
    let bytes: Vec<u8> = buf
        .iter()
        .take_while(|&&c| c != 0)
        .map(|&c| c as u8)
        .collect();
    String::from_utf8_lossy(&bytes).into_owned()
}

/// Calls a shim function that takes an error buffer; a non-zero code becomes an Error with the message.
pub fn call(f: impl FnOnce(*mut c_char, usize) -> i32) -> Result<(), crate::Error> {
    let mut err = [0 as c_char; ERR_LEN];
    match f(err.as_mut_ptr(), err.len()) {
        OK => Ok(()),
        _ => Err(crate::Error::new(c_str(&err))),
    }
}
