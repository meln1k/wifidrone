//! Safe Rust bindings to wifi-sdr's `wsdr::Receiver` (src/receiver.h): an RTL8812BU (or 8812CU / 8812EU) USB
//! Wi-Fi adapter as a tunable receiver that hands over raw IQ in 64 KiB banks.
//!
//! The C++ is built by Nix (the flake's `wsdr` package, `$WSDR_PREFIX`); `src/shim.cpp` puts a C ABI over it.
//!
//! - [`Receiver`]: open an adapter, start a stream with a sink called for every bank, retune, read the status.
//! - [`la_i`], [`la_q`], [`path_b_i`], [`path_b_q`]: the bank's 64-bit LA words to 12-bit I/Q (pure Rust).
//! - [`list_adapters`], [`request_usb3`], [`ensure_usb3`]: a cold-plugged 8812BU enumerates at USB 2, and
//!   40 MS/s needs USB 3; this switches it, as rtw88 does at probe (wifi-sdr's usbmode.h).
use std::ffi::{c_char, c_void, CString};
use std::fmt;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr::NonNull;
use std::time::{Duration, Instant};

// ---- USB ids (session.h) ----

/// Realtek's USB vendor id.
pub const REALTEK_VID: u16 = 0x0bda;
/// RTL8812BU (RTL8822B die): the HDZero adapter, USB 3 capable.
pub const PID_8812BU: u16 = 0xb812;
/// RTL8812CU (RTL8822C die, Jaguar3): USB 2 rates only.
pub const PID_8812CU: u16 = 0xc812;
/// RTL8812EU (RTL8822E die): runs the 8822C code unchanged.
pub const PID_8812EU: u16 = 0xa81a;

/// An OEM-branded dongle: a supported Realtek chip under the brand's own USB id.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UsbAlias {
    pub vid: u16,
    pub pid: u16,
    /// The Realtek pid it stands for.
    pub rtl_pid: u16,
}

/// session.h's `kUsbAliases`. A new entry also needs its line in udev/70-hdzrx.rules.
pub const USB_ALIASES: [UsbAlias; 3] = [
    // TP-Link Archer T3U Plus
    UsbAlias {
        vid: 0x2357,
        pid: 0x0138,
        rtl_pid: PID_8812BU,
    },
    // TP-Link Archer T4U v3
    UsbAlias {
        vid: 0x2357,
        pid: 0x0115,
        rtl_pid: PID_8812BU,
    },
    // TP-Link Archer T3U
    UsbAlias {
        vid: 0x2357,
        pid: 0x012d,
        rtl_pid: PID_8812BU,
    },
];

/// The Realtek pids [`Receiver::open`] takes.
pub const SUPPORTED_PIDS: [u16; 3] = [PID_8812BU, PID_8812CU, PID_8812EU];

/// The Realtek pid a USB descriptor stands for: its own pid under 0bda, an alias's, else 0 (session.h).
pub fn realtek_pid(vid: u16, pid: u16) -> u16 {
    if vid == REALTEK_VID {
        return pid;
    }
    USB_ALIASES
        .iter()
        .find(|a| a.vid == vid && a.pid == pid)
        .map_or(0, |a| a.rtl_pid)
}

/// The Jaguar3 adapters (8822C, 8822E): the 8822C LA layout, USB 2 rates.
pub fn jaguar3_pid(pid: u16) -> bool {
    pid == PID_8812CU || pid == PID_8812EU
}

// ---- banks ----

/// Bytes in one bank the sink gets (64 KiB).
pub const BANK_BYTES: usize = 0x10000;
/// LA words (samples) in a bank.
pub const BANK_SAMPLES: usize = BANK_BYTES / 8;

/// The bank's LA words, little-endian 64-bit (a trailing partial word is ignored).
pub fn words(bank: &[u8]) -> impl Iterator<Item = u64> + '_ {
    bank.as_chunks::<8>()
        .0
        .iter()
        .map(|c| u64::from_le_bytes(*c))
}

#[inline]
fn sext12(v: u64) -> i16 {
    (((v & 0xfff) as u16) << 4) as i16 >> 4
}

/// Path A I: bits \[11:0\] of the LA word, signed 12-bit (stream88xx.h `la_i`; both chips).
#[inline]
pub fn la_i(w: u64) -> i16 {
    sext12(w)
}

/// Path A Q: bits \[23:12\] (stream88xx.h `la_q`; both chips).
#[inline]
pub fn la_q(w: u64) -> i16 {
    sext12(w >> 12)
}

/// Path B I (stream_cu.h `path_b_i`): the 8822C (`cu`) at \[55:44\]; the 8822B (dma_type 4, both paths) at
/// \[35:24\], in path A's layout.
#[inline]
pub fn path_b_i(w: u64, cu: bool) -> i16 {
    if cu {
        sext12(w >> 44)
    } else {
        la_i(w >> 24)
    }
}

/// Path B Q (stream_cu.h `path_b_q`): the 8822C at \[43:32\]; the 8822B at \[47:36\].
#[inline]
pub fn path_b_q(w: u64, cu: bool) -> i16 {
    if cu {
        sext12(w >> 32)
    } else {
        la_q(w >> 24)
    }
}

// ---- the plain structs (receiver.h) ----

/// What the receiver is asked to do (receiver.h `RxSettings`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RxSettings {
    /// Requested centre (Hz).
    pub freq: f64,
    /// Where to put the hardware centre instead (the channel nearest it); 0: nearest `freq`.
    pub centre: f64,
    /// fs = 80 MHz >> rate_sel: 5 = 2.5, 4 = 5, 3 = 10, 2 = 20, 1 = 40 MS/s; 0 = 80 MS/s (gapped only).
    pub rate_sel: i32,
    /// At 40 MS/s (and on the 8812BU at 20 MS/s): a 40 MHz channel.
    pub wide: bool,
    /// The chip's AGC; false: fixed gain.
    pub agc: bool,
    pub gain_db: f64,
    /// Rates below `min_rate_sel` stream gapped.
    pub allow_gapped: bool,
    /// Bulk-IN transfers kept queued (~16 kB each); 0: the receiver's default.
    pub depth: i32,
}

impl Default for RxSettings {
    fn default() -> Self {
        RxSettings {
            freq: 5180e6,
            centre: 0.0,
            rate_sel: 5,
            wide: true,
            agc: false,
            gain_db: 30.0,
            allow_gapped: false,
            depth: 0,
        }
    }
}

/// The opened adapter (receiver.h `RxCaps`).
#[derive(Clone, Debug, PartialEq)]
pub struct RxCaps {
    pub pid: u16,
    /// Jaguar3 (8822C / 8822E): path B elsewhere in the LA word, USB 2 rates only.
    pub cu: bool,
    pub superspeed: bool,
    pub chip: String,
    /// Fastest rate streamed continuously.
    pub min_rate_sel: i32,
    /// Fastest rate in gapped mode; 6 = none.
    pub gapped_min_rate_sel: i32,
    pub paths: i32,
    pub gain_max: f64,
    pub gain_step: f64,
}

/// What came with a bank (receiver.h `BankMeta`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BankMeta {
    /// Banks since start(), counting those a run dropped: a step of more than 1 within a gen is missing samples.
    pub seq: u64,
    /// Stream run: changes on every restart (reset DSP state when it does).
    pub gen: u32,
    /// Settings generation.
    pub cfg: u32,
    pub fs: f64,
    /// Hardware centre (Hz).
    pub centre_hz: f64,
    /// Requested freq - hardware centre.
    pub shift_hz: f64,
    pub paths: i32,
    pub cu: bool,
    /// Banks are complete captures but not contiguous.
    pub gapped: bool,
    /// Sweep step of this run (-1: not sweeping).
    pub step: i32,
    pub pass: u32,
    /// Fixed gain the bank was taken at; < 0: AGC, or a gain change under way.
    pub gain_db: f64,
    /// On the adapter's clock, from the bank's last sample to its last packet shipped (µs).
    pub end_us: f64,
}

/// receiver.h `RxState`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RxState {
    Closed,
    Opening,
    Starting,
    Streaming,
    /// Unplugged or dead: the worker ended.
    Lost,
    Error,
}

/// Why the worker ended by itself with state Error (receiver.h `RxGaveUp`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RxGaveUp {
    No,
    /// The 8822B's C2H engine wedged and would not come free: open the adapter again.
    Wedged,
    /// Five failed starts in a row.
    StreamFailing,
}

/// receiver.h `RxStatus`.
#[derive(Clone, Debug, PartialEq)]
pub struct RxStatus {
    pub state: RxState,
    pub gave_up: RxGaveUp,
    pub banks: u64,
    pub restarts: u64,
    /// The RF's centre channel.
    pub channel: i32,
    pub width: i32,
    pub centre_hz: f64,
    pub fs: f64,
    /// Last fault (cleared on a clean run start).
    pub error: String,
    /// Why the stream last restarted (kept until the next open).
    pub last_fault: String,
    pub gen: u32,
    pub cfg: u32,
    /// The worker is alive.
    pub running: bool,
    /// A settings change is waiting to be applied.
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

// ---- errors ----

/// Why [`Receiver::open`] failed (session.h `OpenError::Kind`, plus bring-up failures as `Other`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OpenErrorKind {
    /// No such adapter on the bus.
    NotFound,
    /// The device node is not writable: install the udev rule (udev/70-hdzrx.rules).
    PermissionDenied,
    /// Another process (or a kernel driver that could not be detached) holds it.
    Busy,
    Other,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OpenError {
    pub kind: OpenErrorKind,
    pub message: String,
}

impl fmt::Display for OpenError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let k = match self.kind {
            OpenErrorKind::NotFound => "not found",
            OpenErrorKind::PermissionDenied => "permission denied",
            OpenErrorKind::Busy => "busy",
            OpenErrorKind::Other => "error",
        };
        write!(f, "{k}: {}", self.message)
    }
}

impl std::error::Error for OpenError {}

/// A C++ exception from any other call, with its message.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Error(pub String);

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Error {}

// ---- the C ABI (shim.cpp); the structs mirror it field for field ----

mod ffi {
    use std::ffi::{c_char, c_void};

    pub const OK: i32 = 0;
    pub const E_NOT_FOUND: i32 = 1;
    pub const E_PERMISSION: i32 = 2;
    pub const E_BUSY: i32 = 3;

    #[repr(C)]
    pub struct Rx {
        _p: [u8; 0],
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    pub struct Settings {
        pub freq: f64,
        pub centre: f64,
        pub rate_sel: i32,
        pub wide: bool,
        pub agc: bool,
        pub gain_db: f64,
        pub allow_gapped: bool,
        pub depth: i32,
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
    pub struct BankMeta {
        pub seq: u64,
        pub gen: u32,
        pub cfg: u32,
        pub fs: f64,
        pub centre_hz: f64,
        pub shift_hz: f64,
        pub paths: i32,
        pub cu: bool,
        pub gapped: bool,
        pub step: i32,
        pub pass: u32,
        pub gain_db: f64,
        pub end_us: f64,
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

    pub type BankFn = unsafe extern "C" fn(*mut c_void, *const u8, usize, *const BankMeta);
    pub type FreeFn = unsafe extern "C" fn(*mut c_void);

    extern "C" {
        pub fn wsdr_rx_new(log_level: i32) -> *mut Rx;
        pub fn wsdr_rx_free(r: *mut Rx);
        pub fn wsdr_rx_open(
            r: *mut Rx,
            pid: u16,
            s: *const Settings,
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
        pub fn wsdr_rx_set(r: *mut Rx, s: *const Settings, err: *mut c_char, err_len: usize)
            -> i32;
        pub fn wsdr_rx_settings(
            r: *const Rx,
            out: *mut Settings,
            err: *mut c_char,
            err_len: usize,
        ) -> i32;
        pub fn wsdr_rx_normalized(
            r: *const Rx,
            s: *const Settings,
            out: *mut Settings,
            err: *mut c_char,
            err_len: usize,
        ) -> i32;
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
        pub fn wsdr_rx_sweeping(r: *const Rx) -> bool;

        pub fn wsdr_rate_of(rate_sel: i32) -> f64;
        pub fn wsdr_width_of(s: *const Settings, cu: bool) -> i32;
        pub fn wsdr_centre_for(s: *const Settings, cu: bool) -> f64;
        pub fn wsdr_in_reach(s: *const Settings, cu: bool) -> bool;
        pub fn wsdr_full_width(s: *const Settings, cu: bool) -> bool;
        pub fn wsdr_channel_for(freq: f64, width: i32) -> i32;
        pub fn wsdr_centre_of(centre: i32) -> f64;
        pub fn wsdr_igi_for(db: f64, cu: bool) -> i32;
        pub fn wsdr_gain_step(cu: bool) -> f64;
        pub fn wsdr_gain_of(igi: i32, cu: bool) -> f64;
        pub fn wsdr_gain_max(cu: bool) -> f64;

        pub fn wsdr_list_adapters(out: *mut Adapter, max: usize) -> i32;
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
}

const ERR_LEN: usize = 512;

fn c_str(buf: &[c_char]) -> String {
    // (the shim always terminates what it writes; a zeroed buffer reads as "")
    let bytes: Vec<u8> = buf
        .iter()
        .take_while(|&&c| c != 0)
        .map(|&c| c as u8)
        .collect();
    String::from_utf8_lossy(&bytes).into_owned()
}

fn to_c(s: &RxSettings) -> ffi::Settings {
    ffi::Settings {
        freq: s.freq,
        centre: s.centre,
        rate_sel: s.rate_sel,
        wide: s.wide,
        agc: s.agc,
        gain_db: s.gain_db,
        allow_gapped: s.allow_gapped,
        depth: s.depth,
    }
}

fn from_c(s: &ffi::Settings) -> RxSettings {
    RxSettings {
        freq: s.freq,
        centre: s.centre,
        rate_sel: s.rate_sel,
        wide: s.wide,
        agc: s.agc,
        gain_db: s.gain_db,
        allow_gapped: s.allow_gapped,
        depth: s.depth,
    }
}

/// Calls a shim function that takes an error buffer; a non-zero code becomes the message.
fn call(f: impl FnOnce(*mut c_char, usize) -> i32) -> Result<(), Error> {
    let mut err = [0 as c_char; ERR_LEN];
    match f(err.as_mut_ptr(), err.len()) {
        ffi::OK => Ok(()),
        _ => Err(Error(c_str(&err))),
    }
}

// ---- the receiver ----

type Sink = Box<dyn FnMut(&[u8], &BankMeta) + Send + 'static>;

/// Called by the stream thread for every bank. A panic must not unwind into C++ (that is undefined behaviour):
/// it is caught here and the process aborts, as a panic in the sink is a bug the stream cannot recover from.
unsafe extern "C" fn on_bank(
    user: *mut c_void,
    bank: *const u8,
    bytes: usize,
    meta: *const ffi::BankMeta,
) {
    let r = catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: user is the Box<Sink> wsdr_rx_start was given; the stream thread is its only caller, one bank
        // at a time; bank/meta are valid for the call.
        let sink = unsafe { &mut *(user as *mut Sink) };
        let bank = if bank.is_null() {
            &[][..]
        } else {
            unsafe { std::slice::from_raw_parts(bank, bytes) }
        };
        let m = unsafe { &*meta };
        let meta = BankMeta {
            seq: m.seq,
            gen: m.gen,
            cfg: m.cfg,
            fs: m.fs,
            centre_hz: m.centre_hz,
            shift_hz: m.shift_hz,
            paths: m.paths,
            cu: m.cu,
            gapped: m.gapped,
            step: m.step,
            pass: m.pass,
            gain_db: m.gain_db,
            end_us: m.end_us,
        };
        sink(bank, &meta);
    }));
    if r.is_err() {
        eprintln!("wsdr: the bank sink panicked on the stream thread; aborting");
        std::process::abort();
    }
}

/// Drops the sink once the Receiver lets go of it (a dropped closure may panic too).
unsafe extern "C" fn free_sink(user: *mut c_void) {
    // SAFETY: user came from Box::into_raw in Receiver::start, and the shim frees it exactly once
    let r = catch_unwind(AssertUnwindSafe(|| {
        drop(unsafe { Box::from_raw(user as *mut Sink) })
    }));
    if r.is_err() {
        eprintln!("wsdr: dropping the bank sink panicked; aborting");
        std::process::abort();
    }
}

/// One adapter as a tunable receiver (wifi-sdr's `wsdr::Receiver`). Closed when dropped.
pub struct Receiver {
    raw: NonNull<ffi::Rx>,
}

// SAFETY: wsdr::Receiver guards its settings and status with a mutex, and caps is written only by open. The calls
// that must not overlap (start, stop) take &mut self.
unsafe impl Send for Receiver {}
unsafe impl Sync for Receiver {}

impl Receiver {
    /// Opens and brings up the adapter (blocking, ~5 s). `pid`: the Realtek pid ([`PID_8812BU`]; an OEM alias of
    /// it is found too). `bus` / `port` (port path "1" or "1.2") pick one of several; `None`: any.
    /// A kernel driver bound to the adapter (rtw88_8822bu) is detached.
    pub fn open(
        pid: u16,
        settings: &RxSettings,
        bus: Option<u8>,
        port: Option<&str>,
    ) -> Result<Receiver, OpenError> {
        let other = |m: &str| OpenError {
            kind: OpenErrorKind::Other,
            message: m.to_owned(),
        };
        let port = CString::new(port.unwrap_or("")).map_err(|_| other("port has a NUL byte"))?;
        // devourer's log at Info (2) on stderr, its JSON events too
        let raw =
            NonNull::new(unsafe { ffi::wsdr_rx_new(2) }).ok_or_else(|| other("out of memory"))?;
        let rx = Receiver { raw };
        let s = to_c(settings);
        let mut err = [0 as c_char; ERR_LEN];
        let rc = unsafe {
            ffi::wsdr_rx_open(
                rx.raw.as_ptr(),
                pid,
                &s,
                bus.map_or(-1, i32::from),
                port.as_ptr(),
                err.as_mut_ptr(),
                err.len(),
            )
        };
        let kind = match rc {
            ffi::OK => return Ok(rx),
            ffi::E_NOT_FOUND => OpenErrorKind::NotFound,
            ffi::E_PERMISSION => OpenErrorKind::PermissionDenied,
            ffi::E_BUSY => OpenErrorKind::Busy,
            _ => OpenErrorKind::Other,
        };
        Err(OpenError {
            kind,
            message: c_str(&err),
        })
    }

    pub fn caps(&self) -> RxCaps {
        let mut c = ffi::Caps {
            pid: 0,
            cu: false,
            superspeed: false,
            chip: [0; 64],
            min_rate_sel: 0,
            gapped_min_rate_sel: 0,
            paths: 0,
            gain_max: 0.0,
            gain_step: 0.0,
        };
        // (copying a struct out cannot throw but std::string's copy; on that, the zeroed caps)
        let _ = call(|e, n| unsafe { ffi::wsdr_rx_caps(self.raw.as_ptr(), &mut c, e, n) });
        RxCaps {
            pid: c.pid,
            cu: c.cu,
            superspeed: c.superspeed,
            chip: c_str(&c.chip),
            min_rate_sel: c.min_rate_sel,
            gapped_min_rate_sel: c.gapped_min_rate_sel,
            paths: c.paths,
            gain_max: c.gain_max,
            gain_step: c.gain_step,
        }
    }

    /// Starts the worker; `sink` gets every bank on the stream thread, which is also libusb's event thread: it
    /// must only copy the bank out (a stall there faults the stream). A no-op while a worker runs (the sink is
    /// then dropped); after Lost / Error a new worker.
    pub fn start(
        &mut self,
        sink: impl FnMut(&[u8], &BankMeta) + Send + 'static,
    ) -> Result<(), Error> {
        let user = Box::into_raw(Box::new(Box::new(sink) as Sink)) as *mut c_void;
        // (the shim owns user from here on, failure or not, and frees it with free_sink)
        call(|e, n| unsafe {
            ffi::wsdr_rx_start(self.raw.as_ptr(), on_bank, user, free_sink, e, n)
        })
    }

    /// Stops the stream and joins the worker.
    pub fn stop(&mut self) -> Result<(), Error> {
        call(|e, n| unsafe { ffi::wsdr_rx_stop(self.raw.as_ptr(), e, n) })
    }

    /// New settings; they take effect between stream runs (a gain change alone on an 8812BU while it runs).
    pub fn set(&self, s: &RxSettings) -> Result<(), Error> {
        let c = to_c(s);
        call(|e, n| unsafe { ffi::wsdr_rx_set(self.raw.as_ptr(), &c, e, n) })
    }

    pub fn settings(&self) -> RxSettings {
        let mut c = to_c(&RxSettings::default());
        let _ = call(|e, n| unsafe { ffi::wsdr_rx_settings(self.raw.as_ptr(), &mut c, e, n) });
        from_c(&c)
    }

    /// The settings as the hardware takes them (rate and gain clamped to this adapter).
    pub fn normalized(&self, s: &RxSettings) -> RxSettings {
        let i = to_c(s);
        let mut o = i;
        let _ =
            call(|e, n| unsafe { ffi::wsdr_rx_normalized(self.raw.as_ptr(), &i, &mut o, e, n) });
        from_c(&o)
    }

    pub fn status(&self) -> RxStatus {
        let mut s = ffi::Status::default();
        let mut error = [0 as c_char; ERR_LEN];
        let mut fault = [0 as c_char; ERR_LEN];
        let _ = call(|e, n| unsafe {
            ffi::wsdr_rx_status(
                self.raw.as_ptr(),
                &mut s,
                error.as_mut_ptr(),
                error.len(),
                fault.as_mut_ptr(),
                fault.len(),
                e,
                n,
            )
        });
        RxStatus {
            state: match s.state {
                1 => RxState::Opening,
                2 => RxState::Starting,
                3 => RxState::Streaming,
                4 => RxState::Lost,
                5 => RxState::Error,
                _ => RxState::Closed,
            },
            gave_up: match s.gave_up {
                1 => RxGaveUp::Wedged,
                2 => RxGaveUp::StreamFailing,
                _ => RxGaveUp::No,
            },
            banks: s.banks,
            restarts: s.restarts,
            channel: s.channel,
            width: s.width,
            centre_hz: s.centre_hz,
            fs: s.fs,
            error: c_str(&error),
            last_fault: c_str(&fault),
            gen: s.gen,
            cfg: s.cfg,
            running: s.running,
            settling: s.settling,
            gapped: s.gapped,
            start_retries: s.start_retries,
            reopens: s.reopens,
            gain_retries: s.gain_retries,
            step: s.step,
            pass: s.pass,
            start_late_skips: s.start_late_skips,
            mid_drops: s.mid_drops,
            unwedged: s.unwedged,
            stale: s.stale,
            polls: s.polls,
            submit_ns: s.submit_ns,
            pass_ns: s.pass_ns,
        }
    }

    /// Steps the hardware through these centres (Hz), one run of `dwell_s` each, wrapping around, with `gap_s`
    /// idle between steps. An empty list stops the sweep.
    pub fn sweep(&self, centres: &[f64], dwell_s: f64, gap_s: f64) -> Result<(), Error> {
        call(|e, n| unsafe {
            ffi::wsdr_rx_sweep(
                self.raw.as_ptr(),
                centres.as_ptr(),
                centres.len(),
                dwell_s,
                gap_s,
                e,
                n,
            )
        })
    }

    pub fn sweeping(&self) -> bool {
        unsafe { ffi::wsdr_rx_sweeping(self.raw.as_ptr()) }
    }

    // ---- receiver.h's pure helpers ----

    /// The rate_sels the chip has: 0 (80 MS/s, gapped only) to 5 (2.5 MS/s).
    pub const RATE_SELS: std::ops::RangeInclusive<i32> = 0..=5;

    /// Sample rate of a rate_sel: 80 MHz >> rate_sel. None outside `RATE_SELS` (receiver.h shifts by it, and a shift
    /// out of range is undefined behaviour in C++).
    pub fn rate_of(rate_sel: i32) -> Option<f64> {
        Self::RATE_SELS
            .contains(&rate_sel)
            .then(|| unsafe { ffi::wsdr_rate_of(rate_sel) })
    }
    /// The channel width (MHz) these settings put the chip at.
    pub fn width_of(s: &RxSettings, cu: bool) -> i32 {
        unsafe { ffi::wsdr_width_of(&to_c(s), cu) }
    }
    /// The hardware centre (Hz); freq - centre_for is BankMeta::shift_hz.
    pub fn centre_for(s: &RxSettings, cu: bool) -> f64 {
        unsafe { ffi::wsdr_centre_for(&to_c(s), cu) }
    }
    /// freq lies inside the captured band, centre_for ± fs/2.
    pub fn in_reach(s: &RxSettings, cu: bool) -> bool {
        Self::RATE_SELS.contains(&s.rate_sel) && unsafe { ffi::wsdr_in_reach(&to_c(s), cu) }
    }
    /// The band is the channel's whole width.
    pub fn full_width(s: &RxSettings, cu: bool) -> bool {
        Self::RATE_SELS.contains(&s.rate_sel) && unsafe { ffi::wsdr_full_width(&to_c(s), cu) }
    }
    /// The RF's centre channel (5 MHz grid) for a requested centre (Hz) at a width (MHz).
    pub fn channel_for(freq: f64, width: i32) -> i32 {
        unsafe { ffi::wsdr_channel_for(freq, width) }
    }
    /// A channel's centre (Hz).
    pub fn centre_of(channel: i32) -> f64 {
        unsafe { ffi::wsdr_centre_of(channel) }
    }
    pub fn igi_for(db: f64, cu: bool) -> i32 {
        unsafe { ffi::wsdr_igi_for(db, cu) }
    }
    pub fn gain_step(cu: bool) -> f64 {
        unsafe { ffi::wsdr_gain_step(cu) }
    }
    /// The gain (dB) an IGI gives.
    pub fn gain_of(igi: i32, cu: bool) -> f64 {
        unsafe { ffi::wsdr_gain_of(igi, cu) }
    }
    pub fn gain_max(cu: bool) -> f64 {
        unsafe { ffi::wsdr_gain_max(cu) }
    }
}

impl Drop for Receiver {
    /// Stops the stream, releases the adapter, frees the sink.
    fn drop(&mut self) {
        unsafe { ffi::wsdr_rx_free(self.raw.as_ptr()) }
    }
}

// ---- adapters on the bus, and the USB 2 -> 3 switch ----

/// libusb's link speed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum UsbSpeed {
    Unknown,
    Low,
    Full,
    /// USB 2
    High,
    /// USB 3 (5 Gbit/s and up)
    Super,
}

/// A supported adapter on the bus.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Adapter {
    pub vid: u16,
    pub pid: u16,
    /// The Realtek pid it stands for: what [`Receiver::open`] and [`request_usb3`] take.
    pub rtl_pid: u16,
    pub bus: u8,
    /// Port path ("1", "1.2").
    pub port: String,
    pub speed: UsbSpeed,
}

impl Adapter {
    pub fn superspeed(&self) -> bool {
        self.speed >= UsbSpeed::Super
    }
}

/// The supported adapters (8812BU / CU / EU, OEM aliases included). Needs no access to the devices.
pub fn list_adapters() -> Result<Vec<Adapter>, Error> {
    let mut buf: Vec<ffi::Adapter> = Vec::new();
    loop {
        let n = unsafe { ffi::wsdr_list_adapters(buf.as_mut_ptr(), buf.capacity()) };
        if n < 0 {
            return Err(Error("libusb_init failed".into()));
        }
        let n = n as usize;
        if n <= buf.capacity() {
            // SAFETY: the shim wrote n entries
            unsafe { buf.set_len(n) };
            break;
        }
        buf.reserve_exact(n); // more than room for: again, with room (a device may come in between)
    }
    Ok(buf
        .iter()
        .map(|a| Adapter {
            vid: a.vid,
            pid: a.pid,
            rtl_pid: a.rtl_pid,
            bus: a.bus,
            port: c_str(&a.port),
            speed: match a.speed {
                1 => UsbSpeed::Low,
                2 => UsbSpeed::Full,
                3 => UsbSpeed::High,
                s if s >= 4 => UsbSpeed::Super,
                _ => UsbSpeed::Unknown,
            },
        })
        .collect())
}

/// usbmode.h `Usb3Switch`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UsbSwitch {
    /// Already in that mode.
    NotNeeded,
    /// Not an 8822B, or the chip cannot switch.
    Unsupported,
    /// A switch was tried since power-up (a USB 2 port or cable?); `force` tries again.
    AlreadyTried,
    /// Written: the adapter is re-enumerating now (rescan in ~1-3 s).
    Requested,
    /// Could not open or talk to it (the detail says why).
    Failed,
}

fn usb_mode(pid: u16, bus: u8, port: &str, to: i32, force: bool) -> (UsbSwitch, String) {
    let Ok(port) = CString::new(port) else {
        return (UsbSwitch::Failed, "port has a NUL byte".into());
    };
    let mut d = [0 as c_char; ERR_LEN];
    let r = unsafe {
        ffi::wsdr_request_usb_mode(
            pid,
            bus.into(),
            port.as_ptr(),
            to,
            force,
            d.as_mut_ptr(),
            d.len(),
        )
    };
    let r = match r {
        0 => UsbSwitch::NotNeeded,
        1 => UsbSwitch::Unsupported,
        2 => UsbSwitch::AlreadyTried,
        3 => UsbSwitch::Requested,
        _ => UsbSwitch::Failed,
    };
    (r, c_str(&d))
}

/// Switches an 8812BU at USB 2 to USB 3 (register writes only, as rtw88 does at probe; it lasts until the adapter
/// loses power). Opens it briefly: nothing else may hold it, and the user needs access (the udev rule). A kernel
/// driver bound to it is detached for the switch and re-attached after. Returns the result and its detail.
pub fn request_usb3(pid: u16, bus: u8, port: &str, force: bool) -> (UsbSwitch, String) {
    usb_mode(pid, bus, port, 3, force)
}

/// Back to USB 2 without a replug (tests of the USB 2 paths).
pub fn request_usb2(pid: u16, bus: u8, port: &str) -> (UsbSwitch, String) {
    usb_mode(pid, bus, port, 2, false)
}

/// Why [`ensure_usb3`] could not bring the adapter up at USB 3.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Usb3Error {
    /// The switch was refused or failed (`AlreadyTried`: the port or cable has no USB 3 lines, most likely).
    Switch(UsbSwitch, String),
    /// Requested, but no SuperSpeed adapter with the same USB id came back in time.
    Timeout,
    Usb(Error),
}

impl fmt::Display for Usb3Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Usb3Error::Switch(r, d) => write!(
                f,
                "USB 3 switch: {r:?}{}{d}",
                if d.is_empty() { "" } else { ": " }
            ),
            Usb3Error::Timeout => {
                f.write_str("USB 3 switch: the adapter did not come back at SuperSpeed in time")
            }
            Usb3Error::Usb(e) => write!(f, "USB 3 switch: {e}"),
        }
    }
}

impl std::error::Error for Usb3Error {}

/// The adapter at USB 3: as it is when it already is, else switched ([`request_usb3`]) and found again once it
/// has re-enumerated at SuperSpeed (on another bus: the root hub's USB 3 side). What kepyur and fpvDROID do
/// before opening an 8812BU. An 8812CU / EU is returned as it is (they stream at USB 2 rates only).
pub fn ensure_usb3(a: &Adapter, timeout: Duration) -> Result<Adapter, Usb3Error> {
    if a.superspeed() || a.rtl_pid != PID_8812BU {
        return Ok(a.clone());
    }
    match request_usb3(a.rtl_pid, a.bus, &a.port, false) {
        (UsbSwitch::Requested, _) => {}
        (UsbSwitch::NotNeeded, _) => {} // (it switched since it was listed)
        (r, d) => return Err(Usb3Error::Switch(r, d)),
    }
    let until = Instant::now() + timeout;
    loop {
        std::thread::sleep(Duration::from_millis(200));
        let found = list_adapters().map_err(Usb3Error::Usb)?;
        if let Some(b) = found
            .into_iter()
            .find(|b| b.vid == a.vid && b.pid == a.pid && b.superspeed())
        {
            return Ok(b);
        }
        if Instant::now() >= until {
            return Err(Usb3Error::Timeout);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Packs 12-bit fields at bit offsets into a word, as the chip would.
    fn word(fields: &[(u32, i16)]) -> u64 {
        fields
            .iter()
            .fold(0u64, |w, &(at, v)| w | (((v as u16 as u64) & 0xfff) << at))
    }

    #[test]
    fn path_a_both_signs() {
        // I [11:0], Q [23:12]: the same on both chips
        for (i, q) in [
            (0, 0),
            (1, -1),
            (2047, -2048),
            (-2048, 2047),
            (-1, 1),
            (1000, -1234),
        ] {
            let w = word(&[(0, i), (12, q)]) | 0xdead_0000_0000_0000; // bits above path A play no part
            assert_eq!((la_i(w), la_q(w)), (i, q), "{w:#018x}");
        }
        assert_eq!(la_i(0x800), -2048);
        assert_eq!(la_i(0x7ff), 2047);
        assert_eq!(la_i(0xfff), -1);
        assert_eq!(la_q(0x800_000), -2048);
    }

    #[test]
    fn path_b_8822b() {
        // 8812BU with kDmaBothPaths8822b: B's I [35:24], Q [47:36]
        for (ai, aq, bi, bq) in [
            (5, -6, -7, 8),
            (-2048, 2047, 2047, -2048),
            (-1, -1, -1, -1),
            (300, 0, -300, 1),
        ] {
            let w = word(&[(0, ai), (12, aq), (24, bi), (36, bq)]);
            assert_eq!((la_i(w), la_q(w)), (ai, aq));
            assert_eq!(
                (path_b_i(w, false), path_b_q(w, false)),
                (bi, bq),
                "{w:#018x}"
            );
        }
        assert_eq!(path_b_i(0x0000_0008_0000_0000, false), -2048); // bit 35
        assert_eq!(path_b_q(0x0000_8000_0000_0000, false), -2048);
    }

    #[test]
    fn path_b_8822c() {
        // 8812CU: B's Q [43:32], I [55:44]
        for (ai, aq, bi, bq) in [
            (5, -6, -7, 8),
            (-2048, 2047, 2047, -2048),
            (-1, 1, 1, -1),
            (0, 0, -1000, 999),
        ] {
            let w = word(&[(0, ai), (12, aq), (44, bi), (32, bq)]);
            assert_eq!((la_i(w), la_q(w)), (ai, aq));
            assert_eq!(
                (path_b_i(w, true), path_b_q(w, true)),
                (bi, bq),
                "{w:#018x}"
            );
        }
        assert_eq!(path_b_i(0x0080_0000_0000_0000, true), -2048);
        assert_eq!(path_b_q(0x0000_0800_0000_0000, true), -2048);
        // the top byte plays no part
        assert_eq!(path_b_i(0xff00_0000_0000_0000, true), 0);
    }

    #[test]
    fn the_two_layouts_differ() {
        // the same word read as each chip's: B is elsewhere
        let b = word(&[(24, 100), (36, -100)]);
        let c = word(&[(32, 7), (44, -7)]);
        assert_eq!((path_b_i(b, false), path_b_q(b, false)), (100, -100));
        assert_eq!((path_b_i(c, true), path_b_q(c, true)), (-7, 7));
        assert_eq!((path_b_i(b, true), path_b_q(b, true)), (15, -1600)); // (an 8822B word read as an 8822C one)
    }

    #[test]
    fn words_little_endian() {
        let mut bank = vec![0u8; 16];
        bank[..8].copy_from_slice(&0x0123_4567_89ab_cdefu64.to_le_bytes());
        bank[8] = 0xff;
        let w: Vec<u64> = words(&bank).collect();
        assert_eq!(w, vec![0x0123_4567_89ab_cdef, 0xff]);
    }

    #[test]
    fn usb_ids() {
        assert_eq!(realtek_pid(0x2357, 0x0115), PID_8812BU);
        assert_eq!(realtek_pid(0x2357, 0x0138), PID_8812BU);
        assert_eq!(realtek_pid(0x2357, 0x012d), PID_8812BU);
        assert_eq!(realtek_pid(REALTEK_VID, PID_8812CU), PID_8812CU);
        assert_eq!(realtek_pid(0x2357, 0x9999), 0);
        assert!(jaguar3_pid(PID_8812EU) && !jaguar3_pid(PID_8812BU));
    }

    #[test]
    fn helpers_match_receiver_h() {
        assert_eq!(Receiver::rate_of(1), Some(40e6));
        assert_eq!(Receiver::rate_of(5), Some(2.5e6));
        // out of range: never shifted by in C++ (undefined behaviour there)
        assert_eq!(Receiver::rate_of(-1), None);
        assert_eq!(Receiver::rate_of(40), None);
        let wild = RxSettings {
            rate_sel: 40,
            ..Default::default()
        };
        assert!(!Receiver::in_reach(&wild, false) && !Receiver::full_width(&wild, false));
        assert_eq!(Receiver::gain_step(false), 0.95);
        assert_eq!(Receiver::gain_of(0x50, true), 0.0);
        assert!((Receiver::gain_max(false) - 52.0 * 0.95).abs() < 1e-9);
        assert_eq!(Receiver::igi_for(0.0, false), 0x50);
        // 5 GHz channels: 5000 + 5 * ch MHz
        assert_eq!(Receiver::channel_for(5769e6, 40), 154);
        assert_eq!(Receiver::centre_of(154), 5770e6);
        let s = RxSettings {
            freq: 5769e6,
            rate_sel: 1,
            ..Default::default()
        };
        assert_eq!(Receiver::width_of(&s, false), 40);
        assert_eq!(Receiver::centre_for(&s, false), 5770e6);
        assert!(Receiver::in_reach(&s, false));
        assert!(Receiver::full_width(&s, false));
    }
}
