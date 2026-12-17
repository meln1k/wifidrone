//! The supported adapters on the bus, and the 8812BU's USB 2 -> 3 switch (wifi-sdr's usbmode.h): a cold-plugged
//! 8812BU enumerates at USB 2, and 40 MS/s needs USB 3.
use std::collections::HashSet;
use std::ffi::{c_char, CString};
use std::fmt;
use std::time::{Duration, Instant};

use crate::ffi::{self, c_str, ERR_LEN};
use crate::{Error, PID_8812BU};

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
    /// The Realtek pid it stands for: what [`crate::Receiver::open`] and [`request_usb3`] take.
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

/// The supported adapters (8812BU / CU / EU, wifi-sdr's OEM aliases included). Needs no access to the devices.
pub fn list_adapters() -> Result<Vec<Adapter>, Error> {
    let mut buf: Vec<ffi::Adapter> = Vec::new();
    loop {
        let mut err = [0 as c_char; ERR_LEN];
        let n = unsafe {
            ffi::wsdr_list_adapters(
                buf.as_mut_ptr(),
                buf.capacity(),
                err.as_mut_ptr(),
                err.len(),
            )
        };
        if n < 0 {
            return Err(Error::new(c_str(&err)));
        }
        let n = n as usize;
        if n <= buf.capacity() {
            // SAFETY: the shim wrote n entries
            unsafe { buf.set_len(n) };
            break;
        }
        buf.reserve_exact(n); // more than room for: again, with room (a device may come in between)
    }
    buf.iter()
        .map(|a| {
            Ok(Adapter {
                vid: a.vid,
                pid: a.pid,
                rtl_pid: a.rtl_pid,
                bus: a.bus,
                port: c_str(&a.port),
                // (shim.cpp asserts libusb's values; above 4 are the faster SuperSpeed kinds)
                speed: match a.speed {
                    0 => UsbSpeed::Unknown,
                    1 => UsbSpeed::Low,
                    2 => UsbSpeed::Full,
                    3 => UsbSpeed::High,
                    s if s >= 4 => UsbSpeed::Super,
                    s => {
                        return Err(Error::new(format!(
                            "libusb reported an unknown link speed {s}"
                        )))
                    }
                },
            })
        })
        .collect()
}

/// A USB mode switch that went ahead (usbmode.h `Usb3Switch`, its successes).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Switched {
    /// Already in that mode.
    NotNeeded,
    /// Written: the adapter is re-enumerating now (rescan in ~1-3 s).
    Requested,
}

/// A USB mode switch that did not (usbmode.h `Usb3Switch`, its failures), with wifi-sdr's detail.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum UsbError {
    /// Not an 8822B, or the chip cannot switch.
    Unsupported(String),
    /// A switch was tried since power-up (a USB 2 port or cable?); `force` tries again.
    AlreadyTried(String),
    /// Could not open or talk to it.
    Failed(String),
}

impl fmt::Display for UsbError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (what, d) = match self {
            UsbError::Unsupported(d) => ("the adapter cannot switch USB mode", d),
            UsbError::AlreadyTried(d) => (
                "a USB 3 switch was already tried since power-up (a USB 2 port or cable?)",
                d,
            ),
            UsbError::Failed(d) => ("the USB mode switch failed", d),
        };
        f.write_str(what)?;
        if !d.is_empty() {
            write!(f, ": {d}")?;
        }
        Ok(())
    }
}

impl std::error::Error for UsbError {}

fn usb_mode(pid: u16, bus: u8, port: &str, to: i32, force: bool) -> Result<Switched, UsbError> {
    let port = CString::new(port).map_err(|_| UsbError::Failed("port has a NUL byte".into()))?;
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
    let d = c_str(&d);
    // (shim.cpp asserts these values of wsdr::Usb3Switch)
    match r {
        0 => Ok(Switched::NotNeeded),
        1 => Err(UsbError::Unsupported(d)),
        2 => Err(UsbError::AlreadyTried(d)),
        3 => Ok(Switched::Requested),
        4 => Err(UsbError::Failed(d)),
        r => Err(UsbError::Failed(format!(
            "unknown Usb3Switch result {r} ({d})"
        ))),
    }
}

/// Switches an 8812BU at USB 2 to USB 3 (register writes only, as rtw88 does at probe; it lasts until the adapter
/// loses power). Opens it briefly: nothing else may hold it, and the user needs access (the udev rule). A kernel
/// driver bound to it is detached for the switch and re-attached after.
pub fn request_usb3(pid: u16, bus: u8, port: &str, force: bool) -> Result<Switched, UsbError> {
    usb_mode(pid, bus, port, 3, force)
}

/// Back to USB 2 without a replug (tests of the USB 2 paths).
pub fn request_usb2(pid: u16, bus: u8, port: &str) -> Result<Switched, UsbError> {
    usb_mode(pid, bus, port, 2, false)
}

/// Why [`ensure_usb3`] could not bring the adapter up at USB 3.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Usb3Error {
    /// The switch was refused or failed (`AlreadyTried`: the port or cable has no USB 3 lines, most likely).
    Switch(UsbError),
    /// Requested, but no new SuperSpeed adapter with the same USB id came up in time.
    Timeout,
    /// More than one new SuperSpeed adapter with the same USB id came up: which is this one cannot be told.
    Ambiguous(Vec<Adapter>),
    Usb(Error),
}

impl fmt::Display for Usb3Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Usb3Error::Switch(e) => write!(f, "USB 3 switch: {e}"),
            Usb3Error::Timeout => f.write_str("USB 3 switch: the adapter did not come back at SuperSpeed in time"),
            Usb3Error::Ambiguous(a) => write!(
                f,
                "USB 3 switch: {} adapters with the same USB id came up at SuperSpeed at once; replug one at a time",
                a.len()
            ),
            Usb3Error::Usb(e) => write!(f, "USB 3 switch: {e}"),
        }
    }
}

impl std::error::Error for Usb3Error {}

fn same_id_superspeed(b: &Adapter, vid: u16, pid: u16) -> bool {
    b.vid == vid && b.pid == pid && b.superspeed()
}

/// The adapter at USB 3: as it is when it already is, else switched ([`request_usb3`]) and found again once it
/// has re-enumerated at SuperSpeed (on another bus: the root hub's USB 3 side). It is the one adapter with its
/// USB id at a SuperSpeed (bus, port) that had none before the switch; identical adapters already at SuperSpeed
/// are not taken for it, and two new ones are [`Usb3Error::Ambiguous`]. What kepyur and fpvDROID do before
/// opening an 8812BU. An 8812CU / EU is returned as it is (they stream at USB 2 rates only).
pub fn ensure_usb3(a: &Adapter, timeout: Duration) -> Result<Adapter, Usb3Error> {
    if a.superspeed() || a.rtl_pid != PID_8812BU {
        return Ok(a.clone());
    }
    // the SuperSpeed places (bus, port) with this USB id before the switch
    let before: HashSet<(u8, String)> = list_adapters()
        .map_err(Usb3Error::Usb)?
        .into_iter()
        .filter(|b| same_id_superspeed(b, a.vid, a.pid))
        .map(|b| (b.bus, b.port))
        .collect();
    if request_usb3(a.rtl_pid, a.bus, &a.port, false).map_err(Usb3Error::Switch)?
        == Switched::NotNeeded
    {
        // it switched since it was listed: the SuperSpeed device at this very bus/port is it
        return list_adapters()
            .map_err(Usb3Error::Usb)?
            .into_iter()
            .find(|b| b.bus == a.bus && b.port == a.port && same_id_superspeed(b, a.vid, a.pid))
            .ok_or(Usb3Error::Timeout);
    }
    let until = Instant::now() + timeout;
    loop {
        std::thread::sleep(Duration::from_millis(200));
        let mut new: Vec<Adapter> = list_adapters()
            .map_err(Usb3Error::Usb)?
            .into_iter()
            .filter(|b| {
                same_id_superspeed(b, a.vid, a.pid) && !before.contains(&(b.bus, b.port.clone()))
            })
            .collect();
        match new.len() {
            0 => {}
            1 => return Ok(new.remove(0)),
            _ => return Err(Usb3Error::Ambiguous(new)),
        }
        if Instant::now() >= until {
            return Err(Usb3Error::Timeout);
        }
    }
}
