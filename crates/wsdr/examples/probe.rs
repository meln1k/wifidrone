//! Opens the first supported adapter, puts an 8812BU on USB 3 first, streams 40 MS/s for a few seconds and prints
//! the caps, the status and the banks counted.
//!     nix develop -c cargo run -p wsdr --example probe [seconds]
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Duration;

fn main() -> std::process::ExitCode {
    let secs: u64 = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(3);
    match run(secs) {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("probe: {e}");
            std::process::ExitCode::FAILURE
        }
    }
}

fn run(secs: u64) -> Result<(), Box<dyn std::error::Error>> {
    let adapters = wsdr::list_adapters()?;
    for a in &adapters {
        println!(
            "adapter {:04x}:{:04x} (Realtek {:04x}) bus {} port {} {:?}",
            a.vid, a.pid, a.rtl_pid, a.bus, a.port, a.speed
        );
    }
    let (pid, bus, port) = match adapters.first() {
        Some(a) => {
            let a = wsdr::ensure_usb3(a, Duration::from_secs(5)).unwrap_or_else(|e| {
                eprintln!("probe: {e}; going on at USB 2");
                a.clone()
            });
            (a.rtl_pid, Some(a.bus), Some(a.port))
        }
        None => (wsdr::PID_8812BU, None, None), // (open says "not found")
    };

    let mut s = wsdr::RxSettings {
        freq: 5769e6,
        rate_sel: 1,
        ..Default::default()
    };
    let mut rx = wsdr::Receiver::open(pid, &s, bus, port.as_deref())?;
    let caps = rx.caps();
    println!("{caps:#?}");
    if !caps.superspeed {
        s.rate_sel = caps.min_rate_sel; // 40 MS/s does not stream at USB 2
        rx.set(&s)?;
    }

    let banks = Arc::new(AtomicU64::new(0));
    let n = banks.clone();
    rx.start(move |bank, _meta| {
        debug_assert_eq!(bank.len(), wsdr::BANK_BYTES);
        n.fetch_add(1, Ordering::Relaxed);
    })?;
    for _ in 0..secs {
        std::thread::sleep(Duration::from_secs(1));
        let st = rx.status()?;
        println!(
            "{:?} banks {} (sink {}) fs {:.1} MS/s ch {} restarts {} drops {} error {:?}",
            st.state,
            st.banks,
            banks.load(Ordering::Relaxed),
            st.fs / 1e6,
            st.channel,
            st.restarts,
            st.mid_drops,
            st.error
        );
    }
    rx.stop()?;
    println!("{:#?}", rx.status()?);
    Ok(())
}
