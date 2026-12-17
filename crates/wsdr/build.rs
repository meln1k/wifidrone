//! Compiles src/shim.cpp (the C ABI over wsdr::Receiver) against the wifi-sdr build Nix made ($WSDR_PREFIX, the
//! `wsdr` flake package) and links its static libraries, libusb-1.0, libstdc++ and pthread.
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-env-changed=WSDR_PREFIX");
    println!("cargo:rerun-if-changed=src/shim.cpp");

    let Some(prefix) = std::env::var_os("WSDR_PREFIX") else {
        panic!(
            "WSDR_PREFIX is not set: it must point at the wifi-sdr build (the flake's `wsdr` package). \
             Run inside `nix develop` (or set WSDR_PREFIX to the output of `nix build .#wsdr`)."
        );
    };
    let prefix = PathBuf::from(prefix);
    let lib = prefix.join("lib");
    let inc = prefix.join("include/wsdr");
    if !lib.join("libwsdrcore.a").exists() || !inc.join("wifi-sdr/receiver.h").exists() {
        panic!(
            "WSDR_PREFIX={} has no lib/libwsdrcore.a or include/wsdr/wifi-sdr/receiver.h: not a wsdr build. \
             Run inside `nix develop`.",
            prefix.display()
        );
    }

    // libusb's include directory and link line (it is a shared library in the Nix store)
    let usb = pkg_config_libusb();

    let mut b = cc::Build::new();
    b.cpp(true)
        .std("c++20")
        .file("src/shim.cpp")
        .opt_level(2) // (always: the nix shell's _FORTIFY_SOURCE warns without optimization)
        .define("NDEBUG", None) // devourer's header-only logger takes its log floor from it, as wsdrcore was built
        .flag_if_supported("-Wno-unused-parameter")
        .warnings(true);
    // devourer's public compile definitions (they change what its headers declare): wsdr.pc's Cflags
    for d in [
        "DEVOURER_HAVE_JAGUAR2",
        "DEVOURER_HAVE_JAGUAR2_8822B",
        "DEVOURER_HAVE_JAGUAR3",
        "DEVOURER_HAVE_JAGUAR3_8822C",
        "DEVOURER_HAVE_JAGUAR3_8822E",
    ] {
        b.define(d, "1");
    }
    for d in ["wifi-sdr", "fw", "devourer/src", "devourer/examples/common"] {
        b.include(inc.join(d));
    }
    for d in &usb.include {
        b.include(d);
    }
    b.compile("wsdr_shim");

    // Static archives after the shim (which needs them), then what they need.
    println!("cargo:rustc-link-search=native={}", lib.display());
    println!("cargo:rustc-link-lib=static=wsdrcore");
    println!("cargo:rustc-link-lib=static=devourer");
    for d in &usb.link_dirs {
        println!("cargo:rustc-link-search=native={}", d);
    }
    println!("cargo:rustc-link-lib=dylib=usb-1.0");
    println!("cargo:rustc-link-lib=dylib=stdc++");
    println!("cargo:rustc-link-lib=dylib=pthread");
    // for crates that link this one (Cargo.toml: links = "wsdrcore")
    println!("cargo:include={}", inc.display());
}

struct Usb {
    include: Vec<String>,
    link_dirs: Vec<String>,
}

fn pkg_config_libusb() -> Usb {
    let run = |arg: &str| -> String {
        let pc = std::env::var("PKG_CONFIG").unwrap_or_else(|_| "pkg-config".into());
        let out = std::process::Command::new(&pc)
            .args([arg, "libusb-1.0"])
            .output()
            .unwrap_or_else(|e| panic!("{pc} not found ({e}): run inside `nix develop`"));
        if !out.status.success() {
            panic!(
                "{pc} {arg} libusb-1.0 failed: {}run inside `nix develop`",
                String::from_utf8_lossy(&out.stderr)
            );
        }
        String::from_utf8(out.stdout).expect("pkg-config output")
    };
    let strip = |s: String, p: &str| -> Vec<String> {
        s.split_whitespace()
            .filter_map(|t| t.strip_prefix(p).map(str::to_owned))
            .collect()
    };
    println!("cargo:rerun-if-env-changed=PKG_CONFIG_PATH");
    Usb {
        include: strip(run("--cflags-only-I"), "-I"),
        link_dirs: strip(run("--libs-only-L"), "-L"),
    }
}
