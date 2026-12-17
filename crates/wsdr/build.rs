//! Compiles src/shim.cpp (the C ABI over wsdr::Receiver) against the wifi-sdr build Nix made ($WSDR_PREFIX, the
//! flake's `wsdr` package) and links it, with the flags its wsdr.pc gives and nothing else: the DEVOURER_HAVE_*
//! defines and NDEBUG there change sizeof(wsdr::Receiver), so a list kept here could drift into heap corruption.
use std::path::PathBuf;
use std::process::Command;

fn main() {
    println!("cargo:rerun-if-env-changed=WSDR_PREFIX");
    println!("cargo:rerun-if-env-changed=PKG_CONFIG");
    println!("cargo:rerun-if-env-changed=PKG_CONFIG_PATH");
    println!("cargo:rerun-if-changed=src/shim.cpp");

    let Some(prefix) = std::env::var_os("WSDR_PREFIX") else {
        panic!(
            "WSDR_PREFIX is not set: it must point at the wifi-sdr build (the flake's `wsdr` package). \
             Run inside `nix develop` (or set WSDR_PREFIX to the output of `nix build .#wsdr`)."
        );
    };
    let prefix = PathBuf::from(prefix);
    let pc_dir = prefix.join("lib/pkgconfig");
    if !pc_dir.join("wsdr.pc").exists() {
        panic!(
            "WSDR_PREFIX={} has no lib/pkgconfig/wsdr.pc: not a wsdr build. Run inside `nix develop`.",
            prefix.display()
        );
    }

    // wsdr.pc goes first on the search path. nixpkgs' pkg-config wrapper reads PKG_CONFIG_PATH_<host triple, with
    // underscores> instead of PKG_CONFIG_PATH, so both get it.
    let triple_var = format!(
        "PKG_CONFIG_PATH_{}",
        std::env::var("TARGET").expect("TARGET").replace('-', "_")
    );
    println!("cargo:rerun-if-env-changed={triple_var}");
    let search = |var: &str| {
        let mut p = vec![pc_dir.clone()];
        if let Some(old) = std::env::var_os(var) {
            p.extend(std::env::split_paths(&old));
        }
        std::env::join_paths(p).expect("PKG_CONFIG_PATH")
    };
    let pc = std::env::var("PKG_CONFIG").unwrap_or_else(|_| "pkg-config".into());
    // Not --static: libusb-1.0 is a shared library here, and --static would add its own private -ludev. wsdr.pc's
    // Libs list everything its static archives need.
    let run = |what: &str| -> Vec<String> {
        let out = Command::new(&pc)
            .args([what, "wsdr"])
            .env("PKG_CONFIG_PATH", search("PKG_CONFIG_PATH"))
            .env(&triple_var, search(&triple_var))
            .output()
            .unwrap_or_else(|e| panic!("{pc} not found ({e}): run inside `nix develop`"));
        if !out.status.success() {
            panic!(
                "{pc} {what} wsdr failed: {}run inside `nix develop`",
                String::from_utf8_lossy(&out.stderr)
            );
        }
        String::from_utf8(out.stdout)
            .expect("pkg-config output")
            .split_whitespace()
            .map(str::to_owned)
            .collect()
    };
    let cflags = run("--cflags");
    let libs = run("--libs");

    let mut b = cc::Build::new();
    b.cpp(true)
        .file("src/shim.cpp")
        .opt_level(2) // (always: the nix shell's _FORTIFY_SOURCE warns without optimization)
        .warnings(true);
    for f in &cflags {
        b.flag(f);
    }
    b.compile("wsdr_shim");

    // After the shim (which needs them), in wsdr.pc's order: a library is static where only its archive is in
    // the -L directories (wsdrcore, devourer), else shared (libusb, libstdc++, pthread).
    let dirs: Vec<PathBuf> = libs
        .iter()
        .filter_map(|t| t.strip_prefix("-L").map(PathBuf::from))
        .collect();
    for d in &dirs {
        println!("cargo:rustc-link-search=native={}", d.display());
    }
    for t in &libs {
        if t.starts_with("-L") {
            continue;
        }
        let Some(l) = t.strip_prefix("-l") else {
            panic!("unexpected flag {t:?} in `{pc} --libs wsdr`");
        };
        let has = |ext: &str| {
            dirs.iter()
                .any(|d| d.join(format!("lib{l}.{ext}")).exists())
        };
        let kind = if has("a") && !has("so") {
            "static"
        } else {
            "dylib"
        };
        println!("cargo:rustc-link-lib={kind}={l}");
    }
    // for crates that link this one (Cargo.toml: links = "wsdrcore")
    println!("cargo:include={}", prefix.join("include/wsdr").display());
}
