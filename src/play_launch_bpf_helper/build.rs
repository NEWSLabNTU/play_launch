//! Compiles `watch.bpf.c` into the object this helper carries, and records
//! which source that was.
//!
//! The source's FNV-1a 64 hash is compiled in as `WATCH_BPF_C_FNV1A64`, and
//! `play_launch_bpf_helper --source-hash` prints it, so an installer can
//! confirm the helper carries this checkout's program and not one a build
//! elsewhere left in a shared target directory (#243).

use std::{env, path::PathBuf, process::Command};

/// FNV-1a, 64 bit. Not for security: it tells one checkout's source from
/// another's, and `just build-bpf-helper` recomputes it the same way.
fn fnv1a64(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |h, b| {
        (h ^ u64::from(*b)).wrapping_mul(0x0000_0100_0000_01b3)
    })
}

fn main() {
    println!("cargo:rerun-if-changed=src/watch.bpf.c");
    println!("cargo:rerun-if-env-changed=CLANG");
    let manifest_dir = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let src = manifest_dir.join("src/watch.bpf.c");
    let text = std::fs::read(&src).unwrap_or_else(|e| panic!("cannot read {}: {e}", src.display()));
    println!(
        "cargo:rustc-env=WATCH_BPF_C_FNV1A64={:016x}",
        fnv1a64(&text)
    );
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("watch.bpf.o");
    let clang = env::var("CLANG").unwrap_or_else(|_| "clang".into());
    // -g: the kernel's type information (BTF) comes from the debug info.
    let status = Command::new(&clang)
        .args([
            "-O2", "-g", "-target", "bpf", "-mcpu=v3", "-Wall", "-Werror",
        ])
        // Relative, as before: cargo runs this in the package directory, and
        // the path is what the object's debug info names.
        .args(["-c", "src/watch.bpf.c", "-o"])
        .arg(&out)
        .status()
        .unwrap_or_else(|e| {
            panic!("cannot run {clang} ({e}). Install clang, or name one in CLANG")
        });
    assert!(
        status.success(),
        "{clang} could not compile src/watch.bpf.c"
    );
}
