//! Compiles `watch.bpf.c` into the object this helper carries.

use std::{env, path::PathBuf, process::Command};

fn main() {
    println!("cargo:rerun-if-changed=src/watch.bpf.c");
    println!("cargo:rerun-if-env-changed=CLANG");
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("watch.bpf.o");
    let clang = env::var("CLANG").unwrap_or_else(|_| "clang".into());
    // -g: the kernel's type information (BTF) comes from the debug info.
    let status = Command::new(&clang)
        .args([
            "-O2", "-g", "-target", "bpf", "-mcpu=v3", "-Wall", "-Werror",
        ])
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
