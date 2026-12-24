//! The lock wrappers (`src/locks.c`, play_launch #124) are C: a wrapper must
//! name the address it was called from, which only the compiler gives
//! (`__builtin_return_address`).
fn main() {
    println!("cargo:rerun-if-changed=src/locks.c");
    cc::Build::new()
        .file("src/locks.c")
        .flag_if_supported("-std=gnu11")
        .opt_level(2)
        .compile("pl_locks");
}
