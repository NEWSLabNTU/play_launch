//! Links `src/locks.c` into this crate, for its tests. The library a process
//! preloads is the same file compiled alone (`just build-locks`).
fn main() {
    println!("cargo:rerun-if-changed=src/locks.c");
    cc::Build::new()
        .file("src/locks.c")
        .flag_if_supported("-std=gnu11")
        .opt_level(2)
        .compile("pl_locks");
}
