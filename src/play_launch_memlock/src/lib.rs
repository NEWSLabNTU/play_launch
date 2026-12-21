//! Locks a node's memory before its `main()` runs, so that a real-time thread
//! never waits for a page to be read from disk.
//!
//! A preload library because `execve(2)` drops memory locks: nothing the
//! launcher does before the exec survives it, and no other process can lock
//! this one's memory.
//!
//! `PLAY_LAUNCH_MEMLOCK` says which processes lock:
//!
//! - `all`: this one, and any it starts with the same environment;
//! - a comma-separated list of node names (`/ns/name`): only a process whose
//!   `__ns:=` and `__node:=` arguments name one of them. A container passes its
//!   environment to every composable it forks, and only some are real-time.
//!
//! `MCL_FUTURE` makes a later `mmap(2)` FAIL once `RLIMIT_MEMLOCK` is reached,
//! which can stop a node, so play_launch sets the variable only when the limit
//! is unlimited or the user asked for the lock.

use std::ffi::{CStr, c_char, c_int};

pub const ENV: &str = "PLAY_LAUNCH_MEMLOCK";

/// glibc calls `.init_array` entries with `main`'s arguments.
#[used]
#[unsafe(link_section = ".init_array")]
static INIT: extern "C" fn(c_int, *const *const c_char) = init;

extern "C" fn init(argc: c_int, argv: *const *const c_char) {
    let Ok(wanted) = std::env::var(ENV) else {
        return;
    };
    let args: Vec<String> = (0..argc as usize)
        .map(|i| {
            // SAFETY: argv holds argc valid C strings.
            unsafe { CStr::from_ptr(*argv.add(i)) }
                .to_string_lossy()
                .into_owned()
        })
        .collect();
    if selects(&wanted, &args)
        && let Err(e) = lock()
    {
        eprintln!("play_launch: this node's memory is not locked: {e}");
    }
}

/// Whether `wanted` names the process started with `args`.
pub fn selects(wanted: &str, args: &[String]) -> bool {
    if wanted == "all" {
        return true;
    }
    let last = |prefix: &str| args.iter().rev().find_map(|a| a.strip_prefix(prefix));
    let Some(name) = last("__node:=") else {
        return false;
    };
    let ns = last("__ns:=").unwrap_or("/").trim_matches('/');
    let fqn = if ns.is_empty() {
        format!("/{name}")
    } else {
        format!("/{ns}/{name}")
    };
    wanted.split(',').any(|w| w == fqn)
}

fn lock() -> std::io::Result<()> {
    // SAFETY: plain system calls on this process.
    unsafe {
        let mut limit: libc::rlimit = std::mem::zeroed();
        if libc::getrlimit(libc::RLIMIT_MEMLOCK, &mut limit) == 0 {
            limit.rlim_cur = limit.rlim_max;
            libc::setrlimit(libc::RLIMIT_MEMLOCK, &limit);
        }
        if libc::mlockall(libc::MCL_CURRENT | libc::MCL_FUTURE) != 0 {
            return Err(std::io::Error::last_os_error());
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_process_is_chosen_by_the_name_it_starts_with() {
        let args = |s: &str| s.split(' ').map(String::from).collect::<Vec<_>>();
        let node = args("node --ros-args -r __node:=talker -r __ns:=/a/b");
        assert!(selects("all", &args("node")));
        assert!(selects("/x,/a/b/talker", &node));
        assert!(!selects("/talker,/a/b/talker2", &node));
        assert!(selects("/talker", &args("node -r __node:=talker")));
        assert!(selects(
            "/talker",
            &args("node -r __node:=talker -r __ns:=/")
        ));
        assert!(!selects("/talker", &args("node")));
    }
}
