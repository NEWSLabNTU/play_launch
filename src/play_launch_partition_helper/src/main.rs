//! Keeps the CPUs of real-time nodes from every other program, for as long as
//! play_launch runs (premise N3 of `docs/design/linux-guarantee-chain.md`).
//!
//! Two uses:
//!
//! - with no argument it makes a partition: `create <cpu>,<cpu>,...` on stdin,
//!   `ok <name>` or `error <why>` on stdout. The partition goes when stdin
//!   closes, which a crash of play_launch does too;
//! - `join <n> <program> [<argument>...]` moves ITSELF into the user's
//!   partition `n`, gives up every capability, and becomes the program. A node
//!   is started this way.
//!
//! It needs `CAP_DAC_OVERRIDE`, since only root may write the top of the
//! cgroup tree. That capability ignores file permissions, so a caller that
//! could choose one path would be as good as root. Hence:
//!
//! - it is given numbers, never a name of a file it uses;
//! - files are opened beneath `/sys/fs/cgroup`, by names in `partition.rs`;
//! - it moves no process but itself;
//! - the capability is off except while a file is opened or a group is made or
//!   removed, and gone before another program runs.
//!
//! What a caller can do with it: keep CPUs from other users, all but one, and
//! leave the memory and task limits of their own login session.

mod capability;
mod partition;
mod request;

use partition::Partition;
use request::MAX_LINE;
use std::{
    ffi::OsString,
    io::{BufRead, Read, Write},
    os::unix::process::CommandExt,
};

fn uid() -> u32 {
    // SAFETY: getuid(2) takes nothing and cannot fail.
    unsafe { libc::getuid() }
}

fn ready() -> Result<(), String> {
    match capability::keep_only_ours() {
        Ok(true) => Ok(()),
        Ok(false) => Err("no capability".to_string()),
        Err(e) => Err(format!("capabilities: {e}")),
    }
}

fn main() {
    // SAFETY: getppid(2) takes nothing and cannot fail.
    let parent = unsafe { libc::getppid() };
    let ready = ready();
    let mut args = std::env::args_os().skip(1);
    match (args.next(), args.next(), args.next()) {
        (None, ..) => hold(ready),
        (Some(word), Some(n), Some(program)) if word == "join" => {
            join(ready, parent, &n, program, args)
        }
        _ => {
            eprintln!("usage: play_launch_partition_helper [join <n> <program> [<argument>...]]");
            std::process::exit(2);
        }
    }
}

/// Become `program`, inside partition `n`. If it cannot get in, nothing runs.
///
/// `program`, its arguments and the environment are first used by the `exec`,
/// when no capability is left. `PR_SET_NO_NEW_PRIVS` is not set: the program
/// would inherit it, and a node with a capability of its own would lose it.
fn join(
    ready: Result<(), String>,
    parent: i32,
    n: &OsString,
    program: OsString,
    args: impl Iterator<Item = OsString>,
) -> ! {
    let joined = ready.and_then(|()| {
        let n = n
            .to_str()
            .and_then(request::partition_number)
            .ok_or("not the number of a partition")?;
        partition::join(uid(), n)
    });
    if let Err(why) = joined {
        eprintln!("play_launch: not started, since it cannot run on its CPUs: {why}");
        std::process::exit(126);
    }
    if let Err(e) = capability::drop_all() {
        eprintln!("play_launch: the partition helper keeps a capability, so it stops: {e}");
        std::process::exit(126);
    }
    // The kernel cleared this when it started a program with a capability.
    // SAFETY: integer arguments only; getppid(2) cannot fail.
    unsafe {
        libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGKILL);
        if libc::getppid() != parent {
            std::process::exit(126);
        }
    }
    let failed = std::process::Command::new(&program).args(args).exec();
    eprintln!("play_launch: cannot start {}: {failed}", program.display());
    std::process::exit(127);
}

/// Make a partition and keep it until stdin closes.
fn hold(ready: Result<(), String>) {
    // SAFETY: integer arguments only.
    unsafe { libc::prctl(libc::PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0) };
    // The end of stdin ends it, not a signal, or the partition would stay.
    for signal in [libc::SIGINT, libc::SIGTERM, libc::SIGHUP] {
        // SAFETY: ignoring a signal installs no handler.
        unsafe { libc::signal(signal, libc::SIG_IGN) };
    }
    let mut stdin = std::io::stdin().lock();
    let mut line = Vec::new();
    let read = (&mut stdin)
        .take(MAX_LINE as u64)
        .read_until(b'\n', &mut line);
    if !matches!(read, Ok(n) if n > 0) {
        return;
    }
    let made = ready.and_then(|()| {
        let line = line.strip_suffix(b"\n").ok_or("the request is too long")?;
        Partition::create(uid(), &request::create(line)?)
    });
    let text = match &made {
        Ok(p) => format!("ok {}\n", p.name()),
        Err(why) => format!("error {}\n", why.replace('\n', " ")),
    };
    let mut out = std::io::stdout().lock();
    let answered = out.write_all(text.as_bytes()).and_then(|()| out.flush());
    if let Ok(partition) = made {
        if answered.is_ok() {
            // Nothing more is asked. This returns when the other end closes.
            let _ = std::io::copy(&mut stdin, &mut std::io::sink());
        }
        partition.remove();
    }
}
