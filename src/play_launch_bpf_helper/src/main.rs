//! Watches the CPUs real-time nodes use for threads the plan does not have.
//!
//! It needs `CAP_BPF` and `CAP_PERFMON` to load and attach its one program,
//! and gives both up before it reads a second request. After that it only
//! reads memory it shares with the program. It loads nothing its caller names:
//! a caller that could choose the program could read kernel memory.
//!
//! What a caller learns is thread ids, priorities and CPU time, which
//! `/proc` shows every user. Names stay out: play_launch looks them up itself.

mod protocol;
mod watch;

use protocol::{Reply, Request};
use std::io::{BufRead, Write};

/// Longest request line. A plan has far fewer processes than fill it.
const MAX_LINE: u64 = 1 << 20;

/// FNV-1a 64 of the `watch.bpf.c` this helper's program was compiled from
/// (build.rs). `just build-bpf-helper` compares it with the checkout's
/// source after installing, so a helper built from another checkout's
/// source is refused at install time, not mistaken for a kernel refusal at
/// run time (#243).
const SOURCE_HASH: &str = env!("WATCH_BPF_C_FNV1A64");

fn main() {
    // The one argument: print which source the program came from and exit,
    // before any request is read or any capability used.
    if std::env::args_os()
        .nth(1)
        .is_some_and(|a| a == "--source-hash")
    {
        println!("{SOURCE_HASH}");
        return;
    }
    // SAFETY: prctl with integer arguments only.
    unsafe { libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM) };
    let mut watch = None;
    let mut stdin = std::io::stdin().lock();
    loop {
        let mut line = String::new();
        match std::io::Read::take(&mut stdin, MAX_LINE).read_line(&mut line) {
            Ok(0) | Err(_) => return,
            Ok(_) => {}
        }
        let reply = match (serde_json::from_str(&line), &mut watch) {
            (Ok(Request::Start { cpus }), None) => match watch::Watch::start(&cpus) {
                Ok(w) => {
                    watch = Some(w);
                    Reply::Ready
                }
                Err(e) => Reply::Failed(e),
            },
            (Ok(Request::Read { planned }), Some(w)) => {
                w.set_planned(&planned);
                Reply::Usage(w.read())
            }
            (Ok(_), _) => Reply::Failed("`Start` comes first, and once".into()),
            (Err(e), _) => Reply::Failed(format!("not a request: {e}")),
        };
        let failed = matches!(reply, Reply::Failed(_));
        let mut text = serde_json::to_string(&reply).expect("a reply is plain data");
        text.push('\n');
        let mut out = std::io::stdout().lock();
        if out
            .write_all(text.as_bytes())
            .and_then(|()| out.flush())
            .is_err()
            || failed
        {
            return;
        }
    }
}

#[cfg(test)]
mod tests {
    /// The program compiled in is this checkout's `watch.bpf.c`: a build
    /// script another checkout ran in a shared target directory would carry
    /// that checkout's hash (#243).
    #[test]
    fn the_helper_carries_this_checkouts_source() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/src/watch.bpf.c");
        let text = std::fs::read(path).expect("the source is in the checkout");
        let hash = text.iter().fold(0xcbf2_9ce4_8422_2325_u64, |h, b| {
            (h ^ u64::from(*b)).wrapping_mul(0x0000_0100_0000_01b3)
        });
        assert_eq!(super::SOURCE_HASH, format!("{hash:016x}"));
    }
}
