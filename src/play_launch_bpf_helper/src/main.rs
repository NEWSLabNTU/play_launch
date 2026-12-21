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

fn main() {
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
