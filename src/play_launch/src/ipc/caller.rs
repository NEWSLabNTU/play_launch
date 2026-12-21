//! Whom a capability helper may act on.
//!
//! The helpers carry a file capability, so anyone who can execute one holds
//! that capability through it, and the request pipe is whatever the caller
//! passed on the command line. A helper therefore answers only for processes
//! its caller already owns (issue #0135).
//!
//! What this does not stop: a caller can still give its OWN processes any
//! real-time priority, and one busy loop at any `SCHED_FIFO` priority starves
//! ordinary work. Who may do that is decided by who may execute the helper.

use std::fmt;

/// The process that started this helper.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Caller {
    uid: u32,
    pid: u32,
}

/// Why a request was refused.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Refusal {
    /// The process is gone, or `/proc` does not show it.
    NoSuchProcess,
    /// One of the process's user ids is not the caller's.
    OtherUser { caller: u32 },
    /// The caller's own process, but not one it started.
    NotDescendant { caller_pid: u32 },
    /// Not a thread of the caller's own process.
    NotOwnThread { caller_pid: u32 },
    /// The process that started the helper has exited.
    CallerGone,
}

impl fmt::Display for Refusal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoSuchProcess => write!(f, "the process no longer exists"),
            Self::OtherUser { caller } => write!(
                f,
                "it does not run as uid {caller}, the user who started the helper"
            ),
            Self::NotDescendant { caller_pid } => write!(
                f,
                "it was not started by pid {caller_pid}, the process that started the helper"
            ),
            Self::NotOwnThread { caller_pid } => write!(
                f,
                "it is not a thread of pid {caller_pid}, the process that started the helper"
            ),
            Self::CallerGone => write!(f, "the process that started the helper has exited"),
        }
    }
}

/// The ids `/proc/<pid>/status` gives.
struct Status {
    ppid: u32,
    /// Real, effective, saved, filesystem.
    uids: Vec<u32>,
}

fn status(pid: u32) -> Option<Status> {
    parse_status(&std::fs::read_to_string(format!("/proc/{pid}/status")).ok()?)
}

fn parse_status(text: &str) -> Option<Status> {
    // `Name:` escapes newlines, so no process name can forge a line.
    let field = |name: &str| text.lines().find_map(|l| l.strip_prefix(name));
    let uids: Vec<u32> = field("Uid:")?
        .split_whitespace()
        .map(str::parse)
        .collect::<Result<_, _>>()
        .ok()?;
    if uids.len() != 4 {
        return None;
    }
    Some(Status {
        ppid: field("PPid:")?.trim().parse().ok()?,
        uids,
    })
}

impl Caller {
    /// Call once, at the start of the helper: after its parent dies the helper
    /// has another one.
    pub fn of_this_process() -> Self {
        // SAFETY: getuid(2) and getppid(2) take nothing and cannot fail.
        unsafe {
            Self {
                uid: libc::getuid(),
                pid: libc::getppid() as u32,
            }
        }
    }

    /// `pid` runs entirely as the caller's user. All four ids are compared: a
    /// setuid program started by the caller keeps the caller's REAL uid.
    /// Root may act on any user's process, as it could without the helper.
    pub fn owns(&self, pid: u32) -> Result<(), Refusal> {
        let status = status(pid).ok_or(Refusal::NoSuchProcess)?;
        if self.uid != 0 && status.uids.iter().any(|&u| u != self.uid) {
            return Err(Refusal::OtherUser { caller: self.uid });
        }
        Ok(())
    }

    /// The caller owns `pid` and started it, directly or not. An orphan of a
    /// launch stays inside: play_launch is a child subreaper.
    pub fn started(&self, pid: u32) -> Result<(), Refusal> {
        // SAFETY: getppid(2) takes nothing and cannot fail.
        if unsafe { libc::getppid() } as u32 != self.pid {
            return Err(Refusal::CallerGone);
        }
        self.owns(pid)?;
        self.is_ancestor_of(pid)
    }

    /// `tid` is a thread of the caller itself.
    pub fn has_thread(&self, tid: u32) -> Result<(), Refusal> {
        // SAFETY: getppid(2) takes nothing and cannot fail.
        if unsafe { libc::getppid() } as u32 != self.pid {
            return Err(Refusal::CallerGone);
        }
        self.owns(self.pid)?;
        self.runs(tid)
    }

    fn runs(&self, tid: u32) -> Result<(), Refusal> {
        std::fs::exists(format!("/proc/{}/task/{tid}", self.pid))
            .is_ok_and(|there| there)
            .then_some(())
            .ok_or(Refusal::NotOwnThread {
                caller_pid: self.pid,
            })
    }

    fn is_ancestor_of(&self, pid: u32) -> Result<(), Refusal> {
        let mut at = pid;
        // A pid reused during the walk could make a loop; no real tree is
        // this deep.
        for _ in 0..1024 {
            let ppid = status(at).ok_or(Refusal::NoSuchProcess)?.ppid;
            if ppid == self.pid {
                return Ok(());
            }
            if ppid == 0 {
                break;
            }
            at = ppid;
        }
        Err(Refusal::NotDescendant {
            caller_pid: self.pid,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn me() -> Caller {
        Caller {
            uid: unsafe { libc::getuid() },
            pid: std::process::id(),
        }
    }

    struct Sleeper(std::process::Child);
    impl Drop for Sleeper {
        fn drop(&mut self) {
            let _ = self.0.kill();
            let _ = self.0.wait();
        }
    }
    fn sleeper() -> Sleeper {
        Sleeper(
            std::process::Command::new("sleep")
                .arg("30")
                .spawn()
                .unwrap(),
        )
    }

    #[test]
    fn a_child_is_the_callers() {
        let child = sleeper();
        assert_eq!(me().owns(child.0.id()), Ok(()));
        assert_eq!(me().is_ancestor_of(child.0.id()), Ok(()));
    }

    #[test]
    fn another_users_process_is_refused() {
        let child = sleeper();
        let other = Caller {
            uid: me().uid + 1,
            ..me()
        };
        assert_eq!(
            other.owns(child.0.id()),
            Err(Refusal::OtherUser { caller: other.uid })
        );
    }

    #[test]
    fn a_process_the_caller_did_not_start_is_refused() {
        let (a, b) = (sleeper(), sleeper());
        let sibling = Caller {
            pid: a.0.id(),
            ..me()
        };
        assert_eq!(
            sibling.is_ancestor_of(b.0.id()),
            Err(Refusal::NotDescendant {
                caller_pid: a.0.id()
            })
        );
    }

    #[test]
    fn only_the_callers_own_threads_pass_as_such() {
        // SAFETY: gettid(2) takes nothing and cannot fail.
        let tid = unsafe { libc::syscall(libc::SYS_gettid) } as u32;
        assert_eq!(me().runs(tid), Ok(()));
        let child = sleeper();
        let refused = Err(Refusal::NotOwnThread {
            caller_pid: me().pid,
        });
        assert_eq!(me().runs(child.0.id()), refused);
    }

    #[test]
    fn a_dead_process_is_refused() {
        // Above the largest pid Linux allows.
        assert_eq!(me().owns(u32::MAX), Err(Refusal::NoSuchProcess));
    }

    #[test]
    fn a_setuid_program_keeps_all_four_ids_apart() {
        let s = parse_status("Name:\tsudo\nPPid:\t7\nUid:\t1000\t0\t0\t0\n").unwrap();
        assert_eq!((s.ppid, s.uids), (7, vec![1000, 0, 0, 0]));
        assert!(parse_status("Name:\tx\nPPid:\t7\n").is_none());
    }
}
