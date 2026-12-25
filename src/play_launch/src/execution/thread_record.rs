//! Which threads each planned process has, and how the kernel runs them
//! (#263). The Health task writes `threads.json` at every audit that finds a
//! change, so a run directory answers what `/proc` no longer can.
//!
//! A thread's name is a hint and no proof: the middlewares name their threads
//! differently, older ones not at all, and a program may use any name. A
//! thread that no rule here knows is `unknown`, never "not middleware".

use crate::sched::{ThreadState, thread_state};
use serde::Serialize;
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};

pub const FILE_NAME: &str = "threads.json";
const FORMAT: u32 = 1;

/// Fast DDS 2.14's threads all start with this.
const FAST_DDS: &str = "dds.";
/// Cyclone DDS's, as Jazzy's libddsc names them; its delivery queues are
/// `dq.<name>` and its senders `xmit.<name>`.
const CYCLONE_DDS: [&str; 7] = [
    "gc",
    "tev",
    "recv",
    "recvMC",
    "recvUC",
    "lease",
    "threadmon",
];

/// What a thread is, as far as its name tells.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    /// The process's first thread.
    Main,
    Middleware,
    Unknown,
}

impl Kind {
    pub fn of(name: &str, main: bool) -> Self {
        let middleware = name.starts_with(FAST_DDS)
            || name.starts_with("dq.")
            || name.starts_with("xmit.")
            || CYCLONE_DDS.contains(&name);
        match (main, middleware) {
            (true, _) => Kind::Main,
            (_, true) => Kind::Middleware,
            _ => Kind::Unknown,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Thread {
    pub tid: u32,
    pub name: String,
    pub kind: Kind,
    #[serde(flatten)]
    pub state: ThreadState,
}

/// One planned process: its latest, when it was started again.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Process {
    pub pid: u32,
    /// The plan's task.
    pub task: String,
    pub planned: ThreadState,
    pub threads: Vec<Thread>,
}

impl Process {
    /// `None` when the process has ended.
    pub fn read(pid: u32, task: &crate::sched::AppliedTask) -> Option<Self> {
        let threads: Vec<Thread> = crate::sched::thread_ids(pid)
            .into_iter()
            .filter_map(|tid| {
                let name = crate::sched::thread_name(pid, tid);
                Some(Thread {
                    tid,
                    kind: Kind::of(&name, tid == pid),
                    name,
                    state: thread_state(tid)?,
                })
            })
            .collect();
        (!threads.is_empty()).then(|| Process {
            pid,
            task: task.task_name.clone(),
            planned: ThreadState::planned(task),
            threads,
        })
    }
}

/// The run's record: every planned member, the ended ones as last seen.
#[derive(Debug)]
pub struct Record {
    path: PathBuf,
    processes: BTreeMap<String, Process>,
}

impl Record {
    pub fn new(log_dir: &Path) -> Self {
        Record {
            path: log_dir.join(FILE_NAME),
            processes: BTreeMap::new(),
        }
    }

    /// Take in what an audit read, and write the file if that is news. Best
    /// effort, as the other files of a run.
    pub fn update(&mut self, read: BTreeMap<String, Process>) {
        let mut changed = false;
        for (member, process) in read {
            if self.processes.get(&member) != Some(&process) {
                self.processes.insert(member, process);
                changed = true;
            }
        }
        if !changed {
            return;
        }
        let file = serde_json::json!({ "format": FORMAT, "processes": self.processes });
        let written = serde_json::to_string_pretty(&file)
            .map_err(std::io::Error::from)
            .and_then(|text| std::fs::write(&self.path, text));
        if let Err(e) = written {
            tracing::debug!("cannot write {}: {e}", self.path.display());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sched::{AppliedTask, SchedPolicy};

    #[test]
    fn a_name_tells_the_middlewares_threads_and_nothing_else() {
        for name in ["dds.udp.7400", "dds.ev.0", "dq.user", "recvUC", "tev"] {
            assert_eq!(Kind::of(name, false), Kind::Middleware, "{name}");
        }
        for name in ["talker", "", "recv_camera", "gcc"] {
            assert_eq!(Kind::of(name, false), Kind::Unknown, "{name}");
        }
        assert_eq!(Kind::of("dds.ev.0", true), Kind::Main);
    }

    /// A process that ended stays as it was last seen, and one started again
    /// replaces it.
    #[test]
    fn the_record_keeps_ended_processes_and_the_latest_start() {
        let task = AppliedTask {
            policy: SchedPolicy::Other,
            priority: 0,
            nice: 0,
            cpus: None,
            uclamp: None,
            reservation: None,
            task_name: "bg".into(),
        };
        let dir = tempfile::tempdir().unwrap();
        let mut record = Record::new(dir.path());
        let me = Process::read(std::process::id(), &task).unwrap();
        assert!(me.threads.iter().any(|t| t.kind == Kind::Main));
        record.update([("/a".to_string(), me.clone())].into());
        record.update(BTreeMap::new());
        let again = Process { pid: 1, ..me };
        record.update([("/a".to_string(), again.clone()), ("/b".into(), again)].into());
        let text = std::fs::read_to_string(dir.path().join(FILE_NAME)).unwrap();
        let v: serde_json::Value = serde_json::from_str(&text).unwrap();
        assert_eq!(v["format"], 1);
        assert_eq!(v["processes"]["/a"]["pid"], 1);
        assert_eq!(v["processes"]["/b"]["threads"][0]["policy"], "SCHED_OTHER");
        assert!(Process::read(u32::MAX - 1, &task).is_none());
    }
}
