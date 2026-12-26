//! Where the rule engine's verdicts and log lines go.
//!
//! The engine runs on the monitor thread (`interception::monitor`), which may
//! have real-time priority. Writing a file, or a log line whose writer an
//! ordinary thread has locked, would make it wait, so there it hands them to
//! the interception task.

use super::RuntimeViolation;
use std::{
    fs::File,
    io::Write,
    path::{Path, PathBuf},
    sync::mpsc::{Receiver, Sender, channel},
};
use tracing::{debug, info, warn};

/// One thing the engine has to say.
pub enum Note {
    Violation(RuntimeViolation),
    Warn(String),
    /// Information a user may want, never a violation (`late-take`, #327).
    Info(String),
    Debug(String),
}

/// Writes notes: `runtime_violations.jsonl`, created at the first violation,
/// and the log.
pub struct Writer {
    path: PathBuf,
    out: Option<File>,
}

impl Writer {
    pub fn new(log_dir: &Path) -> Self {
        Self {
            path: log_dir.join("runtime_violations.jsonl"),
            out: None,
        }
    }

    pub fn write(&mut self, note: Note) {
        match note {
            Note::Debug(text) => debug!("{text}"),
            Note::Warn(text) => warn!("{text}"),
            Note::Info(text) => info!("{text}"),
            Note::Violation(v) => {
                warn!("[runtime] {} ({})", v.message, v.rule_id);
                if self.out.is_none() {
                    if let Some(dir) = self.path.parent() {
                        let _ = std::fs::create_dir_all(dir);
                    }
                    self.out = File::create(&self.path).ok();
                }
                if let Some(f) = self.out.as_mut()
                    && let Ok(line) = serde_json::to_string(&v)
                {
                    let _ = writeln!(f, "{line}");
                }
            }
        }
    }
}

pub enum Sink {
    /// Written where the engine runs.
    Here(Writer),
    Elsewhere(Sender<Note>),
}

impl Sink {
    pub fn note(&mut self, note: Note) {
        match self {
            Sink::Here(w) => w.write(note),
            // The other side ends after this one.
            Sink::Elsewhere(to) => drop(to.send(note)),
        }
    }

    /// Send what follows to another thread, which writes it.
    pub fn divert(&mut self) -> Option<(Receiver<Note>, Writer)> {
        let (to, notes) = channel();
        match std::mem::replace(self, Sink::Elsewhere(to)) {
            Sink::Here(writer) => Some((notes, writer)),
            elsewhere => {
                *self = elsewhere;
                None
            }
        }
    }
}
