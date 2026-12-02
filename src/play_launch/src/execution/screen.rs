//! The console half of a process's output, as `ros2 launch` routes it
//! (#0112).
//!
//! Every process writes its stdout and stderr to `node/<name>/out` and `err`
//! under the run's log directory — play_launch's own layout, which the web
//! UI, Health and respawn rotation read. Stock `ros2 launch` also copies the
//! streams its action's `output` routes to the screen, line by line, each
//! prefixed with the process's name (`launch.logging.get_output_loggers`,
//! `ExecuteLocal.__on_process_output`):
//!
//! | `output`                      | stdout on screen | stderr on screen |
//! |-------------------------------|------------------|------------------|
//! | `log` (the default)           | no               | yes              |
//! | `screen`, `both`, `full`      | yes              | yes              |
//! | `own_log`                     | no               | no               |
//!
//! `OVERRIDE_LAUNCH_PROCESS_OUTPUT`, when set, replaces every action's
//! `output` (`ExecuteLocal.__init__`). A line reads `[<name>-<N>] <line>`,
//! `<name>` the basename of the command's first word (the prefix's, under a
//! `launch-prefix`) or the `<executable name=>`, and `<N>` a counter over
//! the launch's processes (`Executable.prepare`); a respawn keeps its name.
//!
//! A routed stream goes through a pipe that a thread drains: it writes every
//! byte to the file first, as the process would have, then hands each
//! complete line to ONE console writer, so lines of two processes never
//! interleave mid-line. The writer's queue is bounded and a full queue
//! DROPS the console copy (counted, and reported in-line) rather than
//! stalling the drain: a console nobody reads must never block a process or
//! its log file. A stream not routed to the screen is given the file itself,
//! exactly as before. Partial last lines are printed when the stream ends.

use std::{
    fs::File,
    io::{Read, Write},
    process::Stdio,
    sync::{
        Arc, OnceLock,
        atomic::{AtomicU64, Ordering},
        mpsc::{SyncSender, TrySendError, sync_channel},
    },
    thread::JoinHandle,
};
use tracing::warn;

/// The environment variable that replaces every process's `output`.
pub const OVERRIDE_ENV: &str = "OVERRIDE_LAUNCH_PROCESS_OUTPUT";

/// Which of a process's streams are copied to the screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScreenRouting {
    pub stdout: bool,
    pub stderr: bool,
}

impl ScreenRouting {
    /// Launch's default, `log`: stderr only.
    pub const LOG: Self = Self {
        stdout: false,
        stderr: true,
    };

    /// launch's `_normalize_output_configuration` for the string forms.
    /// `None` = launch's default, `log`. An unknown value is `Err` (launch
    /// raises `ValueError` and does not start the process).
    pub fn for_output(output: Option<&str>) -> Result<Self, String> {
        match output.map(str::trim) {
            None | Some("log") => Ok(Self::LOG),
            Some("screen" | "both" | "full") => Ok(Self {
                stdout: true,
                stderr: true,
            }),
            Some("own_log") => Ok(Self {
                stdout: false,
                stderr: false,
            }),
            Some(other) => Err(other.to_string()),
        }
    }

    /// The routing a process runs with: `override_env` (the value of
    /// [`OVERRIDE_ENV`], if set and not empty) replaces the declared
    /// `output`. A value launch would refuse is warned about and read as
    /// `log`, so the process still starts and its stderr is still seen.
    pub fn resolve(declared: Option<&str>, override_env: Option<&str>, who: &str) -> Self {
        let effective = match override_env.map(str::trim) {
            Some(o) if !o.is_empty() => Some(o),
            _ => declared,
        };
        Self::for_output(effective).unwrap_or_else(|bad| {
            warn!(
                "{who}: output '{bad}' is not one launch accepts \
                 (screen, log, both, own_log, full); using log"
            );
            Self::LOG
        })
    }

    /// [`Self::resolve`] with the override read from this process's
    /// environment.
    pub fn from_env(declared: Option<&str>, who: &str) -> Self {
        Self::resolve(declared, std::env::var(OVERRIDE_ENV).ok().as_deref(), who)
    }
}

/// What a process's screen lines look like and which streams they come from.
#[derive(Debug, Clone)]
pub struct ScreenTag {
    /// `[<name>-<N>] `, the prefix of every line.
    prefix: Arc<[u8]>,
    pub routing: ScreenRouting,
}

impl ScreenTag {
    pub fn new(process_name: &str, routing: ScreenRouting) -> Self {
        Self {
            prefix: format!("[{process_name}] ").into_bytes().into(),
            routing,
        }
    }

    /// The `Stdio` for one stream: the file itself when the stream is not
    /// routed to the screen; else a pipe whose drain writes the file and the
    /// console ([`drain`]), with the drain's thread.
    pub fn stdio(
        &self,
        file: File,
        to_screen: bool,
    ) -> std::io::Result<(Stdio, Option<JoinHandle<()>>)> {
        if !to_screen {
            return Ok((Stdio::from(file), None));
        }
        let (reader, writer) = std::io::pipe()?;
        let prefix = self.prefix.clone();
        let drain = std::thread::Builder::new()
            .name("pl-screen-drain".into())
            .stack_size(64 * 1024)
            .spawn(move || drain(reader, file, &prefix, &|line| console().emit(line)))?;
        Ok((Stdio::from(writer), Some(drain)))
    }
}

/// Wait (briefly) for drains to reach the end of their streams, so what a
/// process wrote is in its files. For a spawn that FAILED: the child's
/// pre-exec report (`spawn_failure_detail`) travels through the drain, and
/// is read back from the `err` file. The `Command` holding the pipes' write
/// ends must be dropped first, or no drain sees its end.
pub fn settle(drains: Vec<JoinHandle<()>>) {
    let deadline = std::time::Instant::now() + std::time::Duration::from_millis(500);
    for d in drains {
        while !d.is_finished() && std::time::Instant::now() < deadline {
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
    }
}

/// launch's process counter (`_executable_process_counter`): one per
/// process, from 1, over the whole run.
static PROCESS_COUNTER: AtomicU64 = AtomicU64::new(0);

/// `<base>-<N>`, taking the next number.
pub fn next_process_name(base: &str) -> String {
    format!(
        "{base}-{}",
        PROCESS_COUNTER.fetch_add(1, Ordering::Relaxed) + 1
    )
}

/// The base of launch's process name (`Executable.prepare`): an explicit
/// process `name` if there is one (`<executable name=>`), else the basename
/// of the command's first word, which is the prefix's under a
/// `launch-prefix`. `program` is the command's first word without the
/// prefix (for a node, the executable launch resolved, not play_launch's
/// replacement container).
pub fn process_base_name(
    explicit: Option<&str>,
    launch_prefix: Option<&str>,
    program: &str,
) -> String {
    if let Some(name) = explicit.filter(|n| !n.is_empty()) {
        return name.to_string();
    }
    let first = launch_prefix
        .map(play_launch_parser::actions::process::prefix_words)
        .and_then(|w| w.into_iter().next())
        .unwrap_or_else(|| {
            program
                .split_whitespace()
                .next()
                .unwrap_or(program)
                .to_string()
        });
    std::path::Path::new(&first)
        .file_name()
        .and_then(|b| b.to_str())
        .unwrap_or(&first)
        .to_string()
}

/// The longest line held back waiting for its newline; a longer one is
/// printed in pieces of this size.
const MAX_LINE: usize = 64 * 1024;

/// Splits a byte stream into lines without their `\n`.
#[derive(Default)]
struct LineSplitter {
    pending: Vec<u8>,
}

impl LineSplitter {
    /// The complete lines `bytes` finishes, in order.
    fn push(&mut self, mut bytes: &[u8], out: &mut impl FnMut(&[u8])) {
        while let Some(i) = bytes.iter().position(|&b| b == b'\n') {
            if self.pending.is_empty() {
                out(&bytes[..i]);
            } else {
                self.pending.extend_from_slice(&bytes[..i]);
                out(&self.pending);
                self.pending.clear();
            }
            bytes = &bytes[i + 1..];
        }
        self.pending.extend_from_slice(bytes);
        while self.pending.len() >= MAX_LINE {
            let rest = self.pending.split_off(MAX_LINE);
            out(&self.pending);
            self.pending = rest;
        }
    }

    /// The partial last line, at the end of the stream.
    fn finish(&mut self, out: &mut impl FnMut(&[u8])) {
        if !self.pending.is_empty() {
            out(&self.pending);
            self.pending.clear();
        }
    }
}

/// Copy `reader` to `file` byte for byte, and each line, prefixed and
/// newline-terminated, to `emit`, until the stream ends (every writer, the
/// process and anything it left behind, has closed it). The file is written
/// first: the log is the record, the console a copy. Invalid UTF-8 is
/// replaced on the console as launch's `decode(errors='replace')` does, and
/// kept as written in the file.
fn drain(mut reader: impl Read, mut file: File, prefix: &[u8], emit: &dyn Fn(Vec<u8>)) {
    let mut lines = LineSplitter::default();
    let mut buf = vec![0u8; 8192];
    let mut file_ok = true;
    let mut send = |line: &[u8]| {
        let text = String::from_utf8_lossy(line);
        let mut out = Vec::with_capacity(prefix.len() + text.len() + 1);
        out.extend_from_slice(prefix);
        out.extend_from_slice(text.as_bytes());
        out.push(b'\n');
        emit(out);
    };
    loop {
        let n = match reader.read(&mut buf) {
            Ok(0) => break,
            Ok(n) => n,
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(_) => break,
        };
        // A full disk must not stop the drain: the process would block on
        // its next write, and the console copy is still worth having.
        if file_ok && file.write_all(&buf[..n]).is_err() {
            file_ok = false;
        }
        lines.push(&buf[..n], &mut send);
    }
    lines.finish(&mut send);
}

/// Lines queued for the console before further ones are dropped.
const CONSOLE_QUEUE: usize = 8192;

/// The one writer of process lines to play_launch's stdout.
struct Console {
    tx: SyncSender<Vec<u8>>,
    dropped: Arc<AtomicU64>,
}

impl Console {
    fn emit(&self, line: Vec<u8>) {
        match self.tx.try_send(line) {
            Ok(()) => {}
            Err(TrySendError::Full(_)) => {
                self.dropped.fetch_add(1, Ordering::Relaxed);
            }
            Err(TrySendError::Disconnected(_)) => {}
        }
    }
}

fn console() -> &'static Console {
    static CONSOLE: OnceLock<Console> = OnceLock::new();
    CONSOLE.get_or_init(|| {
        let (tx, rx) = sync_channel::<Vec<u8>>(CONSOLE_QUEUE);
        let dropped = Arc::new(AtomicU64::new(0));
        let lost = dropped.clone();
        let spawned = std::thread::Builder::new()
            .name("pl-screen".into())
            .spawn(move || {
                let mut ok = true;
                for line in rx {
                    if !ok {
                        continue; // stdout is gone; keep draining the queue
                    }
                    let mut out = std::io::stdout().lock();
                    let n = lost.swap(0, Ordering::Relaxed);
                    if n > 0 {
                        let note = format!(
                            "[play_launch] {n} line(s) of process output not shown: the console \
                             did not keep up (they are in each process's out/err file)\n"
                        );
                        ok &= out.write_all(note.as_bytes()).is_ok();
                    }
                    ok &= out.write_all(&line).and_then(|()| out.flush()).is_ok();
                }
            });
        if let Err(e) = spawned {
            warn!("could not start the console writer ({e}); process output goes to its log files only");
        }
        Console { tx, dropped }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Mutex;

    /// The routing table, verified against Humble's
    /// `launch/logging/__init__.py::_normalize_output_configuration` and
    /// `get_output_loggers`.
    #[test]
    fn routing_follows_launchs_table() {
        let r = |o: Option<&str>| ScreenRouting::for_output(o).unwrap();
        let (none, err, both) = (
            ScreenRouting {
                stdout: false,
                stderr: false,
            },
            ScreenRouting::LOG,
            ScreenRouting {
                stdout: true,
                stderr: true,
            },
        );
        assert_eq!(r(None), err, "absent is launch's default, log");
        assert_eq!(r(Some("log")), err);
        assert_eq!(r(Some("screen")), both);
        assert_eq!(r(Some("both")), both);
        assert_eq!(r(Some("full")), both);
        assert_eq!(r(Some("own_log")), none);
        assert_eq!(
            ScreenRouting::for_output(Some("bogus")),
            Err("bogus".into())
        );
    }

    /// `OVERRIDE_LAUNCH_PROCESS_OUTPUT` replaces every declared `output`;
    /// unset or empty leaves it; an unknown value starts the process as
    /// `log`.
    #[test]
    fn the_override_replaces_the_declared_output() {
        let both = ScreenRouting {
            stdout: true,
            stderr: true,
        };
        let none = ScreenRouting {
            stdout: false,
            stderr: false,
        };
        assert_eq!(ScreenRouting::resolve(Some("screen"), None, "t"), both);
        assert_eq!(ScreenRouting::resolve(Some("screen"), Some(""), "t"), both);
        assert_eq!(
            ScreenRouting::resolve(Some("screen"), Some("own_log"), "t"),
            none
        );
        assert_eq!(ScreenRouting::resolve(None, Some("screen"), "t"), both);
        assert_eq!(
            ScreenRouting::resolve(Some("own_log"), Some("log"), "t"),
            ScreenRouting::LOG
        );
        assert_eq!(
            ScreenRouting::resolve(Some("nonsense"), None, "t"),
            ScreenRouting::LOG
        );
    }

    #[test]
    fn the_process_name_is_launchs() {
        assert_eq!(
            process_base_name(None, None, "/opt/ros/humble/lib/demo_nodes_cpp/talker"),
            "talker"
        );
        assert_eq!(process_base_name(None, None, "talker"), "talker");
        // Under a launch-prefix the command's first word is the prefix's.
        assert_eq!(
            process_base_name(None, Some("env -u DISPLAY"), "talker"),
            "env"
        );
        assert_eq!(
            process_base_name(None, Some("/usr/bin/gdb -ex run --args"), "talker"),
            "gdb"
        );
        // `<executable name=>` wins over both.
        assert_eq!(
            process_base_name(Some("probe"), Some("nice"), "/bin/sleep 5"),
            "probe"
        );
        assert_eq!(process_base_name(None, None, "/bin/sleep 5"), "sleep");
        let a = next_process_name("x");
        let b = next_process_name("x");
        let n = |s: &str| s.rsplit('-').next().unwrap().parse::<u64>().unwrap();
        assert!(a.starts_with("x-") && n(&b) > n(&a), "{a} {b}");
    }

    fn lines_of(chunks: &[&[u8]]) -> Vec<String> {
        let mut out = Vec::new();
        let mut s = LineSplitter::default();
        for c in chunks {
            s.push(c, &mut |l| {
                out.push(String::from_utf8_lossy(l).into_owned())
            });
        }
        s.finish(&mut |l| out.push(String::from_utf8_lossy(l).into_owned()));
        out
    }

    /// A line split across reads is one line; the partial last line is
    /// printed at the end; an empty line is a line.
    #[test]
    fn lines_survive_any_chunking() {
        assert_eq!(
            lines_of(&[b"he", b"llo\nwor", b"ld\n\nta", b"il"]),
            ["hello", "world", "", "tail"]
        );
        assert_eq!(lines_of(&[b"a\n"]), ["a"]);
        assert!(lines_of(&[b""]).is_empty());
        let long = vec![b'x'; MAX_LINE + 10];
        let got = lines_of(&[&long]);
        assert_eq!(got.len(), 2);
        assert_eq!(got[0].len(), MAX_LINE);
    }

    /// The drain copies every byte to the file and each line, prefixed, to
    /// the console, including a partial last line and invalid UTF-8.
    #[test]
    fn drain_writes_the_file_and_the_prefixed_lines() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("err");
        let file = File::create(&path).unwrap();
        let input: &[u8] = b"[INFO] one\npartial \xff";
        let got = Mutex::new(Vec::new());
        drain(input, file, b"[talker-3] ", &|l| {
            got.lock().unwrap().push(l)
        });
        assert_eq!(std::fs::read(&path).unwrap(), input);
        let got: Vec<String> = got
            .into_inner()
            .unwrap()
            .into_iter()
            .map(|l| String::from_utf8(l).unwrap())
            .collect();
        assert_eq!(
            got,
            ["[talker-3] [INFO] one\n", "[talker-3] partial \u{fffd}\n"]
        );
    }

    /// A stream not routed to the screen is the file itself; a routed one is
    /// a pipe whose drain fills the file, and it ends when the writer closes.
    #[test]
    fn a_routed_stream_still_fills_its_file() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("out");
        let tag = ScreenTag::new("probe-1", ScreenRouting::LOG);
        let (stdio, drain) = tag.stdio(File::create(&path).unwrap(), true).unwrap();
        let mut child = std::process::Command::new("/bin/sh")
            .args(["-c", "printf 'a\\nb'"])
            .stdout(stdio)
            .spawn()
            .unwrap();
        child.wait().unwrap();
        // The parent's write end went with the Command; the drain sees EOF.
        settle(vec![drain.unwrap()]);
        assert_eq!(std::fs::read(&path).unwrap(), b"a\nb");
        let (_, none) = tag.stdio(File::create(&path).unwrap(), false).unwrap();
        assert!(none.is_none());
    }
}
