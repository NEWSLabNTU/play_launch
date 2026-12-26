//! #341 — a load waits for our live container's LoadNode service on
//! liveness, not on `service_call_timeout` (#310), shown on a real launch.
//!
//! Under `--container-mode observable` our container takes loads over its
//! LoadNode service and only status over the control channel. Nothing makes
//! DDS discovery of that service slow on demand, so these tests use the
//! container's TEST-ONLY `PLAY_LAUNCH_DELAY_LOAD_SERVICE_MS`, which holds back
//! the component manager (and with it the service) while the control channel's
//! hello has already gone out.
//!
//! Each case lowers `service_call_timeout` (`load_node_timeout_millis`) to 2 s
//! so it runs in seconds, not the default 30.

use std::{
    path::PathBuf,
    process::Stdio,
    time::{Duration, Instant},
};

use play_launch_tests::{fixtures, process::ManagedProcess};

/// `service_call_timeout`, as written in each test's config.
const SERVICE_TIMEOUT_MS: u64 = 2000;

fn launch_file() -> String {
    fixtures::test_workspace_path("container_events")
        .join("launch/container_events.launch.xml")
        .to_str()
        .unwrap()
        .to_string()
}

struct Run {
    proc: ManagedProcess,
    tmp: tempfile::TempDir,
    stdout: PathBuf,
}

impl Run {
    fn text(&self) -> String {
        std::fs::read_to_string(&self.stdout).unwrap_or_default()
    }

    /// The run's own log, `play_log/latest/play_launch.log` (#0023).
    fn log(&self) -> String {
        std::fs::read_to_string(self.tmp.path().join("play_log/latest/play_launch.log"))
            .unwrap_or_default()
    }

    /// Wait until the run's log contains `pattern`; return when it did.
    fn wait_for(&self, pattern: &str, timeout: Duration) -> Option<Instant> {
        let start = Instant::now();
        loop {
            if self.log().contains(pattern) {
                return Some(Instant::now());
            }
            if start.elapsed() >= timeout {
                return None;
            }
            std::thread::sleep(Duration::from_millis(200));
        }
    }

    fn dump(&self) -> String {
        format!(
            "--- play_launch.log ---\n{}\n--- stdout ---\n{}",
            self.log(),
            self.text()
        )
    }

    /// The pid of the container process in this run's session.
    fn container_pid(&self) -> Option<i32> {
        let out = std::process::Command::new("pgrep")
            .args([
                "-s",
                &self.proc.id().to_string(),
                "-f",
                "component_container",
            ])
            .output()
            .ok()?;
        String::from_utf8_lossy(&out.stdout)
            .lines()
            .filter_map(|l| l.trim().parse().ok())
            .next()
    }
}

fn launch(config: &str, delay_ms: u64) -> Run {
    let env = fixtures::install_env();
    let tmp = tempfile::TempDir::new().expect("tempdir");
    let work_dir = tmp.path().to_path_buf();
    let stdout = work_dir.join("stdout.log");
    let config_path = work_dir.join("config.yaml");
    std::fs::write(&config_path, config).expect("write config");

    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(&work_dir);
    cmd.args([
        "launch",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        "--container-mode",
        "observable",
        "--config",
        config_path.to_str().unwrap(),
    ]);
    cmd.arg(launch_file());
    cmd.env("PLAY_LAUNCH_DELAY_LOAD_SERVICE_MS", delay_ms.to_string());
    cmd.stdout(Stdio::from(std::fs::File::create(&stdout).unwrap()));
    cmd.stderr(Stdio::from(
        std::fs::File::create(work_dir.join("stderr.log")).unwrap(),
    ));
    let proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    Run { proc, tmp, stdout }
}

fn config(control_socket: bool) -> String {
    format!(
        "composable_node_loading:\n  load_node_timeout_millis: {SERVICE_TIMEOUT_MS}\n  \
         control_socket: {control_socket}\n"
    )
}

/// Whether the container in this run started with the delay; without it the
/// test does not reach the case it is about.
fn assert_delayed(run: &Run) {
    let work_dir = run.tmp.path();
    let start = Instant::now();
    loop {
        let err = std::fs::read_dir(work_dir.join("play_log/latest/node"))
            .into_iter()
            .flatten()
            .flatten()
            .filter_map(|e| std::fs::read_to_string(e.path().join("err")).ok())
            .collect::<String>();
        if err.contains("TEST-ONLY: LoadNode service delayed by") {
            return;
        }
        assert!(
            start.elapsed() < Duration::from_secs(20),
            "the container never reported the TEST-ONLY delay; is the installed \
             play_launch_container older than #341?\n{}",
            run.dump()
        );
        std::thread::sleep(Duration::from_millis(200));
    }
}

const ALIVE_MARKER: &str = "container alive (control channel up)";

/// 1. A late service. The delay runs past `service_call_timeout`; the load
///    keeps waiting because the control channel says the container is alive,
///    says so, and the composable loads when the service appears.
#[test]
fn test_a_late_load_service_on_a_live_container_still_loads() {
    let run = launch(&config(true), 8000);
    assert_delayed(&run);

    assert!(
        run.wait_for(
            "LoadNode service not discovered after",
            Duration::from_secs(30)
        )
        .is_some(),
        "the wait never reported the undiscovered service:\n{}",
        run.dump()
    );
    assert!(
        run.wait_for(
            "all nodes ready (nodes 0/0, containers 1/1, composable 2/2)",
            Duration::from_secs(60)
        )
        .is_some(),
        "the composables did not load once the late service appeared:\n{}",
        run.dump()
    );
    let log = run.log();
    let line = log
        .lines()
        .find(|l| l.contains("LoadNode service not discovered after"))
        .unwrap();
    assert!(
        line.contains(ALIVE_MARKER),
        "the report did not name the container's liveness: {line}"
    );
    assert!(
        !log.contains("service-not-ready"),
        "a live container's load failed at service_call_timeout:\n{}",
        run.dump()
    );
}

/// 2. A container that dies while a load waits for its service. The control
///    channel closes and the load fails at once as `container-gone`, not at
///    the 600 s budget.
#[test]
fn test_a_container_that_exits_while_a_load_waits_fails_the_load_at_once() {
    let run = launch(&config(true), 600_000);
    assert_delayed(&run);

    assert!(
        run.wait_for(ALIVE_MARKER, Duration::from_secs(30))
            .is_some(),
        "the load never reached the liveness wait:\n{}",
        run.dump()
    );
    let pid = run
        .container_pid()
        .unwrap_or_else(|| panic!("no container process in the run:\n{}", run.dump()));
    // SAFETY: getpgid and kill on a pid this test's own play_launch started.
    let pgid = unsafe { libc::getpgid(pid) };
    let session_pgid = unsafe { libc::getpgid(run.proc.id() as i32) };
    // The container's process group: the run's node group, which play_launch
    // is not in and which in this fixture holds the container alone. If it
    // ever shared play_launch's group, signal the container by itself.
    let target = if pgid > 0 && pgid != session_pgid {
        -pgid
    } else {
        pid
    };
    let killed_at = Instant::now();
    assert_eq!(unsafe { libc::kill(target, libc::SIGTERM) }, 0);

    let failed_at = run
        .wait_for("container-gone", Duration::from_secs(30))
        .unwrap_or_else(|| panic!("the load did not fail as container-gone:\n{}", run.dump()));
    let took = failed_at.duration_since(killed_at);
    assert!(
        took < Duration::from_secs(10),
        "container-gone took {took:?} after the container was stopped:\n{}",
        run.dump()
    );
    let log = run.log();
    assert!(
        !log.contains("service-not-discovered") && !log.contains("service-not-ready"),
        "the load failed for another reason than the container's exit:\n{}",
        run.dump()
    );
}

/// 3. Negative control: without a control channel nothing says the
///    container is alive, so case 1 fails at `service_call_timeout` as
///    `service-not-ready`, as before #310.
#[test]
fn test_without_a_control_channel_a_late_service_fails_as_not_ready() {
    let run = launch(&config(false), 8000);
    assert_delayed(&run);

    assert!(
        run.wait_for(
            "service-not-ready: LoadNode service not available after 2s",
            Duration::from_secs(30)
        )
        .is_some(),
        "the load did not fail at service_call_timeout:\n{}",
        run.dump()
    );
    assert!(
        !run.log().contains(ALIVE_MARKER),
        "a run with no control channel reported the container alive:\n{}",
        run.dump()
    );
}
