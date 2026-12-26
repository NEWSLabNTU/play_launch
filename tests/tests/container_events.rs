use std::{process::Stdio, time::Duration};

use play_launch_tests::{fixtures, process::ManagedProcess};

fn launch_file() -> String {
    fixtures::test_workspace_path("container_events")
        .join("launch/container_events.launch.xml")
        .to_str()
        .unwrap()
        .to_string()
}

fn isolated_launch_file() -> String {
    fixtures::test_workspace_path("container_events")
        .join("launch/isolated_crash.launch.xml")
        .to_str()
        .unwrap()
        .to_string()
}

// ---- Resolve tests (Phase 47.B6: model, not record.json) ----

#[test]
fn test_resolve_container_events_rust() {
    let env = fixtures::install_env();
    let (model, _tmp) = fixtures::resolve_model(&env, &launch_file(), None, "rust");
    let (plain, containers, composables) = fixtures::model_entity_counts(&model);

    assert_eq!(plain, 0, "expected 0 standalone nodes");
    assert_eq!(containers, 1, "expected 1 container");
    assert_eq!(composables, 2, "expected 2 composable nodes");
}

#[test]
fn test_resolve_container_events_python() {
    let env = fixtures::install_env();
    let (model, _tmp) = fixtures::resolve_model(&env, &launch_file(), None, "python");
    let (plain, containers, composables) = fixtures::model_entity_counts(&model);

    assert_eq!(plain, 0, "expected 0 standalone nodes");
    assert_eq!(containers, 1, "expected 1 container");
    assert_eq!(composables, 2, "expected 2 composable nodes");
}

// ---- Parser parity ----

#[test]
fn test_parser_parity_container_events() {
    let env = fixtures::install_env();
    let launch = launch_file();
    let (rust, _r) = fixtures::resolve_model(&env, &launch, None, "rust");
    let (python, _p) = fixtures::resolve_model(&env, &launch, None, "python");

    assert_eq!(
        fixtures::model_entity_counts(&rust),
        fixtures::model_entity_counts(&python),
        "entity counts mismatch (plain, containers, composables)"
    );
}

// ---- Isolated resolve test (args attribute) ----

#[test]
fn test_resolve_isolated_has_args() {
    let env = fixtures::install_env();
    let (model, _tmp) = fixtures::resolve_model(&env, &isolated_launch_file(), None, "rust");
    let (_plain, containers, _composables) = fixtures::model_entity_counts(&model);
    assert_eq!(containers, 1, "expected 1 container");

    // Verify the container's launch-declared `args` carries --isolated
    // (Phase 47.B6: the model's `args` field is the launch-declared source
    // of truth `node_container args="--isolated"` lowers to; the fully
    // assembled argv record.json's `cmd` used to expose is a replay-time
    // derivation, not a stored model field).
    let args = fixtures::first_container_args(&model).expect("expected a container in the model");
    assert_eq!(
        args,
        vec!["--isolated".to_string()],
        "expected --isolated in container args, got: {args:?}"
    );
}

// ---- Launch test ----

#[test]
fn test_launch_container_events() {
    let env = fixtures::install_env();
    let launch = launch_file();

    // Resolve to get expected process count (1 container)
    let (model, _tmp) = fixtures::resolve_model(&env, &launch, None, "rust");
    let expected = fixtures::count_expected_processes_from_model(&model);
    assert_eq!(expected, 1, "expected 1 process (the container)");

    // Use a temp work directory to avoid stale play_log/latest from prior tests
    let work_tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let work_dir = work_tmp.path();

    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work_dir);
    cmd.args([
        "launch",
        // Composable crash handling is per process: isolated only.
        "--container-mode",
        "isolated",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        &launch,
    ]);

    let _proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    let play_log = work_dir.join("play_log/latest");
    fixtures::wait_for_processes(&play_log, expected, std::time::Duration::from_secs(30));

    let actual = fixtures::count_cmdline_files(&play_log);
    assert_eq!(
        actual, expected,
        "process count mismatch: actual={actual}, expected={expected}"
    );
}

// ---- Crash detection test ----

/// Wait until `output_path` contains at least `count` lines matching any of `patterns`,
/// or until `timeout` elapses. Returns the number of matching lines found.
fn wait_for_pattern(
    output_path: &std::path::Path,
    patterns: &[&str],
    count: usize,
    timeout: std::time::Duration,
) -> usize {
    let start = std::time::Instant::now();
    let mut found = 0;
    while start.elapsed() < timeout {
        std::thread::sleep(std::time::Duration::from_secs(1));
        let content = std::fs::read_to_string(output_path).unwrap_or_default();
        found = content
            .lines()
            .filter(|l| patterns.iter().any(|p| l.contains(p)))
            .count();
        if found >= count {
            return found;
        }
    }
    found
}

/// Find the PID of a container process by matching its __node:= argument,
/// restricted to the given session ID to avoid cross-contamination between
/// concurrent tests (each test's ManagedProcess calls setsid()).
fn find_container_pid(
    node_name: &str,
    session_id: u32,
    timeout: std::time::Duration,
) -> Option<u32> {
    let pattern = format!("__node:={node_name}");
    let sid = session_id.to_string();
    let start = std::time::Instant::now();
    let poll = std::time::Duration::from_secs(1);

    loop {
        let output = std::process::Command::new("pgrep")
            .args(["-s", &sid, "-f", &pattern])
            .output()
            .ok()?;

        if output.status.success() {
            let pid = String::from_utf8_lossy(&output.stdout)
                .lines()
                .filter_map(|line| line.trim().parse::<u32>().ok())
                .next();
            if pid.is_some() {
                return pid;
            }
        }

        if start.elapsed() >= timeout {
            return None;
        }
        std::thread::sleep(poll);
    }
}

/// Find child PIDs of a given parent PID using pgrep.
fn find_child_pids(parent_pid: u32) -> Vec<u32> {
    let output = std::process::Command::new("pgrep")
        .args(["-P", &parent_pid.to_string()])
        .output();

    match output {
        Ok(out) if out.status.success() => String::from_utf8_lossy(&out.stdout)
            .lines()
            .filter_map(|line| line.trim().parse::<u32>().ok())
            .collect(),
        _ => Vec::new(),
    }
}

/// Wait until the given parent has at least `min_count` child processes,
/// or until `timeout` elapses.
fn wait_for_children(parent_pid: u32, min_count: usize, timeout: std::time::Duration) -> Vec<u32> {
    let start = std::time::Instant::now();
    let poll = std::time::Duration::from_secs(1);

    loop {
        let children = find_child_pids(parent_pid);
        if children.len() >= min_count {
            return children;
        }
        if start.elapsed() >= timeout {
            return children;
        }
        std::thread::sleep(poll);
    }
}

#[test]
fn test_crash_detection() {
    let env = fixtures::install_env();
    let launch = isolated_launch_file();

    // Use a temp work directory to avoid stale play_log/latest from prior tests
    let work_tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let work_dir = work_tmp.path();
    let output_path = work_dir.join("stdout.log");
    let stderr_path = work_dir.join("stderr.log");
    let output_file = std::fs::File::create(&output_path).expect("failed to create output file");
    let stderr_file = std::fs::File::create(&stderr_path).expect("failed to create stderr file");

    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work_dir);
    cmd.args([
        "launch",
        // Composable crash handling is per process: isolated only.
        "--container-mode",
        "isolated",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        &launch,
    ]);
    cmd.stdout(Stdio::from(output_file));
    cmd.stderr(Stdio::from(stderr_file));
    cmd.env("RUST_LOG", "play_launch=debug");

    let _proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");
    let session_id = _proc.id(); // setsid() makes play_launch the session leader

    // Wait for both composable nodes to be fully loaded before looking for
    // children. This ensures the container and play_launch event subscription
    // are fully initialized.
    let loaded = wait_for_pattern(
        &output_path,
        &["ComponentEvent LOADED", "LoadSucceeded"],
        2,
        std::time::Duration::from_secs(30),
    );
    assert!(
        loaded >= 2,
        "Expected 2 LOADED events before crash test, found {loaded}"
    );

    // Find container PID via session-scoped pgrep (avoids cross-contamination
    // between concurrent tests that use the same container name)
    let container_pid = find_container_pid(
        "event_container",
        session_id,
        std::time::Duration::from_secs(10),
    )
    .expect("Failed to find container process 'event_container' via pgrep");

    eprintln!("Container PID: {container_pid}");

    // Find fork+exec child processes
    let children = wait_for_children(container_pid, 1, std::time::Duration::from_secs(10));
    assert!(
        !children.is_empty(),
        "No child processes found for container {container_pid} — \
         is --isolated mode working?"
    );
    eprintln!("Found {} child processes: {:?}", children.len(), children);

    // Kill one child to trigger crash detection
    let victim = children[0];
    eprintln!("Killing child PID {victim} with SIGKILL");
    unsafe {
        libc::kill(victim as i32, libc::SIGKILL);
    }

    // Wait for crash detection + event propagation
    let start = std::time::Instant::now();
    let timeout = std::time::Duration::from_secs(15);
    let mut found = false;
    while start.elapsed() < timeout {
        std::thread::sleep(std::time::Duration::from_secs(1));
        let stdout = std::fs::read_to_string(&output_path).unwrap_or_default();
        let stderr = std::fs::read_to_string(&stderr_path).unwrap_or_default();
        let combined = format!("{stdout}\n{stderr}");
        if combined.contains("crashed") || combined.contains("CRASHED") {
            found = true;
            break;
        }
    }

    // Read combined output for diagnostics
    let stdout_content = std::fs::read_to_string(&output_path).unwrap_or_default();
    let stderr_content = std::fs::read_to_string(&stderr_path).unwrap_or_default();
    let combined = format!("{stdout_content}\n{stderr_content}");

    eprintln!("--- Output snippet (last 2000 chars) ---");
    let snippet_start = combined.len().saturating_sub(2000);
    eprintln!("{}", &combined[snippet_start..]);

    assert!(
        found,
        "Expected crash detection message in output.\n\
         Searched for 'crashed' or 'CRASHED' in {} bytes of output",
        combined.len()
    );

    // `composable_respawn` defaults to off: a crash is reported, never
    // reloaded. Give a would-be reload time to be scheduled before checking.
    std::thread::sleep(std::time::Duration::from_secs(2));
    let stdout_content = std::fs::read_to_string(&output_path).unwrap_or_default();
    assert!(
        !stdout_content.contains("crashed; reloading"),
        "composable_respawn is off by default, yet a reload was scheduled"
    );
}

// ---- Composable crash respawn (`composable_respawn`) ----

/// One line per successful load, whichever way state events are consumed:
/// the runner logs `State event: …` without the web UI, the forwarder
/// `Updated FQN map: …` with it.
const LOADED: &[&str] = &["State event: LoadSucceeded", "Updated FQN map:"];

/// One isolated-container run whose composables are killed on demand.
struct CrashRun {
    _proc: ManagedProcess,
    _tmp: tempfile::TempDir,
    stdout: std::path::PathBuf,
    container_pid: u32,
}

impl CrashRun {
    fn start(launch: &str, container: &str, args: &[&str], config: Option<&str>) -> Self {
        let env = fixtures::install_env();
        let tmp = tempfile::TempDir::new().expect("tempdir");
        let work_dir = tmp.path();
        let stdout = work_dir.join("stdout.log");
        let stdout_file = std::fs::File::create(&stdout).expect("create stdout log");
        let stderr_file = std::fs::File::create(work_dir.join("stderr.log")).expect("stderr");

        let mut cmd = fixtures::play_launch_cmd(&env);
        cmd.current_dir(work_dir);
        cmd.args(["launch", "--disable-monitoring", "--disable-diagnostics"]);
        // Composable crash handling is per process: isolated only, and no
        // longer the default.
        if !args.contains(&"--container-mode") {
            cmd.args(["--container-mode", "isolated"]);
        }
        if !args.contains(&"--web-addr") {
            cmd.arg("--disable-web-ui");
        }
        cmd.args(args);
        if let Some(config) = config {
            let path = work_dir.join("respawn.yaml");
            std::fs::write(&path, config).expect("write config");
            cmd.args(["--config", path.to_str().unwrap()]);
        }
        cmd.arg(launch);
        cmd.stdout(Stdio::from(stdout_file));
        cmd.stderr(Stdio::from(stderr_file));
        cmd.env("RUST_LOG", "play_launch=debug");

        let proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
        let loaded = wait_for_pattern(&stdout, LOADED, 2, Duration::from_secs(60));
        assert!(loaded >= 2, "expected 2 composables loaded, found {loaded}");
        let container_pid = find_container_pid(container, proc.id(), Duration::from_secs(10))
            .expect("container process");
        Self {
            _proc: proc,
            _tmp: tmp,
            stdout,
            container_pid,
        }
    }

    fn count(&self, patterns: &[&str]) -> usize {
        std::fs::read_to_string(&self.stdout)
            .unwrap_or_default()
            .lines()
            .filter(|l| patterns.iter().any(|p| l.contains(p)))
            .count()
    }

    fn wait_for(&self, patterns: &[&str], count: usize, timeout: Duration) -> bool {
        wait_for_pattern(&self.stdout, patterns, count, timeout) >= count
    }

    /// The composable child processes, once there are `n` of them.
    fn children(&self, n: usize) -> Vec<u32> {
        let children = wait_for_children(self.container_pid, n, Duration::from_secs(15));
        assert!(
            children.len() >= n,
            "expected {n} composable processes, found {children:?}"
        );
        children
    }

    fn tail(&self) -> String {
        let out = std::fs::read_to_string(&self.stdout).unwrap_or_default();
        out[out.len().saturating_sub(4000)..].to_string()
    }
}

fn kill(pid: u32) {
    unsafe {
        libc::kill(pid as i32, libc::SIGKILL);
    }
}

fn http_get_json(port: u16, path: &str) -> serde_json::Value {
    let out = std::process::Command::new("curl")
        .args(["-s", &format!("http://127.0.0.1:{port}{path}")])
        .output()
        .expect("run curl");
    serde_json::from_slice(&out.stdout).unwrap_or(serde_json::Value::Null)
}

/// `--composable-respawn on-crash`: a killed composable is reloaded into the
/// same container through the manual-load path, its restart is counted in
/// `/api/nodes`, and health stops counting it failed once it is back.
#[test]
fn test_crashed_composable_is_reloaded() {
    let port = 18094_u16;
    let addr = format!("127.0.0.1:{port}");
    let run = CrashRun::start(
        &isolated_launch_file(),
        "event_container",
        &["--composable-respawn", "on-crash", "--web-addr", &addr],
        None,
    );
    let victim = run.children(2)[0];
    kill(victim);

    assert!(
        run.wait_for(&["crashed; reloading in"], 1, Duration::from_secs(15)),
        "no reload scheduled:\n{}",
        run.tail()
    );
    assert!(
        run.wait_for(LOADED, 3, Duration::from_secs(60)),
        "the crashed composable was not loaded again:\n{}",
        run.tail()
    );
    let children = run.children(2);
    assert!(
        !children.contains(&victim),
        "the killed process is still listed: {children:?}"
    );

    let nodes = http_get_json(port, "/api/nodes");
    let counts: Vec<u64> = nodes
        .as_array()
        .expect("/api/nodes is an array")
        .iter()
        .filter(|n| n["node_type"] == "composable_node")
        .map(|n| {
            n["restart_count"]
                .as_u64()
                .expect("restart_count on a composable")
        })
        .collect();
    let mut sorted = counts.clone();
    sorted.sort();
    assert_eq!(sorted, vec![0, 1], "restart counts: {counts:?}");

    let health = http_get_json(port, "/api/health");
    assert_eq!(
        health["composable_failed"], 0,
        "reloaded composable still counted failed: {health}"
    );
}

/// A reload keeps the crashed process's log (#181): the isolated container
/// opens a composable's `out`/`err` with `O_TRUNC` at each fork, so the
/// previous process's files are renamed to `out.1`/`err.1` before the load
/// is sent again, and the plain names hold the new process's output.
#[test]
fn test_a_reload_keeps_the_crashed_process_log() {
    let run = CrashRun::start(
        &isolated_launch_file(),
        "event_container",
        &["--composable-respawn", "on-crash"],
        None,
    );
    let dir = run
        .stdout
        .parent()
        .unwrap()
        .join("play_log/latest/load_node/talker");
    // The talker logs a line a second; wait for one, and keep what the
    // process wrote before it dies.
    let read = |name: &str| std::fs::read_to_string(dir.join(name)).unwrap_or_default();
    let deadline = std::time::Instant::now() + Duration::from_secs(15);
    let mut before = String::new();
    while std::time::Instant::now() < deadline {
        before = read("out") + &read("err");
        if before.contains("Publishing") {
            break;
        }
        std::thread::sleep(Duration::from_millis(200));
    }
    assert!(
        before.contains("Publishing"),
        "the talker wrote nothing into {}",
        dir.display()
    );

    // The talker is the child whose log is this directory's: abort the one
    // whose command line names it.
    let victim = run
        .children(2)
        .into_iter()
        .find(|pid| {
            std::fs::read(format!("/proc/{pid}/cmdline"))
                .is_ok_and(|c| String::from_utf8_lossy(&c).contains("Talker"))
        })
        .expect("the talker's process");
    unsafe {
        libc::kill(victim as i32, libc::SIGABRT);
    }
    assert!(
        run.wait_for(LOADED, 3, Duration::from_secs(60)),
        "the crashed composable was not loaded again:\n{}",
        run.tail()
    );
    let deadline = std::time::Instant::now() + Duration::from_secs(15);
    while std::time::Instant::now() < deadline
        && !(read("out") + &read("err")).contains("Publishing")
    {
        std::thread::sleep(Duration::from_millis(200));
    }

    let kept = read("out.1") + &read("err.1");
    assert!(
        kept.starts_with(&before),
        "out.1/err.1 do not hold the crashed process's log.\nbefore the crash:\n{before}\n\
         kept:\n{kept}"
    );
    let now = read("out") + &read("err");
    assert!(
        now.contains("Publishing") && !now.starts_with(&before),
        "the plain names do not hold the new process's output:\n{now}"
    );
}

/// The crash-loop bound: with `composable_respawn_max_restarts: 1`, a second
/// crash inside the window leaves the composable Failed and says so, while
/// its sibling's first crash is still reloaded.
#[test]
fn test_crash_loop_gives_up() {
    let run = CrashRun::start(
        &isolated_launch_file(),
        "event_container",
        &[],
        Some(
            "composable_node_loading:\n  composable_respawn: on-crash\n  \
             composable_respawn_max_restarts: 1\n",
        ),
    );
    kill(run.children(2)[0]);
    assert!(
        run.wait_for(LOADED, 3, Duration::from_secs(60)),
        "first crash was not reloaded:\n{}",
        run.tail()
    );

    // Second crash for the first composable, first for its sibling.
    for pid in run.children(2) {
        kill(pid);
    }
    assert!(
        run.wait_for(&["giving up"], 1, Duration::from_secs(15)),
        "crash loop was not bounded:\n{}",
        run.tail()
    );
    assert!(
        run.wait_for(LOADED, 4, Duration::from_secs(60)),
        "the sibling's first crash was not reloaded:\n{}",
        run.tail()
    );
    std::thread::sleep(Duration::from_secs(3));
    assert_eq!(
        run.count(&["crashed; reloading in"]),
        2,
        "exactly two reloads (one per composable's first crash):\n{}",
        run.tail()
    );
    assert_eq!(run.count(LOADED), 4);
}

/// `inherit` takes the launch file's word: a `respawn="true"` container's
/// composables are reloaded after its `respawn_delay`...
#[test]
fn test_inherit_follows_a_respawning_container() {
    let launch = fixtures::test_workspace_path("container_events")
        .join("launch/isolated_crash_respawn.launch.xml");
    let run = CrashRun::start(
        launch.to_str().unwrap(),
        "respawn_container",
        &["--composable-respawn", "inherit"],
        None,
    );
    kill(run.children(2)[0]);
    assert!(
        run.wait_for(&["crashed; reloading in 0.5s"], 1, Duration::from_secs(15)),
        "the container's respawn_delay was not inherited:\n{}",
        run.tail()
    );
    assert!(
        run.wait_for(LOADED, 3, Duration::from_secs(60)),
        "not reloaded:\n{}",
        run.tail()
    );
}

/// ...and a container without `respawn` keeps its composables Failed.
#[test]
fn test_inherit_leaves_a_non_respawning_container_alone() {
    let run = CrashRun::start(
        &isolated_launch_file(),
        "event_container",
        &["--composable-respawn", "inherit"],
        None,
    );
    kill(run.children(2)[0]);
    assert!(
        run.wait_for(&["is not reloaded"], 1, Duration::from_secs(15)),
        "expected the inherit refusal:\n{}",
        run.tail()
    );
    std::thread::sleep(Duration::from_secs(3));
    assert_eq!(run.count(LOADED), 2);
}

// ---- Data delivery tests ----

/// Search all `err` files under `play_log/node/` for a pattern.
/// Returns the matching content on success.
fn wait_for_container_log(
    play_log_dir: &std::path::Path,
    pattern: &str,
    timeout: Duration,
) -> Option<String> {
    let start = std::time::Instant::now();
    while start.elapsed() < timeout {
        std::thread::sleep(Duration::from_secs(1));
        // Scan both node/ (containers) and load_node/ (per-composable-node logs in isolated mode)
        for subdir in ["node", "load_node"] {
            let dir = play_log_dir.join(subdir);
            if let Ok(entries) = std::fs::read_dir(&dir) {
                for entry in entries.flatten() {
                    for filename in ["err", "out"] {
                        let log_file = entry.path().join(filename);
                        if let Ok(content) = std::fs::read_to_string(&log_file)
                            && content.contains(pattern)
                        {
                            return Some(content);
                        }
                    }
                }
            }
        }
    }
    None
}

/// Test that composable nodes can exchange data via DDS pub/sub in isolated mode.
///
/// Talker publishes "Hello World: N" every 1s to /chatter.
/// Listener subscribes to /chatter and logs "I heard: [Hello World: N]".
/// If "I heard:" appears in the container's log, data delivery works.
#[test]
fn test_isolated_data_delivery() {
    let env = fixtures::install_env();
    let launch = isolated_launch_file();

    // Kept under tmp/test-failures/ when the test fails (#356).
    let work = fixtures::WorkDir::new("container_events-isolated_data_delivery");
    let work_dir = work.path();
    let output_path = work_dir.join("stdout.log");
    let stderr_path = work_dir.join("stderr.log");
    let output_file = std::fs::File::create(&output_path).expect("failed to create output file");
    let stderr_file = std::fs::File::create(&stderr_path).expect("failed to create stderr file");

    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work_dir);
    cmd.args([
        "launch",
        // Composable crash handling is per process: isolated only.
        "--container-mode",
        "isolated",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        &launch,
    ]);
    cmd.stdout(Stdio::from(output_file));
    cmd.stderr(Stdio::from(stderr_file));
    cmd.env("RUST_LOG", "play_launch=debug");

    let _proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    // Wait for both composable nodes to be loaded
    let loaded = wait_for_pattern(
        &output_path,
        &["ComponentEvent LOADED", "LoadSucceeded"],
        2,
        Duration::from_secs(60),
    );
    assert!(loaded >= 2, "Expected 2 LOADED events, found {loaded}");

    // Wait for data delivery: Talker publishes every 1s, Listener logs "I heard:"
    let play_log = work_dir.join("play_log/latest");
    let result = wait_for_container_log(&play_log, "I heard:", Duration::from_secs(15));

    // Collect diagnostics on failure
    if result.is_none() {
        // Whether the talker and the listener ever matched (#356).
        fixtures::record_discovery(work_dir, &cmd, &["/chatter"]);
        eprintln!("--- Log files ---");
        for subdir in ["node", "load_node"] {
            let dir = play_log.join(subdir);
            if let Ok(entries) = std::fs::read_dir(&dir) {
                for entry in entries.flatten() {
                    for filename in ["err", "out"] {
                        let log_file = entry.path().join(filename);
                        if let Ok(content) = std::fs::read_to_string(&log_file) {
                            eprintln!("--- {} ({} bytes) ---", log_file.display(), content.len());
                            let snippet_start = content.len().saturating_sub(2000);
                            eprintln!("{}", &content[snippet_start..]);
                        }
                    }
                }
            }
        }
        let stdout = std::fs::read_to_string(&output_path).unwrap_or_default();
        let stderr = std::fs::read_to_string(&stderr_path).unwrap_or_default();
        eprintln!("--- play_launch stdout (last 1000) ---");
        let s = stdout.len().saturating_sub(1000);
        eprintln!("{}", &stdout[s..]);
        eprintln!("--- play_launch stderr (last 1000) ---");
        let s = stderr.len().saturating_sub(1000);
        eprintln!("{}", &stderr[s..]);
    }

    assert!(
        result.is_some(),
        "Listener did not receive any messages from Talker in isolated mode.\n\
         Expected 'I heard:' in container log within 15s of nodes being loaded.\n\
         This indicates DDS pub/sub data delivery is broken between fork+exec isolated children."
    );
}

/// Test that an external process can receive data from an isolated container.
///
/// This tests cross-process DDS communication: Talker inside a fork+exec isolated
/// child publishes to /chatter, and `ros2 topic echo` running as a separate
/// process subscribes. If this fails, DDS discovery/transport across process
/// boundaries is broken for isolated containers.
#[test]
fn test_isolated_external_subscriber() {
    let env = fixtures::install_env();
    let launch = isolated_launch_file();

    // The external subscriber has to join the SAME domain as the container, so
    // this test cannot let `play_launch_cmd` pick one silently — but it does
    // not need a *constant* either. Issue 0014: this was pinned to "199", so a
    // `ros2-daemon` left on domain 199 by any earlier run made the test fail
    // and blame DDS cross-process isolation. Same allocator as every other
    // test, just captured so it can be handed to `ros2` below.
    let domain_id = fixtures::next_domain_id().to_string();
    let domain_id = domain_id.as_str();

    let work_tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let work_dir = work_tmp.path();
    let output_path = work_dir.join("stdout.log");
    let stderr_path = work_dir.join("stderr.log");
    let output_file = std::fs::File::create(&output_path).expect("failed to create output file");
    let stderr_file = std::fs::File::create(&stderr_path).expect("failed to create stderr file");

    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work_dir);
    cmd.args([
        "launch",
        // Composable crash handling is per process: isolated only.
        "--container-mode",
        "isolated",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        &launch,
    ]);
    cmd.stdout(Stdio::from(output_file));
    cmd.stderr(Stdio::from(stderr_file));
    cmd.env("RUST_LOG", "play_launch=debug");
    cmd.env("ROS_DOMAIN_ID", domain_id); // Override auto-generated domain

    let _proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    // Wait for both composable nodes to be loaded
    let loaded = wait_for_pattern(
        &output_path,
        &["ComponentEvent LOADED", "LoadSucceeded"],
        2,
        Duration::from_secs(60),
    );
    assert!(loaded >= 2, "Expected 2 LOADED events, found {loaded}");

    // Give DDS a moment to complete discovery
    std::thread::sleep(Duration::from_secs(2));

    // Run `ros2 topic echo` as an external subscriber with the same domain ID
    // and FastDDS profile (UDP-only, no SHM)
    let fastdds_profile = fixtures::repo_root().join("tests/fixtures/fastdds_no_shm.xml");

    // `--no-daemon` keeps the ros2 CLI from consulting (or spawning) a
    // long-lived daemon for this domain. With a per-invocation domain the
    // daemon is unlikely to exist, but a daemon is exactly what turned issue
    // 0014 into a phantom DDS failure, so this removes the vector rather than
    // relying on the domain being fresh.
    //
    // stderr is CAPTURED, not discarded. It used to be `2>/dev/null` on both
    // calls, which kept the success path quiet at the cost of making the
    // failure path undiagnosable: the block below printed three empty
    // sections while the assertion named a cause nothing had checked.
    let run_ros2 = |args: &str| -> std::process::Output {
        let mut c = std::process::Command::new("bash");
        c.env_clear();
        c.envs(&env);
        c.env("ROS_DOMAIN_ID", domain_id);
        if fastdds_profile.is_file() {
            c.env("FASTRTPS_DEFAULT_PROFILES_FILE", &fastdds_profile);
        }
        c.arg("-c").arg(args);
        c.output().expect("failed to run ros2")
    };

    // Under the suite's load the CLI's own start and its discovery can use up
    // one 15 s attempt before the talker's next 1 Hz message, with the topic
    // already listed (`timeout` exited 124 with no output). Try again until
    // a message arrives or 45 s pass.
    let deadline = std::time::Instant::now() + Duration::from_secs(45);
    let echo_output = loop {
        let out =
            run_ros2("timeout 15 ros2 topic echo /chatter std_msgs/msg/String --once --no-daemon");
        if String::from_utf8_lossy(&out.stdout).contains("Hello World")
            || std::time::Instant::now() > deadline
        {
            break out;
        }
    };
    let echo_stdout = String::from_utf8_lossy(&echo_output.stdout);
    let echo_stderr = String::from_utf8_lossy(&echo_output.stderr);

    let mut diagnosis = String::new();
    if !echo_stdout.contains("Hello World") {
        let list_output = run_ros2("ros2 topic list --no-daemon");
        diagnosis = format!(
            "  domain: {domain_id}\n\
               ros2 topic echo exit: {:?}\n\
               ros2 topic echo stdout: {:?}\n\
               ros2 topic echo stderr: {:?}\n\
               ros2 topic list stdout: {:?}\n\
               ros2 topic list stderr: {:?}",
            echo_output.status,
            echo_stdout.trim(),
            echo_stderr.trim(),
            String::from_utf8_lossy(&list_output.stdout).trim(),
            String::from_utf8_lossy(&list_output.stderr).trim(),
        );
        eprintln!("--- external subscriber diagnostics ---\n{diagnosis}");
    }

    // States what was observed and lets the reader conclude. The old message
    // asserted "DDS cross-process communication is broken", which was wrong
    // every time issue 0014 fired -- the ros2 CLI was failing before any DDS
    // traffic was attempted, and a confident wrong cause costs more than no
    // cause at all.
    assert!(
        echo_stdout.contains("Hello World"),
        "External subscriber saw no 'Hello World' on /chatter from the isolated \
         container.\n{diagnosis}\n\
         If `ros2 topic list` is also empty or `ros2` exited non-zero, the CLI \
         itself failed and this says nothing about DDS. If the topic is listed \
         but no data arrives, cross-process delivery for fork+exec isolated \
         children is the likely cause."
    );
}

/// Test that composable nodes can exchange data in observable (non-isolated) mode.
/// This serves as a baseline — if this passes but isolated fails, the issue is
/// specific to fork+exec isolated isolation.
#[test]
fn test_observable_data_delivery() {
    let env = fixtures::install_env();
    let launch = launch_file(); // Non-isolated (observable mode)

    let work_tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let work_dir = work_tmp.path();
    let output_path = work_dir.join("stdout.log");
    let stderr_path = work_dir.join("stderr.log");
    let output_file = std::fs::File::create(&output_path).expect("failed to create output file");
    let stderr_file = std::fs::File::create(&stderr_path).expect("failed to create stderr file");

    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work_dir);
    cmd.args([
        "launch",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        "--container-mode",
        "observable",
        &launch,
    ]);
    cmd.stdout(Stdio::from(output_file));
    cmd.stderr(Stdio::from(stderr_file));
    cmd.env("RUST_LOG", "play_launch=debug");

    let _proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    // Wait for both composable nodes to be loaded
    let loaded = wait_for_pattern(
        &output_path,
        &["ComponentEvent LOADED", "LoadSucceeded"],
        2,
        Duration::from_secs(60),
    );
    assert!(loaded >= 2, "Expected 2 LOADED events, found {loaded}");

    // Wait for data delivery — in observable mode logs go to the container's stderr
    let play_log = work_dir.join("play_log/latest");
    let result = wait_for_container_log(&play_log, "I heard:", Duration::from_secs(15));

    assert!(
        result.is_some(),
        "Listener did not receive messages from Talker in observable mode.\n\
         Expected 'I heard:' in container log. This is the baseline test — \n\
         if this fails, the issue is not specific to fork+exec isolated isolation."
    );
}

/// `--composable-respawn` can only act under `isolated`, where a composable is
/// a process of its own. Under the default `observable` a composable crash
/// ends its container, so the flag would silently do nothing; it warns
/// instead, naming the mode and what recovers.
#[test]
fn composable_respawn_warns_when_the_mode_cannot_honour_it() {
    let env = fixtures::install_env();
    let work_tmp = tempfile::TempDir::new().expect("tempdir");
    let work_dir = work_tmp.path();
    let stdout = work_dir.join("stdout.log");
    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work_dir)
        .args([
            "launch",
            "--disable-web-ui",
            "--disable-monitoring",
            "--disable-diagnostics",
            "--composable-respawn",
            "on-crash",
            &launch_file(),
        ])
        .stdout(Stdio::from(std::fs::File::create(&stdout).unwrap()))
        .stderr(Stdio::from(
            std::fs::File::create(work_dir.join("stderr.log")).unwrap(),
        ));
    let _proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");

    let found = wait_for_pattern(
        &stdout,
        &["has no effect under --container-mode observable"],
        1,
        Duration::from_secs(30),
    );
    let out = std::fs::read_to_string(&stdout).unwrap_or_default();
    assert_eq!(found, 1, "expected the composable-respawn warning:\n{out}");
}
