//! Smoke tests for Phase 36 runtime enforcement.
//!
//! Spawns a real ROS 2 launch under `play_launch` with a `--contracts`
//! overlay tree and `--enforce-rules=warn`, then verifies that the
//! RuleEngine wrote `runtime_violations.jsonl` and that the expected rule
//! fired. No test writes a `--config` file to switch interception on: the
//! enforcement mode implies it (issue #0031), which is itself under test.

use play_launch_tests::{fixtures, process::ManagedProcess};
use std::{
    path::{Path, PathBuf},
    process::{Command, Stdio},
    time::Duration,
};

fn play_launch_cmd_with_cargo(env: &std::collections::HashMap<String, String>) -> Command {
    let mut cmd = Command::new(fixtures::play_launch_bin());
    cmd.env_clear();
    cmd.envs(env);
    // Claimed like every other suite's (`fixtures::next_domain_id`): a bare
    // `pid % 200 + 30` put this suite's nodes on other tests' domains.
    cmd.env("ROS_DOMAIN_ID", fixtures::next_domain_id().to_string());
    let fastdds_profile = fixtures::repo_root().join("tests/fixtures/fastdds_no_shm.xml");
    if fastdds_profile.is_file() {
        cmd.env("FASTRTPS_DEFAULT_PROFILES_FILE", &fastdds_profile);
    }
    cmd
}

fn interception_so_path() -> PathBuf {
    let release = fixtures::repo_root()
        .join("src/play_launch_interception/target/release/libplay_launch_interception.so");
    if release.is_file() {
        return release;
    }
    let debug = fixtures::repo_root()
        .join("src/play_launch_interception/target/debug/libplay_launch_interception.so");
    if debug.is_file() {
        return debug;
    }
    panic!(
        "libplay_launch_interception.so not found. Run `just build-interception` first.\n\
         Searched:\n  {}\n  {}",
        release.display(),
        debug.display()
    );
}

fn wait_for_file(path: &Path, timeout: Duration) -> bool {
    let start = std::time::Instant::now();
    while start.elapsed() < timeout {
        if path.is_file() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(200));
    }
    false
}

/// Write an overlay contract tree at
/// `<work>/contracts/_/launch/pure_nodes.contract.yaml` matching
/// `tests/fixtures/simple_test/launch/pure_nodes.launch.xml` (raw path
/// launches resolve to pkg = `_`). `topics_block` is appended verbatim
/// if non-empty — lets each test shape the manifest to provoke a
/// different rule violation.
fn make_overlay_contracts(work_dir: &Path, topics_block: &str) -> PathBuf {
    let overlay_root = work_dir.join("contracts");
    let launch_dir = overlay_root.join("_/launch");
    std::fs::create_dir_all(&launch_dir).expect("create overlay launch dir");

    let nodes_block = r#"
nodes:
  talker:
    pub:
      chatter: {}
  listener:
    sub:
      chatter: {}
"#;
    let content = format!("version: 1\n{nodes_block}{topics_block}");
    std::fs::write(launch_dir.join("pure_nodes.contract.yaml"), content).expect("write contract");
    overlay_root
}

/// A `play_launch launch` of the simple_test fixture with an overlay
/// contract tree and `--enforce-rules <enforce>`, still running. The
/// supervisor's stdout and stderr go to `stdout.log` / `stderr.log`
/// under the work dir (a pipe nobody drains would stall the child).
struct StrictRun {
    work_dir: tempfile::TempDir,
    proc: ManagedProcess,
}

impl StrictRun {
    fn play_log(&self) -> PathBuf {
        self.work_dir.path().join("play_log/latest")
    }
    /// stdout then stderr: the tracing lines go to stdout, a `main` error
    /// to stderr.
    fn output(&self) -> String {
        format!(
            "{}{}",
            std::fs::read_to_string(self.work_dir.path().join("stdout.log")).unwrap_or_default(),
            std::fs::read_to_string(self.work_dir.path().join("stderr.log")).unwrap_or_default()
        )
    }
}

/// Spawn `play_launch launch` on `pure_nodes.launch.xml` with an overlay
/// contract tree and `--enforce-rules <enforce>`, and hand the running
/// process back. No --config file: since issue #0031 the mode itself
/// switches interception on.
fn spawn_with_manifest(overlay_root: &Path, enforce: &str, extra_args: &[&str]) -> StrictRun {
    let mut args = vec!["--enforce-rules", enforce];
    args.extend_from_slice(extra_args);
    spawn_launch(overlay_root, None, &args)
}

/// Spawn `play_launch launch` on `pure_nodes.launch.xml` with an overlay
/// contract tree. `config_yaml`, if given, is written to a file and passed
/// as `--config`; `args` follow the fixed flags.
fn spawn_launch(overlay_root: &Path, config_yaml: Option<&str>, args: &[&str]) -> StrictRun {
    spawn_launch_file(
        overlay_root,
        config_yaml,
        args,
        "pure_nodes.launch.xml",
        "stock",
    )
}

/// As [`spawn_launch`], for another launch file of the simple_test fixture
/// and a container mode.
fn spawn_launch_file(
    overlay_root: &Path,
    config_yaml: Option<&str>,
    args: &[&str],
    launch_file: &str,
    container_mode: &str,
) -> StrictRun {
    spawn_launch_file_with(
        overlay_root,
        config_yaml,
        args,
        launch_file,
        &[],
        container_mode,
    )
}

/// As [`spawn_launch_file`], with launch arguments (`name:=value`) after the
/// launch file.
fn spawn_launch_file_with(
    overlay_root: &Path,
    config_yaml: Option<&str>,
    args: &[&str],
    launch_file: &str,
    launch_args: &[&str],
    container_mode: &str,
) -> StrictRun {
    let env = fixtures::install_env();
    let work_dir = tempfile::TempDir::new().expect("tempdir");
    let so_path = interception_so_path();

    let mut cmd = play_launch_cmd_with_cargo(&env);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        "--container-mode",
        container_mode,
        "--contracts",
        overlay_root.to_str().unwrap(),
    ]);
    if let Some(yaml) = config_yaml {
        let config_path = work_dir.path().join("config.yaml");
        std::fs::write(
            &config_path,
            format!("{yaml}  frontier: true\n  stats: true\n  ring_capacity: 4096\n"),
        )
        .expect("write config");
        cmd.arg("--config").arg(&config_path);
    }
    for a in args {
        cmd.arg(a);
    }
    // Use the simple_test fixture launch — pure_nodes.launch.xml runs
    // two demo_nodes_cpp nodes under namespace /pure_test.
    let launch = fixtures::test_workspace_path("simple_test")
        .join("launch")
        .join(launch_file);
    cmd.arg(launch.to_str().unwrap());
    cmd.args(launch_args);
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", &so_path);
    cmd.env("RUST_LOG", "play_launch=warn");
    cmd.stdout(Stdio::from(
        std::fs::File::create(work_dir.path().join("stdout.log")).expect("stdout file"),
    ));
    cmd.stderr(Stdio::from(
        std::fs::File::create(work_dir.path().join("stderr.log")).expect("stderr file"),
    ));

    let proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    StrictRun { work_dir, proc }
}

/// Spawn as `spawn_with_manifest`, wait for both nodes, run for
/// `duration`, then SIGTERM.
fn run_with_manifest(
    overlay_root: &Path,
    enforce: &str,
    extra_args: &[&str],
    duration: Duration,
) -> tempfile::TempDir {
    let run = spawn_with_manifest(overlay_root, enforce, extra_args);
    fixtures::wait_for_processes(&run.play_log(), 2, Duration::from_secs(15));
    std::thread::sleep(duration);
    let StrictRun { work_dir, proc } = run;
    drop(proc);
    // Give the listener task time to flush jsonl + interception summaries.
    std::thread::sleep(Duration::from_millis(800));
    work_dir
}

/// The pids the run's node actors wrote under `play_log/latest/node/*/pid`.
fn node_pids(play_log: &Path) -> Vec<u32> {
    let Ok(entries) = std::fs::read_dir(play_log.join("node")) else {
        return Vec::new();
    };
    entries
        .flatten()
        .filter_map(|e| std::fs::read_to_string(e.path().join("pid")).ok())
        .filter_map(|s| s.trim().parse::<u32>().ok())
        .collect()
}

/// Is `pid` a live (non-zombie) process on this host?
fn pid_is_alive(pid: u32) -> bool {
    match std::fs::read_to_string(format!("/proc/{pid}/stat")) {
        Ok(stat) => {
            // "<pid> (<comm>) <state> ..." -- comm may contain spaces, so
            // take the state from after the closing paren.
            stat.rsplit(')')
                .next()
                .and_then(|rest| rest.split_whitespace().next())
                .map(|state| state != "Z" && state != "X")
                .unwrap_or(false)
        }
        Err(_) => false,
    }
}

/// The overlay contract that any run of the fixture violates: the
/// demo_nodes_cpp talker publishes at 1 Hz and the contract demands 1000.
fn write_rate_1000_contract(work_dir: &Path) -> PathBuf {
    let overlay_root = work_dir.join("contracts");
    let launch_dir = overlay_root.join("_/launch");
    std::fs::create_dir_all(&launch_dir).expect("create overlay launch dir");
    std::fs::write(
        launch_dir.join("pure_nodes.contract.yaml"),
        r#"version: 1
nodes:
  talker:
    pub:
      chatter:
        min_rate: 1000Hz
    paths:
      tick:
        trigger: { timer: { rate: 1Hz } }
        output: [chatter]
  listener:
    sub:
      chatter: {}
topics:
  /pure_test/chatter:
    type: std_msgs/msg/String
    pub: [talker/chatter]
    sub: [listener/chatter]
"#,
    )
    .expect("write contract");
    write_talker_jitter(&launch_dir);
    overlay_root
}

/// The talker timer's release jitter, a fact of this target, in the overlay
/// platform file beside the contract (rlm v0.3.37, register K12). The
/// run-time `min_rate` gap bound needs it as its tolerance (K9); without it
/// the bound is unverified and nothing fires. `manual` with no overrides
/// derives no schedule, so the run is otherwise unchanged.
fn write_talker_jitter(launch_dir: &Path) {
    std::fs::write(
        launch_dir.join("pure_nodes.system.posix.yaml"),
        "target: posix\npriority_assignment: manual\nmeasured:\n  timers:\n    talker/tick: { jitter: 5ms }\n",
    )
    .expect("write platform file");
}

/// Read every line of `runtime_violations.jsonl` as a `serde_json::Value`.
fn read_violations(path: &Path) -> Vec<serde_json::Value> {
    let text = std::fs::read_to_string(path).expect("read violations jsonl");
    text.lines()
        .filter(|l| !l.trim().is_empty())
        .map(|l| serde_json::from_str::<serde_json::Value>(l).expect("invalid jsonl line"))
        .collect()
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

/// Manifest declares `/pure_test/chatter` with the WRONG msg type
/// (Int32 vs the actual String). Phase 36 polish ensures the `.so`
/// expands bare `chatter` to `/pure_test/chatter` via `rcl_node_*`
/// accessors before hashing, so the consumer-side FQN matching ties
/// the runtime type-hash to the manifest decl and fires
/// `consistency-runtime`.
#[test]
fn consistency_runtime_fires_when_type_mismatch_real_launch() {
    let env = fixtures::install_env();
    if env.is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }

    let work_dir = tempfile::TempDir::new().expect("tempdir");
    let overlay_root = make_overlay_contracts(
        work_dir.path(),
        r#"topics:
  /pure_test/chatter:
    type: std_msgs/msg/Int32
    pub: [talker/chatter]
    sub: [listener/chatter]
"#,
    );

    let res = run_with_manifest(&overlay_root, "warn", &[], Duration::from_secs(3));
    let viol_path = res.path().join("play_log/latest/runtime_violations.jsonl");
    assert!(
        wait_for_file(&viol_path, Duration::from_secs(3)),
        "runtime_violations.jsonl not written"
    );

    let violations = read_violations(&viol_path);
    assert!(
        violations.iter().any(|v| {
            v["rule_id"].as_str() == Some("consistency-runtime")
                && v["fqn"].as_str() == Some("/pure_test/chatter")
        }),
        "expected consistency-runtime on /pure_test/chatter; got: {violations:?}"
    );
}

/// Manifest declares no `topics:` block at all. Every PublisherInit /
/// SubscriptionInit fires `graph-deviation-runtime`.
#[test]
fn graph_deviation_runtime_fires_for_undeclared_topic() {
    let env = fixtures::install_env();
    if env.is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }

    let work_dir = tempfile::TempDir::new().expect("tempdir");
    // Empty topics block → /chatter not in topic_hash_to_fqn map.
    let overlay_root = make_overlay_contracts(work_dir.path(), "");
    let res = run_with_manifest(&overlay_root, "warn", &[], Duration::from_secs(3));
    let viol_path = res.path().join("play_log/latest/runtime_violations.jsonl");
    assert!(
        wait_for_file(&viol_path, Duration::from_secs(3)),
        "runtime_violations.jsonl not written"
    );
    let violations = read_violations(&viol_path);
    assert!(
        violations
            .iter()
            .any(|v| v["rule_id"].as_str() == Some("graph-deviation-runtime")),
        "expected graph-deviation-runtime; got: {violations:?}"
    );
    // Phase 36 polish: the .so ships TopicNameDeclared chunks so
    // graph-deviation messages now carry the real FQN string instead
    // of falling back to `(unknown hash ...)`.
    assert!(
        violations
            .iter()
            .any(|v| v["rule_id"].as_str() == Some("graph-deviation-runtime")
                && v["fqn"]
                    .as_str()
                    .map(|s| s.starts_with("/"))
                    .unwrap_or(false)),
        "expected at least one graph-deviation FQN to be a real topic path; got: {violations:?}"
    );
}

/// `--enforce-rules=off` short-circuits the RuleEngine — no jsonl
/// should be produced even though the manifest would otherwise trip
/// rules.
#[test]
fn enforce_off_skips_rule_engine() {
    let env = fixtures::install_env();
    if env.is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }

    let work_dir = tempfile::TempDir::new().expect("tempdir");
    let overlay_root = make_overlay_contracts(work_dir.path(), "");
    let res = run_with_manifest(&overlay_root, "off", &[], Duration::from_secs(2));
    let viol_path = res.path().join("play_log/latest/runtime_violations.jsonl");
    assert!(
        !viol_path.exists(),
        "runtime_violations.jsonl should NOT be written with --enforce-rules=off"
    );
}

/// Two rclpy nodes with mismatched reliability QoS trigger DDS
/// `OFFERED_QOS_INCOMPATIBLE` / `REQUESTED_QOS_INCOMPATIBLE` events.
/// The new RuleEngine path turns each into a `qos-match-runtime`
/// violation. The smoke test asserts at least one such violation
/// appears in `runtime_violations.jsonl`.
#[test]
fn qos_match_runtime_fires_on_dds_incompatibility() {
    let env = fixtures::install_env();
    if env.is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }

    let work_dir = tempfile::TempDir::new().expect("tempdir");
    let so_path = interception_so_path();

    // Allow both bare and absolute forms of the topic — the python
    // scripts use the relative name `qos_test`, which rcl expands to
    // `/qos_test` once node namespaces are applied.
    //
    // The node keys are ABSOLUTE. Both nodes are `<executable>`s, whose
    // model key is their command line, so a bare `qos_mismatch_pub` names
    // nothing the launch file declares: `node-identity-unknown` (#0048)
    // is an error and `launch` refuses to emit a model, which is how this
    // test failed from 729d81dd on. An absolute key passes through as the
    // FQN the rclpy node really has.
    let overlay_root = work_dir.path().join("contracts");
    let launch_dir = overlay_root.join("_/launch");
    std::fs::create_dir_all(&launch_dir).expect("create overlay launch dir");
    std::fs::write(
        launch_dir.join("qos_mismatch.contract.yaml"),
        "version: 1\nnodes:\n  /qos_mismatch_pub:\n    pub:\n      qos_test: {}\n  /qos_mismatch_sub:\n    sub:\n      qos_test: {}\ntopics:\n  /qos_test:\n    type: std_msgs/msg/String\n    pub: [/qos_mismatch_pub/qos_test]\n    sub: [/qos_mismatch_sub/qos_test]\n",
    )
    .expect("write contract");

    let mut cmd = play_launch_cmd_with_cargo(&env);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        "--container-mode",
        "stock",
        "--contracts",
        overlay_root.to_str().unwrap(),
        "--enforce-rules",
        "warn",
    ]);
    let launch =
        fixtures::test_workspace_path("simple_test").join("launch/qos_mismatch.launch.xml");
    cmd.arg(launch.to_str().unwrap());
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", &so_path);
    cmd.env("RUST_LOG", "play_launch=warn");
    cmd.stdout(Stdio::piped());
    cmd.stderr(Stdio::piped());

    let proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let play_log = work_dir.path().join("play_log/latest");
    fixtures::wait_for_processes(&play_log, 2, Duration::from_secs(15));
    // The violations file is written line by line while the run goes, so
    // poll it for the DDS violation rather than holding the run a fixed
    // time. The interceptor's own static violation arrives first; DDS's
    // incompatible-QoS event needs discovery, which on a loaded CI shard
    // took longer than the 6 s this test used to wait.
    let viol_path = play_log.join("runtime_violations.jsonl");
    let deadline = std::time::Instant::now() + Duration::from_secs(30);
    let mut violations = Vec::new();
    while std::time::Instant::now() < deadline {
        violations = read_violations_so_far(&viol_path);
        if violations.iter().any(is_dds_qos_violation) {
            break;
        }
        std::thread::sleep(Duration::from_millis(250));
    }
    drop(proc);
    assert!(
        viol_path.is_file(),
        "runtime_violations.jsonl not written at {}",
        viol_path.display()
    );
    assert!(
        violations.iter().any(is_dds_qos_violation),
        "expected DDS qos-match-runtime violation within 30 s; got: {violations:?}"
    );
}

fn is_dds_qos_violation(v: &serde_json::Value) -> bool {
    v["rule_id"].as_str() == Some("qos-match-runtime")
        && v["message"]
            .as_str()
            .is_some_and(|s| s.contains("DDS reported incompatible QoS"))
}

/// The complete lines of a violations file that may still be written to;
/// a line not yet finished is left for the next read.
fn read_violations_so_far(path: &Path) -> Vec<serde_json::Value> {
    let Ok(text) = std::fs::read_to_string(path) else {
        return Vec::new();
    };
    text.lines()
        .filter_map(|l| serde_json::from_str::<serde_json::Value>(l).ok())
        .collect()
}

/// Blocking mode (`--block-unauthorized-endpoints`) writes
/// `expected_graph.txt`. The allowlist parser is exercised by
/// in-process unit tests; here we just confirm the file appears
/// alongside the run.
#[test]
fn block_unauthorized_endpoints_writes_allowlist_file() {
    let env = fixtures::install_env();
    if env.is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }

    let work_dir = tempfile::TempDir::new().expect("tempdir");
    let overlay_root = make_overlay_contracts(
        work_dir.path(),
        r#"topics:
  /pure_test/chatter:
    type: std_msgs/msg/String
    pub: [talker/chatter]
    sub: [listener/chatter]
"#,
    );
    // Use warn + block so a violation file or block log appears.
    let res = run_with_manifest(
        &overlay_root,
        "warn",
        &["--block-unauthorized-endpoints"],
        Duration::from_secs(2),
    );
    let allow_path = res.path().join("play_log/latest/expected_graph.txt");
    assert!(
        allow_path.exists(),
        "expected_graph.txt not written at {}",
        allow_path.display()
    );
    let contents = std::fs::read_to_string(&allow_path).expect("read allowlist");
    assert!(
        contents.contains("/pure_test/chatter"),
        "allowlist missing /pure_test/chatter: {contents}"
    );
}

/// Regression (40.2): with NO contract source resolving anything, blocking
/// enforcement must DISABLE itself (with a warning) rather than write an
/// empty allowlist that would refuse every rcl endpoint in every child.
/// Before the fix, the always-built manifest index made the old
/// `is_some()` gate pass and an empty expected_graph.txt blocked all IPC.
#[test]
fn block_unauthorized_endpoints_disabled_when_no_contracts_resolve() {
    let env = fixtures::install_env();
    if env.is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }

    let work_dir = tempfile::TempDir::new().expect("tempdir");
    let mut cmd = play_launch_cmd_with_cargo(&env);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        "--container-mode",
        "stock",
        // no --contracts; fixture ships no provider sidecar either
        "--block-unauthorized-endpoints",
    ]);
    let launch = fixtures::test_workspace_path("simple_test").join("launch/pure_nodes.launch.xml");
    cmd.arg(launch.to_str().unwrap());
    cmd.env("RUST_LOG", "play_launch=warn");
    let stdout_path = work_dir.path().join("stdout.log");
    let stderr_path = work_dir.path().join("stderr.log");
    cmd.stdout(Stdio::from(
        std::fs::File::create(&stdout_path).expect("stdout file"),
    ));
    cmd.stderr(Stdio::from(
        std::fs::File::create(&stderr_path).expect("stderr file"),
    ));

    let proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let play_log = work_dir.path().join("play_log/latest");
    // Both nodes must come up — proof their rcl endpoints were NOT blocked.
    fixtures::wait_for_processes(&play_log, 2, Duration::from_secs(15));
    std::thread::sleep(Duration::from_secs(2));
    let started = std::fs::read_dir(play_log.join("node"))
        .map(|d| {
            d.flatten()
                .filter(|e| e.path().join("pid").exists())
                .count()
        })
        .unwrap_or(0);
    drop(proc);
    std::thread::sleep(Duration::from_millis(500));

    assert!(
        started >= 2,
        "expected 2 running nodes (endpoints unblocked), found {started}"
    );
    let allow_path = play_log.join("expected_graph.txt");
    assert!(
        !allow_path.exists(),
        "empty allowlist must NOT be written when no contracts resolve"
    );
    let combined = format!(
        "{}{}",
        std::fs::read_to_string(&stdout_path).unwrap_or_default(),
        std::fs::read_to_string(&stderr_path).unwrap_or_default()
    )
    .to_lowercase();
    assert!(
        combined.contains("blocking") && combined.contains("disabled"),
        "expected the blocking-disabled warning in output, got: {combined}"
    );
}

/// The runtime respects a declared rate contract: `demo_nodes_cpp` talker
/// publishes at ~1 Hz; a contract demanding `min_rate_hz: 1000` must make
/// `rate-hierarchy-runtime` fire. (Phase 43: `launch` routes through the
/// SystemModel, so this exercises the model-path rule engine.)
#[test]
fn rate_hierarchy_runtime_fires_when_publisher_too_slow() {
    let env = fixtures::install_env();
    if env.is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }
    let work_dir = tempfile::TempDir::new().expect("tempdir");
    let overlay_root = work_dir.path().join("contracts");
    let launch_dir = overlay_root.join("_/launch");
    std::fs::create_dir_all(&launch_dir).expect("create overlay launch dir");
    std::fs::write(
        launch_dir.join("pure_nodes.contract.yaml"),
        r#"version: 1
nodes:
  talker:
    pub:
      chatter:
        min_rate: 1000Hz
    paths:
      tick:
        trigger: { timer: { rate: 1Hz } }
        output: [chatter]
  listener:
    sub:
      chatter: {}
topics:
  /pure_test/chatter:
    type: std_msgs/msg/String
    pub: [talker/chatter]
    sub: [listener/chatter]
"#,
    )
    .expect("write contract");
    write_talker_jitter(&launch_dir);

    let run_dir = run_with_manifest(&overlay_root, "warn", &[], Duration::from_secs(8));
    let violations_path = run_dir
        .path()
        .join("play_log/latest/runtime_violations.jsonl");
    assert!(
        wait_for_file(&violations_path, Duration::from_secs(10)),
        "runtime_violations.jsonl not written"
    );
    let violations = read_violations(&violations_path);
    assert!(
        violations
            .iter()
            .any(|v| v["rule_id"] == "rate-hierarchy-runtime"),
        "expected rate-hierarchy-runtime (1 Hz talker vs min_rate_hz 1000), got: {violations:?}"
    );
}

/// The converse: a contract the running system SATISFIES must produce no
/// rate/age/consistency violations — the engine respects compliant
/// contracts silently.
#[test]
fn compliant_contract_produces_no_rate_or_type_violations() {
    let env = fixtures::install_env();
    if env.is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }
    let work_dir = tempfile::TempDir::new().expect("tempdir");
    let overlay_root = work_dir.path().join("contracts");
    let launch_dir = overlay_root.join("_/launch");
    std::fs::create_dir_all(&launch_dir).expect("create overlay launch dir");
    std::fs::write(
        launch_dir.join("pure_nodes.contract.yaml"),
        r#"version: 1
nodes:
  talker:
    pub:
      chatter:
        min_rate: 0.1Hz
  listener:
    sub:
      chatter: {}
topics:
  /pure_test/chatter:
    type: std_msgs/msg/String
    pub: [talker/chatter]
    sub: [listener/chatter]
"#,
    )
    .expect("write contract");

    let run_dir = run_with_manifest(&overlay_root, "warn", &[], Duration::from_secs(8));
    let violations_path = run_dir
        .path()
        .join("play_log/latest/runtime_violations.jsonl");
    // File may legitimately not exist (no violations at all).
    let offending: Vec<serde_json::Value> = if violations_path.is_file() {
        read_violations(&violations_path)
            .into_iter()
            .filter(|v| {
                matches!(
                    v["rule_id"].as_str(),
                    Some("rate-hierarchy-runtime")
                        | Some("consistency-runtime")
                        | Some("outage-runtime")
                )
            })
            .collect()
    } else {
        Vec::new()
    };
    assert!(
        offending.is_empty(),
        "compliant contract must not trip rate/type/age rules, got: {offending:?}"
    );
}

/// Issue #0033: `--enforce-rules strict` must END the run on a violation.
/// The supervisor exits non-zero within seconds of the violation and its
/// nodes go with it. Before the fix the strict watcher flipped the
/// run-level watch channel and nothing else, so every actor sat in
/// `child.wait()` on a healthy child, the nodes kept running with their
/// output no longer forwarded, and play_launch lived until an outside
/// SIGINT (a CI job timeout, in practice).
#[test]
fn strict_mode_ends_the_run_non_zero_and_stops_the_nodes() {
    let env = fixtures::install_env();
    if env.is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }
    let work_dir = tempfile::TempDir::new().expect("tempdir");
    let overlay_root = write_rate_1000_contract(work_dir.path());

    let mut run = spawn_with_manifest(&overlay_root, "strict", &[]);
    // The rate rule needs a 0.5 s window and re-checks a slow topic every
    // ~5 s, so the violation lands 5-6 s after the talker's first publish;
    // the budget covers node startup on a loaded host on top of that.
    let status = run.proc.wait_with_timeout(Duration::from_secs(40));
    assert!(
        !status.success(),
        "a strict violation must end the run non-zero, got {status:?}"
    );

    let stderr = run.output();
    assert!(
        stderr.contains("Strict enforcement violated"),
        "the run ended, but not because of the strict watcher; output:\n{stderr}"
    );
    assert!(
        stderr.contains("runtime contract violated"),
        "the exit must name the violation as its cause; output:\n{stderr}"
    );

    // Issue #0032: the run got past the `/rosout` and `/parameter_events`
    // graph-deviation WARNINGS every node raises at startup, and ended on
    // the rate ERROR the contract was written for.
    let violations = read_violations(&run.play_log().join("runtime_violations.jsonl"));
    assert!(
        violations
            .iter()
            .any(|v| v["rule_id"] == "rate-hierarchy-runtime" && v["severity"] == "error"),
        "the strict run must end on the rate error, not a warning; got: {violations:?}"
    );

    // The nodes were signalled, not abandoned: none of the pids the actors
    // recorded is still alive once the supervisor has exited.
    let pids = node_pids(&run.play_log());
    assert!(!pids.is_empty(), "the run recorded no node pids");
    std::thread::sleep(Duration::from_millis(500));
    let survivors: Vec<u32> = pids.into_iter().filter(|&p| pid_is_alive(p)).collect();
    assert!(
        survivors.is_empty(),
        "nodes still running after the strict shutdown: {survivors:?}"
    );
}

/// Issue #0031: the default invocation -- no --config, no --enforce-rules --
/// with a contract beside the launch file must enforce that contract. Before
/// the fix `--enforce-rules warn` (the default) had no event source unless a
/// --config file switched interception on, so this run wrote no
/// `runtime_violations.jsonl` and exited 0 with nothing on the terminal.
#[test]
fn default_invocation_intercepts_once_a_contract_resolves() {
    let env = fixtures::install_env();
    if env.is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }
    let work_dir = tempfile::TempDir::new().expect("tempdir");
    let overlay_root = write_rate_1000_contract(work_dir.path());

    let run = spawn_launch(&overlay_root, None, &[]);
    let play_log = run.play_log();
    fixtures::wait_for_processes(&play_log, 2, Duration::from_secs(15));
    // The rate rule re-checks a slow topic every ~5 s after its first
    // 0.5 s window.
    let viol_path = play_log.join("runtime_violations.jsonl");
    assert!(
        wait_for_file(&viol_path, Duration::from_secs(15)),
        "runtime_violations.jsonl not written: the default run has no event source; stderr:\n{}",
        run.output()
    );
    let deadline = std::time::Instant::now() + Duration::from_secs(10);
    let mut violations = read_violations(&viol_path);
    while std::time::Instant::now() < deadline
        && !violations
            .iter()
            .any(|v| v["rule_id"] == "rate-hierarchy-runtime")
    {
        std::thread::sleep(Duration::from_millis(500));
        violations = read_violations(&viol_path);
    }
    // The decision is logged at info, which the terminal filter of these
    // tests (`play_launch=warn`) hides; the bundle's own log keeps it.
    let bundle_log = std::fs::read_to_string(play_log.join("play_launch.log")).unwrap_or_default();
    drop(run);
    assert!(
        violations
            .iter()
            .any(|v| v["rule_id"] == "rate-hierarchy-runtime"),
        "expected rate-hierarchy-runtime from the default invocation, got: {violations:?}"
    );
    assert!(
        bundle_log.contains("implied by --enforce-rules"),
        "the run must say what switched interception on; play_launch.log:\n{bundle_log}"
    );
}

/// Issue #0031, the other half: a strict run whose --config switches
/// interception OFF cannot measure anything, so it must refuse to start
/// rather than pass green. A warn run says so and continues.
#[test]
fn strict_refuses_to_start_without_an_event_source() {
    let env = fixtures::install_env();
    if env.is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }
    let work_dir = tempfile::TempDir::new().expect("tempdir");
    let overlay_root = write_rate_1000_contract(work_dir.path());

    let mut run = spawn_launch(
        &overlay_root,
        Some("interception:\n  enabled: false\n"),
        &["--enforce-rules", "strict"],
    );
    let status = run.proc.wait_with_timeout(Duration::from_secs(30));
    let stderr = run.output();
    assert!(
        !status.success(),
        "strict with interception off must not run; status {status:?}, stderr:\n{stderr}"
    );
    assert!(
        stderr.contains("no event source"),
        "the refusal must name the missing event source; stderr:\n{stderr}"
    );

    let run = spawn_launch(
        &overlay_root,
        Some("interception:\n  enabled: false\n"),
        &["--enforce-rules", "warn"],
    );
    fixtures::wait_for_processes(&run.play_log(), 2, Duration::from_secs(15));
    let stderr = run.output();
    assert!(
        pid_is_alive(run.proc.id()),
        "a warn run with interception off should still run; stderr:\n{stderr}"
    );
    assert!(
        stderr.contains("no event source"),
        "a warn run with interception off must warn that no rule can fire; stderr:\n{stderr}"
    );
}

/// Issue #0032: a strict run whose only violations are warnings keeps
/// running. With no `topics:` block every endpoint is a
/// `graph-deviation-runtime` WARNING (`/rosout` and `/parameter_events`
/// included), and before the fix the first of them ended the run 57 ms in.
#[test]
fn strict_mode_keeps_running_on_warning_severity_violations() {
    let env = fixtures::install_env();
    if env.is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }
    let work_dir = tempfile::TempDir::new().expect("tempdir");
    let overlay_root = make_overlay_contracts(work_dir.path(), "");

    let run = spawn_with_manifest(&overlay_root, "strict", &[]);
    let play_log = run.play_log();
    fixtures::wait_for_processes(&play_log, 2, Duration::from_secs(15));
    let viol_path = play_log.join("runtime_violations.jsonl");
    assert!(
        wait_for_file(&viol_path, Duration::from_secs(10)),
        "runtime_violations.jsonl not written"
    );
    std::thread::sleep(Duration::from_secs(3));
    let violations = read_violations(&viol_path);
    assert!(
        violations
            .iter()
            .any(|v| v["rule_id"] == "graph-deviation-runtime" && v["severity"] == "warning"),
        "expected graph-deviation warnings; got: {violations:?}"
    );
    // The rcl-internal topics every node creates are not deviations from
    // any launch tree.
    assert!(
        !violations
            .iter()
            .any(|v| v["fqn"] == "/rosout" || v["fqn"] == "/parameter_events"),
        "/rosout and /parameter_events must not be reported; got: {violations:?}"
    );
    let stderr = run.output();
    assert!(
        pid_is_alive(run.proc.id()),
        "warnings alone must not end a strict run; stderr:\n{stderr}"
    );
    assert!(
        !stderr.contains("Strict enforcement violated"),
        "the strict watcher fired on a warning; stderr:\n{stderr}"
    );
    let pids = node_pids(&play_log);
    assert!(
        !pids.is_empty() && pids.iter().all(|&p| pid_is_alive(p)),
        "the nodes must still be running: {pids:?}"
    );
}

/// The gap W1's report surfaced, same class as #0031 one layer down.
///
/// `--enforce-rules strict` now IMPLIES interception, so the config-level
/// precondition check passes — and then `find_interception_so()` returns
/// `None` on an install where the library was never built. That used to log
/// one `warn!`, construct a `RuleEngine` with nothing feeding it, evaluate
/// zero rules and exit 0: a trivially green gate on a broken install, which
/// is the worst shape a gate can have.
///
/// `PLAY_LAUNCH_INTERCEPTION_SO` names a file that does not exist, which is
/// "not found" even where another copy could be: the named one is what was
/// asked for (#125).
#[test]
fn strict_without_the_interception_library_fails_before_spawn() {
    let env = fixtures::install_env();
    if env.is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }

    let work_dir = tempfile::TempDir::new().expect("tempdir");
    let overlay_root = make_overlay_contracts(work_dir.path(), "");
    let missing_so = work_dir.path().join("no_such_interception.so");

    let mut cmd = play_launch_cmd_with_cargo(&env);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        "--container-mode",
        "stock",
        "--contracts",
        overlay_root.to_str().unwrap(),
        "--enforce-rules",
        "strict",
    ]);
    let launch = fixtures::test_workspace_path("simple_test").join("launch/pure_nodes.launch.xml");
    cmd.arg(launch.to_str().unwrap());
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", &missing_so);
    cmd.env("RUST_LOG", "play_launch=warn");
    let stdout_path = work_dir.path().join("stdout.log");
    let stderr_path = work_dir.path().join("stderr.log");
    cmd.stdout(Stdio::from(
        std::fs::File::create(&stdout_path).expect("stdout file"),
    ));
    cmd.stderr(Stdio::from(
        std::fs::File::create(&stderr_path).expect("stderr file"),
    ));

    let mut proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let status = proc.wait_with_timeout(Duration::from_secs(60));
    let combined = format!(
        "{}{}",
        std::fs::read_to_string(&stdout_path).unwrap_or_default(),
        std::fs::read_to_string(&stderr_path).unwrap_or_default()
    );

    assert!(
        !status.success(),
        "strict with no interception library must exit non-zero; got {status:?}\n{combined}"
    );
    assert!(
        combined.contains("has no event source"),
        "the refusal must name the precondition; got:\n{combined}"
    );
    assert!(
        combined.contains("libplay_launch_interception.so"),
        "the refusal must name the missing library, not just the mode; got:\n{combined}"
    );
    assert!(
        combined.contains(missing_so.to_str().unwrap()),
        "the refusal must name the file that was asked for; got:\n{combined}"
    );
    // Decided beside W1's other precondition, ahead of `create_log_dir`, so
    // the run leaves no bundle and no moved `latest` behind — the same
    // guarantee `strict_with_interception_disabled_fails_before_spawn`
    // asserts, and the reason the ruling lives in one function.
    assert!(
        !work_dir.path().join("play_log").exists(),
        "a missing interception library must be refused before any spawn (no play_log bundle)"
    );
}

/// The contract of `intra_process.launch.xml` (#95, #364): the listener's
/// `max_outage`, and a chain from its intra-process input.
fn write_intra_process_contract(launch_dir: &std::path::Path) {
    std::fs::create_dir_all(launch_dir).expect("create overlay launch dir");
    std::fs::write(
        launch_dir.join("intra_process.contract.yaml"),
        "nodes:\n  talker:\n    pub:\n      chatter: {}\n  listener:\n    sub:\n      \
         chatter: { max_outage: 3s }\n    pub:\n      heard: { created: deferred }\n    paths:\n      hear: \
         { trigger: { input: [chatter] }, output: [heard], max_latency: 5ms }\n\
         event_chains:\n  ipc.hear:\n    trigger: { input: [/ipc/chatter] }\n    \
         output: [/ipc/heard]\n    max_latency: 50ms\n\
         topics:\n  /ipc/chatter:\n    type: std_msgs/msg/String\n    \
         pub: [talker/chatter]\n    sub: [listener/chatter]\n  /ipc/heard:\n    \
         type: std_msgs/msg/String\n    pub: [listener/heard]\n",
    )
    .expect("write contract");
}

/// Two composables in one `observable` container with intra-process on
/// (#95): the listener takes every message over rclcpp's intra-process
/// transport, which bypasses rcl. rclcpp's tracepoints bind the
/// subscription (#364 W2), so its deliveries are seen and its `max_outage`
/// judged on them: no outage, and not unverified. It used to be reported as
/// an outage from the subscription's creation (#95), then as unverified. A
/// chain starting at that input carries no stamp, so it is unverified, said
/// once (#364 W1).
#[test]
fn an_intra_process_subscription_is_judged_on_its_deliveries() {
    let work = tempfile::TempDir::new().expect("tempdir");
    let overlay_root = work.path().join("contracts");
    let launch_dir = overlay_root.join("_/launch");
    write_intra_process_contract(&launch_dir);
    let run = spawn_launch_file(
        &overlay_root,
        None,
        &["--enforce-rules", "warn"],
        "intra_process.launch.xml",
        "observable",
    );
    fixtures::wait_for_processes(&run.play_log(), 1, Duration::from_secs(15));
    // The talker publishes once a second: 8 s is past the 3 s bound from
    // the listener's creation, so a monitor blind to the takes reports an
    // outage by then.
    std::thread::sleep(Duration::from_secs(8));
    let StrictRun { work_dir, proc } = run;
    drop(proc);
    std::thread::sleep(Duration::from_millis(800));
    let log = work_dir.path().join("play_log/latest");
    let violations =
        std::fs::read_to_string(log.join("runtime_violations.jsonl")).unwrap_or_default();
    let listener_out = std::fs::read_to_string(log.join("node/ipc_container/out"))
        .unwrap_or_default()
        + &std::fs::read_to_string(log.join("node/ipc_container/err")).unwrap_or_default();
    assert!(
        listener_out.contains("I heard"),
        "the listener never heard the talker, so the run shows nothing: {listener_out}"
    );
    assert!(!violations.contains("outage-runtime"), "{violations}");
    let output = std::fs::read_to_string(log.join("play_launch.log")).unwrap_or_default();
    // #364 W2: rclcpp's tracepoints bound the subscription, so its takes are
    // seen and its bounds judged; it is not unverified.
    assert!(!output.contains("intra-process-unverified"), "{output}");
    let stats =
        std::fs::read_to_string(log.join("interception/endpoint_stats.json")).unwrap_or_default();
    let rows: serde_json::Value = serde_json::from_str(&stats).expect("endpoint_stats.json");
    let listener = rows
        .as_array()
        .into_iter()
        .flatten()
        .find(|r| r["topic"] == "/ipc/chatter" && r["direction"] == "sub")
        .unwrap_or_else(|| panic!("no listener row: {stats}"));
    assert_eq!(listener["intra_process"], true, "{listener}");
    assert!(
        listener["messages"].as_u64().unwrap_or(0) >= 4,
        "{listener}"
    );
    assert!(
        listener["latency"]["samples"].as_u64().unwrap_or(0) >= 4,
        "{listener}"
    );
    // #364 W1: the chain starting at the intra-process input is said to be
    // unverified, naming the input, though no event of it is ever seen.
    assert!(
        output.contains("/ipc.hear': its input /ipc/chatter is delivered over rclcpp's"),
        "{output}"
    );
}

/// `check` says the same before a run (#364): `chain-intra-process` (info)
/// for the chain under `observable`, and nothing under `isolated`, where
/// each composable is its own process.
#[test]
fn check_reports_a_chain_with_an_intra_process_input_by_container_mode() {
    let work = tempfile::TempDir::new().expect("tempdir");
    let overlay_root = work.path().join("contracts");
    write_intra_process_contract(&overlay_root.join("_/launch"));
    let launch = fixtures::test_workspace_path("simple_test")
        .join("launch")
        .join("intra_process.launch.xml");
    let check_with = |mode: &str, config: Option<&str>| {
        let env = fixtures::install_env();
        let mut cmd = play_launch_cmd_with_cargo(&env);
        cmd.current_dir(work.path())
            .args(["check", "--container-mode", mode, "--contracts"])
            .arg(&overlay_root);
        if let Some(config) = config {
            let path = work.path().join("config.yaml");
            std::fs::write(&path, config).expect("config");
            cmd.arg("--config").arg(path);
        }
        let out = cmd.arg(&launch).output().expect("run check");
        String::from_utf8_lossy(&out.stdout).to_string() + &String::from_utf8_lossy(&out.stderr)
    };
    let check = |mode: &str| check_with(mode, None);
    let shared = check("observable");
    assert!(shared.contains("chain-intra-process"), "{shared}");
    assert!(shared.contains("/ipc/chatter"), "{shared}");
    let isolated = check("isolated");
    // The contract was checked (its own warning is there), and the chain
    // was not reported.
    assert!(isolated.contains("dangling-entity"), "{isolated}");
    assert!(!isolated.contains("chain-intra-process"), "{isolated}");
    // #49: `container.isolation` giving the listener a process of its own
    // under `observable` is the same answer: the talker's messages reach it
    // through rcl.
    let policy = check_with(
        "observable",
        Some("container:\n  isolation:\n    isolate: [\"/ipc/listener\"]\n"),
    );
    assert!(policy.contains("dangling-entity"), "{policy}");
    assert!(!policy.contains("chain-intra-process"), "{policy}");
}

/// The same launch under `isolated` (#364): each composable is a process of
/// its own, so the input goes through rcl and the chain is not said to be
/// unverified for intra-process delivery.
#[test]
fn under_isolated_an_intra_process_chain_input_goes_through_rcl() {
    let work = tempfile::TempDir::new().expect("tempdir");
    let overlay_root = work.path().join("contracts");
    write_intra_process_contract(&overlay_root.join("_/launch"));
    let run = spawn_launch_file(
        &overlay_root,
        None,
        &["--enforce-rules", "warn"],
        "intra_process.launch.xml",
        "isolated",
    );
    fixtures::wait_for_processes(&run.play_log(), 1, Duration::from_secs(15));
    std::thread::sleep(Duration::from_secs(4));
    let StrictRun { work_dir, proc } = run;
    drop(proc);
    std::thread::sleep(Duration::from_millis(800));
    let output = std::fs::read_to_string(work_dir.path().join("play_log/latest/play_launch.log"))
        .unwrap_or_default();
    // The listener's takes reached the monitor through rcl (its path was
    // triggered), so the absence below is a verdict, not a contract that
    // never reached the monitor.
    assert!(
        output.contains("path '/ipc/listener/hear' states `max_latency`, but it was triggered"),
        "{output}"
    );
    assert!(!output.contains("intra-process-unverified"), "{output}");
    assert!(
        !output.contains("is delivered over rclcpp's intra-process"),
        "{output}"
    );
}

/// The contract of `call_timeout.launch.xml` (#187): `contract_call_late_effect`'s,
/// with the service at `/operate`, where the launch's client calls it. Its
/// client says a timeout is answered by the `sys.horn` chain, whose output
/// `/horn_cmd` nothing in the launch publishes.
const CALL_TIMEOUT_CONTRACT: &str = "use:
  iso26262: \"^1\"
capabilities:
  hpc_alive: [/availability]
hazards:
  hpc_loss:
    integrity: ASIL_B
    description: the planner's availability stops arriving
    monitors: [/availability]
    on: omission
    ftti: 5s
    leaves: engaged
modes:
  engaged:
    requires: [hpc_alive]
    fallback: [comfortable, emergency_stop]
  comfortable:
    requires: []
    reaction: sys.comfortable
  emergency_stop:
    requires: []
    reaction: sys.emergency_stop
event_chains:
  sys.comfortable:
    trigger: { input: [/availability] }
    output: [/comfort_cmd]
  sys.emergency_stop:
    trigger: { input: [/availability] }
    output: [/estop_cmd]
  sys.horn:
    trigger: { input: [/availability] }
    output: [/horn_cmd]
nodes:
  gate:
    pub:
      availability: {}
    paths:
      report:
        trigger: { timer: { rate: 10Hz } }
        output: [availability]
        max_latency: 20ms
  watchdog:
    sub:
      availability:
        qos: { liveliness: manual_by_topic, lease_duration: 500ms }
        fault_reaction: { on: [omission], reaction: brake }
    pub:
      estop_request: {}
    paths:
      brake:
        trigger: { input: [availability] }
        output: [estop_request]
        max_latency: 5ms
  estop_op:
    sub:
      request: {}
    pub:
      cmd: {}
    paths:
      brake:
        trigger: { input: [request] }
        output: [cmd]
        max_latency: 5ms
        safe_state: { emits: cmd, settle: 500ms }
  handler:
    sub:
      availability:
        qos: { liveliness: manual_by_topic, lease_duration: 500ms }
        fault_reaction: { on: [omission], reaction: call_mrm }
    cli:
      operate: { call: async, timeout: 100ms, on_timeout: REACTION }
    paths:
      call_mrm:
        trigger: { input: [availability] }
        output: [operate]
        max_latency: 10ms
  comfort_op:
    srv:
      operate: {}
    pub:
      cmd: {}
    paths:
      operate:
        trigger: { input: [operate] }
        output: [cmd]
        max_latency: 10ms
        safe_state: { emits: cmd, settle: 1000ms }
  horn_op:
    sub:
      request: {}
    pub:
      cmd: {}
    paths:
      honk:
        trigger: { input: [request] }
        output: [cmd]
        max_latency: 5ms
topics:
  /availability:
    type: std_msgs/msg/Header
    pub: [gate/availability]
    sub: [handler/availability, watchdog/availability]
  /estop_request:
    type: std_msgs/msg/Empty
    pub: [watchdog/estop_request]
    sub: [estop_op/request, horn_op/request]
  /comfort_cmd:
    type: std_msgs/msg/Float64
    external: sub
    pub: [comfort_op/cmd]
  /estop_cmd:
    type: std_msgs/msg/Float64
    external: sub
    pub: [estop_op/cmd]
  /horn_cmd:
    type: std_msgs/msg/Bool
    external: sub
    pub: [horn_op/cmd]
services:
  /operate:
    type: std_srvs/srv/Trigger
    server: [comfort_op/operate]
    client: [handler/operate]
";

/// Run `call_timeout.launch.xml` under `CALL_TIMEOUT_CONTRACT` with the
/// client's `on_timeout` set to `reaction`, until `done` holds over the
/// run's `play_launch.log` and violations, or 40 s. Returns the two texts.
fn run_call_timeout(
    reaction: &str,
    launch_args: &[&str],
    done: impl Fn(&str, &str) -> bool,
) -> (String, String) {
    let work = fixtures::WorkDir::new("runtime_enforcement-call_timeout");
    let overlay_root = work.path().join("contracts");
    let launch_dir = overlay_root.join("_/launch");
    std::fs::create_dir_all(&launch_dir).expect("create overlay launch dir");
    std::fs::write(
        launch_dir.join("call_timeout.contract.yaml"),
        CALL_TIMEOUT_CONTRACT.replace("REACTION", reaction),
    )
    .expect("write contract");
    let run = spawn_launch_file_with(
        &overlay_root,
        None,
        &["--enforce-rules", "warn"],
        "call_timeout.launch.xml",
        launch_args,
        "stock",
    );
    let log = run.play_log();
    let read = || {
        (
            std::fs::read_to_string(log.join("play_launch.log")).unwrap_or_default(),
            std::fs::read_to_string(log.join("runtime_violations.jsonl")).unwrap_or_default(),
        )
    };
    // The client waits for the server before its first call, and discovery
    // on a loaded host takes as long as it takes: run until the verdict is
    // in rather than for a fixed time.
    let deadline = std::time::Instant::now() + Duration::from_secs(40);
    while std::time::Instant::now() < deadline {
        let (out, violations) = read();
        if done(&out, &violations) {
            break;
        }
        std::thread::sleep(Duration::from_millis(500));
    }
    let StrictRun { work_dir, proc } = run;
    drop(proc);
    std::thread::sleep(Duration::from_millis(800));
    let texts = read();
    // Copy the run into the WorkDir, which is kept if the caller's
    // assertions fail (the run's own TempDir may be on another file system).
    let _ = Command::new("cp")
        .arg("-r")
        .arg(work_dir.path())
        .arg(work.path().join("run"))
        .status();
    texts
}

/// #187: on a real run, a client's timeout reaction is judged against R,
/// the route the static walk charged it (`OnTimeoutContract::route_ms`).
/// The server never answers, so every call times out, and nothing publishes
/// the `sys.horn` chain's output: `on-timeout-runtime` reports the reaction
/// violated. A pass is not reachable on a run (nothing links a client's
/// give-up to a later publish), so this test checks the violation only.
#[test]
fn a_timeout_reaction_that_never_comes_is_reported_on_a_real_run() {
    let (out, violations) = run_call_timeout("{ reaction: sys.horn }", &[], |_, v| {
        v.contains("on-timeout-runtime")
    });
    assert!(
        violations.contains("on-timeout-runtime"),
        "no on-timeout-runtime violation; violations:\n{violations}\nlog:\n{out}"
    );
    // The message names the reaction, its output and R.
    assert!(
        violations.contains("'sys.horn' published nothing on /horn_cmd within"),
        "{violations}"
    );
}

/// The other side of the test above: with the reaction's output published
/// (`horn:=true`, every 1 ms), each timeout has an output within R, so no
/// violation is reported; and since nothing links the output to the
/// timeout, the reaction is unverified, logged once, never passed. Before
/// #187's fix the client's chain was looked up by its bare name in a model
/// that keys chains by scope, found no outputs, and reported every reaction
/// violated whatever was published.
///
/// #368: the run waits for both a `call-timeout` and the unverified note,
/// so it doesn't stop on one before the other is in. The 1 kHz horn is
/// `ros2 topic pub`: on a loaded host it can miss R, and an
/// `on-timeout-runtime` is then the right verdict. So a violation is
/// accepted only where its message names an output that came after the
/// timeout, later than R. That shows the outputs were seen and came late.
/// A violation with no output after the timeout, or with one inside R, is
/// a wrong verdict and fails the test, as #187's lookup bug did.
#[test]
fn a_timeout_reaction_whose_output_is_published_is_unverified_not_passed() {
    let (out, violations) = run_call_timeout("{ reaction: sys.horn }", &["horn:=true"], |o, v| {
        v.contains("call-timeout") && o.contains("on-timeout-unverified")
    });
    assert!(
        violations.contains("call-timeout"),
        "no call timed out, so the run shows nothing: {violations}"
    );
    assert!(
        out.contains("on-timeout-unverified") && out.contains("linked back to the timeout"),
        "{out}"
    );
    for line in violations
        .lines()
        .filter(|l| l.contains("on-timeout-runtime"))
    {
        let late = line
            .split("its next output came ")
            .nth(1)
            .and_then(|r| r.split(" ms after the timeout").next())
            .and_then(|ms| ms.parse::<f64>().ok());
        let r_ms = line
            .split(" ms of the timeout")
            .next()
            .and_then(|h| h.rsplit("within ").next())
            .and_then(|ms| ms.parse::<f64>().ok());
        match (late, r_ms) {
            (Some(late), Some(r)) if late > r => {
                eprintln!("a horn output came {late} ms after a timeout, past R = {r} ms: {line}")
            }
            _ => panic!("an on-timeout-runtime without a late output it names: {line}"),
        }
    }
}

/// #327: a take past its subscriber's `max_latency` is `late-take`, logged
/// as information, never a violation, so `--enforce-rules strict` keeps a
/// run with late takes going. `latency_probe.launch.xml`'s slow subscriber
/// sleeps 150 ms per message at 20 Hz, so its takes are ~0.5 s old against
/// a 100 ms `max_latency`.
#[test]
fn a_strict_run_with_late_takes_keeps_running() {
    let env = fixtures::install_env();
    if env.is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }
    let work = fixtures::WorkDir::new("runtime_enforcement-late_take");
    let overlay_root = work.path().join("contracts");
    let launch_dir = overlay_root.join("_/launch");
    std::fs::create_dir_all(&launch_dir).expect("create overlay launch dir");
    std::fs::write(
        launch_dir.join("latency_probe.contract.yaml"),
        "nodes:
  latency_pub:
    pub:
      latency_probe: {}
  latency_fast:
    sub:
      latency_probe: {}
  latency_slow:
    sub:
      latency_probe: { max_latency: 100ms }
topics:
  /latency_probe:
    type: std_msgs/msg/Header
    pub: [latency_pub/latency_probe]
    sub: [latency_fast/latency_probe, latency_slow/latency_probe]
",
    )
    .expect("write contract");
    let run = spawn_launch_file(
        &overlay_root,
        None,
        &["--enforce-rules", "strict"],
        "latency_probe.launch.xml",
        "stock",
    );
    let play_log = run.play_log();
    let log = || std::fs::read_to_string(play_log.join("play_launch.log")).unwrap_or_default();
    let deadline = std::time::Instant::now() + Duration::from_secs(40);
    while !log().contains("(late-take)") && std::time::Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(500));
    }
    // A few more seconds of late takes, so a strict watcher that counted
    // them would have fired.
    std::thread::sleep(Duration::from_secs(3));
    let out = log();
    let output = run.output();
    let alive = pid_is_alive(run.proc.id());
    let violations =
        std::fs::read_to_string(play_log.join("runtime_violations.jsonl")).unwrap_or_default();
    let StrictRun { work_dir, proc } = run;
    drop(proc);
    let _ = Command::new("cp")
        .arg("-r")
        .arg(work_dir.path())
        .arg(work.path().join("run"))
        .status();
    assert!(
        out.contains("'/latency_slow/latency_probe'") && out.contains("(late-take)"),
        "the slow subscriber's late take was not noted:\n{out}"
    );
    assert!(!violations.contains("late-take"), "{violations}");
    assert!(
        alive && !output.contains("Strict enforcement violated"),
        "late takes ended a strict run:\n{output}"
    );
}

/// The contract for `seq_lossless.launch.xml` (#329): every topic is
/// `lossless`, and of a type without a stamp.
const SEQ_LOSSLESS_CONTRACT: &str = "nodes:
  seq_typed_pub: { pub: { seq_typed: {} } }
  seq_raw_pub: { pub: { seq_raw: {} } }
  seq_drop_pub: { pub: { seq_drop: {} } }
  loaned_message_talker: { pub: { chatter_pod: {} } }
  seq_typed_sub: { sub: { seq_typed: { max_latency: 500ms } } }
  seq_raw_sub: { sub: { seq_raw: { max_latency: 500ms } } }
  seq_pod_sub: { sub: { chatter_pod: { max_latency: 2s } } }
  seq_drop_sub: { sub: { seq_drop: { max_latency: 500ms } } }
  seq_slow_pub: { pub: { seq_slow: {} } }
  seq_slow_sub: { sub: { seq_slow: { max_latency: 100ms } } }
topics:
  /seq_slow:
    type: std_msgs/msg/String
    pub: [seq_slow_pub/seq_slow]
    sub: [seq_slow_sub/seq_slow]
  /seq_typed:
    type: std_msgs/msg/String
    lossless: true
    pub: [seq_typed_pub/seq_typed]
    sub: [seq_typed_sub/seq_typed]
  /seq_raw:
    type: std_msgs/msg/String
    lossless: true
    pub: [seq_raw_pub/seq_raw]
    sub: [seq_raw_sub/seq_raw]
  /seq_drop:
    type: std_msgs/msg/String
    lossless: true
    pub: [seq_drop_pub/seq_drop]
    sub: [seq_drop_sub/seq_drop]
  /chatter_pod:
    type: std_msgs/msg/Float64
    lossless: true
    pub: [loaned_message_talker/chatter_pod]
    sub: [seq_pod_sub/chatter_pod]
";

/// Run `seq_lossless.launch.xml` under `rmw` for about 15 s: the work dir
/// (kept if the caller then fails), the log and the violations.
fn run_seq_lossless(name: &str, rmw: &str) -> (fixtures::WorkDir, String, String) {
    let work = fixtures::WorkDir::new(name);
    let overlay_root = work.path().join("contracts");
    let launch_dir = overlay_root.join("_/launch");
    std::fs::create_dir_all(&launch_dir).expect("create overlay launch dir");
    std::fs::write(
        launch_dir.join("seq_lossless.contract.yaml"),
        SEQ_LOSSLESS_CONTRACT,
    )
    .expect("write contract");
    let rmw_arg = format!("rmw:={rmw}");
    let run = spawn_launch_file_with(
        &overlay_root,
        None,
        &["--interception", "on"],
        "seq_lossless.launch.xml",
        &[&rmw_arg],
        "stock",
    );
    let play_log = run.play_log();
    fixtures::wait_for_processes(&play_log, 10, Duration::from_secs(30));
    std::thread::sleep(Duration::from_secs(15));
    let log = std::fs::read_to_string(play_log.join("play_launch.log")).unwrap_or_default();
    let violations =
        std::fs::read_to_string(play_log.join("runtime_violations.jsonl")).unwrap_or_default();
    let StrictRun { work_dir, proc } = run;
    drop(proc);
    let _ = Command::new("cp")
        .arg("-r")
        .arg(work_dir.path())
        .arg(work.path().join("run"))
        .status();
    (work, log, violations)
}

/// The lines of `violations` naming `topic`.
fn violations_on<'a>(violations: &'a str, topic: &str) -> Vec<&'a str> {
    violations
        .lines()
        .filter(|l| l.contains(&format!("'{topic}'")))
        .collect()
}

/// #329: a lossless topic of a type without a stamp is judged by the
/// middleware's sample numbers. On Fast DDS, typed, serialized and loaned
/// publishes all match their takes (the publisher's count of publishes is
/// the number the take reports), so a subscriber that takes everything
/// is judged and passes; and a subscriber that drops samples is reported
/// lost: the negative control, in the same run.
#[test]
fn a_lossless_topic_without_a_stamp_is_judged_by_sample_numbers() {
    if fixtures::install_env().is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }
    let (_work, log, violations) =
        run_seq_lossless("runtime_enforcement-seq_lossless", "rmw_fastrtps_cpp");
    for topic in ["/seq_typed", "/seq_raw", "/chatter_pod"] {
        let on = violations_on(&violations, topic);
        assert!(on.is_empty(), "{topic}: {on:?}\nlog:\n{log}");
        let unjudged: Vec<&str> = log
            .lines()
            .filter(|l| {
                l.contains("[runtime]")
                    && l.contains(&format!("'{topic}'"))
                    && (l.contains("(lossless-unmonitored)") || l.contains("(lossless-unverified)"))
            })
            .collect();
        assert!(unjudged.is_empty(), "{topic} was not judged: {unjudged:?}");
    }
    let dropped = violations_on(&violations, "/seq_drop");
    assert!(
        dropped.iter().any(|l| l.contains("lossless-runtime")),
        "the dropping subscriber was not reported lost:\n{violations}\nlog:\n{log}"
    );
    // #349: the same ids time a take, so the slow subscriber's late takes
    // are noted, and the subscribers that keep up are timed (no
    // max-latency-unverified on any of them).
    assert!(
        log.lines()
            .any(|l| l.contains("'/seq_slow_sub/seq_slow'") && l.contains("(late-take)")),
        "the slow subscriber's late take was not noted:\n{log}"
    );
    assert!(
        !log.contains("(max-latency-unverified)"),
        "an unstamped take was not timed:\n{log}"
    );
}

/// #329: Cyclone DDS gives a take no sample number, so the same run's
/// lossless topics are unverified, never judged: no loss is reported, not
/// even the dropping subscriber's, and the log says why.
#[test]
fn a_lossless_topic_without_a_stamp_on_cyclone_is_unverified() {
    if fixtures::install_env().is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }
    if !std::path::Path::new("/opt/ros")
        .read_dir()
        .into_iter()
        .flatten()
        .flatten()
        .any(|d| d.path().join("lib/librmw_cyclonedds_cpp.so").exists())
    {
        eprintln!("skip: rmw_cyclonedds_cpp not installed");
        return;
    }
    let (_work, log, violations) = run_seq_lossless(
        "runtime_enforcement-seq_lossless_cyclone",
        "rmw_cyclonedds_cpp",
    );
    assert!(
        !violations.contains("lossless-runtime"),
        "a loss was judged on Cyclone DDS:\n{violations}"
    );
    let said = log.lines().any(|l| {
        l.contains("[runtime]")
            && (l.contains("(lossless-unmonitored)") || l.contains("(lossless-unverified)"))
    });
    assert!(said, "the run did not say the bound is unverified:\n{log}");
    // #349: no sample number, so no take is timed: the slow subscriber's
    // late takes are not noted, and the log says why.
    assert!(!log.contains("(late-take)"), "{log}");
    assert!(log.contains("(max-latency-unverified)"), "{log}");
}
