//! Integration tests for RCL interception (Phase 29).
//!
//! Tests verify that when interception is enabled via config YAML:
//! - LD_PRELOAD is injected into child processes
//! - The interception consumer task runs and processes events
//! - Summary files (frontier_summary.json, stats_summary.json) are written
//! - When disabled, no interception artifacts are created

use play_launch_tests::{fixtures, process::ManagedProcess};
use std::{path::Path, process::Stdio, time::Duration};

/// Path to the interception .so (built by `just build-interception`).
fn interception_so_path() -> std::path::PathBuf {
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

/// Write a temporary config YAML file and return its path.
fn write_config(dir: &Path, content: &str) -> std::path::PathBuf {
    let config_path = dir.join("interception_test_config.yaml");
    std::fs::write(&config_path, content).expect("failed to write config YAML");
    config_path
}

/// Wait for a file to appear, polling every 500ms up to `timeout`.
fn wait_for_file(path: &Path, timeout: Duration) -> bool {
    let start = std::time::Instant::now();
    while start.elapsed() < timeout {
        if path.is_file() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(500));
    }
    false
}

/// Launch pure_nodes, let it run for `run_duration`, then drop to trigger
/// graceful shutdown. Returns the play_log directory.
fn run_with_config(config_yaml: &str, run_duration: Duration) -> tempfile::TempDir {
    run_launch_with_config("launch/pure_nodes.launch.xml", config_yaml, run_duration)
}

/// As `run_with_config`, for a caller that needs a different launch file.
fn run_launch_with_config(
    launch_rel: &str,
    config_yaml: &str,
    run_duration: Duration,
) -> tempfile::TempDir {
    run_launch_until(launch_rel, config_yaml, run_duration, |_| true)
}

/// How long play_launch may take to exit after SIGTERM before the test
/// gives up on it. Normally well under a second; generous because the
/// summary files are written on the way out and a loaded host (the full
/// suite runs ~16 launches at once) can stretch that past `Drop`'s 2 s.
const SHUTDOWN_GRACE: Duration = Duration::from_secs(30);

/// How long a test polls for a condition before giving up. Every poll loop
/// here breaks as soon as its condition holds, so this costs nothing on a
/// pass; it is long because discovery, parameter services and the first
/// messages can take tens of seconds when the full suite runs ~16 launches
/// at once, and a short bound reads that as a missing feature.
const POLL_DEADLINE: Duration = Duration::from_secs(90);

/// Launch, run for at least `min_run`, then keep running until `ready`
/// holds for the bundle directory (bounded at `min_run` + `POLL_DEADLINE`), and stop
/// with a graceful SIGTERM. A test whose assertion depends on time the
/// system spent running states it as `ready` instead of guessing a sleep
/// long enough on a loaded host.
fn run_launch_until(
    launch_rel: &str,
    config_yaml: &str,
    min_run: Duration,
    ready: impl Fn(&Path) -> bool,
) -> tempfile::TempDir {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("simple_test").join(launch_rel);

    let work_dir = tempfile::TempDir::new().expect("failed to create work dir");

    // Write config
    let config_path = write_config(work_dir.path(), config_yaml);

    // Set interception .so path via env var so play_launch finds it
    let so_path = interception_so_path();

    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        "--container-mode",
        "stock",
        "--config",
        config_path.to_str().unwrap(),
        launch.to_str().unwrap(),
    ]);
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", &so_path);
    // Not piped: nothing reads the pipe, and a full one blocks play_launch's
    // own logging (and with it the shutdown this helper now waits for). The
    // bundle's play_launch.log holds the same lines at debug.
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());

    let mut proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    // Wait for processes to start
    let play_log = work_dir.path().join("play_log/latest");
    fixtures::wait_for_processes(&play_log, 2, Duration::from_secs(15));

    // Let the talker run for a bit to generate events
    std::thread::sleep(min_run);
    let deadline = std::time::Instant::now() + POLL_DEADLINE;
    while !ready(&play_log) && std::time::Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(500));
    }

    // Graceful shutdown: the summary files are written on the way out, so
    // wait for play_launch to exit rather than SIGKILLing it after 2 s.
    assert!(
        proc.terminate(SHUTDOWN_GRACE).is_some(),
        "play_launch did not exit within {}s of SIGTERM",
        SHUTDOWN_GRACE.as_secs()
    );

    work_dir
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

/// Test that interception enabled produces stats_summary.json with data.
#[test]
fn test_interception_stats_written() {
    let config = r#"
interception:
  enabled: true
  frontier: true
  stats: true
  ring_capacity: 4096
"#;

    let work_dir = run_with_config(config, Duration::from_secs(5));
    let play_log = work_dir.path().join("play_log/latest");

    // stats_summary.json should exist and be non-empty
    let stats_path = play_log.join("interception/stats_summary.json");
    assert!(
        wait_for_file(&stats_path, Duration::from_secs(3)),
        "stats_summary.json not found at {}",
        stats_path.display()
    );

    let stats_content = std::fs::read_to_string(&stats_path).expect("failed to read stats");
    let stats: serde_json::Value =
        serde_json::from_str(&stats_content).expect("invalid JSON in stats_summary.json");

    // Should be an object with at least one topic
    assert!(
        stats.as_object().is_some_and(|m| !m.is_empty()),
        "stats_summary.json should have at least one topic entry, got: {stats_content}"
    );

    // Each entry should have pub_count > 0 (talker publishes ~1Hz for 5 seconds).
    // Skip metadata keys (Phase 42.0: `_events_dropped_total_best_effort` is a
    // top-level additive field, not a per-topic entry — see
    // docs/roadmap/phase-29-rcl_interception.md).
    for (hash, entry) in stats.as_object().unwrap() {
        if hash.starts_with('_') {
            continue;
        }
        let pub_count = entry.get("pub_count").and_then(|v| v.as_u64()).unwrap_or(0);
        eprintln!("  topic_hash={hash}: pub_count={pub_count}");
        assert!(
            pub_count > 0,
            "topic {hash} should have pub_count > 0, got {pub_count}"
        );
    }
}

/// Test that interception disabled produces no interception directory.
#[test]
fn test_interception_disabled_no_artifacts() {
    let config = r#"
interception:
  enabled: false
"#;

    let work_dir = run_with_config(config, Duration::from_secs(3));
    let play_log = work_dir.path().join("play_log/latest");

    let interception_dir = play_log.join("interception");
    assert!(
        !interception_dir.exists(),
        "interception/ directory should not exist when disabled, but found at {}",
        interception_dir.display()
    );
}

/// An empty config and no contract leave interception OFF: `--enforce-rules`
/// defaults to `warn`, which implies an event source only when a contract
/// resolves (issue #0031 covers that half, in `runtime_enforcement.rs`). With
/// nothing to enforce the run matches `ros2 launch` -- no LD_PRELOAD layer,
/// nothing written per message. Intercepting here anyway once logged 40 GB
/// in five minutes for an Autoware stack.
#[test]
fn test_interception_off_without_contract_under_default_enforce_mode() {
    let config = "# empty config\n";

    let work_dir = run_with_config(config, Duration::from_secs(3));
    let play_log = work_dir.path().join("play_log/latest");

    let interception_dir = play_log.join("interception");
    assert!(
        !interception_dir.exists(),
        "no contract resolved, so the default run must not intercept; found {}",
        interception_dir.display()
    );
}

/// Test stats-only mode (frontier disabled).
#[test]
fn test_interception_stats_only() {
    let config = r#"
interception:
  enabled: true
  frontier: false
  stats: true
"#;

    let work_dir = run_with_config(config, Duration::from_secs(5));
    let play_log = work_dir.path().join("play_log/latest");

    // stats_summary.json should exist
    let stats_path = play_log.join("interception/stats_summary.json");
    assert!(
        wait_for_file(&stats_path, Duration::from_secs(3)),
        "stats_summary.json should exist in stats-only mode"
    );

    // frontier_summary.json should NOT exist (frontier disabled)
    let frontier_path = play_log.join("interception/frontier_summary.json");
    assert!(
        !frontier_path.exists(),
        "frontier_summary.json should not exist when frontier is disabled"
    );
}

/// Test frontier-only mode (stats disabled).
#[test]
fn test_interception_frontier_only() {
    let config = r#"
interception:
  enabled: true
  frontier: true
  stats: false
"#;

    let work_dir = run_with_config(config, Duration::from_secs(5));
    let play_log = work_dir.path().join("play_log/latest");

    // For std_msgs/String (no header.stamp), frontier tracking won't produce entries
    // because there's no stamp to track. So frontier_summary.json may not exist.
    // But stats_summary.json should NOT exist (stats disabled).
    let stats_path = play_log.join("interception/stats_summary.json");
    assert!(
        !stats_path.exists(),
        "stats_summary.json should not exist when stats is disabled"
    );
}

/// Phase 58 W2: the per-message record `play_launch measure` reads.
///
/// Asserts the two fields that were added for it — a per-thread CPU reading
/// and the thread it belongs to — actually arrive populated. A `cpu_ns` of 0
/// would still produce plausible-looking output downstream (every cost would
/// come out as 0 rather than as an error), so the check has to be here.
#[test]
fn test_interception_events_jsonl_carries_cpu_time() {
    let config = r#"
interception:
  enabled: true
  frontier: true
  stats: true
  events: true
  ring_capacity: 4096
"#;

    let work_dir = run_with_config(config, Duration::from_secs(5));
    let play_log = work_dir.path().join("play_log/latest");

    let events_path = play_log.join("interception/events.jsonl");
    assert!(
        wait_for_file(&events_path, Duration::from_secs(3)),
        "events.jsonl not found at {}",
        events_path.display()
    );

    let body = std::fs::read_to_string(&events_path).expect("failed to read events.jsonl");
    let mut message_events = 0;
    let mut with_cpu = 0;
    let mut with_tid = 0;
    let mut topic_names = 0;
    for line in body.lines() {
        let Ok(v) = serde_json::from_str::<serde_json::Value>(line) else {
            // A truncated final line is expected: the file is written
            // streaming, so a shutdown can cut one in half.
            continue;
        };
        match v["r"].as_str() {
            Some("e") => {
                message_events += 1;
                if v["c"].as_u64().unwrap_or(0) > 0 {
                    with_cpu += 1;
                }
                if v["tid"].as_u64().unwrap_or(0) > 0 {
                    with_tid += 1;
                }
            }
            Some("t") => topic_names += 1,
            _ => {}
        }
    }

    assert!(
        message_events > 0,
        "events.jsonl has no publish/take records:\n{body}"
    );
    assert_eq!(
        with_cpu, message_events,
        "every publish/take must carry a CLOCK_THREAD_CPUTIME_ID reading; \
         {with_cpu}/{message_events} did"
    );
    assert_eq!(
        with_tid, message_events,
        "every publish/take must carry its producing thread; \
         {with_tid}/{message_events} did"
    );
    assert!(
        topic_names > 0,
        "no topic-name records — every event would be unattributable"
    );
}

/// play_launch #185: `measure` prints each timer path's take jitter, how late
/// a callback started after its nominal instant. The fixture's `late` node
/// serves every tenth tick 30 ms late and works 20 ms in it, so 30 ms is the
/// truth and 50 ms is the slack of its publish gaps. The key is the 30 ms.
#[test]
fn test_measure_reports_take_jitter_without_the_callbacks_work() {
    const MODEL: &str = r#"
meta:
  version: 1
structure:
  scopes:
    "0":
      path: /
  nodes:
    /take_late: { scope: "0", exec: python3 }
    /take_steady: { scope: "0", exec: python3 }
  topics:
    /take_jitter/late: { type: std_msgs/msg/String, pub: [/take_late/out] }
    /take_jitter/steady: { type: std_msgs/msg/String, pub: [/take_steady/out] }
contracts:
  node_paths:
    /take_late/tick:
      output: [/take_late/out]
      trigger: { kind: timer, value: { rate_hz: 10.0 } }
    /take_steady/tick:
      output: [/take_steady/out]
      trigger: { kind: timer, value: { rate_hz: 10.0 } }
"#;
    let config = "interception:\n  enabled: true\n  events: true\n";
    // Three injected ticks: 30 timer callbacks of each node.
    let ready = |log: &Path| {
        let body = std::fs::read_to_string(log.join("interception/events.jsonl"));
        body.is_ok_and(|b| b.matches("\"r\":\"j\"").count() >= 60)
    };
    let work_dir = run_launch_until(
        "launch/take_jitter.launch.xml",
        config,
        Duration::from_secs(4),
        ready,
    );
    let model = work_dir.path().join("model.yaml");
    std::fs::write(&model, MODEL).unwrap();
    let out = fixtures::play_launch_cmd(&fixtures::install_env())
        .arg("measure")
        .arg(work_dir.path().join("play_log/latest"))
        .arg("--model")
        .arg(&model)
        .output()
        .expect("play_launch measure");
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.success(), "{out:?}");

    // (the key, publish gap), ms.
    let row = |key: &str| -> (f64, f64) {
        let mut lines = stdout
            .lines()
            .skip_while(|l| !l.trim_start().starts_with(&format!("{key}: {{ jitter:")));
        let mut figure = |label: &str| -> f64 {
            let line = lines.find(|l| l.contains(label)).unwrap_or_default();
            line.split(label)
                .nth(1)
                .and_then(|rest| rest.split("ms").next()?.trim().parse().ok())
                .unwrap_or_else(|| panic!("no '{label}' for {key} in '{line}':\n{stdout}"))
        };
        (figure("jitter:"), figure("publish gap:"))
    };
    let (j, gap) = row("/take_late/tick");
    assert!((30.0..45.0).contains(&j), "J is 30 ms: {j}\n{stdout}");
    // The gap ends 50 ms late and starts at most at the tick before's own
    // small lateness.
    assert!(
        gap > 45.0,
        "the publish gap holds the work: {gap}\n{stdout}"
    );
    let (steady, _) = row("/take_steady/tick");
    assert!(steady < 20.0, "nothing was injected: {steady}\n{stdout}");
}

/// The file is per-message data, so a run with interception off must not
/// leave one behind.
#[test]
fn test_interception_disabled_writes_no_events_jsonl() {
    let config = r#"
interception:
  enabled: false
"#;

    let work_dir = run_with_config(config, Duration::from_secs(3));
    let play_log = work_dir.path().join("play_log/latest");
    let events_path = play_log.join("interception/events.jsonl");
    assert!(
        !events_path.exists(),
        "events.jsonl written despite interception being disabled"
    );
}

/// Issue #0017 — the identity file reports the name a node ACTUALLY
/// registers, which for a node the launch file did not name is not its model
/// key.
///
/// The model keys an un-named `<node>` by its executable (plus the #0018
/// ordinal), while the process registers its compiled-in name. play_launch
/// cannot know the second from the launch file and must not impose the first
/// — forcing `-r __node:=` renames the node away from its own default, which
/// was bug `af7c524`. So the name is read from inside the process, where it
/// is simply available: the interceptor's publisher/subscription hooks
/// already hold the `rcl_node_t*`.
///
/// Asserted on the DIFFERENCE between the two nodes. A test that only checked
/// the un-named one would pass just as well if every key were reported wrong.
#[test]
fn test_interception_reports_real_node_names() {
    let work_dir = run_launch_with_config(
        "launch/unnamed_node.launch.xml",
        "interception:\n  enabled: true\n  stats: true\n",
        Duration::from_secs(5),
    );

    let identity = work_dir
        .path()
        .join("play_log/latest/interception/node_identity.tsv");
    assert!(
        identity.is_file(),
        "node_identity.tsv should be written when interception is enabled"
    );

    let text = std::fs::read_to_string(&identity).expect("read node_identity.tsv");
    let rows: Vec<(String, String)> = text
        .lines()
        .filter_map(|l| {
            let mut f = l.split('\t');
            let member = f.next()?.to_string();
            let _pid = f.next()?;
            let fqn = f.next()?.to_string();
            Some((member, fqn))
        })
        .collect();
    assert!(!rows.is_empty(), "no identity rows in {text:?}");

    // The named node: model key and ROS name are the same, and that is what
    // makes it safe to join against the graph.
    let named = rows
        .iter()
        .find(|(_, fqn)| fqn == "/identity_test/listener")
        .unwrap_or_else(|| panic!("no row for the named node in {rows:?}"));
    assert_eq!(
        named.0, named.1,
        "a node the launch file named must key by its ROS name"
    );

    // The un-named node: the key is executable-derived and is NOT the ROS
    // name. This is the whole issue.
    let unnamed = rows
        .iter()
        .find(|(_, fqn)| fqn == "/identity_test/talker")
        .unwrap_or_else(|| panic!("no row for the un-named node in {rows:?}"));
    assert_ne!(
        unnamed.0, unnamed.1,
        "an un-named node's model key is executable-derived, so it must NOT \
         equal its ROS name — if these are equal the fixture stopped \
         exercising the case"
    );
    assert!(
        unnamed.0.contains("talker"),
        "the model key should be executable-derived: {}",
        unnamed.0
    );
}

/// Phase 77 — the interceptor must name a REMAPPED topic the way the running
/// system does.
///
/// `expand_topic_name` used to expand `chatter` to `/pure_test/chatter` and
/// then hand it to a remap step that could never run: the step needed
/// `rcl_get_global_arguments`, which is not a symbol rcl exports (it appears
/// once in `rcl/remap.h`, inside a doc comment), so the whole optional group
/// resolved to `None` on every installation and the expanded name was used
/// unchanged. Every consumer keyed by topic — the frontier and stats plugins,
/// the Chrome trace, `play_launch measure`, and the graph verification this
/// test was written alongside — therefore named remapped topics wrongly, and
/// silently.
///
/// It survived because no fixture in the tree had a remap. This one does, and
/// it asserts BOTH directions: the remapped name present, and the un-remapped
/// name absent. Asserting only the first would pass on a build that recorded
/// both.
#[test]
fn test_interception_reports_remapped_topic_names() {
    let config = r#"
interception:
  enabled: true
  stats: true
"#;

    let work_dir = run_launch_with_config(
        "launch/remapped_topic.launch.xml",
        config,
        Duration::from_secs(6),
    );
    let play_log = work_dir.path().join("play_log/latest");

    let endpoints = play_log.join("interception/endpoints.tsv");
    assert!(
        wait_for_file(&endpoints, Duration::from_secs(5)),
        "endpoints.tsv not found at {}",
        endpoints.display()
    );

    let body = std::fs::read_to_string(&endpoints).expect("failed to read endpoints.tsv");
    let rows: Vec<(String, String, String)> = body
        .lines()
        .filter_map(|line| {
            let mut it = line.split('\t');
            let _member = it.next()?;
            let _pid = it.next()?;
            let node = it.next()?;
            let direction = it.next()?;
            let topic = it.next()?;
            Some((node.to_string(), direction.to_string(), topic.to_string()))
        })
        .collect();
    assert!(!rows.is_empty(), "endpoints.tsv had no usable rows");

    let has = |node: &str, direction: &str, topic: &str| {
        rows.iter()
            .any(|(n, d, t)| n == node && d == direction && t == topic)
    };

    assert!(
        has("/pure_test/talker", "pub", "/renamed_chatter"),
        "the talker's publisher must be recorded under the REMAPPED name; \
         rows were {rows:?}"
    );
    assert!(
        has("/pure_test/listener", "sub", "/renamed_chatter"),
        "the listener's subscription must be recorded under the REMAPPED \
         name; rows were {rows:?}"
    );
    assert!(
        !rows.iter().any(|(_, _, t)| t == "/pure_test/chatter"),
        "the un-remapped name must not appear at all — the running nodes are \
         not wired to it; rows were {rows:?}"
    );
}

/// Issue #0047 — an endpoint's message TYPE must reach disk even when no
/// message ever crosses it.
///
/// The type is resolved at `rcl_publisher_init` / `rcl_subscription_init`, from
/// the `type_support` argument, and used to be dropped there: the only place a
/// type reached disk was `stats_summary.json` / `frontier_summary.json`, which
/// are keyed by TRAFFIC. So a publisher that was created and never used had no
/// type anywhere, and `type:` is mandatory in the manifest grammar — which
/// bounded `contract capture` to whatever the run happened to
/// exercise. Phase 77 measured the gap: 982 endpoints created, 63 carrying a
/// message, on one Autoware run.
///
/// The fixture's `silent_publisher.py` advertises `/silent_topic` and
/// subscribes `/silent_input` and sends nothing through either, so this test
/// asserts BOTH halves: the type is on the endpoint record, and the topic is
/// absent from the traffic summary. Asserting only the first would pass on a
/// build that had merely learned to copy the summary's answer.
#[test]
fn test_endpoints_record_message_type_without_traffic() {
    let config = r#"
interception:
  enabled: true
  stats: true
"#;

    let work_dir = run_launch_with_config(
        "launch/silent_endpoint.launch.xml",
        config,
        Duration::from_secs(8),
    );
    let play_log = work_dir.path().join("play_log/latest");

    let endpoints = play_log.join("interception/endpoints.tsv");
    assert!(
        wait_for_file(&endpoints, Duration::from_secs(5)),
        "endpoints.tsv not found at {}",
        endpoints.display()
    );
    let body = std::fs::read_to_string(&endpoints).expect("failed to read endpoints.tsv");

    // Every row is six fields. The type field is written even when
    // introspection cannot answer, precisely so a reader can discriminate the
    // pre-#0047 five-column format by COLUMN COUNT; a column that appeared
    // only sometimes would make the two widths ambiguous.
    for line in body.lines().filter(|l| !l.is_empty()) {
        assert_eq!(
            line.split('\t').count(),
            6,
            "every endpoint row carries a type field: {line:?}"
        );
    }

    let rows: Vec<(String, String, String, String)> = body
        .lines()
        .filter_map(|line| {
            let mut it = line.split('\t');
            let _member = it.next()?;
            let _pid = it.next()?;
            let node = it.next()?;
            let direction = it.next()?;
            let topic = it.next()?;
            let msg_type = it.next()?;
            Some((
                node.to_string(),
                direction.to_string(),
                topic.to_string(),
                msg_type.to_string(),
            ))
        })
        .collect();
    assert!(!rows.is_empty(), "endpoints.tsv had no usable rows");

    let typed = |node: &str, direction: &str, topic: &str| -> Option<String> {
        rows.iter()
            .find(|(n, d, t, _)| n == node && d == direction && t == topic)
            .map(|(_, _, _, ty)| ty.clone())
    };

    assert_eq!(
        typed("/silent_pub", "pub", "/silent_topic").as_deref(),
        Some("std_msgs/msg/String"),
        "a publisher that never published must still carry its type; rows were {rows:?}"
    );
    assert_eq!(
        typed("/silent_pub", "sub", "/silent_input").as_deref(),
        Some("std_msgs/msg/Int32"),
        "a subscription that never received must still carry its type; rows were {rows:?}"
    );
    // The exercised topic, for contrast: this one the summaries could also
    // describe, and it must not have regressed.
    assert_eq!(
        typed("/silent_test/talker", "pub", "/silent_test/chatter").as_deref(),
        Some("std_msgs/msg/String"),
        "rows were {rows:?}"
    );

    // The other half of the claim: the silent topics are NOT in the
    // traffic-keyed summary, so the endpoint record is the only source for
    // them. If this ever fails the fixture has stopped exercising the case.
    let stats = play_log.join("interception/stats_summary.json");
    assert!(
        wait_for_file(&stats, Duration::from_secs(5)),
        "stats_summary.json not found at {}",
        stats.display()
    );
    let stats_body = std::fs::read_to_string(&stats).expect("failed to read stats_summary.json");
    assert!(
        !stats_body.contains("/silent_topic"),
        "a topic no message crossed must not appear in the traffic summary — \
         the fixture is no longer silent: {stats_body}"
    );
    assert!(
        stats_body.contains("/silent_test/chatter"),
        "the exercised topic should be in the traffic summary: {stats_body}"
    );
}

/// `endpoint_stats.json` has a row for every publisher and subscription the
/// run created, counted over every path rcl moves a message on.
///
/// `message_paths.launch.xml` exercises:
/// - the SERIALIZED pair (`demo_nodes_cpp`'s `*_serialized_message`), which
///   the interceptor used not to hook at all, so `/serialized/chatter` was
///   absent from every stats file on both ends;
/// - `/rosout`, which rcl publishes through a by-value COPY of the publisher
///   handle, so a registry keyed on the handle's address lost every message;
/// - endpoints that never carry a message, which a traffic-keyed summary
///   cannot list at all.
///
/// The loaned talker's `chatter_pod` is asserted counted whichever path it
/// took: Fast DDS on Humble declines the loan and rclcpp falls back to
/// `rcl_publish`, so the loaned hooks themselves are not reached here.
#[test]
fn test_endpoint_stats_cover_every_message_path() {
    let config = r#"
interception:
  enabled: true
  stats: true
"#;

    let work_dir = run_launch_with_config(
        "launch/message_paths.launch.xml",
        config,
        Duration::from_secs(8),
    );
    let play_log = work_dir.path().join("play_log/latest");

    let path = play_log.join("interception/endpoint_stats.json");
    assert!(
        wait_for_file(&path, Duration::from_secs(5)),
        "endpoint_stats.json not found at {}",
        path.display()
    );
    let body = std::fs::read_to_string(&path).expect("failed to read endpoint_stats.json");
    let rows: Vec<serde_json::Value> = serde_json::from_str(&body).expect("invalid JSON");

    let row = |node: &str, direction: &str, topic: &str| -> &serde_json::Value {
        rows.iter()
            .find(|r| r["node"] == node && r["direction"] == direction && r["topic"] == topic)
            .unwrap_or_else(|| panic!("no {direction} row for {node} on {topic}: {body}"))
    };
    let messages = |r: &serde_json::Value| r["messages"].as_u64().unwrap();

    // Serialized: counted on both ends, and sized exactly on every message.
    let ser_pub = row("/serialized/talker", "pub", "/serialized/chatter");
    let ser_sub = row("/serialized/listener", "sub", "/serialized/chatter");
    assert!(
        messages(ser_pub) >= 3,
        "serialized publishes not counted: {ser_pub}"
    );
    assert!(
        messages(ser_sub) >= 3,
        "serialized takes not counted: {ser_sub}"
    );
    assert_eq!(
        ser_pub["size_samples"], ser_pub["messages"],
        "a serialized message's size is in hand, so every one is measured: {ser_pub}"
    );
    assert!(
        ser_pub["mean_message_bytes"].as_f64().unwrap() > 0.0,
        "{ser_pub}"
    );

    // Typed: counted, and sized by sampling.
    let typed = row("/loaned/talker", "pub", "/loaned/chatter_pod");
    assert!(messages(typed) >= 3, "{typed}");
    let sampled = typed["size_samples"].as_u64().unwrap();
    assert!(
        sampled >= 1 && sampled <= messages(typed),
        "a typed endpoint is sized by sampling: {typed}"
    );
    assert!(typed["est_bytes_per_s"].as_f64().unwrap() > 0.0, "{typed}");

    // /rosout: rcl publishes through a copy of the handle.
    let rosout = row("/loaned/talker", "pub", "/rosout");
    assert!(
        messages(rosout) >= 3,
        "the talker logs every publish, so its /rosout must carry them: {rosout}"
    );

    // Silent endpoints are listed, with nothing through them.
    for (direction, topic) in [("pub", "/silent_topic"), ("sub", "/silent_input")] {
        let r = row("/silent_pub", direction, topic);
        assert_eq!(messages(r), 0, "{r}");
        assert!(r.get("since_last_message_s").is_none(), "{r}");
    }
}

/// Phase 102 M0: the interceptor reads the fields a contract's predicates
/// name. `contract_field_reader` declares one value predicate on
/// `/chatter`'s `data`, so every talker message is read by introspection and
/// counted in `fields.json`. The string travels as its FNV-1a hash, and the
/// talker's text changes with each message, so every message after the
/// first is a change.
#[test]
fn test_declared_fields_are_read_on_publish() {
    let config = r#"
interception:
  enabled: true
"#;
    let work_dir = run_launch_until(
        "../contract_field_reader/launch/bringup.launch.xml",
        config,
        Duration::from_secs(4),
        |_| true,
    );
    let path = work_dir
        .path()
        .join("play_log/latest/interception/fields.json");
    assert!(
        wait_for_file(&path, Duration::from_secs(5)),
        "fields.json not found at {}",
        path.display()
    );
    let body = std::fs::read_to_string(&path).expect("read fields.json");
    let rows: Vec<serde_json::Value> = serde_json::from_str(&body).expect("invalid JSON");
    assert_eq!(rows.len(), 1, "one declared field: {body}");
    let row = &rows[0];
    assert_eq!(row["topic"], "/chatter", "{body}");
    assert_eq!(row["field"], "data", "{body}");
    let messages = row["messages"].as_u64().unwrap();
    assert!(messages >= 2, "{body}");
    assert_eq!(row["changes"].as_u64().unwrap(), messages - 1, "{body}");
    assert_eq!(row["publishers"], 1, "{body}");
    assert!(
        row["last"]
            .as_str()
            .is_some_and(|v| v.starts_with("fnv1a:")),
        "{body}"
    );
}

/// `events.jsonl` is opt-in: interception and `stats` on, `events` unset,
/// and the summaries are written while the per-message record is not.
#[test]
fn test_events_jsonl_is_off_by_default() {
    let config = r#"
interception:
  enabled: true
  stats: true
"#;

    let work_dir = run_with_config(config, Duration::from_secs(4));
    let play_log = work_dir.path().join("play_log/latest");
    let stats = play_log.join("interception/stats_summary.json");
    assert!(
        wait_for_file(&stats, Duration::from_secs(3)),
        "interception ran, so stats_summary.json must exist: {}",
        stats.display()
    );
    assert!(
        !play_log.join("interception/events.jsonl").exists(),
        "events.jsonl written although `events` was never asked for"
    );
    // No contract, so no declared field and no fields.json (phase 102 M0).
    assert!(!play_log.join("interception/fields.json").exists());
}

/// One HTTP/1.1 request to the web UI; returns (status, body).
///
/// A web UI that is not listening yet answers status 0, like any other
/// non-200, so the polling loops that call this retry instead of panicking:
/// play_launch binds the port only after it has parsed and resolved the
/// launch, about a second, which is longer than some loops' first sleep.
fn http(port: u16, method: &str, path: &str, body: Option<&str>) -> (u16, String) {
    use std::io::{Read, Write};
    let Ok(mut stream) = std::net::TcpStream::connect(("127.0.0.1", port)) else {
        return (0, String::new());
    };
    stream
        .set_read_timeout(Some(Duration::from_secs(5)))
        .unwrap();
    let body = body.unwrap_or("");
    write!(
        stream,
        "{method} {path} HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Type: application/json\r\n\
         Content-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    )
    .unwrap();
    let mut response = String::new();
    stream.read_to_string(&mut response).unwrap();
    let status = response
        .split_whitespace()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    let body = response
        .split_once("\r\n\r\n")
        .map(|(_, b)| b.to_string())
        .unwrap_or_default();
    (status, body)
}

fn event_lines(path: &Path) -> Vec<String> {
    std::fs::read_to_string(path)
        .unwrap_or_default()
        .lines()
        .map(str::to_string)
        .collect()
}

/// Recording switches on, off and on again while the run goes, through
/// `/api/interception/events` (what the web UI's toggle calls). Off writes
/// nothing; turning it back on appends, and the new segment carries its own
/// topic-name records so `measure` can read it alone.
#[test]
fn test_event_recording_switches_at_runtime() {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("simple_test").join("launch/pure_nodes.launch.xml");
    let work_dir = tempfile::TempDir::new().expect("failed to create work dir");
    let config_path = write_config(
        work_dir.path(),
        "interception:\n  enabled: true\n  stats: true\n",
    );
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-monitoring",
        "--disable-diagnostics",
        "--container-mode",
        "stock",
        "--config",
        config_path.to_str().unwrap(),
        launch.to_str().unwrap(),
    ]);
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", interception_so_path());
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let mut proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    let play_log = work_dir.path().join("play_log/latest");
    fixtures::wait_for_processes(&play_log, 2, Duration::from_secs(15));
    let events = play_log.join("interception/events.jsonl");

    let (status, state) = http(port, "GET", "/api/interception/events", None);
    assert_eq!(status, 200, "{state}");
    let state: serde_json::Value = serde_json::from_str(&state).unwrap();
    assert_eq!(state["available"], true, "{state}");
    assert_eq!(state["recording"], false, "off by default: {state}");
    std::thread::sleep(Duration::from_secs(2));
    assert!(
        !events.exists(),
        "nothing may be recorded before it is asked for"
    );

    // On.
    let (status, body) = http(
        port,
        "POST",
        "/api/interception/events",
        Some(r#"{"enabled":true}"#),
    );
    assert_eq!(status, 200, "{body}");
    std::thread::sleep(Duration::from_secs(3));
    let (_, state) = http(port, "GET", "/api/interception/events", None);
    let state: serde_json::Value = serde_json::from_str(&state).unwrap();
    assert_eq!(state["recording"], true, "{state}");
    assert!(state["records"].as_u64().unwrap() > 0, "{state}");

    // Off: the file is flushed and stops growing.
    let (status, body) = http(
        port,
        "POST",
        "/api/interception/events",
        Some(r#"{"enabled":false}"#),
    );
    assert_eq!(status, 200, "{body}");
    std::thread::sleep(Duration::from_millis(500));
    let first = event_lines(&events);
    assert!(
        first.iter().any(|l| l.contains(r#""r":"e""#)),
        "the first segment recorded no message: {first:?}"
    );
    std::thread::sleep(Duration::from_secs(2));
    assert_eq!(
        event_lines(&events).len(),
        first.len(),
        "events.jsonl grew while recording was off"
    );

    // On again: appended, and readable on its own.
    http(
        port,
        "POST",
        "/api/interception/events",
        Some(r#"{"enabled":true}"#),
    );
    std::thread::sleep(Duration::from_secs(3));
    assert!(
        proc.terminate(SHUTDOWN_GRACE).is_some(),
        "play_launch did not exit within {}s of SIGTERM",
        SHUTDOWN_GRACE.as_secs()
    );
    let all = event_lines(&events);
    assert!(
        all.len() > first.len(),
        "turning recording back on wrote nothing"
    );
    assert_eq!(
        &all[..first.len()],
        &first[..],
        "the earlier segment was rewritten"
    );
    let second = &all[first.len()..];
    assert!(
        second.iter().any(|l| l.contains(r#""r":"t""#)),
        "the second segment must name its topics again: {second:?}"
    );
    assert!(
        second.iter().any(|l| l.contains(r#""r":"e""#)),
        "the second segment recorded no message: {second:?}"
    );
}

/// The Health page's issue book, through its API: a deliberately mismatched
/// QoS pair (`qos_mismatch.launch.xml`, BEST_EFFORT publisher, RELIABLE
/// subscription) opens exactly one `qos_incompatible` issue for the topic —
/// not one per endpoint — and the open is journalled to `health.jsonl`.
#[test]
fn test_health_reports_one_issue_per_incompatible_topic() {
    let env = fixtures::install_env();
    let launch =
        fixtures::test_workspace_path("simple_test").join("launch/qos_mismatch.launch.xml");
    let work_dir = tempfile::TempDir::new().expect("failed to create work dir");
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--interception",
        "on",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-monitoring",
        "--disable-diagnostics",
        "--container-mode",
        "stock",
        launch.to_str().unwrap(),
    ]);
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", interception_so_path());
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let mut proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");
    let play_log = work_dir.path().join("play_log/latest");
    fixtures::wait_for_processes(&play_log, 2, Duration::from_secs(15));

    // The pair is judged once both endpoints and their QoS are known.
    let deadline = std::time::Instant::now() + POLL_DEADLINE;
    let issues = loop {
        let (status, body) = http(port, "GET", "/api/health/issues", None);
        assert_eq!(status, 200, "{body}");
        let snap: serde_json::Value = serde_json::from_str(&body).unwrap();
        let qos: Vec<serde_json::Value> = snap["open"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|i| i["kind"] == "qos_incompatible")
            .cloned()
            .collect();
        if !qos.is_empty() || std::time::Instant::now() > deadline {
            break qos;
        }
        std::thread::sleep(Duration::from_millis(500));
    };
    assert!(
        proc.terminate(SHUTDOWN_GRACE).is_some(),
        "play_launch did not exit within {}s of SIGTERM",
        SHUTDOWN_GRACE.as_secs()
    );

    assert_eq!(issues.len(), 1, "one issue per topic: {issues:?}");
    let issue = &issues[0];
    assert_eq!(issue["severity"], "error");
    assert_eq!(issue["subject"]["name"], "/qos_test");
    assert!(
        issue["detail"].as_str().unwrap().contains("reliability"),
        "{issue}"
    );

    let journal = std::fs::read_to_string(play_log.join("health.jsonl")).expect("health.jsonl");
    assert!(
        journal
            .lines()
            .any(|l| l.contains(r#""event":"open""#) && l.contains("qos_incompatible:/qos_test")),
        "{journal}"
    );
}

/// Exits reach the Health page with their signal (W3): a process that
/// segfaults and is respawned becomes a crash loop, one that aborts with
/// respawn off stays down, and `/api/nodes` carries each member's last exit.
#[test]
fn test_health_reports_crash_loops_and_members_that_stay_down() {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("simple_test").join("launch/crash_loop.launch.xml");
    let work_dir = tempfile::TempDir::new().expect("failed to create work dir");
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-monitoring",
        "--disable-diagnostics",
        launch.to_str().unwrap(),
    ]);
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    let deadline = std::time::Instant::now() + POLL_DEADLINE;
    let (kinds, issues) = loop {
        std::thread::sleep(Duration::from_millis(500));
        let (status, body) = http(port, "GET", "/api/health/issues", None);
        if status != 200 {
            assert!(
                std::time::Instant::now() < deadline,
                "the web UI on port {port} stopped answering"
            );
            continue;
        }
        let snap: serde_json::Value = serde_json::from_str(&body).unwrap();
        let open = snap["open"].as_array().cloned().unwrap_or_default();
        let kinds: Vec<String> = open
            .iter()
            .map(|i| i["kind"].as_str().unwrap().to_string())
            .collect();
        if (kinds.contains(&"crash_loop".to_string()) && kinds.contains(&"down".to_string()))
            || std::time::Instant::now() > deadline
        {
            break (kinds, open);
        }
    };
    let (_, nodes) = http(port, "GET", "/api/nodes", None);
    drop(proc);

    assert!(kinds.contains(&"crash_loop".to_string()), "{issues:?}");
    assert!(kinds.contains(&"down".to_string()), "{issues:?}");
    let detail = |kind: &str| {
        issues
            .iter()
            .find(|i| i["kind"] == kind)
            .map(|i| i["detail"].as_str().unwrap().to_string())
            .unwrap()
    };
    assert!(
        detail("crash_loop").contains("SIGSEGV"),
        "{}",
        detail("crash_loop")
    );
    assert!(detail("down").contains("SIGABRT"), "{}", detail("down"));
    assert!(
        !issues.iter().any(|i| i["subject"]["name"] == "talker"),
        "the healthy talker raised an issue: {issues:?}"
    );

    let nodes: serde_json::Value = serde_json::from_str(&nodes).unwrap();
    let signals: Vec<i64> = nodes
        .as_array()
        .unwrap()
        .iter()
        .filter_map(|n| n["last_exit"]["signal"].as_i64())
        .collect();
    assert!(signals.contains(&11), "SIGSEGV on /api/nodes: {signals:?}");
    assert!(signals.contains(&6), "SIGABRT on /api/nodes: {signals:?}");
}

/// Log watching (W4): a process writing ERROR lines with a changing counter
/// shows on the Health page as an error burst, and under Logs as ONE
/// signature with a count — not one row per counter value.
#[test]
fn test_health_reports_an_error_burst_with_its_signature() {
    let env = fixtures::install_env();
    let launch =
        fixtures::test_workspace_path("simple_test").join("launch/error_logger.launch.xml");
    let work_dir = tempfile::TempDir::new().expect("failed to create work dir");
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-monitoring",
        "--disable-diagnostics",
        launch.to_str().unwrap(),
    ]);
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    let deadline = std::time::Instant::now() + POLL_DEADLINE;
    let snap = loop {
        std::thread::sleep(Duration::from_millis(500));
        let (status, body) = http(port, "GET", "/api/health/issues", None);
        if status != 200 {
            assert!(
                std::time::Instant::now() < deadline,
                "the web UI on port {port} stopped answering"
            );
            continue;
        }
        let snap: serde_json::Value = serde_json::from_str(&body).unwrap();
        let burst = snap["open"]
            .as_array()
            .unwrap()
            .iter()
            .any(|i| i["kind"] == "error_burst");
        if burst || std::time::Instant::now() > deadline {
            break snap;
        }
    };
    drop(proc);

    let burst = snap["open"]
        .as_array()
        .unwrap()
        .iter()
        .find(|i| i["kind"] == "error_burst")
        .unwrap_or_else(|| panic!("no error_burst: {snap}"));
    assert!(
        burst["detail"]
            .as_str()
            .unwrap()
            .contains("lost connection to sensor"),
        "{burst}"
    );

    let logs = snap["logs"].as_array().unwrap();
    let member = logs
        .iter()
        .find(|l| l["name"] == "error_logger")
        .unwrap_or_else(|| panic!("error_logger not under Logs: {logs:?}"));
    let errors: Vec<&serde_json::Value> = member["signatures"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|s| s["level"] == "error")
        .collect();
    assert_eq!(
        errors.len(),
        1,
        "one signature for every counter value: {errors:?}"
    );
    assert!(errors[0]["count"].as_u64().unwrap() > 10, "{errors:?}");
}

/// #264: a run writes `interception/discovery.json`, an upper bound on how
/// long discovery took per volatile subscription. On the 20 Hz stamped
/// probe topic each subscriber is bounded by its first sample's publish,
/// and the bound is a real time (non-negative, under the run).
#[test]
fn a_run_records_an_upper_bound_on_discovery_per_subscription() {
    let config = r#"
interception:
  enabled: true
  stats: true
"#;
    let work_dir = run_launch_with_config(
        "launch/latency_probe.launch.xml",
        config,
        Duration::from_secs(6),
    );
    let path = work_dir
        .path()
        .join("play_log/latest/interception/discovery.json");
    assert!(
        wait_for_file(&path, Duration::from_secs(5)),
        "discovery.json not found at {}",
        path.display()
    );
    let body = std::fs::read_to_string(&path).unwrap();
    let file: serde_json::Value = serde_json::from_str(&body).expect("invalid JSON");
    assert_eq!(file["format"], 1, "{body}");
    let probe: Vec<&serde_json::Value> = file["subscriptions"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|r| r["topic"] == "/latency_probe")
        .collect();
    assert!(!probe.is_empty(), "no probe subscription bounded: {body}");
    for r in probe {
        assert_eq!(r["how"], "first_sample_publish", "{r}");
        let ms = r["bound_ms"].as_f64().unwrap();
        assert!((0.0..60_000.0).contains(&ms), "{r}");
    }
}

/// Delivery latency (W5): on one 20 Hz topic, a subscription that sleeps
/// 150 ms per message takes messages hundreds of milliseconds after their
/// publish and is reported, on Entities and as a Health issue; one that keeps
/// up shows a low latency and is not reported.
#[test]
fn test_delivery_latency_separates_a_slow_subscriber_from_a_fast_one() {
    let env = fixtures::install_env();
    let launch =
        fixtures::test_workspace_path("simple_test").join("launch/latency_probe.launch.xml");
    let work_dir = tempfile::TempDir::new().expect("failed to create work dir");
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--interception",
        "on",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-monitoring",
        "--disable-diagnostics",
        launch.to_str().unwrap(),
    ]);
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", interception_so_path());
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    let sub_row = |rows: &[serde_json::Value], node: &str| -> Option<serde_json::Value> {
        rows.iter()
            .find(|r| {
                r["node"] == node && r["direction"] == "sub" && r["topic"] == "/latency_probe"
            })
            .cloned()
    };
    let deadline = std::time::Instant::now() + POLL_DEADLINE;
    let (rows, issues) = loop {
        std::thread::sleep(Duration::from_millis(1000));
        let (s1, entities) = http(port, "GET", "/api/entities", None);
        let (s2, health) = http(port, "GET", "/api/health/issues", None);
        if s1 != 200 || s2 != 200 {
            assert!(
                std::time::Instant::now() < deadline,
                "the web UI on port {port} stopped answering"
            );
            continue;
        }
        let rows: Vec<serde_json::Value> = serde_json::from_str::<serde_json::Value>(&entities)
            .unwrap()["rows"]
            .as_array()
            .cloned()
            .unwrap_or_default();
        let issues: Vec<serde_json::Value> = serde_json::from_str::<serde_json::Value>(&health)
            .unwrap()["open"]
            .as_array()
            .cloned()
            .unwrap_or_default();
        // Wait for everything asserted below, not the first of it: the
        // Health issue and the Entities row's flag come from different
        // snapshots, and the flag needs 20 samples of its own, so under load
        // the issue can open while the row still has 17 (#136's gate).
        let reported = issues.iter().any(|i| i["kind"] == "delivery_latency");
        let flagged = sub_row(&rows, "/latency_slow").is_some_and(|r| {
            r["flags"]
                .as_array()
                .is_some_and(|f| f.iter().any(|f| f["code"] == "delivery_latency"))
        });
        let fast_timed = sub_row(&rows, "/latency_fast")
            .is_some_and(|r| r["latency"]["p50_ms"].as_f64().is_some());
        if (reported && flagged && fast_timed) || std::time::Instant::now() > deadline {
            break (rows, issues);
        }
    };
    drop(proc);

    let slow = sub_row(&rows, "/latency_slow").unwrap_or_else(|| panic!("no slow row: {rows:?}"));
    let fast = sub_row(&rows, "/latency_fast").unwrap_or_else(|| panic!("no fast row: {rows:?}"));
    let p99 = |r: &serde_json::Value| r["latency"]["p99_ms"].as_f64();
    assert!(p99(&slow).is_some_and(|p| p >= 100.0), "slow: {slow}");
    // Its p50: one late message right after discovery can be its p99.
    assert!(
        fast["latency"]["p50_ms"].as_f64().is_some_and(|p| p < 20.0),
        "fast: {fast}"
    );
    let codes = |r: &serde_json::Value| -> Vec<String> {
        r["flags"]
            .as_array()
            .unwrap()
            .iter()
            .map(|f| f["code"].as_str().unwrap().to_string())
            .collect()
    };
    assert!(
        codes(&slow).contains(&"delivery_latency".to_string()),
        "{slow}"
    );
    assert!(
        !codes(&fast).contains(&"delivery_latency".to_string()),
        "{fast}"
    );

    let latency: Vec<&serde_json::Value> = issues
        .iter()
        .filter(|i| i["kind"] == "delivery_latency")
        .collect();
    assert_eq!(latency.len(), 1, "only the slow one: {latency:?}");
    assert!(
        latency[0]["subject"]["name"]
            .as_str()
            .unwrap()
            .contains("/latency_probe"),
        "{latency:?}"
    );
}

/// Carried edges (phase 88 C1): a stamp two nodes pass on forms one chain
/// of three topics; a node that restamps forms no edge; a node re-sending a
/// stamp it took once is reported as `stale_stamp`, and `chains.json` lands
/// in the bundle.
#[test]
fn test_triggered_edges_form_a_chain_and_an_old_stamp_is_reported() {
    // Also phase 88 C2: a timer node's inputs are sampled edges, never
    // carried ones; and C3: each topic's data age, from where its data began.
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("simple_test").join("launch/chain_probe.launch.xml");
    // Kept under tmp/test-failures/ when the test fails (#330): the run's
    // play_log says whether the probes started, published and were
    // intercepted, which the launcher log tail alone did not.
    let work_dir = fixtures::WorkDir::new("interception-triggered_edges");
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--interception",
        "on",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-monitoring",
        "--disable-diagnostics",
        launch.to_str().unwrap(),
    ]);
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", interception_so_path());
    // Kept, not discarded: when no chain forms (#0094: once under the full
    // suite, `chains.json` empty after 90 s), the launcher's log is what
    // says whether the nodes started and the interceptor loaded.
    let log_path = work_dir.path().join("play_launch.out");
    cmd.stdout(Stdio::from(std::fs::File::create(&log_path).unwrap()));
    cmd.stderr(Stdio::from(
        std::fs::File::create(work_dir.path().join("play_launch.err")).unwrap(),
    ));
    let proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    let deadline = std::time::Instant::now() + POLL_DEADLINE;
    let (chains, issues, answer) = loop {
        std::thread::sleep(Duration::from_millis(1000));
        let (s1, chains) = http(port, "GET", "/api/chains", None);
        let (s2, health) = http(port, "GET", "/api/health/issues", None);
        if s1 != 200 || s2 != 200 {
            assert!(
                std::time::Instant::now() < deadline,
                "the web UI on port {port} stopped answering"
            );
            continue;
        }
        let chains: serde_json::Value = serde_json::from_str(&chains).unwrap();
        let issues: Vec<serde_json::Value> = serde_json::from_str::<serde_json::Value>(&health)
            .unwrap()["open"]
            .as_array()
            .cloned()
            .unwrap_or_default();
        let chained = chains["chains"]
            .as_array()
            .is_some_and(|c| c.iter().any(|c| c["topics"].as_array().unwrap().len() == 3));
        let stale = issues.iter().any(|i| i["kind"] == "stale_stamp");
        let fused = chains["sampled"].as_array().map_or(0, |s| {
            s.iter().filter(|e| e["to"] == "/chain/fused").count()
        });
        let aged = chains["ages"].as_array().map_or(0, |a| {
            a.iter()
                .filter(|a| {
                    ["/chain/cmd", "/chain/restamped", "/chain/mode_out"]
                        .contains(&a["topic"].as_str().unwrap_or(""))
                })
                .count()
        });
        let (_, body) = http(
            port,
            "GET",
            "/api/chains/paths?from=/chain/raw&to=/chain/actuated",
            None,
        );
        let answer: serde_json::Value =
            serde_json::from_str(&body).unwrap_or(serde_json::Value::Null);
        let pathed = answer["paths"].as_array().is_some_and(|p| !p.is_empty())
            && !answer["sink_age"].is_null();
        if (chained && stale && fused >= 2 && aged == 3 && pathed)
            || std::time::Instant::now() > deadline
        {
            if !(chained && stale && fused >= 2 && aged == 3 && pathed) {
                // Whether the probes ever matched (#330).
                fixtures::record_discovery(
                    work_dir.path(),
                    &cmd,
                    &["/chain/raw", "/chain/cmd", "/chain/actuated"],
                );
            }
            break (chains, issues, answer);
        }
    };
    drop(proc);

    let topics: Vec<Vec<String>> = chains["chains"]
        .as_array()
        .unwrap()
        .iter()
        .map(|c| {
            c["topics"]
                .as_array()
                .unwrap()
                .iter()
                .map(|t| t.as_str().unwrap().to_string())
                .collect()
        })
        .collect();
    let launcher_log = || {
        let out = std::fs::read_to_string(&log_path).unwrap_or_default();
        let err =
            std::fs::read_to_string(work_dir.path().join("play_launch.err")).unwrap_or_default();
        let tail = |t: &str| {
            t.lines()
                .rev()
                .take(40)
                .collect::<Vec<_>>()
                .into_iter()
                .rev()
                .collect::<Vec<_>>()
                .join("\n")
        };
        format!(
            "--- play_launch stdout (tail) ---\n{}\n--- stderr (tail) ---\n{}",
            tail(&out),
            tail(&err)
        )
    };
    assert!(
        topics.contains(&vec![
            "/chain/raw".to_string(),
            "/chain/filtered".to_string(),
            "/chain/cmd".to_string()
        ]),
        "{chains}\n{}",
        launcher_log()
    );
    let edges = chains["edges"].as_array().unwrap();
    let edge = |to: &str| edges.iter().find(|e| e["to"] == to);
    assert_eq!(
        edge("/chain/filtered").map(|e| e["node"].clone()),
        Some(serde_json::json!("/chain_filter")),
        "{chains}"
    );
    assert!(
        edge("/chain/restamped").is_none(),
        "a restamp is no edge: {chains}"
    );
    assert!(edge("/chain/fused").is_none(), "nothing carried: {chains}");

    // Sampled: the restamping relay from its one input, the timer node from
    // both of its inputs, each with a share of the output.
    let sampled = chains["sampled"].as_array().unwrap();
    let into = |to: &str| -> Vec<&serde_json::Value> {
        sampled.iter().filter(|e| e["to"] == to).collect()
    };
    let restamped = into("/chain/restamped");
    assert_eq!(restamped.len(), 1, "{chains}");
    assert_eq!(restamped[0]["from"], "/chain/raw");
    assert_eq!(restamped[0]["node"], "/chain_restamp");
    let mut fused: Vec<(&str, f64)> = into("/chain/fused")
        .iter()
        .map(|e| (e["from"].as_str().unwrap(), e["share"].as_f64().unwrap()))
        .collect();
    fused.sort_by(|a, b| a.0.cmp(b.0));
    assert_eq!(
        fused.iter().map(|f| f.0).collect::<Vec<_>>(),
        ["/chain/mode_out", "/chain/raw"],
        "{chains}"
    );
    assert!(
        fused.iter().all(|f| f.1 > 0.0 && f.1 < 1.0),
        "each input has part of the output: {fused:?}"
    );
    // A carried edge is not stated again as sampled.
    assert!(into("/chain/filtered").is_empty(), "{chains}");

    // Data age: measured along carried hops, estimated across a sampled one,
    // and as old as the held stamp behind /chain/mode_out.
    let ages = chains["ages"].as_array().unwrap();
    let age = |t: &str| {
        ages.iter()
            .find(|a| a["topic"] == t)
            .unwrap_or_else(|| panic!("no age for {t}: {chains}"))
    };
    let f = |v: &serde_json::Value| v.as_f64().unwrap();
    let cmd = age("/chain/cmd");
    assert_eq!(cmd["source"], "/chain/raw", "{cmd}");
    assert_eq!(f(&cmd["estimated_share"]), 0.0, "{cmd}");
    assert!(f(&cmd["p50_ms"]) < 50.0, "{cmd}");
    let restamped = age("/chain/restamped");
    assert_eq!(restamped["source"], "/chain/raw", "{restamped}");
    assert_eq!(f(&restamped["estimated_share"]), 1.0, "{restamped}");
    let held = age("/chain/mode_out");
    assert_eq!(held["source"], "/chain/mode", "{held}");
    assert!(f(&held["p50_ms"]) > 1000.0, "{held}");
    assert!(
        ages.iter().all(|a| a["topic"] != "/chain/raw"),
        "a source has no age: {chains}"
    );

    // C4: the path through a restamping middle node is one sampled hop and
    // one carried hop, and the sink's age runs from the source.
    let path = &answer["paths"][0];
    let hops: Vec<(String, String)> = path["hops"]
        .as_array()
        .unwrap_or_else(|| panic!("no path: {answer}"))
        .iter()
        .map(|h| {
            (
                h["kind"].as_str().unwrap().to_string(),
                h["node"].as_str().unwrap().to_string(),
            )
        })
        .collect();
    assert_eq!(
        hops,
        [
            ("sampled".to_string(), "/chain_restamp".to_string()),
            ("triggered".to_string(), "/chain_actuate".to_string())
        ],
        "{answer}"
    );
    assert_eq!(
        (
            path["triggered_hops"].as_u64(),
            path["sampled_hops"].as_u64()
        ),
        (Some(1), Some(1))
    );
    assert_eq!(answer["version"], 2, "{answer}");
    // Format 1's name was kept for 0.25 only (phase 98 M6).
    assert!(path.get("carried_hops").is_none(), "{answer}");
    assert_eq!(answer["sink_age"]["source"], "/chain/raw", "{answer}");
    assert!(answer["budget"].is_null(), "no contract here: {answer}");

    let stale: Vec<&serde_json::Value> = issues
        .iter()
        .filter(|i| i["kind"] == "stale_stamp")
        .collect();
    assert_eq!(stale.len(), 1, "only the held stamp: {issues:?}");
    assert_eq!(stale[0]["subject"]["name"], "/chain/mode_out", "{stale:?}");

    let bundle = work_dir
        .path()
        .join("play_log/latest/interception/chains.json");
    assert!(
        wait_for_file(&bundle, Duration::from_secs(5)),
        "chains.json not written"
    );
    let written: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&bundle).expect("chains.json written"))
            .unwrap();
    assert!(
        !written["edges"].as_array().unwrap().is_empty(),
        "{written}"
    );
    assert_eq!(written["version"], 2, "phase 98 M6 format: {written}");
}

/// What a graph-probe run left, for a failed assertion (#198): the run's
/// `health.jsonl`, its own log's health lines, the nodes' stderr, and the
/// stranger's state. A run that saw neither the stranger nor the near miss
/// says here whether the graph was read at all.
fn graph_probe_diagnosis(
    bundle: &std::path::Path,
    stranger: &mut ManagedProcess,
    stranger_err: &std::path::Path,
) -> String {
    let read = |p: std::path::PathBuf| std::fs::read_to_string(p).unwrap_or_default();
    let tail = |s: String, n: usize| {
        let lines: Vec<&str> = s.lines().collect();
        lines[lines.len().saturating_sub(n)..].join("\n")
    };
    let health_log: Vec<String> = read(bundle.join("play_launch.log"))
        .lines()
        .filter(|l| l.contains("health"))
        .map(str::to_string)
        .collect();
    let mut out = format!(
        "\n--- health.jsonl ---\n{}\n--- play_launch.log, health lines (last 40) ---\n{}",
        tail(read(bundle.join("health.jsonl")), 60),
        tail(health_log.join("\n"), 40),
    );
    for node in ["nm_pub", "nm_sub"] {
        out.push_str(&format!(
            "\n--- node/{node}/err (last 20) ---\n{}",
            tail(read(bundle.join("node").join(node).join("err")), 20)
        ));
    }
    out.push_str(&format!(
        "\n--- stranger: {} ---\n{}",
        match stranger.try_wait() {
            Some(s) => format!("exited, {s}"),
            None => "running".to_string(),
        },
        tail(read(stranger_err.to_path_buf()), 20)
    ));
    out
}

/// Run `graph_probe.launch.xml` with a node started outside it on the same
/// domain, and return the open Health issues once the near miss and the
/// stranger are reported (or at the deadline), with what the run left when
/// either is not (#198).
fn graph_probe_issues(interception: bool) -> (Vec<serde_json::Value>, String) {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("simple_test").join("launch/graph_probe.launch.xml");
    let script = fixtures::test_workspace_path("simple_test").join("scripts/graph_probe.py");
    let work_dir = tempfile::TempDir::new().expect("failed to create work dir");
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--interception",
        if interception { "on" } else { "off" },
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-monitoring",
        "--disable-diagnostics",
        launch.to_str().unwrap(),
    ]);
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", interception_so_path());
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let domain = cmd
        .get_envs()
        .find(|(k, _)| *k == "ROS_DOMAIN_ID")
        .and_then(|(_, v)| v)
        .unwrap()
        .to_owned();
    let proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    let mut stranger = std::process::Command::new("python3");
    fixtures::apply_test_env(&mut stranger, &env);
    stranger.env("ROS_DOMAIN_ID", &domain);
    stranger.args([script.to_str().unwrap(), "stranger"]);
    stranger.stdout(Stdio::null());
    let stranger_err = work_dir.path().join("stranger.err");
    stranger.stderr(std::fs::File::create(&stranger_err).unwrap());
    let mut stranger = ManagedProcess::spawn(&mut stranger).expect("failed to spawn stranger");

    // #198: the issues come only from completed graph reads (one every 10
    // s; a near miss needs two), so the wait is counted in reads, not in
    // seconds: a slow runner whose reads lag is waited for. It gives up once
    // GRAPH_READS_ENOUGH reads have completed since the stranger was
    // started, or, if reads stop completing, at GRAPH_STALL_DEADLINE.
    const GRAPH_READS_ENOUGH: u64 = 6;
    const GRAPH_STALL_DEADLINE: Duration = Duration::from_secs(300);
    let started = std::time::Instant::now();
    let mut reads_from: Option<u64> = None;
    let (issues, graph) = loop {
        std::thread::sleep(Duration::from_millis(1000));
        let (status, body) = http(port, "GET", "/api/health/issues", None);
        if status != 200 {
            assert!(
                started.elapsed() < POLL_DEADLINE,
                "the web UI on port {port} stopped answering"
            );
            continue;
        }
        let snap: serde_json::Value = serde_json::from_str(&body).unwrap();
        let open: Vec<serde_json::Value> = snap["open"].as_array().cloned().unwrap_or_default();
        let graph = snap["graph"].clone();
        let completed = graph["completed"].as_u64().unwrap_or(0);
        let from = *reads_from.get_or_insert(completed);
        let has = |k: &str| open.iter().any(|i| i["kind"] == k);
        if (has("near_miss_topic") && has("foreign_node"))
            || completed >= from + GRAPH_READS_ENOUGH
            || started.elapsed() > GRAPH_STALL_DEADLINE
        {
            break (open, graph);
        }
    };
    let has = |k: &str| issues.iter().any(|i| i["kind"] == k);
    // The issues come from a completed read, which the snapshot counts.
    assert!(
        graph["completed"].as_u64().is_some(),
        "the Health snapshot carries no graph read counts: {graph}"
    );
    let diagnosis = if has("near_miss_topic") && has("foreign_node") {
        String::new()
    } else {
        format!(
            "\n--- graph reads after {} s: {graph} ---{}",
            started.elapsed().as_secs(),
            graph_probe_diagnosis(
                &work_dir.path().join("play_log/latest"),
                &mut stranger,
                &stranger_err,
            )
        )
    };
    drop(stranger);
    drop(proc);
    (issues, diagnosis)
}

fn issues_of<'a>(issues: &'a [serde_json::Value], kind: &str) -> Vec<&'a serde_json::Value> {
    issues.iter().filter(|i| i["kind"] == kind).collect()
}

/// The ROS graph against the run (W6), with interception naming every node
/// of the run: the stranger is reported by name, and the subscription to a
/// typo of a published topic is a near miss naming the published one.
#[test]
fn test_health_compares_the_graph_with_the_run() {
    let (issues, why) = graph_probe_issues(true);
    let foreign = issues_of(&issues, "foreign_node");
    assert_eq!(foreign.len(), 1, "{issues:?}{why}");
    assert_eq!(foreign[0]["subject"]["name"], "/stranger", "{foreign:?}");

    let near = issues_of(&issues, "near_miss_topic");
    assert_eq!(near.len(), 1, "{issues:?}{why}");
    assert_eq!(near[0]["subject"]["name"], "/near_miss/pointz");
    let detail = near[0]["detail"].as_str().unwrap();
    assert!(detail.contains("`/near_miss/points`"), "{detail}");
    assert!(detail.contains("/nm_sub"), "{detail}");
    assert!(issues_of(&issues, "missing_node").is_empty(), "{issues:?}");
}

/// The same without interception: an executable's node has no name the run
/// can know, so the stranger is reported as the namespace's excess, and says
/// how to name them.
#[test]
fn test_health_counts_unnamed_nodes_by_namespace_without_interception() {
    let (issues, why) = graph_probe_issues(false);
    let foreign = issues_of(&issues, "foreign_node");
    assert_eq!(foreign.len(), 1, "{issues:?}{why}");
    assert_eq!(
        foreign[0]["subject"]["name"], "/ (1 unaccounted)",
        "{foreign:?}"
    );
    assert!(
        foreign[0]["detail"]
            .as_str()
            .unwrap()
            .contains("--interception on"),
        "{foreign:?}"
    );
    assert_eq!(
        issues_of(&issues, "near_miss_topic").len(),
        1,
        "{issues:?}{why}"
    );
}

/// Run `graph_participant.launch.xml` without interception, load a
/// composable into its container from outside the launch as `/pair/sidecar`,
/// start `/pair/stranger` outside it, and return the open Health issues
/// after a few graph reads, with the graph read counts.
fn participant_probe_issues(config: Option<&Path>) -> (Vec<serde_json::Value>, serde_json::Value) {
    let env = fixtures::install_env();
    let launch =
        fixtures::test_workspace_path("simple_test").join("launch/graph_participant.launch.xml");
    let script = fixtures::test_workspace_path("simple_test").join("scripts/graph_probe.py");
    let work_dir = tempfile::TempDir::new().expect("failed to create work dir");
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--interception",
        "off",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-monitoring",
        "--disable-diagnostics",
    ]);
    if let Some(config) = config {
        cmd.args(["--config", config.to_str().unwrap()]);
    }
    cmd.arg(launch.to_str().unwrap());
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let domain = cmd
        .get_envs()
        .find(|(k, _)| *k == "ROS_DOMAIN_ID")
        .and_then(|(_, v)| v)
        .unwrap()
        .to_owned();
    let proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    // Load the sidecar once the container answers.
    let started = std::time::Instant::now();
    loop {
        let mut load = std::process::Command::new("ros2");
        fixtures::apply_test_env(&mut load, &env);
        load.env("ROS_DOMAIN_ID", &domain);
        // `--no-daemon`: each try discovers the container afresh. Through
        // the ros2 daemon, whose node cache is per domain and can lag a
        // container just started, a loaded host saw "Unable to find
        // container node" for the whole wait.
        load.args([
            "component",
            "load",
            "--no-daemon",
            "/pair/pair_container",
            "composition",
            "composition::Listener",
            "--node-name",
            "sidecar",
            "--node-namespace",
            "/pair",
        ]);
        let out = load.output().expect("failed to run ros2 component load");
        if out.status.success() {
            break;
        }
        assert!(
            started.elapsed() < POLL_DEADLINE,
            "ros2 component load never succeeded: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        std::thread::sleep(Duration::from_millis(1000));
    }

    let mut stranger = std::process::Command::new("python3");
    fixtures::apply_test_env(&mut stranger, &env);
    stranger.env("ROS_DOMAIN_ID", &domain);
    stranger.args([script.to_str().unwrap(), "pair_stranger"]);
    stranger.stdout(Stdio::null());
    stranger.stderr(Stdio::null());
    let stranger = ManagedProcess::spawn(&mut stranger).expect("failed to spawn stranger");

    // Counted in graph reads, as in graph_probe_issues (#198): the stranger
    // and the sidecar are both in the graph within a few reads.
    const GRAPH_READS_ENOUGH: u64 = 6;
    const GRAPH_STALL_DEADLINE: Duration = Duration::from_secs(300);
    let started = std::time::Instant::now();
    let mut reads_from: Option<u64> = None;
    let (issues, graph) = loop {
        std::thread::sleep(Duration::from_millis(1000));
        let (status, body) = http(port, "GET", "/api/health/issues", None);
        if status != 200 {
            assert!(
                started.elapsed() < POLL_DEADLINE,
                "the web UI on port {port} stopped answering"
            );
            continue;
        }
        let snap: serde_json::Value = serde_json::from_str(&body).unwrap();
        let open: Vec<serde_json::Value> = snap["open"].as_array().cloned().unwrap_or_default();
        let graph = snap["graph"].clone();
        let completed = graph["completed"].as_u64().unwrap_or(0);
        let from = *reads_from.get_or_insert(completed);
        if completed >= from + GRAPH_READS_ENOUGH || started.elapsed() > GRAPH_STALL_DEADLINE {
            break (open, graph);
        }
    };
    drop(stranger);
    drop(proc);
    (issues, graph)
}

/// Nodes grouped by DDS participant (#271): a composable loaded into the
/// run's container from outside the launch is in no record of the run, but
/// it shares the container's participant, so only the stranger started in
/// `/pair` outside the launch is foreign. Without the grouping the issue
/// would read `/pair (2 unaccounted)`.
#[test]
fn test_health_groups_a_process_nodes_by_participant() {
    let (issues, graph) = participant_probe_issues(None);
    let foreign = issues_of(&issues, "foreign_node");
    assert_eq!(foreign.len(), 1, "{issues:?}\n--- graph reads: {graph} ---");
    assert_eq!(
        foreign[0]["subject"]["name"], "/pair/stranger",
        "{foreign:?}"
    );
}

/// `health.ignore` reaches the Health task (#271): a rule naming the
/// stranger hides the one `foreign_node` the run would otherwise report.
#[test]
fn test_health_ignore_hides_the_named_condition() {
    let dir = tempfile::TempDir::new().expect("failed to create config dir");
    let config = dir.path().join("config.yaml");
    std::fs::write(
        &config,
        "health:\n  ignore:\n    - kind: foreign_node\n      subject: '/pair/stranger'\n",
    )
    .unwrap();
    let (issues, graph) = participant_probe_issues(Some(&config));
    assert!(
        issues_of(&issues, "foreign_node").is_empty(),
        "{issues:?}\n--- graph reads: {graph} ---"
    );
    assert!(
        graph["completed"].as_u64().unwrap_or(0) > 0,
        "no graph read completed: {graph}"
    );
}

/// The startup timeline (W7): in a container loading a composable whose
/// constructor takes 3 s beside one that loads at once, the slow one is the
/// last ready — the member that set the startup time — and the timeline is
/// written to the bundle at startup complete.
#[test]
fn test_startup_timeline_names_the_slow_constructor() {
    let env = fixtures::install_env();
    let launch =
        fixtures::test_workspace_path("parallel_loading").join("launch/mixed_fast_slow.launch.xml");
    let work_dir = tempfile::TempDir::new().expect("failed to create work dir");
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--interception",
        "on",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-monitoring",
        "--disable-diagnostics",
        "--container-mode",
        "isolated",
        launch.to_str().unwrap(),
    ]);
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", interception_so_path());
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    let deadline = std::time::Instant::now() + POLL_DEADLINE;
    let t = loop {
        std::thread::sleep(Duration::from_millis(1000));
        let (status, body) = http(port, "GET", "/api/startup", None);
        if status != 200 {
            assert!(
                std::time::Instant::now() < deadline,
                "the web UI on port {port} stopped answering"
            );
            continue;
        }
        let t: serde_json::Value = serde_json::from_str(&body).unwrap();
        if !t["complete_ms"].is_null() || std::time::Instant::now() > deadline {
            break t;
        }
    };
    let play_log = work_dir.path().join("play_log/latest");
    let written = std::fs::read_to_string(play_log.join("startup_timeline.json"));
    drop(proc);

    assert!(!t["complete_ms"].is_null(), "startup never completed: {t}");
    let rows = t["rows"].as_array().unwrap();
    let row = |name: &str| {
        rows.iter()
            .find(|r| r["name"].as_str().is_some_and(|n| n.contains(name)))
            .unwrap_or_else(|| panic!("no {name} row: {t}"))
    };
    let slow = row("slow_node");
    let fast = row("fast_talker");
    assert_eq!(t["last_ready"], slow["id"], "{t}");
    assert_eq!(slow["kind"], "composable");
    let load = |r: &serde_json::Value| {
        r["loaded_ms"].as_u64().unwrap() - r["load_started_ms"].as_u64().unwrap()
    };
    assert!(load(slow) >= 3000, "SlowLoader waits 3 s: {slow}");
    assert!(load(fast) < 3000, "{fast}");
    assert!(
        row("mixed_container")["spawned_ms"].as_u64().is_some(),
        "{t}"
    );

    let written: serde_json::Value =
        serde_json::from_str(&written.expect("startup_timeline.json")).unwrap();
    assert_eq!(written["last_ready"], slow["id"]);
}

/// Host checks (§L of `big-system-observability.md`): a `CYCLONEDDS_URI`
/// beside the default RMW is reported as read by nothing, and the page's
/// host facts carry what the middleware setup is.
#[test]
fn test_health_reports_a_dds_config_the_rmw_does_not_read() {
    let env = fixtures::install_env();
    let launch =
        fixtures::test_workspace_path("simple_test").join("launch/error_logger.launch.xml");
    let work_dir = tempfile::TempDir::new().expect("failed to create work dir");
    let cyclone = work_dir.path().join("cyclonedds.xml");
    std::fs::write(
        &cyclone,
        r#"<CycloneDDS><Domain><Internal><SocketReceiveBufferSize min="10MB"/></Internal></Domain></CycloneDDS>"#,
    )
    .unwrap();
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-monitoring",
        "--disable-diagnostics",
        launch.to_str().unwrap(),
    ]);
    cmd.env_remove("RMW_IMPLEMENTATION");
    cmd.env("CYCLONEDDS_URI", format!("file://{}", cyclone.display()));
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    let deadline = std::time::Instant::now() + POLL_DEADLINE;
    let snap = loop {
        std::thread::sleep(Duration::from_millis(500));
        let (status, body) = http(port, "GET", "/api/health/issues", None);
        if status != 200 {
            assert!(
                std::time::Instant::now() < deadline,
                "the web UI on port {port} stopped answering"
            );
            continue;
        }
        let snap: serde_json::Value = serde_json::from_str(&body).unwrap();
        let found = snap["open"]
            .as_array()
            .unwrap()
            .iter()
            .any(|i| i["kind"] == "rmw_config_ignored");
        if found || std::time::Instant::now() > deadline {
            break snap;
        }
    };
    drop(proc);

    let issue = snap["open"]
        .as_array()
        .unwrap()
        .iter()
        .find(|i| i["kind"] == "rmw_config_ignored")
        .unwrap_or_else(|| panic!("no rmw_config_ignored: {snap}"));
    assert!(
        issue["title"].as_str().unwrap().contains("CYCLONEDDS_URI"),
        "{issue}"
    );
    let host = &snap["host"];
    assert_eq!(host["rmw_is_default"], true, "{host}");
    assert_eq!(host["cyclone_rcvbuf_min"], 10 << 20, "{host}");
    assert!(host["disk_free"].as_u64().is_some(), "{host}");
}

/// Resource trends (K): a process that grows memory and open files steadily
/// is reported for both, with the window shortened to seconds.
#[test]
fn test_health_reports_a_member_that_keeps_growing() {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("simple_test").join("launch/leaker.launch.xml");
    let work_dir = tempfile::TempDir::new().expect("failed to create work dir");
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-diagnostics",
        launch.to_str().unwrap(),
    ]);
    cmd.env("PLAY_LAUNCH_RESOURCE_TREND_WINDOW_S", "20");
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    let deadline = std::time::Instant::now() + POLL_DEADLINE;
    let snap = loop {
        std::thread::sleep(Duration::from_millis(1000));
        let (status, body) = http(port, "GET", "/api/health/issues", None);
        if status != 200 {
            assert!(
                std::time::Instant::now() < deadline,
                "the web UI on port {port} stopped answering"
            );
            continue;
        }
        let snap: serde_json::Value = serde_json::from_str(&body).unwrap();
        let kinds: Vec<&str> = snap["open"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|i| i["kind"].as_str())
            .collect();
        if (kinds.contains(&"memory_growth") && kinds.contains(&"fd_growth"))
            || std::time::Instant::now() > deadline
        {
            break snap;
        }
    };
    drop(proc);

    let open = snap["open"].as_array().unwrap();
    for kind in ["memory_growth", "fd_growth"] {
        let i = open
            .iter()
            .find(|i| i["kind"] == kind)
            .unwrap_or_else(|| panic!("no {kind}: {snap}"));
        assert_eq!(i["subject"]["name"], "leaker", "{i}");
    }
    let leaker = snap["resources"]["members"]
        .as_array()
        .unwrap()
        .iter()
        .find(|m| m["name"] == "leaker")
        .unwrap_or_else(|| panic!("no leaker under resources: {snap}"));
    let per_min = leaker["rss_trend"]["per_min"].as_f64().unwrap();
    // 2 MiB every 0.4 s is 300 MiB a minute.
    assert!(per_min > 150.0 * 1048576.0, "{leaker}");
}

/// Parameters against the launch (J) and the time base (I): a launched value
/// the node never declared is reported as ignored; a value set at runtime
/// against the launch is drift; and with that `use_sim_time` flipped, the
/// run has nodes on two time bases and none publishing `/clock`.
#[test]
fn test_health_compares_running_parameters_with_the_launch() {
    let env = fixtures::install_env();
    let launch =
        fixtures::test_workspace_path("simple_test").join("launch/params_probe.launch.xml");
    let work_dir = tempfile::TempDir::new().expect("failed to create work dir");
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-monitoring",
        "--disable-diagnostics",
        launch.to_str().unwrap(),
    ]);
    cmd.env("PLAY_LAUNCH_PARAM_PROBE_DELAY_S", "4");
    // And again every 3 s: on a loaded host the parameter service can answer
    // the set below only after the first probe has run, and the drift would
    // then wait 10 min for the next one.
    cmd.env("PLAY_LAUNCH_PARAM_PROBE_PERIOD_S", "3");
    // The discovery limit asserted below is Fast DDS's; a caller's
    // RMW_IMPLEMENTATION (Cyclone has no limit by default) must not leak in
    // (#0076).
    cmd.env_remove("RMW_IMPLEMENTATION");
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    // Flip the talker's use_sim_time through play_launch's own API, once its
    // parameter service answers.
    let deadline = std::time::Instant::now() + POLL_DEADLINE;
    let body = r#"{"name":"use_sim_time","value":{"type":"Bool","value":true}}"#;
    loop {
        std::thread::sleep(Duration::from_millis(500));
        let (status, _) = http(
            port,
            "POST",
            "/api/nodes/node%3A%2Ftalker_p/parameters",
            Some(body),
        );
        if status == 200 {
            break;
        }
        assert!(
            std::time::Instant::now() < deadline,
            "could not set use_sim_time: {status}"
        );
    }

    let deadline = std::time::Instant::now() + POLL_DEADLINE;
    let snap = loop {
        std::thread::sleep(Duration::from_millis(1000));
        let (status, body) = http(port, "GET", "/api/health/issues", None);
        if status != 200 {
            assert!(
                std::time::Instant::now() < deadline,
                "the web UI on port {port} stopped answering"
            );
            continue;
        }
        let snap: serde_json::Value = serde_json::from_str(&body).unwrap();
        let kinds: Vec<String> = snap["open"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|i| i["kind"].as_str().map(String::from))
            .collect();
        let want = [
            "param_ignored",
            "param_drift",
            "sim_time_mixed",
            "sim_time_no_clock",
        ];
        if want.iter().all(|k| kinds.iter().any(|x| x == k)) || std::time::Instant::now() > deadline
        {
            break snap;
        }
    };
    drop(proc);

    let open = snap["open"].as_array().unwrap();
    let issue = |kind: &str| {
        open.iter()
            .find(|i| i["kind"] == kind)
            .unwrap_or_else(|| panic!("no {kind}: {snap}"))
    };
    let ignored = issue("param_ignored");
    assert_eq!(ignored["subject"]["name"], "/talker_p", "{ignored}");
    assert!(
        ignored["detail"]
            .as_str()
            .unwrap()
            .contains("publish_frequncy"),
        "{ignored}"
    );
    let drift = issue("param_drift");
    assert!(
        drift["detail"].as_str().unwrap().contains("use_sim_time"),
        "{drift}"
    );
    issue("sim_time_mixed");
    issue("sim_time_no_clock");
    assert!(
        open.iter()
            .all(|i| !(i["kind"] == "param_ignored" && i["subject"]["name"] == "/listener_p")),
        "the listener declares use_sim_time: {snap}"
    );

    // Discovery (N): two ROS processes, two participants, against Fast DDS's
    // 120 a domain.
    let d = &snap["discovery"];
    assert_eq!(d["participants"], 2, "{d}");
    assert_eq!(d["limit"], 120, "{d}");
}

/// `/clock` (I): read through the interceptor, a clock that jumps back is
/// reported, and one that stops while a node runs on sim time is a stall.
#[test]
fn test_health_reports_a_clock_that_goes_back_and_stops() {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("simple_test").join("launch/clock_probe.launch.xml");
    let work_dir = tempfile::TempDir::new().expect("failed to create work dir");
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--interception",
        "on",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-monitoring",
        "--disable-diagnostics",
        launch.to_str().unwrap(),
    ]);
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", interception_so_path());
    cmd.env("PLAY_LAUNCH_PARAM_PROBE_DELAY_S", "1");
    // `clock_stalled` needs a node known to be on sim time, which only a
    // probe that reached it says; on a loaded host the first probe can find
    // the parameter service not up yet, so ask again every 3 s.
    cmd.env("PLAY_LAUNCH_PARAM_PROBE_PERIOD_S", "3");
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    let deadline = std::time::Instant::now() + POLL_DEADLINE;
    let snap = loop {
        std::thread::sleep(Duration::from_millis(1000));
        let (status, body) = http(port, "GET", "/api/health/issues", None);
        if status != 200 {
            assert!(
                std::time::Instant::now() < deadline,
                "the web UI on port {port} stopped answering"
            );
            continue;
        }
        let snap: serde_json::Value = serde_json::from_str(&body).unwrap();
        let kinds: Vec<String> = snap["open"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|i| i["kind"].as_str().map(String::from))
            .collect();
        if (kinds.iter().any(|k| k == "clock_backwards")
            && kinds.iter().any(|k| k == "clock_stalled"))
            || std::time::Instant::now() > deadline
        {
            break snap;
        }
    };
    drop(proc);

    let open = snap["open"].as_array().unwrap();
    let back = open
        .iter()
        .find(|i| i["kind"] == "clock_backwards")
        .unwrap_or_else(|| panic!("no clock_backwards: {snap}"));
    assert!(
        back["title"].as_str().unwrap().contains("went back 9.98"),
        "a 10 s jump less one 20 ms step: {back}"
    );
    assert!(
        open.iter().any(|i| i["kind"] == "clock_stalled"),
        "no clock_stalled: {snap}"
    );
    let clock = &snap["params"]["clock"];
    assert!(clock["value_s"].as_f64().unwrap() > 90.0, "{clock}");
}

/// TF (H): read on publish by the interceptor, from C++ (tf2_ros's static
/// publisher) and from rclpy. A frame under two parents is an error, the
/// tree then has two roots, and a /tf edge that stops is stale.
#[test]
fn test_health_reads_the_tf_tree_as_published() {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("simple_test").join("launch/tf_probe.launch.xml");
    let work_dir = tempfile::TempDir::new().expect("failed to create work dir");
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--interception",
        "on",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-monitoring",
        "--disable-diagnostics",
        launch.to_str().unwrap(),
    ]);
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", interception_so_path());
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    let want = ["tf_two_parents", "tf_disconnected", "tf_stale"];
    let deadline = std::time::Instant::now() + POLL_DEADLINE;
    let snap = loop {
        std::thread::sleep(Duration::from_millis(1000));
        let (status, body) = http(port, "GET", "/api/health/issues", None);
        if status != 200 {
            assert!(
                std::time::Instant::now() < deadline,
                "the web UI on port {port} stopped answering"
            );
            continue;
        }
        let snap: serde_json::Value = serde_json::from_str(&body).unwrap();
        let kinds: Vec<String> = snap["open"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|i| i["kind"].as_str().map(String::from))
            .collect();
        if want.iter().all(|w| kinds.iter().any(|k| k == w)) || std::time::Instant::now() > deadline
        {
            break snap;
        }
    };
    drop(proc);

    let open = snap["open"].as_array().unwrap();
    for w in want {
        assert!(open.iter().any(|i| i["kind"] == w), "no {w}: {snap}");
    }
    let edges = snap["tf"]["edges"].as_array().unwrap();
    let edge = |p: &str, c: &str| {
        edges
            .iter()
            .find(|e| e["parent"] == p && e["child"] == c)
            .unwrap_or_else(|| panic!("no {p} -> {c}: {edges:?}"))
    };
    let from_cpp = edge("map", "base_link");
    assert_eq!(from_cpp["is_static"], true, "{from_cpp}");
    assert_eq!(from_cpp["publisher"], "/static_map_base", "{from_cpp}");
    let from_py = edge("base_link", "lidar");
    assert_eq!(from_py["is_static"], false, "{from_py}");
    assert!(
        from_py["changes"].as_u64().unwrap() > 10,
        "the value moves: {from_py}"
    );
}

/// Lifecycle activation on the startup timeline: an external manager (not
/// play_launch) configures a lifecycle node and then activates it; the
/// node's own TransitionEvents, read by the interceptor, put both on its row.
#[test]
fn test_startup_timeline_shows_lifecycle_activation() {
    let env = fixtures::install_env();
    let launch =
        fixtures::test_workspace_path("simple_test").join("launch/lifecycle_probe.launch.xml");
    let work_dir = tempfile::TempDir::new().expect("failed to create work dir");
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--interception",
        "on",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-monitoring",
        "--disable-diagnostics",
        launch.to_str().unwrap(),
    ]);
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", interception_so_path());
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    let deadline = std::time::Instant::now() + POLL_DEADLINE;
    let row = loop {
        std::thread::sleep(Duration::from_millis(1000));
        let (status, body) = http(port, "GET", "/api/startup", None);
        if status != 200 {
            assert!(
                std::time::Instant::now() < deadline,
                "the web UI on port {port} stopped answering"
            );
            continue;
        }
        let t: serde_json::Value = serde_json::from_str(&body).unwrap();
        let row = t["rows"]
            .as_array()
            .unwrap()
            .iter()
            .find(|r| r["name"] == "lc_talker")
            .cloned();
        let active = row.as_ref().is_some_and(|r| !r["active_ms"].is_null());
        if active || std::time::Instant::now() > deadline {
            break row.unwrap_or_else(|| panic!("no lc_talker row: {t}"));
        }
    };
    // #211: where the driver stopped, when the node never activated. It
    // prints each step, and bounds each call with a logged retry.
    let play_log = work_dir.path().join("play_log/latest");
    let why = if row["active_ms"].is_null() {
        let read = |p: &str| std::fs::read_to_string(play_log.join(p)).unwrap_or_default();
        format!(
            "\n--- lifecycle_driver status: {} ---\n--- its err ---\n{}\n--- its out ---\n{}\n\
             --- lc_talker err ---\n{}",
            match read("node/lifecycle_driver/status").trim() {
                "" => "still running".to_string(),
                s => s.to_string(),
            },
            read("node/lifecycle_driver/err"),
            read("node/lifecycle_driver/out"),
            read("node/lc_talker/err"),
        )
    } else {
        String::new()
    };
    drop(proc);

    let inactive = row["inactive_ms"]
        .as_u64()
        .unwrap_or_else(|| panic!("{row}{why}"));
    let active = row["active_ms"]
        .as_u64()
        .unwrap_or_else(|| panic!("{row}{why}"));
    assert!(
        active >= inactive + 900,
        "activated about a second after configure: {row}"
    );
}

/// Phase 95: service calls, end to end (`call_probe.launch.xml`). A server
/// that answers, one that takes a request and never answers, and one that
/// dies holding its first request, each with a client sending every 0.5 s.
///
/// - `calls.json` pairs every request with its response: the answered
///   client's requests are closed and their request legs timed; the other
///   two clients' requests stay open;
/// - Health opens `call_unanswered` for the deaf and the dead server's
///   clients (past the 10 s a client with no contract `timeout:` is judged
///   by) and never for the answered one;
/// - the hooks see the server side too: who took how many requests, and
///   whether the middleware filled each request's source timestamp.
#[test]
fn test_calls_unanswered_reach_health_and_request_legs_are_timed() {
    let config = r#"
interception:
  enabled: true
  stats: true
"#;
    // Health judges a call unanswered 10 s after it was sent, counted from
    // when the clients came up, which on a loaded host is late; so run until
    // both issues are open rather than for a fixed time.
    let work_dir = run_launch_until(
        "launch/call_probe.launch.xml",
        config,
        Duration::from_secs(15),
        |log| {
            let journal = std::fs::read_to_string(log.join("health.jsonl")).unwrap_or_default();
            ["silent", "dies"].iter().all(|n| {
                journal.lines().any(|l| {
                    l.contains(r#""event":"open""#)
                        && l.contains(&format!("call_unanswered:/calls/{n}_client"))
                })
            })
        },
    );
    let play_log = work_dir.path().join("play_log/latest");
    let path = play_log.join("interception/calls.json");
    assert!(
        wait_for_file(&path, Duration::from_secs(5)),
        "calls.json not found at {}",
        path.display()
    );
    let body = std::fs::read_to_string(&path).expect("calls.json");
    let snap: serde_json::Value = serde_json::from_str(&body).expect("calls.json parses");
    let client = |name: &str| -> &serde_json::Value {
        snap["clients"]
            .as_array()
            .unwrap()
            .iter()
            .find(|c| {
                c["node"] == format!("/calls/{name}_client")
                    && c["service"] == format!("/calls/{name}")
            })
            .unwrap_or_else(|| panic!("no client for /calls/{name}: {body}"))
    };
    let server = |name: &str| -> &serde_json::Value {
        snap["servers"]
            .as_array()
            .unwrap()
            .iter()
            .find(|s| {
                s["node"] == format!("/calls/{name}_server")
                    && s["service"] == format!("/calls/{name}")
            })
            .unwrap_or_else(|| panic!("no server for /calls/{name}: {body}"))
    };
    let n = |v: &serde_json::Value, k: &str| v[k].as_u64().unwrap_or_else(|| panic!("{k}: {v}"));

    let answered = client("answered");
    assert!(n(answered, "sent") >= 10, "{answered}");
    assert!(
        n(answered, "answered") + 1 >= n(answered, "sent"),
        "{answered}"
    );
    let leg = &answered["request_leg"];
    assert!(
        leg["n"].as_u64().unwrap_or(0) >= 5,
        "request legs timed: {answered}"
    );
    assert!(leg["max_ms"].as_f64().unwrap() < 1000.0, "{answered}");
    assert!(n(server("answered"), "responded") >= 10, "{body}");

    for name in ["silent", "dies"] {
        let c = client(name);
        assert_eq!(n(c, "answered"), 0, "{c}");
        assert!(n(c, "open") >= 10, "{c}");
        assert!(c["oldest_open_ms"].as_f64().unwrap() > 10_000.0, "{c}");
        // The server took exactly the request it then sat on or died with.
        assert_eq!(n(server(name), "taken"), 1, "{body}");
        assert_eq!(n(server(name), "responded"), 0, "{body}");
    }

    let journal = std::fs::read_to_string(play_log.join("health.jsonl")).expect("health.jsonl");
    let opened = |key: &str| {
        journal
            .lines()
            .any(|l| l.contains(r#""event":"open""#) && l.contains(key))
    };
    assert!(
        opened("call_unanswered:/calls/silent_client:/calls/silent"),
        "{journal}"
    );
    assert!(
        opened("call_unanswered:/calls/dies_client:/calls/dies"),
        "{journal}"
    );
    assert!(
        !journal.contains("call_unanswered:/calls/answered_client"),
        "{journal}"
    );
}
