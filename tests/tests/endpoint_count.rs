//! rlm register K36 at run time: how often a node creates one endpoint
//! (`count`, `created`), judged from the interceptor's creations and the
//! node's own first spin (#66).
//!
//! The node is `fixtures/simple_test/scripts/k36_gate.py`, which creates its
//! subscription on `/k36_in` as many times as it is told, before or after its
//! first spin, optionally behind a tf listener that spins a node of its own
//! from the start.

use play_launch_tests::{fixtures, process::ManagedProcess};
use std::{
    path::PathBuf,
    process::{Command, Stdio},
    time::Duration,
};

fn interception_so_path() -> Option<PathBuf> {
    ["release", "debug"]
        .into_iter()
        .map(|p| {
            fixtures::repo_root().join(format!(
                "src/play_launch_interception/target/{p}/libplay_launch_interception.so"
            ))
        })
        .find(|p| p.is_file())
}

/// Run the gate with the launch arguments `gate_args` (`subs:=2 tf:=yes`)
/// under a contract whose subscriber line is
/// `sub`, and return the violations' rule ids and messages.
fn run(gate_args: &str, sub: &str, tag: &str) -> Option<Vec<(String, String)>> {
    run_with(
        gate_args,
        &format!(
            "nodes:\n  /k36_gate:\n    sub:\n      k36_in: {sub}\n\
             topics:\n  /k36_in:\n    type: std_msgs/msg/String\n    external: pub\n    \
             sub: [/k36_gate/k36_in]\n"
        ),
        tag,
    )
}

/// As [`run`], with the whole contract.
fn run_with(gate_args: &str, contract: &str, tag: &str) -> Option<Vec<(String, String)>> {
    let env = fixtures::install_env();
    if env.is_empty() {
        eprintln!("SKIP: endpoint_count/{tag}: ROS env not available");
        return None;
    }
    let Some(so) = interception_so_path() else {
        eprintln!("SKIP: endpoint_count/{tag}: run `just build-interception` first");
        return None;
    };
    let work = tempfile::TempDir::new().expect("tempdir");
    let launch_dir = work.path().join("contracts/_/launch");
    std::fs::create_dir_all(&launch_dir).unwrap();
    std::fs::write(launch_dir.join("k36_gate.contract.yaml"), contract).unwrap();

    let mut cmd = Command::new(fixtures::play_launch_bin());
    cmd.env_clear();
    cmd.envs(&env);
    cmd.env("ROS_DOMAIN_ID", fixtures::next_domain_id().to_string());
    let fastdds = fixtures::repo_root().join("tests/fixtures/fastdds_no_shm.xml");
    if fastdds.is_file() {
        cmd.env("FASTRTPS_DEFAULT_PROFILES_FILE", &fastdds);
    }
    cmd.current_dir(work.path());
    cmd.args([
        "launch",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        "--container-mode",
        "stock",
        "--contracts",
        work.path().join("contracts").to_str().unwrap(),
        "--enforce-rules",
        "warn",
    ]);
    let launch = fixtures::test_workspace_path("simple_test").join("launch/k36_gate.launch.xml");
    cmd.arg(launch.to_str().unwrap());
    cmd.args(gate_args.split_whitespace());
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", &so);
    cmd.env("RUST_LOG", "play_launch=warn");
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());

    let proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let log = work.path().join("play_log/latest");
    fixtures::wait_for_processes(&log, 1, Duration::from_secs(15));
    // Startup, the first spin, and any timer-created subscriptions (0.2 s
    // apart).
    std::thread::sleep(Duration::from_secs(4));
    drop(proc);
    std::thread::sleep(Duration::from_millis(800));

    // The run must have happened, or every "no violation" case passes for
    // nothing (a launch file that failed to parse did exactly that).
    let endpoints =
        std::fs::read_to_string(log.join("interception/endpoints.tsv")).unwrap_or_default();
    assert!(
        endpoints.contains("/k36_gate\tsub\t/k36_in"),
        "{tag}: the gate never created its subscription:\n{endpoints}"
    );
    let text = std::fs::read_to_string(log.join("runtime_violations.jsonl")).unwrap_or_default();
    Some(
        text.lines()
            .filter_map(|l| serde_json::from_str::<serde_json::Value>(l).ok())
            .map(|v| {
                (
                    v["rule_id"].as_str().unwrap_or_default().to_string(),
                    v["message"].as_str().unwrap_or_default().to_string(),
                )
            })
            .collect(),
    )
}

fn counts(v: &[(String, String)]) -> Vec<&str> {
    v.iter()
        .filter(|(r, _)| r == "endpoint-count-runtime")
        .map(|(_, m)| m.as_str())
        .collect()
}

/// Two helpers, one subscription each: `count: 2` holds.
#[test]
fn two_instances_with_count_two_pass() {
    let Some(v) = run("subs:=2", "{ count: 2 }", "two") else {
        return;
    };
    assert!(counts(&v).is_empty(), "{v:?}");
}

/// The same code under `count: 1` (or no count) is an over-count.
#[test]
fn two_instances_with_count_one_are_an_over_count() {
    let Some(v) = run("subs:=2", "{}", "over") else {
        return;
    };
    let c = counts(&v);
    assert!(c.iter().any(|m| m.contains("2 times")), "{v:?}");
}

/// One instance by the first spin where `count: 3, created: init` says
/// three.
#[test]
fn an_init_under_count_at_the_first_spin_is_refused() {
    let Some(v) = run("subs:=1", "{ count: 3 }", "under") else {
        return;
    };
    let c = counts(&v);
    assert!(
        c.iter().any(|m| m.contains("created 1 of `count: 3`")),
        "{v:?}"
    );
}

/// One before the spin and two from a timer after it: `created: deferred`
/// allows it.
#[test]
fn deferred_instances_after_the_first_spin_pass() {
    let Some(v) = run(
        "subs:=1 late:=2",
        "{ count: 3, created: deferred }",
        "deferred",
    ) else {
        return;
    };
    assert!(counts(&v).is_empty(), "{v:?}");
}

/// A tf listener spinning its own node on its own thread while the gate
/// still creates its three subscriptions is not the gate's first spin.
#[test]
fn a_background_tf_listener_is_not_the_nodes_first_spin() {
    let Some(v) = run("subs:=3 tf:=yes", "{ count: 3 }", "tf") else {
        return;
    };
    assert!(counts(&v).is_empty(), "{v:?}");
}

/// rclpy's TransformListener(spin_thread=True) spins the node itself, so
/// subscriptions created after it are after the first spin: refused, and
/// the message says why.
#[test]
fn an_rclpy_transform_listener_on_the_node_itself_is_named() {
    let Some(v) = run("subs:=2 tf:=same", "{ count: 2 }", "tf_same") else {
        return;
    };
    let c = counts(&v);
    assert!(
        c.iter()
            .any(|m| m.contains("creates a TransformListener(spin_thread=True), that spins it")),
        "{v:?}"
    );
}

/// Service clients are counted too (#69): two clients pass under `count:
/// 2` and are an over-count with none stated.
#[test]
fn service_clients_are_counted() {
    let contract = |cli: &str| {
        format!(
            "nodes:\n  /k36_gate:\n    sub:\n      k36_in: {{}}\n    cli:\n      k36_srv: {cli}\n\
             topics:\n  /k36_in:\n    type: std_msgs/msg/String\n    external: pub\n    \
             sub: [/k36_gate/k36_in]\n\
             services:\n  /k36_srv:\n    type: std_srvs/srv/Trigger\n    external: server\n    \
             client: [/k36_gate/k36_srv]\n"
        )
    };
    let Some(v) = run_with("clients:=2", &contract("{ count: 2 }"), "cli_two") else {
        return;
    };
    assert!(counts(&v).is_empty(), "{v:?}");
    let Some(v) = run_with("clients:=2", &contract("{}"), "cli_over") else {
        return;
    };
    assert!(
        counts(&v)
            .iter()
            .any(|m| m.contains("service client") && m.contains("2 times")),
        "{v:?}"
    );
}
