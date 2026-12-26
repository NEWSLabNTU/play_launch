//! play_launch #49, part C: an isolated composable's own cgroup leaf.
//!
//! A container holding an isolated composable is split: the container runs
//! in `containers/<c>/.container`, each isolated composable in a sibling
//! leaf `containers/<c>/<fqn>`. The composable's `cgroups.limits` go on its
//! leaf, so an OOM there kills it alone; an OOM in the container's leaf
//! kills the container, its threads, and (through `PR_SET_PDEATHSIG`) the
//! processes it forked.
//!
//! The kernel decides all of this, so the test asks the kernel: it runs
//! play_launch in a delegated `systemd-run --user --scope`, where it can
//! create cgroups, and reads `memory.events` and `cgroup.procs`.

use play_launch_tests::{fixtures, process::ManagedProcess};
use std::{
    path::{Path, PathBuf},
    process::{Command, Stdio},
    time::{Duration, Instant},
};

fn user_scope_available() -> bool {
    Command::new("systemd-run")
        .args(["--user", "--scope", "--quiet", "--collect", "--", "true"])
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .map(|s| s.success())
        .unwrap_or(false)
}

const CONFIG: &str = "\
container:
  isolation:
    isolate: [\"/process_talker\"]
cgroups:
  limits:
    - match: [\"/process_talker\"]
      memory_max_mb: 1
";

fn read(p: &Path) -> String {
    std::fs::read_to_string(p).unwrap_or_default()
}

/// A counter from a group's `memory.events`.
fn event(group: &Path, key: &str) -> u64 {
    read(&group.join("memory.events"))
        .lines()
        .find_map(|l| l.strip_prefix(&format!("{key} ")))
        .and_then(|v| v.trim().parse().ok())
        .unwrap_or(0)
}

fn procs(group: &Path) -> Vec<String> {
    read(&group.join("cgroup.procs"))
        .split_whitespace()
        .map(String::from)
        .collect()
}

fn wait_for(what: &str, timeout: Duration, mut check: impl FnMut() -> bool) {
    let start = Instant::now();
    while start.elapsed() < timeout {
        if check() {
            return;
        }
        std::thread::sleep(Duration::from_millis(250));
    }
    panic!("timed out after {timeout:?} waiting for {what}");
}

#[test]
fn an_oom_in_an_isolated_composables_leaf_is_its_alone() {
    if !user_scope_available() {
        eprintln!(
            "SKIP: an_oom_in_an_isolated_composables_leaf_is_its_alone: \
             `systemd-run --user --scope -- true` does not work on this host"
        );
        return;
    }
    let work = fixtures::WorkDir::new("cgroup_leaves");
    let dir = work.path();
    let config = dir.join("config.yaml");
    std::fs::write(&config, CONFIG).expect("config");
    let launch =
        fixtures::test_workspace_path("parallel_loading").join("launch/oom_boundary.launch.xml");

    let env = fixtures::install_env();
    let base = fixtures::play_launch_cmd(&env);
    let mut cmd = Command::new("systemd-run");
    // No swap in the scope: with swap room a 1 MiB limit is met by paging
    // out rather than by an OOM kill, so the result would depend on how full
    // the host's swap is.
    cmd.args([
        "--user",
        "--scope",
        "--quiet",
        "--collect",
        "-p",
        "MemorySwapMax=0",
        "--",
    ]);
    cmd.arg(fixtures::play_launch_bin());
    cmd.env_clear();
    for (k, v) in base.get_envs() {
        if let Some(v) = v {
            cmd.env(k, v);
        }
    }
    cmd.env("RUST_LOG", "play_launch=debug");
    cmd.current_dir(dir);
    cmd.args([
        "launch",
        "--container-mode",
        "observable",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        "--disable-respawn",
        "--config",
    ]);
    cmd.arg(&config).arg(&launch);
    let log_path = dir.join("launcher.log");
    let log = std::fs::File::create(&log_path).expect("log");
    cmd.stdin(Stdio::null());
    cmd.stdout(log.try_clone().unwrap());
    cmd.stderr(log);
    let _proc = ManagedProcess::spawn(&mut cmd).expect("failed to start play_launch");

    // The tree's root, as play_launch reports it.
    let mut root = PathBuf::new();
    wait_for(
        "cgroup grouping to come up",
        Duration::from_secs(20),
        || {
            let text = read(&log_path);
            match text
                .lines()
                .find_map(|l| l.split("per-container grouping active under ").nth(1))
            {
                Some(rest) => {
                    root = PathBuf::from(rest.split(" [").next().unwrap_or_default());
                    true
                }
                None => false,
            }
        },
    );
    let group = root.join("container/oom_container");
    let main = group.join(".container");
    let leaf = group.join("_process_talker");

    // The isolated talker dies of its own limit, in its own leaf.
    wait_for(
        "an OOM kill in the isolated composable's leaf",
        Duration::from_secs(40),
        || event(&leaf, "oom_kill") >= 1,
    );
    assert_eq!(
        read(&leaf.join("memory.max")).trim(),
        (1u64 << 20).to_string(),
        "the composable's limit is on its leaf"
    );
    // The container and its threads did not: the container is still in its
    // leaf, no OOM was charged there, and the listener keeps hearing the
    // talker on the container's executor.
    assert_eq!(procs(&main).len(), 1, "the container in .container");
    assert_eq!(event(&main, "oom_kill"), 0);
    let play_log = dir.join("play_log/latest/node/oom_container");
    let heard = || {
        (read(&play_log.join("out")) + &read(&play_log.join("err")))
            .matches("I heard")
            .count()
    };
    let before = heard();
    wait_for(
        "the thread listener to keep hearing after the OOM",
        Duration::from_secs(10),
        || heard() >= before + 3,
    );
    // The container's group is charged with what its leaves hold.
    let charged: u64 = read(&group.join("memory.current"))
        .trim()
        .parse()
        .unwrap_or(0);
    let container: u64 = read(&main.join("memory.current"))
        .trim()
        .parse()
        .unwrap_or(0);
    assert!(
        charged >= container && container > 0,
        "group {charged} vs .container {container}"
    );

    // An OOM in the container's own leaf takes the container, its threads
    // and every process it forked.
    std::fs::write(main.join("memory.max"), "4194304").expect("limit the container's leaf");
    wait_for(
        "an OOM kill in the container's leaf",
        Duration::from_secs(20),
        || event(&main, "oom_kill") >= 1,
    );
    wait_for(
        "the container and its forked composables to be gone",
        Duration::from_secs(10),
        || {
            procs(&main).is_empty()
                && std::fs::read_dir(&group)
                    .into_iter()
                    .flatten()
                    .flatten()
                    .filter(|e| e.path().is_dir())
                    .all(|e| procs(&e.path()).is_empty())
        },
    );
}
