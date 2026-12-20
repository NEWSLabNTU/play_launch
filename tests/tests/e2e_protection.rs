//! E2E protection through play_launch (`e2e:` in `--config`,
//! `src/play_launch_e2e`).
//!
//! A C++ node, a Python node and a composable each publish one protected
//! topic. `scripts/e2e_verify.py` subscribes to each companion and checks
//! every frame without the library's code: the header layout, the CRC by
//! zlib, the length, the counter sequence, the timestamp against the wall
//! clock, and that the payload deserializes as the original type. Run under
//! `observable` with the interceptor on (both preloads, in order) and under
//! `isolated` (the composable in a forked `component_node`).

use play_launch_tests::{fixtures, process::ManagedProcess};
use std::{
    path::{Path, PathBuf},
    process::Stdio,
    time::Duration,
};

const TOPICS: [(&str, &str, &str); 3] = [
    ("/chatter", "std_msgs.msg.String", "0x0101"),
    ("/chatter_py", "std_msgs.msg.String", "0x0102"),
    ("/chatter_c", "std_msgs.msg.String", "0x0103"),
];

fn e2e_so() -> PathBuf {
    let so = fixtures::repo_root().join("src/play_launch_e2e/target/release/libplay_launch_e2e.so");
    assert!(
        so.is_file(),
        "{} not found. Run `just build-e2e` first.",
        so.display()
    );
    so
}

fn interception_so() -> PathBuf {
    fixtures::repo_root()
        .join("src/play_launch_interception/target/release/libplay_launch_interception.so")
}

fn write_configs(dir: &Path, interception: bool, library: &Path) -> PathBuf {
    let table: String = TOPICS
        .iter()
        .map(|(t, _, id)| format!("  {t}: {id}\n"))
        .collect();
    std::fs::write(dir.join("e2e_topics.yaml"), format!("topics:\n{table}")).unwrap();
    let config = dir.join("play_launch.yaml");
    std::fs::write(
        &config,
        format!(
            "interception:\n  enabled: {interception}\ne2e:\n  config: e2e_topics.yaml\n  library: {}\n",
            library.display()
        ),
    )
    .unwrap();
    config
}

fn run(container_mode: &str, interception: bool) -> tempfile::TempDir {
    let env = fixtures::install_env();
    let launch =
        fixtures::test_workspace_path("simple_test").join("launch/e2e_protection.launch.xml");
    let verify = fixtures::test_workspace_path("simple_test").join("scripts/e2e_verify.py");
    let work = tempfile::TempDir::new().unwrap();
    let config = write_configs(work.path(), interception, &e2e_so());

    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work.path());
    cmd.args([
        "launch",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        "--container-mode",
        container_mode,
        "--config",
        config.to_str().unwrap(),
        launch.to_str().unwrap(),
    ]);
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", interception_so());
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let domain = cmd
        .get_envs()
        .find(|(k, _)| *k == "ROS_DOMAIN_ID")
        .and_then(|(_, v)| v)
        .unwrap()
        .to_owned();
    let mut proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");

    let mut failures = Vec::new();
    for (topic, ty, id) in TOPICS {
        let companion = format!("/si/e2e{topic}");
        let mut v = std::process::Command::new("python3");
        fixtures::apply_test_env(&mut v, &env);
        v.env("ROS_DOMAIN_ID", &domain);
        v.args([verify.to_str().unwrap(), &companion, ty, id, "5"]);
        let out = v.output().expect("run e2e_verify.py");
        let text = String::from_utf8_lossy(&out.stdout).into_owned();
        if !out.status.success() {
            failures.push(format!("{companion}: {}", text.trim()));
        }
    }
    proc.terminate(Duration::from_secs(30));
    assert!(
        failures.is_empty(),
        "{container_mode}: companions failed the independent check:\n  {}",
        failures.join("\n  ")
    );
    work
}

#[test]
fn every_publisher_kind_is_protected_under_observable_with_the_interceptor() {
    let work = run("observable", true);
    // The interceptor comes first in LD_PRELOAD, so it records the original
    // publishers and never the companions.
    let endpoints = work
        .path()
        .join("play_log/latest/interception/endpoints.tsv");
    let text = std::fs::read_to_string(&endpoints)
        .unwrap_or_else(|e| panic!("{}: {e}", endpoints.display()));
    assert!(
        text.contains("/chatter_c"),
        "interceptor saw no original:\n{text}"
    );
    assert!(
        !text.contains("/si/e2e"),
        "interceptor recorded a companion:\n{text}"
    );
}

#[test]
fn every_publisher_kind_is_protected_under_isolated() {
    run("isolated", false);
}

#[test]
fn a_configured_e2e_without_its_library_refuses_the_launch() {
    let env = fixtures::install_env();
    let launch =
        fixtures::test_workspace_path("simple_test").join("launch/e2e_protection.launch.xml");
    let work = tempfile::TempDir::new().unwrap();
    let config = write_configs(work.path(), false, &work.path().join("absent.so"));
    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work.path());
    cmd.args([
        "launch",
        "--disable-all",
        "--config",
        config.to_str().unwrap(),
        launch.to_str().unwrap(),
    ]);
    let out = cmd.output().expect("run play_launch");
    let err = String::from_utf8_lossy(&out.stderr);
    assert!(!out.status.success(), "launched without its E2E library");
    assert!(err.contains("libplay_launch_e2e.so was not found"), "{err}");
    assert!(
        !work.path().join("play_log/latest/node").exists(),
        "a node was spawned before the refusal"
    );
}
