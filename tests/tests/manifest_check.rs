//! Integration tests for `ros-launch-resolve check` CLI.
//!
//! These tests use the simple_test workspace launch files paired with
//! manifest fixtures. No ROS runtime needed — only parsing.
//!
//! `check` used to live on `play_launch`; the CLI verb reshape (2026-08-03)
//! removed it there in favor of `launch --check` (pass/fail gate) and this
//! crate's own `check` (the full diagnostic surface: `--format`, `--rule`,
//! `--explain`, `--export-graph`). Every test here exercises the diagnostic
//! surface, so all of them drive the `ros-launch-resolve` binary directly —
//! `play_launch check ...` now just errors naming both replacements (see
//! `tests/tests/migrated_verbs.rs`).

use play_launch_tests::fixtures;
use std::{
    collections::HashMap,
    path::{Path, PathBuf},
    process::Command,
    sync::OnceLock,
};

/// The environment every process this file spawns runs in (issue #0051).
///
/// Sourced once: `install_env()` shells out to `bash` to source ROS and the
/// colcon tree, and this file spawns thirty-odd times.
fn test_env() -> &'static HashMap<String, String> {
    static ENV: OnceLock<HashMap<String, String>> = OnceLock::new();
    ENV.get_or_init(fixtures::install_env)
}

/// Build a `Command` for the standalone `ros-launch-resolve` binary in the
/// SAME environment `fixtures::play_launch_cmd` gives every other suite.
///
/// The path comes from `ros_launch_resolve_bin()` below rather than from
/// `fixtures` (which has no helper for layer 2's own `target/`), so only the
/// environment is shared — and the environment is the half that must not
/// differ between suites. Spawning bare here is what issue #0051 was.
fn resolve_cmd(bin: &Path) -> Command {
    let mut cmd = Command::new(bin);
    fixtures::apply_test_env(&mut cmd, test_env());
    cmd
}

/// Build a `Command` for `play_launch` — the environment-carrying helper, not
/// a bare `Command::new` (issue #0051: without the colcon library path this
/// binary dies at `libplay_launch_msgs__rosidl_typesupport_c.so`).
fn play_launch_cmd() -> Command {
    fixtures::play_launch_cmd(test_env())
}

/// Locate the `ros-launch-resolve` CLI, which owns `check`. One definition,
/// in `fixtures` — this file and `contract_eject.rs` each held a copy that
/// searched `src/ros-launch-resolve/target` only, and so tested whatever
/// leftover binary sat there on a machine whose `.cargo/config.toml`
/// redirects the target directory elsewhere. The test skips cleanly (returns
/// `None`) when the CLI has not been built.
fn ros_launch_resolve_bin() -> Option<PathBuf> {
    fixtures::resolve_cli_bin()
}

fn manifest_fixture_dir() -> PathBuf {
    // Owned by the manifest repository, a git dependency since phase-55 W2 —
    // its checkout path is unpredictable, so it hands the path out itself.
    ros_launch_manifest_check::fixture_dir()
}

fn simple_launch_dir() -> PathBuf {
    fixtures::repo_root().join("tests/fixtures/simple_test/launch")
}

/// Run `ros-launch-resolve check` with given args, or `None` if the binary
/// hasn't been built (caller should skip, like every other test here).
fn run_check(args: &[&str]) -> Option<std::process::Output> {
    let bin = ros_launch_resolve_bin()?;
    Some(
        resolve_cmd(&bin)
            .args(["check"])
            .args(args)
            .output()
            .expect("failed to run ros-launch-resolve"),
    )
}

// ── Launch file + overlay contracts mode ──

#[test]
fn check_launch_with_overlay_contracts() {
    // Build a temp overlay tree from the manifest_simple fixture and run
    // `check --contracts <root>` against a direct launch file path (pkg
    // is "_" for raw-path launches — see `resolve_overlay_path`).
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    if !launch.exists() {
        eprintln!("Skipping: simple_test fixture not available");
        return;
    }

    let overlay_root = tempfile::TempDir::new().expect("failed to create overlay root");
    let overlay_launch_dir = overlay_root.path().join("_/launch");
    std::fs::create_dir_all(&overlay_launch_dir).expect("failed to create overlay launch dir");
    let manifest_src = manifest_fixture_dir().join("manifest_simple/manifest.yaml");
    std::fs::copy(
        &manifest_src,
        overlay_launch_dir.join("pure_nodes.contract.yaml"),
    )
    .expect("failed to copy manifest fixture into overlay tree");

    let Some(output) = run_check(&[
        "--contracts",
        overlay_root.path().to_str().unwrap(),
        launch.to_str().unwrap(),
    ]) else {
        return;
    };
    let stderr = String::from_utf8_lossy(&output.stderr);
    // Should parse successfully and discover the overlay contract.
    assert!(
        stderr.contains("Parsed:") || stderr.contains("No manifests"),
        "expected parse output: {stderr}"
    );
}

// ── Single manifest validation (via launch file that matches fixture) ──
// These tests verify the CLI works end-to-end by running the binary.

#[test]
fn check_no_args_shows_help() {
    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let output = resolve_cmd(&bin)
        .args(["check"])
        .output()
        .expect("failed to run ros-launch-resolve");
    assert!(
        !output.status.success(),
        "expected nonzero exit with no args"
    );
}

#[test]
fn check_with_no_flags_is_valid_provider_channel_default() {
    // Phase 40.6: no manifest flags are required at all. The provider
    // sidecar channel is on by default, so `check` with no manifest
    // flags at all is valid — it just finds nothing (no <stem>.contract.yaml
    // sits next to this fixture launch file) and reports "No manifests found".
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    if !launch.exists() {
        return;
    }
    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let output = resolve_cmd(&bin)
        .args(["check", launch.to_str().unwrap()])
        .output()
        .expect("failed to run ros-launch-resolve");
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        output.status.success(),
        "expected success with no manifest flags (provider channel is on by default): {stderr}"
    );
    assert!(
        stderr.contains("No manifests found"),
        "expected 'No manifests found' message, got: {stderr}"
    );
}

#[test]
fn check_provider_channel_sidecar_next_to_launch_file() {
    // Copy a fixture manifest next to a launch file in a temp dir as
    // `<stem>.contract.yaml`, then run `check` with no manifest flags —
    // the provider channel should discover and load it.
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    if !launch.exists() {
        eprintln!("Skipping: simple_test fixture not available");
        return;
    }

    let tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_copy = tmp.path().join("pure_nodes.launch.xml");
    std::fs::copy(&launch, &launch_copy).expect("failed to copy launch file");

    let manifest_src = manifest_fixture_dir().join("manifest_simple/manifest.yaml");
    let sidecar = tmp.path().join("pure_nodes.contract.yaml");
    std::fs::copy(&manifest_src, &sidecar).expect("failed to copy manifest fixture as sidecar");

    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let output = resolve_cmd(&bin)
        .args(["check", launch_copy.to_str().unwrap()])
        .output()
        .expect("failed to run ros-launch-resolve");
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        stderr.contains("Parsed:"),
        "expected parse output: {stderr}"
    );
    assert!(
        stderr.contains("manifest(s) checked"),
        "expected the provider sidecar to be loaded and checked, got: {stderr}"
    );
    assert!(
        !stderr.contains("No manifests found"),
        "provider sidecar should have been discovered, got: {stderr}"
    );
}

/// play_launch #110: a contract's `params:` is the node's complete
/// declaration, so a launch value for a parameter it omits is what `resolve`
/// refuses, and `check` reports it too, as `error[param-declaration]`.
#[test]
fn check_reports_a_launch_parameter_the_contract_does_not_declare() {
    let tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch = tmp.path().join("bringup.launch.xml");
    std::fs::write(
        &launch,
        r#"<launch>
  <node pkg="p" exec="a" name="a">
    <param name="update_rate" value="10.0"/>
    <param name="timeout" value="1.0"/>
  </node>
</launch>"#,
    )
    .unwrap();
    std::fs::write(
        tmp.path().join("bringup.contract.yaml"),
        "nodes:\n  a:\n    params:\n      update_rate: { type: double }\n",
    )
    .unwrap();
    // `play_launch check` runs the same verb, and is always built.
    let output = play_launch_cmd()
        .args(["check", launch.to_str().unwrap()])
        .output()
        .expect("failed to run play_launch check");
    let text = format!(
        "{}{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
    assert!(!output.status.success(), "{text}");
    assert!(text.contains("param-declaration"), "{text}");
    assert!(text.contains("parameter `timeout`"), "{text}");
    assert!(!text.contains("parameter `update_rate`"), "{text}");
}

#[test]
fn check_nonexistent_launch_file_exits_nonzero() {
    let Some(output) = run_check(&["/nonexistent/launch.xml"]) else {
        return;
    };
    assert!(
        !output.status.success(),
        "expected nonzero exit for missing launch file"
    );
}

#[test]
fn check_format_json() {
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    if !launch.exists() {
        return;
    }

    let overlay_root = tempfile::TempDir::new().expect("failed to create overlay root");
    let overlay_launch_dir = overlay_root.path().join("_/launch");
    std::fs::create_dir_all(&overlay_launch_dir).expect("failed to create overlay launch dir");
    let manifest_src = manifest_fixture_dir().join("manifest_simple/manifest.yaml");
    std::fs::copy(
        &manifest_src,
        overlay_launch_dir.join("pure_nodes.contract.yaml"),
    )
    .expect("failed to copy manifest fixture into overlay tree");

    let Some(output) = run_check(&[
        "--contracts",
        overlay_root.path().to_str().unwrap(),
        "--format",
        "json",
        launch.to_str().unwrap(),
    ]) else {
        return;
    };
    // Should complete without crash
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        stderr.contains("Parsed:") || stderr.contains("No manifests"),
        "stderr: {stderr}"
    );
}

// ── Overlay channel (Phase 40.3) ──

#[test]
fn check_overlay_channel_contract_dir() {
    // Build a temp overlay tree `<root>/_/launch/<stem>.contract.yaml`
    // (pkg is "_" because the launch file is referenced by a raw path,
    // not a ROS package) and run `check --contracts <root>`. The overlay
    // channel should discover and load it.
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    if !launch.exists() {
        eprintln!("Skipping: simple_test fixture not available");
        return;
    }

    let launch_tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_copy = launch_tmp.path().join("pure_nodes.launch.xml");
    std::fs::copy(&launch, &launch_copy).expect("failed to copy launch file");

    let overlay_root = tempfile::TempDir::new().expect("failed to create overlay root");
    let overlay_launch_dir = overlay_root.path().join("_/launch");
    std::fs::create_dir_all(&overlay_launch_dir).expect("failed to create overlay launch dir");
    let manifest_src = manifest_fixture_dir().join("manifest_simple/manifest.yaml");
    std::fs::copy(
        &manifest_src,
        overlay_launch_dir.join("pure_nodes.contract.yaml"),
    )
    .expect("failed to copy manifest fixture into overlay tree");

    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let output = resolve_cmd(&bin)
        .args(["check", "--contracts"])
        .arg(overlay_root.path())
        .arg(&launch_copy)
        .output()
        .expect("failed to run ros-launch-resolve");
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        stderr.contains("manifest(s) checked"),
        "expected the overlay contract to be loaded and checked, got: {stderr}"
    );
    assert!(
        stderr.contains("1 overlay"),
        "expected the overlay channel to supply the contract, got: {stderr}"
    );
    assert!(
        stderr.contains("0 provider"),
        "no provider sidecar exists next to the launch file, got: {stderr}"
    );
}

#[test]
fn check_overlay_beats_provider_precedence() {
    // Same temp dir holds the launch file AND a provider sidecar
    // `<stem>.contract.yaml`. A separate overlay tree supplies a
    // *different* contract for the same stem via `--contracts`. Per the
    // resolution order (overlay > provider > legacy), the overlay
    // contract must win — verified two ways: (1) the per-channel summary
    // counts attribute the contract to `overlay`, not `provider`; (2) the
    // overlay contract's distinguishing content (a topic declared with
    // only a subscriber, so it should be recognized as its own thing)
    // shows up as a cross-scope diagnostic that the provider contract
    // does not produce.
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    if !launch.exists() {
        eprintln!("Skipping: simple_test fixture not available");
        return;
    }

    let launch_tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_copy = launch_tmp.path().join("pure_nodes.launch.xml");
    std::fs::copy(&launch, &launch_copy).expect("failed to copy launch file");

    // Provider sidecar: the clean fixture manifest (0 diagnostics).
    let manifest_src = manifest_fixture_dir().join("manifest_simple/manifest.yaml");
    std::fs::copy(
        &manifest_src,
        launch_tmp.path().join("pure_nodes.contract.yaml"),
    )
    .expect("failed to copy manifest fixture as provider sidecar");

    // Overlay contract: distinguishable content — declares a
    // subscriber-only topic with a marker name, which triggers a
    // "0 publishers" cross-scope diagnostic naming that marker.
    let overlay_root = tempfile::TempDir::new().expect("failed to create overlay root");
    let overlay_launch_dir = overlay_root.path().join("_/launch");
    std::fs::create_dir_all(&overlay_launch_dir).expect("failed to create overlay launch dir");
    let overlay_contract = r#"
version: 1

nodes:
  listener:
    sub:
      overlay_marker_topic: {}

topics:
  overlay_marker_topic:
    type: std_msgs/msg/String
    sub: [listener/overlay_marker_topic]
"#;
    std::fs::write(
        overlay_launch_dir.join("pure_nodes.contract.yaml"),
        overlay_contract,
    )
    .expect("failed to write overlay contract");

    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let output = resolve_cmd(&bin)
        .args(["check", "--contracts"])
        .arg(overlay_root.path())
        .arg(&launch_copy)
        .output()
        .expect("failed to run ros-launch-resolve");
    let stderr = String::from_utf8_lossy(&output.stderr);

    assert!(
        stderr.contains("1 overlay"),
        "expected overlay channel to win over the provider sidecar, got: {stderr}"
    );
    assert!(
        stderr.contains("0 provider"),
        "provider sidecar exists but overlay should take precedence, got: {stderr}"
    );
    assert!(
        stderr.contains("overlay_marker_topic"),
        "expected the overlay contract's distinguishing content (marker topic) to be in \
         effect, got: {stderr}"
    );
}

// ── Platform-file shipping channels (Phase 41.3) ──
//
// Same channel order/discovery as contracts, but for the scheduling
// platform file: `--sched <path>` (explicit, tested elsewhere via
// `rt_workspace.rs`) > overlay `<root>/<pkg>/launch/<stem>.system.<target>.yaml`
// > provider sidecar `<launch-file-dir>/<stem>.system.<target>.yaml`.

/// Minimal valid v2 platform file: `rate_monotonic` with the
/// `rt_priority_band` its posix resources require.
fn minimal_platform_file(target: &str) -> String {
    format!(
        "target: {target}\npriority_assignment: rate_monotonic\nresources:\n  rt_priority_band: {{ min: 10, max: 40 }}\n"
    )
}

#[test]
fn check_sched_overlay_platform_file_beats_provider_sidecar() {
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    if !launch.exists() {
        eprintln!("Skipping: simple_test fixture not available");
        return;
    }

    let launch_tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_copy = launch_tmp.path().join("pure_nodes.launch.xml");
    std::fs::copy(&launch, &launch_copy).expect("failed to copy launch file");

    // Provider sidecar next to the launch file.
    std::fs::write(
        launch_tmp.path().join("pure_nodes.system.posix.yaml"),
        minimal_platform_file("posix"),
    )
    .expect("failed to write provider sidecar platform file");

    // Overlay platform file for the same target — must win.
    let overlay_root = tempfile::TempDir::new().expect("failed to create overlay root");
    let overlay_launch_dir = overlay_root.path().join("_/launch");
    std::fs::create_dir_all(&overlay_launch_dir).expect("failed to create overlay launch dir");
    std::fs::write(
        overlay_launch_dir.join("pure_nodes.system.posix.yaml"),
        minimal_platform_file("posix"),
    )
    .expect("failed to write overlay platform file");

    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let output = resolve_cmd(&bin)
        .args(["check", "--contracts"])
        .arg(overlay_root.path())
        .arg(&launch_copy)
        .output()
        .expect("failed to run ros-launch-resolve");
    let stderr = String::from_utf8_lossy(&output.stderr);

    assert!(
        output.status.success(),
        "expected success (no --sched needed; resolved via channels): {stderr}"
    );
    assert!(
        stderr.contains("Scheduling platform file [overlay]:"),
        "expected the overlay platform file to win over the provider sidecar, got: {stderr}"
    );
    assert!(
        stderr.contains(
            overlay_launch_dir
                .join("pure_nodes.system.posix.yaml")
                .to_str()
                .unwrap()
        ),
        "expected the resolved path to be the overlay file, got: {stderr}"
    );
    assert!(
        stderr.contains("Scheduling (posix, priority_assignment=rate_monotonic)"),
        "expected the resolved platform file to actually be parsed/derived, got: {stderr}"
    );
}

#[test]
fn check_sched_provider_sidecar_only_platform_file() {
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    if !launch.exists() {
        eprintln!("Skipping: simple_test fixture not available");
        return;
    }

    let launch_tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_copy = launch_tmp.path().join("pure_nodes.launch.xml");
    std::fs::copy(&launch, &launch_copy).expect("failed to copy launch file");

    std::fs::write(
        launch_tmp.path().join("pure_nodes.system.posix.yaml"),
        minimal_platform_file("posix"),
    )
    .expect("failed to write provider sidecar platform file");

    // No --contracts at all: provider channel is the only one available.
    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let output = resolve_cmd(&bin)
        .args(["check"])
        .arg(&launch_copy)
        .output()
        .expect("failed to run ros-launch-resolve");
    let stderr = String::from_utf8_lossy(&output.stderr);

    assert!(
        output.status.success(),
        "expected success via the provider-sidecar-only channel: {stderr}"
    );
    assert!(
        stderr.contains("Scheduling platform file [provider]:"),
        "expected the provider sidecar to be resolved, got: {stderr}"
    );
    assert!(
        stderr.contains("Scheduling (posix, priority_assignment=rate_monotonic)"),
        "expected the resolved platform file to actually be parsed/derived, got: {stderr}"
    );
}

#[test]
fn check_sched_wrong_target_platform_file_is_ignored() {
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    if !launch.exists() {
        eprintln!("Skipping: simple_test fixture not available");
        return;
    }

    let launch_tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_copy = launch_tmp.path().join("pure_nodes.launch.xml");
    std::fs::copy(&launch, &launch_copy).expect("failed to copy launch file");

    // Only a `posix` platform file is shipped.
    std::fs::write(
        launch_tmp.path().join("pure_nodes.system.posix.yaml"),
        minimal_platform_file("posix"),
    )
    .expect("failed to write provider sidecar platform file");

    // Requesting `zephyr` must not match the posix-named file — scheduling
    // stays disabled, and this is NOT an error (distinct from an explicit
    // `--sched` pointing at a file whose `target:` mismatches, which does
    // error — see `sched_loader::derive_target_mismatch_errors`).
    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let output = resolve_cmd(&bin)
        .args(["check", "--target", "zephyr"])
        .arg(&launch_copy)
        .output()
        .expect("failed to run ros-launch-resolve");
    let stderr = String::from_utf8_lossy(&output.stderr);

    assert!(
        output.status.success(),
        "wrong-target platform file must not error, just leave scheduling disabled: {stderr}"
    );
    assert!(
        !stderr.contains("Scheduling platform file"),
        "expected no platform file resolved for the mismatched target, got: {stderr}"
    );
    assert!(
        !stderr.contains("Scheduling ("),
        "expected no scheduling table since nothing resolved, got: {stderr}"
    );
}

#[test]
fn check_sched_no_platform_file_leaves_scheduling_disabled() {
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    if !launch.exists() {
        eprintln!("Skipping: simple_test fixture not available");
        return;
    }

    let launch_tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_copy = launch_tmp.path().join("pure_nodes.launch.xml");
    std::fs::copy(&launch, &launch_copy).expect("failed to copy launch file");
    // No platform file anywhere (no overlay, no provider sidecar).

    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let output = resolve_cmd(&bin)
        .args(["check"])
        .arg(&launch_copy)
        .output()
        .expect("failed to run ros-launch-resolve");
    let stderr = String::from_utf8_lossy(&output.stderr);

    assert!(
        output.status.success(),
        "no platform file anywhere must not be an error: {stderr}"
    );
    assert!(
        !stderr.contains("Scheduling platform file"),
        "expected no platform file resolution line, got: {stderr}"
    );
    assert!(
        !stderr.contains("Scheduling ("),
        "expected no scheduling table since nothing resolved, got: {stderr}"
    );
}

// ── W2 carry-forward #3 (Phase 41.4): a `manual` platform file + a live
// contract index whose rate facts contradict the hand-placed priority order
// → warning only, `check` still succeeds. (It used a legacy `.toml` file
// until rlm v0.3.0 removed that schema, phase 41.6.) ──

#[test]
fn check_manual_platform_file_with_contradicting_contract_facts_warns_but_succeeds() {
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    if !launch.exists() {
        eprintln!("Skipping: simple_test fixture not available");
        return;
    }

    let launch_tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_copy = launch_tmp.path().join("pure_nodes.launch.xml");
    std::fs::copy(&launch, &launch_copy).expect("failed to copy launch file");

    // Contract: talker publishes at 100 Hz, listener at 10 Hz.
    let overlay_root = tempfile::TempDir::new().expect("failed to create overlay root");
    let overlay_launch_dir = overlay_root.path().join("_/launch");
    std::fs::create_dir_all(&overlay_launch_dir).expect("failed to create overlay launch dir");
    std::fs::write(
        overlay_launch_dir.join("pure_nodes.contract.yaml"),
        "\
version: 1
nodes:
  talker:
    pub:
      chatter:
        min_rate: 100Hz
  listener:
    pub:
      status:
        min_rate: 10Hz
topics:
  chatter:
    type: std_msgs/msg/String
    pub: [talker/chatter]
    rate: 100Hz
  status:
    type: std_msgs/msg/String
    pub: [listener/status]
    rate: 10Hz
",
    )
    .expect("failed to write overlay contract");

    // A `manual` platform file (explicit path): pins talker (the FASTER
    // node) to a LOWER priority than listener, which contradicts the
    // contract's rate order.
    let system_toml = launch_tmp.path().join("pure_nodes.system.posix.yaml");
    std::fs::write(
        &system_toml,
        "\
target: posix
priority_assignment: manual
overrides:
  talker: { priority: 10, sched_class: SCHED_FIFO }
  listener: { priority: 40, sched_class: SCHED_FIFO }
",
    )
    .expect("failed to write the manual platform file");

    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let output = resolve_cmd(&bin)
        .args(["check", "--contracts"])
        .arg(overlay_root.path())
        .arg("--sched")
        .arg(&system_toml)
        .arg(&launch_copy)
        .output()
        .expect("failed to run ros-launch-resolve");
    let stderr = String::from_utf8_lossy(&output.stderr);

    assert!(
        output.status.success(),
        "contradicting facts must be a warning, not a failure: {stderr}"
    );
    assert!(
        stderr.contains("contradicts") && stderr.contains("rate_hz"),
        "expected a rate contradiction warning citing both nodes, got: {stderr}"
    );
    // The warning cites both the contract file (fact side) and the
    // platform file (priority side) — Phase 41.4's file-citation addition.
    assert!(
        stderr.contains("contract:") && stderr.contains("platform file:"),
        "expected the warning to cite both source files, got: {stderr}"
    );
}

/// Phase 41.6 (rlm v0.3.0): the legacy `system.toml` scheduling schema is
/// refused, and the refusal names its v2 replacement.
#[test]
fn check_refuses_a_legacy_toml_platform_file_naming_the_v2_form() {
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    if !launch.exists() {
        eprintln!("Skipping: simple_test fixture not available");
        return;
    }
    let tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let system_toml = tmp.path().join("system.toml");
    std::fs::write(&system_toml, "[tiers.rt]\n[[assign]]\ntier = \"rt\"\n")
        .expect("failed to write system.toml");
    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let output = resolve_cmd(&bin)
        .args(["check", "--sched"])
        .arg(&system_toml)
        .arg(&launch)
        .output()
        .expect("failed to run ros-launch-resolve");
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        !output.status.success(),
        "a .toml platform file must fail: {stderr}"
    );
    assert!(stderr.contains("removed in rlm v0.3.0"), "{stderr}");
    assert!(stderr.contains("priority_assignment: manual"), "{stderr}");
}

// ── Issue #0056: the contradiction scan reads the DECLARED facts, and phase
//    78's ranking ruling stays intact. Three tests, because the two claims
//    fail in opposite directions: a scan that reads nothing is silent (the
//    defect), and a mapper that reads a promise ranks by it (what phase 78
//    removed). ──

/// The same promise-only shape the positive test above declares: rates stated
/// as `pub.<ep>.min_rate_hz` plus a topic-level `rate_hz`, and **no `paths:`
/// at all**, so no node carries a timer trigger. This is how the format
/// reference teaches an author to state a rate, and since phase 78 it is also
/// the shape that leaves `MapperNode.rate_hz` unset on every node.
fn promise_only_rate_contract() -> &'static str {
    "\
version: 1
nodes:
  talker:
    pub:
      chatter:
        min_rate: 100Hz
  listener:
    pub:
      status:
        min_rate: 10Hz
topics:
  chatter:
    type: std_msgs/msg/String
    pub: [talker/chatter]
    rate: 100Hz
  status:
    type: std_msgs/msg/String
    pub: [listener/status]
    rate: 10Hz
"
}

/// Write `contract` as the overlay contract for `pure_nodes.launch.xml`,
/// returning the overlay root to pass to `--contracts`.
fn overlay_with_contract(contract: &str) -> tempfile::TempDir {
    let overlay_root = tempfile::TempDir::new().expect("failed to create overlay root");
    let overlay_launch_dir = overlay_root.path().join("_/launch");
    std::fs::create_dir_all(&overlay_launch_dir).expect("failed to create overlay launch dir");
    std::fs::write(
        overlay_launch_dir.join("pure_nodes.contract.yaml"),
        contract,
    )
    .expect("failed to write overlay contract");
    overlay_root
}

/// A `manual` platform file placing `high_node` at priority 40 and
/// `low_node` at priority 10 (a legacy `.toml` file until rlm v0.3.0).
fn manual_pinning(high_node: &str, low_node: &str) -> String {
    format!(
        "\
target: posix
priority_assignment: manual
overrides:
  {high_node}: {{ priority: 40, sched_class: SCHED_FIFO }}
  {low_node}: {{ priority: 10, sched_class: SCHED_FIFO }}
"
    )
}

/// The negative half of the contradiction scan: the same promise-only contract,
/// with a hand-written table that AGREES with it (the 100 Hz node high, the
/// 10 Hz node low) — the scan runs over two differing rates and must report
/// nothing. Without this, a scan that read the declared facts and one that read
/// nothing at all would be indistinguishable in the positive test alone.
#[test]
fn check_promise_rates_agreeing_with_the_priority_table_stay_silent() {
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    if !launch.exists() {
        eprintln!("Skipping: simple_test fixture not available");
        return;
    }

    let launch_tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_copy = launch_tmp.path().join("pure_nodes.launch.xml");
    std::fs::copy(&launch, &launch_copy).expect("failed to copy launch file");

    let overlay_root = overlay_with_contract(promise_only_rate_contract());
    let system_toml = launch_tmp.path().join("pure_nodes.system.posix.yaml");
    // talker promises 100 Hz, listener 10 Hz — so talker high is the order the
    // contract implies.
    std::fs::write(&system_toml, manual_pinning("talker", "listener"))
        .expect("failed to write the manual platform file");

    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let output = resolve_cmd(&bin)
        .args(["check", "--contracts"])
        .arg(overlay_root.path())
        .arg("--sched")
        .arg(&system_toml)
        .arg(&launch_copy)
        .output()
        .expect("failed to run ros-launch-resolve");
    let stderr = String::from_utf8_lossy(&output.stderr);

    assert!(output.status.success(), "check must succeed: {stderr}");
    assert!(
        !stderr.contains("contradicts"),
        "a priority table that agrees with the declared rates must report no \
         contradiction, got: {stderr}"
    );
}

/// Phase 78's actual ruling, asserted end to end: a promise is not a period, so
/// `rate_monotonic` must not rank by one. The same promise-only contract that
/// DOES produce a contradiction warning above must leave both nodes in the
/// synthesized default task at priority 0 — if a promise ever reaches
/// `MapperNode.rate_hz` (the tempting one-line "fix" for issue #0056), talker
/// lands in the RT band above listener and this fails.
#[test]
fn check_promise_rates_are_not_ranked_by_rate_monotonic() {
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    if !launch.exists() {
        eprintln!("Skipping: simple_test fixture not available");
        return;
    }

    let launch_tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_copy = launch_tmp.path().join("pure_nodes.launch.xml");
    std::fs::copy(&launch, &launch_copy).expect("failed to copy launch file");

    let overlay_root = overlay_with_contract(promise_only_rate_contract());
    let platform = launch_tmp.path().join("pure_nodes.system.posix.yaml");
    std::fs::write(&platform, minimal_platform_file("posix"))
        .expect("failed to write platform file");

    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let output = resolve_cmd(&bin)
        .args(["check", "--explain", "--contracts"])
        .arg(overlay_root.path())
        .arg("--sched")
        .arg(&platform)
        .arg(&launch_copy)
        .output()
        .expect("failed to run ros-launch-resolve");
    let combined = format!(
        "{}{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr),
    );

    assert!(
        output.status.success(),
        "check --explain must succeed: {combined}"
    );
    // One task, holding both nodes: nothing was ranked.
    assert!(
        combined.contains("priority_assignment=rate_monotonic): 1 task(s)"),
        "expected rate_monotonic to derive a single (default) task from \
         promise-only rates, got: {combined}"
    );
    for node in ["/pure_test/talker", "/pure_test/listener"] {
        let line = combined
            .lines()
            .find(|l| l.starts_with(node) && l.contains("SCHED_OTHER"))
            .unwrap_or_else(|| {
                panic!("no --explain row for {node} in: {combined}");
            });
        assert!(
            line.contains("default (no timing facts)"),
            "a promise must not be a timing fact the mapper ranks by, got: {line}"
        );
    }
}

/// `deadline_priority_contradictions` had no integration coverage at all
/// (issue #0056, third gap): the same shape as the rate test, with declared
/// `max_latency` instead of rates. talker's 5 ms budget is tighter than
/// listener's 50 ms, and the hand-written table inverts them.
#[test]
fn check_manual_platform_file_with_contradicting_deadline_facts_warns_but_succeeds() {
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    if !launch.exists() {
        eprintln!("Skipping: simple_test fixture not available");
        return;
    }

    let launch_tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_copy = launch_tmp.path().join("pure_nodes.launch.xml");
    std::fs::copy(&launch, &launch_copy).expect("failed to copy launch file");

    // Equal rates on both nodes, so the only order the contract implies is the
    // deadline one — a rate contradiction cannot account for the warning.
    let overlay_root = overlay_with_contract(
        "\
version: 1
nodes:
  talker:
    paths:
      tight:
        trigger: { timer: { rate: 10Hz } }
        output: [chatter]
        max_latency: 5ms
  listener:
    paths:
      loose:
        trigger: { timer: { rate: 10Hz } }
        output: [status]
        max_latency: 50ms
topics:
  chatter:
    type: std_msgs/msg/String
    pub: [talker/chatter]
  status:
    type: std_msgs/msg/String
    pub: [listener/status]
",
    );
    let system_toml = launch_tmp.path().join("pure_nodes.system.posix.yaml");
    // listener (the LOOSER deadline) high, talker (5 ms) low — inverted.
    std::fs::write(&system_toml, manual_pinning("listener", "talker"))
        .expect("failed to write the manual platform file");

    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let output = resolve_cmd(&bin)
        .args(["check", "--contracts"])
        .arg(overlay_root.path())
        .arg("--sched")
        .arg(&system_toml)
        .arg(&launch_copy)
        .output()
        .expect("failed to run ros-launch-resolve");
    let stderr = String::from_utf8_lossy(&output.stderr);

    assert!(
        output.status.success(),
        "contradicting facts must be a warning, not a failure: {stderr}"
    );
    assert!(
        stderr.contains("contradicts") && stderr.contains("deadline_us"),
        "expected a deadline contradiction warning citing both nodes, got: {stderr}"
    );
    assert!(
        !stderr.contains("rate_hz` order"),
        "the rates are equal here — no rate contradiction should be reported: {stderr}"
    );
    assert!(
        stderr.contains("contract:") && stderr.contains("platform file:"),
        "expected the warning to cite both source files, got: {stderr}"
    );
}

// ── chain_aware end-to-end: chain fixture + platform file + --explain (44.4) ──

/// A provider-sidecar contract declaring a two-segment chain across a timer
/// boundary, checked with a `chain_aware` platform file: `--explain` must
/// show chain provenance for the segment members.
#[test]
fn check_chain_aware_explain_shows_chain_provenance() {
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    if !launch.exists() {
        eprintln!("Skipping: simple_test fixture not available");
        return;
    }

    let tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_copy = tmp.path().join("pure_nodes.launch.xml");
    std::fs::copy(&launch, &launch_copy).expect("failed to copy launch file");

    std::fs::write(
        tmp.path().join("pure_nodes.contract.yaml"),
        r#"version: 1
nodes:
  talker:
    pub:
      chatter: {}
    paths:
      tick:
        trigger: { timer: { rate: 10Hz } }
        output: [chatter]
        max_latency: 5ms
  listener:
    sub:
      chatter: {}
    pub:
      done: {}
    paths:
      handle:
        trigger: { input: [chatter] }
        output: [done]
        max_latency: 20ms
event_chains:
  test_chain:
    trigger: { input: [/chatter] }
    output: [/done]
    max_latency: 500ms
topics:
  chatter:
    type: std_msgs/msg/String
    pub: [talker/chatter]
    sub: [listener/chatter]
    rate: 10Hz
  done:
    type: std_msgs/msg/String
    pub: [listener/done]
"#,
    )
    .expect("failed to write chain contract");

    let platform = tmp.path().join("system.posix.yaml");
    std::fs::write(
        &platform,
        r#"target: posix
priority_assignment: chain_aware
resources:
  rt_priority_band: { min: 10, max: 40 }
"#,
    )
    .expect("failed to write platform file");

    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let output = resolve_cmd(&bin)
        .args([
            "check",
            "--sched",
            platform.to_str().unwrap(),
            "--explain",
            launch_copy.to_str().unwrap(),
        ])
        .output()
        .expect("failed to run ros-launch-resolve");
    let combined = format!(
        "{}{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr),
    );

    assert!(
        output.status.success(),
        "check --sched chain_aware --explain failed:\n{combined}"
    );
    assert!(
        combined.contains("chain_aware"),
        "expected chain_aware provenance in explain output:\n{combined}"
    );
    assert!(
        combined.contains("test_chain"),
        "expected the chain name in explain provenance:\n{combined}"
    );
}

// ── Phase 68 W1.d: every previously write-only field now has a rule that can
//    reject it. A field nothing can fail on is indistinguishable from a
//    comment, so each of these is asserted to FIRE on a fixture written to
//    violate it.

/// Run `play_launch check` on a fixture and return its combined output.
fn check_fixture(dir: &str) -> String {
    let launch = fixtures::repo_root()
        .join("tests/fixtures")
        .join(dir)
        .join("launch/bringup.launch.xml");
    let out = play_launch_cmd()
        .arg("check")
        .arg(&launch)
        .output()
        .expect("play_launch check runs");
    format!(
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    )
}

#[test]
fn w1d_write_only_fields_now_have_rules_that_fail() {
    let out = check_fixture("contract_w1d");
    // `jitter-range` (phase 70 W2) fires on the same declaration from the
    // other side: a 0..200ms range cannot fit a 5ms jitter bound whatever the
    // route's sampling jitter is.
    for rule in [
        "jitter-feasibility",
        "jitter-range",
        "lifespan-age",
        "sync-budget",
    ] {
        assert!(
            out.contains(rule),
            "expected {rule} to fire on contract_w1d; got:\n{out}"
        );
    }
    // The pre-existing lower bound on the same sync window fires too: the
    // window must be >= the slowest input's period (100ms) and <= the path's
    // budget (20ms), an empty interval neither rule alone can report.
    assert!(out.contains("sync-feasibility"), "got:\n{out}");
    // And its message no longer leaks a Rust expression at the reader
    // (manifest v0.1.13).
    assert!(
        !out.contains("as_millis_f64"),
        "a diagnostic printed Rust source:\n{out}"
    );
}

#[test]
fn phase67_vocabulary_checks_out_end_to_end() {
    let out = check_fixture("contract_concurrency");
    // Derived callback groups: the route through `boxes` may be blocked by
    // the sibling `masks` path they share a group with.
    assert!(out.contains("path-exclusion"), "got:\n{out}");
    assert!(
        out.contains("to_masks"),
        "the blocking sibling is named:\n{out}"
    );
    // The per-manifest sum is SUPERSEDED where a real route exists, so the
    // two must not both report a total for one path.
    assert!(
        !out.contains("sum of node latencies"),
        "the superseded per-manifest fallback reappeared:\n{out}"
    );
}

// ── Phase 68 W2: the mapper acts on the phase 67 vocabulary. Two of these
//    are REFUSALS, which is the half that matters for safety.

fn check_with_sched(dir: &str) -> String {
    let base = fixtures::repo_root()
        .join("tests/fixtures")
        .join(dir)
        .join("launch");
    let out = play_launch_cmd()
        .arg("check")
        .arg(base.join("bringup.launch.xml"))
        .arg("--sched")
        .arg(base.join("bringup.system.posix.yaml"))
        .output()
        .expect("play_launch check --sched runs");
    format!(
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    )
}

#[test]
fn w2_reservation_is_refused_for_a_node_that_claims_concurrency() {
    let out = check_with_sched("contract_w2");
    assert!(
        out.contains("/w/rt") && out.contains("run concurrently"),
        "the refusal must name the node and the reason:\n{out}"
    );
    // A reservation is per-thread; the leader-only reservation cannot cover
    // callbacks that may run elsewhere (phase 60 F2, now detectable).
    assert!(out.contains("per-thread"), "got:\n{out}");
}

#[test]
fn w2_an_unenforceable_miss_action_is_reported_not_downgraded() {
    let out = check_with_sched("contract_w2");
    assert!(
        out.contains("miss.action `abort`") && out.contains("Linux cannot enforce"),
        "got:\n{out}"
    );
}

#[test]
fn w2_a_jitter_bound_on_a_best_effort_node_is_reported() {
    let out = check_with_sched("contract_w2");
    assert!(
        out.contains("/w/slow") && out.contains("max_jitter"),
        "got:\n{out}"
    );
    // Reported, never promoted: moving a node into the RT band changes what
    // it preempts and what it starves.
    assert!(out.contains("not promoted automatically"), "got:\n{out}");
}

/// The derived overrun flag has to survive the MODEL boundary — `up` reads the
/// model and never the platform file, and rebuilds `overrun` from
/// `deadline_policy`. A reservation that loses its notification on round-trip
/// is phase 60's defect in a new place.
#[test]
fn w2_derived_overrun_reaches_the_model() {
    let base = fixtures::repo_root().join("tests/fixtures/contract_w2/launch");
    let out_path = std::env::temp_dir().join("play_launch_w2_model.yaml");
    let status = play_launch_cmd()
        .arg("resolve")
        .arg(base.join("bringup.launch.xml"))
        .arg("--sched")
        .arg(base.join("bringup.system.posix.yaml"))
        .arg("-o")
        .arg(&out_path)
        .status()
        .expect("resolve runs");
    assert!(status.success(), "resolve failed");
    let model = std::fs::read_to_string(&out_path).expect("model written");
    assert!(
        model.contains("deadline_policy: fault"),
        "a `miss:` declaration must reach the model as deadline_policy:\n{model}"
    );
    assert!(model.contains("sched_class: SCHED_DEADLINE"), "{model}");
    // And the node that was refused a reservation stays on fixed priority.
    assert!(model.contains("sched_class: SCHED_FIFO"), "{model}");
    let _ = std::fs::remove_file(&out_path);
}

/// Phase 68 W4's gate, as a test rather than a shell probe.
///
/// `contract_derived_chain` is `rt_workspace`'s system with `chains:` and
/// `segments:` removed entirely — the route is derivable from
/// `trigger`/`output`. The mapper must reach the SAME scheduling decisions from
/// the derived route as from the authored one.
///
/// The assertion is on the PROVENANCE, not the priorities. Before the derived
/// route reached the mapper it fell back to ranking nodes by budget, which on
/// this three-node system produces the same two priorities by coincidence — so
/// a numeric check passed while the derivation was not being used at all. That
/// false pass is the reason this test reads the string.
#[test]
fn w4_the_mapper_reads_the_derived_route_not_just_authored_segments() {
    let base = fixtures::repo_root().join("tests/fixtures/contract_derived_chain/launch");
    let out = play_launch_cmd()
        .arg("check")
        .arg(base.join("bringup.launch.xml"))
        .arg("--sched")
        .arg(base.join("bringup.system.posix.yaml"))
        .arg("--explain")
        .output()
        .expect("check --explain runs");
    let text = format!(
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );

    assert!(
        !text.contains("non-chain"),
        "the mapper fell back to per-node ranking — the derived route did not \
         reach it:\n{text}"
    );
    assert!(
        text.contains("points_to_cmd segment drain"),
        "expected chain-aware drain provenance from the DERIVED route:\n{text}"
    );
    assert!(
        text.contains("points_to_cmd boundary RM"),
        "the timer boundary must be classified from the derived route:\n{text}"
    );
    // The authored form emits this too; losing it would be a behavioural
    // difference between the two spellings even with identical priorities.
    assert!(
        text.contains("override-inversion"),
        "the override-inversion warning must survive the move to an event \
         chain:\n{text}"
    );
}

/// Rate propagation and the service-response binding — the last two fields
/// that were written but never read.
///
/// `contract_rates` declares exactly ONE rate fact (a 100 Hz timer) and lets
/// every other rate be derived. Three separate claims are asserted, because
/// each fails in a different way:
///
/// - `derivable-rate` — the author's number agrees with the graph, so it is a
///   second copy and can go.
/// - `rate-mismatch` — the author's number DISAGREES. `/rates/merged` is
///   published by a fan-in path with no `sync:`, so its two 100 Hz inputs ADD
///   to 200 Hz; a contract claiming 100 is wrong and nothing else in the
///   toolchain would say so.
/// - `response-blocking` — a node promising a 5ms service response while
///   declaring a 20ms callback, which the default mutually-exclusive callback
///   group rules out.
#[test]
fn rate_propagation_and_service_response_have_rules_that_fire() {
    let out = check_fixture("contract_rates");
    for rule in [
        "derivable-rate",
        "rate-mismatch",
        "response-blocking",
        // Phase 70 W3: the endpoint side of the same derivation.
        "derivable-min-rate",
        "min-rate-mismatch",
        "derived-rate-hierarchy",
    ] {
        assert!(
            out.contains(rule),
            "expected `{rule}` to fire on contract_rates:\n{out}"
        );
    }
    // The derived value, not just the fact that something was reported: 200 Hz
    // is the sum of two 100 Hz inputs, and it is the number that distinguishes
    // a fan-in summed from one min'd or max'd.
    assert!(
        out.contains("derives 200.0000 Hz"),
        "a fan-in without `sync:` must SUM its input rates:\n{out}"
    );
    // A requirement above the derived rate is as certain a contradiction as a
    // `max_rate` below it (`error[rate-hierarchy]`), so it is an error too.
    assert!(
        out.contains("error[derived-rate-hierarchy]"),
        "a subscriber's min_rate above the derived rate is an error:\n{out}"
    );
}

/// Phase 71: the fault-reaction arithmetic on a chain that fits, and on
/// one that fails three different ways.
#[test]
fn fault_reaction_budget_fits_and_names_its_terms() {
    let out = check_fixture("contract_fault");
    assert!(out.contains("fault-reaction-time"), "{out}");
    assert!(
        out.contains("detection 100.00ms") && out.contains("settle 200.00ms"),
        "the verdict must name the derived terms:\n{out}"
    );
    assert!(
        out.contains("fits the fault-tolerant time interval"),
        "{out}"
    );
    // Who watches the watcher: the reaction's sink is deliberately unguarded.
    assert!(out.contains("reaction-unguarded"), "{out}");
    // Phase 90 G5: the brake's label is gone (a hazard reaches it, so it is
    // derived); `contract_criticality_written` keeps one to refuse.
    assert!(!out.contains("criticality"), "{out}");
    assert!(!out.contains("error[fault-reaction-time]"), "{out}");
}

#[test]
fn fault_reaction_rules_fire_on_a_broken_chain() {
    let out = check_fixture("contract_fault_late");
    for needle in [
        "error[fault-reaction-time]",
        "607.00ms exceeds",
        "error[reaction-unreachable]",
        "not an event chain",
        "error[hazard-unguarded]",
        "nothing would ever notice",
    ] {
        assert!(
            out.contains(needle),
            "expected `{needle}` on contract_fault_late:\n{out}"
        );
    }
}

/// The same chain with the reaction handed over a SERVICE instead of a topic:
/// the detector CALLS the brake controller rather than publishing to it, which
/// is the shape of every MRM chain (Autoware's `mrm_handler` calls
/// `/system/mrm/emergency_stop/operate` on `mrm_emergency_stop_operator`).
///
/// `contract_fault_service` carries `contract_fault`'s numbers exactly, so the
/// derived verdict must be `contract_fault`'s: route 7ms, settle 200ms, total
/// 307ms. While the reaction walk enumerated `topics:` alone this fixture
/// reported `reaction-unreachable`, fell back to the scope path's declared
/// 100ms, lost the settle with it, and derived NO criticality at all for
/// brake_controller -- the hazard's ASIL_D landed on the node that notices the
/// fault and never on the node that stops the vehicle.
#[test]
fn a_reaction_crossing_a_service_is_walked_like_one_crossing_a_topic() {
    let out = check_fixture("contract_fault_service");
    for needle in [
        // Both hops of the route: the client's and the server's.
        "/safety/obstacle_detector/declare_lost",
        "/safety/brake_controller/emergency_stop = 7.00ms",
        "settle 200.00ms",
        "= 307.00ms",
    ] {
        assert!(
            out.contains(needle),
            "expected `{needle}` on contract_fault_service:\n{out}"
        );
    }
    // The integrity level reaches the node that ACTS: ASIL_D derives `high`
    // (phase 90 G5 removed the label that used to show it as an info).
    assert_eq!(
        derived_criticality("contract_fault_service", "/safety/brake_controller").as_deref(),
        Some("high")
    );
    // The route exists, so nothing falls back to the declared budget.
    assert!(!out.contains("reaction-unreachable"), "{out}");
}

/// The model's derived criticality of `node` (`contracts.node_criticality`),
/// from `play_launch resolve` on the fixture.
fn derived_criticality(dir: &str, node: &str) -> Option<String> {
    let launch = fixtures::repo_root()
        .join("tests/fixtures")
        .join(dir)
        .join("launch/bringup.launch.xml");
    let out = play_launch_cmd()
        .arg("resolve")
        .arg(&launch)
        .args(["-o", "-"])
        .output()
        .expect("resolve runs");
    let model = String::from_utf8_lossy(&out.stdout).to_string();
    let section = model.split("  node_criticality:\n").nth(1)?;
    section
        .lines()
        .take_while(|l| l.starts_with("    "))
        .find_map(|l| {
            l.trim()
                .strip_prefix(&format!("{node}: "))
                .map(str::to_string)
        })
}

/// Phase 82 W4: a server that LATCHES the request and acts on its own timer
/// is a sampling hop, not the end of the reaction.
///
/// `contract_fault_latch` is `contract_fault_service` with the brake
/// controller's request handler triggering nothing and its 30 Hz timer
/// publishing the command, which is the shape of Autoware's
/// `mrm_emergency_stop_operator`. The route must reach the timer path, name the
/// clock it waited for, and cost exactly one period more than the service
/// fixture's: 7ms + 33.33ms = 40.33ms, total 340.33ms. Before this the walk
/// stopped at the server, reported `reaction-unreachable`, and derived nothing
/// for the node that stops the vehicle.
#[test]
fn a_server_that_latches_the_request_is_a_sampling_hop() {
    let out = check_fixture("contract_fault_latch");
    for needle in [
        "/safety/obstacle_detector/declare_lost",
        "/safety/brake_controller/apply_brake (+33.33ms sampling) = 40.33ms",
        "settle 200.00ms",
        "= 340.33ms",
    ] {
        assert!(
            out.contains(needle),
            "expected `{needle}` on contract_fault_latch:\n{out}"
        );
    }
    assert_eq!(
        derived_criticality("contract_fault_latch", "/safety/brake_controller").as_deref(),
        Some("high")
    );
    assert!(!out.contains("reaction-unreachable"), "{out}");
    // The trigger-driven service fixture is untouched: no clock in its route.
    assert!(!check_fixture("contract_fault_service").contains("sampling)"));
}

/// Phase 100 F0/F4: Safe-ROS's interceptor, written as it is built. It reads
/// the too-close flag as state and publishes only from its command callback,
/// so a stop reaches the base only when the planner's next command arrives.
///
/// F0 found the walk charged nothing for that wait, and that without the
/// `on_violation` (`contract_safe_ros_plain`, how Safe-ROS reads) the system
/// checked clean. F4's `reaction-waits-on-traffic` now refuses both shapes,
/// naming the input and its period, and the fixed twin (a stop path
/// triggered by the report) is not refused.
#[test]
fn safe_ros_interceptor_waits_on_command_traffic() {
    let out = check_fixture("contract_safe_ros");
    assert!(
        out.contains(
            "error[reaction-unreachable]: subscriber '/cmd_vel_interceptor/too_close' declares \
             reaction 'gate'"
        ),
        "{out}"
    );
    for dir in ["contract_safe_ros", "contract_safe_ros_plain"] {
        let out = check_fixture(dir);
        assert!(
            out.contains("error[reaction-waits-on-traffic]")
                && out.contains("triggered by '/cmd_vel_in' (up to 100.00ms at its 10 Hz"),
            "{dir}:\n{out}"
        );
        assert!(out.contains("0 clean, 1 with errors"), "{dir}:\n{out}");
    }
    let fixed = check_fixture("contract_safe_ros_fixed");
    assert!(!fixed.contains("reaction-waits-on-traffic"), "{fixed}");
    assert!(fixed.contains("1 clean, 0 with errors"), "{fixed}");
}

/// rlm v0.3.13 (phase 100 F1): a level's `commands`. `contract_commands`
/// is a correct gate; each twin carries one defect, refused by its rule and
/// by no other new rule.
/// Phase 100 F5: `mobile.protective_stop` judges the protective field the
/// safety node runs (read by `$(param ...)`): Safe-ROS's 5 cm is refused at
/// 1 m/s with the reaction the checker charged, and a field sized by the
/// formula passes. Its worst case is proved.
#[test]
fn a_protective_field_is_sized_by_the_stop() {
    let (code, out) = ext_fixture("contract_protective_stop", &["--explain"]);
    assert_eq!(code, 1, "{out}");
    assert!(
        out.contains(
            "error[extension-check]: hazard 'collision': mobile.protective_stop/stopping_distance FAIL"
        ),
        "{out}"
    );
    assert!(
        out.contains("required <= field: 840.33 mm <= 50 mm (margin -790.33 mm) FAIL"),
        "{out}"
    );
    let (code, out) = ext_fixture("contract_protective_stop_sized", &["--explain"]);
    assert_eq!(code, 0, "{out}");
    assert!(
        out.contains("required <= field: 840.33 mm <= 900 mm (margin 59.67 mm) PASS"),
        "{out}"
    );
    assert!(
        out.contains("worst case: proved increasing in reaction_total, speed, margin"),
        "{out}"
    );
}

/// Phase 100 F3: `--explain` states each hazard as one sentence, with its
/// requirement, its bound, the levels it falls through and what each
/// commands; every finding about the hazard names the requirement.
#[test]
fn a_hazard_reads_as_one_sentence() {
    let launch =
        fixtures::repo_root().join("tests/fixtures/contract_commands/launch/bringup.launch.xml");
    let out = play_launch_cmd()
        .arg("check")
        .arg(&launch)
        .arg("--explain")
        .output()
        .expect("play_launch check runs");
    let out = format!(
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    let golden = "hazard 'collision' implements R1 (HARA rev 3, section 4.2) at ASIL_B: it \
                  watches /too_close for reported (when data == true); the system must reach a \
                  safe state within 1000.00ms; it leaves mode 'driving', reaching 'stopped' \
                  (minimal risk condition) in 407.00ms. At 'stopped', /cmd_vel_filtered must \
                  carry linear.x == 0 and angular.z == 0.";
    assert!(out.contains("-- Hazards (--explain) --"), "{out}");
    assert!(out.contains(golden), "{out}");
    let tagged = out
        .lines()
        .filter(|l| {
            l.contains("hazard 'collision'") && l.contains("[") && !l.starts_with("  hazard")
        })
        .collect::<Vec<_>>();
    assert!(!tagged.is_empty(), "{out}");
    for l in tagged {
        assert!(l.ends_with("[requirement R1]"), "untagged finding: {l}");
    }
}

#[test]
fn a_commanded_topic_is_a_final_element() {
    let rules = [
        "arbiter-bypass",
        "commands-unreached",
        "commands-field-unknown",
    ];
    let good = check_fixture("contract_commands");
    for rule in rules {
        assert!(!good.contains(rule), "{rule} on the correct gate:\n{good}");
    }
    assert!(good.contains("1 clean, 0 with errors"), "{good}");
    for (dir, rule, needle) in [
        (
            "contract_commands_bypass",
            "arbiter-bypass",
            "commands '/cmd_vel_filtered', which has 2 publishers (/gate, /teleop)",
        ),
        (
            "contract_commands_unreached",
            "commands-unreached",
            "commands '/lamp', but its reaction 'safety.stop' ends at /cmd_vel_filtered",
        ),
        (
            "contract_commands_field",
            "commands-field-unknown",
            "reads field 'linear.q' of '/cmd_vel_filtered'",
        ),
    ] {
        let out = check_fixture(dir);
        assert!(
            out.contains(&format!("error[{rule}]")) && out.contains(needle),
            "{dir}:\n{out}"
        );
        for other in rules.iter().filter(|r| **r != rule) {
            assert!(!out.contains(other), "{dir} also reports {other}:\n{out}");
        }
    }
}

/// rlm v0.3.13 (phase 101 T1): a redundant pair in one container violates
/// its `process` and `container` independence and shares a process with a
/// node of lower integrity; deployed apart it does neither. `cpus` is
/// reported unchecked in both, since no platform file resolves. Under
/// `--container-mode isolated` the process half and the interference go.
#[test]
fn independence_is_checked_against_the_deployment() {
    let out = check_fixture("contract_independence");
    for needle in [
        "'/lidar_a' and '/lidar_b' must not share a process",
        "'/lidar_a' and '/lidar_b' must not share a container",
        "warning[interference-shared-process]: container /sensing_container",
        "/logger (none)",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    assert!(out.contains("under `isolated` they do not"), "{out}");
    let ok = check_fixture("contract_independence_ok");
    assert!(!ok.contains("independence-violated"), "{ok}");
    assert!(!ok.contains("interference-shared-process"), "{ok}");
    for o in [&out, &ok] {
        assert!(o.contains("info[independence-unchecked]"), "{o}");
    }
    // Phase 102 M2: under `isolated` each composable is its own process, so
    // only the shared container remains, and nothing interferes.
    let (_, iso) = check_takeover("contract_independence", &["--container-mode", "isolated"]);
    assert!(iso.contains("must not share a container"), "{iso}");
    assert!(!iso.contains("must not share a process"), "{iso}");
    assert!(!iso.contains("interference-shared-process"), "{iso}");
}

/// The CPU half of `independence` reads a Linux placement. A platform file
/// for another target (a Zephyr image's, which nano-ros places) carries
/// none, so the pairs stay unchecked there; a POSIX plan that pins nothing
/// puts every node on every CPU, which is sharing.
#[test]
fn cpu_independence_is_judged_on_a_posix_plan_only() {
    let (_tmp, dir) = fixture_copy("contract_independence_ok");
    for target in ["posix", "zephyr"] {
        std::fs::write(
            dir.join(format!("bringup.system.{target}.yaml")),
            format!("target: {target}\npriority_assignment: manual\n"),
        )
        .unwrap();
    }
    let launch = dir.join("bringup.launch.xml");
    let (_, zephyr) = check_launch(&launch, &["--target", "zephyr"]);
    assert!(zephyr.contains("bringup.system.zephyr.yaml"), "{zephyr}");
    assert!(!zephyr.contains("must not share a CPU"), "{zephyr}");
    let (_, posix) = check_launch(&launch, &[]);
    assert!(posix.contains("must not share a CPU"), "{posix}");
}

/// rlm v0.3.13 (phase 101 T2): a respawning LiDAR's restart is credited only
/// from a run, and only when detection + `respawn_delay` + its startup fits
/// the FTTI. The two runs are hand-written, startup 150 ms and 400 ms.
#[test]
fn a_restart_is_credited_only_from_a_run() {
    let out = check_fixture("contract_recovery");
    assert!(
        out.contains("info[recovery-uncredited]")
            && out.contains("a startup time comes only from a run"),
        "{out}"
    );
    let run = |r: &str| {
        fixtures::repo_root()
            .join("tests/fixtures/contract_recovery/runs")
            .join(r)
            .display()
            .to_string()
    };
    let (_, fits) = check_takeover("contract_recovery", &["--against", &run("fits")]);
    assert!(
        fits.contains("info[recovery-credited]")
            && fits.contains("startup 150.00ms = 350.00ms, inside the FTTI 500.00ms"),
        "{fits}"
    );
    let (_, unfit) = check_takeover("contract_recovery", &["--against", &run("unfit")]);
    assert!(
        unfit.contains("warning[recovery-unfit]")
            && unfit.contains("startup 400.00ms = 600.00ms, past the FTTI 500.00ms"),
        "{unfit}"
    );
}

/// rlm v0.3.13: the model carries every new fact, so `up` and nano-ros read
/// what `check` read.
#[test]
fn the_model_carries_the_safety_facts() {
    let model = |dir: &str| {
        let launch = fixtures::repo_root()
            .join("tests/fixtures")
            .join(dir)
            .join("launch/bringup.launch.xml");
        let out = play_launch_cmd()
            .arg("resolve")
            .arg(&launch)
            .args(["-o", "-"])
            .output()
            .expect("resolve runs");
        String::from_utf8_lossy(&out.stdout).to_string()
    };
    let commands = model("contract_commands");
    for needle in [
        "commands:",
        "/cmd_vel_filtered:",
        "field: linear.x",
        "requirement:",
        "id: R1",
        "on_silence_after_ms: 500",
    ] {
        assert!(
            commands.contains(needle),
            "expected `{needle}`:\n{commands}"
        );
    }
    let ind = model("contract_independence_ok");
    for needle in ["independence:", "not_sharing:", "- cpus", "m: 1"] {
        assert!(ind.contains(needle), "expected `{needle}`:\n{ind}");
    }
}

/// Phase 82: a detector counts only for the fault classes it can see, and a
/// hazard is timed by the SLOWEST class it claims. `contract_fault_kinds` is
/// `contract_fault`'s chain with three guard topics into one detector; every
/// hazard shares the 7ms route and 200ms settle, so only detection varies.
///
/// - `scan_classes`, `on: [omission, late]` over a 100ms lease and a 40ms
///   deadline: 100ms, the max. Before phase 82 the list did not parse, and
///   the omitted-key spelling read the 40ms minimum.
/// - `scan_unnamed`, the same guard with `on:` omitted: the same 100ms, so
///   saying less about the fault buys no slack.
/// - `imu_age_under_qos`, `on: omission` with only `max_outage` (rlm
///   v0.3.48, `max_age` before) under the default `mechanism: qos`:
///   unguarded, and the message lists no `min_rate_hz`; it says the
///   outage bound is declared but nothing in the node evaluates it under
///   `qos` (issue #0046, run 4).
/// - `odom_age_evaluated`, the same bound under `mechanism: application`:
///   the node evaluates it, so it notices silence in 30ms. Its reaction is
///   the watchdog's 200 Hz timer path (rlm v0.3.65, K46: a path odom
///   triggers would never run once odom stops), so its route is 12ms.
#[test]
fn a_hazard_is_timed_by_the_slowest_fault_class_it_claims() {
    let out = check_fixture("contract_fault_kinds");
    for needle in [
        "hazard 'scan_classes': detection 100.00ms",
        "the slowest of [omission 100.00ms, late 40.00ms]",
        "hazard 'scan_unnamed': detection 100.00ms",
        "= 307.00ms fits the fault-tolerant time interval 500.00ms",
        "hazard 'odom_age_evaluated': detection 30.00ms",
        "= 242.00ms fits",
        "error[hazard-unguarded]: hazard 'imu_age_under_qos' guards '/safety/imu' `on: omission`",
        "`max_outage: 30ms` is declared on '/safety/obstacle_detector/imu' but under a `qos` \
         fault-reaction mechanism nothing in the node evaluates it",
        // rlm v0.3.69: a QoS deadline alone guards an omission.
        "hazard 'status_deadline': detection 30.00ms (/safety/obstacle_detector/status detects \
         within 30.00ms)",
        "= 237.00ms fits",
    ] {
        assert!(
            out.contains(needle),
            "expected `{needle}` on contract_fault_kinds:\n{out}"
        );
    }
    let unguarded = out
        .lines()
        .find(|l| l.contains("error[hazard-unguarded]"))
        .expect("the imu hazard is unguarded");
    assert!(!unguarded.contains("min_rate_hz"), "{unguarded}");
    // What it recommends is the lease, and `max_outage` only with the
    // mechanism that evaluates it; the declared-in-vain clause follows.
    let counts = unguarded
        .split("What counts: ")
        .nth(1)
        .and_then(|r| r.split(". ").next())
        .expect("the message names what counts");
    assert!(counts.contains("lease_duration"), "{unguarded}");
    assert!(counts.contains("`deadline`"), "{unguarded}");
    assert!(
        counts.contains("`max_outage` on a subscriber whose fault-reaction mechanism is"),
        "{unguarded}"
    );
    assert_eq!(
        out.matches("error[hazard-unguarded]").count(),
        1,
        "only the imu hazard is unguarded, not the deadline-only status:\n{out}"
    );
    assert!(
        !out.contains("manifest-parse"),
        "`on: [omission, late]` parses:\n{out}"
    );
}

/// Phase 74: the contract's liveliness lease reaches the model as a
/// `qos_overrides` parameter on the subscribing node, and the lease itself
/// is lowered for the live observer.
#[test]
fn contract_qos_becomes_qos_override_parameters_on_the_model() {
    let base = fixtures::repo_root().join("tests/fixtures/contract_fault/launch");
    let out_path = std::env::temp_dir().join("play_launch_p74_model.yaml");
    let status = play_launch_cmd()
        .arg("resolve")
        .arg(base.join("bringup.launch.xml"))
        .arg("-o")
        .arg(&out_path)
        .status()
        .expect("resolve runs");
    assert!(status.success(), "resolve failed");
    let model = std::fs::read_to_string(&out_path).expect("model written");
    assert!(
        model.contains(
            "qos_overrides./safety/scan.subscription.liveliness_lease_duration: 100000000"
        ),
        "the lease must reach the node as an rclcpp qos_overrides parameter, in ns:\n{model}"
    );
    assert!(model.contains("lease_duration_ms: 100.0"), "{model}");
    let _ = std::fs::remove_file(&out_path);
}

/// Phase 75: functions and modes on a contract that fits — the ladder
/// resolves, the terminal rung is what the budget measures, and no mode
/// rule fires on a correct declaration.
#[test]
fn modes_resolve_and_a_correct_ladder_is_quiet() {
    let out = check_fixture("contract_modes");
    assert!(out.contains("fault-reaction-time"), "{out}");
    assert!(
        out.contains("fits the fault-tolerant time interval"),
        "{out}"
    );
    for rule in [
        "fallback-without-mrc",
        "degradation-level-time",
        "mode-requires-unguarded",
        "override-target-missing",
    ] {
        assert!(
            !out.contains(rule),
            "`{rule}` must not fire on a correct contract:\n{out}"
        );
    }
    // W3's second half: `degraded` RELAXES the budget, so running the checks
    // in that mode introduces nothing. A mode-tagged finding here would mean
    // the per-mode pass reports what the default run already said.
    assert!(
        !out.contains("[mode:"),
        "a relaxing override must introduce nothing:\n{out}"
    );
}

/// The model a fixture resolves to, from the standalone `ros-launch-resolve
/// resolve` (no ROS needed), or `None` when that CLI has not been built.
fn resolve_fixture_model(dir: &str) -> Option<ros_launch_manifest_model::SystemModel> {
    let bin = ros_launch_resolve_bin()?;
    let launch = fixtures::repo_root()
        .join("tests/fixtures")
        .join(dir)
        .join("launch/bringup.launch.xml");
    let out_dir = tempfile::TempDir::new().expect("temp dir");
    let model_path = out_dir.path().join("system_model.yaml");
    let out = resolve_cmd(&bin)
        .arg("resolve")
        .arg(&launch)
        .arg("-o")
        .arg(&model_path)
        .output()
        .expect("ros-launch-resolve resolve runs");
    assert!(
        out.status.success(),
        "resolve failed:\n{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let yaml = std::fs::read_to_string(&model_path).expect("model written");
    Some(ros_launch_manifest_model::SystemModel::from_yaml_str(&yaml).expect("model parses"))
}

/// Phase 85 D4 (rlm v0.3.0): the model carries, per rung, the route the
/// checker charged (detection fire to the rung's first output), with the
/// node that starts it and the topics it ends on, so an image's route
/// monitor judges the same quantity. The numbers are `--explain`'s ROUTE
/// column for this fixture (`takeover_link_is_charged_on_the_guard_edge`).
#[test]
fn the_model_carries_each_degradation_levels_route() {
    use ros_launch_manifest_model::LevelRole;
    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let root = fixtures::repo_root().join("tests/fixtures");
    let ament = root.join("contract_takeover/ament");
    let prefix = match std::env::var("AMENT_PREFIX_PATH") {
        Ok(p) if !p.is_empty() => format!("{}:{p}", ament.display()),
        _ => ament.display().to_string(),
    };
    let out_dir = tempfile::TempDir::new().expect("temp dir");
    let model_path = out_dir.path().join("system_model.yaml");
    let out = resolve_cmd(&bin)
        .arg("resolve")
        .arg(root.join("contract_takeover_link/launch/bringup.launch.xml"))
        .arg("-o")
        .arg(&model_path)
        .env("AMENT_PREFIX_PATH", prefix)
        .output()
        .expect("ros-launch-resolve resolve runs");
    assert!(
        out.status.success(),
        "resolve failed:\n{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let yaml = std::fs::read_to_string(&model_path).expect("model written");
    let model = ros_launch_manifest_model::SystemModel::from_yaml_str(&yaml).expect("model parses");
    let rungs = |h: &str| {
        model
            .contracts
            .hazards
            .iter()
            .find(|(k, _)| k.ends_with(h))
            .unwrap_or_else(|| panic!("hazard {h}:\n{yaml}"))
            .1
            .degradation_levels
            .iter()
            .map(|r| {
                (
                    r.level.clone(),
                    r.role,
                    r.route_ms.map(|v| (v * 100.0).round() / 100.0),
                )
            })
            .collect::<Vec<_>>()
    };
    assert_eq!(
        rungs("odd_exit"),
        vec![
            ("takeover".to_string(), LevelRole::Dwell, Some(206.0)),
            ("comfortable".to_string(), LevelRole::Level, Some(192.33)),
            ("estop".to_string(), LevelRole::Mrc, Some(182.33)),
        ],
        "{yaml}"
    );
    let hpc = rungs("hpc_loss");
    assert_eq!(
        hpc.last(),
        Some(&("estop".to_string(), LevelRole::Mrc, Some(239.33))),
        "{yaml}"
    );
    let floor = model
        .contracts
        .hazards
        .iter()
        .find(|(k, _)| k.ends_with("odd_exit"))
        .unwrap()
        .1
        .degradation_levels
        .last()
        .unwrap()
        .clone();
    assert!(floor.starts_at.is_some(), "{floor:?}");
    assert!(!floor.output.is_empty(), "{floor:?}");
}

/// rlm v0.1.63: a mode override's target reaches the model RESOLVED to the
/// model's own keys -- one per kind a target can name -- and each key names an
/// entry that exists in its table. A consumer that lowers a mode onto the
/// model (nano-ros phase-462 W4) reads these; it has no scope namespaces to
/// resolve `target` itself. (A target naming no declared requirement gets no
/// key: `override_site` answers both this and `override-target-missing`, so
/// that case is the rule's, tested on `contract_modes_bad` below.)
#[test]
fn a_mode_overrides_target_is_resolved_to_the_models_keys() {
    use ros_launch_manifest_model::OverrideTable as T;
    let Some(model) = resolve_fixture_model("contract_mode_override_keys") else {
        return;
    };
    let c = &model.contracts;
    let (_, degraded) = c
        .modes
        .iter()
        .find(|(k, _)| k.ends_with("/degraded"))
        .expect("the degraded mode");
    let got: Vec<(String, T, String, String)> = degraded
        .overrides
        .iter()
        .map(|o| {
            let r = o
                .resolved
                .as_ref()
                .unwrap_or_else(|| panic!("`{}` unresolved", o.target));
            (o.target.clone(), r.table, r.key.clone(), r.field.clone())
        })
        .collect();
    let want = [
        (
            "event_chains.safety.stop.max_latency",
            T::EventChains,
            "bringup.launch.xml/safety.stop",
            "max_latency",
        ),
        (
            "nodes.obstacle_detector.sub.scan.min_rate",
            T::SubEndpoints,
            "/safety/obstacle_detector/scan",
            "min_rate_hz",
        ),
        (
            "nodes.obstacle_detector.paths.detect.max_latency",
            T::NodePaths,
            "/safety/obstacle_detector/detect",
            "max_latency",
        ),
        (
            "nodes.brake_controller.sub.obstacles.max_outage",
            T::SubEndpoints,
            "/safety/brake_controller/obstacles",
            "max_outage",
        ),
        (
            "topics./safety/scan.rate",
            T::Topics,
            "/safety/scan",
            "rate_hz",
        ),
    ];
    for (target, table, key, field) in want {
        assert!(
            got.iter()
                .any(|g| g.0 == target && g.1 == table && g.2 == key && g.3 == field),
            "`{target}` -> {table:?} `{key}` `{field}` missing; got {got:?}"
        );
        let exists = match table {
            T::EventChains => c.event_chains.contains_key(key),
            T::NodePaths => c.node_paths.contains_key(key),
            T::PubEndpoints => c.pub_endpoints.contains_key(key),
            T::SubEndpoints => c.sub_endpoints.contains_key(key),
            T::Topics => c.topics.contains_key(key),
        };
        assert!(exists, "the resolved key `{key}` names no {table:?} entry");
    }
}

/// And the four mode rules on a contract built to break each one.
#[test]
fn mode_rules_fire_on_a_broken_ladder() {
    let out = check_fixture("contract_modes_bad");
    for needle in [
        "error[fallback-without-mrc]",
        "there is no minimal risk condition",
        "error[degradation-level-time]",
        "fallback level 'degraded'",
        "error[mode-requires-unguarded]",
        "error[override-target-missing]",
        // W3's second half: `restricted` TIGHTENS the budget below the
        // derived route. The default contract's 100ms is fine, so only the
        // per-mode run sees this — which is the whole reason to run them.
        "warning[mode:chain-latency]",
        "in mode 'restricted'",
    ] {
        assert!(
            out.contains(needle),
            "expected `{needle}` on contract_modes_bad:\n{out}"
        );
    }
    // An override the rule REJECTS must not reach the arithmetic: `stopped`
    // pins a max_jitter the path never declares, and gets exactly one
    // answer — the rejection — not a mode-tagged jitter finding too.
    assert!(
        !out.contains("in mode 'stopped'"),
        "a rejected override must not be applied:\n{out}"
    );
}

/// #22 (rlm#10): a hazard must take away the mode it `leaves:`, a redundant
/// group's `m` counted. The two fixtures differ only in `m` on a 2-member
/// group whose radar the hazard loses: with `m: 2` the group is removed (2 -
/// 1 < 2) and the rule is quiet; with `m: 1` it stands (2 - 1 >= 1) and the
/// rule warns. Before #22 the two gave identical rows.
#[test]
fn enters_not_removed_counts_the_groups_m() {
    let quiet = check_fixture("contract_enters_removed");
    assert!(quiet.contains("fault-reaction-time"), "{quiet}");
    assert!(
        !quiet.contains("leaves-not-removed"),
        "a 2-of-2 group loses its radar, so `active` is taken away:\n{quiet}"
    );
    let out = check_fixture("contract_enters_not_removed");
    for needle in [
        "warning[leaves-not-removed]",
        "hazard 'radar_loss' leaves mode 'active'",
        "requires [visibility]",
        "'visibility' is held while 1 of its 2 members hold and the fault loses 1, leaving 1",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    // A warning, so the contract still passes.
    assert!(out.contains("(0 errors, 2 warnings)"), "{out}");
}

/// #23: a cycle closed by a state edge (an acceptor samples the state
/// machine's level on its 2 Hz tick, and its acceptance is the dwelling
/// level's exit back up) is walked once on a branch and reported once. The
/// walk used to go round it until its depth limit, charging the acceptor's
/// 500 ms period on every lap: seven laps, 3656 ms of route instead of 614.
#[test]
fn the_reaction_walk_does_not_unroll_a_state_cycle() {
    let out = check_fixture("contract_reaction_cycle");
    assert_eq!(
        out.matches("/s/acceptor/on_tick (+500.00ms sampling)")
            .count(),
        1,
        "one lap at most:\n{out}"
    );
    assert!(
        out.contains(
            "reaction route /s/sm/on_tick (+100.00ms sampling) -> /s/acceptor/on_tick \
             (+500.00ms sampling) -> /s/sm/on_exit -> /s/operator/act = 614.00ms"
        ),
        "{out}"
    );
    assert_eq!(out.matches("info[reaction-cycle]").count(), 1, "{out}");
    assert!(
        out.contains(
            "a reaction route meets a cycle, /s/acceptor/on_tick -> /s/sm/on_exit -> \
             /s/acceptor/on_tick"
        ),
        "{out}"
    );
    assert!(out.contains("(0 errors, 1 warnings)"), "{out}");
}

/// Phase 83: `check` on a takeover fixture, with the fixture's own `.msg`
/// stand-ins on `AMENT_PREFIX_PATH` so `when-field-unknown` resolves fields
/// without an Autoware install. Returns (exit code, stdout + stderr).
fn check_takeover(dir: &str, extra: &[&str]) -> (i32, String) {
    let root = fixtures::repo_root().join("tests/fixtures");
    let launch = root.join(dir).join("launch/bringup.launch.xml");
    let ament = root.join("contract_takeover/ament");
    let prefix = match std::env::var("AMENT_PREFIX_PATH") {
        Ok(p) if !p.is_empty() => format!("{}:{p}", ament.display()),
        _ => ament.display().to_string(),
    };
    let out = play_launch_cmd()
        .arg("check")
        .arg(&launch)
        .args(extra)
        .env("AMENT_PREFIX_PATH", prefix)
        .output()
        .expect("play_launch check runs");
    (
        out.status.code().unwrap_or(-1),
        format!(
            "{}{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        ),
    )
}

/// rlm v0.3.18 (M1g; rlm#3-#7, #24): a dwell range charges its `max` below
/// and states its `min`; a level that `requires_lost` the HPC is skipped by
/// the value fault and run by the silence fault; its own `within` is judged
/// and, at 87 %, is the silence fault's binding row; an exit re-enters the
/// level above it.
#[test]
fn ladder_keys_select_charge_and_bind() {
    let (code, out) = check_takeover("contract_ladder", &["--explain"]);
    assert_eq!(code, 0, "{out}");
    for needle in [
        "hpc_loss  hold         dwell    500.00      0.00  110.00   dwell >=2000.00    610.00         -  700.00     90.00",
        "hpc_loss  estop        mrc      500.00   2110.00  143.33   2033.33 derived   4786.67   6000.00       -   1213.33",
        "odd_exit  comfortable  level    120.00  15110.00  410.00   9996.67 derived  25636.67  30000.00       -   4363.33",
        "odd_exit/hold: available only after the loss of one of hpc_alive, which this fault does not remove",
        "odd_exit/takeover: lasts at least 8000.00ms and at most 15000.00ms once on, and ends within 15110.00ms",
        "-- Binding rows (--explain, ms; the judged row with the largest share of its deadline) --",
        "hpc_loss  'hold' (dwell)  610.00 against within 700.00: 87%, slack 90.00",
        "levels: 'hold' 610.00/within 700.00, 'estop' 4786.67/ftti 6000.00",
        "odd_exit  'comfortable' (level)  25636.67 against ftti 30000.00: 85%, slack 4363.33",
        // rlm#7: a predicate's value read from the launch tree.
        "modes.comfortable.commands./planner_cmd[0].ge = -2.5  <- $(param estop_op target_acceleration)",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    for rule in [
        "level-within",
        "requires-lost-at-mrc",
        "transition-target",
        "transition-unwired",
        "dwell-param",
    ] {
        assert!(!out.contains(&format!("[{rule}]")), "{rule}:\n{out}");
    }
}

/// rlm v0.3.18 (M1g): each new key misused once, each its own error.
#[test]
fn ladder_keys_misused_are_refused() {
    let (code, out) = check_takeover("contract_ladder_bad", &[]);
    assert_eq!(code, 1, "{out}");
    for needle in [
        "error[level-within]",
        "hazard 'hpc_loss': level 'hold' is entered 610.00ms after the fault",
        "past its own deadline `within: 500.00ms` by 110.00ms",
        "error[requires-lost-at-mrc]",
        "'estop' is available only while one of [hpc_in_odd] is lost",
        "error[transition-target]",
        "not one above 'takeover' in a sequence that lists both",
        "error[transition-unwired]",
        "mode 'takeover' moves on to its next level when 'odd_margin' holds",
        "error[dwell-param]",
        "not inside the 8000.00ms to 15000.00ms the dwell declares",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
}

/// Phase 83: the four takeover keys on a ladder that fits. The value fault
/// waits the 10 s window out and lands on the comfortable stop; the silence
/// fault skips both rungs that need the HPC (F1) and is not charged the
/// window; the walk crosses the comfortable operator's service callback,
/// which publishes (F3); every settle is derived and printed.
#[test]
fn takeover_ladder_fits_and_explains_itself() {
    let (code, out) = check_takeover("contract_takeover", &["--explain"]);
    assert_eq!(code, 0, "{out}");
    for needle in [
        // The emergency profile at the island's assumed 3.0 m/s: the island
        // contract's own hand arithmetic, now the checker's.
        // Phase 91 E8: the bundled vehicle.braking's, named in `use:`.
        "hazard 'hpc_loss', degradation level 'estop': settle = 2033.33ms derived by vehicle.braking 1.1.0",
        "if v0 > v_r: 3 m/s > 2.0833 m/s, true: take `then`",
        // F1: charged, the comfortable rung would have failed a 3 s interval.
        "hazard 'hpc_loss': detection 500.00ms",
        "= 2676.67ms fits the fault-tolerant time interval 3000.00ms",
        "requires hpc_alive, which this fault removes",
        // The window, charged to the rung below it; F3's route is 110 + 300.
        "+ 'takeover' reaction 110.00ms + dwell 10000.00ms",
        "odd_exit  comfortable  level    120.00  10110.00  410.00   9996.67 derived  20636.67  30000.00   9363.33",
        // Phase 84: the window is a least time, charged to its deadline; the
        // handler's late notice of it is the first hop of the route below.
        "dwell >=10000.00",
        "odd_exit/takeover: lasts at least 10000.00ms once on, and ends within 10110.00ms: \
         /handler reads the deadline on its 100.00ms timer ('on_timer'), charged inside \
         /handler/call_mrm 110.00ms, the first hop of the route below",
        "up to its deadline.",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    for rule in [
        "when-requires-reported",
        "when-field-unknown",
        "dwell-at-mrc",
        "dwell-param",
        "dwell-unbound",
        "transition-target",
        "transition-unwired",
        "degradation-level-time",
        "settle-entry-missing",
        "settle-param-unresolved",
        "settle-conflict",
        "reaction-unbudgeted",
        // As `[rule]`, not the bare name: the table's footer names
        // `dwell-expiry` when it explains where the notice is charged, and
        // the stated-budget table (phase 10 B8) names the rules that check
        // each budget.
        "dwell-expiry",
    ] {
        assert!(
            !out.contains(&format!("[{rule}]")),
            "`{rule}` must not fire on a correct contract:\n{out}"
        );
    }
}

/// Phase 97 P2: the same contract with its UART as a named link
/// (`links.host_serial`, measured): every row and route is the one the
/// inline `max_transport` gives (one reader), and the route names the link
/// and the number's source.
#[test]
fn a_named_link_is_charged_as_the_inline_value_and_named() {
    let (code, out) = check_takeover("contract_takeover_named_link", &["--explain"]);
    assert_eq!(code, 0, "{out}");
    for needle in [
        "hpc_loss  estop        mrc      500.00      0.00  239.33   4165.33 derived   4904.67  10000.00   5095.33",
        "odd_exit  estop        mrc      100.00  10206.00  182.33   4165.33 derived  14653.67  30000.00  15346.33",
        "hpc_loss/estop: route = link 57.00ms (max_transport into '/handler/availability', \
         sub-level; link 'host_serial'; measured) + path 182.33ms",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    // The measured link is sourced; the driver's 143 ms, a link since rlm
    // v0.3.17 refused a subscriber's own value, is not.
    let unsourced: Vec<_> = out
        .lines()
        .filter(|l| l.contains("[link-unsourced]"))
        .collect();
    assert_eq!(unsourced.len(), 1, "only control_mode's: {unsourced:?}");
    assert!(
        unsourced[0].contains("handler_control_mode"),
        "{unsourced:?}"
    );
}

/// The safety island's emergency-stop chain: its route crosses a service the
/// server latches for its timer, which the route search reads like a sampled
/// subscription since rlm K51. The budget is judged on the route the hazard
/// rows charge
/// (149 + 33.33 = 182.33), not on rlm's per-manifest flat sum of every node
/// and every subscriber hop (149 + 57 + 143 = 349): 210 ms fits with no
/// warning, 180 ms is `chain-latency` naming the route, and neither carries
/// the flat sum.
#[test]
fn a_reaction_chain_budget_is_judged_on_its_walked_route() {
    let (code, out) = check_takeover("contract_takeover_chain_budget", &[]);
    assert_eq!(code, 0, "{out}");
    let chain: Vec<_> = out
        .lines()
        .filter(|l| l.contains("[chain-latency]"))
        .collect();
    assert_eq!(chain.len(), 1, "only sys.estop_tight's: {chain:?}");
    assert!(
        chain[0].contains(
            "event chain 'sys.estop_tight' (scope 0) max_latency_ms (180) is less than critical \
             path: /handler/call_mrm -> /estop_op/on_timer (+33.33ms sampling) = 182.33ms (149.00ms \
             event-segment + 33.33ms sampling_cost)"
        ),
        "{chain:?}"
    );
    assert!(!out.contains("sum of node latencies"), "{out}");
}

/// Phase 97 P4: `check --against` a recorded run in which one of the two
/// messages across the link took 73.5 ms against its 57 ms bound
/// (`run_over/interception/events.jsonl`): `transport-exceeded` fails the
/// check and names the worst message; the summary line gives the samples.
#[test]
fn a_run_over_the_links_bound_fails_transport_exceeded() {
    let run = fixtures::repo_root().join("tests/fixtures/contract_takeover_named_link/run_over");
    let (code, out) = check_takeover(
        "contract_takeover_named_link",
        &["--against", run.to_str().unwrap()],
    );
    assert_ne!(code, 0, "{out}");
    assert!(
        out.contains("host_serial: 2 sample(s), max 73.50ms"),
        "{out}"
    );
    assert!(
        out.contains("error[transport-exceeded]")
            && out.contains("1 of 2 message(s) took longer than its max_transport 57.00ms")
            && out.contains("the worst 73.50ms on /availability into /handler"),
        "{out}"
    );
}

/// Issue #0097 (GitHub #25): `check --against` reports how close a run came
/// to each subscriber's silence bound. In `run_quiet` the gate goes quiet
/// for 450 ms against the handler's 500 ms lease: 10% left, under the
/// default 20%, so `silence-margin` warns and the check still passes; with
/// `--silence-margin 5` it is quiet, and `--deny silence-margin` fails it.
#[test]
fn a_run_close_to_a_silence_bound_warns_silence_margin() {
    let run = fixtures::repo_root().join("tests/fixtures/contract_takeover_named_link/run_quiet");
    let run = run.to_str().unwrap();
    let (code, out) = check_takeover("contract_takeover_named_link", &["--against", run]);
    assert_eq!(code, 0, "{out}");
    assert!(
        out.contains(
            "/availability into /handler: 4 take(s), max gap 450.00ms (0.65s in), p99.9 gap \
             450.00ms; qos.lease_duration 500.00ms, margin 50.00ms (10%)"
        ),
        "{out}"
    );
    assert!(
        out.contains("warning[silence-margin]")
            && out.contains("the run's worst gap 450.00ms leaves 50.00ms (10%)"),
        "{out}"
    );

    let (code, out) = check_takeover(
        "contract_takeover_named_link",
        &["--against", run, "--silence-margin", "5"],
    );
    assert_eq!(code, 0, "{out}");
    assert!(!out.contains("silence-margin]"), "{out}");

    let (code, out) = check_takeover(
        "contract_takeover_named_link",
        &["--against", run, "--deny", "silence-margin"],
    );
    assert_ne!(code, 0, "{out}");
}

/// Phase 85 T1 (I1): the island's shape -- an availability publisher outside
/// the tree, behind a link the detecting subscriber states as
/// `max_transport: 57ms`, and a `call_mrm` that holds only the tick and the
/// work (149 ms). The route reads link + path on the guard edge, and the hop
/// after the window's deadline is charged no link: the request ends within
/// 10149 ms. Without the key the routes are 57 ms shorter, so `--explain`
/// changes with it (it was byte-identical before I1).
#[test]
fn takeover_link_is_charged_on_the_guard_edge() {
    let (code, out) = check_takeover("contract_takeover_link", &["--explain"]);
    assert_eq!(code, 0, "{out}");
    for needle in [
        "hpc_loss  estop        mrc      500.00      0.00  239.33   4165.33 derived   4904.67  10000.00   5095.33",
        // rlm v0.3.18: a dwelling level's row has a total, and is judged
        // against its own `within` only (none here), not the FTTI.
        "odd_exit  takeover     dwell    100.00      0.00  206.00  dwell >=10000.00    306.00         -         -",
        "odd_exit  comfortable  level    100.00  10206.00  192.33   9996.67 derived  20495.00  30000.00   9505.00",
        "odd_exit  estop        mrc      100.00  10206.00  182.33   4165.33 derived  14653.67  30000.00  15346.33",
        "hpc_loss/estop: route = link 57.00ms (max_transport into '/handler/availability', \
         sub-level; link 'handler_availability') + path 182.33ms",
        "odd_exit/takeover: route = link 57.00ms (max_transport into '/handler/availability', \
         sub-level; link 'handler_availability') + path 149.00ms",
        "odd_exit/comfortable: route = path 149.00ms; the guard edge's link (57.00ms into \
         '/handler/availability') is not charged after a dwell's deadline",
        "odd_exit/takeover: lasts at least 10000.00ms once on, and ends within 10149.00ms",
        "reaction route link 57.00ms into /handler/availability + /handler/call_mrm",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    // The charged declaration is no longer `declared-not-charged`; the
    // driver's 143 ms is on no guard edge, so it still is.
    assert_eq!(
        out.matches("info[declared-not-charged]").count(),
        1,
        "{out}"
    );
    assert!(
        out.contains(
            "`nodes.handler.sub.control_mode.max_transport: 143ms` on '/handler/control_mode' \
             (link 'handler_control_mode')"
        ),
        "{out}"
    );
}

/// Phase 85 T2 (D3): an on-demand publisher (rlm v0.1.49 `on_demand: true`)
/// reaches the model as a statement -- `aperiodic: true` (schema 4) and no rate -- so
/// the image derives no rate monitor for it; a subscriber that requires a
/// rate of it is a `rate-hierarchy` error.
#[test]
fn an_on_demand_publisher_promises_no_rate() {
    let base = fixtures::repo_root().join("tests/fixtures");
    assert!(
        check_fixture("contract_on_demand").contains("0 with errors"),
        "{}",
        check_fixture("contract_on_demand")
    );
    let model_path = std::env::temp_dir().join("play_launch_p85_d3_model.yaml");
    let status = play_launch_cmd()
        .arg("resolve")
        .arg(base.join("contract_on_demand/launch/bringup.launch.xml"))
        .arg("-o")
        .arg(&model_path)
        .status()
        .expect("resolve runs");
    assert!(status.success(), "resolve failed");
    let model = std::fs::read_to_string(&model_path).expect("model written");
    assert!(
        model.contains("/operator/limit:\n      aperiodic: true"),
        "{model}"
    );
    let _ = std::fs::remove_file(&model_path);

    let out = check_fixture("contract_on_demand_bad");
    assert!(
        out.contains(
            "error[rate-hierarchy]: design misfit: subscriber 'planner/limit' requires min_rate \
             (10 Hz), but \
             every publisher of the topic is aperiodic (`aperiodic: true` on 'operator/limit') \
             and promises no rate"
        ),
        "{out}"
    );
}

/// Phase 85 T2 (D1): a timer's release jitter (rlm v0.1.49). What waits for
/// a tick is charged period + jitter: the emergency operator's sampling hop
/// (33.33 + 5), and the window owner's notice of the deadline (100 + 18,
/// held by call_mrm's 149). The model carries the jitter beside the trigger.
#[test]
fn a_timers_release_jitter_is_charged_where_a_tick_is_waited_for() {
    let (code, out) = check_takeover("contract_takeover_jitter", &["--explain"]);
    assert_eq!(code, 0, "{out}");
    for needle in [
        "hpc_loss  estop        mrc      500.00      0.00  244.33   4165.33 derived   4909.67  10000.00   5090.33",
        "odd_exit  estop        mrc      100.00  10206.00  187.33   4165.33 derived  14658.67  30000.00  15341.33",
        "/handler/call_mrm -> /estop_op/on_timer (+33.33ms sampling + 5.00ms jitter) = 187.33ms",
        "odd_exit/takeover: lasts at least 10000.00ms once on, and ends within 10149.00ms: \
         /handler reads the deadline on its 100.00ms timer ('on_timer') released up to 18.00ms \
         late, charged inside /handler/call_mrm 149.00ms",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    assert!(!out.contains("[dwell-expiry]"), "{out}");

    let launch = fixtures::repo_root()
        .join("tests/fixtures/contract_takeover_jitter/launch/bringup.launch.xml");
    let model_path = std::env::temp_dir().join("play_launch_p85_d1_model.yaml");
    let status = play_launch_cmd()
        .arg("resolve")
        .arg(&launch)
        .arg("-o")
        .arg(&model_path)
        .env(
            "AMENT_PREFIX_PATH",
            fixtures::repo_root().join("tests/fixtures/contract_takeover/ament"),
        )
        .status()
        .expect("resolve runs");
    assert!(status.success(), "resolve failed");
    let model = std::fs::read_to_string(&model_path).expect("model written");
    assert!(model.contains("timer_jitter_ms: 18.0"), "{model}");
    assert!(model.contains("timer_jitter_ms: 5.0"), "{model}");
    let _ = std::fs::remove_file(&model_path);
}

/// Phase 85 D1, the two places 0.15.1 left out: a timer's release jitter
/// is charged wherever its period is. The gate that REPORTS odd_exit is on a
/// 10 Hz timer released up to 6 ms late, so the fault's detection is
/// 100 + 6 + 20 (not 120), and the scope path through the gate carries the
/// jitter in its sampling cost (332 = 226 event-segment + 106 sampling,
/// against 330 declared; without the jitter it was 326 and passed).
#[test]
fn a_timers_release_jitter_is_charged_in_detection_and_the_critical_path() {
    let (code, out) = check_takeover("contract_takeover_gate_jitter", &["--explain"]);
    assert_eq!(code, 0, "{out}");
    for needle in [
        "detection 126.00ms (/gate/availability reports every 100.00ms + 6.00ms jitter + 20.00ms)",
        "odd_exit  takeover     dwell    126.00",
        "warning[chain-latency]: event chain 'sys.notice' (scope 0) max_latency_ms (330) is less \
         than critical path: /gate/on_timer (+106.00ms sampling)",
        "/handler/call_mrm = 332.00ms (226.00ms event-segment + 106.00ms sampling_cost)",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
}

/// Phase 85 T2 (D1): the same ladder with a call_mrm of 110 ms. Against a
/// bare 100 ms period it held the late notice; against the stated 18 ms of
/// release jitter it leaves 8 ms charged nowhere, once per rung below.
#[test]
fn window_expiry_reads_the_owners_release_jitter() {
    let (code, out) = check_takeover("contract_takeover_jitter_short", &[]);
    assert_eq!(code, 1, "{out}");
    for rung in ["comfortable", "estop"] {
        let needle = format!(
            "degradation level '{rung}' is charged from the deadline of 'takeover' (10000.00ms), \
             and /handler \
             reads the deadline on its 100.00ms timer ('on_timer') released up to 18.00ms late, \
             but the route charges /handler/call_mrm only 110.00ms, so up to 8.00ms of the late \
             notice is charged nowhere"
        );
        assert!(out.contains(&needle), "expected `{needle}`:\n{out}");
    }
    assert_eq!(out.matches("error[dwell-expiry]").count(), 2, "{out}");
}

/// Phase 84: the window is charged up to its deadline, so the route below
/// must hold the owner's late notice of it. A 5 Hz tick under a 110 ms hop
/// leaves 90 ms charged nowhere, once per rung below; the arithmetic itself
/// is unchanged (no slack is added to make it pass).
#[test]
fn window_expiry_names_a_notice_the_route_does_not_hold() {
    let (code, out) = check_takeover("contract_takeover_expiry_tick", &["--explain"]);
    assert_eq!(code, 1, "{out}");
    for rung in ["comfortable", "estop"] {
        let needle = format!(
            "hazard 'odd_exit': degradation level '{rung}' is charged from the deadline of \
             'takeover' \
             (10000.00ms), and /handler reads the deadline on its 200.00ms timer ('on_timer'), \
             but the route charges /handler/call_mrm only 110.00ms, so up to 90.00ms of the late \
             notice is charged nowhere"
        );
        assert!(out.contains(&needle), "expected `{needle}`:\n{out}");
    }
    assert_eq!(out.matches("error[dwell-expiry]").count(), 2, "{out}");
    // Same numbers as contract_takeover: the rule does not move the budget.
    assert!(
        out.contains(
            "odd_exit  comfortable  level    120.00  10110.00  410.00   9996.67 derived  20636.67  30000.00   9363.33"
        ),
        "{out}"
    );
}

/// Phase 84: a window bound to a node the route below does not start at --
/// nothing charges that node noticing the deadline -- and a node with no
/// timer publishing the rung's output, so when it notices is undeclared.
#[test]
fn window_expiry_names_an_owner_off_the_route() {
    let (code, out) = check_takeover("contract_takeover_expiry_owner", &[]);
    assert_eq!(code, 1, "{out}");
    for needle in [
        "error[dwell-expiry]",
        "degradation level 'comfortable' is charged from the deadline of 'takeover' (10000.00ms), and its \
         route starts at /handler/call_mrm, not at /planner, which enforces the dwell, and no timer \
         path of /planner reaches /planner_cmd -- nothing charges /planner noticing the deadline",
        "warning[dwell-expiry]",
        "mode 'takeover' waits 10000.00ms, enforced by /planner, but no timer path of /planner \
         publishes /tor_state, so when /planner notices the deadline is not declared",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    // The declaration warning is about the window, once.
    assert_eq!(out.matches("warning[dwell-expiry]").count(), 1, "{out}");
}

/// #20: the dwell's owner is not the detector, but it ends the dwell on its
/// own tick, and that tick reaches both levels below. Each is charged from
/// the deadline along the owner's timer path (the 100 ms tick and its 5 ms
/// on the first hop, then the route), not refused: no `dwell-expiry` at all,
/// and the window's note names the tick.
#[test]
fn window_expiry_charges_the_owners_tick_when_another_node_detects() {
    let (code, out) = check_takeover("contract_takeover_expiry_owner_tick", &["--explain"]);
    assert_eq!(code, 0, "{out}");
    assert!(!out.contains("[dwell-expiry]"), "{out}");
    for needle in [
        "odd_exit/takeover: lasts at least 10000.00ms once on, and ends within 10105.00ms: \
         /planner reads the deadline on its timer path 'on_tick', charged 105.00ms as the first \
         hop of the route below (/planner/on_tick (+100.00ms sampling))",
        "odd_exit  comfortable  level    120.00  10110.00  405.00   9996.67 derived  20631.67  30000.00   9368.33",
        "odd_exit  estop        mrc      120.00  10110.00  138.33   4165.33 derived  14533.67  30000.00  15466.33",
        "reaction route /planner/on_tick (+100.00ms sampling) -> /estop_op/on_timer (+33.33ms \
         sampling) = 138.33ms",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
}

/// #20, the other side: the owner's tick reaches the comfortable stop only.
/// That level is charged from it; the floor is not reachable from any timer
/// path of the owner, so its route still starts at the detector and the
/// error stands, once, with the declaration warning beside it.
#[test]
fn window_expiry_keeps_the_error_where_no_owner_tick_reaches_the_level() {
    let (code, out) = check_takeover("contract_takeover_expiry_owner_tick_off", &["--explain"]);
    assert_eq!(code, 1, "{out}");
    for needle in [
        "error[dwell-expiry]",
        "hazard 'odd_exit': degradation level 'estop' is charged from the deadline of 'takeover' \
         (10000.00ms), and its route starts at /handler/call_mrm, not at /planner, which enforces \
         the dwell, and no timer path of /planner reaches /estop_cmd -- nothing charges /planner \
         noticing the deadline",
        "warning[dwell-expiry]",
        "no timer path of /planner reaches 'estop' (/estop_cmd) either",
        "odd_exit  comfortable  level    120.00  10110.00  405.00   9996.67 derived  20631.67  30000.00   9368.33",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    assert_eq!(out.matches("error[dwell-expiry]").count(), 1, "{out}");
    assert_eq!(out.matches("warning[dwell-expiry]").count(), 1, "{out}");
    assert!(
        !out.contains("degradation level 'comfortable' is charged"),
        "{out}"
    );
}

/// Phase 83: every structural takeover rule, once, with the file and line.
#[test]
fn takeover_structure_rules_fire_on_their_fixture() {
    let (code, out) = check_takeover("contract_takeover_bad", &[]);
    assert_eq!(code, 1, "{out}");
    for needle in [
        "error[when-requires-reported]: bringup.contract.yaml:",
        "names a value fault (stop == true) with `on: [omission]`",
        "error[when-field-unknown]: bringup.contract.yaml:",
        "has no such field (it has stamp, stop, autonomous, comfortable_stop)",
        "with 'MANUALL', which demo_msgs/msg/ControlMode does not declare as a constant (it declares NO_COMMAND=0, AUTONOMOUS=1, MANUAL=4)",
        "which is `builtin_interfaces/Time` -- not a scalar",
        "warning[when-field-unknown]",
        "other_msgs/msg/Opaque, but its definition is not on the ament index",
        "error[dwell-at-mrc]",
        "mode 'stopping' falls to 'parked' last, and 'parked' has a 30000ms dwell",
        "error[transition-target]",
        "exits to 'estop', which is a degradation level of the `fallback:` sequence of 'engaged'",
        "error[transition-unwired]",
        "mode 'hold' exits when 'driver_took_over' holds (/control_mode), but no node that implements the level (/holder) takes it on a path trigger",
        "warning[dwell-unbound]",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
}

/// Phase 83: the arithmetic, one term broken per rule. The dwell-param
/// mismatch, the cumulative rung budget, a derived settle that contradicts a
/// measured one, one that cannot be derived, one with no entry speed, and
/// phase 7's miss: the same floor from 4.23 m/s instead of 3.0.
#[test]
fn takeover_budget_rules_fire_on_their_fixture() {
    let (code, out) = check_takeover("contract_takeover_budget", &["--explain"]);
    assert_eq!(code, 1, "{out}");
    // Every error here is cross-scope, and the one manifest is not clean
    // for that: it used to read "1 clean, 0 with errors (4 errors ...)".
    assert!(
        out.contains("1 manifest(s) checked: 0 clean, 1 with errors (4 errors"),
        "{out}"
    );
    for needle in [
        "error[dwell-param]",
        "bound to `handler.takeover_timeout`, which resolves to 12.0 s = 12000.00ms, not the 10000.00ms the dwell declares",
        "error[degradation-level-time]",
        "fallback level 'comfortable' cannot make the fault-tolerant time interval",
        "detection 120.00ms + 'takeover' reaction 110.00ms + dwell 10000.00ms + reaction 410.00ms + settle 9996.67ms = 20636.67ms against 20000.00ms",
        "warning[settle-conflict]",
        "the literal settle 5000.00ms and vehicle.braking 1.1.0's 9996.67ms differ by 50.0%",
        "warning[settle-entry-missing]",
        "hazard 'odd_exit_unbounded' reaches degradation level 'comfortable'",
        "falling back to the literal settle 5000.00ms",
        "error[settle-param-unresolved]",
        "`$(param target_decel) m/s^2`: no launch source sets `target_decel` on /estop_op",
        "warning[reaction-unbudgeted]",
        // 4.23 m/s: 2525.33 ms, and the 3 s interval is missed.
        "hazard 'hpc_observed', degradation level 'estop_ok': settle = 2525.33ms derived by vehicle.braking",
        "hazard 'hpc_observed': detection 500.00ms",
        "= 3168.67ms exceeds the fault-tolerant time interval 3000.00ms",
        // Phase 84: this handler declares no tick, so when it reads the
        // deadline is unstated.
        "warning[dwell-expiry]",
        "no timer path of /handler publishes /tor_state, so when /handler notices the deadline \
         is not declared",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    // One finding per declaration, however many hazards walk through it.
    assert_eq!(
        out.matches("error[settle-param-unresolved]").count(),
        1,
        "{out}"
    );
}

/// Phase 83: an exit on a rung with no window is a parse error, and the
/// file is refused whole, at the line of the key.
#[test]
fn an_exit_without_a_window_refuses_the_contract() {
    let (code, out) = check_takeover("contract_takeover_exit", &[]);
    // Phase 85 I4: a refusal is its own exit status, not a rule failure.
    assert_eq!(code, 3, "{out}");
    assert!(out.contains("error[manifest-parse]"), "{out}");
    assert!(out.contains("bringup.contract.yaml:"), "{out}");
    assert!(
        out.contains(
            "at 'modes.takeover.transitions[0]': a transition is only for a level with a `dwell:`"
        ),
        "{out}"
    );
}

/// An action nobody serves is an Error, and the cross-scope loop is the only
/// thing that can say so.
///
/// `load_manifests` drops every per-manifest `dangling-entity` diagnostic (and
/// `service-wiring`) because the cross-scope index is authoritative for them —
/// but the replacement in `run_cross_scope_checks` iterated `index.topics` and
/// `index.services` and never `index.actions`, while rlm's own rule DOES check
/// actions. So for actions alone the suppression removed a real check and
/// nothing re-emitted it: this fixture reported "1 clean, 0 with errors" and
/// exited 0.
///
/// The fixture carries three actions so the rule is falsifiable in both
/// directions — a loop that reported every action with a client would pass a
/// test that only asserted the first row.
#[test]
fn an_action_with_no_server_anywhere_is_reported() {
    let out = check_fixture("contract_action_unserved");

    assert!(
        out.contains(
            "error[dangling-entity]: action '/nav/navigate_to_pose' has 0 servers across the \
             manifest tree (declared in 1 scope(s)) -- goals can't be processed"
        ),
        "{out}"
    );

    // Served in this tree, and served by another image: neither is a finding.
    for clean in ["/nav/dock", "/nav/remote_recovery"] {
        assert!(
            !out.contains(&format!("action '{clean}'")),
            "action '{clean}' should not be reported: {out}"
        );
    }

    // Exactly one, so the loop is not reporting every action with a client.
    assert_eq!(
        out.matches("error[dangling-entity]: action").count(),
        1,
        "{out}"
    );
    assert!(out.contains("0 clean, 1 with errors"), "{out}");
}

/// Phase 10 B1: a silence bound is the number the image runs. The binding
/// that disagrees with its launch value fails `max-outage-param` (rlm
/// v0.3.48, `max-age-param` before) once, with
/// the file and line; the one that agrees says nothing. The timers read
/// their parameters (`rate: $(param p) Hz`), so they cannot disagree, and
/// `timer-param` (which judged the refused `param:` binding) is gone.
#[test]
fn param_bindings_fail_on_disagreement() {
    let (code, out) = check_takeover("contract_param_bind", &[]);
    assert_eq!(code, 1, "{out}");
    for needle in [
        "error[max-outage-param]: bringup.contract.yaml:29: /handler/in declares `max_outage: \
         400.00ms`, bound to `param: timeout`, and 'timeout' resolves to 0.5 s = 500.00ms, not \
         the 400.00ms `max_outage` declares",
        "(1 errors, 0 warnings)",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    assert!(!out.contains("timer-param"), "{out}");
    assert_eq!(out.matches("error[max-outage-param]").count(), 1, "{out}");
}

/// Phase 10 B2: a written response beside a braking profile is added to the
/// derived settle; `settle-derived` prints both parts and the totals and
/// `--explain` carry the sum.
#[test]
fn a_settles_written_response_is_added_to_the_profile() {
    let (code, out) = check_takeover("contract_takeover_response", &["--explain"]);
    assert_eq!(code, 0, "{out}");
    for needle in [
        // Phase 91 E8: vehicle.braking reads the response itself.
        "hazard 'hpc_loss', degradation level 'estop': settle = 2333.33ms derived by vehicle.braking 1.1.0",
        "response = 300 ms   (300ms)",
        "settle = 10496.67ms derived by vehicle.braking 1.1.0",
        "= 2976.67ms fits the fault-tolerant time interval 3000.00ms with 23.33ms of slack",
        "odd_exit  comfortable  level    120.00  10110.00  410.00  10496.67 derived  21136.67",
        "hpc_loss/estop: settle = profile 2033.33ms + response 300.00ms",
        "odd_exit/comfortable: settle = profile 9996.67ms + response 500.00ms",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
}

/// Phase 10 B7: `--explain` says where each stated budget comes from, per
/// row of the fault-reaction table and per budget, and marks every total
/// that contains a measured term as measured, not a bound. Measured terms
/// that reproduce their budgets leave `budget-rule` quiet.
#[test]
fn explain_prints_each_budgets_source() {
    let (code, out) = check_takeover("contract_budget_sources", &["--explain"]);
    assert_eq!(code, 0, "{out}");
    assert!(!out.contains("budget-rule"), "{out}");
    for needle in [
        "SLACK  SOURCES",
        "hpc_loss  estop        mrc      500.00      0.00  143.33   2033.33 derived   2676.67   \
         3000.00    323.33  measured",
        "9363.33  analysed+measured+requirement",
        // Phase 93: the row's LEVEL, and the unsupervised terms named.
        "hpc_loss/estop: TOTAL 2676.67 is unsupervised: it contains \
         nodes.handler.paths.call_mrm.max_latency",
        "odd_exit/comfortable: TOTAL 20636.67 is unsupervised: it contains \
         nodes.handler.paths.call_mrm.max_latency, nodes.planner.paths.follow.max_latency",
        "warning[measured-unsupervised]",
        "-- Stated budgets (--explain, ms) --",
        "measured: tick 100 + 5 x 1.2 (n=600) = 106.00 -> 106, work 3.2 x 1.2 (n=12) = 3.84 -> 4",
        "measured: 250 x 1.2 (n=5) = 300.00 -> 300",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    let row = |key: &str| {
        out.lines()
            .find(|l| l.starts_with(key))
            .unwrap_or_else(|| panic!("no row {key}:\n{out}"))
            .to_string()
    };
    assert!(row("hazards.hpc_loss.ftti").contains("requirement"));
    assert!(row("nodes.gate.paths.report.max_latency").contains("analysed"));
    assert!(row("nodes.handler.paths.on_timer.max_latency").contains("unstated"));
}

/// Phase 10 B7: a measured budget whose stated observations do not give it
/// under the rule fails `budget-rule`, with the arithmetic.
#[test]
fn a_measured_budget_its_observations_do_not_give_is_budget_rule() {
    let (code, out) = check_takeover("contract_budget_rule", &[]);
    assert_eq!(code, 1, "{out}");
    for needle in [
        "error[budget-rule]: bringup.contract.yaml:124: `nodes.handler.paths.call_mrm.max_latency: \
         110ms` is measured, but its observations give 112ms (tick 100 + 5 x 1.2 (n=600) = 106.00 \
         -> 106, work 5 x 1.2 (n=12) = 6.00 -> 6;",
        "error[budget-rule]: bringup.contract.yaml:157: `nodes.planner.paths.follow.max_latency: \
         300ms` is measured, but its observations give 288ms (240 x 1.2 (n=5) = 288.00 -> 288;",
        // Phase 93: the two measured budgets nothing supervises warn. Phase
        // 95: so do the floor's crossings of a call with no stated wait
        // (`call-unbounded-mrc`: the emergency call on both hazards; the
        // comfortable call states its timeout). rlm v0.3.37: the two
        // contract-side observations are `deprecated-spelling` (register
        // K12: they belong in the target's platform file).
        "(2 errors, 8 warnings)",
        "warning[deprecated-spelling]",
        "warning[call-unbounded-mrc]",
        "warning[measured-unsupervised]",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
}

/// Phase 10 B8: `--explain` lists, per stated budget, what checks it, and
/// `declared-not-charged` says the same about a `max_transport` no hazard
/// charges.
#[test]
fn explain_lists_what_checks_each_stated_budget() {
    let (code, out) = check_takeover("contract_takeover_link", &["--explain"]);
    assert_eq!(code, 0, "{out}");
    let row = |key: &str| {
        out.lines()
            .find(|l| l.starts_with(key))
            .unwrap_or_else(|| panic!("no row {key}:\n{out}"))
            .to_string()
    };
    assert!(
        row("hazards.hpc_loss.ftti").ends_with("fault-reaction sum (the interval)"),
        "{out}"
    );
    assert!(
        row("modes.takeover.dwell").contains("fault-reaction sum (odd_exit); dwell-param"),
        "{out}"
    );
    for line in out
        .lines()
        .filter(|l| l.contains("info[declared-not-charged]"))
    {
        let key = line
            .split('`')
            .nth(1)
            .and_then(|k| k.split(':').next())
            .expect("the message names the key");
        let by = row(key);
        if by.ends_with("nothing") {
            assert!(line.contains("nothing else checks it either"), "{line}");
        } else {
            assert!(line.contains("; it is checked by "), "{line}\n{by}");
        }
    }
}

/// Phase 90 G5: a written criticality on a node a hazard reaches is an
/// error, agreeing (`derivable-criticality`) or not (`criticality-mismatch`),
/// and the fix is to delete it. A label on a node no hazard reaches stands.
#[test]
fn a_written_criticality_on_a_reached_node_is_an_error() {
    let out = check_fixture("contract_criticality_written");
    for needle in [
        "error[derivable-criticality]: node /safety/brake_controller declares criticality 'high'",
        "ASIL_D reacts hazard 'drive_blind'",
        "Fix: delete `criticality: high`",
        "error[criticality-mismatch]: node /safety/obstacle_detector declares criticality 'low'",
        "detects hazard 'drive_blind' (ASIL_D), which derives high",
        "Fix: delete `criticality: low`",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    assert!(
        !out.contains("trip_logger"),
        "an unreached node's label stands:\n{out}"
    );
    assert!(out.contains("(2 errors,"), "{out}");
}

/// Phase 90 G4, refused since rlm v0.3.15 (play_launch phase 104 S1):
/// `exit: { on }` is a parse error naming `holds:`, and `reaction: <mode>`
/// is `error[reaction-names-mode]` naming `leaves:`; since rlm v0.3.17 a
/// subscriber's own `max_transport` is a parse error naming a link (the
/// first refusal the file meets since v0.3.27, at the endpoint); and since
/// rlm v0.3.36 (phase 107 D) a mode's `exit:` itself is refused naming
/// `transitions:`.
/// `migrate --write` gives a contract that checks exactly as its current
/// twin does.
#[test]
fn removed_spellings_are_refused_and_migrate_to_the_current_twin() {
    let (code, old) = check_takeover("contract_spelling_deprecated", &[]);
    assert_eq!(code, 3, "an inline transport is a parse error:\n{old}");
    assert!(
        old.contains("Refused on an endpoint since v0.3.27") && old.contains("`link: <l>`"),
        "{old}"
    );

    let (_tmp, dir) = fixture_copy("contract_spelling_deprecated");
    let contract = dir.join("bringup.contract.yaml");
    // The parse errors fixed by hand (`exit.on`, the inline transports): the
    // mode in `reaction:` is the consumer's refusal, one per hazard.
    let text = std::fs::read_to_string(&contract).unwrap();
    std::fs::write(
        &contract,
        format!(
            "{}\nlinks:\n  a: {{ max_transport: 57ms }}\n  c: {{ max_transport: 143ms }}\n",
            text.replace(
                "exit: { on: driver_took_over, to: manual }",
                "transitions: [{ to: manual, guard: { holds: driver_took_over } }]"
            )
            .replace("max_transport: 57ms", "link: a")
            .replace("{ max_transport: 143ms }", "{ link: c }")
        ),
    )
    .unwrap();
    let launch = dir.join("bringup.launch.xml");
    let (_, half) = check_launch_takeover(&launch, &[]);
    assert_eq!(
        half.matches("error[reaction-names-mode]").count(),
        2,
        "{half}"
    );
    assert!(
        half.contains(
            "hazard 'hpc_loss': `reaction: engaged` names a mode, the spelling ros-contract \
             v0.3.15 removed"
        ),
        "{half}"
    );

    std::fs::write(&contract, &text).unwrap();
    let (code, out) = migrate(&contract, &["--write"]);
    assert_eq!(code, 0, "{out}");
    let (code_old, old) = check_launch_takeover(&launch, &["--explain"]);
    let (code_new, new) = check_takeover("contract_takeover_jitter", &["--explain"]);
    assert_eq!((code_old, code_new), (0, 0), "{old}");
    let findings = |out: &str| {
        let mut v: Vec<String> = out
            .lines()
            .filter(|l| l.contains("info[") || l.contains("error[") || l.contains("warning["))
            .filter(|l| !l.contains("deprecated-implicit-extension"))
            .map(without_lines)
            .collect();
        v.sort();
        v
    };
    assert_eq!(findings(&old), findings(&new));
}

/// A finding with its `bringup.contract.yaml:<line>` site reduced to the
/// file: the deprecated fixture carries a longer header comment.
fn without_lines(l: &str) -> String {
    let key = "bringup.contract.yaml:";
    let mut out = String::new();
    let mut rest = l;
    while let Some(i) = rest.find(key) {
        out.push_str(&rest[..i + key.len()]);
        rest = rest[i + key.len()..].trim_start_matches(|c: char| c.is_ascii_digit());
    }
    out.push_str(rest);
    out
}

/// rlm v0.3.22 (S3): the supervision terms are the platform file's. A
/// contract's root `supervision:` is refused since rlm v0.3.27, naming the
/// platform file.
#[test]
fn a_contracts_supervision_is_refused() {
    let (_tmp, dir) = fixture_copy("contract_supervised");
    let contract = dir.join("bringup.contract.yaml");
    let text = std::fs::read_to_string(&contract).unwrap();
    std::fs::write(
        &contract,
        format!("supervision: {{ tick: 2ms, switch: 0.05ms }}\n{text}"),
    )
    .unwrap();
    let (code, out) = check_launch(&dir.join("bringup.launch.xml"), &[]);
    assert_eq!(code, 3, "{out}");
    assert!(
        out.contains("refused here since v0.3.27") && out.contains("<stem>.system.<target>.yaml"),
        "{out}"
    );
}

/// rlm v0.3.27 (S3 at R+1): every pre-v0.3.19 spelling is refused (a parse
/// error naming its replacement, exit 3), `migrate --write` rewrites them
/// all, and the result checks: a client's `enters:` naming no mode is an
/// error. A client's mode under `reaction:`, which only the consumer can
/// tell from an event chain, is `error[reaction-names-mode]`.
#[test]
fn s3_old_spellings_are_refused_and_migrate() {
    let (_tmp, dir) = fixture_copy("contract_s3_spellings");
    let launch = dir.join("bringup.launch.xml");
    let contract = dir.join("bringup.contract.yaml");
    let (code, out) = check_launch(&launch, &[]);
    assert_eq!(code, 3, "{out}");
    assert!(
        out.contains("Renamed `capabilities:` in v0.3.19 and refused since v0.3.27"),
        "{out}"
    );
    let (code, m) = migrate(&contract, &["--write"]);
    assert_eq!(code, 0, "{m}");
    let migrated = std::fs::read_to_string(&contract).unwrap();
    let (code, out) = check_launch(&launch, &[]);
    assert_eq!(code, 1, "{out}");
    for needle in [
        "error[call-enters-unknown-mode]: bringup.contract.yaml:",
        "client 'handler.cli.operate': `on_rejected` enters 'nowhere'",
        "info[fault-reaction-time]",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    assert!(!out.contains("deprecated-spelling"), "{out}");
    // The one old spelling the parser cannot refuse.
    std::fs::write(
        &contract,
        migrated.replacen(
            "on_timeout: { enters: emergency_stop }",
            "on_timeout: { reaction: emergency_stop }",
            1,
        ),
    )
    .unwrap();
    let (code, out) = check_launch(&launch, &[]);
    assert_eq!(code, 1, "{out}");
    assert!(
        out.contains("error[reaction-names-mode]")
            && out.contains(
                "`on_timeout: { reaction: emergency_stop }` names a mode, refused since ros-contract v0.3.27"
            ),
        "{out}"
    );
}

/// Phase 90 G4: `leaves:` names a mode of the hazard's scope, never a path.
#[test]
fn enters_naming_no_mode_is_an_error() {
    let out = check_fixture("contract_enters_unknown");
    assert!(
        out.contains(
            "error[leaves-unknown-mode]: bringup.contract.yaml:39: hazard 'drive_blind' leaves \
             'safety.stop', which is not a mode in its scope. A hazard that reacts by one event \
             chain writes `reaction: safety.stop`"
        ),
        "{out}"
    );
    // Not read as a path either: no reaction is walked or charged.
    assert!(!out.contains("fault-reaction-time"), "{out}");
}

/// Phase 90 G4: a hazard leaves a mode or reacts by a path, not both.
#[test]
fn enters_and_reaction_together_refuse_the_contract() {
    let launch = fixtures::repo_root()
        .join("tests/fixtures/contract_enters_and_reaction/launch/bringup.launch.xml");
    let out = play_launch_cmd()
        .arg("check")
        .arg(&launch)
        .output()
        .expect("play_launch check runs");
    let text =
        String::from_utf8_lossy(&out.stdout).to_string() + &String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(3), "{text}");
    assert!(
        text.contains("error[manifest-parse]") && text.contains("not both"),
        "{text}"
    );
}

/// `play_launch check [extra] <launch>`: (exit code, stdout + stderr).
fn check_launch(launch: &std::path::Path, extra: &[&str]) -> (i32, String) {
    let out = play_launch_cmd()
        .arg("check")
        .args(extra)
        .arg(launch)
        .output()
        .expect("play_launch check runs");
    (
        out.status.code().unwrap_or(-1),
        String::from_utf8_lossy(&out.stdout).to_string() + &String::from_utf8_lossy(&out.stderr),
    )
}

/// `check_launch` with the takeover fixtures' message definitions on the
/// ament index, as `check_takeover` runs them.
fn check_launch_takeover(launch: &std::path::Path, extra: &[&str]) -> (i32, String) {
    let ament = fixtures::repo_root().join("tests/fixtures/contract_takeover/ament");
    let prefix = match std::env::var("AMENT_PREFIX_PATH") {
        Ok(p) if !p.is_empty() => format!("{}:{p}", ament.display()),
        _ => ament.display().to_string(),
    };
    let out = play_launch_cmd()
        .arg("check")
        .args(extra)
        .arg(launch)
        .env("AMENT_PREFIX_PATH", prefix)
        .output()
        .expect("play_launch check runs");
    (
        out.status.code().unwrap_or(-1),
        String::from_utf8_lossy(&out.stdout).to_string() + &String::from_utf8_lossy(&out.stderr),
    )
}

/// A fixture's `launch/` directory copied into a temporary directory, so a
/// test can migrate it in place.
fn fixture_copy(dir: &str) -> (tempfile::TempDir, std::path::PathBuf) {
    let tmp = tempfile::tempdir().unwrap();
    let src = fixtures::repo_root()
        .join("tests/fixtures")
        .join(dir)
        .join("launch");
    let dst = tmp.path().join("launch");
    std::fs::create_dir(&dst).unwrap();
    copy_dir(&src, &dst);
    (tmp, dst)
}

/// `src`'s files into `dst`, and its directories (a fixture's `rlm/`
/// extensions) recursively.
fn copy_dir(src: &std::path::Path, dst: &std::path::Path) {
    for e in std::fs::read_dir(src).unwrap() {
        let e = e.unwrap();
        let to = dst.join(e.file_name());
        if e.file_type().unwrap().is_dir() {
            std::fs::create_dir(&to).unwrap();
            copy_dir(&e.path(), &to);
        } else {
            std::fs::copy(e.path(), to).unwrap();
        }
    }
}

/// `play_launch migrate <args> <file>`: (exit code, stdout).
fn migrate(file: &std::path::Path, args: &[&str]) -> (i32, String) {
    let out = play_launch_cmd()
        .arg("migrate")
        .args(args)
        .arg(file)
        .output()
        .expect("play_launch migrate runs");
    (
        out.status.code().unwrap_or(-1),
        String::from_utf8_lossy(&out.stdout).to_string(),
    )
}

/// Phase 90 G3, refused since rlm v0.3.15: an `external_topics:` entry
/// and a path's legacy `input:` are parse errors naming the kept spelling;
/// `migrate --write` rewrites both and the contract checks.
#[test]
fn g3_removed_spellings_are_refused_and_migrate_to_a_contract_that_checks() {
    let (_tmp, dir) = fixture_copy("contract_spelling_deprecated_g3");
    let launch = dir.join("bringup.launch.xml");
    let contract = dir.join("bringup.contract.yaml");
    let (code, old) = check_launch(&launch, &[]);
    assert_eq!(code, 3, "{old}");
    assert!(
        old.contains("Removed in v0.3.15") && old.contains("topics.<name>.external"),
        "{old}"
    );

    let (code, out) = migrate(&contract, &["--write"]);
    assert_eq!(code, 0, "{out}");
    assert!(out.contains("1 rewritten (6 edit(s))"), "{out}");
    let migrated = std::fs::read_to_string(&contract).unwrap();
    assert!(
        !migrated.contains("\nexternal_topics:")
            && !migrated
                .lines()
                .any(|l| l.trim_start().starts_with("input:")),
        "{migrated}"
    );
    assert_eq!(migrate(&contract, &["--check"]).0, 0);
    let (code_new, new) = check_launch(&launch, &["--explain"]);
    assert_eq!(code_new, 0, "{new}");
    assert!(!new.contains("Removed in"), "{new}");
}

/// Phase 90 G3 (the bound part), refused since rlm v0.3.15: a topic-level
/// `max_transport` is a parse error naming the subscriber. `migrate` writes
/// it as a link the one subscriber of the same file names (rlm v0.3.16: one
/// step, not two through the deprecated inline form) and leaves the topic
/// with no subscriber for a hand edit, which the next check names.
#[test]
fn g3b_a_topic_transport_is_refused_and_migrates_onto_its_subscriber() {
    let (_tmp, dir) = fixture_copy("contract_spelling_deprecated_g3b");
    let launch = dir.join("bringup.launch.xml");
    let contract = dir.join("bringup.contract.yaml");
    let (code, old) = check_launch(&launch, &[]);
    assert_eq!(code, 3, "{old}");
    assert!(
        old.contains("Removed in v0.3.15") && old.contains("subscriber"),
        "{old}"
    );

    // The endpoint's own `max_transport` on /safety/brake_cmd is left for a
    // hand edit, so the file is still refused and `migrate` says so (exit
    // 2, nano-ros #7043).
    let (code, out) = migrate(&contract, &["--write"]);
    assert_eq!(code, 2, "{out}");
    assert!(
        out.contains(
            "max-transport-link: `max_transport: 3ms` -> (nothing) \
             (topics./safety/obstacles.max_transport)"
        ) && out.contains("1 rewritten (3 edit(s))")
            && out.contains("1 file(s) still refused after migrating"),
        "{out}"
    );
    let migrated = std::fs::read_to_string(&contract).unwrap();
    assert!(
        migrated.contains("link: safety_obstacles")
            && migrated.contains("  safety_obstacles: { max_transport: 3ms }\n")
            && migrated.contains("    max_transport: 1ms\n"),
        "the subscriber names a 3ms link; /safety/brake_cmd is left:\n{migrated}"
    );
    let (code, left) = check_launch(&launch, &[]);
    assert_eq!(code, 3, "the hand edit is left:\n{left}");
    std::fs::write(&contract, migrated.replace("    max_transport: 1ms\n", "")).unwrap();
    let (code, new) = check_launch(&launch, &["--explain"]);
    assert_eq!(code, 0, "{new}");
    assert!(new.contains("HAZARD"), "{new}");
}

/// Phase 98 N4: the keys renamed in rlm v0.3.3 (`window:`, `severity:`,
/// `severity_levels:`) are refused since v0.3.6 by a message naming the
/// new key and `migrate`, and `migrate --write` still rewrites them to a
/// contract that checks as its reference does (one fixture per rename).
#[test]
fn phase_98_old_keys_are_refused_and_migrate_to_the_reference_verdict() {
    // S4: contract_takeover with `window:`.
    let (code, old) = check_takeover("contract_spelling_deprecated_s4", &[]);
    assert_eq!(code, 3, "a refused contract exits EXIT_REFUSED: {old}");
    assert!(
        old.contains("error[manifest-parse]") && old.contains("Renamed `min_dwell:`"),
        "{old}"
    );
    let (_tmp, dir) = fixture_copy("contract_spelling_deprecated_s4");
    let (code, out) = migrate(&dir.join("bringup.contract.yaml"), &["--write"]);
    assert_eq!(code, 0, "{out}");
    assert_eq!(out.matches("window-min-dwell:").count(), 1, "{out}");
    let migrated = std::fs::read_to_string(dir.join("bringup.contract.yaml")).unwrap();
    assert!(
        migrated.contains("    dwell: { min: 10s, param: handler.takeover_timeout }\n"),
        "{migrated}"
    );

    // N1: `severity:` and `severity_levels:`, refused, then migrated to a
    // clean check.
    let (_tmp, dir) = fixture_copy("contract_spelling_deprecated_n1");
    let launch = dir.join("bringup.launch.xml");
    let contract = dir.join("bringup.contract.yaml");
    let (code, old) = check_launch(&launch, &[]);
    assert_eq!(code, 3, "a refused contract exits EXIT_REFUSED: {old}");
    assert!(
        old.contains("error[manifest-parse]")
            && (old.contains("Renamed `integrity:`")
                || old.contains("Renamed `integrity_levels:`"))
            && old.contains("migrate"),
        "{old}"
    );
    // Two passes: `severity_levels:` becomes `integrity_levels:`, which
    // becomes `use:` of the profile (rlm v0.3.24).
    let (code, out) = migrate(&contract, &["--write"]);
    assert_eq!(code, 0, "{out}");
    assert!(out.contains("1 rewritten (4 edit(s))"), "{out}");
    let (code_new, new) = check_launch(&launch, &["--explain"]);
    assert_eq!(code_new, 0, "{new}");
    assert!(!new.contains("deprecated-spelling"), "{new}");
    assert!(new.lines().any(|l| l.starts_with("HAZARD")), "{new}");
}

/// Phase 98 N6 at R+1 (rlm v0.3.9): `guards:`, `ingress:`, `on_demand:`
/// and `trigger: spontaneous`, read with a warning in v0.3.7/v0.3.8, are
/// refused (exit 3) by a message naming the new spelling and `migrate`;
/// `migrate --write` still rewrites all four, to a contract that checks
/// clean with its hazard table.
#[test]
fn phase_98_n6_old_spellings_are_refused_and_migrate() {
    let (_tmp, dir) = fixture_copy("contract_spelling_deprecated_n6");
    let launch = dir.join("bringup.launch.xml");
    let contract = dir.join("bringup.contract.yaml");
    let (code_old, old) = check_launch(&launch, &["--explain"]);
    assert_eq!(code_old, 3, "a refused contract exits EXIT_REFUSED: {old}");
    assert!(
        old.contains("error[manifest-parse]")
            && [
                "Renamed `monitors:`",
                "Renamed `arrival_curve:`",
                "Renamed `aperiodic:`",
                "renamed `trigger: aperiodic`",
            ]
            .iter()
            .any(|n| old.contains(n))
            && old.contains("migrate"),
        "{old}"
    );
    let (code, out) = migrate(&contract, &["--write"]);
    assert_eq!(code, 0, "{out}");
    assert!(out.contains("1 rewritten (4 edit(s))"), "{out}");
    let migrated = std::fs::read_to_string(&contract).unwrap();
    for gone in ["guards:", "ingress:", "on_demand:", "spontaneous"] {
        assert!(
            !migrated
                .lines()
                .filter(|l| !l.trim_start().starts_with('#'))
                .any(|l| l.contains(gone)),
            "{gone}: {migrated}"
        );
    }
    let (code_new, new) = check_launch(&launch, &["--explain"]);
    assert_eq!(code_new, 0, "{new}");
    assert!(!new.contains("deprecated-spelling"), "{new}");
    assert!(new.lines().any(|l| l.starts_with("HAZARD")), "{new}");
}

/// Phase 98 N6 M1 at R+1 (rlm v0.3.9): a platform file's `mapper:`, read
/// with a warning in v0.3.7/v0.3.8, is refused naming
/// `priority_assignment:`.
#[test]
fn a_platform_file_mapper_key_is_refused_naming_priority_assignment() {
    let launch = simple_launch_dir().join("pure_nodes.launch.xml");
    let tmp = tempfile::TempDir::new().unwrap();
    let old = tmp.path().join("old.system.posix.yaml");
    std::fs::write(
        &old,
        minimal_platform_file("posix").replace("priority_assignment:", "mapper:"),
    )
    .unwrap();
    let new = tmp.path().join("new.system.posix.yaml");
    std::fs::write(&new, minimal_platform_file("posix")).unwrap();
    let run = |p: &std::path::Path| {
        let o = play_launch_cmd()
            .args(["check", "--sched"])
            .arg(p)
            .arg(&launch)
            .output()
            .unwrap();
        (
            o.status.code().unwrap_or(-1),
            format!(
                "{}{}",
                String::from_utf8_lossy(&o.stdout),
                String::from_utf8_lossy(&o.stderr)
            ),
        )
    };
    let (code_old, out_old) = run(&old);
    let (code_new, out_new) = run(&new);
    assert_ne!(code_old, 0, "{out_old}");
    assert_eq!(code_new, 0, "{out_new}");
    assert!(
        out_old.contains("`mapper:` was renamed `priority_assignment:`"),
        "{out_old}"
    );
    assert!(!out_new.contains("renamed"), "{out_new}");
}

/// Phase 90 G3: a node path's `drop:` refuses the contract (exit 3).
/// `migrate` moves it to the path's one output topic, and since rlm v0.3.48
/// deletes it there on the next pass (`topic-drop-max-outage`: loss is
/// stated in time, on the subscribers), so the contract loads.
#[test]
fn g3b_a_node_path_drop_is_refused_and_migrates_to_its_topic() {
    let (_tmp, dir) = fixture_copy("contract_node_path_drop_removed");
    let launch = dir.join("bringup.launch.xml");
    let contract = dir.join("bringup.contract.yaml");
    let (code, out) = check_launch(&launch, &[]);
    assert_eq!(code, 3, "{out}");
    for needle in [
        "error[manifest-parse]",
        "at 'nodes.obstacle_detector.paths.detect.drop': Removed in v0.1.60",
        "`play_launch migrate` deletes it, naming the subscribers",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    let (code, out) = migrate(&contract, &["--write"]);
    assert_eq!(code, 0, "{out}");
    assert!(out.contains("node-path-drop-topic"), "{out}");
    assert!(out.contains("topic-drop-max-outage"), "{out}");
    let migrated = std::fs::read_to_string(&contract).unwrap();
    assert!(!migrated.contains("drop: 1 / 100"), "{migrated}");
    let (code, out) = check_launch(&launch, &[]);
    assert_eq!(code, 0, "{out}");
    assert!(!out.contains("manifest-parse"), "{out}");
}

/// rlm v0.3.48: `outage-tightness` on the merged graph (`drop-tightness`
/// before). The event chain's end, tracker/objects, tolerates 100ms; the hop
/// detector/raw, stated in the child contract, may be silent 90ms and its
/// silence arrives 15ms later. Only the checker's cross-scope route sees
/// both.
#[test]
fn outage_tightness_compares_an_end_with_a_hop_of_another_contract() {
    let out = check_fixture("contract_outage_tightness");
    let hits: Vec<&str> = out
        .lines()
        .filter(|l| l.contains("warning[outage-tightness]"))
        .collect();
    assert_eq!(hits.len(), 1, "{out}");
    assert!(
        hits[0].contains(
            "event chain 'e2e': its end '/perception/tracker/objects' tolerates an outage of \
             100ms, but a hop may be silent 90ms and its silence arrives 15ms later: 105ms, \
             past the end's bound, at hop '/perception/detector/raw'"
        ),
        "{out}"
    );
}

/// rlm v0.3.48: `depends_on` is judged on the merged tree. A topic in the
/// root contract depending on one only the child contract declares is
/// clean (rlm's per-manifest rule reads it as unknown, so its finding is
/// dropped); one naming a topic no contract declares is `depends-on-unknown`.
#[test]
fn depends_on_is_judged_on_the_merged_tree() {
    let src = fixtures::repo_root().join("tests/fixtures/contract_outage_tightness/launch");
    for (dep, unknown) in [("/sensing/raw", false), ("/sensing/nowhere", true)] {
        let tmp = tempfile::TempDir::new().expect("temp dir");
        let dir = tmp.path().join("launch");
        std::fs::create_dir_all(&dir).unwrap();
        for e in std::fs::read_dir(&src).unwrap() {
            let e = e.unwrap();
            std::fs::copy(e.path(), dir.join(e.file_name())).unwrap();
        }
        let contract = dir.join("bringup.contract.yaml");
        let text = std::fs::read_to_string(&contract).unwrap();
        let edited = text.replacen(
            "    sub: [tracker/objects]\n",
            &format!("    sub: [tracker/objects]\n    depends_on: {dep}\n"),
            1,
        );
        assert_ne!(text, edited, "the fixture's topic moved");
        std::fs::write(&contract, edited).unwrap();
        let (_, out) = check_launch(&dir.join("bringup.launch.xml"), &[]);
        assert_eq!(
            out.matches("error[depends-on-unknown]").count(),
            usize::from(unknown),
            "{dep}: {out}"
        );
        if unknown {
            assert!(
                out.contains("which no contract of the launch tree declares"),
                "{out}"
            );
        }
    }
}

/// #259: a `depends_on` cycle through two contracts is a cycle, and a node
/// that subscribes a topic but not the one it depends on is
/// `depends-on-unread`. Each falsifiable both ways on the merged tree.
#[test]
fn depends_on_cycles_and_unread_dependencies_are_judged_across_contracts() {
    let src = fixtures::repo_root().join("tests/fixtures/contract_outage_tightness/launch");
    // (root edits, child edits) -> the check's output.
    let run = |root: &[(&str, &str)], child: &[(&str, &str)]| {
        let tmp = tempfile::TempDir::new().expect("temp dir");
        let dir = tmp.path().join("launch");
        std::fs::create_dir_all(&dir).unwrap();
        for e in std::fs::read_dir(&src).unwrap() {
            let e = e.unwrap();
            std::fs::copy(e.path(), dir.join(e.file_name())).unwrap();
        }
        for (file, edits) in [
            ("bringup.contract.yaml", root),
            ("perception.contract.yaml", child),
        ] {
            let path = dir.join(file);
            let mut text = std::fs::read_to_string(&path).unwrap();
            for (from, to) in edits {
                let edited = text.replacen(from, to, 1);
                assert_ne!(text, edited, "{file}: `{from}` moved");
                text = edited;
            }
            std::fs::write(&path, text).unwrap();
        }
        check_launch(&dir.join("bringup.launch.xml"), &[]).1
    };
    let root_dep = (
        "    sub: [tracker/objects]\n",
        "    sub: [tracker/objects]\n    depends_on: /sensing/raw\n",
    );
    let child_dep = (
        "    sub: [detector/raw]\n",
        "    sub: [detector/raw]\n    depends_on: /perception/objects\n",
    );

    // The cycle runs through both files.
    let out = run(&[root_dep], &[child_dep]);
    assert_eq!(out.matches("error[depends-on-cycle]").count(), 2, "{out}");
    // Negative control: one direction only.
    let out = run(&[root_dep], &[]);
    assert!(!out.contains("depends-on-cycle"), "{out}");
    // ... where the tracker takes objects and not the raw data they need.
    assert!(
        out.contains(
            "warning[depends-on-unread]: node '/perception/tracker' subscribes '/perception/objects'"
        ),
        "{out}"
    );
    // Negative control: the tracker subscribes the raw data too.
    let reads_raw = [
        root_dep,
        (
            "      objects:\n        max_outage: 100ms\n",
            "      objects:\n        max_outage: 100ms\n      raw: {}\n",
        ),
        (
            "  /perception/tracks:\n",
            "  /sensing/raw:\n    type: std_msgs/msg/String\n    sub: [tracker/raw]\n  /perception/tracks:\n",
        ),
    ];
    let out = run(&reads_raw, &[]);
    assert!(!out.contains("depends-on-unread"), "{out}");
    assert!(!out.contains("depends-on-unknown"), "{out}");
}

/// rlm v0.3.55 (register K38): a subscriber's `max_publish_age` is judged
/// on the resolved tree. The root's ekf names no source; its topic's
/// publisher, the relay, is in the child contract, whose driver states
/// `source_latency`. 2 + 2 + 3 = 7ms, past the ekf's 6ms. rlm's
/// per-manifest rule reads the age as unknown in the root, so only the
/// model's walk reports it, in text and in `--format json`.
#[test]
fn publish_age_is_judged_on_the_resolved_tree() {
    let out = check_fixture("contract_publish_age");
    let hits: Vec<&str> = out
        .lines()
        .filter(|l| l.contains("warning[publish-age-exceeds]"))
        .collect();
    assert_eq!(hits.len(), 1, "{out}");
    assert!(
        hits[0].contains(
            "subscriber '/ekf/imu' takes topic '/sensing/imu/relayed', whose samples may be \
             published as old as 7ms, past its `max_publish_age` of 6ms"
        ),
        "{out}"
    );
    // rlm's per-manifest rules of the same release reach the output too.
    assert!(out.contains("note[outages-unproven]"), "{out}");

    let launch =
        fixtures::repo_root().join("tests/fixtures/contract_publish_age/launch/bringup.launch.xml");
    let (code, json) = check_launch(&launch, &["--format", "json"]);
    assert_eq!(code, 0, "{json}");
    for needle in [
        "\"rule\": \"publish-age-exceeds\"",
        "\"path\": \"sub_endpoints./ekf/imu.max_publish_age\"",
        "\"rule\": \"outages-unproven\"",
    ] {
        assert!(json.contains(needle), "expected `{needle}`:\n{json}");
    }
}

/// rlm v0.3.56 (register K38): an external producer's `source_latency`
/// read from the launch tree, evaluated in its declaring scope: a scan period
/// of 6ms plus 1ms is 7ms, past the ekf's 6ms; at 5ms it meets it.
#[test]
fn publish_age_reads_an_external_source_latency_from_the_launch_tree() {
    let (_tmp, dir) = fixture_copy("contract_publish_age");
    std::fs::write(
        dir.join("bringup.contract.yaml"),
        "nodes:\n  ekf:\n    sub:\n      cloud: { max_publish_age: 6ms, max_latency: 5ms }\n\n\
         topics:\n  /points:\n    type: sensor_msgs/msg/PointCloud2\n    sub: [ekf/cloud]\n    \
         external: { side: pub, source_latency: $(var scan_period) ms + 1ms }\n",
    )
    .unwrap();
    let launch = dir.join("bringup.launch.xml");
    let text = std::fs::read_to_string(&launch).unwrap();
    let with_arg = |period: &str| {
        text.replacen(
            "<launch>\n",
            &format!("<launch>\n  <arg name=\"scan_period\" default=\"{period}\"/>\n"),
            1,
        )
    };
    std::fs::write(&launch, with_arg("6")).unwrap();
    let (code, out) = check_launch(&launch, &[]);
    assert_eq!(code, 0, "{out}");
    let hits: Vec<&str> = out
        .lines()
        .filter(|l| l.contains("warning[publish-age-exceeds]"))
        .collect();
    assert_eq!(hits.len(), 1, "{out}");
    assert!(
        hits[0].contains("subscriber '/ekf/cloud' takes topic '/points'")
            && hits[0].contains("as old as 7ms"),
        "{out}"
    );
    assert!(!out.contains("publish-age-unbounded"), "{out}");
    std::fs::write(&launch, with_arg("5")).unwrap();
    let (_, out) = check_launch(&launch, &[]);
    assert!(!out.contains("publish-age-"), "{out}");
}

/// rlm v0.3.57 (register K38): an external producer's `source_latency`
/// read from a launch configuration no launch file sets is unknown, not
/// `var-unset`: a deployment without that sensor has no number to give, so
/// the ekf's `max_publish_age` is `publish-age-unbounded`, naming the
/// configuration. A publisher's own `source_latency` keeps the error.
#[test]
fn publish_age_names_an_unset_external_source_latency_configuration() {
    let (_tmp, dir) = fixture_copy("contract_publish_age");
    std::fs::write(
        dir.join("bringup.contract.yaml"),
        "nodes:\n  ekf:\n    sub:\n      cloud: { max_publish_age: 6ms, max_latency: 5ms }\n\n\
         topics:\n  /points:\n    type: sensor_msgs/msg/PointCloud2\n    sub: [ekf/cloud]\n    \
         external: { side: pub, source_latency: $(var scan_period) ms + 1ms }\n",
    )
    .unwrap();
    let launch = dir.join("bringup.launch.xml");
    let (code, out) = check_launch(&launch, &[]);
    assert_eq!(code, 0, "{out}");
    assert!(!out.contains("var-unset"), "{out}");
    let hits: Vec<&str> = out
        .lines()
        .filter(|l| l.contains("warning[publish-age-unbounded]"))
        .collect();
    assert_eq!(hits.len(), 1, "{out}");
    assert!(
        hits[0].contains("subscriber '/ekf/cloud' requires samples of topic '/points'")
            && hits[0].contains(
                "`external.source_latency` of topic '/points' (it reads the launch \
                 configuration `scan_period`, which no launch file sets)"
            ),
        "{out}"
    );
}

/// rlm v0.3.59: an event chain judged at a node-internal mode (`in_mode`,
/// autoware-contract #122) leaves the other mode's path off its routes, and
/// the input only that path took off them too (#162); a
/// chain may start at a service request (#121); a false endpoint condition
/// drops the endpoint and its topic (#85); a topic key reads a launch
/// configuration (#83).
#[test]
fn chains_are_judged_in_their_modes_and_from_a_request() {
    let (_tmp, dir) = fixture_copy("contract_chain_modes");
    let (code, out) = check_launch(&dir.join("bringup.launch.xml"), &[]);
    assert_eq!(code, 0, "{out}");
    let warn = |rule: &str, chain: &str| {
        out.lines()
            .find(|l| l.contains(&format!("warning[{rule}]: event chain '{chain}'")))
            .map(str::to_string)
    };
    assert_eq!(warn("chain-latency", "s.kin_auto"), None, "{out}");
    // autoware-contract #162: an input whose every carrier runs in another
    // mode is no hop, not a route through the node-level vertex.
    assert_eq!(warn("chain-latency", "s.kin2_auto"), None, "{out}");
    assert!(
        warn("chain-unrouted", "s.ext2_auto")
            .is_some_and(|l| l.contains("no running path takes its input /s/ext2")),
        "{out}"
    );
    assert!(
        warn("chain-latency", "s.kin_any").is_some_and(|l| l.contains("992.00ms")),
        "{out}"
    );
    assert_eq!(warn("chain-unrouted", "s.request"), None, "{out}");
    assert!(
        warn("chain-latency", "s.request").is_some_and(|l| l.contains("= 107.00ms")),
        "{out}"
    );
    assert!(!out.contains("det03"), "{out}");
    // rlm v0.3.60: the dropped endpoint left the tracker's paths too.
    assert!(!out.contains("reads-unknown"), "{out}");
    assert!(!out.contains("only03"), "{out}");
    assert!(!out.contains("$(var camera)"), "{out}");
}

/// rlm v0.3.61. An exact join is judged by a common source, not a window
/// (autoware-contract #124); a fault reaction may be a path that reads the
/// input (#123), charged its trigger's next release; a chain that starts at
/// a guarded topic is charged its reaction's tick (#33); a launch file
/// included twice names its node from its argument (#29) and deviates a
/// cross-scope finding by that key (#84).
#[test]
fn v061_exact_joins_reading_reactions_and_included_twice() {
    let (_tmp, dir) = fixture_copy("contract_v061");
    let launch = dir.join("bringup.launch.xml");
    let (code, out) = check_launch(&launch, &[]);
    assert_eq!(code, 0, "{out}");
    let line = |needle: &str| out.lines().find(|l| l.contains(needle)).map(str::to_string);
    // #124: the scan and the cloud it was cut from match; an image and a
    // camera_info from two timers do not.
    assert_eq!(line("path 'update' on /s/grid"), None, "{out}");
    assert!(
        line("warning[sync-feasibility]: path 'classify' on /s/cls is an exact join")
            .is_some_and(|l| l.contains("no common upstream topic")),
        "{out}"
    );
    // #123: `correct` reads the twist and is its reaction: 100 + 10 ms.
    assert!(!out.contains("reaction-unreachable"), "{out}");
    assert!(!out.contains("reaction-within"), "{out}");
    // #33: the heartbeat timer's tick is charged on the chain's first hop.
    // The chain is stated at the root since rlm K49 (it spans the handler's
    // scope and the gate's), where the route search reaches the gate's
    // timer directly: the same 200ms, its tick as sampling cost.
    assert!(
        line("warning[chain-latency]: event chain 's.heartbeat_stop'").is_some_and(
            |l| l.contains("= 200.00ms (100.00ms event-segment + 100.00ms sampling_cost)")
        ),
        "{out}"
    );
    // #29 and #84: two instances, each deviated by the contract's own key.
    for s in ["a", "b"] {
        assert!(
            out.contains(&format!(
                "deviation[sync-feasibility]: path 'join' on /s/mon_{s} "
            )),
            "{out}"
        );
    }
    assert!(!out.contains("deviation-stale"), "{out}");
    assert!(!out.contains("$(var suffix)"), "{out}");
    // The dropped `watched` endpoint's 0 Hz floor is not read.
    assert!(!out.contains("value-range"), "{out}");

    // #123: the hop is judged against `within`, naming the wait.
    let contract = dir.join("bringup.contract.yaml");
    let text = std::fs::read_to_string(&contract).unwrap();
    std::fs::write(&contract, text.replace("within: 110ms", "within: 100ms")).unwrap();
    let (code, out) = check_launch(&launch, &[]);
    assert_eq!(code, 1, "{out}");
    assert!(
        out.lines()
            .find(|l| l.contains("error[reaction-within]"))
            .is_some_and(|l| l.contains("110.00ms") && l.contains("trigger's next release")),
        "{out}"
    );
}

/// autoware-contract #36: `--contracts` is repeatable. The roots are
/// searched in the order given, the first that has a file supplying it, so a
/// deployment's root overrides single files of a shared one.
#[test]
fn contracts_roots_are_searched_in_order() {
    let (_tmp, dir) = fixture_copy("contract_v061");
    let launch = dir.join("bringup.launch.xml");
    let roots = tempfile::tempdir().unwrap();
    let (first, second) = (roots.path().join("deploy"), roots.path().join("base"));
    for root in [&first, &second] {
        std::fs::create_dir_all(root.join("_/launch")).unwrap();
    }
    // The shared root carries every contract; the deployment only a bringup
    // whose chain has a looser bound.
    for f in ["bringup", "sys", "mon"] {
        let name = format!("{f}.contract.yaml");
        std::fs::copy(dir.join(&name), second.join("_/launch").join(&name)).unwrap();
    }
    // The chain is the root's since rlm K49.
    let bringup = std::fs::read_to_string(dir.join("bringup.contract.yaml")).unwrap();
    std::fs::write(
        first.join("_/launch/bringup.contract.yaml"),
        bringup.replace("max_latency: 150ms", "max_latency: 250ms"),
    )
    .unwrap();
    let (code, out) = check_launch(
        &launch,
        &[
            "--no-provider-contracts",
            "--contracts",
            first.to_str().unwrap(),
            "--contracts",
            second.to_str().unwrap(),
        ],
    );
    assert_eq!(code, 0, "{out}");
    assert!(
        out.contains("4 contract(s): 4 overlay, 0 provider"),
        "{out}"
    );
    // The deployment's bringup contract won: its chain meets 250 ms.
    assert!(!out.contains("event chain 's.heartbeat_stop'"), "{out}");
    // Given the other way round, the shared one wins.
    let (_, out) = check_launch(
        &launch,
        &[
            "--no-provider-contracts",
            "--contracts",
            second.to_str().unwrap(),
            "--contracts",
            first.to_str().unwrap(),
        ],
    );
    assert!(out.contains("event chain 's.heartbeat_stop'"), "{out}");
}

/// rlm v0.3.58 (register K38): a subscriber reached by two routes states
/// the larger of their bounds with `max(…)`, each route read from the
/// launch tree. The topic's samples are 7ms old: `max(6ms, 8ms)` meets it,
/// `max(6ms, 5ms)` does not, whichever route is the larger.
#[test]
fn publish_age_judges_the_larger_of_two_routes() {
    let (_tmp, dir) = fixture_copy("contract_publish_age");
    std::fs::write(
        dir.join("bringup.contract.yaml"),
        "nodes:\n  ekf:\n    sub:\n      cloud: { max_publish_age: 'max($(var lane) ms, $(var parking) ms)', \
         max_latency: 5ms }\n\n\
         topics:\n  /points:\n    type: sensor_msgs/msg/PointCloud2\n    sub: [ekf/cloud]\n    \
         external: { side: pub, source_latency: 7ms }\n",
    )
    .unwrap();
    let launch = dir.join("bringup.launch.xml");
    let text = std::fs::read_to_string(&launch).unwrap();
    let with_args = |lane: &str, parking: &str| {
        text.replacen(
            "<launch>\n",
            &format!(
                "<launch>\n  <arg name=\"lane\" default=\"{lane}\"/>\n  \
                 <arg name=\"parking\" default=\"{parking}\"/>\n"
            ),
            1,
        )
    };
    for (lane, parking) in [("6", "8"), ("8", "6")] {
        std::fs::write(&launch, with_args(lane, parking)).unwrap();
        let (code, out) = check_launch(&launch, &[]);
        assert_eq!(code, 0, "{out}");
        assert!(!out.contains("publish-age-"), "{lane}/{parking}: {out}");
        assert!(!out.contains("value-syntax"), "{out}");
    }
    std::fs::write(&launch, with_args("6", "5")).unwrap();
    let (code, out) = check_launch(&launch, &[]);
    assert_eq!(code, 0, "{out}");
    let hits: Vec<&str> = out
        .lines()
        .filter(|l| l.contains("warning[publish-age-exceeds]"))
        .collect();
    assert_eq!(hits.len(), 1, "{out}");
    assert!(
        hits[0].contains("subscriber '/ekf/cloud' takes topic '/points'")
            && hits[0].contains("as old as 7ms"),
        "{out}"
    );
}

/// The same tree with the driver's `source_latency` removed: an aperiodic
/// origin's age is unbounded, and the walk names the missing fact by the
/// model's entity.
#[test]
fn publish_age_names_the_missing_source_latency() {
    let (_tmp, dir) = fixture_copy("contract_publish_age");
    let contract = dir.join("sensing.contract.yaml");
    let text = std::fs::read_to_string(&contract).unwrap();
    let edited = text.replacen("{ data: { source_latency: 2ms } }", "{ data: {} }", 1);
    assert_ne!(text, edited, "the fixture's driver moved");
    std::fs::write(&contract, edited).unwrap();
    let (code, out) = check_launch(&dir.join("bringup.launch.xml"), &[]);
    assert_eq!(code, 0, "{out}");
    assert_eq!(
        out.matches("warning[publish-age-unbounded]").count(),
        1,
        "{out}"
    );
    assert!(
        out.contains("`source_latency` of publisher '/sensing/imu/imu_driver/data'"),
        "{out}"
    );
    assert!(!out.contains("publish-age-exceeds"), "{out}");
}

/// A subscriber both rlm's per-manifest rule and the tree's walk judge (the
/// ekf in the driver's own contract) is reported once, by the tree.
#[test]
fn publish_age_judged_in_one_manifest_is_reported_once() {
    let (_tmp, dir) = fixture_copy("contract_publish_age");
    std::fs::write(
        dir.join("bringup.contract.yaml"),
        "# The ekf moved into the child contract.\nnodes: {}\n",
    )
    .unwrap();
    let launch = dir.join("bringup.launch.xml");
    let text = std::fs::read_to_string(&launch).unwrap();
    std::fs::write(
        &launch,
        text.replacen(
            "  <node pkg=\"demo_nodes_cpp\" exec=\"listener\" name=\"ekf\"/>\n",
            "",
            1,
        ),
    )
    .unwrap();
    let sensing = dir.join("sensing.launch.xml");
    let text = std::fs::read_to_string(&sensing).unwrap();
    std::fs::write(
        &sensing,
        text.replacen(
            "</launch>",
            "  <node pkg=\"demo_nodes_cpp\" exec=\"listener\" name=\"ekf\"/>\n</launch>",
            1,
        ),
    )
    .unwrap();
    let contract = dir.join("sensing.contract.yaml");
    let text = std::fs::read_to_string(&contract).unwrap();
    let edited = text
        .replacen(
            "  monitor:\n",
            "  ekf:\n    sub: { imu: { max_publish_age: 6ms, max_latency: 5ms, max_outage: 15ms } }\n  monitor:\n",
            1,
        )
        .replacen(
            "pub: [relay/out] }",
            "pub: [relay/out], sub: [ekf/imu] }",
            1,
        );
    std::fs::write(&contract, edited).unwrap();
    let (_, out) = check_launch(&launch, &[]);
    assert_eq!(out.matches("[publish-age-exceeds]").count(), 1, "{out}");
    assert!(
        out.contains("subscriber '/sensing/imu/ekf/imu' takes topic '/sensing/imu/relayed'"),
        "{out}"
    );
}

/// The same fixture with the hop's `max_outage` at 80ms: 80 + 15 fits the
/// end's 100, so nothing is reported (the rule is not always on).
#[test]
fn outage_tightness_is_quiet_when_the_hop_fits() {
    let src = fixtures::repo_root().join("tests/fixtures/contract_outage_tightness/launch");
    let tmp = tempfile::TempDir::new().expect("temp dir");
    let dir = tmp.path().join("launch");
    std::fs::create_dir_all(&dir).unwrap();
    for e in std::fs::read_dir(&src).unwrap() {
        let e = e.unwrap();
        std::fs::copy(e.path(), dir.join(e.file_name())).unwrap();
    }
    let contract = dir.join("perception.contract.yaml");
    let text = std::fs::read_to_string(&contract).unwrap();
    let edited = text.replacen("max_outage: 90ms", "max_outage: 80ms", 1);
    assert_ne!(text, edited, "the fixture's hop outage moved");
    std::fs::write(&contract, edited).unwrap();
    let (_, out) = check_launch(&dir.join("bringup.launch.xml"), &[]);
    assert!(!out.contains("warning[outage-tightness]"), "{out}");
}

/// Phase 90 G6: a written settle's `response` is added to it, as to a
/// braking profile's: `--explain` charges 200 + 150 and prints both parts.
#[test]
fn g6_a_written_settle_adds_its_response() {
    let launch = fixtures::repo_root()
        .join("tests/fixtures/contract_settle_written_response/launch/bringup.launch.xml");
    let (code, out) = check_launch(&launch, &["--explain"]);
    assert_eq!(code, 0, "{out}");
    for needle in [
        "350.00 literal",
        "drive_blind/safety.stop: settle = written 200.00ms + response 150.00ms",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
}

/// rlm v0.3.46: a settle's duration read from the launch tree (a Velocity
/// over an Acceleration, both `$(param)`s of the brake controller through
/// `let:`) is evaluated per scope and charged as a written one: 1.5 m/s /
/// 10 m/s^2 = 150ms, plus the 150ms response, so 100 + 7 + 300 = 407ms.
/// `--explain` lists it under the values read from the launch tree. The
/// bare `settle: <reference>` charges the same number (no response).
#[test]
fn a_settle_read_from_the_launch_tree_is_charged() {
    let launch =
        fixtures::repo_root().join("tests/fixtures/contract_settle_read/launch/bringup.launch.xml");
    let (code, out) = check_launch(&launch, &["--explain"]);
    assert_eq!(code, 0, "{out}");
    for needle in [
        "reaction 307.00ms (reaction route /safety/obstacle_detector/declare_lost -> \
         /safety/brake_controller/emergency_stop = 7.00ms + settle 300.00ms) = 407.00ms fits \
         the fault-tolerant time interval 500.00ms",
        "drive_blind  safety.stop  mrc   100.00    0.00   7.00  300.00 literal  407.00  500.00  93.00",
        "drive_blind/safety.stop: settle = written 150.00ms + response 150.00ms",
        "-- Values read from the launch tree (--explain) --",
        "/safety/brake_controller paths.emergency_stop.safe_state.settle = 150 ms  <- $(let odd_speed) / $(let stop_decel)",
        "<- /safety/brake_controller max_vel = 1.5 m/s, bringup.launch.xml",
        "<- /safety/brake_controller emergency_acceleration = -10 m/s^2, bringup.launch.xml",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }

    let (_tmp, dir) = fixture_copy("contract_settle_read");
    let contract = dir.join("bringup.contract.yaml");
    let src = std::fs::read_to_string(&contract).unwrap();
    let bare = src.replacen(
        "settle: { duration: $(let odd_speed) / $(let stop_decel), response: 150ms }",
        "settle: $(let odd_speed) / $(let stop_decel)",
        1,
    );
    assert_ne!(bare, src, "the replacement missed");
    std::fs::write(&contract, bare).unwrap();
    let (code, out) = check_launch(&dir.join("bringup.launch.xml"), &["--explain"]);
    assert_eq!(code, 0, "{out}");
    for needle in [
        "settle 150.00ms) = 257.00ms fits the fault-tolerant time interval 500.00ms",
        "/safety/brake_controller paths.emergency_stop.safe_state.settle = 150 ms",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
}

/// Phase 91 E1: hand-written derivation records check as if derived. The
/// hazard's stated `fdti` (40ms) is charged before the detectors'
/// 100ms, the derived settle as any written one: 40 + 100 + 7 + 350 = 497ms.
/// `--explain` names what derived each value, its inputs and steps, and the
/// hazard's `reaction_total`.
#[test]
fn e1_a_derivation_record_checks_as_if_derived() {
    let launch = fixtures::repo_root()
        .join("tests/fixtures/contract_derived_record/launch/bringup.launch.xml");
    let (code, out) = check_launch(&launch, &["--explain"]);
    assert_eq!(code, 0, "{out}");
    for needle in [
        "drive_blind  safety.stop  mrc   140.00    0.00   7.00  350.00 literal  497.00  500.00   3.00",
        "derived by sensor.warmup 0.2.0",
        "derived by vehicle.braking 1.0.0 (sha256 4f3c9a1d2e8b)",
        "hazards.drive_blind.fdti = 40.00 ms   derived by sensor.warmup 0.2.0",
        "    frame_period = 20ms",
        "    v0 / a = 1.5 / 7.5 = 200 ms",
        "drive_blind  497.00  (mrc 'safety.stop')",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
}

/// Phase 91 E1, E4: a requirement that is an extension check
/// (`deadline_by`) of an extension the contract does not `use:` cannot run,
/// and is an error rather than a pass.
#[test]
fn e1_a_deadline_by_without_its_extension_is_an_error() {
    let launch =
        fixtures::repo_root().join("tests/fixtures/contract_deadline_by/launch/bringup.launch.xml");
    let (code, out) = check_launch(&launch, &[]);
    assert_eq!(code, 1, "{out}");
    assert!(
        out.contains(
            "error[deadline-unresolved]: hazard 'drive_blind': `deadline_by: \
             machine.iso13855/safety_distance` names `machine.iso13855`, which this contract \
             does not `use:`"
        ),
        "{out}"
    );
}

/// Phase 91 E1: a settle derived twice (a braking profile and a duration an
/// extension derived) is an error; a hazard with no requirement is too.
#[test]
fn e1_two_derivations_and_no_requirement_are_errors() {
    for (dir, needle) in [
        (
            "contract_derive_conflict",
            "error[derive-conflict]: bringup.contract.yaml:73: the settle is derived twice: by \
             vehicle.braking 1.1.0 and as a written duration derived by vehicle.braking 1.0.0 \
             -- keep one",
        ),
        (
            "contract_hazard_no_requirement",
            "error[hazard-no-requirement]: hazard 'drive_blind' states no requirement",
        ),
    ] {
        let launch = fixtures::repo_root()
            .join("tests/fixtures")
            .join(dir)
            .join("launch/bringup.launch.xml");
        let (code, out) = check_launch(&launch, &[]);
        assert_eq!(code, 1, "{dir}:\n{out}");
        assert!(out.contains(needle), "{dir}: expected `{needle}`:\n{out}");
    }
}

fn ext_fixture(dir: &str, args: &[&str]) -> (i32, String) {
    let launch = fixtures::repo_root()
        .join("tests/fixtures")
        .join(dir)
        .join("launch/bringup.launch.xml");
    check_launch(&launch, args)
}

/// Phase 91 E4, extension-examples.md section 2: a requirement that is a
/// distance, fed by core's reaction_total (100 + 7 + 180 = 287ms).
#[test]
fn e4_machinery_checks_its_safety_distance() {
    let (code, out) = ext_fixture("contract_ext_machinery", &[]);
    assert_eq!(code, 0, "{out}");
    for needle in [
        "info[extension-check]: hazard 'drive_blind': machine.iso13855/safety_distance PASS \
         (machine.iso13855 0.3.0, the hazard's deadline_by)",
        "if s_2000 <= 500 mm: 732 mm <= 500 mm, false: take `else`",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    assert!(!out.contains("deadline-unchecked"), "{out}");
}

/// Phase 91 E4, section 3: a derived detection, charged before the
/// detectors', that cannot fit the ftti; the report has no verdict.
#[test]
fn e4_medical_derives_a_detection_that_does_not_fit() {
    let (code, out) = ext_fixture("contract_ext_medical", &["--explain"]);
    assert_eq!(code, 1, "{out}");
    for needle in [
        "info[fdti-derived]: hazard 'drive_blind': fdti = 50.48 min derived by \
         medical.occlusion 0.1.0",
        "error[fault-reaction-time]",
        "stated detection 3029000.00ms + /safety/obstacle_detector/scan detects within 100.00ms",
        "info[extension-report]: hazard 'drive_blind': medical.occlusion/bolus_on_release = \
         0.84 mL (report, no verdict)",
        "hazard.alarm_threshold = occlusion_limit_mmhg = 300",
        // Phase 91 E5: the derivation's direction, proved.
        "worst case: proved decreasing in min_rate; increasing in compliance, alarm_threshold",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
}

/// Phase 91 E4, section 4: a derived settle and a check fed by the
/// reaction it is part of.
#[test]
fn e4_uav_derives_its_settle_and_checks_its_energy() {
    let (code, out) = ext_fixture("contract_ext_uav", &["--explain"]);
    assert_eq!(code, 0, "{out}");
    for needle in [
        "hazard 'drive_blind', degradation level 'safety.stop': settle = 50952.38ms derived by uav.descent \
         0.2.0",
        "drive_blind  safety.stop  mrc   100.00    0.00   7.00  50952.38 derived  51059.38  \
         120000.00  68940.62",
        "info[extension-check]: hazard 'drive_blind': uav.descent/energy_reserve PASS",
        // Phase 91 E5: with the domain contract_ext_uav_refuted is told to
        // add, every claim is proved.
        "worst case: proved increasing in max_altitude, slow_altitude; decreasing in \
         descent_speed, land_speed",
        "worst case: proved increasing in reaction_total",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    assert!(!out.contains("reaction-unbudgeted"), "{out}");
    assert!(!out.contains("worst-case-"), "{out}");
}

/// Phase 91 E4, section 6: the hazard's ftti is derived, and is the
/// requirement the reaction is judged against.
#[test]
fn e4_process_derives_the_ftti_it_is_judged_against() {
    let (code, out) = ext_fixture("contract_ext_process", &["--explain"]);
    assert_eq!(code, 0, "{out}");
    for needle in [
        "info[ftti-derived]: hazard 'drive_blind': ftti = 4 s derived by process.pst 0.1.0",
        "= 2107.00ms fits the fault-tolerant time interval 4000.00ms with 1893.00ms of slack",
        "hazard.ftti = (hazard_pressure - trip_setpoint) / max_rise_rate = 4 s",
        "worst case: proved decreasing in max_rise_rate; increasing in hazard_pressure",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    assert!(!out.contains("hazard-no-requirement"), "{out}");
}

/// Phase 91 E5, extension-examples.md section 4: the UAV claims as first
/// written are refuted, each with a counterexample the evaluator computed
/// and the domain that would make it hold. The suggestion admits the
/// contract's values: `max_altitude <= slow_altitude` would also prove the
/// slow_altitude claim, and is not offered, since the contract has 120 m
/// and 10 m.
#[test]
fn e5_uav_claims_as_written_are_refuted_with_the_domain_that_holds() {
    let (code, out) = ext_fixture("contract_ext_uav_refuted", &[]);
    assert_eq!(code, 1, "{out}");
    for needle in [
        "error[worst-case-refuted]: uav.descent 0.2.0: settle.duration is not increasing in \
         slow_altitude",
        "counterexample (Z3): max_altitude = 120 m, descent_speed = 3 m/s, land_speed = 5 m/s",
        "slow_altitude 1 m -> 39.87 s;  2 m -> 39.73 s",
        "help: it holds on `domain: land_speed <= descent_speed, land_speed > 0 m/s`",
        "error[worst-case-refuted]: uav.descent 0.2.0: check energy_reserve is not increasing \
         in reaction_total",
        "help: it holds on `domain: hover_power > 0 W`",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    assert_eq!(out.matches("error[worst-case-refuted]").count(), 5, "{out}");
    assert!(!out.contains("max_altitude <= slow_altitude"), "{out}");
}

/// Phase 91 E5: a claim the prover cannot decide is a warning, and an error
/// under `--strict`; it is never reported as proved.
#[test]
fn e5_an_undecided_worst_case_is_a_warning_and_strict_makes_it_an_error() {
    let (code, out) = ext_fixture("contract_ext_unproved", &[]);
    assert_eq!(code, 0, "{out}");
    let needle = "warning[worst-case-unknown]: process.pst 0.1.0: hazard.ftti: worst case \
                  decreasing in max_rise_rate not proved: a power whose exponent is not a \
                  constant integer is beyond the encoding";
    assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    assert!(!out.contains("worst case: proved"), "{out}");
    let (code, out) = ext_fixture("contract_ext_unproved", &["--strict"]);
    assert_eq!(code, 1, "{out}");
    assert_eq!(out.matches("error[worst-case-unknown]").count(), 2, "{out}");
}

/// Phase 91 E4: a `use:` that finds nothing and a key no used extension
/// declares are errors, never a silent drop.
#[test]
fn e4_an_unknown_extension_or_key_is_an_error() {
    let (code, out) = ext_fixture("contract_ext_unknown", &[]);
    assert_eq!(code, 1, "{out}");
    for needle in [
        "error[extension-not-found]: `use: { process.sis: \"^1\" }`: no such extension was found",
        "error[extension-key-unknown]: `installed_distanse` is not a key of `hazard` in any \
         extension this contract uses (machine.iso13855 0.3.0)",
        "error[rlx-missing-input]: no value for `hazard.installed_distance`",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
}

/// Phase 91 E6: a contract under the iec61508 profile draws its integrity level
/// from the SIL scale, and each node the hazard reaches takes the
/// criticality the profile's map names (SIL_2: `medium`).
#[test]
fn e6_a_sil_contract_derives_criticality_through_its_profile() {
    let (code, out) = ext_fixture("contract_profile_sil", &["--explain"]);
    assert_eq!(code, 0, "{out}");
    assert!(
        out.contains("iec61508 1.1.0  profile  sha256 ")
            && out.contains("bundled with the checker"),
        "{out}"
    );
    assert!(!out.contains("integrity-"), "{out}");
    for node in [
        "/safety/lidar_driver",
        "/safety/obstacle_detector",
        "/safety/brake_controller",
    ] {
        assert_eq!(
            derived_criticality("contract_profile_sil", node).as_deref(),
            Some("medium"),
            "{node}"
        );
    }
}

/// Phase 91 E6: a level the profile lacks names the profile (a second scale,
/// `integrity_levels:`, is refused since rlm v0.3.27).
#[test]
fn e6_a_profile_refuses_a_foreign_level() {
    let (code, out) = ext_fixture("contract_profile_refused", &[]);
    assert_eq!(code, 1, "{out}");
    let needle = "error[integrity-unknown]: hazard 'drive_blind' declares integrity level \
                  'ASIL_D', which is not in the scale [none, SIL_1, SIL_2, SIL_3, SIL_4] (profile \
                  iec61508 1.1.0)";
    assert!(out.contains(needle), "expected `{needle}`:\n{out}");
}

fn copy_tree(from: &std::path::Path, to: &std::path::Path) {
    std::fs::create_dir_all(to).unwrap();
    for e in std::fs::read_dir(from).unwrap().flatten() {
        let dest = to.join(e.file_name());
        if e.file_type().unwrap().is_dir() {
            copy_tree(&e.path(), &dest);
        } else {
            std::fs::copy(e.path(), &dest).unwrap();
        }
    }
}

/// `contract_ext_qualified` copied whole (its contract and its ament
/// prefix), so a test may edit either.
fn qualified_copy() -> (tempfile::TempDir, std::path::PathBuf) {
    let tmp = tempfile::tempdir().unwrap();
    copy_tree(
        &fixtures::repo_root().join("tests/fixtures/contract_ext_qualified"),
        tmp.path(),
    );
    let root = tmp.path().to_path_buf();
    (tmp, root)
}

/// `check` on a `contract_ext_qualified` tree at `root`, its packages on
/// `AMENT_PREFIX_PATH`.
fn check_qualified(root: &std::path::Path, extra: &[&str]) -> (i32, String) {
    let out = play_launch_cmd()
        .env("AMENT_PREFIX_PATH", root.join("ament"))
        .arg("check")
        .args(extra)
        .arg(root.join("launch/bringup.launch.xml"))
        .output()
        .expect("play_launch check runs");
    (
        out.status.code().unwrap_or(-1),
        String::from_utf8_lossy(&out.stdout).to_string() + &String::from_utf8_lossy(&out.stderr),
    )
}

/// Phase 91 E7: two packages registered under `rlm_extensions` declare
/// `hazard.device_response`. Qualified, each extension reads its own value;
/// bare, the key is refused with both spellings. The unregistered package
/// beside them (a higher machine.stopping) is never searched.
#[test]
fn e7_two_packages_declaring_one_key_force_the_qualified_spelling() {
    let root = fixtures::repo_root().join("tests/fixtures/contract_ext_qualified");
    let (code, out) = check_qualified(&root, &["--explain"]);
    assert_eq!(code, 0, "{out}");
    for needle in [
        "info[extension-check]: hazard 'drive_blind': machine.iso13855/safety_distance PASS \
         (machine.iso13855 0.3.0, the hazard's deadline_by)",
        "info[extension-check]: hazard 'drive_blind': machine.stopping/stop_time PASS \
         (machine.stopping 0.1.0)",
        "327 ms <= 400 ms",
        "machine.stopping 0.1.0  extension  sha256 ",
        "ament/share/rlm_ext_stopping/rlm/stopping.rlx",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    assert!(!out.contains("rlm_ext_unregistered"), "{out}");

    let (_tmp, copy) = qualified_copy();
    let contract = copy.join("launch/bringup.contract.yaml");
    let text = std::fs::read_to_string(&contract).unwrap().replace(
        "    machine.iso13855/device_response: 15ms\n    machine.stopping/device_response: 40ms\n",
        "    device_response: 15ms\n",
    );
    std::fs::write(&contract, text).unwrap();
    let (code, out) = check_qualified(&copy, &[]);
    assert_eq!(code, 1, "{out}");
    let needle = "error[extension-key-ambiguous]: `device_response` is declared in `hazard` by \
                  machine.iso13855 0.3.0 and machine.stopping 0.1.0 -- a bare key names one \
                  extension's; write the qualified spelling: \
                  `machine.iso13855/device_response:` or `machine.stopping/device_response:`";
    assert!(out.contains(needle), "expected `{needle}`:\n{out}");
}

/// Phase 91 E7: `--update-lock` writes `rlm.lock` beside the contract;
/// `--locked` accepts that resolution and refuses it once the extension
/// changes under the same version (a warning without `--locked`), and
/// refuses a contract with no lock at all.
#[test]
fn e7_a_changed_extension_under_locked_is_refused() {
    let (_tmp, root) = qualified_copy();
    let (code, out) = check_qualified(&root, &["--locked"]);
    assert_eq!(code, 1, "{out}");
    assert!(out.contains("error[lock-missing]"), "{out}");

    let (code, out) = check_qualified(&root, &["--update-lock"]);
    assert_eq!(code, 0, "{out}");
    let lock_path = root.join("launch/rlm.lock");
    assert!(
        out.contains(&format!("Wrote {}", lock_path.display())),
        "{out}"
    );
    let lock = std::fs::read_to_string(&lock_path).unwrap();
    for needle in [
        "machine.iso13855:",
        "machine.stopping:",
        "version: 0.1.0",
        "kind: extension",
    ] {
        assert!(
            lock.contains(needle),
            "expected `{needle}` in the lock:\n{lock}"
        );
    }
    let (code, out) = check_qualified(&root, &["--locked"]);
    assert_eq!(code, 0, "{out}");
    assert!(!out.contains("lock-"), "{out}");

    // The same version, another formula.
    let ext = root.join("ament/share/rlm_ext_stopping/rlm/stopping.rlx");
    let text = std::fs::read_to_string(&ext).unwrap().replace(
        "device_response + reaction_total <=",
        "device_response + 1.1 * reaction_total <=",
    );
    std::fs::write(&ext, text).unwrap();
    let (code, out) = check_qualified(&root, &["--locked"]);
    assert_eq!(code, 1, "{out}");
    let needle = "machine.stopping 0.1.0 changed since it was locked";
    assert!(
        out.contains("error[lock-mismatch]") && out.contains(needle),
        "expected `{needle}`:\n{out}"
    );
    let (code, out) = check_qualified(&root, &[]);
    assert_eq!(code, 0, "{out}");
    assert!(
        out.contains("warning[lock-drift]") && out.contains(needle),
        "{out}"
    );
}

/// Phase 90 G7: the two removed keys refuse the contract (exit 3) with a
/// message naming the replacement.
#[test]
fn g7_removed_keys_refuse_the_contract_with_a_fix_it() {
    for (dir, needles) in [
        (
            "contract_include_manifest_removed",
            &[
                "at 'includes.tracking.manifest': Removed in v0.1.59",
                "Write the child contract inline as `includes.<name>: { nodes: ..., ... }`",
            ],
        ),
        (
            "contract_guard_all_of_removed",
            &[
                "at 'hazards.pose_lost.monitors[0].all_of': Removed in v0.1.59",
                "Declare the capability and monitor it by name: `monitors: [<f>]`; `play_launch \
                 migrate` does it",
            ],
        ),
    ] {
        let launch = fixtures::repo_root()
            .join("tests/fixtures")
            .join(dir)
            .join("launch/bringup.launch.xml");
        let (code, out) = check_launch(&launch, &[]);
        assert_eq!(code, 3, "{dir}:\n{out}");
        assert!(out.contains("error[manifest-parse]"), "{dir}:\n{out}");
        for needle in needles {
            assert!(out.contains(needle), "{dir}: expected `{needle}`:\n{out}");
        }
    }
}

/// Phase 90 G7: `migrate` hoists an inline `all_of` guard into `capabilities:`,
/// and the contract it writes loads.
#[test]
fn g7_migrate_hoists_an_inline_all_of_guard_into_a_function() {
    let (_tmp, dir) = fixture_copy("contract_guard_all_of_removed");
    let contract = dir.join("bringup.contract.yaml");
    let (code, out) = migrate(&contract, &["--write"]);
    assert_eq!(code, 0, "{out}");
    assert!(
        out.contains(
            "guard-all-of-function: `all_of: [/loc/ndt, /loc/gnss]` -> `pose_lost_all_of`"
        ),
        "{out}"
    );
    let migrated = std::fs::read_to_string(&contract).unwrap();
    assert!(
        migrated.contains("      - pose_lost_all_of\n")
            && migrated
                .contains("capabilities:\n  pose_lost_all_of: { all_of: [/loc/ndt, /loc/gnss] }\n"),
        "{migrated}"
    );
    let (code, out) = check_launch(&dir.join("bringup.launch.xml"), &[]);
    assert_ne!(code, 3, "{out}");
    assert!(!out.contains("manifest-parse"), "{out}");
}

/// Phase 90 G8: `migrate` rewrites the deprecated fixture into its current
/// twin's spellings, shows the diff, and `--check` gates on it.
#[test]
fn migrate_rewrites_the_deprecated_spellings_in_place() {
    let dir = tempfile::tempdir().unwrap();
    let src = fixtures::repo_root()
        .join("tests/fixtures/contract_spelling_deprecated/launch/bringup.contract.yaml");
    let c = dir.path().join("bringup.contract.yaml");
    std::fs::copy(&src, &c).unwrap();
    let run = |args: &[&str]| {
        let out = play_launch_cmd()
            .arg("migrate")
            .args(args)
            .arg(&c)
            .output()
            .expect("play_launch migrate runs");
        (
            out.status.code().unwrap_or(-1),
            String::from_utf8_lossy(&out.stdout).to_string(),
        )
    };
    let (code, out) = run(&["--check"]);
    assert_eq!(code, 1, "{out}");
    for needle in [
        "hazard-reaction-enters: `reaction` -> `leaves` (hazards.hpc_loss.reaction)",
        "hazard-reaction-enters: `reaction` -> `leaves` (hazards.odd_exit.reaction)",
        "exit-on-holds: `on` -> `holds` (modes.takeover.exit.on)",
        "-    reaction: engaged",
        "+    leaves: engaged",
        "max-transport-link: `57ms` -> `handler_availability` \
         (nodes.handler.sub.availability.max_transport)",
        "1 file(s) scanned, 1 to rewrite (13 edit(s))",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    let (code, _) = run(&["--write"]);
    assert_eq!(code, 0);
    let (code, out) = run(&["--check"]);
    assert_eq!(code, 0, "{out}");
    // The migrated text is the current twin's, below the header comment.
    let migrated = std::fs::read_to_string(&c).unwrap();
    let twin = std::fs::read_to_string(
        fixtures::repo_root()
            .join("tests/fixtures/contract_takeover_jitter/launch/bringup.contract.yaml"),
    )
    .unwrap();
    assert!(migrated.ends_with(&twin), "{migrated}");
}

/// Run `check` on a takeover fixture with the `ros-launch-resolve` CLI built
/// from this tree (phase 93), or `None` when it is not built. The phase 93
/// verdicts are new, so they are not asked of an installed `play_launch`.
fn check_resolve(dir: &str, extra: &[&str]) -> Option<(i32, String)> {
    let bin = ros_launch_resolve_bin()?;
    let root = fixtures::repo_root().join("tests/fixtures");
    let launch = root.join(dir).join("launch/bringup.launch.xml");
    let ament = root.join("contract_takeover/ament");
    let out = resolve_cmd(&bin)
        .arg("check")
        .arg(&launch)
        .args(extra)
        .env("AMENT_PREFIX_PATH", ament)
        .output()
        .expect("ros-launch-resolve check runs");
    Some((
        out.status.code().unwrap_or(-1),
        format!(
            "{}{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        ),
    ))
}

/// Phase 93: two supervised budgets. Each overrun case is a row with its
/// arithmetic and fits; detection is tick + switch for a timer and tick +
/// the executor's longest `work` for an executor; a reaction on the same
/// executor covers slowness, not a hang; CHECKED BY names the lowered
/// monitor; LEVEL replaces "measured, not a bound".
#[test]
fn supervised_budgets_print_their_overrun_case() {
    let Some((code, out)) = check_resolve("contract_supervised", &["--explain"]) else {
        eprintln!("Skipping: ros-launch-resolve not built");
        return;
    };
    assert_eq!(code, 0, "{out}");
    for needle in [
        "info[supervised-fit]",
        "hazard 'hpc_loss', degradation level 'estop': if `nodes.handler.paths.call_mrm.max_latency` overruns, \
         before it 500.00ms + budget 110.00ms + detection 1.05ms (tick 1.00ms + switch 0.05ms \
         (timer)) + reaction /handler/brake_now 38.33ms + settle 2033.33ms = 2682.72ms fits the \
         fault-tolerant time interval 3000.00ms with 317.28ms of slack",
        "detection 301.00ms (tick 1.00ms + the longest callback on /planner's executor 300.00ms \
         (follow's `work`)",
        "covers slowness, not a hang",
        "hpc_loss  estop (nodes.handler.paths.call_mrm.max_latency)        overrun  500.00      \
         0.00  149.38   2033.33 derived   2682.72   3000.00    317.28",
        "SOURCES                        LEVEL",
        "runtime monitor (route-deadline-runtime: reaction /handler/brake_now, timer)",
        "runtime monitor (route-deadline-runtime: reaction /planner/stop_now, executor)",
        "warning[measured-unsupervised]",
        "`nodes.planner.paths.stop_now.max_latency: 5.00ms` is measured and nothing supervises it",
        // The executor supervision rests on callbacks with no analysed bound.
        "warning[supervised-executor-long-callback]: bringup.contract.yaml:155: \
         `nodes.planner.paths.follow.max_latency` is supervised with the `executor` mechanism",
        "its own callback, /planner/follow, has no analysed bound (supervised only) and \
         can itself overrun: the late output is published before the overdue check runs",
        "a callback with no analysed bound can run past it (stop_now (measured only))",
        "Use `timer`",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    assert!(!out.contains("measured, not a bound"), "{out}");
    let row = |key: &str| {
        out.lines()
            .find(|l| l.starts_with(key))
            .unwrap_or_else(|| panic!("no row {key}:\n{out}"))
            .to_string()
    };
    assert!(row("nodes.handler.paths.call_mrm.max_latency").contains("supervised"));
    assert!(row("nodes.gate.paths.report.max_latency").contains("bound"));
    assert!(row("nodes.planner.paths.stop_now.max_latency").contains("unsupervised"));
}

/// Check a copy of `contract_supervised` with `edit` applied to its contract,
/// with the `ros-launch-resolve` CLI of this tree.
fn check_supervised_edited(edit: impl Fn(String) -> String) -> Option<(i32, String)> {
    check_supervised_edited_with(edit, &[])
}

/// `contract_supervised` with its platform file edited (phase 107 C: the
/// supervision mechanisms are there).
fn check_supervised_platform_edited(edit: impl Fn(String) -> String) -> Option<(i32, String)> {
    let bin = ros_launch_resolve_bin()?;
    let root = fixtures::repo_root().join("tests/fixtures");
    let tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_dir = tmp.path().join("launch");
    std::fs::create_dir_all(&launch_dir).unwrap();
    let src = root.join("contract_supervised/launch");
    for f in ["bringup.launch.xml", "bringup.contract.yaml"] {
        std::fs::copy(src.join(f), launch_dir.join(f)).unwrap();
    }
    copy_platform_files(&src, &launch_dir);
    let platform = launch_dir.join("bringup.system.posix.yaml");
    let text = std::fs::read_to_string(&platform).unwrap();
    std::fs::write(&platform, edit(text)).unwrap();
    let out = resolve_cmd(&bin)
        .arg("check")
        .arg(launch_dir.join("bringup.launch.xml"))
        .env("AMENT_PREFIX_PATH", root.join("contract_takeover/ament"))
        .output()
        .expect("ros-launch-resolve check runs");
    Some((
        out.status.code().unwrap_or(-1),
        format!(
            "{}{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        ),
    ))
}

fn check_supervised_edited_with(
    edit: impl Fn(String) -> String,
    args: &[&str],
) -> Option<(i32, String)> {
    let bin = ros_launch_resolve_bin()?;
    let root = fixtures::repo_root().join("tests/fixtures");
    let tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_dir = tmp.path().join("launch");
    std::fs::create_dir_all(&launch_dir).unwrap();
    let src = root.join("contract_supervised/launch");
    std::fs::copy(
        src.join("bringup.launch.xml"),
        launch_dir.join("bringup.launch.xml"),
    )
    .unwrap();
    copy_platform_files(&src, &launch_dir);
    let contract = std::fs::read_to_string(src.join("bringup.contract.yaml")).unwrap();
    write_supervised_contract(&launch_dir, edit(contract));
    let out = resolve_cmd(&bin)
        .arg("check")
        .arg(launch_dir.join("bringup.launch.xml"))
        .args(args)
        .env("AMENT_PREFIX_PATH", root.join("contract_takeover/ament"))
        .output()
        .expect("ros-launch-resolve check runs");
    Some((
        out.status.code().unwrap_or(-1),
        format!(
            "{}{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        ),
    ))
}

/// rlm v0.3.27: a contract's `policy:` is refused, naming `check --deny`
/// (deprecated in v0.3.24; a rule's severity is the checker's).
#[test]
fn a_contracts_policy_is_refused() {
    let Some((code, out)) = check_supervised_edited(|c| {
        c.replacen(
            "# supervision: in bringup.system.posix.yaml since rlm v0.3.22",
            "# supervision: in bringup.system.posix.yaml since rlm v0.3.22\npolicy: { \
             unsupervised_measured: error }",
            1,
        )
    }) else {
        eprintln!("Skipping: ros-launch-resolve not built");
        return;
    };
    assert_eq!(code, 3, "{out}");
    assert!(
        out.contains("refused since v0.3.27") && out.contains("check --deny <rule>"),
        "{out}"
    );
}

/// rlm v0.3.24: `check --deny <rule>` is the policy, outside the contract.
/// The warning is an error under it, and one that cannot be acknowledged.
#[test]
fn check_deny_makes_a_rule_an_error() {
    let Some((code, out)) =
        check_supervised_edited_with(|c| c, &["--deny", "supervised-executor-long-callback"])
    else {
        eprintln!("Skipping: ros-launch-resolve not built");
        return;
    };
    assert_eq!(code, 1, "{out}");
    assert!(
        out.contains("error[supervised-executor-long-callback]: bringup.contract.yaml:155:"),
        "{out}"
    );
    let Some((code, out)) = check_supervised_edited(|c| c) else {
        return;
    };
    assert!(
        out.contains("warning[supervised-executor-long-callback]"),
        "without --deny it is a warning:\n{out}"
    );
    assert!(!out.contains("deprecated (rlm v0.3.24)"), "{out}");
    let _ = code;
}

/// Phase 93: an executor supervision whose every callback on the executor is
/// analysed is bounded by the tick, and not flagged; `mechanism: timer` is
/// never flagged.
#[test]
fn an_executor_supervision_over_bounded_callbacks_is_not_flagged() {
    let analysed = |c: String| {
        c.replacen(
            "source: { measured: { margin: 0.2, terms: { work: { max: 250ms, n: 5 } } } }",
            "source: analysed",
            1,
        )
        .replacen(
            "max_latency: { duration: 5ms, source: { measured: { margin: 0.2, terms: { work: \
             { max: 4ms, n: 20 } } } } }",
            "max_latency: { duration: 5ms, source: analysed }",
            1,
        )
    };
    let Some((_, out)) = check_supervised_edited(analysed) else {
        eprintln!("Skipping: ros-launch-resolve not built");
        return;
    };
    assert!(!out.contains("supervised-executor-long-callback"), "{out}");
    // Phase 107 C: the mechanism is the platform file's.
    let Some((_, out)) = check_supervised_platform_edited(|p| {
        p.replacen(
            "paths.follow.max_latency: { mechanism: executor }",
            "paths.follow.max_latency: { mechanism: timer }",
            1,
        )
    }) else {
        return;
    };
    assert!(!out.contains("supervised-executor-long-callback"), "{out}");
}

/// Phase 93: an overrun case over the interval is refused.
#[test]
fn a_supervised_overrun_over_the_interval_is_refused() {
    let Some((code, out)) = check_resolve("contract_supervised_overrun", &[]) else {
        eprintln!("Skipping: ros-launch-resolve not built");
        return;
    };
    assert_eq!(code, 1, "{out}");
    assert!(
        out.contains(
            "error[supervised-fit]: bringup.contract.yaml:102: hazard 'hpc_loss', degradation level 'estop': \
             if `nodes.handler.paths.call_mrm.max_latency` overruns, before it 500.00ms + budget \
             110.00ms + detection 1.05ms (tick 1.00ms + switch 0.05ms (timer)) + reaction event \
             chain 'sys.comfortable' 410.00ms + settle 4666.67ms = 5687.72ms exceeds the \
             fault-tolerant time interval 3000.00ms"
        ),
        "{out}"
    );
    assert_eq!(out.matches("error[").count(), 1, "{out}");
}

/// Phase 93: a supervised budget no runtime monitor reads is refused.
#[test]
fn a_supervised_budget_with_no_monitor_is_refused() {
    let Some((code, out)) = check_resolve("contract_supervised_unlowered", &[]) else {
        eprintln!("Skipping: ros-launch-resolve not built");
        return;
    };
    assert_eq!(code, 1, "{out}");
    assert!(
        out.contains(
            "error[supervised-unlowered]: bringup.contract.yaml:75: \
             `nodes.gate.paths.report.max_latency` is supervised, but no runtime monitor checks \
             it: /gate/report is not input-triggered"
        ),
        "{out}"
    );
    assert_eq!(out.matches("error[").count(), 1, "{out}");
}

/// Phase 93: a lowered supervision reaches the model on its node path, in the
/// shape a realizer's route monitor reads: the deadline, the reaction's path
/// id (a key of the model) and the mechanism.
#[test]
fn a_lowered_supervision_reaches_the_model() {
    let Some(bin) = ros_launch_resolve_bin() else {
        eprintln!("Skipping: ros-launch-resolve not built");
        return;
    };
    let root = fixtures::repo_root().join("tests/fixtures");
    let out_path = tempfile::NamedTempFile::new().unwrap().into_temp_path();
    let status = resolve_cmd(&bin)
        .arg("resolve")
        .arg(root.join("contract_supervised/launch/bringup.launch.xml"))
        .arg("-o")
        .arg(&out_path)
        .env("AMENT_PREFIX_PATH", root.join("contract_takeover/ament"))
        .status()
        .expect("resolve runs");
    assert!(status.success(), "resolve failed");
    let model: serde_yaml_ng::Value =
        serde_yaml_ng::from_str(&std::fs::read_to_string(&out_path).unwrap()).unwrap();
    let paths = &model["contracts"]["node_paths"];
    let sv = &paths["/handler/call_mrm"]["supervise"];
    assert_eq!(sv["route_deadline_ms"].as_f64(), Some(110.0), "{sv:?}");
    assert_eq!(sv["reaction"].as_str(), Some("/handler/brake_now"));
    assert_eq!(sv["mechanism"].as_str(), Some("timer"));
    assert!(
        paths["/handler/brake_now"].is_mapping(),
        "the reaction is a model key"
    );
    let sv = &paths["/planner/follow"]["supervise"];
    assert_eq!(sv["mechanism"].as_str(), Some("executor"));
    // An unsupervised path carries none.
    assert!(paths["/handler/driver_exit"]["supervise"].is_null());
}

/// `contract_supervised` with the comfortable settle supervised to
/// standstill (rlm v0.1.62): a 943 ms measured response, `supervise: {
/// enters: estop, mechanism: timer, observes: { input: handler/kinematic_state } }`,
/// and the observed input (10 Hz, through a measured 56 ms link). `extra`
/// edits the result further.
fn supervised_settle(c: String, extra: impl Fn(String) -> String) -> String {
    let c = c
        .replacen(
            "          settle: { decel: min_acceleration, jerk: min_jerk }",
            "          settle:\n            decel: min_acceleration\n            jerk: min_jerk\n            \
             response: { duration: 943ms, source: { measured: { max: 785.43ms, n: 3, margin: 0.2 } } }\n            \
             supervise: { enters: estop, mechanism: timer, observes: { input: \
             handler/kinematic_state } }",
            1,
        )
        .replacen(
            "      control_mode: {}\n",
            "      control_mode: {}\n      kinematic_state:\n        min_rate: 10Hz\n        \
             link: odometry\n",
            1,
        )
        .replacen(
            "  /tor_state:\n",
            "  /kinematic_state:\n    type: demo_msgs/msg/Odometry\n    external: pub\n    \
             sub: [handler/kinematic_state]\n    rate: 10Hz\n  /tor_state:\n",
            1,
        );
    let c = format!(
        "{c}\nlinks:\n  odometry:\n    max_transport: {{ duration: 56ms, source: {{ measured: {{ \
         max: 46.42ms, n: 12, margin: 0.2 }} }} }}\n"
    );
    extra(c)
}

/// Register K17: a supervised settle's observation period is the observed
/// topic's DERIVED rate where the graph derives one. `/availability` is
/// published by `gate`'s 10 Hz timer; its written `rate: 5Hz` is a
/// consequence (judged by `rate-mismatch`) and must not set the period.
#[test]
fn a_supervised_observation_reads_the_derived_rate() {
    let Some((_, out)) = check_supervised_edited(|c| {
        supervised_settle(c, |c| {
            c.replacen(
                "observes: { input: handler/kinematic_state }",
                "observes: { input: handler/availability }",
                1,
            )
            .replacen(
                "        fault_reaction: { on: [omission, reported], reaction: call_mrm }\n",
                "        fault_reaction: { on: [omission, reported], reaction: call_mrm }\n        \
                 link: odometry\n",
                1,
            )
            .replacen(
                "    sub: [handler/availability]\n",
                "    sub: [handler/availability]\n    rate: 5Hz\n",
                1,
            )
        })
    }) else {
        eprintln!("Skipping: ros-launch-resolve not built");
        return;
    };
    assert!(
        out.contains("period 100.00ms (/availability derived rate 10 Hz)"),
        "expected the derived 10 Hz period:\n{out}"
    );
    assert!(!out.contains("period 200.00ms"), "{out}");
}

/// rlm v0.1.62: a supervised settle lowers to a standstill deadline. Its
/// overrun row charges the rung up to the settle's end (the whole settle,
/// profile + response), how late standstill is seen (the observed input's
/// period + its transport, read from the contract), the detection and the
/// escalation's route and settle; its terms are supervised, and CHECKED BY
/// names the deadline.
#[test]
fn a_supervised_settle_charges_the_whole_settle() {
    let Some((code, out)) = check_supervised_edited(|c| supervised_settle(c, |c| c)) else {
        eprintln!("Skipping: ros-launch-resolve not built");
        return;
    };
    assert_eq!(code, 0, "{out}");
    assert!(!out.contains("supervised-unlowered"), "{out}");
    let needle = "hazard 'odd_exit', degradation level 'comfortable': if \
                  `nodes.comfort_op.paths.operate.safe_state.settle` overruns, before it \
                  10640.00ms + settle 10939.67ms (profile 9996.67ms + response 943.00ms) + \
                  observation 156.00ms (/handler/kinematic_state: period 100.00ms \
                  (/kinematic_state rate 10 Hz) + max_transport 56.00ms) + detection 1.05ms \
                  (tick 1.00ms + switch 0.05ms (timer)) + reaction event chain 'sys.estop' \
                  143.33ms + settle 4165.33ms = 26045.38ms fits the fault-tolerant time \
                  interval 30000.00ms with 3954.62ms of slack";
    assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    assert!(out.contains("info[supervised-fit]"), "{out}");
    // The response is a term of the supervised settle: no
    // `measured-unsupervised` for it.
    assert!(
        !out.contains(
            "`nodes.comfort_op.paths.operate.safe_state.settle.response: 943.00ms` is measured"
        ),
        "{out}"
    );
    let Some((_, out)) = check_resolve_edited_explain(|c| supervised_settle(c, |c| c)) else {
        return;
    };
    let row = |key: &str| {
        out.lines()
            .find(|l| l.starts_with(key))
            .unwrap_or_else(|| panic!("no row {key}:\n{out}"))
            .to_string()
    };
    let resp = row("nodes.comfort_op.paths.operate.safe_state.settle.response");
    assert!(resp.contains(" supervised "), "{resp}");
    assert!(
        resp.contains(
            "runtime monitor (settle-deadline: reaction event chain 'sys.estop', timer, \
             standstill seen on /handler/kinematic_state)"
        ),
        "{resp}"
    );
    assert!(
        out.lines().any(|l| l.starts_with(
            "odd_exit  comfortable (nodes.comfort_op.paths.operate.safe_state.settle)"
        ) && l.contains("overrun")),
        "{out}"
    );
}

/// rlm v0.3.2: a supervision whose reaction hands its output back and
/// resumes it (`resume: { after }`) is charged the gap once on its overrun
/// row: `after` (periods of the path that publishes the reaction's output,
/// estop_op's 30 Hz tick, or a duration) + the supervision's detection.
#[test]
fn a_resuming_supervision_charges_the_gap_once() {
    let with = |after: &'static str| {
        move |c: String| {
            supervised_settle(c, |c| {
                c.replacen(
                    "observes: { input: handler/kinematic_state } }",
                    &format!(
                        "observes: {{ input: handler/kinematic_state }}, resume: {{ after: \
                         {after} }} }}"
                    ),
                    1,
                )
            })
        }
    };
    let Some((code, out)) = check_supervised_edited(with("3 periods")) else {
        eprintln!("Skipping: ros-launch-resolve not built");
        return;
    };
    assert_eq!(code, 0, "{out}");
    let needle = "hazard 'odd_exit', degradation level 'comfortable': if \
                  `nodes.comfort_op.paths.operate.safe_state.settle` overruns, before it \
                  10640.00ms + settle 10939.67ms (profile 9996.67ms + response 943.00ms) + \
                  observation 156.00ms (/handler/kinematic_state: period 100.00ms \
                  (/kinematic_state rate 10 Hz) + max_transport 56.00ms) + detection 1.05ms \
                  (tick 1.00ms + switch 0.05ms (timer)) + reaction event chain 'sys.estop' \
                  143.33ms + resume gap 101.05ms (3 periods of /estop_op/on_timer 33.33ms + \
                  detection 1.05ms (tick 1.00ms + switch 0.05ms (timer))) + settle 4165.33ms = \
                  26146.43ms fits the fault-tolerant time interval 30000.00ms with 3853.57ms of \
                  slack";
    assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    let Some((code, out)) = check_supervised_edited(with("50ms")) else {
        return;
    };
    assert_eq!(code, 0, "{out}");
    assert!(
        out.contains("143.33ms + resume gap 51.05ms (after 50.00ms + detection 1.05ms")
            && out.contains("= 26096.43ms"),
        "{out}"
    );
    // Without `resume:` the row is as before: no gap.
    let Some((_, out)) = check_supervised_edited(|c| supervised_settle(c, |c| c)) else {
        return;
    };
    assert!(!out.contains("resume gap"), "{out}");
}

/// `check --explain` on an edited copy of `contract_supervised`.
fn check_resolve_edited_explain(edit: impl Fn(String) -> String) -> Option<(i32, String)> {
    let bin = ros_launch_resolve_bin()?;
    let root = fixtures::repo_root().join("tests/fixtures");
    let tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_dir = tmp.path().join("launch");
    std::fs::create_dir_all(&launch_dir).unwrap();
    let src = root.join("contract_supervised/launch");
    std::fs::copy(
        src.join("bringup.launch.xml"),
        launch_dir.join("bringup.launch.xml"),
    )
    .unwrap();
    copy_platform_files(&src, &launch_dir);
    let contract = std::fs::read_to_string(src.join("bringup.contract.yaml")).unwrap();
    write_supervised_contract(&launch_dir, edit(contract));
    let out = resolve_cmd(&bin)
        .arg("check")
        .arg(launch_dir.join("bringup.launch.xml"))
        .arg("--explain")
        .env("AMENT_PREFIX_PATH", root.join("contract_takeover/ament"))
        .output()
        .expect("ros-launch-resolve check runs");
    Some((
        out.status.code().unwrap_or(-1),
        format!(
            "{}{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        ),
    ))
}

/// rlm v0.1.62: a supervised settle with no observation, or an observed
/// input with no transport, does not lower (`supervised-unlowered`); a
/// supervised `response` alone never does, and says to supervise the settle.
#[test]
fn a_supervised_settle_without_its_observation_is_refused() {
    for (edit, needle) in [
        (
            (|c: String| c.replacen(", observes: { input: handler/kinematic_state }", "", 1))
                as fn(String) -> String,
            "how late the safe state is seen is unknown: name the input it is seen on",
        ),
        (
            |c: String| c.replacen("        link: odometry\n", "", 1),
            "`observes: handler/kinematic_state`: its transport is unknown",
        ),
        (
            |c: String| {
                c.replacen(
                    "            supervise: { enters: estop, mechanism: timer, observes: { \
                     input: handler/kinematic_state } }",
                    "",
                    1,
                )
                .replacen(
                    "response: { duration: 943ms, source: { measured: { max: 785.43ms, n: 3, \
                     margin: 0.2 } } }",
                    "response: { duration: 943ms, source: { measured: { max: 785.43ms, n: 3, \
                     margin: 0.2 } }, supervise: { enters: estop, mechanism: timer } }",
                    1,
                )
            },
            "a settle's `response` is one term of the settle",
        ),
    ] {
        let Some((code, out)) = check_supervised_edited(|c| supervised_settle(c, edit)) else {
            eprintln!("Skipping: ros-launch-resolve not built");
            return;
        };
        assert_eq!(code, 1, "{out}");
        assert!(out.contains("error[supervised-unlowered]"), "{out}");
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
}

/// rlm v0.1.62: a supervised settle whose overrun case exceeds the interval
/// while the rung itself fits is refused (`supervised-fit`); when the rung
/// itself does not fit, `degradation-level-time` is the error and the overrun
/// row does not repeat it.
#[test]
fn a_supervised_settle_over_the_interval_is_refused_once() {
    // The rung: 10640 + 10939.67 = 21579.67; the overrun case adds 156 +
    // 1.05 + the emergency route 143.33 and settle 4165.33 = 26045.38.
    let Some((code, out)) = check_supervised_edited(|c| {
        supervised_settle(c, |c| {
            c.replacen(
                "    ftti: { duration: 30s, source: requirement }",
                "    ftti: { duration: 22s, source: requirement }",
                1,
            )
        })
    }) else {
        eprintln!("Skipping: ros-launch-resolve not built");
        return;
    };
    assert_eq!(code, 1, "{out}");
    assert!(
        out.contains("error[supervised-fit]")
            && out.contains("`nodes.comfort_op.paths.operate.safe_state.settle` overruns"),
        "{out}"
    );
    assert!(!out.contains("error[degradation-level-time]"), "{out}");
    let Some((code, out)) = check_supervised_edited(|c| {
        supervised_settle(c, |c| {
            c.replacen(
                "    ftti: { duration: 30s, source: requirement }",
                "    ftti: { duration: 21s, source: requirement }",
                1,
            )
        })
    }) else {
        return;
    };
    assert_eq!(code, 1, "{out}");
    assert!(out.contains("error[degradation-level-time]"), "{out}");
    assert!(
        !out.contains("error[supervised-fit]: bringup.contract.yaml:")
            || !out.contains("safe_state.settle` overruns"),
        "{out}"
    );
    assert!(
        out.contains("and is refused on the level's own row"),
        "{out}"
    );
}

/// rlm v0.1.62: a lowered settle supervision reaches the model on the safe
/// state, in the shape a realizer arms a standstill deadline from.
#[test]
fn a_lowered_settle_supervision_reaches_the_model() {
    let Some(bin) = ros_launch_resolve_bin() else {
        eprintln!("Skipping: ros-launch-resolve not built");
        return;
    };
    let root = fixtures::repo_root().join("tests/fixtures");
    let tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_dir = tmp.path().join("launch");
    std::fs::create_dir_all(&launch_dir).unwrap();
    let src = root.join("contract_supervised/launch");
    std::fs::copy(
        src.join("bringup.launch.xml"),
        launch_dir.join("bringup.launch.xml"),
    )
    .unwrap();
    copy_platform_files(&src, &launch_dir);
    let contract = std::fs::read_to_string(src.join("bringup.contract.yaml")).unwrap();
    write_supervised_contract(&launch_dir, supervised_settle(contract, |c| c));
    let out_path = tmp.path().join("model.yaml");
    let status = resolve_cmd(&bin)
        .arg("resolve")
        .arg(launch_dir.join("bringup.launch.xml"))
        .arg("-o")
        .arg(&out_path)
        .env("AMENT_PREFIX_PATH", root.join("contract_takeover/ament"))
        .status()
        .expect("resolve runs");
    assert!(status.success(), "resolve failed");
    let model: serde_yaml_ng::Value =
        serde_yaml_ng::from_str(&std::fs::read_to_string(&out_path).unwrap()).unwrap();
    let paths = &model["contracts"]["node_paths"];
    let sv = &paths["/comfort_op/operate"]["safe_state"]["supervise"];
    assert_eq!(sv["response_ms"].as_f64(), Some(943.0), "{sv:?}");
    assert_eq!(sv["observe_ms"].as_f64(), Some(156.0), "{sv:?}");
    assert_eq!(sv["observes"].as_str(), Some("/handler/kinematic_state"));
    assert_eq!(
        sv["reaction"].as_str(),
        Some("bringup.launch.xml/sys.estop"),
        "{sv:?}"
    );
    assert_eq!(sv["mechanism"].as_str(), Some("timer"));
    // The emergency stop's settle is not supervised.
    assert!(paths["/estop_op/on_timer"]["safe_state"]["supervise"].is_null());
}

/// `supervised_settle` with a response check on the comfortable settle (rlm
/// v0.3.1): `early: { within, decrease }` added to its `supervise:`.
fn supervised_early(c: String, early: &str) -> String {
    supervised_settle(c, |c| {
        c.replacen(
            "observes: { input: handler/kinematic_state } }",
            &format!("observes: {{ input: handler/kinematic_state }}, early: {early} }}"),
            1,
        )
    })
}

/// rlm v0.3.1: a settle's response check charges its own overrun row (the
/// rung up to the command + `within` + the observation + the detection +
/// the reaction's route and settle), which comes in under the settle's own;
/// `supervised-early` derives the nominal shed speed from vehicle.braking's
/// `settle.speed_lost` (comfortable profile 1.0 m/s^2, 0.3 m/s^3, response
/// 943 ms: 1 s into the ramp, 0.15 m/s) and finds `decrease` under it; the
/// lowering reaches the model.
#[test]
fn a_settle_response_check_charges_its_own_row() {
    let early = "{ within: 1943ms, decrease: 0.1 m/s }";
    let Some((code, out)) = check_supervised_edited(|c| supervised_early(c, early)) else {
        eprintln!("Skipping: ros-launch-resolve not built");
        return;
    };
    assert_eq!(code, 0, "{out}");
    for needle in [
        "info[supervised-early]",
        "the response check of `nodes.comfort_op.paths.operate.safe_state.settle` (a \
         decrease of 0.1 m/s by 1943.00ms after the command) fits: the nominal profile sheds \
         0.1500 m/s by then (vehicle.braking 1.1.0), 0.0500 m/s above `decrease`",
        "hazard 'odd_exit', degradation level 'comfortable': if the vehicle has not responded by \
         `nodes.comfort_op.paths.operate.safe_state.settle.supervise.early`, before it \
         10640.00ms + response check at 1943.00ms (a decrease of 0.1 m/s by then, else a \
         miss) + \
         observation 156.00ms (/handler/kinematic_state: period 100.00ms (/kinematic_state \
         rate 10 Hz) + max_transport 56.00ms) + detection 1.05ms (tick 1.00ms + switch 0.05ms \
         (timer)) + reaction event chain 'sys.estop' 143.33ms + settle 4165.33ms = 17048.72ms \
         fits the fault-tolerant time interval 30000.00ms with 12951.28ms of slack",
        // The whole settle's row stays.
        "if `nodes.comfort_op.paths.operate.safe_state.settle` overruns, before it 10640.00ms \
         + settle 10939.67ms",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    // The model carries it, beside the settle's own deadline.
    let Some(bin) = ros_launch_resolve_bin() else {
        return;
    };
    let root = fixtures::repo_root().join("tests/fixtures");
    let tmp = tempfile::TempDir::new().expect("failed to create temp dir");
    let launch_dir = tmp.path().join("launch");
    std::fs::create_dir_all(&launch_dir).unwrap();
    let src = root.join("contract_supervised/launch");
    std::fs::copy(
        src.join("bringup.launch.xml"),
        launch_dir.join("bringup.launch.xml"),
    )
    .unwrap();
    copy_platform_files(&src, &launch_dir);
    let contract = std::fs::read_to_string(src.join("bringup.contract.yaml")).unwrap();
    write_supervised_contract(&launch_dir, supervised_early(contract, early));
    let out_path = tmp.path().join("model.yaml");
    let status = resolve_cmd(&bin)
        .arg("resolve")
        .arg(launch_dir.join("bringup.launch.xml"))
        .arg("-o")
        .arg(&out_path)
        .env("AMENT_PREFIX_PATH", root.join("contract_takeover/ament"))
        .status()
        .expect("resolve runs");
    assert!(status.success(), "resolve failed");
    let model: serde_yaml_ng::Value =
        serde_yaml_ng::from_str(&std::fs::read_to_string(&out_path).unwrap()).unwrap();
    let sv = &model["contracts"]["node_paths"]["/comfort_op/operate"]["safe_state"]["supervise"];
    assert_eq!(sv["early"]["within_ms"].as_f64(), Some(1943.0), "{sv:?}");
    assert_eq!(sv["early"]["decrease"].as_f64(), Some(0.1), "{sv:?}");
    assert_eq!(sv["observe_ms"].as_f64(), Some(156.0), "{sv:?}");
}

/// rlm v0.3.1: `supervised-early` refuses a response check that would call a
/// nominal stop a fault (a `decrease` above what the profile sheds by `within`,
/// or a `within` inside the response) or that detects nothing earlier (at or
/// past the settle's end); on a written settle, which derives no shed speed,
/// the `decrease` is unchecked (a warning).
#[test]
fn a_settle_response_check_outside_the_profile_is_refused() {
    for (early, needle) in [
        (
            "{ within: 1943ms, decrease: 0.2 m/s }",
            "asks more than the nominal profile sheds by then, 0.1500 m/s (vehicle.braking 1.1.0)",
        ),
        (
            "{ within: 900ms, decrease: 0.01 m/s }",
            "runs within the settle's response 943.00ms",
        ),
        (
            "{ within: 11s, decrease: 0.1 m/s }",
            "is not earlier than the settle's own end 10939.67ms",
        ),
    ] {
        let Some((code, out)) = check_supervised_edited(|c| supervised_early(c, early)) else {
            eprintln!("Skipping: ros-launch-resolve not built");
            return;
        };
        assert_eq!(code, 1, "{early}: {out}");
        assert!(out.contains("error[supervised-early]"), "{early}: {out}");
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    let Some((code, out)) = check_supervised_edited(|c| {
        supervised_early(c, "{ within: 1943ms, decrease: 0.1 m/s }").replacen(
            "            decel: min_acceleration\n            jerk: min_jerk\n",
            "            duration: 10s\n",
            1,
        )
    }) else {
        return;
    };
    assert!(out.contains("warning[supervised-early]"), "{code}: {out}");
    assert!(out.contains("`decrease` is unchecked"), "{out}");
}

/// rlm v0.3.27: the old spellings of v0.3.25's settle supervision,
/// `observes: <node>/<sub>` and `early.drop`, are refused, each naming its
/// replacement.
///
/// `early:` is the platform file's since phase 107 C, so its `drop` is
/// refused there: a platform file that does not parse fails the check
/// (exit 1), where a contract that does not parse is refused (exit 3).
#[test]
fn a_string_observes_and_drop_are_refused() {
    for (edit, needle, want) in [
        (
            (
                "observes: { input: handler/kinematic_state }",
                "observes: handler/kinematic_state",
            ),
            "write `observes: { input: handler/kinematic_state }`",
            3,
        ),
        (
            ("decrease: 0.1 m/s", "drop: 0.1 m/s"),
            "Renamed `decrease:` in v0.3.25 and refused since v0.3.27",
            1,
        ),
    ] {
        let Some((code, out)) = check_supervised_edited(|c| {
            supervised_early(c, "{ within: 1943ms, decrease: 0.1 m/s }").replacen(edit.0, edit.1, 1)
        }) else {
            eprintln!("Skipping: ros-launch-resolve not built");
            return;
        };
        assert_eq!(code, want, "{out}");
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
}

/// Phase 91 E9's gate, play_launch half: each reference extension's fixture
/// (`contract_ext_<domain>`, the examples document's section on
/// contract_fault's chain) prints what its `expected_explain.txt` records:
/// the verdicts, the derivation traces, the proved worst cases, the budget
/// row and the resolution with its sha256. rlm's own test holds the files to
/// the document and proves them; this one holds the checker's output.
#[test]
fn e9_each_reference_fixture_explains_as_recorded() {
    for dir in [
        "contract_ext_vehicle",
        "contract_ext_machinery",
        "contract_ext_medical",
        "contract_ext_uav",
        "contract_ext_rail",
        "contract_ext_process",
    ] {
        let root = fixtures::repo_root().join("tests/fixtures").join(dir);
        let expected = std::fs::read_to_string(root.join("expected_explain.txt")).unwrap();
        let code: i32 = expected
            .lines()
            .find_map(|l| l.strip_prefix("# exit "))
            .and_then(|c| c.parse().ok())
            .expect("the file records the exit status");
        let (got, out) = ext_fixture(dir, &["--explain"]);
        assert_eq!(got, code, "{dir}:\n{out}");
        for needle in expected
            .lines()
            .filter(|l| !l.is_empty() && !l.starts_with('#'))
        {
            assert!(
                out.lines().any(|l| l.contains(needle)),
                "{dir}: expected `{needle}`:\n{out}"
            );
        }
        assert!(
            !out.contains("deprecated-implicit-extension"),
            "{dir}:\n{out}"
        );
        // Every reference worst case is proved (rlm v0.2.2); an unknown is
        // a regression in the prover or the extension, not noise.
        assert!(!out.contains("worst-case-unknown"), "{dir}:\n{out}");
    }
}

/// Phase 91 E9: the fixtures ship the reference extensions as rlm publishes
/// them (`types::extension::REFERENCE`), byte for byte, so the files the
/// checker's output is recorded for are the ones rlm proves.
#[test]
fn e9_the_fixtures_ship_the_reference_extensions_unchanged() {
    use ros_launch_manifest_types::extension::REFERENCE;
    for (dir, file) in [
        ("contract_ext_machinery", "iso13855.rlx"),
        ("contract_ext_medical", "occlusion.rlx"),
        ("contract_ext_uav", "descent.rlx"),
        ("contract_ext_rail", "ebd.rlx"),
        ("contract_ext_process", "pst.rlx"),
    ] {
        let ours = std::fs::read_to_string(
            fixtures::repo_root()
                .join("tests/fixtures")
                .join(dir)
                .join("launch/rlm")
                .join(file),
        )
        .unwrap();
        let theirs = REFERENCE.iter().find(|(f, _)| *f == file).unwrap().1;
        assert_eq!(ours, theirs, "{dir}/{file} differs from rlm's reference");
    }
}

/// `resolve` on a launch file at any path.
fn resolve_model_at(launch: &std::path::Path) -> Option<ros_launch_manifest_model::SystemModel> {
    let bin = ros_launch_resolve_bin()?;
    let out_dir = tempfile::TempDir::new().expect("temp dir");
    let model_path = out_dir.path().join("system_model.yaml");
    let out = resolve_cmd(&bin)
        .arg("resolve")
        .arg(launch)
        .arg("-o")
        .arg(&model_path)
        .output()
        .expect("ros-launch-resolve resolve runs");
    assert!(
        out.status.success(),
        "resolve failed:\n{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let yaml = std::fs::read_to_string(&model_path).expect("model written");
    Some(ros_launch_manifest_model::SystemModel::from_yaml_str(&yaml).expect("model parses"))
}

/// Phase 91 E10's gate, model half: a settle `vehicle.braking` derives
/// reaches the model as the plain number a hand-written settle would, so
/// the image nano-ros builds from either has the same monitors and sizing.
/// `contract_ext_vehicle` is resolved as is, and again with the settle
/// written by hand -- the derived duration, the same response, no
/// extension keys; the two models' contracts are equal once the derived
/// source (which only the first has) is set aside.
#[test]
fn e10_a_derived_settle_reaches_the_model_as_a_written_one_would() {
    let root = fixtures::repo_root().join("tests/fixtures/contract_ext_vehicle");
    let Some(derived) = resolve_model_at(&root.join("launch/bringup.launch.xml")) else {
        eprintln!("SKIP: ros-launch-resolve not built");
        return;
    };
    let key = "/safety/brake_controller/emergency_stop";
    let ss = derived.contracts.node_paths[key]
        .safe_state
        .clone()
        .unwrap();
    let src = ss.settle_derived.clone().expect("the settle's source");
    assert_eq!(
        (src.by.as_str(), src.version.as_str()),
        ("vehicle.braking", "1.1.0")
    );
    assert_eq!(src.hazard.as_deref(), Some("drive_blind"));
    assert_eq!(src.inputs["hazard.entry_speed"], "30 km/h");
    let settle = ss.settle_ms.unwrap();
    assert!((settle - 4422.6667).abs() < 1e-3, "{settle}");

    let tmp = tempfile::tempdir().unwrap();
    copy_tree(&root, tmp.path());
    let contract = tmp.path().join("launch/bringup.contract.yaml");
    let text = std::fs::read_to_string(&contract).unwrap();
    let by_hand = text
        .replace(
            "use: { vehicle.braking: \"^1\", iso26262: \"^1\" }",
            "use: { iso26262: \"^1\" }",
        )
        .replace("    entry_speed: 30 km/h\n", "")
        .replace(
            "            decel: target_acceleration\n            jerk: target_jerk\n",
            &format!("            duration: {:.6}ms\n", settle - 256.0),
        );
    assert_ne!(by_hand, text);
    std::fs::write(&contract, by_hand).unwrap();
    let written = resolve_model_at(&tmp.path().join("launch/bringup.launch.xml")).unwrap();

    let normalise = |m: &ros_launch_manifest_model::SystemModel| {
        let mut c = m.contracts.clone();
        for p in c.node_paths.values_mut() {
            if let Some(ss) = p.safe_state.as_mut() {
                ss.settle_derived = None;
                ss.settle_ms = ss.settle_ms.map(|v| (v * 1000.0).round() / 1000.0);
            }
        }
        serde_yaml_ng::to_string(&c).unwrap()
    };
    assert_eq!(normalise(&derived), normalise(&written));
    assert!(
        written.contracts.node_paths[key]
            .safe_state
            .as_ref()
            .unwrap()
            .settle_derived
            .is_none()
    );
}

// ---------------------------------------------------------------------------
// Phase 94: contract values read from the launch tree
// ---------------------------------------------------------------------------

/// The safety-island excerpt: contract_takeover with its configured
/// numbers read from the launch tree (a parameter file, a launch argument
/// through a `<param>`, the emergency profile, a `let:`), the window kept a
/// checked requirement and the comfortable profile its bare `decel:`.
/// Every verdict and total is contract_takeover's, and `--explain` says
/// where each read value came from.
#[test]
fn contract_values_island_reads_the_launch_tree_and_keeps_its_verdicts() {
    let (code, out) = check_takeover("contract_values_island", &["--explain"]);
    assert_eq!(code, 0, "{out}");
    let (tcode, takeover) = check_takeover("contract_takeover", &["--explain"]);
    assert_eq!(tcode, 0, "{takeover}");
    for needle in [
        "hazard 'hpc_loss', degradation level 'estop': settle = 2033.33ms derived by vehicle.braking 1.1.0",
        "hazard 'odd_exit', degradation level 'comfortable': settle = 9996.67ms derived by vehicle.braking 1.1.0",
        "hazard 'odd_exit', degradation level 'estop': settle = 4165.33ms derived by vehicle.braking 1.1.0",
        "= 2676.67ms fits the fault-tolerant time interval 3000.00ms with 323.33ms of slack",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
        assert!(
            takeover.contains(needle),
            "takeover lost `{needle}`:\n{takeover}"
        );
    }
    for needle in [
        // The extension keys, read and bare, and the `let:`: a derivation
        // records a read the way it records the spelling it replaces (the
        // literal, the bare parameter name), so it reads the same either
        // way; the reference is the values section's.
        "entry_speed = 8.33 m/s   (8.33 m/s)",
        "decel = 2.5 m/s^2   (target_acceleration)",
        "decel = 1 m/s^2   (min_acceleration)",
        // Every number read through a reference is listed: the extension
        // keys, and a `$(let)` with its entry.
        "hazards.odd_exit.entry_speed = 8.33 m/s",
        "<- let odd_speed: 8.33 m/s, bringup.contract.yaml:43\n",
        "/estop_op paths.on_timer.safe_state.settle.decel = -2.5 m/s^2",
        "<- /estop_op target_acceleration = -2.5 m/s^2, bringup.launch.xml\n",
        "/estop_op paths.on_timer.safe_state.settle.jerk = -1.5 m/s^3",
        // Where each core value came from.
        "-- Values read from the launch tree (--explain) --",
        "/handler paths.on_timer.trigger.timer.rate = 10 Hz",
        "<- /handler update_rate = 10 Hz, handler.param.yaml",
        "/handler sub.availability.qos.lease_duration = 500 ms",
        "<- /handler lease_ms = 500 ms, <param> bringup.launch.xml:12 = $(var lease_ms)\n",
        "<- lease_ms = 500, <arg> default bringup.launch.xml:8\n",
        "<- /estop_op update_rate = 30 Hz, bringup.launch.xml",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
    // The fault-reaction rows: the same numbers, row for row.
    let rows = |text: &str| -> Vec<String> {
        text.lines()
            .filter(|l| l.starts_with("hpc_loss ") || l.starts_with("odd_exit "))
            .filter(|l| l.contains("mrc") || l.contains("level") || l.contains("dwell"))
            .map(|l| l.split_whitespace().take(9).collect::<Vec<_>>().join(" "))
            .collect()
    };
    assert_eq!(rows(&out), rows(&takeover), "{out}");
    assert!(!rows(&out).is_empty(), "{out}");
    // No derivation leaks a reference's spelling.
    assert!(!out.contains("($(param"), "{out}");
    assert!(!out.contains("($(let"), "{out}");
}

/// Every number the island excerpt reads through a reference carries its
/// provenance in the model, the extension keys' and a `$(let)`'s included
/// (`sources:`, keyed by the field or contract key it fills), and the settle
/// derivation records those inputs as the bare and literal spellings
/// record them: the derivation reads the same whichever form supplied the
/// number.
#[test]
fn contract_values_island_carries_every_read_into_the_model() {
    use ros_launch_manifest_model::ValueRead;
    let Some(model) = resolve_fixture_model("contract_values_island") else {
        eprintln!("SKIP: ros-launch-resolve not built");
        return;
    };
    let estop = &model.contracts.node_paths["/estop_op/on_timer"];
    for (field, name) in [
        ("rate_hz", "update_rate"),
        ("safe_state.settle.decel", "target_acceleration"),
        ("safe_state.settle.jerk", "target_jerk"),
    ] {
        let src = estop
            .sources
            .get(field)
            .unwrap_or_else(|| panic!("no source for {field}: {:#?}", estop.sources));
        assert!(
            matches!(
                src.reads.as_slice(),
                [ValueRead::Param { node, name: n, at, .. }]
                    if node == "/estop_op" && n == name && at == "bringup.launch.xml"
            ),
            "{field}: {src:#?}"
        );
    }
    let odd = &model.contracts.hazards["bringup.launch.xml/odd_exit"];
    let src = odd.sources.get("entry_speed").expect("entry_speed source");
    assert_eq!(src.written, "$(let odd_speed)");
    assert!(
        matches!(
            src.reads.as_slice(),
            [ValueRead::Let { name, value }] if name == "odd_speed" && value == "8.33 m/s"
        ),
        "{src:#?}"
    );
    // A literal entry speed reads nothing.
    let hpc = &model.contracts.hazards["bringup.launch.xml/hpc_loss"];
    assert!(
        !hpc.sources.contains_key("entry_speed"),
        "{:#?}",
        hpc.sources
    );
    let derived = estop
        .safe_state
        .as_ref()
        .and_then(|s| s.settle_derived.as_ref())
        .expect("a derived settle");
    assert!(
        derived.inputs["settle.decel"].starts_with("target_acceleration = "),
        "{:#?}",
        derived.inputs
    );
    assert!(
        derived.inputs.values().all(|v| !v.contains("$(")),
        "{:#?}",
        derived.inputs
    );
}

/// Each rule of the design's resolution table, one fixture each, with the
/// message the design shows; `--expect` holds that it is the only error.
#[test]
fn each_unreadable_contract_value_names_its_rule() {
    for (dir, rule, needles) in [
        (
            "contract_values_unset",
            "param-unset",
            vec![
                "error[param-unset]: bringup.contract.yaml:15: `$(param init_timeout) s`: no \
                 launch source sets `init_timeout` on /handler (sources: bringup.launch.xml), so \
                 it runs the code's default, which a contract cannot see. Set it in the launch \
                 file, or declare `params: { init_timeout: { type: double, default: ",
            ],
        ),
        (
            "contract_values_node_unknown",
            "param-node-unknown",
            vec![
                "error[param-node-unknown]: bringup.contract.yaml:6: `$(param handlr \
                 update_rate) Hz`: `handlr` is not a node of this contract; did you mean \
                 `handler`?",
                "error[param-node-unknown]: bringup.contract.yaml:9: `$(param /safety/handler \
                 update_rate) Hz`: the launch tree starts no node /safety/handler",
            ],
        ),
        (
            "contract_values_node_missing",
            "param-node-missing",
            vec![
                "error[param-node-missing]: bringup.contract.yaml:16: `topics./in.rate` \
                 is under no node, so `$(param timeout)` must name one: `$(param <node> \
                 timeout)`. Nodes of this contract with a `timeout` parameter: handler.",
            ],
        ),
        (
            "contract_values_not_number",
            "param-not-number",
            vec![
                "error[param-not-number]: bringup.contract.yaml:8: `$(param mode) Hz` reads \
                 `mode` on /handler, which is `fast` (a string, bringup.launch.xml), not a number",
            ],
        ),
        (
            "contract_values_dimension",
            "param-dimension",
            vec![
                "error[param-dimension]: bringup.contract.yaml:9: `max_outage` is a Time, and \
                 `$(param update_rate) Hz` is a Frequency (10 Hz, bringup.launch.xml). Did you \
                 mean `1 / $(param update_rate) Hz`?",
            ],
        ),
        (
            "contract_values_var_unset",
            "var-unset",
            vec![
                "error[var-unset]: bringup.contract.yaml:6: `$(var rate) Hz`: no launch file \
                 sets the configuration `rate` where bringup.launch.xml finishes",
            ],
        ),
    ] {
        let (code, out) = check_takeover(dir, &["--expect", rule]);
        assert_eq!(code, 0, "{dir}: {out}");
        assert!(
            out.contains(&format!(
                "expect: ok -- the errors are exactly [error[{rule}] x"
            )),
            "{dir}: {out}"
        );
        for needle in needles {
            assert!(out.contains(needle), "{dir}: expected `{needle}`:\n{out}");
        }
    }
    // An unset parameter with a `default:` is read from the contract.
    let (_, out) = check_takeover("contract_values_unset", &["--explain"]);
    assert!(
        out.contains(
            "<- /handler grace = 0.2 s, `params.grace.default` in bringup.contract.yaml (no \
             launch source sets it)"
        ),
        "{out}"
    );
    // `source:` beside a reference: the file is refused at parse time.
    let (code, out) = check_takeover("contract_values_source_on_ref", &[]);
    assert_ne!(code, 0, "{out}");
    assert!(
        out.contains(
            "at 'nodes.handler.sub.in.max_outage.source': source-on-reference: a value read from \
             the launch tree has its provenance recorded automatically"
        ),
        "{out}"
    );
}

/// One contract bound to two include scopes is evaluated once per scope:
/// the left camera reads 30 Hz, the right one a value that is no number,
/// and its diagnostics name the instance.
#[test]
fn a_contract_bound_twice_is_evaluated_per_instance() {
    let (code, out) = check_takeover("contract_values_twice", &["--explain"]);
    assert_eq!(code, 1, "{out}");
    assert_eq!(
        out.matches("[/sensing/right]: `$(var cam_hz) Hz` reads the launch configuration `cam_hz`, which is `fast` (include argument bringup.launch.xml:15), not a number").count(),
        2,
        "{out}"
    );
    assert!(!out.contains("[/sensing/left]: `$(var"), "{out}");
    for needle in [
        "camera.contract.yaml [/sensing/left]:",
        "/sensing/left/driver paths.grab.trigger.timer.rate = 30 Hz",
        "<- cam_hz = 30 Hz, include argument bringup.launch.xml:9",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
}

/// `rt_av_demo`'s contract reads its rates from the launch file, so a
/// command-line override re-derives them: the chain's boundary period and
/// every rate follow `lidar_hz`. Before phase 94 the contract said 50 Hz
/// whatever the launch ran at.
#[test]
fn rt_av_demo_rates_follow_the_command_line() {
    let launch =
        fixtures::repo_root().join("examples/rt_av_demo/src/rt_av_demo/launch/bringup.launch.xml");
    let sched = launch.with_file_name("bringup.system.posix.yaml");
    let run = |extra: &[&str]| {
        let out = play_launch_cmd()
            .arg("check")
            .arg(&launch)
            .arg("--sched")
            .arg(&sched)
            .arg("--explain")
            .args(extra)
            .output()
            .expect("play_launch check runs");
        (
            out.status.code().unwrap_or(-1),
            format!(
                "{}{}",
                String::from_utf8_lossy(&out.stdout),
                String::from_utf8_lossy(&out.stderr)
            ),
        )
    };
    let (code, base) = run(&[]);
    assert_eq!(code, 0, "{base}");
    assert!(
        base.contains("lidar_to_brake boundary RM period=20ms"),
        "{base}"
    );
    assert!(
        base.contains("<- lidar_hz = 50 Hz, <arg> default bringup.launch.xml:"),
        "{base}"
    );
    let (code, fast) = run(&["lidar_hz:=100"]);
    assert_eq!(code, 0, "{fast}");
    for needle in [
        "lidar_to_brake boundary RM period=10ms",
        "/safety/lidar_driver paths.sample.trigger.timer.rate = 100 Hz",
        // W2.3: the parameter followed to the `$(var)` it was written as,
        // and on to the command line.
        "<- /safety/lidar_driver rate_hz = 100 Hz, <param> bringup.launch.xml:40 = $(var lidar_hz)\n",
        "<- lidar_hz = 100, command line\n",
        "/safety/brake_controller sub.obstacles.min_rate = 100 Hz",
        "<- lidar_hz = 100 Hz, command line",
    ] {
        assert!(fast.contains(needle), "expected `{needle}`:\n{fast}");
    }
}

/// Run `check --explain` on a phase 94 W2 fixture's launch file.
fn check_values_fixture(dir: &str, launch: &str) -> (i32, String) {
    let launch = fixtures::repo_root()
        .join("tests/fixtures")
        .join(dir)
        .join("launch")
        .join(launch);
    let out = play_launch_cmd()
        .arg("check")
        .arg(&launch)
        .arg("--explain")
        .output()
        .expect("play_launch check runs");
    (
        out.status.code().unwrap_or(-1),
        format!(
            "{}{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        ),
    )
}

/// Phase 94 W2: a `$(var)` read through the configuration log. A reassigned
/// `<let>` is refused without a point and read at `@<node>`; a `<let>`
/// inside a scoped group is in force only inside it; an included file's
/// `<let>` reaches its includer, as `ros2 launch` runs them.
#[test]
fn a_contract_reads_the_configuration_where_a_node_was_declared() {
    let (code, out) = check_values_fixture("contract_values_let", "bringup.launch.xml");
    assert_eq!(code, 1, "{out}");
    for needle in [
        "error[var-ambiguous]: bringup.contract.yaml:16: `$(var timeout) s` was assigned 0.5 \
         (<let> bringup.launch.xml:7) and 2.0 (<let> bringup.launch.xml:9). Name the point: \
         `$(var timeout @gate)`.",
        "error[var-unset]: bringup.contract.yaml:21: `$(var inner_hz) Hz`: no launch \
         configuration `inner_hz` is in force where bringup.launch.xml finishes (it is \
         assigned at <let> bringup.launch.xml:12, out of scope here)",
        "/gate sub.cmd.max_outage = 500 ms",
        "<- timeout = 0.5 s, <let> bringup.launch.xml:7\n",
        "/other sub.cmd.min_rate = 0.5 Hz",
        "<- timeout = 2 s, <let> bringup.launch.xml:9\n",
        "/inner pub.status.min_rate = 5 Hz",
        "<- inner_hz = 5 Hz, <let> bringup.launch.xml:12\n",
        "/source pub.cmd.min_rate = 20 Hz",
        "<- child_hz = 20 Hz, <let> child.launch.xml:5\n",
        "(2 errors, 0 warnings)",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
}

/// The same contract through the Python frontend: the configuration log
/// crosses the pyexec boundary (C ABI 11), so a `.launch.py`'s
/// `SetLaunchConfiguration`s, its scoped `GroupAction` and its include are
/// read exactly as the XML file's are. The Python frontend records no line.
#[test]
fn a_launch_py_s_configurations_reach_the_contract() {
    let (code, out) = check_values_fixture("contract_values_let_py", "bringup.launch.py");
    assert_eq!(code, 1, "{out}");
    for needle in [
        "error[var-ambiguous]: bringup.contract.yaml:17: `$(var timeout) s` was assigned 0.5 \
         (SetLaunchConfiguration bringup.launch.py) and 2.0 (SetLaunchConfiguration \
         bringup.launch.py). Name the point: `$(var timeout @gate)`.",
        "error[var-unset]: bringup.contract.yaml:22: `$(var inner_hz) Hz`",
        "<- timeout = 0.5 s, SetLaunchConfiguration bringup.launch.py\n",
        "<- timeout = 2 s, SetLaunchConfiguration bringup.launch.py\n",
        "<- inner_hz = 5 Hz, SetLaunchConfiguration bringup.launch.py\n",
        "<- child_hz = 20 Hz, SetLaunchConfiguration child.launch.py\n",
        "(2 errors, 0 warnings)",
    ] {
        assert!(out.contains(needle), "expected `{needle}`:\n{out}");
    }
}

/// The Python dumper records the same configuration log (phase 94 W2), run
/// by `launch` itself rather than our parser: the two frontends' verdicts on
/// `contract_values_let` agree, both refusals and every value read. It
/// records no line numbers.
#[test]
fn the_python_dumper_reads_the_same_configurations() {
    let dir = fixtures::repo_root().join("tests/fixtures/contract_values_let/launch");
    let out_dir = fixtures::repo_root().join("tmp/manifest_check");
    std::fs::create_dir_all(&out_dir).unwrap();
    let model = out_dir.join(format!("let_python_{}.yaml", std::process::id()));
    let out = play_launch_cmd()
        .args(["resolve", "--parser", "python"])
        .arg(dir.join("bringup.launch.xml"))
        .arg("-o")
        .arg(&model)
        .output()
        .expect("play_launch resolve runs");
    let text = format!(
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    assert_ne!(out.status.code(), Some(0), "{text}");
    for needle in [
        "`$(var timeout) s` was assigned 0.5 (<let> bringup.launch.xml) and 2.0 (<let> \
         bringup.launch.xml). Name the point: `$(var timeout @gate)`.",
        "`$(var inner_hz) Hz`: no launch configuration `inner_hz` is in force where \
         bringup.launch.xml finishes (it is assigned at <let> bringup.launch.xml, out of \
         scope here)",
    ] {
        assert!(text.contains(needle), "expected `{needle}`:\n{text}");
    }
    // Exactly the two refusals: every `@<node>` read and the included
    // file's `<let>` resolved.
    assert_eq!(text.matches("error: [var-").count(), 2, "{text}");
}

/// Phase 95, end to end through the user's binary: the simulated workflows
/// of rlm `docs/design/service-contracts.md`, as `play_launch check` prints
/// them. The full verdict table (every phase 95 rule, per fixture) is the
/// resolver's unit test `every_call_fixture_reports_its_design_verdict`;
/// this pins the lines a user reads and the exit status.
#[test]
fn a_call_on_a_reaction_route_is_bounded_or_reported() {
    // S1: the island's shape, async and supervised: clean.
    let s1 = check_fixture("contract_call_supervised");
    assert!(!s1.contains("[call-"), "{s1}");
    assert!(s1.contains("1 clean, 0 with errors"), "{s1}");
    // S2: blocking and nothing else is unbounded, and may deadlock.
    let s2 = check_fixture("contract_call_unbounded");
    for needle in [
        "error[call-unbounded]",
        "crosses /comfort/operate (handler.cli.operate) with no `timeout:` and no \
         `on_timeout:`, and no supervised level",
        "warning[call-deadlock]",
    ] {
        assert!(s2.contains(needle), "expected `{needle}`:\n{s2}");
    }
    // An error where a lower rung exists for `on_timeout:` to fall to
    // (phase 95 decision 5).
    let (code, _) = check_takeover("contract_call_unbounded", &[]);
    assert_eq!(code, 1, "{s2}");
    // On a floor no timeout can bound the call: a warning, kept a warning
    // under `--strict` so a contract can acknowledge it.
    let latch = check_fixture("contract_fault_latch");
    assert!(latch.contains("warning[call-unbounded-mrc]"), "{latch}");
    assert!(!latch.contains("error[call-unbounded"), "{latch}");
    let (_, strict) = check_takeover("contract_fault_latch", &["--strict"]);
    assert!(strict.contains("warning[call-unbounded-mrc]"), "{strict}");
    // S2's retry, which upstream runs forever.
    let s2b = check_fixture("contract_call_retry_forever");
    assert!(s2b.contains("error[call-retry-unbounded]"), "{s2b}");
    assert!(
        !s2b.contains("call-unbounded]"),
        "the timeout is read: {s2b}"
    );
    // S3: a start-up call on no route: nothing.
    assert!(!check_fixture("contract_call_startup").contains("[call-"));
    // S4, S5, S6.
    assert!(check_fixture("contract_call_retry").contains("error[call-retry-not-idempotent]"));
    let s5 = check_fixture("contract_call_timeout_budget");
    assert!(
        s5.contains("2000.00 ms timeout (cli.operate) + 10.00 ms emergency_stop route"),
        "{s5}"
    );
    assert!(s5.contains("error[degradation-level-time]"), "{s5}");
    assert!(!s5.contains("[call-"), "{s5}");
    assert!(check_fixture("contract_call_late_effect").contains("warning[call-late-effect]"));
}

/// #187: the model carries R, the route the walk charged a client's timeout
/// reaction, so `on-timeout-runtime` can report a reaction violated on a
/// real run. `contract_call_rejected`'s fallback is the 10 ms
/// emergency_stop route.
#[test]
fn a_timeout_reactions_charged_route_reaches_the_model() {
    let Some(model) = resolve_fixture_model("contract_call_rejected") else {
        return;
    };
    let routes: Vec<Option<f64>> = model
        .contracts
        .cli_endpoints
        .values()
        .filter_map(|c| c.on_timeout.as_ref())
        .map(|o| o.route_ms)
        .collect();
    assert_eq!(routes, vec![Some(10.0)]);
}

// ── Phase 103: defects the contract grammar review found ──

/// A fixture copied with one text edit (`from` must occur), for the
/// negative and positive variants below.
fn edited_copy(dir: &str, from: &str, to: &str) -> (tempfile::TempDir, std::path::PathBuf) {
    let (tmp, dst) = fixture_copy(dir);
    let c = dst.join("bringup.contract.yaml");
    let text = std::fs::read_to_string(&c).unwrap();
    assert!(text.contains(from), "{dir}: `{from}` not in the contract");
    std::fs::write(&c, text.replacen(from, to, 1)).unwrap();
    (tmp, dst)
}

/// D1: a predicate naming a message constant carries the constant's value
/// in the model (rlm v0.3.15), read from the `.msg`, so the run time can
/// compare the field with it. Before, the model carried `constant: MANUAL`
/// alone and the observer read the predicate as held, silently.
#[test]
fn a_constant_predicate_carries_its_value_in_the_model() {
    let root = fixtures::repo_root().join("tests/fixtures");
    let ament = root.join("contract_takeover/ament");
    let prefix = match std::env::var("AMENT_PREFIX_PATH") {
        Ok(p) if !p.is_empty() => format!("{}:{p}", ament.display()),
        _ => ament.display().to_string(),
    };
    let tmp = tempfile::tempdir().unwrap();
    let model = tmp.path().join("m.yaml");
    let out = play_launch_cmd()
        .arg("resolve")
        .arg(root.join("contract_takeover/launch/bringup.launch.xml"))
        .arg("-o")
        .arg(&model)
        .env("AMENT_PREFIX_PATH", prefix)
        .output()
        .expect("play_launch resolve runs");
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let text = std::fs::read_to_string(&model).unwrap();
    assert!(
        text.contains("constant: MANUAL\n          value: 4\n"),
        "`uint8 MANUAL = 4` reaches the model:\n{text}"
    );
}

/// D2: a predicate value of the wrong kind for its field is an error; it
/// could never be true at run time, so it was a predicate nothing judged.
#[test]
fn a_predicate_value_must_fit_its_field() {
    let (_tmp, dir) = edited_copy(
        "contract_takeover",
        "when: { field: mode, not_equals: MANUAL }",
        "when: { field: mode, not_equals: true }",
    );
    let (_, out) = check_launch_takeover(&dir.join("bringup.launch.xml"), &[]);
    assert!(
        out.contains(
            "capability 'driver_took_over' compares 'mode' (uint8) with `true`: a number field \
             compared with a bool"
        ),
        "{out}"
    );
    // The fixture as committed (a constant on a uint8) is not reported.
    let (_, ok) = check_takeover("contract_takeover", &[]);
    assert!(!ok.contains("a number field compared with"), "{ok}");
}

/// D6: an `independence` entry naming a node this model does not have (a
/// node on another host) shares nothing, so its pairs passed clean. It is
/// unchecked, and said.
#[test]
fn independence_naming_an_absent_node_is_unchecked() {
    let (_tmp, dir) = edited_copy(
        "contract_independence_ok",
        "  - of: [lidar_a, lidar_b]",
        "  - of: [lidar_a, /robot2/lidar_c]",
    );
    let (_, out) = check_launch(&dir.join("bringup.launch.xml"), &[]);
    assert!(
        out.contains(
            "warning[independence-unchecked]: bringup.contract.yaml:20: '/robot2/lidar_c' is \
             absent from this model"
        ),
        "{out}"
    );
    let (_, ok) = check_fixture_out("contract_independence_ok");
    assert!(!ok.contains("absent from this model"), "{ok}");
}

/// D7: a reaction route through an action is refused (the walk follows
/// topics and services), and the fallback names the action and keeps the
/// settle: 100 detection + 100 declared + 200 settle = 400ms, where it
/// printed 200ms. An action endpoint declared under `srv:`/`cli:` is
/// refused.
#[test]
fn a_route_through_an_action_keeps_its_settle_and_names_the_action() {
    let (_tmp, dir) = edited_copy(
        "contract_fault_service",
        "services:\n  /safety/stop:\n    type: std_srvs/srv/Trigger",
        "actions:\n  /safety/stop:\n    type: demo/action/Stop",
    );
    let (_, out) = check_launch(&dir.join("bringup.launch.xml"), &[]);
    assert!(
        out.contains("The route may cross action '/safety/stop'"),
        "{out}"
    );
    assert!(
        out.contains(
            "reaction 300.00ms (declared max_latency 100.00ms (no reaction route) + settle \
             200.00ms) = 400.00ms"
        ),
        "{out}"
    );
    assert_eq!(out.matches("error[action-as-service]").count(), 2, "{out}");
    assert!(
        out.contains("node 'brake_controller' declares under `srv:` -- a service endpoint"),
        "{out}"
    );
}

/// D8: `repetition`/`resequencing` on a topic whose type carries no stamp is
/// a warning: nothing judges them there.
#[test]
fn a_stamp_class_on_an_unstamped_topic_is_unobservable() {
    let (_tmp, dir) = edited_copy(
        "contract_fault",
        "    on: omission\n",
        "    on: [omission, repetition]\n",
    );
    let (_, out) = check_launch(&dir.join("bringup.launch.xml"), &[]);
    assert!(
        out.contains(
            "warning[fault-class-unobservable]: bringup.contract.yaml:20: hazard 'drive_blind' \
             asks for repetition on '/safety/scan', whose type std_msgs/msg/String carries no \
             stamp"
        ),
        "{out}"
    );
    let (_, ok) = check_fixture_out("contract_fault");
    assert!(!ok.contains("fault-class-unobservable"), "{ok}");
}

/// `play_launch check` on a fixture's launch file: (exit code, output).
fn check_fixture_out(dir: &str) -> (i32, String) {
    check_launch(
        &fixtures::repo_root()
            .join("tests/fixtures")
            .join(dir)
            .join("launch/bringup.launch.xml"),
        &[],
    )
}

/// Write an edited `contract_supervised` contract into `launch_dir`, moving
/// what realizes the comfortable settle's supervision (`mechanism`, `early`,
/// `resume`) out of its `supervise:` map and into the platform file's
/// `realization:` (phase 107 C; a contract stating them is refused since
/// rlm v0.3.36). The tests edit the contract as one text, so the split is
/// done here, once, rather than in every edit.
fn write_supervised_contract(launch_dir: &std::path::Path, contract: String) {
    const OPEN: &str = "supervise: { enters: estop";
    let mut contract = contract;
    let mut lifted: Vec<String> = Vec::new();
    if let Some(start) = contract.find(OPEN) {
        // The map's extent: braces balanced from its opening `{`.
        let open = start + "supervise: ".len();
        let mut depth = 0usize;
        let mut end = open;
        for (i, ch) in contract[open..].char_indices() {
            match ch {
                '{' => depth += 1,
                '}' => {
                    depth -= 1;
                    if depth == 0 {
                        end = open + i + 1;
                        break;
                    }
                }
                _ => {}
            }
        }
        let mut map = contract[open..end].to_string();
        for key in ["mechanism: ", "early: ", "resume: "] {
            let Some(k) = map.find(&format!(", {key}")) else {
                continue;
            };
            let vstart = k + 2 + key.len();
            let vend = if map[vstart..].starts_with('{') {
                let mut depth = 0usize;
                let mut e = vstart;
                for (i, ch) in map[vstart..].char_indices() {
                    match ch {
                        '{' => depth += 1,
                        '}' => {
                            depth -= 1;
                            if depth == 0 {
                                e = vstart + i + 1;
                                break;
                            }
                        }
                        _ => {}
                    }
                }
                e
            } else {
                vstart + map[vstart..].find([',', ' ', '}']).unwrap()
            };
            lifted.push(map[k + 2..vend].to_string());
            map.replace_range(k..vend, "");
        }
        contract.replace_range(open..end, &map);
    }
    std::fs::write(launch_dir.join("bringup.contract.yaml"), contract).unwrap();
    if lifted.is_empty() {
        return;
    }
    let platform = launch_dir.join("bringup.system.posix.yaml");
    let mut text = std::fs::read_to_string(&platform).unwrap();
    text.push_str(&format!(
        "    comfort_op:\n      supervise: {{ paths.operate.safe_state.settle: {{ {} }} }}\n",
        lifted.join(", ")
    ));
    std::fs::write(&platform, text).unwrap();
}

/// A fixture's platform files (`bringup.system.<target>.yaml`) beside its
/// launch file: since rlm v0.3.22 they carry the supervision terms.
fn copy_platform_files(src: &std::path::Path, dst: &std::path::Path) {
    for e in std::fs::read_dir(src).unwrap().flatten() {
        let name = e.file_name().to_string_lossy().into_owned();
        if name.contains(".system.") && name.ends_with(".yaml") {
            std::fs::copy(e.path(), dst.join(&name)).unwrap();
        }
        // Phase 107 A3: a fixture ships its extensions in `rlm/` beside the
        // contract, since the checker's bundle is deprecated.
        if name == "rlm" && e.path().is_dir() && !dst.join("rlm").exists() {
            std::fs::create_dir(dst.join("rlm")).unwrap();
            copy_dir(&e.path(), &dst.join("rlm"));
        }
    }
}

/// autoware-contract #78: each degradation level is charged the route of the
/// safe state it commands. The emergency stop's route is the handler, the
/// operator and the gate's forward (17ms); the walk used to charge the
/// longest route to the same output, through the comfortable stop's planner
/// (another level's safe state) or through a monitor sampling the command
/// already given.
#[test]
fn a_level_is_charged_the_route_of_its_own_safe_state() {
    let (code, out) = check_fixture_out("contract_level_route");
    assert_eq!(code, 0, "{out}");
    assert!(
        out.contains(
            "reaction route /s/handler/decide -> /s/estop/operate -> /s/gate/forward_emergency \
             = 17.00ms"
        ),
        "{out}"
    );
    for wrong in [
        "/s/planner/plan",
        "/s/cmd_monitor/check",
        "error[fault-reaction-time]",
    ] {
        assert!(!out.contains(wrong), "`{wrong}`:\n{out}");
    }
}

/// A contract of one guard, `k` two-node diamonds and one sink, for
/// [`the_reaction_walk_is_linear_in_the_graph`]. The source is a timer, so
/// each topic's rate is derived through the diamonds too (rlm v0.3.49).
fn diamond_ladder(dir: &std::path::Path, k: usize) -> std::path::PathBuf {
    let mut nodes = String::from(
        "  source:\n    pub:\n      scan: {}\n    paths:\n      sample:\n        \
         trigger: { timer: { rate: 10Hz } }\n        output: [scan]\n        max_latency: 2ms\n  \
         detector:\n    sub:\n      scan:\n        qos: { liveliness: manual_by_topic, \
         lease_duration: 100ms }\n        fault_reaction: { on: [omission], reaction: lost, \
         within: 10ms }\n    pub:\n      t0: {}\n    paths:\n      lost:\n        \
         trigger: { input: [scan] }\n        output: [t0]\n        max_latency: 2ms\n",
    );
    let mut topics = String::from(
        "  /s/scan:\n    type: std_msgs/msg/String\n    pub: [source/scan]\n    \
         sub: [detector/scan]\n",
    );
    let mut names = vec!["source".to_string(), "detector".to_string()];
    for i in 0..k {
        for n in [format!("a{i}"), format!("b{i}")] {
            nodes.push_str(&format!(
                "  {n}:\n    sub:\n      t{i}: {{}}\n    pub:\n      x{i}: {{}}\n    paths:\n      \
                 fwd:\n        trigger: {{ input: [t{i}] }}\n        output: [x{i}]\n        \
                 max_latency: 1ms\n"
            ));
            names.push(n);
        }
        nodes.push_str(&format!(
            "  m{i}:\n    sub:\n      x{i}: {{}}\n    pub:\n      t{j}: {{}}\n    paths:\n      \
             join:\n        trigger: {{ input: [x{i}] }}\n        output: [t{j}]\n        \
             max_latency: 1ms\n",
            j = i + 1
        ));
        names.push(format!("m{i}"));
        let src = if i == 0 {
            "detector".to_string()
        } else {
            format!("m{}", i - 1)
        };
        topics.push_str(&format!(
            "  /s/t{i}:\n    type: std_msgs/msg/String\n    pub: [{src}/t{i}]\n    \
             sub: [a{i}/t{i}, b{i}/t{i}]\n  /s/x{i}:\n    type: std_msgs/msg/String\n    \
             pub: [a{i}/x{i}, b{i}/x{i}]\n    sub: [m{i}/x{i}]\n"
        ));
    }
    let last = if k == 0 {
        "detector".to_string()
    } else {
        format!("m{}", k - 1)
    };
    nodes.push_str(&format!(
        "  brake:\n    sub:\n      t{k}: {{}}\n    pub:\n      cmd: {{}}\n    paths:\n      \
         stop:\n        trigger: {{ input: [t{k}] }}\n        output: [cmd]\n        \
         max_latency: 5ms\n        safe_state: {{ emits: cmd, settle: 200ms }}\n"
    ));
    names.push("brake".into());
    topics.push_str(&format!(
        "  /s/t{k}:\n    type: std_msgs/msg/String\n    pub: [{last}/t{k}]\n    \
         sub: [brake/t{k}]\n  /s/cmd:\n    type: std_msgs/msg/String\n    external: sub\n    \
         pub: [brake/cmd]\n"
    ));
    let contract = format!(
        "use:\n  iso26262: \"^1\"\n\nhazards:\n  blind:\n    integrity: ASIL_B\n    \
         description: the scan stops\n    monitors: [/s/scan]\n    on: omission\n    \
         ftti: 5000ms\n    reaction: s.stop\n\nnodes:\n{nodes}\nevent_chains:\n  s.stop:\n    \
         trigger: {{ input: [/s/scan] }}\n    output: [/s/cmd]\n    max_latency: 1000ms\n\n\
         topics:\n{topics}"
    );
    std::fs::write(dir.join("bringup.contract.yaml"), contract).unwrap();
    let launch: String = names
        .iter()
        .map(|n| {
            format!(
                "  <node pkg=\"demo_nodes_cpp\" exec=\"listener\" name=\"{n}\" namespace=\"/s\"/>\n"
            )
        })
        .collect();
    let path = dir.join("bringup.launch.xml");
    std::fs::write(
        &path,
        format!("<?xml version=\"1.0\"?>\n<launch>\n{launch}</launch>\n"),
    )
    .unwrap();
    path
}

/// autoware-contract #78: the reaction walk enumerated every route to keep
/// the longest, so a ladder of K diamonds cost 2^K (K=24 took over five
/// minutes), and rlm's rate derivation re-derived each topic per route
/// (fixed in rlm v0.3.49). Each is linear now: 40 diamonds, 2^40 routes,
/// check in seconds, and the route charged is one of them (42 hops).
#[test]
fn the_reaction_walk_is_linear_in_the_graph() {
    let tmp = tempfile::tempdir().unwrap();
    let launch = diamond_ladder(tmp.path(), 40);
    let start = std::time::Instant::now();
    let (code, out) = check_launch(&launch, &[]);
    let took = start.elapsed();
    assert_eq!(code, 0, "{out}");
    assert!(took < std::time::Duration::from_secs(30), "{took:?}");
    // detector 2 + 40 x (1 + 1) + brake 5 = 87ms.
    assert!(
        out.contains("reaction route /s/detector/lost -> /s/a0/fwd -> /s/m0/join"),
        "{out}"
    );
    assert!(out.contains("-> /s/brake/stop = 87.00ms"), "{out}");
}

/// autoware-contract #47: a chain beside a cycle in its scope subtree gets
/// its route. The search used to give up on any cycle in the subtree, which
/// left this chain to the reaction walk; the route is reported as a
/// critical path now.
#[test]
fn a_chain_is_routed_beside_a_cycle_elsewhere_in_its_scope() {
    let (_, out) = check_fixture_out("contract_chain_cycle_elsewhere");
    assert!(
        out.contains(
            "event chain 's.e2e' (scope 0) max_latency_ms (25) is less than critical path: \
             /s/sensor/sample -> /s/filter/filter -> /s/ctrl/control = 30.00ms"
        ),
        "{out}"
    );
}

/// rlm K49 (ros-contract #118, autoware-contract #144): a scope's event
/// chain is routed only within its scope's subtree, as derive routes it.
/// The fixture is rlm's shared model
/// (`chain_reach_subtree.system_model.yaml`, copied beside the launch tree
/// from derive/tests/fixtures) as a launch tree. `/perception/overreach`
/// needs the planner, outside `/perception`: it is unrouted, where the
/// reaction walk used to route it over the planner and judge 55ms against
/// its 40ms. `end_to_end` spans both children and `detect` stays inside
/// its scope: both are routed and clean.
#[test]
fn a_scope_chain_is_routed_only_within_its_subtree() {
    // The launch tree is the shared model: the same scopes, nodes, topics
    // and chains (a drift guard; refresh the copy when rlm regenerates it).
    let model =
        std::fs::read_to_string(fixtures::repo_root().join(
            "tests/fixtures/contract_chain_reach_subtree/chain_reach_subtree.system_model.yaml",
        ))
        .unwrap();
    for name in [
        "/perception/cropbox:",
        "/perception/detector:",
        "/planning/planner:",
        "/driver:",
        "/perception/overreach:",
        "/perception/detect:",
        "//end_to_end:",
        "//unbudgeted:",
    ] {
        assert!(model.contains(name), "the shared model has no {name}");
    }

    let (code, out) = check_fixture_out("contract_chain_reach_subtree");
    assert_eq!(code, 0, "{out}");
    assert!(
        out.contains("warning[chain-unrouted]") && out.contains("'overreach'"),
        "{out}"
    );
    assert!(!out.contains("reaction route"), "{out}");
    for chain in ["'end_to_end'", "'detect'"] {
        assert!(
            !out.lines().any(|l| l.contains(chain)
                && (l.contains("chain-unrouted") || l.contains("chain-latency"))),
            "{chain}: {out}"
        );
    }
}

/// rlm K48 (v0.3.66, autoware-contract #144): a hazard's `reaction:` may
/// name an event chain of an enclosing scope, nearest first. The hazard sits
/// in the system scope, where its integrity is owned; its stop route ends at
/// the brake controller, outside that scope, so `safety.stop` is declared at
/// the root. The reaction used to be `reaction-unreachable` ("not an event
/// chain in its scope"); it is found at the root and judged now.
#[test]
fn a_hazard_reaction_names_a_chain_of_an_enclosing_scope() {
    let (_, out) = check_fixture_out("contract_reaction_enclosing_chain");
    assert!(!out.contains("reaction-unreachable"), "{out}");
    assert!(!out.contains("reaction-chain-shadowed"), "{out}");
    assert!(out.contains("drive_blind"), "{out}");
    assert!(
        out.contains("/safety/brake_controller/emergency_stop"),
        "{out}"
    );
}

/// K48: a chain of the hazard's own scope shadows an enclosing scope's chain
/// of the same name. The nearer one is taken, and the shadowing is reported
/// (`reaction-chain-shadowed`, info) naming both contract files.
#[test]
fn a_reaction_chain_of_the_hazards_scope_shadows_an_enclosing_one() {
    let tmp = tempfile::tempdir().unwrap();
    let src = fixtures::repo_root().join("tests/fixtures/contract_reaction_enclosing_chain/launch");
    for f in std::fs::read_dir(&src).unwrap() {
        let f = f.unwrap().path();
        std::fs::copy(&f, tmp.path().join(f.file_name().unwrap())).unwrap();
    }
    let system = tmp.path().join("system.contract.yaml");
    let mut text = std::fs::read_to_string(&system).unwrap();
    text.push_str(
        "\nevent_chains:\n  safety.stop:\n    trigger: { input: [/safety/scan] }\n    \
         output: [/safety/obstacles]\n    max_latency: 100ms\n",
    );
    std::fs::write(&system, text).unwrap();
    let (_, out) = check_launch(&tmp.path().join("bringup.launch.xml"), &[]);
    let line = out
        .lines()
        .find(|l| l.contains("info[reaction-chain-shadowed]"))
        .unwrap_or_else(|| panic!("no shadowing reported:\n{out}"));
    assert!(line.contains("system.contract.yaml"), "{line}");
    assert!(line.contains("bringup.contract.yaml"), "{line}");
    assert!(!out.contains("reaction-unreachable"), "{out}");
}

/// rlm K55 (#190): a topic a closed scope exports is public, so the model
/// carries no `visibility` for it and the planner outside may read it; a
/// topic the scope keeps inside is bounded by its launch file and closed,
/// every endpoint lying inside.
#[test]
fn an_exported_topic_is_public_and_a_kept_one_is_closed_in_its_scope() {
    let (code, out) = check_fixture_out("contract_visibility");
    assert_eq!(code, 0, "{out}");
    assert!(!out.contains("export-violated"), "{out}");
    assert!(!out.contains("export-unused"), "{out}");
    let Some(model) = resolve_fixture_model("contract_visibility") else {
        eprintln!("skip: ros-launch-resolve not built");
        return;
    };
    let t = &model.structure.topics;
    assert_eq!(
        (&t["/v/objects"].visibility, &t["/v/objects"].closed),
        (&None, &None)
    );
    assert_eq!(
        t["/v/debug"].visibility.as_deref(),
        Some("perception.launch.xml")
    );
    assert_eq!(
        t["/v/debug"].closed,
        Some(ros_launch_manifest_model::Closure::Known(true))
    );
}

/// rlm K55 (#190): a closed scope holding a node no contract states cannot
/// say that its topic's endpoints all lie inside. The closure is unknown,
/// naming the node, never closed, and `closure-unknown` warns.
#[test]
fn a_node_no_contract_states_leaves_closure_unknown() {
    let (code, out) = check_fixture_out("contract_visibility");
    assert_eq!(code, 0, "a warning, not an error:\n{out}");
    let line = out
        .lines()
        .find(|l| l.contains("warning[closure-unknown]"))
        .unwrap_or_else(|| panic!("no closure-unknown:\n{out}"));
    assert!(line.contains("'/v/grid'"), "{line}");
    assert!(line.contains("/v/helper"), "{line}");
    assert!(line.contains("scope 'mapping.launch.xml'"), "{line}");
    let Some(model) = resolve_fixture_model("contract_visibility") else {
        eprintln!("skip: ros-launch-resolve not built");
        return;
    };
    let grid = &model.structure.topics["/v/grid"];
    assert_eq!(grid.visibility.as_deref(), Some("mapping.launch.xml"));
    assert_eq!(
        grid.closed,
        Some(ros_launch_manifest_model::Closure::Unknown {
            // rlm's `wiring_facts` names the node and why.
            unknown_endpoints: vec!["/v/helper (endpoints not stated)".to_string()],
        })
    );
}

/// rlm K55 (#190): a read of a kept topic from another launch file is seen
/// only on the merged tree (rlm judges each file alone, and perception's
/// contract by itself is clean). It is `export-violated` (an error, so
/// `resolve` refuses to emit a model for it).
#[test]
fn a_kept_topic_read_from_another_file_is_refused_on_the_merged_tree() {
    let tmp = tempfile::tempdir().unwrap();
    let src = fixtures::repo_root().join("tests/fixtures/contract_visibility/launch");
    for f in std::fs::read_dir(&src).unwrap() {
        let f = f.unwrap().path();
        std::fs::copy(&f, tmp.path().join(f.file_name().unwrap())).unwrap();
    }
    std::fs::write(
        tmp.path().join("bringup.contract.yaml"),
        "nodes:\n  planner:\n    sub:\n      objects: {}\n      debug: {}\n\
         topics:\n  /v/objects:\n    type: std_msgs/msg/String\n    sub: [planner/objects]\n  \
         /v/debug:\n    type: std_msgs/msg/String\n    sub: [planner/debug]\n",
    )
    .unwrap();
    let launch = tmp.path().join("bringup.launch.xml");
    let (code, out) = check_launch(&launch, &[]);
    assert_ne!(code, 0, "{out}");
    let line = out
        .lines()
        .find(|l| l.contains("error[export-violated]"))
        .unwrap_or_else(|| panic!("no export-violated:\n{out}"));
    assert!(line.contains("'/v/planner/debug'"), "{line}");
    assert!(line.contains("scope 'perception.launch.xml'"), "{line}");
    assert!(line.contains("exports.out"), "{line}");
}

/// autoware-contract #47: a chain's route crosses the fewest sampled reads.
/// Through one read, `s.plan` is 115ms; a detour through a 1 Hz monitor's
/// read is not the chain (1116ms before). Across a service call, `s.stop` is
/// the handler and the operator (10ms), not the detour that reaches the
/// handler's relay through the monitor (1021ms before). Since rlm K51 the
/// route search crosses the call itself, so the chain names its stimulus.
#[test]
fn a_chain_takes_the_route_with_the_fewest_sampled_reads() {
    let (_, out) = check_fixture_out("contract_chain_sampled_route");
    for want in [
        "event chain 's.plan' (scope 0) max_latency_ms (110) is less than critical path: \
         /s/sensor/sample -> /s/planner/plan -> /s/ctrl/control (+100.00ms sampling) = 115.00ms",
        "event chain 's.stop' (scope 0) max_latency_ms (5) is less than critical path: \
         /s/sensor/sample -> /s/handler/decide -> /s/operator/operate = 10.00ms",
    ] {
        assert!(out.contains(want), "expected `{want}`:\n{out}");
    }
    assert!(!out.contains("/s/monitor/check"), "{out}");
}

/// autoware-contract #46: a chain whose route crosses a node with no
/// contract is reported, where it used to pass in silence.
#[test]
fn an_unrouted_chain_is_reported() {
    let (code, out) = check_fixture_out("contract_chain_unrouted");
    assert_eq!(code, 0, "a warning, not an error:\n{out}");
    assert!(
        out.contains(
            "warning[chain-unrouted]: event chain 's.e2e' (scope 0) has no route in the contract \
             graph: no contract node of its scope publishes its output /s/cmd"
        ),
        "{out}"
    );
}

/// #114: a contract condition naming an argument the contract does not
/// declare is refused by rlm's parser (K47), naming it, where it used to read as false and drop
/// the node in silence. Declared, the same condition keeps the node.
#[test]
fn a_condition_on_an_undeclared_argument_is_refused() {
    let (code, out) = check_fixture_out("contract_condition_undeclared");
    assert_ne!(code, 0, "{out}");
    assert!(
        out.contains(
            "reads launch argument `main`, which the contract does not declare under `args:`"
        ),
        "{out}"
    );
    let dir = tempfile::tempdir().unwrap();
    let launch = dir.path().join("launch");
    std::fs::create_dir_all(&launch).unwrap();
    let src = fixtures::repo_root().join("tests/fixtures/contract_condition_undeclared/launch");
    std::fs::copy(
        src.join("bringup.launch.xml"),
        launch.join("bringup.launch.xml"),
    )
    .unwrap();
    let contract = std::fs::read_to_string(src.join("bringup.contract.yaml"))
        .unwrap()
        .replace("nodes:", "args:\n  main: {}\nnodes:");
    std::fs::write(launch.join("bringup.contract.yaml"), contract).unwrap();
    let (code, out) = check_launch(&launch.join("bringup.launch.xml"), &[]);
    assert_eq!(code, 0, "declared, it evaluates:\n{out}");
    assert!(out.contains("1 clean"), "{out}");
}

/// #114: `--deny chain-latency` denies a chain it could not route, which
/// otherwise passed the gate it was meant to hold.
#[test]
fn denying_chain_latency_denies_an_unrouted_chain() {
    let (code, out) = check_launch(
        &fixtures::repo_root()
            .join("tests/fixtures/contract_chain_unrouted/launch/bringup.launch.xml"),
        &["--deny", "chain-latency"],
    );
    assert_ne!(code, 0, "{out}");
    assert!(out.contains("error[chain-unrouted]"), "{out}");
}

/// autoware-contract #86: a chain starts at the publication of its input,
/// so the path publishing it is charged nothing even inside the chain's
/// scope. `s.e2e` used to be charged the 10 Hz publisher's period and budget
/// (107ms, structurally infeasible against 50ms); `s.tight` shows the chain
/// is still judged, on `dst` alone (the route names `src`, charged 0); and
/// `s.relay` shows a clock AFTER the
/// stimulus (a 10 Hz timer reading /s/b as cached state) is still charged.
#[test]
fn a_chain_starts_at_the_publication_of_its_input() {
    let (code, out) = check_fixture_out("contract_chain_stimulus");
    assert_eq!(code, 0, "{out}");
    for want in [
        "warning[chain-latency]: event chain 's.tight' (scope 0) max_latency_ms (4) is less \
         than critical path: /s/src/tick -> /s/dst/fwd = 5.00ms",
        "warning[chain-sampling-feasibility]: event chain 's.relay' (scope 0) is structurally \
         infeasible: sampling cost alone (100.00ms",
        "warning[chain-latency]: event chain 's.relay' (scope 0) max_latency_ms (50) is less \
         than critical path: /s/src/tick -> /s/dst/fwd -> /s/relay/tick (+100.00ms sampling) = \
         106.00ms (6.00ms event-segment + 100.00ms sampling_cost)",
    ] {
        assert!(out.contains(want), "expected `{want}`:\n{out}");
    }
    assert!(!out.contains("'s.e2e'"), "{out}");
}

/// Design issue 65 (autoware-contract #31, #120): a path names the sampled
/// inputs it reads, and the read waits for the reader's next release. The
/// gate's `fwd` reads the cached kinematics when the 50 Hz command
/// arrives (20 + 2ms); the planner reads the cloud when a route arrives,
/// whose subscriber states `max_outage: 150ms` (150 + 10ms, charged 10ms
/// before). A read whose wait nothing states is named, not charged as zero.
#[test]
fn a_sampled_read_waits_for_its_readers_next_release() {
    let (code, out) = check_fixture_out("contract_chain_reads");
    assert_eq!(code, 0, "{out}");
    for want in [
        "warning[chain-latency]: event chain 's.kin' (scope 0) max_latency_ms (20) is less than \
         critical path: /s/gate/fwd (+20.00ms sampling) = 22.00ms (2.00ms event-segment + \
         20.00ms sampling_cost)",
        "warning[chain-latency]: event chain 's.cloud' (scope 0) max_latency_ms (100) is less \
         than critical path: /s/planner/plan (+150.00ms sampling) = 160.00ms (10.00ms \
         event-segment + 150.00ms sampling_cost)",
        "warning[read-wait-unknown]: event chain 's.blind' (scope 0): /s/planner2/plan reads a \
         sampled input",
        // #0134: 10ms is what the known steps cost, not a bound.
        "its 10.00ms is a lower bound, so max_latency (100ms) is not shown to hold",
    ] {
        assert!(out.contains(want), "expected `{want}`:\n{out}");
    }
    assert!(!out.contains("sampled-unread"), "{out}");
}

/// A sampled subscription that also triggers a path (an rclcpp callback
/// that stores the message, `sampled-triggering`): the reaction goes on
/// through the path that reads the cache as well as the one the message
/// triggers. `brake` stores each alarm in `store` (no output) and reads it
/// in `stop` on the next 50 Hz command: 10 + 20 + 5 = 35ms. The walk used to
/// follow `store` alone, find no route, and fall back to the declared 100ms.
#[test]
fn a_reaction_goes_on_through_the_reader_of_a_stored_cache() {
    let (code, out) = check_fixture_out("contract_reaction_store");
    assert_eq!(code, 0, "{out}");
    assert!(
        out.contains(
            "reaction 35.00ms (reaction route /s/handler/decide -> /s/brake/stop (+20.00ms \
             sampling) = 35.00ms + settle 0.00ms)"
        ),
        "{out}"
    );
    assert!(out.contains("warning[sampled-triggering]"), "{out}");
}

/// nano-ros #7043: `migrate` exits non-zero when a migrated contract is
/// still one the release refuses, naming the file and line; it used to
/// print its notes and exit 0. A `source:` beside a launch-tree read is
/// refused whatever the key is called, so `max_age` -> `max_outage` leaves
/// it refused. The same contract with a literal migrates and exits 0.
#[test]
fn migrate_fails_when_the_migrated_contract_is_still_refused() {
    let tmp = tempfile::tempdir().unwrap();
    let contract = |name: &str, max_age: &str| {
        let p = tmp.path().join(name);
        std::fs::write(
            &p,
            format!(
                "nodes:\n  gate:\n    sub:\n      hb:\n        max_age: {max_age}\n    \
                 paths:\n      tick:\n        trigger: {{ timer: {{ rate: 10Hz }} }}\n        \
                 output: []\n        max_latency: 5ms\n"
            ),
        )
        .unwrap();
        p
    };
    let run = |p: &std::path::Path, write: bool| {
        let mut cmd = play_launch_cmd();
        cmd.arg("migrate");
        if write {
            cmd.arg("--write");
        }
        let out = cmd.arg(p).output().expect("play_launch migrate runs");
        (
            out.status.code().unwrap_or(-1),
            format!(
                "{}{}",
                String::from_utf8_lossy(&out.stdout),
                String::from_utf8_lossy(&out.stderr)
            ),
        )
    };
    let refused = contract(
        "refused.contract.yaml",
        "{ duration: $(param t) s, source: requirement }",
    );
    for write in [false, true] {
        let (code, out) = run(&refused, write);
        assert_eq!(code, 2, "--write {write}:\n{out}");
        assert!(
            out.contains(&format!(
                "error: {}:5: at 'nodes.gate.sub.hb.max_outage.source'",
                refused.display()
            )),
            "{out}"
        );
        assert!(
            out.contains("1 file(s) still refused after migrating"),
            "{out}"
        );
    }
    let fine = contract("fine.contract.yaml", "50ms");
    let (code, out) = run(&fine, true);
    assert_eq!(code, 0, "{out}");
    assert!(!out.contains("still refused"), "{out}");
}

/// rlm v0.3.52 (docs/design/feedback-loops.md): a feedback loop, an event
/// chain whose one input is its one output, is routed once around and
/// judged. `contract_feedback_loop`'s EKF and NDT loop costs 152ms (the
/// stimulus 0, the wait for NDT's next scan 100, align 30, the EKF's next
/// tick 20 + 2): clean against its 200ms budget, and over a 100ms one,
/// naming the route from the EKF back to the EKF.
#[test]
fn a_feedback_loop_is_routed_once_around_and_judged() {
    let (code, out) = check_fixture_out("contract_feedback_loop");
    assert_eq!(code, 0, "{out}");
    assert!(!out.contains("chain-unrouted"), "{out}");
    assert!(!out.contains("warning[chain-latency]"), "{out}");

    let tmp = tempfile::tempdir().unwrap();
    let src = fixtures::repo_root().join("tests/fixtures/contract_feedback_loop/launch");
    std::fs::copy(
        src.join("bringup.launch.xml"),
        tmp.path().join("bringup.launch.xml"),
    )
    .unwrap();
    let contract = std::fs::read_to_string(src.join("bringup.contract.yaml"))
        .unwrap()
        .replace("max_latency: 200ms", "max_latency: 100ms");
    std::fs::write(tmp.path().join("bringup.contract.yaml"), contract).unwrap();
    let (_, out) = check_launch(&tmp.path().join("bringup.launch.xml"), &[]);
    assert!(
        out.contains(
            "max_latency_ms (100) is less than critical path: /l/ekf/predict -> /l/ndt/align \
             (+100.00ms sampling) -> /l/ekf/predict (+20.00ms sampling) = 152.00ms (32.00ms event-segment + 120.00ms sampling_cost)"
        ),
        "{out}"
    );
}

/// A loop of triggering hops alone has no delay element: an algebraic loop.
/// The per-manifest rule names the cycle, and the loop chain is reported
/// unrouted naming it, never dropped in silence.
#[test]
fn an_algebraic_loop_is_named_and_its_chain_reported() {
    let (_, out) = check_fixture_out("contract_algebraic_loop");
    assert!(
        out.contains(
            "error[causal-dag]: the causal dataflow graph has an algebraic loop, a cycle with no \
             delay element on it: back, fwd over /g/x, /g/y."
        ),
        "{out}"
    );
    assert!(
        out.contains(
            "warning[chain-unrouted]: feedback loop 'g.loop' (scope 0) has no route in the \
             contract graph: its scope has an algebraic loop, a cycle with no delay element on \
             it (/g/back/main -> /g/fwd/main)"
        ),
        "{out}"
    );
}

/// #235: the platform file's `measured.<target>` states the host terms for
/// the target the plan is made for, and `check` charges them. A term `--host`
/// states wins; where the two give different values both are printed, so a
/// stale platform file is seen. The negative control has no `measured:`
/// section and reads nothing from the platform file.
#[test]
fn check_takes_host_terms_from_the_platform_file_and_shows_a_different_one() {
    let run = |measured: Option<&str>, host: Option<&str>| {
        let dir = tempfile::tempdir().unwrap();
        let src = fixtures::repo_root().join("tests/fixtures/contract_derived_chain/launch");
        for f in ["bringup.launch.xml", "bringup.contract.yaml"] {
            std::fs::copy(src.join(f), dir.path().join(f)).unwrap();
        }
        let mut platform = std::fs::read_to_string(src.join("bringup.system.posix.yaml")).unwrap();
        if let Some(m) = measured {
            platform.push_str(m);
        }
        std::fs::write(dir.path().join("bringup.system.posix.yaml"), platform).unwrap();
        let mut cmd = play_launch_cmd();
        cmd.arg("check")
            .arg(dir.path().join("bringup.launch.xml"))
            .arg("--explain");
        let file = dir.path().join("host.yaml");
        if let Some(h) = host {
            std::fs::write(&file, h).unwrap();
            cmd.arg("--host").arg(&file);
        }
        let out = cmd.output().expect("play_launch check runs");
        format!(
            "{}{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        )
    };
    const MEASURED: &str = "\nmeasured:\n  posix:\n    kernel_release_latency: \
        { max: 80us, source: measured, n: 1000, run: timerlat 24h }\n    interrupts:\n      \
        - name: nic\n        handler: { max: 12us, source: measured, n: 100, run: osnoise }\n        \
        min_interarrival: { min: 1ms, source: measured, n: 100, run: osnoise }\n";

    let out = run(Some(MEASURED), None);
    for needle in [
        "Host terms, where each was read:",
        "measured.posix.kernel_release_latency",
        "interrupt nic (measured.posix.interrupts.nic, measured: osnoise)",
    ] {
        assert!(out.contains(needle), "`{needle}` not in:\n{out}");
    }
    assert!(!out.contains("host-term-differs"), "{out}");

    let host = "terms:\n  kernel_release_latency: { longest: 120us, source: timerlat }\n";
    let out = run(Some(MEASURED), Some(host));
    assert!(
        out.contains("warning[host-term-differs]: `kernel_release_latency`: --host")
            && out.contains("states 120us; measured.posix.kernel_release_latency states 80us"),
        "{out}"
    );

    // Negative control: no `measured:`, nothing from the platform file.
    let out = run(None, None);
    assert!(!out.contains("measured.posix"), "{out}");
    assert!(!out.contains("Host terms, where each was read"), "{out}");
}

/// #235: `check` compares the premises the platform file's `requires.posix`
/// states with the host a run recorded (`--host host_model.json`) and names
/// each one not met, the real-time throttle first. The negative control is a
/// host that meets them; without a host model every premise is unchecked,
/// never met.
#[test]
fn check_names_each_host_premise_the_host_does_not_meet() {
    let run = |host: Option<String>| {
        let dir = tempfile::tempdir().unwrap();
        let src = fixtures::repo_root().join("tests/fixtures/contract_derived_chain/launch");
        for f in ["bringup.launch.xml", "bringup.contract.yaml"] {
            std::fs::copy(src.join(f), dir.path().join(f)).unwrap();
        }
        let mut platform = std::fs::read_to_string(src.join("bringup.system.posix.yaml")).unwrap();
        platform
            .push_str("\nrequires:\n  posix:\n    linux: { preempt_rt: true, rt_throttle: off }\n");
        std::fs::write(dir.path().join("bringup.system.posix.yaml"), platform).unwrap();
        let mut cmd = play_launch_cmd();
        cmd.arg("check")
            .arg(dir.path().join("bringup.launch.xml"))
            .arg("--explain");
        let file = dir.path().join("host_model.json");
        if let Some(h) = host {
            std::fs::write(&file, h).unwrap();
            cmd.arg("--host").arg(&file);
        }
        let out = cmd.output().expect("play_launch check runs");
        format!(
            "{}{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        )
    };
    let model = |runtime: i64| {
        format!(
            "{{\"host\":{{\"facts\":{{\"kernel_release\":{{\"value\":\"5.15.0\"}},\
             \"preempt_rt\":{{\"value\":\"1\"}},\"rt_runtime_us\":{{\"value\":\"{runtime}\"}},\
             \"rt_period_us\":{{\"value\":\"1000000\"}}}}}}}}"
        )
    };

    let out = run(Some(model(950_000)));
    assert!(
        out.contains("warning[host-premise-unmet]: requires.posix.linux.rt_throttle (R.linux.rt_throttle): the host does not meet it: the host throttles real-time work to 950000 us of each 1000000 us"),
        "{out}"
    );
    let table = out
        .find("Host premises (requires.posix):")
        .expect("premise table");
    let throttle = out[table..].find("R.linux.rt_throttle").unwrap();
    let rt = out[table..].find("R.linux.preempt_rt").unwrap();
    assert!(throttle < rt, "the throttle is listed first:\n{out}");

    // Negative control: a host that meets both.
    let out = run(Some(model(-1)));
    assert!(!out.contains("host-premise-unmet"), "{out}");

    // No host model: unchecked, never met.
    let out = run(None);
    assert!(!out.contains("host-premise-unmet"), "{out}");
    assert!(out.contains("host-premise-unchecked"), "{out}");
}

/// #235 part 4 (ledger H2 before the run): `check` names a CPU partition
/// the run would refuse, from the plan and, with `--host`, the host's online
/// CPUs.
#[test]
fn check_names_a_cpu_partition_the_run_could_not_make() {
    let run = |overrides: &str, online: Option<&str>| {
        let dir = tempfile::tempdir().unwrap();
        let src = fixtures::repo_root().join("tests/fixtures/contract_derived_chain/launch");
        for f in ["bringup.launch.xml", "bringup.contract.yaml"] {
            std::fs::copy(src.join(f), dir.path().join(f)).unwrap();
        }
        let platform = std::fs::read_to_string(src.join("bringup.system.posix.yaml")).unwrap();
        let platform = platform.replace("  control_node: { priority: 20, core: 0 }", overrides);
        std::fs::write(dir.path().join("bringup.system.posix.yaml"), platform).unwrap();
        let mut cmd = play_launch_cmd();
        cmd.arg("check")
            .arg(dir.path().join("bringup.launch.xml"))
            .arg("--explain");
        if let Some(list) = online {
            let file = dir.path().join("host_model.json");
            std::fs::write(
                &file,
                format!("{{\"host\":{{\"facts\":{{\"cpus_online\":{{\"value\":\"{list}\"}}}}}}}}"),
            )
            .unwrap();
            cmd.arg("--host").arg(&file);
        }
        let out = cmd.output().expect("play_launch check runs");
        format!(
            "{}{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        )
    };
    let placed = "  control_node: { priority: 20, core: 0 }\n  \
                  filter_component: { cpus: [1] }\n  sensor_node: { cpus: [1] }";

    // The fixture as it is: two real-time nodes with no CPU list.
    let out = run("  control_node: { priority: 20, core: 0 }", None);
    assert!(
        out.contains("info[partition-unplaced]: no CPU partition can be made for this plan: /perception/filter_component, /perception/sensor_node are real-time"),
        "{out}"
    );

    // Negative control: every real-time node placed, CPU 2 left over.
    let out = run(placed, Some("0-2"));
    assert!(!out.contains("partition-"), "{out}");

    // The same plan on a host with only CPUs 0 and 1 online.
    let out = run(placed, Some("0-1"));
    assert!(out.contains("warning[partition-no-room]"), "{out}");
    let out = run(placed, Some("0"));
    assert!(out.contains("warning[partition-cpu-offline]"), "{out}");
}

/// W5 (#0130): `check --explain` prints the response times of the plan's
/// real-time callbacks, names what keeps each from being a bound, and `--host`
/// adds the target's terms. The arithmetic is tested in the resolver.
#[test]
fn check_explain_names_what_keeps_a_response_time_from_being_a_bound() {
    let check = |host: Option<&str>| {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("host.yaml");
        let mut args = vec!["--explain"];
        if let Some(text) = host {
            std::fs::write(&file, text).unwrap();
            args.extend(["--host", file.to_str().unwrap()]);
        }
        check_takeover("contract_derived_chain", &args)
    };
    let (code, out) = check(None);
    assert_eq!(code, 0, "{out}");
    for needle in [
        "/control/control_node/control  [CPU 0, priority 20]",
        "NOT BOUNDED: missing",
        "the execution time of /control/control_node's callbacks",
        "the target host: pass the host_model.json",
    ] {
        assert!(out.contains(needle), "`{needle}` not in:\n{out}");
    }
    assert!(!out.contains("[response-time]"), "{out}");

    let (code, out) = check(Some("terms: { interupts: { cost: 1us } }"));
    assert_ne!(code, 0, "{out}");
    assert!(out.contains("interupts"), "{out}");
}
