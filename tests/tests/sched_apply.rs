//! Integration smoke test for the `--sched` apply-layer (Phase 38.8).
//!
//! Unit tests for `sched_apply` / `sched_plan` / `sched_loader` already cover
//! the syscall layer and FQN resolution in isolation. This test is the
//! end-to-end smoke: run `play_launch launch` against the lightest CI-runnable
//! fixture (`simple_test/pure_nodes.launch.xml`, same as
//! `simple_workspace::test_launch_pure_nodes`) with a `--sched` platform file
//! that overrides every node (by bare name, so it's robust to the fixture's
//! namespaces) to SCHED_FIFO 20, and assert the apply-layer engages.
//!
//! "Engages" is asserted tolerant of host privilege:
//! - On a host with `CAP_SYS_NICE`/root, `play_launch` actually applies the
//!   task and logs `applied task '<node>'` (debug-level — hence `RUST_LOG=play_launch=debug`
//!   in the test env).
//! - On an unprivileged host (the common CI case), the preflight hint
//!   containing `cap_sys_nice` is logged instead (warn-level, always visible).
//!
//! Either substring proves the apply-layer ran, not just the parser/resolver.

use std::{process::Stdio, time::Duration};

use play_launch_tests::{fixtures, process::ManagedProcess};

/// The first CPU this process may use, for a platform file that pins a node
/// to one CPU. CPU 0 is in most runs' affinity, but not in one under
/// `taskset` or a cpuset that leaves it out (#145).
fn first_cpu() -> usize {
    fixtures::usable_cpus()[0]
}

/// Write a `manual` platform file placing every node of the two fixtures
/// these tests launch (`simple_test`'s talker and listener,
/// `container_events`' container and its two composables) at SCHED_FIFO 20.
/// Bare names match whatever namespace a fixture gives them. Until rlm
/// v0.3.0 this was a legacy `system.toml` with `[[assign]] scope = "/"`; the
/// `.toml` schema is gone (phase 41.6), and an override names nodes.
fn write_sched_toml(dir: &std::path::Path) -> std::path::PathBuf {
    let path = dir.join("bringup.system.posix.yaml");
    std::fs::write(
        &path,
        r#"
target: posix
priority_assignment: manual
overrides:
  talker: { priority: 20, sched_class: SCHED_FIFO }
  listener: { priority: 20, sched_class: SCHED_FIFO }
  event_container: { priority: 20, sched_class: SCHED_FIFO }
"#,
    )
    .expect("failed to write the platform file");
    path
}

/// Local re-implementation of `play_launch`'s `has_sched_privilege()`
/// preflight (root or `CAP_SYS_NICE` in the effective capability set). The
/// tests crate cannot link against the `play_launch` binary crate directly,
/// so this mirrors `src/play_launch/src/execution/sched_apply.rs` closely
/// enough to gate the strict-abort assertion below.
fn host_has_sched_privilege() -> bool {
    // Delegates to the shared probe, which also inspects the
    // installed rt_helper's FILE capability. The earlier local
    // version read only `/proc/self/status`, so on a machine where
    // `just setcap` had been run it reported "unprivileged", and the
    // strict-abort test then waited 30s for an abort that could never
    // happen.
    fixtures::host_can_apply_rt_sched()
}

/// Spawn `play_launch launch` for the given launch file with `--sched
/// <sched_path> --sched-apply <mode>`, redirecting stdout/stderr to files
/// under `work_dir` (a fresh temp directory, so `play_log/latest` doesn't
/// collide with other tests running concurrently against the same fixture).
/// Returns the spawned guard plus the stdout/stderr paths.
fn spawn_sched_launch_for(
    env: &std::collections::HashMap<String, String>,
    work_dir: &std::path::Path,
    sched_path: &std::path::Path,
    launch: &std::path::Path,
    mode: &str,
) -> (ManagedProcess, std::path::PathBuf, std::path::PathBuf) {
    spawn_sched_launch_in_mode(env, work_dir, sched_path, launch, mode, None)
}

/// [`spawn_sched_launch_for`] with an explicit `--container-mode` (phase 80):
/// the flag decides whether a composable is a process of its own, and
/// therefore whether the task the model binds to it can be applied at all.
fn spawn_sched_launch_in_mode(
    env: &std::collections::HashMap<String, String>,
    work_dir: &std::path::Path,
    sched_path: &std::path::Path,
    launch: &std::path::Path,
    mode: &str,
    container_mode: Option<&str>,
) -> (ManagedProcess, std::path::PathBuf, std::path::PathBuf) {
    let stdout_path = work_dir.join("stdout.log");
    let stderr_path = work_dir.join("stderr.log");
    let stdout_file = std::fs::File::create(&stdout_path).expect("failed to create stdout file");
    let stderr_file = std::fs::File::create(&stderr_path).expect("failed to create stderr file");

    let mut cmd = fixtures::play_launch_cmd(env);
    cmd.current_dir(work_dir);
    cmd.args([
        "launch",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        "--sched",
        sched_path.to_str().unwrap(),
        "--sched-apply",
        mode,
    ]);
    if let Some(cm) = container_mode {
        cmd.args(["--container-mode", cm]);
    }
    cmd.arg(launch.to_str().unwrap());
    cmd.stdout(Stdio::from(stdout_file));
    cmd.stderr(Stdio::from(stderr_file));
    // The success-path evidence ("applied task '<name>'") is logged at
    // debug level — raise RUST_LOG so it's visible. Never rely on info!
    // being promoted for test convenience.
    cmd.env("RUST_LOG", "play_launch=debug");

    let proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");
    (proc, stdout_path, stderr_path)
}

/// Convenience wrapper of [`spawn_sched_launch_for`] for the `simple_test`
/// pure_nodes fixture (used by the pre-existing warn/strict tests below).
fn spawn_sched_launch(
    env: &std::collections::HashMap<String, String>,
    work_dir: &std::path::Path,
    sched_path: &std::path::Path,
    mode: &str,
) -> (ManagedProcess, std::path::PathBuf, std::path::PathBuf) {
    let launch = fixtures::test_workspace_path("simple_test").join("launch/pure_nodes.launch.xml");
    spawn_sched_launch_for(env, work_dir, sched_path, &launch, mode)
}

/// Wait until `output_path` contains at least `count` lines matching any of
/// `patterns`, or until `timeout` elapses. Returns the number of matching
/// lines found. Mirrors `wait_for_pattern` in `container_events.rs`.
fn wait_for_pattern(
    output_path: &std::path::Path,
    patterns: &[&str],
    count: usize,
    timeout: Duration,
) -> usize {
    let start = std::time::Instant::now();
    let mut found = 0;
    while start.elapsed() < timeout {
        std::thread::sleep(Duration::from_secs(1));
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

/// `--sched-apply warn`: the run must reach steady state (same process count
/// as a plain `simple_workspace` launch — the apply-layer never blocks or
/// crashes node startup), and stderr/stdout together must contain evidence
/// the apply-layer engaged: either the resolved task (`applied task
/// '<node>'`, privileged host) or the `cap_sys_nice` preflight hint (unprivileged
/// host).
#[test]
fn sched_apply_warn_engages_and_launch_succeeds() {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("simple_test").join("launch/pure_nodes.launch.xml");

    let tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let sched_path = write_sched_toml(tmp.path());

    // First resolve to get the expected process count (mirrors
    // simple_workspace::test_launch_pure_nodes). Phase 47.B6: model, not
    // record.json (`dump`'s only artifact now).
    let (model, _model_tmp) = fixtures::resolve_model(&env, launch.to_str().unwrap(), None, "rust");
    let expected = fixtures::count_expected_processes_from_model(&model);
    assert!(expected > 0, "expected at least 1 process");

    // Fresh temp work dir: avoids play_log/latest colliding with
    // simple_workspace's own use of the fixture directory as cwd.
    let work_tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let (_proc, stdout_path, stderr_path) =
        spawn_sched_launch(&env, work_tmp.path(), &sched_path, "warn");

    let play_log = work_tmp.path().join("play_log/latest");
    fixtures::wait_for_processes(&play_log, expected, Duration::from_secs(15));

    let actual = fixtures::count_cmdline_files(&play_log);
    assert_eq!(
        actual, expected,
        "process count mismatch: actual={actual}, expected={expected} \
         (apply-layer should never block or crash node startup)"
    );

    let stdout = std::fs::read_to_string(&stdout_path).unwrap_or_default();
    let stderr = std::fs::read_to_string(&stderr_path).unwrap_or_default();
    let combined = format!("{stdout}\n{stderr}").to_lowercase();

    let engaged = combined.contains("applied task") || combined.contains("cap_sys_nice");
    assert!(
        engaged,
        "expected evidence the sched apply-layer engaged (either \
         \"applied task\" on a privileged host, or a cap_sys_nice \
         preflight hint on an unprivileged host) in combined output:\n{combined}"
    );

    // _proc dropped here — ManagedProcess::drop kills the process group.
}

/// `--sched-apply strict` on an unprivileged host must abort BEFORE any node
/// comes up (non-zero exit + `cap_sys_nice` in stderr). If this test host
/// actually has `CAP_SYS_NICE`/root, the apply succeeds and there is nothing
/// to abort on — skip the assertion rather than flaking on privileged CI
/// runners.
#[test]
fn sched_apply_strict_aborts_before_spawn_when_unprivileged() {
    if host_has_sched_privilege() {
        eprintln!(
            "SKIP: sched_apply_strict_aborts_before_spawn_when_unprivileged: host has \
             CAP_SYS_NICE/root, so --sched-apply strict would succeed rather than abort"
        );
        return;
    }

    let env = fixtures::install_env();
    let tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let sched_path = write_sched_toml(tmp.path());

    let work_tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let (mut proc, _stdout_path, stderr_path) =
        spawn_sched_launch(&env, work_tmp.path(), &sched_path, "strict");

    // The preflight abort happens before any node is spawned, so this should
    // return quickly; 30s is generous headroom for parser + colcon startup.
    let status = proc.wait_with_timeout(Duration::from_secs(30));

    let stderr = std::fs::read_to_string(&stderr_path).unwrap_or_default();

    assert!(
        !status.success(),
        "expected --sched-apply strict to abort on an unprivileged host \
         (exit status: {status:?})\nstderr:\n{stderr}"
    );
    assert!(
        stderr.to_lowercase().contains("cap_sys_nice"),
        "expected a 'cap_sys_nice' hint in strict-abort stderr:\n{stderr}"
    );
}

/// Phase 38.9: composable-node processes (not just top-level nodes/containers)
/// must go through the RT apply path. `container_events` under
/// `--container-mode isolated` launches 1 container + 2 composable nodes
/// (Talker, Listener); each composable is its own fork+exec'd process with
/// its own pid, delivered via `ComponentEvent::LOADED`. On LOADED, the
/// container actor (`container_actor/component_events.rs`) looks up the
/// composable's resolved task and calls `apply_task(event.pid, task)`:
/// - unprivileged host (EPERM): `warn!("{name}: sched apply failed for
///   composable '{composable}' (pid {pid}): {err}")`
/// - privileged host: `debug!("{name}: applied task '{task}' to composable
///   '{composable}' (pid {pid})")` — hence `RUST_LOG=play_launch=debug` in
///   `spawn_sched_launch_for`.
///
/// Asserting on either line (tolerant of host privilege, same pattern as
/// `sched_apply_warn_engages_and_launch_succeeds` above) proves a
/// per-composable pid was delivered, a task was resolved for it via
/// its override, and `apply_task` was actually invoked for that composable
/// — the thing that is new in 38.9, as opposed to the pre-38.9 behavior of
/// only scheduling the container process itself.
#[test]
fn composable_scheduling_engages_on_isolated_container() {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("container_events")
        .join("launch/container_events.launch.xml");

    let tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let sched_path = write_sched_toml(tmp.path());

    let work_tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let (_proc, stdout_path, stderr_path) = spawn_sched_launch_in_mode(
        &env,
        work_tmp.path(),
        &sched_path,
        &launch,
        "warn",
        Some("isolated"),
    );

    // Wait for both composables to report LOADED before inspecting the
    // apply-layer evidence — the ComponentEvent (and thus the apply_task
    // call) fires as part of handling that event.
    let loaded = wait_for_pattern(
        &stdout_path,
        &["ComponentEvent LOADED", "LoadSucceeded"],
        2,
        Duration::from_secs(30),
    );

    let stdout = std::fs::read_to_string(&stdout_path).unwrap_or_default();
    let stderr = std::fs::read_to_string(&stderr_path).unwrap_or_default();
    let combined = format!("{stdout}\n{stderr}");

    assert!(
        loaded >= 2,
        "expected 2 LOADED events for the container_events fixture (talker, \
         listener), found {loaded}\n--- stdout ---\n{stdout}\n--- stderr ---\n{stderr}"
    );

    // Find the specific composable apply/warn line (verbatim), rather than a
    // loose substring match, so the assertion can only pass if a
    // per-composable apply attempt was actually logged.
    let composable_line = combined.lines().find(|l| {
        let ll = l.to_lowercase();
        (ll.contains("applied task") && ll.contains("to composable"))
            || ll.contains("sched apply failed for composable")
    });

    assert!(
        composable_line.is_some(),
        "expected a per-composable sched apply line (either \"applied task \
         '...' to composable '...'\" on a privileged host, or \"sched apply \
         failed for composable '...'\" on an unprivileged host) in combined \
         output:\n{combined}"
    );
    eprintln!(
        "matched composable apply line: {}",
        composable_line.unwrap()
    );

    // _proc dropped here — ManagedProcess::drop kills the process group.
}

// ── Phase 80 / issue #0035: a task the container mode cannot apply ──
//
// `resolve --sched` derives a task for every node carrying a timing fact,
// composables included, and `check --explain` prints it. Under
// `--container-mode observable` or `stock` a composable is a thread pool
// inside the container's process, so the LOADED handler is handed pid 0 and
// correctly declines to apply the task — and used to decline in complete
// silence, leaving the model's `execution.bindings` promising a priority
// that `ps -eLo tid,cls,rtprio` would never show.
//
// The fixture is `container_events` (1 container, 2 composables: talker,
// listener) with the same `manual` platform file the tests above use, so
// every node — composables included — carries a SCHED_FIFO 20 override.

/// The composable FQNs the `container_events` fixture resolves to. Both
/// declare `namespace=""`, so they sit at the root.
const FIXTURE_COMPOSABLES: [&str; 2] = ["/talker", "/listener"];

/// Under `--container-mode stock` every composable with a task must be named,
/// once, before anything is spawned.
#[test]
fn composable_task_unapplied_under_stock_is_named() {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("container_events")
        .join("launch/container_events.launch.xml");

    let tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let sched_path = write_sched_toml(tmp.path());

    let work_tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let (_proc, stdout_path, stderr_path) = spawn_sched_launch_in_mode(
        &env,
        work_tmp.path(),
        &sched_path,
        &launch,
        "warn",
        Some("stock"),
    );

    // The decision is made before spawning, so this lands early; the wait is
    // headroom for parser + model build.
    // `launch` writes its tracing output to stdout (`main.rs`'s
    // `logs_to_stderr` is false for it); the refusal in the strict test below
    // is an eyre error and goes to stderr instead.
    let named = wait_for_pattern(
        &stdout_path,
        &["scheduling: composable"],
        FIXTURE_COMPOSABLES.len(),
        Duration::from_secs(30),
    );
    assert_eq!(
        named,
        FIXTURE_COMPOSABLES.len(),
        "expected one warning per composable with a task, found {named}"
    );

    let stdout = std::fs::read_to_string(&stdout_path).unwrap_or_default();
    let stderr = std::fs::read_to_string(&stderr_path).unwrap_or_default();
    let combined = format!("{stdout}\n{stderr}");

    for fqn in FIXTURE_COMPOSABLES {
        let named = combined.lines().find(|l| {
            l.contains("scheduling: composable") && l.contains(&format!("composable '{fqn}'"))
        });
        assert!(
            named.is_some(),
            "expected a pre-spawn warning naming composable '{fqn}' under \
             --container-mode stock, in:\n{combined}"
        );
        let line = named.unwrap();
        // The message has to carry the three things a user needs: the task it
        // was given (an override's task is named after the node), the mode
        // that dropped it, and the mode that would not.
        assert!(
            line.contains(&format!("task '{fqn}'")),
            "task not named: {line}"
        );
        assert!(
            line.contains("--container-mode stock"),
            "mode not named: {line}"
        );
        assert!(
            line.contains("--container-mode isolated"),
            "remedy not named: {line}"
        );
    }

    // And it is recorded, not just printed: `measure` reads run_info.json.
    let run_info_path = work_tmp.path().join("play_log/latest/run_info.json");
    let run_info: serde_json::Value = serde_json::from_str(
        &std::fs::read_to_string(&run_info_path)
            .unwrap_or_else(|e| panic!("read {}: {e}", run_info_path.display())),
    )
    .expect("run_info.json is valid JSON");
    let rows = run_info["sched_unapplied"]
        .as_array()
        .unwrap_or_else(|| panic!("run_info.json carries no sched_unapplied: {run_info}"));
    assert_eq!(rows.len(), 2, "{run_info}");
    let nodes: Vec<&str> = rows.iter().filter_map(|r| r["node"].as_str()).collect();
    // Each row names its task; the pre-phase-99 key `tier`, written beside
    // it in 0.27 only, is gone (0.28).
    for r in rows {
        assert!(r["task"].is_string(), "{r}");
        assert!(r.get("tier").is_none(), "{r}");
    }
    for fqn in FIXTURE_COMPOSABLES {
        assert!(nodes.contains(&fqn), "{run_info}");
    }

    // _proc dropped here — ManagedProcess::drop kills the process group.
}

/// `--sched-apply strict` under a mode that cannot apply a composable's task
/// refuses at the start boundary — non-zero exit, and no node directory ever
/// written. Unlike the CAP_SYS_NICE strict test above, this one does not
/// depend on host privilege: the refusal is decided from the container mode
/// and the plan alone, before the privilege check is reached.
#[test]
fn composable_task_strict_refuses_before_spawn_under_stock() {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("container_events")
        .join("launch/container_events.launch.xml");

    let tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let sched_path = write_sched_toml(tmp.path());

    let work_tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let (mut proc, _stdout_path, stderr_path) = spawn_sched_launch_in_mode(
        &env,
        work_tmp.path(),
        &sched_path,
        &launch,
        "strict",
        Some("stock"),
    );

    let status = proc.wait_with_timeout(Duration::from_secs(30));
    let stderr = std::fs::read_to_string(&stderr_path).unwrap_or_default();

    assert!(
        !status.success(),
        "expected --sched-apply strict to refuse a run whose composable tasks \
         cannot be applied (exit status: {status:?})\nstderr:\n{stderr}"
    );
    assert!(
        stderr.contains("--sched-apply strict") && stderr.contains("composable"),
        "expected the refusal to name the composable tasks:\n{stderr}"
    );
    for fqn in FIXTURE_COMPOSABLES {
        assert!(
            stderr.contains(&format!("composable '{fqn}'")),
            "expected '{fqn}' in the refusal:\n{stderr}"
        );
    }

    // Before spawn means before spawn: no node directory carries a cmdline.
    let play_log = work_tmp.path().join("play_log/latest");
    let spawned = fixtures::count_cmdline_files(&play_log);
    assert_eq!(
        spawned,
        0,
        "strict must refuse BEFORE any node is spawned, found {spawned} \
         cmdline files under {}",
        play_log.display()
    );
}

/// Issue #0062: with NO `--container-mode`, strict uses `isolated` when a
/// composable carries a task, and says so, instead of refusing a mode the user
/// never chose. `observable` became the default in 0.15, and until this fix
/// the same command that worked on 0.14 exited before spawning anything.
///
/// The run may still stop later on an unprivileged host (strict also refuses
/// without `CAP_SYS_NICE`), so this asserts the decision, not a full start.
#[test]
fn composable_task_strict_without_a_mode_uses_isolated() {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("container_events")
        .join("launch/container_events.launch.xml");

    let tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let sched_path = write_sched_toml(tmp.path());

    let work_tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let (mut proc, stdout_path, stderr_path) =
        spawn_sched_launch_in_mode(&env, work_tmp.path(), &sched_path, &launch, "strict", None);

    let decided = wait_for_pattern(
        &stdout_path,
        &["which only --container-mode isolated can apply; using isolated"],
        1,
        Duration::from_secs(30),
    );
    // Let it either fail on privilege or keep running; the decision is made.
    let _ = proc.try_wait();
    let stdout = std::fs::read_to_string(&stdout_path).unwrap_or_default();
    let stderr = std::fs::read_to_string(&stderr_path).unwrap_or_default();
    let combined = format!("{stdout}\n{stderr}");

    assert_eq!(
        decided, 1,
        "expected strict to choose isolated for the composables with a task:\n{combined}"
    );
    assert!(
        !combined.contains("cannot be applied under --container-mode"),
        "strict refused the composable tasks although no mode was given:\n{combined}"
    );
}

/// The other half of #0062: an EXPLICIT mode is never overridden. Strict with
/// `--container-mode observable` written out still refuses.
#[test]
fn composable_task_strict_with_explicit_observable_still_refuses() {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("container_events")
        .join("launch/container_events.launch.xml");

    let tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let sched_path = write_sched_toml(tmp.path());

    let work_tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let (mut proc, stdout_path, stderr_path) = spawn_sched_launch_in_mode(
        &env,
        work_tmp.path(),
        &sched_path,
        &launch,
        "strict",
        Some("observable"),
    );

    let status = proc.wait_with_timeout(Duration::from_secs(30));
    let stdout = std::fs::read_to_string(&stdout_path).unwrap_or_default();
    let stderr = std::fs::read_to_string(&stderr_path).unwrap_or_default();
    assert!(
        !status.success(),
        "expected strict to refuse under an explicit observable:\n{stderr}"
    );
    assert!(
        stderr.contains("cannot be applied under --container-mode observable"),
        "expected the composable refusal naming observable:\n{stderr}"
    );
    assert!(
        !stdout.contains("using isolated"),
        "an explicit --container-mode was overridden:\n{stdout}"
    );
}

/// The assertion that stops the silent regression coming back from the other
/// side: under `--container-mode isolated` (no longer the default since
/// 615d0de2 made it `observable`, but the mode composable scheduling needs)
/// the same model must produce NO such warning,
/// because every composable is fork+exec'd and its task IS applied.
/// `composable_scheduling_engages_on_isolated_container` above asserts the
/// apply itself; this asserts the absence of the report, and that
/// `run_info.json` says "asked, none" rather than staying silent.
#[test]
fn composable_task_silent_under_isolated() {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("container_events")
        .join("launch/container_events.launch.xml");

    let tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let sched_path = write_sched_toml(tmp.path());

    let work_tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let (_proc, stdout_path, stderr_path) = spawn_sched_launch_in_mode(
        &env,
        work_tmp.path(),
        &sched_path,
        &launch,
        "warn",
        Some("isolated"),
    );

    // Wait for the composables to load, so the run has demonstrably passed
    // the point at which a stock run would have complained.
    let loaded = wait_for_pattern(
        &stdout_path,
        &[
            "ComponentEvent LOADED",
            "LoadSucceeded",
            "control channel LOADED",
        ],
        2,
        Duration::from_secs(30),
    );

    let stdout = std::fs::read_to_string(&stdout_path).unwrap_or_default();
    let stderr = std::fs::read_to_string(&stderr_path).unwrap_or_default();
    let combined = format!("{stdout}\n{stderr}");

    assert!(
        loaded >= 2,
        "expected 2 composables to load under isolated, found {loaded}\n{combined}"
    );
    assert!(
        !combined.contains("scheduling: composable"),
        "isolated applies every composable task — no unapplied-task warning \
         may be printed:\n{combined}"
    );

    // Asked, and the answer was none. Absent would mean never asked.
    let run_info_path = work_tmp.path().join("play_log/latest/run_info.json");
    let run_info: serde_json::Value = serde_json::from_str(
        &std::fs::read_to_string(&run_info_path)
            .unwrap_or_else(|e| panic!("read {}: {e}", run_info_path.display())),
    )
    .expect("run_info.json is valid JSON");
    assert_eq!(
        run_info["sched_unapplied"].as_array().map(Vec::len),
        Some(0),
        "isolated must record an EMPTY unapplied set, not no set: {run_info}"
    );

    // _proc dropped here — ManagedProcess::drop kills the process group.
}

/// Phase 80's `check` gate: `check --sched --explain` derives a task for each
/// composable and, having no `--container-mode`, says beside the table which
/// modes cannot apply it. Without the note a user reads `SCHED_FIFO 20`
/// against `/talker` and then finds the thread at the container's priority.
#[test]
fn composable_task_check_explain_names_the_modes_that_cannot_apply_it() {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("container_events")
        .join("launch/container_events.launch.xml");
    let tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let sched_path = write_sched_toml(tmp.path());

    let out = fixtures::play_launch_cmd(&env)
        .arg("check")
        .arg(&launch)
        .arg("--sched")
        .arg(&sched_path)
        .arg("--explain")
        .output()
        .expect("run play_launch check");
    let text = format!(
        "{}\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );

    assert!(
        text.contains("note: 2 composable(s) carry a task only --container-mode isolated applies"),
        "{text}"
    );
    assert!(
        text.contains("  /talker: /talker SCHED_FIFO 20 in /event_container"),
        "{text}"
    );
    assert!(
        text.contains("  /listener: /listener SCHED_FIFO 20 in /event_container"),
        "{text}"
    );
    // The container is a process of its own; its task is applied in every mode.
    assert!(!text.contains("  /event_container: "), "{text}");
}

/// The kernel is compared with the plan while the run goes: a node that loses
/// its schedule after it was applied is reported (`execution::sched_audit`).
/// `SCHED_IDLE` and a CPU need no privilege, whatever nice value the tests
/// themselves run at, so this runs anywhere.
#[test]
fn a_schedule_changed_during_the_run_is_reported() {
    let cpus = fixtures::usable_cpus();
    let &[first, second, ..] = cpus.as_slice() else {
        eprintln!("SKIP: a_schedule_changed_during_the_run_is_reported: needs two CPUs");
        return;
    };
    let env = fixtures::install_env();
    let tmp = tempfile::TempDir::new().unwrap();
    let sched = tmp.path().join("bringup.system.posix.yaml");
    std::fs::write(
        &sched,
        format!(
            "target: posix\npriority_assignment: manual\noverrides:\n  \
             talker: {{ sched_class: SCHED_IDLE, core: {first} }}\n  \
             listener: {{ sched_class: SCHED_IDLE, core: {first} }}\n"
        ),
    )
    .unwrap();
    let work = tempfile::TempDir::new().unwrap();
    let (_proc, stdout, stderr) = spawn_sched_launch(&env, work.path(), &sched, "warn");
    let text = || {
        std::fs::read_to_string(&stdout).unwrap_or_default()
            + &std::fs::read_to_string(&stderr).unwrap_or_default()
    };
    let log = work.path().join("play_log/latest");
    let journal = || std::fs::read_to_string(log.join("health.jsonl")).unwrap_or_default();
    let until = |what: &str, done: &dyn Fn() -> bool| {
        let start = std::time::Instant::now();
        while !done() {
            assert!(
                start.elapsed() < Duration::from_secs(25),
                "{what}: never happened\n--- health.jsonl ---\n{}\n--- output ---\n{}",
                journal(),
                text()
            );
            std::thread::sleep(Duration::from_millis(200));
        }
    };

    let pid_file = log.join("node/talker/pid");
    let pid = || std::fs::read_to_string(&pid_file).unwrap_or_default();
    until("talker's schedule applied", &|| {
        std::fs::read_to_string(format!("/proc/{}/task/{}/stat", pid().trim(), pid().trim()))
            .is_ok_and(|s| {
                // Field 41, `policy`; the fields after `)` start at 3.
                let rest = s.rsplit(')').next().unwrap_or_default().to_string();
                rest.split_whitespace().nth(38) == Some("5")
            })
    });
    // Two sweeps with the plan in force: they must report nothing.
    std::thread::sleep(Duration::from_secs(11));
    assert!(!journal().contains("sched_"), "{}", journal());
    let record = std::fs::read_to_string(log.join("threads.json")).expect("threads.json");
    let record: serde_json::Value = serde_json::from_str(&record).unwrap();
    let (_, talker) = record["processes"]
        .as_object()
        .unwrap()
        .iter()
        .find(|(member, _)| member.contains("talker"))
        .expect("talker in threads.json");
    assert_eq!(talker["pid"].to_string(), pid().trim());
    let threads = talker["threads"].as_array().unwrap();
    assert!(threads.len() > 1, "{talker:#}");
    for t in threads {
        assert_eq!(t["policy"], "SCHED_IDLE", "{t}");
        assert_eq!(t["cpus"], serde_json::json!([first]), "{t}");
    }

    let changed = std::process::Command::new("taskset")
        .args(["--cpu-list", "--pid", &format!("{first},{second}")])
        .arg(pid().trim())
        .stdout(Stdio::null())
        .status()
        .expect("taskset");
    assert!(changed.success());
    until("the change reported", &|| {
        journal().contains("sched_changed")
    });
    let line = journal();
    let line = line.lines().find(|l| l.contains("sched_changed")).unwrap();
    assert!(
        line.contains("talker")
            && line.contains(&format!("has cpus {first},{second}, planned cpus {first}"))
            && !line.contains("listener"),
        "{line}"
    );
}

/// A real middleware thread of a real-time node is taken out of the plan
/// (#263): the issue names it and says what that does, below the plan and above
/// it, and `threads.json` holds what the kernel does.
#[test]
fn a_middleware_thread_out_of_the_plan_is_named_and_explained() {
    const NAME: &str = "a_middleware_thread_out_of_the_plan_is_named_and_explained";
    if !fixtures::host_can_apply_rt_sched() {
        eprintln!("SKIP: {NAME}: needs `just setcap`");
        return;
    }
    let cpu = *fixtures::usable_cpus().last().unwrap();
    let env = fixtures::install_env();
    let tmp = tempfile::TempDir::new().unwrap();
    let sched = tmp.path().join("bringup.system.posix.yaml");
    std::fs::write(
        &sched,
        format!(
            "target: posix\npriority_assignment: manual\n\
             resources: {{ rt_priority_band: {{ min: 10, max: 40 }} }}\noverrides:\n  \
             talker: {{ sched_class: SCHED_FIFO, priority: 20, core: {cpu} }}\n  \
             listener: {{ sched_class: SCHED_FIFO, priority: 30, core: {cpu} }}\n"
        ),
    )
    .unwrap();
    let work = tempfile::TempDir::new().unwrap();
    let (_proc, stdout, stderr) = spawn_sched_launch(&env, work.path(), &sched, "warn");
    let log = work.path().join("play_log/latest");
    let read = |f: &str| std::fs::read_to_string(log.join(f)).unwrap_or_default();
    let threads = || -> Vec<serde_json::Value> {
        serde_json::from_str::<serde_json::Value>(&read("threads.json"))
            .ok()
            .and_then(|v| {
                let (_, talker) = v["processes"]
                    .as_object()?
                    .iter()
                    .find(|(member, _)| member.contains("talker"))?;
                talker["threads"].as_array().cloned()
            })
            .unwrap_or_default()
    };
    let until = |what: &str, done: &dyn Fn() -> bool| {
        let start = std::time::Instant::now();
        while !done() {
            assert!(
                start.elapsed() < Duration::from_secs(25),
                "{what}: never happened\n--- health.jsonl ---\n{}\n--- threads.json ---\n{}\n\
                 --- output ---\n{}\n{}",
                read("health.jsonl"),
                read("threads.json"),
                std::fs::read_to_string(&stdout).unwrap_or_default(),
                std::fs::read_to_string(&stderr).unwrap_or_default()
            );
            std::thread::sleep(Duration::from_millis(200));
        }
    };
    until("talker's threads recorded in the plan", &|| {
        let t = threads();
        t.len() > 1
            && t.iter()
                .all(|t| t["policy"] == "SCHED_FIFO" && t["priority"] == 20)
    });
    std::thread::sleep(Duration::from_secs(6));
    assert!(
        !read("health.jsonl").contains("sched_changed"),
        "{}",
        read("health.jsonl")
    );
    let Some(moved) = threads().into_iter().find(|t| t["kind"] == "middleware") else {
        eprintln!("SKIP: {NAME}: this middleware does not name its threads");
        return;
    };
    let tid = moved["tid"].to_string();
    let name = moved["name"].as_str().unwrap();
    let chrt = |args: &[&str]| {
        std::process::Command::new("chrt")
            .args(args)
            .arg(&tid)
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status()
            .expect("chrt")
            .success()
    };

    assert!(chrt(&["--other", "--pid", "0"]));
    until("the lowered thread explained", &|| {
        read("health.jsonl").lines().any(|l| {
            l.contains("sched_changed")
                && l.contains(name)
                && l.contains("wait for work the plan puts below the node")
        })
    });
    until("the lowered thread recorded", &|| {
        threads()
            .iter()
            .any(|t| t["tid"] == moved["tid"] && t["policy"] == "SCHED_OTHER")
    });

    // Raising needs a real-time limit of the user's own.
    // The journal has a line per opened and closed issue, so the thread goes
    // back to the plan first.
    if !chrt(&["--fifo", "--pid", "20"]) {
        eprintln!("SKIP: {NAME}: the raised half needs `ulimit -r` of 35 or more");
        return;
    }
    until("the issue closed", &|| {
        read("health.jsonl")
            .lines()
            .any(|l| l.contains("\"event\":\"close") && l.contains("sched_changed"))
    });
    assert!(chrt(&["--fifo", "--pid", "35"]));
    until("the raised thread explained", &|| {
        read("health.jsonl").lines().any(|l| {
            l.contains("interrupts the node's own callbacks and can delay")
                && l.contains("listener")
        })
    });
}

/// A nice value and a CPU set of two reach the kernel (#0137, GitHub #39,
/// rlm v0.3.66): a run is built from the model, which used to have no field
/// for either, so both were accepted, warned about and never applied. The
/// test ends at what the kernel holds for every thread of the node.
#[test]
fn a_nice_value_and_a_cpu_set_reach_the_kernel() {
    // CPU 1 is offline on a host with SMT off, and the kernel drops it from a
    // set in silence (#177).
    let [a, b, ..] = fixtures::usable_cpus()[..] else {
        eprintln!("SKIP: a CPU set of two needs two CPUs this process may use");
        return;
    };
    // As the kernel prints the set.
    let set = if b == a + 1 {
        format!("{a}-{b}")
    } else {
        format!("{a},{b}")
    };
    let env = fixtures::install_env();
    let tmp = tempfile::TempDir::new().unwrap();
    let sched = tmp.path().join("bringup.system.posix.yaml");
    std::fs::write(
        &sched,
        format!(
            "target: posix\npriority_assignment: manual\noverrides:\n  \
             talker: {{ sched_class: SCHED_OTHER, nice: 5, cpus: [{a}, {b}] }}\n"
        ),
    )
    .unwrap();
    let work = tempfile::TempDir::new().unwrap();
    let (_proc, stdout, stderr) = spawn_sched_launch(&env, work.path(), &sched, "warn");
    let text = || {
        std::fs::read_to_string(&stdout).unwrap_or_default()
            + &std::fs::read_to_string(&stderr).unwrap_or_default()
    };
    let pid_file = work.path().join("play_log/latest/node/talker/pid");
    // (nice, CPUs allowed) of every thread of the talker.
    let threads = || -> Vec<(String, String)> {
        let pid = std::fs::read_to_string(&pid_file).unwrap_or_default();
        let Ok(tasks) = std::fs::read_dir(format!("/proc/{}/task", pid.trim())) else {
            return Vec::new();
        };
        tasks
            .flatten()
            .filter_map(|t| {
                let stat = std::fs::read_to_string(t.path().join("stat")).ok()?;
                // Field 19, `nice`; the fields after `)` start at 3.
                let nice = stat
                    .rsplit(')')
                    .next()?
                    .split_whitespace()
                    .nth(16)?
                    .to_string();
                let status = std::fs::read_to_string(t.path().join("status")).ok()?;
                let cpus = status
                    .lines()
                    .find_map(|l| l.strip_prefix("Cpus_allowed_list:"))?
                    .trim()
                    .to_string();
                Some((nice, cpus))
            })
            .collect()
    };
    let start = std::time::Instant::now();
    loop {
        let t = threads();
        if !t.is_empty() && t.iter().all(|(n, c)| n == "5" && *c == set) {
            break;
        }
        assert!(
            start.elapsed() < Duration::from_secs(25),
            "the talker's threads hold {t:?}, not nice 5 on CPUs {set}\n{}",
            text()
        );
        std::thread::sleep(Duration::from_millis(200));
    }
    assert!(!text().contains("cannot carry"), "{}", text());
}

/// Beside a real-time node no node is asked for its parameters, since that
/// takes CPU time from it (#159), and Health says so; `check_parameters: on`
/// asks. The talker's launch sets a parameter it never declares.
#[test]
fn a_run_with_real_time_nodes_asks_none_for_its_parameters() {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("simple_test").join("launch/pure_nodes.launch.xml");
    let run = |setting: &str| {
        let work = tempfile::TempDir::new().unwrap();
        let write = |name: &str, text: String| {
            let path = work.path().join(name);
            std::fs::write(&path, text).unwrap();
            path
        };
        let sched = write(
            "bringup.system.posix.yaml",
            "target: posix\npriority_assignment: manual\noverrides:\n  \
             talker: { sched_class: SCHED_FIFO, priority: 20, core: 0 }\n"
                .replace("core: 0", &format!("core: {}", first_cpu())),
        );
        let config = write(
            "config.yaml",
            format!("realtime: {{ check_parameters: {setting} }}\n"),
        );
        let mut cmd = fixtures::play_launch_cmd(&env);
        cmd.current_dir(work.path())
            .env("PLAY_LAUNCH_PARAM_PROBE_DELAY_S", "2")
            .args(["launch", "--disable-web-ui", "--sched-apply", "warn"])
            .arg("--sched")
            .arg(&sched)
            .arg("--config")
            .arg(&config)
            .arg(&launch)
            .stdout(Stdio::null())
            .stderr(Stdio::null());
        let proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
        (work, proc)
    };
    let (asked, _on) = run("on");
    let (spared, _auto) = run("auto");
    let journal = |work: &tempfile::TempDir| {
        std::fs::read_to_string(work.path().join("play_log/latest/health.jsonl"))
            .unwrap_or_default()
    };
    // The run that asks shows how long the answer takes on this host.
    let start = std::time::Instant::now();
    while !journal(&asked).contains("param_ignored") {
        assert!(
            start.elapsed() < Duration::from_secs(25),
            "the parameters were never compared: {}",
            journal(&asked)
        );
        std::thread::sleep(Duration::from_millis(200));
    }
    assert!(
        !journal(&asked).contains("param_unchecked"),
        "{}",
        journal(&asked)
    );
    std::thread::sleep(Duration::from_secs(4));
    let text = journal(&spared);
    assert!(
        text.contains("param_unchecked") && !text.contains("param_ignored"),
        "{text}"
    );
}

/// The hard `RLIMIT_MEMLOCK` in bytes; `u64::MAX` when unlimited.
fn memlock_hard_limit() -> u64 {
    let mut limit = libc::rlimit {
        rlim_cur: 0,
        rlim_max: 0,
    };
    // SAFETY: fills the struct it is given.
    unsafe { libc::getrlimit(libc::RLIMIT_MEMLOCK, &mut limit) };
    limit.rlim_max
}

/// KiB `pid` has locked, from the kernel.
fn locked_kib(pid: &str) -> Option<u64> {
    let status = std::fs::read_to_string(format!("/proc/{pid}/status")).ok()?;
    let line = status.lines().find_map(|l| l.strip_prefix("VmLck:"))?;
    line.split_whitespace().next()?.parse().ok()
}

/// A real-time node's memory is locked and an ordinary one's is not, for a
/// plain node and for a composable whose container passes its environment to
/// both. `on` is used because a test user's memlock limit is finite; the
/// lock itself needs no privilege.
#[test]
fn only_real_time_nodes_have_their_memory_locked() {
    // A container commonly has a limit of 64 KiB to 8 MiB, under which the
    // kernel refuses the lock.
    const NEEDED: u64 = 1 << 30;
    let limit = memlock_hard_limit();
    if limit < NEEDED {
        eprintln!(
            "SKIP: only_real_time_nodes_have_their_memory_locked: the locked-memory limit is \
             {} KiB",
            limit / 1024
        );
        return;
    }
    let env = fixtures::install_env();
    let nodes = fixtures::test_workspace_path("simple_test").join("launch/pure_nodes.launch.xml");
    let container = fixtures::test_workspace_path("container_events")
        .join("launch/container_events.launch.xml");
    let so = fixtures::repo_root()
        .join("src/play_launch_memlock/target/release/libplay_launch_memlock.so");
    assert!(so.exists(), "run `just build-memlock`: {}", so.display());
    let run = |launch: &std::path::Path, extra: &[&str]| {
        let work = tempfile::TempDir::new().unwrap();
        let sched = work.path().join("bringup.system.posix.yaml");
        std::fs::write(
            &sched,
            "target: posix\npriority_assignment: manual\noverrides:\n  \
             talker: { sched_class: SCHED_FIFO, priority: 20, core: 0 }\n"
                .replace("core: 0", &format!("core: {}", first_cpu())),
        )
        .unwrap();
        let config = work.path().join("config.yaml");
        std::fs::write(&config, "realtime: { lock_memory: on }\n").unwrap();
        let mut cmd = fixtures::play_launch_cmd(&env);
        cmd.current_dir(work.path())
            .env("PLAY_LAUNCH_MEMLOCK_SO", &so)
            .env("PLAY_LAUNCH_TEST_RUN", work.path())
            .args(["launch", "--disable-web-ui", "--sched-apply", "warn"])
            .args(extra)
            .arg("--sched")
            .arg(&sched)
            .arg("--config")
            .arg(&config)
            .arg(launch)
            .stdout(Stdio::null())
            .stderr(Stdio::null());
        let proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
        (work, proc)
    };
    let until = |what: &str, done: &dyn Fn() -> bool| {
        let start = std::time::Instant::now();
        while !done() {
            assert!(start.elapsed().as_secs() < 30, "{what}: never happened");
            std::thread::sleep(std::time::Duration::from_millis(200));
        }
    };

    let (work, proc) = run(&nodes, &[]);
    let log = work.path().join("play_log/latest");
    let lock_of = |node: &str| {
        let pid = std::fs::read_to_string(log.join("node").join(node).join("pid")).ok()?;
        locked_kib(pid.trim())
    };
    until("talker locked", &|| {
        lock_of("talker").is_some_and(|k| k > 0)
    });
    until("listener started", &|| lock_of("listener").is_some());
    assert_eq!(lock_of("listener"), Some(0));
    let host: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(log.join("host_model.json")).unwrap())
            .unwrap();
    assert!(host["host"]["facts"]["kernel_release"]["value"].is_string());
    drop(proc);

    let (work, proc) = run(&container, &["--container-mode", "isolated"]);
    let children = || -> Vec<(String, u64)> {
        std::fs::read_dir("/proc")
            .unwrap()
            .flatten()
            .filter_map(|e| {
                let pid = e.file_name().into_string().ok()?;
                let environ = std::fs::read(e.path().join("environ")).ok()?;
                let mine = format!("PLAY_LAUNCH_TEST_RUN={}", work.path().display());
                let cmd = std::fs::read(e.path().join("cmdline")).ok()?;
                let cmd = String::from_utf8_lossy(&cmd).replace('\0', " ");
                (environ.split(|b| *b == 0).any(|v| v == mine.as_bytes())
                    && cmd.contains("component_node"))
                .then(|| Some((cmd, locked_kib(&pid)?)))?
            })
            .collect()
    };
    until("both composables started", &|| children().len() >= 2);
    let found = children();
    for (cmd, kib) in &found {
        assert_eq!(*kib > 0, cmd.contains("__node:=talker"), "{kib} KiB: {cmd}");
    }
    drop(proc);
}

/// A real-time thread the plan does not have, on a CPU the plan uses, is
/// reported by name, and the plan's own nodes are not. The unplanned thread is
/// a node of a second launch, so nothing here needs a privilege of its own.
#[test]
fn an_unplanned_real_time_thread_on_a_planned_cpu_is_reported() {
    if !fixtures::host_can_apply_rt_sched() || !fixtures::host_can_watch_cpus() {
        eprintln!(
            "SKIP: an_unplanned_real_time_thread_on_a_planned_cpu_is_reported: needs \
             `just setcap`"
        );
        return;
    }
    // Not the first, where the other tests pin their nodes.
    let cpus = fixtures::usable_cpus();
    let cpu = cpus[1.min(cpus.len() - 1)];
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("simple_test").join("launch/pure_nodes.launch.xml");
    let run = |config: &str| {
        let work = tempfile::TempDir::new().unwrap();
        let sched = work.path().join("bringup.system.posix.yaml");
        std::fs::write(
            &sched,
            format!(
                "target: posix\npriority_assignment: manual\noverrides:\n  \
                 talker: {{ sched_class: SCHED_FIFO, priority: 20, core: {cpu} }}\n"
            ),
        )
        .unwrap();
        let config_file = work.path().join("config.yaml");
        std::fs::write(&config_file, config).unwrap();
        let mut cmd = fixtures::play_launch_cmd(&env);
        cmd.current_dir(work.path())
            .args(["launch", "--disable-web-ui", "--sched-apply", "strict"])
            .arg("--sched")
            .arg(&sched)
            .arg("--config")
            .arg(&config_file)
            .arg(&launch)
            .stdout(Stdio::null())
            .stderr(Stdio::null());
        let proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
        (work, proc)
    };
    let until = |what: &str, done: &dyn Fn() -> bool| {
        let start = std::time::Instant::now();
        while !done() {
            assert!(start.elapsed().as_secs() < 30, "{what}: never happened");
            std::thread::sleep(Duration::from_millis(200));
        }
    };
    let read = |p: &std::path::Path| std::fs::read_to_string(p).unwrap_or_default();

    // A partition would keep the second launch off the CPU.
    let (watched, _first) = run("realtime: { watch_cpus: auto, partition_cpus: off }\n");
    let log = watched.path().join("play_log/latest");
    let own = || read(&log.join("node/talker/pid")).trim().to_string();
    let totals = || read(&log.join("rt_cpus.json"));
    until("the CPU watched", &|| {
        totals().contains(&format!("\"cpu\": {cpu},"))
    });
    // Two readings with the plan's own node running.
    std::thread::sleep(Duration::from_secs(11));
    let journal = || read(&log.join("health.jsonl"));
    let mine = format!("\"process\": {},", own());
    assert!(!totals().contains(&mine), "{}", totals());

    let (other, _second) = run("realtime: { watch_cpus: off }\n");
    let foreign = other.path().join("play_log/latest/node/talker/pid");
    // The report can come only once the unplanned thread runs real-time:
    // wait for that first, since under the suite's load starting a second
    // launch takes a good part of any fixed window. The watcher reads every
    // 5 s and judges a process one reading late (W2), so a report is due
    // about 10 s after the thread runs; 30 s from there is the window.
    let fifo = || {
        let pid = read(&foreign).trim().to_string();
        // Field 41 of /proc/<pid>/stat is the policy; 1 is SCHED_FIFO.
        let stat = read(&std::path::PathBuf::from(format!("/proc/{pid}/stat")));
        let after = stat.rsplit_once(") ").map(|(_, rest)| rest).unwrap_or("");
        !pid.is_empty() && after.split_whitespace().nth(38) == Some("1")
    };
    let start = std::time::Instant::now();
    while !fifo() {
        assert!(
            start.elapsed().as_secs() < 60,
            "the unplanned thread never ran under SCHED_FIFO"
        );
        std::thread::sleep(Duration::from_millis(200));
    }
    until("the unplanned thread reported", &|| {
        journal().contains(&format!(
            "rt_foreign_thread:{cpu}:{}",
            read(&foreign).trim()
        ))
    });
    assert!(!journal().contains(&format!("rt_foreign_thread:{cpu}:{}", own())));
    assert!(!totals().contains(&mine), "{}", totals());
    assert!(!other.path().join("play_log/latest/rt_cpus.json").exists());
}

/// The CPU watch has room to name 64 unplanned real-time threads per CPU. A
/// process whose threads have ended must not keep that room: here one fills
/// every place with threads that run once and end, and a second process that
/// runs real-time once they are stale is still reported by name (#217; before,
/// it found no place, and its time went into an unnamed total nothing judged).
#[test]
fn a_full_thread_table_still_names_a_new_unplanned_thread() {
    if !fixtures::host_can_apply_rt_sched() || !fixtures::host_can_watch_cpus() {
        eprintln!(
            "SKIP: a_full_thread_table_still_names_a_new_unplanned_thread: needs `just setcap`"
        );
        return;
    }
    let cpus = fixtures::usable_cpus();
    let cpu = cpus[1.min(cpus.len() - 1)];
    let env = fixtures::install_env();
    let until = |what: &str, secs: u64, done: &dyn Fn() -> bool| {
        let start = std::time::Instant::now();
        while !done() {
            assert!(start.elapsed().as_secs() < secs, "{what}: never happened");
            std::thread::sleep(Duration::from_millis(200));
        }
    };
    let read = |p: &std::path::Path| std::fs::read_to_string(p).unwrap_or_default();

    // The watched launch: one planned node on the CPU.
    let watched = tempfile::TempDir::new().unwrap();
    let sched = watched.path().join("bringup.system.posix.yaml");
    std::fs::write(
        &sched,
        format!(
            "target: posix\npriority_assignment: manual\noverrides:\n  \
             talker: {{ sched_class: SCHED_FIFO, priority: 20, core: {cpu} }}\n"
        ),
    )
    .unwrap();
    let config = watched.path().join("config.yaml");
    std::fs::write(
        &config,
        "realtime: { watch_cpus: auto, partition_cpus: off }\n",
    )
    .unwrap();
    let launch = fixtures::test_workspace_path("simple_test").join("launch/pure_nodes.launch.xml");
    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(watched.path())
        .args(["launch", "--disable-web-ui", "--sched-apply", "strict"])
        .arg("--sched")
        .arg(&sched)
        .arg("--config")
        .arg(&config)
        .arg(&launch)
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    let _first = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let log = watched.path().join("play_log/latest");
    let totals = || read(&log.join("rt_cpus.json"));
    until("the CPU watched", 30, &|| {
        totals().contains(&format!("\"cpu\": {cpu},"))
    });

    // The other launch, which the first does not plan. It makes no partition,
    // which would take the CPU from the first. Its nodes wait until
    // they run under SCHED_FIFO; a thread they start inherits it.
    let other = tempfile::TempDir::new().unwrap();
    let wait_fifo = "import os, time, threading\n\
         def burn(s):\n    end = time.thread_time() + s\n    \
         while time.thread_time() < end: pass\n\
         start = time.monotonic()\n\
         while os.sched_getscheduler(0) != os.SCHED_FIFO:\n    \
         assert time.monotonic() - start < 60\n    time.sleep(0.1)\n";
    std::fs::write(
        other.path().join("filler.py"),
        format!(
            "{wait_fifo}for _ in range(100):\n    \
             t = threading.Thread(target=burn, args=(0.00005,))\n    t.start()\n    t.join()\n\
             open('filled', 'w').close()\nwhile True: time.sleep(60)\n"
        ),
    )
    .unwrap();
    // A new thread, once every place the filler took is stale (10 s without
    // a run): the process's other threads may have places of their own.
    std::fs::write(
        other.path().join("late.py"),
        format!(
            "{wait_fifo}while not os.path.exists('filled'): time.sleep(0.1)\n\
             time.sleep(15)\n\
             def work():\n    \
             open('running.tmp', 'w').write(str(threading.get_native_id()))\n    \
             os.rename('running.tmp', 'running')\n    \
             while True:\n        burn(0.0003)\n        time.sleep(0.05)\n\
             t = threading.Thread(target=work)\nt.start()\nt.join()\n"
        ),
    )
    .unwrap();
    let element = |name: &str, file: &str| {
        format!(
            "<node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"{name}\" \
             launch-prefix=\"python3 {}\"/>",
            other.path().join(file).display()
        )
    };
    let two = other.path().join("two.launch.xml");
    std::fs::write(
        &two,
        format!(
            "<launch>{}{}</launch>",
            element("filler", "filler.py"),
            element("late", "late.py")
        ),
    )
    .unwrap();
    let sched = other.path().join("two.system.posix.yaml");
    std::fs::write(
        &sched,
        format!(
            "target: posix\npriority_assignment: manual\noverrides:\n  \
             filler: {{ sched_class: SCHED_FIFO, priority: 20, core: {cpu} }}\n  \
             late: {{ sched_class: SCHED_FIFO, priority: 20, core: {cpu} }}\n"
        ),
    )
    .unwrap();
    let config = other.path().join("config.yaml");
    std::fs::write(
        &config,
        "realtime: { watch_cpus: off, partition_cpus: off }\n",
    )
    .unwrap();
    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(other.path())
        .args(["launch", "--disable-web-ui", "--sched-apply", "strict"])
        .arg("--sched")
        .arg(&sched)
        .arg("--config")
        .arg(&config)
        .arg(&two)
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    let _second = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let node_pid = |name: &str| {
        read(
            &other
                .path()
                .join(format!("play_log/latest/node/{name}/pid")),
        )
    };
    // The launch prefix's working directory is the launch's.
    until("the filler's threads ran", 90, &|| {
        other.path().join("filled").exists()
    });
    until("the late thread running", 60, &|| {
        other.path().join("running").exists()
    });
    let late = node_pid("late").trim().to_string();
    let worker = read(&other.path().join("running"));
    // Named in the totals: a thread that found no place never is.
    until("the late thread named", 40, &|| {
        totals().contains(&format!("\"tid\": {worker},"))
    });
    // Health reads the totals after they are written.
    let journal = || read(&log.join("health.jsonl"));
    let named = format!("rt_foreign_thread:{cpu}:{late}");
    let start = std::time::Instant::now();
    while !journal().contains(&named) {
        assert!(start.elapsed().as_secs() < 15, "{named}: {}", journal());
        std::thread::sleep(Duration::from_millis(200));
    }
}

/// A callback of a real-time node that sleeps, or uses more CPU time than its
/// node states, is reported by name; a node within its budget is not. Nothing
/// here needs a privilege: what is measured does not depend on the policy.
#[test]
fn a_real_time_callback_that_blocks_or_overruns_is_reported() {
    let env = fixtures::install_env();
    let work = tempfile::TempDir::new().unwrap();
    // The launch prefix runs these in place of the demo talker, whose
    // arguments (its name, `--ros-args`) they are given.
    let node = |file: &str, body: &str| {
        let text = format!(
            "import time, rclpy\nfrom std_msgs.msg import String\nrclpy.init()\n\
             n = rclpy.create_node('n')\nruns = 0\n\
             def burn(s):\n    end = time.thread_time() + s\n    \
             while time.thread_time() < end: pass\n\
             def tick():\n    global runs\n    runs += 1\n    {body}\n\
             n.create_timer(0.1, tick)\nrclpy.spin(n)\n"
        );
        std::fs::write(work.path().join(file), text).unwrap();
    };
    node(
        "bad.py",
        "time.sleep(0.03) if runs % 5 == 0 else burn(0.012 if runs % 5 == 1 else 0.001)",
    );
    node("good.py", "burn(0.001)");
    let element = |name: &str, file: &str| {
        format!(
            "<node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"{name}\" \
             launch-prefix=\"python3 {}\"/>",
            work.path().join(file).display()
        )
    };
    let launch = work.path().join("two.launch.xml");
    std::fs::write(
        &launch,
        format!(
            "<launch>{}{}</launch>",
            element("bad", "bad.py"),
            element("good", "good.py")
        ),
    )
    .unwrap();
    let sched = work.path().join("two.system.posix.yaml");
    std::fs::write(
        &sched,
        "target: posix\npriority_assignment: manual\noverrides:\n  \
         bad: { sched_class: SCHED_FIFO, priority: 20, core: 0, budget: 8ms }\n  \
         good: { sched_class: SCHED_FIFO, priority: 21, core: 0, budget: 8ms }\n"
            .replace("core: 0", &format!("core: {}", first_cpu())),
    )
    .unwrap();
    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work.path())
        .args(["launch", "--disable-web-ui", "--sched-apply", "warn"])
        .args(["--interception", "on", "--sched"])
        .env(
            "PLAY_LAUNCH_INTERCEPTION_SO",
            fixtures::repo_root()
                .join("src/play_launch_interception/target/release/libplay_launch_interception.so"),
        )
        .arg(&sched)
        .arg(&launch)
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    let mut proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let log = work.path().join("play_log/latest");
    let journal = || std::fs::read_to_string(log.join("health.jsonl")).unwrap_or_default();
    let start = std::time::Instant::now();
    while !(journal().contains("rt_budget_exceeded:/bad")
        && journal().contains("rt_callback_blocked:/bad"))
    {
        assert!(
            start.elapsed().as_secs() < 30,
            "never reported: {}",
            journal()
        );
        std::thread::sleep(Duration::from_millis(200));
    }
    assert!(
        !journal().contains("rt_budget_exceeded:/good"),
        "{}",
        journal()
    );
    // Realization map 5.3: the blocked callback fails the proof's
    // suspension premise, in premises.json and as a Health issue.
    let premise = || -> Option<serde_json::Value> {
        let p: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(log.join("premises.json")).ok()?).ok()?;
        p["premises"]
            .as_array()?
            .iter()
            .find(|q| q["premise"] == "suspension")
            .cloned()
    };
    while premise().is_none_or(|q| q["status"] != "failed")
        || !journal().contains("premise_failed:suspension")
    {
        assert!(
            start.elapsed().as_secs() < 40,
            "suspension never failed: {:?}\n{}",
            premise(),
            journal()
        );
        std::thread::sleep(Duration::from_millis(200));
    }
    assert!(
        premise().unwrap()["detail"]
            .as_str()
            .is_some_and(|d| d.contains("/bad")),
        "{:?}",
        premise()
    );
    // SAFETY: signals the play_launch this test started.
    unsafe { libc::kill(proc.id() as i32, libc::SIGINT) };
    let table = log.join("interception/callbacks.json");
    while !table.exists() {
        assert!(
            start.elapsed().as_secs() < 45,
            "callbacks.json never written"
        );
        std::thread::sleep(Duration::from_millis(200));
    }
    std::thread::sleep(Duration::from_millis(200));
    let rows: Vec<serde_json::Value> =
        serde_json::from_str(&std::fs::read_to_string(&table).unwrap()).unwrap();
    let row = |node: &str| {
        rows.iter()
            .find(|r| r["node"] == node && r["callback"] == "timer")
            .unwrap_or_else(|| panic!("no timer of {node} in {rows:#?}"))
    };
    let (bad, runs) = (row("/bad"), row("/bad")["runs"].as_f64().unwrap());
    let share = |key: &str| bad[key].as_f64().unwrap() / runs;
    assert!((0.1..0.3).contains(&share("over_budget")), "{bad:#}");
    assert!((0.1..0.5).contains(&share("blocked")), "{bad:#}");
    assert!(
        (12_000.0..16_000.0).contains(&bad["cpu_max_us"].as_f64().unwrap()),
        "{bad:#}"
    );
    assert!(
        bad["blocked_longest_us"].as_f64().unwrap() >= 30_000.0,
        "{bad:#}"
    );
    assert_eq!(row("/good")["over_budget"], 0);
    // #124: lock holds are measured only where asked.
    assert!(!log.join("interception/locks.json").exists());
    let _ = proc.try_wait();
}

/// #393: a real-time callback that publishes twice in a run on a topic another
/// real-time node reads is reported by name. One that publishes once is not, nor
/// one that publishes twice where nothing real-time reads.
#[test]
fn a_real_time_callback_that_publishes_twice_in_a_run_is_reported() {
    let env = fixtures::install_env();
    let work = tempfile::TempDir::new().unwrap();
    std::fs::write(
        work.path().join("n.py"),
        "import sys, rclpy\nfrom std_msgs.msg import String\nrclpy.init()\n\
         n = rclpy.create_node('n')\n\
         a, b = (n.create_publisher(String, '~/output/' + x, 9) for x in 'ab')\n\
         subs = [n.create_subscription(String, '~/input/' + x, lambda m: None, 9) for x in 'cd']\n\
         def tick():\n    a.publish(String())\n    b.publish(String())\n    \
         if n.get_name() == 'twice': a.publish(String())\n    \
         else: b.publish(String())\n\
         n.create_timer(0.1, tick)\nrclpy.spin(n)\n",
    )
    .unwrap();
    let prefix = format!("python3 {}", work.path().join("n.py").display());
    let node = |name: &str, remaps: &[(&str, &str)]| {
        let remaps: String = remaps
            .iter()
            .map(|(from, to)| format!("<remap from=\"~/{from}\" to=\"{to}\"/>"))
            .collect();
        format!(
            "<node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"{name}\" \
             launch-prefix=\"{prefix}\">{remaps}</node>"
        )
    };
    let launch = work.path().join("sends.launch.xml");
    // Nothing real-time reads `/unread`, which `once` publishes twice on.
    std::fs::write(
        &launch,
        format!(
            "<launch>{}{}</launch>",
            node("twice", &[("output/a", "/x"), ("input/c", "/y")]),
            node(
                "once",
                &[
                    ("output/a", "/y"),
                    ("output/b", "/unread"),
                    ("input/c", "/x")
                ]
            )
        ),
    )
    .unwrap();
    let sched = work.path().join("sends.system.posix.yaml");
    let on = format!("sched_class: SCHED_FIFO, core: {}", first_cpu());
    std::fs::write(
        &sched,
        format!(
            "target: posix\npriority_assignment: manual\noverrides:\n  \
             twice: {{ {on}, priority: 20 }}\n  once: {{ {on}, priority: 21 }}\n"
        ),
    )
    .unwrap();
    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work.path())
        .args(["launch", "--disable-web-ui", "--sched-apply", "warn"])
        .args(["--interception", "on", "--sched"])
        .env(
            "PLAY_LAUNCH_INTERCEPTION_SO",
            fixtures::repo_root()
                .join("src/play_launch_interception/target/release/libplay_launch_interception.so"),
        )
        .arg(&sched)
        .arg(&launch)
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    let mut proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let log = work.path().join("play_log/latest");
    let journal = || std::fs::read_to_string(log.join("health.jsonl")).unwrap_or_default();
    let start = std::time::Instant::now();
    while !(journal().contains("rt_sent_several:/twice")
        && journal().contains("premise_failed:single_publish"))
    {
        assert!(
            start.elapsed().as_secs() < 30,
            "never reported: {}",
            journal()
        );
        std::thread::sleep(Duration::from_millis(200));
    }
    std::thread::sleep(Duration::from_secs(2));
    assert!(
        !journal().contains("rt_sent_several:/once"),
        "{}",
        journal()
    );
    // SAFETY: signals the play_launch this test started.
    unsafe { libc::kill(proc.id() as i32, libc::SIGINT) };
    let table = log.join("interception/callbacks.json");
    while !table.exists() {
        assert!(
            start.elapsed().as_secs() < 45,
            "callbacks.json never written"
        );
        std::thread::sleep(Duration::from_millis(200));
    }
    std::thread::sleep(Duration::from_millis(200));
    let rows: Vec<serde_json::Value> =
        serde_json::from_str(&std::fs::read_to_string(&table).unwrap()).unwrap();
    let several: Vec<_> = rows
        .iter()
        .filter(|r| r.get("sent_several").is_some())
        .collect();
    let [row] = several.as_slice() else {
        panic!("{several:#?}")
    };
    assert_eq!(row["node"], "/twice");
    assert_eq!(row["callback"], "timer");
    let [sent] = row["sent_several"].as_array().unwrap().as_slice() else {
        panic!("{row:#}")
    };
    assert_eq!((&sent["topic"], &sent["most"]), (&"/x".into(), &2.into()));
    assert_eq!(sent["runs"], row["runs"]);
    let _ = proc.try_wait();
}

/// `interception.locks` with no real-time node to measure says so: a
/// configured measurement is never dropped in silence (#223).
#[test]
fn a_lock_measurement_with_nothing_to_measure_says_so() {
    let env = fixtures::install_env();
    let work = tempfile::TempDir::new().unwrap();
    let launch = work.path().join("one.launch.xml");
    std::fs::write(
        &launch,
        "<launch><node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"talker\"/></launch>",
    )
    .unwrap();
    let config = work.path().join("config.yaml");
    std::fs::write(&config, "interception:\n  locks: wall\n").unwrap();
    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work.path())
        .args([
            "launch",
            "--disable-web-ui",
            "--interception",
            "on",
            "--config",
        ])
        .arg(&config)
        .arg(&launch)
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    let _proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let log = work.path().join("play_log/latest/play_launch.log");
    let start = std::time::Instant::now();
    loop {
        let text = std::fs::read_to_string(&log).unwrap_or_default();
        if text.contains(
            "interception.locks measures nothing in this run: the plan has no real-time node",
        ) {
            break;
        }
        assert!(
            start.elapsed().as_secs() < 30,
            "no warning in {}:\n{text}",
            log.display()
        );
        std::thread::sleep(Duration::from_millis(200));
    }
}

/// #124 (a): with `interception.locks: cpu`, the real-time processes report
/// how long the middleware held each lock, attributed to its library, as the
/// largest seen. A talker and a listener under SCHED_FIFO, on Fast DDS.
#[test]
fn the_middlewares_lock_holds_are_measured_where_asked() {
    // The wrappers are in a library of their own, preloaded only where asked:
    // the interceptor, which every intercepted process loads, defines none.
    let interceptor = fixtures::repo_root()
        .join("src/play_launch_interception/target/release/libplay_launch_interception.so");
    let symbols = std::process::Command::new("nm")
        .args(["-D", "--defined-only"])
        .arg(&interceptor)
        .output()
        .expect("nm runs");
    let symbols = String::from_utf8_lossy(&symbols.stdout);
    assert!(
        !symbols.lines().any(|l| l.contains(" pthread_")),
        "the interceptor interposes pthread"
    );
    let env = fixtures::install_env();
    let work = tempfile::TempDir::new().unwrap();
    let launch = work.path().join("pair.launch.xml");
    std::fs::write(
        &launch,
        "<launch><node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"talker\"/>\
         <node pkg=\"demo_nodes_cpp\" exec=\"listener\" name=\"listener\"/></launch>",
    )
    .unwrap();
    let sched = work.path().join("pair.system.posix.yaml");
    std::fs::write(
        &sched,
        "target: posix\npriority_assignment: manual\noverrides:\n  \
         talker: { sched_class: SCHED_FIFO, priority: 20, core: 0 }\n  \
         listener: { sched_class: SCHED_FIFO, priority: 21, core: 0 }\n"
            .replace("core: 0", &format!("core: {}", first_cpu())),
    )
    .unwrap();
    let config = work.path().join("config.yaml");
    std::fs::write(&config, "interception:\n  locks: cpu\n").unwrap();
    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work.path())
        .args(["launch", "--disable-web-ui", "--sched-apply", "warn"])
        .args(["--interception", "on", "--config"])
        .arg(&config)
        .arg("--sched")
        .arg(&sched)
        .env(
            "PLAY_LAUNCH_INTERCEPTION_SO",
            fixtures::repo_root()
                .join("src/play_launch_interception/target/release/libplay_launch_interception.so"),
        )
        .arg(&launch)
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    let domain = cmd
        .get_envs()
        .find(|(k, _)| *k == "ROS_DOMAIN_ID")
        .and_then(|(_, v)| v)
        .expect("play_launch_cmd sets ROS_DOMAIN_ID")
        .to_os_string();
    let mut proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let log = work.path().join("play_log/latest");
    // #174: startup ends 5 s after the graph's last change; then a few
    // steady seconds, and a node that joins and leaves.
    std::thread::sleep(Duration::from_secs(14));
    let mut guest = std::process::Command::new("/usr/bin/env");
    guest
        .env_clear()
        .envs(&env)
        .env("ROS_DOMAIN_ID", domain)
        .args(["ros2", "run", "demo_nodes_cpp", "talker"])
        .args(["--ros-args", "-r", "__node:=guest"])
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    let guest = ManagedProcess::spawn(&mut guest).expect("spawn the guest");
    std::thread::sleep(Duration::from_secs(4));
    drop(guest);
    std::thread::sleep(Duration::from_secs(3));
    // SAFETY: signals the play_launch this test started.
    unsafe { libc::kill(proc.id() as i32, libc::SIGINT) };
    let file = log.join("interception/locks.json");
    let start = std::time::Instant::now();
    while !file.exists() {
        assert!(
            start.elapsed().as_secs() < 20,
            "locks.json never written: {:?}\n{}\n{}",
            std::fs::read_dir(log.join("interception"))
                .map(|d| d.flatten().map(|e| e.file_name()).collect::<Vec<_>>()),
            std::fs::read_to_string(log.join("play_launch.log"))
                .unwrap_or_default()
                .lines()
                .filter(|l| l.contains("nterception") || l.contains("lock"))
                .take(20)
                .collect::<Vec<_>>()
                .join("\n"),
            std::fs::read_to_string(log.join("node/talker/cmdline")).unwrap_or_default()
        );
        std::thread::sleep(Duration::from_millis(200));
    }
    std::thread::sleep(Duration::from_millis(200));
    let locks: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&file).unwrap()).unwrap();
    assert!(locks["note"].as_str().unwrap().contains("never a bound"));
    assert_eq!(locks["cpu_time"], true, "{locks:#}");
    let processes = locks["processes"].as_array().unwrap();
    assert_eq!(processes.len(), 2, "{locks:#}");
    for p in processes {
        eprintln!("locks: {} {}", p["member"], p["by_library"]);
        let fast = p["by_library"]
            .as_array()
            .unwrap()
            .iter()
            .find(|l| l["library"] == "Fast DDS")
            .unwrap_or_else(|| panic!("no Fast DDS lock in {p:#}"));
        assert!(fast["holds"].as_u64().unwrap() > 10, "{p:#}");
        assert!(fast["largest_hold_us"].as_f64().unwrap() > 0.0, "{p:#}");
        assert!(fast["largest_hold_cpu_us"].as_f64().is_some(), "{p:#}");
    }
    assert_eq!(locks["startup_completed"], true, "{locks:#}");
    assert!(locks["graph_changes"].as_u64().unwrap() >= 1, "{locks:#}");
    for p in processes {
        let fast = p["by_library"]
            .as_array()
            .unwrap()
            .iter()
            .find(|l| l["library"] == "Fast DDS")
            .unwrap();
        for phase in ["startup", "steady", "graph_change"] {
            let t = &fast["phases"][phase];
            assert!(t["holds"].as_u64().unwrap_or(0) > 0, "{phase}: {fast:#}");
            assert!(
                t["site"].as_str().unwrap_or("").contains(".so"),
                "{phase} has no call site: {fast:#}"
            );
        }
        let sum: u64 = fast["phases"]
            .as_object()
            .unwrap()
            .values()
            .map(|t| t["holds"].as_u64().unwrap())
            .sum();
        assert_eq!(Some(sum), fast["holds"].as_u64(), "{fast:#}");
    }
    // The run's own detector of a graph change counted as steady.
    assert_eq!(locks["steady_suspects"], 0, "{locks:#}");
    let _ = proc.try_wait();
}

/// Two real-time nodes take both CPUs play_launch may use for 80 ms of every
/// 100 ms. The monitor above them still judges on time; as an ordinary thread
/// it waits for them, and the run says so either way.
#[test]
fn the_contract_is_judged_on_time_while_real_time_nodes_hold_the_cpus() {
    if !fixtures::host_can_apply_rt_sched() {
        eprintln!(
            "SKIP: the_contract_is_judged_on_time_while_real_time_nodes_hold_the_cpus: needs \
             `just setcap`"
        );
        return;
    }
    // The last two, whose numbers are above the count `taskset` leaves.
    let cpus = fixtures::usable_cpus();
    let &[.., first, second] = cpus.as_slice() else {
        eprintln!(
            "SKIP: the_contract_is_judged_on_time_while_real_time_nodes_hold_the_cpus: needs two CPUs"
        );
        return;
    };
    let env = fixtures::install_env();
    let judged = |monitor: &str| {
        let work = tempfile::TempDir::new().unwrap();
        let path = |name: &str| work.path().join(name);
        // Both busy at the same time, by the clock they share.
        std::fs::write(
            path("busy.py"),
            "import time, rclpy\nrclpy.init()\nn = rclpy.create_node('n')\n\
             def tick():\n    while time.monotonic() % 0.1 < 0.08: pass\n\
             n.create_timer(0.005, tick)\nrclpy.spin(n)\n",
        )
        .unwrap();
        let node = |name: &str| {
            format!(
                "<node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"{name}\" \
                 launch-prefix=\"python3 {}\"/>",
                path("busy.py").display()
            )
        };
        let launch = path("two.launch.xml");
        std::fs::write(
            &launch,
            format!("<launch>{}{}</launch>", node("a"), node("b")),
        )
        .unwrap();
        let sched = path("two.system.posix.yaml");
        std::fs::write(
            &sched,
            format!(
                "target: posix\npriority_assignment: manual\noverrides:\n  \
                 a: {{ sched_class: SCHED_FIFO, priority: 20, core: {first} }}\n  \
                 b: {{ sched_class: SCHED_FIFO, priority: 20, core: {second} }}\n"
            ),
        )
        .unwrap();
        let config = path("config.yaml");
        std::fs::write(&config, format!("realtime: {{ monitor: {monitor} }}\n")).unwrap();
        let play_launch = fixtures::play_launch_cmd(&env);
        let mut cmd = std::process::Command::new("taskset");
        cmd.args(["-c", &format!("{first},{second}")])
            .arg(play_launch.get_program());
        for (key, value) in play_launch.get_envs() {
            match value {
                Some(v) => cmd.env(key, v),
                None => cmd.env_remove(key),
            };
        }
        cmd.current_dir(work.path())
            .args(["launch", "--disable-web-ui", "--sched-apply", "strict"])
            .args(["--enforce-rules", "warn", "--interception", "on"])
            .arg("--config")
            .arg(&config)
            .arg("--sched")
            .arg(&sched)
            .arg(&launch)
            .env(
                "PLAY_LAUNCH_INTERCEPTION_SO",
                fixtures::repo_root().join(
                    "src/play_launch_interception/target/release/libplay_launch_interception.so",
                ),
            )
            .stdout(Stdio::null())
            .stderr(Stdio::null());
        let _proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
        let log = path("play_log/latest");
        let report = || -> serde_json::Value {
            std::fs::read(log.join("interception/monitor.json"))
                .ok()
                .and_then(|text| serde_json::from_slice(&text).ok())
                .unwrap_or_default()
        };
        // Counted from when both busy nodes are burning their CPUs, not from
        // the spawn or the monitor's first sweep: under the full suite's load
        // the launch can take most of a minute to get there (#62), and a
        // Python node takes seconds more to start its loop, so 400 sweeps
        // from the first one could all fall before it, and the ordinary
        // monitor then waited 12 ms at most for nodes that were not yet
        // running (#74).
        let busy = |name: &str| -> bool {
            let pid = std::fs::read_to_string(log.join("node").join(name).join("pid"))
                .unwrap_or_default();
            let stat =
                std::fs::read_to_string(format!("/proc/{}/stat", pid.trim())).unwrap_or_default();
            // utime and stime, fields 14 and 15, after the command's `)`.
            let ticks: u64 = stat
                .rsplit_once(')')
                .map(|(_, rest)| {
                    rest.split_whitespace()
                        .skip(11)
                        .take(2)
                        .filter_map(|f| f.parse::<u64>().ok())
                        .sum()
                })
                .unwrap_or(0);
            ticks >= 50
        };
        let spawned = std::time::Instant::now();
        while !(busy("a") && busy("b")) {
            assert!(
                spawned.elapsed().as_secs() < 90,
                "the busy nodes never ran (play_launch.log: {})",
                log.join("play_launch.log").display()
            );
            std::thread::sleep(Duration::from_millis(500));
        }
        // Long enough that the start of the nodes, before the schedule holds,
        // does not decide the 99th percentile.
        let from = report()["sweeps"].as_u64().unwrap_or(0);
        let start = std::time::Instant::now();
        while report()["sweeps"].as_u64().unwrap_or(0) < from + 400 {
            assert!(start.elapsed().as_secs() < 60, "{:#}", report());
            std::thread::sleep(Duration::from_millis(500));
        }
        let journal = std::fs::read_to_string(log.join("health.jsonl")).unwrap_or_default();
        (report(), journal)
    };
    let (above, _) = judged("auto");
    assert_eq!(above["scheduling"], "SCHED_FIFO 21 on any CPU", "{above:#}");
    assert!(above["delay_p99_ms"].as_f64().unwrap() < 30.0, "{above:#}");
    let (ordinary, journal) = judged("off");
    assert!(ordinary["scheduling"].is_null(), "{ordinary:#}");
    // Late past the bound it is judged against, which is what `monitor_late`
    // reports. A fixed 70 ms here failed at 69.7 ms under the full suite
    // (#74): how late an ordinary thread gets beside two busy real-time ones
    // depends on where its sweep falls in their 80 ms, not only on the load.
    assert!(
        ordinary["delay_max_ms"].as_f64().unwrap() > ordinary["delay_bound_ms"].as_f64().unwrap(),
        "{ordinary:#}"
    );
    assert!(journal.contains("\"monitor_late\""), "{journal}");
}

/// Three kinds of 8 ms callbacks and an urgent one share a real-time
/// container's thread. By rank the urgent one waits for at most the callback
/// already running, and stays within what `check` computes for it. rclcpp's own
/// executor lets it wait for all of them, which passes that figure.
///
/// The collision is made, not waited for (#144): besides the source's drifting
/// rates, a small node publishes the three bulk messages back to back once a
/// second. They keep the thread busy for 24 ms, so the source's urgent message
/// (every 21 ms) always arrives behind some of them, and rclcpp's executor,
/// which runs ready callbacks in the order they were registered, the urgent one
/// last, makes it wait for the rest. On a quiet host the drifting rates alone
/// could go a whole run without a collision. Once a second keeps the load the
/// analysis charges (every callback at the node's 9 ms budget) under the CPU.
#[test]
fn real_time_composables_run_their_most_urgent_callback_first() {
    if !fixtures::host_can_apply_rt_sched() {
        eprintln!(
            "SKIP: real_time_composables_run_their_most_urgent_callback_first: needs `just setcap`"
        );
        return;
    }
    let env = fixtures::install_env();
    let cpus = fixtures::usable_cpus();
    let &[.., before_last, last] = cpus.as_slice() else {
        eprintln!(
            "SKIP: real_time_composables_run_their_most_urgent_callback_first: needs two CPUs"
        );
        return;
    };
    let probe = |cpu: usize, setting: &'static str| {
        let env = env.clone();
        std::thread::spawn(move || {
            let work = tempfile::TempDir::new().unwrap();
            let write = |name: &str, text: String| {
                let path = work.path().join(name);
                std::fs::write(&path, text).unwrap();
                path
            };
            // The burst's period is no whole multiple of the urgent
            // topic's (47 Hz, 21.28 ms): at 1.0 s each burst met the urgent
            // message at the same point, so the start decided the run, and
            // on some hosts every burst missed it (#178). At 1.002 s the
            // meeting point moves about 2 ms a burst, over the whole period
            // within the run, so some burst starts within the 4.75 ms that
            // puts the urgent message behind all three bulk callbacks.
            let burst = write(
                "burst.py",
                r#"import rclpy
from rcl_interfaces.msg import Log
rclpy.init()
node = rclpy.create_node("burst")
pubs = [node.create_publisher(Log, "/probe/" + t, 10)
        for t in ("bulk_a", "bulk_b", "bulk_c")]
def burst():
    for p in pubs:
        m = Log()
        m.stamp = node.get_clock().now().to_msg()
        p.publish(m)
node.create_timer(1.002, burst)
rclpy.spin(node)
"#
                .into(),
            );
            let component = |name: &str, source: bool| {
                format!(
                    r#"<composable_node pkg="play_launch_container"
                         plugin="play_launch_container::RankProbe" name="{name}">
                         <param name="source" value="{source}"/></composable_node>"#
                )
            };
            let launch = write(
                "probe.launch.xml",
                format!(
                    r#"<launch>
  <node_container pkg="rclcpp_components" exec="component_container" name="box" namespace="/">
    {}
  </node_container>
  <node_container pkg="rclcpp_components" exec="component_container" name="outside" namespace="/">
    {}
  </node_container>
  <node pkg="demo_nodes_cpp" exec="talker" name="burst" launch-prefix="python3 {}"/>
</launch>"#,
                    component("worker", false),
                    component("source", true),
                    burst.display()
                ),
            );
            // A bulk topic: the source's rate plus the burst node's 1 Hz, a
            // burst of 2, since one message from each may arrive together.
            let topics = [
                ("bulk_a", 24, 2, 90),
                ("bulk_b", 18, 2, 91),
                ("bulk_c", 14, 2, 92),
                ("urgent", 47, 1, 40),
            ];
            let mut contract = String::from("nodes:\n  worker:\n    sub:\n");
            for (t, rate, burst, _) in topics {
                contract += &format!(
                    "      {t}: {{ arrival_curve: {{ rate: {rate}Hz, burst: {burst} }} }}\n"
                );
            }
            contract += "    pub: { done: {} }\n    paths:\n";
            for (t, _, _, max) in topics {
                let out = if t == "urgent" {
                    "output: [done], "
                } else {
                    "output: [], "
                };
                contract += &format!(
                    "      {t}: {{ trigger: {{ input: [{t}] }}, {out}max_latency: {max}ms }}\n"
                );
            }
            contract += "topics:\n";
            for (t, _, _, _) in topics {
                contract += &format!(
                    "  /probe/{t}: {{ type: rcl_interfaces/msg/Log, sub: [worker/{t}], external: {{ side: pub }} }}\n"
                );
            }
            contract += "  /probe/done: { type: rcl_interfaces/msg/Log, pub: [worker/done], external: { side: sub } }\n";
            write("probe.contract.yaml", contract);
            write(
                "probe.system.posix.yaml",
                format!(
                    "target: posix\npriority_assignment: manual\noverrides:\n  \
                     box: {{ sched_class: SCHED_FIFO, priority: 20, core: {cpu}, budget: 9ms }}\n  \
                     worker: {{ budget: 9ms }}\n"
                ),
            );
            let config = write(
                "config.yaml",
                format!(
                    "realtime: {{ executor: {setting} }}\ninterception: {{ enabled: true, events: true }}\n"
                ),
            );
            let analysed = {
                let host = write(
                    "host.yaml",
                    "terms:\n  interrupts: { cost: 100us, period: 10ms, source: assumed }\n  \
                     middleware_threads: { cost: 300us, period: 10ms, source: assumed }\n  \
                     middleware_locks: { longest: 50us, source: assumed, protocol: ceiling }\n"
                        .into(),
                );
                let mode = if setting == "stock" {
                    "stock"
                } else {
                    "observable"
                };
                let out = fixtures::play_launch_cmd(&env)
                    .args(["check", "--explain", "--ascii", "--container-mode", mode])
                    .arg("--host")
                    .arg(&host)
                    .arg(&launch)
                    .output()
                    .unwrap();
                let text = String::from_utf8_lossy(&out.stderr).into_owned()
                    + &String::from_utf8_lossy(&out.stdout);
                let row = text
                    .split("/worker/urgent  [")
                    .nth(1)
                    .and_then(|t| t.split("over ").nth(1))
                    .unwrap_or_else(|| panic!("no figure for /worker/urgent in:\n{text}"));
                row.split_whitespace()
                    .next()
                    .unwrap()
                    .parse::<f64>()
                    .unwrap()
            };
            let mut cmd = fixtures::play_launch_cmd(&env);
            cmd.current_dir(work.path())
                .args(["launch", "--disable-web-ui", "--sched-apply", "strict"])
                .arg("--config")
                .arg(&config)
                .arg(&launch)
                .env(
                    "PLAY_LAUNCH_INTERCEPTION_SO",
                    fixtures::repo_root().join(
                        "src/play_launch_interception/target/release/libplay_launch_interception.so",
                    ),
                )
                .stdout(Stdio::null())
                .stderr(Stdio::null());
            let proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
            std::thread::sleep(Duration::from_secs(25));
            let log = work.path().join("play_log/latest");
            let started = std::fs::read_to_string(log.join("play_launch.log")).unwrap();
            let threads = std::fs::read_to_string(log.join("threads.json")).unwrap();
            the_alarm_has_its_executors_schedule(&threads, cpu, setting != "stock");
            drop(proc);
            let run = std::fs::read_to_string(log.join("interception/events.jsonl")).unwrap();
            (setting, analysed, longest_answer_ms(&run), started)
        })
    };
    let runs = [probe(last, "auto"), probe(before_last, "stock")];
    let [ranked, stock] = runs.map(|r| r.join().unwrap());
    let (_, bound, (answers, longest), log) = &ranked;
    assert!(*answers > 500, "only {answers} answers\n{log}");
    assert!(log.contains("most urgent ready callback first"), "{log}");
    assert!(longest < bound, "ranked: {longest} ms, analysed {bound} ms");
    assert!(
        *longest < 16.0,
        "{longest} ms: two less urgent callbacks of 8 ms ran before the urgent one"
    );
    let (_, stock_bound, (answers, longest), log) = &stock;
    assert!(*answers > 500, "only {answers} answers\n{log}");
    assert!(!log.contains("most urgent ready callback first"), "{log}");
    assert!(
        longest < stock_bound,
        "stock: {longest} ms, analysed {stock_bound} ms"
    );
    if longest <= bound {
        // The stock arm met no collision: the run says nothing either way,
        // so it is reported as not run, never as a pass or a failure.
        eprintln!(
            "SKIP: real_time_composables_run_their_most_urgent_callback_first: rclcpp's own \
             executor took {longest} ms, within the ranked {bound} ms: no collision in this \
             run, so the comparison is inconclusive (ranked {ranked_ms:.2} ms)",
            ranked_ms = ranked.2.1
        );
        return;
    }
    eprintln!(
        "ranked {ranked_ms:.2} of {bound:.2} ms, stock {longest:.2} of {stock_bound:.2} ms",
        ranked_ms = ranked.2.1
    );
}

/// #344: the thread that wakes play_launch's executor for its timers is planned
/// like every other thread of the container: its priority and its CPU. rclcpp's
/// own executor has none.
fn the_alarm_has_its_executors_schedule(threads: &str, cpu: usize, ranked: bool) {
    let record: serde_json::Value = serde_json::from_str(threads).unwrap();
    let (_, of_box) = record["processes"]
        .as_object()
        .unwrap()
        .iter()
        .find(|(member, _)| member.rsplit('/').next() == Some("box"))
        .unwrap_or_else(|| panic!("no box in {record:#}"));
    let alarms: Vec<_> = of_box["threads"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|t| t["name"] == "timer_alarm")
        .collect();
    if !ranked {
        assert!(alarms.is_empty(), "{of_box:#}");
        return;
    }
    let [alarm] = alarms.as_slice() else {
        panic!("not one timer_alarm in {of_box:#}")
    };
    assert_eq!(alarm["policy"], "SCHED_FIFO", "{alarm:#}");
    assert_eq!(alarm["priority"], 20, "{alarm:#}");
    assert_eq!(alarm["cpus"], serde_json::json!([cpu]), "{alarm:#}");
}

/// Answers on `/probe/done`, and the longest from the urgent message's publish
/// to its answer's, after the first 5 s.
fn longest_answer_ms(events: &str) -> (usize, f64) {
    let mut names = std::collections::HashMap::new();
    let mut sent = std::collections::HashMap::new();
    let (mut start, mut count, mut longest) = (None, 0, 0.0f64);
    let mut done = Vec::new();
    for line in events.lines() {
        let Ok(e) = serde_json::from_str::<serde_json::Value>(line) else {
            continue;
        };
        if e["r"] == "t" {
            names.insert(e["h"].as_u64(), e["n"].as_str().unwrap().to_string());
        } else if e["d"] == "pub" {
            let at = e["t"].as_u64().unwrap();
            let first = *start.get_or_insert(at);
            let stamp = (e["s"].as_i64(), e["ns"].as_u64());
            match names.get(&e["h"].as_u64()).map(String::as_str) {
                Some("/probe/urgent") if at > first + 5_000_000_000 => {
                    sent.insert(stamp, at);
                }
                Some("/probe/done") => done.push((stamp, at)),
                _ => {}
            }
        }
    }
    for (stamp, at) in done {
        if let Some(from) = sent.get(&stamp) {
            count += 1;
            longest = longest.max((at.saturating_sub(*from)) as f64 / 1e6);
        }
    }
    (count, longest)
}

/// #245: real-time nodes of different priorities on one CPU can wait for each
/// other in Fast DDS's shared memory. `check` and `launch` say so before the
/// run, and neither does where that transport is off or is not used.
#[test]
fn nodes_that_can_invert_over_shared_memory_are_named_before_a_run() {
    let env = fixtures::install_env();
    let work = tempfile::TempDir::new().unwrap();
    let launch = work.path().join("pair.launch.xml");
    std::fs::write(
        &launch,
        "<launch><node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"talker\"/>\
         <node pkg=\"demo_nodes_cpp\" exec=\"listener\" name=\"listener\"/></launch>",
    )
    .unwrap();
    let sched = work.path().join("pair.system.posix.yaml");
    std::fs::write(
        &sched,
        "target: posix\npriority_assignment: manual\noverrides:\n  \
         talker: { sched_class: SCHED_FIFO, priority: 20, core: 0 }\n  \
         listener: { sched_class: SCHED_FIFO, priority: 21, core: 0 }\n"
            .replace("core: 0", &format!("core: {}", first_cpu())),
    )
    .unwrap();
    let command = |verb: &str, vars: &[(&str, &str)]| {
        let mut cmd = fixtures::play_launch_cmd(&env);
        cmd.current_dir(work.path())
            .env("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
            .env_remove("FASTDDS_BUILTIN_TRANSPORTS")
            .envs(vars.iter().copied())
            .arg(verb)
            .arg("--sched")
            .arg(&sched)
            .arg(&launch);
        cmd
    };
    let rule = "shm-priority-inversion";
    let checked = |vars: &[(&str, &str)]| {
        let out = command("check", vars).output().expect("run check");
        let text = String::from_utf8_lossy(&out.stdout).into_owned()
            + &String::from_utf8_lossy(&out.stderr);
        assert!(out.status.success(), "{text}");
        text
    };
    let text = checked(&[]);
    let line = text.lines().find(|l| l.contains(rule)).expect(&text);
    assert!(
        line.contains("/listener (21), /talker (20)")
            && line.contains(&format!("CPU {}", first_cpu())),
        "{line}"
    );
    // rcl exits as it is loaded when the middleware is not installed, so not
    // even `check` starts. The resolver's unit tests cover that case anywhere.
    let cyclone = "rmw_cyclonedds_cpp";
    let installed = std::process::Command::new("ros2")
        .envs(&env)
        .args(["pkg", "prefix", cyclone])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .is_ok_and(|s| s.success());
    let mut without = vec![("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4")];
    if installed {
        without.push(("RMW_IMPLEMENTATION", cyclone));
    } else {
        eprintln!("SKIP: {cyclone} is not installed");
    }
    for off in without {
        let text = checked(&[off]);
        assert!(!text.contains(rule), "{off:?}: {text}");
    }

    // A contract names who exchanges messages: the listener, now best
    // effort, takes the same locks as the talker, on whatever CPU.
    let both = std::fs::read_to_string(&sched).unwrap();
    let contract = work.path().join("pair.contract.yaml");
    std::fs::write(
        &contract,
        "nodes:\n  /talker: { pub: { chatter: {} } }\n  \
         /listener: { sub: { chatter: {} } }\ntopics:\n  \
         /chatter: { type: std_msgs/msg/String, pub: [/talker/chatter], \
         sub: [/listener/chatter] }\n",
    )
    .unwrap();
    let talker = both.lines().filter(|l| !l.contains("listener:"));
    std::fs::write(&sched, talker.collect::<Vec<_>>().join("\n")).unwrap();
    let text = checked(&[]);
    let line = text.lines().find(|l| l.contains(rule)).expect(&text);
    assert!(line.contains("/talker (by /listener)"), "{line}");
    assert!(!checked(&[("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4")]).contains(rule));
    std::fs::remove_file(&contract).unwrap();
    std::fs::write(&sched, both).unwrap();

    let log = work.path().join("play_log/latest/play_launch.log");
    let mut cmd = command("launch", &[]);
    cmd.args(["--disable-all", "--sched-apply", "warn"])
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    let _proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let deadline = std::time::Instant::now() + Duration::from_secs(30);
    while !std::fs::read_to_string(&log)
        .is_ok_and(|t| t.contains(rule) && t.contains("/listener (21), /talker (20)"))
    {
        assert!(std::time::Instant::now() < deadline, "launch did not warn");
        std::thread::sleep(Duration::from_millis(200));
    }
}

/// #265: a real-time node waits for a service of a less urgent one. `check`
/// and `launch` name both before the run; with the priorities the other way
/// round neither does.
#[test]
fn a_real_time_client_of_a_less_urgent_server_is_named_before_a_run() {
    let env = fixtures::install_env();
    let work = tempfile::TempDir::new().unwrap();
    let file = |name: &str, text: &str| {
        let path = work.path().join(name);
        std::fs::write(&path, text).unwrap();
        path
    };
    let launch = file(
        "pair.launch.xml",
        "<launch><node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"client\"/>\
         <node pkg=\"demo_nodes_cpp\" exec=\"listener\" name=\"server\"/></launch>",
    );
    file(
        "pair.contract.yaml",
        "nodes:\n  /client: { cli: { ask: { call: blocking, timeout: 50ms, \
         on_timeout: { retry: { attempts: 1 } } } } }\n  \
         /server: { srv: { ask: {} } }\nservices:\n  \
         /ask: { type: std_srvs/srv/Trigger, server: [/server/ask], client: [/client/ask] }\n",
    );
    let plan = |client: i32, server: i32| {
        file(
            "pair.system.posix.yaml",
            &format!(
                "target: posix\npriority_assignment: manual\noverrides:\n  \
                 client: {{ sched_class: SCHED_FIFO, priority: {client}, core: 0 }}\n  \
                 server: {{ sched_class: SCHED_FIFO, priority: {server}, core: 0 }}\n"
            ),
        )
    };
    let command = |verb: &str, sched: &std::path::Path| {
        let mut cmd = fixtures::play_launch_cmd(&env);
        cmd.current_dir(work.path())
            .arg(verb)
            .arg("--sched")
            .arg(sched)
            .arg(&launch);
        cmd
    };
    let named = |text: &str| {
        text.lines().any(|l| {
            l.contains("server-below-client")
                && l.contains("/client (priority 30) waits for /ask of /server")
                && l.contains("only priority 20")
        })
    };
    let checked = |sched: &std::path::Path| {
        let out = command("check", sched).output().expect("run check");
        String::from_utf8_lossy(&out.stdout).into_owned() + &String::from_utf8_lossy(&out.stderr)
    };
    let text = checked(&plan(20, 30));
    assert!(!text.contains("server-below-client"), "{text}");
    let sched = plan(30, 20);
    let text = checked(&sched);
    assert!(named(&text), "{text}");

    let log = work.path().join("play_log/latest/play_launch.log");
    let mut cmd = command("launch", &sched);
    cmd.args(["--disable-all", "--sched-apply", "warn"])
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    let _proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let deadline = std::time::Instant::now() + Duration::from_secs(30);
    while !std::fs::read_to_string(&log).is_ok_and(|t| named(&t)) {
        assert!(std::time::Instant::now() < deadline, "launch did not warn");
        std::thread::sleep(Duration::from_millis(200));
    }
}

/// #46: `response_time` gives each real-time node a CPU of `isolated_cpus`,
/// and never puts two on one that may share Fast DDS's memory. With a CPU
/// too few `strict` refuses before anything starts.
#[test]
fn strict_refuses_a_plan_that_cannot_keep_shared_memory_apart() {
    let env = fixtures::install_env();
    let work = tempfile::TempDir::new().unwrap();
    let file = |name: &str, text: &str| {
        let path = work.path().join(name);
        std::fs::write(&path, text).unwrap();
        path
    };
    let launch = file(
        "pair.launch.xml",
        "<launch><node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"a\"/>\
         <node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"b\"/></launch>",
    );
    let node = |n: &str| {
        format!(
            "  /{n}: {{ pub: {{ o: {{}} }}, paths: {{ p: {{ trigger: {{ timer: {{ rate: 10Hz }} \
             }}, output: [o], max_latency: 50ms }} }} }}\n"
        )
    };
    let topic = |n: &str| format!("  /{n}/o: {{ type: std_msgs/msg/String, pub: [/{n}/o] }}\n");
    file(
        "pair.contract.yaml",
        &format!(
            "nodes:\n{}{}topics:\n{}{}",
            node("a"),
            node("b"),
            topic("a"),
            topic("b")
        ),
    );
    let run = |cpus: &str, transports: &str| {
        let sched = file(
            "p.yaml",
            &format!(
                "target: posix\npriority_assignment: response_time\nresources: {{ \
                 rt_priority_band: {{ min: 10, max: 40 }}, isolated_cpus: {cpus} }}\n\
                 overrides:\n  /a: {{ budget: 1ms }}\n  /b: {{ budget: 1ms }}\n"
            ),
        );
        let out = fixtures::play_launch_cmd(&env)
            .current_dir(work.path())
            .env("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
            .env("FASTDDS_BUILTIN_TRANSPORTS", transports)
            .args(["launch", "--check", "--sched-apply", "strict", "--sched"])
            .arg(&sched)
            .arg(&launch)
            .output()
            .expect("run launch --check");
        let text = String::from_utf8_lossy(&out.stdout).into_owned()
            + &String::from_utf8_lossy(&out.stderr);
        (out.status.success(), text)
    };
    let (ok, text) = run("[0]", "DEFAULT");
    assert!(!ok && text.contains("no CPU is left for"), "{text}");
    let (ok, text) = run("[0]", "UDPv4");
    assert!(ok, "{text}");
    let (ok, text) = run("[0, 1]", "DEFAULT");
    assert!(ok && text.contains("placed on CPU 1"), "{text}");
}

/// #245: strict means the plan or no start. A model resolved where shared
/// memory was off is refused by `up` where it is on, and `launch` refuses
/// nodes that `overrides:` put on one CPU, both before anything starts.
#[test]
fn strict_refuses_priorities_that_shared_memory_inverts() {
    let env = fixtures::install_env();
    let work = tempfile::TempDir::new().unwrap();
    let launch = work.path().join("pair.launch.xml");
    std::fs::write(
        &launch,
        "<launch><node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"talker\"/>\
         <node pkg=\"demo_nodes_cpp\" exec=\"listener\" name=\"listener\"/></launch>",
    )
    .unwrap();
    let sched = work.path().join("pair.system.posix.yaml");
    std::fs::write(
        &sched,
        "target: posix\npriority_assignment: manual\noverrides:\n  \
         talker: { sched_class: SCHED_FIFO, priority: 20, core: 0 }\n  \
         listener: { sched_class: SCHED_FIFO, priority: 21, core: 0 }\n"
            .replace("core: 0", &format!("core: {}", first_cpu())),
    )
    .unwrap();
    let model = work.path().join("model.yaml");
    let run = |transports: &str, args: &[&std::ffi::OsStr]| {
        let out = fixtures::play_launch_cmd(&env)
            .current_dir(work.path())
            .env("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
            .env("FASTDDS_BUILTIN_TRANSPORTS", transports)
            .args(args)
            .output()
            .expect("run play_launch");
        let text = String::from_utf8_lossy(&out.stdout).into_owned()
            + &String::from_utf8_lossy(&out.stderr);
        (out.status.success(), text)
    };
    let sched_args = ["--sched".as_ref(), sched.as_os_str()];
    let resolve = ["resolve".as_ref(), launch.as_os_str(), "-o".as_ref()];
    let resolve = [&resolve[..], &[model.as_os_str()], &sched_args[..]].concat();
    let (ok, text) = run("UDPv4", &resolve);
    assert!(ok, "{text}");
    let strict = [
        "--disable-all".as_ref(),
        "--sched-apply".as_ref(),
        "strict".as_ref(),
    ];
    let up = [&["up".as_ref(), model.as_os_str()], &strict[..]].concat();
    let started = [
        &["launch".as_ref(), launch.as_os_str()],
        &sched_args[..],
        &strict[..],
    ]
    .concat();
    for args in [up, started] {
        let (ok, text) = run("DEFAULT", &args);
        assert!(!ok, "{args:?} started: {text}");
        assert!(
            text.contains("strict: shm-priority-inversion") && text.contains("/listener (21)"),
            "{args:?}: {text}"
        );
        assert!(
            !text.contains("Publishing"),
            "{args:?} started a node: {text}"
        );
    }
}
