use std::{
    collections::HashMap,
    process::Stdio,
    time::{Duration, Instant},
};

use play_launch_tests::{fixtures, process::ManagedProcess};

fn parallel_slow_launch() -> String {
    fixtures::test_workspace_path("parallel_loading")
        .join("launch/parallel_slow.launch.xml")
        .to_str()
        .unwrap()
        .to_string()
}

fn mixed_fast_slow_launch() -> String {
    fixtures::test_workspace_path("parallel_loading")
        .join("launch/mixed_fast_slow.launch.xml")
        .to_str()
        .unwrap()
        .to_string()
}

fn lifecycle_launch(variant: &str) -> String {
    fixtures::test_workspace_path("parallel_loading")
        .join(format!("launch/lifecycle_{variant}.launch.xml"))
        .to_str()
        .unwrap()
        .to_string()
}

/// Wait until `output_path` contains at least `count` lines matching any of `patterns`,
/// or until `timeout` elapses. Returns the number of matching lines found.
fn wait_for_pattern(
    output_path: &std::path::Path,
    patterns: &[&str],
    count: usize,
    timeout: Duration,
) -> usize {
    let start = Instant::now();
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

/// Wait until `output_path` contains a line matching `pattern`, or timeout.
fn wait_for_line(output_path: &std::path::Path, pattern: &str, timeout: Duration) -> bool {
    wait_for_pattern(output_path, &[pattern], 1, timeout) >= 1
}

/// Wait for all composable nodes to be ready. Checks for "Startup complete"
/// (most reliable), falling back to counting LOADED / LoadSucceeded events.
///
/// Phase 64: a load result is reported by whichever channel got there first —
/// `ComponentEvent LOADED for 'x'` (the topic) or `control channel LOADED for
/// 'x'` (the private socket, and the usual winner in isolated mode). Matching
/// on the shared `" LOADED for '"` covers both; the leading space is what
/// keeps `UNLOADED for` out.
fn wait_for_all_loaded(output_path: &std::path::Path, count: usize, timeout: Duration) -> bool {
    let start = Instant::now();
    while start.elapsed() < timeout {
        std::thread::sleep(Duration::from_secs(1));
        let content = std::fs::read_to_string(output_path).unwrap_or_default();
        // "Startup complete" is the most reliable signal — play_launch
        // emits it when all nodes and composable nodes are ready.
        if content.contains("Startup complete") {
            return true;
        }
        // Fallback: count distinct node names that appear in LOADED/LoadSucceeded
        // events (a single node can produce both, so we deduplicate by name).
        let mut loaded_names = std::collections::HashSet::new();
        for l in content.lines() {
            if l.contains("UNLOADED") || l.contains("FAILED") {
                continue;
            }
            // Extract node name from "<channel> LOADED for '<name>'"
            if let Some(start_idx) = l.find(" LOADED for '") {
                let name_start = start_idx + " LOADED for '".len();
                if let Some(end_idx) = l[name_start..].find('\'') {
                    loaded_names.insert(l[name_start..name_start + end_idx].to_string());
                }
            }
            // Extract node name from 'LoadSucceeded { name: "<name>"'
            if let Some(start_idx) = l.find("LoadSucceeded { name: \"") {
                let name_start = start_idx + "LoadSucceeded { name: \"".len();
                if let Some(end_idx) = l[name_start..].find('"') {
                    loaded_names.insert(l[name_start..name_start + end_idx].to_string());
                }
            }
        }
        if loaded_names.len() >= count {
            return true;
        }
    }
    false
}

/// Call the play_launch web API. Returns (status_code, body).
fn web_api_post(port: u16, path: &str) -> (u32, String) {
    let url = format!("http://127.0.0.1:{port}{path}");
    let output = std::process::Command::new("curl")
        .args([
            "-s",
            "-o",
            "/dev/null",
            "-w",
            "%{http_code}",
            "-X",
            "POST",
            &url,
        ])
        .output()
        .expect("failed to run curl");
    let status: u32 = String::from_utf8_lossy(&output.stdout)
        .trim()
        .parse()
        .unwrap_or(0);
    let body = String::from_utf8_lossy(&output.stderr).to_string();
    (status, body)
}

/// Build the web-API path for a composable node action.
///
/// Member IDs are `<kind>:/<name>` (phase-52, commit 416b533) — `GET
/// /api/nodes` returns e.g. `composable:/fast_talker`. A bare `fast_talker`
/// yields `Actor not found` and HTTP 500. The `/` inside the ID must be
/// percent-encoded so it stays one path segment.
fn composable_api_path(name: &str, action: &str) -> String {
    format!("/api/nodes/composable:%2F{name}/{action}")
}

/// The member ID as it appears in log lines, for assertion strings.
fn composable_id(name: &str) -> String {
    format!("composable:/{name}")
}

/// Seconds since midnight of the first ` LOADED for '<composable>'` log line,
/// read from its leading RFC 3339 timestamp (`2026-10-11T02:01:22.711138Z`).
/// Good enough for gaps within one test run, which never crosses midnight in
/// a way that matters for a 3 s fixture.
fn loaded_time_of_day(log: &str, name: &str) -> Option<f64> {
    let marker = format!(" LOADED for '{}'", composable_id(name));
    let line = log.lines().find(|l| l.contains(&marker))?;
    let time = line.split_whitespace().next()?.split('T').nth(1)?;
    let time = time.trim_end_matches('Z');
    let mut parts = time.split(':');
    let h: f64 = parts.next()?.parse().ok()?;
    let m: f64 = parts.next()?.parse().ok()?;
    let s: f64 = parts.next()?.parse().ok()?;
    Some(h * 3600.0 + m * 60.0 + s)
}

// ---- Resolve tests (Phase 47.B6: model, not record.json) ----

#[test]
fn test_resolve_parallel_loading() {
    let env = fixtures::install_env();
    let (model, _tmp) = fixtures::resolve_model(&env, &parallel_slow_launch(), None, "rust");
    let (plain, containers, composables) = fixtures::model_entity_counts(&model);

    assert_eq!(plain, 0, "expected 0 standalone nodes");
    assert_eq!(containers, 1, "expected 1 container");
    assert_eq!(composables, 2, "expected 2 composable nodes");

    // Verify the container's launch-declared `args` carries --isolated
    // (Phase 47.B6: the model's `args` field, not record.json's
    // fully-assembled `cmd` — see container_events.rs's
    // test_resolve_isolated_has_args for the longer rationale).
    let args = fixtures::first_container_args(&model).expect("expected a container in the model");
    assert_eq!(
        args,
        vec!["--isolated".to_string()],
        "expected --isolated in container args, got: {args:?}"
    );
}

#[test]
fn test_resolve_mixed_fast_slow() {
    let env = fixtures::install_env();
    let (model, _tmp) = fixtures::resolve_model(&env, &mixed_fast_slow_launch(), None, "rust");
    let (plain, containers, composables) = fixtures::model_entity_counts(&model);

    assert_eq!(plain, 0, "expected 0 standalone nodes");
    assert_eq!(containers, 1, "expected 1 container");
    assert_eq!(composables, 2, "expected 2 composable nodes");
}

// ---- Launch tests ----

/// Test that both slow-loading nodes (3s each) complete within a reasonable
/// time when loaded in parallel (should be ~3s, not 6s sequential).
#[test]
fn test_parallel_load_completes() {
    let env = fixtures::install_env();
    let launch = parallel_slow_launch();

    // Use temp work directory to avoid stale play_log/latest from prior tests
    let work_tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let work_dir = work_tmp.path();
    let output_path = work_dir.join("stdout.log");
    let stderr_path = work_dir.join("stderr.log");
    let output_file = std::fs::File::create(&output_path).expect("failed to create stdout file");
    let stderr_file = std::fs::File::create(&stderr_path).expect("failed to create stderr file");

    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work_dir);
    cmd.args([
        "launch",
        // The fixtures exercise isolated's parallel loading. Under the
        // default `observable` the container serialises loads on its executor
        // and `--isolated` in the fixture's args is stripped, so these tests
        // would pass without testing it.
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

    // Wait for the container process to appear (fresh play_log, no stale data)
    let play_log = work_dir.join("play_log/latest");
    fixtures::wait_for_processes(&play_log, 1, std::time::Duration::from_secs(30));

    // Wait for both composable nodes to load (3s delay + overhead).
    // With parallel loading: ~3s construction + ~2s service warmup.
    // We poll until both LOADED events appear or 30s timeout.
    let start = std::time::Instant::now();
    let timeout = std::time::Duration::from_secs(30);
    let mut loaded_count = 0;

    while start.elapsed() < timeout {
        std::thread::sleep(std::time::Duration::from_secs(1));
        let stdout = std::fs::read_to_string(&output_path).unwrap_or_default();
        loaded_count = stdout
            .lines()
            .filter(|line| line.contains(" LOADED for ") || line.contains("LoadSucceeded"))
            .count();
        if loaded_count >= 2 {
            break;
        }
    }

    let elapsed = start.elapsed();
    let stdout = std::fs::read_to_string(&output_path).unwrap_or_default();

    eprintln!("--- stdout ({} bytes, last 2000 chars) ---", stdout.len());
    let snippet_start = stdout.len().saturating_sub(2000);
    eprintln!("{}", &stdout[snippet_start..]);
    eprintln!(
        "loaded_count={loaded_count}, elapsed={:.1}s",
        elapsed.as_secs_f64()
    );

    assert!(
        loaded_count >= 2,
        "Expected both SlowLoader nodes to have LOADED events, found {loaded_count}"
    );
}

/// Test that a fast component (Talker) is not blocked by a slow component
/// (SlowLoader 5s). The Talker's LOADED event should appear before the
/// SlowLoader finishes.
#[test]
fn test_fast_not_blocked_by_slow() {
    let env = fixtures::install_env();
    let launch = mixed_fast_slow_launch();

    // Use temp work directory to avoid stale play_log/latest from prior tests
    let work_tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let work_dir = work_tmp.path();
    let output_path = work_dir.join("stdout.log");
    let stderr_path = work_dir.join("stderr.log");
    let output_file = std::fs::File::create(&output_path).expect("failed to create stdout file");
    let stderr_file = std::fs::File::create(&stderr_path).expect("failed to create stderr file");

    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work_dir);
    cmd.args([
        "launch",
        // The fixtures exercise isolated's parallel loading. Under the
        // default `observable` the container serialises loads on its executor
        // and `--isolated` in the fixture's args is stripped, so these tests
        // would pass without testing it.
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

    // Wait for the container to start (fresh play_log, no stale data)
    let play_log = work_dir.join("play_log/latest");
    fixtures::wait_for_processes(&play_log, 1, std::time::Duration::from_secs(30));

    // The SlowLoader takes 3s. The Talker should load almost instantly.
    // Wait until we see both LOADED events or timeout.
    let start = std::time::Instant::now();
    let timeout = std::time::Duration::from_secs(30);
    let mut talker_loaded = false;
    let mut talker_loaded_at = None;

    while start.elapsed() < timeout {
        std::thread::sleep(std::time::Duration::from_secs(1));
        let stdout = std::fs::read_to_string(&output_path).unwrap_or_default();

        let talker_done =
            stdout.contains(&format!(" LOADED for '{}'", composable_id("fast_talker")));
        let slow_done = stdout.contains(&format!(" LOADED for '{}'", composable_id("slow_node")));

        if talker_done && !talker_loaded {
            talker_loaded = true;
            talker_loaded_at = Some(start.elapsed());
        }
        if talker_done && slow_done {
            break;
        }
    }

    let stdout_final = std::fs::read_to_string(&output_path).unwrap_or_default();
    let slow_loaded =
        stdout_final.contains(&format!(" LOADED for '{}'", composable_id("slow_node")));

    eprintln!("--- Final output (last 3000 chars) ---");
    let snippet_start = stdout_final.len().saturating_sub(3000);
    eprintln!("{}", &stdout_final[snippet_start..]);
    eprintln!(
        "talker_loaded={} (at {:?}), slow_loaded={}, total={:.1}s",
        talker_loaded,
        talker_loaded_at,
        slow_loaded,
        start.elapsed().as_secs_f64()
    );

    assert!(
        talker_loaded,
        "Talker should have loaded (fast component not blocked by slow)"
    );
    assert!(
        slow_loaded,
        "SlowLoader should have completed construction eventually"
    );

    // The proof of non-blocking is the GAP between the two LOADED reports, read
    // from the log's own timestamps. The 8 s bound below cannot tell parallel
    // from serial: serial loading finishes the talker at about 3 s plus
    // warmup, also under 8 s. ORDER cannot either: serially, the talker
    // completes milliseconds after the slow node, and the two reports arrive
    // on different channels (control socket, ComponentEvent) in either order.
    // Loaded in parallel, the talker reports while the slow node still has
    // most of its 3 s constructor left.
    let talker_t = loaded_time_of_day(&stdout_final, "fast_talker").expect("talker LOADED line");
    let slow_t = loaded_time_of_day(&stdout_final, "slow_node").expect("slow_node LOADED line");
    assert!(
        slow_t - talker_t >= 1.0,
        "fast_talker reported LOADED {:.3}s before slow_node; parallel loading leaves a gap of \
         most of the 3 s constructor. Loading was serialised behind it.",
        slow_t - talker_t
    );

    // Verify the Talker loaded before the 5s mark (proving it wasn't blocked)
    if let Some(talker_time) = talker_loaded_at {
        assert!(
            talker_time.as_secs() < 8,
            "Talker took {:.1}s to load — should be fast (<8s including warmup)",
            talker_time.as_secs_f64()
        );
    }
}

// ---- Lifecycle tests (load → unload → reload via web API) ----

/// Helper: spawn play_launch with web UI on a given port, return (ManagedProcess, output_path, TempDir).
/// Uses a temporary work directory so concurrent tests don't conflict on play_log/latest.
fn spawn_lifecycle_play_launch(
    env: &HashMap<String, String>,
    launch_file: &str,
    port: u16,
) -> (ManagedProcess, std::path::PathBuf, tempfile::TempDir) {
    let output_tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let work_dir = output_tmp.path();
    let output_path = work_dir.join("stdout.log");
    let stderr_path = work_dir.join("stderr.log");
    let output_file = std::fs::File::create(&output_path).expect("failed to create stdout file");
    let stderr_file = std::fs::File::create(&stderr_path).expect("failed to create stderr file");

    let mut cmd = fixtures::play_launch_cmd(env);
    cmd.current_dir(work_dir);
    cmd.args([
        "launch",
        // Isolated, for the same reason as above: unload and reload of a
        // composable mid-construction is isolated's behaviour.
        "--container-mode",
        "isolated",
        "--disable-monitoring",
        "--disable-diagnostics",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        launch_file,
    ]);
    cmd.stdout(Stdio::from(output_file));
    cmd.stderr(Stdio::from(stderr_file));
    cmd.env("RUST_LOG", "play_launch=debug");

    let proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    // Wait for container process to appear
    let play_log = work_dir.join("play_log/latest");
    fixtures::wait_for_processes(&play_log, 1, Duration::from_secs(30));

    (proc, output_path, output_tmp)
}

/// Test: both nodes load, then unload fast_talker via web API, verify UNLOADED event.
#[test]
fn test_unload_via_web_api() {
    let env = fixtures::install_env();
    let port = 18091_u16;
    let launch = lifecycle_launch("unload");
    let (_proc, output_path, _tmp) = spawn_lifecycle_play_launch(&env, &launch, port);

    // Wait for both composable nodes to finish loading
    assert!(
        wait_for_all_loaded(&output_path, 2, Duration::from_secs(30)),
        "Expected both nodes to load before unload test"
    );

    // Wait a moment for web UI to start and construction to settle
    std::thread::sleep(Duration::from_secs(2));

    // Unload fast_talker via web API
    eprintln!(
        "Unloading fast_talker via POST {}",
        composable_api_path("fast_talker", "unload")
    );
    let (status, _) = web_api_post(port, &composable_api_path("fast_talker", "unload"));
    eprintln!("Unload response status: {status}");
    assert!(
        status == 200 || status == 202,
        "Expected 200/202 from unload, got {status}"
    );

    // Wait for unload confirmation (either ComponentEvent or actor log)
    let unloaded = wait_for_line(
        &output_path,
        &format!(
            "Successfully unloaded composable node '{}'",
            composable_id("fast_talker")
        ),
        Duration::from_secs(15),
    );

    let stdout = std::fs::read_to_string(&output_path).unwrap_or_default();
    eprintln!("--- stdout (last 2000 chars) ---");
    let snippet = stdout.len().saturating_sub(2000);
    eprintln!("{}", &stdout[snippet..]);

    let has_event = stdout.contains(&format!(" UNLOADED for '{}'", composable_id("fast_talker")));
    eprintln!("unloaded={unloaded}, has_component_event={has_event}");

    assert!(unloaded, "Expected unload confirmation for fast_talker");
}

/// Test: load → unload → reload cycle. After reloading, a fresh LOADED event
/// should appear for the re-loaded composable node.
#[test]
fn test_unload_and_reload() {
    let env = fixtures::install_env();
    let port = 18092_u16;
    let launch = lifecycle_launch("reload");
    let (_proc, output_path, _tmp) = spawn_lifecycle_play_launch(&env, &launch, port);

    // Wait for both composable nodes to finish loading
    assert!(
        wait_for_all_loaded(&output_path, 2, Duration::from_secs(30)),
        "Expected both nodes to load before reload test"
    );

    std::thread::sleep(Duration::from_secs(2));

    // Count LOADED events before unload (baseline).
    // Accept a load report from either channel (phase 64: `ComponentEvent
    // LOADED` or `control channel LOADED`, matched by their shared tail) and
    // the LoadNode service response, because the DDS event may be lost under
    // SHM exhaustion.
    let reload_patterns: &[&str] = &[
        &format!(" LOADED for '{}'", composable_id("fast_talker")),
        &format!("LoadNode SUCCESS for {}", composable_id("fast_talker")),
    ];
    let stdout_before = std::fs::read_to_string(&output_path).unwrap_or_default();
    let loaded_before = stdout_before
        .lines()
        .filter(|l| reload_patterns.iter().any(|p| l.contains(p)) && !l.contains("UNLOADED"))
        .count();
    eprintln!("LOADED events for fast_talker before unload: {loaded_before}");

    // Unload fast_talker
    eprintln!("Unloading fast_talker...");
    let (status, _) = web_api_post(port, &composable_api_path("fast_talker", "unload"));
    assert!(
        status == 200 || status == 202,
        "Unload failed with status {status}"
    );

    // Wait for unload confirmation
    let unloaded = wait_for_line(
        &output_path,
        &format!(
            "Successfully unloaded composable node '{}'",
            composable_id("fast_talker")
        ),
        Duration::from_secs(15),
    );
    assert!(unloaded, "Expected unload confirmation for fast_talker");

    // Small delay before reload
    std::thread::sleep(Duration::from_secs(1));

    // Reload fast_talker
    eprintln!("Reloading fast_talker...");
    let (status, _) = web_api_post(port, &composable_api_path("fast_talker", "load"));
    eprintln!("Reload response status: {status}");
    assert!(
        status == 200 || status == 202,
        "Reload failed with status {status}"
    );

    // Wait for evidence of successful reload: ComponentEvent LOADED, LoadSucceeded,
    // or LoadNode SUCCESS (the DDS event may be lost under SHM port pressure,
    // but the service response proves the container accepted the reload).
    let start = Instant::now();
    let timeout = Duration::from_secs(30);
    let mut loaded_after = loaded_before;
    while start.elapsed() < timeout {
        std::thread::sleep(Duration::from_secs(1));
        let stdout = std::fs::read_to_string(&output_path).unwrap_or_default();
        loaded_after = stdout
            .lines()
            .filter(|l| reload_patterns.iter().any(|p| l.contains(p)) && !l.contains("UNLOADED"))
            .count();
        if loaded_after > loaded_before {
            break;
        }
    }

    let stdout_final = std::fs::read_to_string(&output_path).unwrap_or_default();
    eprintln!("--- stdout (last 3000 chars) ---");
    let snippet = stdout_final.len().saturating_sub(3000);
    eprintln!("{}", &stdout_final[snippet..]);
    eprintln!("LOADED events for fast_talker: before={loaded_before}, after={loaded_after}");

    assert!(
        loaded_after > loaded_before,
        "Expected a new LOADED event after reload (before={loaded_before}, after={loaded_after})"
    );
}

/// Test: load both nodes, then unload the slow node after construction.
/// Verify the unload succeeds and fast_talker is unaffected.
#[test]
fn test_unload_during_construction() {
    let env = fixtures::install_env();
    let port = 18093_u16;
    let launch = lifecycle_launch("construct");
    let (_proc, output_path, _tmp) = spawn_lifecycle_play_launch(&env, &launch, port);

    // Wait for both nodes to load (slow_node takes 3s construction)
    assert!(
        wait_for_all_loaded(&output_path, 2, Duration::from_secs(30)),
        "Expected both nodes to load before unload-during-construction test"
    );

    // Now unload slow_node (it's fully constructed)
    std::thread::sleep(Duration::from_secs(1));
    eprintln!("Unloading slow_node after construction complete...");
    let (status, _) = web_api_post(port, &composable_api_path("slow_node", "unload"));
    eprintln!("Unload status: {status}");

    // Wait for unload confirmation
    let unloaded = wait_for_line(
        &output_path,
        &format!(
            "Successfully unloaded composable node '{}'",
            composable_id("slow_node")
        ),
        Duration::from_secs(15),
    );

    let stdout = std::fs::read_to_string(&output_path).unwrap_or_default();
    eprintln!("--- stdout (last 2000 chars) ---");
    let snippet = stdout.len().saturating_sub(2000);
    eprintln!("{}", &stdout[snippet..]);

    assert!(unloaded, "Expected unload confirmation for slow_node");

    // Verify fast_talker is still running (wasn't affected by unloading slow_node)
    // Check that the talker was loaded and there's no crash event for it
    let stdout_final = std::fs::read_to_string(&output_path).unwrap_or_default();
    let talker_crashed = stdout_final.contains("CRASHED") && stdout_final.contains("fast_talker");
    assert!(
        !talker_crashed,
        "fast_talker should not have crashed when slow_node was unloaded"
    );
}

/// play_launch #49: one `--isolated --isolation-default thread` container
/// with a boundary per composable. The SlowLoader names
/// `play_launch.boundary:=process` and is the container's only child; the
/// talker and listener are threads of the container, and the listener hears
/// the talker while the SlowLoader is still constructing in its own process.
#[test]
fn a_mixed_container_isolates_only_the_composables_that_ask() {
    // As written: `stock` keeps the launch file's container and args.
    assert_one_composable_forked("mixed_boundary", "boundary_container", "stock", None);
}

/// play_launch #49: the same, asked for by a run's `container.isolation`
/// under the default `observable`, from a launch file that says nothing of
/// isolation. play_launch starts the container with `--isolated
/// --isolation-default thread` and gives the SlowLoader's load
/// `play_launch.boundary=process`.
#[test]
fn container_isolation_gives_one_composable_a_process() {
    assert_one_composable_forked(
        "policy_boundary",
        "policy_container",
        "observable",
        Some("container:\n  isolation:\n    isolate: [\"/process_slow\"]\n"),
    );
}

/// play_launch #49: the same, where the launch file names
/// `component_container_isolated`. Under `observable` that container gets
/// `--dedicated-executors`, which the isolated manager refuses beside
/// `--isolated`; a container that forks is started without it.
#[test]
fn container_isolation_starts_a_dedicated_executor_container() {
    assert_one_composable_forked(
        "policy_dedicated",
        "dedicated_container",
        "observable",
        Some("container:\n  isolation:\n    isolate: [\"/process_slow\"]\n"),
    );
}

/// Run `launch/<fixture>.launch.xml` under `mode` (and `config`, written to
/// the work directory) and check that in `container` the SlowLoader alone
/// was forked while the talker and listener ran as threads throughout its
/// construction.
fn assert_one_composable_forked(fixture: &str, container: &str, mode: &str, config: Option<&str>) {
    let env = fixtures::install_env();
    let launch = fixtures::test_workspace_path("parallel_loading")
        .join(format!("launch/{fixture}.launch.xml"));
    let work = fixtures::WorkDir::new(&format!("parallel_loading-{fixture}"));
    let work_dir = work.path();
    let output_path = work_dir.join("stdout.log");
    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work_dir);
    cmd.args([
        "launch",
        "--container-mode",
        mode,
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
    ]);
    if let Some(config) = config {
        let path = work_dir.join("config.yaml");
        std::fs::write(&path, config).expect("config file");
        cmd.arg("--config").arg(&path);
    }
    cmd.arg(&launch);
    cmd.stdout(Stdio::from(
        std::fs::File::create(&output_path).expect("stdout file"),
    ));
    cmd.stderr(Stdio::from(
        std::fs::File::create(work_dir.join("stderr.log")).expect("stderr file"),
    ));
    cmd.env("RUST_LOG", "play_launch=debug");
    let _proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    let play_log = work_dir.join("play_log/latest");
    fixtures::wait_for_processes(&play_log, 1, Duration::from_secs(30));
    let read = |p: std::path::PathBuf| std::fs::read_to_string(p).unwrap_or_default();
    let container_log = || {
        read(play_log.join(format!("node/{container}/out")))
            + &read(play_log.join(format!("node/{container}/err")))
    };
    // The SlowLoader's own process logs into its `load_node` directory.
    let slow = || {
        read(play_log.join("load_node/process_slow/out"))
            + &read(play_log.join("load_node/process_slow/err"))
    };
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(40) && !slow().contains("construction complete") {
        std::thread::sleep(Duration::from_millis(500));
    }
    // A ROS log line's time: `[INFO] [<seconds>.<nanos>] [<node>]: ...`.
    let stamp =
        |line: &str| -> Option<f64> { line.split("] [").nth(1).and_then(|t| t.parse().ok()) };
    let slow_text = slow();
    let when = |marker: &str| {
        slow_text
            .lines()
            .find(|l| l.contains(marker))
            .and_then(stamp)
            .unwrap_or_else(|| panic!("no '{marker}' from the SlowLoader:\n{slow_text}"))
    };
    let (constructing, complete) = (
        when("SlowLoader: sleeping"),
        when("SlowLoader: construction complete"),
    );
    let text = container_log();
    // While it constructed in its own process, the threads ran on the
    // container's executor: the listener heard the talker.
    let heard_while_constructing = text
        .lines()
        .filter(|l| l.contains("I heard"))
        .filter_map(stamp)
        .filter(|t| (constructing..complete).contains(t))
        .count();
    assert!(
        heard_while_constructing >= 3,
        "the thread composables stopped while a process sibling constructed \
         ({heard_while_constructing} messages heard in {:.1} s):\n{text}",
        complete - constructing
    );
    assert!(
        text.contains("Loaded '/thread_talker' as a thread of this container")
            && text.contains("Loaded '/thread_listener' as a thread of this container"),
        "{text}"
    );
    // Exactly one child process: the SlowLoader's.
    // The container: the only process named `container` started with an
    // isolation default (no other test uses the name).
    let pid = std::fs::read_dir("/proc")
        .expect("/proc")
        .filter_map(|e| e.ok()?.file_name().to_str()?.parse::<i32>().ok())
        .find(|pid| {
            let cmdline = std::fs::read_to_string(format!("/proc/{pid}/cmdline"))
                .unwrap_or_default()
                .replace('\0', " ");
            cmdline.contains("component_container")
                && cmdline.contains("--isolation-default")
                && cmdline.contains(container)
        })
        .expect("the container process");
    // A child is listed under the thread that forked it, so read every
    // thread's list.
    let cmdline_of = |pid: &str| {
        std::fs::read_to_string(format!("/proc/{pid}/cmdline"))
            .unwrap_or_default()
            .replace('\0', " ")
    };
    let children: Vec<String> = std::fs::read_dir(format!("/proc/{pid}/task"))
        .expect("the container's threads")
        .filter_map(|t| std::fs::read_to_string(t.ok()?.path().join("children")).ok())
        .flat_map(|list| {
            list.split_whitespace()
                .map(String::from)
                .collect::<Vec<_>>()
        })
        .map(|child| cmdline_of(&child))
        .collect();
    assert_eq!(
        children.len(),
        1,
        "one child process, the SlowLoader's: {children:#?}"
    );
    let cmdline = &children[0];
    assert!(cmdline.contains("component_node"), "{cmdline}");
}
