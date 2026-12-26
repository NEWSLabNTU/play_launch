use std::{
    collections::HashMap,
    path::{Path, PathBuf},
    process::Command,
    sync::atomic::{AtomicU32, Ordering},
};

/// Per-process counter combined with PID to produce a unique ROS_DOMAIN_ID
/// across all nextest worker processes (each test binary is a separate process).
static CALL_COUNTER: AtomicU32 = AtomicU32::new(0);

/// Return a ROS_DOMAIN_ID no other concurrent test process holds.
///
/// Each id is claimed with an exclusive `flock` on
/// `tmp/ros_domains/<id>.lock` under the repository root, held until this
/// process exits — the kernel drops it then, crash or not, so nothing goes
/// stale. Ids range over the valid DDS domains 1..=232 (FastDDS's port
/// formula overflows u16 above 232); the search starts at a pid-derived
/// offset so concurrent processes rarely contend for the same file.
///
/// It used to be `(pid * 7 + counter) % 232 + 1` with no claim at all. With
/// ~16 tests running at once that puts two on one domain about 40% of the
/// time, and nothing noticed until the Health page's foreign-node check
/// (W6) reported another test's `play_launch` on its domain.
///
/// Public so a test that has to hand the SAME domain to an external process
/// (`ros2 topic echo`) can use the same allocator instead of pinning a
/// constant — see issue 0014, where a hard-coded 199 made the test fail
/// against a stale `ros2-daemon` left on that domain by an earlier run.
pub fn next_domain_id() -> u32 {
    use std::os::fd::AsRawFd;
    const DOMAINS: u32 = 232;
    static HELD: std::sync::Mutex<Vec<std::fs::File>> = std::sync::Mutex::new(Vec::new());

    let dir = repo_root().join("tmp/ros_domains");
    let _ = std::fs::create_dir_all(&dir);
    let pid = std::process::id();
    let seq = CALL_COUNTER.fetch_add(1, Ordering::Relaxed);
    let start = pid.wrapping_mul(7).wrapping_add(seq) % DOMAINS;
    for i in 0..DOMAINS {
        let id = (start + i) % DOMAINS + 1;
        let Ok(file) = std::fs::OpenOptions::new()
            .create(true)
            .truncate(false)
            .write(true)
            .open(dir.join(format!("{id}.lock")))
        else {
            continue;
        };
        // SAFETY: flock on a descriptor this function owns.
        if unsafe { libc::flock(file.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) } == 0 {
            HELD.lock().unwrap().push(file);
            return id;
        }
    }
    // Every domain claimed (or the directory unwritable): fall back to the
    // unclaimed spread rather than fail the test.
    start + 1
}

/// Repository root (parent of `tests/`).
pub fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("tests/ crate must live inside the repo root")
        .to_path_buf()
}

/// Path to the `play_launch` binary.
///
/// Searches (in order):
/// 1. `install/play_launch/lib/play_launch/play_launch` (colcon build output)
/// 2. `$PATH` via `which`
pub fn play_launch_bin() -> PathBuf {
    let colcon_bin = repo_root().join("install/play_launch/lib/play_launch/play_launch");
    if colcon_bin.is_file() {
        return colcon_bin;
    }
    which::which("play_launch")
        .expect("play_launch binary not found. Run `just build` first, or ensure it is on PATH.")
}

/// Locate the `ros-launch-resolve` CLI, which owns `check`, `resolve`,
/// `contract` and the rest of layer 2's verbs.
///
/// It is neither installed nor on `PATH`, so this finds it in a cargo target
/// directory — and there are TWO it can be in, which is the whole reason this
/// lives here rather than being copied into each suite.
///
/// Layer 2 is its own cargo workspace, so a plain `cargo build` there would
/// write to `src/ros-launch-resolve/target/`. But cargo's config walk ignores
/// workspace boundaries, so building it in-tree picks up this repository's
/// colcon-generated `.cargo/config.toml`, whose `target-dir` redirects
/// everything to `build/.cargo_target/play_launch/`. Which path holds the
/// binary therefore depends on whether a colcon build has ever run — present
/// on a developer's machine, absent on a clean clone.
///
/// The old copies of this helper looked in `src/ros-launch-resolve/target`
/// only. On a clean clone that is right. On a machine that had run `just
/// build` it found a LEFTOVER from before the config existed and tested it
/// happily: a month-old binary, with every assertion passing against last
/// month's code, and the skip message advising a `cargo build` that writes
/// somewhere else. Same family as issue #0020 (a stale pip install shadowing
/// the real one) and the stale-submodule misdiagnosis — the artifact looks
/// right and is not the one just built.
///
/// So: scan both roots and take the NEWEST, rather than the first found.
///
/// The colcon target dir is named after the checkout's directory
/// (`build/.cargo_target/<dir>`), so a clone not named `play_launch` writes
/// elsewhere; every directory under `build/.cargo_target` is a root.
pub fn resolve_cli_bin() -> Option<PathBuf> {
    let mut roots: Vec<PathBuf> = std::fs::read_dir(repo_root().join("build/.cargo_target"))
        .into_iter()
        .flatten()
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.is_dir())
        .collect();
    roots.push(repo_root().join("src/ros-launch-resolve/target"));

    let mut best: Option<(std::time::SystemTime, PathBuf)> = None;
    for root in &roots {
        for profile in ["debug", "release"] {
            let candidate = root.join(profile).join("ros-launch-resolve");
            let Ok(meta) = std::fs::metadata(&candidate) else {
                continue;
            };
            if !meta.is_file() {
                continue;
            }
            let Ok(mtime) = meta.modified() else {
                continue;
            };
            if best
                .as_ref()
                .is_none_or(|(best_mtime, _)| mtime > *best_mtime)
            {
                best = Some((mtime, candidate));
            }
        }
    }

    match best {
        Some((_, path)) => Some(path),
        None => {
            eprintln!(
                "SKIP: ros-launch-resolve CLI not built — looked for \
                 {{debug,release}}/ros-launch-resolve under {} and {}. \
                 Run `cd src/ros-launch-resolve && cargo build`; which of the two \
                 it lands in depends on whether this repository has a \
                 colcon-generated .cargo/config.toml redirecting target-dir.",
                roots[0].display(),
                roots[1].display()
            );
            None
        }
    }
}

/// Source a bash setup file and return the resulting environment variables.
fn source_env(script: &Path) -> HashMap<String, String> {
    assert!(
        script.is_file(),
        "setup script not found: {}",
        script.display()
    );

    let output = Command::new("bash")
        .arg("-c")
        .arg(format!(
            "source {} >/dev/null 2>&1 && env -0",
            script.display()
        ))
        .output()
        .expect("failed to run bash");

    assert!(
        output.status.success(),
        "failed to source {}",
        script.display()
    );

    let stdout = String::from_utf8_lossy(&output.stdout);
    stdout
        .split('\0')
        .filter(|s| !s.is_empty())
        .filter_map(|entry| {
            let (k, v) = entry.split_once('=')?;
            Some((k.to_string(), v.to_string()))
        })
        .collect()
}

/// Return environment variables with ROS sourced.
pub fn ros_env() -> HashMap<String, String> {
    let ros_setup = Path::new("/opt/ros/humble/setup.bash");
    if !ros_setup.is_file() {
        // Try jazzy
        let jazzy = Path::new("/opt/ros/jazzy/setup.bash");
        assert!(
            jazzy.is_file(),
            "No ROS setup.bash found (tried humble and jazzy)"
        );
        return source_env(jazzy);
    }
    source_env(ros_setup)
}

/// Return environment variables with ROS + colcon install sourced.
pub fn install_env() -> HashMap<String, String> {
    let install_setup = repo_root().join("install/setup.bash");
    assert!(
        install_setup.is_file(),
        "install/setup.bash not found — run `just build` first"
    );

    // Source both ROS and install
    let ros_setup = if Path::new("/opt/ros/humble/setup.bash").is_file() {
        "/opt/ros/humble/setup.bash"
    } else {
        "/opt/ros/jazzy/setup.bash"
    };

    let output = Command::new("bash")
        .arg("-c")
        .arg(format!(
            "source {} >/dev/null 2>&1 && source {} >/dev/null 2>&1 && env -0",
            ros_setup,
            install_setup.display()
        ))
        .output()
        .expect("failed to run bash");

    assert!(output.status.success(), "failed to source install env");

    let stdout = String::from_utf8_lossy(&output.stdout);
    stdout
        .split('\0')
        .filter(|s| !s.is_empty())
        .filter_map(|entry| {
            let (k, v) = entry.split_once('=')?;
            Some((k.to_string(), v.to_string()))
        })
        .collect()
}

/// Return environment variables with ROS + install + Autoware sourced.
pub fn autoware_env() -> HashMap<String, String> {
    let activate_script = test_workspace_path("autoware").join("activate_autoware.sh");
    assert!(
        activate_script.is_file(),
        "activate_autoware.sh not found: {}. \
         Edit it to source your Autoware install's setup.bash",
        activate_script.display()
    );

    let install_setup = repo_root().join("install/setup.bash");
    assert!(
        install_setup.is_file(),
        "install/setup.bash not found — run `just build` first"
    );

    let ros_setup = if Path::new("/opt/ros/humble/setup.bash").is_file() {
        "/opt/ros/humble/setup.bash"
    } else {
        "/opt/ros/jazzy/setup.bash"
    };

    let cyclonedds_xml = test_workspace_path("autoware").join("cyclonedds.xml");

    let output = Command::new("bash")
        .arg("-c")
        .arg(format!(
            "source {} >/dev/null 2>&1 && source {} >/dev/null 2>&1 && source {} >/dev/null 2>&1 && env -0",
            ros_setup,
            install_setup.display(),
            activate_script.display(),
        ))
        .output()
        .expect("failed to run bash");

    assert!(output.status.success(), "failed to source Autoware env");

    let stdout = String::from_utf8_lossy(&output.stdout);
    let mut env: HashMap<String, String> = stdout
        .split('\0')
        .filter(|s| !s.is_empty())
        .filter_map(|entry| {
            let (k, v) = entry.split_once('=')?;
            Some((k.to_string(), v.to_string()))
        })
        .collect();

    if cyclonedds_xml.is_file() {
        env.insert(
            "CYCLONEDDS_URI".to_string(),
            format!("file://{}", cyclonedds_xml.display()),
        );
    }

    env
}

/// Return environment variables with ROS + install + the `rt_workspace`
/// fixture's own install sourced.
///
/// Mirrors `autoware_env()`: the fixture builds `rt_demo` into its own
/// `install/` tree (`just build` inside `tests/fixtures/rt_workspace/`), so
/// `AMENT_PREFIX_PATH` needs that fixture-local `install/setup.bash` on top
/// of the repo's own, or package-mode resolution (`rt_demo bringup.launch.xml`)
/// won't find the package. Callers must gate on the fixture being built first
/// (see `require_rt_workspace()` in `tests/tests/rt_workspace.rs`) — this
/// function asserts (rather than skips) if the fixture install is missing.
pub fn rt_workspace_env() -> HashMap<String, String> {
    let install_setup = repo_root().join("install/setup.bash");
    assert!(
        install_setup.is_file(),
        "install/setup.bash not found — run `just build` first"
    );

    let fixture_setup = test_workspace_path("rt_workspace").join("install/setup.bash");
    assert!(
        fixture_setup.is_file(),
        "rt_workspace fixture install/setup.bash not found: {}. \
         Run `just build` inside tests/fixtures/rt_workspace/ first.",
        fixture_setup.display()
    );

    let ros_setup = if Path::new("/opt/ros/humble/setup.bash").is_file() {
        "/opt/ros/humble/setup.bash"
    } else {
        "/opt/ros/jazzy/setup.bash"
    };

    let output = Command::new("bash")
        .arg("-c")
        .arg(format!(
            "source {} >/dev/null 2>&1 && source {} >/dev/null 2>&1 && source {} >/dev/null 2>&1 && env -0",
            ros_setup,
            install_setup.display(),
            fixture_setup.display(),
        ))
        .output()
        .expect("failed to run bash");

    assert!(output.status.success(), "failed to source rt_workspace env");

    let stdout = String::from_utf8_lossy(&output.stdout);
    stdout
        .split('\0')
        .filter(|s| !s.is_empty())
        .filter_map(|entry| {
            let (k, v) = entry.split_once('=')?;
            Some((k.to_string(), v.to_string()))
        })
        .collect()
}

/// Expected entity counts from `activate_autoware.sh` env vars.
///
/// Returns `(nodes, containers, load_nodes)` as `Option<usize>` — `None` if
/// the corresponding `EXPECTED_*` variable is not set.
pub fn autoware_expected_counts(
    env: &HashMap<String, String>,
) -> (Option<usize>, Option<usize>, Option<usize>) {
    let get = |key: &str| env.get(key).and_then(|v| v.parse::<usize>().ok());
    (
        get("EXPECTED_NODES"),
        get("EXPECTED_CONTAINERS"),
        get("EXPECTED_LOAD_NODES"),
    )
}

/// Default map_path for Autoware tests.
pub fn autoware_map_path() -> String {
    std::env::var("MAP_PATH").unwrap_or_else(|_| {
        let home = std::env::var("HOME").expect("HOME not set");
        format!("{home}/autoware_map/sample-map-planning")
    })
}

/// Shorthand for the fixture workspace at `tests/fixtures/<name>`.
pub fn test_workspace_path(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("fixtures")
        .join(name)
}

/// Prepend the current worktree's `python/` source ahead of whatever
/// `PYTHONPATH` the sourced env carried (or a stale pip install on user
/// site-packages, which is always importable regardless of PYTHONPATH).
/// The colcon install/ tree doesn't ship the embedded PyO3 dump_launch
/// python package — only a `pip install` does — so without this,
/// `--parser python` invocations silently pick up whatever `play_launch`
/// happens to be pip-installed on the host, which can predate Phase 40.1's
/// `ScopeOrigin.path` and trip the stale-install check `resolve`/`dump
/// --parser python` fail loud on. This mirrors exactly what the 46.4
/// report's manual acceptance run did by hand (`export
/// PYTHONPATH=<repo>/python:$PYTHONPATH`). Shared by `play_launch_cmd` and
/// `resolve_cli_cmd` — both parser backends live behind `--parser python`
/// on their respective binaries.
pub fn python_path_with_source(env: &HashMap<String, String>) -> String {
    let source_python = repo_root().join("python");
    match env.get("PYTHONPATH") {
        Some(existing) if !existing.is_empty() => {
            format!("{}:{existing}", source_python.display())
        }
        _ => source_python.display().to_string(),
    }
}

/// Build a `Command` for `play_launch` with the given environment.
///
/// Each call gets a unique `ROS_DOMAIN_ID` (10, 11, 12, …) so concurrent
/// nextest processes don't interfere over DDS discovery/services/topics.
pub fn play_launch_cmd(env: &HashMap<String, String>) -> Command {
    let mut cmd = Command::new(play_launch_bin());
    apply_test_env(&mut cmd, env);
    cmd
}

/// The web UI port for a command [`play_launch_cmd`] built: 19000 plus the
/// `ROS_DOMAIN_ID` it claimed, so no two running tests share one.
///
/// Tests used to bind port 0, read the port and release it for play_launch
/// to bind, leaving a window in which anything else could take it. When
/// something did, play_launch ran without its web UI. The polling loops
/// skipped their deadline on every failed request, so the test spun until
/// nextest killed it at 60 s, and the failure looked like a slow test. The
/// domain is held under `flock` for the test's whole life, and 19001-19233
/// lies below the kernel's ephemeral range (32768-60999), so no client socket
/// is handed one of these ports either.
pub fn web_port(cmd: &Command) -> u16 {
    let domain: u16 = cmd
        .get_envs()
        .find(|(k, _)| *k == "ROS_DOMAIN_ID")
        .and_then(|(_, v)| v)
        .and_then(|v| v.to_str()?.parse().ok())
        .expect("play_launch_cmd sets ROS_DOMAIN_ID");
    19000 + domain
}

/// Put a spawned test process in the environment every suite must share.
///
/// Split out of [`play_launch_cmd`] for issue #0051: a suite that builds its
/// own `Command` — because it drives a binary this module has no path helper
/// for, such as the standalone `ros-launch-resolve` in layer 2's own
/// `target/` — still has to get the environment from HERE. `manifest_check`
/// did not, and inherited whatever the invoking shell happened to hold: 16 of
/// its 30 tests failed on a missing
/// `libplay_launch_msgs__rosidl_typesupport_c.so` unless the shell had
/// sourced `install/setup.bash` first. Those failures read as product
/// breakage, and — being the suite's DEFAULT state — they masked every real
/// one.
///
/// The environment is the part that must not differ between suites; the
/// binary and the arguments are the part that legitimately does.
pub fn apply_test_env(cmd: &mut Command, env: &HashMap<String, String>) {
    cmd.env_clear();
    cmd.envs(env);
    cmd.env("PYTHONPATH", python_path_with_source(env));
    // Unique DDS domain per invocation — prevents cross-talk between
    // concurrent tests that spawn containers on the same machine.
    cmd.env("ROS_DOMAIN_ID", next_domain_id().to_string());
    // Disable FastDDS SHM transport in tests.  Clone children clean up SHM
    // segments on graceful SIGTERM shutdown, but SIGKILL'd processes (crash
    // tests, ManagedProcess timeout) leak segments.  UDP-only prevents
    // accumulation in CI where tests run back-to-back indefinitely.
    let fastdds_profile = repo_root().join("tests/fixtures/fastdds_no_shm.xml");
    if fastdds_profile.is_file() {
        cmd.env("FASTRTPS_DEFAULT_PROFILES_FILE", &fastdds_profile);
    }
}

/// Path to the `ros-launch-resolve` binary (layer 2's CLI — `resolve` was
/// removed from `play_launch` in the CLI verb reshape, Task 6: it now lives
/// solely here). Not part of the colcon `install/` tree or `$PATH` — RFC-0060
/// W3 extracted this crate to build under plain cargo with no ROS at all
/// (`src/ros-launch-resolve/Cargo.toml`'s own header), so it lives in its
/// own workspace's `target/`, built by `cargo build --bin ros-launch-resolve`
/// there (see `just test-all`, `just check-layer2-isolation`). Prefers
/// `release`, falls back to `debug`.
///
/// The binary that owns the resolve/check/plot verbs.
///
/// This is `play_launch`. Layer 2 (`ros-launch-resolve`) is a LIBRARY in this
/// repo — a path dependency of the play_launch crate, built by the single
/// colcon build — and its standalone CLI exists for nano-ros, which builds it
/// from the nested workspace itself. Driving that second binary from these
/// tests is what forced a manual `cargo build --bin ros-launch-resolve` into
/// `just build`, and it is why CI failed for a week: colcon-cargo-ros2
/// redirects cargo's target directory, the bucket differs between a developer
/// checkout and the CI container, and the binary stopped landing where this
/// function looked.
///
/// Kept under the old name so call sites read unchanged; every verb it is
/// used for (`resolve`, `check`, `plot`) is on play_launch.
pub fn ros_launch_resolve_bin() -> PathBuf {
    play_launch_bin()
}

/// Build a `Command` for the `ros-launch-resolve` binary with the given
/// environment — the layer-2 sibling of `play_launch_cmd`. Carries the same
/// `PYTHONPATH` prepend (`resolve --parser python` needs it exactly as much
/// as `play_launch`'s own `--parser python` paths did before Task 6).
///
/// Named distinctly from the `resolve_cli_cmd`/`ros_launch_resolve_bin`
/// helpers a few integration test files define locally for themselves
/// (`rt_workspace.rs`, `contract_eject.rs`, `manifest_check.rs`) — those
/// return `Option<Command>` and print a SKIP line, appropriate for fixtures
/// that may legitimately be unbuilt. This one panics (see
/// `ros_launch_resolve_bin`'s doc comment for why).
pub fn ros_launch_resolve_cmd(env: &HashMap<String, String>) -> Command {
    let mut cmd = Command::new(ros_launch_resolve_bin());
    cmd.env_clear();
    cmd.envs(env);
    cmd.env("PYTHONPATH", python_path_with_source(env));
    cmd
}

/// Count elements in a JSON array field, returning 0 if the field is missing.
pub fn array_len(val: &serde_json::Value, key: &str) -> usize {
    val.get(key)
        .and_then(|v| v.as_array())
        .map_or(0, |a| a.len())
}

/// Classify a SystemModel's `structure.nodes` map into `(plain_nodes,
/// containers, composables)` counts — the model-shaped sibling of
/// `array_len(record, "node"|"container"|"load_node")`. Mirrors the
/// classification `scripts/compare_models.py::classify_nodes` uses:
/// `is_container: true` -> container, `plugin` set -> composable,
/// otherwise a plain node.
pub fn model_entity_counts(model: &serde_json::Value) -> (usize, usize, usize) {
    let empty = serde_json::Map::new();
    let nodes = model
        .get("structure")
        .and_then(|s| s.get("nodes"))
        .and_then(|n| n.as_object())
        .unwrap_or(&empty);

    let mut containers = 0;
    let mut composables = 0;
    for inst in nodes.values() {
        if inst
            .get("is_container")
            .and_then(|v| v.as_bool())
            .unwrap_or(false)
        {
            containers += 1;
        } else if !inst.get("plugin").is_none_or(|v| v.is_null()) {
            composables += 1;
        }
    }
    let plain = nodes.len() - containers - composables;
    (plain, containers, composables)
}

/// Find the first container's `args` list (extra CLI args appended before
/// `--ros-args` — e.g. `--isolated` on a `<node_container args="...">`) in a
/// resolved SystemModel's `structure.nodes`. `None` if no container is
/// present. Phase 47.B6 — the model-shaped check for what record.json's
/// `container[0]["args"]`/`["cmd"]` used to assert (the model carries the
/// launch-declared `args` field directly; the fully-assembled `cmd` argv is
/// a replay-time derivation, not a stored model field).
pub fn first_container_args(model: &serde_json::Value) -> Option<Vec<String>> {
    let nodes = model.get("structure")?.get("nodes")?.as_object()?;
    for inst in nodes.values() {
        if inst
            .get("is_container")
            .and_then(|v| v.as_bool())
            .unwrap_or(false)
        {
            let args = inst
                .get("args")
                .and_then(|v| v.as_array())
                .map(|a| {
                    a.iter()
                        .filter_map(|s| s.as_str().map(String::from))
                        .collect()
                })
                .unwrap_or_default();
            return Some(args);
        }
    }
    None
}

/// Count non-empty `cmdline` files under `play_log_dir/node/*/cmdline`.
pub fn count_cmdline_files(play_log_dir: &Path) -> usize {
    let node_dir = play_log_dir.join("node");
    if !node_dir.is_dir() {
        return 0;
    }

    let mut count = 0;
    if let Ok(entries) = std::fs::read_dir(&node_dir) {
        for entry in entries.flatten() {
            let cmdline = entry.path().join("cmdline");
            if cmdline.is_file()
                && let Ok(meta) = cmdline.metadata()
                && meta.len() > 0
            {
                count += 1;
            }
        }
    }
    count
}

/// Return `plain_nodes + containers` (composable nodes excluded — they're
/// virtual members hosted inside a container process, not a process of
/// their own) as the expected process count from an already-parsed
/// SystemModel. Phase 47.B6 — the model-shaped sibling of the retired
/// `count_expected_processes(record_path)`, which read `len(node) +
/// len(container)` off a `record.json`.
pub fn count_expected_processes_from_model(model: &serde_json::Value) -> usize {
    let (plain, containers, _composables) = model_entity_counts(model);
    plain + containers
}

/// `ros-launch-resolve resolve` a launch file with the given environment and
/// parser, returning the parsed SystemModel YAML (as `serde_json::Value` —
/// `serde_yaml_ng` deserializes into any `Deserialize` target, and
/// `serde_json::Value` is the convenient one for ad hoc field access in
/// tests) and the temp directory backing the model file (kept alive for
/// the caller, e.g. for `compare_models`).
///
/// Phase 47.B1 — the model-shaped sibling of `dump_launch`: parser-parity
/// verification moves off `record.json` onto the model
/// (`scripts/compare_models.py`), the gate before `record.json`'s hard
/// removal (Phase 47.B2+).
pub fn resolve_model(
    env: &HashMap<String, String>,
    package_or_path: &str,
    launch_file: Option<&str>,
    parser: &str,
) -> (serde_json::Value, tempfile::TempDir) {
    resolve_model_with_args(env, package_or_path, launch_file, &[], parser)
}

/// Same as [`resolve_model`], plus `launch_arguments` (`KEY:=VALUE` strings)
/// appended after the launch file — for fixtures like Autoware that require
/// them (e.g. `map_path:=...`).
pub fn resolve_model_with_args(
    env: &HashMap<String, String>,
    package_or_path: &str,
    launch_file: Option<&str>,
    launch_arguments: &[&str],
    parser: &str,
) -> (serde_json::Value, tempfile::TempDir) {
    let tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let output_path = tmp.path().join("system_model.yaml");

    let mut args: Vec<&str> = vec!["resolve", "--parser", parser, package_or_path];
    if let Some(lf) = launch_file {
        args.push(lf);
    }
    args.extend(launch_arguments.iter().copied());
    args.push("-o");
    let output_str = output_path.to_str().unwrap();
    args.push(output_str);

    let mut proc = crate::process::ManagedProcess::spawn(ros_launch_resolve_cmd(env).args(&args))
        .expect("failed to spawn ros-launch-resolve resolve");

    let status = proc.wait_with_timeout(std::time::Duration::from_secs(60));
    assert!(
        status.success(),
        "ros-launch-resolve resolve (parser={parser}) failed for {package_or_path}"
    );

    let data = std::fs::read_to_string(&output_path).expect("failed to read system_model.yaml");
    let model: serde_json::Value =
        serde_yaml_ng::from_str(&data).expect("failed to parse system_model.yaml");
    (model, tmp)
}

/// Run `scripts/compare_models.py` on two SystemModel YAML files.
///
/// Returns `(success, output)` where `success` is true when the script
/// exits 0 (models are functionally equivalent) and `output` is the
/// combined stdout+stderr for diagnostic printing on failure.
pub fn compare_models(rust_model: &Path, python_model: &Path) -> (bool, String) {
    let script = repo_root().join("scripts/compare_models.py");
    assert!(script.is_file(), "compare_models.py not found");

    let output = Command::new("python3")
        .arg(&script)
        .arg(rust_model)
        .arg(python_model)
        .output()
        .expect("failed to run compare_models.py");

    let combined = format!(
        "{}\n{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr),
    );
    (output.status.success(), combined)
}

/// Wait until the cmdline file count in `play_log_dir` reaches `expected` or
/// stabilizes, up to `timeout`.
pub fn wait_for_processes(play_log_dir: &Path, expected: usize, timeout: std::time::Duration) {
    let start = std::time::Instant::now();
    let poll_interval = std::time::Duration::from_secs(2);
    let mut prev_count = 0usize;
    let mut stable_polls = 0u32;

    while start.elapsed() < timeout {
        std::thread::sleep(poll_interval);
        let actual = count_cmdline_files(play_log_dir);

        eprintln!(
            "  {:>3}s: {}/{} processes",
            start.elapsed().as_secs(),
            actual,
            expected
        );

        if actual == prev_count && actual > 0 {
            stable_polls += 1;
        } else {
            stable_polls = 0;
        }
        prev_count = actual;

        // Stabilized for 3 consecutive polls
        if stable_polls >= 3 {
            break;
        }

        // Reached expected count and confirmed once
        if actual >= expected && stable_polls >= 1 {
            break;
        }
    }
}

// ---------------------------------------------------------------------------
// RT scheduling privilege
// ---------------------------------------------------------------------------

/// Path to the RT helper that actually performs the scheduling syscalls.
pub fn rt_helper_bin() -> PathBuf {
    repo_root().join("install/play_launch/lib/play_launch/play_launch_rt_helper")
}

/// Does `cap` sit in a file's permitted capability set?
///
/// The CPU partition helper of the install.
pub fn partition_helper_bin() -> PathBuf {
    repo_root().join("install/play_launch/lib/play_launch/play_launch_partition_helper")
}

/// Why this host cannot give a launch CPUs of its own, if it cannot.
pub fn no_cpu_partition() -> Option<String> {
    if !file_has_cap(&partition_helper_bin(), 1) {
        return Some("needs `play_launch setcap --partition-cpus`".into());
    }
    let isolated = std::fs::read_to_string("/sys/devices/system/cpu/isolated").unwrap_or_default();
    (!isolated.trim().is_empty()).then(|| format!("CPUs {} are isolated at boot", isolated.trim()))
}

/// Reads the `security.capability` xattr directly rather than shelling out to
/// `getcap(8)`, which is not installed everywhere. Layout (`struct
/// vfs_cap_data`, revision 2): `magic_etc` u32, then `permitted`/`inheritable`
/// u32 pairs for capabilities 0-31 and 32-63, all little-endian.
fn file_has_cap(path: &Path, cap: usize) -> bool {
    use std::os::unix::ffi::OsStrExt;

    let Ok(c_path) = std::ffi::CString::new(path.as_os_str().as_bytes()) else {
        return false;
    };
    let name = c"security.capability";

    let mut buf = [0u8; 64];
    // SAFETY: both pointers are valid NUL-terminated C strings; `buf` is a
    // valid writable buffer of the length passed.
    let len = unsafe {
        libc::getxattr(
            c_path.as_ptr(),
            name.as_ptr(),
            buf.as_mut_ptr() as *mut libc::c_void,
            buf.len(),
        )
    };
    let at = 4 + cap / 32 * 8;
    if (len as usize) < at + 4 || len < 0 {
        return false;
    }
    let permitted = u32::from_le_bytes(buf[at..at + 4].try_into().unwrap());
    permitted & (1 << (cap % 32)) != 0
}

/// The installed CPU-watch helper can load its program: `CAP_PERFMON` (38) and
/// `CAP_BPF` (39), granted by `just setcap`.
pub fn host_can_watch_cpus() -> bool {
    let helper = repo_root().join("install/play_launch/lib/play_launch/play_launch_bpf_helper");
    file_has_cap(&helper, 38) && file_has_cap(&helper, 39)
}

/// Can RT scheduling actually be applied on this host?
///
/// Two ways it can be true, and the test process's own capability set is only
/// one of them:
///
/// 1. the test process itself holds `CAP_SYS_NICE`, as root usually does, but
///    not in a container, where CI runs;
/// 2. **the installed `play_launch_rt_helper` carries the file capability** —
///    which is the normal, documented state after `just setcap`.
///
/// Case 2 is the one that matters and the one a `/proc/self/status` check
/// misses entirely: play_launch delegates every scheduling syscall to the
/// helper, so it is the helper's capability that decides whether
/// `--sched-apply strict` aborts. A guard that inspects only the test
/// process concludes "unprivileged" on a correctly set-up machine, and then
/// asserts an abort that will never come — which is a hang, not a skip.
pub fn host_can_apply_rt_sched() -> bool {
    if file_has_cap(&rt_helper_bin(), 23) {
        return true;
    }

    const CAP_SYS_NICE: u64 = 23;
    let Ok(status) = std::fs::read_to_string("/proc/self/status") else {
        return false;
    };
    for line in status.lines() {
        if let Some(hex) = line.strip_prefix("CapEff:")
            && let Ok(mask) = u64::from_str_radix(hex.trim(), 16)
        {
            return (mask & (1 << CAP_SYS_NICE)) != 0;
        }
    }
    false
}

/// The CPUs this process may use, in order. A node pinned to any other is
/// refused (`EINVAL`) or not reported: a host with SMT off has gaps in its
/// numbers (0, 2, 4, ...), and `isolcpus` takes CPUs out of this set.
pub fn usable_cpus() -> Vec<usize> {
    // SAFETY: a zeroed set is valid, and the kernel fills it.
    let set = unsafe {
        let mut set: libc::cpu_set_t = std::mem::zeroed();
        let size = std::mem::size_of::<libc::cpu_set_t>();
        assert_eq!(libc::sched_getaffinity(0, size, &mut set), 0);
        set
    };
    (0..libc::CPU_SETSIZE as usize)
        // SAFETY: the index is below CPU_SETSIZE.
        .filter(|&c| unsafe { libc::CPU_ISSET(c, &set) })
        .collect()
}

/// A test's work directory that survives the test's failure (#310).
///
/// Made under `<repo>/tmp/test-work/` and deleted when the test passes, like
/// a `TempDir`. When the test panics, it is moved to
/// `<repo>/tmp/test-failures/<label>-<unix ms>/` instead, and the path is
/// printed, so the run's `play_log` (each member's `out` and `err`,
/// `play_launch.log`) and anything else the test wrote can be read after.
/// Declare it before the processes that write into it, so that they are
/// stopped (dropped) first.
pub struct WorkDir {
    dir: Option<tempfile::TempDir>,
    label: String,
}

impl WorkDir {
    pub fn new(label: &str) -> Self {
        let parent = repo_root().join("tmp/test-work");
        std::fs::create_dir_all(&parent)
            .unwrap_or_else(|e| panic!("cannot create {}: {e}", parent.display()));
        let dir = tempfile::Builder::new()
            .prefix(&format!("{label}-"))
            .tempdir_in(&parent)
            .unwrap_or_else(|e| panic!("cannot create a work dir in {}: {e}", parent.display()));
        Self {
            dir: Some(dir),
            label: label.to_string(),
        }
    }

    pub fn path(&self) -> &Path {
        self.dir.as_ref().expect("the work dir").path()
    }

    /// Where a failed test's directory is moved.
    fn kept_path(&self) -> PathBuf {
        let ms = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_millis())
            .unwrap_or_default();
        repo_root()
            .join("tmp/test-failures")
            .join(format!("{}-{ms}", self.label))
    }
}

impl Drop for WorkDir {
    fn drop(&mut self) {
        if !std::thread::panicking() {
            return;
        }
        let Some(dir) = self.dir.take() else {
            return;
        };
        let here = dir.keep();
        let there = self.kept_path();
        let kept = match there
            .parent()
            .map(std::fs::create_dir_all)
            .transpose()
            .and_then(|_| std::fs::rename(&here, &there))
        {
            Ok(()) => there,
            Err(_) => here,
        };
        eprintln!("kept the failed test's work dir: {}", kept.display());
    }
}

/// Write what the ROS graph looked like into `work/discovery.txt`, for a
/// test whose participants never matched before its deadline (#310, #330,
/// #356). Call it at the deadline, BEFORE stopping the launch, with the
/// `Command` that started it (its `ROS_DOMAIN_ID` and RMW are used) and the
/// topics the test waited on.
///
/// It records `ros2 topic info -v` for each topic and `ros2 node list`, both
/// `--no-daemon` on the test's domain; the domain; which processes hold the
/// domain's lock under `tmp/ros_domains/` (see [`next_domain_id`]); and every
/// process of this user whose environment names that domain, which is how a
/// process outside the suite, which takes no lock, shows up. Best effort:
/// each `ros2` call is bounded to 20 s, and a failure is written, never
/// raised.
pub fn record_discovery(work: &Path, cmd: &Command, topics: &[&str]) {
    use std::fmt::Write as _;
    let env_of = |name: &str| {
        cmd.get_envs()
            .find(|(k, _)| *k == name)
            .and_then(|(_, v)| v)
            .map(|v| v.to_string_lossy().into_owned())
    };
    let domain = env_of("ROS_DOMAIN_ID").unwrap_or_else(|| "(unset)".to_string());
    let mut out = String::new();
    let _ = writeln!(out, "ROS_DOMAIN_ID={domain}");
    let _ = writeln!(
        out,
        "RMW_IMPLEMENTATION={}",
        env_of("RMW_IMPLEMENTATION").unwrap_or_else(|| "(default)".to_string())
    );

    let ros2 = |args: &[&str]| -> String {
        let mut c = Command::new("ros2");
        for (k, v) in cmd.get_envs() {
            match v {
                Some(v) => c.env(k, v),
                None => c.env_remove(k),
            };
        }
        c.args(args).arg("--no-daemon");
        c.stdout(std::process::Stdio::piped());
        c.stderr(std::process::Stdio::piped());
        let Ok(mut child) = c.spawn() else {
            return "(could not run ros2)\n".to_string();
        };
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(20);
        loop {
            match child.try_wait() {
                Ok(Some(_)) => break,
                Ok(None) if std::time::Instant::now() < deadline => {
                    std::thread::sleep(std::time::Duration::from_millis(100))
                }
                _ => {
                    let _ = child.kill();
                    let _ = child.wait();
                    return "(timed out after 20 s)\n".to_string();
                }
            }
        }
        match child.wait_with_output() {
            Ok(o) => format!(
                "{}{}",
                String::from_utf8_lossy(&o.stdout),
                String::from_utf8_lossy(&o.stderr)
            ),
            Err(e) => format!("({e})\n"),
        }
    };
    for t in topics {
        let _ = writeln!(
            out,
            "\n$ ros2 topic info -v {t}\n{}",
            ros2(&["topic", "info", "-v", t])
        );
    }
    let _ = writeln!(out, "\n$ ros2 node list\n{}", ros2(&["node", "list"]));

    // Who holds this domain's lock: /proc/locks names the inode.
    let lock = repo_root().join(format!("tmp/ros_domains/{domain}.lock"));
    let _ = writeln!(out, "\nholders of {}:", lock.display());
    if let Ok(meta) = std::fs::metadata(&lock) {
        use std::os::unix::fs::MetadataExt;
        let ino = meta.ino();
        for line in std::fs::read_to_string("/proc/locks")
            .unwrap_or_default()
            .lines()
        {
            let f: Vec<&str> = line.split_whitespace().collect();
            // "1: FLOCK  ADVISORY  WRITE 1234 08:02:5678 0 EOF"
            if let (Some(pid), Some(dev_ino)) = (f.get(4), f.get(5))
                && dev_ino.rsplit(':').next() == Some(&ino.to_string())
            {
                let _ = writeln!(out, "  pid {pid} {}", describe_pid(pid));
            }
        }
    } else {
        let _ = writeln!(out, "  (no lock file)");
    }

    // Who else is on this domain, lock or no lock.
    let _ = writeln!(
        out,
        "\nprocesses whose environment has ROS_DOMAIN_ID={domain}:"
    );
    let needle = format!("ROS_DOMAIN_ID={domain}");
    if let Ok(entries) = std::fs::read_dir("/proc") {
        for e in entries.flatten() {
            let pid = e.file_name().to_string_lossy().into_owned();
            if !pid.bytes().all(|b| b.is_ascii_digit()) {
                continue;
            }
            let Ok(environ) = std::fs::read(e.path().join("environ")) else {
                continue;
            };
            if environ.split(|b| *b == 0).any(|kv| kv == needle.as_bytes()) {
                let _ = writeln!(out, "  pid {pid} {}", describe_pid(&pid));
            }
        }
    }
    let path = work.join("discovery.txt");
    if std::fs::write(&path, &out).is_ok() {
        eprintln!("discovery state written to {}", path.display());
    }
}

/// A process's command line, shortened, for [`record_discovery`].
fn describe_pid(pid: &str) -> String {
    let cmdline = std::fs::read(format!("/proc/{pid}/cmdline")).unwrap_or_default();
    let mut s: String = cmdline
        .split(|b| *b == 0)
        .map(|a| String::from_utf8_lossy(a).into_owned())
        .collect::<Vec<_>>()
        .join(" ");
    if s.len() > 160 {
        s.truncate(160);
        s.push('…');
    }
    s
}
