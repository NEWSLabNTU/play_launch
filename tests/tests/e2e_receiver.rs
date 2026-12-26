//! The E2E receiving side through play_launch
//! (`docs/design/e2e-receiver.md`, `src/play_launch_e2e/src/receiver.rs`).
//!
//! Every process runs the fault-injection build of the library with
//! `PLAY_LAUNCH_E2E_FAULT=crc` every 5th frame, so each publisher's frames
//! 5, 10, 15, ... (1-based) carry a broken CRC. Each receiver must then call
//! exactly those samples `refused` (`crc_mismatch`), the sample after each
//! one `valid` with `lost = 1` (a refusal does not move the counter), and
//! every other sample `valid`. The receivers: an rclpy listener reading
//! `play_launch_e2e_last_verdict` in its callback, an rclrs listener reading
//! `play_launch_e2e_verdict_of` (rclrs runs a callback after its take), and
//! the stock C++ listener, judged through the status topic.

use std::{
    path::{Path, PathBuf},
    process::Stdio,
    time::Duration,
};

use play_launch_tests::{fixtures, process::ManagedProcess};

const EVERY: usize = 5;

fn fault_so() -> PathBuf {
    let so = fixtures::repo_root()
        .join("src/play_launch_e2e/target/release/libplay_launch_e2e_fault.so");
    assert!(
        so.is_file(),
        "{} not found. Run `just build-e2e` first.",
        so.display()
    );
    so
}

/// The rclrs fixture (`src/play_launch/examples/e2e_rclrs_listener.rs`),
/// when built.
fn rclrs_listener() -> Option<PathBuf> {
    let root = fixtures::repo_root();
    [
        "build/.cargo_target/play_launch/release/examples/e2e_rclrs_listener",
        "target/release/examples/e2e_rclrs_listener",
    ]
    .iter()
    .map(|p| root.join(p))
    .find(|p| p.is_file())
}

fn out_of(log: &Path, member: &str) -> String {
    std::fs::read_to_string(log.join("node").join(member).join("out")).unwrap_or_default()
}

/// Check one receiver's verdict lines; a description of what is wrong.
///
/// A `no_frame` is an honest verdict for a frame that arrived after
/// `match_wait`, which a loaded machine (`just test-all` runs suites in
/// parallel) can make happen; up to 2% of the samples may read it, and the
/// sequence is judged over the rest.
fn judge(name: &str, text: &str) -> Result<usize, String> {
    let all: Vec<&str> = text.lines().filter(|l| l.starts_with("verdict ")).collect();
    // Before the companion is matched, a sample may arrive with no frame.
    let start = all
        .iter()
        .position(|l| !l.starts_with("verdict no_frame"))
        .ok_or_else(|| format!("{name}: no verdict other than no_frame: {all:?}"))?;
    let all = &all[start..];
    let late = all
        .iter()
        .filter(|l| l.starts_with("verdict no_frame"))
        .count();
    if late > (all.len() / 50).max(2) {
        return Err(format!(
            "{name}: {late} of {} samples had no frame",
            all.len()
        ));
    }
    let lines: Vec<&str> = all
        .iter()
        .copied()
        .filter(|l| !l.starts_with("verdict no_frame"))
        .collect();
    if lines.len() < 3 * EVERY {
        return Err(format!("{name}: only {} verdicts: {lines:?}", lines.len()));
    }
    let mut refused = 0;
    // The receiver measures a gap from the last frame it accepted. A refused
    // frame's counter is not trusted, so before the first valid frame there
    // is nothing to measure from, and that frame reads lost=0 even after a
    // refusal (#126: under load the companion matched just as a faulted
    // frame arrived).
    let mut accepted = false;
    for (i, l) in lines.iter().enumerate() {
        let prev_refused = i > 0 && lines[i - 1].starts_with("verdict refused");
        let ok = if l.starts_with("verdict refused") {
            refused += 1;
            l.contains("fault=3") || l.contains("fault=CrcMismatch")
        } else if l.starts_with("verdict valid") {
            let gap = prev_refused && accepted;
            accepted = true;
            l.contains(if gap { "lost=1" } else { "lost=0" })
        } else {
            false
        };
        if !ok {
            return Err(format!(
                "{name}: line {i} '{l}' (after '{}')",
                if i > 0 { lines[i - 1] } else { "" }
            ));
        }
    }
    let want = lines.len() / EVERY;
    if refused + 1 < want || refused > want + 1 {
        return Err(format!(
            "{name}: {refused} refused of {} samples, expected about {want}",
            lines.len()
        ));
    }
    Ok(lines.len())
}

/// #126: CI's verdicts when the first framed sample is a faulted one. The
/// first valid frame after it has no earlier frame to measure a gap from.
#[test]
fn the_first_valid_frame_after_a_refusal_measures_no_gap() {
    let mut text = String::from(
        "verdict no_frame\n\
         verdict refused fault=3 counter=0 lost=0 late=0\n\
         verdict valid fault=0 counter=5 lost=0 late=0\n",
    );
    for counter in 6..=20u32 {
        // Frames 5, 10, 15, ... (1-based) are faulted: counters 9, 14, 19.
        if counter % 5 == 4 {
            text.push_str("verdict refused fault=3 counter=0 lost=0 late=0\n");
        } else {
            let lost = u32::from(counter % 5 == 0);
            text.push_str(&format!(
                "verdict valid fault=0 counter={counter} lost={lost} late=0\n"
            ));
        }
    }
    judge("rclpy", &text).unwrap();
    // After a valid frame, a refusal still means the next one lost one.
    let wrong = text.replace("counter=10 lost=1", "counter=10 lost=0");
    assert!(judge("rclpy", &wrong).is_err());
}

fn run(rmw: Option<&str>) {
    let env = fixtures::install_env();
    // Kept under tmp/test-failures/ when the test fails (#310).
    let work = fixtures::WorkDir::new(&format!("e2e_receiver-{}", rmw.unwrap_or("default")));
    std::fs::write(
        work.path().join("e2e_topics.yaml"),
        "topics:\n  /diag: { data_id: 0x0201, max_latency: 500ms }\n  /chatter: { data_id: 0x0202, max_latency: 500ms }\nmatch_wait: 20ms\n",
    )
    .unwrap();
    let config = work.path().join("play_launch.yaml");
    std::fs::write(
        &config,
        format!(
            "e2e:\n  config: e2e_topics.yaml\n  library: {}\n",
            fault_so().display()
        ),
    )
    .unwrap();
    let rclrs = rclrs_listener();
    if rclrs.is_none() {
        eprintln!(
            "SKIP: rclrs listener not built (cargo build --release --example e2e_rclrs_listener in src/play_launch); checking rclpy and C++ only"
        );
    }

    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work.path());
    cmd.args([
        "launch",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        "--interception",
        "off",
        "--config",
        config.to_str().unwrap(),
    ]);
    cmd.arg(
        fixtures::test_workspace_path("simple_test")
            .join("launch/e2e_receiver.launch.xml")
            .to_str()
            .unwrap(),
    );
    if let Some(b) = &rclrs {
        cmd.arg(format!("rclrs_listener:={}", b.display()));
    }
    cmd.env("PLAY_LAUNCH_E2E_FAULT", "crc");
    cmd.env("PLAY_LAUNCH_E2E_FAULT_EVERY", EVERY.to_string());
    if let Some(r) = rmw {
        cmd.env("RMW_IMPLEMENTATION", r);
    }
    // play_launch's own output, kept with the work dir on a failure.
    cmd.stdout(std::fs::File::create(work.path().join("play_launch.stdout")).unwrap());
    cmd.stderr(std::fs::File::create(work.path().join("play_launch.stderr")).unwrap());
    let mut proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let log = work.path().join("play_log/latest");
    // Judge what the receivers have written so far, until every one has
    // enough or the deadline passes (#74). It used to sleep a fixed 15 s,
    // which under the full suite's load sometimes ended before the companions
    // had matched, so every receiver had seen only `no_frame`.
    let deadline = std::time::Instant::now() + Duration::from_secs(60);
    let failures = loop {
        std::thread::sleep(Duration::from_secs(1));
        let failures = failures_in(&log, rclrs.is_some());
        if failures.is_empty() || std::time::Instant::now() > deadline {
            break failures;
        }
    };
    if !failures.is_empty() {
        // Whether the companions and listeners ever matched (#310).
        fixtures::record_discovery(
            work.path(),
            &cmd,
            &["/diag", "/chatter", "/si/e2e/diag", "/si/e2e/chatter"],
        );
    }
    proc.terminate(Duration::from_secs(30));
    assert!(
        failures.is_empty(),
        "{}: {}",
        rmw.unwrap_or("default RMW"),
        failures.join("\n")
    );
}

/// What is wrong with the receivers' verdicts in the run at `log`, so far.
fn failures_in(log: &Path, rclrs: bool) -> Vec<String> {
    let mut failures = Vec::new();
    match judge("rclpy", &out_of(log, "e2e_py_listener")) {
        Ok(n) => eprintln!("rclpy: {n} samples judged"),
        Err(e) => failures.push(e),
    }
    if rclrs {
        match judge("rclrs", &out_of(log, "e2e_rclrs_listener")) {
            Ok(n) => eprintln!("rclrs: {n} samples judged"),
            Err(e) => failures.push(e),
        }
    }
    // The C++ listener on /chatter (1 Hz): its refusals reach the status
    // topic as JSON naming the node, the topic and the fault.
    let status = out_of(log, "e2e_status");
    let cpp_refused = status
        .lines()
        .filter(|l| {
            l.contains("\"node\":\"/e2e_listener\"")
                && l.contains("\"topic\":\"/chatter\"")
                && l.contains("\"verdict\":\"refused\"")
                && l.contains("\"fault\":\"crc_mismatch\"")
                && l.contains("\"v\":1")
        })
        .count();
    if cpp_refused == 0 {
        failures.push(format!(
            "C++: no refused verdict for /e2e_listener on the status topic:\n{status}"
        ));
    }
    failures
}

#[test]
fn every_receiver_names_exactly_the_faulted_frames() {
    run(None);
}

/// The same under Cyclone DDS, which writes its padding as zeros where
/// Fast DDS leaves it uninitialized.
#[test]
fn every_receiver_names_exactly_the_faulted_frames_under_cyclone() {
    let env = fixtures::install_env();
    let have = std::process::Command::new("ros2")
        .envs(&env)
        .args(["pkg", "prefix", "rmw_cyclonedds_cpp"])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .is_ok_and(|s| s.success());
    if !have {
        eprintln!("SKIP: rmw_cyclonedds_cpp is not installed");
        return;
    }
    run(Some("rmw_cyclonedds_cpp"));
}

/// The same under rmw_zenoh_cpp, with a router of the test's own.
#[test]
fn every_receiver_names_exactly_the_faulted_frames_under_zenoh() {
    let env = fixtures::install_env();
    let have = std::process::Command::new("ros2")
        .envs(&env)
        .args(["pkg", "prefix", "rmw_zenoh_cpp"])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .is_ok_and(|s| s.success());
    if !have {
        eprintln!("SKIP: rmw_zenoh_cpp is not installed");
        return;
    }
    let mut router = std::process::Command::new("ros2");
    fixtures::apply_test_env(&mut router, &env);
    router
        .args(["run", "rmw_zenoh_cpp", "rmw_zenohd"])
        .env("RMW_IMPLEMENTATION", "rmw_zenoh_cpp")
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    let mut router = ManagedProcess::spawn(&mut router).expect("spawn rmw_zenohd");
    std::thread::sleep(Duration::from_secs(2));
    run(Some("rmw_zenoh_cpp"));
    router.terminate(Duration::from_secs(5));
}
