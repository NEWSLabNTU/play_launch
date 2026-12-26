//! E2E protection through play_launch (`e2e:` in `--config`,
//! `src/play_launch_e2e`).
//!
//! A C++ node, a Python node and a composable each publish one protected
//! topic. `scripts/e2e_verify.py` subscribes to each companion and checks
//! every frame without the library's code: the header layout, the CRC by
//! zlib, the length, the counter sequence, the timestamp against the wall
//! clock, and that the payload deserializes as the original type. Run under
//! `observable` with the interceptor on (both preloads, in order) and under
//! `isolated` (the composable in a forked `component_node`), and once with no
//! `e2e:` section at all: the contract states each topic's Data ID
//! (`topics.<t>.e2e`, rlm v0.3.63) and the platform file its carrier.

use play_launch_tests::{fixtures, process::ManagedProcess};
use std::{
    path::{Path, PathBuf},
    time::Duration,
};

/// How long each companion's verifier waits for its frames, seconds.
const VERIFY_DEADLINE_S: &str = "90";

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

/// The launch file copied beside a contract protecting every topic and a
/// platform file carrying each as `carrier` (rlm v0.3.63). Returns the
/// launch file and the platform file.
fn write_contract(dir: &Path, carrier: &str) -> (PathBuf, PathBuf) {
    let launch = dir.join("e2e_protection.launch.xml");
    std::fs::copy(
        fixtures::test_workspace_path("simple_test").join("launch/e2e_protection.launch.xml"),
        &launch,
    )
    .unwrap();
    let topics: String = TOPICS
        .iter()
        .map(|(t, _, id)| {
            format!("  {t}:\n    type: std_msgs/msg/String\n    e2e: {{ data_id: {id} }}\n    external: sub\n")
        })
        .collect();
    std::fs::write(
        dir.join("e2e_protection.contract.yaml"),
        format!("topics:\n{topics}"),
    )
    .unwrap();
    let carried: String = TOPICS
        .iter()
        .map(|(t, _, _)| format!("    {t}: {{ e2e: {{ carrier: {carrier} }} }}\n"))
        .collect();
    let platform = dir.join("e2e.system.posix.yaml");
    std::fs::write(
        &platform,
        format!("target: posix\npriority_assignment: manual\nrealization:\n  topics:\n{carried}"),
    )
    .unwrap();
    (launch, platform)
}

/// Where the protection comes from.
enum Source {
    /// The `e2e:` section of `--config`, with the interceptor on or off.
    Config { interception: bool },
    /// The contract and platform file alone, with no `e2e:` section.
    Contract,
}

fn run(container_mode: &str, source: Source) -> fixtures::WorkDir {
    let env = fixtures::install_env();
    let verify = fixtures::test_workspace_path("simple_test").join("scripts/e2e_verify.py");
    // Kept under tmp/test-failures/ when the test fails (#310).
    let work = fixtures::WorkDir::new(&format!("e2e_protection-{container_mode}"));

    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work.path());
    cmd.args([
        "launch",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        "--container-mode",
        container_mode,
    ]);
    let launch = match source {
        Source::Config { interception } => {
            let config = write_configs(work.path(), interception, &e2e_so());
            cmd.args(["--config", config.to_str().unwrap()]);
            fixtures::test_workspace_path("simple_test").join("launch/e2e_protection.launch.xml")
        }
        Source::Contract => {
            let (launch, platform) = write_contract(work.path(), "companion");
            cmd.args(["--sched", platform.to_str().unwrap()]);
            // No `e2e:` section names the library; it is found as the
            // interceptor is.
            cmd.env("PLAY_LAUNCH_E2E_SO", e2e_so());
            launch
        }
    };
    cmd.arg(launch.to_str().unwrap());
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", interception_so());
    // play_launch's own output, kept with the work dir on a failure.
    cmd.stdout(std::fs::File::create(work.path().join("play_launch.stdout")).unwrap());
    cmd.stderr(std::fs::File::create(work.path().join("play_launch.stderr")).unwrap());
    let domain = cmd
        .get_envs()
        .find(|(k, _)| *k == "ROS_DOMAIN_ID")
        .and_then(|(_, v)| v)
        .unwrap()
        .to_owned();
    let mut proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");

    // The verifiers run together (#310): one after another, a topic with no
    // publisher waited its whole deadline before the next began, and three
    // deadlines plus the shutdown passed nextest's 180 s, which kills the
    // test with no message instead of failing it.
    let verifiers: Vec<(String, std::process::Child)> = TOPICS
        .iter()
        .map(|(topic, ty, id)| {
            let companion = format!("/si/e2e{topic}");
            let mut v = std::process::Command::new("python3");
            fixtures::apply_test_env(&mut v, &env);
            v.env("ROS_DOMAIN_ID", &domain);
            // Each verifier starts with the launch, so its deadline also
            // covers the nodes coming up, which under a full suite's load
            // took longer than the script's own 30 s (0/5 frames). A
            // verifier ends as soon as its frames pass, so a longer deadline
            // costs nothing when the launch is quick.
            v.args([
                verify.to_str().unwrap(),
                &companion,
                ty,
                id,
                "5",
                VERIFY_DEADLINE_S,
            ]);
            v.stdout(std::process::Stdio::piped());
            (companion, v.spawn().expect("run e2e_verify.py"))
        })
        .collect();
    let mut failures = Vec::new();
    for (companion, child) in verifiers {
        let out = child.wait_with_output().expect("wait for e2e_verify.py");
        let text = String::from_utf8_lossy(&out.stdout).into_owned();
        if !out.status.success() {
            failures.push(format!("{companion}: {}", text.trim()));
        }
    }
    proc.terminate(Duration::from_secs(30));
    // What the launch said about its own startup: a composable that never
    // loaded leaves its companion without frames (#310).
    let startup: Vec<String> =
        std::fs::read_to_string(work.path().join("play_log/latest/play_launch.log"))
            .unwrap_or_default()
            .lines()
            .filter(|l| l.contains("Startup shortfall") || l.contains("Failed member"))
            .map(str::to_owned)
            .collect();
    assert!(
        failures.is_empty(),
        "{container_mode}: companions failed the independent check:\n  {}\nstartup:\n  {}",
        failures.join("\n  "),
        startup.join("\n  ")
    );
    work
}

#[test]
fn every_publisher_kind_is_protected_under_observable_with_the_interceptor() {
    let work = run("observable", Source::Config { interception: true });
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
    run(
        "isolated",
        Source::Config {
            interception: false,
        },
    );
}

/// rlm v0.3.63: with no `e2e:` section, the contract's protected topics and
/// the platform file's `companion` carrier are enough; the run writes the
/// table it used.
#[test]
fn the_contract_alone_protects_its_topics() {
    let work = run("observable", Source::Contract);
    let table = work.path().join("play_log/latest/e2e_topics.yaml");
    let text =
        std::fs::read_to_string(&table).unwrap_or_else(|e| panic!("{}: {e}", table.display()));
    // The table is written as YAML, Data IDs in decimal.
    for (t, _, id) in TOPICS {
        let id = u16::from_str_radix(id.trim_start_matches("0x"), 16).unwrap();
        assert!(text.contains(&format!("{t}: {id}")), "{t} missing:\n{text}");
    }
}

/// A protected topic play_launch cannot carry refuses the launch before
/// anything is spawned: `native` is the transport's own header, which a
/// stock ROS 2 publisher does not have.
#[test]
fn a_native_carrier_refuses_the_launch() {
    let env = fixtures::install_env();
    let work = fixtures::WorkDir::new("e2e_protection-native_carrier");
    let (launch, platform) = write_contract(work.path(), "native");
    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work.path());
    cmd.args([
        "launch",
        "--disable-all",
        "--sched",
        platform.to_str().unwrap(),
        launch.to_str().unwrap(),
    ]);
    cmd.env("PLAY_LAUNCH_E2E_SO", e2e_so());
    let out = cmd.output().expect("run play_launch");
    let err = String::from_utf8_lossy(&out.stderr);
    assert!(!out.status.success(), "launched a topic it cannot carry");
    assert!(err.contains("cannot realize"), "{err}");
    assert!(
        !work.path().join("play_log/latest/node").exists(),
        "a node was spawned before the refusal"
    );
}

#[test]
fn a_configured_e2e_without_its_library_refuses_the_launch() {
    let env = fixtures::install_env();
    let launch =
        fixtures::test_workspace_path("simple_test").join("launch/e2e_protection.launch.xml");
    let work = fixtures::WorkDir::new("e2e_protection-no_library");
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
