//! A link's clock offset bound (ε, rlm #108) reaches a real run through the
//! model (#99). The platform file states `measured.<target>.clock_offset`
//! for the link a lossless topic's subscriber names; `launch` resolves it
//! into the model's link contract, and the run-time engine reads it from
//! there.
//!
//! The subscriber's `max_latency` is 1 us, so every take is past it. With
//! no ε each take is late, which a `lossless` topic counts as lost
//! (`lossless-runtime`). With ε = 2 s each take is within ε of the bound,
//! on time or late depending on how the clocks differ, so the bound is
//! unverified (`lossless-unverified`) and nothing is reported lost.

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

/// Publishes only once the subscriber has matched. The engine reports a
/// topic's first `lossless-runtime` breach and holds the rest, so a sample
/// sent before the match, never taken, would hide the late takes this test
/// reads.
const PUB: &str = r#"import time
import rclpy
from rcl_interfaces.msg import Log
rclpy.init()
node = rclpy.create_node("eps_pub")
pub = node.create_publisher(Log, "/eps", 10)
def send():
    m = Log()
    m.stamp = node.get_clock().now().to_msg()
    pub.publish(m)
while pub.get_subscription_count() == 0:
    time.sleep(0.02)
# The subscriber's side of the match can follow the publisher's.
time.sleep(0.5)
node.create_timer(0.05, send)
rclpy.spin(node)
"#;

const SUB: &str = r#"import rclpy
from rcl_interfaces.msg import Log
rclpy.init()
node = rclpy.create_node("eps_sub")
node.create_subscription(Log, "/eps", lambda m: None, 10)
rclpy.spin(node)
"#;

/// The rule ids of the violations for a late take, and the launcher's log,
/// from a run whose
/// platform file states ε `offset` (or none) for the link.
fn run(offset: Option<&str>, tag: &str) -> Option<(Vec<String>, String)> {
    let env = fixtures::install_env();
    if env.is_empty() {
        eprintln!("SKIP: clock_offset/{tag}: ROS env not available");
        return None;
    }
    let Some(so) = interception_so_path() else {
        eprintln!("SKIP: clock_offset/{tag}: run `just build-interception` first");
        return None;
    };
    let work = tempfile::TempDir::new().expect("tempdir");
    let write = |name: &str, text: &str| {
        let path = work.path().join(name);
        std::fs::write(&path, text).unwrap();
        path
    };
    let publisher = write("eps_pub.py", PUB);
    let subscriber = write("eps_sub.py", SUB);
    let launch = write(
        "eps.launch.xml",
        &format!(
            r#"<launch>
  <node pkg="demo_nodes_cpp" exec="talker" name="eps_pub" launch-prefix="python3 {}"/>
  <node pkg="demo_nodes_cpp" exec="talker" name="eps_sub" launch-prefix="python3 {}"/>
</launch>"#,
            publisher.display(),
            subscriber.display()
        ),
    );
    write(
        "eps.contract.yaml",
        "nodes:\n  eps_pub:\n    pub: { eps: {} }\n  \
         eps_sub:\n    sub: { eps: { max_latency: 1us, link: lan } }\n\
         links:\n  lan: { max_transport: 500ns, clock: synced }\n\
         topics:\n  /eps:\n    type: rcl_interfaces/msg/Log\n    lossless: true\n    \
         pub: [eps_pub/eps]\n    sub: [eps_sub/eps]\n",
    );
    let measured = offset.map_or_else(String::new, |eps| {
        format!(
            "measured:\n  posix:\n    clock_offset:\n      lan: {{ max: {eps}, source: stated, \
             run: test }}\n"
        )
    });
    write(
        "eps.system.posix.yaml",
        &format!("target: posix\npriority_assignment: manual\n{measured}"),
    );

    let mut cmd = Command::new(fixtures::play_launch_bin());
    cmd.env_clear();
    cmd.envs(&env);
    cmd.env("ROS_DOMAIN_ID", fixtures::next_domain_id().to_string());
    cmd.current_dir(work.path());
    cmd.args([
        "launch",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        "--enforce-rules",
        "warn",
    ]);
    cmd.arg(&launch);
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", &so);
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let log = work.path().join("play_log/latest");
    fixtures::wait_for_processes(&log, 2, Duration::from_secs(15));
    std::thread::sleep(Duration::from_secs(6));
    drop(proc);
    std::thread::sleep(Duration::from_millis(800));

    let text = std::fs::read_to_string(log.join("play_launch.log")).unwrap_or_default();
    // The run must have carried messages, or "nothing lost" passes for
    // nothing.
    let endpoints =
        std::fs::read_to_string(log.join("interception/endpoints.tsv")).unwrap_or_default();
    assert!(
        endpoints.contains("/eps_sub\tsub\t/eps"),
        "{tag}: the subscriber never subscribed:\n{endpoints}\n{text}"
    );
    let rules = std::fs::read_to_string(log.join("runtime_violations.jsonl"))
        .unwrap_or_default()
        .lines()
        .filter_map(|l| serde_json::from_str::<serde_json::Value>(l).ok())
        // Only the late takes: a sample never taken (one published before
        // the subscription matched) is lost whatever ε is.
        .filter(|v| {
            v["message"]
                .as_str()
                .is_some_and(|m| m.contains("past its max_latency"))
        })
        .map(|v| v["rule_id"].as_str().unwrap_or_default().to_string())
        .collect();
    Some((rules, text))
}

#[test]
fn a_links_clock_offset_reaches_the_run_through_the_model() {
    let Some((rules, log)) = run(None, "no_offset") else {
        return;
    };
    assert!(
        rules.iter().any(|r| r == "lossless-runtime"),
        "with no clock offset every take past 1 us is late, so lost: {rules:?}\n{log}"
    );

    let Some((rules, log)) = run(Some("2s"), "offset") else {
        return;
    };
    assert!(
        !rules.iter().any(|r| r == "lossless-runtime"),
        "within the clock offset a take is undecided, never lost: {rules:?}\n{log}"
    );
    assert!(
        log.contains("lossless-unverified"),
        "the undecided takes leave the bound unverified:\n{log}"
    );
}
