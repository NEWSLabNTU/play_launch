//! The web UI's graph lists each node's endpoints as `ros2 node info` does
//! (phase 108, `docs/roadmap/phase-108-graph-view-v2.md`).
//!
//! Before phase 108 a node the launch file did not name listed nothing (its
//! launch key is not its ROS name, #0017), an action showed as its
//! `_action/*` parts, and no service had a server or a client in the graph
//! snapshot, so the node Topics tab never showed one. The fixture holds one
//! of each; every node's six lists are compared with
//! `ros2 node info --include-hidden`, which is what the snapshot carries
//! before the page filters hidden names.

use play_launch_tests::{fixtures, process::ManagedProcess};
use serde_json::Value;
use std::{
    collections::{BTreeMap, BTreeSet},
    process::{Command, Stdio},
    time::{Duration, Instant},
};

const NODES: [&str; 7] = [
    "/ge/adder",
    "/ge/clistener",
    "/ge/ctalker",
    "/ge/fib_server",
    "/ge/ge_container",
    "/ge/named_listener",
    "/ge/talker",
];

/// `ros2 node info` sections, by the snapshot's key for each.
const SECTIONS: [(&str, &str); 6] = [
    ("Publishers", "publishers"),
    ("Subscribers", "subscribers"),
    ("Service Servers", "servers"),
    ("Service Clients", "clients"),
    ("Action Servers", "action_servers"),
    ("Action Clients", "action_clients"),
];

fn get(base: &str, path: &str) -> Option<Value> {
    let out = Command::new("curl")
        .args(["-sf", "--max-time", "10", &format!("{base}{path}")])
        .output()
        .ok()?;
    serde_json::from_slice(&out.stdout).ok()
}

fn ros2(env: &BTreeMap<String, String>, args: &[&str]) -> String {
    let out = Command::new("ros2")
        .envs(env)
        .args(args)
        .output()
        .expect("ros2");
    String::from_utf8_lossy(&out.stdout).into_owned()
}

/// `ros2 node info <fqn> --include-hidden`, as section -> names.
fn node_info(env: &BTreeMap<String, String>, fqn: &str) -> BTreeMap<String, BTreeSet<String>> {
    let text = ros2(
        env,
        &["node", "info", fqn, "--no-daemon", "--include-hidden"],
    );
    let mut out: BTreeMap<String, BTreeSet<String>> = SECTIONS
        .iter()
        .map(|(_, k)| (k.to_string(), BTreeSet::new()))
        .collect();
    let mut current: Option<&str> = None;
    for line in text.lines() {
        if let Some(head) = line.strip_prefix("  ").and_then(|l| l.strip_suffix(':'))
            && !head.starts_with(' ')
        {
            current = SECTIONS.iter().find(|(h, _)| *h == head).map(|(_, k)| *k);
        } else if let (Some(k), Some(item)) = (current, line.strip_prefix("    ")) {
            let name = item.split(':').next().unwrap_or(item).trim().to_string();
            out.get_mut(k).unwrap().insert(name);
        }
    }
    out
}

fn snapshot_lists(node: &Value) -> BTreeMap<String, BTreeSet<String>> {
    SECTIONS
        .iter()
        .map(|(_, k)| {
            let names = node["endpoints"][k]
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_str().unwrap().to_string())
                .collect();
            (k.to_string(), names)
        })
        .collect()
}

#[test]
fn the_graph_lists_each_node_s_endpoints_as_ros2_node_info_does() {
    let env = fixtures::install_env();
    let launch =
        fixtures::test_workspace_path("simple_test").join("launch/graph_endpoints.launch.xml");
    let work_dir = tempfile::TempDir::new().unwrap();
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    // The same environment, ROS_DOMAIN_ID included, for the ros2 CLI.
    let ros_env: BTreeMap<String, String> = env
        .iter()
        .map(|(k, v)| (k.clone(), v.clone()))
        .chain(
            cmd.get_envs()
                .filter_map(|(k, v)| Some((k.to_str()?.to_string(), v?.to_str()?.to_string()))),
        )
        .collect();
    cmd.current_dir(work_dir.path());
    cmd.args([
        "launch",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-monitoring",
        "--disable-diagnostics",
        launch.to_str().unwrap(),
    ]);
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let _proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let base = format!("http://127.0.0.1:{port}");

    // Every node on the graph, and the snapshot agreeing with the CLI on
    // each, which can take a few rounds while discovery settles.
    // Under nextest's 60 s, so this assertion, with its diff, is what fails.
    let deadline = Instant::now() + Duration::from_secs(40);
    let mut last = String::new();
    loop {
        assert!(
            Instant::now() < deadline,
            "the graph never matched ros2 node info:\n{last}"
        );
        std::thread::sleep(Duration::from_secs(2));
        let Some(snap) = get(&base, "/api/graph") else {
            last = "no /api/graph".into();
            continue;
        };
        assert_eq!(snap["version"], 2);
        let nodes: BTreeMap<&str, &Value> = snap["nodes"]
            .as_array()
            .unwrap()
            .iter()
            .map(|n| (n["fqn"].as_str().unwrap(), n))
            .collect();
        let missing: Vec<&str> = NODES
            .iter()
            .copied()
            .filter(|f| !nodes.contains_key(f))
            .collect();
        if !missing.is_empty() {
            last = format!("not on the graph yet: {missing:?}");
            continue;
        }
        let mut diffs = Vec::new();
        for fqn in NODES {
            let cli = node_info(&ros_env, fqn);
            let web = snapshot_lists(nodes[fqn]);
            if cli != web {
                diffs.push(format!("{fqn}:\n  cli {cli:?}\n  web {web:?}"));
            }
        }
        if !diffs.is_empty() {
            last = diffs.join("\n");
            continue;
        }

        // The cases that were wrong.
        let talker = nodes["/ge/talker"];
        assert_eq!(talker["member_id"], "node:/ge/talker-1", "{talker}");
        assert_eq!(talker["matched_by"], "namespace", "{talker}");
        assert!(
            snapshot_lists(talker)["publishers"].contains("/ge/chatter"),
            "the unnamed node lists its publisher: {talker}"
        );
        assert_eq!(
            snapshot_lists(nodes["/ge/fib_server"])["action_servers"],
            BTreeSet::from(["/ge/fibonacci".to_string()])
        );
        let adder = snap["services"]
            .as_array()
            .unwrap()
            .iter()
            .find(|s| s["name"] == "/ge/add_two_ints")
            .expect("the service is listed");
        assert_eq!(adder["servers"], serde_json::json!(["/ge/adder"]));
        for c in ["/ge/ctalker", "/ge/clistener"] {
            assert_eq!(nodes[c]["role"], "composable");
            assert_eq!(nodes[c]["container"], "/ge/ge_container");
        }
        assert_eq!(nodes["/ge/ge_container"]["role"], "container");

        // The node tab's endpoint and the parameter calls reach the unnamed
        // node by its real name.
        let slice = get(&base, "/api/nodes/node:%2Fge%2Ftalker-1/topics").expect("node slice");
        assert_eq!(slice["nodes"][0]["fqn"], "/ge/talker", "{slice}");
        let params = get(&base, "/api/nodes/node:%2Fge%2Ftalker-1/parameters")
            .expect("parameters of the unnamed node");
        assert!(
            params
                .as_array()
                .is_some_and(|p| p.iter().any(|e| e["name"] == "use_sim_time")),
            "{params}"
        );
        return;
    }
}
