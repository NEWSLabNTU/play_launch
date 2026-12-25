//! The web UI's graph lists each node's endpoints as `ros2 node info` does
//! (phase 108, `docs/roadmap/phase-108-graph-view-v2.md`).
//!
//! Before phase 108 a node the launch file did not name listed nothing (its
//! launch key is not its ROS name, #0017), an action showed as its
//! `_action/*` parts, and no service had a server or a client in the graph
//! snapshot, so the node Topics tab never showed one. The fixture holds one
//! of each; every node's six lists are compared with
//! `ros2 node info --include-hidden`, which is what the snapshot carries
//! before the page filters hidden names, and every topic's publishers and
//! subscribers, with their reliability and durability, with
//! `ros2 topic info -v`.
//!
//! A second run, with interception on, checks the traffic joined onto each
//! endpoint and topic, and then opens the graph page in headless Chrome
//! (`tests/web/graph_render.mjs`) and checks what it drew: the boxes, the
//! nodes in them, the ports on the right sides, the topic vertices and their
//! edges, member state and traffic status, and no error in the console.
//! The page's own logic is unit-tested in `tests/web/` (`just check-web-ui`).

use play_launch_tests::{fixtures, process::ManagedProcess};
use serde_json::Value;
use std::{
    collections::{BTreeMap, BTreeSet},
    path::PathBuf,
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

/// How long each `ros2 ... --no-daemon` call waits for discovery, in
/// seconds. ros2cli's default is 0.5 s (`DirectNode`'s `DEFAULT_TIMEOUT`).
/// Each call is a fresh participant: a node's name reaches it early, through
/// `ros_discovery_info`, and its endpoints only once endpoint discovery with
/// the node's participant has finished, which under a loaded CI shard took
/// longer than 0.5 s. The call then listed `/ge/talker` with no endpoints,
/// and since every retry starts a new participant, nothing accumulated over
/// the test's 45 s (#87). 3 s leaves room for that and still allows about
/// ten rounds before the deadline; the calls of a round run in parallel.
const SPIN_TIME: &str = "3";

fn ros2(env: &BTreeMap<String, String>, args: &[&str]) -> String {
    let mut cmd = Command::new("ros2");
    cmd.envs(env).args(args);
    if args.contains(&"--no-daemon") {
        cmd.args(["--spin-time", SPIN_TIME]);
    }
    let out = cmd.output().expect("ros2");
    String::from_utf8_lossy(&out.stdout).into_owned()
}

/// Run `f` over `items` on one thread each: every `ros2` call spins up a
/// node and waits for discovery, so in sequence a round took most of the
/// test's time.
fn par_map<T: Sync, R: Send>(items: &[T], f: impl Fn(&T) -> R + Sync) -> Vec<R> {
    std::thread::scope(|s| {
        let handles: Vec<_> = items.iter().map(|i| s.spawn(|| f(i))).collect();
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    })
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

/// One topic as compared: its types, and each side's endpoints as
/// `node reliability durability`.
#[derive(Debug, PartialEq, Default)]
struct TopicView {
    types: BTreeSet<String>,
    publishers: BTreeSet<String>,
    subscribers: BTreeSet<String>,
}

/// `ros2 topic info -v <topic>`.
fn topic_info(env: &BTreeMap<String, String>, topic: &str) -> TopicView {
    let text = ros2(env, &["topic", "info", "-v", "--no-daemon", topic]);
    let mut view = TopicView::default();
    // One block per endpoint: name, namespace, type, kind, ..., QoS.
    let (mut name, mut ns, mut kind, mut rel) =
        (String::new(), String::new(), String::new(), String::new());
    let flush = |name: &str, ns: &str, kind: &str, rel: &str, dur: &str, view: &mut TopicView| {
        let fqn = if ns == "/" {
            format!("/{name}")
        } else {
            format!("{ns}/{name}")
        };
        let entry = format!("{fqn} {rel} {dur}");
        match kind {
            "PUBLISHER" => view.publishers.insert(entry),
            "SUBSCRIPTION" => view.subscribers.insert(entry),
            other => panic!("unknown endpoint type {other:?} in:\n{text}"),
        };
    };
    for line in text.lines() {
        let line = line.trim();
        let value = |key: &str| line.strip_prefix(key).map(|v| v.trim().to_string());
        if let Some(v) = value("Type:") {
            view.types.insert(v);
        } else if let Some(v) = value("Node name:") {
            name = v;
        } else if let Some(v) = value("Node namespace:") {
            ns = v;
        } else if let Some(v) = value("Endpoint type:") {
            kind = v;
        } else if let Some(v) = value("Reliability:") {
            rel = v.to_lowercase();
        } else if let Some(v) = value("Durability:") {
            // The last QoS line the block's endpoint needs.
            flush(&name, &ns, &kind, &rel, &v.to_lowercase(), &mut view);
        }
    }
    view
}

/// The snapshot's topics under a prefix, shaped as `topic_info` gives them.
fn snapshot_topics(snap: &Value, prefix: &str) -> BTreeMap<String, TopicView> {
    let side = |t: &Value, k: &str| -> BTreeSet<String> {
        t[k].as_array()
            .unwrap()
            .iter()
            .map(|e| {
                format!(
                    "{} {} {}",
                    e["node"].as_str().unwrap(),
                    e["qos"]["reliability"].as_str().unwrap(),
                    e["qos"]["durability"].as_str().unwrap()
                )
            })
            .collect()
    };
    snap["topics"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|t| t["name"].as_str().unwrap().starts_with(prefix))
        .map(|t| {
            let types = t["types"]
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_str().unwrap().to_string())
                .collect();
            (
                t["name"].as_str().unwrap().to_string(),
                TopicView {
                    types,
                    publishers: side(t, "publishers"),
                    subscribers: side(t, "subscribers"),
                },
            )
        })
        .collect()
}

/// Every service and action entry lists exactly the nodes whose own lists
/// name it: the per-node lists are compared with the CLI, so this carries
/// that comparison to the entries (Humble's CLI has no `service info`).
fn entries_agree_with_nodes(snap: &Value) -> Vec<String> {
    let mut by_entry: BTreeMap<(String, String, String), BTreeSet<String>> = BTreeMap::new();
    for n in snap["nodes"].as_array().unwrap() {
        let fqn = n["fqn"].as_str().unwrap();
        for (list, kind, side) in [
            ("servers", "services", "servers"),
            ("clients", "services", "clients"),
            ("action_servers", "actions", "servers"),
            ("action_clients", "actions", "clients"),
        ] {
            for name in n["endpoints"][list].as_array().unwrap() {
                by_entry
                    .entry((kind.into(), name.as_str().unwrap().into(), side.into()))
                    .or_default()
                    .insert(fqn.into());
            }
        }
    }
    let mut diffs = Vec::new();
    let mut listed = BTreeSet::new();
    for kind in ["services", "actions"] {
        for e in snap[kind].as_array().unwrap() {
            let name = e["name"].as_str().unwrap();
            for side in ["servers", "clients"] {
                let entry: BTreeSet<String> = e[side]
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|v| v.as_str().unwrap().to_string())
                    .collect();
                let key = (kind.to_string(), name.to_string(), side.to_string());
                let nodes = by_entry.get(&key).cloned().unwrap_or_default();
                if entry != nodes {
                    diffs.push(format!(
                        "{kind} {name} {side}: entry {entry:?}, nodes {nodes:?}"
                    ));
                }
                listed.insert(key);
            }
        }
    }
    for key in by_entry.keys() {
        if !listed.contains(key) {
            diffs.push(format!("{key:?} named by a node, no entry"));
        }
    }
    diffs
}

/// One play_launch run of the fixture, with its web address and the
/// environment (`ROS_DOMAIN_ID` included) for the `ros2` CLI.
struct Run {
    _proc: ManagedProcess,
    _work: tempfile::TempDir,
    base: String,
    ros_env: BTreeMap<String, String>,
}

fn interception_so() -> PathBuf {
    let root = fixtures::repo_root().join("src/play_launch_interception/target");
    ["release", "debug"]
        .iter()
        .map(|p| root.join(p).join("libplay_launch_interception.so"))
        .find(|p| p.is_file())
        .expect("libplay_launch_interception.so not found; run `just build-interception`")
}

fn start(interception: bool) -> Run {
    let env = fixtures::install_env();
    let launch =
        fixtures::test_workspace_path("simple_test").join("launch/graph_endpoints.launch.xml");
    let work = tempfile::TempDir::new().unwrap();
    let mut cmd = fixtures::play_launch_cmd(&env);
    let port = fixtures::web_port(&cmd);
    let ros_env: BTreeMap<String, String> = env
        .iter()
        .map(|(k, v)| (k.clone(), v.clone()))
        .chain(
            cmd.get_envs()
                .filter_map(|(k, v)| Some((k.to_str()?.to_string(), v?.to_str()?.to_string()))),
        )
        .collect();
    cmd.current_dir(work.path());
    cmd.args([
        "launch",
        "--web-addr",
        &format!("127.0.0.1:{port}"),
        "--disable-monitoring",
        "--disable-diagnostics",
        "--interception",
        if interception { "on" } else { "off" },
        launch.to_str().unwrap(),
    ]);
    if interception {
        cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", interception_so());
    }
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    Run {
        _proc: proc,
        _work: work,
        base: format!("http://127.0.0.1:{port}"),
        ros_env,
    }
}

/// The snapshot's nodes by FQN, once every fixture node is on the graph.
fn nodes_of(snap: &Value) -> Result<BTreeMap<&str, &Value>, String> {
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
    if missing.is_empty() {
        Ok(nodes)
    } else {
        Err(format!("not on the graph yet: {missing:?}"))
    }
}

#[test]
fn the_graph_lists_each_node_s_endpoints_as_ros2_node_info_does() {
    let run = start(false);
    let (base, ros_env) = (&run.base, &run.ros_env);

    // Every node on the graph, and the snapshot agreeing with the CLI on
    // each, which can take a few rounds while discovery settles.
    // Under nextest's bound, so this assertion, with its diff, is what fails.
    let deadline = Instant::now() + Duration::from_secs(45);
    let mut last = String::new();
    loop {
        assert!(
            Instant::now() < deadline,
            "the graph never matched the ros2 CLI:\n{last}"
        );
        std::thread::sleep(Duration::from_secs(2));
        let Some(snap) = get(base, "/api/graph") else {
            last = "no /api/graph".into();
            continue;
        };
        assert_eq!(snap["version"], 2);
        assert_eq!(snap["traffic"], false, "interception is off");
        let nodes = match nodes_of(&snap) {
            Ok(n) => n,
            Err(e) => {
                last = e;
                continue;
            }
        };

        // Each node's six lists.
        let cli = par_map(&NODES, |f| node_info(ros_env, f));
        let mut diffs = Vec::new();
        for (fqn, cli) in NODES.iter().zip(cli) {
            let web = snapshot_lists(nodes[fqn]);
            if cli != web {
                diffs.push(format!("{fqn}:\n  cli {cli:?}\n  web {web:?}"));
            }
        }
        // Each topic's endpoints, from the topic's side. Only the fixture's
        // namespace: /rosout and /parameter_events hold the CLI's own node.
        let listed = ros2(
            ros_env,
            &["topic", "list", "--no-daemon", "--include-hidden-topics"],
        );
        let names: Vec<String> = listed
            .lines()
            .map(str::trim)
            .filter(|t| t.starts_with("/ge/"))
            .map(String::from)
            .collect();
        let cli_topics: BTreeMap<String, TopicView> = names
            .iter()
            .cloned()
            .zip(par_map(&names, |t| topic_info(ros_env, t)))
            .collect();
        let web_topics = snapshot_topics(&snap, "/ge/");
        if cli_topics != web_topics {
            let keys: BTreeSet<&String> = cli_topics.keys().chain(web_topics.keys()).collect();
            for k in keys {
                let (c, w) = (cli_topics.get(k), web_topics.get(k));
                if c != w {
                    diffs.push(format!("topic {k}:\n  cli {c:?}\n  web {w:?}"));
                }
            }
        }
        if !diffs.is_empty() {
            last = diffs.join("\n");
            continue;
        }
        // The service and action entries, from the node lists just checked.
        let entry_diffs = entries_agree_with_nodes(&snap);
        assert!(entry_diffs.is_empty(), "{}", entry_diffs.join("\n"));

        // The topic comparison covered what it should.
        for t in [
            "/ge/chatter",
            "/ge/remapped_chatter",
            "/ge/fibonacci/_action/status",
        ] {
            assert!(
                web_topics.contains_key(t),
                "{t} compared: {:?}",
                web_topics.keys()
            );
        }
        assert_eq!(
            web_topics["/ge/chatter"].publishers,
            BTreeSet::from([
                "/ge/ctalker reliable volatile".to_string(),
                "/ge/talker reliable volatile".to_string(),
            ])
        );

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
        // No endpoint carries traffic with interception off: unmeasured,
        // not silent.
        for t in snap["topics"].as_array().unwrap() {
            assert!(t["traffic"].is_null(), "{t}");
        }

        // The node tab's endpoint and the parameter calls reach the unnamed
        // node by its real name.
        let slice = get(base, "/api/nodes/node:%2Fge%2Ftalker-1/topics").expect("node slice");
        assert_eq!(slice["nodes"][0]["fqn"], "/ge/talker", "{slice}");
        let params = get(base, "/api/nodes/node:%2Fge%2Ftalker-1/parameters")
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

/// The endpoint `node` on `side` of `topic`.
fn endpoint<'a>(snap: &'a Value, topic: &str, side: &str, node: &str) -> Option<&'a Value> {
    snap["topics"]
        .as_array()?
        .iter()
        .find(|t| t["name"] == topic)?[side]
        .as_array()?
        .iter()
        .find(|e| e["node"] == node)
}

/// What the traffic on the fixture should look like: two 1 Hz talkers on
/// `/ge/chatter`, one composable listener taking both, and nothing on
/// `/ge/remapped_chatter`. `Err` names what is not there yet.
fn traffic_settled(snap: &Value) -> Result<(), String> {
    let rate = |e: Option<&Value>| e.and_then(|e| e["traffic"]["rate_hz"].as_f64());
    for talker in ["/ge/talker", "/ge/ctalker"] {
        let r = rate(endpoint(snap, "/ge/chatter", "publishers", talker));
        if !r.is_some_and(|r| (0.6..=1.4).contains(&r)) {
            return Err(format!("{talker} publishes at {r:?} Hz"));
        }
    }
    let taken = rate(endpoint(
        snap,
        "/ge/chatter",
        "subscribers",
        "/ge/clistener",
    ));
    if !taken.is_some_and(|r| (1.2..=2.8).contains(&r)) {
        return Err(format!("/ge/clistener takes at {taken:?} Hz"));
    }
    let topic = |name: &str| {
        snap["topics"]
            .as_array()
            .unwrap()
            .iter()
            .find(|t| t["name"] == name)
            .map(|t| t["traffic"].clone())
            .unwrap_or(Value::Null)
    };
    let chatter = topic("/ge/chatter");
    if chatter["status"] != "flowing"
        || !chatter["publish_rate_hz"]
            .as_f64()
            .is_some_and(|r| (1.2..=2.8).contains(&r))
    {
        return Err(format!("/ge/chatter: {chatter}"));
    }
    let remapped = topic("/ge/remapped_chatter");
    if remapped["status"] != "silent" {
        return Err(format!("/ge/remapped_chatter: {remapped}"));
    }
    Ok(())
}

/// A Chrome to run the page in, or `None` (the render check is skipped,
/// with a SKIP line). A name on `PATH` is not enough, and neither is an
/// answer to `--version`: Ubuntu's `chromium-browser` can be a stub that
/// asks for the snap, and snap Chromium answers `--version` but its
/// confinement refuses a profile in a temporary directory, so it never
/// starts headless (#223). The candidate is started as `graph_render.mjs`
/// starts it, and must write `DevToolsActivePort`.
fn chrome() -> Option<String> {
    if let Ok(c) = std::env::var("CHROME") {
        return Some(c);
    }
    [
        "google-chrome",
        "google-chrome-stable",
        "chromium",
        "chromium-browser",
    ]
    .into_iter()
    .find(|c| starts_headless(c))
    .map(String::from)
}

fn starts_headless(name: &str) -> bool {
    use std::os::unix::process::CommandExt;
    let Ok(profile) = tempfile::TempDir::new() else {
        return false;
    };
    let Ok(mut child) = Command::new(name)
        .args([
            "--headless=new",
            "--disable-gpu",
            "--no-sandbox",
            "--no-first-run",
            "--remote-debugging-port=0",
        ])
        .arg(format!("--user-data-dir={}", profile.path().display()))
        .arg("about:blank")
        .env("DBUS_SESSION_BUS_ADDRESS", "disabled:")
        .env("DBUS_SYSTEM_BUS_ADDRESS", "unix:path=/nonexistent")
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .process_group(0)
        .spawn()
    else {
        return false;
    };
    let port = profile.path().join("DevToolsActivePort");
    let deadline = Instant::now() + Duration::from_secs(20);
    let started = loop {
        if port.exists() {
            break true;
        }
        if Instant::now() > deadline || matches!(child.try_wait(), Ok(Some(_))) {
            break false;
        }
        std::thread::sleep(Duration::from_millis(100));
    };
    // SAFETY: the group is the one this child leads.
    unsafe { libc::killpg(child.id() as libc::pid_t, libc::SIGKILL) };
    let _ = child.wait();
    started
}

#[test]
fn the_graph_carries_traffic_and_the_page_draws_it() {
    let run = start(true);
    let base = &run.base;

    let deadline = Instant::now() + Duration::from_secs(45);
    let mut last = String::new();
    let snap = loop {
        assert!(
            Instant::now() < deadline,
            "the graph's traffic never settled: {last}"
        );
        std::thread::sleep(Duration::from_secs(2));
        let Some(snap) = get(base, "/api/graph") else {
            last = "no /api/graph".into();
            continue;
        };
        if let Err(e) = nodes_of(&snap) {
            last = e;
            continue;
        }
        if snap["traffic"] != true {
            last = "traffic not joined".into();
            continue;
        }
        match traffic_settled(&snap) {
            Ok(()) => break snap,
            Err(e) => last = e,
        }
    };
    let talker = endpoint(&snap, "/ge/chatter", "publishers", "/ge/talker").unwrap();
    assert!(
        talker["traffic"]["messages"].as_u64().unwrap() > 0,
        "{talker}"
    );
    // The node tab reads the same traffic.
    let slice = get(base, "/api/nodes/node:%2Fge%2Ftalker-1/topics").expect("node slice");
    let in_slice = slice["topics"]
        .as_array()
        .unwrap()
        .iter()
        .find(|t| t["name"] == "/ge/chatter")
        .expect("the slice lists /ge/chatter");
    assert!(in_slice["traffic"]["publish_rate_hz"].as_f64().unwrap() > 0.0);

    // The page.
    let Some(chrome) = chrome() else {
        eprintln!(
            "SKIP: graph_endpoints: no Chrome or Chromium that starts headless, to render the \
             graph page (set CHROME)"
        );
        return;
    };
    let page = render(&chrome, base, "");
    assert!(page["fatal"].is_null(), "{page}");
    let errors: Vec<&str> = page["errors"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(|e| e.as_str())
        .collect();
    assert!(errors.is_empty(), "the page logged:\n{}", errors.join("\n"));

    // Back steps through what the user did: node, then a topic; Back shows
    // the node, Back again closes the panel, Forward reopens the node; a
    // box collapsed by double click is expanded again by Back. A selection
    // used to replace its history entry, so Back left the page.
    let h = &page["history"];
    let title = |k: &str| h[k].as_str().unwrap_or("").to_string();
    assert!(title("node").contains("/ge/clistener"), "{h}");
    assert!(title("topic").contains("/ge/chatter"), "{h}");
    assert!(
        title("back1").contains("/ge/clistener"),
        "Back shows the node: {h}"
    );
    assert!(h["back2"].is_null(), "Back again closes the panel: {h}");
    assert!(title("forward").contains("/ge/clistener"), "Forward: {h}");
    assert_eq!(h["collapsed"], true, "{h}");
    assert_eq!(h["expandedByBack"], true, "Back undoes a collapse: {h}");

    let els: BTreeMap<&str, &Value> = page["elements"]
        .as_array()
        .unwrap()
        .iter()
        .map(|e| (e["id"].as_str().unwrap(), e))
        .collect();
    let el = |id: &str| -> &Value { els.get(id).unwrap_or_else(|| panic!("{id} not drawn")) };
    let bb = |id: &str| -> [f64; 4] {
        let b = &el(id)["bb"];
        ["x1", "y1", "x2", "y2"].map(|k| b[k].as_f64().unwrap())
    };
    let within = |inner: &str, outer: &str| {
        let (i, o) = (bb(inner), bb(outer));
        assert!(
            i[0] >= o[0] - 1.0 && i[1] >= o[1] - 1.0 && i[2] <= o[2] + 1.0 && i[3] <= o[3] + 1.0,
            "{inner} {i:?} outside {outer} {o:?}"
        );
    };

    // Boxes: the namespace, the container in it, the composables in that.
    assert!(
        el("g:ns:/ge")["classes"]
            .as_str()
            .unwrap()
            .contains("namespace")
    );
    assert_eq!(el("g:c:/ge/ge_container")["parent"], "g:ns:/ge");
    assert!(
        !els.contains_key("n:/ge/ge_container"),
        "a container is its box"
    );
    for c in ["n:/ge/ctalker", "n:/ge/clistener"] {
        assert_eq!(el(c)["parent"], "g:c:/ge/ge_container");
        within(c, "g:c:/ge/ge_container");
        assert!(
            el(c)["classes"].as_str().unwrap().contains("state-loaded"),
            "{}",
            el(c)
        );
    }
    for n in [
        "n:/ge/talker",
        "n:/ge/named_listener",
        "n:/ge/fib_server",
        "n:/ge/adder",
    ] {
        assert_eq!(el(n)["parent"], "g:ns:/ge");
        within(n, "g:ns:/ge");
        assert!(
            el(n)["classes"].as_str().unwrap().contains("state-running"),
            "{}",
            el(n)
        );
    }
    // The unnamed node is drawn under its ROS name and knows its member.
    assert_eq!(el("n:/ge/talker")["data"]["memberId"], "node:/ge/talker-1");

    // Ports on the sides of their node, one per drawn channel.
    let port_side = |port: &str, node: &str, input: bool| {
        let (p, n) = (bb(port), bb(node));
        let (pc, nc) = ((p[0] + p[2]) / 2.0, (n[0] + n[2]) / 2.0);
        assert!(
            if input { pc < nc } else { pc > nc },
            "{port} on the wrong side of {node}"
        );
    };
    port_side("p:out:topic:/ge/chatter|/ge/talker", "n:/ge/talker", false);
    port_side(
        "p:out:topic:/ge/chatter|/ge/ctalker",
        "n:/ge/ctalker",
        false,
    );
    port_side(
        "p:in:topic:/ge/chatter|/ge/clistener",
        "n:/ge/clistener",
        true,
    );
    port_side(
        "p:in:topic:/ge/remapped_chatter|/ge/named_listener",
        "n:/ge/named_listener",
        true,
    );
    port_side(
        "p:in:action:/ge/fibonacci|/ge/fib_server",
        "n:/ge/fib_server",
        true,
    );

    // Topic vertices, their traffic, and the edges through them.
    assert_eq!(el("ch:topic:/ge/chatter")["data"]["status"], "flowing");
    assert_eq!(
        el("ch:topic:/ge/remapped_chatter")["data"]["status"],
        "silent"
    );
    assert!(els.contains_key("ch:action:/ge/fibonacci"));
    // Defaults: hidden, infra and services are off.
    for id in els.keys() {
        assert!(
            !id.contains("/_action/") && !id.contains("/rosout"),
            "{id} drawn by default"
        );
        assert!(!id.starts_with("ch:service:"), "{id} drawn by default");
    }
    assert!(
        !els.contains_key("n:/ge/play_launch")
            && !els.keys().any(|k| k.starts_with("n:/play_launch"))
    );
    let edges: Vec<(&str, &str)> = els
        .values()
        .filter(|e| e["group"] == "edges")
        .map(|e| {
            (
                e["data"]["source"].as_str().unwrap(),
                e["data"]["target"].as_str().unwrap(),
            )
        })
        .collect();
    for (s, t) in [
        ("p:out:topic:/ge/chatter|/ge/talker", "ch:topic:/ge/chatter"),
        (
            "p:out:topic:/ge/chatter|/ge/ctalker",
            "ch:topic:/ge/chatter",
        ),
        (
            "ch:topic:/ge/chatter",
            "p:in:topic:/ge/chatter|/ge/clistener",
        ),
        (
            "ch:topic:/ge/remapped_chatter",
            "p:in:topic:/ge/remapped_chatter|/ge/named_listener",
        ),
    ] {
        assert!(edges.contains(&(s, t)), "no edge {s} -> {t}: {edges:?}");
    }

    // On a phone the panel covers the page, so its close button is the only
    // way back. The page header, taller there than the 50 px the layout
    // assumed, used to cover it.
    let phone = render(&chrome, base, "phone");
    assert!(phone["fatal"].is_null(), "{phone}");
    // Every page fits a phone and a desktop window: the header used to
    // scroll sideways on a phone, and the Health, Entities and Chains tables
    // made their pages two to four screens wide.
    for (size, run) in [("phone", &phone), ("desktop", &page)] {
        // And every page's tab can be tapped: on a phone the last three were
        // clipped off the header.
        // Health, the entry page, opens with the run at a glance: the
        // header hides its badges on a phone, so this is the only summary
        // there.
        let tiles = &run["overview"]["tiles"];
        assert!(
            tiles
                .as_array()
                .is_some_and(|t| t.iter().any(|l| l == "Nodes")),
            "{size}: Health has no Nodes tile: {tiles}"
        );
        assert!(
            run["overview"]["opened"]
                .as_str()
                .is_some_and(|h| h.starts_with("#/nodes")),
            "{size}: the Nodes tile did not open Nodes: {}",
            run["overview"]
        );
        let tabs = run["tabs"].as_array().expect("tabs");
        assert_eq!(tabs.len(), 7, "{size}: {tabs:?}");
        for t in tabs {
            assert_eq!(t[1], true, "{size}: tab {} is off screen or covered", t[0]);
        }
        for (view, w) in run["widths"].as_object().expect("page widths") {
            let (doc, win) = (w[0].as_f64().unwrap(), w[1].as_f64().unwrap());
            assert!(
                doc <= win,
                "{view} is {doc} px wide in a {win} px {size} window"
            );
        }
    }
    let p = &phone["phone"];
    assert_eq!(p["opened"], true, "tapping a node opens the panel: {p}");
    assert_eq!(
        p["closeReachable"], true,
        "the close button is not covered: {p}"
    );
    assert_eq!(p["closed"], true, "tapping it closes the panel: {p}");
    // A box's panel is a bottom sheet: the graph stays in view above it, and
    // its Collapse acts on the box (a desktop double-clicks; a phone used
    // to get a full-screen panel and could not expand anything).
    assert_eq!(
        p["graphAboveSheet"], true,
        "the graph stays visible above the sheet: {p}"
    );
    assert_eq!(
        p["graphStill"], true,
        "the sheet opening does not move the graph: {p}"
    );
    assert_eq!(
        p["collapseReachable"], true,
        "the sheet's Collapse is tappable: {p}"
    );
    assert_eq!(
        p["collapsedByButton"], true,
        "Collapse collapsed the box: {p}"
    );
    // Touch gestures. The sheet used to open on the first tap of a double
    // tap and take the second touch, so a box in the lower half could not
    // be expanded by double tap, and there was no one-finger zoom.
    assert_eq!(
        p["doubleTapExpanded"], true,
        "a double tap expands a box: {p}"
    );
    assert_eq!(
        p["doubleTapNoPanel"], true,
        "a double tap does not open the sheet: {p}"
    );
    let ratio = p["dragZoomRatio"].as_f64().unwrap_or(0.0);
    assert!(ratio > 1.5, "tap, touch again and drag down zooms in: {p}");
    assert_eq!(
        p["dragZoomNoPanel"], true,
        "the zoom gesture opens no sheet: {p}"
    );
    assert_eq!(
        p["singleTapOpens"], true,
        "a single tap opens the sheet: {p}"
    );
    // The toolbar is one row a finger can reach, and Expand all and
    // Collapse all show their result (they used to keep the old viewport,
    // which after Expand all showed a corner of edges).
    assert_eq!(
        p["toolbarReachable"], true,
        "every toolbar button is on screen: {p}"
    );
    assert_eq!(
        p["collapseAllFits"], true,
        "Collapse all fits the result: {p}"
    );
    assert_eq!(p["expandAllFits"], true, "Expand all fits the result: {p}");
}

/// The graph page as `tests/web/graph_render.mjs` saw it, `mode` "" for a
/// desktop window or "phone".
fn render(chrome: &str, base: &str, mode: &str) -> Value {
    let profile = tempfile::TempDir::new().unwrap();
    let script = fixtures::repo_root().join("tests/web/graph_render.mjs");
    let out = Command::new("node")
        .arg(&script)
        .arg(chrome)
        .arg(profile.path())
        .arg(format!("{base}/#/graph"))
        .arg("n:/ge/clistener")
        .arg("25000")
        .arg(mode)
        .output()
        .expect("node, to drive Chrome");
    let text = String::from_utf8_lossy(&out.stdout);
    serde_json::from_str(text.trim()).unwrap_or_else(|e| panic!("render output ({e}): {text}"))
}
