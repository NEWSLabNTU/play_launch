//! SystemModel merge + full-dump tests (Phase 43 / RFC-0050).
//!
//! `ros-launch-resolve resolve` on the `contract_merge` fixture must merge the
//! launch tree (root + namespaced include) with BOTH scopes' contract
//! sidecars into one model that carries the complete declared information:
//! merged topic wiring, every contract field class, externals, provenance,
//! and the arg binding.

use play_launch_tests::fixtures;
use std::time::Duration;

fn resolve_fixture(out: &std::path::Path) -> serde_json::Value {
    let env = fixtures::install_env();
    let launch =
        fixtures::repo_root().join("tests/fixtures/contract_merge/launch/bringup.launch.xml");
    let mut cmd = fixtures::ros_launch_resolve_cmd(&env);
    cmd.args([
        "resolve",
        launch.to_str().unwrap(),
        "mode:=turbo",
        "-o",
        out.to_str().unwrap(),
    ]);
    let output = cmd.output().expect("run ros-launch-resolve resolve");
    assert!(
        output.status.success(),
        "resolve failed:\n{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let yaml = std::fs::read_to_string(out).expect("read model");
    serde_yaml_ng::from_str(&yaml).expect("parse model yaml")
}

/// Wait guard: keep clippy quiet about the unused import if the harness
/// changes; Duration is used by sibling suites' helpers.
#[allow(dead_code)]
const _POLL: Duration = Duration::from_secs(1);

#[test]
fn resolve_merges_launch_and_contracts_into_full_model() {
    if fixtures::install_env().is_empty() {
        eprintln!("skip: ROS env not available");
        return;
    }
    let tmp = tempfile::TempDir::new().expect("tempdir");
    let out = tmp.path().join("system_model.yaml");
    let model = resolve_fixture(&out);

    // --- meta: binding + provenance ------------------------------------
    assert_eq!(
        model["meta"]["args"]["mode"], "turbo",
        "CLI arg binding recorded"
    );
    let inputs = model["meta"]["inputs"].as_array().expect("inputs");
    let paths: Vec<&str> = inputs.iter().filter_map(|i| i["path"].as_str()).collect();
    for needle in [
        "bringup.launch.xml",
        "perception.launch.xml",
        "bringup.contract.yaml",
        "perception.contract.yaml",
    ] {
        assert!(
            paths.iter().any(|p| p.ends_with(needle)),
            "{needle} must be hashed into meta.inputs, got {paths:?}"
        );
    }
    // Phase 46.5 — the record companion (and `meta.record`) is retired:
    // `resolve` no longer writes one, so there's nothing to bind. Assert
    // its absence instead of presence (was: `model["meta"]["record"]
    // ["sha256"].is_string()`), and that no companion landed on disk next
    // to the model.
    assert!(
        model["meta"]["record"].is_null(),
        "meta.record must be absent — the model↔record binding is retired (46.5): {:?}",
        model["meta"]["record"]
    );
    let companion = out.with_extension("record.json");
    assert!(
        !companion.exists(),
        "resolve must not write a record.json companion next to the model (46.5): {}",
        companion.display()
    );

    // --- structure: scope tree + nodes from BOTH launch files ----------
    let nodes = model["structure"]["nodes"].as_object().expect("nodes");
    assert_eq!(nodes["/planning/planner"]["exec"], "listener");
    assert_eq!(nodes["/planning/planner"]["criticality"], "high");
    assert_eq!(nodes["/perception/detector"]["exec"], "talker");
    assert_eq!(nodes["/perception/detector"]["lifecycle"], true);
    // Phase 48 — scope ids are STRUCTURAL (the launch file), not namespaces.
    // The included `perception.launch.xml` is its own file scope, parented to
    // the root `bringup.launch.xml`.
    let scopes = model["structure"]["scopes"].as_object().expect("scopes");
    let perception = &scopes["perception.launch.xml"];
    assert_eq!(
        perception["parent"], "bringup.launch.xml",
        "included scope is parented to the root launch file"
    );
    assert_eq!(perception["file"], "perception.launch.xml");
    // The namespace the include was made under, which no node of it need
    // carry; the web launch tree off `up <model.yaml>` reads it. The root
    // namespace is left absent.
    assert_eq!(perception["ns"], "/perception");
    assert!(
        scopes["bringup.launch.xml"].get("ns").is_none(),
        "root scope records no namespace: {}",
        scopes["bringup.launch.xml"]
    );
    assert!(
        perception["manifest"]
            .as_str()
            .unwrap()
            .ends_with("perception.contract.yaml"),
        "child scope bound to its own contract file"
    );

    // --- the merge itself: one topic, producer side from the child scope,
    // consumer side from the root scope, both reconciled to launch FQNs.
    let objects = &model["structure"]["topics"]["/perception/objects"];
    assert_eq!(objects["type"], "std_msgs/msg/String");
    assert_eq!(objects["pub"][0], "/perception/detector/objects");
    assert_eq!(objects["sub"][0], "/planning/planner/objects");

    // Service declared in the root scope, server ref reconciled.
    assert_eq!(
        model["structure"]["services"]["/planning/compute"]["server"][0],
        "/planning/planner/compute"
    );

    // --- contracts: every field class survives the dump -----------------
    let c = &model["contracts"];
    assert_eq!(
        c["pub_endpoints"]["/perception/detector/objects"]["min_rate_hz"],
        10.0
    );
    // `jitter_ms` was removed from `PubContract` (phase 68) — the endpoint
    // field that fed it was declared, copied here, and read by nothing. What
    // this test is about is that every field class survives the dump, so the
    // check becomes that the retired one does NOT appear rather than dropping
    // silently and leaving the assertion count quietly lower.
    assert!(
        c["pub_endpoints"]["/perception/detector/objects"]["jitter_ms"].is_null(),
        "jitter_ms is retired and must not reappear in the model: {}",
        c["pub_endpoints"]["/perception/detector/objects"]
    );
    let sub = &c["sub_endpoints"]["/planning/planner/objects"];
    assert_eq!(sub["min_rate_hz"], 5.0);
    // `migrate` split the old `max_age: 200ms` over the link's 5 ms transport
    // (rlm v0.3.48).
    assert_eq!(sub["max_latency_ms"], 5.0);
    assert_eq!(sub["max_outage_ms"], 195.0);
    // The creation count reaches the model as written (nano-ros #7030).
    assert_eq!(sub["count"], 1);
    assert_eq!(sub["created"], "init");
    assert_eq!(sub["required"], true);
    assert_eq!(c["sub_endpoints"]["/planning/planner/map"]["state"], true);
    assert_eq!(
        c["srv_endpoints"]["/planning/planner/compute"]["max_response_ms"],
        100.0
    );
    // node path: periodic (no input), processing budget
    let main = &c["node_paths"]["/perception/detector/main"];
    assert!(main["input"].is_null() || main["input"].as_array().is_none_or(|a| a.is_empty()));
    assert_eq!(main["max_latency_ms"], 15.0);
    // scope path: E2E budget + tolerance + drop, rooted at the root scope
    let (e2e_key, e2e) = c["event_chains"]
        .as_object()
        .expect("event_chains")
        .iter()
        .find(|(k, _)| k.ends_with("/e2e"))
        .expect("e2e event chain present");
    // `"<scope id>/<path name>"`, the shape the model documents and the one
    // `ros-launch-manifest-derive` splits at the last `/` to find the scope
    // (phase 78 W1; rlm CHANGELOG v0.1.37, seam 1). The key used to start
    // with a slash the scope id does not carry, and a reader then looked for
    // a scope that did not exist.
    assert!(
        !e2e_key.starts_with('/'),
        "event-chain key is `<scope id>/<name>`, not FQN-shaped: {e2e_key}"
    );
    let (scope, _) = e2e_key.rsplit_once('/').expect("scope id and name");
    assert!(
        model["structure"]["scopes"][scope].is_object(),
        "event-chain key names a scope of the model: {e2e_key}"
    );
    assert_eq!(e2e["input"][0], "/sensing/points");
    assert_eq!(e2e["output"][0], "/perception/objects");
    assert_eq!(e2e["max_latency_ms"], 80.0);
    // `correlation` (phase 70) and `tolerance` (rlm v0.3.16) used to be
    // asserted here; both are gone from the contract and the model, the
    // second being `sync.max_interval` under another name.
    assert!(e2e["tolerance_ms"].is_null(), "{e2e}");
    // rlm v0.3.48: an event chain's `drop` is gone; its loss is the
    // `max_outage` of its last subscribers (`migrate` deleted the block).
    assert!(e2e["drop"].is_null(), "{e2e}");
    // topic channel contract: fields merged from BOTH scopes' declarations
    // (qos from the root decl; rate from the child decl). The 5ms
    // transport was the child's topic-level default until phase 90 G3; it is
    // the root's subscriber's own now.
    let tc = &c["topics"]["/perception/objects"];
    assert_eq!(tc["rate_hz"], 10.0);
    assert!(tc["max_transport_ms"].is_null(), "{tc}");
    let planner_objects = c["sub_endpoints"]
        .as_object()
        .and_then(|m| m.iter().find(|(k, _)| k.ends_with("planner/objects")))
        .map(|(_, v)| v.clone())
        .expect("the planner's objects subscriber");
    assert_eq!(planner_objects["max_transport_ms"], 5.0);
    // rlm v0.3.48: a topic's `drop` is gone too.
    assert!(tc["drop"].is_null(), "{tc}");
    assert_eq!(tc["qos"]["reliability"], "reliable");
    assert_eq!(tc["qos"]["depth"], 5);
    // externals
    assert_eq!(c["externals"]["/sensing/points"], "pub");
}
