//! `--missing-packages collect` (play_launch #386): every package a launch
//! tree locates and that is not installed, recorded in one run with where it
//! was asked for, instead of an error at the first one.
//!
//! Fixtures: `tests/fixtures/missing_packages/` (see its README). Every test
//! here points `AMENT_PREFIX_PATH` at its `prefix/`, which registers only
//! `mp_present`; the package names are unique to this file, so the parser's
//! process-wide package cache cannot carry an answer in from another test.

use play_launch_parser::{
    ParseOptions,
    missing_packages::{MissingPackages, PLACEHOLDER_ROOT, Skipped, UnresolvedPackageRef},
    parse_launch_file, parse_launch_file_with_options,
    record::RecordJson,
};
use play_launch_parser_pyexec::python_test_guard;
use std::{collections::HashMap, path::PathBuf, sync::Once};

fn dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/missing_packages")
}

/// One environment for the whole binary: set before any test parses.
fn setup() -> PathBuf {
    static ONCE: Once = Once::new();
    ONCE.call_once(|| {
        // SAFETY: the only writer, before any reader in this binary.
        unsafe { std::env::set_var("AMENT_PREFIX_PATH", dir().join("prefix")) };
    });
    dir()
}

fn collect(file: &str) -> RecordJson {
    let path = setup().join(file);
    parse_launch_file_with_options(
        &path,
        HashMap::new(),
        ParseOptions {
            missing_packages: MissingPackages::Collect,
            ..ParseOptions::default()
        },
    )
    .unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

fn refs_to<'a>(record: &'a RecordJson, package: &str) -> Vec<&'a UnresolvedPackageRef> {
    record
        .unresolved_packages
        .iter()
        .filter(|r| r.package == package)
        .collect()
}

fn packages(record: &RecordJson) -> Vec<&str> {
    let mut v: Vec<&str> = record
        .unresolved_packages
        .iter()
        .map(|r| r.package.as_str())
        .collect();
    v.sort_unstable();
    v.dedup();
    v
}

fn file_name(r: &UnresolvedPackageRef) -> &str {
    r.file
        .as_deref()
        .and_then(|f| f.rsplit('/').next())
        .unwrap_or("")
}

fn scope_file(record: &RecordJson, r: &UnresolvedPackageRef) -> String {
    let id = r.scope.expect("every reference carries a scope");
    record.scopes[id].file().unwrap_or_default().to_string()
}

#[test]
fn every_missing_package_is_recorded_in_one_run() {
    let record = collect("parent.launch.xml");
    assert_eq!(
        packages(&record),
        [
            "mp_missing_arg",
            "mp_missing_launch",
            "mp_missing_nested",
            "mp_missing_params",
        ],
        "{:#?}",
        record.unresolved_packages
    );
}

#[test]
fn an_include_of_a_missing_package_is_skipped_and_says_so() {
    let record = collect("parent.launch.xml");
    let refs = refs_to(&record, "mp_missing_launch");
    assert_eq!(refs.len(), 1, "{refs:#?}");
    let r = refs[0];
    assert_eq!(r.skipped, Skipped::Include);
    assert_eq!(file_name(r), "parent.launch.xml");
    // The `<include>`'s own line.
    assert_eq!(r.line, Some(4));
    assert_eq!(scope_file(&record, r), "parent.launch.xml");
    // Nothing from the skipped file became a scope.
    assert!(
        !record
            .scopes
            .iter()
            .any(|s| s.file() == Some("planning.launch.xml")),
        "{:#?}",
        record.scopes
    );
    // Its arguments are still set, as launch sets them, and what they locate
    // is a value reference on the `<arg>`'s line.
    let arg = refs_to(&record, "mp_missing_arg");
    assert_eq!(arg.len(), 1, "{arg:#?}");
    assert_eq!(arg[0].skipped, Skipped::Value);
    assert_eq!(arg[0].line, Some(5));
    assert!(
        record.variables["vehicle"].starts_with(PLACEHOLDER_ROOT),
        "{}",
        record.variables["vehicle"]
    );
}

#[test]
fn a_value_that_needs_a_missing_package_holds_a_placeholder() {
    let record = collect("parent.launch.xml");
    let refs = refs_to(&record, "mp_missing_params");
    // One reference, though the parameter file is read by two passes.
    assert_eq!(refs.len(), 1, "{refs:#?}");
    assert_eq!(refs[0].skipped, Skipped::Value);
    assert_eq!(refs[0].line, Some(7));
    // The node is there; the file it cannot have is left out, never guessed.
    let talker = record
        .node
        .iter()
        .find(|n| n.name.as_deref() == Some("talker"))
        .expect("talker");
    let json = serde_json::to_string(talker).unwrap();
    assert!(!json.contains("talker.yaml"), "{json}");
}

#[test]
fn a_reference_in_an_included_file_carries_that_files_scope() {
    let record = collect("parent.launch.xml");
    let refs = refs_to(&record, "mp_missing_nested");
    assert_eq!(refs.len(), 1, "{refs:#?}");
    let r = refs[0];
    assert_eq!(r.skipped, Skipped::Value);
    assert_eq!(file_name(r), "present.launch.xml");
    assert_eq!(r.line, Some(5));
    assert_eq!(scope_file(&record, r), "present.launch.xml");
    // The present package's file was evaluated: its node is in the record.
    assert!(
        record
            .node
            .iter()
            .any(|n| n.name.as_deref() == Some("listener"))
    );
}

#[test]
fn a_false_condition_is_not_evaluated_so_its_package_is_not_reported() {
    let record = collect("parent.launch.xml");
    assert!(refs_to(&record, "mp_missing_conditional").is_empty());
    // With the condition true, it is.
    let path = setup().join("parent.launch.xml");
    let record = parse_launch_file_with_options(
        &path,
        HashMap::from([("use_extra".to_string(), "true".to_string())]),
        ParseOptions {
            missing_packages: MissingPackages::Collect,
            ..ParseOptions::default()
        },
    )
    .unwrap();
    let refs = refs_to(&record, "mp_missing_conditional");
    assert_eq!(refs.len(), 1, "{refs:#?}");
    assert_eq!(refs[0].skipped, Skipped::Include);
}

#[test]
fn a_node_whose_own_package_is_missing_appears_as_today() {
    let record = collect("parent.launch.xml");
    let worker = record
        .node
        .iter()
        .find(|n| n.name.as_deref() == Some("worker"))
        .expect("worker");
    assert_eq!(worker.package.as_deref(), Some("mp_missing_node_pkg"));
    // Not a package lookup, so not a reference.
    assert!(refs_to(&record, "mp_missing_node_pkg").is_empty());
}

#[test]
fn with_every_package_present_nothing_is_recorded() {
    let record = collect("all_present.launch.xml");
    assert!(
        record.unresolved_packages.is_empty(),
        "{:#?}",
        record.unresolved_packages
    );
    let json = serde_json::to_value(&record).unwrap();
    assert!(json.get("unresolved_packages").is_none());
}

#[test]
fn the_default_mode_still_fails_at_the_first_missing_package() {
    let path = setup().join("parent.launch.xml");
    let err = parse_launch_file(&path, HashMap::new()).unwrap_err();
    let msg = err.to_string();
    // The first one evaluated: the present package's file locates it.
    assert!(
        msg.contains("Package 'mp_missing_nested' not found"),
        "{msg}"
    );
    // The record of a complete tree is what it was: no new key.
    let record =
        parse_launch_file(&setup().join("all_present.launch.xml"), HashMap::new()).unwrap();
    assert!(record.unresolved_packages.is_empty());
    assert!(!record.to_json().unwrap().contains("unresolved_packages"));
}

#[test]
fn the_yaml_frontend_collects_too() {
    let record = collect("parent.launch.yaml");
    assert_eq!(
        packages(&record),
        ["mp_missing_yaml_launch", "mp_missing_yaml_params"],
        "{:#?}",
        record.unresolved_packages
    );
    let inc = refs_to(&record, "mp_missing_yaml_launch");
    assert_eq!(inc.len(), 1, "{inc:#?}");
    assert_eq!(inc[0].skipped, Skipped::Include);
    assert_eq!(file_name(inc[0]), "parent.launch.yaml");
    let val = refs_to(&record, "mp_missing_yaml_params");
    assert_eq!(val[0].skipped, Skipped::Value);
    // The present include ran.
    assert!(
        record
            .node
            .iter()
            .any(|n| n.name.as_deref() == Some("listener"))
    );
}

#[test]
fn the_python_frontend_collects_find_package_share_and_ament_index() {
    let _guard = python_test_guard();
    let record = collect("parent.launch.py");
    assert_eq!(
        packages(&record),
        ["mp_missing_py_launch", "mp_missing_py_params"],
        "{:#?}",
        record.unresolved_packages
    );
    let inc = refs_to(&record, "mp_missing_py_launch");
    assert_eq!(inc.len(), 1, "{inc:#?}");
    assert_eq!(inc[0].skipped, Skipped::Include);
    assert_eq!(file_name(inc[0]), "parent.launch.py");
    let val = refs_to(&record, "mp_missing_py_params");
    assert_eq!(val.len(), 1, "{val:#?}");
    assert_eq!(val[0].skipped, Skipped::Value);
    assert_eq!(file_name(val[0]), "parent.launch.py");
    // The node after the skipped include is there.
    assert!(
        record
            .node
            .iter()
            .any(|n| n.name.as_deref() == Some("talker"))
    );
}

#[test]
fn the_python_frontend_still_fails_in_the_default_mode() {
    let _guard = python_test_guard();
    // FindPackageShare only, so the outcome does not depend on what is on
    // the Python path. As before collect mode existed, the lookup's token is
    // left in the include path, and the include of that path fails.
    let path = setup().join("find_package_share.launch.py");
    let err = parse_launch_file(&path, HashMap::new()).unwrap_err();
    let msg = err.to_string();
    assert!(
        msg.contains("Included launch file not found")
            && msg.contains("$(find-pkg-share mp_missing_py_fps)"),
        "{msg}"
    );
    // And collect mode records it.
    let record = collect("find_package_share.launch.py");
    assert_eq!(packages(&record), ["mp_missing_py_fps"]);
}

#[test]
fn the_default_mode_leaves_ament_index_python_as_collect_mode_found_it() {
    let _guard = python_test_guard();
    // Collect mode wraps ament_index_python's lookups, or installs a
    // stand-in where it is not importable ...
    collect("parent.launch.py");
    // ... and a default-mode run in the same interpreter sees neither.
    let path = setup().join("default_mode_untouched.launch.py");
    parse_launch_file(&path, HashMap::new()).unwrap_or_else(|e| panic!("{e}"));
}
