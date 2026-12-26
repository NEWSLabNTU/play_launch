//! The `--missing-packages collect` report (play_launch #386).
//!
//! In collect mode a resolve records every package the launch tree locates
//! and that is not installed (`play_launch_parser::missing_packages`). When
//! it recorded any, the tree is PARTIAL: what depended on those packages was
//! skipped or holds a placeholder, so no SystemModel is written — a model on
//! disk is always a complete one that `up` may spawn. The report is written
//! instead, beside where the model would have gone ([`report_path`]).
//!
//! # Format (`version: 1`)
//!
//! ```yaml
//! version: 1
//! partial: true
//! unresolved_packages:
//! - package: planning_launch
//!   referenced_by:
//!   - origin: {file: launch/bringup.launch.xml, line: 4}
//!     scope: bringup/bringup.launch.xml
//!     skipped: include
//! ```
//!
//! Packages in the order they were first asked for, each reference in
//! resolve order. `origin` is ros-contract's `SourceOrigin` (the file
//! relative to the bringup root as `meta.inputs` records it, and the line
//! where the frontend has one: XML yes, YAML and `.launch.py` no). `scope`
//! is the model's scope key (`structure.scopes`) of the file the reference
//! was evaluated in. `skipped` is `include` (a subtree was not evaluated) or
//! `value` (a placeholder was left in a value).
//!
//! The layout is ros-contract#154's, field for field: `partial` is the
//! model's proposed `meta.partial`, and `unresolved_packages` its proposed
//! top-level list. Once play_launch pins a ros-contract tag that carries them
//! (v0.3.72), this report becomes those two model fields, a partial model is
//! written at schema 8, and `up` refuses it with `ensure_complete()`.

use std::path::Path;

use ros_launch_manifest_model::SourceOrigin;
use serde::{Deserialize, Serialize};

pub use play_launch_parser::missing_packages::{MissingPackages, Skipped, UnresolvedPackageRef};

use crate::ros::launch_dump::LaunchDump;

/// The report format's version. A reader refuses one newer than it knows.
pub const REPORT_VERSION: u32 = 1;

/// What a collect-mode resolve writes when the tree is partial.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UnresolvedReport {
    pub version: u32,
    /// Always `true` in a written report: the tree was not fully evaluated.
    pub partial: bool,
    pub unresolved_packages: Vec<UnresolvedPackage>,
}

/// A package that is not installed, and every place it was asked for.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UnresolvedPackage {
    pub package: String,
    pub referenced_by: Vec<PackageReference>,
}

/// One place a missing package was asked for.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PackageReference {
    /// The file and line of the reference.
    pub origin: SourceOrigin,
    /// The model scope key the reference was evaluated in, when known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scope: Option<String>,
    /// `include` or `value`.
    pub skipped: String,
}

/// Where the report goes for a model output path: `system_model.yaml` ->
/// `system_model.unresolved.yaml` (a `.yaml`/`.yml` extension is replaced,
/// so the report stays YAML to an editor and sorts next to the model);
/// anything else gets `.unresolved.yaml` appended.
pub fn report_path(model_out: &str) -> String {
    for ext in [".yaml", ".yml"] {
        if let Some(stem) = model_out.strip_suffix(ext)
            && !stem.is_empty()
            && !stem.ends_with('/')
        {
            return format!("{stem}.unresolved.yaml");
        }
    }
    format!("{model_out}.unresolved.yaml")
}

/// Build the report from the parser's references. `input_base` is what the
/// model records `meta.inputs` relative to; `fallback_file` names a
/// reference whose file the parser did not know (the root launch file).
pub fn build_report(
    refs: &[UnresolvedPackageRef],
    dump: &LaunchDump,
    input_base: Option<&Path>,
    fallback_file: &Path,
) -> UnresolvedReport {
    let mut packages: Vec<UnresolvedPackage> = Vec::new();
    for r in refs {
        let file = r.file.as_deref().map(Path::new).unwrap_or(fallback_file);
        let reference = PackageReference {
            origin: SourceOrigin {
                file: ros_launch_manifest_model::input_path_string(file, input_base),
                line: r.line,
                key: None,
            },
            scope: r
                .scope
                .and_then(|id| crate::ros::model_builder::file_scope_key(dump, id)),
            skipped: match r.skipped {
                Skipped::Include => "include",
                Skipped::Value => "value",
            }
            .to_string(),
        };
        match packages.iter_mut().find(|p| p.package == r.package) {
            Some(p) => {
                if !p.referenced_by.contains(&reference) {
                    p.referenced_by.push(reference);
                }
            }
            None => packages.push(UnresolvedPackage {
                package: r.package.clone(),
                referenced_by: vec![reference],
            }),
        }
    }
    UnresolvedReport {
        version: REPORT_VERSION,
        partial: true,
        unresolved_packages: packages,
    }
}

/// The few lines for stderr: what is missing, and how often it is asked for.
pub fn summary(report: &UnresolvedReport) -> String {
    let mut s = format!(
        "{} package(s) the launch tree needs are not installed:\n",
        report.unresolved_packages.len()
    );
    for p in &report.unresolved_packages {
        let first = &p.referenced_by[0];
        let at = match first.origin.line {
            Some(line) => format!("{}:{line}", first.origin.file),
            None => first.origin.file.clone(),
        };
        let more = p.referenced_by.len() - 1;
        s.push_str(&format!(
            "  {} ({at}{})\n",
            p.package,
            if more > 0 {
                format!(", and {more} more")
            } else {
                String::new()
            }
        ));
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::verbs::{ParserBackend, ResolveInputs, resolve};

    /// The parser's fixtures (see its README): `prefix/` registers only
    /// `mp_present`.
    fn fixtures() -> std::path::PathBuf {
        std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../parser/crates/play_launch_parser/tests/fixtures/missing_packages")
    }

    fn inputs(launch: &str, out: &Path, missing: MissingPackages) -> ResolveInputs {
        ResolveInputs {
            package_or_path: fixtures().join(launch).display().to_string(),
            launch_file: None,
            launch_arguments: Vec::new(),
            bringup_root: Some(fixtures()),
            contracts: Vec::new(),
            no_provider_contracts: true,
            sched: None,
            system: None,
            target: "posix".to_string(),
            parser: ParserBackend::Rust,
            out: out.display().to_string(),
            explain: false,
            composable_processes: Default::default(),
            accept_errors: Vec::new(),
            selection: None,
            missing_packages: missing,
        }
    }

    fn report_beside(out: &Path) -> std::path::PathBuf {
        std::path::PathBuf::from(report_path(&out.display().to_string()))
    }

    #[test]
    fn a_partial_tree_writes_the_report_and_no_model() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("system_model.yaml");
        let err = resolve::run(inputs("parent.launch.xml", &out, MissingPackages::Collect))
            .unwrap_err()
            .to_string();
        assert!(err.contains("partial"), "{err}");
        assert!(!out.exists(), "a partial tree must not leave a model");
        let path = report_beside(&out);
        assert_eq!(path, dir.path().join("system_model.unresolved.yaml"));
        let text = std::fs::read_to_string(&path).unwrap();
        let report: UnresolvedReport = serde_yaml_ng::from_str(&text).unwrap();
        let reference = |file: &str, line: u32, scope: &str, skipped: &str| PackageReference {
            origin: SourceOrigin {
                file: file.to_string(),
                line: Some(line),
                key: None,
            },
            scope: Some(scope.to_string()),
            skipped: skipped.to_string(),
        };
        let package = |name: &str, r: PackageReference| UnresolvedPackage {
            package: name.to_string(),
            referenced_by: vec![r],
        };
        assert_eq!(
            report,
            UnresolvedReport {
                version: REPORT_VERSION,
                partial: true,
                unresolved_packages: vec![
                    package(
                        "mp_missing_nested",
                        reference(
                            "prefix/share/mp_present/launch/present.launch.xml",
                            5,
                            "mp_present/present.launch.xml",
                            "value"
                        )
                    ),
                    package(
                        "mp_missing_launch",
                        reference("parent.launch.xml", 4, "parent.launch.xml", "include")
                    ),
                    package(
                        "mp_missing_arg",
                        reference("parent.launch.xml", 5, "parent.launch.xml", "value")
                    ),
                    package(
                        "mp_missing_params",
                        reference("parent.launch.xml", 7, "parent.launch.xml", "value")
                    ),
                ],
            },
            "{text}"
        );
        // The serialized form a consumer reads.
        assert!(text.starts_with("version: 1\npartial: true\n"), "{text}");
    }

    #[test]
    fn a_complete_tree_writes_the_model_and_no_report() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("system_model.yaml");
        // A report from an earlier, partial run does not survive a complete one.
        std::fs::write(report_beside(&out), "version: 1\n").unwrap();
        resolve::run(inputs(
            "all_present.launch.xml",
            &out,
            MissingPackages::Collect,
        ))
        .unwrap();
        let model = std::fs::read_to_string(&out).unwrap();
        assert!(!report_beside(&out).exists());
        assert!(!model.contains("unresolved"), "{model}");
        assert!(!model.contains(play_launch_parser::missing_packages::PLACEHOLDER_ROOT));
        // Byte-for-byte what the default mode writes.
        let default_out = dir.path().join("default.yaml");
        resolve::run(inputs(
            "all_present.launch.xml",
            &default_out,
            MissingPackages::Error,
        ))
        .unwrap();
        assert_eq!(model, std::fs::read_to_string(&default_out).unwrap());
        assert!(!report_beside(&default_out).exists());
    }

    #[test]
    fn the_default_mode_fails_at_the_first_missing_package_and_writes_nothing() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("system_model.yaml");
        let err = resolve::run(inputs("parent.launch.xml", &out, MissingPackages::Error))
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("Package 'mp_missing_nested' not found"),
            "{err}"
        );
        assert!(!out.exists());
        assert!(!report_beside(&out).exists());
    }

    #[test]
    fn a_partial_run_removes_the_model_at_its_own_output_path_and_nothing_else() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("system_model.yaml");
        let other = dir.path().join("other_model.yaml");
        std::fs::write(&out, "an earlier, complete model\n").unwrap();
        std::fs::write(&other, "someone else's model\n").unwrap();
        let _ =
            resolve::run(inputs("parent.launch.xml", &out, MissingPackages::Collect)).unwrap_err();
        assert!(
            !out.exists(),
            "the earlier model at -o must not survive a partial run"
        );
        assert!(report_beside(&out).exists());
        assert!(other.exists(), "only the output path is ours to remove");
    }

    #[test]
    fn with_dash_o_dash_the_report_goes_to_stdout_and_nothing_is_written() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let mut i = inputs(
            "parent.launch.xml",
            Path::new("-"),
            MissingPackages::Collect,
        );
        i.out = "-".to_string();
        let mut stdout = Vec::new();
        let err = resolve::run_to(i, &mut stdout).unwrap_err().to_string();
        assert!(err.contains("no SystemModel written"), "{err}");
        let report: UnresolvedReport = serde_yaml_ng::from_slice(&stdout).unwrap();
        assert!(report.partial);
        assert_eq!(report.unresolved_packages.len(), 4, "{report:#?}");
        // No file named after `-`, and nothing in the directory.
        assert!(!Path::new("-.unresolved.yaml").exists());
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 0);
    }

    #[test]
    fn the_default_mode_leaves_a_report_alone() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("system_model.yaml");
        let report = report_beside(&out);
        std::fs::write(&report, "version: 1\n").unwrap();
        // A complete tree: the model is written, the report is not touched.
        resolve::run(inputs(
            "all_present.launch.xml",
            &out,
            MissingPackages::Error,
        ))
        .unwrap();
        assert!(out.exists());
        assert_eq!(std::fs::read_to_string(&report).unwrap(), "version: 1\n");
        // A failing one: nothing is touched either.
        std::fs::remove_file(&out).unwrap();
        let _ =
            resolve::run(inputs("parent.launch.xml", &out, MissingPackages::Error)).unwrap_err();
        assert_eq!(std::fs::read_to_string(&report).unwrap(), "version: 1\n");
    }

    /// The backstop: a placeholder in the tree that no reference accounts
    /// for refuses the model. A real one cannot arise (every lookup that
    /// makes one records it); a launch argument that spells one stands in.
    #[test]
    fn a_placeholder_no_reference_accounts_for_refuses_the_model() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("system_model.yaml");
        let mut i = inputs("all_present.launch.xml", &out, MissingPackages::Collect);
        i.launch_arguments = vec![format!(
            "stray:={}/config/x.yaml",
            play_launch_parser::missing_packages::placeholder_share("ghost")
        )];
        let err = resolve::run(i).unwrap_err().to_string();
        assert!(err.contains("refusing to write a model"), "{err}");
        assert!(!out.exists());
    }

    #[test]
    fn the_python_parser_refuses_collect_mode_naming_the_rust_parser() {
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("system_model.yaml");
        let mut i = inputs("parent.launch.xml", &out, MissingPackages::Collect);
        i.parser = ParserBackend::Python;
        let err = resolve::run(i).unwrap_err().to_string();
        assert!(
            err.contains("--missing-packages collect needs the Rust parser")
                && err.contains("--parser rust"),
            "{err}"
        );
        assert!(!out.exists());
    }

    #[test]
    fn the_report_sits_beside_the_model() {
        assert_eq!(
            report_path("system_model.yaml"),
            "system_model.unresolved.yaml"
        );
        assert_eq!(report_path("out/m.yml"), "out/m.unresolved.yaml");
        assert_eq!(report_path("model"), "model.unresolved.yaml");
        assert_eq!(report_path("dir/.yaml"), "dir/.yaml.unresolved.yaml");
    }
}
