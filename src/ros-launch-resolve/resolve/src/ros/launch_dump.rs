use serde::{Deserialize, Serialize};
use std::{
    collections::HashMap,
    fs::File,
    io::BufReader,
    path::{Path, PathBuf},
};

pub type ParameterValue = String;

/// Origin of a scope — identifies the launch file.
/// None for group scopes (anonymous).
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct ScopeOrigin {
    /// ROS package name (extracted from ament install path, may be None)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pkg: Option<String>,
    /// Launch file name (basename)
    pub file: String,
    /// Resolved absolute path of the launch file (new in Phase 40; needed for
    /// provider-sidecar contract lookup). `None` in records produced by older
    /// parsers.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub path: Option<String>,
}

/// What an include saw where it was included (phase 106): the global
/// parameters, global remaps and environment sets/unsets in effect. An
/// exported `<include>` recreates them in front of the file, since an
/// included file sees all of it and not only its arguments. The nodes carry
/// the same facts each, but cannot say which of them came from before the
/// include and which from inside it.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct EntryContext {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub global_params: Vec<(String, String)>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub remaps: Vec<(String, String)>,
    /// `(name, Some(value))` a set, `(name, None)` an unset; sorted by name.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub env: Vec<(String, Option<String>)>,
}

/// A scope in the launch tree (from parser Phase 30).
/// File scopes have `origin: Some(...)`, group scopes have `origin: None`.
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct ScopeEntry {
    pub id: usize,
    /// None for group scopes, Some for file scopes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub origin: Option<ScopeOrigin>,
    pub ns: String,
    #[serde(default)]
    pub args: HashMap<String, String>,
    pub parent: Option<usize>,
    /// The entries of [`LaunchDump::config_log`] made while this file ran,
    /// `[start, end)` (phase 94). Mirrors the parser's
    /// `record::ScopeEntry::config_span`; absent from the Python dumper and
    /// from older records.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub config_span: Option<(usize, usize)>,
    /// Phase 106: the global parameters, remaps and environment in effect
    /// where this file was included. File scopes only; absent from the
    /// Python dumper.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub entry_context: Option<EntryContext>,
    /// The line of the `<include>` that made this file scope, in its
    /// parent file (#220); absent for the root and for an include whose
    /// line is not known (YAML, Python).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub include_line: Option<u32>,
    /// Each argument the include passed, by name, and the line of its
    /// `<arg>` (#220). Only arguments whose line is known.
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub arg_lines: std::collections::BTreeMap<String, u32>,
}

impl ScopeEntry {
    /// Whether this is a file scope (has origin).
    pub fn is_file_scope(&self) -> bool {
        self.origin.is_some()
    }

    /// Package name (if file scope with known package).
    pub fn pkg(&self) -> Option<&str> {
        self.origin.as_ref().and_then(|o| o.pkg.as_deref())
    }

    /// File name (if file scope).
    pub fn file(&self) -> Option<&str> {
        self.origin.as_ref().map(|o| o.file.as_str())
    }

    /// Canonicalized absolute path of the launch file (if file scope with a
    /// known path). Drives the Phase 40 provider-sidecar contract + platform-
    /// file lookup, and (Phase 46.5) the stale-Python-install guard
    /// [`ensure_python_scope_paths`] — a file scope missing this is the
    /// signal of a pre-Phase-40.1 parser.
    pub fn path(&self) -> Option<&str> {
        self.origin.as_ref().and_then(|o| o.path.as_deref())
    }
}

/// The serialization format for a recorded launch.
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct LaunchDump {
    pub node: Vec<NodeRecord>,
    pub load_node: Vec<ComposableNodeRecord>,
    pub container: Vec<NodeContainerRecord>,
    /// Lifecycle node names tracked for future implementation.
    /// Currently lifecycle nodes require manual intervention and are not automatically handled.
    #[allow(dead_code)]
    pub lifecycle_node: Vec<String>,
    /// File data cache for parameter files (used by removed print_shell functionality)
    #[allow(dead_code)]
    pub file_data: HashMap<PathBuf, String>,
    /// Launch configuration variables (e.g., from DeclareLaunchArgument or CLI args)
    /// Maps variable names to their resolved values
    /// Used to substitute $(var name) patterns in command arguments during replay
    #[serde(default, skip_serializing_if = "HashMap::is_empty")]
    pub variables: HashMap<String, String>,
    /// Launch tree scope table — each entry is one launch file invocation.
    /// Present when the parser is run with scope tracking enabled.
    #[serde(default)]
    pub scopes: Vec<ScopeEntry>,
    /// Actions the parser dropped. `check` refuses a launch file with any
    /// entry here unless `--allow-unsupported-actions` is given: before this
    /// existed the loss was a `log::warn!` line and `check` exited 0 on a
    /// launch tree whose nodes it had thrown away.
    #[serde(default)]
    pub dropped_actions: Vec<DroppedAction>,
    /// Every change to the launch configurations, in order (phase 94):
    /// what a contract's `$(var)` reads. Mirrors the parser's
    /// `record::RecordJson::config_log`; empty from the Python dumper.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub config_log: Vec<ConfigEvent>,
}

/// One change to the launch configurations (phase 94). Mirrors the parser's
/// `record::ConfigEvent`.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
pub struct ConfigEvent {
    pub kind: ConfigEventKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub value: Option<String>,
    /// `cli`, `arg`, `let`, `include` or `group`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub origin: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub file: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub line: Option<usize>,
}

/// What a [`ConfigEvent`] does.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ConfigEventKind {
    Set,
    Unset,
    Push,
    Pop,
    Reset,
}

/// Where an inline `<param>` whose value is a substitution was written
/// (phase 94). Mirrors the parser's `record::ParamOrigin`.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
pub struct ParamOrigin {
    pub name: String,
    pub written: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub file: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub line: Option<usize>,
}

impl LaunchDump {
    /// An empty dump — used by `replay --model` (Phase 47.B3: there is no
    /// record.json companion to read anymore), whose best-effort/
    /// informational consumers (chain-colocation warnings, the web UI's
    /// launch-tree scope map) degrade to empty rather than erroring. `launch`
    /// (Phase 47.B4) instead passes the REAL in-memory dump it just parsed,
    /// so those consumers stay populated on that path.
    pub fn empty() -> Self {
        Self {
            node: Vec::new(),
            load_node: Vec::new(),
            container: Vec::new(),
            lifecycle_node: Vec::new(),
            file_data: HashMap::new(),
            variables: HashMap::new(),
            scopes: Vec::new(),
            dropped_actions: Vec::new(),
            config_log: Vec::new(),
        }
    }
}

/// One launch action the parser recognised but does not implement, and
/// therefore dropped along with everything nested under it. Mirrors the
/// parser's `record::DroppedAction`.
#[derive(Debug, Clone, Deserialize, Serialize, PartialEq)]
pub struct DroppedAction {
    pub action: String,
    #[serde(default)]
    pub file: Option<String>,
    /// What was lost, when it is not the whole subtree — see the parser's
    /// `record::DroppedAction::detail`.
    #[serde(default)]
    pub detail: Option<String>,
}

/// The serialization format for a node container record.
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct NodeContainerRecord {
    pub executable: String,
    pub package: String,
    pub name: String,
    pub namespace: String,
    pub exec_name: Option<String>,
    #[serde(default)]
    pub params: Vec<(String, ParameterValue)>,
    pub params_files: Vec<String>,
    /// phase-54 (issue 0007) — the ORDERED source list; `params`/`params_files`
    /// are the legacy split views. Additive: absent on older records, where the
    /// legacy files-then-inline path still applies.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_sources: Vec<ParamSource>,
    #[serde(default)]
    pub remaps: Vec<(String, String)>,
    pub ros_args: Option<Vec<String>>,
    pub args: Option<Vec<String>>,
    pub cmd: Vec<String>,
    pub env: Option<Vec<(String, String)>>,
    /// `<unset_env>` / `UnsetEnvironmentVariable` in effect where this
    /// process was declared, minus what its own environment sets again
    /// (#0085). Mirrors the parser's `record::ProcessSpawn`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub env_unset: Vec<String>,
    /// `launch-prefix` / `prefix=`, after substitution (#0085).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub launch_prefix: Option<String>,
    /// `cwd`, after substitution (#0087).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cwd: Option<String>,
    /// `output`, after substitution (#0112); `None` is launch's `log`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub output: Option<String>,
    /// Seconds from the shutdown's SIGINT to a SIGTERM (#0084); `None` is
    /// launch's 5.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sigterm_timeout: Option<f64>,
    /// Seconds from that SIGTERM to a SIGKILL (#0084); `None` is 5.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sigkill_timeout: Option<f64>,
    /// The exits that end the launch, from an `on_exit` function (#0090).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shutdown_on_exit_codes: Option<ros_launch_manifest_model::ExitCodes>,
    #[serde(default)]
    pub respawn: Option<bool>,
    #[serde(default)]
    pub respawn_delay: Option<f64>,
    /// `on_exit=Shutdown()` on the container (#0064): its exit ends the
    /// launch. Absent on records dumped before this was supported.
    #[serde(default)]
    pub on_exit_shutdown: Option<bool>,
    #[serde(default)]
    pub global_params: Option<Vec<(String, ParameterValue)>>,
    /// Scope ID referencing the scopes table (launch file origin)
    #[serde(default)]
    pub scope: Option<usize>,
    /// The 1-based line of the element that made this record, when known
    /// (#220): XML only. YAML and Python leave it absent, never a guess.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_line: Option<u32>,
    /// `<timer period="N">` — seconds after launch start before this member
    /// is spawned, accumulated across nested timers. Mirrors the parser's
    /// `record::NodeRecord::start_delay_secs`; absent on records dumped
    /// before `<timer>` was supported.
    #[serde(default)]
    pub start_delay_secs: Option<f64>,
    /// Phase 94: how many entries of [`LaunchDump::config_log`] had happened
    /// where this member was declared.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub config_seq: Option<usize>,
}

/// phase-54 (issue 0007) — one parameter source in ROS's ordered model.
/// Mirrors the parser's `record::types::ParamSource`: `launch_ros` keeps ONE
/// ordered list per node and emits `--params-file`/`-p` in that order, so kind
/// carries no precedence — position does.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ParamSource {
    Inline {
        name: String,
        value: String,
    },
    File {
        content: String,
        /// The parameter file the content was read from (phase 94), when
        /// the parser recorded it.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        path: Option<String>,
    },
}

/// The serialization format for a ROS node record.
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct NodeRecord {
    pub executable: String,
    pub package: Option<String>,
    pub name: Option<String>,
    pub namespace: Option<String>,
    pub exec_name: Option<String>,
    #[serde(default)]
    pub params: Vec<(String, ParameterValue)>,
    pub params_files: Vec<String>,
    /// phase-54 (issue 0007) — the ORDERED source list; `params`/`params_files`
    /// are the legacy split views. Additive: absent on older records, where the
    /// legacy files-then-inline path still applies.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_sources: Vec<ParamSource>,
    #[serde(default)]
    pub remaps: Vec<(String, String)>,
    pub ros_args: Option<Vec<String>>,
    pub args: Option<Vec<String>>,
    /// Raw command line (used by removed print_shell functionality)
    #[allow(dead_code)]
    pub cmd: Vec<String>,
    pub env: Option<Vec<(String, String)>>,
    /// `<unset_env>` / `UnsetEnvironmentVariable` in effect where this
    /// process was declared, minus what its own environment sets again
    /// (#0085). Mirrors the parser's `record::ProcessSpawn`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub env_unset: Vec<String>,
    /// `launch-prefix` / `prefix=`, after substitution (#0085).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub launch_prefix: Option<String>,
    /// `cwd`, after substitution (#0087).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cwd: Option<String>,
    /// `output`, after substitution (#0112); `None` is launch's `log`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub output: Option<String>,
    /// Seconds from the shutdown's SIGINT to a SIGTERM (#0084); `None` is
    /// launch's 5.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sigterm_timeout: Option<f64>,
    /// Seconds from that SIGTERM to a SIGKILL (#0084); `None` is 5.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sigkill_timeout: Option<f64>,
    /// The exits that end the launch, from an `on_exit` function (#0090).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shutdown_on_exit_codes: Option<ros_launch_manifest_model::ExitCodes>,
    #[serde(default)]
    pub respawn: Option<bool>,
    #[serde(default)]
    pub respawn_delay: Option<f64>,
    /// `on_exit=Shutdown()` — this node is required, and its exit takes the whole
    /// launch down with it. Absent on records dumped before this was supported.
    #[serde(default)]
    pub on_exit_shutdown: Option<bool>,
    /// `Some(true)` for `<lifecycle_node>` / `LifecycleNode` (play_launch
    /// phase 86). Mirrors the parser's `record::NodeRecord::lifecycle`;
    /// absent for an ordinary node and on records dumped before this.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lifecycle: Option<bool>,
    /// A lifecycle node's Jazzy `autostart`, resolved. `Some(true)` is what
    /// becomes `lifecycle_autostart: active` in the model; `Some(false)` and
    /// absent both mean "the launch file did not ask".
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lifecycle_autostart: Option<bool>,
    /// `Some(true)` when the launch configures this lifecycle node and does
    /// not activate it (#0108): `lifecycle_autostart: configure`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lifecycle_configure_only: Option<bool>,
    /// Global parameters from SetParameter action (scope-aware)
    #[serde(default)]
    pub global_params: Option<Vec<(String, ParameterValue)>>,
    /// Scope ID referencing the scopes table (launch file origin)
    #[serde(default)]
    pub scope: Option<usize>,
    /// The 1-based line of the element that made this record, when known
    /// (#220): XML only. YAML and Python leave it absent, never a guess.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_line: Option<u32>,
    /// `<timer period="N">` — seconds after launch start before this member
    /// is spawned, accumulated across nested timers. Mirrors the parser's
    /// `record::NodeRecord::start_delay_secs`; absent on records dumped
    /// before `<timer>` was supported.
    #[serde(default)]
    pub start_delay_secs: Option<f64>,
    /// Phase 94: how many entries of [`LaunchDump::config_log`] had happened
    /// where this member was declared.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub config_seq: Option<usize>,
    /// Phase 94: where each inline `<param>` whose value is a substitution
    /// was written.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_origins: Vec<ParamOrigin>,
}

/// The serialization format for a composable node record.
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct ComposableNodeRecord {
    pub package: String,
    pub plugin: String,
    pub target_container_name: String,
    pub node_name: String,
    pub namespace: String,
    pub log_level: Option<String>,

    #[serde(default)]
    pub remaps: Vec<(String, String)>,

    #[serde(default)]
    pub params: Vec<(String, ParameterValue)>,

    /// The names in `params` that are a scope-wide global parameter
    /// (`SetParameter`) the node does not set itself.
    #[serde(default)]
    pub global_param_names: Vec<String>,

    #[serde(default)]
    pub extra_args: HashMap<String, String>,

    /// Launch-declared env for the composable node. The Rust parser never
    /// currently populates this (composable nodes have no independent
    /// process/env of their own — they load into their container's), so in
    /// practice this is always `None`; carried through for forward-compat
    /// and read by `model_builder` into `NodeInstance::env` (Phase 46.2).
    pub env: Option<Vec<(String, String)>>,

    /// Scope ID referencing the scopes table (launch file origin)
    #[serde(default)]
    pub scope: Option<usize>,
    /// The 1-based line of the element that made this record, when known
    /// (#220): XML only. YAML and Python leave it absent, never a guess.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_line: Option<u32>,
    /// `<timer period="N">` — seconds after launch start before this member
    /// is spawned, accumulated across nested timers. Mirrors the parser's
    /// `record::NodeRecord::start_delay_secs`; absent on records dumped
    /// before `<timer>` was supported.
    #[serde(default)]
    pub start_delay_secs: Option<f64>,
    /// Phase 94: how many entries of [`LaunchDump::config_log`] had happened
    /// where this member was declared.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub config_seq: Option<usize>,
}

/// Read an deserialize the launch record dump.
pub fn load_launch_dump(dump_file: &Path) -> eyre::Result<LaunchDump> {
    use tracing::debug;

    debug!("Opening file: {}", dump_file.display());
    let file = File::open(dump_file)?;
    debug!("File opened successfully, creating buffered reader...");

    let reader = BufReader::new(file);
    debug!("Buffered reader created, starting JSON deserialization...");

    let launch_dump: LaunchDump = serde_json::from_reader(reader)?;
    debug!("JSON deserialization complete!");

    Ok(launch_dump)
}

/// The oldest `play_launch.dump` record shape this binary can read.
///
/// Kept in step with `DUMP_FORMAT_VERSION` in
/// `python/play_launch/dump/__init__.py`, which documents what each version
/// means.
pub const MIN_DUMP_FORMAT_VERSION: u32 = 5;

/// Issue #0020 — refuse a stale `play_launch` Python install at IMPORT time,
/// before it parses anything.
///
/// `ensure_python_scope_paths` below already catches one stale-install
/// symptom, but only after the record has been read back — and the most
/// common symptom kills the read itself. A pre-Phase-40.1 install emits
/// container records carrying just `name` and `namespace`, so
/// `--parser python` on any launch with a container dies at
///
/// ```text
/// missing field `executable` at line 6 column 9
/// ```
///
/// which names neither the cause nor anything the operator can act on. The
/// scope-path guard is unreachable from there, and `--parser python` is
/// exactly what the Rust parser's own error messages tell people to fall back
/// to.
///
/// So ask the module what it is as soon as it is imported. A version too old
/// — or absent entirely, which is how every pre-#0020 install answers — is
/// refused with the offending `__file__`, because knowing the remediation
/// without knowing WHICH of several installs shadowed the source is half an
/// answer. This cannot regress into a silent pass: an install that does not
/// define the constant fails the same as one that defines it too low.
pub fn ensure_python_dump_version(dump_module: &pyo3::Bound<'_, pyo3::PyAny>) -> eyre::Result<()> {
    use pyo3::prelude::PyAnyMethods;

    let path = dump_module
        .getattr("__file__")
        .ok()
        .and_then(|f| f.extract::<String>().ok())
        .unwrap_or_else(|| "<unknown location>".to_string());

    let found: Option<u32> = dump_module
        .getattr("DUMP_FORMAT_VERSION")
        .ok()
        .and_then(|v| v.extract().ok());

    match found {
        Some(v) if v >= MIN_DUMP_FORMAT_VERSION => Ok(()),
        other => {
            let describe = match other {
                Some(v) => format!("version {v}"),
                None => "no version marker, so it predates the check".to_string(),
            };
            eyre::bail!(
                "The `play_launch` Python package being imported is too old for this \
                 binary: it reports {describe}, and version {MIN_DUMP_FORMAT_VERSION} \
                 or newer is required.\n  \
                 imported from: {path}\n\
                 This is a stale install shadowing the current source on PYTHONPATH. \
                 Left to run, it emits container records without `executable` (so \
                 `--parser python` fails with \"missing field executable\") and \
                 file scopes without `ScopeOrigin.path` (so contract/sched sidecar \
                 resolution silently finds nothing).\n\
                 Fix: prepend the current source's `python/` dir to PYTHONPATH \
                 (`export PYTHONPATH=<repo>/python:$PYTHONPATH`), or reinstall the \
                 current wheel (`pip install --force-reinstall --no-deps \
                 dist/play_launch-*.whl`)."
            )
        }
    }
}

/// Phase 46.5 — fail loud on a stale pre-Phase-40.1 `play_launch` Python
/// install. Such an install silently omits `ScopeOrigin.path`, which
/// disables the provider-sidecar contract + platform-file channels with NO
/// error — producing a silently degraded model that `scripts/compare_models.py`/
/// `just compare-dumps` would score as PASS while actually reflecting the
/// stale parser, not the current source.
///
/// Every file scope emitted by the CURRENT Python source carries `path`
/// (see `python/play_launch/dump/visitor/include_launch_description.py`,
/// which always passes `path=` to `push_scope()`); the Rust parser likewise
/// emits it. So a file scope with `origin.is_some()` but `path().is_none()`
/// is a reliable stale-install signal. This guard fires on every Python
/// parse this in-memory `LaunchDump` intermediate feeds (`resolve`/`dump`/
/// `launch`, Phase 47: all model-building, no record.json artifact) — so
/// stale usage can never silently pass anywhere, including the parity
/// tooling.
pub fn ensure_python_scope_paths(dump: &LaunchDump) -> eyre::Result<()> {
    let stale: Vec<&str> = dump
        .scopes
        .iter()
        .filter(|s| s.is_file_scope() && s.path().is_none())
        .filter_map(|s| s.file())
        .collect();
    if !stale.is_empty() {
        eyre::bail!(
            "Python parser produced {} file scope(s) without `ScopeOrigin.path` \
             ({stale:?}) — this means a STALE `play_launch` Python install \
             (pre-Phase-40.1) is shadowing the current source on PYTHONPATH. \
             Contract/sched sidecar resolution would silently find nothing (a \
             degraded model) that `scripts/compare_models.py`/`just \
             compare-dumps` would score as PASS while reflecting the stale \
             parser. Fix: prepend the current source's `python/` dir to PYTHONPATH \
             (`export PYTHONPATH=<repo>/python:$PYTHONPATH`), or reinstall the \
             current wheel (`pip install --force-reinstall --no-deps \
             dist/play_launch-*.whl`).",
            stale.len()
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Issue #0020 — the version gate, over the three answers a module can
    /// give.
    ///
    /// The absent case is the one worth a test: every install that predates
    /// the marker answers that way, so if `getattr` failing were ever treated
    /// as "assume current", the guard would pass on exactly the installs it
    /// exists to reject and nothing would look broken until a parse died on a
    /// serde error again.
    #[test]
    fn dump_version_gate_refuses_old_and_unmarked() {
        use pyo3::types::PyModule;

        // A distinct module name per call: `from_code` registers in
        // `sys.modules`, so reusing one name silently hands back the FIRST
        // module and every later case tests the first case again.
        let mut seq = 0;
        let mut build = |body: &str| -> eyre::Result<()> {
            seq += 1;
            let name = format!("fake_dump_{seq}");
            pyo3::Python::attach(|py| {
                let m = PyModule::from_code(
                    py,
                    &std::ffi::CString::new(body).unwrap(),
                    &std::ffi::CString::new(format!("{name}.py")).unwrap(),
                    &std::ffi::CString::new(name.clone()).unwrap(),
                )
                .expect("build fake module");
                ensure_python_dump_version(m.as_any())
            })
        };

        assert!(build(&format!("DUMP_FORMAT_VERSION = {MIN_DUMP_FORMAT_VERSION}")).is_ok());
        assert!(
            build(&format!(
                "DUMP_FORMAT_VERSION = {}",
                MIN_DUMP_FORMAT_VERSION + 1
            ))
            .is_ok()
        );

        let too_old = build("DUMP_FORMAT_VERSION = 1").unwrap_err().to_string();
        assert!(too_old.contains("version 1"), "{too_old}");

        let unmarked = build("X = 0").unwrap_err().to_string();
        assert!(unmarked.contains("predates the check"), "{unmarked}");
        // The remediation is useless without naming which install answered.
        assert!(unmarked.contains("imported from:"), "{unmarked}");
    }

    /// Old records (pre-Phase-40) have no `path` key in `ScopeOrigin`.
    /// `#[serde(default)]` must keep these deserializable, with `path()`
    /// returning `None`.
    #[test]
    fn test_scope_origin_path_defaults_to_none_for_old_records() {
        let json = r#"{
            "node": [],
            "load_node": [],
            "container": [],
            "lifecycle_node": [],
            "file_data": {},
            "scopes": [
                {
                    "id": 0,
                    "origin": { "pkg": "demo_nodes_cpp", "file": "talker.launch.xml" },
                    "ns": "/",
                    "args": {},
                    "parent": null
                }
            ]
        }"#;

        let dump: LaunchDump = serde_json::from_str(json).unwrap();
        assert_eq!(dump.scopes.len(), 1);
        assert_eq!(dump.scopes[0].file(), Some("talker.launch.xml"));
        assert_eq!(dump.scopes[0].path(), None);
    }

    /// New records carry an absolute `path`; it round-trips through
    /// deserialization intact.
    #[test]
    fn test_scope_origin_path_present_in_new_records() {
        let json = r#"{
            "node": [],
            "load_node": [],
            "container": [],
            "lifecycle_node": [],
            "file_data": {},
            "scopes": [
                {
                    "id": 0,
                    "origin": {
                        "pkg": "demo_nodes_cpp",
                        "file": "talker.launch.xml",
                        "path": "/opt/ros/humble/share/demo_nodes_cpp/launch/talker.launch.xml"
                    },
                    "ns": "/",
                    "args": {},
                    "parent": null
                }
            ]
        }"#;

        let dump: LaunchDump = serde_json::from_str(json).unwrap();
        assert_eq!(
            dump.scopes[0].path(),
            Some("/opt/ros/humble/share/demo_nodes_cpp/launch/talker.launch.xml")
        );
    }
}
