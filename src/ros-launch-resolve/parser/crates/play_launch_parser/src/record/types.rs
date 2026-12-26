//! record.json data structures

use serde::{Deserialize, Serialize};
use std::{collections::HashMap, path::Path};

/// Origin of a scope — identifies the launch file.
/// None for group scopes (anonymous).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ScopeOrigin {
    /// ROS package name (extracted from ament install path, may be None)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pkg: Option<String>,
    /// Launch file name (basename, e.g. "sensing.launch.xml")
    pub file: String,
    /// Resolved absolute path of the launch file (new in Phase 40; needed for
    /// provider-sidecar contract lookup). None in records produced by older
    /// parsers.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub path: Option<String>,
}

/// Resolve `path` to a canonicalized absolute path string.
///
/// Uses `fs::canonicalize` when possible (resolves symlinks, `.`/`..`); falls
/// back to an absolutized (but not canonicalized) path if canonicalization
/// fails (e.g. the file doesn't exist on disk, as in some test fixtures).
/// Never panics.
pub fn canonicalize_path(path: &Path) -> String {
    match std::fs::canonicalize(path) {
        Ok(canonical) => canonical.to_string_lossy().into_owned(),
        Err(_) => {
            // Lexically collapse `.`/`..` so the fallback matches Python's
            // os.path.realpath, which normalizes dot-segments even for paths
            // it cannot stat. Without this, a nonexistent include containing
            // `..` would break cross-parser path parity.
            absolute_path(path).to_string_lossy().into_owned()
        }
    }
}

/// Absolutize `path` the way `os.path.abspath` does: join a relative path onto
/// the current working directory, then collapse `.`/`..` lexically. Symlinks
/// are deliberately NOT resolved — that is the difference from
/// [`canonicalize_path`], and it is the behaviour `launch` has.
///
/// This is what backs `$(dirname)`. ROS 2's
/// `IncludeLaunchDescription._get_launch_file_directory()` takes
/// `os.path.abspath(location)` FIRST and only then `os.path.dirname()`, so
/// `$(dirname)` is absolute for every invocation form — a bare filename, a
/// `./relative` one, or an absolute path. Deriving the directory from the path
/// as typed instead gives `""` for `f.launch.xml` (issue 0034) and `"."` for
/// `./f.launch.xml`, neither of which is what `ros2 launch` resolves.
/// Resolving symlinks here would diverge from `launch` under
/// `colcon build --symlink-install`, where a launch file installed into
/// `share/` points back into the source tree.
///
/// Never panics; falls back to the path as given if the cwd cannot be read.
pub fn absolute_path(path: &Path) -> std::path::PathBuf {
    let absolute = if path.is_absolute() {
        path.to_path_buf()
    } else {
        std::env::current_dir()
            .map(|cwd| cwd.join(path))
            .unwrap_or_else(|_| path.to_path_buf())
    };
    lexical_normalize(&absolute)
}

/// Lexical `.`/`..` collapse (no filesystem access). Mirrors the dot-segment
/// handling of `os.path.normpath`/`realpath` for nonexistent paths.
fn lexical_normalize(path: &Path) -> std::path::PathBuf {
    use std::path::Component;
    let mut out = std::path::PathBuf::new();
    for comp in path.components() {
        match comp {
            Component::CurDir => {}
            Component::ParentDir => {
                // Pop a normal component if present; at the root, `..` is a
                // no-op (same as normpath on absolute paths).
                if !out.pop() {
                    out.push(Component::RootDir);
                }
            }
            other => out.push(other.as_os_str()),
        }
    }
    out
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

/// A scope in the launch tree.
/// File scopes have `origin: Some(...)` — one per launch file invocation.
/// Group scopes have `origin: None` — one per `<group>` that modifies
/// namespace, env, or global params.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ScopeEntry {
    pub id: usize,
    /// None for group scopes, Some for file scopes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub origin: Option<ScopeOrigin>,
    /// Accumulated ROS namespace at this scope level
    pub ns: String,
    /// Launch arguments passed to this scope (file scopes only)
    #[serde(default, skip_serializing_if = "HashMap::is_empty")]
    pub args: HashMap<String, String>,
    /// Parent scope ID (None for root)
    pub parent: Option<usize>,
    /// The entries of [`RecordJson::config_log`] made while this file ran,
    /// `[start, end)`: its include's arguments, its own declarations and
    /// `<let>`s, and the files it included (phase 94).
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
    /// known path — always populated by current parsers, may be `None` when
    /// reading older records).
    pub fn path(&self) -> Option<&str> {
        self.origin.as_ref().and_then(|o| o.path.as_deref())
    }
}

/// Table of all scopes encountered during parsing.
/// The root scope has id=0 and parent=None.
/// Parent references form the launch tree (files + groups).
#[derive(Debug, Clone, Default)]
pub struct ScopeTable {
    entries: Vec<ScopeEntry>,
}

impl ScopeTable {
    pub fn new() -> Self {
        Self {
            entries: Vec::new(),
        }
    }

    /// Push a file scope, returning its ID.
    ///
    /// `path` should be the canonicalized absolute path of the launch file
    /// (see [`canonicalize_path`]).
    #[allow(clippy::too_many_arguments)]
    pub fn push(
        &mut self,
        pkg: Option<String>,
        file: String,
        path: String,
        ns: String,
        args: HashMap<String, String>,
        parent: Option<usize>,
    ) -> usize {
        let id = self.entries.len();
        self.entries.push(ScopeEntry {
            id,
            origin: Some(ScopeOrigin {
                pkg,
                file,
                path: Some(path),
            }),
            ns,
            args,
            parent,
            config_span: None,
            entry_context: None,
            include_line: None,
            arg_lines: Default::default(),
        });
        id
    }

    /// Push a group scope (anonymous, no file), returning its ID.
    pub fn push_group(&mut self, ns: String, parent: Option<usize>) -> usize {
        let id = self.entries.len();
        self.entries.push(ScopeEntry {
            id,
            origin: None,
            ns,
            args: HashMap::new(),
            parent,
            config_span: None,
            entry_context: None,
            include_line: None,
            arg_lines: Default::default(),
        });
        id
    }

    /// Record where an include was written (#220): its line in the parent
    /// file and each argument's line.
    pub fn set_include_origin(
        &mut self,
        id: usize,
        line: Option<u32>,
        arg_lines: std::collections::BTreeMap<String, u32>,
    ) {
        if let Some(entry) = self.entries.get_mut(id) {
            entry.include_line = line;
            entry.arg_lines = arg_lines;
        }
    }

    /// Record what an include saw where it was included (phase 106).
    pub fn set_entry_context(&mut self, id: usize, context: EntryContext) {
        if let Some(entry) = self.entries.get_mut(id) {
            entry.entry_context = Some(context);
        }
    }

    /// Record the configuration events a file scope's run covered.
    pub fn set_config_span(&mut self, id: usize, start: usize, end: usize) {
        if let Some(entry) = self.entries.get_mut(id) {
            entry.config_span = Some((start, end));
        }
    }

    /// Update the args of an existing scope entry.
    /// Called after traversal to include args resolved from defaults.
    pub fn update_args(&mut self, id: usize, args: HashMap<String, String>) {
        if let Some(entry) = self.entries.get_mut(id) {
            entry.args = args;
        }
    }

    pub fn get(&self, id: usize) -> Option<&ScopeEntry> {
        self.entries.get(id)
    }

    pub fn entries(&self) -> &[ScopeEntry] {
        &self.entries
    }

    pub fn into_entries(self) -> Vec<ScopeEntry> {
        self.entries
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
}

/// Extract ROS package name from an ament install path.
/// Looks for `/share/<pkg>/` in the path.
pub fn extract_package_from_path(path: &Path) -> Option<String> {
    let path_str = path.to_str()?;
    const SHARE_PREFIX: &str = "/share/";
    if let Some(share_pos) = path_str.find(SHARE_PREFIX) {
        let after_share = &path_str[share_pos + SHARE_PREFIX.len()..];
        // Package name is the next path component
        if let Some(slash_pos) = after_share.find('/') {
            let pkg = &after_share[..slash_pos];
            if !pkg.is_empty() {
                return Some(pkg.to_string());
            }
        }
    }
    None
}

/// One launch action the parser recognised as an action but does not
/// implement, and therefore DROPPED — it and everything under it is absent
/// from this record.
///
/// Before this existed the only trace was a `log::warn!` line, which no
/// caller could see and no exit status reflected: `play_launch check`
/// returned 0 on a launch file whose nodes it had silently thrown away
/// (`<timer>` was the motivating case — an entire delayed subtree vanished
/// and `check` called the result clean). Carrying them in the record makes
/// the loss a VALUE, so `check` can refuse on it.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DroppedAction {
    /// The frontend tag / YAML key that was dropped (`"timer"`, `"log"`, …).
    pub action: String,
    /// Launch file it appeared in, as an absolute path when known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub file: Option<String>,
    /// What was actually lost, when it is not the default "this action and
    /// everything nested inside it is missing". The Python frontend needs
    /// this: there, a `TimerAction`'s child `Node(...)` objects construct
    /// themselves (and so are captured) before the timer sees them, so the
    /// NODES survive and only the DELAY is discarded — a materially
    /// different failure, and one that reads as success if described with
    /// the same sentence.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detail: Option<String>,
}

/// One change to the launch configurations, in the order the launch ran
/// (phase 94): what a contract's `$(var)` reads, with where it was made.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ConfigEvent {
    pub kind: ConfigEventKind,
    /// The configuration set or unset (`set`, `unset`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    /// The value set (`set`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub value: Option<String>,
    /// What set it: `cli`, `arg` (a declaration's default), `let`,
    /// `include` (an include's argument), `group` (a group's forwarded
    /// configuration).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub origin: Option<String>,
    /// The launch file (its name) and line it was made at, when known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub file: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub line: Option<usize>,
}

/// What a [`ConfigEvent`] does.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ConfigEventKind {
    /// A configuration is set.
    Set,
    /// A configuration is unset.
    Unset,
    /// A scoped group saved every configuration (`PushLaunchConfigurations`).
    Push,
    /// ...and put them back (`PopLaunchConfigurations`).
    Pop,
    /// Every configuration is cleared (`ResetLaunchConfigurations`).
    Reset,
}

impl ConfigEvent {
    /// A `set` of `name` to `value`.
    pub fn set(name: &str, value: &str, origin: &str) -> Self {
        ConfigEvent {
            kind: ConfigEventKind::Set,
            name: Some(name.to_string()),
            value: Some(value.to_string()),
            origin: Some(origin.to_string()),
            file: None,
            line: None,
        }
    }

    /// An event with no name (`push`, `pop`, `reset`).
    pub fn bare(kind: ConfigEventKind) -> Self {
        ConfigEvent {
            kind,
            name: None,
            value: None,
            origin: None,
            file: None,
            line: None,
        }
    }
}

/// Where an inline `<param>` whose value is a substitution was written.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParamOrigin {
    pub name: String,
    /// The value as written (`$(var lidar_hz)`).
    pub written: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub file: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub line: Option<usize>,
}

/// Root structure for record.json
/// Fields ordered to match Python output
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RecordJson {
    pub container: Vec<ComposableNodeContainerRecord>,
    pub file_data: HashMap<String, String>,
    pub lifecycle_node: Vec<String>,
    pub load_node: Vec<LoadNodeRecord>,
    pub node: Vec<NodeRecord>,
    /// Launch configuration variables (e.g., from DeclareLaunchArgument or CLI args)
    /// Maps variable names to their resolved values
    #[serde(default, skip_serializing_if = "HashMap::is_empty")]
    pub variables: HashMap<String, String>,
    /// Launch tree scope table — each entry is one launch file invocation.
    /// Parent references form the include tree.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub scopes: Vec<ScopeEntry>,
    /// Actions this parser recognised but does not implement, and dropped
    /// along with everything nested under them. Empty in the ordinary case;
    /// `check` refuses a launch file with any entry here unless explicitly
    /// told not to.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub dropped_actions: Vec<DroppedAction>,
    /// Every change to the launch configurations, in order (phase 94).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub config_log: Vec<ConfigEvent>,
    /// `--missing-packages collect` (#386): every package the launch tree
    /// located and that is not installed, one entry per reference, in
    /// resolve order. Non-empty means the record is PARTIAL — what depended
    /// on these packages was skipped or holds a placeholder. Always empty in
    /// the default mode, which fails instead.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub unresolved_packages: Vec<crate::missing_packages::UnresolvedPackageRef>,
}

impl RecordJson {
    pub fn new() -> Self {
        Self {
            container: Vec::new(),
            file_data: HashMap::new(),
            lifecycle_node: Vec::new(),
            load_node: Vec::new(),
            node: Vec::new(),
            variables: HashMap::new(),
            scopes: Vec::new(),
            dropped_actions: Vec::new(),
            config_log: Vec::new(),
            unresolved_packages: Vec::new(),
        }
    }

    pub fn to_json(&self) -> serde_json::Result<String> {
        serde_json::to_string_pretty(self)
    }
}

impl Default for RecordJson {
    fn default() -> Self {
        Self::new()
    }
}

/// Node record structure
/// phase-54 (issue 0007) — one parameter source in ROS's ordered model.
///
/// `launch_ros` keeps ONE list per node: `parse_nested_parameters` appends an
/// entry per `<param>` child in document order, and `execute` emits
/// `--params-file` / `-p` in that order (materializing an inline dict into a
/// temp file first). Kind carries NO precedence — position does. Serialized
/// as an externally-tagged enum so a record stays human-readable.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ParamSource {
    /// An inline `<param name= value=/>` (or a global param, which ROS applies
    /// before the node's own — those occupy the head of the list).
    Inline { name: String, value: String },
    /// A `<param from=/>` parameter file — the RESOLVED YAML CONTENT, matching
    /// `params_files` (the spawn path materializes it to a temp file and
    /// passes `--params-file`). A launch-created temp params file is expanded
    /// into `Inline` entries instead, mirroring what the Python dumper does.
    File {
        content: String,
        /// The file the content was read from (play_launch phase 94: the
        /// provenance a contract value read from it names). Absent for a
        /// record from an older parser or the Python dumper.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        path: Option<String>,
    },
}

/// What a process starts IN and UNDER, beyond its command line: the
/// variables launch removed from its environment, the command it runs under,
/// and its working directory (#0085, #0087); and how it ENDS: how long it
/// has to stop at shutdown (#0084) and which exits end the launch (#0090). Flattened into the process
/// records, so each key is omitted when empty and a record without them
/// reads as before.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ProcessSpawn {
    /// `<unset_env>` / `UnsetEnvironmentVariable` in effect where the process
    /// was declared, minus any name its own environment sets again. Sorted.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub env_unset: Vec<String>,
    /// `launch-prefix` / `prefix=`, after substitution, or the `launch-prefix`
    /// launch configuration when the action gave none (filtered by
    /// `launch-prefix-filter`), exactly as launch's `Executable.prepare`
    /// chooses. Split with shell rules and prepended to argv at spawn.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub launch_prefix: Option<String>,
    /// `cwd`, after substitution. `None` is the launcher's own.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cwd: Option<String>,
    /// `output`, after substitution (#0112): where the process's stdout and
    /// stderr go (`screen`, `both`, `own_log`, `full`). `None` is launch's
    /// default, `log`, and is what an explicit `log` is recorded as.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub output: Option<String>,
    /// How the process is stopped at shutdown (#0084): seconds from the
    /// SIGINT to a SIGTERM (`sigterm_timeout`, the action's own, else the
    /// `sigterm_timeout` launch configuration). `None` is launch's default,
    /// 5, and is what any value equal to it is recorded as.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sigterm_timeout: Option<f64>,
    /// Seconds from that SIGTERM to a SIGKILL (`sigkill_timeout`), likewise.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sigkill_timeout: Option<f64>,
    /// The exit codes on which the process's exit ends the launch, from an
    /// `on_exit` that is a function of the exit event (#0090), evaluated
    /// for every code at parse time. A function that shuts down on every
    /// code is `on_exit_shutdown` instead.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shutdown_on_exit_codes: Option<ExitCodes>,
}

/// The codes a process can exit with, in `launch`'s terms: a status 0 to
/// 255, or `-N` for a death by signal N (1 to 64).
pub fn all_exit_codes() -> impl Iterator<Item = i32> {
    (0..=255).chain((1..=64).map(|s| -s))
}

/// A set of exit codes (#0090), written whichever way is shorter. The same
/// shape as the SystemModel's `ExitCodes` and the Python dumper's: a map
/// with `only` or `except`, each list sorted.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum ExitCodes {
    /// These codes, and no other.
    Only { only: Vec<i32> },
    /// Every code but these.
    Except { except: Vec<i32> },
}

impl ExitCodes {
    /// Whether an exit with `code` is in the set.
    pub fn contains(&self, code: i32) -> bool {
        match self {
            ExitCodes::Only { only } => only.contains(&code),
            ExitCodes::Except { except } => !except.contains(&code),
        }
    }

    /// The set as the codes it holds, out of [`all_exit_codes`].
    pub fn codes(&self) -> std::collections::BTreeSet<i32> {
        all_exit_codes().filter(|c| self.contains(*c)).collect()
    }

    /// The shorter spelling of `codes`; `None` for an empty set. A set of
    /// every code is `Except { except: [] }`: the caller decides whether
    /// that is `on_exit_shutdown` instead.
    pub fn from_codes(codes: &std::collections::BTreeSet<i32>) -> Option<Self> {
        if codes.is_empty() {
            return None;
        }
        let rest: Vec<i32> = all_exit_codes().filter(|c| !codes.contains(c)).collect();
        let mut only: Vec<i32> = codes.iter().copied().collect();
        only.sort_unstable();
        let mut except = rest;
        except.sort_unstable();
        Some(if only.len() <= except.len() {
            ExitCodes::Only { only }
        } else {
            ExitCodes::Except { except }
        })
    }

    /// Every code a process can exit with.
    pub fn is_every_code(&self) -> bool {
        matches!(self, ExitCodes::Except { except } if except.is_empty())
    }

    /// The union of two sets (two handlers on one process).
    pub fn union(a: Option<&Self>, b: Option<&Self>) -> Option<Self> {
        let mut codes = a.map(Self::codes).unwrap_or_default();
        codes.extend(b.map(Self::codes).unwrap_or_default());
        Self::from_codes(&codes)
    }
}

/// Fields ordered alphabetically to match Python output
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NodeRecord {
    pub args: Option<Vec<String>>,
    pub cmd: Vec<String>,
    pub env: Option<Vec<(String, String)>>,
    pub exec_name: Option<String>,
    pub executable: String,
    pub global_params: Option<Vec<(String, String)>>,
    /// `Some(true)` for a managed node: `<lifecycle_node>` / `LifecycleNode`
    /// (play_launch phase 86). Omitted otherwise, so a record with no
    /// lifecycle node is byte-identical to one written before this field.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lifecycle: Option<bool>,
    /// A lifecycle node's `autostart` (Jazzy), resolved to a bool. `None`
    /// when the launch file did not say — which is not the same as `false`
    /// only in the record; both mean "no autostart" downstream.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lifecycle_autostart: Option<bool>,
    /// `Some(true)` when the launch configures this lifecycle node and does
    /// not activate it (#0108): `autostart: configure` in the model.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lifecycle_configure_only: Option<bool>,
    pub name: Option<String>,
    pub namespace: Option<String>,
    /// `on_exit=Shutdown()` — this node is required, and its exit takes the whole
    /// launch down. Optional and defaulted so records written before this field
    /// still deserialize.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub on_exit_shutdown: Option<bool>,
    pub package: Option<String>,
    pub params: Vec<(String, String)>,
    pub params_files: Vec<String>,
    /// phase-54 (issue 0007) — the ORDERED parameter-source list; `params` /
    /// `params_files` above are the legacy split views kept for back-compat.
    /// Additive: omitted when empty so existing records round-trip
    /// byte-identical. Global params occupy the head (ROS applies them before
    /// the node's own).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_sources: Vec<ParamSource>,
    pub remaps: Vec<(String, String)>,
    pub respawn: Option<bool>,
    pub respawn_delay: Option<f64>,
    pub ros_args: Option<Vec<String>>,
    /// Scope ID referencing the scopes table (launch file origin)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scope: Option<usize>,
    /// The 1-based line of the element that made this record, when known
    /// (#220): XML only. YAML and Python leave it absent, never a guess.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_line: Option<u32>,
    /// `<timer period="N">` — seconds to wait after launch start before this
    /// member is spawned (ROS 2's `TimerAction`, frontend tag `timer`).
    /// Nested timers ADD: a `<timer period="2">` inside a `<timer period="3">`
    /// yields `5.0`, which is when the inner action actually fires.
    /// `None` = no enclosing timer, i.e. start immediately. Additive and
    /// defaulted so records written before this field still deserialize.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_delay_secs: Option<f64>,
    /// Phase 94: how many entries of [`RecordJson::config_log`] had
    /// happened where this member was declared -- the point a contract's
    /// `$(var x @<node>)` reads the launch configurations at.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub config_seq: Option<usize>,
    /// Phase 94: where each inline `<param>` whose value is a substitution
    /// was written, for `check --explain` to follow a value to its source.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_origins: Vec<ParamOrigin>,
    /// See [`ProcessSpawn`].
    #[serde(flatten, default)]
    pub spawn: ProcessSpawn,
}

/// Composable node container record
/// Contains all information needed to spawn the container process
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ComposableNodeContainerRecord {
    pub args: Option<Vec<String>>,
    pub cmd: Vec<String>,
    pub env: Option<Vec<(String, String)>>,
    pub exec_name: Option<String>,
    pub executable: String,
    pub global_params: Option<Vec<(String, String)>>,
    pub name: String,
    pub namespace: String,
    pub package: String,
    pub params: Vec<(String, String)>,
    pub params_files: Vec<String>,
    /// phase-54 (issue 0007) — the ORDERED parameter-source list; `params` /
    /// `params_files` above are the legacy split views kept for back-compat.
    /// Additive: omitted when empty so existing records round-trip
    /// byte-identical. Global params occupy the head (ROS applies them before
    /// the node's own).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_sources: Vec<ParamSource>,
    pub remaps: Vec<(String, String)>,
    pub respawn: Option<bool>,
    pub respawn_delay: Option<f64>,
    /// `on_exit=Shutdown()` on the container (#0064): its exit ends the
    /// launch. Defaulted so records written before this field deserialize.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub on_exit_shutdown: Option<bool>,
    pub ros_args: Option<Vec<String>>,
    /// Scope ID referencing the scopes table (launch file origin)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scope: Option<usize>,
    /// The 1-based line of the element that made this record, when known
    /// (#220): XML only. YAML and Python leave it absent, never a guess.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_line: Option<u32>,
    /// `<timer period="N">` — seconds to wait after launch start before this
    /// member is spawned (ROS 2's `TimerAction`, frontend tag `timer`).
    /// Nested timers ADD: a `<timer period="2">` inside a `<timer period="3">`
    /// yields `5.0`, which is when the inner action actually fires.
    /// `None` = no enclosing timer, i.e. start immediately. Additive and
    /// defaulted so records written before this field still deserialize.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_delay_secs: Option<f64>,
    /// Phase 94: how many entries of [`RecordJson::config_log`] had
    /// happened where this member was declared -- the point a contract's
    /// `$(var x @<node>)` reads the launch configurations at.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub config_seq: Option<usize>,
    /// See [`ProcessSpawn`].
    #[serde(flatten, default)]
    pub spawn: ProcessSpawn,
}

/// Load node record (for composable nodes)
/// Fields ordered alphabetically to match Python output
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LoadNodeRecord {
    pub env: Option<Vec<(String, String)>>,
    pub extra_args: HashMap<String, String>,
    pub log_level: Option<String>,
    pub namespace: String,
    pub node_name: String,
    pub package: String,
    pub params: Vec<(String, String)>,
    pub plugin: String,
    pub remaps: Vec<(String, String)>,
    pub target_container_name: String,
    /// Scope ID referencing the scopes table (launch file origin)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scope: Option<usize>,
    /// The 1-based line of the element that made this record, when known
    /// (#220): XML only. YAML and Python leave it absent, never a guess.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_line: Option<u32>,
    /// `<timer period="N">` — seconds to wait after launch start before this
    /// member is spawned (ROS 2's `TimerAction`, frontend tag `timer`).
    /// Nested timers ADD: a `<timer period="2">` inside a `<timer period="3">`
    /// yields `5.0`, which is when the inner action actually fires.
    /// `None` = no enclosing timer, i.e. start immediately. Additive and
    /// defaulted so records written before this field still deserialize.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_delay_secs: Option<f64>,
    /// Phase 94: how many entries of [`RecordJson::config_log`] had
    /// happened where this member was declared -- the point a contract's
    /// `$(var x @<node>)` reads the launch configurations at.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub config_seq: Option<usize>,
    /// The names in `params` whose value is a scope-wide global parameter
    /// (`SetParameter`, `<set_parameter>`) the node does not set itself.
    /// `params` merges them in, as the LoadNode request carries them; this
    /// says which entries were a broadcast rather than addressed to the node.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub global_param_names: Vec<String>,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The fallback for nonexistent paths must collapse `.`/`..` exactly like
    /// Python's os.path.realpath does for paths it cannot stat — otherwise the
    /// two parsers emit different `origin.path` strings for the same include.
    #[test]
    fn test_canonicalize_fallback_normalizes_dot_segments() {
        let p = Path::new("/nonexistent_dir_for_test/a/b/../c/./x.launch.xml");
        assert_eq!(
            canonicalize_path(p),
            "/nonexistent_dir_for_test/a/c/x.launch.xml"
        );
        // `..` at the root is a no-op, as in normpath.
        let q = Path::new("/nonexistent_dir_for_test/../../y.launch.xml");
        assert_eq!(canonicalize_path(q), "/y.launch.xml");
    }

    #[test]
    fn test_empty_record() {
        let record = RecordJson::new();
        assert_eq!(record.node.len(), 0);
        assert_eq!(record.container.len(), 0);
        assert_eq!(record.load_node.len(), 0);
        assert_eq!(record.lifecycle_node.len(), 0);
        assert_eq!(record.file_data.len(), 0);
        assert_eq!(record.variables.len(), 0);
    }

    #[test]
    fn test_serialize_empty() {
        let record = RecordJson::new();
        let json = record.to_json().unwrap();
        assert!(json.contains("\"node\""));
        assert!(json.contains("\"container\""));
        assert!(json.contains("\"load_node\""));
        assert!(json.contains("\"lifecycle_node\""));
        assert!(json.contains("\"file_data\""));
        // Note: "variables" is skipped when empty (matches Python behavior)
    }

    #[test]
    fn test_serialize_node_record() {
        let node = NodeRecord {
            start_delay_secs: None,
            config_seq: None,
            param_origins: Vec::new(),
            on_exit_shutdown: None,
            lifecycle: None,
            lifecycle_autostart: None,
            lifecycle_configure_only: None,
            args: None,
            cmd: vec![
                "/path/to/talker".to_string(),
                "--ros-args".to_string(),
                "-r".to_string(),
                "__node:=talker".to_string(),
            ],
            env: None,
            exec_name: Some("talker-1".to_string()),
            executable: "talker".to_string(),
            global_params: None,
            name: Some("/talker".to_string()),
            namespace: Some("/".to_string()),
            package: Some("demo_nodes_cpp".to_string()),
            params: vec![("rate".to_string(), "10.0".to_string())],
            params_files: vec![],
            param_sources: Vec::new(),
            remaps: vec![("chatter".to_string(), "/chat".to_string())],
            respawn: Some(false),
            respawn_delay: None,
            ros_args: None,
            scope: None,
            spawn: Default::default(),
            source_line: None,
        };

        let json = serde_json::to_string(&node).unwrap();
        assert!(json.contains("\"executable\":\"talker\""));
        assert!(json.contains("\"package\":\"demo_nodes_cpp\""));
    }

    #[test]
    fn test_tuple_serialization() {
        let node = NodeRecord {
            start_delay_secs: None,
            config_seq: None,
            param_origins: Vec::new(),
            on_exit_shutdown: None,
            lifecycle: None,
            lifecycle_autostart: None,
            lifecycle_configure_only: None,
            args: None,
            cmd: vec![],
            env: None,
            exec_name: None,
            executable: "node".to_string(),
            global_params: None,
            name: None,
            namespace: None,
            package: None,
            params: vec![
                ("param1".to_string(), "value1".to_string()),
                ("param2".to_string(), "value2".to_string()),
            ],
            params_files: vec![],
            param_sources: Vec::new(),
            remaps: vec![],
            respawn: None,
            respawn_delay: None,
            ros_args: None,
            scope: None,
            spawn: Default::default(),
            source_line: None,
        };

        let json = serde_json::to_string(&node).unwrap();
        // Tuples should serialize as arrays
        assert!(json.contains("[\"param1\",\"value1\"]"));
        assert!(json.contains("[\"param2\",\"value2\"]"));
    }
}
