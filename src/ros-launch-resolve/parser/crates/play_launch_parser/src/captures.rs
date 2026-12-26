//! Capture types for parsed launch entities
//!
//! These types are used by both the XML parser (via LaunchContext) and the Python
//! API (via thread-local context) to store parsed nodes, containers, composable
//! node loads and declared arguments during launch file traversal.
//!
//! The `to_record()` implementations that convert captures to final record types
//! are defined in `python/bridge.rs` (they depend on global parameter state).

/// Captured node data from Python or XML parsing
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct NodeCapture {
    pub package: String,
    pub executable: String,
    pub name: Option<String>,
    pub namespace: Option<String>,
    pub parameters: Vec<(String, String)>,
    pub params_files: Vec<String>,
    /// phase-54 (issue 0007) — the ORDERED parameter-source list carried from
    /// the parser to the record. `parameters` / `params_files` are the legacy
    /// split views.
    pub param_sources: Vec<crate::record::types::ParamSource>,
    pub remappings: Vec<(String, String)>,
    pub arguments: Vec<String>,
    /// `Node(ros_arguments=[...])` — issue #9. Its own `--ros-args` block,
    /// distinct from [`Self::arguments`]. The Python-launch half of the same
    /// gap: `<node ros_args=…>` at least printed a warning, while this was
    /// swallowed into the mock `Node`'s `**_kwargs` with no diagnostic at all.
    pub ros_arguments: Vec<String>,
    pub env_vars: Vec<(String, String)>,
    /// The global parameters (`<set_parameter>`, `SetParameter`) in effect
    /// where this member was declared — positional, as launch applies them.
    /// `None` means "not recorded" and falls back to the final set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub global_params: Option<Vec<(String, String)>>,
    /// Scope ID from the launch tree (set by traverser after capture)
    pub scope_id: Option<usize>,
    /// Phase 94: how many configuration events preceded the declaration
    /// (relative to the batch a `.launch.py` hands over, until the traverser
    /// takes it in). Set when captured.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub config_seq: Option<usize>,
    /// Seconds to wait after launch start before this member is spawned,
    /// accumulated from the enclosing `<timer period="N">` actions. `None`
    /// for the ordinary (undelayed) case. Stamped by the traverser after the
    /// timer body has been walked — see `traverser::delay`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_delay_secs: Option<f64>,
    /// `on_exit=Shutdown()` (or an `EmitEvent` of `launch.events.Shutdown`,
    /// e.g. SSv2's `ShutdownOnce`): this process is required, and its exit
    /// ends the launch. `None` when the frontend did not say.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub on_exit_shutdown: Option<bool>,
    /// `Some(true)` for `<lifecycle_node>` / `LifecycleNode` (phase 86).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lifecycle: Option<bool>,
    /// A lifecycle node's `autostart`, resolved. `None` when not given.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lifecycle_autostart: Option<bool>,
    /// `Some(true)` when the launch configures this lifecycle node and does
    /// not activate it (a `ChangeState` configure event alone, #0108).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lifecycle_configure_only: Option<bool>,
    /// `respawn=` (`Node`, `ExecuteProcess`; #0070), resolved when the
    /// action executed. `Some(true)` only when it is true: false and unset
    /// are both `None`, as the Python dumper records them.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub respawn: Option<bool>,
    /// `respawn_delay=` in seconds, as given. `None` when not given.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub respawn_delay: Option<f64>,
    /// `prefix=`, `cwd=` and the unsets in effect, resolved when the action
    /// executed (#0085, #0087).
    #[serde(flatten, default)]
    pub spawn: crate::record::ProcessSpawn,
}

/// Captured container data from Python or XML parsing
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct ContainerCapture {
    pub name: String,
    pub namespace: String,
    pub package: Option<String>,
    pub executable: Option<String>,
    pub cmd: Vec<String>,
    /// `ComposableNodeContainer(ros_arguments=[...])` — issue #9. Only
    /// consulted when [`Self::cmd`] is empty (the bridge builds the command
    /// itself); a capture that arrived with a ready-made `cmd` already has
    /// them in it.
    pub ros_arguments: Vec<String>,
    /// A container is a `Node`: its own parameters, parameter files,
    /// remappings (global ones first), arguments and environment reach its
    /// process exactly as a node's do.
    #[serde(default)]
    pub parameters: Vec<(String, String)>,
    #[serde(default)]
    pub params_files: Vec<String>,
    #[serde(default)]
    pub remappings: Vec<(String, String)>,
    #[serde(default)]
    pub arguments: Vec<String>,
    #[serde(default)]
    pub env_vars: Vec<(String, String)>,
    /// The global parameters (`<set_parameter>`, `SetParameter`) in effect
    /// where this member was declared — positional, as launch applies them.
    /// `None` means "not recorded" and falls back to the final set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub global_params: Option<Vec<(String, String)>>,
    /// `on_exit=Shutdown()` on the container (#0064).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub on_exit_shutdown: Option<bool>,
    /// `respawn=` / `respawn_delay=` on the container (#0070): a container
    /// is a `Node`. As on [`NodeCapture::respawn`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub respawn: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub respawn_delay: Option<f64>,
    /// Scope ID from the launch tree (set by traverser after capture)
    pub scope_id: Option<usize>,
    /// Phase 94: how many configuration events preceded the declaration
    /// (relative to the batch a `.launch.py` hands over, until the traverser
    /// takes it in). Set when captured.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub config_seq: Option<usize>,
    /// Seconds to wait after launch start before this member is spawned,
    /// accumulated from the enclosing `<timer period="N">` actions. `None`
    /// for the ordinary (undelayed) case. Stamped by the traverser after the
    /// timer body has been walked — see `traverser::delay`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_delay_secs: Option<f64>,
    /// As [`NodeCapture::spawn`].
    #[serde(flatten, default)]
    pub spawn: crate::record::ProcessSpawn,
}

/// Captured composable node data from Python or XML parsing
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct LoadNodeCapture {
    pub package: String,
    pub plugin: String,
    pub target_container_name: String,
    pub node_name: String,
    pub namespace: String,
    pub parameters: Vec<(String, String)>,
    pub remappings: Vec<(String, String)>,
    /// `<extra_arg>` / `ComposableNode(extra_arguments=…)` — issue #0022.
    ///
    /// The capture path is a THIRD place these went missing. `<node_container>`
    /// builds its `LoadNodeRecord`s directly, but a top-level
    /// `<load_composable_node>` is converted to captures by the traverser, and
    /// this struct simply had no field to hold them — so fixing the parser and
    /// the record still left that shape dropping every value.
    pub extra_args: std::collections::HashMap<String, String>,
    /// The global parameters (`<set_parameter>`, `SetParameter`) in effect
    /// where this member was declared — positional, as launch applies them.
    /// `None` means "not recorded" and falls back to the final set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub global_params: Option<Vec<(String, String)>>,
    /// Scope ID from the launch tree (set by traverser after capture)
    pub scope_id: Option<usize>,
    /// Phase 94: how many configuration events preceded the declaration
    /// (relative to the batch a `.launch.py` hands over, until the traverser
    /// takes it in). Set when captured.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub config_seq: Option<usize>,
    /// Seconds to wait after launch start before this member is spawned,
    /// accumulated from the enclosing `<timer period="N">` actions. `None`
    /// for the ordinary (undelayed) case. Stamped by the traverser after the
    /// timer body has been walked — see `traverser::delay`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_delay_secs: Option<f64>,
    /// The line of the `<load_composable_node>`'s `<composable_node>`
    /// (#220). `None` from YAML and Python, never a guess.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_line: Option<u32>,
}

/// A `DeclareLaunchArgument` a `.launch.py` constructed (issue 0030).
///
/// The two flags are what launch's include-time check turns on: an argument
/// with a default is never demanded, and one declared inside an
/// `OpaqueFunction` cannot be seen by `get_launch_arguments` and so is not
/// demanded at include time either (it is checked when it executes).
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct DeclaredArgumentCapture {
    pub name: String,
    pub description: Option<String>,
    pub has_default: bool,
    pub opaque: bool,
    /// The configuration was unset when the declaration EXECUTED, and it has
    /// no default — launch's `DeclareLaunchArgument.execute` raises right
    /// there. Recorded at that moment (C ABI 7), since by the end of the
    /// file a later action may have set it.
    #[serde(default)]
    pub unset_at_execute: bool,
}
