//! Bridge between Python and Rust types

use crate::{
    actions::container::{DEFAULT_CONTAINER_EXECUTABLE, DEFAULT_CONTAINER_PACKAGE},
    captures::{ContainerCapture, LoadNodeCapture, NodeCapture},
    error::Result,
    record::{ComposableNodeContainerRecord, LoadNodeRecord, NodeRecord},
    substitution::LaunchContext,
};
use std::cell::RefCell;

impl NodeCapture {
    /// Convert to NodeRecord and generate command line
    ///
    /// # Arguments
    /// * `global_params` - Global ROS parameters from SetParameter actions (passed from context)
    pub fn to_record(&self, global_params: &Option<Vec<(String, String)>>) -> Result<NodeRecord> {
        // A capture with no package is a process that is not a ROS node
        // (`ExecuteProcess`, `<executable>`): its command is the executable
        // and its arguments, and nothing ROS-specific applies to it.
        if self.package.is_empty() {
            let mut cmd = vec![self.executable.clone()];
            cmd.extend(self.arguments.iter().cloned());
            return Ok(NodeRecord {
                on_exit_shutdown: self.on_exit_shutdown,
                lifecycle: self.lifecycle,
                lifecycle_autostart: self.lifecycle_autostart,
                lifecycle_configure_only: self.lifecycle_configure_only,
                args: (!self.arguments.is_empty()).then(|| self.arguments.clone()),
                cmd,
                env: (!self.env_vars.is_empty()).then(|| self.env_vars.clone()),
                exec_name: self.name.clone().or_else(|| Some(self.executable.clone())),
                executable: self.executable.clone(),
                global_params: None,
                name: self.name.clone().or_else(|| Some(self.executable.clone())),
                namespace: None,
                package: None,
                params: Vec::new(),
                params_files: Vec::new(),
                param_sources: Vec::new(),
                remaps: Vec::new(),
                respawn: self.respawn,
                respawn_delay: self.respawn_delay,
                start_delay_secs: self.start_delay_secs,
                config_seq: self.config_seq,
                param_origins: Vec::new(),
                ros_args: None,
                scope: None,
                spawn: self.spawn.clone(),
                source_line: None,
            });
        }
        // Generate ROS command line (now includes global params)
        let cmd = self.generate_command(global_params);

        // Extract parameter files from command (--params-file arguments), then
        // resolve each path to its raw YAML CONTENT — the model's `params_files`
        // holds file contents (mirrors the native XML path via
        // `generator.rs::load_and_resolve_param_file`, and dump_launch which
        // reads `--params-file` targets verbatim). Storing content keeps the
        // file's per-node (`/**`, FQN) sections intact so the real node filters
        // them at runtime, instead of flattening every section into this node.
        let params_files = self
            .extract_params_files_from_cmd(&cmd)
            .into_iter()
            .map(|path| std::fs::read_to_string(&path).unwrap_or(path))
            .collect();

        Ok(NodeRecord {
            // From the frontend: a `.launch.py` `Node(on_exit=Shutdown())`
            // (see NodeRecord::on_exit_shutdown).
            on_exit_shutdown: self.on_exit_shutdown,
            lifecycle: self.lifecycle,
            lifecycle_autostart: self.lifecycle_autostart,
            lifecycle_configure_only: self.lifecycle_configure_only,
            args: if self.arguments.is_empty() {
                None
            } else {
                Some(self.arguments.clone())
            },
            cmd,
            env: if self.env_vars.is_empty() {
                None
            } else {
                Some(self.env_vars.clone())
            },
            exec_name: Some(self.executable.clone()), // exec_name = executable name
            executable: self.executable.clone(),
            global_params: global_params.clone(),
            name: self.name.clone(),
            namespace: self.namespace.clone(),
            package: Some(self.package.clone()),
            params: self
                .parameters
                .iter()
                .map(|(k, v)| {
                    (
                        k.clone(),
                        crate::record::generator::normalize_param_value(v),
                    )
                })
                .collect(),
            params_files,
            param_sources: Vec::new(),
            remaps: self.remappings.clone(),
            respawn: self.respawn,
            respawn_delay: self.respawn_delay,
            start_delay_secs: self.start_delay_secs,
            config_seq: self.config_seq,
            param_origins: Vec::new(),
            ros_args: (!self.ros_arguments.is_empty()).then(|| self.ros_arguments.clone()),
            scope: None,
            spawn: self.spawn.clone(),
            source_line: None,
        })
    }

    /// Extract parameter file paths from command line
    fn extract_params_files_from_cmd(&self, cmd: &[String]) -> Vec<String> {
        let mut params_files = Vec::new();
        let mut i = 0;
        while i < cmd.len() {
            if cmd[i] == "--params-file" && i + 1 < cmd.len() {
                params_files.push(cmd[i + 1].clone());
                i += 2;
            } else {
                i += 1;
            }
        }
        params_files
    }

    /// Generate ROS 2 command line using the shared `build_ros_command()`.
    fn generate_command(&self, global_params: &Option<Vec<(String, String)>>) -> Vec<String> {
        use crate::record::generator::build_ros_command;

        // Resolve executable path, with ros2 run fallback
        let exec_path = if let Some(path) = find_package_executable(&self.package, &self.executable)
        {
            path
        } else {
            log::warn!(
                "Could not resolve executable path for {}/{}, using 'ros2 run'",
                self.package,
                self.executable
            );
            // ros2 run fallback: return early with custom command format
            let mut cmd = vec![
                "ros2".to_string(),
                "run".to_string(),
                self.package.clone(),
                self.executable.clone(),
            ];
            cmd.extend(self.arguments.clone());
            cmd.push("--ros-args".to_string());
            if let Some(ref name) = self.name {
                cmd.push("-r".to_string());
                cmd.push(format!("__node:={}", name));
            }
            if let Some(ref ns) = self.namespace
                && !ns.is_empty()
                && ns != "/"
            {
                cmd.push("-r".to_string());
                cmd.push(format!("__ns:={}", ns));
            }
            return cmd;
        };

        let empty_gp = Vec::new();
        let gp = global_params.as_deref().unwrap_or(&empty_gp);

        build_ros_command(
            &exec_path,
            self.name.as_deref(),
            self.namespace.as_deref(),
            gp,
            &self.parameters,
            &self.params_files,
            &self.remappings,
            &self.arguments,
            &self.ros_arguments,
        )
    }
}

impl ContainerCapture {
    /// Convert to ComposableNodeContainerRecord
    ///
    /// # Arguments
    /// * `global_params` - Global ROS parameters from SetParameter actions (passed from context)
    pub fn to_record(
        &self,
        global_params: &Option<Vec<(String, String)>>,
    ) -> Result<ComposableNodeContainerRecord> {
        let package = self
            .package
            .clone()
            .unwrap_or_else(|| DEFAULT_CONTAINER_PACKAGE.to_string());
        let executable = self
            .executable
            .clone()
            .unwrap_or_else(|| DEFAULT_CONTAINER_EXECUTABLE.to_string());

        // Generate command if not provided
        let cmd = if self.cmd.is_empty() {
            use crate::record::generator::{build_ros_command, resolve_exec_path};

            let exec_path = resolve_exec_path(&package, &executable);
            let empty_gp = Vec::new();
            let gp = global_params.as_deref().unwrap_or(&empty_gp);
            let ns_ref = if self.namespace.is_empty() || self.namespace == "/" {
                None
            } else {
                Some(self.namespace.as_str())
            };

            build_ros_command(
                &exec_path,
                Some(self.name.as_str()),
                ns_ref,
                gp,
                &self.parameters,
                &self.params_files,
                &self.remappings,
                &self.arguments,
                &self.ros_arguments,
            )
        } else {
            self.cmd.clone()
        };

        Ok(ComposableNodeContainerRecord {
            args: (!self.arguments.is_empty()).then(|| self.arguments.clone()),
            cmd,
            env: (!self.env_vars.is_empty()).then(|| self.env_vars.clone()),
            exec_name: Some(self.name.clone()),
            executable,
            global_params: global_params.clone(),
            name: self.name.clone(),
            namespace: self.namespace.clone(),
            package,
            params: self.parameters.clone(),
            params_files: self
                .params_files
                .iter()
                .map(|path| std::fs::read_to_string(path).unwrap_or_else(|_| path.clone()))
                .collect(),
            param_sources: Vec::new(),
            remaps: self.remappings.clone(),
            respawn: self.respawn,
            respawn_delay: self.respawn_delay,
            on_exit_shutdown: self.on_exit_shutdown,
            start_delay_secs: self.start_delay_secs,
            config_seq: self.config_seq,
            ros_args: (!self.ros_arguments.is_empty()).then(|| self.ros_arguments.clone()),
            scope: None,
            spawn: self.spawn.clone(),
            source_line: None,
        })
    }
}

impl LoadNodeCapture {
    /// Convert to LoadNodeRecord
    ///
    /// # Arguments
    /// * `global_params` - Global ROS parameters from SetParameter actions (passed from context)
    pub fn to_record(
        &self,
        global_params: &Option<Vec<(String, String)>>,
    ) -> Result<LoadNodeRecord> {
        log::debug!(
            "LoadNodeCapture::to_record: node='{}', self.parameters.len()={}",
            self.node_name,
            self.parameters.len()
        );

        // Merge global parameters with node-specific parameters
        let empty_gp = Vec::new();
        let gp = global_params.as_deref().unwrap_or(&empty_gp);
        log::debug!(
            "LoadNodeCapture::to_record: {} global params for node '{}'",
            gp.len(),
            self.node_name
        );

        let merged_params =
            crate::record::generator::merge_params_with_global(gp, &self.parameters);

        log::debug!(
            "LoadNodeCapture::to_record: Final merged_params count={} for node '{}'",
            merged_params.len(),
            self.node_name
        );

        Ok(LoadNodeRecord {
            start_delay_secs: self.start_delay_secs,
            config_seq: self.config_seq,
            package: self.package.clone(),
            plugin: self.plugin.clone(),
            target_container_name: self.target_container_name.clone(),
            node_name: self.node_name.clone(),
            namespace: self.namespace.clone(),
            log_level: None,
            remaps: self.remappings.clone(),
            params: merged_params,
            // Issue #0022 — the FOURTH hop. Even with the parser reading
            // `<extra_arg>`, the action carrying it, and the capture holding
            // it, this conversion still discarded it.
            extra_args: self.extra_args.clone(),
            env: None,
            scope: None,
            source_line: self.source_line,
            global_param_names: crate::record::generator::global_only_names(gp, &self.parameters),
        })
    }
}

/// Push a namespace onto the ROS namespace stack
/// Uses LaunchContext via thread-local storage
///
/// IMPORTANT: Do NOT add "/" prefix here. LaunchContext.push_namespace() handles
/// relative vs absolute namespace semantics correctly:
/// - Relative "ns1" → appended to current (e.g., "/" → "/ns1")
/// - Absolute "/ns1" → used as-is
pub fn push_ros_namespace(namespace: String) -> bool {
    with_launch_context(|ctx| {
        let depth_before = ctx.namespace_depth();
        log::debug!("Pushing ROS namespace to LaunchContext: '{}'", namespace);
        ctx.push_namespace(namespace);
        let did_push = ctx.namespace_depth() > depth_before;
        if !did_push {
            log::debug!("Namespace push was a no-op (empty or root namespace)");
        }
        did_push
    })
}

/// Pop a namespace from the ROS namespace stack
/// Uses LaunchContext via thread-local storage
pub fn pop_ros_namespace() {
    with_launch_context(|ctx| {
        if ctx.namespace_depth() > 1 {
            ctx.pop_namespace();
            log::debug!("Popped ROS namespace from LaunchContext");
        } else {
            log::warn!("Attempted to pop from root namespace in LaunchContext");
        }
    });
}

/// Get the current ROS namespace
/// Uses LaunchContext via thread-local storage
pub fn get_current_ros_namespace() -> String {
    with_launch_context(|ctx| {
        let result = ctx.current_namespace();
        log::debug!("get_current_ros_namespace from LaunchContext: '{}'", result);
        result
    })
}

// ========== Thread-Local LaunchContext (unified context) ==========

thread_local! {
    /// Thread-local storage for the current LaunchContext
    /// This allows Python API classes to access the context without global state
    static CURRENT_LAUNCH_CONTEXT: RefCell<Option<*mut LaunchContext>> = const { RefCell::new(None) };
}

/// Set the current LaunchContext for this thread
/// SAFETY: The caller must ensure the LaunchContext lives for the duration of Python execution
fn set_current_launch_context(ctx: &mut LaunchContext) {
    CURRENT_LAUNCH_CONTEXT.with(|cell| {
        *cell.borrow_mut() = Some(ctx as *mut LaunchContext);
    });
}

/// Get the current LaunchContext for this thread.
/// Returns None if no context is set.
///
/// Private — external code should use `with_launch_context()` or
/// `try_with_launch_context()` which safely scope the borrow.
fn get_current_launch_context() -> Option<*mut LaunchContext> {
    CURRENT_LAUNCH_CONTEXT.with(|cell| *cell.borrow())
}

/// RAII guard that publishes a LaunchContext on creation and puts back
/// whatever was published before it on drop.
///
/// Restoring rather than clearing is what lets executions NEST: a `.launch.py`
/// reaching an `IncludeLaunchDescription` hands control to the traverser,
/// which may run another `.launch.py` with its own context, and the outer file
/// must find its own context again when that returns (C ABI 7).
pub struct LaunchContextGuard {
    previous: Option<*mut LaunchContext>,
}

impl LaunchContextGuard {
    /// Set the thread-local LaunchContext for the duration of this guard's lifetime.
    ///
    /// SAFETY: The caller must ensure the LaunchContext outlives this guard.
    pub fn new(ctx: &mut LaunchContext) -> Self {
        let previous = get_current_launch_context();
        set_current_launch_context(ctx);
        Self { previous }
    }
}

impl Drop for LaunchContextGuard {
    fn drop(&mut self) {
        CURRENT_LAUNCH_CONTEXT.with(|cell| {
            *cell.borrow_mut() = self.previous;
        });
    }
}

/// Take what a Python execution has produced so far out of `ctx`.
///
/// The Python half has its own `LaunchContext` — both halves statically link
/// this crate, so each has its own thread-local (nano-ros issue 0935) — and
/// what it produced has to travel back through the exchange instead.
#[must_use]
pub fn drain_produced(ctx: &mut LaunchContext) -> crate::exchange::Produced {
    crate::exchange::Produced {
        nodes: std::mem::take(ctx.captured_nodes_mut()),
        containers: std::mem::take(ctx.captured_containers_mut()),
        load_nodes: std::mem::take(ctx.captured_load_nodes_mut()),
        declared_arguments: std::mem::take(ctx.captured_declarations_mut()),
        unsupported: ctx.take_unsupported_actions(),
        config_events: ctx.take_config_log(),
        unresolved_packages: ctx.take_unresolved_packages(),
    }
}

/// Execute a closure with access to the current LaunchContext
/// Panics if no context is set
pub fn with_launch_context<F, R>(f: F) -> R
where
    F: FnOnce(&mut LaunchContext) -> R,
{
    let ctx_ptr = get_current_launch_context()
        .expect("No LaunchContext set - Python execution must be called through LaunchTraverser");

    // SAFETY: The pointer is valid for the duration of Python execution
    // as guaranteed by set_current_launch_context
    unsafe { f(&mut *ctx_ptr) }
}

/// Execute a closure with access to the current LaunchContext, if one is set.
///
/// Returns `None` if no context is available (unlike `with_launch_context` which panics).
pub fn try_with_launch_context<F, R>(f: F) -> Option<R>
where
    F: FnOnce(&mut LaunchContext) -> R,
{
    let ctx_ptr = get_current_launch_context()?;
    // SAFETY: The pointer is valid for the duration of Python execution
    // as guaranteed by set_current_launch_context
    Some(unsafe { f(&mut *ctx_ptr) })
}

/// Get a clone of all captured nodes from LaunchContext
/// Panics if no context is set
pub fn get_captured_nodes() -> Vec<NodeCapture> {
    with_launch_context(|ctx| ctx.captured_nodes().to_vec())
}

/// Get a clone of all captured containers from LaunchContext
/// Panics if no context is set
pub fn get_captured_containers() -> Vec<ContainerCapture> {
    with_launch_context(|ctx| ctx.captured_containers().to_vec())
}

/// Get a clone of all captured load_nodes from LaunchContext
/// Panics if no context is set
pub fn get_captured_load_nodes() -> Vec<LoadNodeCapture> {
    with_launch_context(|ctx| ctx.captured_load_nodes().to_vec())
}

/// Update captured nodes in LaunchContext by applying a mutation function
/// Panics if no context is set
pub fn update_captured_nodes<F>(f: F)
where
    F: FnOnce(&mut Vec<NodeCapture>),
{
    with_launch_context(|ctx| {
        let nodes = ctx.captured_nodes_mut();
        f(nodes);
    })
}

/// Update captured containers in LaunchContext by applying a mutation function
/// Panics if no context is set
pub fn update_captured_containers<F>(f: F)
where
    F: FnOnce(&mut Vec<ContainerCapture>),
{
    with_launch_context(|ctx| {
        let containers = ctx.captured_containers_mut();
        f(containers);
    })
}

/// Update captured load_nodes in LaunchContext by applying a mutation function
/// Panics if no context is set
pub fn update_captured_load_nodes<F>(f: F)
where
    F: FnOnce(&mut Vec<LoadNodeCapture>),
{
    with_launch_context(|ctx| {
        let load_nodes = ctx.captured_load_nodes_mut();
        f(load_nodes);
    })
}

// ========== Helper Functions ==========

/// Find a ROS 2 executable: `<package prefix>/lib/<package>/<executable>`.
///
/// As `ros2 launch`'s `ExecutableInPackage` does it: the package's prefix is
/// the one `ament_index` reports (the first on `AMENT_PREFIX_PATH` that
/// registers it), and the executable must be in that prefix -- an executable
/// of the same name in an underlay does not stand in for a missing one, or a
/// binary and its share files could come from different installs. Only an
/// unsourced environment falls back to `/opt/ros/<distro>`.
pub fn find_package_executable(package_name: &str, executable: &str) -> Option<String> {
    let in_prefix = |prefix: &str| {
        let exec_path = format!("{}/lib/{}/{}", prefix, package_name, executable);
        std::path::Path::new(&exec_path).exists().then(|| {
            log::debug!("Resolved executable: {} -> {}", executable, exec_path);
            exec_path
        })
    };

    if let Ok(prefix_path) = std::env::var("AMENT_PREFIX_PATH") {
        let found = crate::substitution::types::ament_package_prefix(&prefix_path, package_name)
            .and_then(|prefix| in_prefix(&prefix));
        if found.is_none() {
            log::debug!(
                "Could not resolve executable path for {}/{}",
                package_name,
                executable
            );
        }
        return found;
    }

    let distros = std::env::var("ROS_DISTRO").into_iter().chain(
        crate::substitution::types::KNOWN_ROS_DISTROS
            .iter()
            .map(|d| d.to_string()),
    );
    for distro in distros {
        if let Some(found) = in_prefix(&format!("/opt/ros/{}", distro)) {
            return Some(found);
        }
    }

    log::debug!(
        "Could not resolve executable path for {}/{}",
        package_name,
        executable
    );
    None
}

// ========== Capture Functions (use LaunchContext via thread-local) ==========

/// Capture a node to LaunchContext
pub fn capture_node(node: NodeCapture) {
    with_launch_context(|ctx| ctx.capture_node(node));
}

/// Capture a container to LaunchContext
pub fn capture_container(container: ContainerCapture) {
    with_launch_context(|ctx| ctx.capture_container(container));
}

/// Capture a load_node to LaunchContext
pub fn capture_load_node(load_node: LoadNodeCapture) {
    with_launch_context(|ctx| ctx.capture_load_node(load_node));
}

/// Report an action the Python frontend recognised but could not model.
///
/// The Python half has no record of its own; this is how a mock action says
/// "the thing I was asked to represent is not in the output". `detail` says
/// WHAT was lost when it is not the whole subtree.
pub fn note_unsupported_action(action: &str, detail: Option<String>) {
    with_launch_context(|ctx| ctx.note_unsupported_action(action.to_string(), detail));
}

/// Record a `DeclareLaunchArgument` (issue 0030), stamped with whether an
/// `OpaqueFunction` is executing right now — the one fact the executor knows
/// and the stand-in does not.
pub fn capture_declaration(mut declaration: crate::captures::DeclaredArgumentCapture) {
    with_launch_context(|ctx| {
        declaration.opaque |= ctx.in_opaque_function();
        ctx.capture_declaration(declaration);
    });
}

pub fn enter_opaque_function() {
    with_launch_context(|ctx| ctx.enter_opaque_function());
}

pub fn leave_opaque_function() {
    with_launch_context(|ctx| ctx.leave_opaque_function());
}
