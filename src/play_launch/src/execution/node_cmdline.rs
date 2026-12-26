use eyre::{Context, bail};
use itertools::{Itertools, chain};
use ros_launch_manifest_model as model;
use ros_launch_resolve::ros::launch_dump::{NodeRecord, ParamSource};
use serde::{Deserialize, Serialize};
use std::{
    borrow::{Borrow, Cow},
    collections::{BTreeMap, HashMap, HashSet},
    fs,
    path::{Path, PathBuf},
    process::Command,
};

/// The command line information to execute a ROS node.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct NodeCommandLine {
    pub command: Vec<String>,
    pub user_args: Vec<String>,
    /// `-r` rules in launch_ros's order: `__node`, `__ns`, then the
    /// context's `SetRemap` rules and the node's own. rcl applies the FIRST
    /// rule matching a name, so a repeated `from` is kept, not collapsed.
    pub remaps: Vec<(String, String)>,
    pub params: HashMap<String, String>,
    pub params_files: HashSet<PathBuf>,
    /// Overrides YAML file written from inline params (global + node-specific).
    /// Rendered as the last `--params-file` so it overrides all earlier files.
    pub overrides_file: Option<PathBuf>,
    /// phase-54 (issue 0007) — the ORDERED `--params-file` sequence built from
    /// `NodeRecord::param_sources`. When non-empty this REPLACES
    /// `params_files` + `overrides_file` at render time: ROS emits one
    /// `--params-file` per source in list order (an inline dict is
    /// materialized into a temp file and takes its position), so position is
    /// the only precedence. Empty for records predating the field, where the
    /// legacy set + overrides-last path still applies.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ordered_params_files: Vec<PathBuf>,
    pub log_level: Option<String>,
    pub log_config_file: Option<PathBuf>,
    pub rosout_logs: Option<bool>,
    pub stdout_logs: Option<bool>,
    pub enclave: Option<String>,
    pub env: HashMap<String, String>,
    /// Variables the process starts WITHOUT (`<unset_env>`, #0085): removed
    /// from what play_launch passes down, before [`Self::env`] is applied, so
    /// a name the process's own environment sets again keeps that value.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub env_unset: Vec<String>,
    /// `launch-prefix` split as launch's `shlex.split` splits it (#0085):
    /// argv starts with these words, in front of the executable — including
    /// play_launch's own container binary when `--container-mode` replaced
    /// the launch file's.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub prefix: Vec<String>,
    /// The working directory the process starts in (`cwd`, #0087). `None`
    /// is play_launch's own.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cwd: Option<PathBuf>,
    /// The CPUs the plan gives the node. When they are the CPU partition's,
    /// the process is started through the partition helper.
    #[serde(skip)]
    pub cpus: Option<play_launch::sched::CpuSet>,
}

/// The parts of a [`NodeCommandLine`] a record's `ProcessSpawn` fields give.
fn spawn_parts(record: &NodeRecord) -> (Vec<String>, Vec<String>, Option<PathBuf>) {
    (
        record.env_unset.clone(),
        record
            .launch_prefix
            .as_deref()
            .map(play_launch_parser::actions::process::prefix_words)
            .unwrap_or_default(),
        record.cwd.as_ref().map(PathBuf::from),
    )
}

/// Substitute $(var name) patterns with values from the variables map
fn substitute_variables(text: &str, variables: &HashMap<String, String>) -> String {
    let mut result = text.to_string();

    // Pattern: $(var name)
    // Use regex-free approach for simplicity and performance
    let mut search_from = 0;
    while let Some(offset) = result[search_from..].find("$(var ") {
        let start = search_from + offset;
        if let Some(end_offset) = result[start..].find(')') {
            let end = start + end_offset;
            let var_name = result[start + 6..end].trim();
            let pattern = &result[start..=end];
            if let Some(value) = variables.get(var_name) {
                // Skip self-referencing values (e.g., global_frame_rate = "$(var global_frame_rate)")
                if value == pattern {
                    search_from = end + 1;
                    continue;
                }
                let value = value.clone();
                result.replace_range(start..=end, &value);
                // Don't advance search_from — the replacement might contain more $(var)
            } else {
                // Variable not found — skip past it
                search_from = end + 1;
            }
        } else {
            // No closing parenthesis found
            break;
        }
    }

    result
}

/// Serialize parameters into a ROS 2 YAML params file format.
/// Uses `/**:` wildcard namespace so params apply regardless of node name/namespace.
/// Uses `yaml-rust2` for correct YAML output — multiline strings (e.g., URDF XML)
/// use literal block scalar (`|`), strings with quotes use proper escaping.
/// Serialize parameters into a ROS 2 YAML params file format.
/// Uses `/**:` wildcard namespace so params apply regardless of node name/namespace.
///
/// Uses `yaml-rust2` for correct YAML output:
/// - Multiline strings (e.g., URDF XML) → literal block scalar (`|`)
/// - Strings with quotes/special chars → properly escaped double-quoted strings
/// - Booleans, integers, floats → native YAML types
fn params_to_yaml(params: &HashMap<String, String>) -> String {
    use yaml_rust2::{Yaml, YamlEmitter, yaml::Hash};

    // Build ros__parameters mapping with type-aware values
    let mut ros_params = Hash::new();
    let mut sorted: Vec<_> = params.iter().collect();
    sorted.sort_by_key(|(k, _)| k.as_str());
    for (name, value) in sorted {
        if value.is_empty() {
            continue;
        }
        ros_params.insert(Yaml::String(name.clone()), str_to_yaml(value));
    }

    // Build: {"/**": {"ros__parameters": {params...}}}
    let mut namespace = Hash::new();
    namespace.insert(
        Yaml::String("ros__parameters".to_string()),
        Yaml::Hash(ros_params),
    );
    let mut root = Hash::new();
    root.insert(Yaml::String("/**".to_string()), Yaml::Hash(namespace));

    let doc = Yaml::Hash(root);
    let mut output = String::new();
    let mut emitter = YamlEmitter::new(&mut output);
    emitter.multiline_strings(true);
    emitter.dump(&doc).expect("YAML emit failed");

    // YamlEmitter prepends "---\n"; strip it for ROS compatibility
    output.strip_prefix("---\n").unwrap_or(&output).to_string()
}

/// Parse a resolved parameter value string into the most specific YAML type.
/// Values in record.json are already fully resolved by the parser — no Python
/// expressions remain. This function only does type inference matching rcl's
/// behavior for `-p` arguments: bool, integer, float, sequence, or string.
/// Strip one layer of matching quotes from a Python repr scalar.
///
/// Returns `None` when the string is not quoted, so the caller can fall back to ordinary
/// scalar classification. Only a matched pair counts: a value that merely contains a quote
/// keeps it, because that quote is part of the string rather than repr syntax.
fn unquote_repr_scalar(s: &str) -> Option<&str> {
    for quote in ['\'', '"'] {
        if s.len() >= 2 && s.starts_with(quote) && s.ends_with(quote) {
            return Some(&s[1..s.len() - 1]);
        }
    }
    None
}

/// A flow sequence of scalars as YAML values, typed as YAML reads them; `None`
/// when `s` does not parse as one.
fn flow_scalars(s: &str) -> Option<Vec<yaml_rust2::Yaml>> {
    use serde_yaml_ng::Value;
    use yaml_rust2::Yaml;

    let seq: Vec<Value> = serde_yaml_ng::from_str(s).ok()?;
    seq.into_iter()
        .map(|v| match v {
            Value::String(s) => Some(Yaml::String(s)),
            Value::Bool(b) => Some(Yaml::Boolean(b)),
            Value::Number(n) => match n.as_i64() {
                Some(i) => Some(Yaml::Integer(i)),
                None => Some(Yaml::Real(format!("{:?}", n.as_f64()?))),
            },
            _ => None,
        })
        .collect()
}

fn str_to_yaml(s: &str) -> yaml_rust2::Yaml {
    use yaml_rust2::Yaml;

    // A YAML single-quoted value is a string the parser kept from being
    // re-typed (`'5'`, `type="str"`, the empty string).
    if let Some(inner) = play_launch_parser::param_value::unquote(s) {
        return Yaml::String(inner);
    }

    // Boolean
    match s {
        "true" | "True" => return Yaml::Boolean(true),
        "false" | "False" => return Yaml::Boolean(false),
        _ => {}
    }

    // Integer
    if let Ok(i) = s.parse::<i64>() {
        return Yaml::Integer(i);
    }

    // Float (only if it looks like a float — has decimal point or scientific notation)
    if (s.contains('.') || s.contains('e') || s.contains('E')) && s.parse::<f64>().is_ok() {
        return Yaml::Real(s.to_string());
    }

    // Sequence ("[1.0, 0.0, ...]"): array-typed parameters arrive from the
    // recorder as their bracketed string form. Writing that to overrides.yaml as
    // a quoted string changes the ROS parameter type from e.g. double_array to
    // string, which nodes with statically typed declarations reject fatally
    // ("Wrong parameter type... is not allowed"). Recurse per element; if any
    // element fails to parse as a scalar the whole value stays a string.
    if let Some(inner) = s
        .trim()
        .strip_prefix('[')
        .and_then(|rest| rest.strip_suffix(']'))
    {
        let trimmed = inner.trim();
        if trimmed.is_empty() {
            return Yaml::Array(vec![]);
        }
        // A list from the model (schema 2) is real flow YAML whose elements
        // are quoted wherever flow syntax would re-shape them (`'a: b'`,
        // `'a, b'`), so read it as YAML. Splitting on commas would cut a
        // quoted `'a, b'` in two.
        if let Some(items) = flow_scalars(s.trim()) {
            return Yaml::Array(items);
        }
        let items: Vec<Yaml> = trimmed
            .split(',')
            .map(|item| {
                let item = item.trim();
                // String arrays arrive from the recorder in Python repr form, so their
                // elements come quoted: "['camera6']" splits to "'camera6'". Classifying
                // that as a scalar keeps the quotes, and the parameter becomes the literal
                // string `'camera6'`. A node that builds a topic name from it then dies at
                // construction with
                //   Invalid topic name: ... ''camera6'/detection/rois'
                // which names the topic but not the parameter it came from. Numeric arrays
                // carry no quotes, which is why only string arrays were affected.
                match unquote_repr_scalar(item) {
                    Some(inner) => Yaml::String(inner.to_string()),
                    None => str_to_yaml(item),
                }
            })
            .collect();
        // Nested brackets split naively would mangle; only accept flat scalar lists.
        if !inner.contains('[') {
            return Yaml::Array(items);
        }
    }

    // Mapping ("{'enable': False, 'pose': [...]}"): dict-valued parameters arrive
    // as their Python repr. ros2 launch flattens these into dotted parameter names
    // (user_defined_initial_pose.enable, ...); a node that statically declares the
    // dotted names gets nothing from the repr string and aborts with "Statically
    // typed parameter ... must be initialized". Rewrite the repr into YAML and
    // parse it into a real mapping, so the params file carries the nested keys.
    // The rewrite is textual (repr quoting and literals are regular enough for
    // recorded launch values); on any parse failure the value stays a string.
    if s.trim_start().starts_with('{') {
        let yamlish = s
            .replace('\'', "\"")
            .replace(": True", ": true")
            .replace(": False", ": false")
            .replace(": None", ": null");
        if let Ok(mut docs) = yaml_rust2::YamlLoader::load_from_str(&yamlish)
            && docs.len() == 1
            && let doc @ Yaml::Hash(_) = docs.remove(0)
        {
            return doc;
        }
    }

    // Everything else is a string
    Yaml::String(s.to_string())
}

/// Split a canonical model FQN (`model::Structure::nodes` key, e.g.
/// `/perception/detector` or `/detector`) into `(namespace, name)`,
/// inverting `model_builder::fqn`'s forward join. `namespace` is `""` for a
/// root-level FQN (`/name`) — the caller treats that the same as "no
/// `namespace=` attribute declared" (matching `NodeRecord.namespace: None`),
/// which is the common case and round-trips exactly through
/// `model_builder::fqn`'s own `unwrap_or("/")` default. See
/// `node_record_from_instance`'s doc comment for the (narrow, documented)
/// divergence this collapsing causes.
pub(crate) fn split_model_fqn(fqn: &str) -> (&str, &str) {
    match fqn.rsplit_once('/') {
        Some((ns, name)) if !ns.is_empty() => (ns, name),
        Some((_, name)) => ("", name),
        None => ("", fqn),
    }
}

/// Render a typed model parameter value back into the resolved-string form
/// `from_node_record`'s pipeline expects (it re-infers the YAML type itself
/// via `str_to_yaml`). Bool/Int/Str round-trip exactly. Float is the one
/// case needing care: `f64::to_string()` drops the decimal point for whole
/// numbers (`50.0` -> `"50"`), which `str_to_yaml` would then re-infer as an
/// **Integer**, silently changing the ROS parameter type (CLAUDE.md: "Float
/// parameters: always include decimal point"). Force one back on when
/// missing. `StrList` is a list (schema 2,
/// #0067), rendered as YAML flow text from its already-typed elements.
pub(crate) fn param_value_to_record_string(v: &model::ParamValue) -> String {
    match v {
        model::ParamValue::Bool(b) => b.to_string(),
        model::ParamValue::Int(i) => i.to_string(),
        model::ParamValue::Float(f) => {
            if !f.is_finite() {
                return f.to_string();
            }
            let s = f.to_string();
            if s.contains('.') || s.contains('e') || s.contains('E') {
                s
            } else {
                format!("{s}.0")
            }
        }
        // A string stays a string: quoted when its text would re-type, as the
        // parser quotes it, including text that looks like a list (#0067:
        // schema 2 gives a list its own variant, so a `Str` is never one).
        model::ParamValue::Str(s) => play_launch_parser::param_value::quote_if_ambiguous(s),
        // Each element is already spelled as a YAML scalar that re-types to
        // what it was (`ParamValue`'s doc), so the list is their flow form.
        model::ParamValue::StrList(items) => format!("[{}]", items.join(", ")),
    }
}

/// Build a synthetic [`NodeRecord`] from a resolved model [`model::NodeInstance`]
/// so the existing, well-tested `from_node_record`/`to_cmdline` argv-assembly
/// pipeline can run unmodified against model-sourced data (Phase 46.3b —
/// `.superpowers/sdd/p46-w3-analysis.md`). Works for both regular `<node>`
/// and `<node_container>` instances — the caller (`execution/context.rs`)
/// applies the container-mode package/executable override afterward.
///
/// GAP-4 (params/global_params merge) was already resolved at model-BUILD
/// time (`model_builder::lower_params_merged`), so `global_params` here is
/// always `None` — nothing left to merge.
///
/// **Declared name (46.3b)**: `record.name` is set from `inst.node_name`
/// (the name AS DECLARED in the launch, `None` when the launch had
/// `name=None`), NOT from the FQN's last segment. This is what makes the
/// model path emit `-r __node:=<name>` *only* when a name was actually
/// declared — matching `from_node_record`'s conditional exactly and NOT
/// reintroducing the `af7c524` bug (forcing `__node` onto a `name=None`
/// node silently renames it away from its internally-hardcoded default,
/// breaking e.g. LifecycleNode service discovery). `record.exec_name` still
/// takes the FQN segment (`name.or(exec_name)`), which is the correct
/// directory/member-name fallback on both paths: identical to the real
/// `exec_name` when `name=None` (the FQN segment IS the exec_name then),
/// and a harmless display-only value when a name was declared (member-name
/// resolution prefers `name` anyway).
///
/// One remaining **documented, narrow divergence** (textual, not
/// functional): **`namespace` is `None` only when the FQN is root**
/// (`/name`) — collapsing "no `namespace=` attribute" (record path: `None`,
/// no `__ns` remap) and an explicit `namespace="/"` (record path:
/// `Some("/")`, emits `-r __ns:=/`) into the same model representation.
/// Both are behaviorally identical (ROS's own default namespace is `/`).
/// Containers are handled separately by the caller
/// (`prepare_container_contexts_from_model` forces `Some`, matching the
/// record path's non-optional container namespace).
pub fn node_record_from_instance(fqn: &str, inst: &model::NodeInstance) -> NodeRecord {
    let (ns, fqn_name) = split_model_fqn(fqn);

    let params: Vec<(String, String)> = inst
        .params
        .iter()
        .map(|(k, v)| (k.clone(), param_value_to_record_string(v)))
        .collect();

    let env = (!inst.env.is_empty()).then(|| {
        inst.env
            .iter()
            .map(|e| (e.name.clone(), e.value.clone()))
            .collect()
    });

    let remaps: Vec<(String, String)> = inst
        .remaps
        .iter()
        .map(|r| (r.from.clone(), r.to.clone()))
        .collect();

    // Phase-54 (issue 0007) — carry the ORDERED source list back onto the
    // record, so a spawn driven from the MODEL (rather than a fresh dump)
    // applies sources in ROS order instead of falling back to the split
    // `params`/`params_files` views, where inline always wins.
    let param_sources: Vec<ParamSource> = inst
        .param_sources
        .iter()
        .map(|src| match src {
            // launch_ros hands a node the globals executed before it as
            // parameters of its own, so a spawn passes one as an inline value.
            model::ParamSource::Inline { name, value }
            | model::ParamSource::Global { name, value } => ParamSource::Inline {
                name: name.clone(),
                value: param_value_to_record_string(value),
            },
            model::ParamSource::File { content } => ParamSource::File {
                content: content.clone(),
                path: None,
            },
        })
        .collect();

    NodeRecord {
        config_seq: Default::default(),
        param_origins: Default::default(),
        executable: inst.exec.clone().unwrap_or_default(),
        package: inst.pkg.clone(),
        // `on_exit=Shutdown()` rides on the model (#0063), so a node started
        // by `up <model.yaml>` is as required as one started by `launch`.
        on_exit_shutdown: (inst.on_exit == Some(model::OnExit::Shutdown)).then_some(true),
        // An `on_exit` function's exit codes (#0090) and the shutdown
        // timeouts (#0084), from the model for `up` as for `launch`.
        shutdown_on_exit_codes: inst.shutdown_on_exit_codes.clone(),
        sigterm_timeout: inst.sigterm_timeout,
        sigkill_timeout: inst.sigkill_timeout,
        // Informational on the record: `up` drives a lifecycle node's
        // autostart from the MODEL (`execution::lifecycle_autostart`), never
        // from here, so nothing on the spawn path reads these.
        lifecycle: inst.lifecycle.then_some(true),
        lifecycle_autostart: (inst.lifecycle_autostart == Some(model::Autostart::Active))
            .then_some(true),
        lifecycle_configure_only: (inst.lifecycle_autostart == Some(model::Autostart::Configure))
            .then_some(true),
        // The DECLARED name (drives the conditional `__node` remap) —
        // `None` when the launch had `name=None`, NOT the FQN segment.
        name: inst.node_name.clone(),
        namespace: (!ns.is_empty()).then(|| ns.to_string()),
        // Directory/member-name fallback: the FQN's last segment
        // (`name.or(exec_name)`) — see the doc comment.
        exec_name: Some(fqn_name.to_string()),
        params,
        params_files: inst.params_files.clone(),
        param_sources,
        remaps,
        ros_args: (!inst.ros_args.is_empty()).then(|| inst.ros_args.clone()),
        args: (!inst.args.is_empty()).then(|| inst.args.clone()),
        cmd: inst.raw_cmd.clone(),
        env,
        // What it starts in and under (#0085, #0087).
        env_unset: inst.env_unset.clone(),
        launch_prefix: inst.launch_prefix.clone(),
        cwd: inst.cwd.clone(),
        // Where its stdout and stderr go (#0112): read by the spawn, not
        // part of the command line.
        output: inst.output.clone(),
        respawn: inst.respawn,
        respawn_delay: inst.respawn_delay,
        // `<timer>` start delay. Not a command-line input at all — the
        // actor waits it out before spawning (`ActorConfig::start_after`) —
        // but it rides on the record because that is what the spawn path
        // carries from here to the actor.
        start_delay_secs: inst.start_delay_secs,
        // Already merged into `params` at model-build time (GAP-4).
        global_params: None,
        // Model-path sched-task lookups use the already-known model FQN
        // directly (`NodeContext::model_fqn`), not this numeric scope id —
        // there is no equivalent to recover from the model alone.
        scope: None,
        source_line: None,
    }
}

impl NodeCommandLine {
    /// Construct from a resolved model node instance (Phase 46.3b). Adapter
    /// over [`node_record_from_instance`] + [`Self::from_node_record`] — see
    /// both doc comments for the field mapping and documented divergences.
    /// `variables` is normally empty: the model is early-bound
    /// (`docs/design/unified-system-model.md`) so `$(var ...)` patterns
    /// should never survive into `NodeInstance::exec`; passed through
    /// anyway so a stray unresolved pattern degrades the same way the
    /// record path does (left verbatim) rather than panicking.
    ///
    /// Not called from `execution/context.rs`'s model-sourced builders
    /// today — they need the intermediate [`NodeRecord`] too (for
    /// `NodeContext::record`, and containers mutate it for the
    /// `--container-mode` override before building the cmdline), so they
    /// call [`node_record_from_instance`] + [`Self::from_node_record`]
    /// directly. Kept as the tested, symmetrical public entry point (mirrors
    /// [`Self::from_node_record`] exactly) — exercised by the static
    /// equivalence gate and available for a future caller that only needs
    /// the `NodeCommandLine`.
    #[allow(dead_code)]
    pub fn from_node_instance(
        fqn: &str,
        inst: &model::NodeInstance,
        params_files_dir: &Path,
        variables: &HashMap<String, String>,
    ) -> eyre::Result<Self> {
        let record = node_record_from_instance(fqn, inst);
        Self::from_node_record(&record, params_files_dir, variables)
    }

    /// Construct from a ROS node record in the launch dump.
    pub fn from_node_record(
        record: &NodeRecord,
        params_files_dir: &Path,
        variables: &HashMap<String, String>,
    ) -> eyre::Result<Self> {
        // Raw executables (no package) — use cmd directly
        if record.package.is_none() {
            return Self::from_raw_executable(record);
        }

        let NodeRecord {
            executable,
            package,
            name,
            namespace,
            // Consumed by the coordinator and the actor, not by command-line
            // construction.
            on_exit_shutdown: _,
            shutdown_on_exit_codes: _,
            sigterm_timeout: _,
            sigkill_timeout: _,
            // Not part of the command line: `up` drives transitions itself.
            lifecycle: _,
            lifecycle_autostart: _,
            lifecycle_configure_only: _,
            // Where the record was written (#220): the model's, not argv's.
            source_line: _,
            params,
            params_files: params_file_contents,
            remaps,
            ros_args: user_ros_args,
            args: user_nonros_args,
            exec_name: _,
            cmd: _,
            env,
            // Read through `spawn_parts` below.
            env_unset: _,
            launch_prefix: _,
            cwd: _,
            output: _,
            respawn: _,
            respawn_delay: _,
            // A start delay changes WHEN the command runs, never what it is.
            start_delay_secs: _,
            global_params,
            scope: _,
            // What a contract reads (phase 94), never part of the command.
            config_seq: _,
            param_origins: _,
            param_sources,
        } = record;

        let Some(package) = package else {
            bail!(r#""package" is not set"#);
        };

        // Resolve any substitutions in the executable name (e.g., $(var container_executable))
        // This is needed for Python launch files that use LaunchConfiguration
        let resolved_executable = substitute_variables(executable, variables);

        // Find the executable directly using ament index instead of ros2 run CLI
        let exe_path = crate::ros::ament_index::find_executable(package, &resolved_executable)
            .wrap_err_with(|| {
                format!(
                    "Failed to find executable '{}' in package '{}' (original: '{}', resolved: '{}')",
                    resolved_executable, package, executable, resolved_executable
                )
            })?;

        let command: Vec<_> = vec![
            exe_path
                .to_str()
                .ok_or_else(|| eyre::eyre!("Executable path contains invalid UTF-8"))?
                .to_string(),
        ];

        let user_args: Vec<_> = {
            let user_nonros_args = user_nonros_args.iter().flatten().map(|s| s.as_str());
            let user_ros_args = user_ros_args
                .iter()
                .flat_map(|args| chain!(["--ros-args"], args.iter().map(|s| s.as_str()), ["--"]));
            chain!(user_nonros_args, user_ros_args)
                .map(|s| substitute_variables(s, variables))
                .collect()
        };

        let remaps: Vec<_> = {
            // Only set __node when the launch file explicitly declares a name.
            // When name is None, omit __node so the node uses its internal default
            // (e.g., LifecycleNodes that expose services under their declared name).
            let name_remap = name
                .as_ref()
                .map(|name| ("__node".to_string(), name.to_string()));
            let namespace_remap = namespace
                .as_ref()
                .map(|namespace| ("__ns".to_string(), namespace.to_string()));
            let other_remaps = remaps
                .iter()
                .map(|(name, value)| (name.to_string(), value.to_string()));
            chain!(name_remap, namespace_remap, other_remaps).collect()
        };

        // Build params: global_params first, then node-specific params (so node-specific can override)
        let all_params: HashMap<_, _> = {
            let global = global_params
                .iter()
                .flatten()
                .map(|(name, value)| (name.to_string(), value.to_string()));
            let node_specific = params
                .iter()
                .map(|(name, value)| (name.to_string(), value.to_string()));
            // Chain global first, then node-specific (later values override earlier in HashMap)
            chain!(global, node_specific).collect()
        };

        let params_files: HashSet<_> = params_file_contents
            .iter()
            .enumerate()
            .map(|(idx, data)| {
                let file_name = format!("{idx}.yaml");
                let path = params_files_dir.join(file_name);
                fs::write(&path, data)
                    .wrap_err_with(|| format!("unable to write {}", path.display()))?;
                eyre::Ok(path)
            })
            .try_collect()?;

        // phase-54 (issue 0007) — ORDERED emit. ROS materializes an inline dict
        // into a temp params file and emits `--params-file` per source IN LIST
        // ORDER, so a file written after an inline value wins. Build one chunk
        // file per source, coalescing consecutive inline runs (a run has no
        // internal ordering conflict). Empty `param_sources` (older records)
        // falls through to the legacy set + overrides-last path below.
        let ordered_params_files: Vec<PathBuf> = {
            let mut out: Vec<PathBuf> = Vec::new();
            let mut run: Vec<(String, String)> = Vec::new();
            let mut idx = 0usize;
            let flush_run = |run: &mut Vec<(String, String)>,
                             idx: &mut usize,
                             out: &mut Vec<PathBuf>|
             -> eyre::Result<()> {
                if run.is_empty() {
                    return Ok(());
                }
                let map: HashMap<String, String> = run.drain(..).collect();
                let path = params_files_dir.join(format!("ordered-{idx}-inline.yaml"));
                fs::write(&path, params_to_yaml(&map))
                    .wrap_err_with(|| format!("unable to write {}", path.display()))?;
                *idx += 1;
                out.push(path);
                Ok(())
            };
            for src in param_sources {
                match src {
                    ParamSource::Inline { name, value } => {
                        run.push((name.clone(), value.clone()));
                    }
                    ParamSource::File { content, .. } => {
                        flush_run(&mut run, &mut idx, &mut out)?;
                        let path = params_files_dir.join(format!("ordered-{idx}-file.yaml"));
                        fs::write(&path, content)
                            .wrap_err_with(|| format!("unable to write {}", path.display()))?;
                        idx += 1;
                        out.push(path);
                    }
                }
            }
            flush_run(&mut run, &mut idx, &mut out)?;
            out
        };

        // Write all inline params to overrides.yaml instead of passing them as -p flags.
        // This avoids rcl's argument parser limitations (e.g., "::" in param names,
        // empty values) and matches the official launch's approach of using temp YAML files.
        // Stored separately and rendered as the last --params-file so it overrides all earlier files.
        let overrides_file = if !all_params.is_empty() {
            let overrides_path = params_files_dir.join("overrides.yaml");
            let yaml = params_to_yaml(&all_params);
            fs::write(&overrides_path, yaml)
                .wrap_err_with(|| format!("unable to write {}", overrides_path.display()))?;
            Some(overrides_path)
        } else {
            None
        };

        let (env_unset, prefix, cwd) = spawn_parts(record);

        let env: HashMap<_, _> = env
            .as_ref()
            .map(|vec| {
                vec.iter()
                    .map(|(key, value)| (key.clone(), value.clone()))
                    .collect()
            })
            .unwrap_or_default();

        Ok(Self {
            command,
            user_args,
            remaps,
            params: HashMap::new(), // All params written to overrides.yaml
            params_files,
            // phase-54 / issue 0007 — carry the list computed above. This was
            // `Vec::new()`, which discarded it: the ordered chunk files were
            // written to disk but never referenced, so `to_cmdline` always took
            // the legacy files-then-overrides branch and an inline `<param>`
            // preceding a `<param from=>` still won.
            ordered_params_files,
            overrides_file,
            log_level: None,
            log_config_file: None,
            rosout_logs: None,
            stdout_logs: None,
            enclave: None,
            env,
            env_unset,
            prefix,
            cwd,
            cpus: None,
        })
    }

    /// Construct from a raw executable record (no ROS package — uses cmd directly).
    fn from_raw_executable(record: &NodeRecord) -> eyre::Result<Self> {
        let cmd = &record.cmd;

        // cmd[0] is the full command string, remaining elements are extra args
        let command: Vec<String> = if cmd.is_empty() {
            bail!("raw executable record has empty cmd");
        } else {
            // Split the first element by whitespace to handle "script.py --arg val" as one string
            cmd[0].split_whitespace().map(|s| s.to_string()).collect()
        };

        // Extra args from cmd (beyond the first element, which is the command itself)
        let user_args: Vec<String> = cmd[1..].to_vec();
        let (env_unset, prefix, cwd) = spawn_parts(record);

        let env: HashMap<_, _> = record
            .env
            .as_ref()
            .map(|vec| {
                vec.iter()
                    .map(|(key, value)| (key.clone(), value.clone()))
                    .collect()
            })
            .unwrap_or_default();

        Ok(Self {
            command,
            user_args,
            remaps: Vec::new(),
            params: HashMap::new(),
            params_files: HashSet::new(),
            ordered_params_files: Vec::new(),
            overrides_file: None,
            log_level: None,
            log_config_file: None,
            rosout_logs: None,
            stdout_logs: None,
            enclave: None,
            env,
            env_unset,
            prefix,
            cwd,
            cpus: None,
        })
    }

    /// Create command line arguments.
    pub fn to_cmdline(&self, long_args: bool) -> Vec<String> {
        let Self {
            command,
            user_args,
            remaps,
            params,
            params_files,
            ordered_params_files,
            overrides_file,
            log_level,
            log_config_file,
            rosout_logs,
            stdout_logs,
            enclave,
            env: _,
            env_unset: _,
            prefix,
            cwd: _,
            cpus: _,
        } = self;

        let has_ros_args = !(remaps.is_empty()
            && params.is_empty()
            && params_files.is_empty()
            && overrides_file.is_none()
            && log_level.is_none()
            && log_config_file.is_none()
            && rosout_logs.is_none()
            && stdout_logs.is_none()
            && enclave.is_none());

        let ros_args: Vec<_> = has_ros_args
            .then(|| {
                let param_switch = if long_args { "--param" } else { "-p" };
                let remap_switch = if long_args { "--remap" } else { "-r" };

                let log_level_args = log_level
                    .as_ref()
                    .map(|level| ["--log-level", level])
                    .into_iter()
                    .flatten()
                    .map(Cow::from);
                let log_config_file_args = log_config_file
                    .as_ref()
                    .map(|path| {
                        let path_str = path
                            .to_str()
                            .expect("log config file path contains invalid UTF-8");
                        ["--log-config-file", path_str]
                    })
                    .into_iter()
                    .flatten()
                    .map(Cow::from);
                let rosout_logs_args = rosout_logs
                    .map(|yes| {
                        if yes {
                            "--enable-rosout-logs"
                        } else {
                            "--disable-rosout-logs"
                        }
                    })
                    .map(Cow::from);
                let stdout_logs_args = stdout_logs
                    .map(|yes| {
                        if yes {
                            "--enable-stdout-logs"
                        } else {
                            "--disable-stdout-logs"
                        }
                    })
                    .map(Cow::from);
                let enclave_args = enclave
                    .as_ref()
                    .map(|value| ["--enclave", value])
                    .into_iter()
                    .flatten()
                    .map(Cow::from);
                let remap_args = remaps.iter().flat_map(move |(name, value)| {
                    [Cow::from(remap_switch), format!("{name}:={value}").into()]
                });
                let params_args = params
                    .iter()
                    .filter(|(name, value)| {
                        // Skip empty values — rcl rejects bare "-p name:="
                        // Skip names with "::" — rcl's parser treats "::" as a
                        // separator token, not a literal. These params are already
                        // loaded via --params-file so the inline -p is redundant.
                        //
                        // Skip mapping values — rcl only accepts scalars and flow
                        // sequences inline; a dict (recorded as its Python repr,
                        // e.g. `{'enable': False, ...}`) makes rcl abort the whole
                        // node with "Couldn't parse parameter override rule".
                        // Compound parameters reach the node via --params-file;
                        // an inline mapping never can.
                        if value.trim_start().starts_with('{') {
                            tracing::warn!(
                                "Skipping inline -p for parameter '{}': mapping values \
                                 cannot be passed on the command line (value: {})",
                                name,
                                value
                            );
                            return false;
                        }
                        !value.is_empty() && !name.contains("::")
                    })
                    .flat_map(move |(name, value)| {
                        [Cow::from(param_switch), format!("{name}:={value}").into()]
                    });
                // phase-54 — when the ordered list exists it REPLACES the legacy
                // set + overrides-last emit (position is the only precedence).
                let params_file_args = if !ordered_params_files.is_empty() {
                    ordered_params_files.clone()
                } else {
                    params_files.iter().cloned().collect::<Vec<_>>()
                };
                // Own the strings: the source Vec is local to this branch.
                let params_file_args: Vec<Cow<'_, str>> = params_file_args
                    .into_iter()
                    .flat_map(|path| {
                        let path_str = path
                            .to_str()
                            .expect("params file path contains invalid UTF-8")
                            .to_string();
                        [Cow::from("--params-file"), Cow::from(path_str)]
                    })
                    .collect();
                let params_file_args = params_file_args.into_iter();
                // phase-54 — overrides.yaml only applies on the LEGACY path; with
                // an ordered list the inline chunks already sit in position.
                let overrides_file_args: Vec<Cow<'_, str>> = overrides_file
                    .as_ref()
                    .filter(|_| ordered_params_files.is_empty())
                    .map(|path| {
                        let path_str = path
                            .to_str()
                            .expect("overrides file path contains invalid UTF-8")
                            .to_string();
                        vec![Cow::from("--params-file"), Cow::from(path_str)]
                    })
                    .unwrap_or_default();
                let overrides_file_args = overrides_file_args.into_iter();

                chain!(
                    [Cow::from("--ros-args")],
                    log_level_args,
                    log_config_file_args,
                    rosout_logs_args,
                    stdout_logs_args,
                    enclave_args,
                    remap_args,
                    params_args,
                    params_file_args,
                    overrides_file_args,
                )
            })
            .into_iter()
            .flatten()
            .collect();

        // The prefix goes in front of everything, as launch's
        // `Executable.prepare` puts `shlex.split(prefix)` before `cmd`.
        let words: Vec<_> = chain!(
            prefix.iter().map(|arg| arg.as_str()),
            command.iter().map(|arg| arg.as_str()),
            user_args.iter().map(|arg| arg.as_str()),
            ros_args.iter().map(|arg| arg.borrow()),
        )
        .map(|arg| arg.to_string())
        .collect();

        words
    }

    /// Create a command object.
    /// `cgroup` is prepared before the fork so the child's placement is a
    /// signal-safe `open`/`write`/`close` — see [`super::cgroup`]. `None` is
    /// the ordinary case: play_launch started from a terminal cannot create
    /// cgroups at all.
    pub fn to_command(
        &self,
        long_args: bool,
        pgid: Option<i32>,
        cgroup: Option<super::cgroup::CgroupHandle>,
    ) -> Command {
        let cmdline = self.to_cmdline(long_args);
        let (program, args) = cmdline
            .split_first()
            .expect("command line must not be empty");
        let mut command = Command::new(program);
        command.args(args);

        // launch's environment: what it unset is gone, inherited or not
        // (#0085), then what the launch file sets is laid on top.
        for name in &self.env_unset {
            command.env_remove(name);
        }
        command.envs(&self.env);

        if let Some(cwd) = &self.cwd {
            command.current_dir(cwd);
        }

        // Explicitly preserve AMENT_PREFIX_PATH to ensure containers have access to all workspaces
        // This is critical for ament index lookups when loading composable nodes
        if let Ok(ament_prefix_path) = std::env::var("AMENT_PREFIX_PATH") {
            command.env("AMENT_PREFIX_PATH", ament_prefix_path);
        }

        if let Some(entry) = super::partition::entry(self.cpus.as_ref()) {
            command = through(&entry, command);
        }

        // Everything the child does between fork() and exec() is one hook
        // with NAMED steps — see [`PreExec`]. The process group used to be
        // std's `process_group()`, which runs before any `pre_exec` closure
        // and reports a failure as a bare errno: issue #0024 was exactly that
        // syscall failing (`setpgid(0, pgid)` after the anchor holding the
        // group had been reaped), surfacing as `Unable to start: Operation
        // not permitted` with an empty node log and nothing to pull on. Doing
        // it here instead costs nothing — with a closure installed std forks
        // and execs either way — and lets the child say which step failed.
        #[cfg(unix)]
        {
            use std::os::unix::process::CommandExt;
            let hook = PreExec::new(pgid, cgroup);
            unsafe {
                command.pre_exec(move || hook.run());
            }
        }
        #[cfg(not(unix))]
        let _ = (pgid, cgroup);

        command
    }

    /// Generate the shell script.
    pub fn to_shell(&self, long_args: bool) -> Vec<u8> {
        Itertools::intersperse(
            self.to_cmdline(long_args)
                .into_iter()
                .map(|arg| shell_quote::Sh::quote_vec(&arg)),
            vec![b' '],
        )
        .flatten()
        .collect()
    }
}

/// The same process, started through the CPU partition helper.
fn through(entry: &super::partition::Entry, node: Command) -> Command {
    let changes: Vec<_> = node
        .get_envs()
        .map(|(k, v)| (k.to_owned(), v.map(|v| v.to_owned())))
        .collect();
    let mut environment: BTreeMap<_, _> = std::env::vars_os().collect();
    for (name, value) in &changes {
        match value {
            Some(v) => environment.insert(name.clone(), v.clone()),
            None => environment.remove(name),
        };
    }
    let words = entry.words(environment.into_iter());
    let mut command = Command::new(&words[0]);
    command.args(&words[1..]);
    // env(1) would take such a program for one more variable.
    if node.get_program().as_encoded_bytes().contains(&b'=') {
        command.args(["/bin/sh", "-c", r#"exec "$0" "$@""#]);
    }
    command.arg(node.get_program()).args(node.get_args());
    for (name, value) in changes {
        match value {
            Some(v) => command.env(name, v),
            None => command.env_remove(name),
        };
    }
    if let Some(cwd) = node.get_current_dir() {
        command.current_dir(cwd);
    }
    command
}

/// Default OOM badness bias applied to every spawned node.
///
/// `oom_score_adj` runs from -1000 (never kill) to +1000 (kill first) and is
/// ADDED to the kernel's memory-proportional score, which is itself on a 0-1000
/// scale. +300 is therefore a strong preference without being an execution
/// order: a node still has to be using real memory to be chosen, but between a
/// node and a same-sized desktop process the node loses. Kept below +1000 so
/// that a genuinely runaway process elsewhere on the machine is still the
/// kernel's first choice.
///
/// Raising `oom_score_adj` needs no privilege; only lowering it does. That
/// asymmetry is why this is safe to do unconditionally and why the reverse —
/// protecting the desktop by lowering ITS score — is not something play_launch
/// could do even if it wanted to.
const DEFAULT_OOM_SCORE_ADJ: i32 = 300;

/// Environment variable overriding [`DEFAULT_OOM_SCORE_ADJ`]. Set it to `0` to
/// restore the pre-Phase-61 behaviour of leaving children at the kernel default.
const OOM_SCORE_ADJ_ENV: &str = "PLAY_LAUNCH_OOM_SCORE_ADJ";

/// The OOM bias to apply, read from the environment ONCE in the parent.
///
/// `std::env::var` allocates, which is not something to do between fork and
/// exec; the `OnceLock` is initialised on the first `to_command` call, long
/// before any fork.
fn oom_score_adj() -> i32 {
    static ADJ: std::sync::OnceLock<i32> = std::sync::OnceLock::new();
    *ADJ.get_or_init(|| {
        std::env::var(OOM_SCORE_ADJ_ENV)
            .ok()
            .and_then(|v| v.trim().parse::<i32>().ok())
            .map(|v| v.clamp(-1000, 1000))
            .unwrap_or(DEFAULT_OOM_SCORE_ADJ)
    })
}

/// Every line the child writes about itself starts with this, so the parent
/// can find it in the node's `err` file after a failed `spawn()` — see
/// [`spawn_failure_detail`].
pub const PRE_EXEC_REPORT_PREFIX: &str = "play_launch: pre_exec: ";

/// The steps the child runs between `fork()` and `exec()`, in order.
///
/// Named because `spawn()` carries only an errno back from the child: without
/// a name, `Operation not permitted` from `setpgid` and from a cgroup write
/// read identically, and both look like the executable being rejected
/// (issue #0024). Two steps are load-bearing and end the spawn on failure;
/// two are preferences that report and continue — refusing to start a node
/// because a hint could not be written would trade a capability for a
/// preference.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PreExecStep {
    /// `setpgid(0, pgid)` — join the run's process group (or start one).
    SetPgid,
    /// `prctl(PR_SET_PDEATHSIG, SIGKILL)` — die with play_launch.
    SetPdeathsig,
    /// Phase 66: write `0` to the member's `cgroup.procs`. Placement must
    /// happen at birth — moving a running process into a sibling group is
    /// EPERM (the common-ancestor rule).
    JoinCgroup,
    /// Phase 61: raise `oom_score_adj` so the kernel picks a node over the
    /// operator's desktop.
    BiasOomScore,
    /// Phase 64, containers only: clear `FD_CLOEXEC` on the control-channel
    /// fd so the container inherits it (`process_lifecycle.rs`).
    InheritControlFd,
}

impl PreExecStep {
    pub const ALL: [PreExecStep; 5] = [
        PreExecStep::SetPgid,
        PreExecStep::SetPdeathsig,
        PreExecStep::JoinCgroup,
        PreExecStep::BiasOomScore,
        PreExecStep::InheritControlFd,
    ];

    /// Whether a failure ends the spawn. The other two report and continue.
    pub fn is_fatal(self) -> bool {
        matches!(
            self,
            PreExecStep::SetPgid | PreExecStep::SetPdeathsig | PreExecStep::InheritControlFd
        )
    }

    /// The report's text around its subject (a pgid, a path, a value):
    /// `<head><subject><tail> failed: ...`.
    fn phrasing(self) -> (&'static [u8], &'static [u8]) {
        match self {
            PreExecStep::SetPgid => (b"setpgid(0, ", b")"),
            PreExecStep::SetPdeathsig => (b"prctl(PR_SET_PDEATHSIG, SIGKILL)", b""),
            PreExecStep::JoinCgroup => (b"joining cgroup ", b""),
            PreExecStep::BiasOomScore => (b"writing oom_score_adj ", b""),
            PreExecStep::InheritControlFd => (b"clearing FD_CLOEXEC on control fd ", b""),
        }
    }
}

/// A decimal rendering that needs no allocator: `-2147483648` is 11 bytes.
pub type Ascii = ([u8; 12], usize);

/// Render `n` in decimal into a stack buffer — in the PARENT, so a child-side
/// report only borrows.
pub fn ascii_i32(n: i32) -> Ascii {
    let mut out = [0u8; 12];
    let mut len = 0;
    let mut digits = [0u8; 10];
    let mut ndigits = 0;
    let mut rest = n.unsigned_abs();
    loop {
        digits[ndigits] = b'0' + (rest % 10) as u8;
        ndigits += 1;
        rest /= 10;
        if rest == 0 {
            break;
        }
    }
    if n < 0 {
        out[len] = b'-';
        len += 1;
    }
    while ndigits > 0 {
        ndigits -= 1;
        out[len] = digits[ndigits];
        len += 1;
    }
    (out, len)
}

/// The symbolic name for the errnos a child-side step can plausibly meet.
/// `strerror` is not async-signal-safe; a table is.
fn errno_name(errno: i32) -> &'static [u8] {
    match errno {
        libc::EPERM => b"EPERM",
        libc::ENOENT => b"ENOENT",
        libc::ESRCH => b"ESRCH",
        libc::EINTR => b"EINTR",
        libc::EIO => b"EIO",
        libc::EBADF => b"EBADF",
        libc::EAGAIN => b"EAGAIN",
        libc::ENOMEM => b"ENOMEM",
        libc::EACCES => b"EACCES",
        libc::EBUSY => b"EBUSY",
        libc::EEXIST => b"EEXIST",
        libc::ENOTDIR => b"ENOTDIR",
        libc::EINVAL => b"EINVAL",
        libc::ENOSPC => b"ENOSPC",
        libc::EROFS => b"EROFS",
        libc::ENOSYS => b"ENOSYS",
        _ => b"E?",
    }
}

/// The child-side hook, prepared in the PARENT so that between `fork()` and
/// `exec()` nothing allocates or formats: every subject (the pgid, the
/// cgroup path, the OOM value) is rendered before the fork, and a failure
/// report is a single `writev(2)` of borrowed slices to the child's stderr —
/// which std has already pointed at the node's `err` file by the time the
/// hook runs, so the line lands where a bundle read later will find it.
#[cfg(unix)]
struct PreExec {
    /// `0` starts a new group (std's `process_group(0)` semantics).
    pgid: i32,
    pgid_text: Ascii,
    cgroup: Option<super::cgroup::CgroupHandle>,
    oom_adj: i32,
    oom_text: Ascii,
}

#[cfg(unix)]
impl PreExec {
    fn new(pgid: Option<i32>, cgroup: Option<super::cgroup::CgroupHandle>) -> Self {
        let pgid = pgid.unwrap_or(0);
        let oom_adj = oom_score_adj();
        PreExec {
            pgid,
            pgid_text: ascii_i32(pgid),
            cgroup,
            oom_adj,
            oom_text: ascii_i32(oom_adj),
        }
    }

    /// Run every step in order. Call only between `fork()` and `exec()`.
    fn run(&self) -> std::io::Result<()> {
        // SAFETY: plain syscalls on the calling process; async-signal-safe.
        let rc = unsafe { libc::setpgid(0, self.pgid) };
        if rc != 0 {
            return Err(self.fail(PreExecStep::SetPgid, &self.pgid_text.0[..self.pgid_text.1]));
        }

        let rc = unsafe { libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGKILL) };
        if rc != 0 {
            return Err(self.fail(PreExecStep::SetPdeathsig, b""));
        }

        if let Some(cg) = &self.cgroup
            && let Err(errno) = cg.join()
        {
            // Best-effort: losing the group costs accounting, never
            // correctness — but it must not be silent (issue #0024).
            report(PreExecStep::JoinCgroup, cg.path_bytes(), errno);
        }

        if self.oom_adj != 0
            && let Err(errno) = bias_oom_score(&self.oom_text.0[..self.oom_text.1])
        {
            report(
                PreExecStep::BiasOomScore,
                &self.oom_text.0[..self.oom_text.1],
                errno,
            );
        }
        Ok(())
    }

    /// Report a fatal step and turn the errno into the error `spawn()` will
    /// carry back.
    fn fail(&self, step: PreExecStep, subject: &[u8]) -> std::io::Error {
        pre_exec_failure(step, subject)
    }
}

/// For a child-side step that lives outside this hook (the container's
/// control fd): report `step` with the errno of the syscall that just
/// failed, and return the error `spawn()` will carry back.
/// `from_raw_os_error` does not allocate. Call only between `fork()` and
/// `exec()`, immediately after the failing syscall.
#[cfg(unix)]
pub fn pre_exec_failure(step: PreExecStep, subject: &[u8]) -> std::io::Error {
    let errno = last_errno();
    report(step, subject, errno);
    std::io::Error::from_raw_os_error(errno)
}

/// `errno` after a failed syscall, without going through `std::io::Error`.
#[cfg(unix)]
fn last_errno() -> i32 {
    // SAFETY: reading the thread's errno location is async-signal-safe.
    unsafe { *libc::__errno_location() }
}

/// Write `<prefix><head><subject><tail> failed: <ERRNO> (errno <n>)\n` to
/// the child's stderr in one `writev(2)`. Nothing here allocates.
#[cfg(unix)]
fn report(step: PreExecStep, subject: &[u8], errno: i32) {
    let (head, tail) = step.phrasing();
    let digits = ascii_i32(errno);
    let parts: [&[u8]; 8] = [
        PRE_EXEC_REPORT_PREFIX.as_bytes(),
        head,
        subject,
        tail,
        b" failed: ",
        errno_name(errno),
        b" (errno ",
        &digits.0[..digits.1],
    ];
    let closing: &[u8] = b")\n";
    let mut iov = [libc::iovec {
        iov_base: std::ptr::null_mut(),
        iov_len: 0,
    }; 9];
    for (slot, part) in iov
        .iter_mut()
        .zip(parts.iter().chain(std::iter::once(&closing)))
    {
        slot.iov_base = part.as_ptr() as *mut libc::c_void;
        slot.iov_len = part.len();
    }
    // SAFETY: every iovec borrows a slice that outlives the call.
    unsafe {
        libc::writev(libc::STDERR_FILENO, iov.as_ptr(), iov.len() as libc::c_int);
    }
}

/// Make this process a preferred OOM victim. Called from `pre_exec`, i.e.
/// between fork and exec in the CHILD: one `open`, one `write`, one `close`,
/// no allocation. `text` is the value already rendered in the parent.
#[cfg(unix)]
fn bias_oom_score(text: &[u8]) -> Result<(), i32> {
    unsafe {
        let fd = libc::open(
            c"/proc/self/oom_score_adj".as_ptr(),
            libc::O_WRONLY | libc::O_CLOEXEC,
        );
        if fd < 0 {
            return Err(last_errno());
        }
        let n = libc::write(fd, text.as_ptr() as *const libc::c_void, text.len());
        let result = if n < 0 { Err(last_errno()) } else { Ok(()) };
        libc::close(fd);
        result
    }
}

/// What the child said about itself before `spawn()` failed, read back from
/// the node's `err` file. `None` when the child left nothing — a failure
/// before any step ran (std's own `dup2`/`chdir`), or in `exec` itself,
/// where the errno already names the problem (`No such file or directory`).
///
/// This is the parent-side half of the report: the child cannot hand the
/// parent anything but an errno, but it CAN write to the file the parent
/// opened for it, and the parent reads it back here.
pub fn spawn_failure_detail(output_dir: &Path) -> Option<String> {
    let text = std::fs::read_to_string(output_dir.join("err")).ok()?;
    let lines: Vec<&str> = text
        .lines()
        .filter_map(|l| l.strip_prefix("play_launch: "))
        .collect();
    if lines.is_empty() {
        return None;
    }
    let mut detail = lines.join("; ");
    if detail.contains("setpgid(") {
        detail.push_str(
            " — the process group play_launch spawns into no longer exists in this session \
             (its anchor was reaped, or it belongs to another session)",
        );
    }
    Some(detail)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{HashMap, HashSet};
    use yaml_rust2::Yaml;

    #[test]
    fn a_program_with_an_equals_sign_starts_through_the_helper() {
        let dir = tempfile::TempDir::new().unwrap();
        // `sh join 0 ...` in place of the helper.
        std::fs::write(dir.path().join("join"), "shift; exec \"$@\"").unwrap();
        let entry = super::super::partition::Entry {
            helper: "/bin/sh".into(),
            number: "0".into(),
        };
        std::fs::create_dir(dir.path().join("a=b")).unwrap();
        for name in ["printenv", "a=b/printenv"] {
            let program = dir.path().join(name);
            std::os::unix::fs::symlink("/usr/bin/printenv", &program).unwrap();
            let mut node = Command::new(program);
            node.arg("TMPDIR")
                .env("TMPDIR", "/x y")
                .current_dir(dir.path());
            let out = through(&entry, node).output().unwrap();
            assert_eq!(String::from_utf8_lossy(&out.stdout), "/x y\n", "{out:?}");
        }
    }

    #[test]
    fn test_generate_cmdline_with_remaps() {
        let cmdline = NodeCommandLine {
            command: vec!["cmd".to_string()],
            user_args: vec![],
            remaps: vec![("a".to_string(), "b".to_string())],
            params: HashMap::new(),
            params_files: HashSet::new(),
            ordered_params_files: Vec::new(),
            overrides_file: None,
            log_level: None,
            log_config_file: None,
            rosout_logs: None,
            stdout_logs: None,
            enclave: None,
            env: HashMap::new(),
            env_unset: Vec::new(),
            prefix: Vec::new(),
            cwd: None,
            cpus: None,
        };
        let result = cmdline.to_cmdline(false);
        assert!(result.contains(&"--ros-args".to_string()));
        assert!(result.contains(&"-r".to_string()));
        assert!(result.contains(&"a:=b".to_string()));
    }

    /// phase-54 (issue 0007) — the ORDERED list drives the emit: a params file
    /// written AFTER an inline value must appear after it on the command line,
    /// so rcl (which applies `--params-file` left-to-right, later wins) lets
    /// the file win. Under the legacy path the inline `overrides.yaml` was
    /// always rendered last, inverting this.
    #[test]
    fn ordered_params_files_render_in_list_order_and_suppress_overrides() {
        let cmdline = NodeCommandLine {
            command: vec!["cmd".to_string()],
            user_args: vec![],
            remaps: Vec::new(),
            params: HashMap::new(),
            // Legacy fields populated on purpose: the ordered list must win.
            params_files: HashSet::from([PathBuf::from("/legacy/should-not-appear.yaml")]),
            ordered_params_files: vec![
                PathBuf::from("/p/ordered-0-inline.yaml"),
                PathBuf::from("/p/ordered-1-file.yaml"),
            ],
            overrides_file: Some(PathBuf::from("/p/overrides.yaml")),
            log_level: None,
            log_config_file: None,
            rosout_logs: None,
            stdout_logs: None,
            enclave: None,
            env: HashMap::new(),
            env_unset: Vec::new(),
            prefix: Vec::new(),
            cwd: None,
            cpus: None,
        };
        let out = cmdline.to_cmdline(false);
        let pos = |needle: &str| out.iter().position(|a| a == needle);

        let inline_at = pos("/p/ordered-0-inline.yaml").expect("inline chunk emitted");
        let file_at = pos("/p/ordered-1-file.yaml").expect("file chunk emitted");
        assert!(
            inline_at < file_at,
            "the file must follow the earlier inline value so it WINS: {out:?}"
        );
        assert!(
            pos("/p/overrides.yaml").is_none(),
            "overrides.yaml is legacy-path only; it would re-invert precedence: {out:?}"
        );
        assert!(
            pos("/legacy/should-not-appear.yaml").is_none(),
            "the ordered list replaces the legacy set: {out:?}"
        );
    }

    /// The mirror case: with NO ordered list (a record predating the field)
    /// the legacy set + overrides-last path still applies unchanged.
    #[test]
    fn legacy_path_still_renders_overrides_last() {
        let cmdline = NodeCommandLine {
            command: vec!["cmd".to_string()],
            user_args: vec![],
            remaps: Vec::new(),
            params: HashMap::new(),
            params_files: HashSet::from([PathBuf::from("/p/a.yaml")]),
            ordered_params_files: Vec::new(),
            overrides_file: Some(PathBuf::from("/p/overrides.yaml")),
            log_level: None,
            log_config_file: None,
            rosout_logs: None,
            stdout_logs: None,
            enclave: None,
            env: HashMap::new(),
            env_unset: Vec::new(),
            prefix: Vec::new(),
            cwd: None,
            cpus: None,
        };
        let out = cmdline.to_cmdline(false);
        let a = out.iter().position(|x| x == "/p/a.yaml").expect("file");
        let ov = out
            .iter()
            .position(|x| x == "/p/overrides.yaml")
            .expect("overrides still emitted on the legacy path");
        assert!(
            a < ov,
            "overrides must stay last on the legacy path: {out:?}"
        );
    }

    #[test]
    #[should_panic(expected = "command line must not be empty")]
    fn test_command_line_must_not_be_empty() {
        let cmdline = NodeCommandLine {
            command: vec![],
            user_args: vec![],
            remaps: Vec::new(),
            params: HashMap::new(),
            params_files: HashSet::new(),
            ordered_params_files: Vec::new(),
            overrides_file: None,
            log_level: None,
            log_config_file: None,
            rosout_logs: None,
            stdout_logs: None,
            enclave: None,
            env: HashMap::new(),
            env_unset: Vec::new(),
            prefix: Vec::new(),
            cwd: None,
            cpus: None,
        };
        let _ = cmdline.to_command(false, None, None);
    }

    #[test]
    fn test_substitute_variables() {
        let mut variables = HashMap::new();
        variables.insert("log_level".to_string(), "info".to_string());
        variables.insert("config_dir".to_string(), "/path/to/config".to_string());

        // Test simple substitution
        assert_eq!(
            substitute_variables("--log-level $(var log_level)", &variables),
            "--log-level info"
        );

        // Test multiple substitutions
        assert_eq!(
            substitute_variables("$(var log_level) and $(var config_dir)", &variables),
            "info and /path/to/config"
        );

        // Test no substitution
        assert_eq!(
            substitute_variables("--no-vars-here", &variables),
            "--no-vars-here"
        );

        // Test unknown variable (should leave as-is)
        assert_eq!(
            substitute_variables("--value $(var unknown)", &variables),
            "--value $(var unknown)"
        );
    }

    /// Self-referencing variables should be skipped, not loop infinitely.
    /// SSv2's Rust parser generates variables like `global_frame_rate = "$(var global_frame_rate)"`
    /// when LaunchConfiguration defaults aren't fully resolved.
    #[test]
    fn test_substitute_variables_self_referencing() {
        let mut variables = HashMap::new();
        variables.insert(
            "global_frame_rate".to_string(),
            "$(var global_frame_rate)".to_string(),
        );
        variables.insert("timeout".to_string(), "180".to_string());

        // Self-referencing variable should be left as-is (not infinite loop)
        assert_eq!(
            substitute_variables("--rate $(var global_frame_rate)", &variables),
            "--rate $(var global_frame_rate)"
        );

        // Non-self-referencing variable should still resolve
        assert_eq!(
            substitute_variables("--timeout $(var timeout)", &variables),
            "--timeout 180"
        );

        // Mixed: one self-referencing, one normal
        assert_eq!(
            substitute_variables("$(var global_frame_rate) $(var timeout)", &variables),
            "$(var global_frame_rate) 180"
        );
    }

    /// Helper to build a NodeCommandLine with controlled name/namespace for remap testing.
    /// Bypasses from_node_record (which needs ament_index) and directly tests the
    /// remap construction logic.
    fn build_remaps(
        name: Option<&str>,
        exec_name: Option<&str>,
        namespace: Option<&str>,
    ) -> HashMap<String, String> {
        // Mirror the remap logic from from_node_record
        let name = name.map(|s| s.to_string());
        let namespace = namespace.map(|s| s.to_string());
        let _exec_name = exec_name.map(|s| s.to_string());

        let name_remap = name
            .as_ref()
            .map(|name| ("__node".to_string(), name.to_string()));
        let namespace_remap = namespace
            .as_ref()
            .map(|namespace| ("__ns".to_string(), namespace.to_string()));
        chain!(name_remap, namespace_remap).collect()
    }

    /// When the launch file declares an explicit name, __node remap should be set.
    #[test]
    fn test_node_remap_with_explicit_name() {
        let remaps = build_remaps(Some("my_custom_name"), Some("my_node_exec"), None);
        assert_eq!(
            remaps.get("__node").map(|s| s.as_str()),
            Some("my_custom_name"),
            "__node should use the explicit name from the launch file"
        );
    }

    /// When the launch file does NOT declare a name, __node should NOT be set.
    /// This lets the node use its internal default name (important for LifecycleNodes
    /// whose lifecycle services are registered under the internal name).
    #[test]
    fn test_node_remap_without_name_omits_node() {
        let remaps = build_remaps(None, Some("my_node_exec"), None);
        assert!(
            !remaps.contains_key("__node"),
            "__node should NOT be set when launch file omits name (node uses internal default)"
        );
    }

    /// __ns remap should be set when namespace is provided.
    #[test]
    fn test_namespace_remap() {
        let remaps = build_remaps(None, Some("my_node"), Some("/simulation"));
        assert_eq!(remaps.get("__ns").map(|s| s.as_str()), Some("/simulation"));
    }

    /// Both __node and __ns should be set when both name and namespace are provided.
    #[test]
    fn test_node_and_namespace_remap() {
        let remaps = build_remaps(Some("my_node"), None, Some("/ns"));
        assert_eq!(remaps.get("__node").map(|s| s.as_str()), Some("my_node"));
        assert_eq!(remaps.get("__ns").map(|s| s.as_str()), Some("/ns"));
    }

    /// Parameters with "::" in names should be excluded from -p args.
    /// rcl's parser treats "::" as a separator token, causing parse failures.
    /// These params are loaded via --params-file instead.
    #[test]
    fn test_params_with_double_colon_excluded() {
        let cmdline = NodeCommandLine {
            command: vec!["cmd".to_string()],
            user_args: vec![],
            remaps: Vec::new(),
            params: HashMap::from([
                ("normal_param".to_string(), "1.0".to_string()),
                (
                    "sensor_msgs::msg::Imu.angular_velocity.y".to_string(),
                    "0.0".to_string(),
                ),
            ]),
            params_files: HashSet::new(),
            ordered_params_files: Vec::new(),
            overrides_file: None,
            log_level: None,
            log_config_file: None,
            rosout_logs: None,
            stdout_logs: None,
            enclave: None,
            env: HashMap::new(),
            env_unset: Vec::new(),
            prefix: Vec::new(),
            cwd: None,
            cpus: None,
        };
        let result = cmdline.to_cmdline(false);
        assert!(
            result.contains(&"normal_param:=1.0".to_string()),
            "Normal params should be included"
        );
        assert!(
            !result.iter().any(|a| a.contains("sensor_msgs::msg")),
            "Params with :: should be excluded from -p args"
        );
    }

    /// Parameters with empty values should be excluded from -p args.
    /// rcl rejects bare "-p name:=" without a value.
    #[test]
    fn test_params_with_empty_value_excluded() {
        let cmdline = NodeCommandLine {
            command: vec!["cmd".to_string()],
            user_args: vec![],
            remaps: Vec::new(),
            params: HashMap::from([
                ("has_value".to_string(), "true".to_string()),
                ("empty_value".to_string(), "".to_string()),
            ]),
            params_files: HashSet::new(),
            ordered_params_files: Vec::new(),
            overrides_file: None,
            log_level: None,
            log_config_file: None,
            rosout_logs: None,
            stdout_logs: None,
            enclave: None,
            env: HashMap::new(),
            env_unset: Vec::new(),
            prefix: Vec::new(),
            cwd: None,
            cpus: None,
        };
        let result = cmdline.to_cmdline(false);
        assert!(
            result.contains(&"has_value:=true".to_string()),
            "Params with values should be included"
        );
        assert!(
            !result.iter().any(|a| a.contains("empty_value")),
            "Params with empty values should be excluded"
        );
    }

    /// Helper to roundtrip-parse params_to_yaml output and extract a param value.
    fn parse_param(yaml: &str, key: &str) -> serde_yaml_ng::Value {
        let parsed: serde_yaml_ng::Value = serde_yaml_ng::from_str(yaml)
            .unwrap_or_else(|e| panic!("Invalid YAML:\n{yaml}\nError: {e}"));
        parsed["/**"]["ros__parameters"][key].clone()
    }

    /// params_to_yaml produces valid ROS 2 YAML with correct types.
    #[test]
    fn test_params_to_yaml_basic() {
        let params = HashMap::from([
            ("use_sim_time".to_string(), "true".to_string()),
            ("frequency".to_string(), "10.0".to_string()),
        ]);
        let yaml = params_to_yaml(&params);
        assert_eq!(
            parse_param(&yaml, "use_sim_time"),
            serde_yaml_ng::Value::Bool(true)
        );
        // Float value
        let freq = parse_param(&yaml, "frequency");
        assert!(
            freq.is_f64() || freq.is_number(),
            "frequency should be numeric: {freq:?}"
        );
    }

    /// params_to_yaml handles large XML string values with embedded quotes.
    #[test]
    fn test_params_to_yaml_xml_value() {
        let xml = r#"<?xml version="1.0" ?><robot name="test"><link name="base"/></robot>"#;
        let params = HashMap::from([("robot_description".to_string(), xml.to_string())]);
        let yaml = params_to_yaml(&params);
        let rd = parse_param(&yaml, "robot_description");
        // yaml-rust2 uses escape_str for quotes — roundtrip should preserve content
        assert_eq!(rd.as_str().unwrap().trim_end(), xml);
    }

    /// params_to_yaml handles :: in parameter names.
    #[test]
    fn test_params_to_yaml_with_double_colon() {
        let params = HashMap::from([(
            "sensor_msgs::msg::Imu.angular_velocity.y".to_string(),
            "0.0".to_string(),
        )]);
        let yaml = params_to_yaml(&params);
        let v = parse_param(&yaml, "sensor_msgs::msg::Imu.angular_velocity.y");
        assert!(!v.is_null(), ":: param should be present in YAML");
    }

    /// params_to_yaml skips empty values.
    #[test]
    fn test_params_to_yaml_skips_empty() {
        let params = HashMap::from([
            ("good".to_string(), "1".to_string()),
            ("empty".to_string(), "".to_string()),
        ]);
        let yaml = params_to_yaml(&params);
        assert!(!parse_param(&yaml, "good").is_null());
        assert!(parse_param(&yaml, "empty").is_null());
    }

    /// params_to_yaml produces sorted output for deterministic results.
    #[test]
    fn test_params_to_yaml_sorted() {
        let params = HashMap::from([
            ("zebra".to_string(), "z".to_string()),
            ("alpha".to_string(), "a".to_string()),
            ("middle".to_string(), "m".to_string()),
        ]);
        let yaml = params_to_yaml(&params);
        let alpha_pos = yaml.find("alpha").unwrap();
        let middle_pos = yaml.find("middle").unwrap();
        let zebra_pos = yaml.find("zebra").unwrap();
        assert!(alpha_pos < middle_pos);
        assert!(middle_pos < zebra_pos);
    }

    /// overrides.yaml is rendered as the last --params-file in the command line.
    #[test]
    fn test_overrides_file_comes_last() {
        let cmdline = NodeCommandLine {
            command: vec!["cmd".to_string()],
            user_args: vec![],
            remaps: Vec::new(),
            params: HashMap::new(),
            params_files: HashSet::from([PathBuf::from("/tmp/0.yaml")]),
            ordered_params_files: Vec::new(),
            overrides_file: Some(PathBuf::from("/tmp/overrides.yaml")),
            log_level: None,
            log_config_file: None,
            rosout_logs: None,
            stdout_logs: None,
            enclave: None,
            env: HashMap::new(),
            env_unset: Vec::new(),
            prefix: Vec::new(),
            cwd: None,
            cpus: None,
        };
        let result = cmdline.to_cmdline(false);
        // Find positions of --params-file args
        let params_file_positions: Vec<_> = result
            .iter()
            .enumerate()
            .filter(|(_, a)| a.ends_with(".yaml"))
            .map(|(i, a)| (i, a.clone()))
            .collect();
        assert_eq!(params_file_positions.len(), 2);
        // overrides.yaml must be the last one
        assert!(
            params_file_positions
                .last()
                .unwrap()
                .1
                .contains("overrides"),
            "overrides.yaml should be the last --params-file"
        );
    }

    // -- Phase 46.3b: from_node_instance / node_record_from_instance -----

    /// `split_model_fqn` inverts `model_builder::fqn`'s forward join.
    #[test]
    fn test_split_model_fqn() {
        assert_eq!(
            split_model_fqn("/perception/detector"),
            ("/perception", "detector")
        );
        assert_eq!(split_model_fqn("/detector"), ("", "detector"));
        assert_eq!(
            split_model_fqn("/perception/sub/detector"),
            ("/perception/sub", "detector")
        );
    }

    /// The float-formatting risk documented on `param_value_to_record_string`:
    /// `f64::to_string()` drops the decimal point for whole numbers (Rust's
    /// `10.0_f64.to_string() == "10"`), which would make `str_to_yaml`
    /// re-infer an Integer instead of a Float, silently changing the ROS
    /// parameter type. Must always come back with a decimal point (or
    /// scientific notation).
    /// #0067: a string whose text looks like a list stays a string (quoted),
    /// and a list renders as YAML flow text from its typed elements.
    #[test]
    fn a_list_and_a_string_that_looks_like_one_render_apart() {
        assert_eq!(
            param_value_to_record_string(&model::ParamValue::Str("[a, b]".into())),
            "'[a, b]'"
        );
        assert_eq!(
            param_value_to_record_string(&model::ParamValue::StrList(vec![
                "a".into(),
                "'5'".into(),
                "5".into(),
            ])),
            "[a, '5', 5]"
        );
    }

    /// #0068: a quoted list element holding `, ` or `: ` is one string
    /// element, not two elements or a mapping.
    #[test]
    fn a_quoted_element_with_flow_syntax_inside_stays_one_string() {
        use yaml_rust2::Yaml;
        assert_eq!(
            str_to_yaml("['mon: map_status', 'a, b', '5', 5, 1.0, true]"),
            Yaml::Array(vec![
                Yaml::String("mon: map_status".into()),
                Yaml::String("a, b".into()),
                Yaml::String("5".into()),
                Yaml::Integer(5),
                Yaml::Real("1.0".into()),
                Yaml::Boolean(true),
            ])
        );
    }

    #[test]
    fn test_param_value_to_record_string_preserves_float_type() {
        assert_eq!(
            param_value_to_record_string(&model::ParamValue::Float(50.0)),
            "50.0"
        );
        assert_eq!(
            param_value_to_record_string(&model::ParamValue::Float(0.2)),
            "0.2"
        );
        assert_eq!(
            param_value_to_record_string(&model::ParamValue::Float(-3.0)),
            "-3.0"
        );
        assert_eq!(
            param_value_to_record_string(&model::ParamValue::Int(3)),
            "3"
        );
        assert_eq!(
            param_value_to_record_string(&model::ParamValue::Bool(true)),
            "true"
        );
        assert_eq!(
            param_value_to_record_string(&model::ParamValue::Bool(false)),
            "false"
        );
        assert_eq!(
            param_value_to_record_string(&model::ParamValue::Str("hello".to_string())),
            "hello"
        );
        // str_to_yaml (params_to_yaml's type inference) requires '.'/'e'/'E'
        // to recognize a Float — assert the invariant this function exists
        // to guarantee, not just the literal string.
        for v in [
            model::ParamValue::Float(50.0),
            model::ParamValue::Float(1e10),
            model::ParamValue::Float(-3.0),
        ] {
            let s = param_value_to_record_string(&v);
            assert!(
                s.contains('.') || s.contains('e') || s.contains('E'),
                "Float {v:?} rendered as {s:?} would be re-inferred as an Integer by str_to_yaml"
            );
        }
    }

    /// `node_record_from_instance` field mapping: GAP-1..6 fields round-trip
    /// from a typed `model::NodeInstance` into the record shape
    /// `from_node_record` expects — fixture-independent (doesn't touch
    /// ament_index). This is now the primary coverage that the model-sourced
    /// spawn record matches what the argv pipeline expects (Phase 47.B
    /// review retired the fixture-driven record-vs-model equivalence gate
    /// once the record path was removed).
    #[test]
    fn test_node_record_from_instance_field_mapping() {
        let inst = model::NodeInstance {
            scope: "/".to_string(),
            origin: None,
            pkg: Some("lidar_centerpoint".to_string()),
            exec: Some("detector_node".to_string()),
            plugin: None,
            container: None,
            lifecycle: false,
            lifecycle_autostart: None,
            params: std::collections::BTreeMap::from([
                ("max_range".to_string(), model::ParamValue::Float(50.0)),
                ("use_sim_time".to_string(), model::ParamValue::Bool(true)),
                ("retries".to_string(), model::ParamValue::Int(3)),
            ]),
            criticality: None,
            remaps: vec![model::Remap {
                from: "/points".to_string(),
                to: "/sensing/lidar/points".to_string(),
            }],
            ros_args: vec!["--log-level".to_string(), "detector:=debug".to_string()],
            respawn: Some(true),
            respawn_delay: Some(2.5),
            on_exit: None,
            shutdown_on_exit_codes: None,
            output: None,
            sigterm_timeout: None,
            sigkill_timeout: None,
            env: vec![model::EnvVar {
                name: "CUDA_VISIBLE_DEVICES".to_string(),
                value: "0".to_string(),
            }],
            args: vec!["--verbose".to_string()],
            param_sources: Vec::new(),
            params_files: vec!["/**:\n  ros__parameters:\n    voxel_size: 0.2\n".to_string()],
            raw_cmd: Vec::new(),
            extra_args: Default::default(),
            node_name: Some("detector".to_string()),
            start_delay_secs: None,
            is_container: false,
            env_unset: Vec::new(),
            launch_prefix: None,
            cwd: None,
        };

        let record = node_record_from_instance("/perception/detector", &inst);

        assert_eq!(record.package.as_deref(), Some("lidar_centerpoint"));
        assert_eq!(record.executable, "detector_node");
        // The DECLARED name (drives __node), distinct from the executable.
        assert_eq!(record.name.as_deref(), Some("detector"));
        assert_eq!(record.namespace.as_deref(), Some("/perception"));
        assert_eq!(record.exec_name.as_deref(), Some("detector"));
        assert_eq!(
            record.remaps,
            vec![("/points".to_string(), "/sensing/lidar/points".to_string())]
        );
        assert_eq!(
            record.ros_args,
            Some(vec![
                "--log-level".to_string(),
                "detector:=debug".to_string()
            ])
        );
        assert_eq!(record.args, Some(vec!["--verbose".to_string()]));
        assert_eq!(record.respawn, Some(true));
        assert_eq!(record.respawn_delay, Some(2.5));
        assert_eq!(
            record.env,
            Some(vec![("CUDA_VISIBLE_DEVICES".to_string(), "0".to_string())])
        );
        // GAP-3: params_files carried verbatim, not re-parsed.
        assert_eq!(record.params_files, inst.params_files);
        // GAP-4: already merged at model-build time — nothing left here.
        assert!(record.global_params.is_none());
        // Params: typed values rendered back to their resolved-string form
        // (order-independent — params round-trips through a HashMap in
        // from_node_record anyway).
        let params: std::collections::HashMap<_, _> = record.params.into_iter().collect();
        assert_eq!(params.get("max_range").map(String::as_str), Some("50.0"));
        assert_eq!(params.get("use_sim_time").map(String::as_str), Some("true"));
        assert_eq!(params.get("retries").map(String::as_str), Some("3"));
    }

    /// Root-namespaced FQN (`/name`, no deeper path segment) maps to
    /// `namespace: None` — matching "no `namespace=` attribute declared" in
    /// the record path (the common case), per `node_record_from_instance`'s
    /// documented divergence for the rarer explicit `namespace="/"` case.
    #[test]
    fn test_node_record_from_instance_root_namespace_omits_namespace() {
        let inst = model::NodeInstance {
            scope: "/".to_string(),
            origin: None,
            pkg: Some("demo_nodes_cpp".to_string()),
            exec: Some("talker".to_string()),
            plugin: None,
            container: None,
            lifecycle: false,
            lifecycle_autostart: None,
            params: Default::default(),
            param_sources: Vec::new(),
            criticality: None,
            remaps: Vec::new(),
            ros_args: Vec::new(),
            respawn: None,
            respawn_delay: None,
            on_exit: None,
            shutdown_on_exit_codes: None,
            output: None,
            sigterm_timeout: None,
            sigkill_timeout: None,
            env: Vec::new(),
            args: Vec::new(),
            params_files: Vec::new(),
            raw_cmd: Vec::new(),
            extra_args: Default::default(),
            node_name: Some("talker".to_string()),
            start_delay_secs: None,
            is_container: false,
            env_unset: Vec::new(),
            launch_prefix: None,
            cwd: None,
        };
        let record = node_record_from_instance("/talker", &inst);
        assert_eq!(record.namespace, None);
        assert_eq!(record.name.as_deref(), Some("talker"));
    }

    /// 46.3b — a `name=None` node (`node_name: None`) must produce
    /// `record.name == None`, so `from_node_record` does NOT emit the
    /// `-r __node:=…` remap (via `test_node_remap_without_name_omits_node`'s
    /// verified logic) — matching the record path exactly and NOT
    /// reintroducing the `af7c524` bug (forcing `__node:=exec_name` renames
    /// a `name=None` node away from its internally-hardcoded default,
    /// breaking e.g. LifecycleNode service discovery). `exec_name` still
    /// carries the FQN segment (from the `name.or(exec_name)` key) for
    /// directory/member naming.
    #[test]
    fn test_node_record_from_instance_name_none_omits_node_remap() {
        let inst = model::NodeInstance {
            scope: "/".to_string(),
            origin: None,
            pkg: Some("some_pkg".to_string()),
            exec: Some("lifecycle_thing".to_string()),
            plugin: None,
            container: None,
            lifecycle: true,
            lifecycle_autostart: None,
            params: Default::default(),
            param_sources: Vec::new(),
            criticality: None,
            remaps: Vec::new(),
            ros_args: Vec::new(),
            respawn: None,
            respawn_delay: None,
            on_exit: None,
            shutdown_on_exit_codes: None,
            output: None,
            sigterm_timeout: None,
            sigkill_timeout: None,
            env: Vec::new(),
            args: Vec::new(),
            params_files: Vec::new(),
            raw_cmd: Vec::new(),
            extra_args: Default::default(),
            // name=None: the FQN's last segment came from the exec_name
            // fallback, so node_name is None.
            node_name: None,
            start_delay_secs: None,
            is_container: false,
            env_unset: Vec::new(),
            launch_prefix: None,
            cwd: None,
        };
        let record = node_record_from_instance("/some_ns/lifecycle_thing", &inst);
        // The whole point: no declared name → record.name is None → no
        // __node remap.
        assert_eq!(record.name, None);
        // exec_name still populated (FQN segment) for dir/member naming.
        assert_eq!(record.exec_name.as_deref(), Some("lifecycle_thing"));
        assert_eq!(record.namespace.as_deref(), Some("/some_ns"));

        // Chain to the actual remap construction: a record with name=None
        // omits __node (this is `from_node_record`'s conditional, exercised
        // directly here rather than through ament).
        let remaps = build_remaps(record.name.as_deref(), record.exec_name.as_deref(), None);
        assert!(
            !remaps.contains_key("__node"),
            "name=None model node must not force __node (af7c524 regression guard)"
        );
    }

    /// GAP-5: a raw `<executable>` instance (`pkg: None`) round-trips its
    /// `raw_cmd` into `NodeRecord.cmd`, which is what `from_raw_executable`
    /// reads.
    #[test]
    fn test_node_record_from_instance_raw_executable() {
        let inst = model::NodeInstance {
            scope: "/".to_string(),
            origin: None,
            pkg: None,
            exec: None,
            plugin: None,
            container: None,
            lifecycle: false,
            lifecycle_autostart: None,
            params: Default::default(),
            param_sources: Vec::new(),
            criticality: None,
            remaps: Vec::new(),
            ros_args: Vec::new(),
            respawn: None,
            respawn_delay: None,
            on_exit: None,
            shutdown_on_exit_codes: None,
            output: None,
            sigterm_timeout: None,
            sigkill_timeout: None,
            env: Vec::new(),
            args: Vec::new(),
            params_files: Vec::new(),
            raw_cmd: vec![
                "/usr/bin/carla-server -quality-level=Low".to_string(),
                "-nosound".to_string(),
            ],
            extra_args: Default::default(),
            node_name: None,
            start_delay_secs: None,
            is_container: false,
            env_unset: Vec::new(),
            launch_prefix: None,
            cwd: None,
        };
        let record = node_record_from_instance("/unknown", &inst);
        assert!(record.package.is_none());
        assert_eq!(
            record.cmd,
            vec![
                "/usr/bin/carla-server -quality-level=Low".to_string(),
                "-nosound".to_string(),
            ]
        );
    }

    /// #0110: every remap rule reaches the command line in launch_ros's
    /// order, a repeated `from` included. rcl applies the first rule that
    /// matches, so a group's `<set_remap from="/tf" to="/tf"/>` must stay
    /// ahead of the node's own `('/tf', 'tf')`. A map kept one rule per
    /// `from` (the node's) in hash order.
    #[test]
    fn every_remap_reaches_the_command_line_in_order() {
        let remap = |from: &str, to: &str| model::Remap {
            from: from.to_string(),
            to: to.to_string(),
        };
        let inst = model::NodeInstance {
            pkg: Some("demo_nodes_cpp".to_string()),
            exec: Some("talker".to_string()),
            node_name: Some("slam_toolbox".to_string()),
            remaps: vec![
                remap("a:battery", "/vehicle/battery"),
                remap("/tf", "/tf"),
                remap("/tf_static", "/tf_static"),
                remap("/tf", "tf"),
                remap("/tf_static", "tf_static"),
            ],
            ..Default::default()
        };
        let record = node_record_from_instance("/planning/slam_toolbox", &inst);
        let cmdline =
            NodeCommandLine::from_node_record(&record, Path::new("/nonexistent"), &HashMap::new())
                .unwrap();
        let rules: Vec<_> = cmdline
            .to_cmdline(false)
            .windows(2)
            .filter(|w| w[0] == "-r")
            .map(|w| w[1].clone())
            .collect();
        assert_eq!(
            rules,
            [
                "__node:=slam_toolbox",
                "__ns:=/planning",
                "a:battery:=/vehicle/battery",
                "/tf:=/tf",
                "/tf_static:=/tf_static",
                "/tf:=tf",
                "/tf_static:=tf_static",
            ]
        );
    }

    /// #0085/#0087: a model process's `launch_prefix` goes in front of argv
    /// (split as `shlex.split` splits it), its `env_unset` and `cwd` reach the
    /// command; the cmdline file shows the prefix.
    #[test]
    fn a_model_process_starts_under_its_prefix_in_its_cwd_without_its_unsets() {
        let inst = model::NodeInstance {
            raw_cmd: vec!["/usr/bin/env".to_string()],
            env: vec![model::EnvVar {
                name: "KEEP".to_string(),
                value: "1".to_string(),
            }],
            env_unset: vec!["DISPLAY".to_string()],
            launch_prefix: Some("nice -n 5 'a b'".to_string()),
            cwd: Some("/tmp".to_string()),
            ..Default::default()
        };
        let record = node_record_from_instance("/env", &inst);
        let cmdline =
            NodeCommandLine::from_node_record(&record, Path::new("/nonexistent"), &HashMap::new())
                .unwrap();
        assert_eq!(
            cmdline.to_cmdline(false),
            ["nice", "-n", "5", "a b", "/usr/bin/env"]
        );
        assert_eq!(cmdline.env_unset, ["DISPLAY"]);
        assert_eq!(cmdline.cwd.as_deref(), Some(Path::new("/tmp")));
        let shell = String::from_utf8(cmdline.to_shell(false)).unwrap();
        assert!(shell.starts_with("nice -n 5 "), "{shell}");
        let cmd = cmdline.to_command(false, None, None);
        assert_eq!(cmd.get_current_dir(), Some(Path::new("/tmp")));
        let envs: Vec<_> = cmd.get_envs().collect();
        assert!(
            envs.contains(&(std::ffi::OsStr::new("DISPLAY"), None)),
            "DISPLAY is removed: {envs:?}"
        );
        assert!(envs.contains(&(
            std::ffi::OsStr::new("KEEP"),
            Some(std::ffi::OsStr::new("1"))
        )));
    }

    /// A string array arrives from the recorder as a Python repr, so its elements are
    /// quoted. Keeping those quotes made `camera_namespaces: ['camera6']` reach the node as
    /// the literal string `'camera6'`, and it aborted building a topic name from it.
    #[test]
    fn string_array_elements_lose_their_repr_quotes() {
        let yaml = str_to_yaml("['camera6']");
        assert_eq!(yaml, Yaml::Array(vec![Yaml::String("camera6".to_string())]));
    }

    #[test]
    fn multi_element_string_arrays_are_unquoted_too() {
        let yaml = str_to_yaml("['camera6', 'camera7']");
        assert_eq!(
            yaml,
            Yaml::Array(vec![
                Yaml::String("camera6".to_string()),
                Yaml::String("camera7".to_string()),
            ])
        );
    }

    /// The case that already worked, and must keep working: a numeric array stays numeric,
    /// because turning it into strings changes the ROS parameter type and statically typed
    /// nodes reject that fatally.
    #[test]
    fn numeric_arrays_keep_their_type() {
        let yaml = str_to_yaml("[1.0, 0.0]");
        assert_eq!(
            yaml,
            Yaml::Array(vec![
                Yaml::Real("1.0".to_string()),
                Yaml::Real("0.0".to_string())
            ])
        );
    }

    /// Unquoted elements are left alone: Autoware's own launch files write the bracketed
    /// form without quotes, and those already worked.
    #[test]
    fn unquoted_array_elements_are_unchanged() {
        let yaml = str_to_yaml("[camera6, camera7]");
        assert_eq!(
            yaml,
            Yaml::Array(vec![
                Yaml::String("camera6".to_string()),
                Yaml::String("camera7".to_string()),
            ])
        );
    }

    #[test]
    fn a_quote_inside_a_value_is_not_repr_syntax() {
        assert_eq!(unquote_repr_scalar("it's"), None);
        assert_eq!(unquote_repr_scalar("'quoted'"), Some("quoted"));
        assert_eq!(unquote_repr_scalar("'"), None);
    }

    /// The value that killed autoware_pose_initializer_node on a golf-cart replay
    /// (2026-09-10, play_launch 0.8.2): `output_pose_covariance` from a params file
    /// loaded with `allow_substs`, recorded as its bracketed form. Written back as a
    /// quoted string it retyped a `double_array` to `string`, and the statically
    /// typed node terminated with "Wrong parameter type". Every element must stay a
    /// real, and the count must survive.
    #[test]
    fn a_recorded_covariance_matrix_stays_a_double_array() {
        let recorded = "[1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, \
                        0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, \
                        0.0, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.2]";
        let Yaml::Array(items) = str_to_yaml(recorded) else {
            panic!("expected a sequence, got a scalar");
        };
        assert_eq!(items.len(), 36);
        assert!(items.iter().all(|item| matches!(item, Yaml::Real(_))));
        assert_eq!(items[0], Yaml::Real("1.0".to_string()));
        assert_eq!(items[35], Yaml::Real("0.2".to_string()));
    }

    /// Its neighbour in the same file, `user_defined_initial_pose`, recorded as a
    /// Python repr with a nested list. The node declares `user_defined_initial_pose.enable`
    /// and `.pose` statically, so the params file must carry a real mapping with those
    /// keys, typed: a bool and a double array, not one string.
    #[test]
    fn a_recorded_repr_mapping_becomes_a_typed_nested_mapping() {
        let recorded = "{'enable': False, 'pose': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]}";
        let Yaml::Hash(map) = str_to_yaml(recorded) else {
            panic!("expected a mapping, got a scalar");
        };
        assert_eq!(
            map[&Yaml::String("enable".to_string())],
            Yaml::Boolean(false)
        );
        let Yaml::Array(pose) = &map[&Yaml::String("pose".to_string())] else {
            panic!("pose should be a sequence");
        };
        assert_eq!(pose.len(), 7);
        assert_eq!(pose[6], Yaml::Real("1.0".to_string()));
    }

    /// The Python recorder now serialises non-string values as YAML rather than repr
    /// (`dump_yaml` in dump/utils.py), so the same parameter can also arrive in flow
    /// style with bare keys and lower-case booleans. Both spellings must land in the
    /// same mapping.
    #[test]
    fn a_yaml_flow_mapping_is_accepted_like_the_repr_form() {
        let flow = "{enable: false, pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]}";
        let repr = "{'enable': False, 'pose': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]}";
        assert_eq!(str_to_yaml(flow), str_to_yaml(repr));
        assert!(matches!(str_to_yaml(flow), Yaml::Hash(_)));
    }

    /// A command line for a plain executable, for exercising the child-side
    /// hook with no ROS involved.
    fn plain_cmdline(program: &str) -> NodeCommandLine {
        NodeCommandLine {
            command: vec![program.to_string()],
            user_args: vec![],
            remaps: Vec::new(),
            params: HashMap::new(),
            params_files: HashSet::new(),
            ordered_params_files: Vec::new(),
            overrides_file: None,
            log_level: None,
            log_config_file: None,
            rosout_logs: None,
            stdout_logs: None,
            enclave: None,
            env: HashMap::new(),
            env_unset: Vec::new(),
            prefix: Vec::new(),
            cwd: None,
            cpus: None,
        }
    }

    /// Issue #0024: a step that fails between `fork()` and `exec()` surfaced
    /// as a bare `Operation not permitted` with an EMPTY node log, because
    /// `spawn()` carries only the child's errno back and nothing in the
    /// child said what it was doing. Every child-side step now names itself
    /// on the child's stderr — which is the node's `err` file — before the
    /// errno travels up.
    ///
    /// Process group 1 is init's, in another session, so `setpgid(0, 1)` is
    /// EPERM on every Linux host: the same syscall and errno the issue
    /// reported, provoked deterministically.
    #[cfg(unix)]
    #[test]
    fn a_pre_exec_failure_names_the_step_in_the_child_stderr() {
        let dir = tempfile::tempdir().unwrap();
        let err_path = dir.path().join("err");
        let err_file = std::fs::File::create(&err_path).unwrap();

        let mut command = plain_cmdline("true").to_command(false, Some(1), None);
        command.stdin(std::process::Stdio::null());
        command.stdout(std::process::Stdio::null());
        command.stderr(err_file);

        let err = command
            .spawn()
            .expect_err("joining init's process group must be refused");
        assert_eq!(err.raw_os_error(), Some(libc::EPERM), "{err}");

        let recorded = std::fs::read_to_string(&err_path).unwrap();
        assert!(
            recorded.contains("play_launch: pre_exec: setpgid(0, 1) failed: EPERM"),
            "the child must say which step failed; err file holds: {recorded:?}"
        );
    }

    /// Every step the child runs has a distinct phrasing, and the split
    /// between "ends the spawn" and "reports and continues" is the one the
    /// doc comments promise: the two placements that decide teardown and
    /// the fd a container cannot work without are fatal; the cgroup and the
    /// OOM hint are preferences.
    #[test]
    fn every_child_side_step_is_named_and_classified() {
        let mut heads = std::collections::HashSet::new();
        for step in PreExecStep::ALL {
            let (head, _) = step.phrasing();
            assert!(!head.is_empty(), "{step:?} has no phrasing");
            assert!(
                heads.insert(head),
                "{step:?} shares its phrasing with another step"
            );
        }
        assert_eq!(PreExecStep::ALL.len(), 5);
        assert!(PreExecStep::SetPgid.is_fatal());
        assert!(PreExecStep::SetPdeathsig.is_fatal());
        assert!(PreExecStep::InheritControlFd.is_fatal());
        assert!(!PreExecStep::JoinCgroup.is_fatal());
        assert!(!PreExecStep::BiasOomScore.is_fatal());
    }

    /// The parent-side half: what the child wrote is read back from the
    /// `err` file, the noise around it is dropped, a `setpgid` failure gets
    /// the one hint that would have saved the reporter half an hour, and an
    /// empty file — an `exec` failure, where the errno is already the
    /// message — adds nothing.
    #[test]
    fn spawn_failure_detail_reads_the_child_report_back() {
        let dir = tempfile::tempdir().unwrap();
        let err = dir.path().join("err");

        std::fs::write(
            &err,
            "some node output\nplay_launch: pre_exec: setpgid(0, 7) failed: EPERM (errno 1)\n",
        )
        .unwrap();
        let detail = spawn_failure_detail(dir.path()).expect("the report must be found");
        assert!(
            detail.starts_with("pre_exec: setpgid(0, 7) failed: EPERM (errno 1)"),
            "{detail}"
        );
        assert!(
            detail.contains("anchor"),
            "the setpgid hint is missing: {detail}"
        );

        std::fs::write(&err, "").unwrap();
        assert_eq!(spawn_failure_detail(dir.path()), None);
        assert_eq!(spawn_failure_detail(&dir.path().join("absent")), None);
    }

    /// The decimal renderer the child borrows from: it must cover the whole
    /// `i32` range, because a pgid and an errno both pass through it.
    #[test]
    fn ascii_i32_renders_the_whole_range() {
        for n in [0, 1, -1, 300, -1000, i32::MAX, i32::MIN] {
            let (buf, len) = ascii_i32(n);
            assert_eq!(std::str::from_utf8(&buf[..len]).unwrap(), n.to_string());
        }
    }
}
