use super::super::LaunchTraverser;
use crate::{
    actions::{
        ComposableNodeAction, ContainerAction, ExecutableAction, IncludeAction,
        LoadComposableNodeAction, NodeAction, Parameter, Remapping,
        container::{DEFAULT_CONTAINER_EXECUTABLE, DEFAULT_CONTAINER_PACKAGE},
        node::ParamSourceSpec,
    },
    error::{ParseError, Result},
    file_cache::read_file_cached,
    record::CommandGenerator,
    substitution::{LaunchContext, Substitution, parse_substitutions, resolve_substitutions},
};
use serde_yaml_ng::{Mapping, Value};
use std::{collections::HashMap, path::Path};

impl LaunchTraverser {
    /// Process a YAML launch file (handles all action types)
    pub(crate) fn process_yaml_launch_file(&mut self, path: &Path) -> Result<()> {
        let content = read_file_cached(path)?;
        let yaml: Value = serde_yaml_ng::from_str(&content)
            .map_err(|e| ParseError::InvalidSubstitution(format!("Invalid YAML: {}", e)))?;

        // Save and set current file for correct $(dirname) resolution
        let prev_file = self.context.current_file().cloned();
        self.context.set_current_file(path.to_path_buf());

        let result = if let Some(launch_list) = yaml.get("launch").and_then(|v| v.as_sequence()) {
            self.process_yaml_actions(launch_list, path)
        } else {
            Ok(())
        };

        // Restore previous current file
        if let Some(prev) = prev_file {
            self.context.set_current_file(prev);
        }

        result
    }

    /// Process a list of YAML launch actions
    fn process_yaml_actions(&mut self, items: &[Value], path: &Path) -> Result<()> {
        for item in items {
            let item_map = match item.as_mapping() {
                Some(m) => m,
                None => continue,
            };

            // Each item is a single-key mapping: { action_type: { ...attrs } }
            for (key, value) in item_map {
                let action_type = match key.as_str() {
                    Some(s) => s,
                    None => continue,
                };

                let action_map = value.as_mapping();

                // Same allowlists the XML frontend uses. YAML nests child
                // elements as keys of this mapping (`node: { pkg: …, param:
                // [...] }`) where XML makes them separate elements, so this
                // uses the `_yaml_keys` variant, which also accepts
                // `spec.children`.
                //
                // This covers the ACTION mapping only. Each nested child
                // sequence is validated where it is read, via
                // `validate_yaml_child_seq` — see issue 0010, which is what
                // that split is for.
                match action_map {
                    Some(map) => {
                        let keys: Vec<&str> = map.keys().filter_map(|k| k.as_str()).collect();
                        crate::xml::attr_spec::validate_yaml_keys(action_type, &keys)?;
                    }
                    // A non-mapping action body (`- node: null`, `- node:
                    // "text"`) reaches no handler — every arm below is
                    // `if let Some(map)`. Refuse it here rather than
                    // silently doing nothing (issue 0010).
                    None if crate::xml::attr_spec::spec_for(action_type).is_some() => {
                        return Err(ParseError::UnexpectedElement {
                            parent: "launch".to_string(),
                            child: format!(
                                "{action_type} (expected a mapping of attributes, found {})",
                                yaml_kind_name(value)
                            ),
                        });
                    }
                    None => {}
                }

                // Check if/unless conditions on the action
                if let Some(map) = action_map
                    && !self.yaml_check_condition(map)?
                {
                    log::debug!("Skipping YAML {} due to condition", action_type);
                    continue;
                }

                match action_type {
                    "arg" => {
                        if let Some(map) = action_map {
                            self.process_yaml_arg(map)?;
                        }
                    }
                    "include" => {
                        if let Some(map) = action_map {
                            self.process_yaml_include(map)?;
                        }
                    }
                    "group" => {
                        if let Some(map) = action_map {
                            self.process_yaml_group(map, path)?;
                        }
                    }
                    "node" => {
                        if let Some(map) = action_map {
                            self.process_yaml_node(map, false)?;
                        }
                    }
                    // Jazzy `LifecycleNode`: `<node>`'s keys plus `autostart`
                    // (play_launch phase 86).
                    "lifecycle_node" => {
                        if let Some(map) = action_map {
                            self.process_yaml_node(map, true)?;
                        }
                    }
                    // Autoware 2.1.0's action (#0095).
                    "autoware_node" => {
                        if let Some(map) = action_map {
                            self.process_yaml_autoware_node(map)?;
                        }
                    }
                    "let" => {
                        if let Some(map) = action_map {
                            self.process_yaml_let(map)?;
                        }
                    }
                    "set_env" | "set-env" => {
                        if let Some(map) = action_map {
                            self.process_yaml_set_env(map)?;
                        }
                    }
                    "unset_env" | "unset-env" => {
                        if let Some(map) = action_map {
                            self.process_yaml_unset_env(map)?;
                        }
                    }
                    "push-ros-namespace" | "push_ros_namespace" => {
                        if let Some(map) = action_map {
                            self.process_yaml_push_namespace(map)?;
                        }
                    }
                    "set_parameter" | "set-parameter" => {
                        if let Some(map) = action_map {
                            self.process_yaml_set_parameter(map)?;
                        }
                    }
                    "set_remap" | "set-remap" => {
                        if let Some(map) = action_map {
                            self.process_yaml_set_remap(map)?;
                        }
                    }
                    "executable" => {
                        if let Some(map) = action_map {
                            self.process_yaml_executable(map)?;
                        }
                    }
                    "node_container" | "node-container" => {
                        if let Some(map) = action_map {
                            self.process_yaml_node_container(map)?;
                        }
                    }
                    "load_composable_node" | "load-composable-node" => {
                        if let Some(map) = action_map {
                            self.process_yaml_load_composable_node(map)?;
                        }
                    }
                    "timer" => {
                        if let Some(map) = action_map {
                            self.process_yaml_timer(map, path)?;
                        }
                    }
                    "log" => {
                        if let Some(map) = action_map {
                            self.process_yaml_log(map)?;
                        }
                    }
                    other => {
                        // Recorded, not just warned: see
                        // `LaunchTraverser::note_dropped_action`.
                        self.note_dropped_action(other)?;
                    }
                }
            }
        }
        Ok(())
    }

    /// Check if/unless conditions on a YAML action mapping
    fn yaml_check_condition(&self, map: &Mapping) -> Result<bool> {
        crate::condition::conditions_allow(
            yaml_str(map, "if"),
            yaml_str(map, "unless"),
            &self.context,
        )
    }

    /// Process a YAML arg declaration
    fn process_yaml_arg(&mut self, map: &Mapping) -> Result<()> {
        let name = yaml_str(map, "name").ok_or_else(|| ParseError::MissingAttribute {
            element: "arg".to_string(),
            attribute: "name".to_string(),
        })?;
        let default_str = yaml_value_string(map, "default");
        let description = yaml_str(map, "description");

        log::debug!("[RUST] YAML declares arg: {} = {:?}", name, default_str);

        let choices: Option<Vec<String>> = map
            .get(serde_yaml_ng::Value::String("choice".into()))
            .and_then(|v| v.as_sequence())
            .map(|seq| {
                seq.iter()
                    .filter_map(|c| {
                        c.get("value").map(|v| match v {
                            serde_yaml_ng::Value::String(s) => s.clone(),
                            other => serde_yaml_ng::to_string(other)
                                .unwrap_or_default()
                                .trim()
                                .to_string(),
                        })
                    })
                    .collect()
            });
        let default = default_str
            .as_deref()
            .map(parse_substitutions)
            .transpose()?;
        crate::actions::arg::declare(
            &mut self.context,
            name,
            default.as_deref(),
            description,
            choices.as_deref(),
            None,
        )?;

        Ok(())
    }

    /// Process a YAML include action
    fn process_yaml_include(&mut self, map: &Mapping) -> Result<()> {
        validate_yaml_child_seq(map, "arg", "include-arg")?;

        let file_str = yaml_str(map, "file").ok_or_else(|| ParseError::MissingAttribute {
            element: "include".to_string(),
            attribute: "file".to_string(),
        })?;
        let file = parse_substitutions(file_str)?;

        // Parse args list
        let mut args = Vec::new();
        if let Some(arg_list) = map
            .get(Value::String("arg".to_string()))
            .and_then(|v| v.as_sequence())
        {
            for arg_item in arg_list {
                if let Some(arg_map) = arg_item.as_mapping() {
                    let name =
                        yaml_str(arg_map, "name").ok_or_else(|| ParseError::MissingAttribute {
                            element: "include/arg".to_string(),
                            attribute: "name".to_string(),
                        })?;
                    let value_str = yaml_value_string(arg_map, "value").ok_or_else(|| {
                        ParseError::MissingAttribute {
                            element: "include/arg".to_string(),
                            attribute: "value".to_string(),
                        }
                    })?;
                    let value = parse_substitutions(&value_str)?;
                    args.push((name.to_string(), value));
                }
            }
        }

        let include = IncludeAction {
            file,
            args,
            line: None,
            arg_lines: Vec::new(),
        };
        self.process_include(&include)
    }

    /// Process a YAML group action
    ///
    /// Same scoping as the XML `<group>`: `scoped` (default true) pushes the
    /// namespace, remaps, launch configurations and environment on entry and
    /// pops them on exit; `scoped: false` lets all of it reach the siblings.
    fn process_yaml_group(&mut self, map: &Mapping, path: &Path) -> Result<()> {
        // `launch_yaml` does no coercion: `get_attr(.., data_type=bool)`
        // accepts a string too and hands it over as is, and `GroupAction`
        // tests it for truth. So `scoped: "false"` — quoted — is a non-empty
        // string, i.e. true; only a YAML boolean (or 0) turns either off.
        let flag = |key: &str| -> bool {
            match map.get(Value::String(key.to_string())) {
                None | Some(Value::Null) => true,
                Some(Value::Bool(b)) => *b,
                Some(Value::String(s)) => !s.is_empty(),
                Some(Value::Number(n)) => n.as_f64() != Some(0.0),
                Some(_) => true,
            }
        };
        // `keep: [{name: .., value: ..}]` — `get_attr('keep', List[Entity])`.
        let keep = map
            .get(Value::String("keep".to_string()))
            .and_then(|v| v.as_sequence())
            .map(|items| {
                items
                    .iter()
                    .map(|item| {
                        let item = item.as_mapping().ok_or_else(|| {
                            ParseError::InvalidSubstitution(
                                "group keep entries must be mappings".to_string(),
                            )
                        })?;
                        let field = |k: &str| -> Result<_> {
                            let text = yaml_value_string(item, k).ok_or_else(|| {
                                ParseError::MissingAttribute {
                                    element: "keep".to_string(),
                                    attribute: k.to_string(),
                                }
                            })?;
                            parse_substitutions(&text)
                        };
                        Ok((field("name")?, field("value")?))
                    })
                    .collect::<Result<Vec<_>>>()
            })
            .transpose()?
            .unwrap_or_default();
        let group = crate::actions::GroupAction {
            namespace: None,
            scoped: flag("scoped"),
            forwarding: flag("forwarding"),
            keep,
        };
        let scope = group.enter(&mut self.context)?;

        // Push namespace if specified
        if let Some(ns_str) = yaml_str(map, "ns") {
            let ns_subs = parse_substitutions(ns_str)?;
            let namespace = resolve_substitutions(&ns_subs, &self.context)
                .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
            self.context.push_namespace(namespace);
        }

        // Process children
        let result = if let Some(children) = map
            .get(Value::String("children".to_string()))
            .and_then(|v| v.as_sequence())
        {
            self.process_yaml_actions(children, path)
        } else {
            Ok(())
        };

        crate::actions::GroupAction::leave(&mut self.context, scope);
        result
    }

    /// `timer: { period: N, children: [...] }` — the YAML spelling of
    /// `<timer>`. Children nest under `children:`, the same key
    /// `process_yaml_group` reads (real ROS 2's `launch_yaml` `Entity`
    /// reserves it for nested sub-entities).
    ///
    /// Unlike a group this pushes NO scope: a timer delays its children, it
    /// does not scope them.
    /// `log: {message: …}` — ROS 2's `LogInfo`, a no-op for the model. The
    /// message is performed as `LogInfo` performs it (#135).
    fn process_yaml_log(&mut self, map: &Mapping) -> Result<()> {
        let message = yaml_str(map, "message").ok_or_else(|| ParseError::MissingAttribute {
            element: "log".to_string(),
            attribute: "message".to_string(),
        })?;
        let subs = parse_substitutions(message)?;
        let message = resolve_substitutions(&subs, &self.context)
            .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
        log::info!("[launch] {message}");
        Ok(())
    }

    fn process_yaml_timer(&mut self, map: &Mapping, path: &Path) -> Result<()> {
        let period_str = yaml_str(map, "period").ok_or_else(|| ParseError::MissingAttribute {
            element: "timer".to_string(),
            attribute: "period".to_string(),
        })?;
        let period_subs = parse_substitutions(period_str)?;
        let period = resolve_substitutions(&period_subs, &self.context)
            .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
        let period = crate::actions::timer::parse_period_secs(&period)?;

        let mark = self.delay_mark();
        let result = if let Some(children) = map
            .get(Value::String("children".to_string()))
            .and_then(|v| v.as_sequence())
        {
            self.process_yaml_actions(children, path)
        } else {
            Ok(())
        };
        self.apply_start_delay(mark, period);
        result
    }

    /// Process a YAML node action. `lifecycle` is true for `lifecycle_node`,
    /// which is also the only form that reads `autostart`.
    fn process_yaml_node(&mut self, map: &Mapping, lifecycle: bool) -> Result<()> {
        let node = yaml_node_action(map, lifecycle)?;
        let record = CommandGenerator::generate_node_record(&node, &self.context)
            .map_err(ParseError::from)?;
        self.records.push(record);
        Ok(())
    }

    /// Process a YAML `autoware_node` (#0095): a `node` mapping plus `mode`,
    /// `target` and an `extra_arg` sequence.
    fn process_yaml_autoware_node(&mut self, map: &Mapping) -> Result<()> {
        validate_yaml_child_seq(map, "extra_arg", "extra_arg")?;
        let mut extra_args = Vec::new();
        if let Some(items) = map
            .get(Value::String("extra_arg".to_string()))
            .and_then(|v| v.as_sequence())
        {
            for item in items {
                let Some(m) = item.as_mapping() else { continue };
                let get = |key: &str| -> Result<Vec<crate::substitution::Substitution>> {
                    let v =
                        yaml_value_string(m, key).ok_or_else(|| ParseError::MissingAttribute {
                            element: "extra_arg".to_string(),
                            attribute: key.to_string(),
                        })?;
                    parse_substitutions(&v)
                };
                extra_args.push((get("name")?, get("value")?));
            }
        }
        let action = crate::actions::autoware_node::AutowareNodeAction {
            node: yaml_node_action(map, false)?,
            mode: yaml_value_string(map, "mode")
                .map(|s| parse_substitutions(&s))
                .transpose()?,
            target: yaml_str(map, "target")
                .map(parse_substitutions)
                .transpose()?,
            extra_args,
        };
        self.execute_autoware_node(&action)
    }
}

/// A YAML `node` mapping as `<node>`'s action. `lifecycle` is true for
/// `lifecycle_node`, which is also the only form that reads `autostart`.
fn yaml_node_action(map: &Mapping, lifecycle: bool) -> Result<NodeAction> {
    {
        validate_yaml_child_seq(map, "param", "param")?;
        validate_yaml_child_seq(map, "remap", "remap")?;
        validate_yaml_child_seq(map, "env", "env")?;

        let pkg_str = yaml_str(map, "pkg").ok_or_else(|| ParseError::MissingAttribute {
            element: "node".to_string(),
            attribute: "pkg".to_string(),
        })?;
        let exec_str = yaml_str(map, "exec").ok_or_else(|| ParseError::MissingAttribute {
            element: "node".to_string(),
            attribute: "exec".to_string(),
        })?;

        let package = parse_substitutions(pkg_str)?;
        let executable = parse_substitutions(exec_str)?;
        let name = yaml_str(map, "name").map(parse_substitutions).transpose()?;
        let namespace = yaml_str(map, "namespace")
            .map(parse_substitutions)
            .transpose()?;

        // Parse params.
        //
        // phase-54 / issue 0007 — build the ORDERED source list alongside the
        // legacy split. The split cannot express ROS's ordering (it forces
        // files-then-inline), so an inline `param` written BEFORE a `from:`
        // entry would otherwise still win. The XML frontend has built this
        // list since phase-54; this is the YAML counterpart, which was left
        // constructing an empty one.
        let mut parameters = Vec::new();
        let mut param_files = Vec::new();
        let mut param_sources: Vec<ParamSourceSpec> = Vec::new();
        if let Some(param_list) = map
            .get(Value::String("param".to_string()))
            .and_then(|v| v.as_sequence())
        {
            for param_item in param_list {
                if let Some(param_map) = param_item.as_mapping() {
                    if let Some(from_str) = yaml_str(param_map, "from") {
                        let subs = parse_substitutions(from_str)?;
                        param_files.push(subs.clone());
                        param_sources.push(ParamSourceSpec::File {
                            path: subs,
                            allow_substs: param_map
                                .get(Value::String("allow_substs".to_string()))
                                .and_then(yaml_scalar_str)
                                .and_then(crate::actions::node::parse_opt_bool),
                        });
                    } else if yaml_str(param_map, "name").is_some() {
                        for param in yaml_parameters(param_map)? {
                            parameters.push(param.clone());
                            param_sources.push(ParamSourceSpec::Inline(param));
                        }
                    }
                }
            }
        }

        // Parse remappings
        let mut remappings = Vec::new();
        if let Some(remap_list) = map
            .get(Value::String("remap".to_string()))
            .and_then(|v| v.as_sequence())
        {
            for remap_item in remap_list {
                if let Some(remap_map) = remap_item.as_mapping()
                    && let (Some(from_str), Some(to_str)) =
                        (yaml_str(remap_map, "from"), yaml_str(remap_map, "to"))
                {
                    remappings.push(Remapping {
                        from: parse_substitutions(from_str)?,
                        to: parse_substitutions(to_str)?,
                    });
                }
            }
        }

        let args = yaml_str(map, "args").map(parse_substitutions).transpose()?;
        let ros_args = yaml_str(map, "ros_args")
            .map(parse_substitutions)
            .transpose()?;
        let output = yaml_value_string(map, "output")
            .map(|s| parse_substitutions(&s))
            .transpose()?;
        let respawn = yaml_str(map, "respawn")
            .map(parse_substitutions)
            .transpose()?;
        let respawn_delay = yaml_str(map, "respawn_delay")
            .map(parse_substitutions)
            .transpose()?;
        // A native YAML bool (`autostart: true`) is what `launch_yaml` reads
        // directly; a string is a substitution resolved like XML's.
        let autostart = if lifecycle {
            yaml_value_string(map, "autostart")
                .map(|s| parse_substitutions(&s))
                .transpose()?
        } else {
            None
        };

        let node = NodeAction {
            package,
            executable,
            name,
            namespace,
            parameters,
            param_files,
            param_sources,
            remappings,
            environment: yaml_environment(map)?,
            args,
            ros_args,
            output,
            respawn,
            respawn_delay,
            on_exit_shutdown: crate::actions::node::parse_on_exit_value(
                yaml_str(map, "on_exit"),
                "node",
            )?,
            lifecycle,
            autostart,
            launch_prefix: yaml_str(map, "launch-prefix")
                .map(parse_substitutions)
                .transpose()?,
            cwd: yaml_str(map, "cwd").map(parse_substitutions).transpose()?,
            stop: yaml_stop(map)?,
        };
        Ok(node)
    }
}

impl LaunchTraverser {
    /// Process a YAML let action
    fn process_yaml_let(&mut self, map: &Mapping) -> Result<()> {
        let name = yaml_str(map, "name").ok_or_else(|| ParseError::MissingAttribute {
            element: "let".to_string(),
            attribute: "name".to_string(),
        })?;
        let value =
            yaml_value_string(map, "value").ok_or_else(|| ParseError::MissingAttribute {
                element: "let".to_string(),
                attribute: "value".to_string(),
            })?;

        let subs = parse_substitutions(&value)?;
        let resolved_value = resolve_substitutions(&subs, &self.context)
            .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;

        log::debug!("YAML setting {} = {} in context", name, resolved_value);
        self.context
            .assign_configuration(name.to_string(), resolved_value, "let", None);
        Ok(())
    }

    /// Process a YAML set_env action
    fn process_yaml_set_env(&mut self, map: &Mapping) -> Result<()> {
        let name = yaml_str(map, "name").ok_or_else(|| ParseError::MissingAttribute {
            element: "set_env".to_string(),
            attribute: "name".to_string(),
        })?;
        let value_str =
            yaml_value_string(map, "value").ok_or_else(|| ParseError::MissingAttribute {
                element: "set_env".to_string(),
                attribute: "value".to_string(),
            })?;

        let subs = parse_substitutions(&value_str)?;
        let value = resolve_substitutions(&subs, &self.context)
            .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
        self.context
            .set_environment_variable(name.to_string(), value);
        Ok(())
    }

    /// Process a YAML unset_env action
    fn process_yaml_unset_env(&mut self, map: &Mapping) -> Result<()> {
        let name = yaml_str(map, "name").ok_or_else(|| ParseError::MissingAttribute {
            element: "unset_env".to_string(),
            attribute: "name".to_string(),
        })?;
        self.context.unset_environment_variable(name);
        Ok(())
    }

    /// Process a YAML push-ros-namespace action
    fn process_yaml_push_namespace(&mut self, map: &Mapping) -> Result<()> {
        let ns_str = yaml_str(map, "namespace")
            .or_else(|| yaml_str(map, "ns"))
            .ok_or_else(|| ParseError::MissingAttribute {
                element: "push-ros-namespace".to_string(),
                attribute: "namespace or ns".to_string(),
            })?;

        let ns_subs = parse_substitutions(ns_str)?;
        let namespace = resolve_substitutions(&ns_subs, &self.context)
            .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
        self.context.push_namespace(namespace);
        Ok(())
    }

    /// Process a YAML set_parameter action
    fn process_yaml_set_parameter(&mut self, map: &Mapping) -> Result<()> {
        let name = yaml_str(map, "name").ok_or_else(|| ParseError::MissingAttribute {
            element: "set_parameter".to_string(),
            attribute: "name".to_string(),
        })?;
        let value_str =
            yaml_value_string(map, "value").ok_or_else(|| ParseError::MissingAttribute {
                element: "set_parameter".to_string(),
                attribute: "value".to_string(),
            })?;

        let subs = parse_substitutions(&value_str)?;
        let value = resolve_substitutions(&subs, &self.context)
            .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
        self.context.set_global_parameter(name.to_string(), value);
        Ok(())
    }

    /// Process a YAML set_remap action
    fn process_yaml_set_remap(&mut self, map: &Mapping) -> Result<()> {
        let from_str = yaml_str(map, "from").ok_or_else(|| ParseError::MissingAttribute {
            element: "set_remap".to_string(),
            attribute: "from".to_string(),
        })?;
        let to_str = yaml_str(map, "to").ok_or_else(|| ParseError::MissingAttribute {
            element: "set_remap".to_string(),
            attribute: "to".to_string(),
        })?;

        let from_subs = parse_substitutions(from_str)?;
        let from = resolve_substitutions(&from_subs, &self.context)
            .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
        let to_subs = parse_substitutions(to_str)?;
        let to = resolve_substitutions(&to_subs, &self.context)
            .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
        self.context.add_remapping(from, to);
        Ok(())
    }

    /// Process a YAML executable action
    fn process_yaml_executable(&mut self, map: &Mapping) -> Result<()> {
        validate_yaml_child_seq(map, "env", "env")?;
        validate_yaml_child_seq(map, "arg", "executable-arg")?;

        let cmd_str = yaml_str(map, "cmd").ok_or_else(|| ParseError::MissingAttribute {
            element: "executable".to_string(),
            attribute: "cmd".to_string(),
        })?;
        let cmd = parse_substitutions(cmd_str)?;
        let cwd = yaml_str(map, "cwd").map(parse_substitutions).transpose()?;
        let name = yaml_str(map, "name").map(parse_substitutions).transpose()?;
        // `shell: true` is a native YAML bool, which `yaml_str` does not read.
        let shell =
            yaml_value_string(map, "shell").is_some_and(|s| s.trim().eq_ignore_ascii_case("true"));
        let output = yaml_value_string(map, "output")
            .map(|s| parse_substitutions(&s))
            .transpose()?;

        // Parse env children
        let mut environment = Vec::new();
        if let Some(env_list) = map
            .get(Value::String("env".to_string()))
            .and_then(|v| v.as_sequence())
        {
            for env_item in env_list {
                if let Some(env_map) = env_item.as_mapping()
                    && let (Some(n), Some(v)) =
                        (yaml_str(env_map, "name"), yaml_str(env_map, "value"))
                {
                    environment.push((n.to_string(), v.to_string()));
                }
            }
        }

        // Parse arg children
        let mut arguments = Vec::new();
        if let Some(arg_list) = map
            .get(Value::String("arg".to_string()))
            .and_then(|v| v.as_sequence())
        {
            for arg_item in arg_list {
                if let Some(arg_map) = arg_item.as_mapping()
                    && let Some(val) = yaml_str(arg_map, "value")
                {
                    arguments.push(parse_substitutions(val)?);
                }
            }
        }

        let exec = ExecutableAction {
            cmd,
            cwd,
            name,
            shell,
            output,
            environment,
            arguments,
            on_exit_shutdown: crate::actions::node::parse_on_exit_value(
                yaml_str(map, "on_exit"),
                "executable",
            )?,
            respawn: yaml_str(map, "respawn")
                .map(parse_substitutions)
                .transpose()?,
            respawn_delay: yaml_str(map, "respawn_delay")
                .map(parse_substitutions)
                .transpose()?,
            launch_prefix: yaml_str(map, "launch-prefix")
                .map(parse_substitutions)
                .transpose()?,
            stop: yaml_stop(map)?,
        };

        let record = CommandGenerator::generate_executable_record(&exec, &self.context)
            .map_err(|e| ParseError::IoError(std::io::Error::other(e.to_string())))?;
        self.records.push(record);
        Ok(())
    }

    /// Process a YAML node_container action
    fn process_yaml_node_container(&mut self, map: &Mapping) -> Result<()> {
        let name_str = yaml_str(map, "name").ok_or_else(|| ParseError::MissingAttribute {
            element: "node_container".to_string(),
            attribute: "name".to_string(),
        })?;
        let name = parse_substitutions(name_str)?;

        let package = if let Some(pkg_str) = yaml_str(map, "pkg") {
            parse_substitutions(pkg_str)?
        } else {
            vec![Substitution::Text(DEFAULT_CONTAINER_PACKAGE.to_string())]
        };

        let executable = if let Some(exec_str) = yaml_str(map, "exec") {
            parse_substitutions(exec_str)?
        } else {
            vec![Substitution::Text(DEFAULT_CONTAINER_EXECUTABLE.to_string())]
        };

        let namespace = yaml_str(map, "namespace")
            .map(parse_substitutions)
            .transpose()?;
        let args = yaml_str(map, "args").map(parse_substitutions).transpose()?;
        let ros_args = yaml_str(map, "ros_args")
            .map(parse_substitutions)
            .transpose()?;

        let respawn = yaml_str(map, "respawn")
            .map(parse_substitutions)
            .transpose()?;
        let respawn_delay = yaml_str(map, "respawn_delay")
            .map(parse_substitutions)
            .transpose()?;

        // Parse composable_node children
        let composable_nodes = parse_yaml_composable_nodes(map, "composable_node", &self.context)?;

        // A container is a node: its own params, remaps and env.
        let mut parameters = Vec::new();
        let mut param_files = Vec::new();
        if let Some(param_list) = map
            .get(Value::String("param".to_string()))
            .and_then(|v| v.as_sequence())
        {
            for item in param_list {
                if let Some(param_map) = item.as_mapping() {
                    if let Some(from) = yaml_str(param_map, "from") {
                        param_files.push((
                            parse_substitutions(from)?,
                            param_map
                                .get(Value::String("allow_substs".to_string()))
                                .and_then(yaml_scalar_str)
                                .and_then(crate::actions::node::parse_opt_bool),
                        ));
                    } else if yaml_str(param_map, "name").is_some() {
                        parameters.extend(yaml_parameters(param_map)?);
                    }
                }
            }
        }
        let mut remappings = Vec::new();
        if let Some(remap_list) = map
            .get(Value::String("remap".to_string()))
            .and_then(|v| v.as_sequence())
        {
            for item in remap_list {
                if let Some(m) = item.as_mapping()
                    && let (Some(from), Some(to)) = (yaml_str(m, "from"), yaml_str(m, "to"))
                {
                    remappings.push(Remapping {
                        from: parse_substitutions(from)?,
                        to: parse_substitutions(to)?,
                    });
                }
            }
        }

        let container = ContainerAction {
            name,
            namespace,
            package,
            executable,
            args,
            ros_args,
            respawn,
            respawn_delay,
            on_exit_shutdown: crate::actions::node::parse_on_exit_value(
                yaml_str(map, "on_exit"),
                "node_container",
            )?,
            composable_nodes,
            parameters,
            param_files,
            remappings,
            environment: yaml_environment(map)?,
            launch_prefix: yaml_str(map, "launch-prefix")
                .map(parse_substitutions)
                .transpose()?,
            cwd: yaml_str(map, "cwd").map(parse_substitutions).transpose()?,
            output: yaml_str(map, "output")
                .map(parse_substitutions)
                .transpose()?,
            stop: yaml_stop(map)?,
        };

        self.containers
            .push(container.to_container_record(&self.context)?);
        let load_node_records = container.to_load_node_records(&self.context)?;
        self.load_nodes.extend(load_node_records);
        Ok(())
    }

    /// Process a YAML load_composable_node action
    fn process_yaml_load_composable_node(&mut self, map: &Mapping) -> Result<()> {
        let target_str = yaml_str(map, "target").ok_or_else(|| ParseError::MissingAttribute {
            element: "load_composable_node".to_string(),
            attribute: "target".to_string(),
        })?;
        let target = parse_substitutions(target_str)?;

        let composable_nodes = parse_yaml_composable_nodes(map, "composable_node", &self.context)?;

        let action = LoadComposableNodeAction {
            target,
            composable_nodes,
        };

        for capture in action.to_captures(&self.context)? {
            self.context.capture_load_node(capture);
        }
        Ok(())
    }
}

/// Validate every mapping in a nested child sequence against `element`'s spec.
///
/// YAML nests children as a sequence of mappings under a key
/// (`node: { param: [{name: p, value: 1}] }`) where XML makes them separate
/// elements. The XML frontend validates those in each action's
/// `for child in entity.children()` loop; this is the YAML counterpart.
/// Without it, validation stopped at the action mapping and nested keys were
/// unchecked — issue 0010.
///
/// `element` is the SPEC name, which is not always the YAML key: an `arg`
/// under `include` is spec `include-arg`, and under `executable` it is
/// `executable-arg`, because ROS 2 treats those as disjoint entities.
///
/// Non-mapping items are left alone; the readers below already skip them,
/// and rejecting them is the separate malformed-body question.
fn validate_yaml_child_seq(map: &Mapping, key: &str, element: &str) -> Result<()> {
    let Some(seq) = map
        .get(Value::String(key.to_string()))
        .and_then(|v| v.as_sequence())
    else {
        return Ok(());
    };
    for item in seq {
        if let Some(item_map) = item.as_mapping() {
            let pairs: Vec<(&str, Option<&str>)> = item_map
                .iter()
                .filter_map(|(k, v)| k.as_str().map(|k| (k, yaml_scalar_str(v))))
                .collect();
            let keys: Vec<&str> = pairs.iter().map(|(k, _)| *k).collect();
            let values: Vec<Option<&str>> = pairs.iter().map(|(_, v)| *v).collect();
            crate::xml::attr_spec::validate_yaml_pairs(element, &keys, &values)?;
        }
    }
    Ok(())
}

/// A YAML scalar as the string the XML frontend would have seen.
///
/// YAML types what XML leaves as text, so `allow_substs: true` arrives as a
/// `Bool` while `allow_substs="true"` arrives as a string. Both mean the same
/// thing to the attribute checker, and folding them here is what keeps the
/// two frontends' diagnostics identical (issue #8). Non-scalars have no XML
/// equivalent and yield `None`.
fn yaml_scalar_str(v: &Value) -> Option<&str> {
    match v {
        Value::String(s) => Some(s),
        Value::Bool(true) => Some("true"),
        Value::Bool(false) => Some("false"),
        _ => None,
    }
}

/// Human-readable YAML kind, for the malformed-action-body error.
fn yaml_kind_name(v: &Value) -> &'static str {
    match v {
        Value::Null => "null",
        Value::Bool(_) => "a boolean",
        Value::Number(_) => "a number",
        Value::String(_) => "a string",
        Value::Sequence(_) => "a sequence",
        Value::Mapping(_) => "a mapping",
        Value::Tagged(_) => "a tagged value",
    }
}

/// Parse composable_node children from a YAML mapping
fn parse_yaml_composable_nodes(
    map: &Mapping,
    key: &str,
    context: &LaunchContext,
) -> Result<Vec<ComposableNodeAction>> {
    validate_yaml_child_seq(map, key, "composable_node")?;
    let mut nodes = Vec::new();
    if let Some(node_list) = map
        .get(Value::String(key.to_string()))
        .and_then(|v| v.as_sequence())
    {
        for node_item in node_list {
            if let Some(node_map) = node_item.as_mapping() {
                nodes.push(parse_yaml_composable_node(node_map, context)?);
            }
        }
    }
    Ok(nodes)
}

/// Parse a single composable_node from a YAML mapping
fn parse_yaml_composable_node(
    map: &Mapping,
    context: &LaunchContext,
) -> Result<ComposableNodeAction> {
    validate_yaml_child_seq(map, "param", "param")?;
    validate_yaml_child_seq(map, "remap", "remap")?;
    validate_yaml_child_seq(map, "extra_arg", "extra_arg")?;

    let pkg_str = yaml_str(map, "pkg").ok_or_else(|| ParseError::MissingAttribute {
        element: "composable_node".to_string(),
        attribute: "pkg".to_string(),
    })?;
    let plugin_str = yaml_str(map, "plugin").ok_or_else(|| ParseError::MissingAttribute {
        element: "composable_node".to_string(),
        attribute: "plugin".to_string(),
    })?;
    let name_str = yaml_str(map, "name").ok_or_else(|| ParseError::MissingAttribute {
        element: "composable_node".to_string(),
        attribute: "name".to_string(),
    })?;

    let package = parse_substitutions(pkg_str)?;
    let plugin = parse_substitutions(plugin_str)?;
    let name = parse_substitutions(name_str)?;
    let namespace = yaml_str(map, "namespace")
        .map(parse_substitutions)
        .transpose()?;

    // Parse params (resolved eagerly like XML)
    let mut parameters = Vec::new();
    if let Some(param_list) = map
        .get(Value::String("param".to_string()))
        .and_then(|v| v.as_sequence())
    {
        for param_item in param_list {
            let Some(param_map) = param_item.as_mapping() else {
                continue;
            };
            if let Some(from) = yaml_str(param_map, "from") {
                // A parameter file, read into the LoadNode request in its
                // place among the inline entries, as `<composable_node><param
                // from=…/>` and stock's YAML frontend do (GitHub #29). It
                // was skipped, so the request carried none of its values.
                let from_resolved = resolve_substitutions(&parse_substitutions(from)?, context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                let label = || {
                    resolve_substitutions(&name, context).unwrap_or_else(|_| name_str.to_string())
                };
                let fqn =
                    crate::actions::container::composable_fqn(&name, namespace.as_ref(), context)
                        .unwrap_or_else(|_| label());
                let allow_substs = param_map
                    .get(Value::String("allow_substs".to_string()))
                    .and_then(yaml_scalar_str)
                    .and_then(crate::actions::node::parse_opt_bool);
                parameters.extend(crate::actions::container::composable_param_file(
                    &from_resolved,
                    context,
                    &fqn,
                    allow_substs,
                    label,
                )?);
            } else if yaml_str(param_map, "name").is_some() {
                for p in yaml_parameters(param_map)? {
                    parameters.push(
                        p.evaluate(context)
                            .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?,
                    );
                }
            }
        }
    }

    // Parse remappings (resolved eagerly like XML)
    let mut remappings = Vec::new();
    if let Some(remap_list) = map
        .get(Value::String("remap".to_string()))
        .and_then(|v| v.as_sequence())
    {
        for remap_item in remap_list {
            if let Some(remap_map) = remap_item.as_mapping()
                && let (Some(from_str), Some(to_str)) =
                    (yaml_str(remap_map, "from"), yaml_str(remap_map, "to"))
            {
                let from_subs = parse_substitutions(from_str)?;
                let to_subs = parse_substitutions(to_str)?;
                let from_resolved = resolve_substitutions(&from_subs, context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                let to_resolved = resolve_substitutions(&to_subs, context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                remappings.push((from_resolved, to_resolved));
            }
        }
    }

    // Issue #0022 — the YAML frontend dropped these exactly as the XML one
    // did, and the Python parser has always carried them
    // (`visitor/load_composable_nodes.py`), so this was a cross-parser
    // divergence as well as a silent loss.
    let mut extra_args = HashMap::new();
    if let Some(items) = map
        .get(Value::String("extra_arg".to_string()))
        .and_then(|v| v.as_sequence())
    {
        for item in items {
            if let Some(item_map) = item.as_mapping()
                && let (Some(name_str), Some(value_str)) = (
                    yaml_str(item_map, "name"),
                    yaml_value_string(item_map, "value"),
                )
            {
                let name_subs = parse_substitutions(name_str)?;
                let value_subs = parse_substitutions(&value_str)?;
                let name_resolved = resolve_substitutions(&name_subs, context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                let value_resolved = resolve_substitutions(&value_subs, context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                extra_args.insert(name_resolved, value_resolved);
            }
        }
    }

    Ok(ComposableNodeAction {
        package,
        plugin,
        name,
        namespace,
        parameters,
        remappings,
        extra_args,
        // YAML gives no line (#220).
        line: None,
    })
}

/// Extract a string value from a YAML mapping by key
/// `sigterm_timeout` / `sigkill_timeout` (#0084). A native number reads
/// as its text, as launch's frontend gives it.
fn yaml_stop(map: &Mapping) -> Result<crate::actions::process::StopTimeouts> {
    let get = |key: &str| -> Result<Option<Vec<crate::substitution::Substitution>>> {
        yaml_value_string(map, key)
            .map(|s| parse_substitutions(&s))
            .transpose()
    };
    Ok(crate::actions::process::StopTimeouts {
        sigterm: get("sigterm_timeout")?,
        sigkill: get("sigkill_timeout")?,
    })
}

fn yaml_str<'a>(map: &'a Mapping, key: &str) -> Option<&'a str> {
    map.get(Value::String(key.to_string()))
        .and_then(|v| v.as_str())
}

/// Extract a value from a YAML mapping and convert to String (handles bool, number, string)
fn yaml_value_string(map: &Mapping, key: &str) -> Option<String> {
    map.get(Value::String(key.to_string()))
        .and_then(value_to_string)
}

/// A YAML `param:` entry as `launch_ros` reads it: a native value keeps its
/// YAML type, a string is substituted and then read with YAML 1.1 rules, a
/// sequence is a list parameter, and `param:` children are nested
/// `outer.inner` parameters.
fn yaml_parameters(param_map: &Mapping) -> Result<Vec<Parameter>> {
    let name = yaml_str(param_map, "name").unwrap_or_default().to_string();
    let value_type = yaml_str(param_map, "type").map(str::to_string);
    let native = |v: &Value| -> Result<Vec<Substitution>> {
        match v {
            Value::String(s) => parse_substitutions(s),
            Value::Bool(b) => Ok(vec![Substitution::Text(
                if *b { "True" } else { "False" }.to_string(),
            )]),
            Value::Number(n) => Ok(vec![Substitution::Text(match n.as_i64() {
                Some(i) => i.to_string(),
                None => crate::param_value::render_float(n.as_f64().unwrap_or_default()),
            })]),
            other => Err(ParseError::InvalidSubstitution(format!(
                "parameter '{name}': unsupported value {other:?}"
            ))),
        }
    };
    if let Some(nested) = param_map
        .get(Value::String("param".to_string()))
        .and_then(|v| v.as_sequence())
    {
        let mut out = Vec::new();
        for child in nested {
            if let Some(child) = child.as_mapping() {
                for mut p in yaml_parameters(child)? {
                    p.name = format!("{name}.{}", p.name);
                    out.push(p);
                }
            }
        }
        return Ok(out);
    }
    match param_map.get(Value::String("value".to_string())) {
        Some(Value::Sequence(items)) => {
            let list = items.iter().map(&native).collect::<Result<Vec<_>>>()?;
            Ok(vec![Parameter {
                written: None,
                name,
                value: Vec::new(),
                value_type,
                list: Some(list),
            }])
        }
        Some(v) => Ok(vec![Parameter {
            written: None,
            value: native(v)?,
            name,
            value_type,
            list: None,
        }]),
        None => Err(ParseError::MissingAttribute {
            element: "param".to_string(),
            attribute: "value".to_string(),
        }),
    }
}

/// A YAML node's `env:` list, as `additional_env`.
fn yaml_environment(map: &Mapping) -> Result<Vec<(String, String)>> {
    let mut out = Vec::new();
    if let Some(items) = map
        .get(Value::String("env".to_string()))
        .and_then(|v| v.as_sequence())
    {
        for item in items {
            if let Some(m) = item.as_mapping()
                && let (Some(name), Some(value)) =
                    (yaml_str(m, "name"), yaml_value_string(m, "value"))
            {
                out.push((name.to_string(), value));
            }
        }
    }
    Ok(out)
}

/// Convert a YAML value to its string representation
fn value_to_string(value: &Value) -> Option<String> {
    match value {
        Value::String(s) => Some(s.clone()),
        Value::Bool(b) => Some(b.to_string()),
        Value::Number(n) => Some(n.to_string()),
        Value::Null => None,
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_yaml_str_extracts_string() {
        let mut map = Mapping::new();
        map.insert(
            Value::String("name".to_string()),
            Value::String("my_arg".to_string()),
        );
        assert_eq!(yaml_str(&map, "name"), Some("my_arg"));
        assert_eq!(yaml_str(&map, "missing"), None);
    }

    #[test]
    fn test_yaml_value_string_handles_types() {
        let mut map = Mapping::new();
        map.insert(
            Value::String("str_val".to_string()),
            Value::String("hello".to_string()),
        );
        map.insert(Value::String("bool_val".to_string()), Value::Bool(true));
        map.insert(
            Value::String("int_val".to_string()),
            Value::Number(serde_yaml_ng::Number::from(42)),
        );

        assert_eq!(
            yaml_value_string(&map, "str_val"),
            Some("hello".to_string())
        );
        assert_eq!(
            yaml_value_string(&map, "bool_val"),
            Some("true".to_string())
        );
        assert_eq!(yaml_value_string(&map, "int_val"), Some("42".to_string()));
        assert_eq!(yaml_value_string(&map, "missing"), None);
    }

    #[test]
    fn test_value_to_string_null() {
        assert_eq!(value_to_string(&Value::Null), None);
    }

    #[test]
    fn test_value_to_string_sequence() {
        let seq = Value::Sequence(vec![Value::String("a".to_string())]);
        assert_eq!(value_to_string(&seq), None);
    }

    /// Issue #8: the attribute checker decides whether a warning is warranted
    /// by reading the value, and it was written against XML, where every
    /// value is text. YAML types them, so `allow_substs: true` is a `Bool`
    /// and would arrive as "no value in hand" — which is treated
    /// conservatively, i.e. it would warn, and the two frontends would
    /// disagree about the same launch file.
    #[test]
    fn a_yaml_bool_reads_as_the_text_the_xml_frontend_would_see() {
        assert_eq!(yaml_scalar_str(&Value::Bool(true)), Some("true"));
        assert_eq!(yaml_scalar_str(&Value::Bool(false)), Some("false"));
        assert_eq!(
            yaml_scalar_str(&Value::String("true".to_string())),
            Some("true")
        );
        // No XML equivalent: report nothing rather than invent a spelling.
        assert_eq!(yaml_scalar_str(&Value::Sequence(vec![])), None);
        assert_eq!(yaml_scalar_str(&Value::Null), None);
    }
}
