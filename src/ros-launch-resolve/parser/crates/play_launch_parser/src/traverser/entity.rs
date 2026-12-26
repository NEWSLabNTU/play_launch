use super::super::LaunchTraverser;
use crate::{
    actions::{
        ArgAction, ContainerAction, DeclareArgumentAction, ExecutableAction, GroupAction,
        IncludeAction, LetAction, LoadComposableNodeAction, NodeAction, SetEnvAction,
        SetParameterAction, SetRemapAction, TimerAction, UnsetEnvAction, timer::parse_period_secs,
    },
    condition::should_process_entity,
    error::{ParseError, Result},
    record::CommandGenerator,
    substitution::{ArgumentMetadata, parse_substitutions, resolve_substitutions},
    xml::{Entity, XmlEntity},
};
use std::collections::HashMap;

impl LaunchTraverser {
    pub(crate) fn traverse_entity(&mut self, entity: &XmlEntity) -> Result<()> {
        if !self.context.collecting_missing_packages() {
            return self.traverse_entity_inner(entity);
        }
        // Collect mode (#386): a missing package recorded while this element
        // ran, in this file, with no line yet, was located by this element.
        // The innermost element returns first, so it claims its own.
        let mark = self.context.unresolved_packages_len();
        let result = self.traverse_entity_inner(entity);
        let file = self.context.current_file().map(|p| p.display().to_string());
        let line = u32::try_from(entity.line_number()).ok();
        self.context.with_unresolved_packages(|refs| {
            for r in refs.iter_mut().skip(mark) {
                if r.line.is_none() && r.file == file {
                    r.line = line;
                }
            }
        });
        result
    }

    fn traverse_entity_inner(&mut self, entity: &XmlEntity) -> Result<()> {
        // Reject attributes ROS 2 would reject; warn on ROS 2 attributes we
        // do not implement. Runs BEFORE the condition check because ROS 2
        // validates regardless of if/unless — it evaluates conditions at
        // launch time, after parsing. `<launch>` and undispatched elements
        // have no spec and are skipped (see `xml::attr_spec::spec_for`).
        crate::xml::attr_spec::validate_attrs(entity)?;

        // Check if entity should be processed based on if/unless conditions
        if !should_process_entity(entity, &self.context)? {
            log::debug!("Skipping {} due to condition", entity.type_name());
            return Ok(());
        }

        match entity.type_name() {
            "launch" => {
                for child in entity.children() {
                    self.traverse_entity(&child)?;
                }
            }
            "arg" => {
                let arg = ArgAction::from_entity(entity)?;
                arg.apply(&mut self.context, &HashMap::new())?;
            }
            "declare_argument" => {
                let declare_arg = DeclareArgumentAction::from_entity(entity)?;

                // Resolve default value if present
                let default = if let Some(default_subs) = &declare_arg.default {
                    Some(
                        resolve_substitutions(default_subs, &self.context)
                            .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?,
                    )
                } else {
                    None
                };

                log::debug!(
                    "[RUST] Declaring argument: {} = {:?}",
                    declare_arg.name,
                    default
                );

                // Store metadata
                let metadata = ArgumentMetadata {
                    name: declare_arg.name.clone(),
                    default,
                    description: declare_arg.description.clone(),
                    choices: declare_arg.choices.clone(),
                };
                self.context.declare_argument(metadata);

                // If a default value is provided and the argument is not yet set, apply it
                if let Some(default_val) = &declare_arg.default
                    && self.context.get_configuration(&declare_arg.name).is_none()
                {
                    let resolved_default = resolve_substitutions(default_val, &self.context)
                        .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                    log::debug!(
                        "[RUST] Setting default value for {}: {}",
                        declare_arg.name,
                        resolved_default
                    );
                    self.context.assign_configuration(
                        declare_arg.name,
                        resolved_default,
                        "arg",
                        Some(entity.line_number()),
                    );
                }
            }
            // `<lifecycle_node>` is `<node>` plus the lifecycle marker and
            // Jazzy's `autostart` (phase 86); `NodeAction::from_entity` reads
            // both off the element name.
            "node" | "lifecycle_node" => {
                // XML nodes use CommandGenerator for complete parameter file loading
                let node = NodeAction::from_entity(entity)?;
                let mut record = CommandGenerator::generate_node_record(&node, &self.context)
                    .map_err(ParseError::from)?;
                record.scope = Some(self.current_scope_id);
                record.source_line = u32::try_from(entity.line_number()).ok();
                self.records.push(record);
            }
            // Autoware 2.1.0's `<autoware_node>` (#0095): a component or a
            // process, decided when it executes.
            "autoware_node" => {
                let action =
                    crate::actions::autoware_node::AutowareNodeAction::from_entity(entity)?;
                self.execute_autoware_node(&action)?;
            }
            "executable" => {
                // Executables don't use NodeCapture - they generate NodeRecord directly
                let exec = ExecutableAction::from_entity(entity)?;
                let mut record = CommandGenerator::generate_executable_record(&exec, &self.context)
                    .map_err(|e| ParseError::IoError(std::io::Error::other(e.to_string())))?;
                record.scope = Some(self.current_scope_id);
                record.source_line = u32::try_from(entity.line_number()).ok();
                self.records.push(record);
            }
            "include" => {
                let include = IncludeAction::from_entity(entity)?;
                self.process_include(&include)?;
            }
            "group" => {
                let group = GroupAction::from_entity(entity)?;

                // Only save/restore scope when scoped=true (default).
                // When scoped=false, namespace/env changes leak to siblings.
                //
                // A scoped group is also what scopes LAUNCH CONFIGURATIONS:
                // `GroupAction` wraps its body in `PushLaunchConfigurations`/
                // `PushEnvironment` ... `Pop*`. An `<include>` does not, so a
                // group is the only thing keeping an included file's `<arg>`s
                // and `<let>`s from reaching the includer's later siblings.
                // `forwarding="false"` resets the configurations and the
                // environment inside that push, keeping only `<keep>`.
                let scope = group.enter(&mut self.context)?;

                // `<group ns="…">`: push the group's namespace onto the stack
                // for its body — the launch-XML sugar for a leading
                // <push-ros-namespace>. Must precede child traversal so nodes
                // inherit it via `current_namespace()` (this is what makes node
                // FQNs correct). `save_scope`/`restore_scope` (scoped groups)
                // pops it; an unscoped group intentionally leaks it to siblings.
                if let Some(ref ns_subs) = group.namespace
                    && let Ok(namespace) = resolve_substitutions(ns_subs, &self.context)
                {
                    self.context.push_namespace(namespace);
                }

                // Push a group scope for scoped groups so the launch tree
                // reflects the group nesting structure.
                //
                // A group scope's `ns` INHERITS its parent scope's `ns` — it is
                // NOT the accumulated `current_namespace()`. Namespace is a
                // sequential per-member property (`<push-ros-namespace>` can
                // appear zero-or-many times anywhere in a group), so it cannot
                // be faithfully summarized on a scope; the correct per-node
                // namespace lives on each node (`node.namespace`, whence FQNs).
                // Inheriting the parent's ns keeps a node's scope-ns equal to
                // the ns of its enclosing FILE scope — matching the Python
                // parser, which only creates scopes for `<include>` (scope ns =
                // ros_namespace at include time) and never for `<group>`. A
                // full detangle of namespace from the scope tree is Phase 48.
                let prev_scope_id = self.current_scope_id;
                if group.scoped {
                    let group_ns = self
                        .scope_table
                        .get(self.current_scope_id)
                        .map(|s| s.ns.clone())
                        .unwrap_or_default();
                    let group_scope_id = self
                        .scope_table
                        .push_group(group_ns, Some(self.current_scope_id));
                    self.current_scope_id = group_scope_id;
                }

                // Traverse children
                // `<keep>` is part of the group, not an action in it.
                let result = entity
                    .children()
                    .filter(|child| child.type_name() != "keep")
                    .try_for_each(|child| self.traverse_entity(&child));

                GroupAction::leave(&mut self.context, scope);
                self.current_scope_id = prev_scope_id;
                result?;
            }
            "let" => {
                let let_action = LetAction::from_entity(entity)?;
                // `SetLaunchConfiguration`: the value is performed now and the
                // RESULT stored. An unresolvable value is an error, as in
                // `launch` — it used to fall back to the raw text.
                let value_subs = parse_substitutions(&let_action.value)?;
                let resolved_value = resolve_substitutions(&value_subs, &self.context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                log::debug!(
                    "Setting {} = {} in context",
                    let_action.name,
                    resolved_value
                );
                self.context.assign_configuration(
                    let_action.name,
                    resolved_value,
                    "let",
                    Some(entity.line_number()),
                );
            }
            "set_env" | "set-env" => {
                let set_env = SetEnvAction::from_entity(entity)?;
                let value = resolve_substitutions(&set_env.value, &self.context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                self.context.set_environment_variable(set_env.name, value);
            }
            "unset_env" | "unset-env" => {
                let unset_env = UnsetEnvAction::from_entity(entity)?;
                self.context.unset_environment_variable(&unset_env.name);
            }
            "set_parameter" => {
                let set_param = SetParameterAction::from_entity(entity)?;
                let value = resolve_substitutions(&set_param.value, &self.context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                self.context.set_global_parameter(set_param.name, value);
            }
            "set_remap" | "set-remap" => {
                let set_remap = SetRemapAction::from_entity(entity)?;
                let from = resolve_substitutions(&set_remap.from, &self.context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                let to = resolve_substitutions(&set_remap.to, &self.context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                self.context.add_remapping(from, to);
            }
            "push-ros-namespace" | "push_ros_namespace" => {
                // Try "namespace" attribute first (Autoware/ROS 2 standard),
                // then fall back to "ns" for backwards compatibility
                let ns_str = entity
                    .required_attr_str("namespace")
                    .ok()
                    .flatten()
                    .or_else(|| entity.required_attr_str("ns").ok().flatten())
                    .ok_or_else(|| ParseError::MissingAttribute {
                        element: "push-ros-namespace".to_string(),
                        attribute: "namespace or ns".to_string(),
                    })?;

                let ns_subs = parse_substitutions(&ns_str)?;
                let namespace = resolve_substitutions(&ns_subs, &self.context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;

                self.context.push_namespace(namespace);
            }
            "pop-ros-namespace" | "pop_ros_namespace" => {
                self.context.pop_namespace();
            }
            "node_container" | "node-container" => {
                // Parse container and its composable nodes
                let container_action = ContainerAction::from_entity(entity, &self.context)?;

                // Add container record
                let mut container_rec = container_action.to_container_record(&self.context)?;
                container_rec.scope = Some(self.current_scope_id);
                container_rec.source_line = u32::try_from(entity.line_number()).ok();
                self.containers.push(container_rec);

                // Add load_node records for each composable node
                let mut load_node_records = container_action.to_load_node_records(&self.context)?;
                for rec in &mut load_node_records {
                    rec.scope = Some(self.current_scope_id);
                }
                self.load_nodes.extend(load_node_records);

                log::debug!(
                    "Parsed container with {} composable nodes",
                    container_action.composable_nodes.len()
                );
            }
            "composable_node" | "composable-node" => {
                // Composable nodes are loaded into containers
                // Standalone composable nodes should be inside a node_container
                log::debug!("Skipping standalone composable_node (should be in node_container)");
            }
            "load_composable_node" | "load-composable-node" => {
                // Parse load_composable_node action and convert to captures
                let action = LoadComposableNodeAction::from_entity(entity, &self.context)?;
                let captures = action.to_captures(&self.context)?;

                log::debug!(
                    "Loaded {} composable node(s) into container via load_composable_node",
                    captures.len()
                );

                // Add to context captures
                for capture in captures {
                    self.context.capture_load_node(capture);
                }
            }
            "timer" => {
                // `<timer period="N">` — ROS 2's `TimerAction`. Its children
                // are ordinary actions; the only thing the timer contributes
                // is WHEN they start, so they are traversed exactly as a
                // `<group>` body is and the delay is stamped afterwards on
                // whatever they produced (`traverser::delay`). Traversing
                // them is the half that matters most: the old fall-through
                // to `Unsupported action type` dropped the timer AND every
                // node beneath it, so a 17-node launch resolved to 7 and
                // `check` still exited 0.
                //
                // No scope push: `TimerAction` is not a scoping action —
                // `<push-ros-namespace>` or a `<let>` inside one is visible
                // to its siblings afterwards, exactly as in an unscoped
                // group. Only the start time changes.
                let timer = TimerAction::from_entity(entity)?;
                let period = resolve_substitutions(&timer.period, &self.context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                let period = parse_period_secs(&period)?;

                let mark = self.delay_mark();
                let result = entity
                    .children()
                    .try_for_each(|child| self.traverse_entity(&child));
                // Stamp before propagating a child's error, mirroring the
                // `<group>` arm's restore-then-`?` ordering.
                self.apply_start_delay(mark, period);
                result?;
            }
            "log" => {
                // `<log message="…"/>` — ROS 2's `LogInfo`. It starts nothing
                // and has no children, so the model loses nothing by not
                // carrying it; the message is still performed, as `LogInfo`
                // performs it, so a substitution that cannot resolve fails
                // here as it fails under `ros2 launch` (#135).
                let message = entity.optional_attr_str("message")?.ok_or_else(|| {
                    ParseError::MissingAttribute {
                        element: "log".to_string(),
                        attribute: "message".to_string(),
                    }
                })?;
                let subs = parse_substitutions(&message)?;
                let message = resolve_substitutions(&subs, &self.context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                log::info!("[launch] {message}");
            }
            other => {
                // Not a warning any more: an action this parser drops takes
                // its whole subtree with it, so the loss is recorded on the
                // record and `check` refuses on it (see
                // `LaunchTraverser::note_dropped_action`).
                self.note_dropped_action(other)?;
            }
        }
        Ok(())
    }
}
