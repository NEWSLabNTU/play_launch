//! Node action implementation

use crate::{
    captures::NodeCapture,
    error::{ParseError, Result},
    substitution::{LaunchContext, Substitution, parse_substitutions, resolve_substitutions},
    xml::{Entity, EntityExt, XmlEntity},
};

/// phase-54 (issue 0007) — one parameter source, in document order.
///
/// Mirrors ROS 2's model: `launch_ros`'s `parse_nested_parameters` appends one
/// entry per `<param>` child (a `ParameterFile` for `from=`, a dict for
/// `name=`) into a single ordered list, and `execute` emits them in that
/// order. Kind carries no precedence — only position does.
#[derive(Debug, Clone)]
pub enum ParamSourceSpec {
    /// `<param name= value=/>` — an inline key/value.
    Inline(Parameter),
    /// `<param from=/>` — a parameter file path (substitutions unresolved).
    File {
        path: Vec<Substitution>,
        /// The `allow_substs` opt-in, as authored: `Some(true)`,
        /// `Some(false)`, or `None` when the attribute was absent.
        ///
        /// This parser always substitutes, so the flag changes nothing about
        /// what it does — it is carried so the LOADER can tell whether the
        /// author asked for the substitution it is about to perform, which is
        /// the only case where the result differs from ROS 2 (issue #8).
        /// A value this parser cannot read as a boolean (a `$(var …)`, say)
        /// is `None`: unknown, not "no".
        allow_substs: Option<bool>,
    },
}

/// Read an authored boolean, or `None` if it is not one this parser can
/// decide here.
///
/// A substitution (`$(var use_substs)`) is deliberately `None` rather than
/// `false`: it may well resolve to `true`, and guessing would produce a
/// warning about a divergence that does not exist.
pub(crate) fn parse_opt_bool(raw: &str) -> Option<bool> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "true" | "1" => Some(true),
        "false" | "0" => Some(false),
        _ => None,
    }
}

/// Node action representing a ROS 2 node
#[derive(Debug, Clone)]
pub struct NodeAction {
    pub package: Vec<Substitution>,
    pub executable: Vec<Substitution>,
    pub name: Option<Vec<Substitution>>,
    pub namespace: Option<Vec<Substitution>>,
    pub parameters: Vec<Parameter>,
    pub param_files: Vec<Vec<Substitution>>,
    /// phase-54 (issue 0007) — the ORDERED parameter-source list, one element
    /// per `<param>` child in document order. ROS 2 has no "inline beats
    /// file" rule: `launch_ros` materializes an inline dict into a temp params
    /// file and emits `--params-file`/`-p` in list order, so POSITION is the
    /// only precedence. `parameters` / `param_files` above are the legacy
    /// split views, kept until every consumer reads this vec.
    pub param_sources: Vec<ParamSourceSpec>,
    pub remappings: Vec<Remapping>,
    pub environment: Vec<(String, String)>,
    pub args: Option<Vec<Substitution>>,
    /// `<node ros_args=…>` — issue #9. Distinct from [`Self::args`]: these
    /// land in their own `--ros-args` block, which is the only way an
    /// `rcl`-level option such as `--log-level <logger>:=warn` is seen by the
    /// ROS layer rather than handed to the node's own `argv`.
    pub ros_args: Option<Vec<Substitution>>,
    /// `output=` (#0112), unresolved.
    pub output: Option<Vec<Substitution>>,
    pub respawn: Option<Vec<Substitution>>,
    pub respawn_delay: Option<Vec<Substitution>>,
    /// `on_exit="shutdown"`: this process is required, and the launch ends
    /// when it exits (#0064).
    pub on_exit_shutdown: Option<bool>,
    /// `<lifecycle_node>` rather than `<node>` (play_launch phase 86): the
    /// process is a managed node. Every other attribute is `<node>`'s, which
    /// is what Jazzy's `LifecycleNode.parse` does (`super().parse(...)`).
    pub lifecycle: bool,
    /// `<lifecycle_node autostart=…>` — Jazzy only, a bool substitution,
    /// unresolved here. `None` when the attribute is absent (always for a
    /// plain `<node>`).
    pub autostart: Option<Vec<Substitution>>,
    /// `launch-prefix=…` (#0085): the command the process runs under,
    /// unresolved. `None` falls back to the `launch-prefix` configuration.
    pub launch_prefix: Option<Vec<Substitution>>,
    /// `cwd=…` (#0087), unresolved.
    pub cwd: Option<Vec<Substitution>>,
    /// `sigterm_timeout=` / `sigkill_timeout=` (#0084; Jazzy XML), unresolved.
    pub stop: crate::actions::process::StopTimeouts,
}

/// `launch`'s coercion of a resolved string to `bool`
/// (`launch.utilities.type_utils.coerce_to_type(value, bool)`): `1`/`0`, then
/// YAML 1.1 — so `true`, `True`, `TRUE`, `yes`, `on` and their negatives.
/// `None` for anything else, which `launch` refuses with a `ValueError`.
///
/// Distinct from [`parse_opt_bool`], which answers a different question
/// (can this parser decide the value without resolving it?).
pub fn coerce_launch_bool(value: &str) -> Option<bool> {
    match value {
        "1" | "true" | "True" | "TRUE" | "yes" | "Yes" | "YES" | "on" | "On" | "ON" => Some(true),
        "0" | "false" | "False" | "FALSE" | "no" | "No" | "NO" | "off" | "Off" | "OFF" => {
            Some(false)
        }
        _ => None,
    }
}

/// Read `on_exit` the way `ExecuteProcess.parse` does: absent is `None`, the
/// literal `shutdown` (no substitution) is `Some(true)`, and anything else is
/// an error, as it is in `launch`. Shared by `<node>`, `<executable>` and
/// `<node_container>`, which all reach that same parse.
pub(crate) fn parse_on_exit(entity: &XmlEntity, element: &str) -> Result<Option<bool>> {
    parse_on_exit_value(entity.optional_attr_str("on_exit")?.as_deref(), element)
}

/// [`parse_on_exit`] for a value already read, as the YAML frontend has it.
pub(crate) fn parse_on_exit_value(value: Option<&str>, element: &str) -> Result<Option<bool>> {
    match value {
        None => Ok(None),
        Some("shutdown") => Ok(Some(true)),
        Some(value) => Err(ParseError::UnsupportedOnExit {
            element: element.to_string(),
            value: value.to_string(),
        }),
    }
}

impl NodeAction {
    pub fn from_entity(entity: &XmlEntity) -> Result<Self> {
        // `<lifecycle_node>` shares `<node>`'s parse and adds `autostart`
        // (Jazzy `launch_ros/actions/lifecycle_node.py`).
        let lifecycle = entity.type_name() == "lifecycle_node";
        let autostart = if lifecycle {
            entity
                .optional_attr_str("autostart")?
                .map(|s| parse_substitutions(&s))
                .transpose()?
        } else {
            None
        };
        let package =
            entity
                .required_attr_str("pkg")?
                .ok_or_else(|| ParseError::MissingAttribute {
                    element: "node".to_string(),
                    attribute: "pkg".to_string(),
                })?;
        let package = parse_substitutions(&package)?;

        let executable =
            entity
                .required_attr_str("exec")?
                .ok_or_else(|| ParseError::MissingAttribute {
                    element: "node".to_string(),
                    attribute: "exec".to_string(),
                })?;
        let executable = parse_substitutions(&executable)?;

        let name = entity
            .optional_attr_str("name")?
            .map(|s| parse_substitutions(&s))
            .transpose()?;

        let namespace = entity
            .optional_attr_str("namespace")?
            .map(|s| parse_substitutions(&s))
            .transpose()?;

        // Parse children for params, remaps, env
        let mut parameters = Vec::new();
        let mut param_files = Vec::new();
        // phase-54 — the ordered view; the two vecs above are legacy splits.
        let mut param_sources: Vec<ParamSourceSpec> = Vec::new();
        let mut remappings = Vec::new();
        let mut environment = Vec::new();

        for child in entity.children() {
            // Child elements never reach `traverse_entity` — validate here.
            crate::xml::attr_spec::validate_attrs(&child)?;
            match child.type_name() {
                "param" => {
                    // Check if this is a parameter file reference
                    if let Some(from_attr) = child.optional_attr_str("from")? {
                        // This is a parameter file
                        let subs = parse_substitutions(&from_attr)?;
                        param_files.push(subs.clone());
                        param_sources.push(ParamSourceSpec::File {
                            path: subs,
                            allow_substs: child
                                .optional_attr_str("allow_substs")?
                                .as_deref()
                                .and_then(parse_opt_bool),
                        });
                    } else {
                        // An inline parameter, or a group of nested ones.
                        for param in Parameter::from_entity(&child)? {
                            parameters.push(param.clone());
                            param_sources.push(ParamSourceSpec::Inline(param));
                        }
                    }
                }
                "remap" => remappings.push(Remapping::from_entity(&child)?),
                "env" => environment.push(parse_env(&child)?),
                // `<autoware_node>` reads its `<extra_arg>`s itself
                // (`AutowareNodeAction::from_entity`) before handing the
                // rest to this parse, as `AutowareNode.parse` does.
                "extra_arg" if entity.type_name() == "autoware_node" => {}
                "composable_node" | "composable-node" => {
                    // Composable nodes are children of node_container
                    // For now, we log and skip them (not yet fully supported)
                    log::debug!("Found composable_node in container (not yet fully supported)");
                }
                other => {
                    return Err(ParseError::UnexpectedElement {
                        parent: "node".to_string(),
                        child: other.to_string(),
                    });
                }
            }
        }

        // Parse args attribute (command-line arguments before --ros-args)
        let args = entity
            .optional_attr_str("args")?
            .map(|s| parse_substitutions(&s))
            .transpose()?;

        // Parse ros_args attribute (arguments inside their own --ros-args
        // block) — issue #9.
        let ros_args = entity
            .optional_attr_str("ros_args")?
            .map(|s| parse_substitutions(&s))
            .transpose()?;

        Ok(Self {
            package,
            executable,
            name,
            namespace,
            parameters,
            param_files,
            param_sources,
            remappings,
            environment,
            args,
            ros_args,
            output: entity
                .optional_attr_str("output")?
                .map(|s| parse_substitutions(&s))
                .transpose()?,
            respawn: entity
                .optional_attr_str("respawn")?
                .map(|s| parse_substitutions(&s))
                .transpose()?,
            respawn_delay: entity
                .optional_attr_str("respawn_delay")?
                .map(|s| parse_substitutions(&s))
                .transpose()?,
            on_exit_shutdown: parse_on_exit(entity, "node")?,
            lifecycle,
            autostart,
            launch_prefix: entity
                .optional_attr_str("launch-prefix")?
                .map(|s| parse_substitutions(&s))
                .transpose()?,
            cwd: entity
                .optional_attr_str("cwd")?
                .map(|s| parse_substitutions(&s))
                .transpose()?,
            stop: crate::actions::process::StopTimeouts::from_entity(entity)?,
        })
    }

    /// Convert NodeAction to NodeCapture by resolving substitutions
    pub fn to_capture(&self, context: &LaunchContext) -> Result<NodeCapture> {
        // Resolve package and executable (required)
        let package = resolve_substitutions(&self.package, context)
            .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
        let executable = resolve_substitutions(&self.executable, context)
            .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;

        // Resolve optional name and namespace
        let name = self
            .name
            .as_ref()
            .map(|n| resolve_substitutions(n, context))
            .transpose()
            .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;

        let namespace = self
            .namespace
            .as_ref()
            .map(|ns| resolve_substitutions(ns, context))
            .transpose()
            .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;

        // Resolve parameters
        let parameters: Vec<(String, String)> = self
            .parameters
            .iter()
            .map(|p| {
                p.evaluate(context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))
            })
            .collect::<Result<Vec<_>>>()?;

        // Resolve parameter files
        let params_files: Vec<String> = self
            .param_files
            .iter()
            .map(|pf| {
                resolve_substitutions(pf, context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))
            })
            .collect::<Result<Vec<_>>>()?;

        // Resolve remappings
        let remappings: Vec<(String, String)> = self
            .remappings
            .iter()
            .map(|r| {
                let from = resolve_substitutions(&r.from, context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                let to = resolve_substitutions(&r.to, context)
                    .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                Ok((from, to))
            })
            .collect::<Result<Vec<_>>>()?;

        // Resolve args (before --ros-args) and ros_args (its own block,
        // issue #9).
        let resolve_args = |subs: &Option<Vec<Substitution>>| -> Result<Vec<String>> {
            subs.as_deref()
                .map(|s| crate::record::generator::resolve_arg_list(s, context))
                .transpose()
                .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))
                .map(|o| o.flatten().unwrap_or_default())
        };
        let arguments = resolve_args(&self.args)?;
        let ros_arguments = resolve_args(&self.ros_args)?;

        // phase-54 (issue 0007) — resolve the ORDERED source list. One element
        // per `<param>` in document order; kind carries no precedence.
        let param_sources: Vec<crate::record::types::ParamSource> = self
            .param_sources
            .iter()
            .map(|src| match src {
                ParamSourceSpec::Inline(p) => {
                    let (name, value) = p
                        .evaluate(context)
                        .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                    Ok(crate::record::types::ParamSource::Inline { name, value })
                }
                ParamSourceSpec::File { path: subs, .. } => {
                    // The capture carries the resolved PATH; the record
                    // generator swaps in the file's resolved contents (and
                    // expands launch temp files into Inline entries).
                    let path = resolve_substitutions(subs, context)
                        .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
                    Ok(crate::record::types::ParamSource::File {
                        content: path,
                        path: None,
                    })
                }
            })
            .collect::<Result<Vec<_>>>()?;

        let (respawn, respawn_delay) = crate::actions::container::resolve_respawn(
            self.respawn.as_ref(),
            self.respawn_delay.as_ref(),
            context,
        )?;
        Ok(NodeCapture {
            package,
            executable: executable.clone(),
            name,
            namespace,
            parameters,
            params_files,
            param_sources,
            remappings,
            arguments,
            ros_arguments,
            env_vars: self.environment.clone(),
            global_params: None,
            scope_id: None,
            config_seq: None,
            start_delay_secs: None,
            on_exit_shutdown: self.on_exit_shutdown,
            lifecycle: self.lifecycle.then_some(true),
            lifecycle_autostart: self
                .resolve_autostart(context)
                .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?,
            lifecycle_configure_only: None,
            respawn,
            respawn_delay,
            spawn: crate::actions::process::resolve_spawn(
                self.launch_prefix.as_deref(),
                self.cwd.as_deref(),
                self.output.as_deref(),
                &self.stop,
                &executable,
                self.environment.iter().map(|(k, _)| k.as_str()),
                context,
            )
            .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?,
        })
    }

    /// Resolve `autostart` the way `LifecycleNode.execute` does
    /// (`perform_typed_substitution(context, autostart, bool)`). `None` when
    /// the launch file did not say; a value `launch` would refuse is an error
    /// here too.
    pub fn resolve_autostart(
        &self,
        context: &LaunchContext,
    ) -> std::result::Result<Option<bool>, crate::error::SubstitutionError> {
        let Some(subs) = self.autostart.as_ref() else {
            return Ok(None);
        };
        let resolved = resolve_substitutions(subs, context)?;
        coerce_launch_bool(&resolved).map(Some).ok_or_else(|| {
            crate::error::SubstitutionError::InvalidSubstitution(format!(
                "<lifecycle_node autostart='{resolved}'>: not a boolean \
                 (launch accepts true/false, 1/0 and the YAML 1.1 spellings)"
            ))
        })
    }
}

#[derive(Debug, Clone)]
pub struct Parameter {
    /// The name, raw; it may contain substitutions.
    pub name: String,
    pub value: Vec<Substitution>,
    /// `type="str|int|float|bool|yaml|list_of_*"`.
    pub value_type: Option<String>,
    /// `value-sep`: the value split BEFORE substitution, one element each.
    pub list: Option<Vec<Vec<Substitution>>>,
    /// The value as written and the line, when it holds a substitution
    /// (phase 94: what `check --explain` follows back to its source).
    pub written: Option<(String, Option<usize>)>,
}

impl Parameter {
    /// A plain inline parameter.
    pub fn new(name: impl Into<String>, value: Vec<Substitution>) -> Self {
        Self {
            name: name.into(),
            value,
            value_type: None,
            list: None,
            written: None,
        }
    }

    /// One `<param name=...>`, which may hold nested `<param>`s instead of a
    /// value: those become `outer.inner` parameters, as `launch_ros`'s
    /// `parse_nested_parameters` builds them.
    pub fn from_entity(entity: &XmlEntity) -> Result<Vec<Self>> {
        use crate::xml::Entity;
        let name: String =
            entity
                .required_attr("name")?
                .ok_or_else(|| ParseError::MissingAttribute {
                    element: "param".to_string(),
                    attribute: "name".to_string(),
                })?;
        let value: Option<String> = entity.optional_attr("value")?;
        let nested: Vec<XmlEntity> = entity
            .children()
            .filter(|c| c.type_name() == "param")
            .collect();
        let value_type: Option<String> = entity.optional_attr("type")?;
        match (value, nested.is_empty()) {
            (Some(_), false) => Err(ParseError::InvalidSubstitution(
                "nested parameters and value attributes are mutually exclusive".to_string(),
            )),
            (None, true) => Err(ParseError::MissingAttribute {
                element: "param".to_string(),
                attribute: "value".to_string(),
            }),
            (Some(value), true) => {
                let list = match entity.optional_attr::<String>("value-sep")? {
                    Some(sep) if !sep.is_empty() => Some(
                        value
                            .split(sep.as_str())
                            .map(parse_substitutions)
                            .collect::<Result<Vec<_>>>()?,
                    ),
                    _ => None,
                };
                Ok(vec![Self {
                    name,
                    value: parse_substitutions(&value)?,
                    value_type,
                    list,
                    written: value
                        .contains("$(")
                        .then(|| (value.clone(), Some(entity.line_number()))),
                }])
            }
            (None, false) => {
                if value_type.is_some() {
                    return Err(ParseError::InvalidSubstitution(
                        "nested parameters and type attributes are mutually exclusive".to_string(),
                    ));
                }
                let mut out = Vec::new();
                for child in nested {
                    for mut p in Self::from_entity(&child)? {
                        p.name = format!("{name}.{}", p.name);
                        out.push(p);
                    }
                }
                Ok(out)
            }
        }
    }

    /// The parameter's name and value as `launch_ros` evaluates them now:
    /// substitutions performed, then the value read with YAML 1.1 rules
    /// unless a `type` says otherwise (`param_value`).
    pub fn evaluate(
        &self,
        context: &LaunchContext,
    ) -> std::result::Result<(String, String), crate::error::SubstitutionError> {
        let name = resolve_substitutions(
            &parse_substitutions(&self.name)
                .map_err(|e| crate::error::SubstitutionError::InvalidSubstitution(e.to_string()))?,
            context,
        )?;
        let fail = |e: String| {
            crate::error::SubstitutionError::InvalidSubstitution(format!("parameter '{name}': {e}"))
        };
        let value = match &self.list {
            Some(items) => {
                let elem_type = self
                    .value_type
                    .as_deref()
                    .and_then(|t| t.strip_prefix("list_of_"));
                let mut rendered = Vec::new();
                for item in items {
                    let text = resolve_substitutions(item, context)?;
                    let v = crate::param_value::evaluate(&text, elem_type).map_err(fail)?;
                    // A string element stays a string: quote it.
                    let text = crate::param_value::unquote(&v);
                    let is_text = text.is_some()
                        || elem_type == Some("str")
                        || (elem_type.is_none()
                            && !matches!(v.as_str(), "True" | "False")
                            && v.parse::<f64>().is_err());
                    let v = text.unwrap_or(v);
                    rendered.push(if is_text {
                        format!("'{}'", v.replace('\'', "''"))
                    } else {
                        v
                    });
                }
                format!("[{}]", rendered.join(", "))
            }
            None => {
                let text = resolve_substitutions(&self.value, context)?;
                let substituted = self
                    .value
                    .iter()
                    .any(|s| !matches!(s, Substitution::Text(_)));
                if substituted && self.value_type.is_none() {
                    crate::param_value::yaml_value_strict(&text).map_err(fail)?
                } else {
                    crate::param_value::evaluate(&text, self.value_type.as_deref()).map_err(fail)?
                }
            }
        };
        Ok((name, value))
    }
}

#[derive(Debug, Clone)]
pub struct Remapping {
    pub from: Vec<Substitution>,
    pub to: Vec<Substitution>,
}

impl Remapping {
    pub fn from_entity(entity: &XmlEntity) -> Result<Self> {
        let from_str: String =
            entity
                .required_attr("from")?
                .ok_or_else(|| ParseError::MissingAttribute {
                    element: "remap".to_string(),
                    attribute: "from".to_string(),
                })?;

        let to_str: String =
            entity
                .required_attr("to")?
                .ok_or_else(|| ParseError::MissingAttribute {
                    element: "remap".to_string(),
                    attribute: "to".to_string(),
                })?;

        Ok(Self {
            from: parse_substitutions(&from_str)?,
            to: parse_substitutions(&to_str)?,
        })
    }
}

pub(crate) fn parse_env(entity: &XmlEntity) -> Result<(String, String)> {
    let name: String =
        entity
            .required_attr("name")?
            .ok_or_else(|| ParseError::MissingAttribute {
                element: "env".to_string(),
                attribute: "name".to_string(),
            })?;
    let value: String =
        entity
            .required_attr("value")?
            .ok_or_else(|| ParseError::MissingAttribute {
                element: "env".to_string(),
                attribute: "value".to_string(),
            })?;
    Ok((name, value))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::xml::parse_xml_string;

    #[test]
    fn test_parse_simple_node() {
        let xml = r#"<node pkg="demo_nodes_cpp" exec="talker" />"#;
        parse_xml_string(xml).unwrap();
        let doc = roxmltree::Document::parse(xml).unwrap();
        let entity = crate::xml::XmlEntity::new(doc.root_element());
        let node = NodeAction::from_entity(&entity).unwrap();

        assert_eq!(node.package.len(), 1);
        assert_eq!(node.executable.len(), 1);
        assert!(node.name.is_none());
        assert!(node.namespace.is_none());
    }

    #[test]
    fn test_parse_node_with_name() {
        let xml = r#"<node pkg="demo_nodes_cpp" exec="talker" name="my_talker" />"#;
        parse_xml_string(xml).unwrap();
        let doc = roxmltree::Document::parse(xml).unwrap();
        let entity = crate::xml::XmlEntity::new(doc.root_element());
        let node = NodeAction::from_entity(&entity).unwrap();

        assert!(node.name.is_some());
    }

    #[test]
    fn test_parse_node_with_param() {
        let xml = r#"<node pkg="demo" exec="node">
            <param name="rate" value="10.0" />
        </node>"#;
        parse_xml_string(xml).unwrap();
        let doc = roxmltree::Document::parse(xml).unwrap();
        let entity = crate::xml::XmlEntity::new(doc.root_element());
        let node = NodeAction::from_entity(&entity).unwrap();

        assert_eq!(node.parameters.len(), 1);
        assert_eq!(node.parameters[0].name, "rate");
        assert_eq!(
            node.parameters[0].value,
            vec![Substitution::Text("10.0".to_string())]
        );
    }

    #[test]
    fn test_parse_node_with_remap() {
        let xml = r#"<node pkg="demo" exec="node">
            <remap from="chatter" to="/chat" />
        </node>"#;
        parse_xml_string(xml).unwrap();
        let doc = roxmltree::Document::parse(xml).unwrap();
        let entity = crate::xml::XmlEntity::new(doc.root_element());
        let node = NodeAction::from_entity(&entity).unwrap();

        assert_eq!(node.remappings.len(), 1);
        assert_eq!(
            node.remappings[0].from,
            vec![Substitution::Text("chatter".to_string())]
        );
        assert_eq!(
            node.remappings[0].to,
            vec![Substitution::Text("/chat".to_string())]
        );
    }

    #[test]
    fn test_parse_node_with_env() {
        let xml = r#"<node pkg="demo" exec="node">
            <env name="MY_VAR" value="my_value" />
        </node>"#;
        parse_xml_string(xml).unwrap();
        let doc = roxmltree::Document::parse(xml).unwrap();
        let entity = crate::xml::XmlEntity::new(doc.root_element());
        let node = NodeAction::from_entity(&entity).unwrap();

        assert_eq!(node.environment.len(), 1);
        assert_eq!(node.environment[0].0, "MY_VAR");
        assert_eq!(node.environment[0].1, "my_value");
    }

    #[test]
    fn test_parse_node_with_param_file() {
        let xml = r#"<node pkg="demo" exec="node">
            <param from="/path/to/params.yaml" />
        </node>"#;
        parse_xml_string(xml).unwrap();
        let doc = roxmltree::Document::parse(xml).unwrap();
        let entity = crate::xml::XmlEntity::new(doc.root_element());
        let node = NodeAction::from_entity(&entity).unwrap();

        assert_eq!(node.param_files.len(), 1);
        assert_eq!(
            node.param_files[0],
            vec![Substitution::Text("/path/to/params.yaml".to_string())]
        );
    }

    #[test]
    fn test_parse_node_with_mixed_params() {
        let xml = r#"<node pkg="demo" exec="node">
            <param name="inline_param" value="inline_value" />
            <param from="/path/to/params.yaml" />
            <param name="another_param" value="another_value" />
        </node>"#;
        parse_xml_string(xml).unwrap();
        let doc = roxmltree::Document::parse(xml).unwrap();
        let entity = crate::xml::XmlEntity::new(doc.root_element());
        let node = NodeAction::from_entity(&entity).unwrap();

        assert_eq!(node.parameters.len(), 2);
        assert_eq!(node.param_files.len(), 1);
        assert_eq!(node.parameters[0].name, "inline_param");
        assert_eq!(node.parameters[1].name, "another_param");
    }

    #[test]
    fn test_parse_node_with_param_file_substitution() {
        let xml = r#"<node pkg="demo" exec="node">
            <param from="$(dirname)/params.yaml" />
        </node>"#;
        parse_xml_string(xml).unwrap();
        let doc = roxmltree::Document::parse(xml).unwrap();
        let entity = crate::xml::XmlEntity::new(doc.root_element());
        let node = NodeAction::from_entity(&entity).unwrap();

        assert_eq!(node.param_files.len(), 1);
        assert_eq!(node.param_files[0].len(), 2);
        assert_eq!(node.param_files[0][0], Substitution::Dirname);
        assert_eq!(
            node.param_files[0][1],
            Substitution::Text("/params.yaml".to_string())
        );
    }
}

#[cfg(test)]
mod param_source_order_tests {
    use super::*;

    /// phase-54 (issue 0007) — sibling `<param>` children keep DOCUMENT ORDER
    /// in `param_sources`, so a file written after an inline value can win.
    /// ROS 2 has no "inline beats file" rule: `launch_ros` materializes an
    /// inline dict into a temp params file and emits `--params-file`/`-p` in
    /// list order, making position the only precedence.
    #[test]
    fn param_sources_preserve_document_order() {
        let xml = r#"<node pkg="p" exec="e">
            <param name="a" value="1"/>
            <param from="/cfg/a_is_2.yaml"/>
            <param name="b" value="3"/>
        </node>"#;
        let doc = roxmltree::Document::parse(xml).expect("xml parses");
        let entity = crate::xml::XmlEntity::new(doc.root_element());
        let node = NodeAction::from_entity(&entity).expect("node parses");

        assert_eq!(node.param_sources.len(), 3, "{:?}", node.param_sources);
        assert!(
            matches!(&node.param_sources[0], ParamSourceSpec::Inline(p) if p.name == "a"),
            "{:?}",
            node.param_sources[0]
        );
        assert!(
            matches!(&node.param_sources[1], ParamSourceSpec::File { .. }),
            "the file must keep its position AFTER the inline `a`: {:?}",
            node.param_sources[1]
        );
        assert!(
            matches!(&node.param_sources[2], ParamSourceSpec::Inline(p) if p.name == "b"),
            "{:?}",
            node.param_sources[2]
        );

        // The legacy split views stay populated for back-compat.
        assert_eq!(node.parameters.len(), 2);
        assert_eq!(node.param_files.len(), 1);
    }
}
