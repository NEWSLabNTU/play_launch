//! Parameter file loading

use crate::{
    error::{ParamFileKey, ParseError},
    substitution::{LaunchContext, resolve_substitutions},
};
use serde_yaml_ng::Value;
use std::{fs, path::Path};

/// Load a parameter file and resolve all substitutions in its contents, as
/// launch does for `ParameterFile(…, allow_substs=True)`. Returns the
/// resolved YAML content as a string, preserving comments and formatting.
pub fn load_and_resolve_param_file(
    path: &Path,
    context: &LaunchContext,
) -> Result<String, ParseError> {
    load_param_file_inner(path, context, Some(true))
}

/// A parameter file's content as launch gives it to a node (#0106):
/// substituted only when the `<param from=…>` (or `ParameterFile`) set
/// `allow_substs` true, else the text as written. launch_ros's
/// `ParameterFile` defaults to `allow_substs=False`, so a `$(var x)` in a
/// file that did not opt in reaches the node as that string, and a variable
/// nobody declared is no error. `allow_substs` is the authored value: `None`
/// is absent.
pub fn load_and_resolve_param_file_checked(
    path: &Path,
    context: &LaunchContext,
    allow_substs: Option<bool>,
) -> Result<String, ParseError> {
    load_param_file_inner(path, context, allow_substs)
}

fn load_param_file_inner(
    path: &Path,
    context: &LaunchContext,
    allow_substs: Option<bool>,
) -> Result<String, ParseError> {
    let content = fs::read_to_string(path)?;

    // Raw unless the launch file opted in; a file with no `$(` is raw either
    // way, comments and formatting kept.
    if allow_substs != Some(true) || !content.contains("$(") {
        return Ok(content);
    }

    // Resolve substitutions line by line to preserve comments and formatting
    let mut resolved_lines = Vec::new();
    for line in content.lines() {
        if line.contains("$(") {
            // Resolve substitutions in this line while preserving surrounding text
            let resolved = resolve_line_substitutions(line, context)?;
            resolved_lines.push(resolved);
        } else {
            resolved_lines.push(line.to_string());
        }
    }
    // Preserve trailing newline if original had one
    let mut result = resolved_lines.join("\n");
    if content.ends_with('\n') {
        result.push('\n');
    }
    Ok(result)
}

/// Resolve substitutions in a single line of text.
/// Handles patterns like `$(var name)` while preserving surrounding text.
fn resolve_line_substitutions(line: &str, context: &LaunchContext) -> Result<String, ParseError> {
    let mut result = String::new();
    let mut remaining = line;

    while let Some(start) = remaining.find("$(") {
        // Add text before the substitution
        result.push_str(&remaining[..start]);

        // Find the matching closing paren
        let after_start = &remaining[start..];
        if let Some(end) = find_matching_paren(after_start) {
            let sub_str = &after_start[..end + 1];
            // Parse and resolve the substitution
            let subs = crate::substitution::parse_substitutions(sub_str)?;
            let resolved = resolve_substitutions(&subs, context)
                .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;
            result.push_str(&resolved);
            remaining = &after_start[end + 1..];
        } else {
            // No matching paren, keep as-is
            result.push_str(after_start);
            remaining = "";
        }
    }
    result.push_str(remaining);
    Ok(result)
}

/// Find the matching closing paren for a $(...) substitution.
/// Returns the index of the closing ')'.
fn find_matching_paren(s: &str) -> Option<usize> {
    let mut depth = 0;
    for (i, c) in s.char_indices() {
        match c {
            '(' => depth += 1,
            ')' => {
                depth -= 1;
                if depth == 0 {
                    return Some(i);
                }
            }
            _ => {}
        }
    }
    None
}

/// Extract parameters from a YAML file and resolve substitutions.
/// Returns a vector of (param_name, param_value) tuples.
/// Used for temp parameter files that should be expanded into inline params.
pub fn extract_params_from_yaml(
    path: &Path,
    context: &LaunchContext,
) -> Result<Vec<(String, String)>, ParseError> {
    let content = fs::read_to_string(path)?;
    let mut yaml: Value = serde_yaml_ng::from_str(&content)
        .map_err(|e| ParseError::InvalidSubstitution(format!("YAML parse error: {}", e)))?;

    // Recursively resolve all substitutions in the YAML structure
    resolve_yaml_substitutions(&mut yaml, context)?;

    // Extract parameters from resolved YAML
    let mut params = Vec::new();
    if let Value::Mapping(root_map) = yaml {
        // Iterate through each node in the YAML
        for (_node_name, node_value) in root_map.iter() {
            if let Value::Mapping(node_map) = node_value {
                // Look for ros__parameters key
                if let Some(Value::Mapping(params_map)) = node_map.get("ros__parameters") {
                    flatten_params("", params_map, &mut params);
                }
            }
        }
    }

    Ok(params)
}

/// The parameters a parameter file gives the node `node_fqn` in a LoadNode
/// request: what `LoadComposableNodes` sends, per launch_ros
/// `to_parameters_list` (see [`node_param_sections`]). Substitutions are
/// resolved only when the file opted in with `allow_substs` (#0106).
pub fn extract_params_for_node(
    path: &Path,
    context: &LaunchContext,
    node_fqn: &str,
    allow_substs: Option<bool>,
) -> Result<Vec<(String, String)>, ParseError> {
    let content = fs::read_to_string(path)?;
    let mut yaml: Value = serde_yaml_ng::from_str(&content)
        .map_err(|e| ParseError::InvalidSubstitution(format!("YAML parse error: {}", e)))?;
    if allow_substs == Some(true) {
        resolve_yaml_substitutions(&mut yaml, context)?;
    }

    refuse_non_string_keys(&yaml, node_fqn, &path.display().to_string())?;

    let mut params: Vec<(String, String)> = Vec::new();
    let mut upsert = |flat: Vec<(String, String)>| {
        for (key, value) in flat {
            if let Some(slot) = params.iter_mut().find(|(k, _)| *k == key) {
                slot.1 = value;
            } else {
                params.push((key, value));
            }
        }
    };
    match sections_for_node(&yaml, node_fqn) {
        Some(sections) => {
            for section in sections {
                if let Value::Mapping(map) = section {
                    let mut flat = Vec::new();
                    flatten_params("", map, &mut flat);
                    upsert(flat);
                }
            }
        }
        None => {
            if let Value::Mapping(map) = &yaml {
                let mut flat = Vec::new();
                flatten_params("", map, &mut flat);
                upsert(flat);
            }
        }
    }
    Ok(params)
}

/// The sections of a ROS parameter file, as launch_ros's
/// `__normalize_parameters_dict` finds them: wherever a `ros__parameters`
/// key sits, at any depth, named by the keys above it joined with `/`, each
/// stripped of a leading `/`. A key needs no leading `/` (Nav2 writes
/// `amcl:` and `global_costmap: global_costmap:`), and the walk leaves a
/// mapping at the first `ros__parameters` it finds. `None` when the file has
/// none, which launch_ros reads as one flat mapping.
pub fn node_param_sections(yaml: &Value) -> Option<Vec<(String, &Value)>> {
    fn walk<'a>(
        map: &'a serde_yaml_ng::Mapping,
        keys: &mut Vec<String>,
        out: &mut Vec<(String, &'a Value)>,
    ) {
        for (k, v) in map {
            let key = match k {
                Value::String(s) => s.clone(),
                other => serde_yaml_ng::to_string(other)
                    .unwrap_or_default()
                    .trim()
                    .to_string(),
            };
            if key == "ros__parameters" {
                out.push((keys.join("/"), v));
                return;
            }
            if let Value::Mapping(inner) = v {
                keys.push(key.trim_start_matches('/').to_string());
                walk(inner, keys, out);
                keys.pop();
            }
        }
    }
    let Value::Mapping(top) = yaml else {
        return None;
    };
    let mut sections = Vec::new();
    walk(top, &mut Vec::new(), &mut sections);
    (!sections.is_empty()).then_some(sections)
}

/// The sections of `yaml` that apply to `node_fqn`, in the order launch_ros
/// applies them: every section whose name matches, in file order, then the
/// exact one again so it wins. `None` when the file has no sections (it then
/// applies whole). `node_fqn` may carry a leading `/`.
pub fn sections_for_node<'a>(yaml: &'a Value, node_fqn: &str) -> Option<Vec<&'a Value>> {
    let sections = node_param_sections(yaml)?;
    let fqn_key = node_fqn.trim_start_matches('/');
    let anchored = format!("/{fqn_key}");
    let mut out: Vec<&Value> = sections
        .iter()
        .filter(|(key, _)| is_node_name_matched(&format!("/{key}"), &anchored))
        .map(|(_, v)| *v)
        .collect();
    out.extend(
        sections
            .iter()
            .filter(|(key, _)| key == fqn_key)
            .map(|(_, v)| *v),
    );
    Some(out)
}

/// launch_ros `is_node_name_matched`: `/*` matches one path token, `/**`
/// zero or more. Both arguments carry a leading `/`.
pub fn is_node_name_matched(pattern: &str, node_fqn: &str) -> bool {
    let regex_src = format!("^{}$", pattern.replace("/*", "(/\\w+)"));
    match regex::Regex::new(&regex_src) {
        Ok(re) => re.is_match(node_fqn),
        Err(_) => pattern == node_fqn,
    }
}

/// Recursively resolve substitutions in a YAML value
fn resolve_yaml_substitutions(
    value: &mut Value,
    context: &LaunchContext,
) -> Result<(), ParseError> {
    match value {
        // Check if the string contains substitutions (starts with $)
        Value::String(s) if s.contains('$') => {
            // Parse and resolve the substitution
            let subs = crate::substitution::parse_substitutions(s)?;
            let resolved = resolve_substitutions(&subs, context)
                .map_err(|e| ParseError::InvalidSubstitution(e.to_string()))?;

            // Try to convert the resolved string to the appropriate YAML type
            *value = string_to_yaml_value(&resolved);
        }
        Value::String(_) => {}
        Value::Mapping(map) => {
            // Recursively process all values in the mapping
            for (_, v) in map.iter_mut() {
                resolve_yaml_substitutions(v, context)?;
            }
        }
        Value::Sequence(seq) => {
            // Recursively process all items in the sequence
            for item in seq.iter_mut() {
                resolve_yaml_substitutions(item, context)?;
            }
        }
        _ => {
            // Other types (numbers, bools, null) don't need resolution
        }
    }
    Ok(())
}

/// Convert a string to the appropriate YAML value type
fn string_to_yaml_value(s: &str) -> Value {
    // Try to parse as boolean
    match s {
        "true" => return Value::Bool(true),
        "false" => return Value::Bool(false),
        "null" | "~" => return Value::Null,
        _ => {}
    }

    // Try to parse as integer
    if let Ok(n) = s.parse::<i64>() {
        return Value::Number(n.into());
    }

    // Try to parse as float
    if let Ok(n) = s.parse::<f64>() {
        // serde_yaml_ng doesn't have a direct from_f64, so serialize and deserialize
        if let Ok(value) = serde_yaml_ng::to_value(n) {
            return value;
        }
    }

    // Default to string
    Value::String(s.to_string())
}

/// Load parameters from a YAML file
pub fn load_param_file(path: &Path) -> Result<Vec<(String, String)>, ParseError> {
    let content = fs::read_to_string(path)?;
    let yaml: Value = serde_yaml_ng::from_str(&content)
        .map_err(|e| ParseError::InvalidSubstitution(format!("YAML parse error: {}", e)))?;

    let mut params = Vec::new();

    // ROS 2 parameter files have the structure:
    // node_name:
    //   ros__parameters:
    //     param1: value1
    //     param2: value2

    if let Value::Mapping(root_map) = yaml {
        // Iterate through each node in the YAML
        for (_node_name, node_value) in root_map.iter() {
            if let Value::Mapping(node_map) = node_value {
                // Look for ros__parameters key
                if let Some(Value::Mapping(params_map)) = node_map.get("ros__parameters") {
                    flatten_params("", params_map, &mut params);
                }
            }
        }
    }

    Ok(params)
}

/// Refuse a composable node's parameter file when a section the node takes
/// has a mapping key that is not a string, as `ros2 launch` does: a LoadNode
/// request is built through launch_ros's `normalize_parameter_dict`, which
/// raises `TypeError` on an `int`, `float`, `bool` or `None` key. Only the
/// sections `to_parameters_list` hands the node are normalised (the whole
/// file when it has none), so another node's section may hold such a key.
/// Both frontends call this, before anything is flattened.
pub fn refuse_non_string_keys(yaml: &Value, node_fqn: &str, file: &str) -> Result<(), ParseError> {
    let applied: Vec<&Value> = match sections_for_node(yaml, node_fqn) {
        Some(sections) => sections,
        None => vec![yaml],
    };
    for section in applied {
        if let Value::Mapping(map) = section
            && let Some(bad) = first_non_string_key("", map)
        {
            return Err(ParseError::ParamFileKey(Box::new(ParamFileKey {
                file: file.to_string(),
                node: format!("/{}", node_fqn.trim_start_matches('/')),
                key: bad.key,
                leaf: bad.leaf,
                key_type: bad.key_type,
                py_type: bad.py_type,
            })));
        }
    }
    Ok(())
}

/// A mapping key launch_ros's `normalize_parameter_dict` cannot take.
struct NonStringKey {
    key: String,
    leaf: String,
    key_type: &'static str,
    py_type: &'static str,
}

/// The first key at any depth of `map` that is not a string, with the dotted
/// name it would make. What `yaml.safe_load` builds from such a key is an
/// `int`, `float`, `bool` or `None`, and `normalize_to_list_of_substitutions`
/// iterates it.
fn first_non_string_key(prefix: &str, map: &serde_yaml_ng::Mapping) -> Option<NonStringKey> {
    for (key, value) in map {
        let leaf = match key {
            Value::String(s) => s.clone(),
            other => serde_yaml_ng::to_string(other)
                .unwrap_or_default()
                .trim()
                .to_string(),
        };
        let full = if prefix.is_empty() {
            leaf.clone()
        } else {
            format!("{prefix}.{leaf}")
        };
        let (key_type, py_type) = match key {
            Value::String(_) => {
                if let Value::Mapping(inner) = value
                    && let Some(bad) = first_non_string_key(&full, inner)
                {
                    return Some(bad);
                }
                continue;
            }
            Value::Number(n) if n.is_f64() => ("float", "float"),
            Value::Number(_) => ("integer", "int"),
            Value::Bool(_) => ("boolean", "bool"),
            Value::Null => ("null", "NoneType"),
            Value::Sequence(_) => ("sequence", "list"),
            Value::Mapping(_) => ("mapping", "dict"),
            Value::Tagged(_) => ("tagged value", "object"),
        };
        return Some(NonStringKey {
            key: full,
            leaf,
            key_type,
            py_type,
        });
    }
    None
}

/// Recursively flatten nested parameter maps
fn flatten_params(prefix: &str, map: &serde_yaml_ng::Mapping, output: &mut Vec<(String, String)>) {
    for (key, value) in map.iter() {
        if let Value::String(key_str) = key {
            let full_key = if prefix.is_empty() {
                key_str.clone()
            } else {
                format!("{}.{}", prefix, key_str)
            };

            match value {
                Value::Mapping(nested_map) => {
                    // Nested parameters
                    flatten_params(&full_key, nested_map, output);
                }
                Value::String(s) => {
                    output.push((full_key, s.clone()));
                }
                Value::Number(n) => {
                    output.push((full_key, n.to_string()));
                }
                Value::Bool(b) => {
                    // Use Python convention: True/False
                    output.push((
                        full_key,
                        if *b {
                            "True".to_string()
                        } else {
                            "False".to_string()
                        },
                    ));
                }
                Value::Sequence(seq) => {
                    // Arrays get serialized as JSON
                    let json_str =
                        serde_json::to_string(seq).unwrap_or_else(|_| format!("{:?}", seq));
                    output.push((full_key, json_str));
                }
                Value::Null => {
                    output.push((full_key, "null".to_string()));
                }
                _ => {
                    // For other types, convert to string
                    output.push((full_key, format!("{:?}", value)));
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    use tempfile::NamedTempFile;

    #[test]
    fn test_load_simple_params() {
        let yaml = r#"
my_node:
  ros__parameters:
    param1: "value1"
    param2: 42
    param3: true
"#;

        let mut file = NamedTempFile::new().unwrap();
        file.write_all(yaml.as_bytes()).unwrap();
        file.flush().unwrap();

        let params = load_param_file(file.path()).unwrap();
        assert_eq!(params.len(), 3);

        // Find specific parameters
        let param1 = params.iter().find(|(k, _)| k == "param1");
        assert_eq!(param1, Some(&("param1".to_string(), "value1".to_string())));

        let param2 = params.iter().find(|(k, _)| k == "param2");
        assert_eq!(param2, Some(&("param2".to_string(), "42".to_string())));

        let param3 = params.iter().find(|(k, _)| k == "param3");
        assert_eq!(param3, Some(&("param3".to_string(), "True".to_string())));
    }

    #[test]
    fn test_load_nested_params() {
        let yaml = r#"
my_node:
  ros__parameters:
    simple: "value"
    nested:
      param1: "nested_value"
      param2: 100
"#;

        let mut file = NamedTempFile::new().unwrap();
        file.write_all(yaml.as_bytes()).unwrap();
        file.flush().unwrap();

        let params = load_param_file(file.path()).unwrap();
        assert_eq!(params.len(), 3);

        let nested_param1 = params.iter().find(|(k, _)| k == "nested.param1");
        assert_eq!(
            nested_param1,
            Some(&("nested.param1".to_string(), "nested_value".to_string()))
        );

        let nested_param2 = params.iter().find(|(k, _)| k == "nested.param2");
        assert_eq!(
            nested_param2,
            Some(&("nested.param2".to_string(), "100".to_string()))
        );
    }

    #[test]
    fn test_load_array_params() {
        let yaml = r#"
my_node:
  ros__parameters:
    my_array: [1, 2, 3, 4]
"#;

        let mut file = NamedTempFile::new().unwrap();
        file.write_all(yaml.as_bytes()).unwrap();
        file.flush().unwrap();

        let params = load_param_file(file.path()).unwrap();
        assert_eq!(params.len(), 1);

        let array_param = params.iter().find(|(k, _)| k == "my_array");
        assert!(array_param.is_some());
        let (_, value) = array_param.unwrap();
        // Should be JSON array
        assert!(value.contains("[1,2,3,4]") || value.contains("[1, 2, 3, 4]"));
    }

    #[test]
    fn test_multiple_nodes() {
        let yaml = r#"
node1:
  ros__parameters:
    param1: "value1"

node2:
  ros__parameters:
    param2: "value2"
"#;

        let mut file = NamedTempFile::new().unwrap();
        file.write_all(yaml.as_bytes()).unwrap();
        file.flush().unwrap();

        let params = load_param_file(file.path()).unwrap();
        // Should load parameters from all nodes
        assert_eq!(params.len(), 2);
    }

    /// #0106: a file is substituted only when the launch file opted in, as
    /// launch_ros's `ParameterFile` (`allow_substs=False` by default) does.
    /// Without the opt-in the text is the node's, an undeclared variable
    /// included; with it, the variable is resolved.
    #[test]
    fn a_param_file_is_substituted_only_when_it_opts_in() {
        let mut context = LaunchContext::new();
        context.set_configuration("map".to_string(), "/maps/town".to_string());

        let raw = "/**:\n  ros__parameters:\n    path: $(var map)\n    note: $(var not_declared)\n";
        let mut file = NamedTempFile::new().unwrap();
        file.write_all(raw.as_bytes()).unwrap();
        file.flush().unwrap();

        for flag in [None, Some(false)] {
            assert_eq!(
                load_and_resolve_param_file_checked(file.path(), &context, flag).unwrap(),
                raw,
                "allow_substs {flag:?}"
            );
        }
        // Opted in, the undeclared variable is launch's error too.
        assert!(load_and_resolve_param_file_checked(file.path(), &context, Some(true)).is_err());

        let mut ok = NamedTempFile::new().unwrap();
        ok.write_all(b"/**:\n  ros__parameters:\n    path: $(var map)\n")
            .unwrap();
        ok.flush().unwrap();
        let opted_in =
            load_and_resolve_param_file_checked(ok.path(), &context, Some(true)).unwrap();
        assert!(opted_in.contains("/maps/town"), "{opted_in}");
        assert_eq!(
            load_and_resolve_param_file(ok.path(), &context).unwrap(),
            opted_in
        );
    }

    /// A file with no `$(` is untouched, so it must not be reported at any
    /// opt-in value — that is what keeps the new warning from becoming the
    /// noise the old one was.
    #[test]
    fn a_file_without_substitutions_is_returned_verbatim() {
        let context = LaunchContext::new();
        let raw = "/**:\n  ros__parameters:\n    rate: 10.0  # a comment\n";

        let mut file = NamedTempFile::new().unwrap();
        file.write_all(raw.as_bytes()).unwrap();
        file.flush().unwrap();

        assert_eq!(
            load_and_resolve_param_file_checked(file.path(), &context, None).unwrap(),
            raw
        );
    }

    /// Every non-string key launch_ros cannot normalise is found, at any
    /// depth, with the dotted name it would make; string keys pass.
    #[test]
    fn non_string_keys_are_found_with_their_dotted_name() {
        let find = |text: &str| {
            let v: Value = serde_yaml_ng::from_str(text).unwrap();
            let Value::Mapping(m) = v else { panic!() };
            first_non_string_key("", &m).map(|b| (b.key, b.key_type, b.py_type))
        };
        assert_eq!(find("a: 1\nb: {c: x}\n"), None);
        assert_eq!(
            find("names:\n  11: stop\n"),
            Some(("names.11".into(), "integer", "int"))
        );
        assert_eq!(
            find("a:\n  b:\n    true: on\n"),
            Some(("a.b.true".into(), "boolean", "bool"))
        );
        assert_eq!(find("1.5: x\n"), Some(("1.5".into(), "float", "float")));
        assert_eq!(find("~: x\n"), Some(("null".into(), "null", "NoneType")));
        // Quoted, it is a string and names the parameter `names.11`.
        assert_eq!(find("names:\n  '11': stop\n"), None);
    }
}
