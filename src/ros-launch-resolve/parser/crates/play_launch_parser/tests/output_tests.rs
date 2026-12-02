//! A process's `output` (#0112), on every frontend: substituted, carried on
//! nodes, containers and `<executable>`s, and launch's default `log` (or an
//! explicit `log`) recorded as absent, as the Python dumper can only see
//! `ExecuteLocal`'s value. `OVERRIDE_LAUNCH_PROCESS_OUTPUT` is the runner's
//! to apply, never the parser's.

use play_launch_parser::parse_launch_file;
use play_launch_parser_pyexec::python_test_guard;
use std::{collections::HashMap, io::Write};
use tempfile::NamedTempFile;

fn parse(suffix: &str, body: &str) -> serde_json::Value {
    let mut file = NamedTempFile::with_suffix(suffix).unwrap();
    file.write_all(body.as_bytes()).unwrap();
    file.flush().unwrap();
    let dump = parse_launch_file(file.path(), HashMap::new())
        .unwrap_or_else(|e| panic!("{suffix} should parse: {e}"));
    serde_json::to_value(dump).unwrap()
}

fn output_of(json: &serde_json::Value, list: &str, name: &str) -> Option<String> {
    let entry = json[list]
        .as_array()
        .unwrap()
        .iter()
        .find(|e| e["name"] == name || e["name"] == format!("/{name}"))
        .unwrap_or_else(|| panic!("{name} missing from {list}: {json}"));
    entry["output"].as_str().map(str::to_string)
}

fn check(json: &serde_json::Value) {
    let s = |v: &str| Some(v.to_string());
    assert_eq!(output_of(json, "node", "plain"), None, "absent is log");
    assert_eq!(output_of(json, "node", "logged"), None, "log is absent");
    assert_eq!(output_of(json, "node", "screened"), s("screen"));
    assert_eq!(output_of(json, "node", "own"), s("own_log"));
    assert_eq!(output_of(json, "node", "subst"), s("both"));
    assert_eq!(output_of(json, "node", "exec"), s("screen"));
    assert_eq!(output_of(json, "container", "c"), s("full"));
}

#[test]
fn xml_carries_output() {
    let json = parse(
        ".launch.xml",
        r#"<launch>
  <arg name="out" default="both"/>
  <node pkg="demo_nodes_cpp" exec="talker" name="plain"/>
  <node pkg="demo_nodes_cpp" exec="talker" name="logged" output="log"/>
  <node pkg="demo_nodes_cpp" exec="talker" name="screened" output="screen"/>
  <node pkg="demo_nodes_cpp" exec="talker" name="own" output="own_log"/>
  <node pkg="demo_nodes_cpp" exec="talker" name="subst" output="$(var out)"/>
  <executable cmd="true" name="exec" output="screen"/>
  <node_container pkg="rclcpp_components" exec="component_container" name="c"
                  namespace="/" output="full"/>
</launch>
"#,
    );
    check(&json);
}

#[test]
fn yaml_carries_output() {
    let json = parse(
        ".launch.yaml",
        r#"launch:
- arg:
    name: out
    default: both
- node: {pkg: demo_nodes_cpp, exec: talker, name: plain}
- node: {pkg: demo_nodes_cpp, exec: talker, name: logged, output: log}
- node: {pkg: demo_nodes_cpp, exec: talker, name: screened, output: screen}
- node: {pkg: demo_nodes_cpp, exec: talker, name: own, output: own_log}
- node: {pkg: demo_nodes_cpp, exec: talker, name: subst, output: $(var out)}
- executable: {cmd: "true", name: exec, output: screen}
- node_container:
    pkg: rclcpp_components
    exec: component_container
    name: c
    namespace: /
    output: full
"#,
    );
    check(&json);
}

#[test]
fn python_carries_output() {
    let _guard = python_test_guard();
    let json = parse(
        ".launch.py",
        r#"
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('out', default_value='both'),
        Node(package='demo_nodes_cpp', executable='talker', name='plain'),
        Node(package='demo_nodes_cpp', executable='talker', name='logged', output='log'),
        Node(package='demo_nodes_cpp', executable='talker', name='screened', output='screen'),
        Node(package='demo_nodes_cpp', executable='talker', name='own', output='own_log'),
        Node(package='demo_nodes_cpp', executable='talker', name='subst',
             output=LaunchConfiguration('out')),
        Node(package='demo_nodes_cpp', executable='talker', name='dict',
             output={'stdout': 'screen', 'stderr': 'log'}),
        ExecuteProcess(cmd=['true'], name='exec', output='screen'),
        ComposableNodeContainer(name='c', namespace='/', package='rclcpp_components',
                                executable='component_container', output='full'),
    ])
"#,
    );
    check(&json);
    // The dict form is not carried: the model holds one string.
    assert_eq!(output_of(&json, "node", "dict"), None);
}
