//! The middleware environment a plan was made in (`meta.middleware_env`,
//! play_launch #249).
//!
//! `priority_assignment: response_time` keeps two nodes that may use Fast DDS's
//! shared memory off one CPU, so its plan depends on the variables that decide
//! whether they may. `launch` plans in the environment it runs in. `up` takes the
//! plan from a model, which may have been made elsewhere: the model says under
//! which values, and `up` names those that differ.

use super::dds_env::default_of;
use ros_launch_manifest_model::{EnvSetting, EnvSource, NodeInstance, Structure, SystemModel};
use std::collections::BTreeMap;

/// The variables a plan is made from. The rest of the DDS environment moves no
/// node, and a domain is often another one on purpose.
const VARS: [&str; 2] = ["RMW_IMPLEMENTATION", "FASTDDS_BUILTIN_TRANSPORTS"];

/// What the launch file makes of `var` for this process: `Some(None)` where
/// it unsets it, `None` where it says nothing.
pub(super) fn declared(node: &NodeInstance, var: &str) -> Option<Option<String>> {
    if let Some(e) = node.env.iter().rfind(|e| e.name == var) {
        return Some(Some(e.value.clone()));
    }
    node.env_unset.iter().any(|v| v == var).then_some(None)
}

/// The environment the launch starts from. `inherited` reads the
/// resolver's own.
///
/// A launch file's `set_env` reaches the model as the environment of each
/// process after it. So a value that every process has is the launch file's,
/// and one that only some have is theirs: it stays with them, in
/// [`NodeInstance::env`].
pub fn record(
    structure: &Structure,
    inherited: impl Fn(&str) -> Option<String>,
) -> BTreeMap<String, EnvSetting> {
    let nodes = &structure.nodes;
    // A composable has its container's environment.
    let processes: Vec<&NodeInstance> = nodes
        .values()
        .filter(|n| !n.container.as_ref().is_some_and(|c| nodes.contains_key(c)))
        .collect();
    let setting = |var: &str| {
        let own = processes.first().and_then(|n| declared(n, var));
        match own {
            Some(value)
                if processes
                    .iter()
                    .all(|n| declared(n, var) == Some(value.clone())) =>
            {
                EnvSetting {
                    value,
                    source: EnvSource::Launch,
                }
            }
            _ => EnvSetting {
                value: inherited(var),
                source: EnvSource::Shell,
            },
        }
    };
    VARS.iter().map(|&v| (v.to_string(), setting(v))).collect()
}

/// Each variable that means something else here than where the model was made,
/// as one line. Nothing for one the model does not record or the launch file sets.
pub fn differences(model: &SystemModel, inherited: impl Fn(&str) -> Option<String>) -> Vec<String> {
    let set = |v: Option<String>| v.filter(|v| !v.is_empty());
    let say = |var: &str, v: &Option<String>| match (v, default_of(var)) {
        (Some(v), _) => format!("`{v}`"),
        (None, Some(d)) => format!("unset, so `{d}`"),
        (None, None) => "unset".to_string(),
    };
    let recorded = model.meta.middleware_env.iter();
    recorded
        .filter(|(_, s)| s.source == EnvSource::Shell)
        .filter_map(|(var, s)| {
            let (then, now) = (set(s.value.clone()), set(inherited(var)));
            let means = |v: &Option<String>| v.clone().or(default_of(var).map(str::to_string));
            (means(&then) != means(&now)).then(|| {
                format!(
                    "{var} is {} here, and was {} where this model was made. The plan's CPUs and \
                     response times are for that one: set it, or resolve again here",
                    say(var, &now),
                    say(var, &then)
                )
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn nodes(yaml: &str) -> Structure {
        Structure {
            nodes: serde_yaml_ng::from_str(yaml).unwrap(),
            ..Default::default()
        }
    }

    const UDP: &str = "env: [{ name: FASTDDS_BUILTIN_TRANSPORTS, value: UDPv4 }]";

    fn transports(yaml: &str, shell: Option<&str>) -> (Option<String>, EnvSource) {
        let shell = |v: &str| (v == VARS[1]).then(|| shell.map(str::to_string)).flatten();
        let mut all = record(&nodes(yaml), shell);
        assert_eq!(all.len(), VARS.len(), "each is recorded, set or not");
        let s = all.remove(VARS[1]).unwrap();
        (s.value, s.source)
    }

    #[test]
    fn what_every_process_is_given_is_the_launch_files() {
        let udp = || Some("UDPv4".to_string());
        let shm = || Some("SHM".to_string());
        let all = format!("/a: {{ scope: s, {UDP} }}\n/b: {{ scope: s, {UDP} }}\n");
        assert_eq!(transports(&all, Some("SHM")), (udp(), EnvSource::Launch));
        // One node's own is not.
        let one = format!("/a: {{ scope: s, {UDP} }}\n/b: {{ scope: s }}\n");
        assert_eq!(transports(&one, Some("SHM")), (shm(), EnvSource::Shell));
        assert_eq!(transports(&one, None), (None, EnvSource::Shell));
        // Nor is it asked of a composable, which has its container's.
        let inside = format!("/box: {{ scope: s, {UDP} }}\n/b: {{ scope: s, container: /box }}\n");
        assert_eq!(transports(&inside, None), (udp(), EnvSource::Launch));
        // An unset for all is the launch file's too.
        let unset = "/a: { scope: s, env_unset: [FASTDDS_BUILTIN_TRANSPORTS] }\n";
        assert_eq!(transports(unset, Some("SHM")), (None, EnvSource::Launch));
        assert_eq!(transports("{}", Some("SHM")), (shm(), EnvSource::Shell));
    }

    #[test]
    fn only_a_value_that_means_something_else_is_a_difference() {
        let made = |yaml: &str, transports: Option<&str>| {
            let mut m = SystemModel::default();
            m.meta.middleware_env = record(&nodes(yaml), |v| {
                (v == VARS[1])
                    .then(|| transports.map(str::to_string))
                    .flatten()
            });
            m
        };
        let m = made("/a: { scope: s }\n", Some("UDPv4"));
        let here = |var: &'static str, value: &'static str| {
            move |v: &str| (v == var).then(|| value.to_string())
        };
        assert!(differences(&m, here(VARS[1], "UDPv4")).is_empty());
        let lost = differences(&m, |_| None);
        assert!(
            lost.len() == 1 && lost[0].starts_with("FASTDDS_BUILTIN_TRANSPORTS is unset here"),
            "{lost:?}"
        );
        // Unset is the default RMW.
        let m = made("/a: { scope: s }\n", None);
        assert!(differences(&m, here(VARS[0], "rmw_fastrtps_cpp")).is_empty());
        assert_eq!(
            differences(&m, here(VARS[0], "rmw_cyclonedds_cpp")).len(),
            1
        );
        // The launch file's own value holds wherever it runs.
        let m = made(&format!("/a: {{ scope: s, {UDP} }}\n"), None);
        assert!(differences(&m, |_| None).is_empty());
        // An older model records nothing.
        assert!(differences(&SystemModel::default(), here(VARS[1], "SHM")).is_empty());
    }
}
