//! Which topics are protected, under which Data ID.
//!
//! ```yaml
//! companion_prefix: /si/e2e        # optional, this is the default
//! topics:
//!   /planning/scenario_planning/trajectory: 0x0101
//!   /localization/kinematic_state: 0x0103
//! ```
//!
//! A topic is named as the publisher resolves it (namespace and remaps
//! applied, a leading `/`). Its companion is `<companion_prefix><topic>`.
//! The file is read once per process, from `PLAY_LAUNCH_E2E_CONFIG`.

use std::collections::{BTreeMap, HashMap};

pub const DEFAULT_PREFIX: &str = "/si/e2e";

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Config {
    pub companion_prefix: String,
    /// Resolved topic name -> Data ID.
    pub topics: HashMap<String, u16>,
}

#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Raw {
    #[serde(default)]
    companion_prefix: Option<String>,
    topics: BTreeMap<String, serde_yaml_ng::Value>,
}

impl Config {
    pub fn parse(text: &str) -> Result<Self, String> {
        let raw: Raw = serde_yaml_ng::from_str(text).map_err(|e| e.to_string())?;
        let companion_prefix = raw
            .companion_prefix
            .unwrap_or_else(|| DEFAULT_PREFIX.to_string());
        if !companion_prefix.starts_with('/') || companion_prefix.ends_with('/') {
            return Err(format!(
                "companion_prefix '{companion_prefix}' must start with '/' and not end with one"
            ));
        }
        let mut topics = HashMap::new();
        let mut seen: HashMap<u16, String> = HashMap::new();
        for (topic, value) in raw.topics {
            if !topic.starts_with('/') {
                return Err(format!(
                    "topic '{topic}' is not a resolved name (no leading '/')"
                ));
            }
            let id = data_id(&value).ok_or_else(|| {
                format!("topic '{topic}': Data ID must be an integer 0..=0xFFFF, got {value:?}")
            })?;
            if let Some(other) = seen.insert(id, topic.clone()) {
                return Err(format!(
                    "Data ID {id:#06x} is given to both '{other}' and '{topic}'"
                ));
            }
            topics.insert(topic, id);
        }
        Ok(Config {
            companion_prefix,
            topics,
        })
    }

    pub fn companion_of(&self, topic: &str) -> String {
        format!("{}{}", self.companion_prefix, topic)
    }
}

/// An integer, or a string holding one in decimal or `0x` hex (YAML 1.2
/// readers differ on whether a bare `0x0101` is an integer).
fn data_id(v: &serde_yaml_ng::Value) -> Option<u16> {
    match v {
        serde_yaml_ng::Value::Number(n) => n.as_u64().and_then(|n| u16::try_from(n).ok()),
        serde_yaml_ng::Value::String(s) => {
            let s = s.trim();
            let n = match s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
                Some(hex) => u64::from_str_radix(hex, 16).ok()?,
                None => s.parse::<u64>().ok()?,
            };
            u16::try_from(n).ok()
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hex_and_decimal_ids_read() {
        let c = Config::parse("topics:\n  /a: 0x0101\n  /b: 260\n  /c: '0x010A'\n").unwrap();
        assert_eq!(c.topics["/a"], 0x0101);
        assert_eq!(c.topics["/b"], 260);
        assert_eq!(c.topics["/c"], 0x010A);
        assert_eq!(c.companion_of("/a"), "/si/e2e/a");
    }

    #[test]
    fn a_prefix_can_be_set() {
        let c = Config::parse("companion_prefix: /e2e\ntopics: {/x: 1}\n").unwrap();
        assert_eq!(c.companion_of("/x"), "/e2e/x");
    }

    #[test]
    fn mistakes_are_refused() {
        for (text, want) in [
            ("topics: {x: 1}", "resolved name"),
            ("topics: {/x: 70000}", "0..=0xFFFF"),
            ("topics: {/x: 1, /y: 1}", "given to both"),
            ("topic: {/x: 1}", "unknown field"),
            ("companion_prefix: e2e\ntopics: {/x: 1}", "must start"),
        ] {
            let e = Config::parse(text).unwrap_err();
            assert!(e.contains(want), "{text}: {e}");
        }
    }
}
