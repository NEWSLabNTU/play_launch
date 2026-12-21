//! The topic table, `PLAY_LAUNCH_E2E_CONFIG`:
//!
//! ```yaml
//! companion_prefix: /si/e2e      # optional, the default
//! topics:
//!   /chatter: 0x0101             # a Data ID: hex, decimal, or a quoted hex string
//!   /cmd: { data_id: 0x0102, max_latency: 50ms, match_wait: 100us }
//! receiver: on                   # optional: on (default) | off
//! status_topic: /si/e2e_status   # optional, the default; "" turns it off
//! match_wait: 200us              # optional, the default for every topic
//! ```
//!
//! The sending side reads `companion_prefix` and each topic's Data ID; the
//! receiving side (`docs/design/e2e-receiver.md`) reads the rest.
//! `max_latency` is what makes a frame late; without it a frame is late only
//! when the receiver's clock is unknown. Durations take `ns`, `us`, `ms` or
//! `s`.

use std::collections::{BTreeMap, HashMap};

pub const DEFAULT_PREFIX: &str = "/si/e2e";
pub const DEFAULT_STATUS_TOPIC: &str = "/si/e2e_status";
/// How long a take waits for its frame when nothing says otherwise.
pub const DEFAULT_MATCH_WAIT_NS: u64 = 200_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TopicSpec {
    pub data_id: u16,
    pub max_latency_ns: Option<u64>,
    pub match_wait_ns: Option<u64>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Config {
    pub companion_prefix: String,
    pub topics: HashMap<String, TopicSpec>,
    pub receiver: bool,
    /// `None` when turned off.
    pub status_topic: Option<String>,
    pub match_wait_ns: u64,
}

#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Raw {
    #[serde(default)]
    companion_prefix: Option<String>,
    topics: BTreeMap<String, serde_yaml_ng::Value>,
    #[serde(default)]
    receiver: Option<serde_yaml_ng::Value>,
    #[serde(default)]
    status_topic: Option<String>,
    #[serde(default)]
    match_wait: Option<serde_yaml_ng::Value>,
}

impl Config {
    pub fn parse(text: &str) -> Result<Self, String> {
        let raw: Raw = serde_yaml_ng::from_str(text).map_err(|e| e.to_string())?;
        let companion_prefix = raw
            .companion_prefix
            .unwrap_or_else(|| DEFAULT_PREFIX.to_string());
        check_name("companion_prefix", &companion_prefix)?;
        let mut topics = HashMap::new();
        let mut seen: HashMap<u16, String> = HashMap::new();
        for (topic, value) in raw.topics {
            if !topic.starts_with('/') {
                return Err(format!(
                    "topic '{topic}' is not a resolved name (no leading '/')"
                ));
            }
            let spec = topic_spec(&value).map_err(|e| format!("topic '{topic}': {e}"))?;
            if let Some(other) = seen.insert(spec.data_id, topic.clone()) {
                return Err(format!(
                    "Data ID {:#06x} is given to both '{other}' and '{topic}'",
                    spec.data_id
                ));
            }
            topics.insert(topic, spec);
        }
        let receiver = match &raw.receiver {
            None => true,
            Some(v) => {
                switch(v).ok_or_else(|| format!("receiver: expected on or off, got {v:?}"))?
            }
        };
        let status_topic = match raw.status_topic {
            None => Some(DEFAULT_STATUS_TOPIC.to_string()),
            Some(s) if s.is_empty() => None,
            Some(s) => {
                check_name("status_topic", &s)?;
                Some(s)
            }
        };
        let match_wait_ns = match &raw.match_wait {
            None => DEFAULT_MATCH_WAIT_NS,
            Some(v) => duration_ns(v).map_err(|e| format!("match_wait: {e}"))?,
        };
        Ok(Config {
            companion_prefix,
            topics,
            receiver,
            status_topic,
            match_wait_ns,
        })
    }

    pub fn companion_of(&self, topic: &str) -> String {
        format!("{}{}", self.companion_prefix, topic)
    }

    /// How long a take of a topic with `spec` waits for its frame.
    pub fn match_wait_of(&self, spec: &TopicSpec) -> u64 {
        spec.match_wait_ns.unwrap_or(self.match_wait_ns)
    }
}

fn check_name(key: &str, name: &str) -> Result<(), String> {
    if !name.starts_with('/') || name.ends_with('/') {
        return Err(format!(
            "{key} '{name}' must start with '/' and not end with one"
        ));
    }
    Ok(())
}

fn switch(v: &serde_yaml_ng::Value) -> Option<bool> {
    match v {
        serde_yaml_ng::Value::Bool(b) => Some(*b),
        serde_yaml_ng::Value::String(s) => match s.as_str() {
            "on" => Some(true),
            "off" => Some(false),
            _ => None,
        },
        _ => None,
    }
}

fn topic_spec(v: &serde_yaml_ng::Value) -> Result<TopicSpec, String> {
    let serde_yaml_ng::Value::Mapping(m) = v else {
        return Ok(TopicSpec {
            data_id: data_id(v)
                .ok_or_else(|| format!("Data ID must be an integer 0..=0xFFFF, got {v:?}"))?,
            max_latency_ns: None,
            match_wait_ns: None,
        });
    };
    let mut spec = TopicSpec {
        data_id: 0,
        max_latency_ns: None,
        match_wait_ns: None,
    };
    let mut has_id = false;
    for (k, val) in m {
        match k.as_str() {
            Some("data_id") => {
                spec.data_id = data_id(val)
                    .ok_or_else(|| format!("Data ID must be an integer 0..=0xFFFF, got {val:?}"))?;
                has_id = true;
            }
            Some("max_latency") => {
                spec.max_latency_ns =
                    Some(duration_ns(val).map_err(|e| format!("max_latency: {e}"))?)
            }
            Some("match_wait") => {
                spec.match_wait_ns = Some(duration_ns(val).map_err(|e| format!("match_wait: {e}"))?)
            }
            _ => {
                return Err(format!(
                    "unknown key {k:?} (expected data_id, max_latency, match_wait)"
                ));
            }
        }
    }
    if !has_id {
        return Err("data_id is required".into());
    }
    Ok(spec)
}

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

/// A duration with a unit (`ns`, `us`, `ms`, `s`); a bare `0` is accepted.
pub fn duration_ns(v: &serde_yaml_ng::Value) -> Result<u64, String> {
    let text = match v {
        serde_yaml_ng::Value::String(s) => s.trim().to_string(),
        serde_yaml_ng::Value::Number(n) if n.as_f64() == Some(0.0) => return Ok(0),
        _ => {
            return Err(format!(
                "expected a duration with a unit (50ms, 200us), got {v:?}"
            ));
        }
    };
    let split = text
        .find(|c: char| c.is_ascii_alphabetic())
        .ok_or_else(|| format!("'{text}' has no unit (ns, us, ms, s)"))?;
    let (num, unit) = text.split_at(split);
    let num: f64 = num
        .trim()
        .parse()
        .map_err(|_| format!("'{text}' is not a number and a unit"))?;
    let scale = match unit {
        "ns" => 1.0,
        "us" => 1e3,
        "ms" => 1e6,
        "s" => 1e9,
        _ => return Err(format!("'{text}': unknown unit '{unit}' (ns, us, ms, s)")),
    };
    if !num.is_finite() || num < 0.0 {
        return Err(format!("'{text}' must be a non-negative duration"));
    }
    Ok((num * scale).round() as u64)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hex_and_decimal_ids_read() {
        let c = Config::parse("topics:\n  /a: 0x0101\n  /b: 260\n  /c: '0x010A'\n").unwrap();
        assert_eq!(c.topics["/a"].data_id, 0x0101);
        assert_eq!(c.topics["/b"].data_id, 260);
        assert_eq!(c.topics["/c"].data_id, 0x010A);
        assert_eq!(c.companion_of("/a"), "/si/e2e/a");
        assert!(c.receiver);
        assert_eq!(c.status_topic.as_deref(), Some(DEFAULT_STATUS_TOPIC));
        assert_eq!(c.match_wait_ns, DEFAULT_MATCH_WAIT_NS);
    }

    #[test]
    fn a_topic_can_state_its_receiver_bounds() {
        let c = Config::parse(
            "topics:\n  /a: { data_id: 0x0102, max_latency: 50ms, match_wait: 100us }\n  /b: 3\nmatch_wait: 1.5ms\nreceiver: off\nstatus_topic: ''\n",
        )
        .unwrap();
        let a = c.topics["/a"];
        assert_eq!(
            (a.data_id, a.max_latency_ns, a.match_wait_ns),
            (0x0102, Some(50_000_000), Some(100_000))
        );
        assert_eq!(c.match_wait_of(&a), 100_000);
        assert_eq!(c.match_wait_of(&c.topics["/b"]), 1_500_000);
        assert!(!c.receiver);
        assert_eq!(c.status_topic, None);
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
            ("topics: {/x: {max_latency: 5ms}}", "data_id is required"),
            ("topics: {/x: {data_id: 1, deadline: 5ms}}", "unknown key"),
            ("topics: {/x: {data_id: 1, max_latency: 5}}", "with a unit"),
            ("topics: {/x: 1}\nmatch_wait: 5 parsecs", "unknown unit"),
            ("topics: {/x: 1}\nreceiver: maybe", "on or off"),
        ] {
            let e = Config::parse(text).unwrap_err();
            assert!(e.contains(want), "{text}: {e}");
        }
    }
}
