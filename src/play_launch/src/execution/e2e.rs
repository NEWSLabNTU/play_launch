//! E2E protection for stock publishers: the `e2e` config section.
//!
//! ```yaml
//! e2e:
//!   config: e2e_topics.yaml     # topic -> Data ID; relative to the --config file
//!   library: /path/libplay_launch_e2e.so   # optional; found like the interceptor
//! ```
//!
//! play_launch does not frame anything itself. It puts
//! `libplay_launch_e2e.so` (crate `src/play_launch_e2e`) into every node's
//! and container's `LD_PRELOAD`, AFTER the interceptor's, and names the
//! topic table in `PLAY_LAUNCH_E2E_CONFIG`. The library then gives each
//! publisher of a listed topic a companion publisher on the same node and
//! frames every message it sends (Data ID, counter, length, wall-clock
//! timestamp, CRC, CDR). An `isolated` container's composables inherit both
//! variables through its fork and exec.
//!
//! The order matters: each preload calls the next definition of a hooked
//! symbol, so with the interceptor first it observes the original publisher
//! and never sees the companions, which therefore cannot trip
//! `graph-deviation-runtime` or an endpoint allowlist.
//!
//! A configured section is a promise to a receiver, so failing to keep it
//! refuses the launch: a topic table that does not parse, or a library that
//! cannot be found, is an error before anything is spawned.
//!
//! The contract states the same thing (rlm v0.3.63): `topics.<t>.e2e:
//! { data_id }`, carried as `companion` by the target's platform file.
//! [`with_model`] adds every such topic of the model to the table, so a
//! launch whose contracts protect a topic needs no `e2e:` section at all;
//! with one, the two must agree on each Data ID they both state. The table
//! the run used is written to `<log dir>/e2e_topics.yaml`.

use std::{
    collections::{BTreeMap, HashMap, HashSet},
    path::{Path, PathBuf},
};

use eyre::{Result, WrapErr, bail};
use serde::Deserialize;

pub const SO_NAME: &str = "libplay_launch_e2e.so";
pub const CONFIG_ENV: &str = "PLAY_LAUNCH_E2E_CONFIG";

/// The `e2e:` section of `--config`.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct E2eSettings {
    /// The library's topic table. Relative paths are taken from the
    /// directory of the `--config` file.
    pub config: PathBuf,
    /// The library. Default: `$PLAY_LAUNCH_E2E_SO`, then `../lib` beside the
    /// running binary, then the crate's build directory.
    #[serde(default)]
    pub library: Option<PathBuf>,
}

/// What a run injects, resolved and checked.
#[derive(Debug, Clone)]
pub struct E2eInjection {
    pub library: PathBuf,
    pub config: PathBuf,
    pub topics: usize,
}

/// The topic table, read the way the library reads it, so a mistake stops
/// the launch here rather than leaving every process unprotected.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Table {
    #[serde(default)]
    companion_prefix: Option<String>,
    topics: BTreeMap<String, serde_yaml_ng::Value>,
    // The receiving side's (`docs/design/e2e-receiver.md`), carried through.
    #[serde(default)]
    receiver: Option<serde_yaml_ng::Value>,
    #[serde(default)]
    status_topic: Option<String>,
    #[serde(default)]
    match_wait: Option<serde_yaml_ng::Value>,
}

/// A duration with a unit, as the library reads one (`50ms`, `200us`, a
/// bare `0`).
fn is_duration(v: &serde_yaml_ng::Value) -> bool {
    match v {
        serde_yaml_ng::Value::Number(n) => n.as_f64() == Some(0.0),
        serde_yaml_ng::Value::String(s) => {
            let s = s.trim();
            let Some(i) = s.find(|c: char| c.is_ascii_alphabetic()) else {
                return false;
            };
            let (num, unit) = s.split_at(i);
            matches!(unit, "ns" | "us" | "ms" | "s")
                && num
                    .trim()
                    .parse::<f64>()
                    .is_ok_and(|n| n.is_finite() && n >= 0.0)
        }
        _ => false,
    }
}

/// A topic's entry: a Data ID, or `{ data_id, max_latency, match_wait }`.
fn entry_id(v: &serde_yaml_ng::Value) -> Result<u16, String> {
    let serde_yaml_ng::Value::Mapping(m) = v else {
        return data_id(v).ok_or_else(|| "Data ID must be an integer 0..=0xFFFF".to_string());
    };
    let mut id = None;
    for (k, val) in m {
        match k.as_str() {
            Some("data_id") => {
                id = Some(
                    data_id(val)
                        .ok_or_else(|| "Data ID must be an integer 0..=0xFFFF".to_string())?,
                )
            }
            Some(key @ ("max_latency" | "match_wait")) => {
                if !is_duration(val) {
                    return Err(format!(
                        "{key}: expected a duration with a unit (50ms, 200us)"
                    ));
                }
            }
            _ => {
                return Err(format!(
                    "unknown key {k:?} (expected data_id, max_latency, match_wait)"
                ));
            }
        }
    }
    id.ok_or_else(|| "data_id is required".to_string())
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

/// Check a topic table; the number of protected topics.
pub fn check_table(text: &str) -> Result<usize, String> {
    let t: Table = serde_yaml_ng::from_str(text).map_err(|e| e.to_string())?;
    if let Some(p) = &t.companion_prefix
        && (!p.starts_with('/') || p.ends_with('/'))
    {
        return Err(format!(
            "companion_prefix '{p}' must start with '/' and not end with one"
        ));
    }
    let mut seen: HashMap<u16, &str> = HashMap::new();
    for (topic, v) in &t.topics {
        if !topic.starts_with('/') {
            return Err(format!(
                "topic '{topic}' is not a resolved name (no leading '/')"
            ));
        }
        let id = entry_id(v).map_err(|e| format!("topic '{topic}': {e}"))?;
        if let Some(other) = seen.insert(id, topic) {
            return Err(format!(
                "Data ID {id:#06x} is given to both '{other}' and '{topic}'"
            ));
        }
    }
    if let Some(r) = &t.receiver
        && !matches!(r, serde_yaml_ng::Value::Bool(_))
        && !matches!(r.as_str(), Some("on" | "off"))
    {
        return Err(format!("receiver: expected on or off, got {r:?}"));
    }
    if let Some(st) = &t.status_topic
        && !st.is_empty()
        && (!st.starts_with('/') || st.ends_with('/'))
    {
        return Err(format!(
            "status_topic '{st}' must start with '/' and not end with one"
        ));
    }
    if let Some(w) = &t.match_wait
        && !is_duration(w)
    {
        return Err("match_wait: expected a duration with a unit (50ms, 200us)".into());
    }
    let distinct: HashSet<&String> = t.topics.keys().collect();
    Ok(distinct.len())
}

fn find_library(explicit: Option<&Path>) -> Option<PathBuf> {
    if let Some(p) = explicit {
        return p.exists().then(|| p.to_path_buf());
    }
    if let Ok(p) = std::env::var("PLAY_LAUNCH_E2E_SO") {
        let p = PathBuf::from(p);
        if p.exists() {
            return Some(p);
        }
    }
    if let Ok(exe) = std::env::current_exe()
        && let Some(dir) = exe.parent()
    {
        let c = dir.join("../lib").join(SO_NAME);
        if c.exists() {
            return Some(c);
        }
    }
    let dev = PathBuf::from("src/play_launch_e2e/target/release").join(SO_NAME);
    dev.exists().then_some(dev)
}

/// Resolve the section: the table's path against the `--config` file's
/// directory, the table checked, the library found. `None` without a
/// section.
pub fn resolve(
    settings: Option<&E2eSettings>,
    config_file: Option<&Path>,
) -> Result<Option<E2eInjection>> {
    let Some(s) = settings else { return Ok(None) };
    let base = config_file
        .and_then(Path::parent)
        .map(Path::to_path_buf)
        .unwrap_or_default();
    let config = if s.config.is_absolute() {
        s.config.clone()
    } else {
        base.join(&s.config)
    };
    let config = std::path::absolute(&config).unwrap_or(config);
    let text = std::fs::read_to_string(&config)
        .wrap_err_with(|| format!("e2e.config: cannot read {}", config.display()))?;
    let topics = match check_table(&text) {
        Ok(n) => n,
        Err(e) => bail!("e2e.config {}: {e}", config.display()),
    };
    let Some(library) = find_library(s.library.as_deref()) else {
        bail!(
            "e2e is configured but {} was not found ({}); without it no topic would be \
             protected, so the launch is refused",
            SO_NAME,
            match &s.library {
                Some(p) => format!("e2e.library: {}", p.display()),
                None => "searched $PLAY_LAUNCH_E2E_SO, ../lib beside the binary and \
                         src/play_launch_e2e/target/release; build it with `just build-e2e`"
                    .to_string(),
            }
        );
    };
    let library = std::path::absolute(&library).unwrap_or(library);
    Ok(Some(E2eInjection {
        library,
        config,
        topics,
    }))
}

/// The tightest `max_latency` the model's subscribers of `topic` state, in
/// ms: what makes a frame late at the receiver
/// (`docs/design/e2e-receiver.md`). The table holds one bound per topic, so
/// the strictest subscriber's is the one every receiver of the topic uses.
pub fn model_max_latency_ms(
    model: &ros_launch_manifest_model::SystemModel,
    topic: &str,
) -> Option<f64> {
    let wiring = model.structure.topics.get(topic)?;
    wiring
        .subscribers
        .iter()
        .filter_map(|r| model.contracts.sub_endpoints.get(r)?.max_latency_ms)
        .reduce(f64::min)
}

/// The topics the model protects (rlm v0.3.63), as `(FQN, Data ID)`. A
/// protected topic play_launch cannot carry refuses the launch: `native`
/// names the transport's own header, which a stock ROS 2 publisher does not
/// have, and no carrier means the platform file never said how (`check`
/// reports it as `e2e-carrier-unstated`).
pub fn model_topics(
    model: &ros_launch_manifest_model::SystemModel,
) -> Result<BTreeMap<String, u16>> {
    use ros_launch_manifest_model::E2eCarrier;
    let mut out = BTreeMap::new();
    for (topic, tc) in &model.contracts.topics {
        let Some(e) = tc.e2e else { continue };
        match e.carrier {
            Some(E2eCarrier::Companion) => {
                out.insert(topic.clone(), e.data_id);
            }
            Some(E2eCarrier::Native) => bail!(
                "topic '{topic}' is E2E protected with carrier `native`, which play_launch \
                 cannot realize: a stock ROS 2 publisher has no E2E header of its own. State \
                 `carrier: companion` in this target's platform file \
                 (`realization.topics.{topic}.e2e`)"
            ),
            None => bail!(
                "topic '{topic}' is E2E protected and the platform file states no carrier \
                 for it; state `realization: {{ topics: {{ {topic}: {{ e2e: {{ carrier: \
                 companion }} }} }} }}` in this target's platform file"
            ),
        }
    }
    Ok(out)
}

/// Refuse, before anything is written, a run whose contracts protect a
/// topic it cannot keep: the checks of [`with_model`] that need no log
/// directory.
pub fn preflight(
    configured: Option<&E2eInjection>,
    model: &ros_launch_manifest_model::SystemModel,
) -> Result<()> {
    let topics = model_topics(model)?;
    if !topics.is_empty() && configured.is_none() && find_library(None).is_none() {
        bail!(
            "the contracts protect {} topic(s) with E2E (`topics.<t>.e2e`) but {} was not \
             found (searched $PLAY_LAUNCH_E2E_SO, ../lib beside the binary and \
             src/play_launch_e2e/target/release); without it no topic would be protected, \
             so the launch is refused",
            topics.len(),
            SO_NAME
        );
    }
    Ok(())
}

/// The injection a run uses: the `e2e:` section's, with every topic the
/// model protects added (see the module doc). The merged table is written to
/// `log_dir/e2e_topics.yaml`. `None` when neither protects anything.
pub fn with_model(
    configured: Option<E2eInjection>,
    model: &ros_launch_manifest_model::SystemModel,
    log_dir: &Path,
) -> Result<Option<E2eInjection>> {
    let from_model = model_topics(model)?;
    if from_model.is_empty() {
        return Ok(configured);
    }
    let (mut table, library) = match &configured {
        Some(c) => {
            let text = std::fs::read_to_string(&c.config)
                .wrap_err_with(|| format!("e2e.config: cannot read {}", c.config.display()))?;
            let t: Table = serde_yaml_ng::from_str(&text)
                .wrap_err_with(|| format!("e2e.config {}", c.config.display()))?;
            (t, c.library.clone())
        }
        None => {
            let Some(lib) = find_library(None) else {
                bail!(
                    "the contracts protect {} topic(s) with E2E (`topics.<t>.e2e`) but {} \
                     was not found (searched $PLAY_LAUNCH_E2E_SO, ../lib beside the binary \
                     and src/play_launch_e2e/target/release); without it no topic would be \
                     protected, so the launch is refused",
                    from_model.len(),
                    SO_NAME
                );
            };
            (
                Table {
                    companion_prefix: None,
                    topics: BTreeMap::new(),
                    receiver: None,
                    status_topic: None,
                    match_wait: None,
                },
                std::path::absolute(&lib).unwrap_or(lib),
            )
        }
    };
    for (topic, id) in &from_model {
        match table.topics.get(topic).map(entry_id) {
            Some(Ok(have)) if have != *id => bail!(
                "topic '{topic}': the e2e config gives Data ID {have:#06x} and the contract \
                 {id:#06x}; a receiver checks one, so they must agree"
            ),
            Some(Ok(_)) => {}
            _ => {
                // The contract's subscribers say when a frame is late.
                let entry = match model_max_latency_ms(model, topic) {
                    Some(ms) => {
                        let mut m = serde_yaml_ng::Mapping::new();
                        m.insert("data_id".into(), u64::from(*id).into());
                        m.insert("max_latency".into(), format!("{ms}ms").into());
                        serde_yaml_ng::Value::Mapping(m)
                    }
                    None => serde_yaml_ng::Value::from(u64::from(*id)),
                };
                table.topics.insert(topic.clone(), entry);
            }
        }
    }
    let mut doc = serde_yaml_ng::Mapping::new();
    if let Some(p) = &table.companion_prefix {
        doc.insert("companion_prefix".into(), p.clone().into());
    }
    let topics: serde_yaml_ng::Mapping = table
        .topics
        .iter()
        .map(|(k, v)| (k.clone().into(), v.clone()))
        .collect();
    doc.insert("topics".into(), serde_yaml_ng::Value::Mapping(topics));
    if let Some(r) = &table.receiver {
        doc.insert("receiver".into(), r.clone());
    }
    if let Some(st) = &table.status_topic {
        doc.insert("status_topic".into(), st.clone().into());
    }
    if let Some(w) = &table.match_wait {
        doc.insert("match_wait".into(), w.clone());
    }
    let mut text = String::from(
        "# Written by play_launch: the e2e config's table and the\n# topics the contracts protect.\n",
    );
    text.push_str(&serde_yaml_ng::to_string(&doc).wrap_err("e2e table")?);
    let topics = check_table(&text).map_err(|e| eyre::eyre!("e2e table: {e}"))?;
    let config = log_dir.join("e2e_topics.yaml");
    std::fs::write(&config, &text)
        .wrap_err_with(|| format!("cannot write {}", config.display()))?;
    let config = std::path::absolute(&config).unwrap_or(config);
    Ok(Some(E2eInjection {
        library,
        config,
        topics,
    }))
}

/// Add the library to one process's environment, after whatever
/// `LD_PRELOAD` it already carries (the interceptor's).
pub fn inject(env: &mut HashMap<String, String>, e2e: &E2eInjection) {
    let lib = e2e.library.display().to_string();
    let preload = match env.get("LD_PRELOAD") {
        Some(existing) if !existing.is_empty() => format!("{existing}:{lib}"),
        _ => lib,
    };
    env.insert("LD_PRELOAD".to_string(), preload);
    env.insert(CONFIG_ENV.to_string(), e2e.config.display().to_string());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_table_is_checked_as_the_library_reads_it() {
        assert_eq!(
            check_table("topics:\n  /a: 0x0101\n  /b: '0x0102'\n"),
            Ok(2)
        );
        for (text, want) in [
            ("topics: {a: 1}", "resolved name"),
            ("topics: {/a: 70000}", "0..=0xFFFF"),
            ("topics: {/a: 1, /b: 1}", "given to both"),
            ("topic: {/a: 1}", "unknown field"),
            ("companion_prefix: x\ntopics: {/a: 1}", "must start"),
            ("topics: {/a: {max_latency: 5ms}}", "data_id is required"),
            ("topics: {/a: {data_id: 1, deadline: 5ms}}", "unknown key"),
            ("topics: {/a: {data_id: 1, match_wait: 5}}", "with a unit"),
            ("topics: {/a: 1}\nreceiver: maybe", "on or off"),
            ("topics: {/a: 1}\nmatch_wait: soon", "with a unit"),
            ("topics: {/a: 1}\nstatus_topic: e2e", "must start"),
        ] {
            let e = check_table(text).unwrap_err();
            assert!(e.contains(want), "{text}: {e}");
        }
    }

    #[test]
    fn the_library_goes_after_the_interceptor() {
        let e2e = E2eInjection {
            library: PathBuf::from("/l/e2e.so"),
            config: PathBuf::from("/c/t.yaml"),
            topics: 1,
        };
        let mut env = HashMap::from([("LD_PRELOAD".to_string(), "/l/icpt.so".to_string())]);
        inject(&mut env, &e2e);
        assert_eq!(env["LD_PRELOAD"], "/l/icpt.so:/l/e2e.so");
        assert_eq!(env[CONFIG_ENV], "/c/t.yaml");
        let mut bare = HashMap::new();
        inject(&mut bare, &e2e);
        assert_eq!(bare["LD_PRELOAD"], "/l/e2e.so");
    }

    fn model_with(
        topics: &[(&str, u16, Option<ros_launch_manifest_model::E2eCarrier>)],
    ) -> ros_launch_manifest_model::SystemModel {
        let mut m = ros_launch_manifest_model::SystemModel::default();
        for (t, id, carrier) in topics {
            m.contracts.topics.insert(
                t.to_string(),
                ros_launch_manifest_model::TopicContract {
                    e2e: Some(ros_launch_manifest_model::E2eContract {
                        data_id: *id,
                        carrier: *carrier,
                    }),
                    ..Default::default()
                },
            );
        }
        m
    }

    #[test]
    fn the_contracts_protected_topics_join_the_table() {
        use ros_launch_manifest_model::E2eCarrier::{Companion, Native};
        let dir = tempfile::tempdir().unwrap();
        let table = dir.path().join("t.yaml");
        std::fs::write(&table, "companion_prefix: /x\ntopics: {/a: 1}\n").unwrap();
        let configured = E2eInjection {
            library: PathBuf::from("/l/e2e.so"),
            config: table.clone(),
            topics: 1,
        };
        let m = model_with(&[("/a", 1, Some(Companion)), ("/b", 0x0102, Some(Companion))]);
        let r = with_model(Some(configured.clone()), &m, dir.path())
            .unwrap()
            .unwrap();
        assert_eq!(r.topics, 2);
        assert_eq!(r.library, PathBuf::from("/l/e2e.so"));
        let text = std::fs::read_to_string(&r.config).unwrap();
        assert!(text.contains("companion_prefix: /x"), "{text}");
        assert!(text.contains("/b: 258"), "{text}");
        // A model protecting nothing leaves the section as it was.
        let none = with_model(Some(configured.clone()), &model_with(&[]), dir.path())
            .unwrap()
            .unwrap();
        assert_eq!(none.config, table);
        // Disagreement, `native` and no carrier refuse.
        for (m, want) in [
            (model_with(&[("/a", 2, Some(Companion))]), "must agree"),
            (model_with(&[("/c", 3, Some(Native))]), "cannot realize"),
            (model_with(&[("/c", 3, None)]), "no carrier"),
        ] {
            let e = with_model(Some(configured.clone()), &m, dir.path())
                .unwrap_err()
                .to_string();
            assert!(e.contains(want), "{want}: {e}");
        }
    }

    #[test]
    fn a_missing_library_refuses_the_launch() {
        let dir = tempfile::tempdir().unwrap();
        let table = dir.path().join("t.yaml");
        std::fs::write(&table, "topics: {/a: 1}\n").unwrap();
        let s = E2eSettings {
            config: PathBuf::from("t.yaml"),
            library: Some(dir.path().join("absent.so")),
        };
        let cfg = dir.path().join("play.yaml");
        let e = resolve(Some(&s), Some(&cfg)).unwrap_err().to_string();
        assert!(e.contains("refused"), "{e}");
        let lib = dir.path().join("e2e.so");
        std::fs::write(&lib, b"").unwrap();
        let s = E2eSettings {
            config: PathBuf::from("t.yaml"),
            library: Some(lib),
        };
        let r = resolve(Some(&s), Some(&cfg)).unwrap().unwrap();
        assert_eq!(r.config, table);
        assert_eq!(r.topics, 1);
    }

    #[test]
    fn the_receiver_s_settings_are_read_and_carried_through() {
        assert_eq!(
            check_table(
                "topics:\n  /a: { data_id: 0x0101, max_latency: 50ms, match_wait: 100us }\n  /b: 2\nreceiver: off\nstatus_topic: ''\nmatch_wait: 0\n"
            ),
            Ok(2)
        );
        let dir = tempfile::tempdir().unwrap();
        let table = dir.path().join("t.yaml");
        std::fs::write(
            &table,
            "topics: {/a: {data_id: 1, match_wait: 100us}}\nmatch_wait: 300us\nreceiver: on\n",
        )
        .unwrap();
        let configured = E2eInjection {
            library: PathBuf::from("/l/e2e.so"),
            config: table,
            topics: 1,
        };
        // /b is protected by the contract, and its two subscribers state
        // 80 ms and 50 ms: the table carries the tighter.
        let mut m = model_with(&[(
            "/b",
            0x0102,
            Some(ros_launch_manifest_model::E2eCarrier::Companion),
        )]);
        m.structure.topics.insert(
            "/b".into(),
            ros_launch_manifest_model::TopicWiring {
                subscribers: vec!["/n1/in".into(), "/n2/in".into()],
                ..Default::default()
            },
        );
        for (r, ms) in [("/n1/in", 80.0), ("/n2/in", 50.0)] {
            m.contracts.sub_endpoints.insert(
                r.into(),
                ros_launch_manifest_model::SubContract {
                    max_latency_ms: Some(ms),
                    ..Default::default()
                },
            );
        }
        let r = with_model(Some(configured), &m, dir.path())
            .unwrap()
            .unwrap();
        let text = std::fs::read_to_string(&r.config).unwrap();
        assert_eq!(check_table(&text), Ok(2), "{text}");
        let doc: serde_yaml_ng::Value = serde_yaml_ng::from_str(&text).unwrap();
        assert_eq!(
            doc["topics"]["/b"]["max_latency"].as_str(),
            Some("50ms"),
            "{text}"
        );
        assert_eq!(
            doc["topics"]["/a"]["match_wait"].as_str(),
            Some("100us"),
            "{text}"
        );
        assert_eq!(doc["match_wait"].as_str(), Some("300us"), "{text}");
        assert_eq!(doc["receiver"].as_str(), Some("on"), "{text}");
    }
}
