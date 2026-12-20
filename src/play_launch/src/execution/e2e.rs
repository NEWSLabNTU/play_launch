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
        let id = data_id(v)
            .ok_or_else(|| format!("topic '{topic}': Data ID must be an integer 0..=0xFFFF"))?;
        if let Some(other) = seen.insert(id, topic) {
            return Err(format!(
                "Data ID {id:#06x} is given to both '{other}' and '{topic}'"
            ));
        }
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
}
