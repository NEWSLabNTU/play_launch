//! `--missing-packages collect` (play_launch #386): record every package a
//! launch tree locates and that is not installed, instead of stopping at the
//! first one.
//!
//! # How a missing package travels
//!
//! In collect mode a package-locating substitution (`$(find-pkg-share x)`,
//! `$(find-pkg-prefix x)`, `$(exec-in-pkg e x)`, and the `.launch.py`
//! stand-ins that perform through them) records `x` on the launch context's
//! collector and returns a PLACEHOLDER path under [`PLACEHOLDER_ROOT`]
//! instead of failing. Nothing ever guesses a real path for it:
//!
//! * an include whose resolved path is a placeholder is skipped, and the
//!   reference that produced it is marked [`Skipped::Include`] (its subtree
//!   is not evaluated);
//! * anywhere else the placeholder text stays in the value it was
//!   substituted into ([`Skipped::Value`]): a parameter file path, an
//!   argument, a command line.
//!
//! Conditions are evaluated as usual, so a substitution inside an `if=` that
//! is false is never performed and never recorded.
//!
//! # Why the collector lives on the `LaunchContext`
//!
//! The Python half is a separate shared object that statically links this
//! crate, so it has its own copies of every static and thread-local. A global
//! collector would not see what the `.launch.py` half recorded. The context
//! is what already crosses: the mode crosses in
//! [`crate::exchange::ContextState::collect_missing_packages`], and what the
//! Python half recorded comes back in
//! [`crate::exchange::Produced::unresolved_packages`] (C ABI 18).

use serde::{Deserialize, Serialize};
use std::sync::{Arc, Mutex};

/// What a missing package does to a resolve.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum MissingPackages {
    /// Fail at the first package that is not installed (the default, and the
    /// behaviour before #386).
    #[default]
    Error,
    /// Record each one and keep going; see the module documentation.
    Collect,
}

/// What was not evaluated because a package is missing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Skipped {
    /// An include whose path depended on the package: its subtree was skipped.
    Include,
    /// A value that depended on it holds a placeholder.
    Value,
}

/// One place a missing package was asked for.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UnresolvedPackageRef {
    /// The package that was not found.
    pub package: String,
    /// The launch file the reference was evaluated in (absolute), when known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub file: Option<String>,
    /// The 1-based line of the element, where the frontend knows it (XML).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub line: Option<u32>,
    /// The parser's scope id (an index into the scope table) of the launch
    /// file the reference was evaluated in. Stamped as includes return, the
    /// way captures are.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scope: Option<usize>,
    /// What was not evaluated because of it.
    pub skipped: Skipped,
}

/// The collector a launch context carries in collect mode. Shared, so a
/// context's clones (and the IR's child contexts) record into one list.
pub type Collector = Arc<Mutex<Vec<UnresolvedPackageRef>>>;

/// The root of every placeholder path. Absolute, so a relative-include join
/// leaves it alone, and named so that a reader who meets it in a value knows
/// what it is.
pub const PLACEHOLDER_ROOT: &str = "/play_launch-unresolved-package";

/// The placeholder install prefix of `package`.
pub fn placeholder_prefix(package: &str) -> String {
    format!("{PLACEHOLDER_ROOT}/{package}")
}

/// The placeholder share directory of `package`: `<prefix>/share/<package>`,
/// the same shape as a real one, so `find_package_prefix`'s two `parent()`s
/// and a `$(find-pkg-share x)/launch/a.launch.xml` both keep working.
pub fn placeholder_share(package: &str) -> String {
    format!("{}/share/{package}", placeholder_prefix(package))
}

/// The missing package a path names, if it is a placeholder: it must START
/// with [`PLACEHOLDER_ROOT`]. Callers ask only in collect mode
/// ([`crate::substitution::context::LaunchContext::placeholder_package`]),
/// so the default mode never treats a path specially.
pub fn placeholder_package(value: &str) -> Option<&str> {
    let rest = value.strip_prefix(PLACEHOLDER_ROOT)?.strip_prefix('/')?;
    let package = rest.split('/').next()?;
    (!package.is_empty()).then_some(package)
}

/// Drop exact repeats, keeping the first of each. A substitution can be
/// performed more than once for one element (a node's parameter files are
/// read by two passes), and that is one reference, not two.
pub fn dedup(refs: Vec<UnresolvedPackageRef>) -> Vec<UnresolvedPackageRef> {
    let mut out: Vec<UnresolvedPackageRef> = Vec::with_capacity(refs.len());
    for r in refs {
        if !out.contains(&r) {
            out.push(r);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_placeholder_names_its_package() {
        assert_eq!(placeholder_package(&placeholder_share("abc")), Some("abc"));
        assert_eq!(
            placeholder_package(&format!("{}/config/p.yaml", placeholder_share("abc"))),
            Some("abc")
        );
        // Anchored: only a path that IS a placeholder.
        assert_eq!(
            placeholder_package(&format!("--x={}", placeholder_prefix("q"))),
            None
        );
        assert_eq!(
            placeholder_package(&format!("/home{}", placeholder_prefix("q"))),
            None
        );
        assert_eq!(placeholder_package("/opt/ros/humble/share/abc"), None);
        assert_eq!(placeholder_package(PLACEHOLDER_ROOT), None);
    }

    #[test]
    fn the_prefix_is_two_levels_above_the_share() {
        let share = placeholder_share("p");
        let prefix = std::path::Path::new(&share)
            .parent()
            .and_then(|p| p.parent())
            .unwrap();
        assert_eq!(prefix.to_str().unwrap(), placeholder_prefix("p"));
    }
}
