//! What a process starts IN and UNDER, beyond its command line (#0085,
//! #0087): the variables launch unset, the command it runs under
//! (`launch-prefix`), and its working directory (`cwd`).
//!
//! Every frontend resolves these here, at the point the action executes, so
//! the XML, YAML and Python paths agree on launch's rules:
//!
//! - `prefix` given on the action wins. Otherwise launch reads the
//!   `launch-prefix` launch configuration (default empty) and applies it only
//!   when `launch-prefix-filter` (a Python `re.match` pattern, default empty,
//!   which matches everything) matches the basename of the command's first
//!   word — `launch.descriptions.Executable.prepare`.
//! - The prefix is split with `shlex.split` and prepended to the command.
//!   That happens at spawn; here it is kept as text.
//! - `cwd` is the substituted text; launch passes it to the subprocess as is.
//! - The unsets are launch's environment deletions in effect here, minus any
//!   name the process's own environment sets again, and minus any name the
//!   launcher's environment does not have (unsetting it changes nothing).
//! - `sigterm_timeout` / `sigkill_timeout` (#0084): the action's own, else
//!   the launch configuration of the same name, else 5 -- launch's default
//!   is literally `LaunchConfiguration('sigterm_timeout', default=5)`. A
//!   value of 5 is recorded as absent.
//! - `output` (#0112): the action's own, substituted; launch's default,
//!   `log`, is recorded as absent. `OVERRIDE_LAUNCH_PROCESS_OUTPUT` is NOT
//!   applied here: it is the launcher's environment at run time, so the
//!   runner applies it, and a model resolved in one shell runs the same in
//!   another.

use crate::{
    error::SubstitutionError,
    record::ProcessSpawn,
    substitution::{LaunchContext, Substitution, resolve_substitutions},
};

fn invalid(msg: String) -> SubstitutionError {
    SubstitutionError::InvalidSubstitution(msg)
}

/// Whether `launch-prefix-filter` lets the configured prefix apply to
/// `program`. Python's `re.match`: anchored at the start only.
fn prefix_filter_matches(filter: &str, program: &str) -> Result<bool, SubstitutionError> {
    if filter.is_empty() {
        return Ok(true);
    }
    let base = std::path::Path::new(program)
        .file_name()
        .and_then(|b| b.to_str())
        .unwrap_or(program);
    let re = regex::Regex::new(&format!("^(?:{filter})")).map_err(|e| {
        invalid(format!(
            "launch-prefix-filter '{filter}' is not a pattern: {e}"
        ))
    })?;
    Ok(re.is_match(base))
}

/// The prefix launch runs `program` under, as text, or `None` for none.
pub fn resolve_prefix(
    prefix: Option<&[Substitution]>,
    program: &str,
    context: &LaunchContext,
) -> Result<Option<String>, SubstitutionError> {
    let text = match prefix {
        Some(subs) => resolve_substitutions(subs, context)?,
        None => {
            let configured = context
                .get_configuration_lenient("launch-prefix")
                .unwrap_or_default();
            if configured.trim().is_empty() {
                return Ok(None);
            }
            let filter = context
                .get_configuration_lenient("launch-prefix-filter")
                .unwrap_or_default();
            if !prefix_filter_matches(&filter, program)? {
                return Ok(None);
            }
            configured
        }
    };
    let words = shlex::split(&text)
        .ok_or_else(|| invalid(format!("launch-prefix '{text}' has an unbalanced quote")))?;
    Ok((!words.is_empty()).then_some(text))
}

/// The prefix's words, as launch's `shlex.split` gives them.
pub fn prefix_words(prefix: &str) -> Vec<String> {
    shlex::split(prefix).unwrap_or_default()
}

/// `sigterm_timeout=` / `sigkill_timeout=` as an action was given them
/// (#0084), unresolved. `None` falls back to the launch configuration.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct StopTimeouts {
    pub sigterm: Option<Vec<Substitution>>,
    pub sigkill: Option<Vec<Substitution>>,
}

impl StopTimeouts {
    /// Already-resolved text (the Python mocks perform substitutions
    /// themselves).
    pub fn from_resolved(sigterm: Option<String>, sigkill: Option<String>) -> Self {
        Self {
            sigterm: sigterm.map(|t| vec![Substitution::Text(t)]),
            sigkill: sigkill.map(|t| vec![Substitution::Text(t)]),
        }
    }
}

impl StopTimeouts {
    /// Both attributes of an XML process element.
    pub fn from_entity(entity: &crate::xml::XmlEntity) -> crate::error::Result<Self> {
        use crate::xml::Entity as _;
        let attr = |name: &str| -> crate::error::Result<Option<Vec<Substitution>>> {
            entity
                .optional_attr_str(name)?
                .map(|s| crate::substitution::parse_substitutions(&s))
                .transpose()
        };
        Ok(Self {
            sigterm: attr("sigterm_timeout")?,
            sigkill: attr("sigkill_timeout")?,
        })
    }
}

/// launch's default for both timeouts.
pub const DEFAULT_STOP_TIMEOUT: f64 = 5.0;

/// One timeout, as launch reads it: the action's text, else the launch
/// configuration `name`, else 5; then `float(...)`. `None` when it is 5.
pub fn resolve_timeout(
    own: Option<&[Substitution]>,
    name: &str,
    context: &LaunchContext,
) -> Result<Option<f64>, SubstitutionError> {
    let text = match own {
        Some(subs) => resolve_substitutions(subs, context)?,
        None => match context.get_configuration_lenient(name) {
            Some(v) => v,
            None => return Ok(None),
        },
    };
    let secs: f64 = text
        .trim()
        .parse()
        .map_err(|_| invalid(format!("{name} '{text}' is not a number of seconds")))?;
    if !secs.is_finite() || secs < 0.0 {
        return Err(invalid(format!(
            "{name} '{text}' is not a number of seconds"
        )));
    }
    Ok((secs != DEFAULT_STOP_TIMEOUT).then_some(secs))
}

/// launch's `output` as recorded (#0112): trimmed, and `None` for launch's
/// default, `log`, so a process that wrote `output="log"` and one that
/// wrote nothing record the same (the Python dumper sees only the value
/// `ExecuteLocal` holds, which is `log` for both).
pub fn normalize_output(text: &str) -> Option<String> {
    let t = text.trim();
    (!t.is_empty() && t != "log").then(|| t.to_string())
}

/// The action's `output`, substituted and normalized ([`normalize_output`]).
pub fn resolve_output(
    own: Option<&[Substitution]>,
    context: &LaunchContext,
) -> Result<Option<String>, SubstitutionError> {
    Ok(match own {
        Some(subs) => normalize_output(&resolve_substitutions(subs, context)?),
        None => None,
    })
}

/// Everything [`ProcessSpawn`] carries for a process declared here.
///
/// `program` is the command's first word (for `launch-prefix-filter`);
/// `own_env` the names the process's environment sets, which an earlier
/// unset does not remove.
pub fn resolve_spawn<'a>(
    prefix: Option<&[Substitution]>,
    cwd: Option<&[Substitution]>,
    output: Option<&[Substitution]>,
    stop: &StopTimeouts,
    program: &str,
    own_env: impl IntoIterator<Item = &'a str>,
    context: &LaunchContext,
) -> Result<ProcessSpawn, SubstitutionError> {
    let own: std::collections::HashSet<&str> = own_env.into_iter().collect();
    Ok(ProcessSpawn {
        output: resolve_output(output, context)?,
        sigterm_timeout: resolve_timeout(stop.sigterm.as_deref(), "sigterm_timeout", context)?,
        sigkill_timeout: resolve_timeout(stop.sigkill.as_deref(), "sigkill_timeout", context)?,
        shutdown_on_exit_codes: None,
        // Only what the launcher's own environment has: unsetting a name it
        // lacks changes nothing for the process, and the Python dumper, which
        // sees launch's environment rather than its actions, cannot record
        // one either.
        env_unset: context
            .environment_unset()
            .into_iter()
            .filter(|k| !own.contains(k.as_str()) && launcher_has(k))
            .collect(),
        launch_prefix: resolve_prefix(prefix, program, context)?,
        cwd: cwd
            .map(|subs| resolve_substitutions(subs, context))
            .transpose()?,
    })
}

thread_local! {
    /// The launcher's environment as the launch started, while a walk
    /// rewrites the process's own (#0092): the Python frontend keeps
    /// `os.environ` in step with the launch's environment actions, so once an
    /// `UnsetEnvironmentVariable` has run, `std::env` no longer has the name.
    static LAUNCHER_ENV: std::cell::RefCell<Option<std::collections::HashSet<String>>> =
        const { std::cell::RefCell::new(None) };
}

/// Set (or, with `None`, clear) the names the launcher's environment had
/// when the launch started; see [`LAUNCHER_ENV`].
pub fn set_launcher_environment(names: Option<std::collections::HashSet<String>>) {
    LAUNCHER_ENV.with(|e| *e.borrow_mut() = names);
}

/// Whether the launcher's environment, as the launch started, has `name`.
fn launcher_has(name: &str) -> bool {
    LAUNCHER_ENV
        .with(|e| e.borrow().as_ref().map(|names| names.contains(name)))
        .unwrap_or_else(|| std::env::var_os(name).is_some())
}

/// [`resolve_spawn`] for a frontend that has already resolved its values
/// (the Python mocks perform substitutions themselves).
pub fn spawn_from_resolved<'a>(
    prefix: Option<String>,
    cwd: Option<String>,
    output: Option<String>,
    stop: &StopTimeouts,
    program: &str,
    own_env: impl IntoIterator<Item = &'a str>,
    context: &LaunchContext,
) -> Result<ProcessSpawn, SubstitutionError> {
    let subs = prefix.map(|p| vec![Substitution::Text(p)]);
    let cwd = cwd.map(|c| vec![Substitution::Text(c)]);
    let output = output.map(|o| vec![Substitution::Text(o)]);
    resolve_spawn(
        subs.as_deref(),
        cwd.as_deref(),
        output.as_deref(),
        stop,
        program,
        own_env,
        context,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn text(s: &str) -> Vec<Substitution> {
        vec![Substitution::Text(s.to_string())]
    }

    #[test]
    fn an_action_prefix_wins_over_the_configuration() {
        let mut ctx = LaunchContext::new();
        ctx.set_configuration_literal("launch-prefix".into(), "valgrind".into());
        let p = resolve_prefix(Some(&text("env -u DISPLAY")), "/x/talker", &ctx).unwrap();
        assert_eq!(p.as_deref(), Some("env -u DISPLAY"));
    }

    #[test]
    fn the_configuration_applies_when_the_action_gives_none() {
        let mut ctx = LaunchContext::new();
        assert_eq!(resolve_prefix(None, "/x/talker", &ctx).unwrap(), None);
        ctx.set_configuration_literal("launch-prefix".into(), "gdb -ex run --args".into());
        assert_eq!(
            resolve_prefix(None, "/x/talker", &ctx).unwrap().as_deref(),
            Some("gdb -ex run --args")
        );
    }

    /// `re.match(filter, basename(cmd[0]))`: anchored at the start, on the
    /// basename. A filter never applies to an action's own prefix.
    #[test]
    fn the_filter_matches_the_basename_from_its_start() {
        let mut ctx = LaunchContext::new();
        ctx.set_configuration_literal("launch-prefix".into(), "valgrind".into());
        ctx.set_configuration_literal("launch-prefix-filter".into(), "talk".into());
        assert!(resolve_prefix(None, "/x/talker", &ctx).unwrap().is_some());
        assert!(resolve_prefix(None, "/x/listener", &ctx).unwrap().is_none());
        ctx.set_configuration_literal("launch-prefix-filter".into(), "ker".into());
        assert!(resolve_prefix(None, "/x/talker", &ctx).unwrap().is_none());
        assert!(
            resolve_prefix(Some(&text("env")), "/x/talker", &ctx)
                .unwrap()
                .is_some()
        );
    }

    #[test]
    fn an_empty_prefix_is_none_and_an_unbalanced_one_is_an_error() {
        let ctx = LaunchContext::new();
        assert_eq!(resolve_prefix(Some(&text("  ")), "x", &ctx).unwrap(), None);
        assert!(resolve_prefix(Some(&text("env 'A")), "x", &ctx).is_err());
    }

    #[test]
    fn an_unset_the_process_sets_again_is_not_carried() {
        let mut ctx = LaunchContext::new();
        // HOME and PATH are inherited in every test environment.
        ctx.unset_environment_variable("HOME");
        ctx.unset_environment_variable("PATH");
        ctx.unset_environment_variable("PL_NEVER_INHERITED_0085");
        let s = resolve_spawn(
            None,
            None,
            None,
            &StopTimeouts::default(),
            "x",
            ["HOME"],
            &ctx,
        )
        .unwrap();
        assert_eq!(s.env_unset, vec!["PATH".to_string()]);
    }

    /// #0112: `output` is substituted and trimmed; launch's default `log`,
    /// explicit or not, is absent.
    #[test]
    fn output_is_recorded_unless_it_is_launchs_default() {
        let ctx = LaunchContext::new();
        let text = |t: &str| vec![Substitution::Text(t.to_string())];
        let out = |o: Option<&[Substitution]>| resolve_output(o, &ctx).unwrap();
        assert_eq!(out(None), None);
        assert_eq!(out(Some(&text("log"))), None);
        assert_eq!(out(Some(&text(" screen "))), Some("screen".into()));
        assert_eq!(out(Some(&text("own_log"))), Some("own_log".into()));
        let s = resolve_spawn(
            None,
            None,
            Some(&text("both")),
            &StopTimeouts::default(),
            "x",
            [],
            &ctx,
        )
        .unwrap();
        assert_eq!(s.output.as_deref(), Some("both"));
    }

    /// #0084: the action's own timeout wins, else the launch configuration
    /// of the same name, else launch's 5, which is recorded as absent.
    #[test]
    fn a_stop_timeout_is_the_actions_else_the_configurations() {
        let mut ctx = LaunchContext::new();
        let none = StopTimeouts::default();
        let s = resolve_spawn(None, None, None, &none, "x", [], &ctx).unwrap();
        assert_eq!((s.sigterm_timeout, s.sigkill_timeout), (None, None));

        ctx.set_configuration_literal("sigterm_timeout".into(), "12".into());
        let s = resolve_spawn(None, None, None, &none, "x", [], &ctx).unwrap();
        assert_eq!((s.sigterm_timeout, s.sigkill_timeout), (Some(12.0), None));

        let own = StopTimeouts::from_resolved(Some("20".into()), Some("5.0".into()));
        let s = resolve_spawn(None, None, None, &own, "x", [], &ctx).unwrap();
        assert_eq!((s.sigterm_timeout, s.sigkill_timeout), (Some(20.0), None));

        let bad = StopTimeouts::from_resolved(Some("soon".into()), None);
        let e = resolve_spawn(None, None, None, &bad, "x", [], &ctx).unwrap_err();
        assert!(e.to_string().contains("sigterm_timeout 'soon'"), "{e}");
    }
}
