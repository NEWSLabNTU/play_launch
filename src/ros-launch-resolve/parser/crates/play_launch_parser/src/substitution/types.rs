//! Substitution types

use crate::{error::SubstitutionError, substitution::context::LaunchContext};
use dashmap::DashMap;
use once_cell::sync::Lazy;
use std::sync::atomic::{AtomicBool, Ordering};

/// Global flag controlling whether `$(command ...)` substitutions are blocked.
/// Default: false (allowed with warning). Set to true via `block_command_substitution(true)`.
///
/// # Security
/// `$(command)` executes arbitrary shell commands. Use `--block-commands` to
/// reject them entirely when parsing untrusted launch files.
static BLOCK_COMMANDS: AtomicBool = AtomicBool::new(false);

/// Block or allow `$(command ...)` substitution execution.
/// When blocked, the parser returns an error on any `$(command)`.
/// When allowed (default), commands execute with a security warning.
pub fn block_command_substitution(block: bool) {
    BLOCK_COMMANDS.store(block, Ordering::Relaxed);
}

/// Error handling mode for command substitutions
#[derive(Debug, Clone, PartialEq, Default)]
pub enum CommandErrorMode {
    /// Fail on any error (default)
    #[default]
    Strict,
    /// Log stderr as warning but continue (return stdout)
    Warn,
    /// Ignore stderr output
    Ignore,
    /// Return stderr together with stdout
    Capture,
}

/// Substitution enum representing different types of substitutions
#[derive(Debug, Clone, PartialEq)]
pub enum Substitution {
    /// Plain text (no substitution)
    Text(String),
    /// $(var name) - Launch configuration variable (name can contain nested substitutions)
    LaunchConfiguration(Vec<Substitution>),
    /// $(env VAR [default]) - Environment variable with optional default
    EnvironmentVariable {
        name: Vec<Substitution>,
        default: Option<Vec<Substitution>>,
    },
    /// $(optenv VAR [default]) - Optional environment variable (returns empty string if not set)
    OptionalEnvironmentVariable {
        name: Vec<Substitution>,
        default: Option<Vec<Substitution>>,
    },
    /// $(command cmd [error_mode]) - Execute shell command and capture output
    Command {
        cmd: Vec<Substitution>,
        error_mode: CommandErrorMode,
    },
    /// $(find-pkg-share package_name) - Find ROS 2 package share directory
    FindPackageShare(Vec<Substitution>),
    /// $(dirname) - Directory of the current launch file
    Dirname,
    /// $(filename) - ABSOLUTE PATH of the current launch file.
    ///
    /// Not the basename, which is what this used to return. In ROS 2 the
    /// frontend token `filename` is `ThisLaunchFile`
    /// (`@expose_substitution('filename')` in
    /// `launch/substitutions/this_launch_file.py`), whose `perform` returns
    /// `context.locals.current_launch_file_path` — the same absolute path
    /// `ThisLaunchFile()` gives a `.launch.py`. There is no second concept
    /// and no `$(this-launch-file)` token to add: the two spellings are one
    /// substitution class (issue 0041).
    Filename,
    /// $(anon name) - Generate anonymous unique name
    Anon(Vec<Substitution>),
    /// $(eval expr) - Evaluate simple expression
    Eval(Vec<Substitution>),
    /// Every other substitution `launch`'s frontends expose, by name, with
    /// its arguments: `var` with a default, `find-pkg-prefix`, `find-exec`,
    /// `exec-in-pkg`, `file-content`, `if`, `equals`, `not-equals`, `not`,
    /// `and`, `or`, `any`, `all`, `param`, `launch_log_dir`.
    Call {
        name: String,
        args: Vec<Vec<Substitution>>,
    },
}

impl Substitution {
    /// Resolve substitution to string value
    pub fn resolve(&self, context: &LaunchContext) -> Result<String, SubstitutionError> {
        match self {
            Substitution::Text(s) => Ok(s.clone()),
            Substitution::LaunchConfiguration(name_subs) => {
                let name = resolve_substitutions(name_subs, context)?;
                // Use lenient resolution to allow variables with unresolved nested substitutions
                // This is important for static parsing where not all packages may be available
                context
                    .get_configuration_lenient(&name)
                    .ok_or(SubstitutionError::UndefinedVariable(name))
            }
            Substitution::EnvironmentVariable { name, default } => {
                let name_str = resolve_substitutions(name, context)?;
                // launch's `context.environment`: what launch set, else
                // nothing when it unset the variable (an `<unset_env>` hides
                // an inherited value too, #0085), else the launcher's own.
                context
                    .resolve_environment_variable(&name_str)
                    .ok_or(())
                    .or_else(|_| {
                        if let Some(default_subs) = default {
                            resolve_substitutions(default_subs, context)
                        } else {
                            Err(SubstitutionError::UndefinedEnvVar(name_str))
                        }
                    })
            }
            Substitution::OptionalEnvironmentVariable { name, default } => {
                // Never errors - returns default or empty string if not set
                let name_str = resolve_substitutions(name, context)?;
                // As `$(env)` above: an unset variable reads as unset.
                Ok(context
                    .resolve_environment_variable(&name_str)
                    .unwrap_or_else(|| {
                        if let Some(default_subs) = default {
                            resolve_substitutions(default_subs, context)
                                .unwrap_or_else(|_| String::new())
                        } else {
                            String::new()
                        }
                    }))
            }
            Substitution::Command { cmd, error_mode } => {
                let cmd_str = resolve_substitutions(cmd, context)?;
                execute_command(&cmd_str, error_mode)
            }
            Substitution::FindPackageShare(package_subs) => {
                let package_name = resolve_substitutions(package_subs, context)?;
                locate_package_share(&package_name, context)
            }
            Substitution::Dirname => context
                .current_dir()
                .and_then(|p| p.to_str().map(String::from))
                .ok_or_else(|| {
                    SubstitutionError::InvalidSubstitution(
                        "dirname: no current file set".to_string(),
                    )
                }),
            Substitution::Filename => context
                .current_file()
                .and_then(|p| p.to_str().map(String::from))
                .ok_or_else(|| {
                    SubstitutionError::InvalidSubstitution(
                        "filename: no current file set".to_string(),
                    )
                }),
            Substitution::Anon(name_subs) => {
                // `AnonName`: `<name>_<host>_<pid>_<random>` with `.`, `-` and
                // `:` made `_`, computed ONCE per name for the launch —
                // `$(anon x)` twice is the same name twice.
                let name = resolve_substitutions(name_subs, context)?;
                let mut names = ANON_NAMES.lock().unwrap_or_else(|e| e.into_inner());
                Ok(names
                    .entry(name.clone())
                    .or_insert_with(|| {
                        let host = std::fs::read_to_string("/proc/sys/kernel/hostname")
                            .map(|h| h.trim().to_string())
                            .unwrap_or_else(|_| "localhost".to_string());
                        let random: u64 = rand::random::<u64>() >> 1;
                        format!("{name}_{host}_{}_{random}", std::process::id())
                            .replace(['.', '-', ':'], "_")
                    })
                    .clone())
            }
            Substitution::Eval(expr_subs) => {
                // The argument's quotes were consumed by the grammar; what is
                // left is exactly the Python `launch` evaluates.
                let expr = resolve_substitutions(expr_subs, context)?;
                super::eval::evaluate_python(&expr)
            }
            Substitution::Call { name, args } => resolve_call(name, args, context),
        }
    }
}

/// Common ROS 2 distribution names, tried as fallback when `ROS_DISTRO` is unset.
/// Releases newest first; Rolling last, since it is the development branch.
pub const KNOWN_ROS_DISTROS: &[&str] = &[
    "lyrical", "kilted", "jazzy", "iron", "humble", "galactic", "foxy", "rolling",
];

/// Global package resolution cache
///
/// Thread-safe, lock-free reads, bounded by actual ROS packages.
/// Expected size: ~50 packages × ~200 bytes/entry = ~10KB total.
static PACKAGE_CACHE: Lazy<DashMap<String, String>> = Lazy::new(DashMap::new);

/// `$(anon name)` values already computed, by name.
static ANON_NAMES: Lazy<std::sync::Mutex<std::collections::HashMap<String, String>>> =
    Lazy::new(Default::default);

/// Find ROS 2 package share directory with caching
pub fn find_package_share(package_name: &str) -> Option<String> {
    // Fast path: Check cache (lock-free read)
    if let Some(entry) = PACKAGE_CACHE.get(package_name) {
        log::trace!("Package cache hit: {}", package_name);
        return Some(entry.value().clone());
    }

    log::debug!("Package cache miss: {}", package_name);

    // Slow path: Expensive filesystem lookup
    let result = find_package_share_uncached(package_name)?;

    // Cache result
    PACKAGE_CACHE.insert(package_name.to_string(), result.clone());
    Some(result)
}

/// Find ROS 2 package share directory (uncached implementation).
///
/// The way `ament_index_python.get_package_share_directory` -- and so
/// `ros2 launch` -- finds it: the FIRST prefix on `AMENT_PREFIX_PATH`, in
/// order, that registers the package in its ament resource index. Overlays
/// come first there, so an overlay's copy of a package wins over the
/// underlay's. This used to try `/opt/ros/<distro>` before
/// `AMENT_PREFIX_PATH`, which made the ROS install shadow every overlay: with
/// Autoware 1.5.0 under /opt/autoware and an older apt copy of
/// `autoware_vehicle_velocity_converter` under /opt/ros/humble, a launch got
/// the apt param file (no `frame_id`) beside the 1.5.0 binary, and the node
/// aborted (2026-10-10).
///
/// Only an unsourced environment (no `AMENT_PREFIX_PATH`) falls back to
/// guessing `/opt/ros/<distro>`.
fn find_package_share_uncached(package_name: &str) -> Option<String> {
    if let Ok(prefix_path) = std::env::var("AMENT_PREFIX_PATH") {
        return ament_package_prefix(&prefix_path, package_name)
            .map(|prefix| format!("{}/share/{}", prefix, package_name));
    }

    // Unsourced: try ROS_DISTRO, then the common distributions.
    let distros = std::env::var("ROS_DISTRO")
        .into_iter()
        .chain(KNOWN_ROS_DISTROS.iter().map(|d| d.to_string()));
    for distro in distros {
        let share_path = format!("/opt/ros/{}/share/{}", distro, package_name);
        if std::path::Path::new(&share_path).exists() {
            return Some(share_path);
        }
    }

    None
}

/// The first prefix on `prefix_path` (an `AMENT_PREFIX_PATH` value) whose
/// ament resource index registers `package_name`, as `ament_index` decides it.
pub fn ament_package_prefix(prefix_path: &str, package_name: &str) -> Option<String> {
    prefix_path
        .split(':')
        .filter(|p| !p.is_empty())
        .find(|prefix| {
            std::path::Path::new(prefix)
                .join("share/ament_index/resource_index/packages")
                .join(package_name)
                .exists()
        })
        .map(String::from)
}

/// Execute shell command and capture output.
///
/// # Security
/// This function executes arbitrary shell commands. Gated behind the
/// `ALLOW_COMMANDS` flag — returns an error when disabled.
/// Disable with `block_command_substitution(true)` or `--block-commands` CLI flag.
/// Timeout for `$(command ...)` substitutions (seconds).
const COMMAND_TIMEOUT_SECS: u32 = 30;

/// Grace period before SIGKILL after SIGTERM on timeout (seconds).
const COMMAND_KILL_AFTER_SECS: u32 = 5;

fn execute_command(cmd: &str, error_mode: &CommandErrorMode) -> Result<String, SubstitutionError> {
    use std::process::Command;

    if BLOCK_COMMANDS.load(Ordering::Relaxed) {
        return Err(SubstitutionError::CommandFailed(format!(
            "$(command {}) blocked: command substitutions are disabled via --block-commands.",
            cmd
        )));
    }
    log::warn!(
        "Executing $(command {}) — command substitutions run arbitrary shell commands. \
         Use --block-commands to reject them.",
        cmd
    );

    // Use shlex::split() for POSIX shell-style word splitting, matching ROS 2's
    // Command substitution which uses Python's shlex.split() + subprocess.run(list).
    // This correctly handles quoted arguments, e.g.:
    //   'xacro /path/to/file arg:=val'  →  ["xacro", "/path/to/file", "arg:=val"]
    let args = shlex::split(cmd.trim()).ok_or_else(|| {
        SubstitutionError::CommandFailed(format!(
            "Failed to parse command '{}': unclosed quote",
            cmd
        ))
    })?;
    if args.is_empty() {
        return Err(SubstitutionError::CommandFailed(format!(
            "Empty command in $(command {})",
            cmd
        )));
    }

    // Wrap with `timeout` to prevent indefinite hangs (e.g., xacro on missing files).
    // `timeout` handles cleanup: SIGTERM after COMMAND_TIMEOUT_SECS, SIGKILL after
    // COMMAND_KILL_AFTER_SECS grace period. Exit code 124 = timed out.
    // `output()` drains pipes correctly, avoiding deadlocks.
    let mut command = Command::new("timeout");
    command
        .arg(format!("--kill-after={}", COMMAND_KILL_AFTER_SECS))
        .arg(COMMAND_TIMEOUT_SECS.to_string())
        .args(&args);
    let spawn_err = |e: std::io::Error| {
        SubstitutionError::CommandFailed(format!("Failed to execute '{}': {}", cmd, e))
    };
    let output = if *error_mode == CommandErrorMode::Capture {
        // `stderr=subprocess.STDOUT`: one stream, interleaved as written.
        use std::io::Read;
        let (mut reader, writer) = std::io::pipe().map_err(spawn_err)?;
        let mut child = command
            .stdout(writer.try_clone().map_err(spawn_err)?)
            .stderr(writer)
            .spawn()
            .map_err(spawn_err)?;
        // The command's own copies of the write end must be the only ones
        // left, or the read below never sees EOF.
        drop(command);
        let mut merged = Vec::new();
        reader.read_to_end(&mut merged).map_err(spawn_err)?;
        let status = child.wait().map_err(spawn_err)?;
        std::process::Output {
            status,
            stdout: merged,
            stderr: Vec::new(),
        }
    } else {
        command.output().map_err(spawn_err)?
    };

    // Exit code 124 = timeout killed the command
    if output.status.code() == Some(124) {
        return Err(SubstitutionError::CommandFailed(format!(
            "$(command {}) timed out after {}s",
            cmd, COMMAND_TIMEOUT_SECS
        )));
    }

    let stdout = String::from_utf8_lossy(&output.stdout).into_owned();
    let stderr = String::from_utf8_lossy(&output.stderr).into_owned();

    // `Command.perform`: a non-zero exit is always a failure; stderr output
    // from a successful command is a failure, a warning, ignored or kept,
    // per `on_stderr`. The output is returned AS IS — trailing newline
    // included — which is what `launch` substitutes.
    if !output.status.success() {
        let mut msg = format!("executed command failed. Command: {cmd}");
        if !stderr.is_empty() {
            msg.push_str(&format!("\nCaptured stderr output: {stderr}"));
        }
        return Err(SubstitutionError::CommandFailed(msg));
    }
    if !stderr.is_empty() {
        let msg = format!(
            "executed command showed stderr output. Command: {cmd}\nCaptured stderr output:\n{stderr}"
        );
        match error_mode {
            CommandErrorMode::Strict => return Err(SubstitutionError::CommandFailed(msg)),
            CommandErrorMode::Warn => log::warn!("{msg}"),
            CommandErrorMode::Ignore => {}
            CommandErrorMode::Capture => return Ok(format!("{stdout}{stderr}")),
        }
    }
    Ok(stdout)
}

/// `launch`'s boolean coercion for `if`, `not`, `and`, `or`, `any`, `all`.
fn to_bool(name: &str, value: &str) -> Result<bool, SubstitutionError> {
    match value.trim().to_lowercase().as_str() {
        "true" | "1" => Ok(true),
        "false" | "0" => Ok(false),
        _ => Err(SubstitutionError::InvalidSubstitution(format!(
            "{name}: '{value}' is not a boolean"
        ))),
    }
}

fn bool_str(b: bool) -> String {
    if b { "true" } else { "false" }.to_string()
}

/// `$(find-pkg-share package)` in `context`: the share directory, else —
/// in `--missing-packages collect` mode (#386) — a recorded placeholder, else
/// [`SubstitutionError::PackageNotFound`].
pub fn locate_package_share(
    package: &str,
    context: &LaunchContext,
) -> Result<String, SubstitutionError> {
    if let Some(share) = find_package_share(package) {
        return Ok(share);
    }
    if context.record_missing_package(package) {
        log::warn!("Package '{package}' not found; recorded (--missing-packages collect)");
        return Ok(crate::missing_packages::placeholder_share(package));
    }
    Err(SubstitutionError::PackageNotFound(package.to_string()))
}

/// `$(find-pkg-prefix package)` in `context`, as [`locate_package_share`].
pub fn locate_package_prefix(
    package: &str,
    context: &LaunchContext,
) -> Result<String, SubstitutionError> {
    if let Some(prefix) = find_package_prefix(package) {
        return Ok(prefix);
    }
    if context.record_missing_package(package) {
        log::warn!("Package '{package}' not found; recorded (--missing-packages collect)");
        return Ok(crate::missing_packages::placeholder_prefix(package));
    }
    Err(SubstitutionError::PackageNotFound(package.to_string()))
}

/// The package's install prefix, the way `ament_index` finds it.
pub fn find_package_prefix(package: &str) -> Option<String> {
    let share = find_package_share(package)?;
    std::path::Path::new(&share)
        .parent()?
        .parent()
        .and_then(|p| p.to_str().map(String::from))
}

fn resolve_call(
    name: &str,
    args: &[Vec<Substitution>],
    context: &LaunchContext,
) -> Result<String, SubstitutionError> {
    let arg = |i: usize| resolve_substitutions(&args[i], context);
    match name {
        // `$(var name default)`: the default when the configuration is unset.
        "var" => {
            let var = arg(0)?;
            match context.get_configuration_lenient(&var) {
                Some(v) => Ok(v),
                None => arg(1),
            }
        }
        "find-pkg-prefix" => {
            let pkg = arg(0)?;
            locate_package_prefix(&pkg, context)
        }
        // `FindExecutable`: `shutil.which`, the first EXECUTABLE match on
        // `PATH`. A non-executable file of the same name earlier on `PATH` is
        // skipped there, so it is skipped here too.
        "find-exec" => {
            let exe = arg(0)?;
            std::env::var_os("PATH")
                .and_then(|paths| {
                    std::env::split_paths(&paths)
                        .map(|dir| dir.join(&exe))
                        .find(|p| is_executable_file(p))
                })
                .and_then(|p| p.to_str().map(String::from))
                .ok_or_else(|| {
                    SubstitutionError::InvalidSubstitution(format!(
                        "executable '{exe}' not found on the PATH"
                    ))
                })
        }
        // `ExecutableInPackage(executable, package)`: `<prefix>/lib/<package>/<executable>`.
        "exec-in-pkg" => {
            let exe = arg(0)?;
            let pkg = arg(1)?;
            let prefix = locate_package_prefix(&pkg, context)?;
            let path = std::path::Path::new(&prefix)
                .join("lib")
                .join(&pkg)
                .join(&exe);
            // A missing package's placeholder (#386) stays a placeholder.
            if path.is_file() || context.placeholder_package(&prefix).is_some() {
                Ok(path.to_string_lossy().into_owned())
            } else {
                Err(SubstitutionError::InvalidSubstitution(format!(
                    "executable '{exe}' not found in package '{pkg}' ({})",
                    path.display()
                )))
            }
        }
        "file-content" => {
            let path = arg(0)?;
            // A missing package's file (#386): its content is unknown, and the
            // placeholder path is what stands in for it.
            if context.placeholder_package(&path).is_some() {
                return Ok(path);
            }
            std::fs::read_to_string(&path).map_err(|e| {
                SubstitutionError::InvalidSubstitution(format!("file-content: {path}: {e}"))
            })
        }
        // `EqualsSubstitution`: booleans and floats compare by value.
        "equals" | "not-equals" => {
            let left = arg(0)?;
            let right = arg(1)?;
            let is_bool =
                |s: &str| matches!(s.to_lowercase().as_str(), "true" | "false" | "1" | "0");
            let truthy = |s: &str| matches!(s.to_lowercase().as_str(), "true" | "1");
            let equal = if is_bool(&left) && is_bool(&right) {
                truthy(&left) == truthy(&right)
            } else if let (Ok(l), Ok(r)) = (left.trim().parse::<f64>(), right.trim().parse::<f64>())
            {
                (l - r).abs() <= 1e-9 * l.abs().max(r.abs())
            } else {
                left == right
            };
            Ok(bool_str(if name == "equals" { equal } else { !equal }))
        }
        "not" => Ok(bool_str(!to_bool(name, &arg(0)?)?)),
        "and" => Ok(bool_str(
            to_bool(name, &arg(0)?)? && to_bool(name, &arg(1)?)?,
        )),
        "or" => Ok(bool_str(
            to_bool(name, &arg(0)?)? || to_bool(name, &arg(1)?)?,
        )),
        "any" | "all" => {
            let mut values = Vec::new();
            for i in 0..args.len() {
                values.push(to_bool(name, &arg(i)?)?);
            }
            Ok(bool_str(if name == "any" {
                values.iter().any(|b| *b)
            } else {
                values.iter().all(|b| *b)
            }))
        }
        "if" => {
            if to_bool(name, &arg(0)?)? {
                arg(1)
            } else if args.len() == 3 {
                arg(2)
            } else {
                Ok(String::new())
            }
        }
        // `launch_ros`'s `Parameter`: a global parameter set by `SetParameter`.
        "param" => {
            let param = arg(0)?;
            context.get_global_parameter(&param).ok_or_else(|| {
                SubstitutionError::InvalidSubstitution(format!(
                    "parameter '{param}' not found (only parameters set with set_parameter \
                     are visible to $(param))"
                ))
            })
        }
        // The launch's log directory: `ROS_LOG_DIR`, else `~/.ros/log`.
        "launch_log_dir" => Ok(std::env::var("ROS_LOG_DIR").unwrap_or_else(|_| {
            format!(
                "{}/.ros/log",
                std::env::var("HOME").unwrap_or_else(|_| "~".to_string())
            )
        })),
        // None of `launch`'s own: a launch extension's (#0099).
        other => perform_extension(other, args, context),
    }
}

/// `$(name arg…)` for a `name` none of `launch`'s own: a launch extension's
/// substitution, which a module the `launch.frontend.launch_extension` entry
/// points name registers with `@expose_substitution(name)` and which `launch`
/// loads before it parses a frontend file (`ceilbot_profiles`'
/// `$(robot-value …)`, #0099). The extension's own class performs it, in the
/// Python half, in this context; its arguments are performed here first,
/// each as the one string `launch` would make of it.
fn perform_extension(
    name: &str,
    args: &[Vec<Substitution>],
    context: &LaunchContext,
) -> Result<String, SubstitutionError> {
    let backend = crate::python_backend::require(
        crate::python_backend::PythonNeed::ExtensionSubstitution,
        &format!("$({name} …)"),
    )
    .map_err(|e| SubstitutionError::InvalidSubstitution(e.to_string()))?;
    let performed = args
        .iter()
        .map(|arg| resolve_substitutions(arg, context))
        .collect::<Result<Vec<_>, _>>()?;
    let state = context.export_state(&crate::exchange::ListSync::default());
    let performed = backend
        .perform_substitution(name, &performed, state)
        .map_err(SubstitutionError::InvalidSubstitution)?;
    // Collect mode (#386): what the extension located and did not find was
    // recorded on the Python half's context; it joins this one's.
    if !performed.unresolved_packages.is_empty() {
        let refs = performed.unresolved_packages;
        context.with_unresolved_packages(|all| all.extend(refs));
    }
    Ok(performed.value)
}

/// Resolve list of substitutions to single string
pub fn resolve_substitutions(
    subs: &[Substitution],
    context: &LaunchContext,
) -> Result<String, SubstitutionError> {
    let mut result = String::new();
    for sub in subs {
        result.push_str(&sub.resolve(context)?);
    }
    Ok(result)
}

/// A regular file with an execute bit set: `shutil.which`'s test
/// (`os.access(path, X_OK)` and not a directory), short of the effective-uid
/// subtlety, which does not change the answer for a file nobody may run.
fn is_executable_file(path: &std::path::Path) -> bool {
    use std::os::unix::fs::PermissionsExt;
    std::fs::metadata(path)
        .map(|m| m.is_file() && m.permissions().mode() & 0o111 != 0)
        .unwrap_or(false)
}

#[cfg(test)]
mod ament_lookup_tests {
    use super::ament_package_prefix;

    fn register(prefix: &std::path::Path, package: &str) {
        let marker = prefix.join("share/ament_index/resource_index/packages");
        std::fs::create_dir_all(&marker).unwrap();
        std::fs::write(marker.join(package), "").unwrap();
        std::fs::create_dir_all(prefix.join("share").join(package)).unwrap();
    }

    /// `ros2 launch` takes the first prefix on AMENT_PREFIX_PATH that
    /// registers the package: the overlay, listed first, wins.
    #[test]
    fn first_registering_prefix_wins() {
        let overlay = tempfile::tempdir().unwrap();
        let underlay = tempfile::tempdir().unwrap();
        register(overlay.path(), "pkg");
        register(underlay.path(), "pkg");
        let path = format!("{}:{}", overlay.path().display(), underlay.path().display());
        assert_eq!(
            ament_package_prefix(&path, "pkg").as_deref(),
            overlay.path().to_str()
        );
    }

    /// A share directory with no index marker is not a package to ament.
    #[test]
    fn unregistered_share_dir_is_skipped() {
        let stray = tempfile::tempdir().unwrap();
        let real = tempfile::tempdir().unwrap();
        std::fs::create_dir_all(stray.path().join("share/pkg")).unwrap();
        register(real.path(), "pkg");
        let path = format!("{}::{}", stray.path().display(), real.path().display());
        assert_eq!(
            ament_package_prefix(&path, "pkg").as_deref(),
            real.path().to_str()
        );
        assert_eq!(ament_package_prefix(&path, "absent"), None);
    }
}

#[cfg(test)]
mod find_exec_tests {
    use super::is_executable_file;
    use std::os::unix::fs::PermissionsExt;

    /// `$(find-exec)` follows `shutil.which`: a file without an execute bit
    /// is not a match, so a non-executable file earlier on `PATH` cannot
    /// shadow the real one.
    #[test]
    fn only_an_executable_regular_file_matches() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("tool");
        std::fs::write(&file, "#!/bin/sh\n").unwrap();
        std::fs::set_permissions(&file, std::fs::Permissions::from_mode(0o644)).unwrap();
        assert!(!is_executable_file(&file), "mode 644 is not executable");
        std::fs::set_permissions(&file, std::fs::Permissions::from_mode(0o755)).unwrap();
        assert!(is_executable_file(&file), "mode 755 is executable");
        assert!(!is_executable_file(dir.path()), "a directory is not");
        assert!(
            !is_executable_file(&dir.path().join("absent")),
            "nor is nothing"
        );
    }
}
