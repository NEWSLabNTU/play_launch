//! Error types for the play_launch_parser

use thiserror::Error;

#[derive(Error, Debug)]
pub enum ParseError {
    #[error("XML parsing error: {0}")]
    XmlError(#[from] roxmltree::Error),

    #[error("Missing required attribute '{attribute}' on element '<{element}>'")]
    MissingAttribute { element: String, attribute: String },

    /// `on_exit` with a value other than `shutdown`. Mirrors
    /// `ExecuteProcess.parse`, which compares the literal string and raises
    /// for anything else.
    #[error(
        "Attribute on_exit of Entity {element} expected to be shutdown but got `{value}`. \
         Other on_exit actions not yet supported"
    )]
    UnsupportedOnExit { element: String, value: String },

    #[error("Missing required attribute '{attribute}' on element '<{element}>' in file {file}")]
    MissingAttributeWithContext {
        element: String,
        attribute: String,
        file: String,
    },

    #[error(
        "Type coercion failed for attribute '{attribute}' with value '{value}' (expected {expected_type})"
    )]
    TypeCoercion {
        attribute: String,
        value: String,
        expected_type: &'static str,
    },

    #[error("Unexpected element '<{child}>' in '<{parent}>'")]
    UnexpectedElement { parent: String, child: String },

    /// An attribute no ROS 2 action consumes. Mirrors `launch_xml`'s
    /// `assert_entity_completely_parsed()`, whose message reads
    /// `Unexpected attribute(s) found in `node`: {'machine'}`.
    #[error("Unexpected attribute(s) found in `{element}`: {{{attributes}}}")]
    UnexpectedAttribute {
        element: String,
        /// Comma-separated, sorted, each quoted: `'machine', 'bogus'`.
        attributes: String,
    },

    #[error("Invalid substitution syntax: {0}")]
    InvalidSubstitution(String),

    #[error("Invalid substitution in file {file}: {message}")]
    InvalidSubstitutionWithContext { message: String, file: String },

    #[error("File not found: {0}")]
    FileNotFound(String),

    #[error("IO error: {0}")]
    IoError(#[from] std::io::Error),

    /// A file the parser had to read could not be read, named (#0088). The
    /// bare `IoError` above carries no path, so a dead include read as
    /// `No such file or directory (os error 2)` and nothing else.
    #[error("Cannot read {path}: {source}")]
    FileRead {
        path: String,
        #[source]
        source: std::io::Error,
    },

    /// An `<include>` names a file that does not exist (#0088). Worded with
    /// the path and the including file, which `launch`'s own
    /// `FileNotFoundError` names only the first of.
    #[error("Included launch file not found: {file} (included from {includer})")]
    IncludeNotFound { file: String, includer: String },

    /// A composable node's parameter file does not exist (#0089).
    /// `LoadComposableNodes` opens each file to build the request, so
    /// `ros2 launch` fails here with `FileNotFoundError`; a plain node's
    /// missing file is only a warning there, and here.
    #[error(
        "Parameter file not found: {file} ({kind} '{node}'). ros2 launch fails on it too: {why}"
    )]
    ParamFileNotFound {
        file: String,
        /// `composable node` or `node`.
        kind: &'static str,
        node: String,
        /// Why launch opens this file (and so fails), where a plain node's
        /// missing file is only a warning.
        why: &'static str,
    },

    /// A composable node's parameter file has a mapping key that is not a
    /// string (`11:`, `true:`, `1.5:`, `~:`) in a section the node takes.
    /// rcl reads such a key as its text when a plain node is given the file
    /// with `--params-file`, but `LoadComposableNodes` builds the request
    /// through launch_ros's `normalize_parameter_dict`, which takes each key
    /// as substitutions and raises `TypeError: 'int' object is not iterable`.
    /// The parser used to drop the key silently. Boxed: the variant would
    /// otherwise make every `ParseError` result large.
    #[error("{0}")]
    ParamFileKey(Box<ParamFileKey>),

    #[error(
        "Maximum include depth ({max}) exceeded at '{file}'. This may indicate a non-circular but excessively deep include chain."
    )]
    MaxIncludeDepthExceeded { max: usize, file: String },

    /// Cyclic include chain (only raised when `ParseOptions.strict_includes` is
    /// `true`; the default behavior is to log a warning and skip the cycle).
    /// `chain` is the existing include stack rendered as `a → b → c`; `file` is
    /// the canonicalized path that closes the cycle.
    #[error("Cyclic include detected: '{file}' is already in the include chain ({chain} → {file})")]
    CircularInclude { file: String, chain: String },

    #[error("Python error: {0}")]
    PythonError(String),

    /// A launch action refused while executing, with the action's own
    /// message — `<autoware_node>`'s unknown `mode` or unregistered
    /// component (#0095), which upstream raises as `RuntimeError`.
    #[error("{action}: {message}")]
    ActionFailed { action: String, message: String },

    /// A tag that is no stock `launch`/`launch_ros` action and that this
    /// parser does not implement. `launch`'s frontend refuses it too
    /// (`Unrecognized entity of the type: X`) unless a launch extension
    /// registers it — and then dropping it would silently lose what it
    /// starts (#0095).
    #[error(
        "Unrecognized entity of the type: {action} (in {file}). It is no ROS 2 launch action; \
         if a launch extension provides it, the Rust parser does not implement it — \
         re-run with --parser python, which runs the extension"
    )]
    UnknownAction { action: String, file: String },

    /// An `<include>` did not pass an argument the included file declares
    /// without a default. Mirrors `launch`'s `IncludeLaunchDescription.execute`,
    /// which checks the include's OWN launch arguments — a value that merely
    /// exists in the parent's scope does not count — and reads
    /// `Included launch description missing required argument 'x'
    /// (description: 'y'), given: [a, b]`. Issue 0029.
    #[error(
        "Included launch description missing required argument '{name}' (description: '{description}'), given: [{given}] — in {file}"
    )]
    MissingIncludeArgument {
        name: String,
        description: String,
        /// The include's own argument names, comma-separated, in order.
        given: String,
        /// The included file.
        file: String,
    },

    /// A `.launch.py` declared an argument with no default that nothing set.
    /// Worded as launch's `DeclareLaunchArgument.execute` words it. Issue 0030.
    #[error(
        "Required launch argument '{name}' (description: '{description}') was not provided — in {file}"
    )]
    RequiredArgumentNotProvided {
        name: String,
        description: String,
        file: String,
    },
}

// `impl From<pyo3::PyErr>` used to live here. It was the last pyo3 reference in
// core outside `python/`, and it bought one `?` (0897 W2). The variant stays —
// reporting a Python failure is core's business; knowing pyo3's error TYPE is
// not.

#[derive(Error, Debug)]
pub enum SubstitutionError {
    #[error("Undefined variable: '{0}'. Did you forget to declare it with <arg> or <let>?")]
    UndefinedVariable(String),

    #[error(
        "Undefined environment variable: '{0}'. Make sure the variable is set in your environment."
    )]
    UndefinedEnvVar(String),

    #[error("Package '{0}' not found. Ensure the package is installed and sourced.")]
    PackageNotFound(String),

    #[error("Invalid substitution: {0}")]
    InvalidSubstitution(String),

    #[error("Command execution failed: {0}")]
    CommandFailed(String),
}

impl From<GenerationError> for ParseError {
    fn from(e: GenerationError) -> Self {
        match e {
            GenerationError::ParamFileNotFound { file, node } => ParseError::ParamFileNotFound {
                file,
                kind: "node",
                node,
                why: "`allow_substs=\"true\"` opens the file to substitute in it",
            },
            // Its message, once: the blanket `IoError(io::Error::other(e
            // .to_string()))` read `IO error: IO error: ...`.
            GenerationError::IoError(msg) => ParseError::IoError(std::io::Error::other(msg)),
            other => ParseError::IoError(std::io::Error::other(other.to_string())),
        }
    }
}

#[derive(Error, Debug)]
pub enum GenerationError {
    #[error("Substitution error: {0}")]
    Substitution(#[from] SubstitutionError),

    #[error("Package not found: {0}")]
    PackageNotFound(String),

    #[error("Executable not found: {0}")]
    ExecutableNotFound(String),

    #[error("IO error: {0}")]
    IoError(String),

    /// A parameter file launch opens (`allow_substs="true"`) does not exist.
    #[error("Parameter file not found: {file} (node '{node}')")]
    ParamFileNotFound { file: String, node: String },
}

impl ParseError {
    /// The launch tree names a file that does not exist: a defect of the
    /// launch file, never a parser limitation, so no hint should send the
    /// reader to the other parser (#0088).
    pub fn is_missing_file(&self) -> bool {
        match self {
            ParseError::FileNotFound(_)
            | ParseError::IncludeNotFound { .. }
            | ParseError::ParamFileNotFound { .. } => true,
            ParseError::FileRead { source, .. } | ParseError::IoError(source) => {
                source.kind() == std::io::ErrorKind::NotFound
            }
            // A `.launch.py`'s own `open()` of a missing file, or a mock's.
            ParseError::PythonError(msg) => msg.contains("FileNotFoundError"),
            _ => false,
        }
    }
}

pub type Result<T> = std::result::Result<T, ParseError>;

/// What [`ParseError::ParamFileKey`] names.
#[derive(Debug)]
pub struct ParamFileKey {
    pub file: String,
    /// The node's fully-qualified name, with a leading `/`.
    pub node: String,
    /// The dotted parameter name the key would make.
    pub key: String,
    /// The key as YAML renders it (`~` reads back as `null`).
    pub leaf: String,
    /// `integer`, `float`, `boolean`, `null`, ...
    pub key_type: &'static str,
    /// Python's type name in the error launch raises.
    pub py_type: &'static str,
}

impl std::fmt::Display for ParamFileKey {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "Parameter file {} (composable node '{}'): the key `{}` is a YAML {}, not a string. \
             ros2 launch fails on it too: a LoadNode request is built by launch_ros's \
             normalize_parameter_dict, which raises `TypeError: '{}' object is not iterable`. \
             Quote the key ('{}': ...) to name the parameter `{}`.",
            self.file, self.node, self.key, self.key_type, self.py_type, self.leaf, self.key
        )
    }
}
