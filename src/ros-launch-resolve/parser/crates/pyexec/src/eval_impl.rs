//! `$(eval …)` — Python evaluation, per the ROS 2 launch specification.
//!
//! Lives here rather than in `substitution/` because it is the only thing in
//! that module that needs an interpreter, and `substitution/` is core (0897 W2).

pub(crate) fn eval_expr_pyo3(
    expr: &str,
) -> Result<String, play_launch_parser::error::SubstitutionError> {
    use pyo3::{prelude::*, types::PyDict};

    // Unescaping happens in `evaluate_expression`, before the delimiter
    // decision that depends on it.

    // Convert ROS-style boolean literals to Python-style before eval.
    // ROS uses lowercase true/false, Python uses True/False.
    // Only replace standalone words (not inside quotes).
    let expr = play_launch_parser::substitution::eval::replace_ros_booleans(expr);
    let expr = expr.as_str();

    // Trim whitespace — Python's compile('eval') rejects leading spaces
    // with IndentationError, even though eval() as a function accepts them.
    let expr = expr.trim();

    log::debug!("Evaluating $(eval {})", expr);

    Python::attach(|py| {
        let expr_cstr = std::ffi::CString::new(expr).map_err(|e| {
            play_launch_parser::error::SubstitutionError::InvalidSubstitution(format!(
                "Expression contains null byte: {}",
                e
            ))
        })?;

        // Build restricted globals — only safe, pure builtins.
        // This prevents __import__, exec, eval, open, compile etc.
        let restricted_builtins = PyDict::new(py);
        for name in [
            "True",
            "False",
            "None",
            "int",
            "float",
            "str",
            "bool",
            "list",
            "tuple",
            "dict",
            "set",
            "len",
            "abs",
            "min",
            "max",
            "round",
            "sorted",
            "reversed",
            "enumerate",
            "zip",
            "map",
            "filter",
            "range",
            "isinstance",
            "type",
            "hasattr",
            "getattr",
            "repr",
            "format",
            "chr",
            "ord",
            "hex",
            "oct",
            "bin",
            "sum",
            "any",
            "all",
            "pow",
            "divmod",
        ] {
            if let Ok(builtin) = py.import("builtins").and_then(|b| b.getattr(name)) {
                let _ = restricted_builtins.set_item(name, builtin);
            }
        }
        let globals = PyDict::new(py);
        let _ = globals.set_item("__builtins__", restricted_builtins);
        // `PythonExpression.perform` evaluates with `math.__dict__` as the
        // locals, so `pi`, `sqrt(...)` and the rest are in scope.
        let locals = py
            .import("math")
            .and_then(|m| m.dict().copy())
            .unwrap_or_else(|_| PyDict::new(py));

        // The safe set first. An expression that needs a builtin outside
        // it (`__import__('os').path.basename(...)` in Autoware's CARLA
        // interface, autoware-contract #135) is then evaluated exactly as
        // `PythonExpression.perform` evaluates it, `eval(expr, {},
        // math.__dict__)`, with every builtin, and the widening is logged.
        // Refusing it made a launch file `ros2 launch` runs unresolvable;
        // a launch file is trusted code anyway (docs/audit/security.md S3).
        let result = match py.eval(&expr_cstr, Some(&globals), Some(&locals)) {
            Ok(v) => Ok(v),
            Err(e) if e.is_instance_of::<pyo3::exceptions::PyNameError>(py) => {
                let full_locals = py
                    .import("math")
                    .and_then(|m| m.dict().copy())
                    .unwrap_or_else(|_| PyDict::new(py));
                let full = py.eval(&expr_cstr, Some(&PyDict::new(py)), Some(&full_locals));
                if full.is_ok() {
                    log::warn!(
                        "$(eval {expr}) needed a builtin outside the safe set ({e}); \
                         evaluated with every builtin, as ros2 launch does"
                    );
                }
                full
            }
            Err(e) => Err(e),
        }
        .map_err(|e| {
            play_launch_parser::error::SubstitutionError::InvalidSubstitution(format!(
                "Failed to evaluate expression '{}': {}",
                expr, e
            ))
        })?;

        // Convert Python result to string
        let s = result.str().map_err(|e| {
            play_launch_parser::error::SubstitutionError::InvalidSubstitution(format!(
                "Failed to convert eval result to string: {}",
                e
            ))
        })?;
        let value = s.to_str().map_err(|e| {
            play_launch_parser::error::SubstitutionError::InvalidSubstitution(format!(
                "Failed to extract string: {}",
                e
            ))
        })?;

        // `str(eval(...))`, verbatim: `True`, not `true`. Lower-casing it
        // changed what a later `$(eval '$(var x)' == 'True')` compared, and
        // what a name or a text value built from it read.
        Ok(value.to_string())
    })
}
