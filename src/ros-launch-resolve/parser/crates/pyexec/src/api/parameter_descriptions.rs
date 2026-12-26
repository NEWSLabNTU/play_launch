//! Mock launch_ros.parameter_descriptions module
//!
//! Provides wrapper classes for parameter files and values.

#![allow(non_local_definitions)]

use pyo3::{prelude::*, types::PyDict};

/// Mock ParameterFile class
///
/// Python equivalent:
/// ```python
/// from launch_ros.parameter_descriptions import ParameterFile
///
/// param_file = ParameterFile('/path/to/params.yaml')
/// # Or with substitutions:
/// param_file = ParameterFile(LaunchConfiguration('config_file'))
/// ```
///
/// Wraps a parameter file path (which can be a substitution)
#[pyclass(module = "launch_ros.parameter_descriptions", from_py_object)]
#[derive(Clone)]
pub struct ParameterFile {
    param_file: Py<PyAny>,
    allow_substs: bool,
    /// What `evaluate` returned: `launch_ros` keeps it, so a second call is
    /// the same file.
    evaluated: Option<Py<PyAny>>,
}

#[pymethods]
impl ParameterFile {
    #[new]
    #[pyo3(signature = (param_file, *, allow_substs=false, **_kwargs))]
    fn new(
        param_file: Py<PyAny>,
        allow_substs: Option<bool>,
        _kwargs: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<Self> {
        Ok(Self {
            param_file,
            allow_substs: allow_substs.unwrap_or(false),
            evaluated: None,
        })
    }

    /// `ParameterFile.evaluate(context)`, as `launch_ros` does it: the file's
    /// path, performed. With `allow_substs`, a temporary copy
    /// (`launch_params_*`) with the `$(...)` in its text performed in the
    /// walk's context, refused unless it is still YAML. A launch file may call
    /// it itself and open the result (ceilbot's `nav2_composed.launch.py`,
    /// #0100).
    fn evaluate(&mut self, py: Python, _context: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
        use crate::api::utils::SubstitutionFailure;
        if let Some(path) = &self.evaluated {
            return Ok(path.clone_ref(py));
        }
        let mut path = crate::api::utils::pyobject_to_string(py, &self.param_file)?;
        // A missing package's file (#386, collect mode) cannot be opened; its
        // placeholder path is what the parameter file evaluates to.
        if self.allow_substs
            && play_launch_parser::missing_packages::placeholder_package(&path).is_none()
        {
            use play_launch_parser::{
                bridge::try_with_launch_context,
                substitution::{parse_substitutions, resolve_substitutions},
            };
            let text = std::fs::read_to_string(&path)
                .map_err(|e| pyo3::exceptions::PyOSError::new_err(format!("{path}: {e}")))?;
            let subs = parse_substitutions(&text)
                .map_err(|e| SubstitutionFailure::new_err(format!("{path}: {e}")))?;
            let parsed = try_with_launch_context(|ctx| resolve_substitutions(&subs, ctx))
                .ok_or_else(|| SubstitutionFailure::new_err("no launch context"))?
                .map_err(|e| SubstitutionFailure::new_err(format!("{path}: {e}")))?;
            if serde_yaml_ng::from_str::<serde_yaml_ng::Value>(&parsed).is_err() {
                return Err(SubstitutionFailure::new_err(
                    "The substituted parameter file is not a valid yaml file",
                ));
            }
            let kwargs = PyDict::new(py);
            kwargs.set_item("mode", "w")?;
            kwargs.set_item("prefix", "launch_params_")?;
            kwargs.set_item("delete", false)?;
            let file = py
                .import("tempfile")?
                .getattr("NamedTemporaryFile")?
                .call((), Some(&kwargs))?;
            file.call_method1("write", (parsed,))?;
            file.call_method0("close")?;
            path = file.getattr("name")?.extract::<String>()?;
        }
        let path = py
            .import("pathlib")?
            .getattr("Path")?
            .call1((path,))?
            .unbind();
        self.evaluated = Some(path.clone_ref(py));
        Ok(path)
    }

    fn __repr__(&self, py: Python) -> String {
        let param_file_str = self.param_file.bind(py).to_string();
        format!("ParameterFile({})", param_file_str)
    }

    /// Get the parameter file path (converts to string if possible)
    ///
    /// Uses pyobject_to_string() to resolve substitutions (e.g., LaunchConfiguration)
    /// from the thread-local context, returning the actual file path instead of
    /// unresolved substitution syntax like "$(var config)".
    fn __str__(&self, py: Python) -> PyResult<String> {
        crate::api::utils::pyobject_to_string(py, &self.param_file)
    }
}

/// Mock ParameterValue class
///
/// Python equivalent:
/// ```python
/// from launch_ros.parameter_descriptions import ParameterValue
///
/// # Simple value
/// param = ParameterValue(42)
/// # With type specification
/// param = ParameterValue('42', value_type=int)
/// # With substitutions
/// param = ParameterValue(LaunchConfiguration('my_param'))
/// ```
///
/// Wraps a parameter value with optional type information
#[pyclass(module = "launch_ros.parameter_descriptions", from_py_object)]
#[derive(Clone)]
pub struct ParameterValue {
    value: Py<PyAny>,
    #[allow(dead_code)] // For API compatibility
    value_type: Option<Py<PyAny>>,
}

#[pymethods]
impl ParameterValue {
    #[new]
    #[pyo3(signature = (value, *, value_type=None, **_kwargs))]
    fn new(
        value: Py<PyAny>,
        value_type: Option<Py<PyAny>>,
        _kwargs: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<Self> {
        Ok(Self { value, value_type })
    }

    fn __repr__(&self, py: Python) -> String {
        let value_str = self.value.bind(py).to_string();

        if let Some(ref vtype) = self.value_type {
            let type_str = vtype.bind(py).to_string();
            format!("ParameterValue({}, value_type={})", value_str, type_str)
        } else {
            format!("ParameterValue({})", value_str)
        }
    }

    /// `ParameterValue.evaluate`: the value performed, then coerced to
    /// `value_type` — YAML rules when there is none — and rendered as
    /// `play_launch_parser::param_value` renders a parameter (a string that
    /// would re-type is quoted).
    fn perform(&self, py: Python, _context: &Bound<'_, PyAny>) -> PyResult<String> {
        use play_launch_parser::param_value;
        let value = self.value.bind(py);
        let type_name = self
            .value_type
            .as_ref()
            .and_then(|t| t.bind(py).getattr("__name__").ok())
            .and_then(|n| n.extract::<String>().ok());
        let text = crate::api::utils::pyobject_to_string(py, &self.value)?;
        let native = value.is_instance_of::<pyo3::types::PyBool>()
            || value.is_instance_of::<pyo3::types::PyInt>()
            || value.is_instance_of::<pyo3::types::PyFloat>();
        if native && type_name.is_none() {
            return super::launch_ros::node_value(value);
        }
        // A substitution is coerced with `can_be_str=False`, so with no type
        // a YAML error is an error (#0096); a plain string keeps itself.
        let substituted = !value.is_instance_of::<pyo3::types::PyString>();
        match type_name {
            None if substituted => param_value::yaml_value_strict(&text),
            t => param_value::evaluate(&text, t.as_deref()),
        }
        .map_err(pyo3::exceptions::PyValueError::new_err)
    }

    /// Get the parameter value as a string
    fn __str__(&self, py: Python) -> PyResult<String> {
        let obj_ref = self.value.bind(py);

        // Try direct string extraction
        if let Ok(s) = obj_ref.extract::<String>() {
            return Ok(s);
        }

        // Try integer
        if let Ok(i) = obj_ref.extract::<i64>() {
            return Ok(i.to_string());
        }

        // Try float
        if let Ok(f) = obj_ref.extract::<f64>() {
            return Ok(f.to_string());
        }

        // Try boolean
        if let Ok(b) = obj_ref.extract::<bool>() {
            return Ok(if b { "true" } else { "false" }.to_string());
        }

        // Try calling __str__ on the object (for substitutions)
        if let Ok(str_result) = obj_ref.call_method0("__str__")
            && let Ok(s) = str_result.extract::<String>()
        {
            return Ok(s);
        }

        // Fallback
        Ok(obj_ref.to_string())
    }
}
