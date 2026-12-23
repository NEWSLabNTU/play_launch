//! Issue #71: under a C locale a launch, parameter or `.launch.py` file with a
//! non-ASCII byte parses, with either parser, as stock `ros2 launch` does.
//!
//! The `python3` executable turns on UTF-8 mode by itself under a C or POSIX
//! locale; pyo3's `Py_InitializeEx` does not, so an embedded interpreter read
//! these files as ASCII until it was pre-initialized with the executable's
//! preconfig. `LC_ALL=C` is the strict case: it also disables locale
//! coercion, so only UTF-8 mode can save the parse.

use play_launch_tests::fixtures;

fn launch_file() -> String {
    fixtures::test_workspace_path("c_locale")
        .join("non_ascii.launch.xml")
        .to_str()
        .unwrap()
        .to_string()
}

fn c_locale_env() -> std::collections::HashMap<String, String> {
    let mut env = fixtures::install_env();
    for k in ["LANG", "LANGUAGE", "LC_CTYPE", "LC_ALL"] {
        env.remove(k);
    }
    env.insert("LC_ALL".into(), "C".into());
    env
}

fn check(parser: &str) {
    let env = c_locale_env();
    let (model, _tmp) = fixtures::resolve_model(&env, &launch_file(), None, parser);
    let (plain, _, _) = fixtures::model_entity_counts(&model);
    assert_eq!(plain, 2, "the XML node and the included .launch.py node");
    // The Python frontend hands inline parameters over as a file written by
    // launch_ros's `yaml.dump`, which escapes non-ASCII (`"na\xEFve"`): read
    // each file's YAML, so the comparison is of values, not spellings.
    let mut text = serde_json::to_string(&model).unwrap();
    for node in model["structure"]["nodes"].as_object().unwrap().values() {
        for file in node["params_files"].as_array().into_iter().flatten() {
            let value: serde_json::Value = serde_yaml_ng::from_str(file.as_str().unwrap()).unwrap();
            text.push_str(&serde_json::to_string(&value).unwrap());
        }
    }
    for word in ["naïve café", "señor", "über"] {
        assert!(
            text.contains(word),
            "{word:?} must reach the model intact (parser={parser})"
        );
    }
}

#[test]
fn non_ascii_files_parse_under_a_c_locale_with_the_rust_parser() {
    check("rust");
}

#[test]
fn non_ascii_files_parse_under_a_c_locale_with_the_python_parser() {
    check("python");
}
