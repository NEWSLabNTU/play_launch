//! Python bridge module for calling embedded Python modules via PyO3
//!
//! This module provides functions to call the dump_launch and play_launch_analyzer
//! Python modules directly without spawning subprocesses.

use eyre::{Context, Result, bail};
use pyo3::{prelude::*, types::PyList};
use std::path::Path;
use tracing::{debug, info};

/// Initialize Python sys.path from PYTHONPATH environment variable
///
/// PyO3's embedded Python doesn't automatically inherit PYTHONPATH,
/// so we need to manually add paths from the environment.
/// Users must source ROS2 setup.bash before running play_launch.
fn setup_python_path(py: Python<'_>) -> PyResult<()> {
    let sys = py.import("sys")?;
    let path = sys.getattr("path")?;

    // Get PYTHONPATH from environment and add to sys.path
    if let Ok(pythonpath) = std::env::var("PYTHONPATH") {
        for p in pythonpath.split(':').rev() {
            if !p.is_empty() {
                path.call_method1("insert", (0, p))?;
            }
        }
    }

    // A wheel's binary imports the `play_launch` package it was shipped
    // with, ahead of everything else (#0091). Found by name, an older copy
    // earlier on the path won: `pip install --user` leaves one in
    // `~/.local`, which Python puts before the system's site-packages, and a
    // 0.36.0 binary ran a 0.30.0 dumper that predated the #0081 fix. The
    // dump-format check below could not tell, because the record's shape had
    // not changed; only its behaviour had.
    if let Some(root) = std::env::current_exe()
        .ok()
        .and_then(|exe| wheel_package_root(&exe))
    {
        let root = root.to_string_lossy().into_owned();
        debug!("importing play_launch's Python package from its wheel: {root}");
        path.call_method1("insert", (0, root))?;
        // Drop a copy imported before the path changed.
        let modules = sys.getattr("modules")?;
        let stale: Vec<String> = modules
            .call_method0("keys")?
            .try_iter()?
            .filter_map(|k| k.ok()?.extract::<String>().ok())
            .filter(|k| k == "play_launch" || k.starts_with("play_launch."))
            .collect();
        for k in stale {
            modules.del_item(k)?;
        }
    }

    Ok(())
}

/// The `site-packages` directory of the wheel `exe` was installed from: a
/// wheel puts its binaries at `<site-packages>/play_launch/dist/<distro>/bin/`
/// (`python/play_launch/payload.py`). `None` for any other layout, such as a
/// colcon `install/`, where `PYTHONPATH` decides.
fn wheel_package_root(exe: &Path) -> Option<std::path::PathBuf> {
    let bin = exe.parent()?;
    let distro = bin.parent()?;
    let dist = distro.parent()?;
    let package = dist.parent()?;
    let named = |p: &Path, n: &str| p.file_name().is_some_and(|f| f == n);
    (named(bin, "bin")
        && named(dist, "dist")
        && named(package, "play_launch")
        && package.join("__init__.py").is_file())
    .then(|| package.parent().map(Path::to_path_buf))
    .flatten()
}

#[cfg(test)]
mod tests {
    use super::wheel_package_root;

    #[test]
    fn a_wheel_binary_finds_its_own_package() {
        let dir = tempfile::tempdir().unwrap();
        let site = dir.path().join("site-packages");
        let bin = site.join("play_launch/dist/humble/bin");
        std::fs::create_dir_all(&bin).unwrap();
        std::fs::write(site.join("play_launch/__init__.py"), "").unwrap();
        assert_eq!(wheel_package_root(&bin.join("play_launch")), Some(site));
    }

    #[test]
    fn any_other_layout_finds_none() {
        let dir = tempfile::tempdir().unwrap();
        let bin = dir.path().join("install/play_launch/lib/play_launch");
        std::fs::create_dir_all(&bin).unwrap();
        assert_eq!(wheel_package_root(&bin.join("play_launch")), None);
        // The right shape without the package beside it is not a wheel.
        let fake = dir.path().join("x/play_launch/dist/humble/bin");
        std::fs::create_dir_all(&fake).unwrap();
        assert_eq!(wheel_package_root(&fake.join("play_launch")), None);
    }
}

/// Pre-initialize the linked interpreter with the `python3` executable's
/// preconfig before its first use, so a launch file is read as `ros2 launch`
/// reads it under a C locale (#71).
///
/// Call it on the thread that then runs Python: pre-initializing starts the
/// runtime, which takes the calling thread as Python's main thread, and
/// asyncio's `set_wakeup_fd` refuses any other.
fn preinitialize() {
    // SAFETY: this binary links CPython (pyo3 `auto-initialize`); the call
    // precedes every `Python::attach` here and is a no-op once initialized.
    let pre = unsafe { play_launch_parser_pyload::preinitialize_this_process() };
    debug!("libpython pre-initialization: {pre:?}");
}

/// Run dump_launch to record a launch file execution
///
/// This calls the Python dump_launch module in a blocking thread since
/// it uses asyncio internally.
pub fn run_dump_launch(
    package_or_path: &str,
    launch_file: Option<&str>,
    args: &[String],
    output: &Path,
) -> Result<()> {
    debug!(
        "Running dump_launch via PyO3: package_or_path={}, launch_file={:?}, output={}",
        package_or_path,
        launch_file,
        output.display()
    );

    // Run in a blocking thread since dump_launch uses asyncio
    let package_or_path = package_or_path.to_string();
    let launch_file = launch_file.map(|s| s.to_string());
    let args = args.to_vec();
    let output = output.to_path_buf();
    let output_for_check = output.clone();

    std::thread::spawn(move || -> Result<()> {
        preinitialize();
        Python::attach(|py| {
            // Setup Python path to include ROS2 packages
            setup_python_path(py).wrap_err("Failed to setup Python path")?;

            // Build sys.argv for argparse
            let sys = py.import("sys")?;
            let argv = PyList::empty(py);

            // argv[0] is the program name
            argv.append("dump_launch")?;

            // argv[1] is package_or_path
            argv.append(&package_or_path)?;

            // argv[2] is launch_file (if provided)
            if let Some(ref lf) = launch_file {
                argv.append(lf)?;
            }

            // Append launch arguments
            for arg in &args {
                argv.append(arg)?;
            }

            // Add output argument
            argv.append("--output")?;
            argv.append(output.to_str().unwrap_or("record.json"))?;

            // Set sys.argv
            sys.setattr("argv", argv)?;

            debug!("Calling play_launch.dump.main()");

            // Import and call the main function
            let dump_module = py
                .import("play_launch.dump")
                .wrap_err("Failed to import play_launch.dump module")?;

            // Refuse a stale install BEFORE parsing. See
            // `ros::launch_dump::ensure_python_dump_version`.
            crate::ros::launch_dump::ensure_python_dump_version(&dump_module)?;

            let main_fn = dump_module
                .getattr("main")
                .wrap_err("Failed to get main function from dump module")?;
            let result = main_fn
                .call0()
                .wrap_err("Failed to call dump_launch main()")?;

            // Check return code
            let return_code: i32 = result.extract().unwrap_or(0);
            if return_code != 0 {
                bail!("dump_launch returned non-zero exit code: {}", return_code);
            }

            Ok(())
        })
    })
    .join()
    .map_err(|e| eyre::eyre!("dump_launch thread panicked: {:?}", e))??;

    // Verify output file was created
    if !output_for_check.exists() {
        bail!(
            "dump_launch completed but output file not found: {}",
            output_for_check.display()
        );
    }

    info!(
        "Dump completed successfully: {}",
        output_for_check.display()
    );
    Ok(())
}

/// Run play_launch_analyzer to generate resource plots
pub fn run_plot(
    log_dir: Option<&Path>,
    base_log_dir: &Path,
    output_dir: Option<&Path>,
    metrics: &[String],
    list_metrics: bool,
) -> Result<()> {
    debug!(
        "Running play_launch_analyzer via PyO3: log_dir={:?}, base_log_dir={}",
        log_dir,
        base_log_dir.display()
    );

    let log_dir = log_dir.map(|p| p.to_path_buf());
    let base_log_dir = base_log_dir.to_path_buf();
    let output_dir = output_dir.map(|p| p.to_path_buf());
    let metrics = metrics.to_vec();

    std::thread::spawn(move || -> Result<()> {
        preinitialize();
        Python::attach(|py| {
            // Setup Python path to include ROS2 packages
            setup_python_path(py).wrap_err("Failed to setup Python path")?;

            // Build sys.argv for argparse
            let sys = py.import("sys")?;
            let argv = PyList::empty(py);

            argv.append("play_launch_plot")?;

            if let Some(ref dir) = log_dir {
                argv.append("--log-dir")?;
                argv.append(dir.to_str().unwrap_or(""))?;
            }

            argv.append("--base-log-dir")?;
            argv.append(base_log_dir.to_str().unwrap_or("./play_log"))?;

            if let Some(ref dir) = output_dir {
                argv.append("--output-dir")?;
                argv.append(dir.to_str().unwrap_or(""))?;
            }

            for metric in &metrics {
                argv.append("--metrics")?;
                argv.append(metric)?;
            }

            if list_metrics {
                argv.append("--list-metrics")?;
            }

            sys.setattr("argv", argv)?;

            debug!("Calling play_launch.analyzer.main()");

            let analyzer_module = py
                .import("play_launch.analyzer")
                .wrap_err("Failed to import play_launch.analyzer module")?;

            let main_fn = analyzer_module
                .getattr("main")
                .wrap_err("Failed to get main function from analyzer module")?;
            main_fn
                .call0()
                .wrap_err("Failed to call play_launch_analyzer main()")?;

            Ok(())
        })
    })
    .join()
    .map_err(|e| eyre::eyre!("play_launch_analyzer thread panicked: {:?}", e))??;

    Ok(())
}
