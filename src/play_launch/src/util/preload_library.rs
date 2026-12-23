//! Where the libraries play_launch puts into its children's `LD_PRELOAD` are.

use std::path::{Path, PathBuf};

/// Find `so_name`, built by the crate in `src/<crate_dir>`. The file `env_var`
/// names is the only one tried when it is set: another library in place of a
/// named one that is missing would be loaded unnoticed. Without it: `../lib`
/// beside this program (the wheel), then the crate's own `target/` in the
/// source tree this program was built in.
///
/// The source tree is found from the executable, not from the current
/// directory, so a source build behaves the same wherever it is started
/// (#125). The current directory is tried last, for a program copied out of
/// its tree and started from the repository root.
pub fn find(env_var: &str, so_name: &str, crate_dir: &str) -> Option<PathBuf> {
    let exe = std::env::current_exe().ok();
    let cwd = std::env::current_dir().ok();
    find_from(
        named_by(env_var),
        exe.as_deref().and_then(Path::parent),
        cwd.as_deref(),
        so_name,
        crate_dir,
    )
}

fn named_by(env_var: &str) -> Option<PathBuf> {
    std::env::var_os(env_var)
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
}

/// Why [`find`] found nothing, for the message that says so. `recipe` builds
/// the library.
pub fn not_found(env_var: &str, recipe: &str) -> String {
    why(named_by(env_var).as_deref(), env_var, recipe)
}

fn why(named: Option<&Path>, env_var: &str, recipe: &str) -> String {
    match named {
        Some(p) => format!("${env_var} names {}, which does not exist", p.display()),
        None => format!(
            "searched ../lib beside play_launch and the source tree it was built in; build it \
             with `{recipe}`, or name it in ${env_var}"
        ),
    }
}

fn find_from(
    named: Option<PathBuf>,
    exe_dir: Option<&Path>,
    cwd: Option<&Path>,
    so_name: &str,
    crate_dir: &str,
) -> Option<PathBuf> {
    let built = |root: &Path| {
        ["release", "debug"].map(|profile| {
            root.join("src")
                .join(crate_dir)
                .join("target")
                .join(profile)
                .join(so_name)
        })
    };
    // A child may start in another directory.
    let absolute = |p: PathBuf| std::path::absolute(&p).unwrap_or(p);
    if let Some(p) = named {
        return p.exists().then(|| absolute(p));
    }
    exe_dir
        .into_iter()
        .map(|d| d.join("../lib").join(so_name))
        .chain(
            exe_dir
                .into_iter()
                .flat_map(Path::ancestors)
                .flat_map(built),
        )
        .chain(cwd.into_iter().flat_map(built))
        .find(|p| p.exists())
        .map(absolute)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SO: &str = "libx.so";

    fn put(path: PathBuf) -> PathBuf {
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, "").unwrap();
        path
    }

    #[test]
    fn a_source_build_finds_its_library_from_any_directory() {
        let tmp = tempfile::TempDir::new().unwrap();
        let exe_dir = tmp.path().join("install/play_launch/lib/play_launch");
        std::fs::create_dir_all(&exe_dir).unwrap();
        let elsewhere = tempfile::TempDir::new().unwrap();
        let find = || find_from(None, Some(&exe_dir), Some(elsewhere.path()), SO, "x");
        assert_eq!(find(), None);
        let debug = put(tmp.path().join("src/x/target/debug").join(SO));
        assert_eq!(find(), Some(debug));
        let release = put(tmp.path().join("src/x/target/release").join(SO));
        assert_eq!(find(), Some(release));
    }

    #[test]
    fn the_named_file_then_the_wheel_then_the_source_tree() {
        let tmp = tempfile::TempDir::new().unwrap();
        let exe_dir = tmp.path().join("bin");
        std::fs::create_dir_all(&exe_dir).unwrap();
        put(tmp.path().join("src/x/target/release").join(SO));
        put(tmp.path().join("lib").join(SO));
        let named = put(tmp.path().join("named.so"));
        let find = |named| find_from(named, Some(&exe_dir), None, SO, "x").unwrap();
        assert_eq!(find(Some(named.clone())), named);
        assert!(find(None).ends_with("bin/../lib/libx.so"));
        // A named file that is missing is not replaced by another.
        let gone = Some(tmp.path().join("gone.so"));
        assert_eq!(find_from(gone, Some(&exe_dir), None, SO, "x"), None);
    }

    #[test]
    fn a_missing_named_file_is_named() {
        let text = why(Some(Path::new("/x/gone.so")), "X_SO", "just build-x");
        assert_eq!(text, "$X_SO names /x/gone.so, which does not exist");
        let text = why(None, "X_SO", "just build-x");
        assert!(text.contains("just build-x") && !text.contains("does not exist"));
    }

    #[test]
    fn the_current_directory_is_the_last_resort() {
        let repo = tempfile::TempDir::new().unwrap();
        let so = put(repo.path().join("src/x/target/release").join(SO));
        let away = tempfile::TempDir::new().unwrap();
        assert_eq!(
            find_from(None, Some(away.path()), Some(repo.path()), SO, "x"),
            Some(so)
        );
    }
}
