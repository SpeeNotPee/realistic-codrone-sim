//! where the binaries find their resources (assets/, profiles/, wheel/, docs/,
//! packaging/) in every layout: a dev checkout (the repo root), the windows
//! installer (the exe's folder), the .deb (/usr/lib/realistic-codrone-sim) and
//! the AppImage ($APPDIR/usr/lib/realistic-codrone-sim). docs/packaging.md

use std::ffi::OsString;
use std::path::{Path, PathBuf};

/// the main binary's name; resources live in usr/lib/<this> in linux packages
pub const MAIN_BINARY: &str = "realistic-codrone-sim";

/// overrides every other root when set (tests, unusual installs)
pub const RESOURCES_ENV: &str = "CODRONE_SIM_RESOURCES";

/// candidate resource roots, best first: $CODRONE_SIM_RESOURCES if set; then for each ancestor `a` of the
/// running exe's folder: `a` and `a/lib/realistic-codrone-sim`; then the working directory's ancestors;
/// then the source tree this was built from (CARGO_MANIFEST_DIR/../..)
pub fn resource_roots() -> Vec<PathBuf> {
    roots_from(
        |k| std::env::var_os(k),
        std::env::current_exe().ok().as_deref(),
        std::env::current_dir().ok().as_deref(),
        source_tree(),
    )
}

/// the first root where `root.join(rel)` exists, joined
pub fn find_resource(rel: &str) -> Option<PathBuf> {
    find_in(&resource_roots(), rel)
}

/// variables the AppImage's AppRun sets for the bundled program that break
/// any python we start (PYTHONHOME points into the AppImage)
const APPRUN_PYTHON_VARS: [&str; 3] = ["PYTHONHOME", "PYTHONPATH", "PYTHONDONTWRITEBYTECODE"];

/// makes a child process (python, codrone-sim) see the user's environment
/// rather than the AppImage's: inside an AppImage ($APPDIR set) the python
/// variables AppRun exports are removed and LD_LIBRARY_PATH loses the
/// entries inside $APPDIR. elsewhere it does nothing
pub fn clean_child_env(cmd: &mut std::process::Command) {
    for change in child_env_changes(|k| std::env::var_os(k)) {
        match change {
            (k, None) => cmd.env_remove(k),
            (k, Some(v)) => cmd.env(k, v),
        };
    }
}

/// what clean_child_env changes: (variable, None = remove / Some = set)
fn child_env_changes(
    var: impl Fn(&str) -> Option<OsString>,
) -> Vec<(&'static str, Option<OsString>)> {
    let Some(appdir) = var("APPDIR").filter(|v| !v.is_empty()) else {
        return Vec::new();
    };
    let appdir = PathBuf::from(appdir);
    let mut out: Vec<(&'static str, Option<OsString>)> =
        APPRUN_PYTHON_VARS.iter().map(|k| (*k, None)).collect();
    if let Some(ld) = var("LD_LIBRARY_PATH") {
        let kept: Vec<PathBuf> = std::env::split_paths(&ld)
            .filter(|p| !p.as_os_str().is_empty() && !p.starts_with(&appdir))
            .collect();
        let value = (!kept.is_empty())
            .then(|| std::env::join_paths(kept).ok())
            .flatten();
        out.push(("LD_LIBRARY_PATH", value));
    }
    out
}

/// the workspace root this crate was compiled from (crates/device-emulator/../..)
fn source_tree() -> Option<PathBuf> {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .map(Path::to_path_buf)
}

fn find_in(roots: &[PathBuf], rel: &str) -> Option<PathBuf> {
    // joined part by part so windows paths come out with '\' only
    let rel: PathBuf = rel.split('/').filter(|p| !p.is_empty()).collect();
    roots.iter().map(|r| r.join(&rel)).find(|p| p.exists())
}

/// resource_roots with the environment passed in, so the order is testable
fn roots_from(
    var: impl Fn(&str) -> Option<OsString>,
    exe: Option<&Path>,
    cwd: Option<&Path>,
    source: Option<PathBuf>,
) -> Vec<PathBuf> {
    let mut roots: Vec<PathBuf> = Vec::new();
    if let Some(v) = var(RESOURCES_ENV).filter(|v| !v.is_empty()) {
        roots.push(PathBuf::from(v));
    }
    if let Some(dir) = exe.and_then(Path::parent) {
        for a in dir.ancestors() {
            roots.push(a.to_path_buf());
            roots.push(a.join("lib").join(MAIN_BINARY));
        }
    }
    if let Some(cwd) = cwd {
        roots.extend(cwd.ancestors().map(Path::to_path_buf));
    }
    roots.extend(source);
    let mut seen = std::collections::HashSet::new();
    roots.retain(|r| seen.insert(r.clone()));
    roots
}

#[cfg(test)]
mod tests {
    use super::*;

    fn no_env(_: &str) -> Option<OsString> {
        None
    }

    fn p(s: &str) -> PathBuf {
        PathBuf::from(s)
    }

    #[test]
    fn a_deb_install_finds_usr_lib() {
        let roots = roots_from(
            no_env,
            Some(Path::new("/usr/bin/realistic-codrone-sim")),
            None,
            None,
        );
        assert_eq!(
            roots,
            vec![
                p("/usr/bin"),
                p("/usr/bin/lib/realistic-codrone-sim"),
                p("/usr"),
                p("/usr/lib/realistic-codrone-sim"),
                p("/"),
                p("/lib/realistic-codrone-sim"),
            ]
        );
    }

    #[test]
    fn an_appimage_finds_its_own_usr_lib_before_the_system_one() {
        let exe = Path::new("/tmp/.mount_rcsAb12/usr/bin/codrone-sim-headless");
        let roots = roots_from(no_env, Some(exe), None, None);
        let mine = roots
            .iter()
            .position(|r| r == Path::new("/tmp/.mount_rcsAb12/usr/lib/realistic-codrone-sim"));
        let system = roots
            .iter()
            .position(|r| r == Path::new("/usr/lib/realistic-codrone-sim"));
        assert!(mine.is_some());
        assert_eq!(system, None, "the AppImage never reaches /usr/lib");
    }

    #[test]
    fn the_env_wins_then_exe_then_cwd_then_source() {
        let env = |k: &str| (k == RESOURCES_ENV).then(|| OsString::from("/opt/rcs"));
        let roots = roots_from(
            env,
            Some(Path::new("/repo/target/release/realistic-codrone-sim")),
            Some(Path::new("/home/u/work")),
            Some(p("/src/rcs")),
        );
        assert_eq!(roots[0], p("/opt/rcs"));
        assert_eq!(roots[1], p("/repo/target/release"));
        let repo = roots.iter().position(|r| r == Path::new("/repo")).unwrap();
        let cwd = roots
            .iter()
            .position(|r| r == Path::new("/home/u/work"))
            .unwrap();
        let home = roots
            .iter()
            .position(|r| r == Path::new("/home/u"))
            .unwrap();
        assert!(repo < cwd && cwd < home);
        assert_eq!(roots.last(), Some(&p("/src/rcs")));
        // "/" comes from the exe's ancestors and isn't repeated for the cwd
        assert_eq!(roots.iter().filter(|r| *r == Path::new("/")).count(), 1);
    }

    #[test]
    fn an_empty_env_value_is_ignored() {
        let env = |_: &str| Some(OsString::new());
        let roots = roots_from(env, None, Some(Path::new("/w")), None);
        assert_eq!(roots, vec![p("/w"), p("/")]);
    }

    #[cfg(windows)]
    #[test]
    fn a_windows_install_is_the_exe_folder() {
        let exe =
            Path::new(r"C:\Users\u\AppData\Local\Realistic CoDrone Sim\realistic-codrone-sim.exe");
        let roots = roots_from(no_env, Some(exe), None, None);
        assert_eq!(
            roots[0],
            p(r"C:\Users\u\AppData\Local\Realistic CoDrone Sim")
        );
    }

    #[test]
    fn a_package_layout_on_disk_is_found() {
        let base = std::env::temp_dir().join(format!("codrone-install-{}", std::process::id()));
        let r = base.join("usr/lib").join(MAIN_BINARY);
        std::fs::create_dir_all(r.join("profiles")).unwrap();
        std::fs::create_dir_all(base.join("usr/bin")).unwrap();
        std::fs::write(r.join("profiles/cde-default.toml"), "").unwrap();
        let roots = roots_from(
            no_env,
            Some(&base.join("usr/bin").join(MAIN_BINARY)),
            None,
            None,
        );
        assert_eq!(
            find_in(&roots, "profiles/cde-default.toml"),
            Some(r.join("profiles/cde-default.toml"))
        );
        assert_eq!(find_in(&roots, "profiles/missing.toml"), None);
        std::fs::remove_dir_all(&base).unwrap();
    }

    #[test]
    fn the_dev_checkout_finds_the_repo() {
        // tests run from target/debug/deps, so the repo root is an ancestor
        let found = find_resource("profiles/cde-default.toml").expect("repo profile");
        assert!(found.is_file());
        assert_eq!(
            source_tree().map(|s| s.join("Cargo.toml").is_file()),
            Some(true)
        );
    }

    // appimages are linux only, and the test's LD_LIBRARY_PATH uses ':'
    #[cfg(unix)]
    #[test]
    fn inside_an_appimage_children_lose_apprun_python_and_its_libraries() {
        let env = |k: &str| -> Option<OsString> {
            match k {
                "APPDIR" => Some("/tmp/.mount_abc".into()),
                "LD_LIBRARY_PATH" => {
                    Some("/tmp/.mount_abc/usr/lib:/opt/mine/lib:/tmp/.mount_abc/usr/lib64".into())
                }
                _ => None,
            }
        };
        let changes = child_env_changes(env);
        for k in APPRUN_PYTHON_VARS {
            assert!(changes.contains(&(k, None)), "{k} removed");
        }
        assert!(changes.contains(&("LD_LIBRARY_PATH", Some("/opt/mine/lib".into()))));
        // only appimage paths in it: removed altogether
        let only = |k: &str| -> Option<OsString> {
            match k {
                "APPDIR" => Some("/tmp/.mount_abc".into()),
                "LD_LIBRARY_PATH" => Some("/tmp/.mount_abc/usr/lib".into()),
                _ => None,
            }
        };
        assert!(child_env_changes(only).contains(&("LD_LIBRARY_PATH", None)));
        // not an appimage: nothing changes, even with a PYTHONPATH of the user's
        let plain = |k: &str| (k == "PYTHONPATH").then(|| OsString::from("/home/u/lib"));
        assert!(child_env_changes(plain).is_empty());
    }
}
