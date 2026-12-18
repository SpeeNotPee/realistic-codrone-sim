//! drone profiles for the picker and the fit's base: the bundled ones (toml
//! files in the repo's `profiles/` that load as a drone profile, so not
//! floors.toml or surface-colors.toml) and the user's
//! (`<data>/profiles/*.toml`, where the calibration screen saves fits and
//! team averages). writing new profiles, and the team average

use sim_core::Profile;
use std::path::{Path, PathBuf};

/// the bundled default profile's file name
pub const DEFAULT_FILE: &str = "cde-default.toml";
/// longest profile name the screen accepts (it becomes a file name)
const MAX_NAME_LEN: usize = 64;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum ProfileOrigin {
    /// the repo's profiles/ folder
    Bundled,
    /// `<data>/profiles`
    User,
}

impl ProfileOrigin {
    pub fn label(self) -> &'static str {
        match self {
            ProfileOrigin::Bundled => "bundled",
            ProfileOrigin::User => "user",
        }
    }
}

/// one profile file
#[derive(Debug, Clone, PartialEq)]
pub struct ProfileEntry {
    pub path: PathBuf,
    pub origin: ProfileOrigin,
    /// [meta] name, else the file stem
    pub name: String,
    pub drone: String,
    pub firmware: String,
    /// [meta] calibrated (the fit's date), None for uncalibrated profiles
    pub calibrated: Option<String>,
    pub fit_quality: Option<String>,
    /// why it doesn't load (user profiles only; bundled files that don't
    /// load aren't drone profiles and aren't listed)
    pub error: Option<String>,
}

/// the profiles in the bundled and user folders: the default first, then
/// the other bundled ones, then the user's, each by name
pub fn discover(bundled: Option<&Path>, user: Option<&Path>) -> Vec<ProfileEntry> {
    let mut out = Vec::new();
    for (dir, origin) in [
        (bundled, ProfileOrigin::Bundled),
        (user, ProfileOrigin::User),
    ] {
        let Some(dir) = dir else { continue };
        let Ok(read) = std::fs::read_dir(dir) else {
            continue;
        };
        let mut files: Vec<PathBuf> = read
            .filter_map(Result::ok)
            .map(|e| e.path())
            .filter(|p| p.is_file() && p.extension().is_some_and(|x| x == "toml"))
            .collect();
        files.sort();
        let mut found: Vec<ProfileEntry> = files
            .iter()
            .map(|f| read_entry(f, origin))
            .filter(|e| origin == ProfileOrigin::User || e.error.is_none())
            .collect();
        found.sort_by(|a, b| {
            let default_first = |e: &ProfileEntry| {
                !(origin == ProfileOrigin::Bundled
                    && e.path.file_name().is_some_and(|n| n == DEFAULT_FILE))
            };
            default_first(a)
                .cmp(&default_first(b))
                .then_with(|| a.name.cmp(&b.name))
        });
        out.extend(found);
    }
    out
}

/// a [meta] string the drone profile struct may not carry (P's optional
/// calibration fields), read straight from the toml
fn meta_string(text: &str, key: &str) -> Option<String> {
    let table: toml::Table = toml::from_str(text).ok()?;
    table
        .get("meta")?
        .get(key)?
        .as_str()
        .map(String::from)
        .filter(|s| !s.is_empty())
}

fn read_entry(path: &Path, origin: ProfileOrigin) -> ProfileEntry {
    let stem = path
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default();
    let mut e = ProfileEntry {
        path: path.to_path_buf(),
        origin,
        name: stem,
        drone: String::new(),
        firmware: String::new(),
        calibrated: None,
        fit_quality: None,
        error: None,
    };
    match load(path) {
        Ok((p, text)) => {
            if !p.meta.name.is_empty() {
                e.name = p.meta.name.clone();
            }
            e.drone = p.meta.drone.clone();
            e.firmware = p.meta.firmware.clone();
            e.calibrated = meta_string(&text, "calibrated");
            e.fit_quality = meta_string(&text, "fit_quality");
        }
        Err(err) => e.error = Some(err),
    }
    e
}

/// the file name a profile name is saved under. names are lowercase
/// letters, digits, '-' and '_' (they end up in file names and git)
pub fn file_name_for(name: &str) -> Result<String, String> {
    let name = name.trim();
    if name.is_empty() {
        return Err("give the profile a name".into());
    }
    if name.len() > MAX_NAME_LEN {
        return Err(format!(
            "a profile name has at most {MAX_NAME_LEN} characters"
        ));
    }
    let ok = |c: char| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-' || c == '_';
    if !name.chars().all(ok) {
        return Err(format!(
            "{name:?}: use lowercase letters, digits, '-' and '_' only (e.g. team-drone-a)"
        ));
    }
    Ok(format!("{name}.toml"))
}

/// writes `text` as `<dir>/<name>.toml` (creates the folder). an existing
/// file is only replaced with `overwrite`
pub fn write_new(dir: &Path, name: &str, text: &str, overwrite: bool) -> Result<PathBuf, String> {
    let path = dir.join(file_name_for(name)?);
    if path.exists() && !overwrite {
        return Err(format!(
            "{} already exists; tick Overwrite to replace it",
            path.display()
        ));
    }
    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    std::fs::write(&path, text).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(path)
}

/// the team average of the given profiles through `average_fn` (the
/// calibration crate's `profile_out::team_average`); the result must load
pub fn average_with(
    entries: &[&ProfileEntry],
    name: &str,
    average_fn: impl Fn(&[(String, String)], &str) -> Result<String, String>,
) -> Result<String, String> {
    file_name_for(name)?;
    if entries.len() < 2 {
        return Err("tick at least two profiles to average".into());
    }
    let mut pairs = Vec::with_capacity(entries.len());
    for e in entries {
        let text = std::fs::read_to_string(&e.path)
            .map_err(|err| format!("{}: {err}", e.path.display()))?;
        pairs.push((e.name.clone(), text));
    }
    let text = average_fn(&pairs, name.trim())?;
    Profile::from_toml_str(&text).map_err(|e| format!("the average doesn't load: {e}"))?;
    Ok(text)
}

/// the team average through the calibration crate
pub fn average(entries: &[&ProfileEntry], name: &str) -> Result<String, String> {
    average_with(entries, name, calibration::profile_out::team_average)
}

/// loads a profile file with its text (the fit keeps the text so the
/// written profile keeps the comments)
pub fn load(path: &Path) -> Result<(Profile, String), String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let profile = Profile::from_toml_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok((profile, text))
}

/// a name `file_name_for` takes, made from any text: lowercase, other
/// characters become '-', at most MAX_NAME_LEN long
pub fn safe_name(text: &str) -> String {
    let mut out = String::new();
    for c in text.trim().chars().flat_map(char::to_lowercase) {
        let c = if c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_' {
            c
        } else {
            '-'
        };
        if !(c == '-' && (out.is_empty() || out.ends_with('-'))) {
            out.push(c);
        }
    }
    let mut out: String = out
        .trim_end_matches('-')
        .chars()
        .take(MAX_NAME_LEN)
        .collect();
    while out.ends_with('-') {
        out.pop();
    }
    if out.is_empty() {
        "imported".into()
    } else {
        out
    }
}

/// copies a drone profile file from anywhere into `dir` (the user's
/// profiles) under its [meta] name (or file name) made safe. the file must
/// load as a drone profile; an existing one is only replaced with
/// `overwrite`
pub fn import(src: &Path, dir: &Path, overwrite: bool) -> Result<PathBuf, String> {
    let text = std::fs::read_to_string(src).map_err(|e| format!("{}: {e}", src.display()))?;
    let profile = Profile::from_toml_str(&text)
        .map_err(|e| format!("{} is not a drone profile: {e}", src.display()))?;
    let stem = src
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default();
    let name = safe_name(if profile.meta.name.trim().is_empty() {
        &stem
    } else {
        &profile.meta.name
    });
    let dest = dir.join(file_name_for(&name)?);
    if same_file(src, &dest) {
        return Err(format!("{} is already in your profiles", src.display()));
    }
    write_new(dir, &name, &text, overwrite)
}

/// copies a profile file to `dest`: a folder (the file keeps its name) or
/// a file path (".toml" added when it has no extension). an existing file
/// is only replaced with `overwrite`
pub fn export(src: &Path, dest: &Path, overwrite: bool) -> Result<PathBuf, String> {
    let text = std::fs::read_to_string(src).map_err(|e| format!("{}: {e}", src.display()))?;
    let target = if dest.is_dir() {
        let name = src
            .file_name()
            .ok_or_else(|| format!("{}: no file name", src.display()))?;
        dest.join(name)
    } else if dest.extension().is_none() {
        dest.with_extension("toml")
    } else {
        dest.to_path_buf()
    };
    if same_file(src, &target) {
        return Err(format!("{} is the profile itself", target.display()));
    }
    if target.exists() && !overwrite {
        return Err(format!(
            "{} already exists; tick Overwrite to replace it",
            target.display()
        ));
    }
    if let Some(parent) = target.parent().filter(|p| !p.as_os_str().is_empty()) {
        std::fs::create_dir_all(parent).map_err(|e| format!("{}: {e}", parent.display()))?;
    }
    std::fs::write(&target, text).map_err(|e| format!("{}: {e}", target.display()))?;
    Ok(target)
}

fn same_file(a: &Path, b: &Path) -> bool {
    match (a.canonicalize(), b.canonicalize()) {
        (Ok(x), Ok(y)) => x == y,
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calib::sessions::tests::scratch;

    fn default_text() -> String {
        std::fs::read_to_string(
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../profiles/cde-default.toml"),
        )
        .unwrap()
    }

    /// the default profile renamed, as a fit or an average would write it
    fn renamed(name: &str, extra_meta: &str) -> String {
        default_text().replacen(
            "name = \"cde-default\"",
            &format!("name = \"{name}\"\n{extra_meta}"),
            1,
        )
    }

    #[test]
    fn bundled_drone_profiles_and_user_profiles_are_listed_in_order() {
        let root = scratch("profiles");
        let bundled = root.join("profiles");
        std::fs::create_dir_all(&bundled).unwrap();
        std::fs::write(bundled.join(DEFAULT_FILE), default_text()).unwrap();
        std::fs::write(bundled.join("aaa-spare.toml"), renamed("aaa-spare", "")).unwrap();
        // not drone profiles: skipped without a word
        std::fs::write(bundled.join("floors.toml"), "[gym_hardwood]\nx = 1\n").unwrap();
        std::fs::write(bundled.join("readme.md"), "hi").unwrap();
        let user = root.join("user");
        std::fs::create_dir_all(&user).unwrap();
        std::fs::write(
            user.join("team-drone-a.toml"),
            renamed(
                "team-drone-a",
                "calibrated = \"2026-12-15\"\nfit_quality = \"5 of 5 targets met\"",
            ),
        )
        .unwrap();
        std::fs::write(user.join("broken.toml"), "[meta]\nname = 3\n").unwrap();
        let list = discover(Some(&bundled), Some(&user));
        let names: Vec<&str> = list.iter().map(|p| p.name.as_str()).collect();
        assert_eq!(
            names,
            ["cde-default", "aaa-spare", "broken", "team-drone-a"]
        );
        assert_eq!(list[0].origin, ProfileOrigin::Bundled);
        assert_eq!(list[0].firmware, "25.2.1");
        assert!(list[0].calibrated.is_none());
        let a = &list[3];
        assert_eq!(a.origin, ProfileOrigin::User);
        assert_eq!(a.calibrated.as_deref(), Some("2026-12-15"));
        assert_eq!(a.fit_quality.as_deref(), Some("5 of 5 targets met"));
        assert!(a.error.is_none());
        assert!(list[2].error.is_some(), "a broken user profile says why");
        // missing folders are fine
        assert!(discover(None, Some(&root.join("nope"))).is_empty());
    }

    #[test]
    fn profile_names_become_safe_file_names() {
        assert_eq!(file_name_for("team-drone-a").unwrap(), "team-drone-a.toml");
        assert_eq!(file_name_for(" team_avg2 ").unwrap(), "team_avg2.toml");
        for bad in ["", "Team A", "../x", "a/b", "x.toml", "é", &"a".repeat(65)] {
            assert!(file_name_for(bad).is_err(), "{bad:?}");
        }
    }

    #[test]
    fn writing_a_profile_never_replaces_one_unasked() {
        let dir = scratch("write").join("profiles");
        let p = write_new(&dir, "team-drone-a", "one", false).unwrap();
        assert_eq!(p, dir.join("team-drone-a.toml"));
        assert_eq!(std::fs::read_to_string(&p).unwrap(), "one");
        let e = write_new(&dir, "team-drone-a", "two", false).unwrap_err();
        assert!(e.contains("exists"), "{e}");
        assert_eq!(std::fs::read_to_string(&p).unwrap(), "one");
        write_new(&dir, "team-drone-a", "two", true).unwrap();
        assert_eq!(std::fs::read_to_string(&p).unwrap(), "two");
        assert!(write_new(&dir, "Bad Name", "x", true).is_err());
    }

    #[test]
    fn the_team_average_gets_names_and_texts_and_must_load() {
        let root = scratch("average");
        let a_path = root.join("a.toml");
        let b_path = root.join("b.toml");
        std::fs::write(&a_path, renamed("a", "")).unwrap();
        std::fs::write(&b_path, renamed("b", "")).unwrap();
        let entry = |path: &Path, name: &str| ProfileEntry {
            path: path.to_path_buf(),
            origin: ProfileOrigin::User,
            name: name.into(),
            drone: String::new(),
            firmware: String::new(),
            calibrated: None,
            fit_quality: None,
            error: None,
        };
        let (a, b) = (entry(&a_path, "a"), entry(&b_path, "b"));
        let got = average_with(&[&a, &b], "team-avg", |pairs, name| {
            assert_eq!(name, "team-avg");
            let names: Vec<&str> = pairs.iter().map(|p| p.0.as_str()).collect();
            assert_eq!(names, ["a", "b"]);
            assert!(pairs[1].1.contains("name = \"b\""));
            Ok(pairs[0].1.clone())
        })
        .unwrap();
        assert!(got.contains("name = \"a\""));
        // fewer than two profiles, a bad name, a result that doesn't load
        assert!(average_with(&[&a], "team-avg", |p, _| Ok(p[0].1.clone())).is_err());
        assert!(average_with(&[&a, &b], "Team Avg", |p, _| Ok(p[0].1.clone())).is_err());
        let e = average_with(&[&a, &b], "team-avg", |_, _| Ok("[meta]\n".into())).unwrap_err();
        assert!(e.contains("doesn't load"), "{e}");
        let e = average_with(&[&a, &b], "team-avg", |_, _| Err("no".into())).unwrap_err();
        assert!(e.contains("no"), "{e}");
    }

    #[test]
    fn any_text_becomes_a_safe_profile_name() {
        assert_eq!(safe_name("Team Drone B"), "team-drone-b");
        assert_eq!(safe_name("  drone #2 (gym)  "), "drone-2-gym");
        assert_eq!(safe_name("my_drone"), "my_drone");
        assert_eq!(safe_name("../../x"), "x");
        assert_eq!(safe_name("!!!"), "imported");
        assert_eq!(safe_name(""), "imported");
        let long = safe_name(&"ab-".repeat(40));
        assert!(long.len() <= 64 && !long.ends_with('-'), "{long}");
        for s in ["Team Drone B", "é", "a/b", &"x".repeat(100)] {
            assert!(file_name_for(&safe_name(s)).is_ok(), "{s:?}");
        }
    }

    #[test]
    fn importing_copies_a_drone_profile_under_its_name() {
        let root = scratch("import");
        let dir = root.join("profiles");
        let src = root.join("From A Friend.toml");
        std::fs::write(&src, renamed("Team Drone C", "")).unwrap();
        let p = import(&src, &dir, false).unwrap();
        assert_eq!(p, dir.join("team-drone-c.toml"));
        assert_eq!(
            std::fs::read_to_string(&p).unwrap(),
            std::fs::read_to_string(&src).unwrap(),
            "copied as it is"
        );
        let e = import(&src, &dir, false).unwrap_err();
        assert!(e.contains("Overwrite"), "{e}");
        import(&src, &dir, true).unwrap();
        // importing the file that is already there
        let e = import(&p, &dir, true).unwrap_err();
        assert!(e.contains("already in your profiles"), "{e}");
        // not a drone profile: nothing written
        let bad = root.join("floors.toml");
        std::fs::write(&bad, "[gym_hardwood]\nx = 1\n").unwrap();
        let e = import(&bad, &dir, true).unwrap_err();
        assert!(e.contains("not a drone profile"), "{e}");
        assert!(!dir.join("floors.toml").exists());
        assert!(import(&root.join("missing.toml"), &dir, true).is_err());
        // no [meta] name: the file name
        let nameless = root.join("Spare Drone.toml");
        std::fs::write(
            &nameless,
            default_text().replacen("name = \"cde-default\"", "name = \"\"", 1),
        )
        .unwrap();
        assert_eq!(
            import(&nameless, &dir, false).unwrap(),
            dir.join("spare-drone.toml")
        );
    }

    #[test]
    fn exporting_copies_to_a_folder_or_a_file() {
        let root = scratch("export");
        let src = root.join("team-drone-a.toml");
        std::fs::write(&src, renamed("team-drone-a", "")).unwrap();
        let out = root.join("usb");
        std::fs::create_dir_all(&out).unwrap();
        let p = export(&src, &out, false).unwrap();
        assert_eq!(p, out.join("team-drone-a.toml"));
        assert_eq!(
            std::fs::read_to_string(&p).unwrap(),
            std::fs::read_to_string(&src).unwrap()
        );
        let e = export(&src, &out, false).unwrap_err();
        assert!(e.contains("Overwrite"), "{e}");
        assert!(export(&src, &out, true).is_ok());
        // a file path, with or without .toml, in a folder that doesn't exist yet
        assert_eq!(
            export(&src, &root.join("share/for-bob"), false).unwrap(),
            root.join("share/for-bob.toml")
        );
        assert_eq!(
            export(&src, &root.join("x.toml"), false).unwrap(),
            root.join("x.toml")
        );
        let e = export(&src, &src, true).unwrap_err();
        assert!(e.contains("itself"), "{e}");
    }
}
