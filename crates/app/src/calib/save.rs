//! saving what the calibration screen made: the fitted profile
//! (`<data>/profiles/<name>.toml`, through `profile_out::write_profile`) and
//! the report (`<data>/reports/<session folder>/<profile name>/report.html`
//! and `report.json`, plus the captures' `surface-colors.toml`), the same
//! layout the `codrone-sim-calibrate` cli writes

use super::{profiles, results};
use calibration::fit::FittedParam;
use calibration::profile_out::CalibrationMeta;
use calibration::session::SessionMeta;
use sim_core::Profile;
use std::path::{Path, PathBuf};

pub const REPORT_HTML: &str = "report.html";
pub const REPORT_JSON: &str = "report.json";
/// the captures' colour table for this drone and lighting
pub const COLORS_FILE: &str = "surface-colors.toml";

/// what a saved report wrote
#[derive(Debug, Clone, PartialEq)]
pub struct SavedReport {
    pub dir: PathBuf,
    pub html: PathBuf,
    pub json: PathBuf,
    pub colors: Option<PathBuf>,
}

/// the save box's starting name: the sessions' drone name as a profile
/// name ("Team Drone A" -> "team-drone-a")
pub fn default_profile_name(metas: &[SessionMeta]) -> String {
    let raw = metas.first().map_or("", |m| m.drone.name.as_str());
    let mut name = String::new();
    for c in raw.trim().chars() {
        let c = c.to_ascii_lowercase();
        if c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_' || c == '-' {
            name.push(c);
        } else if !name.is_empty() && !name.ends_with('-') {
            name.push('-');
        }
    }
    let name = name.trim_matches('-').to_string();
    if profiles::file_name_for(&name).is_ok() {
        name
    } else {
        "calibrated".into()
    }
}

/// the save box's starting drone description
pub fn default_drone_text(metas: &[SessionMeta]) -> String {
    let Some(d) = metas.first().map(|m| &m.drone) else {
        return "CoDrone EDU".into();
    };
    let mut text = format!("CoDrone EDU {}", d.name.trim());
    let edition = d.edition.trim();
    if !edition.is_empty() && edition != "unknown" {
        text.push_str(&format!(", {edition} edition"));
    }
    text.trim().to_string()
}

/// writes the profile through `writer` (profile_out::write_profile in the
/// app); the text must load as a profile before it is written
pub fn save_profile_with(
    writer: impl Fn(&str, &[FittedParam], &CalibrationMeta) -> Result<String, String>,
    dir: &Path,
    overwrite: bool,
    base_text: &str,
    params: &[FittedParam],
    meta: &CalibrationMeta,
) -> Result<PathBuf, String> {
    profiles::file_name_for(&meta.name)?;
    let text = writer(base_text, params, meta)?;
    Profile::from_toml_str(&text).map_err(|e| format!("the written profile doesn't load: {e}"))?;
    profiles::write_new(dir, &meta.name, &text, overwrite)
}

pub fn save_profile(
    dir: &Path,
    overwrite: bool,
    base_text: &str,
    params: &[FittedParam],
    meta: &CalibrationMeta,
) -> Result<PathBuf, String> {
    save_profile_with(
        calibration::profile_out::write_profile,
        dir,
        overwrite,
        base_text,
        params,
        meta,
    )
}

/// writes the report files into `<reports>/<session folder>/<profile>/`
pub fn save_report(
    reports: &Path,
    folders: &[String],
    profile_name: &str,
    html: &str,
    json: &str,
    colors_toml: Option<&str>,
) -> Result<SavedReport, String> {
    let profile = match profile_name.trim() {
        "" => "fit".to_string(),
        name => results::safe_file_name(name),
    };
    let dir = reports
        .join(results::report_dir_name(folders))
        .join(profile);
    std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let write = |name: &str, text: &str| -> Result<PathBuf, String> {
        let path = dir.join(name);
        std::fs::write(&path, text).map_err(|e| format!("{}: {e}", path.display()))?;
        Ok(path)
    };
    let html = write(REPORT_HTML, html)?;
    let json = write(REPORT_JSON, json)?;
    let colors = colors_toml.map(|t| write(COLORS_FILE, t)).transpose()?;
    Ok(SavedReport {
        dir: dir.clone(),
        html,
        json,
        colors,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calib::results::tests::sample_result;
    use crate::calib::sessions::tests::scratch;

    fn base_text() -> String {
        std::fs::read_to_string(
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../profiles/cde-default.toml"),
        )
        .unwrap()
    }

    fn meta(name: &str) -> CalibrationMeta {
        CalibrationMeta {
            name: name.into(),
            drone: "team drone A".into(),
            date: "2026-12-15".into(),
            base: "cde-default".into(),
            ..CalibrationMeta::default()
        }
    }

    #[test]
    fn the_save_box_starts_from_the_sessions_drone() {
        use crate::calib::sessions::tests::meta as session;
        use calibration::session::Source;
        let mut m = session("Team Drone A", "2026-12-15T14:03:22-06:00", Source::Real);
        assert_eq!(
            default_profile_name(std::slice::from_ref(&m)),
            "team-drone-a"
        );
        m.drone.name = "Drone #3!".into();
        assert_eq!(default_profile_name(std::slice::from_ref(&m)), "drone-3");
        m.drone.name = "team_drone_b".into();
        assert_eq!(
            default_profile_name(std::slice::from_ref(&m)),
            "team_drone_b"
        );
        assert_eq!(default_profile_name(&[]), "calibrated");
        m.drone.name = "???".into();
        assert_eq!(default_profile_name(std::slice::from_ref(&m)), "calibrated");
        assert!(profiles::file_name_for(&default_profile_name(&[m.clone()])).is_ok());
        m.drone.name = "team-drone-a".into();
        m.drone.edition = "standard".into();
        m.drone.battery_id = "B2".into();
        assert_eq!(
            default_drone_text(std::slice::from_ref(&m)),
            "CoDrone EDU team-drone-a, standard edition"
        );
        m.drone.edition = "unknown".into();
        assert_eq!(
            default_drone_text(std::slice::from_ref(&m)),
            "CoDrone EDU team-drone-a"
        );
        assert_eq!(default_drone_text(&[]), "CoDrone EDU");
    }

    #[test]
    fn a_saved_profile_is_the_writers_text_and_loads() {
        let dir = scratch("save-profile").join("profiles");
        let params = sample_result().params;
        let path = save_profile_with(
            |base, p, m| {
                assert_eq!(p.len(), 2);
                assert_eq!(m.name, "team-drone-a");
                Ok(base.replacen("name = \"cde-default\"", "name = \"team-drone-a\"", 1))
            },
            &dir,
            false,
            &base_text(),
            &params,
            &meta("team-drone-a"),
        )
        .unwrap();
        assert_eq!(path, dir.join("team-drone-a.toml"));
        let back = Profile::load(&path).unwrap();
        assert_eq!(back.meta.name, "team-drone-a");
        // a second save needs overwrite
        let again = |overwrite| {
            save_profile_with(
                |b, _, _| Ok(b.to_string()),
                &dir,
                overwrite,
                &base_text(),
                &params,
                &meta("team-drone-a"),
            )
        };
        assert!(again(false).unwrap_err().contains("exists"));
        assert!(again(true).is_ok());
    }

    #[test]
    fn a_writer_error_or_a_broken_text_writes_nothing() {
        let dir = scratch("save-bad").join("profiles");
        let e = save_profile_with(
            |_, _, _| Err("unknown key aero.x".into()),
            &dir,
            false,
            &base_text(),
            &[],
            &meta("a"),
        )
        .unwrap_err();
        assert!(e.contains("aero.x"), "{e}");
        let e = save_profile_with(
            |_, _, _| Ok("[meta]\n".into()),
            &dir,
            false,
            &base_text(),
            &[],
            &meta("a"),
        )
        .unwrap_err();
        assert!(e.contains("doesn't load"), "{e}");
        assert!(!dir.join("a.toml").exists());
        // a bad name is refused before anything is written
        assert!(
            save_profile_with(
                |b, _, _| Ok(b.into()),
                &dir,
                false,
                &base_text(),
                &[],
                &meta("A B")
            )
            .is_err()
        );
    }

    #[test]
    fn reports_go_under_the_session_and_profile_names() {
        let reports = scratch("save-report").join("reports");
        let r = save_report(
            &reports,
            &["2026-12-15_140322_team-drone-a".into()],
            "team-drone-a",
            "<html></html>",
            "{}",
            Some("[colors]\n"),
        )
        .unwrap();
        let dir = reports
            .join("2026-12-15_140322_team-drone-a")
            .join("team-drone-a");
        assert_eq!(r.dir, dir);
        assert_eq!(r.html, dir.join("report.html"));
        assert_eq!(std::fs::read_to_string(&r.json).unwrap(), "{}");
        assert_eq!(r.colors, Some(dir.join("surface-colors.toml")));
        assert_eq!(
            std::fs::read_to_string(r.colors.unwrap()).unwrap(),
            "[colors]\n"
        );
        // no profile name yet: "fit"; no colour captures: no colours file
        let r = save_report(&reports, &["a".into(), "b".into()], "", "h", "j", None).unwrap();
        assert_eq!(r.dir, reports.join("a+1").join("fit"));
        assert_eq!(r.colors, None);
    }
}
