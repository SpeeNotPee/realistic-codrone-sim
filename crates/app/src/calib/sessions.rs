//! the calibration screen's session list: session folders under the user
//! data folder (`<data>/sessions/*`), the repo's fidelity sessions
//! (`tests/fidelity/*`) and folders the user adds by path. only
//! `session.json` is read here (fast, no csv); the fit worker loads the
//! whole session later

use calibration::session::{FORMAT, SessionMeta, Source};
use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

/// the file that makes a folder a session
pub const META_FILE: &str = "session.json";
/// how deep below a root folder sessions are looked for (the fidelity
/// folder may keep a session inside a case folder)
const MAX_DEPTH: usize = 2;

/// where a session folder was found
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Origin {
    /// `<data>/sessions`
    Data,
    /// the repo's `tests/fidelity`
    Fidelity,
    /// a path typed into the screen
    Added,
}

impl Origin {
    pub fn label(self) -> &'static str {
        match self {
            Origin::Data => "data folder",
            Origin::Fidelity => "tests/fidelity",
            Origin::Added => "added",
        }
    }
}

/// one session folder in the list
#[derive(Debug, Clone, PartialEq)]
pub struct SessionEntry {
    pub dir: PathBuf,
    /// the folder name, e.g. "2026-12-15_140322_team-drone-a"
    pub folder: String,
    pub origin: Origin,
    pub meta: Option<SessionMeta>,
    /// why session.json didn't read
    pub error: Option<String>,
}

/// what the list shows of a session, as text
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Summary {
    pub drone: String,
    pub date: String,
    pub source: String,
    pub firmware: String,
    pub phases: String,
    pub segments: String,
    pub captures: String,
    pub truth: String,
}

/// reads and checks a session folder's session.json
pub fn read_meta(dir: &Path) -> Result<SessionMeta, String> {
    let path = dir.join(META_FILE);
    let text = std::fs::read_to_string(&path).map_err(|e| format!("{META_FILE}: {e}"))?;
    // the format first, so a newer file says so instead of a shape error
    let format = serde_json::from_str::<serde_json::Value>(&text)
        .map_err(|e| format!("{META_FILE}: {e}"))?
        .get("format")
        .and_then(serde_json::Value::as_u64);
    if let Some(f) = format
        && f > u64::from(FORMAT)
    {
        return Err(format!(
            "session format {f} is newer than this build reads ({FORMAT})"
        ));
    }
    serde_json::from_str(&text).map_err(|e| format!("{META_FILE}: {e}"))
}

fn entry(dir: &Path, origin: Origin) -> SessionEntry {
    let folder = dir
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_else(|| dir.display().to_string());
    let (meta, error) = match read_meta(dir) {
        Ok(m) => (Some(m), None),
        Err(e) => (None, Some(e)),
    };
    SessionEntry {
        dir: dir.to_path_buf(),
        folder,
        origin,
        meta,
        error,
    }
}

/// session folders at `dir` or below it, `depth` levels down at most
fn collect(dir: &Path, depth: usize, out: &mut Vec<PathBuf>) {
    if dir.join(META_FILE).is_file() {
        out.push(dir.to_path_buf());
        return;
    }
    if depth == 0 {
        return;
    }
    let Ok(read) = std::fs::read_dir(dir) else {
        return;
    };
    let mut children: Vec<PathBuf> = read
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.is_dir())
        .collect();
    children.sort();
    for c in children {
        collect(&c, depth - 1, out);
    }
}

/// every session folder below the roots (a root may itself be a session).
/// the same folder found twice is listed once, under its first root.
/// newest first; folders whose session.json doesn't read go last
pub fn scan(roots: &[(PathBuf, Origin)]) -> Vec<SessionEntry> {
    let mut seen = BTreeSet::new();
    let mut out = Vec::new();
    for (root, origin) in roots {
        let mut dirs = Vec::new();
        collect(root, MAX_DEPTH, &mut dirs);
        for d in dirs {
            let key = d.canonicalize().unwrap_or_else(|_| d.clone());
            if seen.insert(key) {
                out.push(entry(&d, *origin));
            }
        }
    }
    out.sort_by(|a, b| {
        let created = |e: &SessionEntry| e.meta.as_ref().map(|m| m.created.clone());
        // Some (loaded) before None, newest first, then by folder
        match (created(a), created(b)) {
            (Some(x), Some(y)) => y.cmp(&x).then_with(|| a.folder.cmp(&b.folder)),
            (Some(_), None) => std::cmp::Ordering::Less,
            (None, Some(_)) => std::cmp::Ordering::Greater,
            (None, None) => a.folder.cmp(&b.folder),
        }
    });
    out
}

/// "2026-12-15T14:03:22-06:00" -> "2026-12-15 14:03"; anything else as is
pub fn short_date(created: &str) -> String {
    let b = created.as_bytes();
    let looks_right = b.len() >= 16
        && b[4] == b'-'
        && b[7] == b'-'
        && (b[10] == b'T' || b[10] == b' ')
        && b[13] == b':';
    if looks_right {
        format!("{} {}", &created[..10], &created[11..16])
    } else {
        created.to_string()
    }
}

/// "25.2.1", or "unknown" when the recorder couldn't read it
pub fn firmware_text(firmware: Option<[u16; 3]>) -> String {
    match firmware {
        Some([a, b, c]) => format!("{a}.{b}.{c}"),
        None => "unknown".into(),
    }
}

impl SessionEntry {
    pub fn summary(&self) -> Summary {
        let Some(m) = &self.meta else {
            let dash = || "-".to_string();
            return Summary {
                drone: self.folder.clone(),
                date: dash(),
                source: dash(),
                firmware: dash(),
                phases: dash(),
                segments: dash(),
                captures: dash(),
                truth: dash(),
            };
        };
        let ok = m.segments.iter().filter(|s| s.ok).count();
        let measured = m.truth.iter().filter(|t| t.measured_cm.is_some()).count();
        Summary {
            drone: m.drone.name.clone(),
            date: short_date(&m.created),
            source: match m.source {
                Source::Real => "real",
                Source::Sim => "sim",
            }
            .into(),
            firmware: firmware_text(m.drone.firmware),
            phases: m.phases.len().to_string(),
            segments: format!("{ok} of {} ok", m.segments.len()),
            captures: m.captures.len().to_string(),
            truth: format!("{measured} of {} measured", m.truth.len()),
        }
    }

    /// the session's drone name, or the folder name when it didn't load
    #[cfg(test)]
    pub fn drone(&self) -> &str {
        self.meta.as_ref().map_or(&self.folder, |m| &m.drone.name)
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use calibration::session::{
        CaptureRecord, DroneInfo, PhaseRecord, SegmentRecord, TruthRecord, Venue,
    };

    /// a fresh scratch folder for one test
    pub fn scratch(name: &str) -> PathBuf {
        let dir =
            std::env::temp_dir().join(format!("codrone-app-calib-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// a session.json as the recorder would write it
    pub fn meta(drone: &str, created: &str, source: Source) -> SessionMeta {
        let seg = |id: &str, ok: bool| SegmentRecord {
            id: id.into(),
            phase: id.split('.').next().unwrap().into(),
            kind: "step".into(),
            t_start: 1.0,
            t_end: 2.0,
            ok,
            ..SegmentRecord::default()
        };
        SessionMeta {
            format: FORMAT,
            source,
            created: created.into(),
            drone: DroneInfo {
                name: drone.into(),
                firmware: Some([25, 2, 1]),
                ..DroneInfo::default()
            },
            venue: Venue {
                floor: "gym_hardwood".into(),
                ..Venue::default()
            },
            software: Default::default(),
            sim: None,
            routine: None,
            phases: vec![
                PhaseRecord {
                    id: "hover".into(),
                    ended: "done".into(),
                    ..PhaseRecord::default()
                },
                PhaseRecord {
                    id: "steps-s1".into(),
                    ended: "done".into(),
                    ..PhaseRecord::default()
                },
            ],
            segments: vec![
                seg("hover.hover", true),
                seg("steps-s1.pitch+50-0.5", true),
                seg("steps-s1.pitch-50-0.5", false),
            ],
            truth: vec![
                TruthRecord {
                    segment: "moves.f100".into(),
                    measured_cm: Some([101.0, -2.0]),
                    ..TruthRecord::default()
                },
                TruthRecord {
                    segment: "moves.b100".into(),
                    ..TruthRecord::default()
                },
            ],
            captures: vec![CaptureRecord {
                kind: "color".into(),
                label: "pad_red".into(),
                ..CaptureRecord::default()
            }],
            notes: String::new(),
        }
    }

    pub fn write_session(dir: &Path, m: &SessionMeta) {
        std::fs::create_dir_all(dir).unwrap();
        std::fs::write(
            dir.join(META_FILE),
            serde_json::to_string_pretty(m).unwrap(),
        )
        .unwrap();
    }

    #[test]
    fn sessions_are_found_below_the_roots_newest_first() {
        let root = scratch("scan");
        let data = root.join("sessions");
        write_session(
            &data.join("2026-12-14_100000_a"),
            &meta("a", "2026-12-14T10:00:00-06:00", Source::Real),
        );
        write_session(
            &data.join("2026-12-15_090000_b"),
            &meta("b", "2026-12-15T09:00:00-06:00", Source::Sim),
        );
        // not a session: no session.json
        std::fs::create_dir_all(data.join("notes")).unwrap();
        // the fidelity layout keeps a session inside a case folder
        let fid = root.join("fidelity");
        write_session(
            &fid.join("synthetic").join("session"),
            &meta("synth", "2026-12-01T08:00:00-06:00", Source::Sim),
        );
        let list = scan(&[(data, Origin::Data), (fid, Origin::Fidelity)]);
        let names: Vec<&str> = list.iter().map(|e| e.drone()).collect();
        assert_eq!(names, ["b", "a", "synth"]);
        assert_eq!(list[2].origin, Origin::Fidelity);
        assert_eq!(list[0].folder, "2026-12-15_090000_b");
        assert!(list.iter().all(|e| e.error.is_none()));
    }

    #[test]
    fn a_root_that_is_a_session_is_listed_once() {
        let root = scratch("self");
        let s = root.join("one");
        write_session(&s, &meta("x", "2026-12-15T09:00:00-06:00", Source::Sim));
        let list = scan(&[(s.clone(), Origin::Added), (root, Origin::Data)]);
        assert_eq!(list.len(), 1, "{list:?}");
        assert_eq!(list[0].origin, Origin::Added);
        // a missing root is no error, just nothing
        assert!(scan(&[(PathBuf::from("/nonexistent/sessions"), Origin::Data)]).is_empty());
    }

    #[test]
    fn a_broken_or_newer_session_is_listed_last_with_the_reason() {
        let root = scratch("broken");
        let ok = root.join("ok");
        write_session(&ok, &meta("ok", "2026-12-15T09:00:00-06:00", Source::Real));
        let bad = root.join("bad");
        std::fs::create_dir_all(&bad).unwrap();
        std::fs::write(bad.join(META_FILE), "{ not json").unwrap();
        let newer = root.join("newer");
        let mut m = meta("n", "2026-12-16T09:00:00-06:00", Source::Real);
        m.format = FORMAT + 1;
        write_session(&newer, &m);
        let list = scan(&[(root, Origin::Data)]);
        assert_eq!(list.len(), 3);
        assert_eq!(list[0].drone(), "ok");
        assert!(list[1].error.is_some() && list[2].error.is_some());
        let newer = list.iter().find(|e| e.folder == "newer").unwrap();
        assert!(
            newer.error.as_deref().unwrap().contains("newer"),
            "{:?}",
            newer.error
        );
        assert!(newer.meta.is_none());
    }

    #[test]
    fn the_summary_counts_what_the_fit_and_captures_get() {
        let e = SessionEntry {
            dir: PathBuf::from("/s/x"),
            folder: "x".into(),
            origin: Origin::Data,
            meta: Some(meta(
                "team-drone-a",
                "2026-12-15T14:03:22-06:00",
                Source::Real,
            )),
            error: None,
        };
        let s = e.summary();
        assert_eq!(s.drone, "team-drone-a");
        assert_eq!(s.date, "2026-12-15 14:03");
        assert_eq!(s.source, "real");
        assert_eq!(s.firmware, "25.2.1");
        assert_eq!(s.phases, "2");
        assert_eq!(s.segments, "2 of 3 ok");
        assert_eq!(s.captures, "1");
        assert_eq!(s.truth, "1 of 2 measured");
    }

    #[test]
    fn dates_and_firmware_read_well() {
        assert_eq!(short_date("2026-12-15T14:03:22-06:00"), "2026-12-15 14:03");
        assert_eq!(short_date("yesterday"), "yesterday");
        assert_eq!(firmware_text(Some([25, 2, 1])), "25.2.1");
        assert_eq!(firmware_text(None), "unknown");
    }
}
