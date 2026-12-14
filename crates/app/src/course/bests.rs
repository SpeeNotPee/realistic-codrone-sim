//! personal bests per course, mission and realism, kept in `bests.toml` in
//! the app's data folder (next to settings.toml). a higher score wins; on
//! the same score the run that used less match time wins. drills ranked by
//! time (their rules say so) compare the time they were finished in first,
//! and a finished run beats an unfinished one. a broken file is reported and
//! starts empty, never fatal

use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

pub const FILE_NAME: &str = "bests.toml";

/// one best run
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Best {
    /// the course file relative to assets/courses (or the course name for a
    /// course that has no file)
    pub course: String,
    /// the mission or drill id ("" if the course names none)
    #[serde(default)]
    pub mission: String,
    /// "ideal" or "realistic"
    pub realism: String,
    pub score: i64,
    /// match time used, s
    #[serde(default)]
    pub elapsed_s: f64,
    /// when, unix seconds
    #[serde(default)]
    pub at: u64,
    /// drills ranked by time: when every task was done, s (None = not done)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub time_s: Option<f64>,
    /// ranked by time (lower wins) rather than by score
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub by_time: bool,
}

impl Best {
    fn same_key(&self, other: &Best) -> bool {
        self.course == other.course
            && self.mission == other.mission
            && self.realism == other.realism
    }

    /// better than `other` (same key assumed)
    pub fn beats(&self, other: &Best) -> bool {
        let by_score = || {
            self.score > other.score
                || (self.score == other.score && self.elapsed_s < other.elapsed_s)
        };
        if !(self.by_time || other.by_time) {
            return by_score();
        }
        match (self.time_s, other.time_s) {
            (Some(a), Some(b)) => a < b || (a == b && self.score > other.score),
            (Some(_), None) => true,
            (None, Some(_)) => false,
            (None, None) => by_score(),
        }
    }
}

/// what recording a run did
#[derive(Debug, Clone, PartialEq)]
pub enum Recorded {
    /// the first run for this course, mission and realism
    First,
    /// a new best; the old one
    NewBest(Best),
    /// not a best; the standing one
    Short(Best),
}

impl Recorded {
    pub fn is_best(&self) -> bool {
        !matches!(self, Recorded::Short(_))
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Bests {
    #[serde(default, rename = "best")]
    pub entries: Vec<Best>,
}

impl Bests {
    pub fn get(&self, course: &str, mission: &str, realism: &str) -> Option<&Best> {
        self.entries
            .iter()
            .find(|b| b.course == course && b.mission == mission && b.realism == realism)
    }

    /// keep `run` if it's the best for its key
    pub fn record(&mut self, run: Best) -> Recorded {
        match self.entries.iter_mut().find(|b| b.same_key(&run)) {
            None => {
                self.entries.push(run);
                Recorded::First
            }
            Some(old) if run.beats(old) => {
                let previous = std::mem::replace(old, run);
                Recorded::NewBest(previous)
            }
            Some(old) => Recorded::Short(old.clone()),
        }
    }

    pub fn from_toml(text: &str) -> Result<Bests, String> {
        toml::from_str(text).map_err(|e| e.to_string())
    }

    pub fn to_toml(&self) -> String {
        toml::to_string_pretty(self).unwrap_or_default()
    }

    /// the file's bests; a missing file is empty, a broken one is reported
    /// (Err with the message) and empty
    pub fn load_from(path: &Path) -> (Bests, Option<String>) {
        match std::fs::read_to_string(path) {
            Ok(text) => match Bests::from_toml(&text) {
                Ok(b) => (b, None),
                Err(e) => (Bests::default(), Some(format!("{}: {e}", path.display()))),
            },
            Err(_) => (Bests::default(), None),
        }
    }

    pub fn save_to(&self, path: &Path) -> std::io::Result<()> {
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        std::fs::write(path, self.to_toml())
    }

    /// `bests.toml` in the data folder
    pub fn path() -> Option<PathBuf> {
        crate::settings::data_dir().map(|d| d.join(FILE_NAME))
    }
}

pub fn now_unix() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(course: &str, realism: &str, score: i64, elapsed: f64) -> Best {
        Best {
            course: course.into(),
            mission: "solo_piloting".into(),
            realism: realism.into(),
            score,
            elapsed_s: elapsed,
            at: 1,
            time_s: None,
            by_time: false,
        }
    }

    fn timed(time: Option<f64>, score: i64) -> Best {
        Best {
            time_s: time,
            by_time: true,
            ..run("drills/gate-run.json", "ideal", score, 60.0)
        }
    }

    #[test]
    fn timed_drills_rank_by_time_and_finished_runs_first() {
        let mut b = Bests::default();
        assert_eq!(b.record(timed(None, 30)), Recorded::First);
        assert!(
            b.record(timed(Some(40.0), 10)).is_best(),
            "finished beats unfinished"
        );
        assert!(!b.record(timed(None, 90)).is_best());
        assert!(!b.record(timed(Some(41.0), 99)).is_best(), "slower");
        assert!(b.record(timed(Some(35.5), 5)).is_best(), "faster");
        assert!(
            b.record(timed(Some(35.5), 6)).is_best(),
            "same time, more points"
        );
        let best = b
            .get("drills/gate-run.json", "solo_piloting", "ideal")
            .unwrap();
        assert_eq!((best.time_s, best.score), (Some(35.5), 6));
    }

    #[test]
    fn the_first_run_is_the_best_then_only_better_ones_replace_it() {
        let mut b = Bests::default();
        assert_eq!(b.record(run("a.json", "ideal", 50, 90.0)), Recorded::First);
        let r = b.record(run("a.json", "ideal", 40, 30.0));
        assert_eq!(r, Recorded::Short(run("a.json", "ideal", 50, 90.0)));
        assert!(!r.is_best());
        let r = b.record(run("a.json", "ideal", 70, 90.0));
        assert_eq!(r, Recorded::NewBest(run("a.json", "ideal", 50, 90.0)));
        assert_eq!(b.get("a.json", "solo_piloting", "ideal").unwrap().score, 70);
        assert_eq!(b.entries.len(), 1);
    }

    #[test]
    fn the_same_score_in_less_time_is_a_best() {
        let mut b = Bests::default();
        b.record(run("a.json", "ideal", 50, 90.0));
        assert!(b.record(run("a.json", "ideal", 50, 60.0)).is_best());
        assert!(
            !b.record(run("a.json", "ideal", 50, 60.0)).is_best(),
            "a tie isn't"
        );
    }

    #[test]
    fn courses_missions_and_realism_keep_their_own_bests() {
        let mut b = Bests::default();
        b.record(run("a.json", "ideal", 50, 90.0));
        assert_eq!(
            b.record(run("a.json", "realistic", 10, 90.0)),
            Recorded::First
        );
        assert_eq!(b.record(run("b.json", "ideal", 10, 90.0)), Recorded::First);
        let mut other = run("a.json", "ideal", 5, 90.0);
        other.mission = "solo_autonomous".into();
        assert_eq!(b.record(other), Recorded::First);
        assert_eq!(b.entries.len(), 4);
        assert_eq!(
            b.get("a.json", "solo_piloting", "realistic").unwrap().score,
            10
        );
        assert!(b.get("c.json", "solo_piloting", "ideal").is_none());
    }

    #[test]
    fn bests_survive_the_file() {
        let dir = std::env::temp_dir().join(format!("codrone-bests-{}", std::process::id()));
        let path = dir.join(FILE_NAME);
        let mut b = Bests::default();
        b.record(run("fast-track/solo-piloting.json", "ideal", 135, 88.5));
        b.record(run("drills/hover-box.json", "realistic", 30, 30.0));
        b.record(timed(Some(12.25), 3));
        b.save_to(&path).unwrap();
        let (back, err) = Bests::load_from(&path);
        assert_eq!(err, None);
        assert_eq!(back, b);
        // missing: empty, no complaint; broken: empty and reported
        let (none, err) = Bests::load_from(&dir.join("missing.toml"));
        assert!(none.entries.is_empty() && err.is_none());
        std::fs::write(&path, "best = 3").unwrap();
        let (broken, err) = Bests::load_from(&path);
        assert!(broken.entries.is_empty() && err.is_some());
        let _ = std::fs::remove_dir_all(dir);
        assert_eq!(Bests::from_toml("").unwrap(), Bests::default());
    }
}
