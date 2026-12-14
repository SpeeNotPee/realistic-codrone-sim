//! the match flow's pure logic: clock and countdown text, event and
//! checklist lines, the score timeline as plot points, when a match just
//! ended, course keys for the personal bests. no bevy, tested

use super::emu::{MatchEvent, MatchView, TaskProgress};
use courses::matchflow::MatchPhase;
use std::path::Path;

/// m:ss of a clock counting down: a started second still shows (1:30 at the
/// start, 0:00 only once time is up)
pub fn clock_text(seconds: f64) -> String {
    let s = seconds.max(0.0).ceil() as u64;
    format!("{}:{:02}", s / 60, s % 60)
}

/// m:ss of a time that counts up (event times)
pub fn elapsed_text(seconds: f64) -> String {
    let s = seconds.max(0.0).floor() as u64;
    format!("{}:{:02}", s / 60, s % 60)
}

/// the big countdown: 3, 2, 1, then GO once it's over
pub fn countdown_text(left: f64) -> String {
    if left > 0.0 {
        format!("{}", left.ceil() as u64)
    } else {
        "GO".to_string()
    }
}

/// +10, -5, 0
pub fn signed_points(p: i64) -> String {
    if p > 0 {
        format!("+{p}")
    } else {
        format!("{p}")
    }
}

/// "solo_piloting" -> "Solo piloting"
pub fn label_of(id: &str) -> String {
    let words = id.replace(['_', '-'], " ");
    let mut c = words.chars();
    match c.next() {
        Some(f) => f.to_uppercase().collect::<String>() + c.as_str(),
        None => String::new(),
    }
}

/// one line of the event feed
pub fn event_line(e: &MatchEvent) -> String {
    let mut s = format!("{}  {}", elapsed_text(e.at_s), e.text);
    if e.points != 0 {
        s.push_str(&format!("  {}", signed_points(e.points)));
    }
    s
}

/// (task label, progress, done) of a checklist row: "2 / 4" with a limit,
/// "3x" without, "-" when not done yet
pub fn task_row(t: &TaskProgress) -> (String, String, bool) {
    let progress = match (t.done, t.max) {
        (_, Some(max)) => format!("{} / {max}", t.done.min(max)),
        (0, None) => "-".to_string(),
        (n, None) => format!("{n}x"),
    };
    let done = match t.max {
        Some(max) => t.done >= max,
        None => t.done > 0,
    };
    (t.label.clone(), progress, done)
}

/// the score timeline as a step line from 0 s to `end_s`: the score holds
/// until the next change
pub fn timeline_points(timeline: &[(f64, i64)], end_s: f64) -> Vec<[f64; 2]> {
    let mut out: Vec<[f64; 2]> = vec![[0.0, 0.0]];
    let mut last = 0.0;
    for &(t, score) in timeline {
        let t = t.max(0.0);
        out.push([t, last]);
        out.push([t, score as f64]);
        last = score as f64;
    }
    let end = end_s.max(out.last().map_or(0.0, |p| p[0]));
    out.push([end, last]);
    out
}

/// did the match end between two polls (a summary is due)
pub fn just_ended(before: Option<MatchPhase>, now: Option<MatchPhase>) -> bool {
    now == Some(MatchPhase::Ended) && before.is_some_and(|b| b != MatchPhase::Ended)
}

/// events the feed hasn't shown yet (the view's list only grows during a
/// match; a shorter list is a new match)
pub fn new_events(view: &MatchView, seen: usize) -> &[MatchEvent] {
    if seen <= view.events.len() {
        &view.events[seen..]
    } else {
        &view.events[..]
    }
}

/// a course's key for the personal bests: its file relative to the courses
/// folder with / separators, else its file name, else its name
pub fn course_key(courses_dir: Option<&Path>, path: Option<&Path>, name: &str) -> String {
    match path {
        Some(p) => {
            let rel = courses_dir.and_then(|d| p.strip_prefix(d).ok());
            match rel {
                Some(r) => r
                    .components()
                    .map(|c| c.as_os_str().to_string_lossy())
                    .collect::<Vec<_>>()
                    .join("/"),
                None => p
                    .file_name()
                    .map_or(name.to_string(), |f| f.to_string_lossy().into_owned()),
            }
        }
        None => name.to_string(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn clocks_count_down_by_started_seconds() {
        assert_eq!(clock_text(90.0), "1:30");
        assert_eq!(clock_text(89.2), "1:30");
        assert_eq!(clock_text(60.0), "1:00");
        assert_eq!(clock_text(0.4), "0:01");
        assert_eq!(clock_text(0.0), "0:00");
        assert_eq!(clock_text(-3.0), "0:00");
        assert_eq!(elapsed_text(61.9), "1:01");
    }

    #[test]
    fn the_countdown_says_three_two_one_go() {
        let shown: Vec<String> = [2.9, 2.0, 1.5, 0.2, 0.0, -0.5]
            .iter()
            .map(|t| countdown_text(*t))
            .collect();
        assert_eq!(shown, ["3", "2", "2", "1", "GO", "GO"]);
    }

    #[test]
    fn events_and_tasks_read_well() {
        let e = MatchEvent {
            at_s: 12.4,
            text: "arch_red passed".into(),
            element: Some("arch_red".into()),
            points: 10,
        };
        assert_eq!(event_line(&e), "0:12  arch_red passed  +10");
        let quiet = MatchEvent { points: 0, ..e };
        assert_eq!(event_line(&quiet), "0:12  arch_red passed");
        assert_eq!(signed_points(-5), "-5");
        let t = |done, max| TaskProgress {
            id: "phase_1".into(),
            label: "Phase 1".into(),
            done,
            max,
            points: 0,
        };
        assert_eq!(
            task_row(&t(2, Some(4))),
            ("Phase 1".into(), "2 / 4".into(), false)
        );
        assert!(task_row(&t(4, Some(4))).2);
        assert_eq!(task_row(&t(5, Some(4))).1, "4 / 4", "never over the limit");
        assert_eq!(task_row(&t(0, None)).1, "-");
        assert_eq!(task_row(&t(3, None)), ("Phase 1".into(), "3x".into(), true));
        assert_eq!(label_of("solo_piloting"), "Solo piloting");
        assert_eq!(label_of("hover-box"), "Hover box");
        assert_eq!(label_of(""), "");
    }

    #[test]
    fn the_timeline_is_a_step_line_to_the_end() {
        let pts = timeline_points(&[(5.0, 10), (20.0, 25)], 90.0);
        assert_eq!(
            pts,
            vec![
                [0.0, 0.0],
                [5.0, 0.0],
                [5.0, 10.0],
                [20.0, 10.0],
                [20.0, 25.0],
                [90.0, 25.0]
            ]
        );
        assert_eq!(timeline_points(&[], 30.0), vec![[0.0, 0.0], [30.0, 0.0]]);
    }

    #[test]
    fn a_match_ends_once() {
        use MatchPhase::*;
        assert!(just_ended(Some(Running), Some(Ended)));
        assert!(just_ended(Some(Countdown), Some(Ended)));
        assert!(!just_ended(Some(Ended), Some(Ended)));
        assert!(!just_ended(None, Some(Ended)), "an old match seen at start");
        assert!(!just_ended(Some(Running), Some(Running)));
    }

    #[test]
    fn new_events_are_the_tail() {
        let ev = |t: f64| MatchEvent {
            at_s: t,
            text: String::new(),
            element: None,
            points: 0,
        };
        let v = MatchView {
            events: vec![ev(1.0), ev(2.0), ev(3.0)],
            ..MatchView::default()
        };
        assert_eq!(new_events(&v, 1).len(), 2);
        assert_eq!(new_events(&v, 3).len(), 0);
        assert_eq!(new_events(&v, 7).len(), 3, "a new match starts over");
    }

    #[test]
    fn course_keys_are_relative_paths() {
        let dir = PathBuf::from("/x/assets/courses");
        let p = dir.join("drills").join("hover-box.json");
        assert_eq!(
            course_key(Some(&dir), Some(&p), "Hover"),
            "drills/hover-box.json"
        );
        let other = PathBuf::from("/home/me/my-course.json");
        assert_eq!(
            course_key(Some(&dir), Some(&other), "Mine"),
            "my-course.json"
        );
        assert_eq!(course_key(Some(&dir), None, "Sandbox"), "Sandbox");
    }
}
