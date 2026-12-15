//! the holdout split: which segments validate instead of fitting.
//!
//! owner: fitting engine (M6 agent F).
//!
//! the spec holds out 20 % of segments. the split is stratified: segments
//! are grouped by what they test (`stratum`), and each stratum gives
//! round(share x n) of its segments to the holdout, at least one and at
//! most n - 1 when it has two or more, so every kind keeps fit and holdout
//! segments where it can. a one-segment stratum stays in the fit. which
//! ones go is a seeded shuffle of the stratum in (session, id) order, so
//! the same seed gives the same split.

use crate::session::SegmentRecord;
use sim_core::rng::Rng;
use std::collections::{BTreeMap, BTreeSet};

/// the segment kinds the fit uses (speed, truth and capture segments carry
/// no motion to compare)
pub const FIT_KINDS: [&str; 6] = ["takeoff", "land", "hover", "step", "move", "turn"];

/// a segment parameter as a number
pub fn param_f64(seg: &SegmentRecord, name: &str) -> Option<f64> {
    seg.params.get(name)?.as_f64()
}

/// a segment parameter as text
pub fn param_str<'a>(seg: &'a SegmentRecord, name: &str) -> Option<&'a str> {
    seg.params.get(name)?.as_str()
}

/// what a segment tests, for the stratified split and the group filters:
/// "step:<axis>", "move:100:<direction>" for the metric's 100 cm moves (one
/// stratum per direction, so each direction keeps a held out move), "turn:360"
/// for full turns, else the kind. None for segments the fit doesn't use
/// (other kinds, or cut short)
pub fn stratum(seg: &SegmentRecord, move_cm: f64) -> Option<String> {
    if !seg.ok || !FIT_KINDS.contains(&seg.kind.as_str()) {
        return None;
    }
    Some(match seg.kind.as_str() {
        "step" => format!("step:{}", param_str(seg, "axis").unwrap_or("unknown")),
        "move" if param_f64(seg, "distance_cm").is_some_and(|d| (d - move_cm).abs() < 0.5) => {
            format!(
                "move:100:{}",
                param_str(seg, "direction").unwrap_or("unknown")
            )
        }
        "turn" if param_f64(seg, "degrees").is_some_and(|d| (d.abs() - 360.0).abs() < 0.5) => {
            "turn:360".into()
        }
        k => k.into(),
    })
}

/// a stable 64 bit hash of a string (fnv-1a), to give each stratum its own
/// shuffle stream
fn fnv(s: &str) -> u64 {
    const OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
    const PRIME: u64 = 0x0000_0100_0000_01b3;
    s.bytes()
        .fold(OFFSET, |h, b| (h ^ u64::from(b)).wrapping_mul(PRIME))
}

/// how many of a stratum of `n` go to the holdout
pub fn holdout_count(n: usize, share: f64) -> usize {
    if n < 2 {
        return 0;
    }
    ((share.clamp(0.0, 1.0) * n as f64).round() as usize).clamp(1, n - 1)
}

/// the holdout: (session index, segment id) of the held out segments.
/// `segments` are (session index, record) of every segment of the job
pub fn split(
    segments: &[(usize, &SegmentRecord)],
    share: f64,
    seed: u64,
    move_cm: f64,
) -> BTreeSet<(usize, String)> {
    let mut strata: BTreeMap<String, Vec<(usize, String)>> = BTreeMap::new();
    for (s, seg) in segments {
        if let Some(k) = stratum(seg, move_cm) {
            strata.entry(k).or_default().push((*s, seg.id.clone()));
        }
    }
    let mut out = BTreeSet::new();
    if share <= 0.0 {
        return out;
    }
    for (k, mut members) in strata {
        members.sort();
        let mut rng = Rng::new(seed ^ fnv(&k));
        // fisher-yates
        for i in (1..members.len()).rev() {
            let j = ((rng.next_f64() * (i + 1) as f64) as usize).min(i);
            members.swap(i, j);
        }
        let n = holdout_count(members.len(), share);
        out.extend(members.into_iter().take(n));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn seg(id: &str, kind: &str, params: &[(&str, serde_json::Value)]) -> SegmentRecord {
        SegmentRecord {
            id: id.into(),
            phase: "p".into(),
            kind: kind.into(),
            params: params
                .iter()
                .map(|(k, v)| (k.to_string(), v.clone()))
                .collect(),
            t_start: 0.0,
            t_end: 1.0,
            ok: true,
            notes: String::new(),
        }
    }

    fn routine() -> Vec<SegmentRecord> {
        let mut v = Vec::new();
        for i in 0..10 {
            v.push(seg(
                &format!("p.pitch{i}"),
                "step",
                &[("axis", json!("pitch"))],
            ));
        }
        for i in 0..5 {
            v.push(seg(&format!("p.yaw{i}"), "step", &[("axis", json!("yaw"))]));
        }
        for i in 0..4 {
            v.push(seg(&format!("p.hover{i}"), "hover", &[]));
        }
        v.push(seg("p.turn360", "turn", &[("degrees", json!(360.0))]));
        v.push(seg("p.turn-360", "turn", &[("degrees", json!(-360.0))]));
        v.push(seg("p.turn90", "turn", &[("degrees", json!(90.0))]));
        v.push(seg("p.speed", "speed", &[("level", json!(2))]));
        let mut short = seg("p.cut", "hover", &[]);
        short.ok = false;
        v.push(short);
        v
    }

    #[test]
    fn strata_follow_kind_axis_and_the_metric_moves_and_turns() {
        let s = seg("a", "step", &[("axis", json!("roll"))]);
        assert_eq!(stratum(&s, 100.0).as_deref(), Some("step:roll"));
        let m = seg(
            "m",
            "move",
            &[("distance_cm", json!(100.0)), ("direction", json!("left"))],
        );
        assert_eq!(stratum(&m, 100.0).as_deref(), Some("move:100:left"));
        let m = seg("m", "move", &[("distance_cm", json!(50.0))]);
        assert_eq!(stratum(&m, 100.0).as_deref(), Some("move"));
        let t = seg("t", "turn", &[("degrees", json!(-360))]);
        assert_eq!(stratum(&t, 100.0).as_deref(), Some("turn:360"));
        assert_eq!(stratum(&seg("s", "speed", &[]), 100.0), None);
    }

    #[test]
    fn each_stratum_keeps_fit_and_holdout_segments() {
        let segs = routine();
        let refs: Vec<(usize, &SegmentRecord)> = segs.iter().map(|s| (0, s)).collect();
        let h = split(&refs, 0.2, 1, 100.0);
        let count = |prefix: &str| h.iter().filter(|(_, id)| id.starts_with(prefix)).count();
        assert_eq!(count("p.pitch"), 2, "20 % of 10");
        assert_eq!(count("p.yaw"), 1, "20 % of 5");
        assert_eq!(count("p.hover"), 1, "at least one of 4");
        assert_eq!(
            count("p.turn-360") + count("p.turn360"),
            1,
            "one of the two full turns"
        );
        assert_eq!(count("p.turn90"), 0, "a single segment stays in the fit");
        assert!(!h.iter().any(|(_, id)| id == "p.speed" || id == "p.cut"));
    }

    #[test]
    fn the_split_is_deterministic_from_the_seed() {
        let segs = routine();
        let refs: Vec<(usize, &SegmentRecord)> = segs.iter().map(|s| (0, s)).collect();
        assert_eq!(split(&refs, 0.2, 5, 100.0), split(&refs, 0.2, 5, 100.0));
        let differs = (6..20).any(|s| split(&refs, 0.2, s, 100.0) != split(&refs, 0.2, 5, 100.0));
        assert!(differs, "other seeds pick other segments");
        assert!(split(&refs, 0.0, 5, 100.0).is_empty());
    }

    #[test]
    fn holdout_counts_round_and_keep_one_on_each_side() {
        assert_eq!(holdout_count(1, 0.2), 0);
        assert_eq!(holdout_count(2, 0.2), 1);
        assert_eq!(holdout_count(10, 0.2), 2);
        assert_eq!(holdout_count(36, 0.2), 7);
        assert_eq!(holdout_count(3, 0.99), 2);
    }
}
