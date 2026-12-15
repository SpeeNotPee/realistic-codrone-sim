//! the fit: tunes the profile's parameter groups in order against the
//! sessions' segments, holds 20 % of segments out for validation, and
//! returns the fitted values with uncertainty, the overlays and the metrics.
//!
//! owner: fitting engine (M6 agent F). the types and `run`'s signature are
//! pinned by the groundwork: the app (calibration screen) and the report
//! and cli code against them. add fields only with defaults the others
//! don't have to set (they read results, they don't build them).

use crate::cost::{Engine, GroupData, Replayed, Seg, Task};
use crate::groups::GroupId;
use crate::holdout::param_str;
use crate::metrics::{
    LandingSample, Metric, battery_voltage, hover_height, move_landing, step_velocity, turn_yaw,
};
use crate::optim::{OptimOptions, Stop, minimize};
use crate::session::Session;
use crate::settings::{GroupSpec, ParamSpec, SignalId, settings};
use crate::signals;
use crate::uncertainty::sigma;
use sim_core::{Profile, Realism};
use std::collections::BTreeMap;
use std::fmt;
use std::sync::atomic::AtomicBool;

/// what to fit
#[derive(Clone, Debug)]
pub struct FitJob {
    /// the starting profile (usually cde-default or the drone's last fit)
    pub base: Profile,
    /// its toml text, so the written profile keeps the comments
    pub base_text: String,
    pub sessions: Vec<Session>,
    /// groups to fit, in GroupId order; empty = all of them
    pub groups: Vec<GroupId>,
    /// share of segments held out for validation (spec: 0.2)
    pub holdout_share: f64,
    /// seed for the holdout split and any noise in the replays
    pub seed: u64,
    /// cap per group; 0 = the engine's default
    pub max_iterations: u32,
}

impl FitJob {
    /// a job with the spec's defaults: every group, 20 % holdout
    pub fn new(base: Profile, base_text: String, sessions: Vec<Session>) -> FitJob {
        FitJob {
            base,
            base_text,
            sessions,
            groups: Vec::new(),
            holdout_share: 0.2,
            seed: 1,
            max_iterations: 0,
        }
    }
}

/// progress while fitting (the screen shows it, the cli prints it)
#[derive(Clone, Debug, PartialEq)]
pub struct Progress {
    pub group: GroupId,
    /// 0-based index of the group in this job, and how many there are
    pub group_index: usize,
    pub group_count: usize,
    pub iteration: u32,
    pub max_iterations: u32,
    /// current best cost of this group
    pub cost: f64,
    pub message: String,
}

/// one fitted profile parameter
#[derive(Clone, Debug, PartialEq)]
pub struct FittedParam {
    /// profile key "section.name"
    pub key: String,
    /// the profile file's unit string (values are in file units)
    pub unit: String,
    pub before: Vec<f64>,
    pub after: Vec<f64>,
    /// one standard deviation per value, NaN when it can't be estimated
    pub sigma: Vec<f64>,
    pub group: GroupId,
    /// what the fit saw, for the profile note, e.g. "12 throttle steps, 2 sessions"
    pub note: String,
}

/// how one group went
#[derive(Clone, Debug, PartialEq)]
pub struct GroupResult {
    pub group: GroupId,
    /// fit segments used (holdout ones excluded)
    pub segments: Vec<String>,
    pub cost_before: f64,
    pub cost_after: f64,
    pub iterations: u32,
    pub converged: bool,
    /// Some(reason) = not fitted (no usable segments, cancelled, ...)
    pub skipped: Option<String>,
}

/// real vs simulated trace of one signal over one segment
#[derive(Clone, Debug, PartialEq)]
pub struct Overlay {
    pub segment: String,
    /// e.g. "vx", "vy", "height", "yaw", "battery"
    pub signal: String,
    pub unit: String,
    /// a holdout segment (validation, not fitted)
    pub holdout: bool,
    /// [t, value], t in s from the segment start
    pub real: Vec<[f64; 2]>,
    pub sim_before: Vec<[f64; 2]>,
    pub sim_after: Vec<[f64; 2]>,
}

#[derive(Clone, Debug)]
pub struct FitResult {
    /// the fitted profile (base with the fitted values)
    pub profile: Profile,
    pub params: Vec<FittedParam>,
    pub groups: Vec<GroupResult>,
    /// fidelity metrics on the holdout segments, against the spec targets
    pub metrics: Vec<Metric>,
    /// holdout segment ids
    pub holdout: Vec<String>,
    pub overlays: Vec<Overlay>,
    /// Session::name of each session used
    pub sessions: Vec<String>,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum FitError {
    /// nothing to fit with
    NoData(String),
    /// a session can't be replayed (unknown floor, bad commands, ...)
    Replay(String),
    Cancelled,
}

impl fmt::Display for FitError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            FitError::NoData(m) => write!(f, "nothing to fit: {m}"),
            FitError::Replay(m) => write!(f, "replay: {m}"),
            FitError::Cancelled => write!(f, "cancelled"),
        }
    }
}

impl std::error::Error for FitError {}

/// runs the fit. `progress` is called now and then from the calling thread;
/// setting `cancel` stops it within about a second (Err(Cancelled))
pub fn run(
    job: &FitJob,
    progress: &mut dyn FnMut(&Progress),
    cancel: &AtomicBool,
) -> Result<FitResult, FitError> {
    let engine = Engine::new(job, cancel, false)?;
    let builder = Builder::new(&job.base_text)?;
    let s = settings();
    let mut groups: Vec<GroupId> = if job.groups.is_empty() {
        GroupId::ALL.to_vec()
    } else {
        job.groups.clone()
    };
    groups.sort();
    groups.dedup();
    let count = groups.len();
    let mut values: BTreeMap<String, Vec<f64>> = BTreeMap::new();
    let mut params: Vec<FittedParam> = Vec::new();
    let mut results = Vec::new();
    let mut warnings = engine.warnings.clone();
    for (gi, group) in groups.iter().enumerate() {
        let spec = s.group(*group);
        let gd = engine.group_data(spec);
        let report = |iteration: u32, max: u32, cost: f64, message: String| Progress {
            group: *group,
            group_index: gi,
            group_count: count,
            iteration,
            max_iterations: max,
            cost,
            message,
        };
        let n = spec.params.len();
        let max_it = if job.max_iterations > 0 {
            job.max_iterations
        } else {
            (s.count("optimizer.iterations_base") + s.count("optimizer.iterations_per_param") * n)
                as u32
        };
        let skip = |reason: String| GroupResult {
            group: *group,
            segments: Vec::new(),
            cost_before: f64::NAN,
            cost_after: f64::NAN,
            iterations: 0,
            converged: false,
            skipped: Some(reason),
        };
        if gd.is_empty() {
            results.push(skip(no_segments_reason(spec)));
            continue;
        }
        progress(&report(
            0,
            max_it,
            f64::NAN,
            format!("{}: replaying the base profile", group.title()),
        ));
        let start: Vec<f64> = spec
            .params
            .iter()
            .map(|p| current(&values, &job.base, &p.key)[p.index])
            .collect();
        let bounds: Vec<(f64, f64)> = spec.params.iter().map(|p| (p.min, p.max)).collect();
        let with_x = |x: &[f64]| -> Vec<(String, Vec<f64>)> {
            let mut v = values.clone();
            for (p, xi) in spec.params.iter().zip(x) {
                let mut cur = v
                    .get(&p.key)
                    .cloned()
                    .unwrap_or_else(|| current(&values, &job.base, &p.key));
                cur[p.index] = *xi;
                v.insert(p.key.clone(), cur);
            }
            v.into_iter().collect()
        };
        let residuals = |x: &[f64]| -> Result<Vec<f64>, Stop> {
            match builder.build(&with_x(x)) {
                Ok((_, p)) => engine.residuals(&gd, &p),
                // a value the profile refuses: no residuals, worst cost
                Err(_) => Ok(Vec::new()),
            }
        };
        let mut cost = |x: &[f64]| -> Result<f64, Stop> {
            let r = residuals(x)?;
            if r.is_empty() {
                return Ok(f64::INFINITY);
            }
            Ok(r.iter().map(|v| v * v).sum::<f64>() / r.len() as f64)
        };
        let before = cost(&start).map_err(|_| FitError::Cancelled)?;
        if !before.is_finite() {
            results.push(skip(format!(
                "no samples to compare in {} fit segment(s)",
                gd.fit.len()
            )));
            continue;
        }
        let opts = OptimOptions {
            initial_step: s.get("optimizer.initial_step"),
            sd_tolerance: s.get("optimizer.sd_tolerance"),
            max_iterations: u64::from(max_it),
            penalty: s.get("optimizer.bound_penalty"),
        };
        let title = group.title();
        let found = minimize(&mut cost, &start, &bounds, &opts, &mut |it, best| {
            progress(&report(
                it.min(max_it),
                max_it,
                best,
                format!("{title}: iteration {it}, cost {best:.4}"),
            ))
        })
        .map_err(|_| FitError::Cancelled)?;
        let (x, after) = if found.cost < before {
            (found.x.clone(), found.cost)
        } else {
            (start.clone(), before)
        };
        progress(&report(
            found.iterations.min(max_it),
            max_it,
            after,
            format!("{title}: uncertainty"),
        ));
        let names: Vec<String> = spec
            .params
            .iter()
            .map(|p| param_name(p, &job.base))
            .collect();
        let mut resid = |x: &[f64]| residuals(x);
        let u = sigma(
            &mut resid,
            &x,
            &bounds,
            s.get("uncertainty.jacobian_step"),
            s.get("uncertainty.max_condition"),
            &names,
        )
        .map_err(|_| FitError::Cancelled)?;
        warnings.extend(u.warnings.iter().map(|w| format!("{title}: {w}")));
        let note = fit_note(&engine, &gd, job.sessions.len());
        for (j, p) in spec.params.iter().enumerate() {
            let mut cur = current(&values, &job.base, &p.key);
            cur[p.index] = x[j];
            values.insert(p.key.clone(), cur.clone());
            let base = &job.base.params[&p.key];
            match params.iter_mut().find(|f| f.key == p.key) {
                Some(f) => {
                    f.after = cur;
                    f.sigma[p.index] = u.sigma[j];
                    f.group = *group;
                    f.note = note.clone();
                }
                None => {
                    let mut sig = vec![f64::NAN; cur.len()];
                    sig[p.index] = u.sigma[j];
                    params.push(FittedParam {
                        key: p.key.clone(),
                        unit: base.unit.clone(),
                        before: base.value.clone(),
                        after: cur,
                        sigma: sig,
                        group: *group,
                        note: note.clone(),
                    });
                }
            }
        }
        results.push(GroupResult {
            group: *group,
            segments: gd.fit.iter().map(|i| engine.segs[*i].id.clone()).collect(),
            cost_before: before,
            cost_after: after,
            iterations: found.iterations,
            converged: found.converged,
            skipped: None,
        });
    }
    let all: Vec<(String, Vec<f64>)> = values.into_iter().collect();
    let (_, profile) = builder.build(&all).map_err(FitError::Replay)?;
    let last = groups.last().copied().unwrap_or(GroupId::MotorThrust);
    progress(&Progress {
        group: last,
        group_index: count.saturating_sub(1),
        group_count: count,
        iteration: 0,
        max_iterations: 0,
        cost: f64::NAN,
        message: "metrics and overlays on the holdout".into(),
    });
    let scored = score(&engine, &job.base, &profile, false).map_err(|_| FitError::Cancelled)?;
    warnings.extend(scored.warnings);
    Ok(FitResult {
        profile,
        params,
        groups: results,
        metrics: scored.metrics,
        holdout: engine
            .segs
            .iter()
            .filter(|g| g.holdout)
            .map(|g| g.id.clone())
            .collect(),
        overlays: scored.overlays,
        sessions: job.sessions.iter().map(|s| s.name()).collect(),
        warnings,
    })
}

/// scores `job.base` as it is, no fitting: every usable segment counts as
/// held out (the cli's report and the fidelity ci). params and groups are
/// empty, overlays have sim_after == sim_before
pub fn evaluate(
    job: &FitJob,
    progress: &mut dyn FnMut(&Progress),
    cancel: &AtomicBool,
) -> Result<FitResult, FitError> {
    let engine = Engine::new(job, cancel, true)?;
    progress(&Progress {
        group: GroupId::MotorThrust,
        group_index: 0,
        group_count: 1,
        iteration: 0,
        max_iterations: 0,
        cost: f64::NAN,
        message: "replaying the profile on every segment".into(),
    });
    let scored = score(&engine, &job.base, &job.base, true).map_err(|_| FitError::Cancelled)?;
    let mut warnings = engine.warnings.clone();
    warnings.extend(scored.warnings);
    Ok(FitResult {
        profile: job.base.clone(),
        params: Vec::new(),
        groups: Vec::new(),
        metrics: scored.metrics,
        holdout: engine.segs.iter().map(|g| g.id.clone()).collect(),
        overlays: scored.overlays,
        sessions: job.sessions.iter().map(|s| s.name()).collect(),
        warnings,
    })
}

/// the base profile text with `values` (key, full value list in file units)
/// swapped in, and the profile it loads as. comments, notes and order stay.
/// Err names the key that can't be written (unknown, wrong length) or why
/// the result doesn't load
pub fn profile_with(
    base_text: &str,
    values: &[(String, Vec<f64>)],
) -> Result<(String, Profile), String> {
    Builder::new(base_text)
        .map_err(|e| e.to_string())?
        .build(values)
}

/// the base document parsed once, values swapped in per evaluation
struct Builder {
    doc: toml_edit::DocumentMut,
}

impl Builder {
    fn new(base_text: &str) -> Result<Builder, FitError> {
        let doc = base_text
            .parse::<toml_edit::DocumentMut>()
            .map_err(|e| FitError::Replay(format!("base profile: {e}")))?;
        Ok(Builder { doc })
    }

    fn build(&self, values: &[(String, Vec<f64>)]) -> Result<(String, Profile), String> {
        let mut doc = self.doc.clone();
        for (key, v) in values {
            let missing = || format!("no parameter {key} in the profile");
            let (section, name) = key.split_once('.').ok_or_else(missing)?;
            let item = doc
                .get_mut(section)
                .and_then(|t| t.get_mut(name))
                .and_then(|t| t.get_mut("value"))
                .ok_or_else(missing)?;
            let old = item.as_value().ok_or_else(missing)?;
            let (len, ints) = match old {
                toml_edit::Value::Array(a) => (a.len(), a.iter().all(|x| x.is_integer())),
                other => (1, other.is_integer()),
            };
            if len != v.len() {
                return Err(format!(
                    "{key}: {} value(s) given, the profile has {len}",
                    v.len()
                ));
            }
            if let Some(bad) = v.iter().find(|x| !x.is_finite()) {
                return Err(format!("{key}: {bad} is not a finite number"));
            }
            let one = |x: f64| -> toml_edit::Value {
                if ints && x.fract() == 0.0 && x.abs() < 9.0e15 {
                    toml_edit::Value::from(x as i64)
                } else {
                    toml_edit::Value::from(x)
                }
            };
            let new = if matches!(old, toml_edit::Value::Array(_)) {
                toml_edit::Value::Array(v.iter().map(|x| one(*x)).collect())
            } else {
                one(v[0])
            };
            let decor = old.decor().clone();
            let mut new = new;
            *new.decor_mut() = decor;
            *item = toml_edit::Item::Value(new);
        }
        let text = doc.to_string();
        let profile = Profile::from_toml_str(&text).map_err(|e| e.to_string())?;
        Ok((text, profile))
    }
}

/// a key's value list as fitted so far, else as in the base profile
fn current(values: &BTreeMap<String, Vec<f64>>, base: &Profile, key: &str) -> Vec<f64> {
    values
        .get(key)
        .cloned()
        .or_else(|| base.params.get(key).map(|p| p.value.clone()))
        .unwrap_or_default()
}

/// "key" or "key[i]" for list values
fn param_name(p: &ParamSpec, base: &Profile) -> String {
    let len = base.params.get(&p.key).map_or(1, |x| x.value.len());
    if len > 1 {
        format!("{}[{}]", p.key, p.index)
    } else {
        p.key.clone()
    }
}

/// why a group has nothing to fit with
fn no_segments_reason(spec: &GroupSpec) -> String {
    if spec.signals.contains(&SignalId::LandingError) {
        return format!(
            "no fit segments with a measured landing point (needs {} with a TruthRecord)",
            spec.segments.join(", ")
        );
    }
    format!("no fit segments (needs {})", spec.segments.join(", "))
}

/// what the fit saw, for the profile note: "12 fit segments (step:yaw 8,
/// turn 4), 1 session"
fn fit_note(engine: &Engine, gd: &GroupData, sessions: usize) -> String {
    let mut by: BTreeMap<String, usize> = BTreeMap::new();
    for i in &gd.fit {
        let g = &engine.segs[*i];
        let k = if g.rec.kind == "step" {
            g.stratum.clone()
        } else {
            g.rec.kind.clone()
        };
        *by.entry(k).or_default() += 1;
    }
    let parts: Vec<String> = by.iter().map(|(k, n)| format!("{k} {n}")).collect();
    let mut note = format!(
        "{} fit segments ({}), {} session{}",
        gd.fit.len(),
        parts.join(", "),
        sessions,
        if sessions == 1 { "" } else { "s" }
    );
    if !gd.landings.is_empty() {
        note.push_str(&format!(", {} measured landings", gd.landings.len()));
    }
    note
}

/// what scoring gives
struct Scored {
    metrics: Vec<Metric>,
    overlays: Vec<Overlay>,
    warnings: Vec<String>,
}

/// the trace signals an overlay of this segment shows
fn overlay_signals(g: &Seg) -> Vec<SignalId> {
    let s = g.stratum.as_str();
    if s == "step:pitch" || s == "step:roll" || s.starts_with("move") {
        vec![SignalId::Vx, SignalId::Vy]
    } else if s == "step:yaw" || s.starts_with("turn") {
        vec![SignalId::Yaw]
    } else if s == "hover" {
        vec![SignalId::Height, SignalId::BatteryV]
    } else {
        vec![SignalId::Height]
    }
}

/// every `stride`-th point so a trace has at most `max` points
fn thin(points: Vec<[f64; 2]>, max: usize) -> Vec<[f64; 2]> {
    if points.len() <= max || max == 0 {
        return points;
    }
    let stride = points.len().div_ceil(max);
    points.into_iter().step_by(stride).collect()
}

/// metrics on the held out segments and overlays of every segment, for the
/// base (`before`) and the fitted (`after`) profile
fn score(engine: &Engine, before: &Profile, after: &Profile, same: bool) -> Result<Scored, Stop> {
    let s = settings();
    let n = engine.plans.len();
    let ideal: Vec<Task> = (0..n)
        .map(|plan| Task {
            plan,
            realism: Realism::Ideal,
            seed: engine.seed(plan, 0),
            until: None,
        })
        .collect();
    let realistic: Vec<Task> = ideal
        .iter()
        .map(|t| Task {
            realism: Realism::Realistic,
            ..*t
        })
        .collect();
    let mut tasks = ideal.clone();
    tasks.extend(realistic.iter().copied());
    let after_runs = engine.replay_all(after, &tasks)?;
    let before_runs = if same {
        after_runs.clone()
    } else {
        engine.replay_all(before, &tasks)?
    };
    let (after_i, after_r) = after_runs.split_at(n);
    let (before_i, before_r) = before_runs.split_at(n);
    let pick = |sig: SignalId, i: usize| -> (&Replayed, &Replayed) {
        if sig == SignalId::BatteryV {
            (&before_r[i], &after_r[i])
        } else {
            (&before_i[i], &after_i[i])
        }
    };
    // metrics on the holdout
    let mut vel = (Vec::new(), 0);
    let mut height = (Vec::new(), 0);
    let mut yaw = (Vec::new(), 0);
    let mut battery = (Vec::new(), 0);
    for g in engine.segs.iter().filter(|g| g.holdout) {
        let real = &engine.real[g.plan];
        let (a, b) = (g.rec.t_start, g.rec.t_end);
        let add = |acc: &mut (Vec<[f64; 3]>, usize), sigs: &[SignalId]| {
            let before = acc.0.len();
            for sig in sigs {
                let sim = &pick(*sig, g.plan).1.signals;
                acc.0.extend(engine.pairs(*sig, real, sim, a, b));
            }
            if acc.0.len() > before {
                acc.1 += 1;
            }
        };
        match g.stratum.as_str() {
            "step:pitch" | "step:roll" => add(&mut vel, &[SignalId::Vx, SignalId::Vy]),
            "hover" => add(&mut height, &[SignalId::Height]),
            "turn:360" => add(&mut yaw, &[SignalId::Yaw]),
            _ => {}
        }
        add(&mut battery, &[SignalId::BatteryV]);
    }
    let landings: Vec<LandingSample> = engine
        .landings
        .iter()
        .filter(|l| {
            let g = &engine.segs[l.seg];
            g.holdout && g.stratum.starts_with("move:100")
        })
        .map(|l| {
            let g = &engine.segs[l.seg];
            LandingSample {
                segment: g.id.clone(),
                direction: param_str(&g.rec, "direction").unwrap_or("unknown").into(),
                measured: l.measured,
                simulated: after_i[l.plan].end_truth,
            }
        })
        .collect();
    let metrics = vec![
        step_velocity(&vel.0, vel.1),
        hover_height(&height.0, height.1),
        turn_yaw(&yaw.0, yaw.1),
        battery_voltage(&battery.0, battery.1),
        move_landing(&landings),
    ];
    // overlays of every segment
    let max = s.count("overlays.max_points");
    let mut overlays = Vec::new();
    for g in &engine.segs {
        let real = &engine.real[g.plan];
        let (a, b) = (g.rec.t_start, g.rec.t_end);
        for sig in overlay_signals(g) {
            let (bf, af) = pick(sig, g.plan);
            let pa = engine.pairs(sig, real, &af.signals, a, b);
            if pa.is_empty() {
                continue;
            }
            let pb = engine.pairs(sig, real, &bf.signals, a, b);
            let rel = |p: &[[f64; 3]], col: usize| -> Vec<[f64; 2]> {
                thin(p.iter().map(|q| [q[0] - a, q[col]]).collect(), max)
            };
            overlays.push(Overlay {
                segment: g.id.clone(),
                signal: sig.name().into(),
                unit: sig.unit().into(),
                holdout: g.holdout,
                real: rel(&pa, 1),
                sim_before: rel(&pb, 2),
                sim_after: rel(&pa, 2),
            });
        }
    }
    let warnings = timing_warnings(engine, after_i, s.get("signals.state_timing_warn"));
    Ok(Scored {
        metrics,
        overlays,
        warnings,
    })
}

/// when the flight state first becomes `to` after being `from`
fn first_change(state: &[[f64; 2]], from: u8, to: u8) -> Option<f64> {
    signals::transitions(&state.to_vec())
        .into_iter()
        .find(|(_, f, t)| *f == from && *t == to)
        .map(|(t, _, _)| t)
}

/// a warning when the replays reach Flight or Ready far from when the log did
fn timing_warnings(engine: &Engine, replays: &[Replayed], limit: f64) -> Vec<String> {
    use cde_protocol::enums::ModeFlight;
    let pairs = [
        (
            "Flight after TakeOff",
            ModeFlight::TakeOff.raw(),
            ModeFlight::Flight.raw(),
        ),
        (
            "Ready after Landing",
            ModeFlight::Landing.raw(),
            ModeFlight::Ready.raw(),
        ),
    ];
    let mut out = Vec::new();
    for (what, from, to) in pairs {
        let gaps: Vec<f64> = engine
            .real
            .iter()
            .zip(replays)
            .filter_map(|(real, sim)| {
                let r = first_change(&real.flight_state, from, to)?;
                let s = first_change(&sim.signals.flight_state, from, to)?;
                Some(s - r)
            })
            .collect();
        if gaps.is_empty() {
            continue;
        }
        let mean = gaps.iter().sum::<f64>() / gaps.len() as f64;
        if mean.abs() > limit {
            out.push(format!(
                "flight state timing: the replay reports {what} {:.2} s {} than the log on average ({} phases); the profile's takeoff/landing timing (measured, not fitted) may not match this drone or firmware",
                mean.abs(),
                if mean > 0.0 { "later" } else { "earlier" },
                gaps.len()
            ));
        }
    }
    out
}
