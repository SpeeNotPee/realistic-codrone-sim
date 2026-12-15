//! the fit engine's working state: every flight phase of the job as a
//! replay plan with its real signals, the usable segments with their
//! holdout flag, the measured landing points; plus the parallel replays and
//! the residuals each group's cost and the metrics are computed from.
//!
//! owner: fitting engine (M6 agent F).
//!
//! residuals, per group (engine.toml [[group]]):
//! - trace signals (vx, vy, height, yaw, battery_v): (sim - real) / scale at
//!   every real sample inside the segment window, scale = the signal's spec
//!   target (0.10 m/s, 3 cm, 5 deg, 0.05 V), so 1 means "at the target".
//!   yaw compares the turn since the window start, so heading offsets from
//!   earlier segments drop out
//! - statistics, one residual per segment (or per measured landing):
//!   mean over seeds of ln(sim statistic) - ln(real statistic)
//!   - landing_error: |measured - estimated| landing point, floored
//!   - flow_noise / baro_noise: per sample noise of RawFlow / pressure
//!
//! the cost is the mean squared residual. replays of one evaluation run in
//! parallel (one per phase and seed) and always use the same seeds, so a
//! Realistic cost is a smooth function of the parameters.

use crate::fit::{FitError, FitJob};
use crate::holdout::{param_f64, param_str, split, stratum};
use crate::optim::Stop;
use crate::replay::{PhasePlan, ReplayError, ReplayOptions, replay};
use crate::session::SegmentRecord;
use crate::settings::{GroupSpec, SignalId, Window, settings};
use crate::signals::{self, Series, Signals, between, pair, successive_noise};
use sim_core::{Profile, Realism};
use std::collections::BTreeMap;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

/// mixes the job seed with a phase and a seed number (splitmix64 finaliser)
fn mix(seed: u64, plan: usize, k: usize) -> u64 {
    let mut z = seed ^ (plan as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15) ^ ((k as u64) << 48);
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

/// a segment the fit can use
#[derive(Clone, Debug)]
pub struct Seg {
    pub plan: usize,
    pub session: usize,
    /// the id in results: the segment id, prefixed "<session>/" with more
    /// than one session
    pub id: String,
    pub rec: SegmentRecord,
    pub stratum: String,
    pub holdout: bool,
}

impl Seg {
    /// does a group's segment filter ("hover", "step:pitch", ...) take it
    pub fn matches(&self, filters: &[String]) -> bool {
        filters.iter().any(|f| match f.strip_prefix("step:") {
            Some(axis) => self.rec.kind == "step" && param_str(&self.rec, "axis") == Some(axis),
            None => self.rec.kind == *f,
        })
    }

    /// the compared window, session time
    pub fn window(&self, w: Window) -> (f64, f64) {
        let (a, b) = (self.rec.t_start, self.rec.t_end);
        let held = param_f64(&self.rec, "duration_s").map(|d| (a + d).min(b));
        match (w, held) {
            (Window::Pulse, Some(h)) => (a, h),
            (Window::Rest, Some(h)) => (h, b),
            _ => (a, b),
        }
    }
}

/// a move with a measured landing point
#[derive(Clone, Debug)]
pub struct Landing {
    pub plan: usize,
    /// index into Engine::segs of the move segment
    pub seg: usize,
    /// m, takeoff frame
    pub measured: [f64; 2],
    /// the drone's own Position at landing, m
    pub estimated: [f64; 2],
}

/// what one replay leaves for the costs and metrics
#[derive(Clone, Debug)]
pub struct Replayed {
    pub signals: Signals,
    /// true and estimated (telemetry frame) position at the end, m
    pub end_truth: [f64; 2],
    pub end_estimate: [f64; 2],
}

/// one replay to run
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Task {
    pub plan: usize,
    pub realism: Realism,
    pub seed: u64,
    pub until: Option<f64>,
}

/// a group's data: which segments, phases and seeds its cost uses
#[derive(Clone, Debug)]
pub struct GroupData {
    pub spec: GroupSpec,
    /// fit segments (indices into Engine::segs)
    pub fit: Vec<usize>,
    /// measured landings of fit moves (landing_error only)
    pub landings: Vec<usize>,
    /// (plan, until) to replay
    pub plans: Vec<(usize, Option<f64>)>,
    /// replays per plan
    pub seeds: usize,
}

impl GroupData {
    /// nothing to fit with
    pub fn is_empty(&self) -> bool {
        self.plans.is_empty()
    }
}

pub struct Engine<'a> {
    pub plans: Vec<PhasePlan>,
    pub real: Vec<Signals>,
    pub segs: Vec<Seg>,
    pub landings: Vec<Landing>,
    pub warnings: Vec<String>,
    /// the base profile's ocv curve (the battery % is read back through it)
    pub curve: Vec<f64>,
    cancel: &'a AtomicBool,
    seed: u64,
    threads: usize,
}

impl<'a> Engine<'a> {
    /// plans every phase with usable segments; `holdout_share` 1.0 holds out
    /// every usable segment (evaluate), else the stratified split
    pub fn new(
        job: &FitJob,
        cancel: &'a AtomicBool,
        all_held: bool,
    ) -> Result<Engine<'a>, FitError> {
        if job.sessions.is_empty() {
            return Err(FitError::NoData("no sessions".into()));
        }
        let s = settings();
        let move_cm = s.get("metrics.move_distance");
        let many = job.sessions.len() > 1;
        let mut plans = Vec::new();
        let mut segs = Vec::new();
        let mut warnings = Vec::new();
        let mut plan_of: BTreeMap<(usize, String), usize> = BTreeMap::new();
        for (si, session) in job.sessions.iter().enumerate() {
            for phase in &session.meta.phases {
                let usable: Vec<&SegmentRecord> = session
                    .meta
                    .segments
                    .iter()
                    .filter(|g| g.phase == phase.id && stratum(g, move_cm).is_some())
                    .collect();
                if usable.is_empty() {
                    continue;
                }
                let plan = PhasePlan::new(session, &phase.id, &job.base)
                    .map_err(|e| FitError::Replay(format!("{}: {e}", session.name())))?;
                if plan.real.iter().all(|t| t.rows.is_empty()) {
                    warnings.push(format!(
                        "{} {}: no telemetry, skipped",
                        session.name(),
                        phase.id
                    ));
                    continue;
                }
                warnings.extend(
                    plan.warnings
                        .iter()
                        .map(|w| format!("{}: {w}", session.name())),
                );
                let p = plans.len();
                plan_of.insert((si, phase.id.clone()), p);
                plans.push(plan);
                for rec in usable {
                    segs.push(Seg {
                        plan: p,
                        session: si,
                        id: if many {
                            format!("{}/{}", session.name(), rec.id)
                        } else {
                            rec.id.clone()
                        },
                        rec: rec.clone(),
                        stratum: stratum(rec, move_cm).unwrap_or_default(),
                        holdout: false,
                    });
                }
            }
        }
        if segs.is_empty() {
            return Err(FitError::NoData(
                "no usable flight segments (takeoff, land, hover, step, move, turn) in the sessions".into(),
            ));
        }
        let refs: Vec<(usize, &SegmentRecord)> = segs.iter().map(|g| (g.session, &g.rec)).collect();
        let held = if all_held {
            refs.iter().map(|(s, r)| (*s, r.id.clone())).collect()
        } else {
            split(&refs, job.holdout_share, job.seed, move_cm)
        };
        for g in &mut segs {
            g.holdout = held.contains(&(g.session, g.rec.id.clone()));
        }
        let real: Vec<Signals> = plans
            .iter()
            .map(|p| signals::extract(&p.real_by_kind()))
            .collect();
        let mut landings = Vec::new();
        for (si, session) in job.sessions.iter().enumerate() {
            for t in &session.meta.truth {
                let Some(m) = t.measured_cm else { continue };
                let Some(seg) = segs
                    .iter()
                    .position(|g| g.session == si && g.rec.id == t.segment)
                else {
                    continue;
                };
                let plan = segs[seg].plan;
                let estimated = match t.estimated_cm {
                    Some(e) => [e[0] / 100.0, e[1] / 100.0],
                    None => last_position(&plans[plan]).unwrap_or([f64::NAN; 2]),
                };
                if !estimated.iter().all(|v| v.is_finite()) {
                    continue;
                }
                landings.push(Landing {
                    plan,
                    seg,
                    measured: [m[0] / 100.0, m[1] / 100.0],
                    estimated,
                });
            }
        }
        let threads = std::thread::available_parallelism()
            .map(|n| n.get().saturating_sub(1).max(1))
            .unwrap_or(1);
        Ok(Engine {
            plans,
            real,
            segs,
            landings,
            warnings,
            curve: job.base.battery.ocv_curve.clone(),
            cancel,
            seed: job.seed,
            threads,
        })
    }

    /// the seed of replay `k` of plan `p`
    pub fn seed(&self, plan: usize, k: usize) -> u64 {
        mix(self.seed, plan, k)
    }

    /// runs the replays in parallel, results in task order
    pub fn replay_all(&self, profile: &Profile, tasks: &[Task]) -> Result<Vec<Replayed>, Stop> {
        if self.cancel.load(Ordering::Relaxed) {
            return Err(Stop);
        }
        let next = AtomicUsize::new(0);
        let out: Mutex<Vec<Option<Result<Replayed, ReplayError>>>> =
            Mutex::new(vec![None; tasks.len()]);
        let workers = self.threads.min(tasks.len()).max(1);
        std::thread::scope(|scope| {
            for _ in 0..workers {
                scope.spawn(|| {
                    loop {
                        let i = next.fetch_add(1, Ordering::Relaxed);
                        let Some(t) = tasks.get(i) else { break };
                        let plan = &self.plans[t.plan];
                        let opts = ReplayOptions {
                            realism: t.realism,
                            seed: t.seed,
                            until: t.until,
                        };
                        let r = replay(profile, plan, &opts, self.cancel).map(|trace| {
                            let end = trace.end;
                            let est = end.telemetry_position();
                            Replayed {
                                signals: signals::extract(&trace.by_kind(plan)),
                                end_truth: [end.truth.position.x, end.truth.position.y],
                                end_estimate: [est.x, est.y],
                            }
                        });
                        let failed = r.is_err();
                        if let Ok(mut o) = out.lock() {
                            o[i] = Some(r);
                        }
                        if failed {
                            break;
                        }
                    }
                });
            }
        });
        let results = out.into_inner().map_err(|_| Stop)?;
        let mut v = Vec::with_capacity(tasks.len());
        for r in results {
            match r {
                Some(Ok(x)) => v.push(x),
                _ => return Err(Stop),
            }
        }
        Ok(v)
    }

    /// which segments, landings and phases a group's cost uses
    pub fn group_data(&self, spec: &GroupSpec) -> GroupData {
        let fit: Vec<usize> = (0..self.segs.len())
            .filter(|i| !self.segs[*i].holdout && self.segs[*i].matches(&spec.segments))
            .collect();
        let wants_landings = spec.signals.contains(&SignalId::LandingError);
        let landings: Vec<usize> = (0..self.landings.len())
            .filter(|l| wants_landings && fit.contains(&self.landings[*l].seg))
            .collect();
        let mut until: BTreeMap<usize, Option<f64>> = BTreeMap::new();
        // every signal but the landing error is compared inside the windows
        if spec.signals.iter().any(|s| *s != SignalId::LandingError) {
            for i in &fit {
                let g = &self.segs[*i];
                let end = g.window(spec.window).1;
                let e = until.entry(g.plan).or_insert(Some(end));
                if let Some(u) = e {
                    *u = u.max(end);
                }
            }
        }
        for l in &landings {
            // the landing point needs the whole phase
            until.insert(self.landings[*l].plan, None);
        }
        let seeds = match spec.realism {
            Realism::Ideal => 1,
            Realism::Realistic if spec.signals.iter().any(|s| s.is_statistic()) => {
                settings().count("replay.stat_seeds").max(1)
            }
            Realism::Realistic => 1,
        };
        GroupData {
            spec: spec.clone(),
            fit,
            landings,
            plans: until.into_iter().collect(),
            seeds,
        }
    }

    /// the replays a group's cost needs
    pub fn group_tasks(&self, gd: &GroupData) -> Vec<Task> {
        let mut tasks = Vec::new();
        for (p, until) in &gd.plans {
            for k in 0..gd.seeds {
                tasks.push(Task {
                    plan: *p,
                    realism: gd.spec.realism,
                    seed: self.seed(*p, k),
                    until: *until,
                });
            }
        }
        tasks
    }

    /// the residual vector of a group with `profile`
    pub fn residuals(&self, gd: &GroupData, profile: &Profile) -> Result<Vec<f64>, Stop> {
        let tasks = self.group_tasks(gd);
        let runs = self.replay_all(profile, &tasks)?;
        // (plan) -> replays of that plan, seed order
        let mut by_plan: BTreeMap<usize, Vec<&Replayed>> = BTreeMap::new();
        for (t, r) in tasks.iter().zip(&runs) {
            by_plan.entry(t.plan).or_default().push(r);
        }
        let s = settings();
        let gap = s.get("signals.successive_gap");
        let floor = s.get("replay.drift_floor");
        let mut out = Vec::new();
        for sig in &gd.spec.signals {
            match sig {
                SignalId::LandingError => {
                    for l in &gd.landings {
                        let land = &self.landings[*l];
                        let Some(sims) = by_plan.get(&land.plan) else {
                            continue;
                        };
                        let mag = |a: [f64; 2], b: [f64; 2]| {
                            ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + floor * floor)
                                .sqrt()
                                .ln()
                        };
                        let real = mag(land.measured, land.estimated);
                        let sim = sims
                            .iter()
                            .map(|r| mag(r.end_truth, r.end_estimate))
                            .sum::<f64>()
                            / sims.len() as f64;
                        out.push(sim - real);
                    }
                }
                SignalId::FlowNoise | SignalId::BaroNoise => {
                    for i in &gd.fit {
                        let g = &self.segs[*i];
                        let Some(sims) = by_plan.get(&g.plan) else {
                            continue;
                        };
                        let (a, b) = g.window(gd.spec.window);
                        let stat = |x: &Signals| -> Option<f64> {
                            if *sig == SignalId::FlowNoise {
                                successive_noise(
                                    &[between(&x.flow_x, a, b), between(&x.flow_y, a, b)],
                                    gap,
                                )
                            } else {
                                successive_noise(&[between(&x.pressure, a, b)], gap)
                            }
                        };
                        let Some(real) = stat(&self.real[g.plan]).filter(|v| *v > 0.0) else {
                            continue;
                        };
                        let sim: Option<Vec<f64>> = sims
                            .iter()
                            .map(|r| stat(&r.signals).filter(|v| *v > 0.0))
                            .collect();
                        let Some(sim) = sim else { continue };
                        let mean = sim.iter().map(|v| v.ln()).sum::<f64>() / sim.len() as f64;
                        out.push(mean - real.ln());
                    }
                }
                _ => {
                    for i in &gd.fit {
                        let g = &self.segs[*i];
                        let Some(sims) = by_plan.get(&g.plan) else {
                            continue;
                        };
                        let (a, b) = g.window(gd.spec.window);
                        let pairs = self.pairs(*sig, &self.real[g.plan], &sims[0].signals, a, b);
                        let scale = scale(*sig);
                        out.extend(pairs.iter().map(|p| (p[2] - p[1]) / scale));
                    }
                }
            }
        }
        Ok(out)
    }

    /// (t, real, sim) of a trace signal inside [a, b], in the signal's unit
    /// (yaw: the turn since the first common sample)
    pub fn pairs(
        &self,
        sig: SignalId,
        real: &Signals,
        sim: &Signals,
        a: f64,
        b: f64,
    ) -> Vec<[f64; 3]> {
        let pick = |x: &'_ Signals| -> Series {
            match sig {
                SignalId::Vx => between(&x.vx, a, b).to_vec(),
                SignalId::Vy => between(&x.vy, a, b).to_vec(),
                SignalId::Height => between(&x.height, a, b).to_vec(),
                SignalId::Yaw => between(&x.yaw, a, b).to_vec(),
                SignalId::BatteryV => between(&x.battery, a, b)
                    .iter()
                    .map(|p| [p[0], signals::implied_voltage(p[1], &self.curve)])
                    .collect(),
                _ => Vec::new(),
            }
        };
        let mut p = pair(&pick(real), &pick(sim));
        if sig == SignalId::Yaw
            && let Some(first) = p.first().copied()
        {
            for q in &mut p {
                q[1] -= first[1];
                q[2] -= first[2];
            }
        }
        p
    }

    pub fn cancelled(&self) -> bool {
        self.cancel.load(Ordering::Relaxed)
    }
}

/// a trace signal's residual scale: its spec target, in the signal's unit
pub fn scale(sig: SignalId) -> f64 {
    let s = settings();
    match sig {
        SignalId::Vx | SignalId::Vy => s.get("metrics.step_velocity_rmse"),
        // the target is in cm, the signal in m
        SignalId::Height => s.get("metrics.hover_height_rmse") / 100.0,
        SignalId::Yaw => s.get("metrics.turn_yaw_error"),
        SignalId::BatteryV => s.get("metrics.battery_voltage_rmse"),
        _ => 1.0,
    }
}

/// the last Position of a phase, m (x, y)
fn last_position(plan: &PhasePlan) -> Option<[f64; 2]> {
    let k = plan.kinds.iter().position(|k| k == "Position")?;
    let t = &plan.real[k];
    let (x, y) = (t.col("x")?, t.col("y")?);
    t.rows.last().map(|r| [r[x], r[y]])
}
