//! bounded nelder-mead (argmin) over a group's parameters.
//!
//! owner: fitting engine (M6 agent F).
//!
//! argmin's nelder-mead is unbounded, so it works on each parameter's share
//! of its bound range (u = (x - min) / (max - min)). the cost is taken at
//! the clamped point, plus optimizer.bound_penalty x (distance outside)^2,
//! so the simplex walks back inside and the cost never sees an out of
//! bounds value. the starting simplex is the start point plus one step of
//! optimizer.initial_step along each axis (toward the inside).

use argmin::core::observers::{Observe, ObserverMode};
use argmin::core::{CostFunction, Executor, KV, State, TerminationReason};
use argmin::solver::neldermead::NelderMead;
use std::cell::RefCell;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

/// the cost function asked to stop (the job was cancelled)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stop;

/// how to search
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OptimOptions {
    /// initial simplex size, share of each bound range
    pub initial_step: f64,
    /// stop when the simplex costs' standard deviation is below this
    pub sd_tolerance: f64,
    pub max_iterations: u64,
    /// cost per squared share of the range outside the bounds
    pub penalty: f64,
}

/// how the search went
#[derive(Clone, Debug, PartialEq)]
pub struct OptimResult {
    /// best point, inside the bounds
    pub x: Vec<f64>,
    pub cost: f64,
    pub iterations: u32,
    /// stopped on the tolerance, not the iteration cap
    pub converged: bool,
    /// cost function calls
    pub evaluations: usize,
}

/// a cost function of the bounded parameters
pub type CostFn<'a> = dyn FnMut(&[f64]) -> Result<f64, Stop> + 'a;

/// the problem argmin sees: the cost on the unit cube of the bounds
struct Problem<'a> {
    f: RefCell<&'a mut CostFn<'a>>,
    on_eval: RefCell<&'a mut dyn FnMut(u32, f64)>,
    bounds: Vec<(f64, f64)>,
    penalty: f64,
    /// the solver's iteration, kept up to date by the observer
    iteration: Arc<AtomicU64>,
    stopped: Arc<AtomicBool>,
    best: &'a RefCell<(f64, Vec<f64>)>,
    evaluations: &'a RefCell<usize>,
}

impl Problem<'_> {
    fn point(&self, u: &[f64]) -> (Vec<f64>, f64) {
        let mut outside = 0.0;
        let x = u
            .iter()
            .zip(&self.bounds)
            .map(|(ui, (lo, hi))| {
                let c = ui.clamp(0.0, 1.0);
                outside += (ui - c) * (ui - c);
                lo + c * (hi - lo)
            })
            .collect();
        (x, outside)
    }
}

impl CostFunction for Problem<'_> {
    type Param = Vec<f64>;
    type Output = f64;

    fn cost(&self, u: &Vec<f64>) -> Result<f64, argmin::core::Error> {
        // after a stop nothing more is evaluated. nelder-mead's init can't
        // take an error, so the remaining calls get +inf and the observer
        // ends the run after this iteration
        if self.stopped.load(Ordering::Relaxed) {
            return Ok(f64::INFINITY);
        }
        let (x, outside) = self.point(u);
        let c = match (self.f.borrow_mut())(&x) {
            Ok(c) => c,
            Err(Stop) => {
                self.stopped.store(true, Ordering::Relaxed);
                return Ok(f64::INFINITY);
            }
        };
        *self.evaluations.borrow_mut() += 1;
        let total = c + self.penalty * outside;
        {
            let mut best = self.best.borrow_mut();
            if total < best.0 || best.1.is_empty() {
                *best = (total, x);
            }
        }
        let best = self.best.borrow().0;
        let it = self.iteration.load(Ordering::Relaxed) as u32;
        (self.on_eval.borrow_mut())(it, best);
        Ok(if total.is_nan() { f64::INFINITY } else { total })
    }
}

/// keeps the iteration count for the progress reports and ends the run
/// after a stop
struct Watch {
    iteration: Arc<AtomicU64>,
    stopped: Arc<AtomicBool>,
}

impl<I: State> Observe<I> for Watch {
    fn observe_iter(&mut self, state: &I, _kv: &KV) -> Result<(), argmin::core::Error> {
        self.iteration.store(state.get_iter(), Ordering::Relaxed);
        if self.stopped.load(Ordering::Relaxed) {
            return Err(argmin::core::Error::msg("stopped"));
        }
        Ok(())
    }
}

/// minimizes `cost` over `bounds` (min, max per parameter) from `x0`.
/// `on_eval(iteration, best cost so far)` is called after every cost
/// evaluation, from this thread. Err(Stop) as soon as `cost` returns it
pub fn minimize(
    cost: &mut dyn FnMut(&[f64]) -> Result<f64, Stop>,
    x0: &[f64],
    bounds: &[(f64, f64)],
    opts: &OptimOptions,
    on_eval: &mut dyn FnMut(u32, f64),
) -> Result<OptimResult, Stop> {
    let u0: Vec<f64> = x0
        .iter()
        .zip(bounds)
        .map(|(x, (lo, hi))| ((x - lo) / (hi - lo)).clamp(0.0, 1.0))
        .collect();
    let mut simplex = vec![u0.clone()];
    for i in 0..u0.len() {
        let mut v = u0.clone();
        v[i] += if u0[i] + opts.initial_step <= 1.0 {
            opts.initial_step
        } else {
            -opts.initial_step
        };
        simplex.push(v);
    }
    let iteration = Arc::new(AtomicU64::new(0));
    let stopped = Arc::new(AtomicBool::new(false));
    let best = RefCell::new((f64::INFINITY, Vec::new()));
    let evaluations = RefCell::new(0);
    let problem = Problem {
        f: RefCell::new(cost),
        on_eval: RefCell::new(on_eval),
        bounds: bounds.to_vec(),
        penalty: opts.penalty,
        iteration: iteration.clone(),
        stopped: stopped.clone(),
        best: &best,
        evaluations: &evaluations,
    };
    let solver = NelderMead::new(simplex)
        .with_sd_tolerance(opts.sd_tolerance.max(0.0))
        .expect("a non-negative tolerance is valid");
    let run = Executor::new(problem, solver)
        .configure(|s| s.max_iters(opts.max_iterations))
        .add_observer(
            Watch {
                iteration: iteration.clone(),
                stopped: stopped.clone(),
            },
            ObserverMode::Always,
        )
        .run();
    if stopped.load(Ordering::Relaxed) {
        return Err(Stop);
    }
    // the run only fails on a solver error, which finite costs don't cause;
    // the best point seen so far stands either way
    let (iterations, converged) = match run {
        Ok(r) => {
            let state = r.state();
            let converged = matches!(
                state.get_termination_reason(),
                Some(TerminationReason::SolverConverged)
            );
            (state.get_iter() as u32, converged)
        }
        Err(_) => (iteration.load(Ordering::Relaxed) as u32, false),
    };
    let (cost, x) = best.into_inner();
    Ok(OptimResult {
        x,
        cost,
        iterations,
        converged,
        evaluations: evaluations.into_inner(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn opts(iters: u64) -> OptimOptions {
        OptimOptions {
            initial_step: 0.1,
            sd_tolerance: 1e-12,
            max_iterations: iters,
            penalty: 100.0,
        }
    }

    #[test]
    fn finds_the_minimum_of_a_bowl_inside_the_bounds() {
        let mut f = |x: &[f64]| Ok((x[0] - 0.3).powi(2) + 10.0 * (x[1] + 0.2).powi(2));
        let r = minimize(
            &mut f,
            &[0.0, 0.0],
            &[(-1.0, 1.0), (-1.0, 1.0)],
            &opts(300),
            &mut |_, _| {},
        )
        .unwrap();
        assert!(
            (r.x[0] - 0.3).abs() < 1e-4 && (r.x[1] + 0.2).abs() < 1e-4,
            "{:?}",
            r.x
        );
        assert!(r.converged);
        assert!(r.cost < 1e-8);
    }

    #[test]
    fn never_evaluates_outside_the_bounds_and_stops_at_the_edge() {
        let mut f = |x: &[f64]| {
            assert!((0.0..=1.0).contains(&x[0]), "{x:?}");
            Ok((x[0] - 3.0).powi(2))
        };
        let r = minimize(&mut f, &[0.5], &[(0.0, 1.0)], &opts(200), &mut |_, _| {}).unwrap();
        assert!((r.x[0] - 1.0).abs() < 1e-6, "{:?}", r.x);
    }

    #[test]
    fn a_start_on_the_upper_bound_steps_inward() {
        let mut f = |x: &[f64]| {
            assert!(x[0] <= 2.0);
            Ok((x[0] - 1.5).powi(2))
        };
        let r = minimize(&mut f, &[2.0], &[(1.0, 2.0)], &opts(200), &mut |_, _| {}).unwrap();
        assert!((r.x[0] - 1.5).abs() < 1e-4, "{:?}", r.x);
    }

    #[test]
    fn stops_when_the_cost_says_so() {
        let mut n = 0;
        let mut f = |x: &[f64]| {
            n += 1;
            if n > 7 {
                Err(Stop)
            } else {
                Ok(x[0] * x[0] + x[1] * x[1])
            }
        };
        let r = minimize(
            &mut f,
            &[0.5, 0.5],
            &[(-1.0, 1.0), (-1.0, 1.0)],
            &opts(500),
            &mut |_, _| {},
        );
        assert_eq!(r, Err(Stop));
        assert_eq!(n, 8, "no evaluation after the stop");
    }

    #[test]
    fn reports_progress_and_keeps_to_the_iteration_cap() {
        let mut seen = Vec::new();
        let mut f = |x: &[f64]| Ok((x[0] - 0.1).powi(2) + (x[1] - 0.2).powi(2) + 1.0);
        let r = minimize(
            &mut f,
            &[0.9, 0.9],
            &[(0.0, 1.0), (0.0, 1.0)],
            &opts(5),
            &mut |it, best| seen.push((it, best)),
        )
        .unwrap();
        assert_eq!(r.iterations, 5);
        assert!(!r.converged);
        assert_eq!(seen.len(), r.evaluations);
        assert!(
            seen.windows(2).all(|w| w[1].1 <= w[0].1),
            "best never gets worse"
        );
        assert!(seen.last().unwrap().0 <= 5);
    }
}
