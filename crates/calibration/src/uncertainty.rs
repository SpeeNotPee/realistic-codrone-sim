//! parameter uncertainty from the residual jacobian at the optimum
//! (gauss-newton covariance).
//!
//! owner: fitting engine (M6 agent F).
//!
//! with residuals r(x) (n of them, p parameters) and J = dr/dx at the fit,
//! cov = s^2 (J^T J)^-1 with s^2 = |r|^2 / (n - p), sigma = sqrt(diag cov).
//! J is taken by central differences (one sided at a bound) with a step of
//! uncertainty.jacobian_step of each bound range, and analysed in those
//! range units, so parameters in different units compare. a direction of
//! J^T J whose eigenvalue is below the largest / uncertainty.max_condition
//! is one the data doesn't pin down: every parameter with a real share in
//! it gets sigma NaN and a warning. so does every parameter when n <= p.
//!
//! caveat: neighbouring samples of a trace are correlated (smooth signals
//! at 20 Hz). s^2 is inflated by (1 + rho) / (1 - rho) for a lag-1
//! residual correlation rho > 0 (an ar(1) effective sample size), which
//! covers smooth wander but not a bias shared by every segment, so sigma is
//! still on the small side.

use crate::optim::Stop;

/// sigma per parameter (NaN = can't be estimated) and why not
#[derive(Clone, Debug, PartialEq)]
pub struct Uncertainty {
    pub sigma: Vec<f64>,
    pub warnings: Vec<String>,
}

/// share of a degenerate direction a parameter needs to be named in it
const NAMED_SHARE: f64 = 0.1;
/// jacobi sweeps for the eigen decomposition (p is a handful)
const JACOBI_SWEEPS: usize = 60;
/// the largest lag-1 correlation used for the inflation (a factor of 199 on
/// the variance): residuals smoother than this all count as one sample per
/// hundred or so
const MAX_LAG1: f64 = 0.99;

/// variance inflation for residuals correlated from sample to sample: with
/// lag-1 correlation rho (ar(1)), n residuals carry about
/// n (1 - rho) / (1 + rho) independent ones. 1 for rho <= 0
fn correlation_inflation(r: &[f64]) -> f64 {
    let n = r.len();
    if n < 3 {
        return 1.0;
    }
    let mean = r.iter().sum::<f64>() / n as f64;
    let var: f64 = r.iter().map(|x| (x - mean) * (x - mean)).sum();
    if var <= 0.0 {
        return 1.0;
    }
    let cov: f64 = r.windows(2).map(|w| (w[0] - mean) * (w[1] - mean)).sum();
    let rho = (cov / var).clamp(0.0, MAX_LAG1);
    (1.0 + rho) / (1.0 - rho)
}

/// residuals of the parameters
pub type ResidualFn<'a> = dyn FnMut(&[f64]) -> Result<Vec<f64>, Stop> + 'a;

/// gauss-newton sigma of `x` (the fit) for `residuals`. `names` label the
/// parameters in warnings
pub fn sigma(
    residuals: &mut ResidualFn<'_>,
    x: &[f64],
    bounds: &[(f64, f64)],
    step: f64,
    max_condition: f64,
    names: &[String],
) -> Result<Uncertainty, Stop> {
    let p = x.len();
    let r0 = residuals(x)?;
    let n = r0.len();
    let nan = |warnings| Uncertainty {
        sigma: vec![f64::NAN; p],
        warnings,
    };
    if n <= p {
        return Ok(nan(vec![format!(
            "only {n} residuals for {p} parameters ({}): no uncertainty",
            names.join(", ")
        )]));
    }
    // jacobian in range units: column j = dr/du_j
    let mut jac = vec![vec![0.0; p]; n];
    for j in 0..p {
        let (lo, hi) = bounds[j];
        let h = step * (hi - lo);
        let at = |v: f64| {
            let mut y = x.to_vec();
            y[j] = v;
            y
        };
        let (plus, minus, span) = if x[j] + h <= hi && x[j] - h >= lo {
            (
                residuals(&at(x[j] + h))?,
                residuals(&at(x[j] - h))?,
                2.0 * step,
            )
        } else if x[j] + h <= hi {
            (residuals(&at(x[j] + h))?, r0.clone(), step)
        } else {
            (r0.clone(), residuals(&at(x[j] - h))?, step)
        };
        if plus.len() != n || minus.len() != n {
            return Ok(nan(vec![format!(
                "the residuals changed length while varying {}: no uncertainty",
                names[j]
            )]));
        }
        for i in 0..n {
            jac[i][j] = (plus[i] - minus[i]) / span;
        }
    }
    // J^T J
    let mut a = vec![vec![0.0; p]; p];
    for row in &jac {
        for j in 0..p {
            for k in 0..p {
                a[j][k] += row[j] * row[k];
            }
        }
    }
    let (values, vectors) = eigen(a);
    let largest = values.iter().copied().fold(0.0, f64::max);
    let ssr: f64 = r0.iter().map(|r| r * r).sum();
    let s2 = ssr / (n - p) as f64 * correlation_inflation(&r0);
    let mut unknown = vec![false; p];
    let mut warnings = Vec::new();
    let mut c = vec![0.0; p];
    for (k, lambda) in values.iter().enumerate() {
        let v: Vec<f64> = (0..p).map(|j| vectors[j][k]).collect();
        if largest <= 0.0 || *lambda <= largest / max_condition {
            let involved: Vec<usize> = (0..p).filter(|j| v[*j].abs() > NAMED_SHARE).collect();
            for j in &involved {
                unknown[*j] = true;
            }
            let who: Vec<&str> = involved.iter().map(|j| names[*j].as_str()).collect();
            warnings.push(if who.len() == 1 {
                format!(
                    "the data doesn't pin down {} (no effect on the compared signals)",
                    who[0]
                )
            } else {
                format!(
                    "the data doesn't pin down {} (only a combination of them)",
                    who.join(" and ")
                )
            });
            continue;
        }
        for j in 0..p {
            c[j] += v[j] * v[j] / lambda;
        }
    }
    let sigma = (0..p)
        .map(|j| {
            if unknown[j] {
                f64::NAN
            } else {
                (s2 * c[j]).sqrt() * (bounds[j].1 - bounds[j].0)
            }
        })
        .collect();
    Ok(Uncertainty { sigma, warnings })
}

/// eigenvalues and eigenvectors (columns) of a small symmetric matrix,
/// cyclic jacobi rotations
fn eigen(mut a: Vec<Vec<f64>>) -> (Vec<f64>, Vec<Vec<f64>>) {
    let p = a.len();
    let mut v = vec![vec![0.0; p]; p];
    for (i, row) in v.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for _ in 0..JACOBI_SWEEPS {
        let off: f64 = (0..p)
            .flat_map(|i| (0..p).filter(move |j| *j != i).map(move |j| (i, j)))
            .map(|(i, j)| a[i][j] * a[i][j])
            .sum();
        let diag: f64 = (0..p).map(|i| a[i][i] * a[i][i]).sum();
        if off <= f64::EPSILON * f64::EPSILON * diag.max(f64::MIN_POSITIVE) {
            break;
        }
        for i in 0..p {
            for j in i + 1..p {
                if a[i][j] == 0.0 {
                    continue;
                }
                let theta = (a[j][j] - a[i][i]) / (2.0 * a[i][j]);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let t = if theta == 0.0 { 1.0 } else { t };
                let cos = 1.0 / (t * t + 1.0).sqrt();
                let sin = t * cos;
                for row in a.iter_mut() {
                    let (aki, akj) = (row[i], row[j]);
                    row[i] = cos * aki - sin * akj;
                    row[j] = sin * aki + cos * akj;
                }
                for k in 0..p {
                    let (aik, ajk) = (a[i][k], a[j][k]);
                    a[i][k] = cos * aik - sin * ajk;
                    a[j][k] = sin * aik + cos * ajk;
                }
                for row in v.iter_mut() {
                    let (vi, vj) = (row[i], row[j]);
                    row[i] = cos * vi - sin * vj;
                    row[j] = sin * vi + cos * vj;
                }
            }
        }
    }
    ((0..p).map(|i| a[i][i]).collect(), v)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// y = a + b t on fixed t with fixed "noise"
    fn data() -> (Vec<f64>, Vec<f64>) {
        let t: Vec<f64> = (0..20).map(|i| i as f64 * 0.5).collect();
        let noise = [0.3, -0.2, 0.1, 0.4, -0.5, 0.2, -0.1, 0.0, 0.3, -0.3];
        let y = t
            .iter()
            .enumerate()
            .map(|(i, t)| 1.0 + 2.0 * t + noise[i % noise.len()])
            .collect();
        (t, y)
    }

    fn ols(t: &[f64], y: &[f64]) -> ([f64; 2], [f64; 2]) {
        let n = t.len() as f64;
        let mt = t.iter().sum::<f64>() / n;
        let my = y.iter().sum::<f64>() / n;
        let sxx: f64 = t.iter().map(|x| (x - mt).powi(2)).sum();
        let b = t
            .iter()
            .zip(y)
            .map(|(x, y)| (x - mt) * (y - my))
            .sum::<f64>()
            / sxx;
        let a = my - b * mt;
        let ssr: f64 = t.iter().zip(y).map(|(x, y)| (y - a - b * x).powi(2)).sum();
        let s2 = ssr / (n - 2.0);
        let sb = (s2 / sxx).sqrt();
        let sa = (s2 * (1.0 / n + mt * mt / sxx)).sqrt();
        ([a, b], [sa, sb])
    }

    fn names() -> Vec<String> {
        vec!["a".into(), "b".into()]
    }

    #[test]
    fn matches_least_squares_standard_errors_on_a_line() {
        let (t, y) = data();
        let (fit, se) = ols(&t, &y);
        let mut r = |p: &[f64]| Ok(t.iter().zip(&y).map(|(x, y)| p[0] + p[1] * x - y).collect());
        let u = sigma(
            &mut r,
            &fit,
            &[(-10.0, 10.0), (-10.0, 10.0)],
            0.02,
            1e10,
            &names(),
        )
        .unwrap();
        assert!(u.warnings.is_empty(), "{:?}", u.warnings);
        for i in 0..2 {
            assert!(
                (u.sigma[i] - se[i]).abs() < 1e-6 * se[i].max(1e-9),
                "{:?} vs {se:?}",
                u.sigma
            );
        }
    }

    #[test]
    fn a_parameter_with_no_effect_has_no_sigma() {
        let (t, y) = data();
        let (fit, _) = ols(&t, &y);
        let mut r = |p: &[f64]| {
            Ok(t.iter()
                .zip(&y)
                .map(|(x, y)| fit[0] + p[1] * x - y + 0.0 * p[0])
                .collect())
        };
        let u = sigma(
            &mut r,
            &fit,
            &[(-10.0, 10.0), (-10.0, 10.0)],
            0.02,
            1e10,
            &names(),
        )
        .unwrap();
        assert!(
            u.sigma[0].is_nan() && u.sigma[1].is_finite(),
            "{:?}",
            u.sigma
        );
        assert!(
            u.warnings
                .iter()
                .any(|w| w.contains('a') && !w.contains(" b")),
            "{:?}",
            u.warnings
        );
    }

    #[test]
    fn two_parameters_that_only_act_together_are_both_unidentifiable() {
        let (t, y) = data();
        let mut r = |p: &[f64]| {
            Ok(t.iter()
                .zip(&y)
                .map(|(x, y)| (p[0] + p[1]) * x - y)
                .collect())
        };
        let u = sigma(
            &mut r,
            &[1.0, 1.0],
            &[(-10.0, 10.0), (-10.0, 10.0)],
            0.02,
            1e10,
            &names(),
        )
        .unwrap();
        assert!(u.sigma.iter().all(|s| s.is_nan()), "{:?}", u.sigma);
        assert_eq!(u.warnings.len(), 1, "{:?}", u.warnings);
        assert!(u.warnings[0].contains('a') && u.warnings[0].contains('b'));
    }

    #[test]
    fn too_few_residuals_give_no_sigma() {
        let mut r = |p: &[f64]| Ok(vec![p[0] - 1.0, p[1] - 2.0]);
        let u = sigma(
            &mut r,
            &[1.0, 2.0],
            &[(0.0, 5.0), (0.0, 5.0)],
            0.02,
            1e10,
            &names(),
        )
        .unwrap();
        assert!(u.sigma.iter().all(|s| s.is_nan()));
        assert!(!u.warnings.is_empty());
    }

    #[test]
    fn a_stop_from_the_residuals_comes_back() {
        let mut r = |_: &[f64]| -> Result<Vec<f64>, Stop> { Err(Stop) };
        let e = sigma(&mut r, &[1.0], &[(0.0, 5.0)], 0.02, 1e10, &["a".into()]);
        assert_eq!(e, Err(Stop));
    }

    #[test]
    fn correlated_residuals_widen_sigma() {
        // the same mean fit, once with alternating and once with slowly
        // wandering residuals of the same size
        let n = 200;
        let white: Vec<f64> = (0..n)
            .map(|i| if i % 2 == 0 { 0.1 } else { -0.1 })
            .collect();
        let slow: Vec<f64> = (0..n)
            .map(|i| 0.1 * 2f64.sqrt() * (i as f64 * std::f64::consts::TAU / 50.0).sin())
            .collect();
        let s = |noise: &Vec<f64>| {
            let mut r = |p: &[f64]| Ok(noise.iter().map(|e| p[0] + e).collect());
            sigma(&mut r, &[0.0], &[(-1.0, 1.0)], 0.02, 1e10, &["a".into()])
                .unwrap()
                .sigma[0]
        };
        let plain = 0.1 / (n as f64 - 1.0).sqrt() * (n as f64 / (n as f64 - 1.0)).sqrt();
        let (w, c) = (s(&white), s(&slow));
        assert!(
            (w - plain).abs() < 0.05 * plain,
            "alternating: no inflation {w} vs {plain}"
        );
        assert!(c > 5.0 * w, "wandering residuals: {c} vs {w}");
    }
}
