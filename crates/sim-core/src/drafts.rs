//! moving air (M4 drafts): steady wind, gusts, turbulence and placed vents,
//! fans and doorways, evaluated at the drone's centre of mass. the result is
//! an air velocity (world frame). the aero model takes airspeed = drone
//! velocity - air velocity for the body and rotor drag (aero.rs), so wind
//! pushes the drone until the firmware leans into it, and the lean costs
//! thrust, so power and battery drain. the firmware never sees the air, only
//! its estimate of the drone (the estimator's error is what turns it into
//! drift).
//!
//! jets (vents, fans, doorways) are self-similar turbulent jets with a
//! gaussian profile whose momentum flux is conserved (Pope, Turbulent Flows,
//! 2000, ch. 5; spreading rates in profiles/cde-default.toml [air]):
//!
//! ```text
//!   round (vent, fan): outlet radius r0, d = 2 r0, spread S (0.094)
//!     b(x)   = max(S x, r0)                              velocity half width
//!     U_c(x) = U_0 min(1, sqrt(ln2 / 2) / S * d / x)      centreline, 6.3 U_0 d / x far out
//!     U(x,r) = U_c(x) exp(-ln2 (r / b)^2)
//!   plane (doorway): width w = 2 r0, spread S_p (0.10), floor to door height
//!     U_c(x) = U_0 min(1, sqrt(w / (S_p x sqrt(pi / (2 ln2)))))
//!     U(x,y) = U_c(x) exp(-ln2 (y / max(S_p x, r0))^2)    y sideways off the axis
//! ```
//!
//! x runs along the jet axis from the outlet, r (or y) off it. nothing blows
//! upstream of the outlet, and a jet fades out over the last
//! `jet_reach_taper` of its reach. inside a jet the turbulence rms grows by
//! `jet_turbulence_intensity` x U (measured jets: about 25 % of the local
//! centreline speed).
//!
//! turbulence: a first order gauss-markov process per axis (filtered white
//! noise, the dryden spectrum's shape) with the environment's rms (vertical
//! times `turbulence_vertical_share`) and a correlation time
//! 1/tau = 1/turbulence_time + airspeed/turbulence_length, stepped exactly:
//! z' = a z + sqrt(1 - a^2) n, a = exp(-dt / tau), n standard normal.
//!
//! gusts: 1-cosine pulses (the MIL-F-8785C discrete gust shape) peaking at
//! the environment's gust strength, exponential gaps of mean `gust_interval`,
//! a uniform duration in `gust_duration`, along the steady wind (or a random
//! level direction in still air).
//!
//! randomness: the drafts draw from their own stream seeded from the run seed
//! (`Rng::new(seed ^ AIR_STREAM)`), so a replay repeats them and switching
//! drafts on doesn't change the sensors' noise. Ideal mode and a disabled
//! group draw nothing and return still air.
//!
//! not modelled: floors and walls bending a jet, wind gradients across the
//! airframe (no torque from them), vertical air changing the rotor inflow.

use crate::environment::{Drafts, Environment, Realism, Vent, VentKind};
use crate::math::Vec3;
use crate::profile::AirParams;
use crate::rng::Rng;
use std::f64::consts::{LN_2, PI, TAU};

/// xor'd into the run seed for the drafts' own random stream
pub const AIR_STREAM: u64 = 0xA1F0_D7A2_5EED_0004;

/// the drafts group does something in this environment
pub fn active(env: &Environment) -> bool {
    env.realism == Realism::Realistic && env.drafts.enabled
}

/// the steady part of the air at a point: wind plus every jet
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MeanAir {
    /// world frame, m/s
    pub velocity: Vec3,
    /// turbulence rms the jets add here, m/s
    pub jet_rms: f64,
}

/// the steady wind and every vent, fan and doorway at `point` (world)
pub fn mean_air(d: &Drafts, p: &AirParams, point: Vec3) -> MeanAir {
    let mut velocity = finite(d.wind);
    let mut jet_square = 0.0;
    for vent in d.vents.iter().flatten() {
        let v = jet_velocity(vent, p, point);
        velocity += v;
        let rms = p.jet_turbulence_intensity * v.norm();
        jet_square += rms * rms;
    }
    MeanAir {
        velocity,
        jet_rms: jet_square.sqrt(),
    }
}

/// one vent's, fan's or doorway's air velocity at `point` (world, m/s)
pub fn jet_velocity(vent: &Vent, p: &AirParams, point: Vec3) -> Vec3 {
    let (speed, r0, reach) = (clean(vent.speed), clean(vent.radius), clean(vent.reach));
    if speed <= 0.0 || r0 <= 0.0 || reach <= 0.0 {
        return Vec3::ZERO;
    }
    let along_floor = vent.kind == VentKind::Doorway;
    let raw = if along_floor {
        finite(vent.direction).horizontal()
    } else {
        finite(vent.direction)
    };
    let Some(axis) = unit(raw) else {
        return Vec3::ZERO;
    };
    let mut rel = point - finite(vent.position);
    if along_floor {
        if !(0.0..=p.doorway_height).contains(&point.z) {
            return Vec3::ZERO;
        }
        rel = rel.horizontal();
    }
    let x = rel.dot(axis);
    if x <= 0.0 || x >= reach {
        return Vec3::ZERO;
    }
    let off = (rel - axis * x).norm();
    let (centre, half_width) = if along_floor {
        plane_jet(p.jet_spread_plane, speed, r0, x)
    } else {
        round_jet(p.jet_spread_round, speed, r0, x)
    };
    let k = off / half_width;
    axis * (centre * (-LN_2 * k * k).exp() * taper(x / reach, p.jet_reach_taper))
}

/// centreline speed and half width of a round jet x m from the outlet
fn round_jet(spread: f64, speed: f64, r0: f64, x: f64) -> (f64, f64) {
    let decay = (LN_2 / 2.0).sqrt() / spread * (2.0 * r0) / x;
    (speed * decay.min(1.0), (spread * x).max(r0))
}

/// centreline speed and half width of a plane jet (slot width 2 r0)
fn plane_jet(spread: f64, speed: f64, r0: f64, x: f64) -> (f64, f64) {
    let shape = (PI / (2.0 * LN_2)).sqrt();
    let decay = (2.0 * r0 / (spread * x * shape)).sqrt();
    (speed * decay.min(1.0), (spread * x).max(r0))
}

/// 1 until the last `share` of the reach, then a smoothstep down to 0 at the end
fn taper(t: f64, share: f64) -> f64 {
    if t <= 1.0 - share {
        return 1.0;
    }
    let s = ((1.0 - t) / share).clamp(0.0, 1.0);
    s * s * (3.0 - 2.0 * s)
}

/// a gust in progress
#[derive(Clone, Copy, Debug, PartialEq)]
struct Gust {
    elapsed: f64,
    duration: f64,
    /// unit, level
    direction: Vec3,
}

/// the random part of the air for one drone, advanced every tick while the
/// drafts are active
#[derive(Clone, Debug, PartialEq)]
pub struct Air {
    rng: Rng,
    /// unit variance gauss-markov state per axis
    turbulence: Vec3,
    /// the second normal of the last box-muller pair
    spare: Option<f64>,
    /// s until the next gust starts, drawn when first needed
    next_gust: Option<f64>,
    gust: Option<Gust>,
    velocity: Vec3,
}

impl Air {
    /// still air, its own random stream from the run seed
    pub fn new(seed: u64) -> Air {
        Air {
            rng: Rng::new(seed ^ AIR_STREAM),
            turbulence: Vec3::ZERO,
            spare: None,
            next_gust: None,
            gust: None,
            velocity: Vec3::ZERO,
        }
    }

    /// the air velocity at the drone from the last step, world, m/s
    pub fn velocity(&self) -> Vec3 {
        self.velocity
    }

    /// advance `dt` and return the air velocity at `position` for a drone
    /// moving at `drone_velocity` (world). still air, and no random draws,
    /// in Ideal mode or with the drafts group off
    pub fn step(
        &mut self,
        env: &Environment,
        p: &AirParams,
        position: Vec3,
        drone_velocity: Vec3,
        dt: f64,
    ) -> Vec3 {
        if !active(env) {
            self.velocity = Vec3::ZERO;
            return Vec3::ZERO;
        }
        let d = &env.drafts;
        let mean = mean_air(d, p, position);
        let mut v = mean.velocity + self.gust(d, p, dt);
        let room = clean(d.turbulence);
        let side = room.hypot(mean.jet_rms);
        if side > 0.0 {
            let up = (room * p.turbulence_vertical_share).hypot(mean.jet_rms);
            let airspeed = (drone_velocity - mean.velocity).norm();
            let rate = 1.0 / p.turbulence_time + airspeed / p.turbulence_length;
            let a = (-dt * rate).exp();
            let k = (1.0 - a * a).sqrt();
            let n = Vec3::new(self.normal(), self.normal(), self.normal());
            self.turbulence = self.turbulence * a + n * k;
            let z = self.turbulence;
            v += Vec3::new(z.x * side, z.y * side, z.z * up);
        }
        self.velocity = v;
        v
    }

    /// the gust part of the air this tick
    fn gust(&mut self, d: &Drafts, p: &AirParams, dt: f64) -> Vec3 {
        let strength = clean(d.gust_strength);
        if strength <= 0.0 {
            self.gust = None;
            self.next_gust = None;
            return Vec3::ZERO;
        }
        if self.gust.is_none() {
            let wait = match self.next_gust {
                Some(w) => w,
                None => self.exponential(p.gust_interval),
            } - dt;
            if wait > 0.0 {
                self.next_gust = Some(wait);
                return Vec3::ZERO;
            }
            let [lo, hi] = p.gust_duration;
            let duration = lo + (hi - lo) * self.rng.next_f64();
            let direction = match unit(finite(d.wind).horizontal()) {
                Some(dir) => dir,
                None => {
                    let angle = TAU * self.rng.next_f64();
                    Vec3::new(angle.cos(), angle.sin(), 0.0)
                }
            };
            self.next_gust = None;
            self.gust = Some(Gust {
                elapsed: 0.0,
                duration,
                direction,
            });
        }
        let Some(mut g) = self.gust else {
            return Vec3::ZERO;
        };
        g.elapsed += dt;
        if g.elapsed >= g.duration {
            self.gust = None;
            self.next_gust = Some(self.exponential(p.gust_interval));
            return Vec3::ZERO;
        }
        self.gust = Some(g);
        g.direction * (strength * 0.5 * (1.0 - (TAU * g.elapsed / g.duration).cos()))
    }

    /// a standard normal draw (box-muller, the pair's second value kept)
    fn normal(&mut self) -> f64 {
        if let Some(n) = self.spare.take() {
            return n;
        }
        let u = 1.0 - self.rng.next_f64();
        let r = (-2.0 * u.ln()).sqrt();
        let angle = TAU * self.rng.next_f64();
        self.spare = Some(r * angle.sin());
        r * angle.cos()
    }

    /// an exponential draw with this mean
    fn exponential(&mut self, mean: f64) -> f64 {
        -mean * (1.0 - self.rng.next_f64()).ln()
    }
}

/// negative or not a number counts as nothing
fn clean(v: f64) -> f64 {
    if v.is_finite() { v.max(0.0) } else { 0.0 }
}

/// components that aren't numbers count as 0
fn finite(v: Vec3) -> Vec3 {
    let f = |x: f64| if x.is_finite() { x } else { 0.0 };
    Vec3::new(f(v.x), f(v.y), f(v.z))
}

fn unit(v: Vec3) -> Option<Vec3> {
    let n = v.norm();
    (n > 0.0).then(|| v / n)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::environment::MAX_VENTS;
    use crate::profile::Profile;

    const DT: f64 = 0.001;

    fn params() -> AirParams {
        Profile::cde_default().air
    }

    fn vent(kind: VentKind, speed: f64, radius: f64, reach: f64) -> Vent {
        Vent {
            kind,
            position: Vec3::new(0.0, 0.0, 1.0),
            direction: Vec3::X,
            speed,
            radius,
            reach,
        }
    }

    fn drafts(wind: Vec3, gusts: f64, turbulence: f64) -> Environment {
        let mut env = Environment::standard();
        env.drafts = Drafts {
            enabled: true,
            wind,
            gust_strength: gusts,
            turbulence,
            vents: [None; MAX_VENTS],
        };
        env
    }

    #[test]
    fn a_round_jet_keeps_its_speed_in_the_core_then_decays_like_d_over_x() {
        let p = params();
        let v = vent(VentKind::Vent, 3.0, 0.1, 50.0);
        let at = |x: f64, r: f64| jet_velocity(&v, &p, Vec3::new(x, r, 1.0));
        assert_eq!(at(0.3, 0.0), Vec3::new(3.0, 0.0, 0.0), "potential core");
        // far out: U_c = 3 * 6.26 * d / x
        let b = (LN_2 / 2.0).sqrt() / p.jet_spread_round;
        assert!((b - 6.26).abs() < 0.01, "decay constant {b}");
        let u4 = at(4.0, 0.0).x;
        assert!((u4 - 3.0 * b * 0.2 / 4.0).abs() < 1e-12, "{u4}");
        assert!((at(8.0, 0.0).x / u4 - 0.5).abs() < 1e-9, "1/x decay");
        // half the centreline speed one half width (S x) off the axis
        let half = at(4.0, p.jet_spread_round * 4.0).x;
        assert!((half / u4 - 0.5).abs() < 1e-9, "{half}");
        // nothing behind the outlet or past the reach
        assert_eq!(at(-0.5, 0.0), Vec3::ZERO);
        assert_eq!(at(60.0, 0.0), Vec3::ZERO);
    }

    #[test]
    fn a_round_jet_conserves_its_momentum_flux() {
        // the integral of U^2 over a cross section stays U_0^2 pi r0^2 past the core
        let p = params();
        let (u0, r0) = (2.0, 0.08);
        let v = vent(VentKind::Fan, u0, r0, 100.0);
        let flux = |x: f64| {
            let dr = 0.002;
            (0..2000)
                .map(|i| {
                    let r = (i as f64 + 0.5) * dr;
                    let u = jet_velocity(&v, &p, Vec3::new(x, r, 1.0)).x;
                    u * u * TAU * r * dr
                })
                .sum::<f64>()
        };
        let outlet = u0 * u0 * PI * r0 * r0;
        for x in [2.0, 4.0, 8.0] {
            let f = flux(x);
            assert!((f / outlet - 1.0).abs() < 0.01, "x {x}: {f} vs {outlet}");
        }
    }

    #[test]
    fn a_doorway_is_a_wide_sheet_from_the_floor_that_decays_slower() {
        let p = params();
        let mut door = vent(VentKind::Doorway, 1.0, 0.45, 30.0);
        door.position = Vec3::new(0.0, 0.0, 5.0); // z is not used
        door.direction = Vec3::new(1.0, 0.0, 0.3); // blows level
        let at = |x: f64, y: f64, z: f64| jet_velocity(&door, &p, Vec3::new(x, y, z));
        assert_eq!(at(1.0, 0.0, 0.5), Vec3::new(1.0, 0.0, 0.0), "core");
        // same speed at every height in the opening, nothing above it
        assert_eq!(at(10.0, 0.0, 0.2), at(10.0, 0.0, 1.8));
        assert_eq!(at(10.0, 0.0, p.doorway_height + 0.1), Vec3::ZERO);
        // 1/sqrt(x) decay, slower than a round jet's 1/x
        let ratio = at(20.0, 0.0, 1.0).x / at(10.0, 0.0, 1.0).x;
        assert!((ratio - 0.5f64.sqrt()).abs() < 1e-9, "{ratio}");
        let shape = (PI / (2.0 * LN_2)).sqrt();
        let expect = (0.9 / (p.jet_spread_plane * 10.0 * shape)).sqrt();
        assert!((at(10.0, 0.0, 1.0).x - expect).abs() < 1e-12);
    }

    #[test]
    fn jets_fade_out_smoothly_at_their_reach() {
        let p = params();
        let v = vent(VentKind::Vent, 2.0, 0.1, 5.0);
        let u = |x: f64| jet_velocity(&v, &p, Vec3::new(x, 0.0, 1.0)).x;
        let undisturbed = |x: f64| 2.0 * ((LN_2 / 2.0).sqrt() / p.jet_spread_round * 0.2 / x);
        let start = 5.0 * (1.0 - p.jet_reach_taper);
        assert!((u(start - 0.01) - undisturbed(start - 0.01)).abs() < 1e-12);
        assert!(u(4.5) < undisturbed(4.5) && u(4.5) > 0.0);
        assert!(u(4.999) < 1e-3);
        let mut last = f64::MAX;
        for i in 0..100 {
            let x = start + i as f64 * 0.01;
            assert!(u(x) <= last);
            last = u(x);
        }
    }

    #[test]
    fn broken_vents_blow_nothing() {
        let p = params();
        let pt = Vec3::new(1.0, 0.0, 1.0);
        for v in [
            vent(VentKind::Vent, 0.0, 0.1, 5.0),
            vent(VentKind::Vent, 2.0, 0.0, 5.0),
            vent(VentKind::Fan, 2.0, 0.1, -1.0),
            vent(VentKind::Fan, f64::NAN, 0.1, 5.0),
            Vent {
                direction: Vec3::ZERO,
                ..vent(VentKind::Vent, 2.0, 0.1, 5.0)
            },
            Vent {
                direction: Vec3::Z,
                ..vent(VentKind::Doorway, 2.0, 0.5, 5.0)
            },
        ] {
            assert_eq!(jet_velocity(&v, &p, pt), Vec3::ZERO, "{v:?}");
        }
    }

    #[test]
    fn mean_air_adds_the_wind_and_every_jet() {
        let p = params();
        let mut env = drafts(Vec3::new(0.3, -0.2, 0.0), 0.0, 0.0);
        let a = vent(VentKind::Vent, 2.0, 0.1, 10.0);
        let b = Vent {
            position: Vec3::new(3.0, 0.0, 1.0),
            direction: -Vec3::X,
            ..vent(VentKind::Fan, 1.5, 0.15, 10.0)
        };
        env.drafts.vents[0] = Some(a);
        env.drafts.vents[2] = Some(b);
        let pt = Vec3::new(1.2, 0.05, 1.0);
        let m = mean_air(&env.drafts, &p, pt);
        let ja = jet_velocity(&a, &p, pt);
        let jb = jet_velocity(&b, &p, pt);
        assert_eq!(m.velocity, Vec3::new(0.3, -0.2, 0.0) + ja + jb);
        let rms = p.jet_turbulence_intensity * ja.norm().hypot(jb.norm());
        assert!((m.jet_rms - rms).abs() < 1e-12);
    }

    #[test]
    fn ideal_mode_and_a_disabled_group_are_still_air_and_draw_nothing() {
        let p = params();
        let mut env = drafts(Vec3::new(1.0, 0.0, 0.0), 1.0, 0.5);
        env.drafts.vents[0] = Some(vent(VentKind::Fan, 3.0, 0.2, 5.0));
        for e in [
            Environment {
                realism: Realism::Ideal,
                ..env
            },
            Environment {
                drafts: Drafts {
                    enabled: false,
                    ..env.drafts
                },
                ..env
            },
        ] {
            let mut air = Air::new(5);
            let before = air.clone();
            for _ in 0..2000 {
                let v = air.step(&e, &p, Vec3::new(1.0, 0.0, 1.0), Vec3::ZERO, DT);
                assert_eq!(v, Vec3::ZERO);
            }
            assert_eq!(air, before, "no random draws");
        }
        // and enabled with nothing set is still air too, without draws
        let calm = drafts(Vec3::ZERO, 0.0, 0.0);
        let mut air = Air::new(5);
        let before = air.clone();
        for _ in 0..100 {
            assert_eq!(air.step(&calm, &p, Vec3::Z, Vec3::X, DT), Vec3::ZERO);
        }
        assert_eq!(air, before);
    }

    #[test]
    fn steady_wind_is_just_the_wind() {
        let p = params();
        let env = drafts(Vec3::new(0.8, 0.1, 0.0), 0.0, 0.0);
        let mut air = Air::new(1);
        let v = air.step(&env, &p, Vec3::new(2.0, 3.0, 1.0), Vec3::ZERO, DT);
        assert_eq!(v, Vec3::new(0.8, 0.1, 0.0));
        assert_eq!(air.velocity(), v);
    }

    #[test]
    fn turbulence_has_the_set_rms_and_correlation_time() {
        let p = params();
        let sigma = 0.4;
        let env = drafts(Vec3::ZERO, 0.0, sigma);
        let mut air = Air::new(11);
        let n = 600_000;
        let mut xs = Vec::with_capacity(n);
        let (mut sx, mut sz) = (0.0, 0.0);
        for _ in 0..n {
            let v = air.step(&env, &p, Vec3::Z, Vec3::ZERO, DT);
            sx += v.x * v.x;
            sz += v.z * v.z;
            xs.push(v.x);
        }
        let rms_x = (sx / n as f64).sqrt();
        let rms_z = (sz / n as f64).sqrt();
        assert!((rms_x / sigma - 1.0).abs() < 0.1, "rms x {rms_x}");
        let share = rms_z / rms_x;
        assert!(
            (share - p.turbulence_vertical_share).abs() < 0.1,
            "vertical share {share}"
        );
        // autocorrelation at one correlation time is about 1/e
        let lag = (p.turbulence_time / DT) as usize;
        let c: f64 =
            xs.windows(lag + 1).map(|w| w[0] * w[lag]).sum::<f64>() / (xs.len() - lag) as f64;
        let rho = c / (rms_x * rms_x);
        assert!((rho - (-1.0f64).exp()).abs() < 0.08, "rho {rho}");
    }

    #[test]
    fn moving_through_turbulence_shortens_its_correlation_time() {
        let p = params();
        let env = drafts(Vec3::ZERO, 0.0, 0.3);
        let lag1 = |speed: f64| {
            let mut air = Air::new(3);
            let n = 200_000;
            let lag = 200;
            let xs: Vec<f64> = (0..n)
                .map(|_| {
                    air.step(&env, &p, Vec3::Z, Vec3::new(speed, 0.0, 0.0), DT)
                        .y
                })
                .collect();
            let var = xs.iter().map(|x| x * x).sum::<f64>() / n as f64;
            let c = xs.windows(lag + 1).map(|w| w[0] * w[lag]).sum::<f64>() / (n - lag) as f64;
            c / var
        };
        assert!(lag1(4.0) < lag1(0.0) - 0.2);
    }

    #[test]
    fn jets_add_turbulence_inside_them() {
        let p = params();
        let mut env = drafts(Vec3::ZERO, 0.0, 0.0);
        env.drafts.vents[0] = Some(vent(VentKind::Fan, 3.0, 0.15, 10.0));
        let inside = Vec3::new(2.0, 0.0, 1.0);
        let mean = mean_air(&env.drafts, &p, inside).velocity;
        let mut air = Air::new(2);
        let n = 100_000;
        let var = (0..n)
            .map(|_| {
                let d = air.step(&env, &p, inside, Vec3::ZERO, DT) - mean;
                d.y * d.y
            })
            .sum::<f64>()
            / n as f64;
        let want = p.jet_turbulence_intensity * mean.norm();
        assert!(
            (var.sqrt() / want - 1.0).abs() < 0.2,
            "{} vs {want}",
            var.sqrt()
        );
        // outside the jet: still air, no draws
        let mut air = Air::new(2);
        let before = air.clone();
        assert_eq!(
            air.step(&env, &p, Vec3::new(-1.0, 0.0, 1.0), Vec3::ZERO, DT),
            Vec3::ZERO
        );
        assert_eq!(air, before);
    }

    #[test]
    fn gusts_are_one_minus_cosine_pulses_along_the_wind() {
        let p = params();
        let strength = 1.2;
        let env = drafts(Vec3::new(0.0, 0.5, 0.0), strength, 0.0);
        let mut air = Air::new(9);
        let seconds = 400.0;
        let n = (seconds / DT) as usize;
        let (mut peak, mut gusts, mut in_gust) = (0.0f64, 0, false);
        for _ in 0..n {
            let g = air.step(&env, &p, Vec3::Z, Vec3::ZERO, DT) - Vec3::new(0.0, 0.5, 0.0);
            assert!(g.x.abs() < 1e-12 && g.z == 0.0, "along the wind: {g:?}");
            assert!(g.y >= 0.0 && g.y <= strength + 1e-12);
            peak = peak.max(g.y);
            if g.y > 0.0 && !in_gust {
                gusts += 1;
            }
            in_gust = g.y > 0.0;
        }
        assert!((peak - strength).abs() < 0.01, "peak {peak}");
        // gap mean 8 s plus 2 s average duration: about 40 gusts in 400 s
        let mean_period = p.gust_interval + 0.5 * (p.gust_duration[0] + p.gust_duration[1]);
        let expect = seconds / mean_period;
        assert!(
            (gusts as f64 - expect).abs() < 0.4 * expect,
            "{gusts} gusts, expected about {expect}"
        );
    }

    #[test]
    fn gusts_in_still_air_pick_a_level_direction() {
        let p = params();
        let env = drafts(Vec3::ZERO, 1.0, 0.0);
        let mut air = Air::new(4);
        let mut dirs = Vec::new();
        for _ in 0..200_000 {
            let g = air.step(&env, &p, Vec3::Z, Vec3::ZERO, DT);
            if g.norm() > 0.5 {
                assert_eq!(g.z, 0.0);
                dirs.push(g.y.atan2(g.x));
            }
        }
        assert!(!dirs.is_empty());
        let spread = dirs.iter().cloned().fold(f64::MIN, f64::max)
            - dirs.iter().cloned().fold(f64::MAX, f64::min);
        assert!(spread > 0.5, "more than one direction: {spread}");
    }

    #[test]
    fn the_same_seed_blows_the_same_air() {
        let p = params();
        let mut env = drafts(Vec3::new(0.2, 0.0, 0.0), 0.8, 0.3);
        env.drafts.vents[1] = Some(vent(VentKind::Vent, 2.0, 0.1, 6.0));
        let run = |seed| {
            let mut air = Air::new(seed);
            (0..20_000)
                .map(|i| {
                    let x = i as f64 * 1e-4;
                    air.step(&env, &p, Vec3::new(x, 0.0, 1.0), Vec3::ZERO, DT)
                })
                .collect::<Vec<_>>()
        };
        assert_eq!(run(7), run(7));
        assert_ne!(run(7), run(8));
    }
}
