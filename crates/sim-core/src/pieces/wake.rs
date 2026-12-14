//! the drone's rotor wake: what the four props blow at a point.
//!
//! each rotor is an actuator disc (momentum theory): thrust T through the
//! disc area A = pi R^2 gives the induced speed v_i = sqrt(T / (2 rho A))
//! at the disc. along the slipstream axis the speed grows to 2 v_i while the
//! stream contracts to R / sqrt(2) (the vortex cylinder result on the axis,
//! U(x) = v_i (1 + x / sqrt(x^2 + R^2)), with the radius from continuity).
//! then turbulent mixing takes over and the slipstream is a round jet that
//! keeps its momentum flux T / rho: gaussian profile, half width growing at
//! the jet spreading rate S, centre speed falling like 1/x (Pope 2000):
//!
//! ```text
//!   b_core(x) = sqrt(2 ln2) R sqrt(v_i / U(x))   (same momentum as the top hat)
//!   b(x)      = max(S x, b_core(x))
//!   U_c(x)    = U(x) b_core(x) / b(x)
//!   u(x, r)   = U_c(x) exp(-ln2 (r / b)^2)       along the rotor axis
//! ```
//!
//! the four jets add as momentum (root sum square speed along the vector
//! sum), so where they merge they behave like one jet with the total thrust.
//!
//! the floor: an impinging jet stays free until about 0.14 H above the floor
//! (H = rotor height), then turns. below that the downward speed falls
//! linearly to zero at the floor, and a radial wall jet runs out along it
//! (Poreh, Tsuei and Cermak 1967):
//!
//! ```text
//!   U_m(r)   = 1.32 sqrt(K) / H (r / H)^-1.1     K = T cos(tilt) / rho
//!   delta(r) = 0.098 H (r / H)^0.9               height of half speed
//!   u(r, z)  = U_m f(z / delta)                  radially out from the impact point
//!   f(eta)   = 1.48 eta^(1/7) (1 - erf(0.68 eta))   (Verhoff's profile)
//! ```
//!
//! inside the stagnation region (r < r_s, the rotor footprint or 0.22 H) the
//! radial speed grows linearly from zero, capped by what the jets bring down.
//! the same wall jet formula serves any flat surface a jet hits (a switch
//! plate under a hovering drone).
//!
//! not modelled: swirl, the inflow above the props, turbulence (the wake is
//! its mean), a tilted jet's lopsided wall jet, the wake bending around
//! pieces or a wall jet across track channels (the balls' channel shield
//! stands in for that).

use super::DroneInfluence;
use super::params::WakeParams;
use crate::math::Vec3;
use std::f64::consts::{LN_2, PI};

/// sqrt(2 ln 2): a gaussian with this half width carries the momentum of a
/// top hat of radius 1
const GAUSS_WIDTH: f64 = 1.177_410_022_515_474_7;

/// one rotor's slipstream this tick
#[derive(Clone, Copy, Debug, PartialEq)]
struct RotorJet {
    hub: Vec3,
    /// unit, downstream
    axis: Vec3,
    /// induced speed at the disc, m/s
    induced: f64,
    radius: f64,
}

impl RotorJet {
    /// centre speed and half width x m downstream
    fn centre(&self, spread: f64, x: f64) -> (f64, f64) {
        let r = self.radius;
        let grown = self.induced * (1.0 + x / (x * x + r * r).sqrt());
        let core = GAUSS_WIDTH * r * (self.induced / grown).sqrt();
        let width = (spread * x).max(core);
        (grown * core / width, width)
    }

    /// the jet's own velocity at `point`
    fn velocity(&self, spread: f64, point: Vec3) -> Vec3 {
        let d = point - self.hub;
        let x = d.dot(self.axis);
        if x <= 0.0 || self.induced <= 0.0 {
            return Vec3::ZERO;
        }
        let off2 = (d.dot(d) - x * x).max(0.0);
        let (u, b) = self.centre(spread, x);
        let k2 = off2 / (b * b);
        if k2 > 30.0 {
            return Vec3::ZERO;
        }
        self.axis * (u * (-LN_2 * k2).exp())
    }
}

/// the radial wall jet a merged wake makes on a flat surface
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WallJet {
    /// where the wake's axis meets the surface
    pub impact: Vec3,
    /// surface normal (pointing back at the drone)
    pub normal: Vec3,
    /// rotor plane to impact point along the axis, m
    pub height: f64,
    /// sqrt of the kinematic momentum flux into the surface, m2/s
    pub sqrt_k: f64,
    /// stagnation radius, m
    pub r_s: f64,
    /// fastest the jets arrive at the surface, m/s
    pub cap: f64,
}

impl WallJet {
    /// fastest radial speed r m out (above the boundary layer)
    pub fn max_speed(&self, p: &WakeParams, r: f64) -> f64 {
        if r <= 0.0 {
            return 0.0;
        }
        let h = self.height;
        let free = p.wall_velocity_coeff * self.sqrt_k / h
            * (-p.wall_velocity_exponent * (r / h).ln()).exp();
        free.min(self.cap * r / self.r_s)
    }

    /// half speed thickness r m out
    pub fn thickness(&self, p: &WakeParams, r: f64) -> f64 {
        let h = self.height;
        p.wall_thickness_coeff * h * (p.wall_thickness_exponent * (r.max(1e-6) / h).ln()).exp()
    }

    /// the wall jet's velocity at `point` (above the surface)
    pub fn velocity(&self, p: &WakeParams, point: Vec3) -> Vec3 {
        let d = point - self.impact;
        let z = d.dot(self.normal);
        if z < 0.0 {
            return Vec3::ZERO;
        }
        let along = d - self.normal * z;
        let r = along.norm();
        if r < 1e-9 {
            return Vec3::ZERO;
        }
        let um = self.max_speed(p, r);
        if um <= 0.0 {
            return Vec3::ZERO;
        }
        let eta = z / self.thickness(p, r);
        along * (um * verhoff_fast(eta) / r)
    }
}

/// the wake of one drone for one tick
#[derive(Clone, Debug, PartialEq)]
pub struct Wake {
    jets: [RotorJet; 4],
    active: bool,
    /// mean hub, world
    centre: Vec3,
    /// unit, mean downstream axis
    axis: Vec3,
    /// rotor plane height above the floor at the centre, m
    height: f64,
    /// total thrust, N
    thrust: f64,
    density: f64,
    /// how far the rotor footprint reaches from the centre, m
    footprint: f64,
    floor: Option<WallJet>,
    /// horizontal distance from the floor impact (or the drone) beyond
    /// which the floor flow is below the cutoff
    reach: f64,
    spread: f64,
}

impl Wake {
    /// still air (no drone)
    pub fn none() -> Wake {
        let jet = RotorJet {
            hub: Vec3::ZERO,
            axis: -Vec3::Z,
            induced: 0.0,
            radius: 0.0,
        };
        Wake {
            jets: [jet; 4],
            active: false,
            centre: Vec3::ZERO,
            axis: -Vec3::Z,
            height: 0.0,
            thrust: 0.0,
            density: 0.0,
            footprint: 0.0,
            floor: None,
            reach: 0.0,
            spread: 0.0,
        }
    }

    pub fn new(drone: &DroneInfluence, p: &WakeParams) -> Wake {
        let r = drone.rotor_radius;
        let rho = drone.air_density;
        let thrust: f64 = drone.thrust.iter().map(|t| t.max(0.0)).sum();
        if !(thrust > 0.0 && r > 0.0 && rho > 0.0 && thrust.is_finite()) {
            return Wake {
                density: if rho.is_finite() { rho.max(0.0) } else { 0.0 },
                centre: drone.position,
                ..Wake::none()
            };
        }
        let area = PI * r * r;
        let axis = -drone.attitude.rotate(Vec3::Z);
        let mut jets = [RotorJet {
            hub: Vec3::ZERO,
            axis,
            induced: 0.0,
            radius: r,
        }; 4];
        let mut centre = Vec3::ZERO;
        for (j, (hub, t)) in jets.iter_mut().zip(drone.rotors.iter().zip(drone.thrust)) {
            j.hub = *hub;
            j.induced = (t.max(0.0) / (2.0 * rho * area)).sqrt();
            centre += *hub * 0.25;
        }
        let footprint = drone
            .rotors
            .iter()
            .map(|h| (*h - centre).horizontal().norm())
            .fold(0.0, f64::max)
            + r;
        let height = centre.z.max(0.0);
        let mut wake = Wake {
            jets,
            active: true,
            centre,
            axis,
            height,
            thrust,
            density: rho,
            footprint,
            floor: None,
            reach: 0.0,
            spread: p.spread,
        };
        wake.floor = wake.surface_jet(p, Vec3::ZERO, Vec3::Z);
        wake.reach = wake.floor_reach(p);
        wake
    }

    /// something is blowing
    pub fn active(&self) -> bool {
        self.active
    }

    /// air density the drone flies in, kg/m3
    pub fn density(&self) -> f64 {
        self.density
    }

    /// middle of the rotor hubs, world
    pub fn centre(&self) -> Vec3 {
        self.centre
    }

    /// how far the props reach from `centre` sideways, m
    pub fn footprint(&self) -> f64 {
        self.footprint
    }

    /// where the wake meets the floor (or the drone's centre if it doesn't)
    pub fn floor_centre(&self) -> Vec3 {
        self.floor.map(|f| f.impact).unwrap_or(self.centre)
    }

    /// horizontal radius around `floor_centre` beyond which the floor
    /// flow is below the cutoff speed (0 = nothing blows)
    pub fn reach(&self) -> f64 {
        self.reach
    }

    pub fn floor_jet(&self) -> Option<WallJet> {
        self.floor
    }

    /// the free jets only (no floor), merged as momentum
    pub fn free_velocity(&self, point: Vec3) -> Vec3 {
        if !self.active {
            return Vec3::ZERO;
        }
        let mut sum = Vec3::ZERO;
        let mut square = 0.0;
        for j in &self.jets {
            let v = j.velocity(self.spread, point);
            sum += v;
            square += v.dot(v);
        }
        let n = sum.norm();
        if n > 0.0 {
            sum * (square.sqrt() / n)
        } else {
            Vec3::ZERO
        }
    }

    /// could the free jets blow at `q` (inside their cone, below the drone)?
    fn in_jets(&self, q: Vec3) -> bool {
        let d = q - self.centre;
        let x = d.dot(self.axis);
        if x < -0.02 {
            return false;
        }
        let off2 = d.dot(d) - x * x;
        let rad = self.footprint + 3.0 * (self.spread * x).max(self.jets[0].radius);
        off2 < rad * rad
    }

    /// the free jets at `q`, turned by the floor near it
    fn free_near_floor(&self, p: &WakeParams, q: Vec3) -> Vec3 {
        if !self.in_jets(q) {
            return Vec3::ZERO;
        }
        let mut v = self.free_velocity(q);
        if let Some(f) = &self.floor {
            let turn = p.impingement_height_share * f.height * (-self.axis.z).max(0.0);
            if q.z < turn {
                v *= (q.z / turn).max(0.0);
            }
        }
        v
    }

    /// the air velocity the drone makes at `point` (world, m/s): the free
    /// jets turned by the floor plus the floor's wall jet
    pub fn velocity(&self, p: &WakeParams, point: Vec3) -> Vec3 {
        if !self.active {
            return Vec3::ZERO;
        }
        let mut v = self.free_near_floor(p, point);
        if let Some(f) = &self.floor {
            v += f.velocity(p, point);
        }
        v
    }

    /// `velocity` at several heights over one floor point (x, y): the wall
    /// jet's radial speed and thickness are worked out once
    pub fn column<const N: usize>(
        &self,
        p: &WakeParams,
        x: f64,
        y: f64,
        zs: [f64; N],
    ) -> [Vec3; N] {
        let mut out = [Vec3::ZERO; N];
        if !self.active {
            return out;
        }
        let radial = self.floor.and_then(|f| {
            let d = Vec3::new(x - f.impact.x, y - f.impact.y, 0.0);
            let r = d.norm();
            (r > 1e-9).then(|| (d / r, f.max_speed(p, r), f.thickness(p, r), f.impact.z))
        });
        for (o, z) in out.iter_mut().zip(zs) {
            let q = Vec3::new(x, y, z);
            let mut v = self.free_near_floor(p, q);
            if let Some((dir, um, delta, z0)) = radial
                && z >= z0
            {
                v += dir * (um * verhoff_fast((z - z0) / delta));
            }
            *o = v;
        }
        out
    }

    /// the fastest the air can be anywhere in the column over (x, y) near
    /// the floor (for leaving still pieces alone); infinite inside the jets
    pub fn floor_bound(&self, p: &WakeParams, x: f64, y: f64, z: f64) -> f64 {
        if !self.active {
            return 0.0;
        }
        if self.in_jets(Vec3::new(x, y, z)) {
            return f64::INFINITY;
        }
        match &self.floor {
            Some(f) => {
                let r = ((x - f.impact.x).powi(2) + (y - f.impact.y).powi(2)).sqrt();
                // verhoff's profile peaks just under 1.0
                1.01 * f.max_speed(p, r)
            }
            None => 0.0,
        }
    }

    /// the wall jet the merged wake makes on a plane through `origin` with
    /// upward `normal` (None if the wake doesn't point at it from above)
    pub fn surface_jet(&self, p: &WakeParams, origin: Vec3, normal: Vec3) -> Option<WallJet> {
        if !self.active {
            return None;
        }
        let facing = -self.axis.dot(normal);
        if facing < 0.2 {
            return None;
        }
        let above = (self.centre - origin).dot(normal);
        if above <= 0.0 {
            return None;
        }
        let height = above / facing;
        let impact = self.centre + self.axis * height;
        let sqrt_k = (self.thrust * facing / self.density).sqrt();
        let cap = self
            .jets
            .iter()
            .map(|j| j.centre(self.spread, height).0)
            .fold(0.0, f64::max);
        let r_s = (p.impingement_radius_share * height).max(self.footprint);
        Some(WallJet {
            impact,
            normal,
            height,
            sqrt_k,
            r_s,
            cap,
        })
    }

    /// radius around the floor impact where the floor flow drops below the
    /// cutoff, plus where the free jets still land
    fn floor_reach(&self, p: &WakeParams) -> f64 {
        let Some(f) = &self.floor else {
            // blowing sideways or up: only the jets themselves, a few
            // metres at most
            return 0.0;
        };
        let h = f.height;
        let wall = h
            * (p.wall_velocity_coeff * f.sqrt_k / (h * p.cutoff_speed))
                .max(1.0)
                .powf(1.0 / p.wall_velocity_exponent);
        let landing = self.footprint + 3.0 * (self.spread * h).max(self.jets[0].radius);
        wall.max(landing).max(f.r_s)
    }
}

/// air velocity at `point` from the drone's rotor wake, world, m/s
pub fn air_velocity(drone: &DroneInfluence, p: &WakeParams, point: Vec3) -> Vec3 {
    Wake::new(drone, p).velocity(p, point)
}

/// Verhoff's wall jet profile u / U_m at eta = z / delta (half speed at 1)
pub fn verhoff(eta: f64) -> f64 {
    if eta <= 0.0 {
        return 0.0;
    }
    1.48 * (eta.ln() / 7.0).exp() * (1.0 - erf(0.68 * eta))
}

/// `verhoff` from a table (linear between 1/64 steps up to eta 8, zero past)
pub fn verhoff_fast(eta: f64) -> f64 {
    const STEPS: usize = 512;
    const TOP: f64 = 8.0;
    static TABLE: std::sync::OnceLock<[f64; STEPS + 1]> = std::sync::OnceLock::new();
    let t = TABLE.get_or_init(|| std::array::from_fn(|i| verhoff(i as f64 * TOP / STEPS as f64)));
    // also catches nan
    if eta.is_nan() || eta <= 0.0 || eta >= TOP {
        return 0.0;
    }
    // eta^(1/7) is too steep near the wall for a straight line
    if eta < 4.0 * TOP / STEPS as f64 {
        return verhoff(eta);
    }
    let x = eta * (STEPS as f64 / TOP);
    let i = x as usize;
    let f = x - i as f64;
    t[i] + (t[i + 1] - t[i]) * f
}

/// error function (Abramowitz and Stegun 7.1.26, |error| < 1.5e-7)
pub fn erf(x: f64) -> f64 {
    let sign = if x < 0.0 { -1.0 } else { 1.0 };
    let x = x.abs();
    let t = 1.0 / (1.0 + 0.327_591_1 * x);
    let y = 1.0
        - (((((1.061_405_429 * t - 1.453_152_027) * t) + 1.421_413_741) * t - 0.284_496_736) * t
            + 0.254_829_592)
            * t
            * (-x * x).exp();
    sign * y
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;
    use crate::pieces::params::PieceParams;

    fn params() -> WakeParams {
        PieceParams::bundled().wake
    }

    /// a level drone hovering with its rotor plane `h` m up at (x, y)
    fn hover(x: f64, y: f64, h: f64, thrust_each: f64) -> DroneInfluence {
        let a = 0.045;
        DroneInfluence {
            position: Vec3::new(x, y, h - 0.01),
            attitude: Quat::IDENTITY,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            rotors: [
                Vec3::new(x + a, y - a, h),
                Vec3::new(x - a, y - a, h),
                Vec3::new(x - a, y + a, h),
                Vec3::new(x + a, y + a, h),
            ],
            thrust: [thrust_each; 4],
            rotor_radius: 0.0225,
            air_density: 1.2,
            hull_min: Vec3::new(-0.07, -0.07, -0.015),
            hull_max: Vec3::new(0.07, 0.07, 0.02),
        }
    }

    #[test]
    fn erf_matches_known_values() {
        assert!(erf(0.0).abs() < 1e-7);
        assert!((erf(0.5) - 0.520_499_877_8).abs() < 2e-7);
        assert!((erf(1.0) - 0.842_700_792_9).abs() < 2e-7);
        assert!((erf(-1.0) + 0.842_700_792_9).abs() < 2e-7);
        assert!((erf(3.0) - 0.999_977_909_5).abs() < 2e-7);
    }

    #[test]
    fn verhoff_profile_is_half_at_delta_and_peaks_near_one() {
        assert!((verhoff(1.0) - 0.5).abs() < 0.01, "{}", verhoff(1.0));
        let peak = (1..200)
            .map(|i| verhoff(i as f64 * 0.005))
            .fold(0.0, f64::max);
        assert!((peak - 1.0).abs() < 0.03, "peak {peak}");
        assert_eq!(verhoff(0.0), 0.0);
        assert!(verhoff(4.0) < 0.01);
        for i in 1..800 {
            let eta = i as f64 * 0.01;
            assert!((verhoff_fast(eta) - verhoff(eta)).abs() < 0.02, "{eta}");
        }
    }

    #[test]
    fn the_column_matches_point_by_point_and_the_bound_holds() {
        let p = params();
        let w = Wake::new(&hover(0.0, 0.0, 0.15, 0.134), &p);
        for (x, y) in [(0.3, 0.1), (0.05, 0.02), (1.2, -0.4)] {
            let zs = [0.01, 0.02, 0.035];
            let col = w.column(&p, x, y, zs);
            for (v, z) in col.iter().zip(zs) {
                let one = w.velocity(&p, Vec3::new(x, y, z));
                assert!(
                    (*v - one).norm() < 1e-9 * (1.0 + one.norm()),
                    "{v:?} vs {one:?}"
                );
                assert!(v.norm() <= w.floor_bound(&p, x, y, z));
            }
        }
    }

    #[test]
    fn the_disc_speed_is_momentum_theory_and_doubles_downstream() {
        let p = params();
        // high up so the floor doesn't matter
        let d = hover(0.0, 0.0, 50.0, 0.134);
        let w = Wake::new(&d, &p);
        let vi = (0.134f64 / (2.0 * 1.2 * PI * 0.0225 * 0.0225)).sqrt();
        assert!((vi - 5.93).abs() < 0.02, "v_i {vi}");
        let hub = d.rotors[0];
        let at = |x: f64| w.jets[0].velocity(p.spread, hub - Vec3::Z * x).z;
        assert!((at(1e-6) + vi).abs() < 1e-3, "at the disc {}", at(1e-6));
        // 4 radii down it has nearly doubled (vortex cylinder: 1 + 4/sqrt(17))
        let expect = vi * (1.0 + 4.0 / 17f64.sqrt());
        assert!((at(4.0 * 0.0225) + expect).abs() < 1e-6, "{}", at(0.09));
    }

    #[test]
    fn a_rotor_jet_keeps_its_momentum_flux_once_mixed() {
        let p = params();
        let d = hover(0.0, 0.0, 50.0, 0.134);
        let w = Wake::new(&d, &p);
        let hub = d.rotors[0];
        let flux = |x: f64| {
            let dr = 0.0005;
            (0..4000)
                .map(|i| {
                    let r = (i as f64 + 0.5) * dr;
                    let u = w.jets[0].velocity(p.spread, hub + Vec3::new(r, 0.0, -x)).z;
                    1.2 * u * u * 2.0 * PI * r * dr
                })
                .sum::<f64>()
        };
        // far downstream the momentum flux is the thrust
        for x in [0.5, 1.0] {
            let f = flux(x);
            assert!((f / 0.134 - 1.0).abs() < 0.02, "x {x}: {f}");
        }
        // at the disc it is half (the pressure jump supplies the rest)
        assert!((flux(1e-5) / 0.067 - 1.0).abs() < 0.02, "{}", flux(1e-5));
    }

    #[test]
    fn four_merged_jets_add_as_momentum_not_speed() {
        let p = params();
        let d = hover(0.0, 0.0, 50.0, 0.134);
        let w = Wake::new(&d, &p);
        // 3 m below, the four jets overlap almost exactly
        let q = Vec3::new(0.0, 0.0, 47.0);
        let merged = w.free_velocity(q).z;
        let one = w.jets[0].velocity(p.spread, q).z;
        assert!((merged / one - 2.0).abs() < 0.02, "{merged} vs {one}");
    }

    #[test]
    fn the_floor_turns_the_wake_into_a_decaying_wall_jet() {
        let p = params();
        let d = hover(0.0, 0.0, 0.3, 0.134);
        let w = Wake::new(&d, &p);
        let f = w.floor_jet().expect("hits the floor");
        assert!((f.height - 0.3).abs() < 1e-12);
        assert!((f.sqrt_k - (0.536f64 / 1.2).sqrt()).abs() < 1e-9);
        // r^-1.1 well outside the stagnation region
        let r1 = f.max_speed(&p, 0.6);
        let r2 = f.max_speed(&p, 1.2);
        assert!((r1 / r2 - 2f64.powf(1.1)).abs() < 1e-9);
        // radial, horizontal, half the max speed at delta
        let at = |r: f64, z: f64| w.velocity(&p, Vec3::new(r, 0.0, z));
        let delta = f.thickness(&p, 0.6);
        let v = at(0.6, delta);
        assert!(v.x > 0.0 && v.y.abs() < 1e-12);
        assert!((v.x / r1 - 0.5).abs() < 0.02, "{}", v.x / r1);
        // nothing through the floor, nothing downward at it
        assert_eq!(at(0.6, -0.01), Vec3::ZERO);
        assert!(at(0.0, 0.0).z.abs() < 1e-12);
        // directly under a rotor just above the floor it blows down, slower
        // than higher up
        let low = w.velocity(&p, Vec3::new(0.045, -0.045, 0.01)).z;
        let high = w.velocity(&p, Vec3::new(0.045, -0.045, 0.1)).z;
        assert!(low < 0.0 && high < low, "low {low} high {high}");
    }

    #[test]
    fn no_thrust_no_wind_and_reach_shrinks_with_height() {
        let p = params();
        let calm = hover(0.0, 0.0, 0.2, 0.0);
        assert_eq!(
            air_velocity(&calm, &p, Vec3::new(0.0, 0.0, 0.05)),
            Vec3::ZERO
        );
        assert_eq!(Wake::new(&calm, &p).reach(), 0.0);
        let low = Wake::new(&hover(0.0, 0.0, 0.1, 0.134), &p).reach();
        let high = Wake::new(&hover(0.0, 0.0, 1.0, 0.134), &p).reach();
        assert!(low > 0.3 && low < 5.0, "{low}");
        assert!(high > 0.3, "{high}");
        // past the reach the floor flow is below the cutoff
        let w = Wake::new(&hover(0.0, 0.0, 0.1, 0.134), &p);
        let v = w.velocity(&p, Vec3::new(w.reach() + 0.01, 0.0, 0.005));
        assert!(v.norm() < p.cutoff_speed, "{v:?}");
    }

    #[test]
    fn a_tilted_drone_blows_its_floor_jet_ahead() {
        let p = params();
        let mut d = hover(0.0, 0.0, 0.3, 0.134);
        // pitch nose down 20 deg: thrust tilts forward, the wake goes back
        d.attitude = Quat::from_euler(0.0, 20f64.to_radians(), 0.0);
        let w = Wake::new(&d, &p);
        let f = w.floor_jet().unwrap();
        assert!(f.impact.x < -0.05, "{:?}", f.impact);
        assert!(f.height > 0.3);
    }
}
