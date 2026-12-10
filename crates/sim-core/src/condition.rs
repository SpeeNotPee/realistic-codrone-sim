//! the drone's physical condition (M4 "drone condition"): per motor thrust
//! loss (a chipped prop), a payload (mass and inertia, clamped to the
//! published 5 g), a centre of mass offset and a trim offset (a built in tilt
//! of the thrust axis: a bent frame or motor mounts). the firmware knows none
//! of it, it flies its nominal model (firmware/control.rs) and only notices
//! through its estimate, so a weak motor or an offset centre of mass leaves a
//! steady lean that Position mode's velocity integral soaks up and Attitude
//! mode drifts with, until the pilot trims it out.
//!
//! - thrust loss scales a motor's thrust and its drag torque by the same
//!   factor (both go with the blade area; assumed). 0 is a dead motor; the
//!   sim keeps going (the drone just can't stay level), nothing panics
//! - payload: a point mass at profile condition.payload_offset (under the
//!   body), added to the mass and the inertia, which also moves the centre of
//!   mass a little
//! - centre of mass offset c: the rigid body stays at the centre of mass,
//!   the props, feet and sensors stay where they were relative to it, and every
//!   aerodynamic force (thrust and drag, which act at the airframe's centre)
//!   gets the moment -c x F about the real centre of mass. weight has no
//!   moment. the few mm of shift are ignored for the feet and sensors
//! - trim offset: the total thrust vector is tilted by roll, pitch in the
//!   body frame, so a level drone (as the firmware sees it) pushes sideways
//! - vibration is NOT a body force: an unbalanced prop shakes at the rotor
//!   speed (about 300 Hz in hover), where the 55 g body moves microns. its
//!   effect is the imu noise, which the sensor models handle
//!
//! Ideal mode and a disabled group give the healthy drone, bit for bit.

use crate::body::MassProps;
use crate::environment::{DroneCondition, Environment, Realism};
use crate::math::{Quat, Vec3};
use crate::profile::Profile;

/// the condition group does something in this environment
pub fn active(env: &Environment) -> bool {
    env.realism == Realism::Realistic && env.condition.enabled
}

/// what the condition needs from the profile
#[derive(Clone, Debug, PartialEq)]
pub struct ConditionBase {
    /// the healthy drone
    pub mass: MassProps,
    /// kg, published limit
    pub max_payload: f64,
    /// m, body frame
    pub payload_offset: Vec3,
}

impl ConditionBase {
    pub fn from_profile(p: &Profile) -> ConditionBase {
        ConditionBase {
            mass: MassProps {
                mass: p.airframe.mass,
                inertia: p.airframe.inertia,
            },
            max_payload: p.airframe.max_payload,
            payload_offset: p.condition.payload_offset,
        }
    }
}

/// the condition as the physics uses it
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Condition {
    /// mass and inertia with the payload, about the real centre of mass
    pub mass: MassProps,
    /// per motor share of healthy thrust and torque, 0..1, order FR RR RL FL
    pub thrust_factors: [f64; 4],
    /// real centre of mass from the airframe's centre, body frame, m
    pub com_offset: Vec3,
    /// rotation of the total thrust in the body frame, None = straight up
    pub thrust_tilt: Option<Quat>,
    /// kg, after the clamp to the published limit
    pub payload: f64,
}

impl Condition {
    /// the healthy drone
    pub fn healthy(base: &ConditionBase) -> Condition {
        Condition {
            mass: base.mass,
            thrust_factors: [1.0; 4],
            com_offset: Vec3::ZERO,
            thrust_tilt: None,
            payload: 0.0,
        }
    }

    /// the drone in this environment (healthy in Ideal mode or with the group off)
    pub fn new(base: &ConditionBase, env: &Environment) -> Condition {
        if !active(env) {
            return Condition::healthy(base);
        }
        let c = &env.condition;
        let payload = clamp_payload(c.payload_kg, base.max_payload);
        let m = base.mass.mass;
        let total = m + payload;
        let airframe = finite(c.com_offset);
        let com = (airframe * m + base.payload_offset * payload) / total;
        let inertia = base.mass.inertia
            + parallel_axis(airframe - com) * m
            + parallel_axis(base.payload_offset - com) * payload;
        let [roll, pitch] = c
            .trim_offset_deg
            .map(|d| if d.is_finite() { d } else { 0.0 });
        let thrust_tilt = (roll != 0.0 || pitch != 0.0)
            .then(|| Quat::from_euler(roll.to_radians(), pitch.to_radians(), 0.0));
        Condition {
            mass: MassProps {
                mass: total,
                inertia,
            },
            thrust_factors: c.motor_thrust_factor.map(clamp_factor),
            com_offset: com,
            thrust_tilt,
            payload,
        }
    }

    /// moment about the real centre of mass of a force (body frame) that acts
    /// at the airframe's centre: -c x F
    pub fn moment_of(&self, force: Vec3) -> Vec3 {
        -self.com_offset.cross(force)
    }
}

/// payload in kg, 0..max (not a number counts as none)
pub fn clamp_payload(kg: f64, max: f64) -> f64 {
    if kg.is_finite() {
        kg.clamp(0.0, max)
    } else {
        0.0
    }
}

/// a motor's share of healthy thrust, 0..1 (not a number counts as healthy)
pub fn clamp_factor(f: f64) -> f64 {
    if f.is_finite() {
        f.clamp(0.0, 1.0)
    } else {
        1.0
    }
}

/// what's wrong with a condition the panel was given (the physics clamps
/// these, so they only need showing)
pub fn problems(p: &Profile, c: &DroneCondition) -> Vec<String> {
    let mut out = Vec::new();
    let max_g = p.airframe.max_payload * 1000.0;
    if !c.payload_kg.is_finite() || c.payload_kg < 0.0 {
        out.push("payload must be a number from 0 g".to_string());
    } else if c.payload_kg > p.airframe.max_payload {
        out.push(format!(
            "payload {:.1} g is over the published {max_g:.0} g maximum, flown as {max_g:.0} g",
            c.payload_kg * 1000.0
        ));
    }
    for (i, f) in c.motor_thrust_factor.iter().enumerate() {
        if !f.is_finite() || !(0.0..=1.0).contains(f) {
            out.push(format!(
                "motor {} thrust must be 0..100 %, flown as {:.0} %",
                i + 1,
                clamp_factor(*f) * 100.0
            ));
        }
    }
    let half = p.airframe.size.x.min(p.airframe.size.y) / 2.0;
    if !(finite(c.com_offset) == c.com_offset && c.com_offset.horizontal().norm() < half) {
        out.push("centre of mass offset must be a number inside the airframe".to_string());
    }
    out
}

/// diagonal of the inertia of a unit point mass at `d`
fn parallel_axis(d: Vec3) -> Vec3 {
    Vec3::new(
        d.y * d.y + d.z * d.z,
        d.x * d.x + d.z * d.z,
        d.x * d.x + d.y * d.y,
    )
}

fn finite(v: Vec3) -> Vec3 {
    let f = |x: f64| if x.is_finite() { x } else { 0.0 };
    Vec3::new(f(v.x), f(v.y), f(v.z))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base() -> ConditionBase {
        ConditionBase::from_profile(&Profile::cde_default())
    }

    fn with(c: DroneCondition) -> Environment {
        Environment {
            condition: DroneCondition { enabled: true, ..c },
            ..Environment::standard()
        }
    }

    fn worn() -> DroneCondition {
        DroneCondition {
            enabled: true,
            motor_thrust_factor: [0.8, 1.0, 0.9, 1.0],
            vibration: 1.0,
            payload_kg: 0.004,
            com_offset: Vec3::new(0.003, -0.001, 0.0),
            trim_offset_deg: [1.0, -2.0],
            ..DroneCondition::default()
        }
    }

    #[test]
    fn ideal_mode_and_a_disabled_or_neutral_group_are_the_healthy_drone() {
        let b = base();
        let healthy = Condition::healthy(&b);
        let env = with(worn());
        let ideal = Environment {
            realism: Realism::Ideal,
            ..env
        };
        let off = Environment {
            condition: DroneCondition {
                enabled: false,
                ..env.condition
            },
            ..env
        };
        assert_eq!(Condition::new(&b, &ideal), healthy);
        assert_eq!(Condition::new(&b, &off), healthy);
        // enabled with nothing wrong: bit for bit healthy
        assert_eq!(
            Condition::new(&b, &with(DroneCondition::default())),
            healthy
        );
        assert_eq!(healthy.mass, b.mass);
    }

    #[test]
    fn a_payload_adds_mass_and_inertia_and_is_clamped_to_5_g() {
        let b = base();
        let c = Condition::new(
            &b,
            &with(DroneCondition {
                payload_kg: 0.004,
                ..DroneCondition::default()
            }),
        );
        assert!((c.mass.mass - (b.mass.mass + 0.004)).abs() < 1e-15);
        assert!(c.mass.inertia.x > b.mass.inertia.x && c.mass.inertia.y > b.mass.inertia.y);
        // under the body: the centre of mass moves down a little, not sideways
        assert!(c.com_offset.z < 0.0 && c.com_offset.horizontal().norm() < 1e-15);
        let m_total = b.mass.mass + 0.004;
        let expect_z = 0.004 * b.payload_offset.z / m_total;
        assert!((c.com_offset.z - expect_z).abs() < 1e-15);
        // a point mass at d below adds about m d^2 (less the shift of the rest)
        let d = b.payload_offset.z;
        let added = c.mass.inertia.x - b.mass.inertia.x;
        let reduced = 0.004 * b.mass.mass / m_total * d * d;
        assert!((added - reduced).abs() < 1e-12, "{added} vs {reduced}");
        let heavy = Condition::new(
            &b,
            &with(DroneCondition {
                payload_kg: 0.05,
                ..DroneCondition::default()
            }),
        );
        assert_eq!(heavy.payload, b.max_payload);
        assert!((heavy.mass.mass - (b.mass.mass + 0.005)).abs() < 1e-15);
        assert_eq!(clamp_payload(f64::NAN, 0.005), 0.0);
        assert_eq!(clamp_payload(-1.0, 0.005), 0.0);
    }

    #[test]
    fn thrust_factors_are_kept_in_0_to_1() {
        let b = base();
        let c = Condition::new(
            &b,
            &with(DroneCondition {
                motor_thrust_factor: [0.0, 1.5, f64::NAN, -0.2],
                ..DroneCondition::default()
            }),
        );
        assert_eq!(c.thrust_factors, [0.0, 1.0, 1.0, 0.0]);
    }

    #[test]
    fn a_nose_heavy_drone_gets_a_nose_down_moment_from_its_thrust() {
        let b = base();
        let c = Condition::new(
            &b,
            &with(DroneCondition {
                com_offset: Vec3::new(0.002, 0.0, 0.0),
                ..DroneCondition::default()
            }),
        );
        assert_eq!(c.com_offset, Vec3::new(0.002, 0.0, 0.0));
        let weight = b.mass.mass * 9.80665;
        let m = c.moment_of(Vec3::new(0.0, 0.0, weight));
        // positive pitch tilts forward (nose down)
        assert!((m.y - 0.002 * weight).abs() < 1e-15 && m.x == 0.0 && m.z == 0.0);
        // a right heavy (-y) drone rolls right (positive roll)
        let c = Condition::new(
            &b,
            &with(DroneCondition {
                com_offset: Vec3::new(0.0, -0.002, 0.0),
                ..DroneCondition::default()
            }),
        );
        assert!(c.moment_of(Vec3::new(0.0, 0.0, weight)).x > 0.0);
    }

    #[test]
    fn a_trim_offset_tilts_the_thrust_the_documented_way() {
        let b = base();
        let c = Condition::new(
            &b,
            &with(DroneCondition {
                trim_offset_deg: [0.0, 2.0],
                ..DroneCondition::default()
            }),
        );
        let up = c.thrust_tilt.unwrap().rotate(Vec3::Z);
        // positive pitch tilts forward: the thrust leans to +x
        assert!(up.x > 0.0 && up.y.abs() < 1e-15);
        assert!((up.x - 2f64.to_radians().sin()).abs() < 1e-12);
        let c = Condition::new(
            &b,
            &with(DroneCondition {
                trim_offset_deg: [3.0, 0.0],
                ..DroneCondition::default()
            }),
        );
        // positive roll tilts right: the thrust leans to -y
        assert!(c.thrust_tilt.unwrap().rotate(Vec3::Z).y < 0.0);
    }

    #[test]
    fn problems_name_what_the_physics_will_clamp() {
        let p = Profile::cde_default();
        assert!(problems(&p, &DroneCondition::default()).is_empty());
        assert!(problems(&p, &worn()).is_empty());
        let bad = DroneCondition {
            payload_kg: 0.008,
            motor_thrust_factor: [1.2, 1.0, 1.0, 1.0],
            com_offset: Vec3::new(0.2, 0.0, 0.0),
            ..DroneCondition::default()
        };
        let msgs = problems(&p, &bad);
        assert_eq!(msgs.len(), 3, "{msgs:?}");
        assert!(msgs[0].contains("5 g"), "{}", msgs[0]);
    }
}
