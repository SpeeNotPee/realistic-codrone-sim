//! effect sizes of the physical factors: the air (temperature, humidity,
//! pressure), the battery (start charge, temperature, health), drafts, the
//! radio and the drone's physical condition. every number comes from the
//! model code the sim runs (environment density, motors, aero, battery,
//! drafts jets, the firmware's own gains), worked out for a steady hover at
//! the takeoff height in standard conditions plus the factor, against the
//! same conditions without it. nothing is scaled for show.
//!
//! - air: thrust at the same rotor speed goes with the density (motors.rs),
//!   and hover power at the same thrust with 1/sqrt(density)
//! - battery: hover time is the battery model run at the hover power until
//!   the loaded voltage can't hold the hover; max thrust at a charge is full
//!   duty at the voltage the battery sags to under that load
//! - drafts: the lean and thrust that balance the drag of the steady air, the
//!   push of an average gust on the firmware's position hold (its own loop
//!   gains, a 1-d model), the turbulence's quasi-steady wobble, and each
//!   jet's speed along its axis
//! - radio: the added delays and losses on top of the measured link, and
//!   what a burst does with the lost-signal timers
//! - condition: the steady lean the firmware's P-only attitude and rate loops
//!   leave against a weak motor, an offset centre of mass or a tilted thrust
//!   axis, in trim steps, plus the payload's thrust and hover time

use super::{Factor, FactorEffect};
use crate::battery::{Battery, capacity_factor, ocv_at, resistance_factor};
use crate::condition::{Condition, ConditionBase};
use crate::drafts;
use crate::environment::{
    Environment, Realism, STANDARD_GRAVITY as G, STANDARD_PRESSURE, STANDARD_TEMPERATURE_C, Vent,
    VentKind, standard_air_density,
};
use crate::firmware::NominalModel;
use crate::math::Vec3;
use crate::motors::rotor_wrench;
use crate::profile::Profile;
use std::f64::consts::PI;

/// battery model step for the hover time estimate, s (the model is exact for
/// a constant load, so a coarse step loses nothing that matters here)
const ENDURANCE_STEP: f64 = 0.05;
/// stop looking for the end of a hover after this, s
const ENDURANCE_LIMIT: f64 = 3600.0;
/// charge at which "late in a match" thrust is quoted
const LATE_CHARGE: f64 = 0.3;
/// the gust push model's step and settle time, s
const LOOP_STEP: f64 = 0.002;
const LOOP_SETTLE: f64 = 5.0;
/// distances along a jet at which its speed is quoted, m
const JET_SAMPLES: [f64; 2] = [1.0, 3.0];
const PERCENT: f64 = 100.0;
const GRAMS_PER_KG: f64 = 1000.0;
const MS_PER_S: f64 = 1000.0;
const SECONDS_PER_MINUTE: f64 = 60.0;
/// smaller changes print as "no change"
const NEGLIGIBLE: f64 = 5e-4;

pub fn effects(profile: &Profile, env: &Environment) -> Vec<FactorEffect> {
    if env.realism != Realism::Realistic {
        return Vec::new();
    }
    let mut out = Vec::new();
    air(env, &mut out);
    battery(profile, env, &mut out);
    if env.drafts.enabled {
        drafts_effects(profile, env, &mut out);
    }
    if env.radio.enabled {
        radio(profile, env, &mut out);
    }
    if env.battery_health.enabled {
        battery_health(profile, env, &mut out);
    }
    if env.condition.enabled {
        drone_condition(profile, env, &mut out);
    }
    out
}

fn effect(factor: Factor, summary: String, value: Option<f64>, unit: &'static str) -> FactorEffect {
    FactorEffect {
        factor,
        summary,
        value,
        unit,
    }
}

/// "+0.6%" style, tiny values as "0.0%"
fn pct(fraction: f64) -> String {
    let p = fraction * PERCENT;
    if p.abs() < 0.05 {
        "0.0%".into()
    } else {
        format!("{p:+.1}%")
    }
}

// ---------------------------------------------------------------- air

fn air(env: &Environment, out: &mut Vec<FactorEffect>) {
    let rho = env.air_density();
    let mut one = |factor, without: Environment, name: &str| {
        let ratio = rho / without.air_density();
        let thrust = ratio - 1.0;
        let power = ratio.powf(-0.5) - 1.0;
        out.push(effect(
            factor,
            format!(
                "{} thrust, {} hover power ({name})",
                pct(thrust),
                pct(power)
            ),
            Some(thrust * PERCENT),
            "% thrust",
        ));
    };
    one(
        Factor::AirTemperature,
        Environment {
            air_temperature_c: STANDARD_TEMPERATURE_C,
            ..*env
        },
        "warm air is thinner",
    );
    one(
        Factor::Humidity,
        Environment {
            relative_humidity: 0.0,
            ..*env
        },
        "moist air is lighter",
    );
    one(
        Factor::Pressure,
        Environment {
            pressure_pa: STANDARD_PRESSURE,
            ..*env
        },
        "thin air at elevation",
    );
}

// ---------------------------------------------------------------- hover model

/// a steady hover in an environment, worked out with the sim's own models
#[derive(Clone, Copy, Debug)]
struct Hover {
    /// N per motor of real thrust (the steady state shares the load evenly)
    thrust_per_motor: f64,
    /// share of healthy thrust per motor
    factors: [f64; 4],
    density_ratio: f64,
    /// W from the battery
    power: f64,
}

impl Hover {
    /// `extra` scales the thrust needed (drag balance in wind)
    fn new(p: &Profile, env: &Environment, extra: f64) -> Hover {
        let c = Condition::new(&ConditionBase::from_profile(p), env);
        let density_ratio = env.effective_air_density() / standard_air_density();
        let thrust_per_motor = c.mass.mass * G * extra / 4.0;
        let m = &p.motors;
        let mut shaft = 0.0;
        for f in c.thrust_factors {
            if f > 0.0 {
                let w = (thrust_per_motor / (m.thrust_coeff * density_ratio * f)).sqrt();
                shaft += m.torque_coeff / m.thrust_coeff * thrust_per_motor * w;
            }
        }
        Hover {
            thrust_per_motor,
            factors: c.thrust_factors,
            density_ratio,
            power: shaft / m.efficiency + m.avionics_power,
        }
    }

    /// the weakest motor can still give its share at this loaded voltage
    fn holds_at(&self, p: &Profile, voltage: f64) -> bool {
        let w = p.motors.speed_per_volt * voltage.max(0.0);
        let weakest = self.factors.iter().copied().fold(f64::MAX, f64::min);
        p.motors.thrust_coeff * self.density_ratio * weakest * w * w >= self.thrust_per_motor
    }

    /// s of hover from the environment's start charge
    fn endurance(&self, p: &Profile, env: &Environment) -> f64 {
        let mut b = Battery::new(&p.battery, env);
        let mut t = 0.0;
        while t < ENDURANCE_LIMIT {
            b.step(self.power, ENDURANCE_STEP);
            if b.depleted() || !self.holds_at(p, b.voltage()) {
                return t;
            }
            t += ENDURANCE_STEP;
        }
        t
    }
}

/// thrust / weight at full duty with the battery at `charge`, from rest:
/// the motors' power at full speed sags the battery, which slows them
fn full_throttle_thrust(p: &Profile, env: &Environment, charge: f64) -> f64 {
    let c = Condition::new(&ConditionBase::from_profile(p), env);
    let m = &p.motors;
    let rho = env.effective_air_density() / standard_air_density();
    let mut b = Battery::new(&p.battery, env);
    b.set_charge(charge);
    let sum_f: f64 = c.thrust_factors.iter().sum();
    let mut v = b.ocv();
    for _ in 0..30 {
        let w = m.speed_per_volt * v;
        let power = m.torque_coeff * rho * sum_f * w * w * w / m.efficiency + m.avionics_power;
        let mut probe = b.clone();
        probe.step(power, 1e-6);
        v = probe.voltage();
    }
    let w = m.speed_per_volt * v;
    m.thrust_coeff * rho * sum_f * w * w / (c.mass.mass * G)
}

fn minutes(s: f64) -> f64 {
    s / SECONDS_PER_MINUTE
}

// ---------------------------------------------------------------- battery

fn battery(p: &Profile, env: &Environment, out: &mut Vec<FactorEffect>) {
    let b = &p.battery;
    let charge = env.battery_start_charge.clamp(0.0, 1.0);
    let v = ocv_at(&b.ocv_curve, charge);
    let full = ocv_at(&b.ocv_curve, 1.0);
    let thrust = (v / full).powi(2) - 1.0;
    let hover = Hover::new(p, env, 1.0);
    let time = minutes(hover.endurance(p, env));
    out.push(effect(
        Factor::BatteryStart,
        format!(
            "{} max thrust ({v:.2} V at rest), about {time:.1} min of hover",
            pct(thrust)
        ),
        Some(thrust * PERCENT),
        "% max thrust",
    ));
    let t = env.battery_temperature(b.reference_temperature);
    let (cap, res) = (capacity_factor(b, t), resistance_factor(b, t));
    let reference = Environment {
        battery_temperature_c: None,
        ..*env
    };
    let change = time / minutes(Hover::new(p, &reference, 1.0).endurance(p, &reference)) - 1.0;
    out.push(effect(
        Factor::BatteryTemperature,
        format!(
            "capacity {}, resistance x{res:.2}: hover time {}",
            pct(cap - 1.0),
            pct(change)
        ),
        Some(change * PERCENT),
        "% flight time",
    ));
}

fn battery_health(p: &Profile, env: &Environment, out: &mut Vec<FactorEffect>) {
    let new = Environment {
        battery_health: crate::environment::BatteryHealth {
            enabled: false,
            ..env.battery_health
        },
        ..*env
    };
    let full = |e: &Environment| {
        let e = Environment {
            battery_start_charge: 1.0,
            ..*e
        };
        Hover::new(p, &e, 1.0).endurance(p, &e)
    };
    let time = full(env) / full(&new) - 1.0;
    let late = full_throttle_thrust(p, env, LATE_CHARGE)
        / full_throttle_thrust(p, &new, LATE_CHARGE)
        - 1.0;
    let (cap, res) = crate::battery::health_factors(env);
    out.push(effect(
        Factor::BatteryHealth,
        format!(
            "capacity {:.0}%, resistance x{res:.2}: flight time {}, max thrust at {:.0}% charge {}",
            cap * PERCENT,
            pct(time),
            LATE_CHARGE * PERCENT,
            pct(late)
        ),
        Some(time * PERCENT),
        "% flight time",
    ));
}

// ---------------------------------------------------------------- drafts

/// steady lean (rad) and thrust / weight that hold a drone still in a level
/// wind of `speed` m/s, plus a vertical wind `up`: thrust on the body z axis,
/// body and rotor drag on the tilted body (aero.rs), weight
fn wind_balance(p: &Profile, rho: f64, speed: f64, up: f64) -> (f64, f64) {
    let mass = p.airframe.mass;
    let w = mass * G;
    let (mut lean, mut thrust) = (0.0f64, w);
    for _ in 0..50 {
        let (s, c) = lean.sin_cos();
        // body frame of a drone pitched into the wind; the air comes at it
        // from ahead and from above or below
        let air = Vec3::new(-speed * c - up * s, 0.0, speed * s - up * c);
        let drag = crate::aero::body_drag(&p.aero, rho, air)
            + crate::aero::rotor_drag(&p.aero, thrust, air);
        let fx = drag.x * c - drag.z * s;
        let fz = drag.x * s + drag.z * c;
        thrust = (w - fz) / c;
        lean = (fx / thrust).clamp(-1.0, 1.0).asin();
    }
    (lean, thrust / w)
}

/// how far the firmware's position hold lets a 1-cosine gust of `peak` m/s
/// lasting `duration` s push the drone, m. a 1-d model of the loops the
/// firmware runs (position P, velocity PI with its clamp) on a drone whose
/// air drag pulls it toward the air speed (rotor drag ~ thrust ~ weight)
fn gust_push(p: &Profile, peak: f64, duration: f64) -> f64 {
    let f = &p.firmware;
    let drag_rate = p.aero.rotor_drag_coeff * G;
    let (mut x, mut v, mut integral, mut worst) = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
    let mut t = 0.0;
    while t < duration + LOOP_SETTLE {
        let air = if t < duration {
            peak * 0.5 * (1.0 - (2.0 * PI * t / duration).cos())
        } else {
            0.0
        };
        let v_sp = -f.position_gain * x;
        let err = v_sp - v;
        integral = (integral + f.velocity_integral * err * LOOP_STEP)
            .clamp(-f.velocity_integral_limit, f.velocity_integral_limit);
        let a = f.velocity_gain * err + integral - drag_rate * (v - air);
        v += a * LOOP_STEP;
        x += v * LOOP_STEP;
        worst = worst.max(x.abs());
        t += LOOP_STEP;
    }
    worst
}

fn drafts_effects(p: &Profile, env: &Environment, out: &mut Vec<FactorEffect>) {
    let d = &env.drafts;
    let air = &p.air;
    let rho = env.effective_air_density();
    let mut any = false;
    let wind = d.wind;
    if wind.norm() > 0.0 {
        any = true;
        let (lean, thrust) = wind_balance(p, rho, wind.horizontal().norm(), wind.z);
        let base = Hover::new(p, env, 1.0);
        let blown = Hover::new(p, env, thrust);
        let power = blown.power / base.power - 1.0;
        out.push(effect(
            Factor::Drafts,
            format!(
                "steady {:.1} m/s: leans {:.1} deg into it, hover power {}; Attitude mode drifts with it",
                wind.norm(),
                lean.to_degrees(),
                pct(power)
            ),
            Some(lean.to_degrees()),
            "deg lean",
        ));
    }
    if d.gust_strength > 0.0 {
        any = true;
        let duration = 0.5 * (air.gust_duration[0] + air.gust_duration[1]);
        let push = gust_push(p, d.gust_strength, duration);
        out.push(effect(
            Factor::Drafts,
            format!(
                "gusts +{:.1} m/s every ~{:.0} s: an average one pushes it {:.0} cm off its spot",
                d.gust_strength,
                air.gust_interval + duration,
                push * PERCENT
            ),
            Some(push * PERCENT),
            "cm",
        ));
    }
    if d.turbulence > 0.0 {
        any = true;
        let wobble = (p.aero.rotor_drag_coeff * d.turbulence).atan().to_degrees();
        out.push(effect(
            Factor::Drafts,
            format!(
                "turbulence {:.2} m/s rms: wobbles about +-{wobble:.1} deg, more work for the motors",
                d.turbulence
            ),
            Some(wobble),
            "deg",
        ));
    }
    for (i, v) in d.vents.iter().enumerate() {
        if let Some(v) = v {
            any = true;
            out.push(vent_effect(p, i, v));
        }
    }
    if !any {
        out.push(effect(
            Factor::Drafts,
            "calm: nothing set".into(),
            Some(0.0),
            "m/s",
        ));
    }
}

fn vent_effect(p: &Profile, i: usize, v: &Vent) -> FactorEffect {
    let name = match v.kind {
        VentKind::Vent => "vent",
        VentKind::Fan => "fan",
        VentKind::Doorway => "doorway",
    };
    let horizontal = v.kind == VentKind::Doorway;
    let raw = if horizontal {
        v.direction.horizontal()
    } else {
        v.direction
    };
    let n = raw.norm();
    let mut speeds = Vec::new();
    if n > 0.0 {
        let axis = raw / n;
        for x in JET_SAMPLES {
            let mut at = v.position + axis * x;
            if horizontal {
                at.z = 0.5 * p.air.doorway_height;
            }
            speeds.push((x, drafts::jet_velocity(v, &p.air, at).norm()));
        }
    }
    let text = speeds
        .iter()
        .map(|(x, s)| format!("{s:.1} m/s at {x:.0} m"))
        .collect::<Vec<_>>()
        .join(", ");
    let first = speeds.first().map(|s| s.1);
    FactorEffect {
        factor: Factor::Drafts,
        summary: if text.is_empty() {
            format!("{name} {}: no direction, blows nothing", i + 1)
        } else {
            format!(
                "{name} {}: {text}, gone by {:.1} m",
                i + 1,
                v.reach.max(0.0)
            )
        },
        value: first,
        unit: "m/s at 1 m",
    }
}

// ---------------------------------------------------------------- radio

fn radio(p: &Profile, env: &Environment, out: &mut Vec<FactorEffect>) {
    let r = &env.radio;
    let l = &p.link;
    let extra = r.extra_latency_ms.max(0.0);
    let jitter = r.jitter_ms.max(0.0);
    let loss = r.loss.clamp(0.0, 1.0);
    let duty = (r.bursts_per_minute.max(0.0) * r.burst_length_ms.max(0.0)
        / (SECONDS_PER_MINUTE * MS_PER_S))
        .min(1.0);
    let lost = 1.0 - (1.0 - loss) * (1.0 - duty);
    let command = l.drone_round_trip * l.command_delay_share * MS_PER_S + extra;
    let reply = l.drone_round_trip * MS_PER_S + 2.0 * extra;
    out.push(effect(
        Factor::Radio,
        format!(
            "+{extra:.0} ms each way (+-{jitter:.0} ms): commands after ~{command:.0} ms, replies after ~{reply:.0} ms; {:.0}% of packets lost",
            lost * PERCENT
        ),
        Some(extra),
        "ms",
    ));
    if r.bursts_per_minute > 0.0 && r.burst_length_ms > 0.0 {
        let [neutral, landing, _] = p.firmware.lost_connection_times;
        let len = r.burst_length_ms;
        let what = if landing > 0.0 && len >= landing {
            format!("each one lands the drone (lost signal: land after {landing:.0} ms)")
        } else if neutral > 0.0 && len >= neutral {
            format!("each one centres the sticks, it hovers (lost signal after {neutral:.0} ms)")
        } else {
            format!("too short for the lost-signal timers ({neutral:.0} ms)")
        };
        out.push(effect(
            Factor::Radio,
            format!(
                "{:.1} bursts/min of {len:.0} ms ({:.1}% of the time): {what}",
                r.bursts_per_minute,
                duty * PERCENT
            ),
            Some(duty * PERCENT),
            "% of the time",
        ));
    }
}

// ---------------------------------------------------------------- condition

/// steady (roll, pitch) error, rad, that the firmware's P attitude and rate
/// loops leave while they command `torque` (body, N m) to hold attitude:
/// rate_sp = k_att (att_sp - att), torque = I k_rate (rate_sp - rate)
fn steady_lean(p: &Profile, torque: Vec3) -> (f64, f64) {
    let f = &p.firmware;
    let i = p.airframe.inertia;
    let k = f.rate_gain * f.attitude_gain;
    (-torque.x / (i.x * k), -torque.y / (i.y * k))
}

/// the torque the firmware has to command to keep worn props level, N m, or
/// None if one of them can't give its share at full throttle. each motor
/// has to deliver weight / 4 (the only level, torque free share), so its
/// command is that over its factor; the mixer's differential part is the torque
fn motor_torque(p: &Profile, env: &Environment, c: &Condition) -> Option<Vec3> {
    let m = NominalModel::from_profile(p);
    let share = c.mass.mass * G / 4.0;
    let voltage = ocv_at(
        &p.battery.ocv_curve,
        env.battery_start_charge.clamp(0.0, 1.0),
    );
    let rho = env.effective_air_density() / standard_air_density();
    let max = m.max_motor_thrust(voltage) * rho;
    let mut cmd = [0.0; 4];
    for (c_i, f) in cmd.iter_mut().zip(c.thrust_factors) {
        if f <= 0.0 || share / f > max {
            return None;
        }
        *c_i = share / f;
    }
    let mean = cmd.iter().sum::<f64>() / 4.0;
    let diff = cmd.map(|x| x - mean);
    let (_, torque) = rotor_wrench(
        &m.positions,
        &m.spin,
        &diff,
        &diff.map(|x| x * m.torque_per_thrust),
    );
    Some(torque)
}

/// which way a (roll, pitch) lean points, in words
fn direction(roll: f64, pitch: f64) -> &'static str {
    let fwd = pitch > 0.0;
    let right = roll > 0.0;
    let (r, pi) = (roll.abs(), pitch.abs());
    if r < 0.4 * pi {
        if fwd { "forward" } else { "back" }
    } else if pi < 0.4 * r {
        if right { "right" } else { "left" }
    } else {
        match (fwd, right) {
            (true, true) => "forward right",
            (true, false) => "forward left",
            (false, true) => "back right",
            (false, false) => "back left",
        }
    }
}

/// steady drift speed in Attitude mode for a lean, m/s: the level part of
/// the thrust against rotor and body drag
fn attitude_drift(p: &Profile, lean: f64, rho: f64) -> f64 {
    let w = p.airframe.mass * G;
    let push = w * lean.tan();
    let a = 0.5 * rho * p.aero.body_drag_area.x;
    let b = p.aero.rotor_drag_coeff * w;
    // a v^2 + b v = push
    (-b + (b * b + 4.0 * a * push).sqrt()) / (2.0 * a)
}

fn trim_steps(p: &Profile, lean: f64) -> f64 {
    lean.abs() / p.firmware.trim_angle_per_step
}

fn lean_text(p: &Profile, roll: f64, pitch: f64) -> String {
    let lean = roll.hypot(pitch);
    format!(
        "leans {:.1} deg {} = trim {:.0} roll / {:.0} pitch steps",
        lean.to_degrees(),
        direction(roll, pitch),
        -roll.signum() * trim_steps(p, roll),
        -pitch.signum() * trim_steps(p, pitch)
    )
}

fn drone_condition(p: &Profile, env: &Environment, out: &mut Vec<FactorEffect>) {
    let base = ConditionBase::from_profile(p);
    let c = Condition::new(&base, env);
    let dc = &env.condition;
    let rho = env.effective_air_density();
    let healthy = Environment {
        condition: crate::environment::DroneCondition {
            enabled: false,
            ..*dc
        },
        ..*env
    };
    let mut lean = (0.0, 0.0);

    if c.payload > 0.0 || dc.payload_kg > 0.0 {
        let only = Environment {
            condition: crate::environment::DroneCondition {
                motor_thrust_factor: [1.0; 4],
                ..*dc
            },
            ..*env
        };
        let time = Hover::new(p, &only, 1.0).endurance(p, &only)
            / Hover::new(p, &healthy, 1.0).endurance(p, &healthy)
            - 1.0;
        let clamp = if dc.payload_kg > base.max_payload {
            format!(
                " (clamped to the published {:.0} g)",
                base.max_payload * GRAMS_PER_KG
            )
        } else {
            String::new()
        };
        out.push(effect(
            Factor::Condition,
            format!(
                "payload {:.1} g{clamp}: {} hover thrust, flight time {}",
                c.payload * GRAMS_PER_KG,
                pct(c.payload / p.airframe.mass),
                pct(time)
            ),
            Some(c.payload * GRAMS_PER_KG),
            "g",
        ));
    }

    let worn = c.thrust_factors.iter().any(|f| *f < 1.0);
    if worn {
        let (i, weakest) = c
            .thrust_factors
            .iter()
            .copied()
            .enumerate()
            .fold((0, f64::MAX), |a, (i, f)| if f < a.1 { (i, f) } else { a });
        let names = ["front right", "rear right", "rear left", "front left"];
        match motor_torque(p, env, &c) {
            Some(torque) => {
                let (r, pi) = steady_lean(p, torque);
                lean = (lean.0 + r, lean.1 + pi);
                let power = Hover::new(p, env, 1.0).power
                    / Hover::new(
                        p,
                        &Environment {
                            condition: crate::environment::DroneCondition {
                                motor_thrust_factor: [1.0; 4],
                                ..*dc
                            },
                            ..*env
                        },
                        1.0,
                    )
                    .power
                    - 1.0;
                out.push(effect(
                    Factor::Condition,
                    format!(
                        "{} motor at {:.0}%: {}, hover power {}",
                        names[i],
                        weakest * PERCENT,
                        lean_text(p, r, pi),
                        pct(power)
                    ),
                    Some(r.hypot(pi).to_degrees()),
                    "deg lean",
                ));
            }
            None => out.push(effect(
                Factor::Condition,
                format!(
                    "{} motor at {:.0}%: can't give its share of the weight, the drone can't stay level",
                    names[i],
                    weakest * PERCENT
                ),
                None,
                "",
            )),
        }
    }

    if c.com_offset.horizontal().norm() > 0.0 && dc.com_offset.horizontal().norm() > 0.0 {
        let torque = c.com_offset.cross(Vec3::new(0.0, 0.0, c.mass.mass * G));
        let (r, pi) = steady_lean(p, torque);
        lean = (lean.0 + r, lean.1 + pi);
        out.push(effect(
            Factor::Condition,
            format!(
                "centre of mass {:.1} mm off: {}",
                c.com_offset.horizontal().norm() * GRAMS_PER_KG,
                lean_text(p, r, pi)
            ),
            Some(r.hypot(pi).to_degrees()),
            "deg lean",
        ));
    }

    if let Some(tilt) = c.thrust_tilt {
        let up = tilt.rotate(Vec3::Z);
        let (r, pi) = ((-up.y).asin(), up.x.atan2(up.z));
        lean = (lean.0 + r, lean.1 + pi);
        out.push(effect(
            Factor::Condition,
            format!(
                "trim offset: thrust axis {}",
                lean_text(p, r, pi).replacen("leans", "tilted", 1)
            ),
            Some(r.hypot(pi).to_degrees()),
            "deg lean",
        ));
    }

    let total = lean.0.hypot(lean.1);
    if total > NEGLIGIBLE {
        let drift = attitude_drift(p, total, rho);
        let holds = G * total.tan() <= p.firmware.velocity_integral_limit;
        out.push(effect(
            Factor::Condition,
            format!(
                "together: {}; {}, Attitude mode drifts at up to {:.0} cm/s until trimmed",
                lean_text(p, lean.0, lean.1),
                if holds {
                    "Position mode holds it"
                } else {
                    "too much for Position mode to hold"
                },
                drift * PERCENT
            ),
            Some(drift * PERCENT),
            "cm/s",
        ));
    } else if out.iter().all(|e| e.factor != Factor::Condition) {
        out.push(effect(
            Factor::Condition,
            "healthy: no physical effect set".into(),
            Some(0.0),
            "",
        ));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::environment::{BatteryHealth, Drafts, DroneCondition, MAX_VENTS, RadioConditions};

    fn p() -> Profile {
        Profile::cde_default()
    }

    fn of(e: &[FactorEffect], f: Factor) -> Vec<&FactorEffect> {
        e.iter().filter(|x| x.factor == f).collect()
    }

    #[test]
    fn ideal_mode_has_no_physical_effects() {
        let mut env = Environment::ideal();
        env.drafts.enabled = true;
        env.condition.enabled = true;
        assert!(effects(&p(), &env).is_empty());
    }

    #[test]
    fn standard_conditions_show_the_air_and_battery_lines_and_nothing_else() {
        let e = effects(&p(), &Environment::standard());
        let factors: Vec<Factor> = e.iter().map(|x| x.factor).collect();
        assert_eq!(
            factors,
            [
                Factor::AirTemperature,
                Factor::Humidity,
                Factor::Pressure,
                Factor::BatteryStart,
                Factor::BatteryTemperature
            ]
        );
        assert!(e[0].summary.starts_with("0.0% thrust"), "{}", e[0].summary);
        // a full battery hovers for the 7-8 minutes the sim flies
        assert!(e[3].summary.contains("7.5 min"), "{}", e[3].summary);
    }

    #[test]
    fn air_effects_are_the_density_ratio() {
        let env = Environment {
            air_temperature_c: 25.0,
            relative_humidity: 1.0,
            ..Environment::standard().at_elevation(1600.0)
        };
        let e = effects(&p(), &env);
        let rho = env.air_density();
        let dry = Environment {
            relative_humidity: 0.0,
            ..env
        }
        .air_density();
        let h = of(&e, Factor::Humidity)[0];
        assert!((h.value.unwrap() - (rho / dry - 1.0) * 100.0).abs() < 1e-9);
        assert!((-1.5..=-1.0).contains(&h.value.unwrap()), "{h:?}");
        let pr = of(&e, Factor::Pressure)[0];
        assert!((-18.0..=-15.0).contains(&pr.value.unwrap()), "{pr:?}");
    }

    #[test]
    fn a_disabled_group_shows_nothing() {
        let mut env = Environment::standard();
        env.drafts.wind = Vec3::new(1.0, 0.0, 0.0);
        env.radio.loss = 0.5;
        env.battery_health.capacity_factor = 0.5;
        env.condition.payload_kg = 0.005;
        let e = effects(&p(), &env);
        for f in [
            Factor::Drafts,
            Factor::Radio,
            Factor::BatteryHealth,
            Factor::Condition,
        ] {
            assert!(of(&e, f).is_empty(), "{f:?}");
        }
    }

    #[test]
    fn steady_wind_shows_the_lean_the_sim_flies() {
        let mut env = Environment::standard();
        env.drafts = Drafts {
            enabled: true,
            wind: Vec3::new(2.0, 0.0, 0.0),
            ..Drafts::default()
        };
        let e = effects(&p(), &env);
        let d = of(&e, Factor::Drafts);
        assert_eq!(d.len(), 1);
        // tests/env_physics.rs measured 5.33 deg in the flying sim
        let lean = d[0].value.unwrap();
        assert!((lean - 5.33).abs() < 0.1, "{lean}");
        assert!(d[0].summary.contains("hover power -"), "{}", d[0].summary);
    }

    #[test]
    fn gusts_turbulence_and_vents_each_get_a_line() {
        let mut env = Environment::standard();
        let mut vents = [None; MAX_VENTS];
        vents[1] = Some(Vent {
            kind: VentKind::Fan,
            position: Vec3::new(-2.0, 0.0, 0.8),
            direction: Vec3::X,
            speed: 2.0,
            radius: 0.1,
            reach: 6.0,
        });
        env.drafts = Drafts {
            enabled: true,
            wind: Vec3::ZERO,
            gust_strength: 1.5,
            turbulence: 0.5,
            vents,
        };
        let e = effects(&p(), &env);
        let d = of(&e, Factor::Drafts);
        assert_eq!(d.len(), 3, "{d:?}");
        // a gust of 1.5 m/s pushes it a few cm (the flying sim: 6.7 cm in 40 s)
        let push = d[0].value.unwrap();
        assert!((2.0..15.0).contains(&push), "{push}");
        assert!(d[2].summary.starts_with("fan 2: "), "{}", d[2].summary);
        // same numbers as the jet model
        let at_1m = drafts::jet_velocity(
            env.drafts.vents[1].as_ref().unwrap(),
            &p().air,
            Vec3::new(-1.0, 0.0, 0.8),
        )
        .norm();
        assert!((d[2].value.unwrap() - at_1m).abs() < 1e-12);
        // calm but enabled says so
        env.drafts = Drafts {
            enabled: true,
            ..Drafts::default()
        };
        let e = effects(&p(), &env);
        assert!(of(&e, Factor::Drafts)[0].summary.starts_with("calm"));
    }

    #[test]
    fn radio_shows_delay_loss_and_what_bursts_do() {
        let mut env = Environment::standard();
        env.radio = RadioConditions {
            enabled: true,
            extra_latency_ms: 25.0,
            jitter_ms: 5.0,
            loss: 0.05,
            bursts_per_minute: 2.0,
            burst_length_ms: 1500.0,
        };
        let e = effects(&p(), &env);
        let r = of(&e, Factor::Radio);
        assert_eq!(r.len(), 2);
        assert_eq!(r[0].value, Some(25.0));
        // 5 % plus bursts 2 x 1.5 s a minute (5 % of the time)
        assert!(
            r[0].summary.contains("10% of packets lost"),
            "{}",
            r[0].summary
        );
        assert!(r[1].summary.contains("hovers"), "{}", r[1].summary);
        env.radio.burst_length_ms = 4000.0;
        let e = effects(&p(), &env);
        assert!(of(&e, Factor::Radio)[1].summary.contains("lands"));
        env.radio.burst_length_ms = 200.0;
        let e = effects(&p(), &env);
        assert!(of(&e, Factor::Radio)[1].summary.contains("too short"));
    }

    #[test]
    fn battery_health_shows_the_shorter_flight_and_weaker_late_climb() {
        let mut env = Environment::standard();
        env.battery_health = BatteryHealth {
            enabled: true,
            capacity_factor: 0.8,
            resistance_factor: 1.0,
        };
        let e = effects(&p(), &env);
        let h = of(&e, Factor::BatteryHealth)[0];
        // tests/env_physics.rs: the flying sim hovers 6.00 of 7.50 min
        assert!((h.value.unwrap() + 20.0).abs() < 1.0, "{h:?}");
        env.battery_health.resistance_factor = 2.5;
        let e = effects(&p(), &env);
        let h = of(&e, Factor::BatteryHealth)[0];
        assert!(h.value.unwrap() < -21.0, "{h:?}");
        assert!(
            h.summary.contains("max thrust at 30% charge -"),
            "{}",
            h.summary
        );
    }

    #[test]
    fn condition_shows_the_lean_in_the_trim_steps_the_sim_needs() {
        let mut env = Environment::standard();
        env.condition = DroneCondition {
            enabled: true,
            com_offset: Vec3::new(0.002, 0.0, 0.0),
            ..DroneCondition::default()
        };
        let e = effects(&p(), &env);
        let c = of(&e, Factor::Condition);
        // tests/env_physics.rs: 2 mm nose heavy leans 3.20 deg and trims out with 64 steps
        assert!((c[0].value.unwrap() - 3.20).abs() < 0.02, "{c:?}");
        assert!(c[0].summary.contains("forward"), "{}", c[0].summary);
        assert!(c[0].summary.contains("-64 pitch"), "{}", c[0].summary);
        // and Attitude mode drifts at about the 1.5 m/s the sim reached
        let drift = c.last().unwrap().value.unwrap();
        assert!((120.0..=200.0).contains(&drift), "{drift}");
    }

    #[test]
    fn condition_lines_for_motors_payload_and_trim_offset() {
        let mut env = Environment::standard();
        env.condition = DroneCondition {
            enabled: true,
            motor_thrust_factor: [0.85, 1.0, 1.0, 1.0],
            payload_kg: 0.008,
            trim_offset_deg: [0.0, 1.0],
            ..DroneCondition::default()
        };
        let e = effects(&p(), &env);
        let c = of(&e, Factor::Condition);
        assert_eq!(c.len(), 4, "{c:?}");
        assert!(c[0].summary.contains("clamped"), "{}", c[0].summary);
        assert_eq!(c[0].value, Some(5.0));
        assert!(c[1].summary.contains("front right motor at 85%"));
        assert!(c[1].summary.contains("forward right"), "{}", c[1].summary);
        assert!(c[2].summary.contains("-20 pitch"), "{}", c[2].summary);
        // a motor that can't carry its share
        env.condition.motor_thrust_factor = [0.2, 1.0, 1.0, 1.0];
        env.condition.payload_kg = 0.0;
        env.condition.trim_offset_deg = [0.0; 2];
        let e = effects(&p(), &env);
        assert!(of(&e, Factor::Condition)[0].summary.contains("can't"));
        // healthy but enabled says so
        env.condition = DroneCondition {
            enabled: true,
            ..DroneCondition::default()
        };
        let e = effects(&p(), &env);
        assert!(of(&e, Factor::Condition)[0].summary.starts_with("healthy"));
    }
}
