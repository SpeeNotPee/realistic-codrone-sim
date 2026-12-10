//! effect sizes of the sensor factors: lighting, floor surface and the
//! sensor side of drone condition (biases, vibration). every number comes
//! from the same functions the sensor models run (sensors/), measured against
//! the reference conditions a disabled group stands for.

use super::{Factor, FactorEffect};
use crate::environment::{Environment, Realism, STANDARD_GRAVITY};
use crate::profile::{Profile, SensorParams};
use crate::sensors::color::{self, ColorClass};
use crate::sensors::floors::{FloorProperties, FloorTable};
use crate::sensors::{flow_error_scale, flow_quality, vibration};

const PERCENT: f64 = 100.0;
const CM_PER_M: f64 = 100.0;
const SECONDS_PER_MINUTE: f64 = 60.0;
/// a saturated red (the bundled table's), to show how much light brightens a colour
const SAMPLE_RED: color::Hsvl = [0.0, 85.0, 70.0, 40.25];

pub fn effects(profile: &Profile, env: &Environment) -> Vec<FactorEffect> {
    let mut out = Vec::new();
    if env.realism != Realism::Realistic {
        return out;
    }
    let floor = FloorTable::bundled().effective(env);
    if env.lighting.enabled {
        lighting(profile, env, &floor, &mut out);
    }
    if env.floor.enabled {
        floor_effects(profile, env, &floor, &mut out);
    }
    if env.condition.enabled {
        condition(&profile.sensors, env, &mut out);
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

/// flow quality and the hover drift it means, at the reference height: the
/// flow error (and so the drift) scales with reference quality / quality
fn flow_line(profile: &Profile, factor: Factor, floor: &FloorProperties, lux: f64) -> FactorEffect {
    let p = &profile.sensors;
    let h = p.flow_reference_height;
    let q = flow_quality(p, floor, lux, 0.0, h);
    let summary = match flow_error_scale(p, q, h) {
        Some(scale) => format!(
            "flow quality {:.0} %, hover drift about {:.1} cm/s",
            q * PERCENT,
            profile.targets.hover_drift_spread * scale * CM_PER_M
        ),
        None => format!(
            "flow quality {:.0} %: too low to track, the drone drifts freely",
            q * PERCENT
        ),
    };
    effect(factor, summary, Some(q * PERCENT), "%")
}

/// reach of the bottom range sensor straight down onto this floor
fn bottom_reach(p: &SensorParams, floor: &FloorProperties, lux: f64) -> f64 {
    let e0 = p.range_ambient_lux;
    let ambient = (1.0 + p.reference_lux / e0) / (1.0 + lux.max(0.0) / e0);
    (p.range_max * (floor.ir_reflectivity.max(0.0) * ambient).sqrt()).min(p.range_max)
}

fn lighting(
    profile: &Profile,
    env: &Environment,
    floor: &FloorProperties,
    out: &mut Vec<FactorEffect>,
) {
    let p = &profile.sensors;
    let lux = env.lighting.illuminance_lux.max(0.0);
    out.push(flow_line(profile, Factor::Lighting, floor, lux));
    let reach = bottom_reach(p, floor, lux);
    out.push(effect(
        Factor::Lighting,
        format!("range reach {reach:.2} m"),
        Some(reach),
        "m",
    ));
    let brightest = env
        .lighting
        .sun_patches
        .iter()
        .flatten()
        .map(|s| s.illuminance_lux.max(0.0))
        .fold(0.0, f64::max);
    if brightest > 0.0 {
        let e = lux + brightest;
        let reach = bottom_reach(p, floor, e);
        let brighter = color::brighten(SAMPLE_RED, color::light_gain(e, p))[2] - SAMPLE_RED[2];
        out.push(effect(
            Factor::Lighting,
            format!(
                "in sunlight: range reach {reach:.2} m, colour sensors +{brighter:.0} brightness"
            ),
            Some(reach),
            "m",
        ));
    }
}

fn floor_effects(
    profile: &Profile,
    env: &Environment,
    floor: &FloorProperties,
    out: &mut Vec<FactorEffect>,
) {
    let p = &profile.sensors;
    let lux = if env.lighting.enabled {
        env.lighting.illuminance_lux
    } else {
        p.reference_lux
    };
    out.push(flow_line(profile, Factor::Floor, floor, lux));
    let reach = bottom_reach(p, floor, lux);
    let lost = if reach < profile.targets.takeoff_settle_band[1] {
        ": the bottom range loses the floor at hover height"
    } else {
        ""
    };
    out.push(effect(
        Factor::Floor,
        format!(
            "range return {:.0} %, reach {reach:.2} m{lost}",
            floor.ir_reflectivity * PERCENT
        ),
        Some(reach),
        "m",
    ));
    let named = match profile.colors.classify(floor.hsvl, false, p) {
        ColorClass::Unknown => "no colour".to_string(),
        c => format!("reads as {}", c.name().replace('_', " ")),
    };
    let h = floor.hsvl;
    out.push(effect(
        Factor::Floor,
        format!(
            "colour background H{:.0} S{:.0} V{:.0} ({named})",
            h[0], h[1], h[2]
        ),
        None,
        "",
    ));
}

fn condition(p: &SensorParams, env: &Environment, out: &mut Vec<FactorEffect>) {
    let b = env.condition.sensor_bias;
    let yaw_bias = b.gyro_dps.z;
    if yaw_bias != 0.0 {
        out.push(effect(
            Factor::Condition,
            format!(
                "gyro bias: heading drifts {:.1} deg/min",
                yaw_bias * SECONDS_PER_MINUTE
            ),
            Some(yaw_bias * SECONDS_PER_MINUTE),
            "deg/min",
        ));
    }
    let tilt = (b.accel_ms2.x.hypot(b.accel_ms2.y) / STANDARD_GRAVITY).to_degrees();
    if tilt > 0.0 {
        out.push(effect(
            Factor::Condition,
            format!("accelerometer bias: level is off by {tilt:.2} deg"),
            Some(tilt),
            "deg",
        ));
    }
    if b.range_m != 0.0 {
        out.push(effect(
            Factor::Condition,
            format!("range sensors read {:+.1} cm", b.range_m * CM_PER_M),
            Some(b.range_m * CM_PER_M),
            "cm",
        ));
    }
    if b.pressure_pa != 0.0 {
        // dp = -rho g dh near the floor
        let dh = -b.pressure_pa / (env.air_density() * STANDARD_GRAVITY);
        out.push(effect(
            Factor::Condition,
            format!(
                "barometer {:+.0} Pa: height {:+.0} cm above the range limit",
                b.pressure_pa,
                dh * CM_PER_M
            ),
            Some(dh * CM_PER_M),
            "cm",
        ));
    }
    if b.flow_scale != 0.0 {
        out.push(effect(
            Factor::Condition,
            format!("optical flow distances {:+.0} %", b.flow_scale * PERCENT),
            Some(b.flow_scale * PERCENT),
            "%",
        ));
    }
    let vib = vibration(p, env);
    if vib > 0.0 {
        let gyro = p.gyro_noise.hypot(vib * p.vibration_gyro).to_degrees();
        let loss = p.vibration_flow_loss * vib.min(1.0) * PERCENT;
        out.push(effect(
            Factor::Condition,
            format!("vibration: gyro noise {gyro:.1} deg/s, flow quality -{loss:.0} %"),
            Some(gyro),
            "deg/s",
        ));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::environment::{FloorSurface, SunPatch};
    use crate::math::Vec3;

    fn of(effects: &[FactorEffect], f: Factor) -> Vec<&FactorEffect> {
        effects.iter().filter(|e| e.factor == f).collect()
    }

    #[test]
    fn disabled_groups_and_ideal_mode_show_nothing() {
        let p = Profile::cde_default();
        assert!(effects(&p, &Environment::standard()).is_empty());
        let mut env = Environment::ideal();
        env.lighting.enabled = true;
        env.floor.enabled = true;
        env.condition.enabled = true;
        assert!(effects(&p, &env).is_empty());
    }

    #[test]
    fn a_dark_carpet_in_dim_light_shows_poor_flow_and_short_reach() {
        let p = Profile::cde_default();
        let mut env = Environment::standard();
        env.floor.enabled = true;
        env.floor.surface = FloorSurface::GymHardwood;
        let good = effects(&p, &env);
        let flow_good = of(&good, Factor::Floor)[0].value.unwrap();
        env.floor.surface = FloorSurface::DarkCarpet;
        let bad = effects(&p, &env);
        let floor = of(&bad, Factor::Floor);
        assert!(floor[0].value.unwrap() < flow_good / 2.0, "{:?}", floor[0]);
        assert!(floor[0].summary.contains("drift"), "{}", floor[0].summary);
        assert!(floor[1].value.unwrap() < 1.0, "{:?}", floor[1]);
        assert!(floor[2].summary.contains("colour background"));
        // near darkness on top (20 lux on dark carpet still tracks, badly, since the
        // flow is trusted by quality down to flow_min_quality)
        env.lighting.enabled = true;
        env.lighting.illuminance_lux = 5.0;
        let dim = effects(&p, &env);
        let light = of(&dim, Factor::Lighting);
        assert!(light[0].summary.contains("too low"), "{}", light[0].summary);
    }

    #[test]
    fn the_reference_floor_and_light_change_nothing() {
        let p = Profile::cde_default();
        let mut env = Environment::standard();
        env.lighting.enabled = true;
        env.lighting.illuminance_lux = p.sensors.reference_lux;
        env.floor.enabled = true;
        env.floor.surface = FloorSurface::GymHardwood;
        let e = effects(&p, &env);
        let drift = format!(
            "hover drift about {:.1} cm/s",
            p.targets.hover_drift_spread * 100.0
        );
        assert!(
            of(&e, Factor::Lighting)[0].summary.contains(&drift),
            "{e:?}"
        );
        assert!((of(&e, Factor::Lighting)[1].value.unwrap() - p.sensors.range_max).abs() < 1e-9);
    }

    #[test]
    fn sun_patches_and_sensor_biases_show_their_size() {
        let p = Profile::cde_default();
        let mut env = Environment::standard();
        env.lighting.enabled = true;
        env.lighting.illuminance_lux = 500.0;
        env.lighting.sun_patches[0] = Some(SunPatch {
            center: Vec3::ZERO,
            radius: 1.0,
            illuminance_lux: 60_000.0,
        });
        let e = effects(&p, &env);
        let sun = of(&e, Factor::Lighting)[2];
        assert!(
            sun.summary.contains("sunlight") && sun.value.unwrap() < 1.0,
            "{sun:?}"
        );
        env.condition.enabled = true;
        env.condition.sensor_bias.gyro_dps = Vec3::new(0.0, 0.0, 0.5);
        env.condition.sensor_bias.range_m = 0.02;
        env.condition.sensor_bias.flow_scale = 0.05;
        env.condition.sensor_bias.pressure_pa = 12.0;
        env.condition.vibration = 0.5;
        let c = effects(&p, &env);
        let cond = of(&c, Factor::Condition);
        assert_eq!(cond.len(), 5, "{cond:?}");
        assert!((cond[0].value.unwrap() - 30.0).abs() < 1e-9);
        assert!(cond[1].summary.contains("+2.0 cm"));
        assert!(
            (cond[2].value.unwrap() + 100.0).abs() < 5.0,
            "12 Pa is about a metre"
        );
        assert!(cond[3].summary.contains("+5 %"));
        assert!(cond[4].summary.contains("vibration"));
    }
}
