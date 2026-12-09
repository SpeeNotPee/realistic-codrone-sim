//! live effect sizes for the physics panel, computed with sim-core's own
//! functions so the panel shows exactly what the flight model does:
//! - thrust T = k_T (rho / rho0) w^2 (sim-core motors), so at the same rotor
//!   speed thrust changes by rho / rho0 - 1, rho0 = standard air (1.225)
//! - max rotor speed = speed_per_volt * battery voltage, so max thrust at
//!   full throttle goes with V^2 (before load sag)
//! - battery temperature scales capacity and resistance (sim-core battery)
//!
//! a factor's own effect is the change when only that factor goes back to
//! standard conditions, with the others as set.

use sim_core::battery::{capacity_factor, ocv_at, resistance_factor};
use sim_core::environment::{STANDARD_PRESSURE, STANDARD_TEMPERATURE_C, standard_air_density};
use sim_core::profile::BatteryParams;
use sim_core::{Environment, Realism};

/// thrust change at the same rotor speed for an air density, as a fraction
pub fn thrust_change(density: f64) -> f64 {
    density / standard_air_density() - 1.0
}

/// what the air factors do, as fractions of thrust at the same rotor speed
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AirEffects {
    /// kg/m3, what the flight model uses (standard air in Ideal mode)
    pub density: f64,
    /// all factors together
    pub total: f64,
    pub temperature: f64,
    pub humidity: f64,
    pub pressure: f64,
    /// false in Ideal mode, where the air factors do nothing
    pub active: bool,
}

pub fn air_effects(env: &Environment) -> AirEffects {
    let density = env.effective_air_density();
    if env.realism == Realism::Ideal {
        return AirEffects {
            density,
            total: 0.0,
            temperature: 0.0,
            humidity: 0.0,
            pressure: 0.0,
            active: false,
        };
    }
    let rho = env.air_density();
    let without = |e: Environment| rho / e.air_density() - 1.0;
    AirEffects {
        density,
        total: thrust_change(rho),
        temperature: without(Environment {
            air_temperature_c: STANDARD_TEMPERATURE_C,
            ..*env
        }),
        humidity: without(Environment {
            relative_humidity: 0.0,
            ..*env
        }),
        pressure: without(Environment {
            pressure_pa: STANDARD_PRESSURE,
            ..*env
        }),
        active: true,
    }
}

/// max thrust at full throttle with the battery at `charge` (0..1), at rest,
/// against a full battery: (ocv(charge) / ocv(1))^2 - 1. also the voltage
pub fn battery_thrust_change(p: &BatteryParams, charge: f64) -> (f64, f64) {
    let v = ocv_at(&p.ocv_curve, charge);
    let full = ocv_at(&p.ocv_curve, 1.0);
    ((v / full).powi(2) - 1.0, v)
}

/// capacity and resistance multipliers at the run's battery temperature
/// (1, 1 in Ideal mode or when the factor is off)
pub fn battery_temperature_effect(p: &BatteryParams, env: &Environment) -> (f64, f64) {
    let t = env.battery_temperature(p.reference_temperature);
    (capacity_factor(p, t), resistance_factor(p, t))
}

/// "+0.6% thrust" style text. tiny values print as 0.0 without a sign
pub fn percent_text(fraction: f64) -> String {
    let pct = fraction * 100.0;
    if pct.abs() < 0.05 {
        "0.0%".into()
    } else {
        format!("{pct:+.1}%")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::Profile;
    use sim_core::environment::air_density;

    #[test]
    fn standard_air_has_no_effect() {
        let e = air_effects(&Environment::standard());
        assert!((e.density - 1.225).abs() < 0.001);
        assert!(e.total.abs() < 1e-12 && e.temperature.abs() < 1e-12);
        assert_eq!(percent_text(e.total), "0.0%");
    }

    #[test]
    fn effects_match_sim_core_density_exactly() {
        let env = Environment {
            air_temperature_c: 32.0,
            relative_humidity: 0.8,
            ..Environment::standard().at_elevation(1600.0)
        };
        let e = air_effects(&env);
        let rho = air_density(32.0, env.pressure_pa, 0.8);
        assert_eq!(e.density, rho);
        assert_eq!(e.total, rho / standard_air_density() - 1.0);
        // the per factor effects multiply out to roughly the total. not
        // exactly: warm air holds more vapour, so temperature and humidity
        // overlap a little (about 1 point here)
        let product = (1.0 + e.temperature) * (1.0 + e.humidity) * (1.0 + e.pressure) - 1.0;
        assert!((product - e.total).abs() < 0.02, "{product} vs {}", e.total);
        let without_humidity = air_density(32.0, env.pressure_pa, 0.0);
        assert_eq!(e.humidity, rho / without_humidity - 1.0);
    }

    #[test]
    fn humidity_is_about_one_percent_at_25c_not_more() {
        // spec: 0 -> 100 % at 25 C is about 1.2 % lighter. no exaggeration
        let env = Environment {
            air_temperature_c: 25.0,
            relative_humidity: 1.0,
            ..Environment::standard()
        };
        let e = air_effects(&env);
        assert!((-0.015..=-0.010).contains(&e.humidity), "{}", e.humidity);
    }

    #[test]
    fn warm_air_reads_as_less_thrust_and_cold_as_more() {
        let warm = air_effects(&Environment {
            air_temperature_c: 30.0,
            ..Environment::standard()
        });
        let cold = air_effects(&Environment {
            air_temperature_c: 0.0,
            ..Environment::standard()
        });
        assert!(warm.temperature < 0.0 && cold.temperature > 0.0);
        // ideal gas: 288.15 / 303.15
        assert!((warm.temperature - (288.15 / 303.15 - 1.0)).abs() < 1e-9);
        assert!(percent_text(warm.temperature).starts_with("-4.9"));
        assert!(percent_text(cold.temperature).starts_with("+5.5"));
    }

    #[test]
    fn elevation_1600m_takes_about_15_percent() {
        let e = air_effects(&Environment::standard().at_elevation(1600.0));
        assert!((-0.18..=-0.16).contains(&e.pressure), "{}", e.pressure);
    }

    #[test]
    fn ideal_mode_shows_no_effects() {
        let mut env = Environment::ideal();
        env.air_temperature_c = 40.0;
        env.relative_humidity = 0.9;
        let e = air_effects(&env);
        assert!(!e.active);
        assert_eq!(e.total, 0.0);
        assert_eq!(e.density, standard_air_density());
    }

    #[test]
    fn a_low_battery_gives_less_max_thrust() {
        let p = Profile::cde_default().battery;
        let (full, v_full) = battery_thrust_change(&p, 1.0);
        assert_eq!(full, 0.0);
        let (half, v_half) = battery_thrust_change(&p, 0.5);
        assert!(half < 0.0 && v_half < v_full);
        assert!((half - ((v_half / v_full).powi(2) - 1.0)).abs() < 1e-12);
    }

    #[test]
    fn cold_batteries_lose_capacity_only_in_realistic_mode() {
        let p = Profile::cde_default().battery;
        let mut env = Environment::standard();
        assert_eq!(battery_temperature_effect(&p, &env), (1.0, 1.0));
        env.battery_temperature_c = Some(p.reference_temperature - 10.0);
        let (cap, res) = battery_temperature_effect(&p, &env);
        assert!(cap < 1.0 && res > 1.0);
        env.realism = Realism::Ideal;
        assert_eq!(battery_temperature_effect(&p, &env), (1.0, 1.0));
    }
}
