//! the environment the drone flies in: air (temperature, pressure or venue
//! elevation, humidity), the realism switch and the battery's starting state.
//! air density uses the spec formula: rho = (p - e)/(R_d T) + e/(R_v T),
//! e = RH * e_s(T), with the Buck equation for e_s.

/// Ideal: no noise, drift, wind, battery sag or environment effects (standard
/// air; the battery still drains, it just never sags under load). Realistic:
/// every modelled effect is on. see SPEC "Realism modes".
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Realism {
    Ideal,
    Realistic,
}

/// gas constant of dry air, J/(kg K) (spec value)
pub const R_DRY: f64 = 287.05;
/// gas constant of water vapour, J/(kg K) (spec value)
pub const R_VAPOUR: f64 = 461.5;
/// 0 C in kelvin
pub const KELVIN_OFFSET: f64 = 273.15;
/// standard sea level pressure, Pa (ISA)
pub const STANDARD_PRESSURE: f64 = 101_325.0;
/// standard sea level temperature, C (ISA)
pub const STANDARD_TEMPERATURE_C: f64 = 15.0;
/// ISA temperature lapse rate in the troposphere, K/m
pub const ISA_LAPSE_RATE: f64 = 0.0065;
/// standard gravity, m/s2
pub const STANDARD_GRAVITY: f64 = 9.806_65;
/// molar mass of dry air, kg/mol (ISA)
pub const AIR_MOLAR_MASS: f64 = 0.028_964_4;
/// universal gas constant, J/(mol K) (ISA value)
pub const UNIVERSAL_GAS_CONSTANT: f64 = 8.314_459_8;

// buck (1996) saturation vapour pressure coefficients, result in kPa.
// over water for T >= 0 C, over ice below.
const BUCK_WATER: [f64; 4] = [0.611_21, 18.678, 234.5, 257.14];
const BUCK_ICE: [f64; 4] = [0.611_15, 23.036, 333.7, 279.82];
const PA_PER_KPA: f64 = 1000.0;

/// everything outside the drone that the flight core needs
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Environment {
    pub realism: Realism,
    /// room air temperature, C
    pub air_temperature_c: f64,
    /// station (absolute) air pressure, Pa
    pub pressure_pa: f64,
    /// relative humidity, 0..1
    pub relative_humidity: f64,
    /// battery temperature, C. None = the profile's reference temperature
    pub battery_temperature_c: Option<f64>,
    /// state of charge at the start of the run, 0..1
    pub battery_start_charge: f64,
}

impl Environment {
    /// Ideal mode in standard air (15 C, 101.325 kPa, dry), full battery
    pub fn ideal() -> Environment {
        Environment {
            realism: Realism::Ideal,
            ..Environment::standard()
        }
    }

    /// Realistic mode in the same standard air
    pub fn standard() -> Environment {
        Environment {
            realism: Realism::Realistic,
            air_temperature_c: STANDARD_TEMPERATURE_C,
            pressure_pa: STANDARD_PRESSURE,
            relative_humidity: 0.0,
            battery_temperature_c: None,
            battery_start_charge: 1.0,
        }
    }

    /// same room, but the pressure set from a venue elevation (ISA pressure)
    pub fn at_elevation(self, elevation_m: f64) -> Environment {
        Environment {
            pressure_pa: pressure_at_elevation(elevation_m),
            ..self
        }
    }

    /// the standard atmosphere at an elevation: ISA pressure and temperature,
    /// dry, Realistic mode. this is what "x% thinner at y m" usually means
    pub fn isa(elevation_m: f64) -> Environment {
        Environment {
            air_temperature_c: STANDARD_TEMPERATURE_C - ISA_LAPSE_RATE * elevation_m,
            ..Environment::standard().at_elevation(elevation_m)
        }
    }

    /// air density for these conditions, kg/m3 (ignores the realism switch)
    pub fn air_density(&self) -> f64 {
        air_density(
            self.air_temperature_c,
            self.pressure_pa,
            self.relative_humidity,
        )
    }

    /// the density the flight model uses: standard air in Ideal mode
    pub fn effective_air_density(&self) -> f64 {
        match self.realism {
            Realism::Ideal => standard_air_density(),
            Realism::Realistic => self.air_density(),
        }
    }

    /// battery temperature in this run, given the profile's reference value.
    /// Ideal mode always uses the reference (no temperature effect)
    pub fn battery_temperature(&self, reference_c: f64) -> f64 {
        match self.realism {
            Realism::Ideal => reference_c,
            Realism::Realistic => self.battery_temperature_c.unwrap_or(reference_c),
        }
    }
}

/// standard air density, 15 C, 101.325 kPa, dry (about 1.225 kg/m3). thrust and
/// drag scale with rho / this
pub fn standard_air_density() -> f64 {
    air_density(STANDARD_TEMPERATURE_C, STANDARD_PRESSURE, 0.0)
}

/// moist air density from temperature (C), pressure (Pa) and RH (0..1)
pub fn air_density(temperature_c: f64, pressure_pa: f64, relative_humidity: f64) -> f64 {
    let t = temperature_c + KELVIN_OFFSET;
    let e = relative_humidity.clamp(0.0, 1.0) * saturation_vapour_pressure(temperature_c);
    (pressure_pa - e) / (R_DRY * t) + e / (R_VAPOUR * t)
}

/// saturation vapour pressure, Pa (Buck equation)
pub fn saturation_vapour_pressure(temperature_c: f64) -> f64 {
    let [a, b, c, d] = if temperature_c >= 0.0 {
        BUCK_WATER
    } else {
        BUCK_ICE
    };
    let t = temperature_c;
    a * ((b - t / c) * (t / (d + t))).exp() * PA_PER_KPA
}

/// ISA pressure at an elevation, Pa
pub fn pressure_at_elevation(elevation_m: f64) -> f64 {
    let t0 = STANDARD_TEMPERATURE_C + KELVIN_OFFSET;
    let exponent = STANDARD_GRAVITY * AIR_MOLAR_MASS / (UNIVERSAL_GAS_CONSTANT * ISA_LAPSE_RATE);
    STANDARD_PRESSURE * (1.0 - ISA_LAPSE_RATE * elevation_m / t0).powf(exponent)
}

/// pressure `height_m` above a spot where it is `base_pa`, in air at
/// `temperature_c` (isothermal over the few metres a drone climbs), Pa
pub fn pressure_at_height(base_pa: f64, temperature_c: f64, height_m: f64) -> f64 {
    let t = temperature_c + KELVIN_OFFSET;
    base_pa * (-STANDARD_GRAVITY * AIR_MOLAR_MASS * height_m / (UNIVERSAL_GAS_CONSTANT * t)).exp()
}

/// the ISA elevation that has this pressure, m (what a barometer altimeter shows)
pub fn pressure_altitude(pressure_pa: f64) -> f64 {
    let t0 = STANDARD_TEMPERATURE_C + KELVIN_OFFSET;
    let exponent = UNIVERSAL_GAS_CONSTANT * ISA_LAPSE_RATE / (STANDARD_GRAVITY * AIR_MOLAR_MASS);
    t0 / ISA_LAPSE_RATE * (1.0 - (pressure_pa / STANDARD_PRESSURE).powf(exponent))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn standard_air_is_1_225() {
        let rho = air_density(15.0, 101_325.0, 0.0);
        assert!((rho - 1.225).abs() < 0.001, "rho {rho}");
        assert!((Environment::ideal().air_density() - 1.225).abs() < 0.001);
    }

    #[test]
    fn humid_air_is_about_one_percent_lighter_at_25c() {
        let dry = air_density(25.0, 101_325.0, 0.0);
        let wet = air_density(25.0, 101_325.0, 1.0);
        let change = (dry - wet) / dry * 100.0;
        assert!((1.0..=1.5).contains(&change), "change {change}%");
    }

    #[test]
    fn buck_matches_reference_tables() {
        // 2.3389 kPa at 20 C and 0.6112 kPa at 0 C (wmo tables)
        let e20 = saturation_vapour_pressure(20.0);
        assert!((e20 - 2338.9).abs() / 2338.9 < 0.005, "e20 {e20}");
        let e0 = saturation_vapour_pressure(0.0);
        assert!((e0 - 611.2).abs() < 1.0, "e0 {e0}");
        // over ice below zero: about 259.9 Pa at -10 C
        let e_ice = saturation_vapour_pressure(-10.0);
        assert!((e_ice - 259.9).abs() / 259.9 < 0.01, "e_ice {e_ice}");
    }

    #[test]
    fn pressure_falls_about_12_pa_per_metre_near_sea_level() {
        let p = pressure_at_height(STANDARD_PRESSURE, STANDARD_TEMPERATURE_C, 1.0);
        let drop = STANDARD_PRESSURE - p;
        assert!((drop - 12.0).abs() < 0.1, "drop {drop} Pa");
        assert_eq!(
            pressure_at_height(STANDARD_PRESSURE, STANDARD_TEMPERATURE_C, 0.0),
            STANDARD_PRESSURE
        );
    }

    #[test]
    fn pressure_altitude_inverts_the_standard_atmosphere() {
        for h in [0.0, 120.0, 1000.0, 1600.0] {
            let back = pressure_altitude(pressure_at_elevation(h));
            assert!((back - h).abs() < 1e-6, "{h} -> {back}");
        }
    }

    #[test]
    fn elevation_1600m_is_about_15_percent_thinner() {
        let sea = Environment::isa(0.0).air_density();
        let high = Environment::isa(1600.0).air_density();
        let thinner = (sea - high) / sea * 100.0;
        assert!((13.0..=17.0).contains(&thinner), "thinner {thinner}%");
    }

    #[test]
    fn elevation_sets_pressure_only() {
        assert_eq!(pressure_at_elevation(0.0), STANDARD_PRESSURE);
        let env = Environment::standard().at_elevation(1000.0);
        assert!(
            (env.pressure_pa - 89_875.0).abs() < 10.0,
            "p {}",
            env.pressure_pa
        );
        assert_eq!(env.air_temperature_c, STANDARD_TEMPERATURE_C);
    }

    #[test]
    fn ideal_mode_ignores_the_weather() {
        let mut env = Environment::ideal();
        env.air_temperature_c = 40.0;
        env.relative_humidity = 0.9;
        env.pressure_pa = 85_000.0;
        assert_eq!(env.effective_air_density(), standard_air_density());
        env.realism = Realism::Realistic;
        assert!(env.effective_air_density() < 1.0);
    }

    #[test]
    fn battery_temperature_defaults_to_reference() {
        let mut env = Environment::standard();
        assert_eq!(env.battery_temperature(25.0), 25.0);
        env.battery_temperature_c = Some(5.0);
        assert_eq!(env.battery_temperature(25.0), 5.0);
        env.realism = Realism::Ideal;
        assert_eq!(env.battery_temperature(25.0), 25.0);
    }
}
