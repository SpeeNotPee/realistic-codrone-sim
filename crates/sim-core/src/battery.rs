//! the 1S lipo battery: open circuit voltage vs charge, an ohmic resistance
//! (instant sag) plus one rc branch (slow sag that builds up in flight and
//! recovers at rest), temperature hooks, and the % the drone reports.
//!
//! ```text
//!   ocv(soc) --[R0]--+--[R1 || C1]-- terminal (V)      tau1 = R1 C1
//! ```
//!
//! the reported % is the ocv curve read backwards at the LOADED terminal
//! voltage, which is why it drops hard in flight and climbs back at rest
//! (hardware-notes.md). that mapping is assumed until we log real voltages.

use crate::environment::{Environment, Realism};
use crate::profile::BatteryParams;

/// cold makes the resistance rise; warm can lower it, but not below this share
const MIN_RESISTANCE_FACTOR: f64 = 0.5;
/// cold can't take away more than this share of the capacity
const MIN_CAPACITY_FACTOR: f64 = 0.1;
const PERCENT: f64 = 100.0;

/// battery state, advanced once per physics step
#[derive(Clone, Debug, PartialEq)]
pub struct Battery {
    curve: Vec<f64>,
    /// coulomb, after the temperature factor
    capacity: f64,
    r0: f64,
    r1: f64,
    tau1: f64,
    /// false in Ideal mode: terminal voltage = ocv
    sag: bool,
    soc: f64,
    /// voltage across the rc branch
    v1: f64,
    voltage: f64,
    current: f64,
    depleted: bool,
}

impl Battery {
    pub fn new(p: &BatteryParams, env: &Environment) -> Battery {
        let t = env.battery_temperature(p.reference_temperature);
        let r = resistance_factor(p, t);
        let soc = env.battery_start_charge.clamp(0.0, 1.0);
        let voltage = ocv_at(&p.ocv_curve, soc);
        Battery {
            curve: p.ocv_curve.clone(),
            capacity: p.capacity * capacity_factor(p, t),
            r0: p.internal_resistance * r,
            r1: p.polarization_resistance * r,
            tau1: p.polarization_time,
            sag: env.realism == Realism::Realistic,
            soc,
            v1: 0.0,
            voltage,
            current: 0.0,
            depleted: soc <= 0.0,
        }
    }

    /// state of charge, 0..1
    pub fn soc(&self) -> f64 {
        self.soc
    }

    /// terminal voltage under the last load, V
    pub fn voltage(&self) -> f64 {
        self.voltage
    }

    /// current drawn in the last step, A
    pub fn current(&self) -> f64 {
        self.current
    }

    /// open circuit voltage at the present charge
    pub fn ocv(&self) -> f64 {
        ocv_at(&self.curve, self.soc)
    }

    /// what the drone reports, 0..100 (from the loaded voltage)
    pub fn percent(&self) -> f64 {
        soc_at(&self.curve, self.voltage) * PERCENT
    }

    /// true once the charge has run out (the voltage collapses to 0)
    pub fn depleted(&self) -> bool {
        self.depleted
    }

    /// a new environment mid run (realism toggle, temperature): the charge
    /// and the slow sag already built up are kept, the temperature factors
    /// and the sag switch follow the new environment
    pub fn set_environment(&mut self, p: &BatteryParams, env: &Environment) {
        let t = env.battery_temperature(p.reference_temperature);
        let r = resistance_factor(p, t);
        self.capacity = p.capacity * capacity_factor(p, t);
        self.r0 = p.internal_resistance * r;
        self.r1 = p.polarization_resistance * r;
        self.sag = env.realism == Realism::Realistic;
        if !self.sag {
            self.v1 = 0.0;
        }
    }

    /// put the battery at `soc` (0..1), at rest (no sag left)
    pub fn set_charge(&mut self, soc: f64) {
        self.soc = if soc.is_finite() {
            soc.clamp(0.0, 1.0)
        } else {
            1.0
        };
        self.v1 = 0.0;
        self.current = 0.0;
        self.depleted = self.soc <= 0.0;
        self.voltage = if self.depleted { 0.0 } else { self.ocv() };
    }

    /// draw `power` watts for `dt` seconds
    pub fn step(&mut self, power: f64, dt: f64) {
        if self.depleted {
            self.voltage = 0.0;
            self.current = 0.0;
            return;
        }
        self.voltage = self.loaded_voltage(power.max(0.0));
        self.current = power.max(0.0) / self.voltage;
        self.soc -= self.current * dt / self.capacity;
        if self.sag {
            // exact step of dv1/dt = (I R1 - v1) / tau1 for a constant current
            let k = 1.0 - (-dt / self.tau1).exp();
            self.v1 += (self.current * self.r1 - self.v1) * k;
        }
        if self.soc <= 0.0 {
            self.soc = 0.0;
            self.depleted = true;
        }
        // report the voltage at the end of the step, under the same load
        self.voltage = if self.depleted {
            0.0
        } else {
            self.loaded_voltage(power.max(0.0))
        };
    }

    /// terminal voltage while delivering `power`: solves V = E - R0 P / V
    fn loaded_voltage(&self, power: f64) -> f64 {
        let e = self.ocv() - self.v1;
        if !self.sag {
            return e;
        }
        let disc = e * e - 4.0 * self.r0 * power;
        // past the max power point the cell can't keep up; stay at the peak
        (e + disc.max(0.0).sqrt()) * 0.5
    }
}

/// open circuit voltage from an evenly spaced curve, soc clamped to 0..1
pub fn ocv_at(curve: &[f64], soc: f64) -> f64 {
    let segments = (curve.len() - 1) as f64;
    let x = soc.clamp(0.0, 1.0) * segments;
    let i = (x.floor() as usize).min(curve.len() - 2);
    let f = x - i as f64;
    curve[i] + (curve[i + 1] - curve[i]) * f
}

/// inverse of `ocv_at`: the charge that voltage would mean at rest
pub fn soc_at(curve: &[f64], voltage: f64) -> f64 {
    let segments = (curve.len() - 1) as f64;
    if voltage <= curve[0] {
        return 0.0;
    }
    for (i, w) in curve.windows(2).enumerate() {
        if voltage <= w[1] {
            return (i as f64 + (voltage - w[0]) / (w[1] - w[0])) / segments;
        }
    }
    1.0
}

/// capacity multiplier at a battery temperature (only cold reduces it)
pub fn capacity_factor(p: &BatteryParams, temperature_c: f64) -> f64 {
    let below = (p.reference_temperature - temperature_c).max(0.0);
    (1.0 - p.capacity_temp_coeff * below).max(MIN_CAPACITY_FACTOR)
}

/// resistance multiplier at a battery temperature
pub fn resistance_factor(p: &BatteryParams, temperature_c: f64) -> f64 {
    let below = p.reference_temperature - temperature_c;
    (1.0 + p.resistance_temp_coeff * below).max(MIN_RESISTANCE_FACTOR)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::profile::Profile;

    // about the hover power once the motor efficiency is tuned for a 7-8 min
    // hover (530 mAh over 7.5 min at about 3.6 V)
    const HOVER_POWER: f64 = 15.0;
    const DT: f64 = 0.001;

    fn params() -> BatteryParams {
        Profile::cde_default().battery
    }

    fn battery_at(soc: f64, env: Environment) -> Battery {
        Battery::new(
            &params(),
            &Environment {
                battery_start_charge: soc,
                ..env
            },
        )
    }

    fn run(b: &mut Battery, power: f64, seconds: f64) {
        for _ in 0..(seconds / DT).round() as usize {
            b.step(power, DT);
        }
    }

    #[test]
    fn ocv_curve_is_monotonic_and_invertible() {
        let curve = params().ocv_curve;
        let mut last = f64::MIN;
        for i in 0..=1000 {
            let soc = i as f64 / 1000.0;
            let v = ocv_at(&curve, soc);
            assert!(v > last, "ocv not rising at {soc}");
            last = v;
            assert!((soc_at(&curve, v) - soc).abs() < 1e-9);
        }
        assert_eq!(ocv_at(&curve, -0.5), curve[0]);
        assert_eq!(soc_at(&curve, 5.0), 1.0);
        assert_eq!(soc_at(&curve, 2.0), 0.0);
    }

    #[test]
    fn discharge_curve_is_monotonic() {
        let mut b = battery_at(1.0, Environment::standard());
        let (mut last_v, mut last_soc) = (f64::MAX, f64::MAX);
        for _ in 0..400 {
            run(&mut b, HOVER_POWER, 1.0);
            assert!(
                b.voltage() <= last_v + 1e-12,
                "voltage rose under a steady load"
            );
            assert!(b.soc() < last_soc);
            last_v = b.voltage();
            last_soc = b.soc();
        }
        assert!(b.voltage() < 3.8 && b.soc() < 0.3);
    }

    #[test]
    fn loaded_voltage_sags_then_recovers() {
        let mut b = battery_at(0.8, Environment::standard());
        run(&mut b, 0.0, 0.01);
        let rest = b.voltage();
        b.step(HOVER_POWER, DT);
        let instant = b.voltage();
        run(&mut b, HOVER_POWER, 20.0);
        let late = b.voltage();
        b.step(0.0, DT);
        let unloaded = b.voltage();
        run(&mut b, 0.0, 30.0);
        let rested = b.voltage();
        // instant ohmic sag of about I*R0, then the slow part keeps pulling it down
        let i = b.current().max(HOVER_POWER / instant);
        assert!(rest - instant > 0.8 * i * params().internal_resistance);
        assert!(late < instant - 0.05, "no slow sag: {instant} -> {late}");
        // load off: jumps back up, then keeps recovering, but not to the old rest value
        assert!(unloaded > late + 0.05);
        assert!(
            rested > unloaded + 0.03,
            "no slow recovery: {unloaded} -> {rested}"
        );
        assert!(rested < rest);
    }

    #[test]
    fn reported_percent_follows_the_measured_drops() {
        // hardware-notes.md: 81% -> 69% in flight -> 65% right after a 12 s flight
        let mut b = battery_at(0.81, Environment::standard());
        run(&mut b, 0.0, 0.1);
        assert!((b.percent() - 81.0).abs() < 0.5);
        run(&mut b, HOVER_POWER, 1.0);
        let in_flight = b.percent();
        assert!((62.0..=74.0).contains(&in_flight), "in flight {in_flight}");
        run(&mut b, HOVER_POWER, 11.0);
        assert!(b.percent() < in_flight);
        run(&mut b, 0.0, 0.5);
        let after = b.percent();
        assert!((60.0..=70.0).contains(&after), "after landing {after}");
        // 100% -> 88% after about 11 s in the air, recovering to 90% at rest
        let mut b = battery_at(1.0, Environment::standard());
        run(&mut b, HOVER_POWER, 11.0);
        run(&mut b, 0.0, 0.5);
        let landed = b.percent();
        assert!((83.0..=93.0).contains(&landed), "landed {landed}");
        run(&mut b, 0.0, 5.0);
        assert!(b.percent() > landed + 1.0);
    }

    #[test]
    fn ideal_mode_has_no_sag() {
        let mut b = battery_at(0.8, Environment::ideal());
        run(&mut b, HOVER_POWER, 5.0);
        assert_eq!(b.voltage(), b.ocv());
        assert!(b.soc() < 0.8, "it still drains");
    }

    #[test]
    fn cold_battery_has_less_capacity_and_more_sag() {
        let p = params();
        assert_eq!(capacity_factor(&p, p.reference_temperature), 1.0);
        assert_eq!(resistance_factor(&p, p.reference_temperature), 1.0);
        assert_eq!(capacity_factor(&p, 40.0), 1.0);
        assert!(capacity_factor(&p, -10.0) < 0.9);
        assert!(resistance_factor(&p, -10.0) > 1.5);
        let cold_env = Environment {
            battery_temperature_c: Some(-10.0),
            ..Environment::standard()
        };
        let mut warm = battery_at(0.8, Environment::standard());
        let mut cold = battery_at(0.8, cold_env);
        run(&mut warm, HOVER_POWER, 10.0);
        run(&mut cold, HOVER_POWER, 10.0);
        assert!(cold.voltage() < warm.voltage());
        assert!(cold.soc() < warm.soc());
    }

    #[test]
    fn runs_flat_and_collapses() {
        let mut b = battery_at(0.01, Environment::standard());
        run(&mut b, HOVER_POWER, 10.0);
        assert!(b.depleted());
        assert_eq!(b.voltage(), 0.0);
        assert_eq!(b.current(), 0.0);
        assert_eq!(b.soc(), 0.0);
    }
}
