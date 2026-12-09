//! data/inputs.toml: the serial link timing, gamepad and keyboard settings.
//! every entry is {value, unit, source, note} like the drone profile; the
//! loader checks units and sources and refuses missing or unknown keys.

use crate::keyboard::KeyboardParams;
use serde::Deserialize;
use std::collections::{BTreeMap, BTreeSet};
use std::time::Duration;

/// the bundled settings
pub const DEFAULT_INPUTS_TOML: &str = include_str!("../data/inputs.toml");

const SOURCES: [&str; 5] = [
    "published",
    "measured",
    "estimated",
    "assumed",
    "calibrated",
];

/// the real controller's usb serial link
#[derive(Clone, Debug, PartialEq)]
pub struct SerialParams {
    pub vendor_id: u16,
    pub baud: u32,
    pub poll_interval: Duration,
    pub reply_timeout: Duration,
    pub read_timeout: Duration,
    pub rescan_interval: Duration,
    pub link_retry_interval: Duration,
    pub push_timeout: Duration,
    pub info_retry_interval: Duration,
    pub drone_probe_interval: Duration,
    pub button_stale: Duration,
    pub unplug_errors: u32,
    pub restore_repeats: u32,
    pub restore_gap: Duration,
    pub stats_window: Duration,
}

/// gamepads through gilrs
#[derive(Clone, Debug, PartialEq)]
pub struct GamepadParams {
    /// fraction of full travel that reads 0 (simulator addition)
    pub deadzone: f64,
    /// analog trigger travel that counts as pressed
    pub trigger_threshold: f64,
    pub event_timeout: Duration,
}

/// everything in data/inputs.toml
#[derive(Clone, Debug, PartialEq)]
pub struct InputParams {
    pub serial: SerialParams,
    pub gamepad: GamepadParams,
    pub keyboard: KeyboardParams,
}

impl Default for InputParams {
    fn default() -> InputParams {
        InputParams::bundled()
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawParam {
    value: f64,
    unit: String,
    source: String,
    #[allow(dead_code)]
    note: String,
}

struct Loader {
    params: BTreeMap<String, RawParam>,
    used: BTreeSet<String>,
}

impl Loader {
    fn num(&mut self, key: &str, unit: &str) -> Result<f64, String> {
        let p = self
            .params
            .get(key)
            .ok_or_else(|| format!("inputs: missing {key}"))?;
        if p.unit != unit {
            return Err(format!(
                "inputs: {key} is in '{}', expected '{unit}'",
                p.unit
            ));
        }
        if !p.value.is_finite() || p.value < 0.0 {
            return Err(format!("inputs: {key} must be a finite number >= 0"));
        }
        self.used.insert(key.into());
        Ok(p.value)
    }

    fn secs(&mut self, key: &str) -> Result<Duration, String> {
        let v = self.num(key, "s")?;
        if v == 0.0 {
            return Err(format!("inputs: {key} must be > 0"));
        }
        Ok(Duration::from_secs_f64(v))
    }

    fn count(&mut self, key: &str) -> Result<u32, String> {
        let v = self.num(key, "count")?;
        if v.fract() != 0.0 || v < 1.0 || v > f64::from(u32::MAX) {
            return Err(format!("inputs: {key} must be a whole number >= 1"));
        }
        Ok(v as u32)
    }

    fn fraction(&mut self, key: &str) -> Result<f64, String> {
        let v = self.num(key, "1")?;
        if v >= 1.0 {
            return Err(format!("inputs: {key} must be in 0..1"));
        }
        Ok(v)
    }

    fn finish(self) -> Result<(), String> {
        match self.params.keys().find(|k| !self.used.contains(*k)) {
            Some(k) => Err(format!("inputs: unknown parameter {k}")),
            None => Ok(()),
        }
    }
}

impl InputParams {
    /// the bundled data/inputs.toml (checked by a test, so this can't fail)
    pub fn bundled() -> InputParams {
        InputParams::from_toml(DEFAULT_INPUTS_TOML).unwrap_or_else(|e| panic!("{e}"))
    }

    pub fn from_toml(text: &str) -> Result<InputParams, String> {
        let table: toml::Table = toml::from_str(text).map_err(|e| format!("inputs: {e}"))?;
        let mut params = BTreeMap::new();
        for (section, body) in table {
            let toml::Value::Table(entries) = body else {
                return Err(format!("inputs: {section} should hold parameter tables"));
            };
            for (name, raw) in entries {
                let key = format!("{section}.{name}");
                let p: RawParam = raw.try_into().map_err(|e| format!("inputs: {key}: {e}"))?;
                if !SOURCES.contains(&p.source.as_str()) {
                    return Err(format!("inputs: {key} has unknown source '{}'", p.source));
                }
                params.insert(key, p);
            }
        }
        let mut l = Loader {
            params,
            used: BTreeSet::new(),
        };
        let vendor = l.num("serial.vendor_id", "usb vid")?;
        let baud = l.num("serial.baud", "baud")?;
        let serial = SerialParams {
            vendor_id: u16::try_from(vendor as u64).map_err(|_| "inputs: bad vendor id")?,
            baud: baud as u32,
            poll_interval: l.secs("serial.poll_interval")?,
            reply_timeout: l.secs("serial.reply_timeout")?,
            read_timeout: l.secs("serial.read_timeout")?,
            rescan_interval: l.secs("serial.rescan_interval")?,
            link_retry_interval: l.secs("serial.link_retry_interval")?,
            push_timeout: l.secs("serial.push_timeout")?,
            info_retry_interval: l.secs("serial.info_retry_interval")?,
            drone_probe_interval: l.secs("serial.drone_probe_interval")?,
            button_stale: l.secs("serial.button_stale")?,
            unplug_errors: l.count("serial.unplug_errors")?,
            restore_repeats: l.count("serial.restore_repeats")?,
            restore_gap: l.secs("serial.restore_gap")?,
            stats_window: l.secs("serial.stats_window")?,
        };
        let gamepad = GamepadParams {
            deadzone: l.fraction("gamepad.deadzone")?,
            trigger_threshold: l.fraction("gamepad.trigger_threshold")?,
            event_timeout: l.secs("gamepad.event_timeout")?,
        };
        let keyboard = KeyboardParams {
            ramp_rate: l.num("keyboard.ramp_rate", "stick/s")?,
            return_rate: l.num("keyboard.return_rate", "stick/s")?,
            max_deflection: l.num("keyboard.max_deflection", "stick")?.min(100.0),
        };
        l.finish()?;
        Ok(InputParams {
            serial,
            gamepad,
            keyboard,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_bundled_file_loads_with_the_measured_values() {
        let p = InputParams::from_toml(DEFAULT_INPUTS_TOML).unwrap();
        assert_eq!(p.serial.vendor_id, 0x0483);
        assert_eq!(p.serial.baud, 57600);
        assert_eq!(p.serial.poll_interval, Duration::from_millis(2));
        assert!(p.gamepad.deadzone > 0.0 && p.gamepad.deadzone < 0.5);
        assert!(p.keyboard.ramp_rate > 0.0);
    }

    #[test]
    fn unknown_missing_and_wrong_unit_keys_are_refused() {
        let extra = format!(
            "{DEFAULT_INPUTS_TOML}\n[keyboard.typo]\nvalue = 1\nunit = \"1\"\nsource = \"assumed\"\nnote = \"\"\n"
        );
        assert!(
            InputParams::from_toml(&extra)
                .unwrap_err()
                .contains("unknown")
        );
        let missing = DEFAULT_INPUTS_TOML.replace("[keyboard.ramp_rate]", "[keyboard.ramp_rat]");
        assert!(InputParams::from_toml(&missing).is_err());
        let unit = DEFAULT_INPUTS_TOML.replace("unit = \"stick/s\"", "unit = \"m/s\"");
        assert!(
            InputParams::from_toml(&unit)
                .unwrap_err()
                .contains("expected")
        );
        let source = DEFAULT_INPUTS_TOML.replacen("source = \"assumed\"", "source = \"guess\"", 1);
        assert!(
            InputParams::from_toml(&source)
                .unwrap_err()
                .contains("source")
        );
    }
}
