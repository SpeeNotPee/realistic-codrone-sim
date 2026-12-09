//! assets/ui/audio.toml: the synth's parameters, every one assumed.

use crate::ui::data::{Param, read_asset};
use serde::Deserialize;

pub const BUNDLED: &str = include_str!("../../../../assets/ui/audio.toml");
pub const MAX_HARMONICS: usize = 8;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct File {
    output: Output,
    propeller: Propeller,
    spatial: Spatial,
    buzzer: Buzzer,
    vibration: Vibration,
    low_battery: LowBattery,
    impact: Impact,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Output {
    sample_rate: Param<u32>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Propeller {
    blades: Param<u32>,
    harmonics: Param<Vec<f32>>,
    shaft_tone: Param<f32>,
    noise: Param<f32>,
    noise_cutoff: Param<f32>,
    reference_speed: Param<f32>,
    loudness_exponent: Param<f32>,
    silent_below: Param<f32>,
    gain: Param<f32>,
    smoothing: Param<f32>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Spatial {
    reference_distance: Param<f32>,
    pan_width: Param<f32>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Buzzer {
    gain: Param<f32>,
    a4: Param<f32>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Vibration {
    frequency: Param<f32>,
    gain: Param<f32>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct LowBattery {
    threshold: Param<f32>,
    frequency: Param<f32>,
    beep: Param<f32>,
    count: Param<u32>,
    repeat: Param<f32>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Impact {
    min_speed: Param<f32>,
    full_speed: Param<f32>,
    gain: Param<f32>,
    decay: Param<f32>,
    thump_frequency: Param<f32>,
}

/// the values the synth uses, plain and Copy (nothing allocates on the
/// audio thread)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AudioParams {
    pub sample_rate: u32,
    pub blades: f32,
    pub harmonics: [f32; MAX_HARMONICS],
    pub harmonic_count: usize,
    pub shaft_tone: f32,
    pub noise: f32,
    pub noise_cutoff: f32,
    pub reference_speed: f32,
    pub loudness_exponent: f32,
    pub silent_below: f32,
    pub prop_gain: f32,
    pub smoothing: f32,
    pub reference_distance: f32,
    pub pan_width: f32,
    pub buzzer_gain: f32,
    pub a4: f32,
    pub vibration_frequency: f32,
    pub vibration_gain: f32,
    pub low_battery_threshold: f32,
    pub low_battery_frequency: f32,
    pub low_battery_beep: f32,
    pub low_battery_count: u32,
    pub low_battery_repeat: f32,
    pub impact_min_speed: f32,
    pub impact_full_speed: f32,
    pub impact_gain: f32,
    pub impact_decay: f32,
    pub impact_thump: f32,
}

fn positive(what: &str, p: &Param<f32>, unit: &str) -> Result<f32, String> {
    p.check(what, unit)?;
    if !(p.value.is_finite() && p.value > 0.0) {
        return Err(format!("{what}: must be > 0, got {}", p.value));
    }
    Ok(p.value)
}

fn level(what: &str, p: &Param<f32>) -> Result<f32, String> {
    p.check(what, "1")?;
    if !(p.value.is_finite() && (0.0..=1.0).contains(&p.value)) {
        return Err(format!("{what}: must be in 0..1, got {}", p.value));
    }
    Ok(p.value)
}

impl AudioParams {
    pub fn parse(text: &str) -> Result<AudioParams, String> {
        let f: File = toml::from_str(text).map_err(|e| e.to_string())?;
        let pr = &f.propeller;
        f.output.sample_rate.check("output.sample_rate", "Hz")?;
        pr.blades.check("propeller.blades", "1")?;
        pr.harmonics.check("propeller.harmonics", "1")?;
        if pr.blades.value == 0 {
            return Err("propeller.blades: must be at least 1".into());
        }
        let hs = &pr.harmonics.value;
        if hs.is_empty() || hs.len() > MAX_HARMONICS || hs.iter().any(|h| !(0.0..=1.0).contains(h))
        {
            return Err(format!(
                "propeller.harmonics: 1 to {MAX_HARMONICS} levels in 0..1"
            ));
        }
        let mut harmonics = [0.0; MAX_HARMONICS];
        harmonics[..hs.len()].copy_from_slice(hs);
        f.low_battery.count.check("low_battery.count", "1")?;
        let sample_rate = f.output.sample_rate.value;
        if !(8000..=192_000).contains(&sample_rate) {
            return Err(format!(
                "output.sample_rate: {sample_rate} Hz is not a usable rate"
            ));
        }
        let p = AudioParams {
            sample_rate,
            blades: pr.blades.value as f32,
            harmonics,
            harmonic_count: hs.len(),
            shaft_tone: level("propeller.shaft_tone", &pr.shaft_tone)?,
            noise: level("propeller.noise", &pr.noise)?,
            noise_cutoff: positive("propeller.noise_cutoff", &pr.noise_cutoff, "Hz")?,
            reference_speed: positive("propeller.reference_speed", &pr.reference_speed, "rad/s")?,
            loudness_exponent: positive("propeller.loudness_exponent", &pr.loudness_exponent, "1")?,
            silent_below: positive("propeller.silent_below", &pr.silent_below, "rad/s")?,
            prop_gain: level("propeller.gain", &pr.gain)?,
            smoothing: positive("propeller.smoothing", &pr.smoothing, "s")?,
            reference_distance: positive(
                "spatial.reference_distance",
                &f.spatial.reference_distance,
                "m",
            )?,
            pan_width: level("spatial.pan_width", &f.spatial.pan_width)?,
            buzzer_gain: level("buzzer.gain", &f.buzzer.gain)?,
            a4: positive("buzzer.a4", &f.buzzer.a4, "Hz")?,
            vibration_frequency: positive("vibration.frequency", &f.vibration.frequency, "Hz")?,
            vibration_gain: level("vibration.gain", &f.vibration.gain)?,
            low_battery_threshold: positive(
                "low_battery.threshold",
                &f.low_battery.threshold,
                "%",
            )?,
            low_battery_frequency: positive(
                "low_battery.frequency",
                &f.low_battery.frequency,
                "Hz",
            )?,
            low_battery_beep: positive("low_battery.beep", &f.low_battery.beep, "s")?,
            low_battery_count: f.low_battery.count.value,
            low_battery_repeat: positive("low_battery.repeat", &f.low_battery.repeat, "s")?,
            impact_min_speed: positive("impact.min_speed", &f.impact.min_speed, "m/s")?,
            impact_full_speed: positive("impact.full_speed", &f.impact.full_speed, "m/s")?,
            impact_gain: level("impact.gain", &f.impact.gain)?,
            impact_decay: positive("impact.decay", &f.impact.decay, "s")?,
            impact_thump: positive("impact.thump_frequency", &f.impact.thump_frequency, "Hz")?,
        };
        if p.impact_full_speed <= p.impact_min_speed {
            return Err("impact.full_speed must be above impact.min_speed".into());
        }
        if p.silent_below >= p.reference_speed {
            return Err("propeller.silent_below must be below propeller.reference_speed".into());
        }
        Ok(p)
    }

    /// assets/ui/audio.toml, or the bundled copy. a broken file is reported
    /// and the bundled copy used
    pub fn load() -> (AudioParams, Option<String>) {
        let (text, origin) = read_asset("ui/audio.toml", BUNDLED);
        match AudioParams::parse(&text) {
            Ok(p) => (p, None),
            Err(e) => (
                AudioParams::parse(BUNDLED).expect("bundled audio.toml is valid"),
                Some(format!("{origin}: {e}")),
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_bundled_file_parses_and_matches_the_one_on_disk() {
        let p = AudioParams::parse(BUNDLED).unwrap();
        assert_eq!(p.blades, 2.0);
        assert_eq!(p.harmonic_count, 4);
        let dir = crate::ui::data::assets_dir().unwrap();
        assert_eq!(
            std::fs::read_to_string(dir.join("ui/audio.toml")).unwrap(),
            BUNDLED
        );
    }

    #[test]
    fn every_value_is_assumed_with_a_note() {
        let v: toml::Table = toml::from_str(BUNDLED).unwrap();
        let mut n = 0;
        for (_, section) in v {
            for (name, param) in section.as_table().unwrap() {
                let t = param.as_table().unwrap();
                assert_eq!(t["source"].as_str(), Some("assumed"), "{name}");
                assert!(!t["note"].as_str().unwrap().is_empty(), "{name}");
                n += 1;
            }
        }
        assert!(n > 20);
    }

    #[test]
    fn bad_values_are_rejected() {
        let bad = BUNDLED.replace("value = 0.3\n", "value = 3.0\n");
        assert!(
            AudioParams::parse(&bad)
                .unwrap_err()
                .contains("propeller.gain")
        );
        let bad = BUNDLED.replace("unit = \"rad/s\"", "unit = \"rpm\"");
        assert!(AudioParams::parse(&bad).unwrap_err().contains("unit"));
    }
}
