//! Randomize (spec, Realism modes): at the start of every run, draw each
//! factor that has a `range` in the preset uniformly from it. the draws come
//! from the run seed and the run number, one generator per value (keyed by
//! its name), so a run is reproducible and adding a range to one factor
//! doesn't change what the others draw. every draw is logged.

use super::limits::limits;
use super::presets::{Preset, Range};
use sim_core::rng::Rng;

/// one drawn value, for the log and the panel
#[derive(Debug, Clone, PartialEq)]
pub struct Draw {
    pub key: String,
    pub text: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Randomized {
    /// the preset with every ranged value replaced by its draw
    pub preset: Preset,
    pub draws: Vec<Draw>,
}

/// fnv-1a, so a value's name picks its own stream
fn name_hash(key: &str) -> u64 {
    const OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
    const PRIME: u64 = 0x0100_0000_01b3;
    key.bytes()
        .fold(OFFSET, |h, b| (h ^ u64::from(b)).wrapping_mul(PRIME))
}

/// the generator seed of one value in one run
pub fn value_seed(run_seed: u64, run: u64, key: &str) -> u64 {
    // odd multipliers (golden ratio, splitmix) keep the three inputs apart;
    // Rng::new runs splitmix64 over the result
    const RUN_MUL: u64 = 0x9E37_79B9_7F4A_7C15;
    const KEY_MUL: u64 = 0xBF58_476D_1CE4_E5B9;
    run_seed ^ run.wrapping_add(1).wrapping_mul(RUN_MUL) ^ name_hash(key).wrapping_mul(KEY_MUL)
}

fn uniform(rng: &mut Rng, lo: f64, hi: f64) -> f64 {
    lo + (hi - lo) * rng.next_f64()
}

fn number_text(v: &[f64], unit: &str) -> String {
    let n: Vec<String> = v.iter().map(|x| format!("{x:.3}")).collect();
    let n = if n.len() == 1 {
        n[0].clone()
    } else {
        format!("[{}]", n.join(", "))
    };
    if unit.is_empty() || unit == "1" {
        n
    } else {
        format!("{n} {unit}")
    }
}

/// draw every ranged value of `preset` for run number `run`
pub fn randomize(preset: &Preset, run_seed: u64, run: u64) -> Randomized {
    let mut out = preset.clone();
    let mut draws = Vec::new();
    for e in out.numbers(limits()) {
        let Some(Range::Numbers([lo, hi])) = e.slot.range().cloned() else {
            continue;
        };
        let mut rng = Rng::new(value_seed(run_seed, run, &e.key));
        let v: Vec<f64> = e
            .slot
            .get()
            .iter()
            .map(|_| uniform(&mut rng, lo, hi))
            .collect();
        e.slot.set(&v);
        draws.push(Draw {
            text: number_text(&v, e.slot.unit()),
            key: e.key,
        });
    }
    if let Some(d) = &mut out.drafts {
        for (i, vent) in d.vents.iter_mut().enumerate() {
            if let Some([lo, hi]) = vent.speed_range {
                let key = format!("drafts.vents[{i}].speed");
                let mut rng = Rng::new(value_seed(run_seed, run, &key));
                vent.speed = uniform(&mut rng, lo, hi);
                draws.push(Draw {
                    text: number_text(&[vent.speed], "m/s"),
                    key,
                });
            }
        }
    }
    if let Some(f) = &mut out.floor
        && let Some(Range::Choices(choices)) = &f.surface.range
        && !choices.is_empty()
    {
        let key = "floor.surface";
        let mut rng = Rng::new(value_seed(run_seed, run, key));
        let i = ((rng.next_f64() * choices.len() as f64) as usize).min(choices.len() - 1);
        f.surface.value = choices[i].clone();
        draws.push(Draw {
            key: key.into(),
            text: f.surface.value.clone(),
        });
    }
    Randomized { preset: out, draws }
}

/// the log line for a run
pub fn log_line(name: &str, run_seed: u64, run: u64, draws: &[Draw]) -> String {
    let list: Vec<String> = draws
        .iter()
        .map(|d| format!("{} {}", d.key, d.text))
        .collect();
    format!(
        "randomize {name:?} run {run} seed {run_seed}: {}",
        if list.is_empty() {
            "nothing to draw (no ranges)".to_string()
        } else {
            list.join(", ")
        }
    )
}

#[cfg(test)]
mod tests {
    use super::super::form::PhysicsForm;
    use super::super::presets::{bundled, surface_from_name};
    use super::*;

    fn gym() -> Preset {
        bundled().remove(2)
    }

    #[test]
    fn the_same_seed_and_run_draw_the_same_values() {
        let a = randomize(&gym(), 7, 3);
        let b = randomize(&gym(), 7, 3);
        assert_eq!(a, b);
        assert_ne!(a.preset, gym());
        assert_ne!(randomize(&gym(), 7, 4).preset, a.preset, "next run");
        assert_ne!(randomize(&gym(), 8, 3).preset, a.preset, "other seed");
    }

    #[test]
    fn every_draw_stays_in_its_range_and_unranged_values_stay() {
        let base = worst();
        for run in 0..50 {
            let r = randomize(&base, 1, run);
            r.preset
                .validate()
                .unwrap_or_else(|e| panic!("run {run}: {e}"));
            let p = &r.preset;
            let t = p.air_temperature.as_ref().unwrap().value;
            assert!((28.0..=38.0).contains(&t), "{t}");
            let fan = &p.drafts.as_ref().unwrap().vents[0];
            assert!((3.0..=6.0).contains(&fan.speed));
            assert_eq!(
                fan.position,
                base.drafts.as_ref().unwrap().vents[0].position
            );
            let surface = &p.floor.as_ref().unwrap().surface.value;
            assert!(["glossy_tile", "dark_carpet", "plain_concrete"].contains(&surface.as_str()));
            // no range: unchanged
            assert_eq!(
                p.lighting.as_ref().unwrap().sun_patches,
                base.lighting.as_ref().unwrap().sun_patches
            );
        }
        let gym = randomize(&gym(), 1, 0).preset;
        assert_eq!(gym.elevation.as_ref().unwrap().value, 0.0);
    }

    fn worst() -> Preset {
        bundled().remove(3)
    }

    fn worn() -> Preset {
        bundled().remove(4)
    }

    #[test]
    fn worn_drone_draws_stay_in_range() {
        let base = worn();
        for run in 0..50 {
            let r = randomize(&base, 7, run);
            // health 2 + condition 10
            assert_eq!(r.draws.len(), 12, "{:?}", r.draws);
            let motors = r
                .preset
                .condition
                .as_ref()
                .unwrap()
                .motor_thrust
                .as_ref()
                .unwrap()
                .value;
            assert!(
                motors.iter().all(|m| (90.0..=100.0).contains(m)),
                "{motors:?}"
            );
        }
    }

    #[test]
    fn draws_cover_the_range_and_every_choice() {
        let base = worst();
        let mut surfaces = std::collections::BTreeSet::new();
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        for run in 0..200 {
            let p = randomize(&base, 5, run).preset;
            surfaces.insert(p.floor.unwrap().surface.value);
            let t = p.air_temperature.unwrap().value;
            lo = lo.min(t);
            hi = hi.max(t);
        }
        assert_eq!(surfaces.len(), 3, "{surfaces:?}");
        assert!(lo < 29.0 && hi > 37.0, "{lo}..{hi}");
    }

    #[test]
    fn one_ranges_draw_does_not_depend_on_the_others() {
        let mut base = gym();
        let a = randomize(&base, 11, 2).preset;
        base.relative_humidity.as_mut().unwrap().range = None;
        let b = randomize(&base, 11, 2).preset;
        assert_eq!(a.air_temperature, b.air_temperature);
        assert_eq!(a.drafts, b.drafts);
        assert_ne!(a.relative_humidity, b.relative_humidity);
    }

    #[test]
    fn a_preset_without_ranges_is_unchanged_and_logs_nothing() {
        let ideal = bundled().remove(0);
        let r = randomize(&ideal, 1, 9);
        assert_eq!(r.preset, ideal);
        assert!(r.draws.is_empty());
    }

    #[test]
    fn the_log_lists_every_draw_with_the_seed_and_run() {
        let r = randomize(&worst(), 42, 3);
        // air 4 + drafts 4 + 2 vents + light 1 + floor 1 + radio 5 (health and condition
        // moved to the Worn drone preset)
        assert_eq!(r.draws.len(), 17, "{:?}", r.draws);
        let line = log_line("Worst-case venue", 42, 3, &r.draws);
        assert!(line.contains("run 3") && line.contains("seed 42"), "{line}");
        assert!(
            line.contains("air_temperature") && line.contains("floor.surface"),
            "{line}"
        );
        assert!(line.contains("drafts.vents[1].speed"), "{line}");
        let surface = surface_from_name(&r.preset.floor.as_ref().unwrap().surface.value).unwrap();
        // and the form takes the draws
        let env = PhysicsForm::from_preset(&r.preset).to_environment();
        assert_eq!(env.floor.surface, surface);
    }

    #[test]
    fn value_seeds_differ_by_key_run_and_seed() {
        let s = value_seed(1, 1, "drafts.wind_speed");
        assert_ne!(s, value_seed(1, 2, "drafts.wind_speed"));
        assert_ne!(s, value_seed(2, 1, "drafts.wind_speed"));
        assert_ne!(s, value_seed(1, 1, "drafts.gust_strength"));
        assert_eq!(s, value_seed(1, 1, "drafts.wind_speed"));
    }
}
