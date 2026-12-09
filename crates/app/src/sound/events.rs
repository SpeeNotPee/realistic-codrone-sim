//! turns sim events into synth commands, on the main thread (pure):
//! - buzzer and vibrator packets (the emulator's SoundEvent) into tones, with
//!   the "Reserve" modes queued after the sound that is playing
//! - the low battery warning (assumed behaviour, hardware check 10)
//! - an impact when the drone hits the floor faster than a landing

use super::params::AudioParams;
use super::synth::{Tone, Voice, note_hz};
use device_emulator::device::SoundEvent;
use std::collections::VecDeque;

/// buzzer `time` value that means "until stopped" (docs/protocol.md)
const UNTIL_STOPPED_MS: u32 = 65_535;
/// BuzzerScale specials (docs/protocol.md)
const NOTE_MUTE: u32 = 0xEE;
const NOTE_FIN: u32 = 0xFF;
/// past this queue length new reserved notes are dropped (a runaway script)
const MAX_QUEUE: usize = 256;
const MS: f64 = 1000.0;

#[derive(Debug, Clone, Default)]
struct VoiceState {
    /// None = idle; f64::INFINITY = until stopped
    busy_until: Option<f64>,
    queue: VecDeque<Tone>,
}

/// three voices driven by packets: drone buzzer, controller buzzer, vibration
#[derive(Debug, Clone, Default)]
pub struct ToneScheduler {
    voices: [VoiceState; 3],
}

fn slot(v: Voice) -> usize {
    match v {
        Voice::DroneBuzzer => 0,
        Voice::ControllerBuzzer => 1,
        _ => 2,
    }
}

const SLOT_VOICES: [Voice; 3] = [
    Voice::DroneBuzzer,
    Voice::ControllerBuzzer,
    Voice::Vibration,
];

fn length(t: &Tone) -> f64 {
    t.total.map_or(f64::INFINITY, f64::from)
}

enum Action {
    Now(Tone),
    Queue(Tone),
    Stop,
}

impl ToneScheduler {
    /// what one packet does. returns the tones to start right away
    pub fn handle(&mut self, now: f64, ev: &SoundEvent, p: &AudioParams) -> Vec<(Voice, Tone)> {
        let Some((voice, action)) = interpret(ev, p) else {
            return Vec::new();
        };
        let s = &mut self.voices[slot(voice)];
        match action {
            Action::Stop => {
                s.queue.clear();
                s.busy_until = None;
                vec![(voice, Tone::SILENT)]
            }
            Action::Now(tone) => {
                s.queue.clear();
                s.busy_until = Some(now + length(&tone));
                vec![(voice, tone)]
            }
            Action::Queue(tone) => {
                if s.busy_until.is_some_and(|t| t > now) {
                    if s.queue.len() < MAX_QUEUE {
                        s.queue.push_back(tone);
                    }
                    Vec::new()
                } else {
                    s.busy_until = Some(now + length(&tone));
                    vec![(voice, tone)]
                }
            }
        }
    }

    /// queued tones whose turn has come
    pub fn update(&mut self, now: f64) -> Vec<(Voice, Tone)> {
        let mut out = Vec::new();
        for (i, s) in self.voices.iter_mut().enumerate() {
            while let Some(end) = s.busy_until {
                if end > now {
                    break;
                }
                match s.queue.pop_front() {
                    Some(tone) => {
                        // start where the last one ended, so sequences keep time
                        s.busy_until = Some(end + length(&tone));
                        out.push((SLOT_VOICES[i], tone));
                    }
                    None => s.busy_until = None,
                }
            }
        }
        out
    }
}

fn seconds(ms: u32) -> Option<f32> {
    (ms != UNTIL_STOPPED_MS).then(|| (f64::from(ms) / MS) as f32)
}

fn interpret(ev: &SoundEvent, p: &AudioParams) -> Option<(Voice, Action)> {
    let v = |i: usize| ev.values.get(i).copied().unwrap_or(0);
    match ev.kind {
        "buzzer" => {
            let voice = if ev.device == "drone" {
                Voice::DroneBuzzer
            } else {
                Voice::ControllerBuzzer
            };
            let total = seconds(v(1));
            let tone = |frequency: f32| Tone {
                frequency,
                on: total.unwrap_or(f32::INFINITY),
                off: 0.0,
                total,
                gain: p.buzzer_gain,
            };
            let note = |n: u32| match n {
                NOTE_FIN => None,
                NOTE_MUTE => Some(tone(0.0)),
                n => Some(tone(note_hz(n, p.a4))),
            };
            let action = match ev.mode.as_str() {
                "Stop" => Action::Stop,
                "Mute" => Action::Now(tone(0.0)),
                "MuteReserve" => Action::Queue(tone(0.0)),
                "Hz" => Action::Now(tone(v(0) as f32)),
                "HzReserve" => Action::Queue(tone(v(0) as f32)),
                "Scale" => note(v(0)).map_or(Action::Stop, Action::Now),
                "ScaleReserve" => note(v(0)).map_or(Action::Stop, Action::Queue),
                _ => return None,
            };
            Some((voice, action))
        }
        "vibrator" => {
            let ms = |x: u32| (f64::from(x) / MS) as f32;
            let tone = Tone {
                frequency: p.vibration_frequency,
                on: ms(v(0)),
                off: ms(v(1)),
                total: Some(ms(v(2))),
                gain: p.vibration_gain,
            };
            let action = match ev.mode.as_str() {
                "Stop" => Action::Stop,
                "Instantally" => Action::Now(tone),
                "Continually" => Action::Queue(tone),
                _ => return None,
            };
            Some((Voice::Vibration, action))
        }
        _ => None,
    }
}

/// the low battery warning: a few beeps, repeated while the reported
/// battery stays under the threshold. assumed (hardware check 10)
#[derive(Debug, Clone, Default)]
pub struct LowBattery {
    last: Option<f64>,
}

impl LowBattery {
    pub fn update(&mut self, now: f64, percent: f64, p: &AudioParams) -> Option<Tone> {
        if percent >= f64::from(p.low_battery_threshold) {
            self.last = None;
            return None;
        }
        if self
            .last
            .is_some_and(|t| now - t < f64::from(p.low_battery_repeat))
        {
            return None;
        }
        self.last = Some(now);
        let n = p.low_battery_count.max(1) as f32;
        Some(Tone {
            frequency: p.low_battery_frequency,
            on: p.low_battery_beep,
            off: p.low_battery_beep,
            total: Some((2.0 * n - 1.0) * p.low_battery_beep),
            gain: p.buzzer_gain,
        })
    }
}

/// a knock when the drone touches the floor faster than a landing
#[derive(Debug, Clone, Default)]
pub struct ImpactDetector {
    prev: Option<(bool, f64)>,
}

impl ImpactDetector {
    /// `vz`: vertical speed (m/s, up positive). returns a strength 0..1
    pub fn update(&mut self, on_ground: bool, vz: f64, p: &AudioParams) -> Option<f32> {
        let prev = self.prev.replace((on_ground, vz));
        let (was_on_ground, prev_vz) = prev?;
        if was_on_ground || !on_ground {
            return None;
        }
        // the last airborne frame's speed: the contact already slowed this one
        let speed = (-prev_vz).max(-vz) as f32;
        (speed >= p.impact_min_speed).then(|| (speed / p.impact_full_speed).min(1.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p() -> AudioParams {
        AudioParams::parse(super::super::params::BUNDLED).unwrap()
    }

    fn ev(device: &'static str, kind: &'static str, mode: &str, values: &[u32]) -> SoundEvent {
        SoundEvent {
            t: 0.0,
            device,
            kind,
            mode: mode.into(),
            values: values.to_vec(),
        }
    }

    #[test]
    fn an_hz_buzzer_plays_at_once_for_its_time() {
        let mut s = ToneScheduler::default();
        let out = s.handle(1.0, &ev("controller", "buzzer", "Hz", &[1000, 250]), &p());
        assert_eq!(out.len(), 1);
        let (voice, tone) = out[0];
        assert_eq!(voice, Voice::ControllerBuzzer);
        assert_eq!(tone.frequency, 1000.0);
        assert_eq!(tone.total, Some(0.25));
        assert!(s.update(1.2).is_empty());
    }

    #[test]
    fn drone_buzzer_notes_use_the_scale() {
        let mut s = ToneScheduler::default();
        let out = s.handle(0.0, &ev("drone", "buzzer", "Scale", &[45, 100]), &p());
        assert_eq!(out[0].0, Voice::DroneBuzzer);
        assert!((out[0].1.frequency - 440.0).abs() < 1e-3);
    }

    #[test]
    fn reserved_notes_queue_and_keep_time() {
        let mut s = ToneScheduler::default();
        let pr = p();
        assert_eq!(
            s.handle(0.0, &ev("controller", "buzzer", "Hz", &[500, 100]), &pr)
                .len(),
            1
        );
        assert!(
            s.handle(
                0.01,
                &ev("controller", "buzzer", "HzReserve", &[600, 100]),
                &pr
            )
            .is_empty()
        );
        assert!(
            s.handle(
                0.02,
                &ev("controller", "buzzer", "ScaleReserve", &[57, 100]),
                &pr
            )
            .is_empty()
        );
        assert!(s.update(0.05).is_empty());
        let next = s.update(0.105);
        assert_eq!(next.len(), 1);
        assert_eq!(next[0].1.frequency, 600.0);
        // a late frame still starts the third note on the 0.2 s grid
        let third = s.update(0.21);
        assert_eq!(third.len(), 1);
        assert!((third[0].1.frequency - 880.0).abs() < 0.01);
        assert!(s.update(0.5).is_empty());
    }

    #[test]
    fn a_reserved_note_on_an_idle_voice_starts_now() {
        let mut s = ToneScheduler::default();
        let out = s.handle(
            0.0,
            &ev("controller", "buzzer", "HzReserve", &[700, 50]),
            &p(),
        );
        assert_eq!(out.len(), 1);
    }

    #[test]
    fn stop_clears_the_queue_and_silences() {
        let mut s = ToneScheduler::default();
        let pr = p();
        s.handle(0.0, &ev("controller", "buzzer", "Hz", &[500, 65535]), &pr);
        s.handle(
            0.0,
            &ev("controller", "buzzer", "HzReserve", &[600, 100]),
            &pr,
        );
        assert!(s.update(100.0).is_empty(), "until stopped");
        let out = s.handle(1.0, &ev("controller", "buzzer", "Stop", &[0, 0]), &pr);
        assert_eq!(out, vec![(Voice::ControllerBuzzer, Tone::SILENT)]);
        assert!(s.update(200.0).is_empty());
    }

    #[test]
    fn until_stopped_has_no_total() {
        let mut s = ToneScheduler::default();
        let out = s.handle(0.0, &ev("drone", "buzzer", "Hz", &[440, 65535]), &p());
        assert_eq!(out[0].1.total, None);
    }

    #[test]
    fn vibration_keeps_its_pattern() {
        let mut s = ToneScheduler::default();
        let pr = p();
        let out = s.handle(
            0.0,
            &ev("controller", "vibrator", "Instantally", &[100, 50, 600]),
            &pr,
        );
        let (voice, t) = out[0];
        assert_eq!(voice, Voice::Vibration);
        assert_eq!((t.on, t.off, t.total), (0.1, 0.05, Some(0.6)));
        assert_eq!(t.frequency, pr.vibration_frequency);
    }

    #[test]
    fn unknown_modes_and_kinds_do_nothing() {
        let mut s = ToneScheduler::default();
        assert!(
            s.handle(0.0, &ev("drone", "buzzer", "0x09", &[1, 1]), &p())
                .is_empty()
        );
        assert!(
            s.handle(0.0, &ev("drone", "horn", "Hz", &[1, 1]), &p())
                .is_empty()
        );
    }

    #[test]
    fn low_battery_beeps_repeat_under_the_threshold_only() {
        let pr = p();
        let mut lb = LowBattery::default();
        assert!(lb.update(0.0, 50.0, &pr).is_none());
        let tone = lb.update(1.0, 10.0, &pr).expect("beeps at once");
        let n = pr.low_battery_count as f32;
        assert_eq!(tone.total, Some((2.0 * n - 1.0) * pr.low_battery_beep));
        assert!(lb.update(2.0, 10.0, &pr).is_none(), "not every frame");
        let repeat = f64::from(pr.low_battery_repeat);
        assert!(lb.update(1.0 + repeat, 10.0, &pr).is_some());
        assert!(
            lb.update(1.5 + repeat, 90.0, &pr).is_none(),
            "charged again"
        );
        assert!(
            lb.update(1.6 + repeat, 10.0, &pr).is_some(),
            "and low again"
        );
    }

    #[test]
    fn a_hard_touchdown_knocks_and_a_landing_does_not() {
        let pr = p();
        let mut d = ImpactDetector::default();
        assert_eq!(d.update(false, -4.0, &pr), None, "first frame only primes");
        let s = d.update(true, -0.5, &pr).expect("knock");
        assert!((s - 4.0 / pr.impact_full_speed).abs() < 1e-6);
        assert_eq!(d.update(true, 0.0, &pr), None, "resting");
        d.update(false, -0.3, &pr);
        assert_eq!(d.update(true, 0.0, &pr), None, "gentle landing");
        d.update(false, -9.0, &pr);
        assert_eq!(d.update(true, 0.0, &pr), Some(1.0), "capped");
    }
}
