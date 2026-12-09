//! the sample generator, pure so it can be tested without an audio device.
//! runs on the audio thread: no allocation, no locks. inputs are copied in
//! once per block by the caller.
//!
//! - propellers: per motor a rotor phase; the blade pass frequency is
//!   rev/s * blades, with its harmonics, a small once per rev tone and low
//!   passed noise. level ~ (speed / reference)^exponent, zero when stopped
//! - tone voices (buzzers, vibration, low battery): square waves with an
//!   on / off / total pattern
//! - impact: a decaying knock (noise + low sine)

use super::params::AudioParams;
use std::f32::consts::{PI, TAU};

/// a tone pattern: `on` s sounding, `off` s quiet, repeated for `total` s.
/// total = None plays until replaced. frequency 0 is a rest
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tone {
    pub frequency: f32,
    pub on: f32,
    pub off: f32,
    pub total: Option<f32>,
    pub gain: f32,
}

impl Tone {
    pub const SILENT: Tone = Tone {
        frequency: 0.0,
        on: 0.0,
        off: 0.0,
        total: Some(0.0),
        gain: 0.0,
    };

    /// a plain beep of `seconds`
    #[cfg(test)]
    pub fn beep(frequency: f32, seconds: f32, gain: f32) -> Tone {
        Tone {
            frequency,
            on: seconds,
            off: 0.0,
            total: Some(seconds),
            gain,
        }
    }
}

/// which tone voice
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Voice {
    /// at the drone
    DroneBuzzer = 0,
    /// at the pilot
    ControllerBuzzer = 1,
    Vibration = 2,
    LowBattery = 3,
}

pub const VOICES: usize = 4;

/// what the synth reads each block
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Inputs {
    /// rad/s, FR RR RL FL
    pub motor_speeds: [f32; 4],
    /// left/right gain for sounds at the drone (distance and pan)
    pub drone_pan: [f32; 2],
    /// volume for the props (master, mute and the props slider applied)
    pub prop_volume: f32,
    /// volume for buzzers, beeps and impacts
    pub fx_volume: f32,
}

impl Default for Inputs {
    fn default() -> Inputs {
        Inputs {
            motor_speeds: [0.0; 4],
            drone_pan: [1.0, 1.0],
            prop_volume: 1.0,
            fx_volume: 1.0,
        }
    }
}

/// xorshift32 white noise in -1..1
#[derive(Debug, Clone, Copy)]
struct Noise(u32);

impl Noise {
    fn next(&mut self) -> f32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        (x as f32 / u32::MAX as f32) * 2.0 - 1.0
    }
}

#[derive(Debug, Clone, Copy)]
struct ToneVoice {
    tone: Tone,
    /// seconds since the tone started
    t: f32,
    phase: f32,
}

impl ToneVoice {
    const IDLE: ToneVoice = ToneVoice {
        tone: Tone::SILENT,
        t: 0.0,
        phase: 0.0,
    };

    fn sample(&mut self, dt: f32) -> f32 {
        let tone = self.tone;
        if tone.total.is_some_and(|total| self.t >= total) || tone.frequency <= 0.0 {
            self.t += dt;
            return 0.0;
        }
        let period = tone.on + tone.off;
        let in_period = if period > 0.0 { self.t % period } else { 0.0 };
        self.t += dt;
        self.phase = (self.phase + tone.frequency * dt).fract();
        if in_period >= tone.on {
            return 0.0;
        }
        let square = if self.phase < 0.5 { 1.0 } else { -1.0 };
        square * tone.gain
    }
}

/// the whole synth state
#[derive(Debug, Clone)]
pub struct Synth {
    p: AudioParams,
    dt: f32,
    /// smoothing factor per sample
    alpha: f32,
    noise_alpha: f32,
    /// smoothed rotor speeds, rad/s
    speeds: [f32; 4],
    /// smoothed per motor level
    levels: [f32; 4],
    /// rotor revolutions, 0..1
    phases: [f32; 4],
    noise: Noise,
    noise_lp: f32,
    pan: [f32; 2],
    tones: [ToneVoice; VOICES],
    impact_level: f32,
    impact_phase: f32,
    impact_decay: f32,
    /// sum of the harmonic levels plus shaft tone, to normalise
    tonal_norm: f32,
}

impl Synth {
    pub fn new(p: AudioParams) -> Synth {
        let dt = 1.0 / p.sample_rate as f32;
        let tonal_norm = p.harmonics[..p.harmonic_count].iter().sum::<f32>() + p.shaft_tone;
        Synth {
            p,
            dt,
            alpha: 1.0 - (-dt / p.smoothing).exp(),
            noise_alpha: 1.0 - (-TAU * p.noise_cutoff * dt).exp(),
            speeds: [0.0; 4],
            levels: [0.0; 4],
            // same start phase: four props at one speed add up instead of
            // cancelling (quarter turn offsets would cancel the 2 blade tone)
            phases: [0.0; 4],
            noise: Noise(0x9E37_79B9),
            noise_lp: 0.0,
            pan: [1.0, 1.0],
            tones: [ToneVoice::IDLE; VOICES],
            impact_level: 0.0,
            impact_phase: 0.0,
            impact_decay: (-dt / p.impact_decay).exp(),
            tonal_norm: tonal_norm.max(1e-6),
        }
    }

    #[cfg(test)]
    pub fn params(&self) -> &AudioParams {
        &self.p
    }

    /// level of one motor at a rotor speed (before volume and distance)
    pub fn motor_level(p: &AudioParams, speed: f32) -> f32 {
        let above = (speed.abs() - p.silent_below).max(0.0);
        if above <= 0.0 {
            return 0.0;
        }
        (above / p.reference_speed).powf(p.loudness_exponent)
    }

    /// blade pass frequency for a rotor speed, Hz (what `frame` produces)
    #[cfg(test)]
    pub fn blade_pass_hz(p: &AudioParams, speed: f32) -> f32 {
        speed.abs() / TAU * p.blades
    }

    /// start (or replace) a tone on a voice
    pub fn play(&mut self, voice: Voice, tone: Tone) {
        self.tones[voice as usize] = ToneVoice {
            tone,
            t: 0.0,
            phase: 0.0,
        };
    }

    /// a knock, strength 0..1
    pub fn impact(&mut self, strength: f32) {
        self.impact_level = self.impact_level.max(strength.clamp(0.0, 1.0));
        self.impact_phase = 0.0;
    }

    /// one stereo frame
    pub fn frame(&mut self, inp: &Inputs) -> [f32; 2] {
        let p = self.p;
        let dt = self.dt;
        let mut tonal = 0.0;
        let mut loud = 0.0;
        for m in 0..4 {
            self.speeds[m] += (inp.motor_speeds[m].abs() - self.speeds[m]) * self.alpha;
            let target = Synth::motor_level(&p, inp.motor_speeds[m]);
            self.levels[m] += (target - self.levels[m]) * self.alpha;
            let rev_per_s = self.speeds[m] / TAU;
            self.phases[m] = (self.phases[m] + rev_per_s * dt).fract();
            let level = self.levels[m];
            if level <= 1e-6 {
                continue;
            }
            let ph = self.phases[m] * TAU;
            let mut s = p.shaft_tone * ph.sin();
            // sin(k x) by the chebyshev recurrence: two trig calls per motor
            // instead of one per harmonic
            let x = ph * p.blades;
            let (s1, c1) = x.sin_cos();
            let (mut prev, mut cur) = (0.0f32, s1);
            for h in &p.harmonics[..p.harmonic_count] {
                s += h * cur;
                let next = 2.0 * c1 * cur - prev;
                prev = cur;
                cur = next;
            }
            tonal += s / self.tonal_norm * level;
            loud += level;
        }
        let white = self.noise.next();
        self.noise_lp += (white - self.noise_lp) * self.noise_alpha;
        // a one pole low pass loses level; roughly undo it so noise reads as set
        let noise = self.noise_lp * (2.0 / self.noise_alpha).sqrt().min(8.0);
        let props = (tonal + p.noise * noise * loud) * 0.25 * p.prop_gain * inp.prop_volume;

        // smooth the pan so moving sources don't click
        for c in 0..2 {
            self.pan[c] += (inp.drone_pan[c] - self.pan[c]) * self.alpha;
        }

        let at_drone_tone = self.tones[Voice::DroneBuzzer as usize].sample(dt);
        let mut at_pilot = 0.0;
        for v in [Voice::ControllerBuzzer, Voice::Vibration, Voice::LowBattery] {
            at_pilot += self.tones[v as usize].sample(dt);
        }
        let mut knock = 0.0;
        if self.impact_level > 1e-4 {
            self.impact_phase = (self.impact_phase + p.impact_thump * dt).fract();
            knock = self.impact_level
                * p.impact_gain
                * (0.6 * (self.impact_phase * TAU).sin() + 0.4 * self.noise.next());
            self.impact_level *= self.impact_decay;
        }
        let at_drone = props + (at_drone_tone + knock) * inp.fx_volume;
        // centre sounds use the equal power centre gain
        let centre = at_pilot * inp.fx_volume * (PI / 4.0).cos();
        [
            soft_clip(at_drone * self.pan[0] + centre),
            soft_clip(at_drone * self.pan[1] + centre),
        ]
    }
}

/// keeps sums of many sounds inside -1..1 without hard clipping
fn soft_clip(x: f32) -> f32 {
    x.tanh()
}

/// a Scale mode note index (0 = C1) as Hz, equal temperament from A4.
/// A4 is note 45 (C1 + 3 octaves + 9 semitones)
pub fn note_hz(note: u32, a4: f32) -> f32 {
    const A4_INDEX: f32 = 45.0;
    a4 * 2f32.powf((note as f32 - A4_INDEX) / 12.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params() -> AudioParams {
        AudioParams::parse(super::super::params::BUNDLED).unwrap()
    }

    fn render(s: &mut Synth, inp: &Inputs, seconds: f32) -> Vec<[f32; 2]> {
        let n = (seconds * s.params().sample_rate as f32) as usize;
        (0..n).map(|_| s.frame(inp)).collect()
    }

    fn mono(frames: &[[f32; 2]]) -> Vec<f32> {
        frames.iter().map(|f| 0.5 * (f[0] + f[1])).collect()
    }

    /// magnitude of one frequency (goertzel)
    fn magnitude(x: &[f32], f: f32, rate: f32) -> f32 {
        let w = TAU * f / rate;
        let c = 2.0 * w.cos();
        let (mut s1, mut s2) = (0.0f32, 0.0f32);
        for &v in x {
            let s0 = v + c * s1 - s2;
            s2 = s1;
            s1 = s0;
        }
        (s1 * s1 + s2 * s2 - c * s1 * s2).sqrt() / x.len() as f32
    }

    fn dominant(x: &[f32], rate: f32, lo: f32, hi: f32, step: f32) -> f32 {
        let mut best = (lo, 0.0);
        let mut f = lo;
        while f <= hi {
            let m = magnitude(x, f, rate);
            if m > best.1 {
                best = (f, m);
            }
            f += step;
        }
        best.0
    }

    fn rms(x: &[f32]) -> f32 {
        (x.iter().map(|v| v * v).sum::<f32>() / x.len() as f32).sqrt()
    }

    #[test]
    fn stopped_motors_are_silent() {
        let mut s = Synth::new(params());
        let out = render(&mut s, &Inputs::default(), 0.2);
        assert!(out.iter().all(|f| f[0] == 0.0 && f[1] == 0.0));
    }

    #[test]
    fn the_dominant_frequency_is_the_blade_pass_frequency() {
        let p = params();
        let rate = p.sample_rate as f32;
        for speed in [1500.0f32, 2600.0, 3600.0] {
            let mut s = Synth::new(p);
            let inp = Inputs {
                motor_speeds: [speed; 4],
                ..Inputs::default()
            };
            render(&mut s, &inp, 0.1); // settle the smoothing
            let x = mono(&render(&mut s, &inp, 0.25));
            let bpf = Synth::blade_pass_hz(&p, speed);
            assert!((bpf - speed / TAU * 2.0).abs() < 1e-3);
            let found = dominant(&x, rate, 100.0, 3000.0, 4.0);
            assert!(
                (found - bpf).abs() <= 6.0,
                "speed {speed}: found {found} Hz, expected {bpf} Hz"
            );
        }
    }

    #[test]
    fn pitch_follows_a_throttle_change() {
        let p = params();
        let rate = p.sample_rate as f32;
        let mut s = Synth::new(p);
        let low = Inputs {
            motor_speeds: [2000.0; 4],
            ..Inputs::default()
        };
        let high = Inputs {
            motor_speeds: [3000.0; 4],
            ..Inputs::default()
        };
        render(&mut s, &low, 0.1);
        let a = mono(&render(&mut s, &low, 0.2));
        render(&mut s, &high, 0.1);
        let b = mono(&render(&mut s, &high, 0.2));
        let fa = dominant(&a, rate, 100.0, 3000.0, 4.0);
        let fb = dominant(&b, rate, 100.0, 3000.0, 4.0);
        assert!(fb > fa * 1.4, "{fa} -> {fb}");
        assert!(rms(&b) > rms(&a), "louder at higher speed");
    }

    #[test]
    fn loudness_rises_with_speed_and_volume_scales_it() {
        let p = params();
        assert_eq!(Synth::motor_level(&p, 0.0), 0.0);
        assert_eq!(Synth::motor_level(&p, p.silent_below), 0.0);
        let mut last = 0.0;
        for w in [500.0, 1500.0, 2600.0, 4000.0] {
            let l = Synth::motor_level(&p, w);
            assert!(l > last);
            last = l;
        }
        let at = |vol: f32| {
            let mut s = Synth::new(p);
            let inp = Inputs {
                motor_speeds: [2600.0; 4],
                prop_volume: vol,
                ..Inputs::default()
            };
            render(&mut s, &inp, 0.05);
            rms(&mono(&render(&mut s, &inp, 0.1)))
        };
        assert!(at(0.0) == 0.0);
        assert!(at(0.5) < at(1.0));
    }

    #[test]
    fn a_buzzer_tone_has_its_frequency_and_length() {
        let p = params();
        let rate = p.sample_rate as f32;
        let mut s = Synth::new(p);
        s.play(Voice::ControllerBuzzer, Tone::beep(1000.0, 0.1, 0.25));
        let x = mono(&render(&mut s, &Inputs::default(), 0.2));
        let n = (0.1 * rate) as usize;
        let crossings = x[..n]
            .windows(2)
            .filter(|w| (w[0] < 0.0) != (w[1] < 0.0))
            .count();
        // a 1 khz square wave crosses zero 2000 times a second
        assert!((crossings as i32 - 200).abs() <= 2, "{crossings}");
        assert!(x[n + 10..].iter().all(|&v| v == 0.0), "stops after 100 ms");
    }

    #[test]
    fn a_vibration_pattern_pulses() {
        let p = params();
        let rate = p.sample_rate as f32;
        let mut s = Synth::new(p);
        s.play(
            Voice::Vibration,
            Tone {
                frequency: 170.0,
                on: 0.1,
                off: 0.1,
                total: Some(0.4),
                gain: 0.2,
            },
        );
        let x = mono(&render(&mut s, &Inputs::default(), 0.5));
        let seg = |a: f32, b: f32| rms(&x[(a * rate) as usize..(b * rate) as usize]);
        assert!(seg(0.01, 0.09) > 0.05);
        assert_eq!(seg(0.11, 0.19), 0.0);
        assert!(seg(0.21, 0.29) > 0.05);
        assert_eq!(seg(0.41, 0.49), 0.0);
    }

    #[test]
    fn sounds_at_the_drone_follow_its_pan_and_pilot_sounds_stay_centred() {
        let p = params();
        let mut s = Synth::new(p);
        let right = Inputs {
            motor_speeds: [2600.0; 4],
            drone_pan: [0.2, 1.3],
            ..Inputs::default()
        };
        render(&mut s, &right, 0.1);
        let out = render(&mut s, &right, 0.1);
        let l: Vec<f32> = out.iter().map(|f| f[0]).collect();
        let r: Vec<f32> = out.iter().map(|f| f[1]).collect();
        assert!(rms(&r) > 3.0 * rms(&l));

        let mut s = Synth::new(p);
        render(&mut s, &right, 0.1);
        s.play(Voice::LowBattery, Tone::beep(2000.0, 1.0, 0.25));
        let quiet = Inputs {
            motor_speeds: [0.0; 4],
            ..right
        };
        render(&mut s, &quiet, 0.2); // props fade out
        let out = render(&mut s, &quiet, 0.1);
        let l: Vec<f32> = out.iter().map(|f| f[0]).collect();
        let r: Vec<f32> = out.iter().map(|f| f[1]).collect();
        assert!((rms(&l) - rms(&r)).abs() < 1e-3, "{} {}", rms(&l), rms(&r));
        assert!(rms(&l) > 0.05);
    }

    #[test]
    fn an_impact_decays_away() {
        let p = params();
        let rate = p.sample_rate as f32;
        let mut s = Synth::new(p);
        s.impact(1.0);
        let x = mono(&render(&mut s, &Inputs::default(), 0.6));
        let early = rms(&x[..(0.02 * rate) as usize]);
        let late = rms(&x[(0.5 * rate) as usize..]);
        assert!(early > 0.05 && late < early / 50.0, "{early} {late}");
    }

    #[test]
    fn output_never_leaves_minus_one_to_one() {
        let p = params();
        let mut s = Synth::new(p);
        s.play(Voice::DroneBuzzer, Tone::beep(500.0, 1.0, 1.0));
        s.play(Voice::ControllerBuzzer, Tone::beep(700.0, 1.0, 1.0));
        s.impact(1.0);
        let inp = Inputs {
            motor_speeds: [4000.0; 4],
            drone_pan: [1.4, 1.4],
            prop_volume: 1.0,
            fx_volume: 1.0,
        };
        assert!(
            render(&mut s, &inp, 0.2)
                .iter()
                .all(|f| f[0].abs() <= 1.0 && f[1].abs() <= 1.0)
        );
    }

    #[test]
    fn notes_are_equal_tempered_from_c1() {
        assert!((note_hz(45, 440.0) - 440.0).abs() < 1e-3, "A4");
        assert!((note_hz(0, 440.0) - 32.703).abs() < 0.01, "C1");
        assert!((note_hz(57, 440.0) - 880.0).abs() < 1e-2, "A5");
    }

    /// cost per stereo frame: cargo test --release -p app synth_cost -- --ignored --nocapture
    #[test]
    #[ignore]
    fn synth_cost() {
        let mut s = Synth::new(params());
        let inp = Inputs {
            motor_speeds: [2400.0, 2500.0, 2600.0, 2700.0],
            ..Inputs::default()
        };
        let n = 44_100 * 10;
        let t0 = std::time::Instant::now();
        let mut acc = 0.0;
        for _ in 0..n {
            acc += s.frame(&inp)[0];
        }
        let ns = t0.elapsed().as_nanos() as f64 / n as f64;
        println!(
            "{ns:.1} ns per frame, {:.2}% of one core at 44.1 khz ({acc})",
            ns * 44_100.0 / 1e7
        );
    }
}
