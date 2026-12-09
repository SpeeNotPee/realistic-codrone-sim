//! propeller sound synthesized from motor speed, buzzer and beeps.
//! owner: ui + audio (B2)
//!
//! one custom bevy_audio source (`SynthAudio`) plays for the whole run. its
//! decoder runs on the audio thread and reads everything it needs from
//! atomics in `SynthShared`, which the main thread writes once per frame:
//! rotor speeds from the latest snapshot, the drone's left/right gains
//! (distance and pan from the active camera), volumes, and tone/impact
//! commands through small seqlocked slots. nothing on the audio side
//! allocates, locks or waits. with no audio device bevy only logs a warning
//! and the decoder is never pulled. see docs/app-ui.md, "Audio".

#![warn(dead_code)]

mod events;
mod params;
mod spatial;
mod synth;

pub use params::AudioParams;

use crate::sim_link::SimLink;
use crate::ui::bridge;
use bevy::audio::{AddAudioSource, ChannelCount, SampleRate, Source};
use bevy::prelude::*;
use events::{ImpactDetector, LowBattery, ToneScheduler};
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering, fence};
use std::time::Duration;
use synth::{Inputs, Synth, Tone, VOICES, Voice};

pub struct SoundPlugin;

impl Plugin for SoundPlugin {
    fn build(&self, app: &mut App) {
        let (params, error) = AudioParams::load();
        if let Some(e) = error {
            warn!("[sound] {e}; using the bundled audio.toml");
        }
        app.add_audio_source::<SynthAudio>()
            .insert_resource(SoundState::new(params))
            .add_systems(Startup, start_synth)
            .add_systems(Update, feed_synth);
    }
}

/// audio section of the settings file
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct AudioSettings {
    /// master volume, 0..1
    pub volume: f32,
    pub muted: bool,
    /// propeller level, 0..1 (times the master)
    pub propellers: f32,
    /// buzzers, beeps and impacts, 0..1 (times the master)
    pub effects: f32,
    /// the low battery beeps (assumed behaviour, see audio.toml)
    pub low_battery_beep: bool,
}

impl Default for AudioSettings {
    fn default() -> AudioSettings {
        AudioSettings {
            volume: 0.8,
            muted: false,
            propellers: 1.0,
            effects: 1.0,
            low_battery_beep: true,
        }
    }
}

impl AudioSettings {
    /// (props, effects) after master and mute
    pub fn levels(&self) -> (f32, f32) {
        if self.muted {
            return (0.0, 0.0);
        }
        let m = self.volume.clamp(0.0, 1.0);
        (
            m * self.propellers.clamp(0.0, 1.0),
            m * self.effects.clamp(0.0, 1.0),
        )
    }
}

fn store(a: &AtomicU32, v: f32) {
    a.store(v.to_bits(), Ordering::Relaxed);
}

fn load(a: &AtomicU32) -> f32 {
    f32::from_bits(a.load(Ordering::Relaxed))
}

/// one tone command. seqlock: the writer makes `seq` odd while it writes
#[derive(Default)]
struct ToneSlot {
    seq: AtomicU32,
    frequency: AtomicU32,
    on: AtomicU32,
    off: AtomicU32,
    /// infinity = until replaced
    total: AtomicU32,
    gain: AtomicU32,
}

impl ToneSlot {
    fn write(&self, t: Tone) {
        self.seq.fetch_add(1, Ordering::AcqRel);
        store(&self.frequency, t.frequency);
        store(&self.on, t.on);
        store(&self.off, t.off);
        store(&self.total, t.total.unwrap_or(f32::INFINITY));
        store(&self.gain, t.gain);
        self.seq.fetch_add(1, Ordering::Release);
    }

    /// the tone if it changed since `seen` (and wasn't mid write)
    fn read_new(&self, seen: &mut u32) -> Option<Tone> {
        let s1 = self.seq.load(Ordering::Acquire);
        if s1 == *seen || s1 % 2 == 1 {
            return None;
        }
        let total = load(&self.total);
        let t = Tone {
            frequency: load(&self.frequency),
            on: load(&self.on),
            off: load(&self.off),
            total: total.is_finite().then_some(total),
            gain: load(&self.gain),
        };
        fence(Ordering::Acquire);
        if self.seq.load(Ordering::Relaxed) != s1 {
            return None;
        }
        *seen = s1;
        Some(t)
    }
}

/// what the main thread tells the audio thread
#[derive(Default)]
pub struct SynthShared {
    motor_speeds: [AtomicU32; 4],
    pan: [AtomicU32; 2],
    prop_volume: AtomicU32,
    fx_volume: AtomicU32,
    tones: [ToneSlot; VOICES],
    impact_seq: AtomicU32,
    impact_strength: AtomicU32,
}

impl SynthShared {
    fn inputs(&self) -> Inputs {
        Inputs {
            motor_speeds: [
                load(&self.motor_speeds[0]),
                load(&self.motor_speeds[1]),
                load(&self.motor_speeds[2]),
                load(&self.motor_speeds[3]),
            ],
            drone_pan: [load(&self.pan[0]), load(&self.pan[1])],
            prop_volume: load(&self.prop_volume),
            fx_volume: load(&self.fx_volume),
        }
    }

    fn set_inputs(&self, i: &Inputs) {
        for (a, v) in self.motor_speeds.iter().zip(i.motor_speeds) {
            store(a, v);
        }
        store(&self.pan[0], i.drone_pan[0]);
        store(&self.pan[1], i.drone_pan[1]);
        store(&self.prop_volume, i.prop_volume);
        store(&self.fx_volume, i.fx_volume);
    }

    fn play(&self, voice: Voice, tone: Tone) {
        self.tones[voice as usize].write(tone);
    }

    fn impact(&self, strength: f32) {
        store(&self.impact_strength, strength);
        self.impact_seq.fetch_add(1, Ordering::Release);
    }
}

/// the audio asset: a handle on the shared parameters
#[derive(Asset, TypePath)]
pub struct SynthAudio {
    shared: Arc<SynthShared>,
    params: AudioParams,
}

/// frames between two reads of the atomics (about 1.5 ms at 44.1 khz)
const BLOCK: u32 = 64;

pub struct SynthDecoder {
    synth: Synth,
    shared: Arc<SynthShared>,
    inputs: Inputs,
    seen: [u32; VOICES],
    impact_seen: u32,
    frame: u32,
    right: Option<f32>,
    sample_rate: SampleRate,
}

impl SynthDecoder {
    fn refresh(&mut self) {
        self.inputs = self.shared.inputs();
        for v in [
            Voice::DroneBuzzer,
            Voice::ControllerBuzzer,
            Voice::Vibration,
            Voice::LowBattery,
        ] {
            if let Some(t) = self.shared.tones[v as usize].read_new(&mut self.seen[v as usize]) {
                self.synth.play(v, t);
            }
        }
        let seq = self.shared.impact_seq.load(Ordering::Acquire);
        if seq != self.impact_seen {
            self.impact_seen = seq;
            self.synth.impact(load(&self.shared.impact_strength));
        }
    }
}

impl Iterator for SynthDecoder {
    type Item = f32;

    fn next(&mut self) -> Option<f32> {
        if let Some(r) = self.right.take() {
            return Some(r);
        }
        if self.frame.is_multiple_of(BLOCK) {
            self.refresh();
        }
        self.frame = self.frame.wrapping_add(1);
        let [l, r] = self.synth.frame(&self.inputs);
        self.right = Some(r);
        Some(l)
    }
}

impl Source for SynthDecoder {
    fn current_span_len(&self) -> Option<usize> {
        None
    }

    fn channels(&self) -> ChannelCount {
        ChannelCount::new(2).expect("2 channels")
    }

    fn sample_rate(&self) -> SampleRate {
        self.sample_rate
    }

    fn total_duration(&self) -> Option<Duration> {
        None
    }
}

impl Decodable for SynthAudio {
    type Decoder = SynthDecoder;

    fn decoder(&self) -> SynthDecoder {
        // tones written before playback started are old news
        let seen = std::array::from_fn(|i| self.shared.tones[i].seq.load(Ordering::Acquire));
        SynthDecoder {
            synth: Synth::new(self.params),
            shared: self.shared.clone(),
            inputs: self.shared.inputs(),
            seen,
            impact_seen: self.shared.impact_seq.load(Ordering::Acquire),
            frame: 0,
            right: None,
            sample_rate: SampleRate::new(self.params.sample_rate).expect("rate checked on load"),
        }
    }
}

#[derive(Resource)]
struct SoundState {
    params: AudioParams,
    shared: Arc<SynthShared>,
    scheduler: ToneScheduler,
    low_battery: LowBattery,
    impact: ImpactDetector,
    last_tick: Option<u64>,
}

impl SoundState {
    fn new(params: AudioParams) -> SoundState {
        let shared = Arc::new(SynthShared::default());
        shared.set_inputs(&Inputs {
            prop_volume: 0.0,
            fx_volume: 0.0,
            ..Inputs::default()
        });
        SoundState {
            params,
            shared,
            scheduler: ToneScheduler::default(),
            low_battery: LowBattery::default(),
            impact: ImpactDetector::default(),
            last_tick: None,
        }
    }
}

fn start_synth(
    mut commands: Commands,
    mut assets: ResMut<Assets<SynthAudio>>,
    state: Res<SoundState>,
) {
    let handle = assets.add(SynthAudio {
        shared: state.shared.clone(),
        params: state.params,
    });
    commands.spawn((
        AudioPlayer(handle),
        PlaybackSettings::ONCE,
        Name::new("synth"),
    ));
}

/// the camera the pilot looks through: the active 3d camera drawn first
fn listener(
    cameras: &Query<(&Camera, &GlobalTransform), With<Camera3d>>,
) -> Option<GlobalTransform> {
    cameras
        .iter()
        .filter(|(c, _)| c.is_active)
        .min_by_key(|(c, _)| c.order)
        .map(|(_, t)| *t)
}

fn feed_synth(
    mut state: ResMut<SoundState>,
    link: Res<SimLink>,
    settings: Res<crate::settings::Settings>,
    time: Res<Time<Real>>,
    cameras: Query<(&Camera, &GlobalTransform), With<Camera3d>>,
) {
    let state = &mut *state;
    let p = state.params;
    let now = time.elapsed_secs_f64();
    let audio = &settings.audio;
    let (prop_volume, fx_volume) = audio.levels();
    let paused = link.time_scale() <= 0.0;
    let mut inputs = Inputs {
        prop_volume: if paused { 0.0 } else { prop_volume },
        fx_volume,
        ..Inputs::default()
    };
    if let Some(snap) = &link.latest {
        inputs.motor_speeds = snap.motor_speeds.map(|w| w as f32);
        let source = crate::frames::position(snap.truth.position);
        if let Some(cam) = listener(&cameras) {
            inputs.drone_pan = spatial::gains(
                cam.translation(),
                cam.right().as_vec3(),
                source,
                p.reference_distance,
                p.pan_width,
            );
        }
        // only fresh physics ticks: a paused sim repeats the same snapshot
        if state.last_tick != Some(snap.tick) {
            state.last_tick = Some(snap.tick);
            if let Some(strength) = state
                .impact
                .update(snap.on_ground, snap.truth.velocity.z, &p)
            {
                state.shared.impact(strength);
            }
        }
        if audio.low_battery_beep
            && let Some(t) = state.low_battery.update(now, snap.battery.percent, &p)
        {
            state.shared.play(Voice::LowBattery, t);
        }
    }
    state.shared.set_inputs(&inputs);
    for ev in bridge::drain_sounds(&link) {
        for (voice, tone) in state.scheduler.handle(now, &ev, &p) {
            state.shared.play(voice, tone);
        }
    }
    for (voice, tone) in state.scheduler.update(now) {
        state.shared.play(voice, tone);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params() -> AudioParams {
        AudioParams::parse(params::BUNDLED).unwrap()
    }

    #[test]
    fn mute_and_volumes_combine() {
        let mut s = AudioSettings::default();
        let (p, f) = s.levels();
        assert!((p - 0.8).abs() < 1e-6 && (f - 0.8).abs() < 1e-6);
        s.propellers = 0.5;
        assert!((s.levels().0 - 0.4).abs() < 1e-6);
        s.muted = true;
        assert_eq!(s.levels(), (0.0, 0.0));
    }

    #[test]
    fn the_decoder_reads_the_atomics_and_plays_stereo() {
        let shared = Arc::new(SynthShared::default());
        let audio = SynthAudio {
            shared: shared.clone(),
            params: params(),
        };
        let mut d = audio.decoder();
        assert_eq!(d.channels().get(), 2);
        // silent before anything spins
        let quiet: Vec<f32> = (&mut d).take(2000).collect();
        assert!(quiet.iter().all(|&v| v == 0.0));
        shared.set_inputs(&Inputs {
            motor_speeds: [2600.0; 4],
            drone_pan: [0.1, 1.4],
            prop_volume: 1.0,
            fx_volume: 1.0,
        });
        let loud: Vec<f32> = (&mut d).take(44_100).collect();
        let (l, r): (Vec<f32>, Vec<f32>) = loud.chunks(2).map(|c| (c[0], c[1])).unzip();
        let rms = |x: &[f32]| (x.iter().map(|v| v * v).sum::<f32>() / x.len() as f32).sqrt();
        assert!(rms(&r) > 0.02, "{}", rms(&r));
        assert!(rms(&r) > 5.0 * rms(&l), "panned right");
    }

    #[test]
    fn tone_commands_reach_the_decoder_once() {
        let shared = Arc::new(SynthShared::default());
        shared.play(Voice::ControllerBuzzer, Tone::beep(1000.0, 5.0, 0.25));
        shared.set_inputs(&Inputs::default());
        let audio = SynthAudio {
            shared: shared.clone(),
            params: params(),
        };
        let mut d = audio.decoder();
        let before: Vec<f32> = (&mut d).take(1000).collect();
        assert!(
            before.iter().all(|&v| v == 0.0),
            "written before playback: ignored"
        );
        shared.play(Voice::ControllerBuzzer, Tone::beep(1000.0, 0.05, 0.25));
        let beep: Vec<f32> = (&mut d).take(2 * 44_100 / 10).collect();
        assert!(beep.iter().any(|&v| v != 0.0));
        assert!(
            beep[2 * 44_100 / 20 + 2 * BLOCK as usize + 10..]
                .iter()
                .all(|&v| v == 0.0)
        );
    }

    #[test]
    fn a_tone_slot_round_trips_and_reports_changes_once() {
        let slot = ToneSlot::default();
        let mut seen = 0;
        assert_eq!(slot.read_new(&mut seen), None);
        let t = Tone {
            frequency: 440.0,
            on: 0.1,
            off: 0.2,
            total: None,
            gain: 0.5,
        };
        slot.write(t);
        assert_eq!(slot.read_new(&mut seen), Some(t));
        assert_eq!(slot.read_new(&mut seen), None);
    }
}
