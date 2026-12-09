//! keyboard flight (ramped, last resort), the remappable key bindings and the
//! sim-only keys (reset, pause, slow motion, menu, panels, view). camera keys
//! are read by camera.rs from the same bindings. owner: core (B1)
//!
//! keyboard samples go to the drone only when the keyboard is the active
//! pilot device (sim_link decides which device flies).

use crate::settings::Settings;
use crate::shared::{AppState, FlightView, OpenPanels};
use crate::sim_link::{
    InputSource, KeyboardFlight, KeyboardParams, KeyboardState, RawSticks, SimLink, buttons,
};
use bevy::input::InputSystems;
use bevy::prelude::*;
use serde::{Deserialize, Serialize};

pub struct PilotInputPlugin;

impl Plugin for PilotInputPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<SimClock>()
            .init_resource::<ScriptedPilot>()
            .init_resource::<PilotEcho>()
            .insert_resource(KeyboardPilot(
                KeyboardFlight::new(KeyboardParams::default()),
            ))
            .add_systems(
                PreUpdate,
                (keyboard_flight, echo_devices).chain().after(InputSystems),
            )
            .add_systems(Update, sim_keys);
    }
}

/// which device flies the drone
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PilotDevicePref {
    /// controller, else gamepad, else keyboard
    #[default]
    Auto,
    Controller,
    Gamepad,
    Keyboard,
}

/// input section of the settings file
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct InputSettings {
    pub pilot_device: PilotDevicePref,
}

/// everything a key can be bound to
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Action {
    // sim only (never a controller input, spec "Physical controller")
    Reset,
    Pause,
    CycleCamera,
    Menu,
    FocusDrone,
    ToggleGrid,
    ToggleMiniMap,
    ToggleAutoLook,
    FovNarrower,
    FovWider,
    PanelPhysics,
    PanelController,
    PanelScripts,
    PanelPerf,
    ToggleView,
    SpeedQuarter,
    SpeedHalf,
    SpeedNormal,
    EmergencyStop,
    // keyboard flight: mode 2 sticks
    ThrottleUp,
    ThrottleDown,
    YawLeft,
    YawRight,
    PitchForward,
    PitchBack,
    RollLeft,
    RollRight,
    // keyboard flight: controller buttons
    ButtonL1,
    ButtonL2,
    ButtonR1,
    ButtonR2,
    TrimUp,
    TrimDown,
    TrimLeft,
    TrimRight,
    ButtonH,
    ButtonS,
    ButtonP,
}

/// (action, label, default key). the order is the order the settings list shows
pub const ACTIONS: &[(Action, &str, &str)] = &[
    (Action::Reset, "Reset to the start", "KeyR"),
    (Action::Pause, "Pause / resume", "Space"),
    (Action::CycleCamera, "Next camera", "KeyC"),
    (Action::Menu, "Main menu", "Escape"),
    (Action::FocusDrone, "Orbit camera: focus the drone", "KeyF"),
    (Action::ToggleGrid, "Position grid", "KeyG"),
    (Action::ToggleMiniMap, "Mini-map", "KeyM"),
    (Action::ToggleAutoLook, "Pilot camera auto-look", "KeyT"),
    (Action::FovNarrower, "Narrower field of view", "BracketLeft"),
    (Action::FovWider, "Wider field of view", "BracketRight"),
    (Action::PanelPhysics, "Physics panel", "F1"),
    (Action::PanelController, "Controller panel", "F2"),
    (Action::PanelScripts, "Scripts panel", "F3"),
    (Action::PanelPerf, "Performance overlay", "F4"),
    (Action::ToggleView, "Match / training view", "Tab"),
    (Action::SpeedQuarter, "Slow motion 0.25x", "Digit1"),
    (Action::SpeedHalf, "Slow motion 0.5x", "Digit2"),
    (Action::SpeedNormal, "Normal speed 1x", "Digit3"),
    (
        Action::EmergencyStop,
        "Emergency stop (motors off)",
        "Backspace",
    ),
    (Action::ThrottleUp, "Throttle up (left stick up)", "KeyW"),
    (
        Action::ThrottleDown,
        "Throttle down (left stick down)",
        "KeyS",
    ),
    (Action::YawLeft, "Yaw left (left stick left)", "KeyA"),
    (Action::YawRight, "Yaw right (left stick right)", "KeyD"),
    (Action::PitchForward, "Forward (right stick up)", "ArrowUp"),
    (Action::PitchBack, "Back (right stick down)", "ArrowDown"),
    (Action::RollLeft, "Left (right stick left)", "ArrowLeft"),
    (Action::RollRight, "Right (right stick right)", "ArrowRight"),
    (
        Action::ButtonL1,
        "L1 (speed / hold: take off, land)",
        "KeyE",
    ),
    (Action::ButtonL2, "L2", "KeyZ"),
    (Action::ButtonR1, "R1", "KeyQ"),
    (Action::ButtonR2, "R2", "KeyV"),
    (Action::TrimUp, "D-pad up (trim)", "KeyI"),
    (Action::TrimDown, "D-pad down (trim)", "KeyK"),
    (Action::TrimLeft, "D-pad left (trim)", "KeyJ"),
    (Action::TrimRight, "D-pad right (trim)", "KeyL"),
    (Action::ButtonH, "H", "KeyH"),
    (Action::ButtonS, "S", "KeyX"),
    (Action::ButtonP, "P", "KeyP"),
];

impl Action {
    /// the controller button bit this action holds, if it's a button
    pub fn button(self) -> Option<u16> {
        Some(match self {
            Action::ButtonL1 => buttons::L1,
            Action::ButtonL2 => buttons::L2,
            Action::ButtonR1 => buttons::R1,
            Action::ButtonR2 => buttons::R2,
            Action::TrimUp => buttons::UP,
            Action::TrimDown => buttons::DOWN,
            Action::TrimLeft => buttons::LEFT,
            Action::TrimRight => buttons::RIGHT,
            Action::ButtonH => buttons::H,
            Action::ButtonS => buttons::S,
            Action::ButtonP => buttons::P,
            _ => return None,
        })
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct KeyBinding {
    pub action: Action,
    /// bevy KeyCode name, e.g. "KeyR", "Space", "F1" (see `KEY_NAMES`)
    pub key: String,
}

/// keys section of the settings file: one key per action
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct KeyBindings {
    pub bindings: Vec<KeyBinding>,
}

impl Default for KeyBindings {
    fn default() -> KeyBindings {
        KeyBindings {
            bindings: ACTIONS
                .iter()
                .map(|(action, _, key)| KeyBinding {
                    action: *action,
                    key: (*key).to_string(),
                })
                .collect(),
        }
    }
}

impl KeyBindings {
    /// (action, label, key name) in display order, for the settings screen
    pub fn list(&self) -> Vec<(Action, &'static str, String)> {
        ACTIONS
            .iter()
            .map(|(a, label, _)| (*a, *label, self.key_name(*a).unwrap_or("").to_string()))
            .collect()
    }

    pub fn key_name(&self, action: Action) -> Option<&str> {
        self.bindings
            .iter()
            .find(|b| b.action == action)
            .map(|b| b.key.as_str())
    }

    pub fn key(&self, action: Action) -> Option<KeyCode> {
        self.key_name(action).and_then(key_from_name)
    }

    /// bind `action` to `key` (replacing its old key). doesn't check collisions,
    /// see `conflict`
    #[cfg(test)]
    pub fn set(&mut self, action: Action, key: &str) {
        match self.bindings.iter_mut().find(|b| b.action == action) {
            Some(b) => b.key = key.to_string(),
            None => self.bindings.push(KeyBinding {
                action,
                key: key.to_string(),
            }),
        }
    }

    /// the other action already on `key`, if any
    pub fn conflict(&self, action: Action, key: &str) -> Option<Action> {
        self.bindings
            .iter()
            .find(|b| b.action != action && b.key == key)
            .map(|b| b.action)
    }

    /// every action bound once, to a known key, and no key used twice
    pub fn validate(&self) -> Result<(), String> {
        for (a, _, _) in ACTIONS {
            let n = self.bindings.iter().filter(|b| b.action == *a).count();
            if n != 1 {
                return Err(format!("{a:?} is bound {n} times"));
            }
        }
        for b in &self.bindings {
            if key_from_name(&b.key).is_none() {
                return Err(format!("unknown key '{}' for {:?}", b.key, b.action));
            }
            if let Some(other) = self.conflict(b.action, &b.key) {
                return Err(format!(
                    "{} is bound to {:?} and {other:?}",
                    b.key, b.action
                ));
            }
        }
        Ok(())
    }

    pub fn pressed(&self, keys: &ButtonInput<KeyCode>, action: Action) -> bool {
        self.key(action).is_some_and(|k| keys.pressed(k))
    }

    pub fn just_pressed(&self, keys: &ButtonInput<KeyCode>, action: Action) -> bool {
        self.key(action).is_some_and(|k| keys.just_pressed(k))
    }
}

/// every key a binding may use, by its bevy KeyCode name
pub const KEY_NAMES: &[(&str, KeyCode)] = &[
    ("KeyA", KeyCode::KeyA),
    ("KeyB", KeyCode::KeyB),
    ("KeyC", KeyCode::KeyC),
    ("KeyD", KeyCode::KeyD),
    ("KeyE", KeyCode::KeyE),
    ("KeyF", KeyCode::KeyF),
    ("KeyG", KeyCode::KeyG),
    ("KeyH", KeyCode::KeyH),
    ("KeyI", KeyCode::KeyI),
    ("KeyJ", KeyCode::KeyJ),
    ("KeyK", KeyCode::KeyK),
    ("KeyL", KeyCode::KeyL),
    ("KeyM", KeyCode::KeyM),
    ("KeyN", KeyCode::KeyN),
    ("KeyO", KeyCode::KeyO),
    ("KeyP", KeyCode::KeyP),
    ("KeyQ", KeyCode::KeyQ),
    ("KeyR", KeyCode::KeyR),
    ("KeyS", KeyCode::KeyS),
    ("KeyT", KeyCode::KeyT),
    ("KeyU", KeyCode::KeyU),
    ("KeyV", KeyCode::KeyV),
    ("KeyW", KeyCode::KeyW),
    ("KeyX", KeyCode::KeyX),
    ("KeyY", KeyCode::KeyY),
    ("KeyZ", KeyCode::KeyZ),
    ("Digit0", KeyCode::Digit0),
    ("Digit1", KeyCode::Digit1),
    ("Digit2", KeyCode::Digit2),
    ("Digit3", KeyCode::Digit3),
    ("Digit4", KeyCode::Digit4),
    ("Digit5", KeyCode::Digit5),
    ("Digit6", KeyCode::Digit6),
    ("Digit7", KeyCode::Digit7),
    ("Digit8", KeyCode::Digit8),
    ("Digit9", KeyCode::Digit9),
    ("F1", KeyCode::F1),
    ("F2", KeyCode::F2),
    ("F3", KeyCode::F3),
    ("F4", KeyCode::F4),
    ("F5", KeyCode::F5),
    ("F6", KeyCode::F6),
    ("F7", KeyCode::F7),
    ("F8", KeyCode::F8),
    ("F9", KeyCode::F9),
    ("F10", KeyCode::F10),
    ("F11", KeyCode::F11),
    ("F12", KeyCode::F12),
    ("ArrowUp", KeyCode::ArrowUp),
    ("ArrowDown", KeyCode::ArrowDown),
    ("ArrowLeft", KeyCode::ArrowLeft),
    ("ArrowRight", KeyCode::ArrowRight),
    ("Space", KeyCode::Space),
    ("Tab", KeyCode::Tab),
    ("Escape", KeyCode::Escape),
    ("Backspace", KeyCode::Backspace),
    ("Enter", KeyCode::Enter),
    ("Delete", KeyCode::Delete),
    ("Insert", KeyCode::Insert),
    ("Home", KeyCode::Home),
    ("End", KeyCode::End),
    ("PageUp", KeyCode::PageUp),
    ("PageDown", KeyCode::PageDown),
    ("BracketLeft", KeyCode::BracketLeft),
    ("BracketRight", KeyCode::BracketRight),
    ("Minus", KeyCode::Minus),
    ("Equal", KeyCode::Equal),
    ("Comma", KeyCode::Comma),
    ("Period", KeyCode::Period),
    ("Slash", KeyCode::Slash),
    ("Backslash", KeyCode::Backslash),
    ("Semicolon", KeyCode::Semicolon),
    ("Quote", KeyCode::Quote),
    ("Backquote", KeyCode::Backquote),
    ("ShiftLeft", KeyCode::ShiftLeft),
    ("ShiftRight", KeyCode::ShiftRight),
    ("ControlLeft", KeyCode::ControlLeft),
    ("ControlRight", KeyCode::ControlRight),
    ("AltLeft", KeyCode::AltLeft),
    ("AltRight", KeyCode::AltRight),
    ("Numpad0", KeyCode::Numpad0),
    ("Numpad1", KeyCode::Numpad1),
    ("Numpad2", KeyCode::Numpad2),
    ("Numpad3", KeyCode::Numpad3),
    ("Numpad4", KeyCode::Numpad4),
    ("Numpad5", KeyCode::Numpad5),
    ("Numpad6", KeyCode::Numpad6),
    ("Numpad7", KeyCode::Numpad7),
    ("Numpad8", KeyCode::Numpad8),
    ("Numpad9", KeyCode::Numpad9),
];

pub fn key_from_name(name: &str) -> Option<KeyCode> {
    KEY_NAMES.iter().find(|(n, _)| *n == name).map(|(_, k)| *k)
}

/// short text for a key name: "KeyR" -> "R", "Digit1" -> "1", "ArrowUp" -> "Up"
pub fn key_label(name: &str) -> String {
    for prefix in ["Key", "Digit", "Arrow"] {
        if let Some(rest) = name.strip_prefix(prefix)
            && !rest.is_empty()
        {
            return rest.to_string();
        }
    }
    match name {
        "Escape" => "Esc".into(),
        "BracketLeft" => "[".into(),
        "BracketRight" => "]".into(),
        other => other.to_string(),
    }
}

/// pause and slow motion as the user set them. `scale()` is what the emulator runs at
#[derive(Resource, Debug, Clone, Copy, PartialEq)]
pub struct SimClock {
    pub paused: bool,
    /// 0.25, 0.5 or 1
    pub speed: f64,
}

impl Default for SimClock {
    fn default() -> SimClock {
        SimClock {
            paused: false,
            speed: 1.0,
        }
    }
}

impl SimClock {
    pub fn scale(&self) -> f64 {
        if self.paused { 0.0 } else { self.speed }
    }
}

/// sticks and buttons from automation (fly-demo, benchmark) instead of the
/// keyboard. sent on the keyboard path, so the keyboard must be the pilot device
#[derive(Resource, Debug, Clone, Default)]
pub struct ScriptedPilot(pub Option<(RawSticks, u16)>);

#[derive(Resource)]
struct KeyboardPilot(KeyboardFlight);

/// the sticks and buttons of the device that flies the drone, as last seen
/// (the training view's stick overlay)
#[derive(Resource, Debug, Clone, Copy, Default, PartialEq)]
pub struct PilotEcho {
    pub sticks: RawSticks,
    pub buttons: u16,
}

pub fn keyboard_state(bindings: &KeyBindings, keys: &ButtonInput<KeyCode>) -> KeyboardState {
    let p = |a| bindings.pressed(keys, a);
    let buttons = ACTIONS
        .iter()
        .filter_map(|(a, _, _)| a.button().filter(|_| p(*a)))
        .fold(0u16, |acc, b| acc | b);
    KeyboardState {
        throttle_up: p(Action::ThrottleUp),
        throttle_down: p(Action::ThrottleDown),
        yaw_left: p(Action::YawLeft),
        yaw_right: p(Action::YawRight),
        pitch_forward: p(Action::PitchForward),
        pitch_back: p(Action::PitchBack),
        roll_left: p(Action::RollLeft),
        roll_right: p(Action::RollRight),
        buttons,
    }
}

#[allow(clippy::too_many_arguments)]
fn keyboard_flight(
    keys: Res<ButtonInput<KeyCode>>,
    settings: Res<Settings>,
    state: Res<State<AppState>>,
    egui: Option<Res<bevy_egui::input::EguiWantsInput>>,
    time: Res<Time>,
    scripted: Res<ScriptedPilot>,
    link: Res<SimLink>,
    mut pilot: ResMut<KeyboardPilot>,
    mut echo: ResMut<PilotEcho>,
) {
    let (sticks, buttons) = if let Some(s) = scripted.0 {
        s
    } else {
        let typing = egui.is_some_and(|e| e.wants_keyboard_input());
        let k = if *state.get() == AppState::Flying && !typing {
            keyboard_state(&settings.keys, &keys)
        } else {
            KeyboardState::default()
        };
        pilot.0.update(&k, time.delta_secs_f64())
    };
    link.send_keyboard(sticks, buttons);
    if link.active_pilot() == Some(InputSource::Keyboard) {
        echo.set_if_neq(PilotEcho { sticks, buttons });
    }
}

fn echo_devices(link: Res<SimLink>, mut echo: ResMut<PilotEcho>) {
    let Some(active) = link.active_pilot() else {
        echo.set_if_neq(PilotEcho::default());
        return;
    };
    if active == InputSource::Keyboard {
        return;
    }
    let last = link
        .devices()
        .into_iter()
        .find(|d| d.source == active)
        .and_then(|d| d.last);
    let e = last.map_or(PilotEcho::default(), |l| PilotEcho {
        sticks: l.sticks,
        buttons: l.buttons,
    });
    echo.set_if_neq(e);
}

#[allow(clippy::too_many_arguments)]
fn sim_keys(
    keys: Res<ButtonInput<KeyCode>>,
    settings: Res<Settings>,
    state: Res<State<AppState>>,
    egui: Option<Res<bevy_egui::input::EguiWantsInput>>,
    link: Res<SimLink>,
    mut clock: ResMut<SimClock>,
    mut next: ResMut<NextState<AppState>>,
    mut view: ResMut<FlightView>,
    mut panels: ResMut<OpenPanels>,
) {
    if *state.get() != AppState::Flying || egui.is_some_and(|e| e.wants_keyboard_input()) {
        return;
    }
    let k = &settings.keys;
    let hit = |a| k.just_pressed(&keys, a);
    if hit(Action::Menu) {
        next.set(AppState::Menu);
    }
    if hit(Action::Reset) {
        link.reset();
    }
    if hit(Action::EmergencyStop) {
        link.emergency_stop();
    }
    let before = *clock;
    if hit(Action::Pause) {
        clock.paused = !clock.paused;
    }
    for (a, speed) in [
        (Action::SpeedQuarter, 0.25),
        (Action::SpeedHalf, 0.5),
        (Action::SpeedNormal, 1.0),
    ] {
        if hit(a) {
            clock.speed = speed;
            clock.paused = false;
        }
    }
    if *clock != before {
        link.set_time_scale(clock.scale());
    }
    if hit(Action::ToggleView) {
        *view = match *view {
            FlightView::Match => FlightView::Training,
            FlightView::Training => FlightView::Match,
        };
    }
    if hit(Action::PanelPhysics) {
        panels.physics = !panels.physics;
    }
    if hit(Action::PanelController) {
        panels.controller = !panels.controller;
    }
    if hit(Action::PanelScripts) {
        panels.scripts = !panels.scripts;
    }
    if hit(Action::PanelPerf) {
        panels.perf = !panels.perf;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn default_bindings_are_valid_and_collision_free() {
        let k = KeyBindings::default();
        k.validate().unwrap();
        let keys: HashSet<&str> = k.bindings.iter().map(|b| b.key.as_str()).collect();
        assert_eq!(keys.len(), k.bindings.len(), "a key is bound twice");
        assert_eq!(k.bindings.len(), ACTIONS.len());
    }

    #[test]
    fn the_spec_keys_are_the_defaults() {
        let k = KeyBindings::default();
        assert_eq!(k.key(Action::Reset), Some(KeyCode::KeyR));
        assert_eq!(k.key(Action::Pause), Some(KeyCode::Space));
        assert_eq!(k.key(Action::CycleCamera), Some(KeyCode::KeyC));
        assert_eq!(k.key(Action::Menu), Some(KeyCode::Escape));
        assert_eq!(k.key(Action::FocusDrone), Some(KeyCode::KeyF));
        assert_eq!(k.key(Action::ToggleGrid), Some(KeyCode::KeyG));
    }

    #[test]
    fn every_action_is_listed_once() {
        let set: HashSet<Action> = ACTIONS.iter().map(|(a, _, _)| *a).collect();
        assert_eq!(set.len(), ACTIONS.len());
        for (_, label, key) in ACTIONS {
            assert!(!label.is_empty());
            assert!(key_from_name(key).is_some(), "{key}");
        }
    }

    #[test]
    fn conflicts_and_bad_keys_are_found() {
        let mut k = KeyBindings::default();
        assert_eq!(k.conflict(Action::Reset, "Space"), Some(Action::Pause));
        assert_eq!(k.conflict(Action::Reset, "KeyR"), None);
        k.set(Action::Reset, "Space");
        assert!(k.validate().is_err());
        let mut k = KeyBindings::default();
        k.set(Action::Reset, "Hyper");
        assert!(k.validate().is_err());
        let mut k = KeyBindings::default();
        k.bindings.retain(|b| b.action != Action::Pause);
        assert!(k.validate().is_err(), "a missing action is an error");
    }

    #[test]
    fn key_names_round_trip_and_label() {
        for (name, code) in KEY_NAMES {
            assert_eq!(key_from_name(name), Some(*code));
            let back = KEY_NAMES.iter().find(|(_, k)| k == code).map(|(n, _)| *n);
            assert_eq!(back, Some(*name), "each key once");
        }
        assert_eq!(key_label("KeyR"), "R");
        assert_eq!(key_label("Digit1"), "1");
        assert_eq!(key_label("ArrowUp"), "Up");
        assert_eq!(key_label("Escape"), "Esc");
        assert_eq!(key_label("F1"), "F1");
    }

    #[test]
    fn held_button_keys_set_their_bits() {
        let k = KeyBindings::default();
        let mut keys = ButtonInput::<KeyCode>::default();
        keys.press(KeyCode::KeyE);
        keys.press(KeyCode::KeyI);
        keys.press(KeyCode::KeyW);
        let s = keyboard_state(&k, &keys);
        assert_eq!(s.buttons, buttons::L1 | buttons::UP);
        assert!(s.throttle_up && !s.throttle_down);
    }

    /// an app with the sim link and the pilot input, flying, no devices
    fn test_app(pref: PilotDevicePref) -> App {
        use crate::args::AppArgs;
        use crate::settings::Settings;
        let mut settings = Settings::default();
        settings.input.pilot_device = pref;
        let args = AppArgs {
            no_devices: true,
            no_discovery: true,
            ..AppArgs::default()
        };
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, bevy::state::app::StatesPlugin))
            .init_resource::<ButtonInput<KeyCode>>()
            .insert_resource(args)
            .insert_resource(settings)
            .add_plugins((
                crate::shared::SharedPlugin,
                crate::sim_link::SimLinkPlugin,
                PilotInputPlugin,
            ));
        app.world_mut()
            .resource_mut::<NextState<AppState>>()
            .set(AppState::Flying);
        app.update();
        app
    }

    fn flight_state(app: &App) -> Option<sim_core::FlightState> {
        app.world()
            .resource::<SimLink>()
            .latest
            .map(|s| s.flight_state)
    }

    /// hold E (L1) for `hold`, run until `until`, true once the drone left Ready
    fn hold_l1(app: &mut App, hold: std::time::Duration, until: std::time::Duration) -> bool {
        use std::time::Instant;
        app.world_mut()
            .resource_mut::<ButtonInput<KeyCode>>()
            .press(KeyCode::KeyE);
        let start = Instant::now();
        while start.elapsed() < until {
            if start.elapsed() > hold {
                app.world_mut()
                    .resource_mut::<ButtonInput<KeyCode>>()
                    .release(KeyCode::KeyE);
            }
            app.update();
            if matches!(
                flight_state(app),
                Some(sim_core::FlightState::TakeOff | sim_core::FlightState::Flight)
            ) {
                return true;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        false
    }

    /// the whole keyboard path: keys -> KeyboardFlight -> SimLink -> the
    /// emulated controller firmware -> radio -> physics. holding the L1 key
    /// for the controller's 3 s takes off (real time, about 4 s)
    #[test]
    fn holding_the_l1_key_takes_off_through_the_pilot_path() {
        use std::time::Duration;
        let mut app = test_app(PilotDevicePref::Keyboard);
        assert_eq!(flight_state(&app), Some(sim_core::FlightState::Ready));
        let took_off = hold_l1(
            &mut app,
            Duration::from_millis(3500),
            Duration::from_secs(8),
        );
        assert!(took_off, "still {:?}", flight_state(&app));
        assert_eq!(
            app.world().resource::<SimLink>().active_pilot(),
            Some(InputSource::Keyboard)
        );
        app.world_mut().resource_mut::<SimLink>().shutdown();
    }

    /// keys reach the drone only while the keyboard is the pilot device
    #[test]
    fn the_keyboard_does_nothing_when_another_device_is_chosen() {
        use std::time::Duration;
        let mut app = test_app(PilotDevicePref::Controller);
        let took_off = hold_l1(
            &mut app,
            Duration::from_millis(3500),
            Duration::from_millis(4500),
        );
        assert!(!took_off);
        assert_eq!(app.world().resource::<SimLink>().active_pilot(), None);
        app.world_mut().resource_mut::<SimLink>().shutdown();
    }

    #[test]
    fn pause_wins_over_the_speed() {
        let mut c = SimClock::default();
        assert_eq!(c.scale(), 1.0);
        c.speed = 0.25;
        assert_eq!(c.scale(), 0.25);
        c.paused = true;
        assert_eq!(c.scale(), 0.0);
    }
}
