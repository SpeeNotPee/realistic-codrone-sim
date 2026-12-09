//! gamepads through gilrs on their own thread (feature "gamepad"). raw
//! values (gilrs' own deadzone and jitter filters are off), our layout and
//! stick processing from `gamepad_map`, one PilotInput per change, on this
//! thread. hot plug comes from gilrs' Connected / Disconnected events.

use crate::gamepad_map::{GamepadMapping, PadAxis, PadButton, PadState};
use crate::hub::{DeviceStatus, HubConfig, HubShared};
use crate::params::GamepadParams;
use crate::{InputSource, PilotInput};
use gilrs::{Axis, Button, EventType, GamepadId, Gilrs, GilrsBuilder};
use std::collections::{BTreeMap, VecDeque};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// a d-pad reported as an axis (some pads) counts as pressed past this
const DPAD_AXIS_THRESHOLD: f32 = 0.5;

fn pad_button(b: Button) -> Option<PadButton> {
    Some(match b {
        Button::South => PadButton::South,
        Button::East => PadButton::East,
        Button::North => PadButton::North,
        Button::West => PadButton::West,
        Button::LeftTrigger => PadButton::LeftTrigger,
        Button::LeftTrigger2 => PadButton::LeftTrigger2,
        Button::RightTrigger => PadButton::RightTrigger,
        Button::RightTrigger2 => PadButton::RightTrigger2,
        Button::Select => PadButton::Select,
        Button::Start => PadButton::Start,
        Button::Mode => PadButton::Mode,
        Button::LeftThumb => PadButton::LeftThumb,
        Button::RightThumb => PadButton::RightThumb,
        Button::DPadUp => PadButton::DPadUp,
        Button::DPadDown => PadButton::DPadDown,
        Button::DPadLeft => PadButton::DPadLeft,
        Button::DPadRight => PadButton::DPadRight,
        _ => return None,
    })
}

fn pad_axis(a: Axis) -> Option<PadAxis> {
    Some(match a {
        Axis::LeftStickX => PadAxis::LeftStickX,
        Axis::LeftStickY => PadAxis::LeftStickY,
        Axis::RightStickX => PadAxis::RightStickX,
        Axis::RightStickY => PadAxis::RightStickY,
        _ => return None,
    })
}

struct Pad {
    source: InputSource,
    state: PadState,
    samples: VecDeque<Instant>,
    last: Option<PilotInput>,
}

pub(crate) fn spawn(config: &HubConfig, shared: HubShared) -> std::io::Result<JoinHandle<()>> {
    let p = config.params.gamepad.clone();
    let mapping = config.gamepad_mapping.clone();
    std::thread::Builder::new()
        .name("gamepads".into())
        .spawn(move || run(&p, &mapping, &shared))
}

fn run(p: &GamepadParams, mapping: &GamepadMapping, shared: &HubShared) {
    let mut gilrs = match GilrsBuilder::new().with_default_filters(false).build() {
        Ok(g) => g,
        Err(e) => {
            eprintln!("[controller-io] gamepads unavailable: {e}");
            return;
        }
    };
    let mut pads: BTreeMap<usize, Pad> = BTreeMap::new();
    let ids: Vec<GamepadId> = gilrs.gamepads().map(|(id, _)| id).collect();
    for id in ids {
        connect(&gilrs, id, &mut pads, shared);
    }
    while !shared.stopping() {
        let Some(ev) = gilrs.next_event_blocking(Some(p.event_timeout)) else {
            continue;
        };
        let id = usize::from(ev.id);
        match ev.event {
            EventType::Connected => {
                connect(&gilrs, ev.id, &mut pads, shared);
                continue;
            }
            EventType::Disconnected => {
                if let Some(pad) = pads.remove(&id) {
                    let input = PilotInput::disconnected(pad.source.clone());
                    shared.emit(input.clone());
                    let mut st = status(&pad, p);
                    st.connected = false;
                    st.last = Some(input);
                    shared.registry.put(st);
                }
                continue;
            }
            _ => {}
        }
        if !pads.contains_key(&id) {
            connect(&gilrs, ev.id, &mut pads, shared);
        }
        let Some(pad) = pads.get_mut(&id) else {
            continue;
        };
        let changed = match ev.event {
            EventType::ButtonPressed(b, _) => set_button(pad, b, true),
            EventType::ButtonReleased(b, _) => set_button(pad, b, false),
            EventType::ButtonChanged(b, v, _)
                if matches!(b, Button::LeftTrigger2 | Button::RightTrigger2) =>
            {
                set_button(pad, b, f64::from(v) >= p.trigger_threshold)
            }
            EventType::AxisChanged(a, v, _) => match (pad_axis(a), a) {
                (Some(axis), _) => {
                    pad.state.set_axis(axis, f64::from(v));
                    true
                }
                (None, Axis::DPadX) => {
                    pad.state
                        .set_button(PadButton::DPadLeft, v <= -DPAD_AXIS_THRESHOLD);
                    pad.state
                        .set_button(PadButton::DPadRight, v >= DPAD_AXIS_THRESHOLD);
                    true
                }
                (None, Axis::DPadY) => {
                    pad.state
                        .set_button(PadButton::DPadUp, v >= DPAD_AXIS_THRESHOLD);
                    pad.state
                        .set_button(PadButton::DPadDown, v <= -DPAD_AXIS_THRESHOLD);
                    true
                }
                _ => false,
            },
            _ => false,
        };
        if changed {
            let (sticks, buttons) = pad.state.sample(mapping, p.deadzone);
            let input = PilotInput::now(pad.source.clone(), sticks, buttons);
            pad.samples.push_back(input.at);
            pad.last = Some(input.clone());
            shared.emit(input);
            let st = status(pad, p);
            shared.registry.put(st);
        }
    }
}

fn set_button(pad: &mut Pad, b: Button, pressed: bool) -> bool {
    match pad_button(b) {
        Some(pb) => {
            pad.state.set_button(pb, pressed);
            true
        }
        None => false,
    }
}

fn connect(gilrs: &Gilrs, id: GamepadId, pads: &mut BTreeMap<usize, Pad>, shared: &HubShared) {
    let n = usize::from(id);
    if pads.contains_key(&n) {
        return;
    }
    let name = gilrs.gamepad(id).name().to_string();
    let source = InputSource::Gamepad { id: n, name };
    shared.registry.put(DeviceStatus::new(source.clone()));
    pads.insert(
        n,
        Pad {
            source,
            state: PadState::default(),
            samples: VecDeque::new(),
            last: None,
        },
    );
}

fn status(pad: &Pad, p: &GamepadParams) -> DeviceStatus {
    let window = Duration::from_secs(1).max(p.event_timeout);
    let now = Instant::now();
    let recent = pad
        .samples
        .iter()
        .filter(|t| now.saturating_duration_since(**t) <= window)
        .count();
    let mut st = DeviceStatus::new(pad.source.clone());
    st.samples_per_s = recent as f64 / window.as_secs_f64();
    st.last = pad.last.clone();
    st
}
