//! the ONE way anything gets sent to the physical controller (spec,
//! "Physical controller", Safety). the simulator may send mode switches, data
//! requests, display, buzzer, vibration and LED packets, nothing else: no
//! Control, flight events, position, motor, trim, speed or any other packet
//! the controller would relay to a drone that might be switched on.
//!
//! two locks on the same door:
//! - `SafePacket` is a closed enum; `encode` is the only function that turns
//!   anything into bytes for the controller, and it only builds allowed frames
//! - `check` looks at the finished frame again (data type, command type,
//!   requested type, addressee) and the transport write path refuses
//!   anything it doesn't pass. the tests run every data type and every
//!   command type through it

use cde_protocol::enums::{CommandType, ModeController};
use cde_protocol::packets::{
    Buzzer, Color, Command, DisplayClearAll, DisplayDrawString, LightMode, LightModeColor, Request,
    Vibrator,
};
use cde_protocol::{DataType, DeviceType, Frame, Packet};

/// data types the simulator may ask the controller for (reads only)
pub const REQUESTABLE: [DataType; 5] = [
    DataType::Joystick,
    DataType::Information,
    DataType::State,
    DataType::Address,
    DataType::CpuId,
];

/// controller led modes (LightModeController body modes 0x20..0x29)
const CONTROLLER_LED_MODES: std::ops::RangeInclusive<u8> = 0x20..=0x29;
/// the controller lcd's DisplayPixel values (Black, White, Inverse, Outline)
const DISPLAY_PIXEL_MAX: u8 = 0x03;
/// DisplayFont values (5x8, 10x16)
const DISPLAY_FONT_MAX: u8 = 0x01;
/// strings longer than this are cut (a 128 px wide screen at 5 px per glyph)
pub const DISPLAY_TEXT_MAX: usize = 25;

/// everything the simulator may ever send to the physical controller
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SafePacket {
    /// Command ModeController 0x80: sticks and buttons go to the pc
    ModeLink,
    /// Command ModeController 0x10: back to the remote control state
    ModeRemoteControl,
    /// Request for one of `REQUESTABLE`; anything else is refused by `encode`
    Request(DataType),
    /// Request Information addressed to the DRONE (0x10). a read, nothing
    /// moves; with the drone off nobody answers, so a reply means a real
    /// drone is switched on and paired (the danger warning)
    DroneProbe,
    /// Command Backlight 0 / 1 (the lcd backlight)
    Backlight(bool),
    DisplayClear,
    DisplayText {
        x: i16,
        y: i16,
        big: bool,
        text: String,
    },
    /// BuzzerMode, hz or note, ms
    Buzzer {
        mode: u8,
        value: u16,
        time_ms: u16,
    },
    /// VibratorMode, on ms, off ms, total ms
    Vibrate {
        mode: u8,
        on_ms: u16,
        off_ms: u16,
        total_ms: u16,
    },
    /// the controller's own led: a LightModeController body mode and colour
    Led {
        mode: u8,
        color: [u8; 3],
    },
}

/// why a frame may not go to the controller
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Refused(pub String);

impl std::fmt::Display for Refused {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "refused to send to the controller: {}", self.0)
    }
}

impl std::error::Error for Refused {}

/// a SafePacket as the frame for the controller (from Base, like the library)
pub fn encode(p: &SafePacket) -> Result<Frame, Refused> {
    let command = |command_type: CommandType, option: u8| {
        Packet::Command(Command {
            command_type: command_type.raw(),
            option,
        })
    };
    let packet = match p {
        SafePacket::ModeLink => command(CommandType::ModeController, ModeController::Link.raw()),
        SafePacket::ModeRemoteControl => {
            command(CommandType::ModeController, ModeController::Control.raw())
        }
        SafePacket::Request(dt) => {
            if !REQUESTABLE.contains(dt) {
                return Err(Refused(format!("request for {}", dt.name())));
            }
            Packet::Request(Request {
                data_type: dt.raw(),
            })
        }
        SafePacket::DroneProbe => {
            let frame = Packet::Request(Request {
                data_type: DataType::Information.raw(),
            })
            .to_frame(DeviceType::Base, DeviceType::Drone);
            check(&frame)?;
            return Ok(frame);
        }
        SafePacket::Backlight(on) => command(CommandType::Backlight, u8::from(*on)),
        SafePacket::DisplayClear => Packet::DisplayClearAll(DisplayClearAll { pixel: 0x01 }),
        SafePacket::DisplayText { x, y, big, text } => {
            let message: Vec<u8> = text
                .chars()
                .filter(char::is_ascii)
                .take(DISPLAY_TEXT_MAX)
                .map(|c| c as u8)
                .collect();
            Packet::DisplayDrawString(DisplayDrawString {
                x: *x,
                y: *y,
                font: u8::from(*big),
                pixel: 0x00,
                message,
            })
        }
        SafePacket::Buzzer {
            mode,
            value,
            time_ms,
        } => Packet::Buzzer(Buzzer {
            mode: *mode,
            value: *value,
            time: *time_ms,
        }),
        SafePacket::Vibrate {
            mode,
            on_ms,
            off_ms,
            total_ms,
        } => Packet::Vibrator(Vibrator {
            mode: *mode,
            on: *on_ms,
            off: *off_ms,
            total: *total_ms,
        }),
        SafePacket::Led { mode, color } => {
            if !CONTROLLER_LED_MODES.contains(mode) {
                return Err(Refused(format!("led mode 0x{mode:02X}")));
            }
            Packet::LightModeColor(LightModeColor {
                mode: LightMode {
                    mode: *mode,
                    interval: 0,
                },
                color: Color {
                    r: color[0],
                    g: color[1],
                    b: color[2],
                },
            })
        }
    };
    let frame = packet.to_frame(DeviceType::Base, DeviceType::Controller);
    check(&frame)?;
    Ok(frame)
}

/// encode straight to wire bytes
pub fn encode_bytes(p: &SafePacket) -> Result<Vec<u8>, Refused> {
    let frame = encode(p)?;
    frame.encode().map_err(|e| Refused(e.to_string()))
}

/// the second lock: is this finished frame one the simulator may send?
pub fn check(frame: &Frame) -> Result<(), Refused> {
    let drone_probe = frame.to == DeviceType::Drone.raw()
        && frame.data_type == DataType::Request.raw()
        && frame.payload == [DataType::Information.raw()];
    if frame.to != DeviceType::Controller.raw() && !drone_probe {
        return Err(Refused(format!(
            "addressed to 0x{:02X}, only the controller (0x20) or an Information request to the drone",
            frame.to
        )));
    }
    if frame.from != DeviceType::Base.raw() {
        return Err(Refused(format!(
            "from 0x{:02X}, only Base (0x70)",
            frame.from
        )));
    }
    let Some(dt) = DataType::from_raw(frame.data_type) else {
        return Err(Refused(format!(
            "unknown data type 0x{:02X}",
            frame.data_type
        )));
    };
    let packet = frame
        .packet()
        .map_err(|e| Refused(format!("{}: {e}", dt.name())))?;
    let ok = match &packet {
        Packet::Command(c) => match CommandType::from_raw(c.command_type) {
            Some(CommandType::ModeController) => {
                c.option == ModeController::Link.raw() || c.option == ModeController::Control.raw()
            }
            Some(CommandType::Backlight) => c.option <= 1,
            _ => false,
        },
        Packet::Request(r) => {
            DataType::from_raw(r.data_type).is_some_and(|d| REQUESTABLE.contains(&d))
        }
        Packet::DisplayClearAll(d) => d.pixel <= DISPLAY_PIXEL_MAX,
        Packet::DisplayDrawString(d) => {
            d.pixel <= DISPLAY_PIXEL_MAX
                && d.font <= DISPLAY_FONT_MAX
                && d.message.len() <= DISPLAY_TEXT_MAX
        }
        Packet::Buzzer(_) | Packet::Vibrator(_) => true,
        Packet::LightModeColor(l) => CONTROLLER_LED_MODES.contains(&l.mode.mode),
        _ => false,
    };
    if ok {
        Ok(())
    } else {
        Err(Refused(describe(&packet)))
    }
}

fn describe(p: &Packet) -> String {
    match p {
        Packet::Command(c) => match CommandType::from_raw(c.command_type) {
            Some(t) => format!("Command {} option 0x{:02X}", t.name(), c.option),
            None => format!("Command 0x{:02X}", c.command_type),
        },
        Packet::Request(r) => format!("Request for 0x{:02X}", r.data_type),
        other => other.name().to_string(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cde_protocol::packets as pkt;

    fn every_safe_packet() -> Vec<SafePacket> {
        let mut v = vec![
            SafePacket::ModeLink,
            SafePacket::ModeRemoteControl,
            SafePacket::Backlight(true),
            SafePacket::Backlight(false),
            SafePacket::DisplayClear,
            SafePacket::DisplayText {
                x: 0,
                y: 0,
                big: false,
                text: "S2 sim".into(),
            },
            SafePacket::Buzzer {
                mode: 2,
                value: 440,
                time_ms: 100,
            },
            SafePacket::Vibrate {
                mode: 1,
                on_ms: 100,
                off_ms: 100,
                total_ms: 300,
            },
            SafePacket::Led {
                mode: 0x22,
                color: [255, 0, 0],
            },
        ];
        v.extend(REQUESTABLE.iter().map(|d| SafePacket::Request(*d)));
        v
    }

    #[test]
    fn the_drone_probe_is_only_an_information_request() {
        let f = encode(&SafePacket::DroneProbe).unwrap();
        assert_eq!((f.data_type, f.from, f.to), (0x04, 0x70, 0x10));
        assert_eq!(f.payload, vec![0x07]);
        // any other request to the drone is refused
        for dt in [DataType::Joystick, DataType::State, DataType::Control] {
            let f = Packet::Request(Request {
                data_type: dt.raw(),
            })
            .to_frame(DeviceType::Base, DeviceType::Drone);
            assert!(check(&f).is_err(), "{}", dt.name());
        }
    }

    #[test]
    fn every_safe_packet_encodes_to_an_allowed_frame_for_the_controller() {
        for p in every_safe_packet() {
            let f = encode(&p).unwrap_or_else(|e| panic!("{p:?}: {e}"));
            assert_eq!(f.to, 0x20, "{p:?}");
            assert_eq!(f.from, 0x70, "{p:?}");
            assert!(check(&f).is_ok());
            assert!(encode_bytes(&p).is_ok());
        }
    }

    #[test]
    fn the_link_and_restore_frames_are_the_library_bytes() {
        // codrone_edu sendControlleLinkMode: Command 0x11, len 2, Base -> Controller, 0A 80
        let f = encode(&SafePacket::ModeLink).unwrap();
        assert_eq!((f.data_type, f.from, f.to), (0x11, 0x70, 0x20));
        assert_eq!(f.payload, vec![0x0A, 0x80]);
        let f = encode(&SafePacket::ModeRemoteControl).unwrap();
        assert_eq!(f.payload, vec![0x0A, 0x10]);
        let f = encode(&SafePacket::Request(DataType::Joystick)).unwrap();
        assert_eq!((f.data_type, f.payload.clone()), (0x04, vec![0x71]));
    }

    #[test]
    fn requests_outside_the_list_and_drone_led_modes_are_refused() {
        assert!(encode(&SafePacket::Request(DataType::Control)).is_err());
        assert!(encode(&SafePacket::Request(DataType::Motor)).is_err());
        assert!(
            encode(&SafePacket::Led {
                mode: 0x12,
                color: [0; 3]
            })
            .is_err()
        );
    }

    /// every data type, every command type, every flight event: only the
    /// allowlist passes the frame check
    #[test]
    fn no_flight_packet_of_any_kind_can_leave() {
        // a plausible payload for every known data type (its layout size, zeros)
        for raw in 0u8..=255 {
            let Some(dt) = DataType::from_raw(raw) else {
                let f = Frame {
                    data_type: raw,
                    from: 0x70,
                    to: 0x20,
                    payload: vec![0; 4],
                };
                assert!(check(&f).is_err(), "unknown type 0x{raw:02X}");
                continue;
            };
            for len in 0..=40usize {
                let f = Frame::new(dt, DeviceType::Base, DeviceType::Controller, vec![0; len]);
                if check(&f).is_ok() {
                    assert!(
                        matches!(
                            dt,
                            DataType::Command
                                | DataType::Request
                                | DataType::DisplayClear
                                | DataType::DisplayDrawString
                                | DataType::Buzzer
                                | DataType::Vibrator
                                | DataType::LightMode
                        ),
                        "{} with {len} bytes passed",
                        dt.name()
                    );
                }
            }
        }
        // commands: only ModeController 0x10/0x80 and Backlight 0/1
        for ty in 0u8..=255 {
            for option in 0u8..=255 {
                let f = Packet::Command(pkt::Command {
                    command_type: ty,
                    option,
                })
                .to_frame(DeviceType::Base, DeviceType::Controller);
                let allowed = (ty == 0x0A && (option == 0x10 || option == 0x80))
                    || (ty == 0x09 && option <= 1);
                assert_eq!(
                    check(&f).is_ok(),
                    allowed,
                    "command 0x{ty:02X} 0x{option:02X}"
                );
            }
        }
        // the named flight packets, explicitly
        let flight = [
            Packet::ControlQuad8(pkt::ControlQuad8 {
                roll: 0,
                pitch: 0,
                yaw: 0,
                throttle: 0,
            }),
            Packet::Command(pkt::Command {
                command_type: CommandType::FlightEvent.raw(),
                option: 0x11,
            }),
            Packet::Command(pkt::Command {
                command_type: CommandType::Stop.raw(),
                option: 0,
            }),
            Packet::Command(pkt::Command {
                command_type: CommandType::ControlSpeed.raw(),
                option: 3,
            }),
            Packet::Trim(pkt::Trim {
                roll: 1,
                pitch: 0,
                yaw: 0,
                throttle: 0,
            }),
            Packet::Motor(pkt::Motor {
                motor: [pkt::MotorBlock { value: 100 }; 4],
            }),
            Packet::MotorSingle(pkt::MotorSingle {
                target: 0,
                value: 100,
            }),
            Packet::ControlPosition(pkt::ControlPosition {
                position_x: 1.0,
                position_y: 0.0,
                position_z: 0.0,
                velocity: 0.5,
                heading: 0,
                rotational_velocity: 0,
            }),
        ];
        for p in flight {
            for to in [DeviceType::Controller, DeviceType::Drone] {
                let f = p.to_frame(DeviceType::Base, to);
                assert!(check(&f).is_err(), "{} to {to:?} passed", p.name());
            }
        }
        // allowed packets addressed to the drone are refused too (only the
        // Information probe may go there)
        for p in every_safe_packet() {
            let mut f = encode(&p).unwrap();
            f.to = DeviceType::Drone.raw();
            let probe = p == SafePacket::Request(DataType::Information);
            assert_eq!(check(&f).is_ok(), probe, "{p:?} to the drone");
        }
    }
}
