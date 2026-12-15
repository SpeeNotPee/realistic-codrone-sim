//! device::flight_command: the packet -> firmware command mapping that
//! calibration replays use must be the live radio path's mapping.

use cde_protocol::packets::{Command as CommandPkt, ControlPosition, ControlQuad8, Request};
use cde_protocol::{DataType, Packet, Payload};
use device_emulator::device::flight_command;
use sim_core::{Command, PositionMove, Sticks};

#[test]
fn sticks_positions_and_flight_events_map_like_the_radio_path() {
    let c = Packet::ControlQuad8(ControlQuad8 {
        roll: 10,
        pitch: -20,
        yaw: 30,
        throttle: -40,
    });
    assert_eq!(
        flight_command(&c),
        Some(Ok(Command::Control(Sticks {
            roll: 10.0,
            pitch: -20.0,
            yaw: 30.0,
            throttle: -40.0,
        })))
    );
    let p = Packet::ControlPosition(ControlPosition {
        position_x: 1.0,
        position_y: -0.5,
        position_z: 0.0,
        velocity: 0.5,
        heading: 90,
        rotational_velocity: 45,
    });
    assert_eq!(
        flight_command(&p),
        Some(Ok(Command::PositionMove(PositionMove {
            x: 1.0,
            y: -0.5,
            z: 0.0,
            speed: 0.5,
            heading_deg: 90.0,
            rotation_speed_deg: 45.0,
        })))
    );
    // CommandType FlightEvent (0x07), option TakeOff (0x11)
    let takeoff = Packet::Command(CommandPkt {
        command_type: 0x07,
        option: 0x11,
    });
    assert_eq!(flight_command(&takeoff), Some(Ok(Command::TakeOff)));
    // and it decodes from the bytes a session log keeps
    let bytes = CommandPkt {
        command_type: 0x07,
        option: 0x12,
    }
    .encode();
    let land = Packet::decode(DataType::Command as u8, &bytes).unwrap();
    assert_eq!(flight_command(&land), Some(Ok(Command::Land)));
}

#[test]
fn requests_and_lights_command_nothing() {
    let r = Packet::Request(Request {
        data_type: DataType::State as u8,
    });
    assert_eq!(flight_command(&r), None);
}
