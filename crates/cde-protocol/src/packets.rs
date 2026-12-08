//! payload layouts, one struct per codrone_edu protocol.py class. field
//! names are the library's in snake_case, field types are the exact wire
//! types. fields that are enums or bools in the library stay plain integers
//! here, so every byte pattern decodes and encodes back unchanged; enums.rs
//! has the meaning of the values. units are in docs/protocol.md.

use crate::wire::{FieldValue, Payload, Reader, Wire};

// ---------------------------------------------------------------- pieces

wire_struct! {
    /// one rgb colour
    Color { r: u8, g: u8, b: u8 }
}

wire_struct! {
    /// firmware version inside Information
    Version { build: u16, minor: u8, major: u8 }
}

wire_struct! {
    /// one stick inside Joystick
    JoystickBlock {
        /// -100..100
        x: i8,
        /// -100..100
        y: i8,
        /// JoystickDirection
        direction: u8,
        /// JoystickEvent
        event: u8,
    }
}

wire_struct! {
    /// one motor value inside Motor
    MotorBlock { value: i16 }
}

// ---------------------------------------------------------------- common

wire_struct! {
    /// Ping 0x01, the library always sends 0
    Ping { system_time: u64 }
}

wire_struct! {
    /// Ack 0x02
    Ack { system_time: u64, data_type: u8, crc16: u16 }
}

wire_struct! {
    /// Error 0x03, both fields are bit flags (enums.rs error_sensor / error_state)
    Error { system_time: u64, error_flags_for_sensor: u32, error_flags_for_state: u32 }
}

wire_struct! {
    /// Request 0x04: "send me a packet of this DataType"
    Request { data_type: u8 }
}

wire_struct! {
    /// Request 0x04 with an option word, never sent by the library
    RequestOption { data_type: u8, option: u32 }
}

wire_tail_struct! {
    /// Message 0x05: ascii text
    Message { ..message: [0, usize::MAX] }
}

/// Address 0x06: 16 bytes on the standard edu, 5 bytes on the jrotc edition
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Address {
    pub address: Vec<u8>,
}

impl Payload for Address {
    const MIN_LEN: usize = 5;
    const MAX_LEN: usize = 16;

    fn encode(&self) -> Vec<u8> {
        self.address.clone()
    }

    fn decode(payload: &[u8]) -> Option<Address> {
        matches!(payload.len(), 5 | 16).then(|| Address {
            address: payload.to_vec(),
        })
    }

    fn fields(&self) -> Vec<(&'static str, FieldValue)> {
        vec![("address", FieldValue::Bytes(self.address.clone()))]
    }
}

wire_struct! {
    /// Information 0x07
    Information {
        /// ModeUpdate
        mode_update: u8,
        /// model_number consts, byte 1 (>> 8) is the DeviceType
        model_number: u32,
        version: Version,
        year: u16,
        month: u8,
        day: u8,
    }
}

wire_struct! {
    /// UpdateLocation 0x09
    UpdateLocation { index_block_next: u16 }
}

wire_struct! {
    /// SystemInformation 0x0C (library spells these without an underscore)
    SystemInformation { crc32bootloader: u32, crc32application: u32 }
}

wire_struct! {
    /// Registration 0x0D
    RegistrationInformation {
        address: [u8; 16],
        year: u16,
        month: u8,
        key: u8,
        /// bool
        flag_valid: u8,
    }
}

wire_struct! {
    /// CpuID 0x1E
    CpuId { cpu_id: [u8; 12] }
}

wire_struct! {
    /// Pairing 0x12, classic edu layout
    Pairing {
        address0: u16,
        address1: u16,
        address2: u16,
        scramble: u8,
        channel0: u8,
        channel1: u8,
        channel2: u8,
        channel3: u8,
    }
}

wire_struct! {
    /// Pairing 0x12, CoDrone EDU Plus layout (library class PairingCDEP)
    PairingCdep {
        /// DeviceType
        connector_device_type: u8,
        address: [u8; 5],
        channel_array: [u8; 8],
    }
}

wire_struct! {
    /// Rssi 0x13, dBm. the Plus reuses this slot as an unsigned ResponseRate
    Rssi { rssi: i8 }
}

/// Monitor 0x0F: debug values. a header type byte picks one of three
/// sub headers, then raw values follow (the library reads them as f32)
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Monitor {
    /// MonitorHeaderType: 0 no time, 1 u32 time, 2 u64 time
    pub header_type: u8,
    pub system_time: u64,
    /// MonitorDataType of the values
    pub monitor_data_type: u8,
    /// first slot the values go into
    pub index: u8,
    pub data: Vec<u8>,
}

impl Monitor {
    fn time_size(header_type: u8) -> Option<usize> {
        match header_type {
            0 => Some(0),
            1 => Some(4),
            2 => Some(8),
            _ => None,
        }
    }
}

impl Payload for Monitor {
    const MIN_LEN: usize = 3;
    const MAX_LEN: usize = usize::MAX;

    fn encode(&self) -> Vec<u8> {
        let mut out = vec![self.header_type];
        let time = self.system_time.to_le_bytes();
        let time_size = Monitor::time_size(self.header_type).unwrap_or(0);
        out.extend_from_slice(&time[..time_size]);
        out.push(self.monitor_data_type);
        out.push(self.index);
        out.extend_from_slice(&self.data);
        out
    }

    fn decode(payload: &[u8]) -> Option<Monitor> {
        let mut r = Reader::new(payload);
        let header_type = u8::take(&mut r)?;
        let system_time = match Monitor::time_size(header_type)? {
            0 => 0,
            4 => u32::take(&mut r)? as u64,
            _ => u64::take(&mut r)?,
        };
        Some(Monitor {
            header_type,
            system_time,
            monitor_data_type: u8::take(&mut r)?,
            index: u8::take(&mut r)?,
            data: r.rest().to_vec(),
        })
    }

    fn fields(&self) -> Vec<(&'static str, FieldValue)> {
        vec![
            ("header_type", self.header_type.to_field()),
            ("system_time", self.system_time.to_field()),
            ("monitor_data_type", self.monitor_data_type.to_field()),
            ("index", self.index.to_field()),
            ("data", FieldValue::Bytes(self.data.clone())),
        ]
    }
}

// ---------------------------------------------------------------- commands

wire_struct! {
    /// Command 0x11: CommandType plus one option byte
    Command {
        /// CommandType
        command_type: u8,
        option: u8,
    }
}

wire_struct! {
    /// light event, used inside LightEvent* and CommandLightEvent*
    LightEvent {
        /// LightModeDrone or LightModeController value
        event: u8,
        interval: u16,
        repeat: u8,
    }
}

wire_struct! {
    /// Command 0x11 with a light event
    CommandLightEvent { command: Command, event: LightEvent }
}

wire_struct! {
    /// Command 0x11 with a light event and colour
    CommandLightEventColor { command: Command, event: LightEvent, color: Color }
}

wire_struct! {
    /// Command 0x11 with a light event and a named colour
    CommandLightEventColors {
        command: Command,
        event: LightEvent,
        /// Colors index (css colour names, 0..140)
        colors: u8,
    }
}

// ---------------------------------------------------------------- control

wire_struct! {
    /// Control 0x10, 4 bytes: sticks, each -100..100
    ControlQuad8 { roll: i8, pitch: i8, yaw: i8, throttle: i8 }
}

wire_struct! {
    /// Control 0x10, 5 bytes: sticks plus a DataType to send back. never sent by the library
    ControlQuad8AndRequestData { roll: i8, pitch: i8, yaw: i8, throttle: i8, data_type: u8 }
}

wire_struct! {
    /// Control 0x10, 12 bytes: integer position move. never sent by the library
    ControlPosition16 {
        position_x: i16,
        position_y: i16,
        position_z: i16,
        velocity: i16,
        heading: i16,
        rotational_velocity: i16,
    }
}

wire_struct! {
    /// Control 0x10, 20 bytes: relative position move (sendControlPosition)
    ControlPosition {
        /// m, forward
        position_x: f32,
        /// m, left
        position_y: f32,
        /// m, up
        position_z: f32,
        /// m/s
        velocity: f32,
        /// deg, left positive
        heading: i16,
        /// deg/s
        rotational_velocity: i16,
    }
}

// ---------------------------------------------------------------- lights

wire_struct! {
    /// LightManual 0x20
    LightManual {
        /// LightFlags bits
        flags: u16,
        brightness: u8,
    }
}

wire_struct! {
    /// LightMode 0x21, 3 bytes, also the head of LightModeColor(s)
    LightMode {
        /// LightModeDrone or LightModeController
        mode: u8,
        /// the library puts brightness in here for "hold" modes
        interval: u16,
    }
}

wire_struct! {
    /// LightMode 0x21 or LightDefault 0x23, 6 bytes
    LightModeColor { mode: LightMode, color: Color }
}

wire_struct! {
    /// LightMode 0x21, 4 bytes, named colour
    LightModeColors {
        mode: LightMode,
        /// Colors index
        colors: u8,
    }
}

wire_struct! {
    /// LightEvent 0x22, 7 bytes
    LightEventColor { event: LightEvent, color: Color }
}

wire_struct! {
    /// LightEvent 0x22, 5 bytes, named colour
    LightEventColors {
        event: LightEvent,
        /// Colors index
        colors: u8,
    }
}

wire_struct! {
    /// LED_rainbow 0x24 (Plus packet, no library sender)
    LightRainbow { color: Color, interval: u16 }
}

wire_struct! {
    /// LED_flicker 0x25 (Plus packet, no library sender)
    LightFlicker { color: Color, interval: u16 }
}

wire_struct! {
    /// LED_random 0x26 (Plus packet, no library sender)
    LightRandom { color: Color, interval: u16 }
}

wire_struct! {
    /// LED_individual 0x27 (Plus packet, no library sender)
    LightIndividual { colors: [Color; 5], interval: u16 }
}

// ---------------------------------------------------------------- display

wire_struct! {
    /// DisplayClear 0x80, 1 byte: whole screen
    DisplayClearAll {
        /// DisplayPixel
        pixel: u8,
    }
}

wire_struct! {
    /// DisplayClear 0x80, 9 bytes: a rectangle
    DisplayClear { x: i16, y: i16, width: i16, height: i16, pixel: u8 }
}

wire_struct! {
    /// DisplayInvert 0x81
    DisplayInvert { x: i16, y: i16, width: i16, height: i16 }
}

wire_struct! {
    /// DisplayDrawPoint 0x82
    DisplayDrawPoint { x: i16, y: i16, pixel: u8 }
}

wire_struct! {
    /// DisplayDrawLine 0x83
    DisplayDrawLine {
        x1: i16,
        y1: i16,
        x2: i16,
        y2: i16,
        pixel: u8,
        /// DisplayLine
        line: u8,
    }
}

wire_struct! {
    /// DisplayDrawRect 0x84
    DisplayDrawRect {
        x: i16,
        y: i16,
        width: i16,
        height: i16,
        pixel: u8,
        /// bool
        flag_fill: u8,
        line: u8,
    }
}

wire_struct! {
    /// DisplayDrawCircle 0x85
    DisplayDrawCircle {
        x: i16,
        y: i16,
        radius: i16,
        pixel: u8,
        /// bool
        flag_fill: u8,
    }
}

wire_tail_struct! {
    /// DisplayDrawString 0x86, message is ascii text
    DisplayDrawString {
        x: i16,
        y: i16,
        /// DisplayFont
        font: u8,
        pixel: u8,
        ..message: [0, usize::MAX],
    }
}

wire_tail_struct! {
    /// DisplayDrawStringAlign 0x87
    DisplayDrawStringAlign {
        x_start: i16,
        x_end: i16,
        y: i16,
        /// DisplayAlign
        align: u8,
        font: u8,
        pixel: u8,
        ..message: [0, usize::MAX],
    }
}

wire_tail_struct! {
    /// DisplayDrawImage 0x88 (library class DisplayImage, no library sender)
    DisplayImage {
        x: i16,
        y: i16,
        width: i16,
        height: i16,
        ..image: [0, usize::MAX],
    }
}

// ---------------------------------------------------------------- devices

wire_struct! {
    /// Buzzer 0x62
    Buzzer {
        /// BuzzerMode
        mode: u8,
        /// hz, or a BuzzerScale note index
        value: u16,
        /// ms, 65535 = until stopped
        time: u16,
    }
}

wire_struct! {
    /// Vibrator 0x63, times in ms
    Vibrator {
        /// VibratorMode
        mode: u8,
        on: u16,
        off: u16,
        total: u16,
    }
}

wire_struct! {
    /// Button 0x70, pushed by the controller
    Button {
        /// button flag bits (enums.rs button)
        button: u16,
        /// ButtonEvent
        event: u8,
    }
}

wire_struct! {
    /// Joystick 0x71
    Joystick { left: JoystickBlock, right: JoystickBlock }
}

wire_struct! {
    /// Motor 0x60, order front right, rear right, rear left, front left
    Motor { motor: [MotorBlock; 4] }
}

wire_struct! {
    /// MotorSingle 0x61
    MotorSingle {
        /// MotorPart index
        target: u8,
        value: i16,
    }
}

// ---------------------------------------------------------------- sensors

wire_struct! {
    /// RawMotion 0x30
    RawMotion {
        accel_x: i16,
        accel_y: i16,
        accel_z: i16,
        gyro_roll: i16,
        gyro_pitch: i16,
        gyro_yaw: i16,
    }
}

wire_struct! {
    /// RawFlow 0x31, m
    RawFlow { x: f32, y: f32 }
}

wire_struct! {
    /// Flow 0x46 (library class unusable, never requested)
    Flow { x: f32, y: f32, z: f32 }
}

wire_struct! {
    /// State 0x40
    State {
        /// ModeSystem
        mode_system: u8,
        /// ModeFlight
        mode_flight: u8,
        /// ModeControlFlight
        mode_control_flight: u8,
        /// ModeMovement
        mode_movement: u8,
        /// Headless
        headless: u8,
        /// speed level 1..3
        control_speed: u8,
        /// SensorOrientation
        sensor_orientation: u8,
        /// percent 0..100
        battery: u8,
    }
}

wire_struct! {
    /// Attitude 0x41, deg
    Attitude { roll: i16, pitch: i16, yaw: i16 }
}

wire_struct! {
    /// Position 0x42, m, frame fixed at takeoff (x forward, y left, z up)
    Position { x: f32, y: f32, z: f32 }
}

wire_struct! {
    /// Altitude 0x43
    Altitude {
        /// deg C
        temperature: f32,
        /// Pa
        pressure: f32,
        /// m above sea level, from pressure
        altitude: f32,
        /// m, from the bottom range sensor
        range_height: f32,
    }
}

wire_struct! {
    /// Motion 0x44: accel in m/s^2 x10, gyro in deg/s, angles in deg
    Motion {
        accel_x: i16,
        accel_y: i16,
        accel_z: i16,
        gyro_roll: i16,
        gyro_pitch: i16,
        gyro_yaw: i16,
        angle_roll: i16,
        angle_pitch: i16,
        angle_yaw: i16,
    }
}

wire_struct! {
    /// Range 0x45, mm. the edu only has front and bottom
    Range { left: i16, front: i16, right: i16, rear: i16, top: i16, bottom: i16 }
}

wire_struct! {
    /// Trim 0x52, sent by set_trim and asked for by get_trim_data
    Trim { roll: i16, pitch: i16, yaw: i16, throttle: i16 }
}

wire_struct! {
    /// Count 0x50
    Count {
        /// s
        time_system: u32,
        /// s
        time_flight: u32,
        count_take_off: u16,
        count_landing: u16,
        count_accident: u16,
    }
}

wire_struct! {
    /// Bias 0x51
    Bias {
        accel_x: i16,
        accel_y: i16,
        accel_z: i16,
        gyro_roll: i16,
        gyro_pitch: i16,
        gyro_yaw: i16,
    }
}

wire_struct! {
    /// Weight 0x53
    Weight { weight: f32 }
}

wire_struct! {
    /// LostConnection 0x54, ms
    LostConnection { time_neutral: u16, time_landing: u16, time_stop: u32 }
}

wire_struct! {
    /// InformationAssembledForController 0xA0
    InformationAssembledForController {
        angle_roll: i16,
        angle_pitch: i16,
        angle_yaw: i16,
        rpm: u16,
        position_x: i16,
        position_y: i16,
        position_z: i16,
        speed_x: i8,
        speed_y: i8,
        range_height: u8,
        rssi: i8,
    }
}

wire_struct! {
    /// InformationAssembledForEntry 0xA1
    InformationAssembledForEntry {
        angle_roll: i16,
        angle_pitch: i16,
        angle_yaw: i16,
        position_x: i16,
        position_y: i16,
        position_z: i16,
        range_height: i16,
        altitude: f32,
    }
}

// ---------------------------------------------------------------- cards

wire_struct! {
    /// CardClassify 0x90
    CardClassify { index: i8, cc: [[[i8; 2]; 3]; 6], l: [i8; 2] }
}

wire_struct! {
    /// CardRange 0x91
    CardRange { range: [[[i16; 2]; 3]; 2] }
}

wire_struct! {
    /// CardRaw 0x92
    CardRaw { rgb_raw: [[i16; 3]; 2] }
}

wire_struct! {
    /// CardColor 0x93: front and rear colour sensor
    CardColor {
        /// [front, rear] x [h 0..360, s, v, l 0..100]
        hsvl: [[i16; 4]; 2],
        /// CardColorIndex for front and rear
        color: [u8; 2],
        /// Card: high nibble front colour, low nibble rear
        card: u8,
    }
}

wire_tail_struct! {
    /// CardList 0x94 and CardFunctionList 0x95. the library sends 12 cards
    /// but parses anything from 1 to 12
    CardList {
        index: u8,
        size: u8,
        card_index: u8,
        ..card: [1, 12],
    }
}
