//! `Packet`: every payload layout the library uses, tagged with its DataType.
//! the `packets!` table below is the single source for decoding: a frame's
//! data type plus payload length picks the layout. data types the library
//! knows but never fills in (Update, Battle, Navigation*, ...) and values it
//! doesn't know at all come out as `Packet::Raw` with the bytes kept, so the
//! emulator can log them loudly instead of dropping them.

use std::fmt;

use crate::frame::Frame;
use crate::ids::{DataType, DeviceType};
use crate::packets::*;
use crate::wire::{FieldValue, Payload};

/// one row of the layout table
#[derive(Clone, Copy)]
pub struct Layout {
    /// the Packet variant name
    pub name: &'static str,
    pub data_type: DataType,
    pub min_len: usize,
    pub max_len: usize,
    pub decode: fn(&[u8]) -> Option<Packet>,
}

impl fmt::Debug for Layout {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{} ({:?}, {}..={} bytes)",
            self.name, self.data_type, self.min_len, self.max_len
        )
    }
}

/// a payload that didn't fit any layout of its (known) data type
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DecodeError {
    BadPayload { data_type: DataType, length: usize },
}

impl fmt::Display for DecodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            DecodeError::BadPayload { data_type, length } => write!(
                f,
                "{} payload of {length} bytes fits none of its layouts",
                data_type.name()
            ),
        }
    }
}

impl std::error::Error for DecodeError {}

// builds the Packet enum and the LAYOUTS table from one list
macro_rules! packets {
    ( $( $variant:ident ( $ty:ty ) = $dt:ident ),* $(,)? ) => {
        /// a decoded payload. see the table in packet.rs for which data type
        /// and length gives which variant
        #[derive(Debug, Clone, PartialEq)]
        pub enum Packet {
            $( $variant($ty), )*
            /// unknown data type, or one with no layout: bytes kept as they came
            Raw { data_type: u8, payload: Vec<u8> },
        }

        /// every typed layout, in table order
        pub const LAYOUTS: &[Layout] = &[
            $(
                Layout {
                    name: stringify!($variant),
                    data_type: DataType::$dt,
                    min_len: <$ty as Payload>::MIN_LEN,
                    max_len: <$ty as Payload>::MAX_LEN,
                    decode: |p| <$ty as Payload>::decode(p).map(Packet::$variant),
                },
            )*
        ];

        impl Packet {
            /// the header data type byte for this packet
            pub fn data_type(&self) -> u8 {
                match self {
                    $( Packet::$variant(_) => DataType::$dt.raw(), )*
                    Packet::Raw { data_type, .. } => *data_type,
                }
            }

            /// variant name, for logs
            pub fn name(&self) -> &'static str {
                match self {
                    $( Packet::$variant(_) => stringify!($variant), )*
                    Packet::Raw { .. } => "Raw",
                }
            }

            /// payload bytes (no header, no crc)
            pub fn encode(&self) -> Vec<u8> {
                match self {
                    $( Packet::$variant(p) => p.encode(), )*
                    Packet::Raw { payload, .. } => payload.clone(),
                }
            }

            /// (name, value) for each field, for logs and fixture checks
            pub fn fields(&self) -> Vec<(&'static str, FieldValue)> {
                match self {
                    $( Packet::$variant(p) => p.fields(), )*
                    Packet::Raw { payload, .. } => {
                        vec![("payload", FieldValue::Bytes(payload.clone()))]
                    }
                }
            }
        }
    };
}

packets! {
    Ping(Ping) = Ping,
    Ack(Ack) = Ack,
    Error(Error) = Error,
    Request(Request) = Request,
    RequestOption(RequestOption) = Request,
    Message(Message) = Message,
    Address(Address) = Address,
    Information(Information) = Information,
    UpdateLocation(UpdateLocation) = UpdateLocation,
    SystemInformation(SystemInformation) = SystemInformation,
    Registration(RegistrationInformation) = Registration,
    Monitor(Monitor) = Monitor,
    ControlQuad8(ControlQuad8) = Control,
    ControlQuad8AndRequestData(ControlQuad8AndRequestData) = Control,
    ControlPosition16(ControlPosition16) = Control,
    ControlPosition(ControlPosition) = Control,
    Command(Command) = Command,
    CommandLightEvent(CommandLightEvent) = Command,
    CommandLightEventColors(CommandLightEventColors) = Command,
    CommandLightEventColor(CommandLightEventColor) = Command,
    Pairing(Pairing) = Pairing,
    PairingCdep(PairingCdep) = Pairing,
    Rssi(Rssi) = Rssi,
    CpuId(CpuId) = CpuId,
    LightManual(LightManual) = LightManual,
    LightMode(LightMode) = LightMode,
    LightModeColors(LightModeColors) = LightMode,
    LightModeColor(LightModeColor) = LightMode,
    LightEvent(LightEvent) = LightEvent,
    LightEventColors(LightEventColors) = LightEvent,
    LightEventColor(LightEventColor) = LightEvent,
    LightDefaultColor(LightModeColor) = LightDefault,
    LightRainbow(LightRainbow) = LedRainbow,
    LightFlicker(LightFlicker) = LedFlicker,
    LightRandom(LightRandom) = LedRandom,
    LightIndividual(LightIndividual) = LedIndividual,
    RawMotion(RawMotion) = RawMotion,
    RawFlow(RawFlow) = RawFlow,
    State(State) = State,
    Attitude(Attitude) = Attitude,
    Position(Position) = Position,
    Altitude(Altitude) = Altitude,
    Motion(Motion) = Motion,
    Range(Range) = Range,
    Flow(Flow) = Flow,
    Count(Count) = Count,
    Bias(Bias) = Bias,
    Trim(Trim) = Trim,
    Weight(Weight) = Weight,
    LostConnection(LostConnection) = LostConnection,
    Motor(Motor) = Motor,
    MotorSingle(MotorSingle) = MotorSingle,
    Buzzer(Buzzer) = Buzzer,
    Vibrator(Vibrator) = Vibrator,
    Button(Button) = Button,
    Joystick(Joystick) = Joystick,
    DisplayClearAll(DisplayClearAll) = DisplayClear,
    DisplayClear(DisplayClear) = DisplayClear,
    DisplayInvert(DisplayInvert) = DisplayInvert,
    DisplayDrawPoint(DisplayDrawPoint) = DisplayDrawPoint,
    DisplayDrawLine(DisplayDrawLine) = DisplayDrawLine,
    DisplayDrawRect(DisplayDrawRect) = DisplayDrawRect,
    DisplayDrawCircle(DisplayDrawCircle) = DisplayDrawCircle,
    DisplayDrawString(DisplayDrawString) = DisplayDrawString,
    DisplayDrawStringAlign(DisplayDrawStringAlign) = DisplayDrawStringAlign,
    DisplayImage(DisplayImage) = DisplayDrawImage,
    CardClassify(CardClassify) = CardClassify,
    CardRange(CardRange) = CardRange,
    CardRaw(CardRaw) = CardRaw,
    CardColor(CardColor) = CardColor,
    CardList(CardList) = CardList,
    CardFunctionList(CardList) = CardFunctionList,
    InformationAssembledForController(InformationAssembledForController) = InformationAssembledForController,
    InformationAssembledForEntry(InformationAssembledForEntry) = InformationAssembledForEntry,
}

impl Packet {
    /// picks the layout from the data type and payload length.
    /// unknown data types and ones without a layout give Raw, a known data
    /// type whose payload fits none of its layouts is an error
    pub fn decode(data_type: u8, payload: &[u8]) -> Result<Packet, DecodeError> {
        let raw = || Packet::Raw {
            data_type,
            payload: payload.to_vec(),
        };
        let Some(dt) = DataType::from_raw(data_type) else {
            return Ok(raw());
        };
        if !Packet::has_layout(dt) {
            return Ok(raw());
        }
        LAYOUTS
            .iter()
            .filter(|l| l.data_type == dt)
            .find_map(|l| (l.decode)(payload))
            .ok_or(DecodeError::BadPayload {
                data_type: dt,
                length: payload.len(),
            })
    }

    /// true if this data type has at least one typed layout
    pub fn has_layout(data_type: DataType) -> bool {
        LAYOUTS.iter().any(|l| l.data_type == data_type)
    }

    /// wraps the payload in a frame with these ids
    pub fn to_frame(&self, from: DeviceType, to: DeviceType) -> Frame {
        Frame {
            data_type: self.data_type(),
            from: from.raw(),
            to: to.raw(),
            payload: self.encode(),
        }
    }
}

impl Frame {
    /// decodes the payload, see Packet::decode
    pub fn packet(&self) -> Result<Packet, DecodeError> {
        Packet::decode(self.data_type, &self.payload)
    }
}
