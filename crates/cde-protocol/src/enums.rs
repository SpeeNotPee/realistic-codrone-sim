//! protocol enums and bit flags with their wire values, from codrone_edu 2.11
//! (system.py and protocol.py). packet structs keep these as plain integers;
//! use `from_raw()` to read them and `raw()` / `as u8` to fill them in.
//!
//! careful when answering the library: its parsers turn some of these bytes
//! back into python enums and a value it doesn't know raises inside the
//! receive thread, which stops all further receiving. only send values listed
//! here (docs/protocol.md, "values the library must recognise").

wire_enum! {
    /// Command.command_type
    CommandType: u8 {
        None = 0x00,
        /// motors off now (emergency_stop / stop_motors)
        Stop = 0x01,
        /// option: ModeControlFlight
        ModeControlFlight = 0x02,
        /// option: Headless
        Headless = 0x03,
        /// option: speed level 1..3
        ControlSpeed = 0x04,
        /// gyro bias reset (also clears trim)
        ClearBias = 0x05,
        ClearTrim = 0x06,
        /// option: FlightEvent
        FlightEvent = 0x07,
        SetDefault = 0x08,
        /// option: 0 off, 1 on
        Backlight = 0x09,
        /// option: ModeController (0x10 remote control, 0x80 link)
        ModeController = 0x0A,
        /// option: 0 client, 1 server, 2 start pairing
        Link = 0x0B,
        LoadDefaultColor = 0x0C,
        Trim = 0x0D,
        ClearCounter = 0xA0,
        NavigationTargetClear = 0xE0,
        NavigationStart = 0xE1,
        NavigationPause = 0xE2,
        NavigationRestart = 0xE3,
        NavigationStop = 0xE4,
        NavigationNext = 0xE5,
        NavigationReturnToHome = 0xE6,
        GpsRtkBase = 0xEA,
        GpsRtkRover = 0xEB,
        ModeTest = 0xF0,
        ResetTimeCount = 0xFC,
        RfChannel = 0xFD,
        RfModulate = 0xFE,
        EndOfType = 0xFF,
    }
}

wire_enum! {
    /// State.mode_system
    ModeSystem: u8 {
        None = 0x00,
        Boot = 0x10,
        Start = 0x11,
        Running = 0x12,
        ReadyToReset = 0x13,
        Error = 0xA0,
        EndOfType = 0x06,
    }
}

wire_enum! {
    /// State.mode_flight
    ModeFlight: u8 {
        None = 0x00,
        Ready = 0x10,
        Start = 0x11,
        TakeOff = 0x12,
        Flight = 0x13,
        Landing = 0x14,
        Flip = 0x15,
        Reverse = 0x16,
        Stop = 0x20,
        Accident = 0x30,
        Error = 0x31,
        Test = 0x40,
        EndOfType = 0x41,
    }
}

wire_enum! {
    /// State.mode_control_flight and the ModeControlFlight command option
    ModeControlFlight: u8 {
        None = 0x00,
        /// roll/pitch are angles, throttle/yaw rates
        Attitude = 0x10,
        /// all sticks are velocities, the library picks this on pair()
        Position = 0x11,
        Manual = 0x12,
        Rate = 0x13,
        Function = 0x14,
        BirdWing = 0x15,
        FixedWing = 0x16,
        EndOfType = 0x17,
    }
}

wire_enum! {
    /// State.mode_movement
    ModeMovement: u8 {
        None = 0x00,
        Ready = 0x01,
        Hovering = 0x02,
        /// move_* functions resend until they see this
        Moving = 0x03,
        ReturnHome = 0x04,
        EndOfType = 0x05,
    }
}

wire_enum! {
    /// option of CommandType::FlightEvent
    FlightEvent: u8 {
        None = 0x00,
        Stop = 0x10,
        TakeOff = 0x11,
        Landing = 0x12,
        Reverse = 0x13,
        FlipFront = 0x14,
        FlipRear = 0x15,
        FlipLeft = 0x16,
        FlipRight = 0x17,
        Return = 0x18,
        Shot = 0x90,
        UnderAttack = 0x91,
        ResetHeading = 0xA0,
        EndOfType = 0xA1,
    }
}

wire_enum! {
    /// State.headless and the Headless command option
    Headless: u8 {
        None = 0x00,
        Headless = 0x01,
        /// the library picks this on pair()
        Normal = 0x02,
        EndOfType = 0x03,
    }
}

wire_enum! {
    /// State.sensor_orientation
    SensorOrientation: u8 {
        None = 0x00,
        Normal = 0x01,
        ReverseStart = 0x02,
        Reversed = 0x03,
        EndOfType = 0x04,
    }
}

wire_enum! {
    /// option of CommandType::ModeController
    ModeController: u8 {
        None = 0x00,
        /// normal remote control
        Control = 0x10,
        Setup = 0x11,
        /// pc link: the controller relays usb packets
        Link = 0x80,
        Error = 0xA0,
        EndOfType = 0xA1,
    }
}

wire_enum! {
    /// Information.mode_update
    ModeUpdate: u8 {
        None = 0x00,
        Ready = 0x01,
        Update = 0x02,
        Complete = 0x03,
        Failed = 0x04,
        NotAvailable = 0x05,
        RunApplication = 0x06,
        NotRegistered = 0x07,
        EndOfType = 0x08,
    }
}

wire_enum! {
    /// light modes for the drone (LightMode.mode, LightEvent.event)
    LightModeDrone: u8 {
        None = 0x00,
        RearNone = 0x10,
        RearManual = 0x11,
        RearHold = 0x12,
        RearFlicker = 0x13,
        RearFlickerDouble = 0x14,
        RearDimming = 0x15,
        RearSunrise = 0x16,
        RearSunset = 0x17,
        BodyNone = 0x20,
        BodyManual = 0x21,
        /// set_drone_LED
        BodyHold = 0x22,
        /// "blink"
        BodyFlicker = 0x23,
        /// "double_blink"
        BodyFlickerDouble = 0x24,
        /// "dimming"
        BodyDimming = 0x25,
        /// "fade_in"
        BodySunrise = 0x26,
        /// "fade_out"
        BodySunset = 0x27,
        /// "rainbow"
        BodyRainbow = 0x28,
        BodyRainbow2 = 0x29,
        ANone = 0x30,
        AManual = 0x31,
        AHold = 0x32,
        AFlicker = 0x33,
        AFlickerDouble = 0x34,
        ADimming = 0x35,
        ASunrise = 0x36,
        ASunset = 0x37,
        BNone = 0x40,
        BManual = 0x41,
        BHold = 0x42,
        BFlicker = 0x43,
        BFlickerDouble = 0x44,
        BDimming = 0x45,
        BSunrise = 0x46,
        BSunset = 0x47,
        EndOfType = 0x60,
    }
}

wire_enum! {
    /// light modes for the controller. same numbers as the drone body modes,
    /// the header's `to` byte says which device is meant
    LightModeController: u8 {
        None = 0x00,
        BodyNone = 0x20,
        BodyManual = 0x21,
        BodyHold = 0x22,
        BodyFlicker = 0x23,
        BodyFlickerDouble = 0x24,
        BodyDimming = 0x25,
        BodySunrise = 0x26,
        BodySunset = 0x27,
        BodyRainbow = 0x28,
        BodyRainbow2 = 0x29,
        EndOfType = 0x30,
    }
}

wire_enum! {
    /// Buzzer.mode
    BuzzerMode: u8 {
        Stop = 0,
        Mute = 1,
        MuteReserve = 2,
        /// value is a BuzzerScale note index
        Scale = 3,
        ScaleReserve = 4,
        /// value is a frequency in hz
        Hz = 5,
        HzReserve = 6,
        EndOfType = 7,
    }
}

wire_enum! {
    /// Vibrator.mode
    VibratorMode: u8 {
        Stop = 0,
        /// library spelling
        Instantally = 1,
        Continually = 2,
        EndOfType = 3,
    }
}

wire_enum! {
    /// pixel colour for display packets
    DisplayPixel: u8 {
        Black = 0x00,
        White = 0x01,
        Inverse = 0x02,
        Outline = 0x03,
    }
}

wire_enum! {
    DisplayFont: u8 {
        LiberationMono5x8 = 0x00,
        LiberationMono10x16 = 0x01,
    }
}

wire_enum! {
    DisplayAlign: u8 {
        Left = 0x00,
        Center = 0x01,
        Right = 0x02,
    }
}

wire_enum! {
    DisplayLine: u8 {
        Solid = 0x00,
        Dotted = 0x01,
        Dashed = 0x02,
    }
}

wire_enum! {
    /// Button.event
    ButtonEvent: u8 {
        None = 0x00,
        /// pressed
        Down = 0x01,
        /// still held (repeats)
        Press = 0x02,
        /// released
        Up = 0x03,
        EndContinuePress = 0x04,
    }
}

wire_enum! {
    /// JoystickBlock.direction: high nibble vertical, low nibble horizontal
    JoystickDirection: u8 {
        None = 0x00,
        VT = 0x10,
        VM = 0x20,
        VB = 0x40,
        HL = 0x01,
        HM = 0x02,
        HR = 0x04,
        TL = 0x11,
        TM = 0x12,
        TR = 0x14,
        ML = 0x21,
        CN = 0x22,
        MR = 0x24,
        BL = 0x41,
        BM = 0x42,
        BR = 0x44,
    }
}

wire_enum! {
    /// JoystickBlock.event
    JoystickEvent: u8 {
        None = 0,
        In = 1,
        Stay = 2,
        Out = 3,
        EndOfType = 4,
    }
}

wire_enum! {
    /// Monitor.header_type
    MonitorHeaderType: u8 {
        Monitor0 = 0x00,
        Monitor4 = 0x01,
        Monitor8 = 0x02,
        EndOfType = 0x03,
    }
}

wire_enum! {
    /// Monitor.monitor_data_type
    MonitorDataType: u8 {
        U8 = 0x00,
        S8 = 0x01,
        U16 = 0x02,
        S16 = 0x03,
        U32 = 0x04,
        S32 = 0x05,
        U64 = 0x06,
        S64 = 0x07,
        F32 = 0x08,
        F64 = 0x09,
        EndOfType = 0x0A,
    }
}

wire_enum! {
    /// CardColor.color entries. the library maps them to names through a
    /// tuple, so only 0..=9 are safe to send
    CardColorIndex: u8 {
        Unknown = 0x00,
        White = 0x01,
        Red = 0x02,
        Yellow = 0x03,
        Green = 0x04,
        /// "light blue" in the library
        Cyan = 0x05,
        Blue = 0x06,
        /// "purple" in the library
        Magenta = 0x07,
        Black = 0x08,
        EndOfType = 0x09,
    }
}

wire_enum! {
    /// MotorSingle.target and the Motor order
    MotorPart: u8 {
        FrontRight = 0,
        RearRight = 1,
        RearLeft = 2,
        FrontLeft = 3,
        EndOfPart = 4,
        All = 5,
    }
}

/// speed levels for CommandType::ControlSpeed and State.control_speed
pub mod speed {
    /// 30%
    pub const SLOW: u8 = 1;
    /// 70%, the library picks this on pair()
    pub const MEDIUM: u8 = 2;
    /// 100%
    pub const FAST: u8 = 3;
}

/// Button.button bits pushed by the controller, with the library helper
/// that checks each one
pub mod button {
    /// l1_pressed
    pub const FRONT_LEFT_TOP: u16 = 0x0001;
    /// l2_pressed
    pub const FRONT_LEFT_BOTTOM: u16 = 0x0002;
    /// r1_pressed
    pub const FRONT_RIGHT_TOP: u16 = 0x0004;
    /// r2_pressed
    pub const FRONT_RIGHT_BOTTOM: u16 = 0x0008;
    /// h_pressed
    pub const TOP_LEFT: u16 = 0x0010;
    /// power_pressed
    pub const TOP_RIGHT: u16 = 0x0020;
    /// up_arrow_pressed
    pub const MID_UP: u16 = 0x0040;
    /// left_arrow_pressed
    pub const MID_LEFT: u16 = 0x0080;
    /// right_arrow_pressed
    pub const MID_RIGHT: u16 = 0x0100;
    /// down_arrow_pressed
    pub const MID_DOWN: u16 = 0x0200;
    /// s_pressed
    pub const BOTTOM_LEFT: u16 = 0x0400;
    /// p_pressed
    pub const BOTTOM_RIGHT: u16 = 0x0800;
    /// ButtonFlagDrone.Reset, the drone's own button
    pub const DRONE_RESET: u16 = 0x0001;
}

/// LightManual.flags bits
pub mod light_flags {
    pub const DRONE_REAR: u16 = 0x0001;
    pub const DRONE_BODY_RED: u16 = 0x0002;
    pub const DRONE_BODY_GREEN: u16 = 0x0004;
    pub const DRONE_BODY_BLUE: u16 = 0x0008;
    pub const DRONE_A: u16 = 0x0010;
    pub const DRONE_B: u16 = 0x0020;
    pub const CONTROLLER_BODY_RED: u16 = 0x0001;
    pub const CONTROLLER_BODY_GREEN: u16 = 0x0002;
    pub const CONTROLLER_BODY_BLUE: u16 = 0x0004;
}

/// Error.error_flags_for_sensor bits
pub mod error_sensor {
    pub const MOTION_NO_ANSWER: u32 = 0x0000_0001;
    pub const MOTION_WRONG_VALUE: u32 = 0x0000_0002;
    pub const MOTION_NOT_CALIBRATED: u32 = 0x0000_0004;
    /// reset_gyro() loops until this bit clears
    pub const MOTION_CALIBRATING: u32 = 0x0000_0008;
    pub const PRESSURE_NO_ANSWER: u32 = 0x0000_0010;
    pub const PRESSURE_WRONG_VALUE: u32 = 0x0000_0020;
    pub const RANGE_GROUND_NO_ANSWER: u32 = 0x0000_0100;
    pub const RANGE_GROUND_WRONG_VALUE: u32 = 0x0000_0200;
    pub const RANGE_FRONT_NO_ANSWER: u32 = 0x0000_0400;
    pub const RANGE_FRONT_WRONG_VALUE: u32 = 0x0000_0800;
    pub const FLOW_NO_ANSWER: u32 = 0x0000_1000;
    pub const FLOW_WRONG_VALUE: u32 = 0x0000_2000;
    pub const FLOW_CANNOT_RECOGNIZE_GROUND_IMAGE: u32 = 0x0000_4000;
    pub const RF_NO_ANSWER: u32 = 0x1000_0000;
    pub const RF_PAIRED: u32 = 0x2000_0000;
    pub const RF_CONNECTED: u32 = 0x4000_0000;
}

/// Error.error_flags_for_state bits
pub mod error_state {
    pub const NOT_REGISTERED: u32 = 0x0000_0001;
    pub const FLASH_READ_LOCK_UNLOCKED: u32 = 0x0000_0002;
    pub const BOOTLOADER_WRITE_LOCK_UNLOCKED: u32 = 0x0000_0004;
    pub const LOW_BATTERY: u32 = 0x0000_0008;
    pub const TAKEOFF_FAILURE_CHECK_PROPELLER_AND_MOTOR: u32 = 0x0000_0010;
    pub const CHECK_PROPELLER_VIBRATION: u32 = 0x0000_0020;
    pub const ATTITUDE_NOT_STABLE: u32 = 0x0000_0040;
    pub const MOTORS_NOT_GOOD: u32 = 0x0000_0080;
    pub const CAN_NOT_FLIP_LOW_BATTERY: u32 = 0x0000_0100;
    pub const CAN_NOT_FLIP_TOO_HEAVY: u32 = 0x0000_0200;
}

/// Information.model_number values the edu hardware reports. bits 8..15 are
/// the DeviceType, the library uses them to tell drone from controller
pub mod model_number {
    /// CoDrone EDU drone (IMU)
    pub const DRONE_8_DRONE_P3: u32 = 0x0008_1003;
    /// CoDrone EDU drone, older
    pub const DRONE_8_DRONE_P1: u32 = 0x0008_1001;
    /// JROTC edition drone
    pub const DRONE_12_DRONE_P1: u32 = 0x000C_1002;
    /// JROTC edition drone (IMU)
    pub const DRONE_12_DRONE_P3: u32 = 0x000C_1003;
    /// controller (HW2000B)
    pub const DRONE_4_CONTROLLER_P3: u32 = 0x0004_2003;
    /// controller (HW2000)
    pub const DRONE_4_CONTROLLER_P2: u32 = 0x0004_2002;
    /// JROTC edition controller
    pub const DRONE_12_CONTROLLER_P1: u32 = 0x000C_2001;

    /// the DeviceType byte inside a model number
    pub fn device_type(model_number: u32) -> u8 {
        (model_number >> 8) as u8
    }
}
