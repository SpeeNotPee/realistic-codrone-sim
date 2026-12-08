# CoDrone EDU protocol

Reference for the serial protocol between the `codrone_edu` Python library and the CoDrone EDU controller, as the simulator's device emulator has to speak it.

- **Source:** the installed `codrone_edu` 2.11 (`protocol.py`, `system.py`, `drone.py`, `crc.py`, `receiver.py`, `storage.py`, `swarm.py`), read but never copied. The library declares no license, so this repo holds only our own description and code. Protocol field and enum names match the library's because they describe the wire format.
- **Checked by:** `crates/cde-protocol` (our implementation), the fixtures in `crates/cde-protocol/tests/fixtures/library_packets.json` (bytes built by the library's own encoders, see `tools/fixtures/gen_cde_fixtures.py`), and `tools/fixtures/check_protocol_coverage.py` (see [Coverage](#coverage)).
- **Hardware:** measured link behaviour lives in `docs/hardware-notes.md`. Anything here marked *assumed* still needs a hardware check.
- **Citations** name a file and function, never a line number. Where a function has `_desktop`, `_swarm` and `_emscripten` variants, the desktop one is meant.

## Contents

1. [Framing](#framing)
2. [Device IDs](#device-ids)
3. [How the library sends](#how-the-library-sends)
4. [How the library receives](#how-the-library-receives)
5. [Connecting: `pair()`](#connecting-pair)
6. [Requests and getters](#requests-and-getters)
7. [Packet table](#packet-table)
8. [Data types unused by the library](#data-types-unused-by-the-library)
9. [Enums](#enums)
10. [Values the library must recognise](#values-the-library-must-recognise)
11. [Library timing that matters for emulation](#library-timing-that-matters-for-emulation)
12. [Our decoder compared with `receiver.py`](#our-decoder-compared-with-receiverpy)
13. [Unsupported paths](#unsupported-paths)
14. [Coverage](#coverage)
15. [Open questions for hardware](#open-questions-for-hardware)

## Framing

Every packet in both directions has the same frame:

```
 0     1     2          3        4      5      6 .. 6+n-1   6+n      7+n
+-----+-----+----------+--------+------+------+------------+--------+--------+
| 0A  | 55  | dataType | length | from | to   | payload    | crc lo | crc hi |
+-----+-----+----------+--------+------+------+------------+--------+--------+
            '------------- header (4) ------'
            '----------------- CRC16 covers these bytes --'
```

- **Start:** the two bytes `0x0A 0x55`.
- **Header** (`Header` class, 4 bytes): `dataType` (a `DataType` value), `length` (payload bytes, 0 to 128), `from` and `to` (`DeviceType` values).
- **Payload:** `length` bytes. All numbers are little-endian with no padding. Layouts are in the [packet table](#packet-table).
- **CRC16:** CRC-16/CCITT in its XMODEM form (`crc.py`, class `CRC16`): polynomial `0x1021`, initial value `0x0000`, no bit reflection, no final XOR. Computed over the 4 header bytes and then the payload, not the start bytes, and sent low byte first. The check value for ASCII `123456789` is `0x31C3`.
- **Size:** 8 bytes of overhead, so a frame is 8 to 136 bytes. `receiver.py` rejects `length > 128`. The library never sends more, though nothing on the sending side checks.
- **Example:** `sendTakeOff()` writes `0A 55 11 02 70 10 07 11 36 81`. That is Command (`0x11`), 2 bytes, Base to Drone, `CommandType.FlightEvent` with option `FlightEvent.TakeOff`, CRC `0x8136`.

`Drone.makeTransferDataArray` builds frames. It packs the CRC with the native-order `'H'` format, and the `Count` payload also uses native order (`'IIHHH'`). Both come out little-endian on every PC the team uses (x86-64 and ARM).

## Device IDs

`DeviceType` (in `system.py`) appears in the header's `from` and `to` bytes. `receiver.py` drops frames whose `from` or `to` isn't one of these values.

| Device | Value | Role |
| --- | --- | --- |
| `None_` | 0x00 | |
| `Drone` | 0x10 | the drone. Most requests and commands go here |
| `Controller` | 0x20 | the USB controller the PC talks to. It answers some requests itself (see hardware notes) |
| `Link` | 0x30 | |
| `LinkServer` | 0x31 | |
| `BleClient` | 0x32 | |
| `BleServer` | 0x33 | |
| `Range` | 0x40 | |
| `Base` | 0x70 | the PC running the library. Every library packet is `from` Base, except the drone buzzer (below) |
| `ByScratch` | 0x80 | |
| `Scratch` | 0x81 | |
| `Entry` | 0x82 | |
| `Tester` | 0xA0 | `drone_buzzer`, `start_drone_buzzer`, `stop_drone_buzzer`, `start_controller_buzzer` and `stop_controller_buzzer` send `from` Tester. `sendClearTrim` does too |
| `Monitor` | 0xA1 | |
| `Updater` | 0xA2 | |
| `Encrypter` | 0xA3 | |
| `Whispering` | 0xFE | |
| `Broadcasting` | 0xFF | |

Only Drone, Controller, Base and Tester appear in anything the library sends. The emulator answers as Drone (`from` 0x10) for drone data and as Controller (`from` 0x20) for controller data, always `to` Base.

## How the library sends

- **Function chain:** every `send*` helper fills a `Header` and a payload object, then calls `transfer` → `_transfer_desktop` → `makeTransferDataArray`, followed by one `serial.write()` of the whole frame.
- **No acknowledgement:** nothing waits for an `Ack` or retries on a missing one. Retries exist only as loops in higher-level functions, which resend while a polled state hasn't changed (see [timing](#library-timing-that-matters-for-emulation)).
- **Bad arguments:** most `send*` helpers type-check their arguments and silently return `None` without sending if one is wrong. The emulator never sees these calls. One example: `drone_buzzer` and `controller_buzzer` call `sendBuzzerMute(0.01)` to finish a note. Because `0.01` isn't an `int`, that mute is never sent, and the note stops only because its `time` field runs out.
- **Pacing:** the library has no rate limit. `sendControlWhile` sends a Control packet every 3 ms (about 330 per second), and `controller_draw_image` sends one `DisplayDrawPoint` per dark pixel, 1 ms apart.

## How the library receives

**Threads.** `_open_desktop` starts a daemon thread running `Drone._receiving`. It loops on `serial.read()`, which returns one byte at a time and blocks, and puts each result on a queue. With background checking on (the default), it then calls `Drone.check()`, which:

1. moves queued bytes into a buffer,
2. feeds them one at a time to `Receiver.call()` (`receiver.py`),
3. on a complete frame, calls `_handler` and returns, so at most one frame is handled per call.

`_handler` runs three steps on each frame:

- `_runHandler` parses the payload with `storage.Parser`, keyed by dataType, and stores the result plus the header.
- `_runEventHandler` calls the registered update function (`update_state_data` and so on), which copies the fields into the getter lists such as `state_data`. It runs only if the parse result isn't `None`.
- `_runHandlerForMonitor` handles Monitor packets.

**`Receiver.call()`** is a byte-at-a-time state machine. It has a loading state (`Ready`, `Receiving`, `Loaded`, `Failure`) and a section (`Start`, `Header`, `Data`, `End`):

| Section | Byte | Accepts | On anything else |
| --- | --- | --- | --- |
| Start | 0 | `0x0A`. Starts the 600 ms timer | Failure, byte dropped |
| Start | 1 | `0x55` | Failure, **byte dropped**, so a second `0x0A` here isn't treated as a new start |
| Header | 0 | a known `DataType` | Failure ("DataType Error") |
| Header | 1 | length ≤ 128 | Failure ("Data length is longer than 128") |
| Header | 2, 3 | a known `DeviceType` | Failure ("DeviceType Error") |
| Data | 0..length-1 | any | |
| End | 0, 1 | CRC low, then high byte. A match gives `Loaded` | Failure ("CRC Error") |

- **Failure.** The bytes are gone, and the next byte starts a fresh hunt for `0x0A`. Nothing re-scans the dropped bytes, so a real frame starting inside a broken one is lost. `check()` prints the failure only when the library's debug output is on. Nothing else happens: no retry, no NAK.
- **Timeout.** Once `0x0A` arrives, the frame must finish within 600 ms of it (`time.perf_counter()`). The check runs only when the next byte arrives, so a stalled frame fails on its next byte, and that byte is also dropped. There is no timeout between bytes, and none while waiting for a start byte.
- **Zero-length payloads.** The payload buffer is cleared only when `length > 0`. A frame with `length == 0` therefore comes out carrying the *previous* frame's payload, and its parser sees those stale bytes. The emulator must never send empty payloads (it never needs to). `tools/fixtures/test_gen_cde_fixtures.py` pins this behaviour.
- **Wrong payload size.** Almost every parser returns `None` when the size doesn't match `getSize()` exactly. `CardList` accepts 4 or more bytes; `Message` accepts any length. A `None` result is stored, and the update function is skipped. The getter keeps its old values and nothing is printed. This is what happens to the controller's 23-byte `State` reply (see [open questions](#open-questions-for-hardware)).
- **Unknown enum values are fatal.** Some parsers convert bytes to Python enums, and an unknown value raises `ValueError` inside the receive thread. Nothing catches it, so **the thread dies and the script receives nothing more** until it reconnects. Getters keep returning stale values. See [values the library must recognise](#values-the-library-must-recognise).

## Connecting: `pair()`

`pair()` and `connect()` both call `open()` → `_open_desktop(portname=None)`:

1. **Pick a port.** Without a port name, it takes the first entry of `serial.tools.list_ports.comports()` with `vid == 1155` (STMicroelectronics, the controller's `0483:5740`).
2. **Open it** with `serial.Serial(port=..., baudrate=57600)`. Only `read()`, `write()`, `isOpen()` and `close()` are used afterwards. If opening fails, it prints an error and calls `exit()`.
3. **Start the receive thread** (above).
4. **Poll State** up to 10 times. Each call to `get_state_data()` sends `Request(State)` to the Drone and sleeps 0.01 s. If the cached `state_data[2]` *is* `ModeFlight.Ready`, it stops; otherwise it sleeps 0.1 s. Worst case is about 1.1 s. The comparison is an identity check, so the state must have come through `State.parse`. The initial zeros never match.
5. **If Ready:**
   - `get_information_data()`: `Request(Information)` to the Drone, sleep 0.05 s, then the same to the Controller, sleep 0.05 s.
   - Print "Connected to CoDrone EDU" or the JROTC edition, decided by `system.is_jrotc_drone` on the drone's model number, and the battery from `state_data[6]`.
   - `speed_change(2)`: one `Command(ControlSpeed, 2)`, sleep 0.01 s (0.03 s on JROTC), then sleep 0.2 s.
   - `control_change(Position)`: `Command(ModeControlFlight, 0x11)` twice, 0.03 s apart, then sleep 0.2 s.
   - `headless_change(Normal)`: `Command(Headless, 2)` three times, 0.03 s apart, then sleep 0.2 s.
   - `sendControl(0, 0, 0, 0)`, then sleep 0.2 s.
6. **If not Ready:** it prints "Could not connect to CoDrone EDU…" and **still returns `True` with the port open**. The script carries on and its getters return zeros.

**What the emulator must do:**

- answer `Request(State)` with `modeFlight = Ready` within the first poll,
- answer both Information requests with valid model numbers,
- accept the Command and Control packets that follow.

The library never sends `ModeController` LINK during `pair()`.

## Requests and getters

**A request** is a `Request` packet (`DataType.Request`, 1-byte payload holding the wanted `DataType`) sent with `sendRequest(deviceType, dataType)` from Base. The device replies with a packet of that data type addressed to Base. A `RequestOption` layout (1 + 4 bytes) exists but the library never sends it.

**Getters don't wait for the reply.** Every desktop `get_*_data(delay)` follows the same pattern:

1. it sends the request,
2. it sleeps `delay` seconds,
3. it returns the cached list, which the receive thread updates *whenever* a reply arrives.

As a result:

- **No timeout and no retry.** A reply that misses the `delay` window lands in the cache anyway, and the next call returns it, one call late.
- **Element `[0]` is a timestamp:** `time.time() - timeStartProgram`, the moment the last reply of that type was handled, in seconds since `Drone()` was constructed. The desktop path never checks it.
- **With no reply ever**, the list keeps its initial zeros. For example, `state_data = [0]*9`, so `get_battery()` returns 0 and `get_flight_state()` returns the int 0, not a `ModeFlight`.
- **Field getters re-request.** Each call to a single-field getter such as `get_pos_x()`, `get_front_range()` or `get_angle_z()` sends a full request of its own.

| Getter (desktop) | Requests | Sent to | `delay` default |
| --- | --- | --- | --- |
| `get_state_data` | State | Drone | 0.01 s |
| `get_sensor_data` | Altitude, Motion, Position, Range, State | Drone | 0.01 s after each |
| `get_altitude_data` | Altitude | Drone | 0.01 s |
| `get_motion_data` | Motion | Drone | 0.01 s |
| `get_raw_motion_data` | RawMotion | Drone | 0.01 s |
| `get_position_data` | Position | Drone | 0.01 s |
| `get_flow_data` | RawFlow | Drone | 0.01 s |
| `get_range_data` | Range | Drone | 0.01 s |
| `get_color_data` | CardColor | Drone | 0.01 s |
| `get_joystick_data` | Joystick | **Drone** (not Controller) | 0.01 s |
| `get_trim_data` | Trim | Drone | 0.08 s |
| `get_count_data` | Count | Drone | 0.05 s |
| `get_error_data` | Error | Drone | 0.2 s |
| `get_ack_data` | Ack | Drone | 0.1 s |
| `get_information_data` | Information | Drone, then Controller | 0.05 s each |
| `get_address_data` | Address | Drone, then Controller | 0.05 s each |
| `get_cpu_id_data` | CpuID | Drone, then Controller | 0.05 s each |
| `get_lostconnection_data` | LostConnection | **Controller** | 0.05 s |

Push data needs no request. `Button` packets update `button_data` through a private handler (`__button_event`), and the `*_pressed()` helpers read that cache.

**Emulator consequence:** a reply must arrive within the getter's `delay` to be fresh. The real drone answers in about 6 to 7 ms and loses about 1 request in 8 (hardware notes), so a script sees fresh data most of the time and stale data sometimes. The emulator models the same latency and loss rather than answering instantly.

## Packet table

**Columns:**

- **Size** is the payload length in bytes, so the frame is 8 bytes longer.
- **Layout:** types are `u8 i8 u16 i16 u32 u64 f32 bool` (little-endian), `[T; n]` is a fixed array, and `bytes`/`ascii` are variable tails. Library class names are in backticks.
- **Direction:** B = Base (PC), D = Drone, C = Controller, T = Tester.
- **Sent / used by:** the library functions that send, request or consume the packet. "parser only" means the library can decode it but no function sends or requests it.
- **Emulator:** the planned response.
  - **answer**: reply to a `Request` with values from `sim-core`.
  - **execute**: act on it in sim-core, audio or the display.
  - **push**: the emulator sends it unrequested.
  - **log**: ignore it but log it loudly, once per type.
- **Selecting a layout:** some data types have several layouts, and the receiver picks one **by payload length**. That is how `crates/cde-protocol` decodes them (the `LAYOUTS` table in `packet.rs`).

### System

| DataType | Value | Size | Layout | Direction | Sent / used by | Emulator |
| --- | --- | --- | --- | --- | --- | --- |
| `Ping` | 0x01 | 8 | `Ping`: systemTime u64 (library sends 0) | B→D/C | `sendPing`. Ping replies have a parser | log; reply with nothing until a hardware check shows what the drone does |
| `Ack` | 0x02 | 11 | `Ack`: systemTime u64 (device clock), dataType u8 (`DataType` acknowledged), crc16 u16 (CRC of the acknowledged frame) | D/C→B | `get_ack_data` (requests it); `update_ack_data` | answer with the last ack; push after `ModeController` (measured) and wherever hardware shows acks |
| `Error` | 0x03 | 16 | `Error`: systemTime u64, errorFlagsForSensor u32 (bits), errorFlagsForState u32 (bits) | D→B | `get_error_data`, `reset_gyro` (polls until `Motion_Calibrating` clears) | answer from sim-core; clear the calibrating bit after the calibration time |
| `Request` | 0x04 | 1 / 5 | `Request`: dataType u8 · `RequestOption`: dataType u8, option u32 (unused) | B→D/C | `sendRequest` and every getter | execute: reply with the requested type (see answer rows), using the measured latency and loss. Unknown or unsupported types: log |
| `Message` | 0x05 | 0–128 | `Message`: ascii text, no terminator | D/C→B | parser only | log (never sent) |
| `Address` | 0x06 | 16 / 5 | `Address`: address `[u8; 16]` (EDU) or `[u8; 5]` (JROTC; the parser accepts both) | D/C→B | `get_address_data` | answer with a fixed fake address per simulated device (16 bytes, 5 for JROTC) |
| `Information` | 0x07 | 13 | `Information`: modeUpdate u8 (`ModeUpdate`), modelNumber u32 (`ModelNumber`), `Version` (build u16, minor u8, major u8), year u16, month u8, day u8 | D/C→B | `pair()`, `get_information_data` (`update_information`) | answer: RunApplication, `Drone_8_Drone_P3` (or JROTC `Drone_12_Drone_P1`/`P3`) for the drone, `Drone_4_Controller_P3` for the controller, firmware 25.2.1 |
| `UpdateLocation` | 0x09 | 2 | `UpdateLocation`: indexBlockNext u16 | D→B | parser only (firmware update) | log |
| `SystemInformation` | 0x0C | 8 | `SystemInformation`: crc32bootloader u32, crc32application u32 | D→B | parser only | log |
| `Registration` | 0x0D | 21 | `RegistrationInformation`: address `[u8; 16]`, year u16, month u8, key u8, flagValid bool | D→B | parser only | log |
| `Monitor` | 0x0F | 3–128 | `MonitorType` (monitorHeaderType u8), then `Monitor0` (monitorDataType u8, index u8), `Monitor4` (systemTime u32, monitorDataType u8, index u8) or `Monitor8` (systemTime u64, monitorDataType u8, index u8), then f32 values | D→B | `_runHandlerForMonitor` (fills `monitorData[36]`; only F32) | log (debug stream, never sent) |
| `Pairing` | 0x12 | 11 / 14 | `Pairing`: address0..2 u16, scramble u8, channel0..3 u8 · `PairingCDEP`: connectorDeviceType u8, address `[u8; 5]`, channelArray `[u8; 8]` | B→C/D | `sendPairing`; parser | log; never change the simulated pairing |
| `Rssi` | 0x13 | 1 | `Rssi`: rssi i8 (dBm). The same slot is `ResponseRate` u8 on newer hardware (unused class) | C→B | parser only | log |
| `CpuID` | 0x1E | 12 | `CpuID`: cpu_id `[u8; 12]` | D/C→B | `get_cpu_id_data` | answer with a fixed fake id per device |

### Flight control

| DataType | Value | Size | Layout | Direction | Sent / used by | Emulator |
| --- | --- | --- | --- | --- | --- | --- |
| `Control` | 0x10 | 4 / 5 / 12 / 20 | `ControlQuad8`: roll, pitch, yaw, throttle i8 (−100..100 %) · `ControlQuad8AndRequestData`: the four sticks + dataType (packed signed; unused) · `ControlPosition16`: positionX/Y/Z, velocity, heading, rotationalVelocity i16 (unused) · `ControlPosition`: positionX, positionY, positionZ f32 (m, relative), velocity f32 (m/s), heading i16 (deg), rotationalVelocity i16 (deg/s) | B→D | quad: `sendControl`, `move`, `hover`, `go`, `sendControlWhile`, `turn_degree`, `avoid_wall`, `keep_distance`, `square`, `circle`, `sway`, `spiral`, `triangle`, `reset_move_values`, `sendLanding`. position: `sendControlPosition`, `move_distance`, `move_forward/backward/left/right/upward/downward`, `send_absolute_position`, `goto_waypoint` | execute (sticks into the firmware model; position moves set `modeMovement = Moving` until done) |
| `Command` | 0x11 | 2 / 6 / 7 / 9 | `Command`: commandType u8 (`CommandType`), option u8 · `CommandLightEvent`: `Command` + `LightEvent` · `CommandLightEventColors`: `Command` + `LightEvent` + colors u8 (`Colors`) · `CommandLightEventColor`: `Command` + `LightEvent` + `Color` (r, g, b u8) | B→D/C | `sendCommand`, `sendTakeOff`, `sendLanding`, `sendStop`, `emergency_stop`, `stop_motors`, `sendFlip`, `flip`, `sendFlightEvent`, `speed_change`, `control_change`, `headless_change`, `sendModeControlFlight`, `sendHeadless`, `sendClearBias`, `reset_gyro`, `sendClearTrim`, `sendSetDefault`, `sendBacklight`, `sendControlleLinkMode`, `sendCommandLightEvent*` | execute (see [CommandType](#commandtype)); log unhandled command types |

### Lights

| DataType | Value | Size | Layout | Direction | Sent / used by | Emulator |
| --- | --- | --- | --- | --- | --- | --- |
| `LightManual` | 0x20 | 3 | `LightManual`: flags u16 (LED bits, see [light flags](#light-modes-and-flags)), brightness u8 | B→D/C | `sendLightManual` | execute |
| `LightMode` | 0x21 | 3 / 4 / 6 | `LightMode`: mode u8, interval u16 · `LightModeColors`: `LightMode` + colors u8 (`Colors`) · `LightModeColor`: `LightMode` + `Color` | B→D/C | `sendLightModeColor`, `sendLightModeColors` | execute |
| `LightEvent` | 0x22 | 4 / 5 / 7 | `LightEvent`: event u8 (a light mode), interval u16 (ms), repeat u8 · `LightEventColors`: + colors u8 · `LightEventColor`: + `Color` | B→D/C | `sendLightEventColor`, `sendLightEventColors` | execute |
| `LightDefault` | 0x23 | 6 | `LightModeColor`: mode u8, interval u16, `Color`. `set_drone_LED`/`set_controller_LED` put the **brightness** (0–255) in interval | B→D/C | `set_drone_LED`, `set_drone_LED_mode`, `drone_LED_off`, `set_controller_LED`, `set_controller_LED_mode`, `controller_LED_off`, `sendLightDefaultColor` | execute |
| `LED_rainbow` | 0x24 | 5 | `LightRainbow`: `Color`, interval u16 | B→D | class only, never sent | log |
| `LED_flicker` | 0x25 | 5 | `LightFlicker`: `Color`, interval u16 | B→D | class only, never sent | log |
| `LED_random` | 0x26 | 5 | `LightRandom`: `Color`, interval u16 | B→D | class only, never sent | log |
| `LED_individual` | 0x27 | 17 | `LightIndividual`: `[Color; 5]`, interval u16 | B→D | class only, never sent | log |

`set_drone_LED_mode(r, g, b, mode, speed)` clamps speed to 1..10 and maps the mode name to a light mode, with interval `(11 − speed) × k`:

| Mode name | Light mode | k |
| --- | --- | --- |
| dimming | BodyDimming | 5 |
| fade_in | BodySunrise | 12 |
| fade_out | BodySunset | 12 |
| blink | BodyFlicker | 100 |
| double_blink | BodyFlickerDouble | 60 |
| rainbow | BodyRainbow | 7 |

The controller version works the same way with `LightModeController`.

### Sensors and state

| DataType | Value | Size | Layout | Direction | Sent / used by | Emulator |
| --- | --- | --- | --- | --- | --- | --- |
| `RawMotion` | 0x30 | 12 | `RawMotion`: accelX/Y/Z i16, gyroRoll/Pitch/Yaw i16 (raw sensor counts) | D→B | `get_raw_motion_data` | answer |
| `RawFlow` | 0x31 | 8 | `RawFlow`: x, y f32 (m, optical-flow displacement) | D→B | `get_flow_data`, `get_flow_x/y`, `get_flow_velocity_x/y`, `avoid_wall` | answer |
| `State` | 0x40 | 8 | `State`: modeSystem u8, modeFlight u8, modeControlFlight u8, modeMovement u8, headless u8, controlSpeed u8 (1..3), sensorOrientation u8, battery u8 (%) | D→B | `pair()`, `get_state_data`, `get_flight_state`, `get_movement_state`, `get_battery`, `takeoff`, `land`, `flip`, every `move_*` | answer (drone layout only; see the controller note in [open questions](#open-questions-for-hardware)) |
| `Attitude` | 0x41 | 6 | `Attitude`: roll, pitch, yaw i16 (deg) | D→B | parser only (angles come from Motion) | answer if requested |
| `Position` | 0x42 | 12 | `Position`: x, y, z f32 (m; frame fixed at takeoff, x forward, y left) | D→B | `get_position_data`, `get_pos_x/y/z`, `land`, `send_absolute_position`, `goto_waypoint`, `set_waypoint` | answer |
| `Altitude` | 0x43 | 16 | `Altitude`: temperature f32 (°C), pressure f32 (Pa), altitude f32 (m above sea level), rangeHeight f32 (m) | D→B | `get_altitude_data`, `get_pressure`, `get_elevation`, `get_temperature`, `get_drone_temperature`, `get_sensor_data` | answer |
| `Motion` | 0x44 | 18 | `Motion`: accelX/Y/Z i16 (m/s² × 10), gyroRoll/Pitch/Yaw i16 (deg/s), angleRoll/Pitch/Yaw i16 (deg, −180..180) | D→B | `get_motion_data`, `get_accel_*`, `get_*_gyro`, `get_angle_x/y/z`, `turn_degree`, `turn_left/right`, `land`, `send_absolute_position` | answer |
| `Range` | 0x45 | 12 | `Range`: left, front, right, rear, top, bottom i16 (mm). The library reads only front and bottom; nothing in view reads 9999 mm (hardware notes) | D→B | `get_range_data`, `get_front_range`, `get_bottom_range`, `get_height`, `detect_wall`, `avoid_wall`, `keep_distance` | answer |
| `Flow` | 0x46 | 12 | `Flow`: x, y, z f32. The library class has no `getSize`/`toArray` and is never used | D→B | none | log |
| `Count` | 0x50 | 14 | `Count`: timeSystem u32 (s), timeFlight u32 (s), countTakeOff u16, countLanding u16, countAccident u16 | D→B | `get_count_data`, `get_flight_time`, `get_takeoff_count`, `get_landing_count`, `get_accident_count` | answer |
| `Bias` | 0x51 | 12 | `Bias`: accelX/Y/Z i16, gyroRoll/Pitch/Yaw i16 | D→B | parser only | answer if requested |
| `Trim` | 0x52 | 8 | `Trim`: roll, pitch, yaw, throttle i16 | B→D (set), D→B (reply) | `set_trim`, `reset_trim`, `sendTrim`; `get_trim_data`, `get_trim` | execute (set) and answer (reply) |
| `Weight` | 0x53 | 4 | `Weight`: weight f32 | B→D | `sendWeight` | log (store the value) |
| `LostConnection` | 0x54 | 8 | `LostConnection`: timeNeutral u16 (ms), timeLanding u16 (ms), timeStop u32 (ms) | B→D (set), C→B (reply) | `sendLostConnection`; `get_lostconnection_data` (asks the Controller) | execute (store) and answer |
| `InformationAssembledForController` | 0xA0 | 18 | `InformationAssembledForController`: angleRoll/Pitch/Yaw i16, rpm u16, positionX/Y/Z i16, speedX/Y i8, rangeHeight u8, rssi i8 | D→B | parser only | log |
| `InformationAssembledForEntry` | 0xA1 | 18 | `InformationAssembledForEntry`: angleRoll/Pitch/Yaw i16, positionX/Y/Z i16, rangeHeight i16, altitude f32 | D→B | parser only | log |

### Motors, sound, controller input

| DataType | Value | Size | Layout | Direction | Sent / used by | Emulator |
| --- | --- | --- | --- | --- | --- | --- |
| `Motor` | 0x60 | 8 | `Motor`: `[MotorBlock; 4]`, each value i16. Order: front right, rear right, rear left, front left | B→D | `set_motor_speed`, `sendMotor` | execute |
| `MotorSingle` | 0x61 | 3 | `MotorSingle`: target u8 (motor index 0..3), value i16 | B→D | `sendMotorSingle` | execute |
| `Buzzer` | 0x62 | 5 | `Buzzer`: mode u8 (`BuzzerMode`), value u16 (Hz, or a `BuzzerScale`/`Note` index), time u16 (ms; 65535 = until stopped) | B/T→D/C | `drone_buzzer`, `start_drone_buzzer`, `stop_drone_buzzer`, `controller_buzzer`, `start_controller_buzzer`, `stop_controller_buzzer`, `controller_buzzer_sequence`, `sendBuzzer*` | execute (play through the simulator's audio) |
| `Vibrator` | 0x63 | 7 | `Vibrator`: mode u8 (`VibratorMode`), on u16 (ms), off u16 (ms), total u16 (ms) | B→C | `sendVibrator`, `sendVibratorReserve` | execute (rumble a physical gamepad if one is present, otherwise log) |
| `Button` | 0x70 | 3 | `Button`: button u16 (bit flags, see [buttons](#buttons-and-joystick)), event u8 (`ButtonEvent`) | C→B | `__button_event` handler, `get_button_data`, `l1_pressed` … `p_pressed` | push (physical or on-screen controller presses) |
| `Joystick` | 0x71 | 8 | `Joystick`: left `JoystickBlock`, right `JoystickBlock`; each is x i8, y i8 (−100..100), direction u8 (`JoystickDirection`), event u8 (`JoystickEvent`) | C→B | `get_joystick_data`, `get_left_joystick_x/y`, `get_right_joystick_x/y` | answer from the physical controller (zero if none); push at 25 Hz in LINK mode (measured) |

### Controller display

The screen is 128 × 64 monochrome; the library's canvas helpers draw on 127 × 63.

| DataType | Value | Size | Layout | Direction | Sent / used by | Emulator |
| --- | --- | --- | --- | --- | --- | --- |
| `DisplayClear` | 0x80 | 1 / 9 | `DisplayClearAll`: pixel u8 (`DisplayPixel`) · `DisplayClear`: x, y, width, height i16, pixel u8 | B→C | `controller_clear_screen`, `sendDisplayClearAll`, `sendDisplayClear`, `controller_draw_image` (clears first) | execute |
| `DisplayInvert` | 0x81 | 8 | `DisplayInvert`: x, y, width, height i16 | B→C | `sendDisplayInvert` | execute |
| `DisplayDrawPoint` | 0x82 | 5 | `DisplayDrawPoint`: x, y i16, pixel u8 | B→C | `controller_draw_point`, `controller_draw_image` and `controller_draw_canvas` (one packet per pixel) | execute |
| `DisplayDrawLine` | 0x83 | 10 | `DisplayDrawLine`: x1, y1, x2, y2 i16, pixel u8, line u8 (`DisplayLine`) | B→C | `controller_draw_line`, `sendDisplayDrawLine` | execute |
| `DisplayDrawRect` | 0x84 | 11 | `DisplayDrawRect`: x, y, width, height i16, pixel u8, flagFill bool, line u8 | B→C | `controller_draw_rectangle`, `controller_draw_square`, `sendDisplayDrawRect` | execute |
| `DisplayDrawCircle` | 0x85 | 8 | `DisplayDrawCircle`: x, y, radius i16, pixel u8, flagFill bool | B→C | `controller_draw_circle`, `sendDisplayDrawCircle` | execute |
| `DisplayDrawString` | 0x86 | 6–128 | `DisplayDrawString`: x, y i16, font u8 (`DisplayFont`), pixel u8, message ascii | B→C | `controller_draw_string`, `sendDisplayDrawString` | execute |
| `DisplayDrawStringAlign` | 0x87 | 9–128 | `DisplayDrawStringAlign`: x_start, x_end, y i16, align u8 (`DisplayAlign`), font u8, pixel u8, message ascii | B→C | `controller_draw_string_align`, `sendDisplayDrawStringAlign` | execute |
| `DisplayDrawImage` | 0x88 | 8–128 | `DisplayImage`: x, y, width, height i16, image bytes | B→C | class only. `controller_draw_image` uses points instead | execute (cheap), log |

`controller_draw_arc`, `controller_draw_polygon`, `controller_draw_ellipse` and `controller_draw_chord` draw onto a local PIL canvas and send nothing until `controller_draw_canvas`.

### Color cards

| DataType | Value | Size | Layout | Direction | Sent / used by | Emulator |
| --- | --- | --- | --- | --- | --- | --- |
| `CardClassify` | 0x90 | 39 | `CardClassify`: index i8, cc `[[[i8; 2]; 3]; 6]`, l `[i8; 2]` | D→B | parser only | log |
| `CardRange` | 0x91 | 24 | `CardRange`: range `[[[i16; 2]; 3]; 2]` | D→B | parser only | log |
| `CardRaw` | 0x92 | 12 | `CardRaw`: rgbRaw `[[i16; 3]; 2]` | D→B | parser only | log |
| `CardColor` | 0x93 | 19 | `CardColor`: hsvl `[[i16; 4]; 2]` (front, rear sensor; H 0..360, S/V/L 0..100), color `[u8; 2]` (color index per sensor), card u8 (front index × 16 + rear index) | D→B | `get_color_data`, `get_colors`, `get_front_color`, `get_back_color`, `detect_colors`, `predict_colors` | answer (landed only; see the Sensors section of `SPEC.md`) |
| `CardList` | 0x94 | 4–15 | `CardList`: index u8, size u8, cardIndex u8, card `[u8; 1..12]` | D→B | parser only | log |
| `CardFunctionList` | 0x95 | 4–15 | same layout as `CardList` | D→B | parser only | log |

`CardColor.toArray` in the library is broken (it reads attributes that don't exist), so the library can parse this packet but can't build it. The fixtures pack it by hand and check the bytes with the library's parser.

## Data types unused by the library

`DataType` values that no library function sends, requests or parses. The emulator logs them if they ever arrive. `crates/cde-protocol` knows their ids and decodes them to `Packet::Raw` with the bytes kept.

| DataType | Value | Note |
| --- | --- | --- |
| `None_` | 0x00 | sentinel. `check()` returns it when nothing was received |
| `Update` | 0x08 | firmware update |
| `Encrypt` | 0x0A | |
| `SystemCount` | 0x0B | |
| `Administrator` | 0x0E | |
| `TimeSync` | 0x14 | |
| `TransmissionPower` | 0x15 | |
| `Configuration` | 0x16 | |
| `Echo` | 0x17 | |
| `Battle` | 0x1F | |
| `Battery` | 0x64 | battery level travels in `State` instead |
| `InformationAssembledForByBlocks` | 0xA2 | |
| `NavigationTarget` | 0xD0 | the Navigation and GPS types belong to other Robolink drones |
| `NavigationLocation` | 0xD1 | |
| `NavigationMonitor` | 0xD2 | |
| `NavigationHeading` | 0xD3 | |
| `NavigationCounter` | 0xD4 | |
| `NavigationSatellite` | 0xD5 | |
| `NavigationLocationAdjust` | 0xD6 | |
| `NavigationTargetEcef` | 0xD8 | |
| `NavigationLocationEcef` | 0xD9 | |
| `GpsRtkNavigationState` | 0xDA | |
| `GpsRtkExtendedRawMeasurementData` | 0xDB | |
| `EndOfType` | 0xDC | sentinel |

### Classes unused by the library

Payload classes in `protocol.py` that `drone.py` never references. They aren't implemented in Rust.

| Class | Size | Note |
| --- | --- | --- |
| `MotorV` | 8 | same bytes as `Motor` |
| `MotorBlockV` | 2 | same bytes as `MotorBlock` |
| `MotorSingleV` | 3 | same bytes as `MotorSingle` |
| `ResponseRate` | 1 | u8 in the `Rssi` slot, for newer hardware |
| `Vector` | 6 | x, y, z i16 |

## Enums

Every enum below is checked value by value against the installed library by the Rust test `every_mirrored_enum_matches_the_library` (`tests/fixtures.rs`), using the enum dump in the fixture file.

### CommandType

`Command.option` depends on the command type:

| CommandType | Value | Option | Sent by |
| --- | --- | --- | --- |
| `None_` | 0x00 | | |
| `Stop` | 0x01 | 0 | `sendStop`, `emergency_stop`, `stop_motors` (motors off at once) |
| `ModeControlFlight` | 0x02 | `ModeControlFlight` | `control_change` (×2), `sendModeControlFlight` |
| `Headless` | 0x03 | `Headless` | `headless_change` (×3), `sendHeadless` |
| `ControlSpeed` | 0x04 | speed level 1..3 | `speed_change` (clamps to 1..3) |
| `ClearBias` | 0x05 | 0 | `sendClearBias`, `reset_gyro` (starts gyro calibration) |
| `ClearTrim` | 0x06 | 0 | `sendClearTrim` (from Tester) |
| `FlightEvent` | 0x07 | `FlightEvent` | `sendTakeOff`, `sendLanding`, `sendFlip`, `flip`, `sendFlightEvent` |
| `SetDefault` | 0x08 | 0 | `sendSetDefault` |
| `Backlight` | 0x09 | 0 / 1 | `sendBacklight` (to Controller) |
| `ModeController` | 0x0A | `ModeController`: **0x80 = Link** (the PC drives the controller; it starts pushing Joystick), **0x10 = Control** (normal remote control) | `sendControlleLinkMode` sends 0x80 to the Controller. `sendCommand(ModeController, …)` goes to the Drone (a library quirk) |
| `Link` | 0x0B | | not sent |
| `LoadDefaultColor` | 0x0C | | not sent |
| `Trim` | 0x0D | | not sent (trim uses the `Trim` packet) |
| `ClearCounter` | 0xA0 | | not sent |
| `NavigationTargetClear` … `NavigationReturnToHome` | 0xE0–0xE6 | | not sent |
| `GpsRtkBase`, `GpsRtkRover` | 0xEA, 0xEB | | not sent |
| `ModeTest` | 0xF0 | | not sent |
| `ResetTimeCount` | 0xFC | | not sent |
| `RfChannel` | 0xFD | | not sent |
| `RfModulate` | 0xFE | | not sent |
| `EndOfType` | 0xFF | | |

"Not sent" means no named helper sends it; `sendCommand` can still send any value. The emulator logs command types it doesn't handle.

### Flight state

| Enum | Values |
| --- | --- |
| `ModeSystem` | None_ 0x00, Boot 0x10, Start 0x11, Running 0x12, ReadyToReset 0x13, Error 0xA0, EndOfType 0x06 (sic) |
| `ModeFlight` | None_ 0x00, **Ready 0x10**, Start 0x11, **TakeOff 0x12**, **Flight 0x13**, **Landing 0x14**, Flip 0x15, Reverse 0x16, Stop 0x20, Accident 0x30, Error 0x31, Test 0x40, EndOfType 0x41 |
| `ModeControlFlight` | None_ 0x00, Attitude 0x10, **Position 0x11**, Manual 0x12, Rate 0x13, Function 0x14, BirdWing 0x15, FixedWing 0x16, EndOfType 0x17 |
| `ModeMovement` | None_ 0x00, Ready 0x01, Hovering 0x02, **Moving 0x03**, ReturnHome 0x04, EndOfType 0x05 |
| `FlightEvent` | None_ 0x00, Stop 0x10, **TakeOff 0x11**, **Landing 0x12**, Reverse 0x13, FlipFront 0x14, FlipRear 0x15, FlipLeft 0x16, FlipRight 0x17, Return 0x18, Shot 0x90, UnderAttack 0x91, ResetHeading 0xA0, EndOfType 0xA1 |
| `Headless` | None_ 0x00, Headless 0x01, **Normal 0x02**, EndOfType 0x03 |
| `SensorOrientation` | None_ 0x00, Normal 0x01, ReverseStart 0x02, Reversed 0x03, EndOfType 0x04 |
| `ModeController` | None_ 0x00, Control 0x10, Setup 0x11, Link 0x80, Error 0xA0, EndOfType 0xA1 |
| `ModeUpdate` | None_ 0x00, Ready 0x01, Update 0x02, Complete 0x03, Failed 0x04, NotAvailable 0x05, RunApplication 0x06, NotRegistered 0x07, EndOfType 0x08 |
| Speed level | 1 slow, **2 medium (set by `pair()`)**, 3 fast. A plain byte, not an enum |

Values in bold are the ones the library actually compares against or sets.

- **Flight phases:** `takeoff()` and `land()` wait for TakeOff and Landing, `pair()` waits for Ready, and the `move_*` functions wait for Moving.
- **`flip()`** refuses below 50 % battery. It plays four controller buzzer notes instead.

### Light modes and flags

| Enum | Values |
| --- | --- |
| `LightModeDrone` | None_ 0x00. Rear 0x10–0x17, Body 0x20–0x29, A 0x30–0x37, B 0x40–0x47. Each group runs None, Manual, Hold, Flicker, FlickerDouble, Dimming, Sunrise, Sunset (+0..+7); Body adds Rainbow 0x28 and Rainbow2 0x29. EndOfType 0x60 |
| `LightModeController` | None_ 0x00, Body 0x20–0x29 as above, EndOfType 0x30 |
| `Colors` | 142 named colours, AliceBlue 0 … YellowGreen 140, EndOfType 141 (a palette index the device looks up) |
| `LightManual.flags` (drone) | rear 0x01, body red 0x02, body green 0x04, body blue 0x08, A 0x10, B 0x20 |
| `LightManual.flags` (controller) | body red 0x01, body green 0x02, body blue 0x04 |

### Sound and vibration

| Enum | Values |
| --- | --- |
| `BuzzerMode` | Stop 0, Mute 1, MuteReserve 2, Scale 3, ScaleReserve 4, Hz 5, HzReserve 6, EndOfType 7. "Reserve" modes queue after the current sound |
| `BuzzerScale` / `Note` | C1 0 … B8 95 (semitones from C1), EndOfType 96, Mute 0xEE, Fin 0xFF |
| `VibratorMode` | Stop 0, Instantally 1 (sic), Continually 2, EndOfType 3 |

### Display

| Enum | Values |
| --- | --- |
| `DisplayPixel` | Black 0, White 1, Inverse 2, Outline 3 |
| `DisplayFont` | LiberationMono5x8 0, LiberationMono10x16 1 |
| `DisplayAlign` | Left 0, Center 1, Right 2 |
| `DisplayLine` | Solid 0, Dotted 1, Dashed 2 |

### Buttons and joystick

`Button.button` is a bit set, so several buttons can be down together.

| Button bit | Value | Library helper |
| --- | --- | --- |
| FrontLeftTop | 0x0001 | `l1_pressed` |
| FrontLeftBottom | 0x0002 | `l2_pressed` |
| FrontRightTop | 0x0004 | `r1_pressed` |
| FrontRightBottom | 0x0008 | `r2_pressed` |
| TopLeft | 0x0010 | `h_pressed` |
| TopRight | 0x0020 | `power_pressed` |
| MidUp | 0x0040 | `up_arrow_pressed` |
| MidLeft | 0x0080 | `left_arrow_pressed` |
| MidRight | 0x0100 | `right_arrow_pressed` |
| MidDown | 0x0200 | `down_arrow_pressed` |
| BottomLeft | 0x0400 | `s_pressed` |
| BottomRight | 0x0800 | `p_pressed` |
| (drone) Reset | 0x0001 | from the Drone, `ButtonFlagDrone` |

| Enum | Values |
| --- | --- |
| `ButtonEvent` | None_ 0, Down 1, Press 2, Up 3, EndContinuePress 4 |
| `JoystickDirection` | None_ 0x00. Vertical bits VT 0x10, VM 0x20, VB 0x40 combined with horizontal bits HL 0x01, HM 0x02, HR 0x04: TL 0x11, TM 0x12, TR 0x14, ML 0x21, CN 0x22, MR 0x24, BL 0x41, BM 0x42, BR 0x44 (and the single bits alone) |
| `JoystickEvent` | None_ 0, In 1, Stay 2, Out 3, EndOfType 4 |

### Errors, models, cards, monitor

| Enum | Values |
| --- | --- |
| `ErrorFlagsForSensor` | Motion_NoAnswer 0x1, Motion_WrongValue 0x2, Motion_NotCalibrated 0x4, **Motion_Calibrating 0x8**, Pressure_NoAnswer 0x10, Pressure_WrongValue 0x20, RangeGround_NoAnswer 0x100, RangeGround_WrongValue 0x200, RangeFront_NoAnswer 0x400, RangeFront_WrongValue 0x800, Flow_NoAnswer 0x1000, Flow_WrongValue 0x2000, Flow_CannotRecognizeGroundImage 0x4000, RF_NoAnswer 0x10000000, RF_Paired 0x20000000, RF_Connected 0x40000000 |
| `ErrorFlagsForState` | NotRegistered 0x1, FlashReadLock_UnLocked 0x2, BootloaderWriteLock_UnLocked 0x4, LowBattery 0x8, TakeoffFailure_CheckPropellerAndMotor 0x10, CheckPropellerVibration 0x20, Attitude_NotStable 0x40, Motors_NotGood 0x80, CanNotFlip_LowBattery 0x100, CanNotFlip_TooHeavy 0x200 |
| `ModelNumber` (EDU) | Drone_8_Drone_P1 0x81001, Drone_8_Drone_P3 0x81003, Drone_4_Controller_P2 0x42002, Drone_4_Controller_P3 0x42003 (measured on the team's controller). JROTC: Drone_12_Drone_P1 0xC1002, Drone_12_Drone_P3 0xC1003, Drone_12_Controller_P1 0xC2001. Bits 8–15 are the `DeviceType`; `update_information` uses them to tell drone from controller |
| Card color index | Unknown 0, White 1, Red 2, Yellow 3, Green 4, LightBlue 5, Blue 6, Purple 7, Black 8, EndofType 9 (`ColorCard` names; `CardColorIndex` in Rust) |
| `Card` | None_ 0, or front × 16 + rear for both indices in 1..8 (0x11 WhiteWhite … 0x88 BlackBlack) |
| `MonitorHeaderType` | Monitor0 0, Monitor4 1, Monitor8 2, EndOfType 3 |
| `MonitorDataType` | U8 0, S8 1, U16 2, S16 3, U32 4, S32 5, U64 6, S64 7, F32 8, F64 9, EndOfType 10 |

## Values the library must recognise

**Fatal values.** These parsers turn bytes into Python enums. A value outside the enum kills the library's receive thread (see [How the library receives](#how-the-library-receives)), so the emulator must only send listed values here:

| Packet | Field | Allowed |
| --- | --- | --- |
| `State` | modeSystem, modeFlight, modeControlFlight, modeMovement, headless, sensorOrientation | the enum values above |
| `Information` | modeUpdate | `ModeUpdate` |
| `Information` | modelNumber | a `ModelNumber` value (the full u32), and bits 8–15 should be Drone or Controller |
| `Ack` | dataType | a `DataType` value |
| `Button` | event | `ButtonEvent` |
| `Joystick` | left/right direction, event | `JoystickDirection`, `JoystickEvent` |
| `CardColor` | color[0], color[1] | 0..9 (anything higher raises `IndexError`) |
| `CardColor` | card | `Card`: 0 or 0x11..0x88 with both nibbles in 1..8 |

**Dropped frames (not fatal).** A frame with an unknown `dataType`, `from` or `to` is dropped by the receiver.

**Silently ignored payloads.** A payload of the wrong size is parsed as `None` and ignored without a message.

**Enforcement.** `crates/cde-protocol` keeps enum fields as plain integers so it can decode anything. The emulator must build its replies from the `enums` module's named values only.

## Library timing that matters for emulation

All of these come from the desktop functions in `drone.py`:

| Function | Behaviour |
| --- | --- |
| `pair()` / `_open_desktop` | up to 10 × (State request + 0.01 s), with 0.1 s between misses; then Information (2 × 0.05 s); then speed, mode and headless commands with 0.2 s after each group; then a zero Control and 0.2 s. About 1.1 s of setup after Ready |
| `takeoff` | 3 zero Controls (`reset_move_values`), then `sendTakeOff`. For up to 4 s: `get_state_data()`; if modeFlight *is* TakeOff stop, otherwise resend TakeOff and sleep 0.01 s. **Then sleep 4 s regardless** |
| `land` | 3 zero Controls; read position and angle (3 requests); `sendLanding` (a zero Control, then the Landing command **3 ms later**, every time it resends); then the same 4 s loop waiting for Landing, resending; then **sleep 4 s**. Because the real drone does land, its close-packet limit must be under 3 ms |
| `emergency_stop` / `stop_motors` | 3 zero Controls, then `Command(Stop)`. No wait |
| `hover(duration)` | one zero Control, sleep `duration` (default 0.01 s) |
| `move(duration)` / `go` / `sendControlWhile` | resend the sticks every 3 ms for `duration`, then nothing. With no duration, `move()` sends once and sleeps 3 ms |
| `move_distance(x, y, z, v)` | wait = √(x²+y²+z²)/v + 1.25 s. Sleep 0.1 s, then **while** `get_movement_state()` isn't Moving: send `ControlPosition` and sleep 0.1 s. Then sleep `wait`. **No timeout**, and if the drone already reports Moving nothing is sent |
| `move_forward/backward/left/right/upward/downward(d, units, speed)` | send `ControlPosition` once (speed capped at 2 m/s), sleep 0.1 s, resend every 0.1 s until Moving (no timeout), then sleep d/speed + 1.0 s |
| `send_absolute_position` | 3 × (Position + Motion requests) with 0.05 s sleeps (0.1 s on JROTC), compute a relative move, then the same until-Moving loop and sleep distance/velocity + 1.25 s |
| `goto_waypoint` | one `ControlPosition`, sleep distance/velocity + 1 s. No state check |
| `turn_degree(deg, timeout=3)`, `turn_left/right` | `hover(0.01)`, then for up to 3 s: `get_angle_z()` (a Motion request), P-control yaw `sendControl`, sleep 0.005 s; stops within tolerance or on timeout |
| `avoid_wall` / `keep_distance` (timeout 2) | loop: `get_front_range()`, pitch `sendControl`, sleep 0.005 s |
| `flip` | `get_state_data()`; battery < 50 → four buzzer notes and return; otherwise `sendFlip` with no wait |
| `speed_change` | one Command, sleep 0.01 s (0.03 s JROTC) |
| `control_change` / `headless_change` | 2 / 3 Commands, 0.03 s apart |
| `set_trim` / `reset_trim` | 3 × `Trim`, 0.2 s apart |
| `reset_gyro` | `ClearBias`, sleep 0.2 s, then **loop forever** on `get_error_data()` (0.2 s each) until `Motion_Calibrating` is clear |
| `drone_buzzer(note, ms)` / `controller_buzzer` | one `Buzzer`, sleep ms/1000 |
| `start_drone_buzzer` | `Buzzer` with time 65535, sleep 0.07 s |
| `set_drone_LED*` / `set_controller_LED*` | one `LightDefault`, sleep 0.005 s |
| `controller_draw_image` / `controller_draw_canvas` | clear screen, then one `DisplayDrawPoint` per dark pixel with 1 ms sleeps. `controller_draw_image` indexes pixels as `127*k + i` and stops at 8001, so its picture comes out skewed and cut short; the emulator draws whatever points arrive, so it shows the same |
| `get_lostconnection_data` / `update_lostconnection_data` | sends the request, but `storage.Parser` has no LostConnection parser, so the reply is thrown away and the getter always returns `[0, 0]`, on real hardware too |
| `set_motor_speed(fr, rr, rl, fl)` | one `Motor` packet (docstring: 0 to 1000 per motor), sleep 0.001 s. Floats make `sendMotor` return None without sending |

**Emulation consequences:**

1. **Hold TakeOff and Landing long enough to be seen.** If a state poll misses TakeOff, `takeoff()` keeps resending the TakeOff command for up to 4 s while the drone is already flying. On hardware TakeOff lasts about 2.2 s and Landing about 1.1 s (hardware notes).
2. **Report Moving only while a position move runs, and report it promptly.** The `move_*` loops have no timeout: a drone that never reports Moving hangs the script forever, and one that reports Moving too early skips the move.
3. **Clear `Motion_Calibrating`** after a realistic calibration time, or `reset_gyro()` never returns.
4. **Accept roughly 330 Control packets per second** without falling behind (`sendControlWhile`).
5. **Never answer faster or more reliably than hardware.** Requests sent within about 5 ms of another packet are lost on the radio hop. Replies take about 6 to 7 ms and about 1 in 8 is lost (hardware notes). The controller-to-USB hop itself doesn't lose close packets.

## Our decoder compared with `receiver.py`

`cde_protocol::Decoder` takes arbitrary byte chunks and returns `DecodeEvent::Frame` or `DecodeEvent::Error(FrameError)`. Every byte that isn't part of a good frame is reported in some error, so nothing is dropped silently. The variants are `Skipped`, `TooLong`, `BadCrc`, `Timeout` and `Truncated`.

It accepts the same frames as `receiver.py` (pinned by the noisy-stream fixtures), with these deliberate differences:

1. **Unknown ids are kept.** Frames with an unknown `dataType` or device id are passed through rather than dropped, so the emulator can log what a script sent. `Packet::decode` turns unknown data types into `Packet::Raw`.
2. **Broken sync is re-examined.** A byte that breaks the start sequence (a byte after `0x0A` that isn't `0x55`) is tried again as a possible start byte. So `0A 0A 55 …` decodes; `receiver.py` would lose that frame.
3. **The timeout byte is re-examined.** The 600 ms timeout applies only through `push_at(now, bytes)`; `push()` has no clock. The byte that trips the timeout is also re-examined instead of being dropped.
4. **Empty payloads are empty.** A zero-length frame has an empty payload instead of the previous frame's bytes.
5. **Bad payloads are reported.** A known data type whose payload fits none of its layouts gives `DecodeError::BadPayload` instead of a silent `None`.

The library never sends anything where differences 1 to 3 matter. They only make the emulator more forgiving and more talkative.

## Unsupported paths

- **Browser path.** `sys.platform == 'emscripten'` (Robolink's web editor, which uses Web Serial and `asyncio`) is **not supported** (SPEC: Non-goals). Its `_*_emscripten` functions differ in places. For example, `_get_state_data_emscripten` zeroes the battery when State data is more than 2 s stale. Nothing here describes that path.
- **Swarm.** `swarm.py` / `Drone(swarm=True)` uses the same frames through `asyncio` (`_open_swarm`, `_transfer_swarm`) and opens several controllers. It isn't checked here; multi-drone support (alliance practice) needs its own pass.
- **Firmware update.** The `Update` and `UpdateLocation` types (`tools/update.py`) are out of scope. The emulator logs them and never pretends to update.

## Coverage

`tools/fixtures/check_protocol_coverage.py` inspects the installed `protocol.py`. It runs in CI through `tools/fixtures/test_check_protocol_coverage.py` and checks:

- every `DataType` is in `ids.rs` with the same value;
- every `DataType` is in the packet table or in [unused](#data-types-unused-by-the-library);
- every type the library uses has a typed Rust layout;
- every payload class (anything with `getSize`/`toArray`) is named here and has a Rust type, or is listed as an unused class.

Results against `codrone_edu` 2.11:

| | Count |
| --- | --- |
| `DataType` values in the library | 85 |
| used by the library (named in `drone.py` or with a parser) | 55 |
| in the packet table above | 61 |
| listed as unused | 24 |
| in `ids.rs` | 85 |
| with a typed Rust layout | 61 |
| Rust layouts (`Packet` variants) | 74 |
| library payload classes | 85 |
| classes with a Rust type | 80 |
| classes listed as unused | 5 |

The packet table also covers six types the library can't use. Five have classes but no sender: `LED_rainbow`, `LED_flicker`, `LED_random`, `LED_individual` and `DisplayDrawImage`. The sixth, `Flow`, has a broken class.

Byte-level checks live in the fixtures:

- **Packets:** 168 library-built packets covering all 74 layouts, with edge values (negative, zero, max, float extremes). Many are cross-checked against the library's own `send*` helpers, and against its parsers where they exist.
- **Streams:** 2 noisy byte streams, decoded identically to `receiver.py`.
- **Enums:** 26 enum dumps.

## Open questions for hardware

1. **Controller State.** A controller answers `Request(State)` with a 23-byte payload (hardware notes, 2026-12-08). The library has no layout for it: `State.parse` returns `None`, so it's ignored. Its first byte `0x12` reads as `ModeSystem.Running`, and the second, `0x80`, matches `ModeController.Link`. The rest is unknown. The library only ever asks the Drone for State, but a drone that's off or out of range may lead the controller to answer. Capture several with known stick and mode changes to decode it.
2. **Who answers drone-addressed requests** when the drone is off? Joystick requests are addressed to the Drone, but the replies seen so far looked like the controller's 25 Hz LINK stream.
3. **Ping.** Does the drone answer `Ping`, and with what (`Ack`)?
4. **Acks.** Which commands produce an `Ack` (measured so far: `ModeController`), and how long does it take?
5. **Button pushes.** Are `Button` packets pushed only in LINK mode, as Joystick is? What are the event sequence and timing for a press and a hold?
6. **Mode switching.** Does `ModeController 0x10` stop the Joystick stream?
7. **Calibration time.** How long does `Motion_Calibrating` stay set after `ClearBias`?
8. **Buzzer `time` 65535.** Does the buzzer play until stopped, or for 65.5 s?
9. **`Motor` and `MotorSingle`.** Value range and units, and do they work in flight? **Props off only**, with an explicit go-ahead.
10. **Response rates.** What are the rates and latencies for each request type with the drone on? So far only the controller hop (about 0.3 ms) and Codrone-TUI's overall 6 to 7 ms are measured.
