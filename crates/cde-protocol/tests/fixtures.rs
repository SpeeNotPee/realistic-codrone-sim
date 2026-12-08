//! conformance with the real library: every packet in
//! tests/fixtures/library_packets.json (written by
//! tools/fixtures/gen_cde_fixtures.py from codrone_edu's own encoders) must
//! decode to the library's field values and encode back byte for byte, and our
//! decoder must find the same frames as the library's receiver.py in noisy
//! streams.

mod common;

use std::collections::BTreeSet;

use cde_protocol::enums::*;
use cde_protocol::{DataType, DecodeEvent, Decoder, DeviceType, FieldValue, Frame, LAYOUTS};
use common::json::{self, Json};
use common::{accounted_bytes, frames, hex, to_hex};

/// (enum name, [(variant, value)]) for every enum we mirror from the library
fn our_enums() -> Vec<(&'static str, Vec<(&'static str, u64)>)> {
    macro_rules! table {
        ( $( $e:ident ),* ) => {
            vec![ $( (
                stringify!($e),
                $e::ALL.iter().map(|v| (v.name(), v.raw() as u64)).collect(),
            ) ),* ]
        };
    }
    table!(
        DataType,
        DeviceType,
        CommandType,
        ModeSystem,
        ModeFlight,
        ModeControlFlight,
        ModeMovement,
        FlightEvent,
        Headless,
        SensorOrientation,
        ModeController,
        ModeUpdate,
        LightModeDrone,
        LightModeController,
        BuzzerMode,
        VibratorMode,
        DisplayPixel,
        DisplayFont,
        DisplayAlign,
        DisplayLine,
        ButtonEvent,
        JoystickDirection,
        JoystickEvent,
        MonitorHeaderType,
        MonitorDataType,
        CardColorIndex
    )
}

/// None_ / LED_rainbow / CpuID style names compared loosely
fn loose(name: &str) -> String {
    name.replace('_', "").to_lowercase()
}

fn fixtures() -> Json {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/library_packets.json"
    );
    let text = std::fs::read_to_string(path).expect("run tools/fixtures/gen_cde_fixtures.py");
    json::parse(&text)
}

fn packets(fx: &Json) -> &[Json] {
    fx.get("packets").as_array()
}

/// decodes one fixture's bytes, which must be exactly one clean frame
fn only_frame(bytes: &[u8]) -> Frame {
    let mut d = Decoder::new();
    let mut events = d.push(bytes);
    events.extend(d.finish());
    match &events[..] {
        [DecodeEvent::Frame(frame)] => frame.clone(),
        other => panic!("wanted one frame, got {other:?}"),
    }
}

/// fixed byte arrays show up as lists of ints on our side, hex in the json
fn list_as_bytes(items: &[FieldValue]) -> Option<Vec<u8>> {
    items
        .iter()
        .map(|item| match item {
            FieldValue::Int(v) => u8::try_from(*v).ok(),
            _ => None,
        })
        .collect()
}

fn same(actual: &FieldValue, expected: &Json) -> bool {
    match (actual, expected) {
        (FieldValue::Int(v), Json::Number(_)) => *v == expected.as_i128(),
        // the json float is the exact f32 value the library put on the wire
        (FieldValue::Float(v), Json::Number(_)) => {
            v.to_bits() == (expected.as_f64() as f32).to_bits()
        }
        (FieldValue::Bytes(b), Json::Str(s)) => to_hex(b) == *s,
        // CardList.card is a python list of ints, a byte tail on our side
        (FieldValue::Bytes(b), Json::Array(e)) => {
            b.len() == e.len() && b.iter().zip(e).all(|(x, y)| *x as i128 == y.as_i128())
        }
        (FieldValue::List(items), Json::Str(s)) => list_as_bytes(items) == Some(hex(s)),
        (FieldValue::List(items), Json::Array(e)) => {
            items.len() == e.len() && items.iter().zip(e).all(|(a, b)| same(a, b))
        }
        (FieldValue::Struct(fields), Json::Object(map)) => {
            fields.len() == map.len()
                && fields
                    .iter()
                    .all(|(name, value)| map.get(*name).is_some_and(|e| same(value, e)))
        }
        _ => false,
    }
}

#[test]
fn fixture_file_is_from_the_library_and_not_empty() {
    let fx = fixtures();
    assert!(fx.get("library").as_str().starts_with("codrone-edu "));
    assert!(packets(&fx).len() > 150);
}

#[test]
fn every_fixture_decodes_to_the_library_fields() {
    let fx = fixtures();
    for p in packets(&fx) {
        let desc = p.get("description").as_str();
        let frame = only_frame(&hex(p.get("hex").as_str()));
        assert_eq!(
            frame.data_type as i128,
            p.get("data_type").as_i128(),
            "{desc}"
        );
        assert_eq!(frame.from as i128, p.get("from").as_i128(), "{desc}");
        assert_eq!(frame.to as i128, p.get("to").as_i128(), "{desc}");

        let packet = frame.packet().unwrap_or_else(|e| panic!("{desc}: {e}"));
        assert_eq!(packet.name(), p.get("variant").as_str(), "{desc}");
        let actual = FieldValue::Struct(packet.fields());
        assert!(
            same(&actual, p.get("fields")),
            "{desc}: fields differ\n ours: {actual:?}\n json: {:?}",
            p.get("fields")
        );
    }
}

#[test]
fn every_fixture_encodes_back_byte_for_byte() {
    let fx = fixtures();
    for p in packets(&fx) {
        let bytes = hex(p.get("hex").as_str());
        let frame = only_frame(&bytes);
        let packet = frame.packet().unwrap();
        let from = DeviceType::from_raw(frame.from).unwrap();
        let to = DeviceType::from_raw(frame.to).unwrap();
        let again = packet.to_frame(from, to).encode().unwrap();
        assert_eq!(
            to_hex(&again),
            to_hex(&bytes),
            "{}",
            p.get("description").as_str()
        );
    }
}

#[test]
fn fixtures_cover_every_layout() {
    let fx = fixtures();
    let seen: BTreeSet<&str> = packets(&fx)
        .iter()
        .map(|p| p.get("variant").as_str())
        .collect();
    let missing: Vec<_> = LAYOUTS
        .iter()
        .map(|l| l.name)
        .filter(|name| !seen.contains(name))
        .collect();
    assert!(missing.is_empty(), "no library fixture for {missing:?}");
}

#[test]
fn every_mirrored_enum_matches_the_library() {
    let fx = fixtures();
    let lib = fx.get("enums");
    for (name, ours) in our_enums() {
        let theirs = lib.get(name).as_object();
        let mut want: Vec<(String, u64)> = theirs
            .iter()
            .map(|(n, v)| (loose(n), v.as_i128() as u64))
            .collect();
        let mut got: Vec<(String, u64)> = ours.iter().map(|(n, v)| (loose(n), *v)).collect();
        want.sort();
        got.sort();
        assert_eq!(got, want, "{name} differs from the library");
    }
}

#[test]
fn noisy_streams_give_the_same_frames_as_receiver_py() {
    let fx = fixtures();
    let streams = fx.get("streams").as_array();
    assert!(!streams.is_empty());
    for stream in streams {
        let bytes = hex(stream.get("hex").as_str());
        let expected: Vec<String> = stream
            .get("frames")
            .as_array()
            .iter()
            .map(|f| f.as_str().to_string())
            .collect();

        // feed in uneven chunks to also cover split frames
        let mut d = Decoder::new();
        let mut events = Vec::new();
        for (i, chunk) in bytes.chunks(37).enumerate() {
            let (a, b) = chunk.split_at(chunk.len().min(i % 5));
            events.extend(d.push(a));
            events.extend(d.push(b));
        }
        events.extend(d.finish());

        let ours: Vec<String> = frames(&events)
            .iter()
            .map(|f| to_hex(&f.encode().unwrap()))
            .collect();
        assert_eq!(ours, expected, "{}", stream.get("description").as_str());
        assert_eq!(accounted_bytes(&events), bytes.len());
    }
}
