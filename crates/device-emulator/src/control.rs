//! the json control port: one request object per line in, one response
//! object per line out, always {"ok":true,...} or {"ok":false,"error":"..."}.
//! for tests and later the app. commands are listed in docs/emulator.md.

use crate::device::{Device, LedRecord, SoundEvent, Stats, UnknownLog};
use crate::inputs::ButtonAction;
use crate::physics::{PhysicsMsg, PhysicsShared};
use crate::screen::{HEIGHT, WIDTH};
use crate::server::{DroneShared, lock};
use serde_json::{Map, Value, json};
use sim_core::frames;
use sim_core::math::{Quat, Vec3};
use sim_core::{Led, Snapshot};
use std::io::{BufRead, BufReader, ErrorKind, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::sync::mpsc;
use std::time::Duration;

const STICK_LIMIT: i64 = 100;
const PERCENT_MAX: f64 = 100.0;
/// add_wall waits this long for the physics thread
const PHYSICS_REPLY_TIMEOUT: Duration = Duration::from_secs(2);
const POLL: Duration = Duration::from_millis(100);

type Reply = Result<Value, String>;

/// what the control port can reach
pub struct ControlTarget {
    pub drones: Vec<Arc<DroneShared>>,
    pub physics: Arc<PhysicsShared>,
    /// called on {"cmd":"shutdown"}
    pub shutdown: Box<dyn Fn() + Send + Sync>,
}

impl ControlTarget {
    /// one request line to one response line (no newline)
    pub fn handle_line(&self, line: &str) -> String {
        let reply = serde_json::from_str::<Value>(line)
            .map_err(|e| format!("bad json: {e}"))
            .and_then(|req| self.handle(&req));
        let v = match reply {
            Ok(Value::Object(mut m)) => {
                m.insert("ok".into(), Value::Bool(true));
                Value::Object(m)
            }
            Ok(_) => json!({ "ok": true }),
            Err(error) => json!({ "ok": false, "error": error }),
        };
        v.to_string()
    }

    fn handle(&self, req: &Value) -> Reply {
        let cmd = req
            .get("cmd")
            .and_then(Value::as_str)
            .ok_or("missing \"cmd\"")?;
        match cmd {
            "snapshot" => Ok(snapshot_json(self.drone(req)?)),
            "set_sticks" => self.set_sticks(req),
            "button" => self.button(req),
            "screen" => Ok(screen_json(&lock(&self.drone(req)?.device))),
            "sounds" => Ok(sounds_json(&lock(&self.drone(req)?.device))),
            "add_wall" => self.add_wall(req),
            "clear_walls" => self.clear_walls(req),
            "set_floor_color" => self.set_floor_color(req),
            "reset" => self.reset(req),
            "set_battery" => self.set_battery(req),
            "stats" => Ok(self.stats()),
            "shutdown" => {
                (self.shutdown)();
                Ok(json!({}))
            }
            other => Err(format!("unknown cmd '{other}'")),
        }
    }

    /// "drone": 1-based id, 1 if left out
    fn drone(&self, req: &Value) -> Result<&Arc<DroneShared>, String> {
        let id = match req.get("drone") {
            None | Some(Value::Null) => 1,
            Some(v) => v.as_u64().ok_or("\"drone\" must be a whole number")?,
        };
        usize::try_from(id)
            .ok()
            .and_then(|i| i.checked_sub(1))
            .and_then(|i| self.drones.get(i))
            .ok_or_else(|| format!("no drone {id}, there are {}", self.drones.len()))
    }

    fn set_sticks(&self, req: &Value) -> Reply {
        let d = self.drone(req)?;
        let axis = |name: &str| -> Result<i8, String> {
            match req.get(name) {
                None => Ok(0),
                Some(v) => {
                    let n = v
                        .as_i64()
                        .ok_or(format!("\"{name}\" must be a whole number"))?;
                    if n.abs() > STICK_LIMIT {
                        return Err(format!("\"{name}\" must be -100..100, got {n}"));
                    }
                    Ok(n as i8)
                }
            }
        };
        let sticks = crate::inputs::StickPositions {
            lx: axis("lx")?,
            ly: axis("ly")?,
            rx: axis("rx")?,
            ry: axis("ry")?,
        };
        lock(&d.device).controller.sticks = sticks;
        Ok(json!({}))
    }

    fn button(&self, req: &Value) -> Reply {
        let d = self.drone(req)?;
        let code = req
            .get("code")
            .and_then(Value::as_u64)
            .and_then(|c| u16::try_from(c).ok())
            .filter(|c| *c != 0)
            .ok_or("\"code\" must be a button code 1..65535")?;
        let event = req.get("event").and_then(Value::as_str).unwrap_or("press");
        let action = match event {
            "press" => ButtonAction::Tap,
            "down" => ButtonAction::Down,
            "up" => ButtonAction::Up,
            "hold" => {
                let s = req
                    .get("hold_s")
                    .and_then(Value::as_f64)
                    .filter(|s| s.is_finite() && *s >= 0.0)
                    .ok_or("\"hold\" needs \"hold_s\" >= 0")?;
                ButtonAction::Hold(s)
            }
            other => {
                return Err(format!(
                    "\"event\" must be press, down, up or hold, not '{other}'"
                ));
            }
        };
        d.button(code, action);
        Ok(json!({}))
    }

    fn add_wall(&self, req: &Value) -> Reply {
        let d = self.drone(req)?;
        let distance = req
            .get("distance_m")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0)
            .ok_or("\"distance_m\" must be a number > 0")?;
        let (tx, rx) = mpsc::channel();
        d.send_physics(PhysicsMsg::AddWallAhead {
            drone: d.index,
            distance,
            reply: tx,
        });
        let wall = rx
            .recv_timeout(PHYSICS_REPLY_TIMEOUT)
            .map_err(|_| "physics thread didn't answer")?;
        Ok(json!({ "wall": { "point": vec3(wall.point), "normal": vec3(wall.normal) } }))
    }

    fn clear_walls(&self, req: &Value) -> Reply {
        let drone = match req.get("drone") {
            None | Some(Value::Null) => None,
            Some(_) => Some(self.drone(req)?.index),
        };
        let d = self.drones.first().ok_or("no drones")?;
        d.send_physics(PhysicsMsg::ClearWalls { drone });
        Ok(json!({}))
    }

    fn set_floor_color(&self, req: &Value) -> Reply {
        let d = self.drone(req)?;
        let color = req
            .get("color")
            .and_then(Value::as_str)
            .ok_or("\"color\" must be a string")?;
        let mut dev = lock(&d.device);
        if !dev.set_surface(color) {
            return Err(format!(
                "unknown color '{color}', known: {}",
                dev.surface_names().join(", ")
            ));
        }
        // the colour sensors read it from the drone's world in the physics
        d.send_physics(PhysicsMsg::SetFloorColor {
            drone: d.index,
            color: crate::colors::floor_color_of(dev.surface()),
        });
        Ok(json!({ "color": dev.surface() }))
    }

    fn reset(&self, req: &Value) -> Reply {
        let d = self.drone(req)?;
        d.send_physics(PhysicsMsg::Reset { drone: d.index });
        Ok(json!({}))
    }

    fn set_battery(&self, req: &Value) -> Reply {
        let d = self.drone(req)?;
        let pct = req
            .get("pct")
            .and_then(Value::as_f64)
            .filter(|p| (0.0..=PERCENT_MAX).contains(p))
            .ok_or("\"pct\" must be a number 0..100")?;
        d.send_physics(PhysicsMsg::SetBattery {
            drone: d.index,
            percent: pct,
        });
        Ok(json!({}))
    }

    fn stats(&self) -> Value {
        let drones: Vec<Value> = self
            .drones
            .iter()
            .map(|d| {
                let dev = lock(&d.device);
                let mut v = stats_json(&dev.stats, &dev.unknown);
                v["id"] = json!(d.id());
                v
            })
            .collect();
        let notices = lock(&self.physics.notices).clone();
        json!({
            "drones": drones,
            "physics": {
                "ticks": self.physics.ticks.load(Ordering::Relaxed),
                "lag_resets": self.physics.lag_resets.load(Ordering::Relaxed),
                "notices": notices,
            },
        })
    }
}

fn vec3(v: Vec3) -> Value {
    json!([v.x, v.y, v.z])
}

fn degrees(v: Vec3) -> Value {
    json!([v.x.to_degrees(), v.y.to_degrees(), v.z.to_degrees()])
}

/// roll, pitch, yaw in degrees
fn attitude(q: Quat) -> Value {
    let (r, p, y) = frames::euler(q);
    json!([r.to_degrees(), p.to_degrees(), y.to_degrees()])
}

fn led(l: Option<Led>) -> Value {
    l.map_or(
        Value::Null,
        |l| json!({ "mode": l.mode, "color": l.color, "interval": l.interval }),
    )
}

fn led_record(r: &LedRecord) -> Value {
    json!({
        "packet": r.packet,
        "mode": r.mode,
        "color": r.color,
        "interval": r.interval,
        "palette": r.palette,
    })
}

fn snapshot_json(d: &DroneShared) -> Value {
    let s = d.snapshot();
    let dev = lock(&d.device);
    let mut v = drone_state_json(&s);
    let extra = json!({
        "drone": d.id(),
        "port": d.port,
        "motors": {
            "speed_rad_s": s.motor_speeds,
            "duty": s.motor_duty,
            "last_motor_packet": dev.drone.motors,
            "last_motor_single": dev.drone.motor_single,
        },
        "leds": {
            "drone": led(s.led),
            "controller": dev.controller.led.as_ref().map(led_record),
            "drone_events": dev.drone.light_events.iter().map(led_record).collect::<Vec<_>>(),
        },
        "floor_color": dev.surface(),
        "controller": {
            "mode": dev.controller.mode.name(),
            "sticks": {
                "lx": dev.controller.sticks.lx,
                "ly": dev.controller.sticks.ly,
                "rx": dev.controller.sticks.rx,
                "ry": dev.controller.sticks.ry,
            },
            "backlight": dev.controller.backlight,
        },
        "lost_connection": {
            "time_neutral_ms": dev.drone.lost_connection.time_neutral,
            "time_landing_ms": dev.drone.lost_connection.time_landing,
            "time_stop_ms": dev.drone.lost_connection.time_stop,
        },
        "unknown_packets": unknown_list(&dev.unknown),
    });
    merge(&mut v, extra);
    v
}

/// the parts of a snapshot that come from sim-core alone
pub fn drone_state_json(s: &Snapshot) -> Value {
    let tp = s.telemetry_position();
    json!({
        "tick": s.tick,
        "sim_time_s": s.time,
        "truth": {
            "pos": vec3(s.truth.position),
            "vel": vec3(s.truth.velocity),
            "attitude": attitude(s.truth.attitude),
            "rates": degrees(s.truth.body_rates),
        },
        "estimate": {
            "pos": vec3(s.estimate.position),
            "vel": vec3(s.estimate.velocity),
            "attitude": attitude(s.estimate.attitude),
            "rates": degrees(s.estimate.body_rates),
        },
        "telemetry": {
            "pos": vec3(tp),
            "yaw": s.telemetry_yaw().to_degrees(),
        },
        "height": s.height,
        "on_ground": s.on_ground,
        "flight_state": format!("{:?}", s.flight_state),
        "movement_state": format!("{:?}", s.movement_state),
        "control_mode": format!("{:?}", s.control_mode),
        "speed_level": s.speed_level,
        "headless": s.headless,
        "battery_pct": s.battery.percent,
        "battery_v": s.battery.voltage,
        "trim": {
            "roll": s.trim.roll,
            "pitch": s.trim.pitch,
            "yaw": s.trim.yaw,
            "throttle": s.trim.throttle,
        },
        "counts": {
            "takeoffs": s.counts.takeoffs,
            "landings": s.counts.landings,
            "accidents": s.counts.accidents,
            "flight_time_s": s.counts.flight_time,
        },
        "gyro_calibrating": s.gyro_calibrating,
        "front_range_m": s.front_range,
        "sensors": sensors_json(&s.sensors),
    })
}

/// what the drone's sensors read (sim-core SensorReadings): ranges null when
/// timed out, colours null in the air, rates in deg/s
fn sensors_json(r: &sim_core::SensorReadings) -> Value {
    json!({
        "front_range_m": r.front_range_m,
        "bottom_range_m": r.bottom_range_m,
        "flow_velocity": vec3(r.flow_velocity),
        "flow_quality": r.flow_quality,
        "pressure_pa": r.pressure_pa,
        "drone_temperature_c": r.drone_temperature_c,
        "accel": vec3(r.accel),
        "gyro": degrees(r.gyro),
        "colors": r.colors.map(|c| json!({
            "hsvl": c.hsvl,
            "class": [c.class[0].name(), c.class[1].name()],
        })),
    })
}

fn merge(into: &mut Value, from: Value) {
    if let (Value::Object(a), Value::Object(b)) = (into, from) {
        a.extend(b);
    }
}

fn unknown_list(u: &UnknownLog) -> Vec<Value> {
    u.recent
        .iter()
        .map(|p| {
            json!({
                "t": p.t,
                "key": p.key,
                "data_type": p.data_type,
                "from": p.from,
                "to": p.to,
                "len": p.len,
                "reason": p.reason,
            })
        })
        .collect()
}

fn screen_json(dev: &Device) -> Value {
    let s = &dev.controller.screen;
    let texts: Vec<Value> = s
        .texts
        .iter()
        .map(|t| json!({ "x": t.x, "y": t.y, "font": t.font, "text": t.text }))
        .collect();
    json!({ "width": WIDTH, "height": HEIGHT, "rows": s.rows(), "texts": texts })
}

fn sound_json(e: &SoundEvent) -> Value {
    let mut m = Map::new();
    m.insert("t".into(), json!(e.t));
    m.insert("device".into(), json!(e.device));
    m.insert("kind".into(), json!(e.kind));
    m.insert("mode".into(), json!(e.mode));
    let names: &[&str] = if e.kind == "buzzer" {
        &["value", "time_ms"]
    } else {
        &["on_ms", "off_ms", "total_ms"]
    };
    for (name, value) in names.iter().zip(&e.values) {
        m.insert((*name).into(), json!(value));
    }
    Value::Object(m)
}

fn sounds_json(dev: &Device) -> Value {
    let events: Vec<Value> = dev.sounds.iter().map(sound_json).collect();
    json!({ "events": events })
}

fn stats_json(s: &Stats, u: &UnknownLog) -> Value {
    json!({
        "rx": s.rx,
        "tx": s.tx,
        "drops": {
            "radio_gap": s.radio_gap_drops,
            "radio_lost_replies": s.radio_lost_replies,
            "stream_errors": s.stream_errors,
        },
        "unknown": u.counts,
    })
}

/// serve one control client until it leaves
fn serve(target: &ControlTarget, stream: TcpStream) {
    let _ = stream.set_nodelay(true);
    let _ = stream.set_read_timeout(Some(POLL));
    let Ok(mut writer) = stream.try_clone() else {
        return;
    };
    let mut reader = BufReader::new(stream);
    let mut line = String::new();
    loop {
        match reader.read_line(&mut line) {
            Ok(0) => return,
            Ok(_) => {
                if !line.trim().is_empty() {
                    let mut out = target.handle_line(line.trim());
                    out.push('\n');
                    if writer.write_all(out.as_bytes()).is_err() {
                        return;
                    }
                }
                line.clear();
            }
            // a timeout keeps the partial line in `line`
            Err(e)
                if matches!(
                    e.kind(),
                    ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                ) =>
            {
                if stopping(target) {
                    return;
                }
            }
            Err(_) => return,
        }
    }
}

fn stopping(target: &ControlTarget) -> bool {
    target
        .drones
        .first()
        .is_some_and(|d| d.stop.load(Ordering::Relaxed))
}

/// accept control clients (any number at once) until stopped
pub fn spawn(
    target: Arc<ControlTarget>,
    listener: TcpListener,
) -> std::io::Result<std::thread::JoinHandle<()>> {
    std::thread::Builder::new()
        .name("control-accept".into())
        .spawn(move || {
            for incoming in listener.incoming() {
                if stopping(&target) {
                    return;
                }
                let Ok(stream) = incoming else {
                    continue;
                };
                let t = target.clone();
                let _ = std::thread::Builder::new()
                    .name("control-client".into())
                    .spawn(move || serve(&t, stream));
            }
        })
}
