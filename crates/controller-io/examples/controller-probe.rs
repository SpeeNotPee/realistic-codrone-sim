//! controller-probe: check the real CoDrone EDU controller with the
//! simulator's own controller code, DRONE SWITCHED OFF.
//!
//! ```text
//! cargo run -p controller-io --example controller-probe
//! cargo run -p controller-io --example controller-probe -- --port /dev/ttyACM0 --seconds 60
//! ```
//!
//! shows the port, firmware, LINK state, live sticks and buttons, samples per
//! second, the joystick round trip and a loud warning if a drone answers.
//! quit with Enter, q or Ctrl+C; the controller goes back to the remote
//! control state (0x10) either way. it only ever sends what controller-io's
//! allowlist permits (mode switch and data requests here).
//!
//! Ctrl+C: std can't catch signals without unsafe code (denied in this
//! workspace), so the probe runs its work in a child process in its own
//! process group. Ctrl+C ends only the parent; the child sees its stdin close,
//! restores 0x10 and exits. `--no-guard` runs everything in one process.

use controller_io::params::InputParams;
use controller_io::serial::{SerialTransport, find_ports};
use controller_io::session::{DriveEnd, Session, drive};
use controller_io::{DeviceStatus, PilotInput, buttons};
use std::io::{BufRead, Read, Write};
use std::process::{Command, ExitCode, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const USAGE: &str = "\
usage: controller-probe [--port PATH] [--seconds N] [--no-guard]
  --port PATH   use this serial port instead of looking for usb vendor id 0x0483
  --seconds N   stop by itself after N seconds (default: run until Enter, q or Ctrl+C)
  --no-guard    don't run the work in a child process (Ctrl+C then skips the restore)
keep the drone switched OFF.";
const PRINT_EVERY: Duration = Duration::from_millis(500);
const RESCAN: Duration = Duration::from_secs(1);
const WORKER_FLAG: &str = "--worker";

#[derive(Default)]
struct Options {
    port: Option<String>,
    seconds: Option<f64>,
    no_guard: bool,
    worker: bool,
}

fn parse(args: &[String]) -> Result<Options, String> {
    let mut o = Options::default();
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--port" => o.port = Some(it.next().ok_or("--port needs a path")?.clone()),
            "--seconds" => {
                let v = it.next().ok_or("--seconds needs a number")?;
                o.seconds = Some(v.parse().map_err(|_| format!("bad --seconds {v}"))?);
            }
            "--no-guard" => o.no_guard = true,
            WORKER_FLAG => o.worker = true,
            "-h" | "--help" => return Err(String::new()),
            other => return Err(format!("unknown argument {other}")),
        }
    }
    Ok(o)
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let o = match parse(&args) {
        Ok(o) => o,
        Err(e) => {
            if !e.is_empty() {
                eprintln!("controller-probe: {e}");
            }
            eprintln!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    if o.worker || o.no_guard {
        return work(&o);
    }
    guard(&args)
}

/// run the worker as a child in its own process group and feed it our stdin
fn guard(args: &[String]) -> ExitCode {
    let Ok(exe) = std::env::current_exe() else {
        eprintln!("controller-probe: can't find my own executable, running unguarded");
        return work(&parse(args).unwrap_or_default());
    };
    let mut cmd = Command::new(exe);
    cmd.args(args).arg(WORKER_FLAG).stdin(Stdio::piped());
    #[cfg(unix)]
    {
        use std::os::unix::process::CommandExt;
        cmd.process_group(0);
    }
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NEW_PROCESS_GROUP: u32 = 0x0000_0200;
        cmd.creation_flags(CREATE_NEW_PROCESS_GROUP);
    }
    let mut child = match cmd.spawn() {
        Ok(c) => c,
        Err(e) => {
            eprintln!("controller-probe: couldn't start the worker ({e}), running unguarded");
            return work(&parse(args).unwrap_or_default());
        }
    };
    let mut to_child = child.stdin.take();
    // forward lines until q / an empty line / eof, then close the child's stdin
    let stdin = std::io::stdin();
    for line in stdin.lock().lines() {
        let Ok(line) = line else { break };
        let l = line.trim();
        if l.is_empty() || l.eq_ignore_ascii_case("q") {
            break;
        }
        if let Some(w) = to_child.as_mut() {
            let _ = writeln!(w, "{l}");
        }
    }
    drop(to_child);
    match child.wait() {
        Ok(s) if s.success() => ExitCode::SUCCESS,
        _ => ExitCode::FAILURE,
    }
}

/// what the probe saw, for the summary
#[derive(Default)]
struct Seen {
    samples: u64,
    min: [i8; 4],
    max: [i8; 4],
    presses: Vec<(u16, u32)>,
    held: u16,
    last: Option<PilotInput>,
}

impl Seen {
    fn add(&mut self, i: &PilotInput) {
        self.samples += 1;
        let v = [
            i.sticks.left_x,
            i.sticks.left_y,
            i.sticks.right_x,
            i.sticks.right_y,
        ];
        for k in 0..4 {
            self.min[k] = self.min[k].min(v[k]);
            self.max[k] = self.max[k].max(v[k]);
        }
        let new = i.buttons & !self.held;
        for (bit, _) in buttons::NAMES {
            if new & bit != 0 {
                match self.presses.iter_mut().find(|(b, _)| *b == bit) {
                    Some((_, n)) => *n += 1,
                    None => self.presses.push((bit, 1)),
                }
            }
        }
        self.held = i.buttons;
        self.last = Some(i.clone());
    }
}

fn status_line(st: &DeviceStatus) -> String {
    let link = match st.link_mode {
        Some(true) => "LINK",
        Some(false) => "not LINK (Mode button?)",
        None => "waiting for LINK",
    };
    let (sticks, held) = st
        .last
        .as_ref()
        .map_or(("sticks -".to_string(), "-".to_string()), |l| {
            (
                format!(
                    "L x{:+4} y{:+4}  R x{:+4} y{:+4}",
                    l.sticks.left_x, l.sticks.left_y, l.sticks.right_x, l.sticks.right_y
                ),
                buttons::describe(l.buttons),
            )
        });
    let rt = st
        .round_trip_ms
        .map_or("-".into(), |r| format!("{r:.2} ms"));
    let mut line = format!(
        "{link:<10} {sticks}  buttons {held:<10} {:5.0} samples/s  round trip {rt}",
        st.samples_per_s
    );
    if st.drone_detected {
        line.push_str("  !!! A DRONE ANSWERED: SWITCH THE DRONE OFF !!!");
    }
    if let Some(e) = &st.last_error {
        line.push_str(&format!("  ({e})"));
    }
    line
}

fn work(o: &Options) -> ExitCode {
    let params = InputParams::bundled().serial;
    println!("controller-probe: keep the drone switched OFF. quit with Enter, q or Ctrl+C.");
    let stop = Arc::new(AtomicBool::new(false));
    {
        // stdin closing (the guard parent quit or died) or a line = stop
        let stop = stop.clone();
        let _ = std::thread::Builder::new()
            .name("stdin".into())
            .spawn(move || {
                let mut buf = [0u8; 64];
                let _ = std::io::stdin().read(&mut buf);
                stop.store(true, Ordering::Relaxed);
            });
    }
    if let Some(s) = o.seconds {
        let stop = stop.clone();
        let _ = std::thread::Builder::new()
            .name("timer".into())
            .spawn(move || {
                std::thread::sleep(Duration::from_secs_f64(s.max(0.0)));
                stop.store(true, Ordering::Relaxed);
            });
    }
    let seen = Arc::new(Mutex::new(Seen::default()));
    let mut final_status: Option<DeviceStatus> = None;
    let mut said_waiting = false;
    while !stop.load(Ordering::Relaxed) {
        let port = match &o.port {
            Some(p) => Some(p.clone()),
            None => match find_ports(params.vendor_id) {
                Ok(ports) => {
                    if !ports.is_empty() {
                        for p in &ports {
                            println!(
                                "found {} (usb {:04x}:{:04x} {})",
                                p.name,
                                p.vid,
                                p.pid,
                                p.product.as_deref().unwrap_or("?")
                            );
                        }
                    }
                    ports.first().map(|p| p.name.clone())
                }
                Err(e) => {
                    println!("listing serial ports failed: {e}");
                    None
                }
            },
        };
        let Some(port) = port else {
            if !said_waiting {
                println!(
                    "no serial port with usb vendor id {:#06x}: plug the controller in (rescanning every second)",
                    params.vendor_id
                );
                said_waiting = true;
            }
            std::thread::sleep(RESCAN);
            continue;
        };
        said_waiting = false;
        let transport = match SerialTransport::open(&port, &params) {
            Ok(t) => t,
            Err(e) => {
                println!("{e}");
                std::thread::sleep(RESCAN);
                continue;
            }
        };
        println!(
            "opened {port} at {} baud, switching to LINK (0x80)",
            params.baud
        );
        let status: Arc<Mutex<Option<DeviceStatus>>> = Arc::default();
        let (st2, seen2, stop2, p2, port2) = (
            status.clone(),
            seen.clone(),
            stop.clone(),
            params.clone(),
            port.clone(),
        );
        let worker = std::thread::spawn(move || {
            let mut session = Session::new(&port2, p2, Instant::now());
            drive(
                transport,
                &mut session,
                &stop2,
                &|i| {
                    if let Ok(mut s) = seen2.lock() {
                        s.add(&i);
                    }
                },
                &|s| {
                    if let Ok(mut st) = st2.lock() {
                        *st = Some(s);
                    }
                },
            )
        });
        let mut firmware_shown = false;
        while !worker.is_finished() {
            std::thread::sleep(PRINT_EVERY);
            let st = status.lock().ok().and_then(|s| s.clone());
            if let Some(st) = st {
                if !firmware_shown && let Some(fw) = &st.firmware {
                    println!("controller firmware {fw}");
                    firmware_shown = true;
                }
                println!("{}", status_line(&st));
                final_status = Some(st);
            }
        }
        match worker.join() {
            Ok(DriveEnd::Stopped) => {
                println!("stopped: remote control mode (0x10) restored on {port}");
                break;
            }
            Ok(DriveEnd::Unplugged(why)) => {
                println!("{port}: {why}. plug it back in to continue");
            }
            Err(_) => {
                println!("the probe thread panicked (remote control mode was still restored)");
                break;
            }
        }
    }
    let s = seen.lock().map(|s| summary(&s, final_status.as_ref()));
    if let Ok(text) = s {
        println!("{text}");
    }
    ExitCode::SUCCESS
}

fn summary(s: &Seen, st: Option<&DeviceStatus>) -> String {
    let axes = ["left x", "left y", "right x", "right y"];
    let mut out = String::from("\n--- summary (paste this into the hardware notes) ---\n");
    out.push_str(&format!("samples: {}\n", s.samples));
    for (k, name) in axes.iter().enumerate() {
        out.push_str(&format!(
            "{name:8} min {:+4}  max {:+4}\n",
            s.min[k], s.max[k]
        ));
    }
    let presses: Vec<String> = s
        .presses
        .iter()
        .map(|(b, n)| format!("{} x{n}", buttons::describe(*b)))
        .collect();
    out.push_str(&format!(
        "buttons pressed: {}\n",
        if presses.is_empty() {
            "none".into()
        } else {
            presses.join(", ")
        }
    ));
    if let Some(st) = st {
        out.push_str(&format!(
            "firmware {}  link {:?}  round trip {}  drone detected {}\n",
            st.firmware.as_deref().unwrap_or("?"),
            st.link_mode,
            st.round_trip_ms
                .map_or("-".into(), |r| format!("{r:.2} ms")),
            st.drone_detected
        ));
    }
    out
}
