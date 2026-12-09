//! real controllers over usb serial (feature "serial"): port discovery the
//! way codrone_edu does it (the first serial port with usb vendor id 1155,
//! here every one of them, for two controllers), 57600 baud, a hot plug
//! scanner, and one thread per controller running `session::drive`.

use crate::InputSource;
use crate::hub::{DeviceStatus, HubConfig, HubShared};
use crate::params::SerialParams;
use crate::session::{DriveEnd, Session, drive};
use crate::transport::Transport;
use std::collections::BTreeSet;
use std::io;
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// how often the scanner looks at the stop flag between rescans
const STOP_POLL: Duration = Duration::from_millis(20);

/// a serial port that looks like a codrone edu controller
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PortInfo {
    pub name: String,
    pub vid: u16,
    pub pid: u16,
    pub product: Option<String>,
    pub serial_number: Option<String>,
}

/// every serial port with the controller's usb vendor id
pub fn find_ports(vendor_id: u16) -> io::Result<Vec<PortInfo>> {
    let ports = serialport::available_ports().map_err(io::Error::other)?;
    Ok(ports
        .into_iter()
        .filter_map(|p| match p.port_type {
            serialport::SerialPortType::UsbPort(u) if u.vid == vendor_id => Some(PortInfo {
                name: p.port_name,
                vid: u.vid,
                pid: u.pid,
                product: u.product,
                serial_number: u.serial_number,
            }),
            _ => None,
        })
        .collect())
}

/// the real port behind the Transport trait
pub struct SerialTransport {
    port: Box<dyn serialport::SerialPort>,
    timeout: Duration,
}

impl SerialTransport {
    pub fn open(name: &str, p: &SerialParams) -> io::Result<SerialTransport> {
        let port = serialport::new(name, p.baud)
            .timeout(p.read_timeout)
            .open()
            .map_err(|e| {
                let denied =
                    e.kind() == serialport::ErrorKind::Io(io::ErrorKind::PermissionDenied);
                let hint = if denied {
                    " (permission denied: install packaging/linux/99-codrone-edu.rules or join the dialout group, see docs/controller.md)"
                } else {
                    ""
                };
                io::Error::other(format!("{name}: {e}{hint}"))
            })?;
        Ok(SerialTransport {
            port,
            timeout: p.read_timeout,
        })
    }
}

impl Transport for SerialTransport {
    fn write_all(&mut self, bytes: &[u8]) -> io::Result<()> {
        io::Write::write_all(&mut self.port, bytes)
    }

    fn read(&mut self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
        if timeout != self.timeout {
            self.port.set_timeout(timeout).map_err(io::Error::other)?;
            self.timeout = timeout;
        }
        match io::Read::read(&mut self.port, buf) {
            Err(e) if e.kind() == io::ErrorKind::TimedOut => Ok(0),
            other => other,
        }
    }
}

/// run one controller until the hub stops or it's unplugged
fn run_controller(name: &str, transport: SerialTransport, p: SerialParams, shared: &HubShared) {
    let mut session = Session::new(name, p, Instant::now());
    let registry = shared.registry.clone();
    let end = drive(
        transport,
        &mut session,
        &shared.stop,
        &|input| shared.emit(input),
        &|status| registry.put(status),
    );
    if let DriveEnd::Unplugged(why) = end {
        eprintln!("[controller-io] {name}: {why}");
    }
}

/// the hot plug scanner thread
pub(crate) fn spawn_scanner(config: &HubConfig, shared: HubShared) -> io::Result<JoinHandle<()>> {
    let p = config.params.serial.clone();
    let fixed = config.serial_port.clone();
    std::thread::Builder::new()
        .name("controller-scan".into())
        .spawn(move || scan(&p, fixed.as_deref(), &shared))
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

fn scan(p: &SerialParams, fixed: Option<&str>, shared: &HubShared) {
    let active: Arc<Mutex<BTreeSet<String>>> = Arc::default();
    let mut threads: Vec<JoinHandle<()>> = Vec::new();
    let mut reported: BTreeSet<String> = BTreeSet::new();
    while !shared.stopping() {
        let names: Vec<String> = match fixed {
            Some(name) => vec![name.to_string()],
            None => match find_ports(p.vendor_id) {
                Ok(ports) => ports.into_iter().map(|i| i.name).collect(),
                Err(e) => {
                    if reported.insert(format!("scan: {e}")) {
                        eprintln!("[controller-io] listing serial ports failed: {e}");
                    }
                    Vec::new()
                }
            },
        };
        for name in names {
            if lock(&active).contains(&name) {
                continue;
            }
            let source = InputSource::Controller { port: name.clone() };
            match SerialTransport::open(&name, p) {
                Ok(t) => {
                    reported.remove(&name);
                    lock(&active).insert(name.clone());
                    shared.registry.put(DeviceStatus::new(source));
                    let (s, a, params, n) =
                        (shared.clone(), active.clone(), p.clone(), name.clone());
                    let spawned = std::thread::Builder::new()
                        .name(format!("controller {name}"))
                        .spawn(move || {
                            run_controller(&n, t, params, &s);
                            lock(&a).remove(&n);
                        });
                    match spawned {
                        Ok(h) => threads.push(h),
                        Err(e) => {
                            lock(&active).remove(&name);
                            eprintln!("[controller-io] {name}: no thread: {e}");
                        }
                    }
                }
                Err(e) => {
                    let mut st = DeviceStatus::new(source);
                    st.connected = false;
                    st.last_error = Some(e.to_string());
                    shared.registry.put(st);
                    if reported.insert(name.clone()) {
                        eprintln!("[controller-io] {e}");
                    }
                }
            }
        }
        threads.retain(|t| !t.is_finished());
        let until = Instant::now() + p.rescan_interval;
        while Instant::now() < until && !shared.stopping() {
            std::thread::sleep(STOP_POLL);
        }
    }
    for t in threads {
        let _ = t.join();
    }
}
