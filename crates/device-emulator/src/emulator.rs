//! an emulator run: binds the ports (127.0.0.1 only), starts the physics,
//! drone and control threads, and stops them again. the binary and the
//! integration tests both drive it through this.

use crate::args::{Config, realism_name};
use crate::control::{self, ControlTarget};
use crate::device::{Device, DeviceSetup, Stream, stream_seed};
use crate::physics::{self, Physics, PhysicsShared};
use crate::server::{self, Clock, DroneShared};
use serde::Serialize;
use sim_core::Environment;
use std::net::{SocketAddr, TcpListener};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;

/// the ready line's drone entry
#[derive(Clone, Debug, Serialize, PartialEq)]
pub struct ReadyDrone {
    pub id: usize,
    pub port: u16,
}

/// the one json line printed on startup (and written to the discovery file)
#[derive(Clone, Debug, Serialize, PartialEq)]
pub struct Ready {
    pub event: &'static str,
    pub version: &'static str,
    pub pid: u32,
    pub drones: Vec<ReadyDrone>,
    pub control_port: u16,
    pub realism: &'static str,
    pub capture: bool,
}

/// a one shot "please stop" that can be waited on
#[derive(Default)]
pub struct StopSignal {
    flag: Arc<AtomicBool>,
    asked: Mutex<bool>,
    cv: Condvar,
}

impl StopSignal {
    pub fn trigger(&self) {
        *self
            .asked
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = true;
        self.cv.notify_all();
    }

    pub fn wait(&self) {
        let mut asked = self
            .asked
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        while !*asked {
            asked = self
                .cv
                .wait(asked)
                .unwrap_or_else(std::sync::PoisonError::into_inner);
        }
    }
}

/// a running emulator
pub struct Emulator {
    config: Config,
    drones: Vec<Arc<DroneShared>>,
    control_port: u16,
    signal: Arc<StopSignal>,
    threads: Vec<JoinHandle<()>>,
    stopped: bool,
}

fn bind(port: u16) -> std::io::Result<TcpListener> {
    TcpListener::bind(SocketAddr::from(([127, 0, 0, 1], port)))
}

fn environment(config: &Config) -> Environment {
    Environment {
        realism: config.realism,
        ..Environment::ideal()
    }
}

impl Emulator {
    pub fn start(config: Config) -> std::io::Result<Emulator> {
        let listeners = (0..config.drones)
            .map(|i| {
                bind(if config.port_base == 0 {
                    0
                } else {
                    config.port_base + i as u16
                })
            })
            .collect::<std::io::Result<Vec<_>>>()?;
        let control_listener = bind(config.control_port)?;
        let control_port = control_listener.local_addr()?.port();

        let env = environment(&config);
        let ids: Vec<u8> = (1..=config.drones as u8).collect();
        let seeds: Vec<u64> = ids
            .iter()
            .map(|&id| stream_seed(config.seed, id, Stream::Physics))
            .collect();
        let physics = Physics::new(&config.profile, env, &seeds);
        let shared: Arc<PhysicsShared> = Arc::new(physics.shared());
        let (tx, rx) = mpsc::channel();
        let signal = Arc::new(StopSignal::default());
        let stop = signal.flag.clone();
        let clock = Clock::new();

        let mut threads = vec![physics::spawn(physics, shared.clone(), rx, stop.clone())?];
        let mut drones = Vec::new();
        for (i, listener) in listeners.into_iter().enumerate() {
            let port = listener.local_addr()?.port();
            let device = Device::new(&DeviceSetup {
                drone_id: ids[i],
                profile: config.profile.clone(),
                env,
                realism: config.realism,
                edition: config.edition,
                seed: config.seed,
            });
            let d = Arc::new(DroneShared::new(
                i,
                clock,
                device,
                shared.clone(),
                tx.clone(),
                stop.clone(),
                port,
            ));
            threads.extend(server::spawn(&d, listener)?);
            drones.push(d);
        }

        let s = signal.clone();
        let target = Arc::new(ControlTarget {
            drones: drones.clone(),
            physics: shared,
            shutdown: Box::new(move || s.trigger()),
        });
        threads.push(control::spawn(target, control_listener)?);
        Ok(Emulator {
            config,
            drones,
            control_port,
            signal,
            threads,
            stopped: false,
        })
    }

    pub fn drone_ports(&self) -> Vec<u16> {
        self.drones.iter().map(|d| d.port).collect()
    }

    pub fn control_port(&self) -> u16 {
        self.control_port
    }

    pub fn drones(&self) -> &[Arc<DroneShared>] {
        &self.drones
    }

    pub fn ready(&self) -> Ready {
        Ready {
            event: "ready",
            version: env!("CARGO_PKG_VERSION"),
            pid: std::process::id(),
            drones: self
                .drones
                .iter()
                .map(|d| ReadyDrone {
                    id: d.id(),
                    port: d.port,
                })
                .collect(),
            control_port: self.control_port,
            realism: realism_name(self.config.realism),
            capture: true,
        }
    }

    /// the ready json on one line
    pub fn ready_line(&self) -> String {
        serde_json::to_string(&self.ready()).unwrap_or_default()
    }

    /// ask the run to stop (what the shutdown command does)
    pub fn request_shutdown(&self) {
        self.signal.trigger();
    }

    /// a handle the binary's stdin thread can use to ask for a stop
    pub fn stop_handle(&self) -> Arc<StopSignal> {
        self.signal.clone()
    }

    /// block until something asks the run to stop
    pub fn wait_for_shutdown(&self) {
        self.signal.wait();
    }

    /// stop every thread and wait for them
    pub fn shutdown(mut self) {
        self.stop_threads();
    }

    fn stop_threads(&mut self) {
        if self.stopped {
            return;
        }
        self.stopped = true;
        self.signal.trigger();
        self.signal.flag.store(true, Ordering::Relaxed);
        for d in &self.drones {
            server::wake_listener(d.port);
            server::wake_scheduler(d);
        }
        server::wake_listener(self.control_port);
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

impl Drop for Emulator {
    fn drop(&mut self) {
        self.stop_threads();
    }
}
