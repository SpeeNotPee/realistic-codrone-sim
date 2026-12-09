//! the input hub: owns the serial thread (real controllers, hot plug) and
//! the gilrs thread (gamepads). every sample goes straight to the sink on
//! the device's own thread, so the app can forward it to the emulator with
//! no frame delay. `devices()` is what the controller panel shows.

use crate::params::InputParams;
use crate::{InputSource, PilotInput, Sink};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::JoinHandle;

/// what to start
#[derive(Clone, Debug)]
pub struct HubConfig {
    /// look for real controllers (needs feature "serial")
    pub serial: bool,
    /// read gamepads (needs feature "gamepad")
    pub gamepads: bool,
    /// only use this serial port instead of scanning by usb vendor id
    pub serial_port: Option<String>,
    /// timing and processing settings (data/inputs.toml)
    pub params: InputParams,
    /// gamepad button and axis layout
    pub gamepad_mapping: crate::gamepad_map::GamepadMapping,
}

impl Default for HubConfig {
    fn default() -> HubConfig {
        HubConfig {
            serial: true,
            gamepads: true,
            serial_port: None,
            params: InputParams::bundled(),
            gamepad_mapping: crate::gamepad_map::GamepadMapping::default(),
        }
    }
}

/// one device as the controller panel shows it
#[derive(Clone, Debug, PartialEq)]
pub struct DeviceStatus {
    pub source: InputSource,
    pub connected: bool,
    /// controller only: true once LINK (0x80) was acked or its push stream is
    /// seen, false when the push stream stopped (Mode button pressed)
    pub link_mode: Option<bool>,
    /// a frame came from a DRONE (0x10): a real drone is switched on and
    /// paired. the app shows a danger banner
    pub drone_detected: bool,
    pub firmware: Option<String>,
    pub samples_per_s: f64,
    /// controller only: Joystick request to reply, recent median
    pub round_trip_ms: Option<f64>,
    pub last: Option<PilotInput>,
    pub last_error: Option<String>,
}

impl DeviceStatus {
    pub fn new(source: InputSource) -> DeviceStatus {
        DeviceStatus {
            source,
            connected: true,
            link_mode: None,
            drone_detected: false,
            firmware: None,
            samples_per_s: 0.0,
            round_trip_ms: None,
            last: None,
            last_error: None,
        }
    }
}

/// the device list the threads keep up to date
#[derive(Default)]
#[cfg_attr(not(any(feature = "serial", feature = "gamepad")), allow(dead_code))]
pub(crate) struct Registry {
    devices: Mutex<Vec<DeviceStatus>>,
}

#[cfg_attr(not(any(feature = "serial", feature = "gamepad")), allow(dead_code))]
impl Registry {
    fn lock(&self) -> MutexGuard<'_, Vec<DeviceStatus>> {
        self.devices
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    /// replace (or add) the entry for `status.source`
    pub(crate) fn put(&self, status: DeviceStatus) {
        let mut d = self.lock();
        match d.iter_mut().find(|s| s.source == status.source) {
            Some(s) => *s = status,
            None => d.push(status),
        }
    }

    pub(crate) fn snapshot(&self) -> Vec<DeviceStatus> {
        self.lock().clone()
    }
}

/// everything a device thread needs
#[derive(Clone)]
#[cfg_attr(not(any(feature = "serial", feature = "gamepad")), allow(dead_code))]
pub(crate) struct HubShared {
    pub(crate) sink: Arc<Sink>,
    pub(crate) registry: Arc<Registry>,
    pub(crate) stop: Arc<AtomicBool>,
}

#[cfg_attr(not(any(feature = "serial", feature = "gamepad")), allow(dead_code))]
impl HubShared {
    pub(crate) fn stopping(&self) -> bool {
        self.stop.load(Ordering::Relaxed)
    }

    pub(crate) fn emit(&self, input: PilotInput) {
        (self.sink)(input);
    }
}

/// the running input threads. Send + Sync; stop() or drop ends them and puts
/// every controller it switched to LINK back into remote control mode
pub struct InputHub {
    shared: HubShared,
    threads: Mutex<Vec<JoinHandle<()>>>,
    errors: Vec<String>,
}

impl InputHub {
    pub fn start(config: HubConfig, sink: Box<dyn Fn(PilotInput) + Send + Sync>) -> InputHub {
        let shared = HubShared {
            sink: Arc::new(sink),
            registry: Arc::new(Registry::default()),
            stop: Arc::new(AtomicBool::new(false)),
        };
        #[allow(unused_mut)]
        let mut threads = Vec::new();
        let mut errors = Vec::new();
        #[cfg(feature = "serial")]
        if config.serial {
            match crate::serial::spawn_scanner(&config, shared.clone()) {
                Ok(t) => threads.push(t),
                Err(e) => errors.push(format!("serial thread: {e}")),
            }
        }
        #[cfg(not(feature = "serial"))]
        if config.serial {
            errors.push("built without the serial feature".into());
        }
        #[cfg(feature = "gamepad")]
        if config.gamepads {
            match crate::gamepad::spawn(&config, shared.clone()) {
                Ok(t) => threads.push(t),
                Err(e) => errors.push(format!("gamepad thread: {e}")),
            }
        }
        #[cfg(not(feature = "gamepad"))]
        if config.gamepads {
            errors.push("built without the gamepad feature".into());
        }
        InputHub {
            shared,
            threads: Mutex::new(threads),
            errors,
        }
    }

    /// every device seen since start, connected or not
    pub fn devices(&self) -> Vec<DeviceStatus> {
        self.shared.registry.snapshot()
    }

    /// problems starting the threads (missing feature, os error)
    pub fn errors(&self) -> &[String] {
        &self.errors
    }

    /// stop every thread; controllers go back to remote control mode
    pub fn stop(self) {
        self.stop_threads();
    }

    fn stop_threads(&self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        let threads = std::mem::take(
            &mut *self
                .threads
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner),
        );
        for t in threads {
            let _ = t.join();
        }
    }
}

impl Drop for InputHub {
    fn drop(&mut self) {
        self.stop_threads();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_send_sync<T: Send + Sync>() {}

    #[test]
    fn the_hub_is_send_and_sync() {
        assert_send_sync::<InputHub>();
        assert_send_sync::<DeviceStatus>();
    }

    #[test]
    fn a_hub_with_nothing_enabled_has_no_devices_and_stops() {
        let hub = InputHub::start(
            HubConfig {
                serial: false,
                gamepads: false,
                ..HubConfig::default()
            },
            Box::new(|_| {}),
        );
        assert!(hub.devices().is_empty());
        assert!(hub.errors().is_empty());
        hub.stop();
    }

    #[test]
    fn the_registry_replaces_entries_by_source() {
        let r = Registry::default();
        r.put(DeviceStatus::new(InputSource::Keyboard));
        let mut s = DeviceStatus::new(InputSource::Keyboard);
        s.samples_per_s = 5.0;
        s.connected = false;
        r.put(s);
        let all = r.snapshot();
        assert_eq!(all.len(), 1);
        assert_eq!(all[0].samples_per_s, 5.0);
        assert!(!all[0].connected);
    }
}
