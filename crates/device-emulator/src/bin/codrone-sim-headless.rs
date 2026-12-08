//! codrone-sim-headless: the simulator without graphics, for the python
//! hook (python/codrone_sim) and tests. prints one ready json line to stdout,
//! logs to stderr, and stops on stdin eof or the control port's shutdown.
//!
//! ctrl+c / sigterm end the process the default way (std has no signal
//! handling and the workspace denies unsafe), so the discovery file can be
//! left behind then; it carries our pid so readers can tell it's stale.

use device_emulator::args::{self, USAGE};
use device_emulator::discovery::DiscoveryFile;
use device_emulator::{Config, Emulator};
use std::io::{Read, Write};
use std::process::ExitCode;

fn main() -> ExitCode {
    let argv: Vec<String> = std::env::args().skip(1).collect();
    let options = match args::parse(&argv) {
        Ok(o) => o,
        Err(e) => {
            eprintln!("codrone-sim-headless: {e}\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    if options.help {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    }
    let config = match Config::from_cli(&options) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("codrone-sim-headless: {e}");
            return ExitCode::from(2);
        }
    };
    match run(config) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("codrone-sim-headless: {e}");
            ExitCode::FAILURE
        }
    }
}

fn run(config: Config) -> std::io::Result<()> {
    let discovery_path = config.discovery_file.clone();
    eprintln!(
        "[device-emulator] profile {}, {} drone(s), realism {}, seed {}",
        config.profile_source,
        config.drones,
        config.realism_name(),
        config.seed
    );
    let emulator = Emulator::start(config)?;
    let line = emulator.ready_line();

    let discovery = match &discovery_path {
        Some(path) => match DiscoveryFile::write(path, &line, std::process::id()) {
            Ok(f) => Some(f),
            Err(e) => {
                eprintln!(
                    "[device-emulator] couldn't write the discovery file {}: {e}",
                    path.display()
                );
                None
            }
        },
        None => None,
    };

    let mut out = std::io::stdout().lock();
    writeln!(out, "{line}")?;
    out.flush()?;
    drop(out);

    let stop = emulator.stop_handle();
    std::thread::Builder::new()
        .name("stdin-watch".into())
        .spawn(move || {
            let mut sink = [0u8; 256];
            let mut stdin = std::io::stdin();
            while matches!(stdin.read(&mut sink), Ok(n) if n > 0) {}
            eprintln!("[device-emulator] stdin closed, shutting down");
            stop.trigger();
        })?;

    emulator.wait_for_shutdown();
    emulator.shutdown();
    drop(discovery);
    eprintln!("[device-emulator] stopped");
    Ok(())
}
