//! `realistic-codrone-sim --setup-python`: the setup without a window.
//! prints what it finds and each step's output, saves the choice in the
//! settings and ends with the python and the command that runs a script.
//! exit code 0 = done, 1 = failed or a step had a problem

use super::flow::{self, Event, Machine};
use super::run::ProcessRunner;

fn print_event(e: Event) {
    match e {
        Event::Note(n) => println!("{n}"),
        Event::Step {
            index,
            total,
            title,
            command,
        } => {
            println!();
            println!("[{}/{total}] {title}", index + 1);
            println!("    $ {command}");
        }
        Event::Output(l) => println!("    {l}"),
    }
}

/// runs the setup, returns the exit code
pub fn run(args: &super::SetupArgs) -> u8 {
    let req = args.request();
    let machine = Machine::real();
    println!("Realistic CoDrone Sim: setting up Python for codrone_edu scripts");
    let runner = ProcessRunner::new();
    match flow::run_setup(&req, &machine, &runner, &mut print_event) {
        Err(e) => {
            eprintln!();
            eprintln!("setup failed: {e}");
            1
        }
        Ok(f) => {
            if let Err(e) = super::save_choice(Some(&f.python)) {
                eprintln!("the settings weren't saved: {e}");
            }
            println!();
            for p in &f.problems {
                eprintln!("problem: {p}");
            }
            if f.problems.is_empty() {
                println!("setup done.");
            } else {
                println!("setup finished with problems (above); codrone-sim is installed.");
            }
            if f.enabled && f.problems.is_empty() {
                println!("this python's normal runs now fly the simulator while it runs");
            }
            println!("python: {} ({})", f.python.display(), f.version);
            println!("run scripts with: {}", f.run_command);
            if let Some(note) = f.powershell_note() {
                println!("({note})");
            }
            u8::from(!f.problems.is_empty())
        }
    }
}
