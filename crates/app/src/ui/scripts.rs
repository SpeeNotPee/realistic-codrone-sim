//! the scripts panel: hook status, how to run a script from a terminal, and
//! run / stop of `codrone-sim run <script>` with a console.

use super::runner::{self, RunState, ScriptRunner, Stream};
use super::{UiData, palette_of};
use crate::settings::Settings;
use crate::shared::{AppState, OpenPanels};
use crate::sim_link::SimLink;
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use std::path::{Path, PathBuf};

#[derive(Resource)]
pub struct ScriptsUi {
    pub runner: ScriptRunner,
    pub path: String,
    /// 1-based
    pub drone: usize,
    exe: Option<runner::Launcher>,
    exe_checked: bool,
    /// the setup python `exe` was found for
    checked_for: String,
    error: Option<String>,
}

impl ScriptsUi {
    pub fn new(data: &UiData, last_script: &str) -> ScriptsUi {
        ScriptsUi {
            runner: ScriptRunner::new(data.console_lines),
            path: last_script.to_string(),
            drone: 1,
            exe: None,
            exe_checked: false,
            checked_for: String::new(),
            error: None,
        }
    }

    /// `setup_python`: settings `setup.python`, the python the setup installed into
    fn find_exe(&mut self, setup_python: &str) -> Option<runner::Launcher> {
        // again after the python setup ran while the app was open
        let changed = self.checked_for != setup_python;
        if !self.exe_checked || changed || self.exe.as_ref().is_some_and(|l| !l.program.is_file()) {
            self.exe = runner::find_launcher(
                setup_python,
                std::env::var_os("PATH").as_deref(),
                &runner::default_roots(),
            );
            self.exe_checked = true;
            self.checked_for = setup_python.to_string();
        }
        self.exe.clone()
    }
}

/// every frame: move the child's output into the console
pub fn poll(mut st: ResMut<ScriptsUi>) {
    st.runner.poll();
}

/// stop the child when the app exits
pub fn stop_on_exit(mut exits: MessageReader<AppExit>, mut st: ResMut<ScriptsUi>) {
    if exits.read().next().is_some() {
        st.runner.stop();
    }
}

pub fn draw(
    mut contexts: EguiContexts,
    state: Res<State<AppState>>,
    mut panels: ResMut<OpenPanels>,
    mut st: ResMut<ScriptsUi>,
    link: Res<SimLink>,
    mut settings: ResMut<Settings>,
) -> Result {
    if *state.get() != AppState::Flying || !panels.scripts {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let pal = palette_of(&settings);
    let st = &mut *st;
    let mut open = panels.scripts;
    let rect = ctx.content_rect();
    egui::Window::new("Scripts")
        .open(&mut open)
        .default_pos([rect.center().x - 330.0, rect.bottom() - 380.0])
        .default_size([660.0, 340.0])
        .show(ctx, |ui| {
            // ------------------------------------------------ hook status
            ui.label(egui::RichText::new("Hook status").strong());
            let emu = link.emulator();
            egui::Grid::new("hook").num_columns(2).spacing([12.0, 2.0]).show(ui, |ui| {
                ui.label("simulator");
                match (&link.start_error, emu) {
                    (Some(e), _) => ui.colored_label(pal.bad, e),
                    (None, Some(_)) => ui.colored_label(pal.good, "running"),
                    (None, None) => ui.colored_label(pal.bad, "not running"),
                };
                ui.end_row();
                ui.label("discovery file");
                match &link.discovery_path {
                    Some(p) if p.is_file() => ui.monospace(p.display().to_string()),
                    Some(p) => ui.colored_label(pal.warn, format!("{} (missing)", p.display())),
                    None => ui.colored_label(pal.warn, "off: codrone-sim run can't find the app"),
                };
                ui.end_row();
                ui.label("drone TCP port");
                ui.monospace(emu.map_or("-".into(), |e| {
                    e.drone_ports()
                        .iter()
                        .enumerate()
                        .map(|(i, p)| format!("drone {}: 127.0.0.1:{p}", i + 1))
                        .collect::<Vec<_>>()
                        .join(", ")
                }));
                ui.end_row();
                ui.label("control port");
                ui.monospace(emu.map_or("-".into(), |e| format!("127.0.0.1:{}", e.control_port())));
                ui.end_row();
                ui.label("script connected");
                if link.script_connected() {
                    ui.colored_label(pal.good, format!("yes (drone {})", link.drone + 1));
                } else {
                    ui.label("no");
                }
                ui.end_row();
            });
            ui.label(egui::RichText::new("From a terminal (same Python environment as codrone-sim):").small());
            ui.monospace("codrone-sim run my_script.py");
            ui.label(
                egui::RichText::new(
                    "codrone-sim run never falls back to the real controller, so a script started here or there \
                     can't fly a real drone.",
                )
                .small(),
            );
            ui.separator();

            // ------------------------------------------------ run / stop
            let exe = st.find_exe(&settings.setup.python);
            ui.horizontal(|ui| {
                ui.label("Script");
                let edit = ui.add(
                    egui::TextEdit::singleline(&mut st.path)
                        .hint_text("path/to/my_script.py")
                        .desired_width(330.0),
                );
                if edit.lost_focus() && settings.ui.last_script != st.path {
                    settings.ui.last_script = st.path.clone();
                }
                let drones = emu.map_or(1, |e| e.drones().len()).max(1);
                egui::ComboBox::from_id_salt("target")
                    .selected_text(format!("drone {}", st.drone))
                    .width(80.0)
                    .show_ui(ui, |ui| {
                        for d in 1..=drones {
                            ui.selectable_value(&mut st.drone, d, format!("drone {d}"));
                        }
                    });
                let running = st.runner.running();
                let can_run = !running && exe.is_some() && emu.is_some() && !st.path.trim().is_empty();
                if ui.add_enabled(can_run, egui::Button::new(egui::RichText::new("Run").size(16.0))).clicked()
                    && let Some(exe) = &exe
                {
                    let script = PathBuf::from(st.path.trim());
                    st.error = None;
                    if !script.is_file() {
                        st.error = Some(format!("no such file: {}", script.display()));
                    } else {
                        // absolute, because the child runs in the script's folder
                        let script = std::path::absolute(&script).unwrap_or(script);
                        let args = runner::run_args(&script, st.drone, link.discovery_path.as_deref());
                        let args = [exe.prefix.clone(), args].concat();
                        let cwd = script.parent().filter(|p| !p.as_os_str().is_empty()).map(Path::to_path_buf);
                        if let Err(e) = st.runner.start(&exe.program, &args, cwd.as_deref()) {
                            st.error = Some(e);
                        }
                        settings.ui.last_script = st.path.clone();
                    }
                }
                if ui.add_enabled(running, egui::Button::new(egui::RichText::new("Stop").size(16.0))).clicked() {
                    // spec: Stop sends an emergency stop and ends the process
                    if link.airborne() {
                        link.emergency_stop();
                    }
                    st.runner.stop();
                }
            });
            match &exe {
                Some(l) => ui.label(egui::RichText::new(format!("runs {}", l.describe())).small()),
                None => ui.colored_label(
                    pal.bad,
                    format!(
                        "{} not found: not set up by the Python setup (main menu), not on PATH, not in a .venv \
                         next to the app. Run the Python setup from the main menu.",
                        runner::exe_name()
                    ),
                ),
            };
            if let Some(e) = &st.error {
                ui.colored_label(pal.bad, e);
            }
            let status = match st.runner.state() {
                RunState::Idle => "idle".to_string(),
                RunState::Running { pid } => format!("running (pid {pid})"),
                RunState::Exited { code: Some(c) } => format!("finished, exit code {c}"),
                RunState::Exited { code: None } => "stopped".to_string(),
            };
            ui.horizontal(|ui| {
                ui.label(format!("Status: {status}"));
                if ui.small_button("Clear console").clicked() {
                    st.runner.clear();
                }
            });

            // ------------------------------------------------ console
            egui::Frame::new()
                .fill(egui::Color32::from_gray(18))
                .inner_margin(4)
                .show(ui, |ui| {
                    egui::ScrollArea::vertical()
                        .stick_to_bottom(true)
                        .auto_shrink([false, false])
                        .max_height(160.0)
                        .show(ui, |ui| {
                            for line in &st.runner.console {
                                let colour = match line.stream {
                                    Stream::Stdout => egui::Color32::from_gray(220),
                                    Stream::Stderr => pal.warn,
                                    Stream::App => pal.info,
                                };
                                ui.label(egui::RichText::new(&line.text).monospace().color(colour));
                            }
                        });
                });
        });
    panels.scripts = open;
    Ok(())
}
