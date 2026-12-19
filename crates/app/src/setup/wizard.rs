//! the python setup wizard's egui: one window over the main menu with four
//! pages: Python (the interpreters found, one by path, where to install),
//! Options (codrone-edu from PyPI, `codrone-sim enable`, the commands that
//! will run), Install (progress and the live log) and Done (how to run
//! hello.py). Skip for now and Close mark the setup done, so it doesn't
//! open by itself again; the main menu's "Python setup" opens it again

use super::{EnvPick, Page, Platform, SetupWizard, python, worker};
use crate::settings::Settings;
use crate::shared::AppState;
use crate::ui::{Palette, palette_of};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};

const WIDTH: f32 = 760.0;
const TITLE_SIZE: f32 = 22.0;
const HEADING_SIZE: f32 = 16.0;
const PATH_BOX_WIDTH: f32 = 470.0;
const BUTTON_SIZE: egui::Vec2 = egui::vec2(130.0, 30.0);
/// what the rest of a page takes around the interpreter list or the log
const PAGE_CHROME: f32 = 430.0;

pub fn draw(
    mut contexts: EguiContexts,
    state: Res<State<AppState>>,
    mut wizard: ResMut<SetupWizard>,
    mut settings: ResMut<Settings>,
) -> Result {
    if *state.get() != AppState::Menu || !wizard.open {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let pal = palette_of(&settings);
    // the list and the log take what the screen has left
    let room = (ctx.content_rect().height() - PAGE_CHROME).clamp(110.0, 360.0);
    let w = &mut *wizard;
    let mut close = false;
    egui::Window::new("Python setup")
        .id(egui::Id::new("python-setup-wizard"))
        .title_bar(false)
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
        .show(ctx, |ui| {
            ui.set_width(WIDTH);
            header(ui, w.page);
            ui.separator();
            close = match w.page {
                Page::Python => python_page(ui, w, &pal, room),
                Page::Options => options_page(ui, w, &pal),
                Page::Install => {
                    install_page(ui, w, room);
                    false
                }
                Page::Done => done_page(ui, w, &pal, room),
            };
        });
    if close {
        w.close(&mut settings);
    }
    Ok(())
}

fn header(ui: &mut egui::Ui, page: Page) {
    ui.horizontal(|ui| {
        ui.label(
            egui::RichText::new("Python setup")
                .size(TITLE_SIZE)
                .strong(),
        );
        ui.add_space(24.0);
        for (n, (p, name)) in [
            (Page::Python, "Python"),
            (Page::Options, "Options"),
            (Page::Install, "Install"),
            (Page::Done, "Done"),
        ]
        .into_iter()
        .enumerate()
        {
            if n > 0 {
                ui.label(egui::RichText::new("->").weak());
            }
            let text = egui::RichText::new(format!("{} {name}", n + 1));
            ui.label(if p == page {
                text.strong().underline()
            } else {
                text.weak()
            });
        }
    });
}

fn heading(ui: &mut egui::Ui, text: &str) {
    ui.add_space(6.0);
    ui.label(egui::RichText::new(text).strong().size(HEADING_SIZE));
}

fn wrapped(ui: &mut egui::Ui, text: impl Into<egui::RichText>) {
    ui.add(egui::Label::new(text.into()).wrap());
}

fn button(ui: &mut egui::Ui, text: &str, enabled: bool) -> bool {
    ui.add_enabled(enabled, egui::Button::new(text).min_size(BUTTON_SIZE))
        .clicked()
}

/// Skip for now on the left, the page's own buttons on the right
fn bottom_row(
    ui: &mut egui::Ui,
    left: &[(&str, bool)],
    right: &[(&str, bool)],
) -> (Option<usize>, Option<usize>) {
    let (mut l, mut r) = (None, None);
    ui.add_space(8.0);
    ui.separator();
    ui.horizontal(|ui| {
        for (n, (text, on)) in left.iter().enumerate() {
            if button(ui, text, *on) {
                l = Some(n);
            }
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            for (n, (text, on)) in right.iter().enumerate() {
                if button(ui, text, *on) {
                    r = Some(n);
                }
            }
        });
    });
    (l, r)
}

// ---------------------------------------------------------------- python

fn python_page(ui: &mut egui::Ui, w: &mut SetupWizard, pal: &Palette, room: f32) -> bool {
    wrapped(
        ui,
        "Scripts written with Robolink's codrone_edu library fly the simulator through the \
         codrone-sim package. This installs it into a Python on this computer, so that \
         \"codrone-sim run my_script.py\" works in a terminal.",
    );
    heading(ui, "Choose a Python");
    let scanning = w
        .worker
        .as_ref()
        .is_some_and(|x| matches!(x.job, worker::Job::Discover));
    let probing = w
        .worker
        .as_ref()
        .is_some_and(|x| matches!(x.job, worker::Job::Probe(_)));
    let need = w.need();
    let mut pick = None;
    egui::ScrollArea::vertical()
        .id_salt("setup-pythons")
        .max_height(room)
        .auto_shrink([false, true])
        .show(ui, |ui| {
            if w.found.is_empty() && !scanning {
                ui.label("No Python found on this computer.");
            }
            for (n, i) in w.found.iter().enumerate() {
                ui.horizontal(|ui| {
                    if ui.radio(w.selected == Some(n), i.version_text()).clicked() {
                        pick = Some(n);
                    }
                    match python::problem_word(i, need) {
                        None => {
                            let mut text = "ready".to_string();
                            if i.probe.as_ref().is_ok_and(|p| p.codrone_sim) {
                                text.push_str(", codrone-sim is in it");
                            }
                            ui.colored_label(pal.good, text);
                        }
                        Some(word) => {
                            let why = python::problem(i, need, w.platform).unwrap_or_default();
                            ui.colored_label(pal.warn, format!("can't be used: {word}"))
                                .on_hover_text(why);
                        }
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(egui::RichText::new(&i.source).small().weak());
                    });
                });
                ui.indent(("setup-python-path", n), |ui| {
                    ui.add(
                        egui::Label::new(
                            egui::RichText::new(i.path.display().to_string()).monospace(),
                        )
                        .wrap(),
                    );
                });
            }
        });
    if let Some(n) = pick {
        w.selected = Some(n);
        w.message = None;
    }
    let mut use_path = false;
    let mut rescan = false;
    ui.horizontal(|ui| {
        rescan = ui
            .add_enabled(!w.busy(), egui::Button::new("Look again"))
            .clicked();
        if scanning || probing {
            ui.spinner();
            ui.label(if scanning {
                "Looking for Python..."
            } else {
                "Asking that Python..."
            });
        }
    });
    ui.horizontal(|ui| {
        ui.label("Another Python:");
        let hint = match w.platform {
            Platform::Windows => "C:\\Python312\\python.exe",
            Platform::Unix => "/usr/bin/python3.12",
        };
        let r = ui.add_sized(
            egui::vec2(PATH_BOX_WIDTH, ui.spacing().interact_size.y),
            egui::TextEdit::singleline(&mut w.path_box).hint_text(hint),
        );
        use_path = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
        use_path |= ui
            .add_enabled(!w.busy(), egui::Button::new("Use it"))
            .clicked();
    });
    if rescan {
        w.rescan();
    }
    if use_path {
        w.use_path();
    }
    if let Some((bad, text)) = &w.message {
        ui.colored_label(if *bad { pal.bad } else { pal.good }, text);
    }

    heading(ui, "Where to install it");
    let default_venv = w
        .default_venv
        .as_ref()
        .map_or_else(|| "<data>/venv".into(), |d| d.display().to_string());
    match w.platform {
        Platform::Unix => {
            ui.radio_value(
                &mut w.env,
                EnvPick::Default,
                "The simulator's own virtual environment (recommended)",
            );
            ui.indent("setup-default-venv", |ui| {
                ui.label(egui::RichText::new(&default_venv).monospace());
                wrapped(
                    ui,
                    egui::RichText::new(
                        "Recent Ubuntu and Debian releases don't allow pip installs into the \
                         system Python, so codrone-sim gets an environment of its own. An \
                         existing one is reused.",
                    )
                    .weak(),
                );
            });
        }
        Platform::Windows => {
            ui.radio_value(
                &mut w.env,
                EnvPick::Default,
                "Into the chosen Python, for this user (recommended)",
            );
        }
    }
    ui.horizontal(|ui| {
        ui.radio_value(&mut w.env, EnvPick::Folder, "A virtual environment folder:");
        let r = ui.add_sized(
            egui::vec2(PATH_BOX_WIDTH - 60.0, ui.spacing().interact_size.y),
            egui::TextEdit::singleline(&mut w.venv_box).hint_text("made, or reused if it is one"),
        );
        if r.gained_focus() || r.changed() {
            w.env = EnvPick::Folder;
        }
    });
    if w.platform == Platform::Unix {
        ui.radio_value(
            &mut w.env,
            EnvPick::Direct,
            "Into the chosen Python itself (only for a Python that is a virtual environment already)",
        );
    }
    let blocker = if w.busy() { None } else { w.blocker() };
    if let Some(why) = &blocker {
        ui.add_space(4.0);
        ui.add(egui::Label::new(egui::RichText::new(why).color(pal.warn)).wrap());
    }
    let (l, r) = bottom_row(
        ui,
        &[("Skip for now", true)],
        &[("Next", blocker.is_none() && !w.busy())],
    );
    if r == Some(0) {
        w.page = Page::Options;
    }
    l == Some(0)
}

// ---------------------------------------------------------------- options

fn options_page(ui: &mut egui::Ui, w: &mut SetupWizard, pal: &Palette) -> bool {
    let py = w
        .chosen()
        .map(|i| format!("{} at {}", i.version_text(), i.path.display()))
        .unwrap_or_default();
    wrapped(ui, format!("Chosen: {py}"));
    heading(ui, "Options");
    ui.checkbox(
        &mut w.codrone_edu,
        "Install codrone-edu from PyPI (needs internet)",
    );
    ui.indent("setup-cde-note", |ui| {
        wrapped(
            ui,
            egui::RichText::new(
                "Robolink's codrone_edu library is not bundled with the simulator. Untick this \
                 when it is installed already or there is no internet; install it later with \
                 \"python -m pip install codrone-edu\" in the same Python.",
            )
            .weak(),
        );
    });
    ui.checkbox(&mut w.enable, "Run codrone-sim enable");
    ui.indent("setup-enable-note", |ui| {
        wrapped(
            ui,
            egui::RichText::new(
                "Then plain runs of this Python (python my_script.py, IDLE, an editor's Run \
                 button) fly the simulator while it runs, and the real drone when it doesn't. \
                 Without it, start scripts with codrone-sim run. Undo it with codrone-sim disable.",
            )
            .weak(),
        );
    });
    heading(ui, "These commands will run");
    w.refresh_preview();
    match w.preview.as_ref().map(|(_, p)| p) {
        Some(Ok(lines)) => {
            egui::Frame::group(ui.style()).show(ui, |ui| {
                ui.set_width(ui.available_width());
                for l in lines {
                    ui.add(
                        egui::Label::new(egui::RichText::new(format!("$ {l}")).monospace()).wrap(),
                    );
                }
            });
        }
        Some(Err(e)) => {
            ui.colored_label(pal.bad, e);
        }
        None => {}
    }
    let can = w.preview.as_ref().is_some_and(|(_, p)| p.is_ok());
    let (l, r) = bottom_row(
        ui,
        &[("Back", true), ("Skip for now", true)],
        &[("Install", can)],
    );
    if l == Some(0) {
        w.page = Page::Python;
    }
    if r == Some(0) {
        w.start_install();
    }
    l == Some(1)
}

// ---------------------------------------------------------------- install

/// the log, wrapped, scrolled to the end; `fixed` keeps its height while
/// it fills (the install page), else it shrinks to a short log
fn log_view(ui: &mut egui::Ui, text: &str, height: f32, fixed: bool, id: &str) {
    egui::Frame::group(ui.style()).show(ui, |ui| {
        egui::ScrollArea::vertical()
            .id_salt(id)
            .max_height(height)
            .auto_shrink([false, !fixed])
            .stick_to_bottom(true)
            .show(ui, |ui| {
                ui.add(
                    egui::Label::new(egui::RichText::new(text).monospace())
                        .wrap()
                        .selectable(true),
                );
            });
    });
}

fn install_page(ui: &mut egui::Ui, w: &mut SetupWizard, room: f32) {
    let (fraction, text) = match &w.step {
        Some((index, total, title)) => (
            (*index as f32 + 0.5) / (*total).max(1) as f32,
            format!("Step {} of {total}: {title}", index + 1),
        ),
        None => (0.02, "Getting ready".into()),
    };
    ui.horizontal(|ui| {
        ui.spinner();
        ui.label(egui::RichText::new(text).strong());
    });
    ui.add(egui::ProgressBar::new(fraction).animate(true));
    wrapped(
        ui,
        egui::RichText::new(
            "pip can take a minute or two, more on a slow connection. The simulator keeps running.",
        )
        .weak(),
    );
    log_view(ui, &w.log_text, room + 60.0, true, "setup-log");
    let (_, r) = bottom_row(ui, &[], &[("Cancel", w.installing())]);
    if r == Some(0) {
        w.cancel();
    }
}

// ---------------------------------------------------------------- done

/// the command in a box, whole (wrapped, selectable), with Copy
fn command_box(ui: &mut egui::Ui, text: &str) {
    egui::Frame::group(ui.style()).show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.horizontal(|ui| {
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Min), |ui| {
                if ui.button("Copy").clicked() {
                    ui.ctx().copy_text(text.to_string());
                }
                ui.with_layout(egui::Layout::left_to_right(egui::Align::Min), |ui| {
                    ui.add(
                        egui::Label::new(egui::RichText::new(text).monospace().strong())
                            .wrap()
                            .selectable(true),
                    );
                });
            });
        });
    });
}

fn done_page(ui: &mut egui::Ui, w: &mut SetupWizard, pal: &Palette, room: f32) -> bool {
    let mut close = false;
    match w.result.clone() {
        Some(Ok(f)) => {
            ui.colored_label(
                pal.good,
                egui::RichText::new(format!("codrone-sim is installed in Python {}:", f.version))
                    .strong(),
            );
            ui.label(egui::RichText::new(f.python.display().to_string()).monospace());
            for p in &f.problems {
                ui.add(egui::Label::new(egui::RichText::new(p).color(pal.warn)).wrap());
            }
            heading(ui, "Run a script");
            wrapped(
                ui,
                "The simulator runs while this app is open. To fly the example script, run this \
                 in a terminal:",
            );
            command_box(ui, &f.run_command);
            if let Some(note) = f.powershell_note() {
                ui.label(egui::RichText::new(format!("({note})")).small());
            }
            wrapped(
                ui,
                "hello.py pairs with the drone, takes off, hovers for a few seconds and lands. \
                 Your own scripts run the same way: put their path in place of hello.py.",
            );
            if f.enabled && f.problems.is_empty() {
                wrapped(
                    ui,
                    "codrone-sim enable is on: plain runs of this Python fly the simulator too \
                     while it runs.",
                );
            }
            ui.add_space(4.0);
            egui::CollapsingHeader::new("What the setup did")
                .id_salt("setup-done-log")
                .show(ui, |ui| {
                    log_view(ui, &w.log_text, room, false, "setup-done-log-rows")
                });
            let (l, r) = bottom_row(ui, &[("Set up again", true)], &[("Close", true)]);
            if l == Some(0) {
                w.open_wizard();
                w.page = Page::Python;
                w.rescan();
            }
            close = r == Some(0);
        }
        Some(Err(e)) => {
            ui.colored_label(
                pal.bad,
                egui::RichText::new("The setup didn't finish.").strong(),
            );
            ui.add(egui::Label::new(egui::RichText::new(&e).color(pal.bad)).wrap());
            ui.add_space(4.0);
            log_view(ui, &w.log_text, room, false, "setup-failed-log");
            let (l, r) = bottom_row(
                ui,
                &[("Back", true), ("Skip for now", true)],
                &[("Try again", true)],
            );
            if l == Some(0) {
                w.page = Page::Python;
                if w.found.is_empty() {
                    w.rescan();
                }
            }
            if r == Some(0) {
                w.start_install();
            }
            close = l == Some(1);
        }
        None => {
            w.page = Page::Python;
        }
    }
    close
}
