//! the match flow's egui: the drills and competition lists and the match
//! setup (menu pages), the countdown, timer and live score, the training
//! view's course panel (progress checklist, event feed, manual-entry
//! buttons, visual observer ball loading) and the end of match summary with
//! the breakdown, the score timeline and the personal best. match view shows
//! only the timer and the score (spec)

use super::{
    ActiveCourse, Bests, Catalog, CourseEntry, Mode, Page, PlayMenu, Session, Setup, bests, flow,
    load_course, realism_name,
};
use crate::settings::Settings;
use crate::shared::{AppState, FlightView, OpenPanels};
use crate::sim_link::{RealismPref, SimLink};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use courses::matchflow::MatchPhase;

/// keys that load a ball at loading station 1, 2 (visual observers)
pub const LOAD_KEYS: [KeyCode; 2] = [KeyCode::KeyB, KeyCode::KeyN];
const LOAD_KEY_NAMES: [&str; 2] = ["B", "N"];
const EVENTS_SHOWN: usize = 8;
const PAGE_WIDTH: f32 = 560.0;
const TIMER_SIZE: f32 = 40.0;
const SCORE_SIZE: f32 = 28.0;
const COUNTDOWN_SIZE: f32 = 120.0;
/// the performance overlay's height in the top right corner, px
const PERF_OVERLAY_CLEAR: f32 = 300.0;
/// "GO" stays up this long into the match, s
const GO_SHOWN_S: f64 = 1.0;

fn panel_frame() -> egui::Frame {
    egui::Frame::new()
        .fill(egui::Color32::from_black_alpha(170))
        .corner_radius(6.0)
        .inner_margin(egui::Margin::same(10))
}

fn white(text: impl Into<String>) -> egui::RichText {
    egui::RichText::new(text).color(egui::Color32::WHITE)
}

fn grey(text: impl Into<String>) -> egui::RichText {
    egui::RichText::new(text).color(egui::Color32::LIGHT_GRAY)
}

fn best_text(b: Option<&bests::Best>) -> String {
    match b {
        Some(b) if b.by_time => match b.time_s {
            Some(t) => format!("best {t:.1} s ({} points)", b.score),
            None => format!("best {} points, not finished", b.score),
        },
        Some(b) => format!("best {} ({})", b.score, flow::elapsed_text(b.elapsed_s)),
        None => "no best yet".to_string(),
    }
}

fn realism_pref_now(link: &SimLink) -> RealismPref {
    match crate::ui::bridge::environment(link).map(|e| e.realism) {
        Some(sim_core::Realism::Realistic) => RealismPref::Realistic,
        _ => RealismPref::Ideal,
    }
}

pub(super) fn open_setup(
    menu: &mut PlayMenu,
    entry: &CourseEntry,
    from: Page,
    catalog: &Catalog,
    link: &SimLink,
) {
    let course = load_course(&entry.path, &catalog.library).ok();
    let battery = course
        .as_ref()
        .and_then(|c| c.course.start.first().and_then(|s| s.battery))
        .unwrap_or(100.0);
    menu.setup = Some(Setup {
        entry: entry.clone(),
        from,
        course,
        battery,
        realism: realism_pref_now(link),
    });
    menu.page = Page::Setup;
}

/// the drills, competition and setup pages of the main menu
#[allow(clippy::too_many_arguments)]
pub fn play_menu(
    mut contexts: EguiContexts,
    state: Res<State<AppState>>,
    mut next: ResMut<NextState<AppState>>,
    mut menu: ResMut<PlayMenu>,
    catalog: Res<Catalog>,
    bests: Res<Bests>,
    link: Res<SimLink>,
    settings: Res<Settings>,
    mut active: ResMut<ActiveCourse>,
    mut session: ResMut<Session>,
) -> Result {
    if *state.get() != AppState::Menu || menu.page == Page::Main {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let pal = crate::ui::palette_of(&settings);
    let realism = realism_name(realism_pref_now(&link));
    let page = menu.page;
    let title = match page {
        Page::Drills => "Practice drills",
        Page::Competition => "Competition: Mission 2027 Fast Track",
        _ => "Match setup",
    };
    egui::Window::new(title)
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
        .default_width(PAGE_WIDTH)
        .show(ctx, |ui| {
            ui.set_min_width(PAGE_WIDTH);
            match page {
                Page::Drills | Page::Competition => {
                    let list = if page == Page::Drills {
                        &catalog.drills
                    } else {
                        &catalog.competition
                    };
                    if list.is_empty() {
                        ui.label(format!(
                            "No course files in assets/courses/{}.",
                            if page == Page::Drills {
                                "drills"
                            } else {
                                "fast-track"
                            }
                        ));
                    }
                    let mut chosen = None;
                    egui::ScrollArea::vertical()
                        .max_height(480.0)
                        .show(ui, |ui| {
                            for e in list {
                                ui.group(|ui| {
                                    ui.set_width(PAGE_WIDTH - 20.0);
                                    ui.horizontal(|ui| {
                                        let label =
                                            egui::RichText::new(&e.name).strong().size(16.0);
                                        let enabled = e.error.is_none();
                                        if ui
                                            .add_enabled(enabled, egui::Button::new(label))
                                            .clicked()
                                        {
                                            chosen = Some(e.clone());
                                        }
                                        if let Some(m) = &e.mission {
                                            ui.label(flow::label_of(m));
                                        }
                                        ui.with_layout(
                                            egui::Layout::right_to_left(egui::Align::Center),
                                            |ui| {
                                                let b = bests.0.get(
                                                    &e.key,
                                                    e.mission.as_deref().unwrap_or(""),
                                                    realism,
                                                );
                                                ui.label(format!("{} ({realism})", best_text(b)));
                                            },
                                        );
                                    });
                                    if let Some(p) = &e.problems {
                                        ui.add(
                                            egui::Label::new(
                                                egui::RichText::new(format!("problems: {p}"))
                                                    .small()
                                                    .color(pal.warn),
                                            )
                                            .wrap(),
                                        );
                                    }
                                    match &e.error {
                                        Some(err) => {
                                            ui.colored_label(
                                                pal.bad,
                                                format!("doesn't load: {err}"),
                                            );
                                        }
                                        None if !e.description.is_empty() => {
                                            ui.add(
                                                egui::Label::new(
                                                    egui::RichText::new(&e.description).small(),
                                                )
                                                .wrap(),
                                            );
                                        }
                                        None => {}
                                    }
                                });
                            }
                        });
                    if let Some(e) = chosen {
                        open_setup(&mut menu, &e, page, &catalog, &link);
                    }
                    ui.add_space(6.0);
                    if ui.button("Back").clicked() {
                        menu.page = Page::Main;
                    }
                }
                Page::Setup => {
                    let mut start: Option<bool> = None;
                    let mut back = false;
                    if let Some(setup) = &mut menu.setup {
                        let e = &setup.entry;
                        ui.label(egui::RichText::new(&e.name).strong().size(18.0));
                        egui::Grid::new("setup-grid")
                            .num_columns(2)
                            .spacing([16.0, 6.0])
                            .show(ui, |ui| {
                                ui.label("Mission");
                                ui.label(
                                    e.mission.as_deref().map_or("-".to_string(), flow::label_of),
                                );
                                ui.end_row();
                                ui.label("Course file");
                                ui.label(&e.key);
                                ui.end_row();
                                ui.label("Start battery");
                                ui.add(
                                    egui::Slider::new(&mut setup.battery, 0.0..=100.0)
                                        .suffix(" %")
                                        .max_decimals(0),
                                );
                                ui.end_row();
                                ui.label("Realism");
                                ui.horizontal(|ui| {
                                    ui.radio_value(&mut setup.realism, RealismPref::Ideal, "Ideal");
                                    ui.radio_value(
                                        &mut setup.realism,
                                        RealismPref::Realistic,
                                        "Realistic",
                                    )
                                    .on_hover_text("the physics panel's factors apply");
                                });
                                ui.end_row();
                                ui.label("Personal best");
                                let b = bests.0.get(
                                    &e.key,
                                    e.mission.as_deref().unwrap_or(""),
                                    realism_name(setup.realism),
                                );
                                ui.label(best_text(b));
                                ui.end_row();
                            });
                        if let Some(c) = &setup.course {
                            if !c.course.meta.description.is_empty() {
                                ui.add_space(4.0);
                                ui.add(egui::Label::new(&c.course.meta.description).wrap());
                            }
                            if c.rules.is_none() && c.course.rules.is_none() {
                                ui.colored_label(
                                    pal.warn,
                                    "This course has no scoring rules: free flight only.",
                                );
                            }
                        } else {
                            ui.colored_label(pal.bad, "The course doesn't load.");
                        }
                        ui.add_space(8.0);
                        ui.horizontal(|ui| {
                            let ok = setup.course.is_some();
                            if ui
                                .add_enabled(
                                    ok,
                                    egui::Button::new(
                                        egui::RichText::new("Start match").size(16.0),
                                    ),
                                )
                                .clicked()
                            {
                                start = Some(true);
                            }
                            if ui
                                .add_enabled(ok, egui::Button::new("Fly without a match"))
                                .clicked()
                            {
                                start = Some(false);
                            }
                            if ui.button("Back").clicked() {
                                back = true;
                            }
                        });
                    } else {
                        back = true;
                    }
                    if back {
                        menu.page = menu.setup.as_ref().map_or(Page::Main, |s| s.from);
                    }
                    if let (Some(with_match), Some(setup)) = (start, menu.setup.clone())
                        && let Some(course) = setup.course.clone()
                    {
                        session.mode = Mode::of(course.course.meta.kind);
                        if let Some(mut env) = crate::ui::bridge::environment(&link) {
                            env.realism = setup.realism.realism();
                            crate::ui::bridge::set_environment(&link, env);
                        }
                        active.set(Some(course), setup.entry.key.clone());
                        if with_match {
                            session.start_match(Some(setup.battery));
                        } else {
                            session.battery_after_load = Some(setup.battery);
                        }
                        menu.page = Page::Main;
                        next.set(AppState::Flying);
                    }
                }
                Page::Main => {}
            }
        });
    Ok(())
}

/// the countdown, and the timer and live score (both views)
pub fn match_overlay(
    mut contexts: EguiContexts,
    state: Res<State<AppState>>,
    session: Res<Session>,
    active: Res<ActiveCourse>,
    view: Res<FlightView>,
) -> Result {
    if *state.get() != AppState::Flying {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let Some(v) = &session.view else {
        if *view == FlightView::Training && active.has_rules() {
            egui::Area::new(egui::Id::new("match-hint"))
                .anchor(egui::Align2::CENTER_TOP, egui::vec2(0.0, 70.0))
                .interactable(false)
                .show(ctx, |ui| {
                    panel_frame().show(ui, |ui| {
                        ui.label(grey("Enter: start a match"));
                    });
                });
        }
        return Ok(());
    };
    egui::Area::new(egui::Id::new("match"))
        .anchor(egui::Align2::CENTER_TOP, egui::vec2(0.0, 70.0))
        .interactable(false)
        .show(ctx, |ui| {
            panel_frame().show(ui, |ui| {
                ui.horizontal(|ui| {
                    let clock = if v.phase == MatchPhase::Countdown {
                        flow::clock_text(v.length_s)
                    } else {
                        flow::clock_text(v.time_left_s)
                    };
                    ui.label(white(clock).monospace().size(TIMER_SIZE));
                    ui.add_space(24.0);
                    ui.label(white(format!("Score {}", v.score.total)).size(SCORE_SIZE));
                    if v.phase == MatchPhase::Ended {
                        ui.add_space(16.0);
                        ui.label(white("FINAL").strong().size(SCORE_SIZE * 0.7));
                    }
                });
            });
        });
    let big = match v.phase {
        MatchPhase::Countdown => Some(flow::countdown_text(v.countdown_left_s)),
        MatchPhase::Running if v.elapsed_s() < GO_SHOWN_S => Some("GO".to_string()),
        _ => None,
    };
    if let Some(text) = big {
        egui::Area::new(egui::Id::new("countdown"))
            .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, -40.0))
            .interactable(false)
            .show(ctx, |ui| {
                ui.label(
                    egui::RichText::new(text)
                        .size(COUNTDOWN_SIZE)
                        .strong()
                        .color(egui::Color32::from_rgb(240, 228, 66)),
                );
            });
    }
    Ok(())
}

/// the training view's course panel: progress, events, referee buttons and
/// the visual observers' ball loading
#[allow(clippy::too_many_arguments)]
pub fn training_panel(
    mut contexts: EguiContexts,
    state: Res<State<AppState>>,
    view: Res<FlightView>,
    session: Res<Session>,
    active: Res<ActiveCourse>,
    bests: Res<Bests>,
    link: Res<SimLink>,
    settings: Res<Settings>,
    panels: Res<OpenPanels>,
) -> Result {
    if *state.get() != AppState::Flying || *view != FlightView::Training {
        return Ok(());
    }
    let Some(course) = &active.course else {
        return Ok(());
    };
    let ctx = contexts.ctx_mut()?;
    let pal = crate::ui::palette_of(&settings);
    let meta = &course.course.meta;
    let stations = active.loading_stations();
    egui::Area::new(egui::Id::new("course-panel"))
        .anchor(
            egui::Align2::RIGHT_TOP,
            // below the performance overlay when it's open (same corner)
            egui::vec2(
                -10.0,
                if panels.perf {
                    PERF_OVERLAY_CLEAR
                } else {
                    10.0
                },
            ),
        )
        .show(ctx, |ui| {
            panel_frame().show(ui, |ui| {
                ui.set_max_width(340.0);
                ui.label(white(&meta.name).strong().size(16.0));
                let mission = meta.mission.as_deref().unwrap_or("");
                let mode = match session.mode {
                    Mode::Free => "free flight",
                    Mode::Drill => "practice",
                    Mode::Competition => "competition",
                };
                ui.label(grey(if mission.is_empty() {
                    mode.to_string()
                } else {
                    format!("{}, {mode}", flow::label_of(mission))
                }));
                if session.mode != Mode::Free {
                    let realism = if session.realism.is_empty() {
                        realism_name(realism_pref_now(&link)).to_string()
                    } else {
                        session.realism.clone()
                    };
                    ui.label(grey(format!(
                        "Personal {} ({realism})",
                        best_text(bests.0.get(&active.key, mission, &realism))
                    )));
                }
                if let Some(v) = &session.view {
                    if !v.tasks.is_empty() {
                        ui.separator();
                        egui::Grid::new("tasks")
                            .num_columns(3)
                            .spacing([10.0, 2.0])
                            .show(ui, |ui| {
                                for t in &v.tasks {
                                    let (label, progress, done) = flow::task_row(t);
                                    let mark = if done { "[x]" } else { "[ ]" };
                                    let c = if done {
                                        pal.good
                                    } else {
                                        egui::Color32::LIGHT_GRAY
                                    };
                                    ui.label(egui::RichText::new(mark).monospace().color(c));
                                    ui.label(white(label));
                                    ui.label(white(progress).monospace());
                                    ui.end_row();
                                }
                            });
                    }
                    if !v.events.is_empty() {
                        ui.separator();
                        let from = v.events.len().saturating_sub(EVENTS_SHOWN);
                        for e in v.events[from..].iter().rev() {
                            ui.label(white(flow::event_line(e)).monospace().small());
                        }
                    }
                    if !v.manual.is_empty() && v.phase == MatchPhase::Running {
                        ui.separator();
                        ui.label(grey("Referee calls"));
                        ui.horizontal_wrapped(|ui| {
                            for m in &v.manual {
                                if ui.button(&m.label).clicked() {
                                    link.manual_entry(&m.id);
                                }
                            }
                        });
                    }
                }
                if !stations.is_empty() {
                    ui.separator();
                    ui.label(grey("Visual observers: load a ball"));
                    let supply = link.latest.as_ref().map(|s| s.pieces);
                    for (i, id) in stations.iter().enumerate() {
                        ui.horizontal(|ui| {
                            let key = LOAD_KEY_NAMES.get(i).copied().unwrap_or("");
                            let label = if key.is_empty() {
                                id.clone()
                            } else {
                                format!("{id} [{key}]")
                            };
                            if ui.button(label).clicked() && !link.load_ball(i as u8) {
                                info!("[match] {id}: no ball loaded");
                            }
                            if let Some(p) = supply
                                && i < usize::from(p.station_count)
                            {
                                ui.label(white(format!("{} left", p.supply[i])));
                            }
                        });
                    }
                }
                ui.add_space(4.0);
                if session.running() && ui.button("Stop match").clicked() {
                    link.match_stop();
                }
                let hint = if active.has_rules() && !session.running() {
                    "Enter: start a match   R: back to the start"
                } else {
                    "R: back to the start"
                };
                ui.label(grey(hint).small());
            });
        });
    Ok(())
}

/// the end of match summary
#[allow(clippy::too_many_arguments)]
pub fn summary(
    mut contexts: EguiContexts,
    state: Res<State<AppState>>,
    mut session: ResMut<Session>,
    active: Res<ActiveCourse>,
    link: Res<SimLink>,
    settings: Res<Settings>,
    mut next: ResMut<NextState<AppState>>,
    mut menu: ResMut<PlayMenu>,
) -> Result {
    if *state.get() != AppState::Flying {
        return Ok(());
    }
    let Some(s) = session.summary.clone() else {
        return Ok(());
    };
    if !s.open {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let pal = crate::ui::palette_of(&settings);
    let mut again = false;
    let mut close = false;
    let mut to_menu = false;
    egui::Window::new("End of match")
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, 40.0))
        .default_width(480.0)
        .show(ctx, |ui| {
            ui.set_min_width(460.0);
            ui.label(egui::RichText::new(&s.course).strong().size(18.0));
            let mut sub = Vec::new();
            if !s.mission.is_empty() {
                sub.push(flow::label_of(&s.mission));
            }
            if !s.realism.is_empty() {
                sub.push(s.realism.clone());
            }
            sub.push(format!(
                "{} of match time",
                flow::elapsed_text(s.view.elapsed_s())
            ));
            ui.label(sub.join(", "));
            ui.separator();
            egui::Grid::new("breakdown")
                .num_columns(2)
                .striped(true)
                .spacing([24.0, 3.0])
                .show(ui, |ui| {
                    for line in &s.view.score.lines {
                        ui.label(&line.label);
                        ui.label(egui::RichText::new(line.points.to_string()).monospace());
                        ui.end_row();
                    }
                    ui.label(egui::RichText::new("Total").strong());
                    ui.label(
                        egui::RichText::new(s.view.score.total.to_string())
                            .monospace()
                            .strong()
                            .size(18.0),
                    );
                    ui.end_row();
                });
            ui.add_space(4.0);
            if let Some(r) = &s.view.result {
                let value = match (r.value, r.by_time) {
                    (Some(t), true) => format!("{t:.1} s"),
                    (Some(v), false) => format!("{v:.0}"),
                    (None, _) => "not finished".to_string(),
                };
                ui.label(egui::RichText::new(format!("{}: {value}", r.label)).strong());
            }
            let end = s.view.length_s.max(s.view.elapsed_s());
            let points: egui_plot::PlotPoints =
                flow::timeline_points(&s.view.timeline, s.view.elapsed_s()).into();
            egui_plot::Plot::new("score-timeline")
                .height(140.0)
                .include_x(0.0)
                .include_x(end)
                .include_y(0.0)
                .include_y((s.view.score.total as f64).max(10.0))
                .x_axis_label("match time, s")
                .y_axis_label("score")
                .allow_drag(false)
                .allow_zoom(false)
                .allow_scroll(false)
                .show(ui, |plot| {
                    plot.line(egui_plot::Line::new("score", points).color(pal.info));
                });
            match &s.recorded {
                Some(bests::Recorded::First) => {
                    ui.colored_label(pal.good, "PERSONAL BEST: the first run on this course");
                }
                Some(bests::Recorded::NewBest(old)) => {
                    ui.colored_label(
                        pal.good,
                        format!("NEW PERSONAL BEST (was: {})", best_text(Some(old))),
                    );
                }
                Some(bests::Recorded::Short(best)) => {
                    ui.label(format!("Personal {}", best_text(Some(best))));
                }
                None if s.view.stopped => {
                    ui.label("Stopped early: not counted for personal bests");
                }
                None => {}
            }
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                if active.has_rules() && ui.button("Run again").clicked() {
                    again = true;
                }
                if ui.button("Keep flying").clicked() {
                    close = true;
                }
                if ui.button("Main menu").clicked() {
                    to_menu = true;
                }
            });
        });
    if again {
        let battery = active
            .course
            .as_ref()
            .and_then(|c| c.course.start.first().and_then(|st| st.battery));
        session.start_match(battery);
    }
    if (close || to_menu)
        && let Some(sm) = &mut session.summary
    {
        sm.open = false;
    }
    if to_menu {
        if let Err(e) = link.reset_to_start() {
            warn!("[match] {e}");
        }
        menu.page = Page::Main;
        next.set(AppState::Menu);
    }
    Ok(())
}
