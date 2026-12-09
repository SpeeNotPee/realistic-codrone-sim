//! performance overlay (fps, frame time graph, physics step time, input
//! latency), quality presets, resolution scale, vsync / frame cap, and the
//! `--benchmark` run. owner: core (B1)

use crate::args::AppArgs;
use crate::camera::{MainCamera, MiniMapCamera};
use crate::pilot_input::ScriptedPilot;
use crate::scene::SceneSun;
use crate::settings::Settings;
use crate::shared::{AppState, OpenPanels};
use crate::sim_link::{InputSource, RawSticks, SimLink, buttons};
use bevy::camera::RenderTarget;
use bevy::light::DirectionalLightShadowMap;
use bevy::prelude::*;
use bevy::render::render_resource::TextureFormat;
use bevy::window::{PresentMode, PrimaryWindow, WindowRef};
use bevy_egui::{EguiContexts, EguiPrimaryContextPass, egui};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::io::Write;
use std::time::{Duration, Instant};

pub struct PerfPlugin;

impl Plugin for PerfPlugin {
    fn build(&self, app: &mut App) {
        let args = app.world().resource::<AppArgs>().clone();
        if let Some(q) = args.quality {
            // for this run only, not saved
            app.world_mut().resource_mut::<Settings>().video.quality = q;
        }
        app.init_resource::<FrameTimes>()
            .init_resource::<RenderScale>()
            .insert_resource(FrameLimiter { next: None })
            .add_systems(Startup, spawn_scaled_view)
            .add_systems(First, record_frame_time)
            .add_systems(Update, (apply_quality, apply_present_mode))
            .add_systems(EguiPrimaryContextPass, draw_overlay)
            .add_systems(Last, limit_frame_rate);
        if let Some(out) = args.benchmark.clone() {
            app.insert_resource(Benchmark::new(out, args.seconds))
                .add_systems(Update, run_benchmark);
        }
    }
}

/// graphics preset. Low is for the school laptop's integrated graphics
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize, Hash)]
#[serde(rename_all = "lowercase")]
pub enum Quality {
    Low,
    #[default]
    Medium,
    High,
}

impl Quality {
    pub const ALL: [Quality; 3] = [Quality::Low, Quality::Medium, Quality::High];

    pub fn from_name(s: &str) -> Option<Quality> {
        Quality::ALL.into_iter().find(|q| q.name() == s)
    }

    pub fn name(self) -> &'static str {
        match self {
            Quality::Low => "low",
            Quality::Medium => "medium",
            Quality::High => "high",
        }
    }

    pub fn preset(self) -> QualityPreset {
        match self {
            // blob shadow only, no msaa: integrated graphics at 1080p
            Quality::Low => QualityPreset {
                shadows: false,
                shadow_map_size: 1024,
                msaa: Msaa::Off,
            },
            Quality::Medium => QualityPreset {
                shadows: true,
                shadow_map_size: 2048,
                msaa: Msaa::Sample4,
            },
            Quality::High => QualityPreset {
                shadows: true,
                shadow_map_size: 4096,
                msaa: Msaa::Sample4,
            },
        }
    }
}

/// what a preset switches. the drone's blob shadow is on in every preset
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QualityPreset {
    /// real shadow maps from the overhead light
    pub shadows: bool,
    pub shadow_map_size: usize,
    pub msaa: Msaa,
}

pub const RESOLUTION_SCALE_MIN: f32 = 0.5;

/// video section of the settings file
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct VideoSettings {
    pub quality: Quality,
    /// 3d render resolution relative to the window, 0.5..=1 (the ui stays sharp)
    pub resolution_scale: f32,
    /// off by default: the lowest latency present mode (spec: graphics)
    pub vsync: bool,
    /// None = uncapped
    #[serde(skip_serializing_if = "Option::is_none")]
    pub fps_cap: Option<u32>,
}

impl Default for VideoSettings {
    fn default() -> VideoSettings {
        VideoSettings {
            quality: Quality::Medium,
            resolution_scale: 1.0,
            vsync: false,
            fps_cap: None,
        }
    }
}

/// frame time statistics. "1% low" is the frame rate of the slowest 1 % of
/// frames (1000 / their mean frame time), the usual benchmark meaning
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FrameSummary {
    pub frames: usize,
    pub median_ms: f64,
    pub mean_fps: f64,
    pub one_percent_low_fps: f64,
    pub max_ms: f64,
    pub max_over_median: f64,
}

/// the q-quantile (0..1) of sorted data, linear between ranks
pub fn quantile(sorted: &[f64], q: f64) -> f64 {
    if sorted.is_empty() {
        return f64::NAN;
    }
    let pos = q.clamp(0.0, 1.0) * (sorted.len() - 1) as f64;
    let lo = pos.floor() as usize;
    let hi = pos.ceil() as usize;
    sorted[lo] + (sorted[hi] - sorted[lo]) * (pos - lo as f64)
}

pub fn summarize(frame_ms: &[f64]) -> Option<FrameSummary> {
    if frame_ms.is_empty() {
        return None;
    }
    let mut s: Vec<f64> = frame_ms.iter().copied().filter(|v| v.is_finite()).collect();
    if s.is_empty() {
        return None;
    }
    s.sort_by(f64::total_cmp);
    let median = quantile(&s, 0.5);
    let worst = (s.len() / 100).max(1);
    let worst_mean = s[s.len() - worst..].iter().sum::<f64>() / worst as f64;
    let mean = s.iter().sum::<f64>() / s.len() as f64;
    let max = s[s.len() - 1];
    Some(FrameSummary {
        frames: s.len(),
        median_ms: median,
        mean_fps: 1000.0 / mean,
        one_percent_low_fps: 1000.0 / worst_mean,
        max_ms: max,
        max_over_median: max / median,
    })
}

const HISTORY: usize = 600;

/// the last frames' durations, ms (the overlay's graph)
#[derive(Resource, Debug, Default)]
pub struct FrameTimes {
    pub ms: VecDeque<f64>,
}

fn record_frame_time(time: Res<Time<Real>>, mut times: ResMut<FrameTimes>) {
    let ms = time.delta_secs_f64() * 1000.0;
    if ms > 0.0 {
        times.ms.push_back(ms);
        while times.ms.len() > HISTORY {
            times.ms.pop_front();
        }
    }
}

/// the 3d resolution scale in effect (1 = straight to the window)
#[derive(Resource, Debug, Clone, Copy, PartialEq)]
pub struct RenderScale(pub f32);

impl Default for RenderScale {
    fn default() -> RenderScale {
        RenderScale(1.0)
    }
}

/// a fullscreen picture of the scaled 3d render, under the ui
#[derive(Component)]
struct ScaledView;

#[derive(Component)]
struct UiOverlayCamera;

fn spawn_scaled_view(mut commands: Commands) {
    // the ui camera draws egui (the primary context lives here) and, when the
    // 3d view renders at a lower resolution, that picture stretched to the window
    let cam = commands
        .spawn((
            Name::new("ui camera"),
            UiOverlayCamera,
            Camera2d,
            Camera {
                order: 10,
                clear_color: ClearColorConfig::None,
                ..default()
            },
            Msaa::Off,
            bevy_egui::PrimaryEguiContext,
        ))
        .id();
    commands.spawn((
        Name::new("scaled 3d view"),
        ScaledView,
        ImageNode::default(),
        Node {
            position_type: PositionType::Absolute,
            width: percent(100),
            height: percent(100),
            ..default()
        },
        Visibility::Hidden,
        UiTargetCamera(cam),
        GlobalZIndex(-1),
    ));
}

/// the size of the offscreen 3d target for a window and a scale
pub fn scaled_size(physical: UVec2, scale: f32) -> UVec2 {
    let s = scale.clamp(RESOLUTION_SCALE_MIN, 1.0);
    UVec2::new(
        ((physical.x as f32 * s).round() as u32).max(1),
        ((physical.y as f32 * s).round() as u32).max(1),
    )
}

type MainOnly = (With<MainCamera>, Without<UiOverlayCamera>);
type UiOnly = (With<UiOverlayCamera>, Without<MainCamera>);

#[allow(clippy::too_many_arguments)]
fn apply_quality(
    mut commands: Commands,
    settings: Res<Settings>,
    windows: Query<&Window, With<PrimaryWindow>>,
    mut suns: Query<&mut DirectionalLight, With<SceneSun>>,
    mut shadow_map: ResMut<DirectionalLightShadowMap>,
    mut cams: Query<(Entity, &mut Msaa), MainOnly>,
    mut ui_cam: Query<(&mut Camera, &mut Msaa), UiOnly>,
    minimap: Query<Entity, With<MiniMapCamera>>,
    mut view: Query<(&mut ImageNode, &mut Visibility), With<ScaledView>>,
    mut images: ResMut<Assets<Image>>,
    mut scale_res: ResMut<RenderScale>,
    mut last: Local<Option<(Quality, f32, UVec2)>>,
) {
    let Ok(window) = windows.single() else {
        return;
    };
    let size = window.physical_size();
    let v = &settings.video;
    let scale = v.resolution_scale.clamp(RESOLUTION_SCALE_MIN, 1.0);
    let key = (v.quality, scale, size);
    if *last == Some(key) {
        return;
    }
    let first = last.is_none();
    *last = Some(key);
    let p = v.quality.preset();
    for mut sun in &mut suns {
        sun.shadow_maps_enabled = p.shadows;
    }
    if shadow_map.size != p.shadow_map_size {
        shadow_map.size = p.shadow_map_size;
    }
    let scaled = scale < 0.999 && size.x > 0 && size.y > 0;
    let target = if scaled {
        let s = scaled_size(size, scale);
        let mut image = Image::new_target_texture(
            s.x,
            s.y,
            TextureFormat::Rgba8Unorm,
            Some(TextureFormat::Rgba8UnormSrgb),
        );
        image.sampler = bevy::image::ImageSampler::linear();
        let handle = images.add(image);
        if let Ok((mut node, mut vis)) = view.single_mut() {
            node.image = handle.clone();
            *vis = Visibility::Visible;
        }
        RenderTarget::Image(handle.into())
    } else {
        if let Ok((_, mut vis)) = view.single_mut() {
            *vis = Visibility::Hidden;
        }
        RenderTarget::Window(WindowRef::Primary)
    };
    for (e, mut msaa) in &mut cams {
        if *msaa != p.msaa {
            *msaa = p.msaa;
        }
        commands.entity(e).insert(target.clone());
    }
    for e in &minimap {
        commands.entity(e).insert(target.clone());
    }
    // the ui camera must share the 3d camera's msaa when both draw to the
    // window, or it gets its own uncleared texture and egui smears over frames.
    // drawing alone (scaled), it clears the window itself
    for (mut cam, mut msaa) in &mut ui_cam {
        let want = if scaled { Msaa::Off } else { p.msaa };
        if *msaa != want {
            *msaa = want;
        }
        cam.clear_color = if scaled {
            ClearColorConfig::Default
        } else {
            ClearColorConfig::None
        };
    }
    scale_res.0 = if scaled { scale } else { 1.0 };
    if !first {
        info!(
            "[video] quality {}, resolution scale {:.2}",
            v.quality.name(),
            scale_res.0
        );
    }
}

fn apply_present_mode(
    settings: Res<Settings>,
    mut windows: Query<&mut Window, With<PrimaryWindow>>,
) {
    let want = if settings.video.vsync {
        PresentMode::AutoVsync
    } else {
        PresentMode::AutoNoVsync
    };
    for mut w in &mut windows {
        if w.present_mode != want {
            w.present_mode = want;
        }
    }
}

#[derive(Resource)]
struct FrameLimiter {
    next: Option<Instant>,
}

/// optional frame cap: sleep out the rest of the frame at the end of the
/// update. the physics thread is unaffected
fn limit_frame_rate(settings: Res<Settings>, mut limiter: ResMut<FrameLimiter>) {
    let Some(cap) = settings.video.fps_cap.filter(|c| *c > 0) else {
        limiter.next = None;
        return;
    };
    let period = Duration::from_secs_f64(1.0 / f64::from(cap));
    let now = Instant::now();
    let next = limiter.next.unwrap_or(now + period);
    if next > now {
        std::thread::sleep(next - now);
    }
    // don't try to catch up after a long frame
    let base = next.max(now);
    limiter.next = Some(base + period);
}

/// how old the active device's latest sample was when this frame read it.
/// None for the keyboard (read in the same frame)
fn input_age(link: &SimLink) -> Option<Duration> {
    let active = link.active_pilot()?;
    if active == InputSource::Keyboard {
        return None;
    }
    link.devices()
        .into_iter()
        .find(|d| d.source == active)
        .and_then(|d| d.last)
        .map(|l| l.at.elapsed())
}

fn draw_overlay(
    mut contexts: EguiContexts,
    panels: Res<OpenPanels>,
    times: Res<FrameTimes>,
    link: Res<SimLink>,
    settings: Res<Settings>,
    scale: Res<RenderScale>,
) -> Result {
    if !panels.perf {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let v: Vec<f64> = times.ms.iter().copied().collect();
    let sum = summarize(&v);
    egui::Window::new("Performance")
        .anchor(egui::Align2::RIGHT_TOP, egui::vec2(-10.0, 10.0))
        .resizable(false)
        .default_width(300.0)
        .show(ctx, |ui| {
            if let Some(s) = sum {
                ui.label(format!(
                    "FPS {:.0}  (1% low {:.0})",
                    s.mean_fps, s.one_percent_low_fps
                ));
                ui.label(format!(
                    "frame median {:.2} ms, max {:.2} ms ({:.1}x median)",
                    s.median_ms, s.max_ms, s.max_over_median
                ));
            }
            ui.label(match link.physics_step_time() {
                Some(d) => format!(
                    "physics step {:.1} µs (budget 200 µs)",
                    d.as_secs_f64() * 1e6
                ),
                None => "physics step: n/a".into(),
            });
            ui.label(match input_age(&link) {
                Some(d) => format!(
                    "input sample age at frame {:.1} ms",
                    d.as_secs_f64() * 1000.0
                ),
                None => "input: keyboard (read every frame)".into(),
            });
            if let Some(p) = link.pilot_status() {
                ui.label(format!(
                    "pilot inputs {:.0}/s, input to radio {}",
                    p.inputs_per_s,
                    p.input_to_radio_ms
                        .map_or("--".to_string(), |ms| format!("{ms:.2} ms"))
                ));
            }
            ui.label(format!(
                "quality {}, 3d scale {:.2}, vsync {}, cap {}",
                settings.video.quality.name(),
                scale.0,
                if settings.video.vsync { "on" } else { "off" },
                settings
                    .video
                    .fps_cap
                    .map_or("none".to_string(), |c| c.to_string())
            ));
            let points: egui_plot::PlotPoints = v
                .iter()
                .enumerate()
                .map(|(i, ms)| [i as f64, *ms])
                .collect();
            egui_plot::Plot::new("frame-times")
                .height(110.0)
                .include_y(0.0)
                .include_y(20.0)
                .allow_drag(false)
                .allow_zoom(false)
                .allow_scroll(false)
                .show_axes([false, true])
                .show(ui, |plot| {
                    plot.line(egui_plot::Line::new("frame ms", points));
                });
        });
    Ok(())
}

/// the benchmark flight on the pilot path: what the scripted pilot holds at
/// `t` seconds into a run of `total` seconds. takeoff and landing are the
/// controller's L1 hold; in between a stick circuit (forward, right, back,
/// left, then a yaw), repeated. the hold is a little longer than the
/// controller's 3 s so the gesture surely completes
pub fn benchmark_input(t: f64, total: f64) -> (RawSticks, u16) {
    const IDLE: f64 = 1.0;
    const HOLD: f64 = 3.5;
    const CLIMB: f64 = 3.5;
    const LEG: f64 = 1.5;
    const STICK: i8 = 40;
    let land_at = (total - HOLD - 3.0).max(IDLE + HOLD + CLIMB);
    let neutral = RawSticks::default();
    if t < IDLE {
        return (neutral, 0);
    }
    if t < IDLE + HOLD {
        return (neutral, buttons::L1);
    }
    if t < IDLE + HOLD + CLIMB {
        return (neutral, 0);
    }
    if t >= land_at {
        let held = t < land_at + HOLD;
        return (neutral, if held { buttons::L1 } else { 0 });
    }
    let leg = ((t - IDLE - HOLD - CLIMB) / LEG) as usize % 5;
    let s = match leg {
        0 => RawSticks {
            right_y: STICK,
            ..neutral
        },
        1 => RawSticks {
            right_x: STICK,
            ..neutral
        },
        2 => RawSticks {
            right_y: -STICK,
            ..neutral
        },
        3 => RawSticks {
            right_x: -STICK,
            ..neutral
        },
        _ => RawSticks {
            left_x: STICK,
            ..neutral
        },
    };
    (s, 0)
}

/// the first frames compile shaders and fill caches; they're logged but not
/// in the summary
const BENCH_WARMUP_S: f64 = 2.0;

#[derive(Debug, Clone)]
struct BenchRow {
    frame: u64,
    t_s: f64,
    frame_ms: f64,
    physics_us: Option<f64>,
    state: String,
    height_m: f64,
}

#[derive(Resource)]
struct Benchmark {
    out: String,
    seconds: f64,
    start: Option<Instant>,
    rows: Vec<BenchRow>,
    done: bool,
}

impl Benchmark {
    fn new(out: String, seconds: f64) -> Benchmark {
        Benchmark {
            out,
            seconds,
            start: None,
            rows: Vec::new(),
            done: false,
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn run_benchmark(
    mut bench: ResMut<Benchmark>,
    time: Res<Time<Real>>,
    link: Res<SimLink>,
    settings: Res<Settings>,
    state: Res<State<AppState>>,
    mut scripted: ResMut<ScriptedPilot>,
    mut exit: MessageWriter<AppExit>,
    window: Option<Single<&Window, With<bevy::window::PrimaryWindow>>>,
    adapter: Option<Res<bevy::render::renderer::RenderAdapterInfo>>,
) {
    if bench.done || *state.get() != AppState::Flying {
        return;
    }
    let now = Instant::now();
    let start = *bench.start.get_or_insert(now);
    let t = now.duration_since(start).as_secs_f64();
    scripted.0 = Some(benchmark_input(t, bench.seconds));
    let frame = bench.rows.len() as u64;
    let (state_name, height) = link.latest.as_ref().map_or(("none".to_string(), 0.0), |s| {
        (format!("{:?}", s.flight_state), s.height)
    });
    bench.rows.push(BenchRow {
        frame,
        t_s: t,
        frame_ms: time.delta_secs_f64() * 1000.0,
        physics_us: link.physics_step_time().map(|d| d.as_secs_f64() * 1e6),
        state: state_name,
        height_m: height,
    });
    if t < bench.seconds {
        return;
    }
    bench.done = true;
    scripted.0 = None;
    let mut report = bench_report(&bench.rows, &settings, &link);
    // what machine and window the numbers belong to
    if let Some(w) = window {
        report.push((
            "window_px".to_string(),
            format!(
                "{}x{}",
                w.resolution.physical_width(),
                w.resolution.physical_height()
            ),
        ));
    }
    if let Some(a) = adapter {
        report.push(("gpu".to_string(), format!("{} ({:?})", a.name, a.backend)));
    }
    match write_bench(&bench.out, &bench.rows, &report) {
        Ok(()) => println!("benchmark written to {}", bench.out),
        Err(e) => eprintln!("benchmark: couldn't write {}: {e}", bench.out),
    }
    for (k, v) in &report {
        println!("{k}: {v}");
    }
    exit.write(AppExit::Success);
}

fn bench_report(rows: &[BenchRow], settings: &Settings, link: &SimLink) -> Vec<(String, String)> {
    let measured: Vec<f64> = rows
        .iter()
        .filter(|r| r.t_s >= BENCH_WARMUP_S)
        .map(|r| r.frame_ms)
        .collect();
    let mut out = vec![
        (
            "quality".to_string(),
            settings.video.quality.name().to_string(),
        ),
        (
            "resolution_scale".to_string(),
            format!("{:.2}", settings.video.resolution_scale),
        ),
        ("frames_total".to_string(), rows.len().to_string()),
        ("warmup_s".to_string(), format!("{BENCH_WARMUP_S}")),
    ];
    if let Some(s) = summarize(&measured) {
        out.extend([
            ("frames_measured".to_string(), s.frames.to_string()),
            ("median_frame_ms".to_string(), format!("{:.3}", s.median_ms)),
            ("mean_fps".to_string(), format!("{:.1}", s.mean_fps)),
            (
                "one_percent_low_fps".to_string(),
                format!("{:.1}", s.one_percent_low_fps),
            ),
            ("max_frame_ms".to_string(), format!("{:.3}", s.max_ms)),
            (
                "max_over_median".to_string(),
                format!("{:.2}", s.max_over_median),
            ),
        ]);
    }
    let phys: Vec<f64> = rows.iter().filter_map(|r| r.physics_us).collect();
    out.push((
        "physics_step_us_mean".to_string(),
        if phys.is_empty() {
            "n/a".to_string()
        } else {
            format!("{:.2}", phys.iter().sum::<f64>() / phys.len() as f64)
        },
    ));
    let flew = rows
        .iter()
        .any(|r| r.state == "Flight" || r.state == "TakeOff");
    out.push(("drone_flew".to_string(), flew.to_string()));
    out.push((
        "max_height_m".to_string(),
        format!("{:.2}", rows.iter().map(|r| r.height_m).fold(0.0, f64::max)),
    ));
    out.push(("profile".to_string(), link.profile_source.clone()));
    out
}

fn write_bench(path: &str, rows: &[BenchRow], report: &[(String, String)]) -> std::io::Result<()> {
    if let Some(dir) = std::path::Path::new(path).parent()
        && !dir.as_os_str().is_empty()
    {
        std::fs::create_dir_all(dir)?;
    }
    let mut f = std::io::BufWriter::new(std::fs::File::create(path)?);
    writeln!(
        f,
        "frame,t_s,frame_ms,physics_step_us,flight_state,height_m,warmup"
    )?;
    for r in rows {
        writeln!(
            f,
            "{},{:.4},{:.3},{},{},{:.3},{}",
            r.frame,
            r.t_s,
            r.frame_ms,
            r.physics_us.map_or(String::new(), |v| format!("{v:.2}")),
            r.state,
            r.height_m,
            u8::from(r.t_s < BENCH_WARMUP_S)
        )?;
    }
    writeln!(f, "# summary")?;
    for (k, v) in report {
        writeln!(f, "# {k},{v}")?;
    }
    f.flush()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quantiles_interpolate_between_ranks() {
        let s = [1.0, 2.0, 3.0, 4.0];
        assert_eq!(quantile(&s, 0.0), 1.0);
        assert_eq!(quantile(&s, 1.0), 4.0);
        assert_eq!(quantile(&s, 0.5), 2.5);
        assert!(quantile(&[], 0.5).is_nan());
    }

    #[test]
    fn summary_of_known_frame_times() {
        // 99 frames at 10 ms and one at 40 ms
        let mut v = vec![10.0; 99];
        v.push(40.0);
        let s = summarize(&v).unwrap();
        assert_eq!(s.frames, 100);
        assert_eq!(s.median_ms, 10.0);
        assert_eq!(s.max_ms, 40.0);
        assert_eq!(s.max_over_median, 4.0);
        // the slowest 1 % is the one 40 ms frame
        assert!((s.one_percent_low_fps - 25.0).abs() < 1e-9);
        assert!((s.mean_fps - 1000.0 / 10.3).abs() < 1e-9);
        assert!(summarize(&[]).is_none());
    }

    #[test]
    fn one_percent_low_uses_the_slowest_frames() {
        // 1000 frames: 990 at 5 ms, 10 at 20 ms -> slowest 1 % is all 20 ms
        let mut v = vec![5.0; 990];
        v.extend([20.0; 10]);
        let s = summarize(&v).unwrap();
        assert!((s.one_percent_low_fps - 50.0).abs() < 1e-9);
    }

    #[test]
    fn presets_get_heavier_and_low_has_no_shadow_maps() {
        assert!(!Quality::Low.preset().shadows);
        assert!(Quality::Medium.preset().shadows && Quality::High.preset().shadows);
        assert!(Quality::High.preset().shadow_map_size >= Quality::Medium.preset().shadow_map_size);
        for q in Quality::ALL {
            assert_eq!(Quality::from_name(q.name()), Some(q));
        }
    }

    #[test]
    fn scaled_size_is_clamped() {
        assert_eq!(
            scaled_size(UVec2::new(1920, 1080), 0.5),
            UVec2::new(960, 540)
        );
        assert_eq!(
            scaled_size(UVec2::new(1920, 1080), 0.1),
            UVec2::new(960, 540)
        );
        assert_eq!(
            scaled_size(UVec2::new(1920, 1080), 2.0),
            UVec2::new(1920, 1080)
        );
    }

    #[test]
    fn the_benchmark_takes_off_flies_a_circuit_and_lands() {
        let total = 40.0;
        assert_eq!(benchmark_input(0.5, total).1, 0, "idle first");
        assert_eq!(benchmark_input(2.0, total).1, buttons::L1, "takeoff hold");
        assert_eq!(benchmark_input(6.0, total), (RawSticks::default(), 0));
        let mut moved = 0;
        for i in 0..100 {
            let t = 8.0 + i as f64 * 0.2;
            if t < total - 7.0 && !benchmark_input(t, total).0.is_centred() {
                moved += 1;
            }
        }
        assert!(moved > 50, "the circuit uses the sticks");
        assert_eq!(
            benchmark_input(total - 5.0, total).1,
            buttons::L1,
            "landing hold"
        );
        assert_eq!(benchmark_input(total - 0.5, total).1, 0);
    }
}
