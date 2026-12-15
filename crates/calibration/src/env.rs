//! the session's venue as a sim-core Environment: the floor preset
//! (profiles/floors.toml key), the room light, the air (elevation,
//! temperature, humidity) and the realism mode. replays and sim-made
//! sessions both build their environment here, so they fly in the same air.
//!
//! owner: fitting engine (M6 agent F).
//!
//! - floor: a floors.toml key turns the Floor group on with that preset; an
//!   empty floor (or "reference") leaves it off, which means the reference
//!   floor the profile's measured drift belongs to
//! - light: Venue.lux if measured, else the lighting name ("bright", "dim"
//!   from engine.toml; "normal" or empty = the profile's reference light,
//!   the Lighting group off)
//! - air: elevation sets the pressure (standard atmosphere), temperature the
//!   room air, humidity the vapour; the battery is taken to sit at room
//!   temperature before the flight (assumed). missing values stay standard
//! - drafts, radio conditions, battery health and the drone condition stay
//!   off: a session doesn't record them

use crate::session::Venue;
use crate::settings::settings;
use sim_core::environment::{Floor, FloorSurface, Lighting};
use sim_core::sensors::floors::surface_key;
use sim_core::{Environment, Realism};

const PERCENT: f64 = 100.0;

/// every floor preset, by its floors.toml key
pub const FLOORS: [FloorSurface; 5] = [
    FloorSurface::GymHardwood,
    FloorSurface::CompetitionMat,
    FloorSurface::DarkCarpet,
    FloorSurface::GlossyTile,
    FloorSurface::PlainConcrete,
];

/// the floor preset of a floors.toml key; Ok(None) = the reference floor
pub fn floor(key: &str) -> Result<Option<FloorSurface>, String> {
    let key = key.trim();
    if key.is_empty() || key == "reference" {
        return Ok(None);
    }
    FLOORS
        .into_iter()
        .find(|f| surface_key(*f) == key)
        .map(Some)
        .ok_or_else(|| {
            let known: Vec<&str> = FLOORS.iter().map(|f| surface_key(*f)).collect();
            format!(
                "unknown floor '{key}' (profiles/floors.toml has {})",
                known.join(", ")
            )
        })
}

/// lux on the floor; None = the profile's reference light
pub fn lux(venue: &Venue) -> Result<Option<f64>, String> {
    if let Some(l) = venue.lux.filter(|l| l.is_finite() && *l >= 0.0) {
        return Ok(Some(l));
    }
    let s = settings();
    match venue.lighting.trim() {
        "" | "normal" => Ok(None),
        "bright" => Ok(Some(s.get("venue.bright_lux"))),
        "dim" => Ok(Some(s.get("venue.dim_lux"))),
        other => Err(format!(
            "unknown lighting '{other}' (bright, normal or dim, or a lux reading)"
        )),
    }
}

/// the environment a session was flown in. Err names what can't be
/// mapped (an unknown floor or lighting name)
pub fn environment(venue: &Venue, realism: Realism) -> Result<Environment, String> {
    let mut env = Environment::standard();
    env.realism = realism;
    if let Some(e) = venue.elevation_m.filter(|e| e.is_finite()) {
        env = env.at_elevation(e);
    }
    if let Some(t) = venue.temperature_c.filter(|t| t.is_finite()) {
        env.air_temperature_c = t;
        env.battery_temperature_c = Some(t);
    }
    if let Some(h) = venue.humidity_pct.filter(|h| h.is_finite()) {
        env.relative_humidity = (h / PERCENT).clamp(0.0, 1.0);
    }
    if let Some(surface) = floor(&venue.floor)? {
        env.floor = Floor {
            enabled: true,
            surface,
        };
    }
    if let Some(l) = lux(venue)? {
        env.lighting = Lighting {
            enabled: true,
            illuminance_lux: l,
            ..Lighting::default()
        };
    }
    Ok(env)
}
