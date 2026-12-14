//! state and resources more than one plugin reads. keep this small: anything
//! only one plugin needs lives in that plugin's module

use bevy::prelude::*;

pub struct SharedPlugin;

impl Plugin for SharedPlugin {
    fn build(&self, app: &mut App) {
        app.init_state::<AppState>()
            .init_resource::<FlightView>()
            .init_resource::<OpenPanels>()
            .init_resource::<Banners>();
    }
}

/// main menu, flying or the course editor. the sim keeps running in the menu
/// (scripts may be connected)
#[derive(States, Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum AppState {
    #[default]
    Menu,
    Flying,
    /// M5 course editor (owner U1's menu enters it, U2 owns it). groundwork:
    /// U1 drops this allow once the menu sets it
    #[allow(dead_code)]
    Editor,
}

/// spec ui: match view shows only timer and score, training view shows everything
#[derive(Resource, Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FlightView {
    Match,
    #[default]
    Training,
}

/// which side panels are open
#[derive(Resource, Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct OpenPanels {
    pub physics: bool,
    pub controller: bool,
    pub scripts: bool,
    pub perf: bool,
}

/// warnings shown on top of everything until their condition clears, e.g. a
/// real drone answering the controller or the controller unplugged mid flight.
/// whoever detects the condition sets or clears its entry every frame
#[derive(Resource, Debug, Clone, Default)]
pub struct Banners {
    pub active: Vec<Banner>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Banner {
    /// stable key so the same condition isn't listed twice
    pub key: &'static str,
    pub text: String,
    pub severity: Severity,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Severity {
    Info,
    Warning,
    Danger,
}

impl Banners {
    pub fn set(&mut self, key: &'static str, severity: Severity, text: impl Into<String>) {
        let text = text.into();
        match self.active.iter_mut().find(|b| b.key == key) {
            Some(b) => {
                b.text = text;
                b.severity = severity;
            }
            None => self.active.push(Banner {
                key,
                text,
                severity,
            }),
        }
    }

    pub fn clear(&mut self, key: &'static str) {
        self.active.retain(|b| b.key != key);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_banner_key_is_listed_once_and_clears() {
        let mut b = Banners::default();
        b.set("drone", Severity::Danger, "a real drone answered");
        b.set("drone", Severity::Danger, "a real drone answered (2)");
        assert_eq!(b.active.len(), 1);
        assert_eq!(b.active[0].text, "a real drone answered (2)");
        b.clear("drone");
        assert!(b.active.is_empty());
    }
}
