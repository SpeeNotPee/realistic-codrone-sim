//! command line of the desktop app. owner: core (B1)

use bevy::prelude::*;

#[derive(Resource, Debug, Clone, Default, PartialEq)]
pub struct AppArgs {
    /// save a screenshot of the primary window here after `frames` frames, then exit
    pub screenshot: Option<String>,
    pub frames: u32,
}

impl AppArgs {
    pub fn parse(mut it: impl Iterator<Item = String>) -> Result<AppArgs, String> {
        let mut a = AppArgs {
            frames: 30,
            ..AppArgs::default()
        };
        while let Some(arg) = it.next() {
            match arg.as_str() {
                "--screenshot" => {
                    a.screenshot = Some(it.next().ok_or("--screenshot needs a path")?)
                }
                "--frames" => {
                    a.frames = it
                        .next()
                        .and_then(|v| v.parse().ok())
                        .ok_or("--frames needs a number")?
                }
                other => return Err(format!("unknown option {other}")),
            }
        }
        Ok(a)
    }
}
