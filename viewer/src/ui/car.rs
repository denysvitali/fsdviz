//! Replay's camera choice and car mode (docs/replay.md § Car mode).
//! Car mode shows a recording as the car's AP pane would have: the live
//! look and camera (Park's studio Orbit, Reverse's park view, else
//! Follow) over seekable time.
//! The replay presets are opt-in extras with the replay look.
use super::openings;
use crate::log::{ape, model::Log};
use crate::render::camera::View;

/// `Scene.state` bit for Park (the AP pane's layout, `Rig::articulate`
/// ignores it).
pub const PARK: u16 = 1 << 7;

/// The replay camera picker's entries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Camera {
    /// The car's AP pane: live look, camera from the recorded gear.
    Car,
    /// A replay preset with the replay look.
    Preset(View),
}

impl Camera {
    pub fn name(self) -> &'static str {
        match self {
            Camera::Car => "Car",
            Camera::Preset(v) => v.name(),
        }
    }
}

/// Picker order; replay starts in [`Camera::Car`].
pub const CAMERAS: [Camera; 10] = [
    Camera::Car,
    Camera::Preset(View::Director),
    Camera::Preset(View::Follow),
    Camera::Preset(View::Chase),
    Camera::Preset(View::Driver),
    Camera::Preset(View::Wide),
    Camera::Preset(View::Overhead),
    Camera::Preset(View::Orbit),
    Camera::Preset(View::Detail),
    Camera::Preset(View::Roadside),
];

/// `Scene.state` at `t`: Park from the recorded gear, the openings the
/// user chose, else the recorded ones.
pub fn state(log: &Log, t: f64, chosen: Option<u16>) -> u16 {
    let recorded = log.openings.sample(t).copied().unwrap_or(0);
    let park = if log.gear_at(t) == ape::PARK { PARK } else { 0 };
    openings::effective(chosen, recorded) | park
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn car_leads_the_picker_and_every_preset_follows_once() {
        assert_eq!(CAMERAS[0], Camera::Car);
        let presets: Vec<View> = CAMERAS.iter().filter_map(|c| match c {
            Camera::Preset(v) => Some(*v),
            Camera::Car => None,
        }).collect();
        assert_eq!(presets.len(), View::ALL.len());
        assert!(View::ALL.iter().all(|v| presets.contains(v)));
        assert!(CAMERAS.iter().all(|c| View::parse(c.name()).is_none() == (*c == Camera::Car)));
    }

    #[test]
    fn state_follows_gear_and_openings_at_any_seek() {
        let mut log = Log::default();
        log.gears.change(0., ape::PARK);
        log.gears.change(10., ape::DRIVE);
        log.gears.change(20., ape::PARK);
        // The recorder refreshes openings every second.
        for t in 0..30 {
            let mask = match t {
                0..5 => 1 << 4,
                22.. => 0x8020,
                _ => 0,
            };
            log.openings.push(f64::from(t), mask);
        }
        // Seeking backwards and forwards gives the same answers.
        for t in [25.5, 2.5, 12.5, 6.5, 25.5] {
            let expected = match t {
                t if t < 5. => PARK | 1 << 4,
                t if t < 10. => PARK,
                t if t < 20. => 0,
                _ => PARK | 0x8020,
            };
            assert_eq!(state(&log, t, None), expected, "at {t}");
        }
        // The user's choice replaces the recorded openings, never the gear.
        assert_eq!(state(&log, 2., Some(1)), PARK | 1);
        assert_eq!(state(&log, 12., Some(PARK | 2)), 2);
        // A stale or missing report and no gear (older recordings): closed, not Park.
        assert_eq!(state(&log, 40., None), PARK);
        assert_eq!(state(&Log::default(), 3., None), 0);
    }
}

