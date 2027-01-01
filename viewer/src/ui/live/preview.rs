//! Fixed poses for the browser preview. Never mix a sample with live records.
use crate::log::{ape, model::Charger, LogBuilder};
use crate::ui::{car::PARK, model::Drive};

pub(crate) struct Preview {
    pub drive: Drive,
    pub time: f64,
    pub state: u16,
    pub explore: bool,
}

impl Preview {
    pub fn new(name: &str) -> Result<Self, String> {
        // The demo waits until 1.5 s before moving. Allow Reverse's
        // camera lift to finish before showing that pose.
        let (gear, charger) = match name {
            "drive" => (ape::DRIVE, None),
            "reverse" => (ape::REVERSE, None),
            "park" | "sunset" | "garage" | "map" | "open" => (ape::PARK, None),
            "wall" => (ape::PARK, Some(Charger::Wall)),
            "supercharger" => (ape::PARK, Some(Charger::SuperchargerRow { left: 1, right: 3 })),
            _ => return Err("Unknown preview state".into()),
        };
        let mut builder = LogBuilder::new();
        builder.push(include_bytes!(concat!(env!("OUT_DIR"), "/preview.fsdv2")));
        let mut log = builder.finish()?;
        let time = if gear == ape::DRIVE { 9. } else { 1.4 };
        log.gears = Default::default();
        log.gears.push(0., gear);
        log.charger = Default::default();
        if let Some(kind) = charger {
            log.charger.push(time, kind);
        }
        if name == "sunset" {
            log.start_ms = 1_781_551_200_000; // 2026-06-15 19:20 UTC
        }
        if name == "garage" {
            log.edges = Default::default();
            for i in 0..240 {
                let (x, y) = (i as f32 * std::f32::consts::TAU / 240.).sin_cos();
                if x < -0.76 { continue; } // opening behind the car
                log.edges.stage(crate::log::ObsPoint { x: 1.4 + 4. * x, y: 3. * y, z: 3., color: 0 }).unwrap();
            }
            log.edges.commit(time, ());
        }
        let state = if gear != ape::PARK { 0 } else if name == "open" { PARK | 0x3f } else { PARK };
        Ok(Self { drive: Drive::from_log(log), time, state, explore: name == "map" })
    }
}

#[test]
fn previews_use_complete_synthetic_frames_and_only_park_opens_the_car() {
    for name in ["drive", "reverse", "park", "garage", "sunset", "open", "map", "wall", "supercharger"] {
        let p = Preview::new(name).unwrap();
        let log = p.drive.log();
        assert!(log.warning.is_empty() && log.duration >= p.time);
        assert!(log.route.iter().any(|fix| fix.time <= p.time));
        assert_eq!(p.state & PARK != 0, log.gear_at(p.time) == ape::PARK);
        assert_eq!(p.state & 63 != 0, name == "open");
        assert_eq!(p.explore, name == "map");
        assert_eq!(log.charger.sample(p.time).is_some(), matches!(name, "wall" | "supercharger"));
        assert_eq!(crate::analysis::clearance::park_view(&log, p.time).lift > 0.99, name == "reverse");
    }
    assert!(Preview::new("unknown").is_err());
}
