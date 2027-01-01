//! Fixed poses for the browser preview. Never mix a sample with live records.
use crate::log::{ape, model::Charger, Log, LogBuilder, Motion, Track};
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
        if gear == ape::REVERSE {
            parking_space(&mut log, time);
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

// Replace the forward drive's plan and traffic for this sample only.
// Cast the same 360 rays as a type 15 contour between two parked cars
// and a rear boundary. The viewer measures gaps against the loaded model.
fn parking_space(log: &mut Log, time: f64) {
    let sides = [1.56_f32, -1.94];
    log.forecasts = Default::default();
    log.motion = Default::default();
    log.motion.push(time, Motion { steering: 96., ..Motion::default() });
    log.tracks = Default::default();
    for (i, y) in sides.into_iter().enumerate() {
        log.tracks.stage(Track {
            x: 0.35, y: y + 0.95 * y.signum(), yaw: 0., width: 1.9, height: 1.45, length: 4.7,
            vx: 0., vy: 0., yaw_rate: 0., id: i as u16 + 1, alert: Default::default(), kind: 1, indicator: None,
        }).unwrap();
    }
    log.tracks.commit(time, ());
    let mut ring = [0; 720];
    for (k, pair) in ring.chunks_exact_mut(2).enumerate() {
        let (left, front) = (k as f32).to_radians().sin_cos();
        let mut range = 7_f32;
        if left.abs() > 1e-4 {
            let side = sides[usize::from(left < 0.)] / left;
            if (-2.0..=2.7).contains(&(1.45 + side * front)) { range = side; }
        }
        if front < 0. { range = range.min((-1.9 - 1.45) / front); }
        pair[0] = (145. + 100. * range * front).round() as i16;
        pair[1] = (100. * range * left).round() as i16;
    }
    log.proximity = Default::default();
    log.proximity_cm = Default::default();
    log.proximity.push(time, ring);
}

#[test]
fn reverse_sample_reports_two_sides_and_an_intersecting_rear_boundary() {
    use crate::analysis::clearance::{Arc, Contour, Footprint};
    let p = Preview::new("reverse").unwrap();
    let log = p.drive.log();
    let fp = Footprint::from_bounds(-3.73, 0.97, 1.05, 2.875);
    let contour = Contour::at(&log, p.time).unwrap();
    assert!(Contour::at(&log, p.time - 0.01).is_none());
    assert!(Contour::at(&log, p.time + 0.6).is_none());
    let arc = Arc::new(ape::REVERSE, log.motion.sample(p.time).unwrap().steering, fp.wheelbase).unwrap();
    assert!((0.75..1.1).contains(&arc.impact(&fp, contour).unwrap()));
    for x in [-1.56, 1.94] {
        assert!(contour.segments().any(|(_, [a, _], _)| (a[0] - x).abs() < 0.01));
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
