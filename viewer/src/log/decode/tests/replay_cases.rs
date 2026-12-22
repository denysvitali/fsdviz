//! A short, invented drive for the visual issues in TODO.md. Generate the
//! same packets for the native checks and browser, never read a recording.
use super::{file, read, uisv, Tab};
use crate::analysis::clearance::{presence, Arc, Contour, Footprint, Reading};
use crate::analysis::continuity::Continuity;
use crate::analysis::pose::{poses_at, replay_pose};
use crate::analysis::track_motion::display_tracks;
use crate::analysis::traffic_body::{shape, traffic_bodies, Shape};
use crate::log::{ape, Log, Track};
use crate::render::layers::clearance::{Moment, Overlay};
use std::f32::consts::{FRAC_PI_2, PI};

fn object(id: u16, kind: u8, [x, y, yaw]: [f32; 3], size: [f32; 3]) -> Tab {
    Tab::new().u16(5, id).u8(0, kind).f32s(2, &[x, y, 0., 0., 0., yaw]).f32s(3, &size)
}

fn traffic(t: f32, s: f32) -> Tab {
    let mut objects = vec![];
    if (0.5..6.).contains(&t) {
        // Cross traffic first has only a box, then a sustained bus class.
        let kind = if t < 3. { 0 } else { 9 };
        objects.push(object(1, kind, [16. - s, 15. - 4. * t, FRAC_PI_2], [2.5, 3., 11.]));
    }
    if (11.0..16.0).contains(&t) {
        // A parked truck's front is ambiguous. Neither its centre nor
        // its dimensions move when the reported direction reverses.
        let yaw = if t < 13. { 0. } else { PI };
        objects.push(object(2, 4, [68. - s, -4., yaw], [2.5, 3., 9.]));
    }
    if (16.0..17.0).contains(&t) || t >= 17.6 {
        let id = if t < 17. { 3 } else { 4 };
        objects.push(object(id, 1, [100. - s, 3.5, 0.], [1.8, 1.5, 4.5]));
    }
    if t >= 17.2 {
        // The ID was already recycled when the car reappeared.
        objects.push(object(3, 7, [93. - s, -4., 0.], [0.6, 1.7, 0.5]));
    }
    Tab::new().tables(0, objects).u32(5, 65535)
}

fn horizon() -> Vec<u8> {
    let mut ring = uisv(15, Tab::new().table(6, Tab::new().raw(1, &[0; 12])));
    ring.extend(360u32.to_le_bytes());
    for k in 0..360 {
        let (sin, cos) = (k as f32).to_radians().sin_cos();
        let point = [(145. + 700. * cos).round() as i16, (700. * sin).round() as i16];
        ring.extend([0; 4]);
        ring.extend(point.into_iter().flat_map(i16::to_le_bytes));
        ring.extend([0; 4]); // no clearance or confirmation
    }
    ring
}

fn paint(frame: u16, left: i16) -> Tab {
    let lines = [left, -180].map(|y| {
        let points = (-30..120).flat_map(|n| [n * 40, y, 0, 0]).flat_map(i16::to_le_bytes).collect();
        Tab::new().u8(0, 12).u8(2, 1).vector(4, 150, points)
    });
    Tab::new().u16(3, frame).tables(0, lines.into())
}

// Bright, coarsely sampled parking paint over the narrow solid stripes.
// The image encoder is only linked for the native build.
#[cfg(feature = "native")]
fn parking_paint() -> Tab {
    use crate::analysis::parking::SURFACE;
    use image::{codecs::jpeg::JpegEncoder, ExtendedColorType};

    let [w, h] = SURFACE;
    let mut pixels = vec![0; w * h];
    for row in pixels.chunks_exact_mut(w).take(500).skip(120) {
        row[200..209].fill(255);
        row[301..310].fill(255);
    }
    for row in pixels.chunks_exact_mut(w).take(238).skip(224) {
        row[100..310].fill(255);
    }
    let mut jpeg = vec![];
    JpegEncoder::new(&mut jpeg).encode(&pixels, w as u32, h as u32, ExtendedColorType::L8).unwrap();
    // part() puts the far left corner at (1, 2) in its local frame.
    super::part("surface_part_0000", Some(("ego", [14., 7.55, 1., 0.])), Some((false, 1, jpeg)))
}

fn street() -> Vec<u8> {
    // First straight of the public Zurich demo, approximately 95 m.
    let (lat, lon) = (47.36607_f64.to_radians(), 8.533636_f64.to_radians());
    let heading = 0.48_f32;
    let (sin, cos) = heading.sin_cos();
    let mut records = vec![];
    let empty = horizon();
    let raster = crate::analysis::terrain::tests::raster(0, None);
    for i in 0..=400 {
        let time = f64::from(i) / 20.;
        let t = time as f32;
        // Creep, accelerate for three seconds, then hold 7 m/s.
        let a = (t - 6.).clamp(0., 3.);
        let s = t + a * a + 6. * (t - 9.).max(0.);
        let (east, north) = (s * cos, s * sin);
        let mut pose = 1u32.to_le_bytes().to_vec();
        pose.extend([east, north, heading].into_iter().flat_map(f32::to_le_bytes));
        let state = Tab::new().u8(0, ape::DRIVE).f32(1, (1. + 2. * a) * 3.6).f32(2, 0.).u8(5, 1).raw(11, &pose);
        records.push((time, uisv(1, state)));
        records.push((time, uisv(2, traffic(t, s))));
        #[cfg(feature = "native")]
        if i == 36 {
            records.push((time, uisv(29, parking_paint())));
        }
        if i % 4 != 0 { continue; }
        let fix = [lat + f64::from(north) / 6371000., lon + f64::from(east) / (6371000. * lat.cos())];
        records.push((time, uisv(9, Tab::new().f64s(26, &fix).f32(27, heading))));
        records.push((time, empty.clone()));
        if (6.0..10.0).contains(&t) {
            // Two heads with different indications almost on the same bearing.
            let light = |state, x, h| Tab::new().u8(0, 3).u8(1, state).f32s(11, &[x - s, -3.5, h]);
            let lights = vec![light(1, 25., 3.), light(2, 24.8, 2.5)];
            records.push((time, uisv(3, Tab::new().tables(0, lights))));
        }
        // Only one centre stripe exists. Its estimated offset disagrees
        // for one stretch. The other side is a stable reference.
        let left = if (35.0..49.0).contains(&s) { 300 } else { 180 };
        let scan = Tab::new().u32(1, 255).u32(2, 384).u8(3, 0).vector(5, raster.len(), raster.clone());
        records.push((time, uisv(21, scan)));
        records.push((time, uisv(23, paint(i + 1, left))));
    }
    file(&records)
}

fn displayed(log: &Log, t: f64, raw: bool) -> Vec<Track> {
    let pose = replay_pose(log, poses_at(&log.poses, &log.route, t), t).unwrap();
    display_tracks(&log.tracks, &log.poses, t, Some(&pose), false, raw).into_owned()
}

fn overlay(log: &Log, t: f64, gear: u8) -> Overlay {
    let fp = Footprint::from_bounds(-3.7, 1., 1.05, 2.8);
    let contour = Contour::at(log, t);
    assert_eq!(Reading::of(&fp, contour), Reading::NoReturns);
    let arc = Arc::new(gear, 0., fp.wheelbase);
    Overlay::build(&Moment { fp, contour, arc, presence: presence(gear, log.speed.sample(t).copied()) })
}

#[test]
fn synthetic_street() {
    let bytes = street();
    let log = read(&bytes);
    assert!(log.warning.is_empty());
    assert_eq!(log.route.len(), 101);
    assert_eq!(log.raster.len(), 101);
    assert_eq!(log.points.packets.len(), 101);
    assert!(log.route.iter().all(|p| (47.366..47.367).contains(&p.lat.to_degrees())
        && (8.533..8.536).contains(&p.lon.to_degrees())));
    #[cfg(feature = "native")]
    assert_eq!([1.7, 2., 2.4].map(|t| log.parking.sample(t).is_some()), [false, true, false]);
    let heads = log.signals.items(log.signals.sample(8.).unwrap());
    assert_eq!(heads.iter().map(|h| h.state).collect::<Vec<_>>(), [1, 2]);
    assert_eq!(log.gear_at(2.), ape::DRIVE);
    assert_eq!(overlay(&log, 2., ape::REVERSE).labels, ["NO RETURNS"]);
    assert!(overlay(&log, 8., ape::DRIVE).labels.is_empty());
    assert_eq!(shape(&displayed(&log, 2., true)[0]), Shape::Block);
    assert_eq!(shape(&displayed(&log, 3.4, true)[0]), Shape::Bus);
    assert_eq!(shape(&displayed(&log, 5., false)[0]), Shape::Bus);
    let truck = [12.9, 14.].map(|t| displayed(&log, t, true)[0]);
    assert!((truck[0].yaw - truck[1].yaw).cos() < -0.99);
    let raw = displayed(&log, 17.4, true);
    assert_eq!(raw.len(), 1);
    assert_eq!(shape(&raw[0]), Shape::Pedestrian);
    assert_eq!(displayed(&log, 17.7, true).len(), 2);
}

#[test]
#[ignore = "writes a synthetic recording to FSDVIZ_STREET_OUT"]
fn export_street() {
    std::fs::write(std::env::var_os("FSDVIZ_STREET_OUT").unwrap(), street()).unwrap();
}

// Open acceptance tests. Run individually with --ignored and remove the
// corresponding ignore when fixing the issue. See TODO.md for the frames.
#[test]
#[ignore = "empty parking status obscures normal forward driving"]
fn crawl_without_parking_status() {
    let log = read(&street());
    assert!(overlay(&log, 2., log.gear_at(2.)).labels.is_empty());
}

#[test]
#[ignore = "a cold contour is presented as absent"]
fn loading_is_not_missing() {
    let mut b = crate::log::LogBuilder::file_backed();
    b.push(&file(&[(0., horizon())]));
    let log = b.finish().unwrap();
    let cold = log.clone(); // file index intact, decoded cache empty
    assert_eq!(cold.proximity_first_time(), Some(0.));
    let fp = Footprint::from_bounds(-3.7, 1., 1.05, 2.8);
    let labels = Contour::with_at(&cold, 0., |contour| {
        Overlay::build(&Moment { fp, contour, arc: Arc::new(ape::REVERSE, 0., fp.wheelbase), presence: 1. }).labels
    });
    assert!(!labels.iter().any(|s| s == "NO DATA"), "{labels:?}");
}

#[test]
#[ignore = "unknown votes outweigh positive bus observations"]
fn classified_bus_replaces_unknown() {
    let log = read(&street());
    let bus = displayed(&log, 3.8, false)[0];
    assert_eq!(shape(&bus), Shape::Bus);
}

#[test]
#[ignore = "the front flips when the vote crosses half"]
fn stationary_truck_keeps_its_front() {
    let log = read(&street());
    let before = displayed(&log, 12.9, false)[0];
    for i in 260..310 {
        let t = f64::from(i) / 20.;
        let after = displayed(&log, t, false)[0];
        assert!((before.yaw - after.yaw).cos() > 0., "reversed at {t}");
    }
}

#[test]
#[ignore = "class and size leak through a recycled ID"]
fn recycled_id_does_not_turn_a_walker_into_a_car() {
    let log = read(&street());
    assert_eq!(shape(&displayed(&log, 17.4, false)[0]), Shape::Pedestrian);
}

#[test]
#[ignore = "a bridge claims an ID already in use"]
fn bridged_car_does_not_share_the_walkers_id() {
    let log = read(&street());
    let t = 17.4;
    let pose = replay_pose(&log, poses_at(&log.poses, &log.route, t), t).unwrap();
    let mut continuity = Continuity::default();
    continuity.extend(&log);
    let mut bodies = traffic_bodies(&displayed(&log, t, false), false);
    crate::analysis::traffic_body::drop_doubles(&mut bodies);
    continuity.complete(t, &pose, &mut bodies);
    assert_eq!(bodies.len(), 2);
    assert_ne!(bodies[0].track.id, bodies[1].track.id);
}

#[test]
#[ignore = "red and green housings intersect"]
fn distinct_signal_heads_have_room() {
    use crate::analysis::{signal_map::SignalMap, signals::heads};
    let log = read(&street());
    let t = 8.;
    let pose = replay_pose(&log, poses_at(&log.poses, &log.route, t), t);
    let lights = SignalMap::default().place(&log.signals, &log.poses, t, pose.as_ref());
    let heads = heads(&lights, &[]);
    assert_eq!(heads.len(), 2);
    let [a, b] = [heads[0].position, heads[1].position];
    // Upright, parallel housings, dimensions from layers/signals.rs.
    assert!((a[0] - b[0]).abs() >= 0.49 || (a[1] - b[1]).abs() >= 1.21 || (a[2] - b[2]).abs() >= 0.27, "{a:?} {b:?}");
}

#[cfg(feature = "native")]
#[test]
#[ignore = "one displaced estimate breaks the continuous centre stripe"]
fn solid_paint_survives_a_shifted_scan() {
    use crate::render::layers::Laid;
    let log = read(&street());
    let pose = replay_pose(&log, poses_at(&log.poses, &log.route, 10.), 10.).unwrap();
    let mut laid = Laid::default();
    assert!((0..100).any(|_| laid.advance(&log, &pose, Default::default()) == Some(false)));
    let (origin, strokes, _) = laid.paint(&pose).unwrap();
    // Visible solid strokes either side of the bad estimate. In this
    // straight scene the frame's -z axis is distance along the route.
    for side in [1., -1.] {
        for half in 60..=108 {
            let s = f64::from(half) * 0.5;
            let z = origin.meters - s;
            assert!(strokes.iter().any(|line| {
                line.a[0] * side > 0. && (line.a[1] - z) * (line.b[1] - z) <= 0.
                    && line.alpha[0].max(line.alpha[1]) > 0.5
            }), "gap on side {side} at {s} m");
        }
    }
}
