//! Measures how the map moves and fits along a recording, from cached
//! OpenFreeMap tiles (docs/scenery.md § Registration):
//! `FSDVIZ_FSDLOG=drive.fsdv2 FSDVIZ_TILES=dir cargo test --release --lib registration_replay -- --ignored --nocapture`.
//! `FSDVIZ_LIVE=1` measures the live registration, which can't look ahead,
//! and how many mapped walls give way to it (buildings_fit.rs).
//! Missing tiles go to `$FSDVIZ_TILES/need.txt` (`z/x/y` per line). Save them
//! as `z-x-y.pbf` and run again. Overture buildings, which a replay
//! prefers, are read from `overture-z-x-y.pbf` if present. Prints no
//! coordinates. Set FSDVIZ_TRACE to a private CSV path for 4 Hz samples.
use super::aerial::{street_widths, RoadMask};
use super::buildings_fit::{traffic, Affine2, Driven, TileFit};
use super::buildings_mesh::Plan;
use super::lane_road::vehicle;
use crate::analysis::geo::GeoFrame;
use crate::analysis::manoeuvre::{departure_weight, manoeuvring};
use crate::analysis::pose::{poses_at, PoseSample, Sampling};
use crate::analysis::route::geographic;
use crate::analysis::velocity::velocity;
use crate::log::{parity::recording, Log, Track};
use crate::scenery::section::Section;
use crate::scenery::snap::{Clock, Observation};
use crate::scenery::street::{Street, Survey};
use crate::scenery::tile::{around, TileId};
use crate::scenery::Scenery;

const RATE: f64 = 60.;

pub(super) fn tiles(log: &Log) -> Vec<(TileId, Plan)> {
    let dir = std::path::PathBuf::from(std::env::var("FSDVIZ_TILES").unwrap());
    let ids: std::collections::BTreeSet<_> = log.route.iter().step_by(20).flat_map(|f| around(f.lat, f.lon, 320., 14, 9)).collect();
    let mut need = String::new();
    let found = ids.into_iter().filter_map(|id| {
        let Ok(bytes) = std::fs::read(dir.join(format!("{}-{}-{}.pbf", id.z, id.x, id.y))) else {
            need += &format!("{}/{}/{}\n", id.z, id.x, id.y);
            return None;
        };
        let mut plan = Plan::decode(id, &bytes)?;
        if let Ok(bytes) = std::fs::read(dir.join(format!("overture-{}-{}-{}.pbf", id.z, id.x, id.y))) {
            let streets = std::mem::take(&mut plan.streets);
            plan = Plan::new(id, &crate::scenery::mvt::overture::buildings(&bytes).unwrap());
            plan.streets = streets;
        }
        Some((id, plan))
    }).collect();
    let missing = need.lines().count();
    std::fs::write(dir.join("need.txt"), need).unwrap();
    assert_eq!(missing, 0, "fetch need.txt");
    found
}

pub(super) fn street<'a>(log: &Log, tiles: impl IntoIterator<Item = &'a (TileId, Plan)>, geo: &GeoFrame, pose: &PoseSample, time: f64, held: f64) -> Option<Street> {
    let mut survey = Survey::on(log.map_road(time), geo);
    for (id, plan) in tiles {
        survey.add(plan.streets.iter(), geo.enu_to_scene(id.center()));
    }
    if manoeuvring(log, time) > 0.5 {
        if departure_weight(log, time) <= 0.5 { return None; }
        return super::aerial::straight_exit(log, pose, time, held, || survey);
    }
    let path = RoadMask::route(log, poses_at(&log.poses, &log.route, time), pose, time);
    survey.finish(Section::at(log, time)?, street_widths(log, time)?, &path, held as f32)
}

/// Tracks reach further, but not as precisely.
const TRAFFIC: f32 = 40.;

/// Whether half a car's width or more stands in a mapped building that
/// reaches down to the street. In a narrow street the eaves overhang the
/// lane, so less proves nothing.
fn walled(tiles: &[(TileId, Plan)], geo: &GeoFrame, car: &Track) -> bool {
    let (s, c) = car.yaw.sin_cos();
    tiles.iter().any(|(id, plan)| {
        let ground = geo.enu_to_scene(id.center()).inverse();
        let mut hit = false;
        for a in [-0.4, 0., 0.4] {
            let a = a * car.length;
            // Forward and left of the recording car to the scene.
            let p = ground.transform_point3(glam::Vec3::new(-(car.y + a * s), 0., -(car.x + a * c)));
            plan.near([p.x, p.y], 0., |part| hit |= plan.parts[part as usize].min_height < 2.5 && plan.distance(part, [p.x, p.y]) == 0.);
        }
        hit
    })
}

/// Pose-plane position of a scene point.
fn ground(pose: &PoseSample, x: f64, z: f64) -> [f64; 2] {
    let (s, c) = pose.heading.sin_cos();
    [pose.east + x * s - z * c, pose.north - x * c - z * s]
}

fn quantiles(name: &str, mut v: Vec<f64>) {
    v.sort_by(f64::total_cmp);
    let at = |q: f64| v.get(((v.len() - 1) as f64 * q) as usize).copied().unwrap_or(f64::NAN);
    if v.is_empty() { return eprintln!("{name}: none"); }
    eprintln!("{name}: n={} p50={:.3} p95={:.3} max={:.3}", v.len(), at(0.5), at(0.95), at(1.));
}

#[test]
#[ignore = "needs FSDVIZ_FSDLOG and FSDVIZ_TILES"]
fn registration_replay() {
    let (_, log) = recording();
    let tiles = tiles(&log);
    let mut scenery = Scenery::offline();
    let live = std::env::var("FSDVIZ_LIVE").is_ok();
    let sampling = if live { Sampling::Replay } else { Sampling::Hindsight };
    let reach = [0., 50., 150.];
    let (mut speeds, mut jitter) = ([const { vec![] }; 3], [const { vec![] }; 3]);
    let mut wander = [0.; 3];
    let (mut lateral, mut turned, mut looks) = (vec![], vec![], 0);
    // Seen, in a building: moving traffic, then the car itself.
    let mut walls = [[0; 2]; 2];
    let mut fits = vec![TileFit::default(); tiles.len()];
    let mut driven = Driven::default();
    let mut packet = None;
    let mut last: Option<(GeoFrame, PoseSample, [[f64; 2]; 3])> = None;
    let trace = std::env::var_os("FSDVIZ_TRACE");
    let mut samples = String::new();
    for i in 0..(log.duration * RATE) as usize {
        let time = i as f64 / RATE;
        let (poses, Some(pose)) = sampling.frame(&log, time, false) else { last = None; continue };
        if !live { scenery.look_ahead(&log, time); }
        scenery.begin_replay(time, time * 1000., false);
        let route = &log.route;
        let Some(shown) = scenery.geo(route, poses, Some(&pose), time) else { last = None; continue };
        let raw = shown.corrected(0., 0., 0.);
        let looking = i % 15 == 0 || last.is_none();
        if looking {
            let held = if scenery.solved() { 0. } else { scenery.snap().right };
            let street = street(&log, &tiles, &raw, &pose, time, held);
            // Tiles arrive as the car nears them.
            let (lat, lon) = raw.car();
            for id in around(lat, lon, 320., 14, 9) {
                if let Some((_, plan)) = tiles.iter().find(|t| t.0 == id) {
                    scenery.survey(id, &plan.streets, &log, |t| Section::lanes(&log, t, street_widths(&log, t)?));
                }
            }
            scenery.settle(route, &pose, time, street.map(|s| s.estimate.leaving(departure_weight(&log, time))));
        }
        let observation = if looking { Observation::measured(None, scenery.road) } else { Observation::Between };
        scenery.step_snap(time, time * 1000., raw.presence, observation, Clock::Replay);
        let Some(geo) = scenery.geo(route, poses, Some(&pose), time) else { continue };
        let next = log.tracks.index_at(time).filter(|&i| packet != Some(i));
        let vehicles = next.map(|i| {
            let since = packet.map_or(0., |k| log.tracks.time(i) - log.tracks.time(k)).clamp(0., 0.2);
            packet = Some(i);
            (traffic(&log, &pose, log.tracks.items(i), time), log.tracks.time(i), since)
        }).filter(|_| live);
        if !live { driven.follow(&log, scenery.at_rest(route, &pose).map(|_| (scenery.solutions(), Default::default())), &geo, &pose, |p| scenery.at_rest(route, p)); }
        for (fit, (id, plan)) in fits.iter_mut().zip(&tiles) {
            let model = geo.enu_to_scene(id.center());
            let at = |e: f32, n: f32| {
                let p = model.transform_point3(glam::Vec3::new(e, n, 0.));
                ground(&pose, p.x.into(), p.z.into())
            };
            let Some(to_local) = Affine2::from_points(at(0., 0.), at(1., 0.), at(0., 1.)).inverse() else { continue };
            if live { fit.follow(plan, &to_local, poses, &pose); } else { fit.settle(plan, &driven, false); }
            if let Some((vehicles, time, since)) = &vehicles { fit.traffic(plan, &to_local, vehicles, *time, *since); }
        }
        let snap = scenery.snap();
        // The same places in this frame and the one before.
        let now = std::array::from_fn(|k| {
            let Some((old, before, _)) = &last else { return [0.; 2] };
            let (lat, lon) = geo.car();
            // The worst of four directions, all alike but for a shared shift.
            (0..4).map(|d| {
                let (s, c) = (f64::from(d) * std::f64::consts::FRAC_PI_2).sin_cos();
                let (lat, lon) = geographic((lat, lon), reach[k] * c, reach[k] * s);
                let (p, q) = (geo.to_scene(lat, lon), old.to_scene(lat, lon));
                let (p, q) = (ground(&pose, p.x.into(), p.z.into()), ground(before, q.x.into(), q.z.into()));
                [(p[0] - q[0]) * RATE, (p[1] - q[1]) * RATE]
            }).max_by(|a, b| a[0].hypot(a[1]).total_cmp(&b[0].hypot(b[1]))).unwrap()
        });
        if let Some((_, _, v)) = &last {
            for k in 0..3 {
                let speed = now[k][0].hypot(now[k][1]);
                speeds[k].push(speed);
                wander[k] += speed / RATE;
                jitter[k].push((speed - v[k][0].hypot(v[k][1])).abs() * 1000. / RATE);
            }
        }
        if i % 15 == 0 {
            let fit = street(&log, &tiles, &geo, &pose, time, 0.).map(|s| s.estimate);
            looks += 1;
            let own = crate::analysis::velocity::test_track(0, 0, 0., 0., 0.);
            let (speed, turn) = (log.speed.sample(time).copied().map(f64::from), log.motion.sample(time).map(|m| f64::from(m.yaw_rate)));
            let traffic = log.tracks.sample(time).map_or(&[][..], |i| log.tracks.items(i)).iter()
                .filter(|t| vehicle(t) && t.x.hypot(t.y) < TRAFFIC && velocity(t, speed, turn).speed.is_some_and(|v| v > 8.));
            for (row, car) in traffic.map(|t| (0, t)).chain([(1, &Track { length: 4.7, width: 1.85, ..own })]) {
                walls[row][0] += 1;
                walls[row][1] += usize::from(walled(&tiles, &geo, car));
            }
            if let Some(e) = fit {
                lateral.push(e.right.abs());
                turned.push(e.yaw.abs().to_degrees());
            }
            let e = fit.map_or([f64::NAN; 2], |e| [e.right, e.yaw.to_degrees()]);
            // Integrate at display rate. A jump and return between samples
            // would be invisible in the instantaneous speed column.
            if trace.is_some() {
                samples += &format!("{time:.2},{:.1},{:.2},{:.3},{:.2},{:.2},{:.3},{:.2},{:.2},{:.2},{:.1},{:.4}\n", pose.meters, raw.quality, raw.map_rotation().to_degrees(), snap.right, snap.forward,
                snap.yaw.to_degrees(), e[0], e[1], now[2][0].hypot(now[2][1]), log.speed.sample(time).copied().unwrap_or(0.), wander[0]);
            }
        }
        last = Some((geo, pose, now));
    }
    if let Some(path) = trace {
        std::fs::write(path, samples).unwrap();
    }
    for k in 0..3 {
        quantiles(&format!("speed at {} m, m/s", reach[k]), std::mem::take(&mut speeds[k]));
        quantiles(&format!("jitter at {} m, mm/frame", reach[k]), std::mem::take(&mut jitter[k]));
        eprintln!("travel at {} m: {:.1} m over the drive", reach[k], wander[k]);
    }
    let walls_moved: Vec<f64> = fits.iter().flat_map(TileFit::moved).collect();
    eprintln!("walls gone: {}", walls_moved.iter().filter(|m| m.is_infinite()).count());
    quantiles("walls moved, m", walls_moved.into_iter().filter(|m| m.is_finite()).collect());
    eprintln!("road matched in {}/{looks} looks", lateral.len());
    eprintln!("inside buildings: {}/{} moving vehicles, {}/{} looks at the car", walls[0][1], walls[0][0], walls[1][1], walls[1][0]);
    quantiles("lateral misfit, m", lateral);
    quantiles("turn misfit, degrees", turned);
}
