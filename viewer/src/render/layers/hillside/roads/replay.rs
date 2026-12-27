//! Measures the ground heights along a recording as the car would find them,
//! live, from cached tiles (docs/scenery.md § Hillsides):
//! `FSDVIZ_FSDLOG=drive.fsdv2 FSDVIZ_TILES=dir cargo test --release --features native --lib hills_replay -- --ignored --nocapture`.
//! Missing tiles go to `$FSDVIZ_TILES/need.txt`: `z/x/y` of OpenFreeMap, to
//! save as `z-x-y.pbf`, and of zoom 15 Mapterhorn, as `z-x-y.webp`. Run again
//! until there are none. Prints the worst seconds, no places.
use super::super::*;
use super::*;
use crate::analysis::pose::Sampling;
use crate::analysis::velocity::velocity;
use crate::render::layers::bridges::{Look, Overpasses};
use crate::render::layers::buildings_mesh::Plan;
use crate::render::layers::lane_road::vehicle;
use crate::render::layers::registration_replay::{street, tiles};
use crate::scenery::elevation::{grid, under, Heights};
use crate::scenery::snap::{Clock, Observation};
use crate::scenery::Scenery;

/// Around the car, metres.
const NEAR: f32 = 150.;

fn print(name: &str, mut found: Vec<(f32, f64)>) {
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    let at = |q: f32| found.get(((found.len().max(1) - 1) as f32 * q) as usize).map_or(f32::NAN, |v| v.0);
    println!("{name}: n={} p50={:.2} p90={:.2} p99={:.2} max={:.2}", found.len(), at(0.5), at(0.9), at(0.99), at(1.));
    let mut worst: Vec<_> = found.iter().rev().map(|v| format!("{:.0} s", v.1)).collect();
    worst.dedup();
    println!("  worst at {}", worst[..worst.len().min(6)].join(", "));
}

#[test]
#[ignore = "needs FSDVIZ_FSDLOG and FSDVIZ_TILES"]
fn hills_replay() {
    let (_, log) = crate::log::parity::recording();
    let dir = std::path::PathBuf::from(std::env::var("FSDVIZ_TILES").unwrap());
    let tiles = tiles(&log);
    let mut scenery = Scenery::offline();
    let (mut over, mut map) = (Overpasses::default(), StreetMap::default());
    let mut heights: Vec<Heights> = vec![];
    let mut need = std::collections::BTreeSet::new();
    let mut drawn = None;
    let mut before: Option<(Rc<Land>, (f64, f64))> = None;
    let [mut grades, mut jumps, mut lifts, mut towers] = [const { vec![] }; 4];
    for i in 0..(log.duration * 10.) as usize {
        let time = i as f64 / 10.;
        let (poses, Some(pose)) = Sampling::Live.frame(&log, time, false) else { continue };
        let Some(raw) = scenery.geo(&log.route, poses, Some(&pose), time).map(|g| g.corrected(0., 0., 0.)) else { continue };
        let looking = i % 3 == 0;
        let close = |more: f64| { let car = raw.car(); tiles.iter().filter(move |(id, _)| { let (e, n) = local_position(car, id.center()); e.abs().max(n.abs()) < 0.5 * id.width_m() + more }) };
        if looking {
            let street = street(&log, close(400.), &raw, &pose, time, scenery.snap().right);
            scenery.settle(&log.route, &pose, time, street.map(|s| s.estimate));
        }
        let observation = if looking { Observation::measured(None, scenery.road) } else { Observation::Between };
        scenery.step_snap(time, time * 1000., raw.presence, observation, Clock::Replay);
        let Some(geo) = scenery.geo(&log.route, poses, Some(&pose), time).filter(|_| looking) else { continue };
        let plans: Vec<&Plan> = close(600.).map(|t| &t.1).collect();
        over.update(&Look { geo: &geo, log: &log, poses, pose: &pose, live: true, dt: None, sink: true, astray: scenery.astray() }, plans.iter().copied(), &Default::default());
        scenery.steer(over.astray, false);
        map.overhead = over.overhead.clone();
        let place = geo.enu_to_scene(over.anchor);
        let route = |_: f32| over.way.line.iter().map(|p| place.transform_point3(p.extend(0.)).xz().into()).collect();
        while map.update(&geo, route, street_map::loaded(plans.iter().copied()), &Default::default(), || true) {}
        let anchor = map.anchor().unwrap();
        if drawn.replace(map.revision()) == Some(map.revision()) { continue; }

        let wanted = under(anchor, 2. * f64::from(REACH));
        heights.retain(|h| wanted.contains(&h.tile));
        for id in wanted.into_iter().filter(|id| !heights.iter().any(|h| h.tile == *id)).collect::<Vec<_>>() {
            match std::fs::read(dir.join(format!("{}-{}-{}.webp", id.z, id.x, id.y))) {
                Ok(webp) => heights.extend(Heights::decode(id, &webp)),
                Err(_) => { need.insert(format!("{}/{}/{}\n", id.z, id.x, id.y)); }
            }
        }
        let from = |other: (f64, f64)| { let (e, n) = local_position(anchor, other); Vec2::new(e as f32, n as f32) };
        let way: Vec<Vec2> = over.way.line.iter().map(|&p| p + from(over.anchor)).filter(|p| p.abs().max_element() < REACH).collect();
        let back = geo.enu_to_scene(anchor).inverse();
        let car = [back.transform_point3(glam::Vec3::ZERO).xy(), back.transform_vector3(glam::Vec3::NEG_Z).xy()];
        let height = grid(&heights.iter().collect::<Vec<_>>(), anchor, WIDE, STEP.into());
        let Some(land) = Land::new(height, ways(&map, anchor), way, car).surveyed() else { continue };
        let land = Rc::new(land.raised());
        let mut draft = Draft::new(Site::new(&map, land.clone(), &[]));
        let relief = loop {
            match draft.step() { std::ops::ControlFlow::Break(done) => break done, std::ops::ControlFlow::Continue(more) => draft = more }
        };
        let field = Field::new(&relief, &[], &[]);

        let near = || land.route.iter().copied().filter(|p| p.distance(car[0]) < NEAR);
        // Over 20 m of the way, whatever lies between.
        let steep = land.route.windows(6).filter(|w| w.iter().all(|p| p.distance(car[0]) < NEAR) && (15. ..60.).contains(&w[0].distance(w[5])));
        grades.extend(steep.map(|w| (land.ours.at(w[5]) - land.ours.at(w[0])).abs() / w[0].distance(w[5])).reduce(f32::max).map(|g| (g, time)));
        if let Some((old, at)) = &before {
            let by = -from(*at);
            let rise = |p: Vec2| (land.ours.at(p) - land.ours.at(car[0])) - (old.ours.at(p + by) - old.ours.at(car[0] + by));
            let known = near().filter(|p| old.route.iter().any(|q| q.distance(*p + by) < 8.));
            jumps.extend(known.map(|p| rise(p).abs()).reduce(f32::max).map(|j| (j, time)));
        }
        before = Some((land.clone(), anchor));
        let (speed, turn) = (log.speed.sample(time).copied().map(f64::from), log.motion.sample(time).map(|m| f64::from(m.yaw_rate)));
        for t in log.tracks.sample(time).map_or(&[][..], |i| log.tracks.items(i)).iter().filter(|t| vehicle(t) && t.x.hypot(t.y) < 60.) {
            if velocity(t, speed, turn).speed.is_none_or(|v| v < 10.) { continue; }
            lifts.push((field.at(back.transform_point3(glam::Vec3::new(-t.y, 0., -t.x)).xy().into()), time));
        }
        for plan in &plans {
            let by = from(plan.tile.center());
            for (id, part) in plan.parts.iter().enumerate().filter(|(_, p)| p.min_height < 0.5) {
                let corners = [[part.min[0], part.min[1]], [part.max[0], part.min[1]], part.max, [part.min[0], part.max[1]]].map(|p| Vec2::from(p) + by);
                if corners[0].distance(car[0]) > REACH { continue; }
                let ground = corners.map(|p| field.at(p.into())).into_iter().fold(0., f32::max);
                towers.push((land.stand(plan, id as u32, by) - ground, time));
            }
        }
    }
    if !need.is_empty() {
        std::fs::write(dir.join("need.txt"), need.into_iter().collect::<String>()).unwrap();
        panic!("fetch need.txt");
    }
    print("steepest 20 m of our way", grades);
    print("change of our way from field to field, m", jumps);
    print("ground under moving vehicles, m", lifts);
    print("houses above the ground around them, m", towers);
}
