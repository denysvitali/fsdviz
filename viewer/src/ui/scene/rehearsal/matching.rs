//! Whether the viewer puts the car on the right road, by a reference that knows
//! the whole drive and shares no code with the viewer's matcher (docs/viewer.md
//! § Whether it is the right road).
use super::placement::Ride;
use super::*;
use crate::analysis::pose::{pose_at, Poses};
use crate::analysis::route::{add_fix, add_pose};
use glam::DVec2;
use graph::Graph;
use map_format::{proto::SemanticTile, TileId, UNIT};
use score::{Sight, Summary};
use std::time::Instant;

mod graph;
mod made_up;
mod reference;
mod score;

/// Frames per second of the drive, and which of each second counts.
const RATE: u32 = 4;
const COUNTS: f64 = 0.75;
/// How many places are sought out of the blue, and for how many seconds.
const JUMPS: usize = 20;
const PATIENCE: u32 = 15;
/// Points by which the score may fall before that is a failure.
const SLACK: f64 = 0.5;

fn samples<P: crate::analysis::route::Pose>(all: &[P], at: impl Fn(&P) -> DVec2) -> Vec<reference::Sample> {
    all.iter().map(|p| reference::Sample { time: p.time(), at: at(p), heading: p.heading(), gap: p.gap() }).collect()
}

/// Each second of a drive on the store's roads.
struct Reference {
    graph: Graph,
    units: Vec<TileId>,
    places: Vec<Option<reference::Place>>,
    found: Vec<Option<reference::Found>>,
}

impl Reference {
    fn new(log: &Log, tiles: impl FnOnce(&[(f64, f64)]) -> Vec<SemanticTile>) -> Self {
        let origin = log.route.first().map(|f| (f.lat, f.lon)).expect("a drive with GPS");
        let tiles = tiles(&log.route.iter().map(|f| (f.lat, f.lon)).collect::<Vec<_>>());
        let graph = Graph::new(origin, &tiles);
        let fixes = samples(&log.route, |f| graph.plane.at((f.lat, f.lon)));
        let poses = if log.poses.is_empty() { fixes.clone() } else { samples(&log.poses, |p| DVec2::new(p.east, p.north)) };
        let times: Vec<f64> = (0..log.duration as usize).map(|s| s as f64 + COUNTS).collect();
        let places = reference::places(&times, &poses, &fixes);
        let found = reference::matched(&graph, &times, &places);
        Self { units: tiles.iter().map(|t| TileId { z: UNIT, x: t.x, y: t.y }).collect(), graph, places, found }
    }

    /// What the viewer shows now.
    fn sight(&self, stage: &Stage, time: f64) -> Option<Sight> {
        let log = stage.drive.log();
        let pose = pose_at(&log.poses, time)?;
        let mut r = stage.scene.renderer.borrow_mut();
        let geo = r.scenery.geo(&log.route, Poses::Local(&log.poses), Some(&pose), time)?;
        let world = r.world.as_ref()?;
        let car = geo.car();
        Some(Sight {
            covered: self.units.contains(&TileId::containing(car.0, car.1, UNIT)),
            shown: world.shown(),
            at: self.graph.plane.at(car),
            ahead: DVec2::from_angle(pose.heading - geo.map_rotation()),
            height: world.standing().map(|s| s.2),
            surfaces: world.surfaces(car),
            seen: seen(&log, time),
        })
    }
}

/// Lanes that the car sees to its left and right, if it says the same for a second.
fn seen(log: &Log, time: f64) -> Option<[u8; 2]> {
    /// Metres ahead, and between the middles of two lanes.
    const AHEAD: f32 = 8.;
    const APART: std::ops::Range<f32> = 2.3..4.6;
    let at = |time: f64| {
        let packets = &log.lanes.packets;
        let i = packets.index_at(time).filter(|i| time - packets.time(*i) < 0.5)?;
        // Metres to the left of the car.
        let mut middles: Vec<f32> = packets.items(i).iter().filter_map(|l| {
            let w = log.lanes.lines(l)[0].windows(2).find(|w| w[0].x <= AHEAD && w[1].x > AHEAD)?;
            Some(w[0].y + (w[1].y - w[0].y) * (AHEAD - w[0].x) / (w[1].x - w[0].x))
        }).collect();
        middles.sort_by(f32::total_cmp);
        let own = *middles.iter().min_by(|a, b| a.abs().total_cmp(&b.abs())).filter(|m| m.abs() < 1.2)?;
        // One after the other, up to the first that is missing.
        let beside = |side: f32| {
            let (mut last, mut n) = (0., 0);
            while let Some(next) = middles.iter().map(|m| (m - own) * side).filter(|m| APART.contains(&(m - last))).min_by(f32::total_cmp) { (last, n) = (next, n + 1); }
            n
        };
        Some([beside(1.), beside(-1.)])
    };
    let now = at(time)?;
    [0.5, 1.].iter().all(|ago| at(time - ago) == Some(now)).then_some(now)
}

/// A drive that nobody drove, as a recording.
fn recorded(graph: &Graph, drive: &made_up::MadeUp) -> Log {
    let mut log = Log { duration: drive.seconds(), ..Log::default() };
    for f in &drive.fixes {
        let (lat, lon) = graph.plane.geographic(f.at);
        add_fix(&mut log.route, f.time, lat, lon, f.heading as f32);
    }
    for p in &drive.poses { add_pose(&mut log.poses, p.time, 1, p.at.x as f32, p.at.y as f32, crate::analysis::pose::angle(p.heading) as f32); }
    log
}

/// The command is in docs/viewer.md § Whether it is the right road.
#[test]
#[ignore]
fn the_right_road() {
    let depot = map_runtime::Depot::open(map_runtime::Config::from_env()).expect("FSDVIZ_MAPS, or FSDVIZ_MAPS_URL and FSDVIZ_MAPS_CACHE");
    let read = |places: &[(f64, f64)]| graph::tiles(places.iter().copied(), |path, max| match depot.get(path, max) {
        map_runtime::Fetched::Bytes(bytes) => Some(bytes),
        _ => None,
    });
    let mut made = None;
    let log = match std::env::var_os("FSDVIZ_FSDLOG") {
        Some(path) => {
            let mut b = crate::log::LogBuilder::new();
            b.push(&std::fs::read(path).expect("FSDVIZ_FSDLOG"));
            b.finish().unwrap()
        }
        None => {
            // Around where the demo is.
            let at = (47.3665_f64.to_radians(), 8.5405_f64.to_radians());
            let graph = Graph::new(at, &read(&[at]));
            let drive = made_up::MadeUp::drive(&graph, DVec2::ZERO, 300, 3., &mut made_up::Dice::new(1));
            let log = recorded(&graph, &drive);
            made = Some((graph, drive));
            log
        }
    };
    let start = Instant::now();
    let reference = Reference::new(&log, read);
    let took = start.elapsed();
    if let Some((roads, drive)) = &made {
        let near: Vec<bool> = reference.found.iter().enumerate().filter_map(|(i, f)| {
            let (f, truth) = (f.filter(|f| f.sure >= score::SURE)?, drive.truth(i as f64 + COUNTS));
            let at = reference.graph.plane.at(roads.plane.geographic(truth.at));
            Some(reference.graph.at(f.edge, f.s, 0.).0.distance(at) < 12.)
        }).collect();
        println!("nobody drove this: the reference is within 12 m in {} of {} sure seconds", near.iter().filter(|n| **n).count(), near.len());
    }

    let (end, mut ride) = (log.duration as usize, Ride::new(log, &depot));
    let table = std::env::var_os("FSDVIZ_MATCHING_TABLE").is_some();
    let mut sights = vec![];
    for second in 0..end {
        for i in 0..RATE { ride.frame(second as f64 + f64::from(i) / f64::from(RATE), true, second == 0); }
        sights.push(reference.sight(&ride.stage, second as f64 + COUNTS));
    }
    let score::Judged { verdicts, mut summary } = score::judge(&reference.graph, &reference.places, &reference.found, &sights);
    if table {
        for (second, v) in verdicts.iter().enumerate() {
            let lane = |v: &score::Verdict| if v.lane == Some(false) { "lane" } else { "" };
            println!("{second:4} {:.3} {}", reference.found[second].map_or(0., |f| f.sure), v.as_ref().map_or("?", |v| v.fault().unwrap_or(lane(v))));
        }
    }
    let played = start.elapsed() - took;

    // The same places out of the blue, the last first.
    let ways = score::ways(&reference.graph, &reference.places, &reference.found);
    for second in (0..end.saturating_sub(PATIENCE as usize)).rev().step_by((end / JUMPS).max(1)) {
        if verdicts[second].is_none() { continue; }
        let mut right = 0;
        let mut delay = None;
        for i in 0..PATIENCE * RATE {
            let time = second as f64 + COUNTS + f64::from(i) / f64::from(RATE);
            ride.frame(time, i > 0, i == 0);
            let way = &ways[(time - COUNTS).round() as usize];
            let Some(sight) = reference.sight(&ride.stage, time).filter(|_| !way.is_empty()) else { continue };
            right = if score::verdict(&reference.graph, way, &sight).fault().is_none() { right + 1 } else { 0 };
            // For a second.
            if right == RATE {
                delay = Some(f64::from(i + 1 - RATE) / f64::from(RATE));
                break;
            }
        }
        summary.jumps.push(delay);
    }

    summary.print();
    println!("the reference took {:.1} s, the drive {:.0} s, the jumps {:.0} s", took.as_secs_f64(), played.as_secs_f64(), (start.elapsed() - took - played).as_secs_f64());
    if let Some(path) = std::env::var_os("FSDVIZ_MATCHING") { std::fs::write(path, serde_json::to_vec_pretty(&summary).unwrap()).expect("FSDVIZ_MATCHING"); }
    if let Some(path) = std::env::var_os("FSDVIZ_MATCHING_BEFORE") {
        let before: Summary = serde_json::from_slice(&std::fs::read(path).expect("FSDVIZ_MATCHING_BEFORE")).expect("a result of an earlier run");
        summary.compare(&before);
        assert!(summary.score > before.score - SLACK, "the score fell from {:.2} to {:.2}", before.score, summary.score);
    }
}

#[cfg(test)]
mod tests;
