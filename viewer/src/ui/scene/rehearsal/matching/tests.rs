//! Is the judge itself right? By drives whose roads are known.
use super::made_up::{town, Dice, MadeUp};
use super::score::{judge, Judged};
use super::*;

fn times(seconds: usize) -> Vec<f64> {
    (0..seconds).map(|s| s as f64 + COUNTS).collect()
}

/// The made-up town, through a store.
fn streets() -> Graph {
    let (origin, tiles) = town();
    let count = tiles.len();
    let store = map_runtime::fixture::store([], tiles);
    let read = graph::tiles([origin], |path, _| store.files.get(path).cloned());
    assert!(count > 1 && read.len() == count, "{count} tiles, {} read", read.len());
    Graph::new(origin, &read)
}

fn solve(graph: &Graph, drive: &MadeUp) -> (Vec<Option<reference::Place>>, Vec<Option<reference::Found>>) {
    let times = times(drive.seconds() as usize);
    let places = reference::places(&times, &drive.poses, &drive.fixes);
    let found = reference::matched(graph, &times, &places);
    (places, found)
}

/// How right the reference is where it is sure, and how often that is.
struct Trust {
    right: usize,
    sure: usize,
    all: usize,
}

fn trust(drive: &made_up::MadeUp, found: &[Option<reference::Found>]) -> Trust {
    let mut out = Trust { right: 0, sure: 0, all: found.len() };
    for (i, f) in found.iter().enumerate() {
        let Some(f) = f.filter(|f| f.sure >= score::SURE) else { continue };
        out.sure += 1;
        // The same room along the road as the viewer gets.
        out.right += usize::from(drive.way(i as f64 + COUNTS, score::ALONG).contains(&f.edge));
    }
    out
}

#[test]
fn the_reference_knows_its_way() {
    let graph = streets();
    let mut sum = Trust { right: 0, sure: 0, all: 0 };
    for seed in 1..=6 {
        // From different parts of the town.
        let near = DVec2::from_angle(seed as f64 * 2.4) * 90. * seed as f64;
        let drive = MadeUp::drive(&graph, near, 400, 3., &mut Dice::new(seed));
        let one = trust(&drive, &solve(&graph, &drive).1);
        println!("{seed}: {} of {} sure seconds right, of {}", one.right, one.sure, one.all);
        sum = Trust { right: sum.right + one.right, sure: sum.sure + one.sure, all: sum.all + one.all };
    }
    assert!(sum.right * 1000 >= sum.sure * 990, "{} of {}", sum.right, sum.sure);
    assert!(sum.sure * 100 >= sum.all * 85, "{} of {}", sum.sure, sum.all);
}

/// A viewer that knows the truth, but for what `spoil` does to it.
fn viewer(graph: &Graph, drive: &MadeUp, spoil: impl Fn(usize, &made_up::Truth, &mut Sight)) -> Judged {
    let (places, found) = solve(graph, drive);
    let sights: Vec<Option<Sight>> = times(places.len()).iter().enumerate().map(|(i, time)| {
        let truth = drive.truth(*time);
        let upper = graph.upper(truth.edge.road, truth.at);
        let [own, other] = graph.lanes(truth.edge);
        let mut sight = Sight {
            covered: true, shown: true, at: truth.at, ahead: DVec2::from_angle(truth.heading),
            height: Some(if upper == Some(false) { -6. } else { 0. }), surfaces: Some([if upper.is_some() { -6. } else { 0. }, 0.]),
            seen: Some([other + truth.lane, own - 1 - truth.lane]),
        };
        spoil(i, truth, &mut sight);
        Some(sight)
    }).collect();
    judge(graph, &places, &found, &sights)
}

#[test]
fn a_bad_matcher_fails() {
    let graph = streets();
    // Through the tunnel below the avenue and along the motorway.
    let drive = MadeUp::drive(&graph, DVec2::new(-520., -5.), 400, 3., &mut Dice::new(1));
    let good = viewer(&graph, &drive, |_, _, _| {}).summary;
    println!("{good:?}");
    assert!(good.score > 99. && good.leaps == 0 && good.stretches.is_empty(), "{good:?}");
    assert!(good.storey.of > 50 && good.lane.of > 50, "{good:?}");

    let side = |s: &Sight| DVec2::new(s.ahead.y, -s.ahead.x);
    // As far off as GPS often is.
    let astray = viewer(&graph, &drive, |_, _, s| s.at += side(s) * 9.).summary;
    assert!(astray.road.n * 10 < astray.road.of * 6 && astray.score < 60., "{astray:?}");
    let turned = viewer(&graph, &drive, |_, _, s| s.ahead = -s.ahead).summary;
    assert!(turned.direction.n == 0 && turned.score < 5., "{turned:?}");
    let sunk = viewer(&graph, &drive, |_, _, s| if s.height == Some(0.) { s.height = Some(-6.) } else { s.height = Some(0.) }).summary;
    assert!(sunk.storey.n == 0 && sunk.score < good.score - 10., "{sunk:?}");
    let older = viewer(&graph, &drive, |i, _, s| s.shown = i % 4 != 0).summary;
    assert!(older.older.n * 5 > older.older.of && older.score < 80., "{older:?}");
    let lane = viewer(&graph, &drive, |_, _, s| s.at -= side(s) * 3.3).summary;
    // Who was in the leftmost lane still is.
    assert!(lane.lane.n * 10 < lane.lane.of * 7 && lane.score < good.score - 20., "{lane:?}");
    // Ten seconds somewhere else, and back.
    let lost = viewer(&graph, &drive, |i, _, s| if (100..110).contains(&i) { s.at += DVec2::new(0., 150.) }).summary;
    assert!(lost.stretches.len() == 1 && (8..=10).contains(&lost.stretches[0].seconds) && lost.score < good.score - 1.5, "{lost:?}");
}
