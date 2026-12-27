use super::super::tests::{drive, road, way, BOX, NORTH};
use super::super::{Source, Way, Works};
use super::*;
use crate::scenery::details::Road;
use crate::scenery::mvt::ground::{Areas, Track, TrackBed};

fn tracks(lines: &[&[[f32; 2]]]) -> Areas {
    let mut land = Areas::default();
    for line in lines {
        let from = land.points.len();
        land.points.extend_from_slice(line);
        land.tracks.push(Track { line: from..land.points.len(), gauge: 1.435, bed: TrackBed::Ballast });
    }
    land
}

fn plan(ways: &[Way], roads: &[Road], land: &Areas, route: &[Sample]) -> Works {
    Works::plan(&[Source { offset: Vec2::ZERO, bounds: BOX, ways, roads, land }], route, true)
}

/// Across our road at a height north, far out to either side.
fn across(y: f32) -> [[f32; 2]; 2] {
    [[-300., y], [300., y]]
}

const SPAN: [[f32; 2]; 2] = [[0., -40.], [0., 40.]];
/// Our road as the map has it: up to the bridge and on from it.
const ROADS: [[[f32; 2]; 2]; 2] = [[[0., -400.], [0., -40.]], [[0., 40.], [0., 400.]]];

fn depth(works: &Works, x: f32, y: f32) -> f32 {
    works.hollow.as_ref().map_or(0., |h| h.at(Vec2::new(x, y), 1.))
}

#[test]
fn a_railway_runs_on_below_our_bridge_and_our_road_stays() {
    let route = drive(&[[0., -300.], [0., 300.]]);
    let yard = tracks(&[&across(0.), &across(12.)]);
    let works = plan(&[way(&SPAN, 4.)], &ROADS.map(|r| road(&r)), &yard, &route);
    let deck = &works.decks[0];
    assert!(deck.laid && deck.on_our_level() && deck.abutment == [true; 2]);
    for x in [-70_i16, -30, -10, 0, 10, 30, 70] {
        for y in [0., 12.] { assert!((depth(&works, x.into(), y) - LEVEL).abs() < 0.3, "{x} {y}"); }
    }
    // Off the bridge the road lies on a bank with a verge, not on air.
    for s in route.iter().filter(|s| s.at.y.abs() > 46.) {
        for x in [-4., 0., 4.] { assert!(depth(&works, x, s.at.y) < 0.03, "{x} {}", s.at.y); }
    }
    let bank: Vec<f32> = (0..12_u8).map(|i| depth(&works, 8. + 2. * f32::from(i), 50.)).collect();
    assert!(bank.windows(2).all(|w| (-0.05..2. / BANK + 0.3).contains(&(w[1] - w[0]))) && bank[11] > 4., "{bank:?}");
    // Nothing is sunk where the map ends.
    assert!(depth(&works, 379., 0.) == 0. && depth(&works, 1e4, 0.) == 0.);
}

#[test]
fn a_level_crossing_stays_level_also_beside_a_bridge() {
    let route = drive(&[[0., -300.], [0., 300.]]);
    let roads = ROADS.map(|r| road(&r));
    // No bridge: the rails lie in our road.
    assert!(plan(&[], &[road(&NORTH)], &tracks(&[&across(0.)]), &route).hollow.is_none());
    // A siding crosses at grade 80 m before the bridge over the main line.
    let works = plan(&[way(&SPAN, 4.)], &roads, &tracks(&[&across(0.), &across(-120.)]), &route);
    assert!(depth(&works, 0., 0.) > LEVEL - 0.3);
    for x in [-6., 0., 6.] { assert!(depth(&works, x, -120.) < 0.05); }
    // Neither line is steeper than a train can climb.
    for y in [0., -120.] {
        let line: Vec<f32> = (-40..=40_i16).map(|i| depth(&works, 6. * f32::from(i), y)).collect();
        assert!(line.windows(2).all(|w| (w[1] - w[0]).abs() < 6. * 0.09), "{y} {line:?}");
    }
}

#[test]
fn a_bridge_over_a_stream_sinks_nothing() {
    let route = drive(&[[0., -300.], [0., 300.]]);
    let works = plan(&[way(&[[0., -6.], [0., 6.]], 4.)], &ROADS.map(|r| road(&r)), &Areas::default(), &route);
    assert!(works.hollow.is_none() && works.decks.iter().all(|d| d.sunk.is_none()));
}

#[test]
fn a_bridge_over_a_river_is_raised_and_sinks_the_channel() {
    use crate::scenery::mvt::ground::{Patch, Surface};
    let route = drive(&[[0., -300.], [0., 300.]]);
    let mut river = Areas::default();
    river.points.extend([[-200., -10.], [200., -10.], [200., 10.], [-200., 10.]]);
    river.rings.push(0..4);
    river.patches.push(Patch::new(0..1, Surface::Water));
    let works = plan(&[way(&SPAN, 4.)], &ROADS.map(|r| road(&r)), &river, &route);
    assert_eq!(works.decks.len(), 1);
    assert!(works.decks[0].laid && works.decks[0].on_our_level());
    assert!(depth(&works, 0., 0.) > LEVEL - 0.5);
}

#[test]
fn the_land_is_the_same_whatever_came_first_and_wherever_we_look_from() {
    let route = drive(&[[0., -300.], [0., 300.]]);
    let (ways, land) = ([way(&SPAN, 4.)], tracks(&[&across(0.)]));
    let roads = [road(&ROADS[0]), road(&ROADS[1]), road(&[[-300., 20.], [300., 20.]])];
    let whole = plan(&ways, &roads, &land, &route);
    // Two tiles that meet on the bridge, in either order.
    let halves = [[BOX[0], Vec2::new(0.5, 800.)], [Vec2::new(0.5, -800.), BOX[1]]];
    let split = |order: [usize; 2]| Works::plan(&order.map(|i| Source { offset: Vec2::ZERO, bounds: halves[i], ways: &ways, roads: &roads, land: &land }), &route, true);
    // The anchor moved on by 90 m.
    let by = Vec2::new(10., 90.);
    let moved: Vec<Sample> = route.iter().map(|s| Sample { at: s.at - by, ..*s }).collect();
    let later = Works::plan(&[Source { offset: -by, bounds: BOX, ways: &ways, roads: &roads, land: &land }], &moved, true);
    let [first, second] = [split([0, 1]), split([1, 0])];
    for (x, y) in (-15..=15_i16).flat_map(|x| (-12..=12_i16).map(move |y| (f32::from(x) * 11., f32::from(y) * 11.))) {
        let at = depth(&whole, x, y);
        for (other, x, y) in [(&first, x, y), (&second, x, y), (&later, x - by.x, y - by.y)] {
            assert!((depth(other, x, y) - at).abs() < 0.02, "{x} {y}");
        }
    }
}

#[test]
fn a_bridge_we_first_pass_below_turns_into_ours() {
    // Under it eastwards, round a loop and over it northwards.
    let route = drive(&[[-300., 0.], [150., 0.], [250., -100.], [150., -200.], [30., -200.], [0., -170.], [0., 300.]]);
    let works = plan(&[way(&SPAN, 4.)], &[road(&ROADS[0]), road(&ROADS[1]), road(&across(0.))], &Areas::default(), &route);
    let turn = &works.hollow.as_ref().unwrap().turn;
    let (below, over) = (300., route.iter().find(|s| s.at.x.abs() < 0.1 && s.at.y > 0. && s.heading.y > 0.9).unwrap().meters);
    assert_eq!([turn.at(below), turn.at(over)], [0., 1.]);
    let way: Vec<f32> = route.iter().map(|s| turn.at(s.meters)).collect();
    assert!(way.windows(2).all(|w| w[1] >= w[0] && w[1] - w[0] < 0.05));
    // It opens around the car while it is overhead.
    let owned = works.owned(&route);
    let settled = |meters: f32| {
        let mut stand = works.stands(&route, &owned, meters)[0];
        stand.sink(&works.decks[0], works.hollow.as_deref(), turn.at(meters));
        stand.settled(&works.decks[0])
    };
    assert_eq!([settled(below), settled(over)], [false, true]);
    let sunk = works.decks[0].sunk.unwrap();
    assert!(sunk.turns && works.hollow.as_ref().unwrap().at(Vec2::new(20., 0.), 0.) == 0. && depth(&works, 20., 0.) > LEVEL - 0.3);
}

#[test]
fn a_house_stands_on_the_ground_beside_it() {
    let route = drive(&[[0., -300.], [0., 300.]]);
    let works = plan(&[way(&SPAN, 4.)], &ROADS.map(|r| road(&r)), &tracks(&[&across(0.)]), &route);
    let hollow = works.hollow.as_ref().unwrap();
    let house = |x: f32, y: f32| hollow.stand([[x, y], [x + 12., y], [x + 12., y + 12.], [x, y + 12.]].into_iter().map(Vec2::from), 1.);
    // Down in the yard, up beside the road, and on the bank in between.
    assert!((house(30., -6.) - LEVEL).abs() < 0.3);
    let bank = house(8., 60.);
    assert!(bank <= hollow.at(Vec2::new(8., 60.), 1.) + PLINTH + 0.01);
}

#[test]
fn a_parapet_leaves_room_for_the_road_that_turns_off_our_bridge() {
    let route = drive(&[[0., -300.], [0., 300.]]);
    let roads = [road(&ROADS[0]), road(&ROADS[1]), road(&[[0., 40.], [80., 44.]])];
    // A slip road leaves the deck to the right just before its end.
    let ways = [way(&SPAN, 4.), way(&[[0., 34.], [14., 46.]], 3.)];
    let works = plan(&ways, &roads, &tracks(&[&across(0.)]), &route);
    let deck = works.decks.iter().find(|d| d.stations.len() > 3 && d.line()[0].x.abs() < 0.1).unwrap();
    let [left, right] = &deck.gaps;
    assert!(left.iter().all(|g| g[1] - g[0] < 6.) && right.iter().any(|g| g[0] > 60. && g[1] > 79.), "{left:?} {right:?}");
    // None in the middle, and the land begins where the mesh can see it.
    assert!(right.iter().all(|g| g[0] > 60. || g[1] < 6.));
    let hollow = works.hollow.as_ref().unwrap();
    for d in hollow.depths() {
        let low = (SIZE + 1..d.len() - SIZE - 1).filter(|&i| d[i] > 0.03);
        for i in low { assert!([i - SIZE - 1, i - 1, i + 1, i + SIZE + 1].iter().all(|&j| d[j] >= RIM)); }
    }
}
