use super::super::network::tests::{build, road, roundabout};
use super::*;
use crate::scenery::details::Road;
use Class::*;

pub fn near(roads: &[Road]) -> Near {
    Near::gather([(Vec2::ZERO, &build(roads, &[]))].into_iter(), |_, _| false)
}

fn way(near: &Near, from: [f32; 2], heading: Vec2) -> Vec<(Step, bool)> {
    let mut path = vec![];
    near.ahead(from.into(), heading, 200., &mut path);
    path
}

#[test]
fn crossings_and_side_roads_are_junctions_of_the_road_they_meet() {
    let main = road(Secondary, false, &[[-150., 0.], [0., 0.], [150., 0.]]);
    let four = near(&[main.clone(), road(Tertiary, false, &[[0., -90.], [0., 0.], [0., 90.]])]);
    assert_eq!((four.clusters.len(), four.clusters[0].parts[0].arms.len()), (1, 4));
    // From the main road it is the lesser one that crosses, from there the main.
    assert_eq!(four.clusters[0].parts[0].across(Vec2::X), (Some(Tertiary), true));
    assert_eq!(four.clusters[0].parts[0].across(Vec2::Y), (Some(Secondary), true));
    let three = near(&[main, road(Residential, false, &[[0., 0.], [0., 90.]])]);
    assert_eq!(three.clusters[0].parts[0].across(Vec2::X), (Some(Residential), true));
    assert_eq!(three.clusters[0].parts[0].across(-Vec2::Y), (Some(Secondary), false), "the road ends here");
    // Its outline lies past the kerbs of the road across.
    assert!(three.clusters[0].outline.iter().any(|p| p.y > 9.) && three.clusters[0].outline.iter().all(|p| p.length() < 20.));
}

#[test]
fn driveways_paths_merges_and_motorways_are_none() {
    let main = |class| road(class, false, &[[-150., 0.], [0., 0.], [150., 0.]]);
    let side = |class| road(class, false, &[[0., 0.], [0., 60.]]);
    for class in [Footway, Cycleway, Track, Service, Restricted] {
        assert!(near(&[main(Secondary), side(class)]).clusters.is_empty(), "{class:?}");
    }
    let ramp = |to: [f32; 2]| Road { link: true, ..road(Motorway, true, &[[0., 0.], to]) };
    assert!(near(&[main(Motorway), ramp([80., 15.])]).clusters.is_empty());
    assert!(near(&[main(Trunk), ramp([80., 15.])]).clusters.is_empty(), "a slip road parts at a small angle");
    // One that ends at a crossing is a road like others.
    assert_eq!(near(&[main(Secondary), ramp([5., 80.])]).clusters.len(), 1);
    // A road that divides, and one that only changes its name.
    assert!(near(&[road(Primary, false, &[[-90., 0.], [0., 0.]]), road(Primary, true, &[[0., 0.], [80., 12.]]), road(Primary, true, &[[80., -12.], [0., 0.]])]).clusters.is_empty());
    assert!(near(&[road(Primary, false, &[[-90., 0.], [0., 0.]]), road(Tertiary, false, &[[0., 0.], [80., 12.]])]).clusters.is_empty());
}

#[test]
fn a_roundabout_is_one_junction_and_a_turning_loop_is_none() {
    let n = near(&roundabout());
    assert_eq!(n.clusters.len(), 1);
    assert!(n.clusters[0].roundabout());
    // All of the ring and the mouths of its roads.
    let far = n.clusters[0].outline.iter().map(|p| p.length()).fold(0., f32::max);
    assert!((17. ..30.).contains(&far), "{far}");
    let path = way(&n, [100., 1.], -Vec2::X);
    let span = through(&n.clusters[0], &path).unwrap().span;
    assert!((70. ..85.).contains(&span[0]), "{span:?}");
    let loops: Vec<_> = roundabout().into_iter().take(4).collect();
    assert!(near(&loops).clusters.is_empty());
}

#[test]
fn neighbours_are_one_but_a_street_full_of_them_is_not() {
    let across = |x: f32| road(Residential, false, &[[x, -60.], [x, 0.], [x, 60.]]);
    let main = |xs: &[f32]| {
        let line: Vec<_> = std::iter::once(-200.).chain(xs.iter().copied()).chain([260.]).map(|x| [x, 0.]).collect();
        road(Tertiary, false, &line)
    };
    let with = |xs: &[f32]| {
        let roads: Vec<_> = std::iter::once(main(xs)).chain(xs.iter().map(|&x| across(x))).collect();
        near(&roads).clusters.iter().map(|c| c.parts.len()).collect::<Vec<_>>()
    };
    assert_eq!(with(&[0., 14.]), [2]);
    assert_eq!(with(&[0., 60.]), [1, 1]);
    let row = with(&[0., 15., 30., 45., 60., 75., 90., 105.]);
    assert!(row.len() >= 2 && row.iter().all(|&n| n <= 4), "{row:?}");
}

#[test]
fn what_passes_above_or_below_is_not_on_our_way() {
    let bridge = Road { structure: true, ..road(Primary, false, &[[-60., 0.], [0., 0.], [60., 0.]]) };
    let ours = road(Tertiary, false, &[[0., -90.], [0., 0.], [0., 90.]]);
    assert!(near(&[bridge.clone(), ours]).clusters.is_empty());
    // A crossing below the bridge we drive on, along the street under it.
    let below = [road(Primary, false, &[[-90., 0.], [0., 0.], [90., 0.]]), road(Tertiary, false, &[[0., -90.], [0., 0.], [0., 90.]])];
    let deck = Road { structure: true, ..road(Primary, false, &[[-80., 3.], [80., 3.]]) };
    let network = build(&[below[0].clone(), below[1].clone(), deck], &[]);
    let gather = |above: bool| Near::gather([(Vec2::ZERO, &network)].into_iter(), |a, b| above && a.y == 3. && b.y == 3.);
    let met = |n: &Near| n.clusters.iter().filter_map(|c| through(c, &way(n, [-70., 1.5], Vec2::X))).count();
    assert_eq!(met(&gather(false)), 0, "we are up there");
    assert_eq!(met(&gather(true)), 1, "it passes over us");
}

#[test]
fn the_way_ahead_goes_on_across_tiles_and_ends_where_the_road_does() {
    let (west, east) = (build(&[road(Tertiary, false, &[[0., 0.], [100., 0.]])], &[]), build(&[
        road(Tertiary, false, &[[-100., 0.], [-40., 0.]]), road(Secondary, false, &[[-40., -80.], [-40., 0.], [-40., 80.]]),
    ], &[]));
    let n = Near::gather([(Vec2::ZERO, &west), (Vec2::X * 200., &east)].into_iter(), |_, _| false);
    let path = way(&n, [10., 1.], Vec2::X);
    assert!((path.last().unwrap().0.meters - 150.).abs() < 0.5, "{path:?}");
    assert_eq!(n.clusters.iter().filter_map(|c| through(c, &path)).count(), 1);
    // Also where the tiles overlap a little.
    let longer = build(&[road(Tertiary, false, &[[0., 0.], [109., 0.]])], &[]);
    let n = Near::gather([(Vec2::ZERO, &longer), (Vec2::X * 200., &east)].into_iter(), |_, _| false);
    assert!((way(&n, [10., 1.], Vec2::X).last().unwrap().0.meters - 150.).abs() < 0.5);
    // Facing across the road there is no telling.
    assert!(way(&n, [10., 1.], Vec2::Y).is_empty());
}
