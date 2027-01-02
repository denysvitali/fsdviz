use super::ride::along;
use super::*;
use crate::scenery::details::Class;

pub const BOX: [Vec2; 2] = [Vec2::splat(-800.), Vec2::splat(800.)];

pub fn way(line: &[[f32; 2]], half: f32) -> Way {
    Way { line: line.iter().map(|&p| p.into()).collect(), half, layer: 1, kind: Kind::Road, oneway: false }
}

pub fn road(line: &[[f32; 2]]) -> Road {
    Road { line: line.to_vec(), class: Class::Residential, width: 7., oneway: false, link: false, structure: false, roundabout: false, unpaved: false, covered: false, tunnel: false }
}

fn plan(ways: &[Way], roads: &[Road], route: &[Sample]) -> Works {
    Works::plan(&[Source { offset: Vec2::ZERO, bounds: BOX, ways, roads, land: &Areas::default() }], route, false)
}

pub fn drive(path: &[[f32; 2]]) -> Vec<Sample> {
    along(&path.iter().map(|&p| p.into()).collect::<Vec<_>>(), 0.)
}

/// Presence and drop of each deck after some metres.
fn stands(works: &Works, route: &[Sample], meters: f32) -> Vec<(f32, f32)> {
    works.stands(route, &works.owned(route), meters).iter().map(|s| (s.presence, s.drop)).collect()
}

/// Our road, northwards.
pub const NORTH: [[f32; 2]; 2] = [[0., -200.], [0., 200.]];

#[test]
fn a_deck_follows_its_mapped_curve_at_any_angle() {
    // Over our road at about 12 degrees, as slip roads do.
    let curve = [[-25., -60.], [-8., -20.], [4., 25.], [6., 70.]];
    let route = drive(&NORTH);
    let works = plan(&[way(&curve, 3.6)], &[road(&NORTH)], &route);
    let deck = &works.decks[0];
    let line = deck.line();
    for p in curve { assert!(foot(p.into(), &line).unwrap().0 < 0.01); }
    // No longer than the bridge on the map, and level.
    assert!((length(&line) - 137.).abs() < 3.);
    assert!(deck.stations[deck.mapped.clone()].iter().all(|s| s.top == LEVEL && !s.solid || s.at.distance(curve[3].into()) < 0.1 || s.at.distance(curve[0].into()) < 0.1));
    assert_eq!(stands(&works, &route, 150.), [(1., 0.)]);
}

#[test]
fn neither_walls_nor_columns_stand_on_a_road_or_in_our_way() {
    let route = drive(&NORTH);
    let side = [[40., -200.], [40., 200.]];
    let beyond = [[80., 6.], [300., 6.]];
    let roads = [road(&NORTH), road(&side), road(&beyond), road(&[[-300., 0.], [-70., 0.]])];
    // It ends at x = 30, just short of the side road, and at a junction.
    let works = plan(&[way(&[[-70., 0.], [30., 0.]], 4.)], &roads, &route);
    let deck = &works.decks[0];
    let clear = |p: Vec2, by: f32| (p.x.abs() - 3.5).min((p.x - 40.).abs() - 3.5) > by;
    assert!(deck.columns.len() >= 4);
    for (p, top) in &deck.columns { assert!(clear(*p, 1.) && *top == LEVEL, "{p}"); }
    let solid: Vec<_> = deck.stations.windows(2).filter(|w| w[0].solid).collect();
    assert!(solid.iter().all(|w| clear(w[0].at, 0.) && clear(w[1].at, 0.)));
    // Both ramps reach the ground: along the road, and past the side road.
    let (first, last) = (deck.stations[0], deck.stations[deck.stations.len() - 1]);
    assert!(first.top < 0. && first.at.x < -90. && last.top < 0. && last.at.x > 60.);
    assert!(deck.stations.iter().filter(|s| (30. ..45.).contains(&s.at.x)).all(|s| s.top == LEVEL && !s.solid));
}

#[test]
fn no_column_stands_beside_a_wall_that_carries_the_deck() {
    let route = drive(&NORTH);
    let works = plan(&[way(&[[-60., 0.], [60., 0.]], 4.)], &[road(&NORTH)], &route);
    let (all, [x, y]) = (works.mesh().vertices.len(), works.decks[0].columns[0].0.to_array());
    let mut over = Overpasses { works, basis: Some(Affine2::from_points([5., 7.], [6., 7.], [5., 8.])), ..Default::default() };
    let mut left = |walls: &[[f64; 2]]| { over.carried(walls); (over.works.mesh().vertices.len(), over.revision) };
    let wall = [f64::from(x) - 3., f64::from(y) - 7.];
    let (some, _) = left(&[wall]);
    assert!(some < all);
    // The mesh is made again only when that changes.
    assert_eq!([left(&[wall, wall]), left(&[]), left(&[[500., 0.]])], [(some, 1), (all, 2), (all, 2)]);
}

#[test]
fn only_decks_above_us_have_an_underside() {
    let route = drive(&NORTH);
    let works = plan(&[way(&[[-30., 0.], [30., 0.]], 4.)], &[road(&NORTH)], &route);
    let basis = Affine2::from_points([5., 7.], [6., 7.], [5., 8.]);
    let mut over = Overpasses { goals: works.stands(&route, &works.owned(&route), 150.), works, basis: Some(basis), ..Default::default() };
    let here = crate::analysis::pose::test_pose(0., 5., 7., 0., false);
    let soffits = over.soffits(&here);
    let reach = |k: usize| soffits.iter().flat_map(|s| &s.corners).fold([f64::MAX, f64::MIN], |[lo, hi], p| [lo.min(p[k]), hi.max(p[k])]);
    for (a, b) in reach(0).iter().chain(&reach(1)).zip([-39., 29., -11.5, -2.5]) { assert!((a - b).abs() < 1.1, "{a} {b}"); }
    assert!(soffits.iter().all(|s| s.height == LEVEL - mesh::SLAB));
    over.goals[0].presence = 0.;
    assert!(over.soffits(&here).is_empty());
}

#[test]
fn a_deck_that_ends_at_a_junction_comes_down_before_it() {
    let route = drive(&NORTH);
    // Streets every 15 m past its end: no room for a ramp there.
    let mut roads: Vec<_> = (0..12).map(|i| 70. + 15. * i as f32).map(|x| road(&[[x, -60.], [x, 60.]])).collect();
    roads.push(road(&NORTH));
    let works = plan(&[way(&[[-150., 0.], [69., 0.]], 4.)], &roads, &route);
    let deck = &works.decks[0];
    let last = deck.stations[deck.stations.len() - 1];
    assert!(last.at.distance(Vec2::new(69., 0.)) < 0.1 && last.top < 0.);
    // Still clear over our road.
    assert!(deck.stations.iter().filter(|s| s.at.x.abs() < 6.).all(|s| s.top > LEVEL - 0.1));
}

#[test]
fn our_own_bridge_and_its_other_carriageway_are_never_lifted() {
    // The map is 5 m off, and a street below follows our bridge.
    let ours = [[5., -80.], [5., 120.]];
    let twin = [[-9., 120.], [-9., -80.]];
    let below = [[1., -60.], [1., 100.]];
    let approach = |x: f32| [road(&[[x, -300.], [x, -80.]]), road(&[[x, 120.], [x, 300.]])];
    let mut roads = vec![road(&below)];
    roads.extend(approach(5.));
    roads.extend(approach(-9.));
    let ways = [Way { oneway: true, ..way(&ours, 6.) }, Way { oneway: true, ..way(&twin, 6.) }];
    let route = drive(&NORTH);
    let works = plan(&ways, &roads, &route);
    for m in [10., 100., 130., 200., 330., 390.] {
        assert!(stands(&works, &route, m).iter().all(|s| s.0 == 0.), "{m}");
    }
    // The same viaduct over someone who came along the street below.
    let street = drive(&[[1., -60.], [1., 100.]]);
    let works = plan(&ways, &[road(&[[1., -200.], [1., 200.]])], &street);
    assert!(stands(&works, &street, 60.).iter().all(|s| *s == (1., 0.)));
}

#[test]
fn a_bridge_over_a_stream_stays_on_the_ground_unless_it_joins_one_that_does_not() {
    let culvert = way(&[[40., -20.], [40., 1.]], 3.6);
    let roads = [road(&NORTH), road(&[[40., -200.], [40., -20.]]), road(&[[40., 1.], [40., 200.]])];
    let route = drive(&NORTH);
    let works = plan(std::slice::from_ref(&culvert), &roads, &route);
    assert!(works.decks.is_empty() && works.level == [culvert.line.clone()]);
    // A slip road onto a flyover crosses nothing itself.
    let over = way(&[[-90., 60.], [40., 60.], [150., 60.]], 5.);
    let slip = way(&[[60., 0.], [90., 40.], [130., 59.]], 3.6);
    let works = plan(&[culvert, over, slip], &roads, &route);
    assert_eq!((works.decks.len(), works.level.len()), (2, 1));
}

#[test]
fn a_slip_road_we_pass_stays_on_our_level_unless_it_passes_over_us() {
    let route = drive(&NORTH);
    // Leaves our road at y = 0 and crosses another that ends beside us.
    let slip = road(&[[0., 0.], [6., 40.], [14., 70.]]);
    let below = road(&[[60., 20.], [40., 85.], [9., 100.]]);
    let deck = way(&[[14., 70.], [30., 110.]], 3.6);
    let works = plan(std::slice::from_ref(&deck), &[road(&NORTH), slip.clone(), below], &route);
    assert_eq!(works.decks.len(), 1);
    assert_eq!(stands(&works, &route, 150.)[0].0, 0.);
    // One that turns back over us is a flyover.
    let over = way(&[[14., 70.], [16., 100.], [0., 125.], [-40., 135.]], 3.6);
    let works = plan(&[over], &[road(&NORTH), slip], &route);
    assert_eq!(stands(&works, &route, 150.)[0].0, 1.);
}

#[test]
fn the_ground_map_leaves_out_the_decks_above_us_only() {
    let over = Overhead { anchor: (0.8, 0.1), lines: vec![vec![Vec2::new(0., -100.), Vec2::new(0., 100.)]], level: vec![], ..Default::default() };
    let (lat, lon) = crate::analysis::route::geographic(over.anchor, 50., 0.);
    let [lines, _] = over.about((lat, lon));
    let at = |x: f32, y: f32| Vec2::new(x - 50., y);
    assert!(Overhead::holds(&lines, at(1.5, 0.), at(1., 20.)));
    // Our own road crosses below it, and another runs beside it.
    assert!(!Overhead::holds(&lines, at(-10., 0.), at(10., 0.)) && !Overhead::holds(&lines, at(6., 0.), at(6., 20.)));
}

#[test]
fn a_loop_passes_under_the_deck_it_leads_to() {
    let deck = [[-100., 0.], [100., 0.]];
    let to = [[0., -80.], [0., 60.], [-60., 110.], [-170., 90.], [-190., 20.], [-160., 0.], [-100., 0.]];
    let route = drive(&[&to[..], &[[100., 0.], [250., 0.]]].concat());
    let works = plan(&[way(&deck, 4.)], &[road(&to), road(&[[100., 0.], [250., 0.]])], &route);
    assert_eq!(stands(&works, &route, 60.)[0].0, 1.);
    let on = route.iter().find(|s| s.at.x > -60. && s.at.y.abs() < 1. && s.meters > 300.).unwrap().meters;
    assert_eq!(stands(&works, &route, on)[0].0, 0.);
}

#[test]
fn levels_count_the_decks_below_and_a_bridge_over_our_bridge_is_one_up() {
    let route = drive(&NORTH);
    let cross = |y: f32, layer| Way { layer, ..way(&[[-60., y], [60., y]], 4.) };
    let ours = way(&[[0., -60.], [0., 60.]], 4.);
    let roads = [road(&[[0., -300.], [0., -60.]]), road(&[[0., 60.], [0., 300.]]), road(&[[-90., -30.], [90., -30.]]), road(&[[-15., 20.], [-15., 60.]])];
    // Level 4 on the map, over nothing: a plain bridge.
    let works = plan(&[cross(150., 4), cross(0., 3), ours], &roads, &route);
    let by = |y: f32| works.decks.iter().position(|d| d.line().iter().all(|p| (p.y - y).abs() < 1.)).unwrap();
    assert_eq!((works.decks[by(150.)].rank, works.decks[by(0.)].rank), (1, 2));
    let on = stands(&works, &route, 200.);
    assert_eq!((on[by(0.)], on[by(150.)]), ((1., LEVEL), (1., 0.)));
    // Only one carriageway crosses the path: both are on its level.
    let path = Way { kind: Kind::Path, ..way(&[[-20., 40.], [-6., 40.]], 1.8) };
    let two = [Way { layer: 2, ..way(&[[-12., -60.], [-12., 100.]], 5.) }, Way { layer: 2, ..way(&[[0., -60.], [0., 100.]], 5.) }];
    let works = plan(&[path, two[0].clone(), two[1].clone()], &roads, &route);
    assert_eq!(works.decks.iter().filter(|d| d.rank == 2).count(), 2);
}

#[test]
fn tiles_repeat_a_way_in_their_buffer_but_it_is_drawn_once() {
    let line = [[-60., 0.], [60., 0.]];
    let half = |x: [f32; 2]| [Vec2::new(x[0], -800.), Vec2::new(x[1], 800.)];
    let ways = [way(&line, 4.)];
    let below = [road(&[[20., -90.], [20., 90.]])];
    let works = Works::plan(&[
        Source { offset: Vec2::ZERO, bounds: half([-800., 0.]), ways: &ways, roads: &below, land: &Areas::default() },
        Source { offset: Vec2::ZERO, bounds: half([0., 800.]), ways: &ways, roads: &below, land: &Areas::default() },
    ], &[], false);
    assert_eq!(works.decks.len(), 1);
    assert!((length(&works.decks[0].line()) - 120.).abs() < 0.1);
}

#[test]
fn neighbours_share_a_structure_and_footways_stay_on_it() {
    let ways = [
        way(&[[-60., 0.], [60., 0.]], 6.), way(&[[-60., 11.], [60., 11.]], 5.),
        Way { kind: Kind::Path, ..way(&[[-60., -7.], [60., -7.]], 1.8) },
        Way { kind: Kind::Railway, ..way(&[[-60., 60.], [60., 60.]], 2.4) },
        // A tram in its lanes.
        Way { kind: Kind::Railway, ..way(&[[-60., 3.], [60., 3.]], 2.4) },
    ];
    let works = plan(&ways, &[road(&NORTH)], &[]);
    assert_eq!(works.decks.len(), 3);
    let at = |y: f32| { let d = works.decks.iter().find(|d| (d.line()[0].y - y).abs() < 0.1).unwrap(); d.stations[d.mapped.start + 2] };
    let (a, b) = (at(0.), at(11.));
    // Eastwards, left is north. They meet without a gap or an overlap.
    assert!(a.meets == [true, false] && b.meets == [false, true]);
    assert!((11. ..11.4).contains(&(a.half[0] + b.half[1])) && a.half[1] == 6. && b.half[0] == 5.);
    assert_eq!(at(60.).meets, [false; 2]);
}

#[test]
fn a_neighbour_on_one_side_leaves_the_footway_on_the_other() {
    use super::mesh::{Finish, OPEN};
    let ways = [way(&[[0., -60.], [0., 60.]], 5.), way(&[[-9., -60.], [-9., 60.]], 5.)];
    let mesh = plan(&ways, &[road(&[[-200., 0.], [200., 0.]])], &[]).mesh();
    let lanes: Vec<_> = mesh.indices.chunks(6).map(|f| [f[0], f[1], f[2], f[5]].map(|i| mesh.vertices[i as usize]))
        .filter(|face| face[0].kind >> 8 == Finish::Asphalt as u32).collect();
    // The shader finds the footway from the width. It may not run from one
    // side's to the other's across a face.
    assert!(lanes.iter().all(|face| face.iter().all(|v| (v.size[0] == OPEN) == (face[0].size[0] == OPEN))));
    assert!(lanes.iter().flatten().any(|v| v.size[0] == OPEN) && lanes.iter().flatten().any(|v| v.size[0] < 10.));
}

#[test]
fn neighbours_share_the_shade_without_a_line_between_them() {
    // They touch, or are a slit apart.
    for apart in [9., 9.6] {
        let works = plan(&[way(&[[-60., 0.], [60., 0.]], 5.), way(&[[-60., apart], [60., apart]], 4.)], &[road(&NORTH)], &[]);
        assert_eq!(works.decks.len(), 2);
        let mesh = works.mesh();
        // Between their middles, halfway along: where each shade ends.
        let ends = |y: f32| {
            let all = mesh.indices[..mesh.shade as usize].iter().map(|&i| Vec2::new(mesh.vertices[i as usize].position[0], mesh.vertices[i as usize].position[1]));
            all.filter(|p| p.x.abs() < 40. && p.y > 0.5 && p.y < apart - 0.5).map(|p| (p.y - y).abs()).fold(0., f32::max)
        };
        assert!(ends(apart * 5. / 9.) < 0.01, "{}", ends(apart * 5. / 9.));
        let half = |k: usize, side: usize| { let d = &works.decks[k]; d.stations[d.mapped.start + 3].half[side] };
        let (a, b) = if works.decks[0].half == 5. { (0, 1) } else { (1, 0) };
        assert!(half(a, 0) + half(b, 1) > apart, "the structure closes over it");
    }
}

#[test]
fn a_slip_road_merges_without_a_notch_in_the_edge() {
    let main = way(&[[0., -80.], [0., 80.]], 6.);
    let slip = way(&[[-30., -80.], [-14., -40.], [0., 10.]], 3.6);
    let works = plan(&[main, slip], &[road(&[[-200., -50.], [200., -50.]])], &[]);
    // The left edge of the pair, every metre up to well past the merge.
    let edge = |y: f32| works.decks.iter().flat_map(|d| d.stations.windows(2).map(|w| {
        let left = |s: &Station| { let west = usize::from(s.side.x < 0.); s.at + s.side * (s.half[west] * if west == 1 { 1. } else { -1. }) };
        [left(&w[0]), left(&w[1])]
    })).filter(|[a, b]| (a.y.min(b.y)..=a.y.max(b.y)).contains(&y)).map(|[a, b]| a.lerp(b, (y - a.y) / (b.y - a.y)).x).fold(f32::MAX, f32::min);
    let mut last = edge(-60.);
    for y in -59..60 {
        let x = edge(y as f32);
        assert!(x < -5.9 && (x - last).abs() < 1.5, "{y}: {last} {x}");
        last = x;
    }
    // One of the two has a parapet there, never none.
    let bare = |d: &Deck| d.stations.iter().filter(|s| (-60. ..60.).contains(&s.at.y)).map(|s| (s.at.y, !s.meets[usize::from(s.side.x < 0.)])).collect::<Vec<_>>();
    let edges: Vec<_> = works.decks.iter().map(bare).collect();
    assert!(edges.iter().flatten().filter(|e| e.1).count() > 12);
}

#[test]
fn live_follows_the_mapped_road_ahead() {
    let bend = [[0., 30.], [0., 100.], [30., 160.], [90., 200.]];
    let works = plan(&[way(&[[0., -30.], [0., 30.]], 4.)], &[road(&[[0., -200.], [0., -30.]]), road(&bend), road(&[[-90., 0.], [90., 0.]])], &[]);
    let ahead = works.ahead(Vec2::new(2., -100.), Vec2::Y, 260., None);
    let route = along(&ahead, 0.);
    assert!((length(&ahead) - 260.).abs() < 1.);
    assert!(ahead.last().unwrap().x > 20.);
    // So the bridge ahead is ours before we get there.
    assert_eq!(stands(&works, &route, 0.)[0].0, 0.);
    assert!(works.ahead(Vec2::new(300., 0.), Vec2::X, 260., None).is_empty());
}

#[test]
fn pulling_out_of_a_driveway_does_not_survey_the_hill_opposite() {
    let works = plan(&[], &[road(&[[0., -200.], [0., 200.]])], &[]);
    let at = Vec2::new(-3., 0.);
    let facing = Vec2::new(0.96, 0.28);
    assert!(works.ahead(at, facing, 100., None).is_empty());
    let street = works.crossing(at, facing);
    assert_eq!(street[0], Vec2::ZERO);
    assert!(street.last().unwrap().y > 100.);
    assert!(street.iter().all(|p| p.x.abs() < 0.01));
    assert!(works.crossing(Vec2::new(-20., 0.), facing).is_empty());
}

#[test]
fn live_knows_the_bridge_over_a_mapped_underpass() {
    let under = Road { structure: true, tunnel: true, ..road(&[[0., -15.], [0., 15.]]) };
    let works = plan(&[way(&[[-60., 0.], [60., 0.]], 4.)], &[road(&[[0., -200.], [0., -15.]]), under, road(&[[0., 15.], [0., 200.]])], &[]);
    let route = along(&works.ahead(Vec2::new(1., -100.), Vec2::Y, 250., None), 0.);
    assert!(route.last().unwrap().at.y > 140.);
    assert_eq!(stands(&works, &route, 0.), [(1., 0.)]);
}

#[test]
fn live_knows_the_tunnel_ahead() {
    let tube = Road { structure: true, tunnel: true, ..road(&[[0., 30.], [0., 150.]]) };
    let roads = [road(&[[0., -200.], [0., 30.]]), tube, road(&[[0., 150.], [0., 300.]])];
    let source = Source { offset: Vec2::ZERO, bounds: BOX, ways: &[], roads: &roads, land: &Areas::default() };
    let works = Works::plan(&[source], &[], true);
    assert!(works.tubes.len() == 1 && works.ours.is_empty());
    let ours = |y: f32| tunnel::ours(&works.tubes, &works.streets, &along(&works.ahead(Vec2::new(1., y), Vec2::Y, 100., None), 0.));
    // Out of sight, well before the portal, and inside. Then it's behind us.
    assert_eq!([-150., -20., 60., 200.].map(|y| ours(y).len()), [0, 1, 1, 0]);
}

#[test]
fn aerial_keeps_the_tunnel_clear_without_drawing_a_lining() {
    let roads = [Road { structure: true, tunnel: true, ..road(&NORTH) }];
    let source = Source { offset: Vec2::ZERO, bounds: BOX, ways: &[], roads: &roads, land: &Areas::default() };
    let route = drive(&NORTH);
    for map in [false, true] {
        let works = Works::plan(std::slice::from_ref(&source), &route, map);
        assert_eq!(works.tunnels().count(), 1);
        assert_eq!(works.linings().count(), usize::from(map));
    }
}

#[test]
fn tunnel_drift_leaves_room_for_the_lanes_on_that_side() {
    for line in [NORTH, [NORTH[1], NORTH[0]]] {
        let roads = [Road { width: 11., structure: true, tunnel: true, ..road(&line) }];
        let works = plan(&[], &roads, &[]);
        for side in [-1., 1.] {
            let route = drive(&NORTH.map(|[_, y]| [side * 11., y]));
            let corrected = |lanes| {
                let by = works.astray(&route, |_| Some(lanes));
                let i = route.len() / 2;
                (route[i].at - by[i]).x * side
            };
            let near = |width| if side > 0. { [2., width] } else { [width, 2.] };
            assert_eq!(corrected(near(5.)), 0.5);
            assert_eq!(corrected(near(9.)), 0.);
            assert_eq!(corrected([5., 2.]), if side > 0. { 3.5 } else { 0.5 });
        }
    }
}

#[test]
fn a_position_astray_in_a_tunnel_is_brought_back_to_the_road_until_it_is() {
    let tube = Road { structure: true, tunnel: true, ..road(&[[0., 0.], [0., 300.]]) };
    // A street above, where the position goes.
    let roads = [road(&[[0., -200.], [0., 0.]]), tube, road(&[[0., 300.], [0., 700.]]), road(&[[16., 120.], [16., 200.]])];
    let source = Source { offset: Vec2::ZERO, bounds: BOX, ways: &[], roads: &roads, land: &Areas::default() };
    let works = Works::plan(&[source], &[], true);
    let drive = |x: &dyn Fn(f32) -> f32| along(&(-20..=68).map(|k| Vec2::new(x(k as f32 * 10.), k as f32 * 10.)).collect::<Vec<_>>(), 0.);
    // Off by up to 16 m, and back from 100 m past the end on.
    let route = drive(&|y| 16. * (y / 150.).clamp(0., 1.) * ((520. - y) / 120.).clamp(0., 1.));
    let half = works.tubes[0].half;
    for k in [route.len(), route.partition_point(|s| s.at.y < 420.)] {
        for (s, by) in route.iter().zip(works.astray(&route[..k], |_| None)) {
            assert!((s.at - by).x.abs() < half && by.y.abs() < 3., "{} {by}", s.at);
            if s.at.y < 0. || s.at.y > 530. { assert_eq!(by, Vec2::ZERO); }
        }
    }
    // On the road beside the tunnel, or in it as mapped, nothing is off.
    for x in [60., 1.] { assert!(works.astray(&drive(&|_| x), |_| None).iter().all(|by| *by == Vec2::ZERO), "{x}"); }
}

/// The map gives the bank between a tunnel and a bridge a level, but no bridge.
#[test]
fn the_way_past_a_tunnel_leads_over_the_bank_onto_the_bridge() {
    let tube = Road { structure: true, tunnel: true, ..road(&[[0., -150.], [0., 0.]]) };
    let [bank, span] = [[[0., 0.], [0., 50.]], [[0., 50.], [0., 150.]]].map(|line| Road { structure: true, ..road(&line) });
    let slip = road(&[[0., 0.], [20., 80.], [90., 150.]]);
    let (ways, roads) = ([way(&[[0., 50.], [0., 150.]], 4.)], [road(&[[0., -300.], [0., -150.]]), tube, slip, bank, span, road(&[[-90., 100.], [90., 100.]])]);
    let works = Works::plan(&[Source { offset: Vec2::ZERO, bounds: BOX, ways: &ways, roads: &roads, land: &Areas::default() }], &[], true);
    let tube = works.decks.len() + works.streets.len() + works.under.len();
    assert_eq!((works.decks.len(), works.under.len()), (1, 1));
    let ahead = works.ahead(Vec2::new(1., -50.), Vec2::Y, 180., Some(tube));
    assert!(ahead.last().unwrap().distance(Vec2::new(0., 130.)) < 1., "{ahead:?}");
}

#[test]
fn live_stays_on_the_bridge_above_a_street() {
    let works = plan(&[way(&[[0., -60.], [0., 60.]], 4.)], &[road(&[[0., -300.], [0., -60.]]), road(&[[0., 60.], [0., 300.]]), road(&[[3., -100.], [3., 20.], [60., 200.]])], &[]);
    let route = along(&[Vec2::new(1., -250.), Vec2::new(1., -40.), Vec2::new(2.5, 0.)], 0.);
    let at = Vec2::new(2.5, 0.);
    let end = |on| works.ahead(at, Vec2::Y, 200., on).last().unwrap().x;
    assert!(end(None) > 20.);
    assert!(end(works.ridden(&route).last().copied()).abs() < 0.1);
}

#[test]
fn every_face_looks_outwards_and_an_interchange_fits() {
    let route = drive(&NORTH);
    let curve = [[-80., -30.], [-20., 0.], [40., 5.], [120., -30.]];
    let works = plan(&[way(&curve, 5.)], &[road(&NORTH)], &route);
    let mesh = works.mesh();
    assert!(mesh.shade > 0 && mesh.indices.len() as u32 > mesh.shade);
    let deck = &works.decks[0];
    let line: Vec<Vec2> = deck.stations.iter().map(|s| s.at).collect();
    for (i, t) in mesh.indices.chunks_exact(3).enumerate() {
        let v = [0, 1, 2].map(|k| mesh.vertices[t[k] as usize]);
        let [a, b, c] = v.map(|v| glam::Vec3::from(v.position));
        let n = (b - a).cross(c - a);
        if n.length() < 1e-3 { continue; }
        let (n, middle, finish) = (n.normalize(), (a + b + c) / 3., v[0].kind >> 8);
        if (i as u32) < mesh.shade / 3 { assert!(n.z > 0.99); continue; }
        let [stored, _, _] = v.map(|v| glam::Vec3::from([v.normal[0], v.normal[1], v.normal[2]].map(f32::from)) / 127.);
        assert!(n.dot(stored) > 0.95);
        if finish == mesh::Finish::Asphalt as u32 { assert!(n.z > 0.8); }
        // The outer face of the parapet looks away from the deck.
        let (d, q, _, _) = foot(middle.truncate(), &line).unwrap();
        if finish == mesh::Finish::Edge as u32 && d > 5.05 && n.z.abs() < 0.1 && middle.z < LEVEL + 0.3 {
            assert!(n.truncate().dot(middle.truncate() - q) > 0., "{middle}");
        }
    }
    // Five levels of slip roads.
    let ways: Vec<_> = (0..60).map(|i| {
        let a = i as f32 * 0.6;
        let p = |r: f32| Vec2::from_angle(a) * r + Vec2::from_angle(a + 1.5) * 0.004 * r * r;
        Way { layer: (i % 5) as u8 + 1, ..way(&(-8..=8).map(|k| p(k as f32 * 30.).into()).collect::<Vec<_>>(), 4.) }
    }).collect();
    let mesh = plan(&ways, &[], &[]).mesh();
    assert!(mesh.vertices.len() <= mesh::MAX_VERTICES && mesh.vertices.len() > 20_000, "{}", mesh.vertices.len());
    assert!(mesh.indices.iter().all(|&i| (i as usize) < mesh.vertices.len()));
}

#[test]
fn surface_rails_stop_at_the_driven_tunnel_even_at_a_panel_joint() {
    use crate::render::layers::underpass::Decks;
    let roads = [Road { structure: true, tunnel: true, ..road(&NORTH) }];
    let source = Source { offset: Vec2::ZERO, bounds: BOX, ways: &[], roads: &roads, land: &Areas::default() };
    let parallel = drive(&[[20., -100.], [20., 100.]]);
    for (route, inside) in [(drive(&NORTH), true), (parallel, false)] {
        let works = Works::plan(std::slice::from_ref(&source), &route, true);
        let anchor = (0.8, 0.1);
        let over = Overhead { anchor, tunnels: works.tunnel_spans(), ..Default::default() };
        let decks = Decks::new(over.tunnels(anchor).into_iter());
        let rail = [Vec2::new(-20., 0.), Vec2::new(20., 0.)];
        let mut kept = vec![];
        decks.outside(rail, |range| kept.push(range));
        if inside {
            assert_eq!(kept.len(), 2);
            assert!(kept[0][1] < 0.4 && kept[1][0] > 0.6);
            assert!(!decks.cover(rail.map(|p| p + 210. * Vec2::Y)));
        } else {
            assert_eq!(kept, [[0., 1.]]);
        }
    }
}

#[test]
fn drift_towards_the_opposing_bore_keeps_our_tunnel() {
    let roads = [
        Road { structure: true, tunnel: true, oneway: true, ..road(&NORTH) },
        Road { structure: true, tunnel: true, oneway: true, ..road(&[[10., 200.], [10., -200.]]) },
    ];
    for (heading, centre, drift) in [(1., 0., 6.), (-1., 10., 4.)] {
        let route = drive(&[[drift, -100. * heading], [drift, 100. * heading]]);
        let works = plan(&[], &roads, &route);
        let ours = works.ours[0];
        assert_eq!(works.ours.len(), 1);
        assert_eq!(works.tubes[ours].line[0].x, centre);
        assert!(works.ridden(&route).iter().all(|&w| w == ours));
        let ahead = works.ahead(route[0].at, route[0].heading, 40., None);
        assert_eq!(ahead[0].x, centre);
        for (s, by) in route.iter().zip(works.astray(&route, |_| None)) {
            assert!(((s.at - by).x - centre).abs() <= 1.5);
        }
    }
}

#[test]
fn a_tunnel_approach_cannot_continue_against_traffic() {
    let approach = road(&[[0., -100.], [0., 0.]]);
    let exit = Road { oneway: true, structure: true, tunnel: true, ..road(&[[0., 200.], [0., 0.]]) };
    let works = plan(&[], &[approach, exit], &[]);
    let path = works.ahead(Vec2::new(0., -20.), Vec2::Y, 80., None);
    assert_eq!(path.last(), Some(&Vec2::ZERO));
}

#[test]
fn a_foot_nearby_is_the_foot_of_the_whole_line() {
    // Bends back on itself, with a piece of no length.
    let line = [[0., 0.], [40., 5.], [40., 5.], [60., 40.], [30., 50.], [5., 8.]].map(Vec2::from);
    let (mut near, mut far) = (0, 0);
    for i in 0..4000_u32 {
        let p = Vec2::new((i * 37 % 1000) as f32 * 0.1 - 20., (i * 91 % 977) as f32 * 0.09 - 20.);
        for reach in [1.5, 8.] {
            let whole = foot(p, &line).filter(|f| f.0 < reach).map(|(d, q, dir, _)| (d, q, dir));
            assert_eq!(foot_near(p, &line, reach), whole, "{p} within {reach}");
            if whole.is_some() { near += 1 } else { far += 1 }
        }
    }
    assert!(near > 500 && far > 500);
}

/// Times a plan where it costs the most, over and below each bridge of a city.
#[test]
#[ignore]
fn benchmark_plans() {
    use crate::render::layers::buildings_mesh::Plan;
    use std::time::Instant;
    let dir = std::env::var("FSDVIZ_TILES").unwrap();
    let mut plans: Vec<Plan> = std::fs::read_dir(dir).unwrap().filter_map(|f| {
        let path = f.unwrap().path();
        let id: Vec<u32> = path.file_stem()?.to_str()?.split('-').map(|n| n.parse().unwrap()).collect();
        Plan::decode(TileId { z: id[0] as u8, x: id[1], y: id[2] }, &std::fs::read(&path).unwrap())
    }).collect();
    let (mut runs, mut digest) = (vec![], 0_u64);
    plans.sort_by_key(|p| (p.tile.x, p.tile.y));
    for home in &plans {
        for way in home.bridges.iter().filter(|w| w.kind == Kind::Road && length(&w.line) > 40.) {
            let mid = way.line[way.line.len() / 2];
            let sources: Vec<Source> = plans.iter().filter(|p| p.tile.x.abs_diff(home.tile.x) < 2 && p.tile.y.abs_diff(home.tile.y) < 2).map(|plan| {
                let (e, n) = local_position(home.tile.center(), plan.tile.center());
                let (lo, hi) = tile_bounds(plan.tile);
                Source { offset: Vec2::new(e as f32, n as f32) - mid, bounds: [lo.into(), hi.into()], ways: &plan.bridges, roads: &plan.roads, land: &plan.land }
            }).collect();
            let (a, b) = (way.line[0] - mid, way.line[way.line.len() - 1] - mid);
            let out = (b - a).normalize_or_zero();
            let mut path = vec![a - out * 150.];
            path.extend(way.line.iter().map(|&p| p - mid));
            path.push(b + out * 150.);
            let route = along(&path, 0.);
            let start = Instant::now();
            let works = Works::plan(&sources, &route, true);
            let ms = start.elapsed().as_secs_f64() * 1000.;
            use std::hash::{Hash, Hasher};
            let mut h = std::hash::DefaultHasher::new();
            format!("{:?}{:?}{:?}{:?}", works.decks, works.ours, works.level, works.hollow.as_ref().map(|h| h.turn.clone())).hash(&mut h);
            for v in works.hollow.iter().flat_map(|h| h.depths().iter().flatten()) { v.to_bits().hash(&mut h); }
            digest = digest.wrapping_mul(31).wrapping_add(h.finish());
            runs.push((ms, home.tile, works.decks.len(), works.hollow.is_some(), works.streets.len(), works.tubes.len(), route.len()));
        }
    }
    runs.sort_by(|a, b| b.0.total_cmp(&a.0));
    eprintln!("digest {digest:016x}, total {:.0} ms", runs.iter().map(|r| r.0).sum::<f64>());
    eprintln!("{} plans, median {:.1} ms", runs.len(), runs[runs.len() / 2].0);
    for r in runs.iter().take(12) { eprintln!("{:.1} ms {} {} decks {} hollow {} streets {} tubes {} samples {}", r.0, r.1.x, r.1.y, r.2, r.3, r.4, r.5, r.6); }
}
