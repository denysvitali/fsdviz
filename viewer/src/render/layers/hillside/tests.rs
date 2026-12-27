use super::roads::WIDE;
use super::raised::carried;
use super::*;
use crate::analysis::geo::Registration;
use crate::analysis::pose::{pose_at, Poses};
use crate::analysis::route::{add_fix, geographic};
use crate::render::layers::buildings_mesh::Plan;
use crate::scenery::details::{Class, Nearby};
use crate::scenery::mvt::{Buildings, Footprint};
use crate::scenery::TileId;

/// Central Zurich.
fn place() -> TileId {
    TileId::containing(47.3769_f64.to_radians(), 8.5417_f64.to_radians(), 14)
}

/// Going north at 10 m/s, now at the middle of the tile.
fn frame() -> GeoFrame {
    frame_at(30.)
}

fn frame_at(time: f64) -> GeoFrame {
    let mut route = vec![];
    for i in 0..=300 {
        let (lat, lon) = geographic(place().center(), 0., f64::from(i) - 300.);
        add_fix(&mut route, f64::from(i) / 10., lat, lon, std::f32::consts::FRAC_PI_2);
    }
    Registration::default().at(&route, Poses::Gps(&route), pose_at(&route, time).as_ref(), time).unwrap()
}

fn relief(site: Site) -> Rc<Relief> {
    let mut draft = Draft::new(site);
    loop { match draft.step() { ControlFlow::Break(done) => return done, ControlFlow::Continue(more) => draft = more } }
}

/// Houses as boxes (min, max, height above ground of their underside).
fn plan(houses: &[([f32; 2], [f32; 2], f32)]) -> Plan {
    let side = place().width_m() as f32;
    let mut b = Buildings::default();
    for &(lo, hi, base) in houses {
        let uv = |e: f32, n: f32| [0.5 + e / side, 0.5 - n / side];
        let at = b.points.len();
        b.points.extend([uv(lo[0], hi[1]), uv(hi[0], hi[1]), uv(hi[0], lo[1]), uv(lo[0], lo[1])]);
        b.rings.push(at..at + 4);
        b.footprints.push(Footprint { rings: b.rings.len() - 1..b.rings.len(), height: base + 8., min_height: base, colour: None, design: Default::default() });
    }
    Plan::new(place(), &b)
}

/// A street along north through the anchor, on land `height` metres high
/// (east, north).
fn site(height: impl Fn(f32, f32) -> f32) -> (Site, (f64, f64)) {
    let mut plan = plan(&[]);
    plan.roads = vec![road(&[[0., -300.], [0., 300.]])];
    built(&frame(), &plan, height, north)
}

fn road(line: &[[f32; 2]]) -> crate::scenery::details::Road {
    super::street_map::network::tests::road(Class::Residential, false, line)
}

/// The map as drawn from `frame`, on the same land.
fn built(frame: &GeoFrame, plan: &Plan, height: impl Fn(f32, f32) -> f32, route: impl Fn((f64, f64)) -> Vec<Vec2>) -> (Site, (f64, f64)) {
    let mut map = StreetMap::default();
    map.update(frame, |_| vec![], street_map::loaded([plan]), &Nearby::default(), || true);
    let anchor = map.anchor().unwrap();
    let (e, n) = local_position(place().center(), anchor);
    let height = (0..WIDE * WIDE).map(|i| {
        let p = (Vec2::new((i % WIDE) as f32, (i / WIDE) as f32) + 0.5 - WIDE as f32 / 2.) * STEP;
        height(p.x + e as f32, p.y + n as f32)
    }).collect();
    let land = Land::new(height, ways(&map, anchor), route(anchor), [Vec2::ZERO, Vec2::Y]).surveyed().unwrap().raised();
    (Site::new(&map, Rc::new(land), &[]), anchor)
}

/// The highest ground there.
fn risen(height: impl Fn(f32, f32) -> f32) -> f32 {
    Field::new(&relief(site(height).0), &[], &[]).lift.into_iter().fold(0., f32::max)
}

/// The way we drive, as the car comes along the street: past the anchor
/// to the north.
fn north(anchor: (f64, f64)) -> Vec<Vec2> {
    let (e, n) = local_position(anchor, place().center());
    (-60..60).map(|k| Vec2::new(e as f32, n as f32 + 4. * k as f32)).collect()
}

fn lift(field: &Field, e: f32) -> f32 {
    field.at([e, 10.])
}

#[test]
fn a_street_that_climbs_raises_nothing() {
    // Eight percent, as the land beside it, on any datum.
    for datum in [0., 480.] {
        assert!(risen(|_, n| datum + 0.08 * n + 0.2 * (n * 0.9).sin()) < 0.05);
    }
    // Lower land stays level, and so does land of unknown height.
    assert!(risen(|e, _| 400. - 0.3 * e.abs()) < 0.05);
    assert!(risen(|e, _| if e.abs() < 8. { 400. } else { f32::NAN }) < 0.05);
}

#[test]
fn our_road_climbs_as_the_land_along_it_whatever_lies_beside() {
    // Eight percent, with a cutting on one side and its noise.
    let (site, _) = site(|e, n| 480. + 0.08 * n + 0.2 * (n * 0.9).sin() + if e > 12. { 5. } else { 0. });
    let mut hills = Hillside::default();
    hills.replace(place().center(), Field::new(&relief(site), &[], &[]));
    assert!(hills.climbed(Vec2::new(0., 50.)).abs() < 0.01);
    hills.ease(None);
    for n in [-90., -20., 0., 35., 100.] {
        assert!((hills.climbed(Vec2::new(0., n)) - 0.08 * n).abs() < 0.25, "{n}: {}", hills.climbed(Vec2::new(0., n)));
    }
    // The next field starts from there, also about another anchor.
    hills.replace(crate::analysis::route::geographic(place().center(), 0., 48.), Field::default());
    assert!((hills.climbed(Vec2::new(0., 12.)) - 0.08 * 60.).abs() < 0.3);
    hills.ease(None);
    assert_eq!(hills.climbed(Vec2::new(0., 12.)), 0.);
}

#[test]
fn a_terrace_rises_behind_the_footway_no_steeper_than_a_bank() {
    let terrace = |e: f32, n: f32| 400. + 0.05 * n + if e > 9. { 6. } else { 0. };
    let relief = relief(site(terrace).0);
    let field = Field::new(&relief, &[], &[]);
    // The road, its kerbs and the other side.
    for e in -40..=5 { assert_eq!(lift(&field, e as f32), 0., "{e}"); }
    let along: Vec<f32> = (0..60).map(|e| lift(&field, e as f32)).collect();
    // Gently near the kerb, where the tiles can be off.
    assert!(along.windows(2).enumerate().all(|(e, w)| w[1] >= w[0] - 1e-3 && w[1] - w[0] < if e < 6 { SLOPE } else { STEEP } + 0.05), "{along:?}");
    assert!((along[30] - 6.).abs() < 0.2 && along[10] < 4.);
    // A parked car on the bank stands on level ground.
    let parked = Field::new(&relief, &[], &[Level { at: Vec2::new(16., 10.), radius: 2. }]);
    assert!(lift(&field, 16.) > 4. && lift(&parked, 16.) < 0.4 && lift(&parked, 30.) > 5.5);
}

/// The pavement ends at the foot of the bank. Cells there are as wide as
/// the pavement, so their steps would show.
#[test]
fn a_bank_begins_in_a_line_along_a_street_that_runs_askew() {
    let across = Vec2::new(0.8, -0.6);
    for class in [Class::Residential, Class::Restricted] {
        let mut streets = plan(&[]);
        let mut lane = road(&[[-180., -240.], [180., 240.]]);
        lane.class = class;
        streets.roads.push(lane);
        // About the tile's centre, where the anchor is.
        let height = |e: f32, n: f32| if Vec2::new(e, n).dot(across) > 4. { 405. } else { 400. };
        let (site, _) = built(&frame(), &streets, height, |_| (-50..50).map(|k| across.perp() * 4. * k as f32).collect());
        let field = Field::new(&relief(site), &[], &[]);
        let foot: Vec<f32> = (-120..120).map(|k| {
            let on = -across.perp() * k as f32 * 0.5;
            (0..400).map(|d| d as f32 * 0.05).find(|&d| field.at((on + across * d).into()) > 0.3).unwrap()
        }).collect();
        let (lo, hi) = foot.iter().fold((f32::MAX, 0_f32), |(a, b), &d| (a.min(d), b.max(d)));
        assert!(hi - lo < 0.45, "{class:?} {lo}..{hi}");
    }
}

#[test]
fn a_bank_is_high_before_there_are_any_wall_returns() {
    let base = relief(site(|e, _| if e > 6. { 404. } else { 400. }).0);
    let mut hills = Hillside::default();
    hills.replace((0., 0.), Field::new(&base, &[], &[]));
    assert!(hills.bank(Vec2::new(6., 0.), Vec2::X));
    assert!(!hills.bank(Vec2::ZERO, Vec2::X));
    hills.ease(None);
    let p = [9.15, 0.54];
    let here = hills.at(p);
    hills.replace((0., 0.), Field::new(&base, &[], &[]));
    assert!((hills.at(p) - here).abs() < 1e-5);
    for _ in 0..50 {
        hills.ease(Some(1. / 60.));
        assert!((hills.at(p) - here).abs() < 1e-5);
    }
}

#[test]
fn changing_a_wall_never_raises_the_same_pavement_into_a_bank() {
    let relief = relief(site(|e, _| if e > 2. { 408. } else { 400. }).0);
    let edges = |height: f32| -> Vec<Edge> {
        (0..SIZE * SIZE).filter(|&i| centre(i).length() < 30.)
            .map(|cell| Edge { cell, past: (centre(cell).x - 1.).clamp(-4., 4.), height }).collect()
    };
    let ground = Field::new(&relief, &[], &[]);
    let pavement = cell(Vec2::new(4., 0.)).unwrap();
    assert_eq!(ground.lift[pavement], 0.);
    assert!(relief.rise[pavement] > 5.);
    for height in [0.1, 1.6, 0.7, 2., 1.5, 0.] {
        let field = Field::new(&relief, &edges(height), &[]);
        assert_eq!(field.lift[pavement], 0.);
    }
}

#[test]
fn a_shared_drive_keeps_its_yards_level_without_inventing_a_footway() {
    let mut streets = plan(&[]);
    let mut lane = road(&[[0., -300.], [0., 300.]]);
    lane.class = Class::Restricted;
    streets.roads.push(lane);
    let (site, _) = built(&frame(), &streets, |e, _| if e > 2. { 406. } else { 400. }, north);
    let yard = cell(Vec2::new(5., 0.)).unwrap();
    assert!(site.beyond[yard] > 0. && site.beyond[yard] < Site::RIM);
    let survey = relief(site);
    let before = Field::new(&survey, &[], &[]);
    assert_eq!(before.lift[yard], 0.);
    assert!(lift(&before, 15.) > 3.);
    for height in [0., 0.7, 2., 1.5, 0.1] {
        let after = Field::new(&survey, &[Edge { cell: yard, past: 2.6, height }], &[]);
        assert_eq!(after.lift[yard], before.lift[yard]);
    }
}

#[test]
fn a_kerb_crossing_the_edge_of_the_mask_leaves_the_terrace_in_place() {
    let relief = relief(site(|e, _| if e > 6. { 405. } else { 400. }).0);
    let cell = cell(Vec2::new(11., 0.)).unwrap();
    let high = relief.lift[cell];
    assert!(high > 2.);
    for past in [4., 3.93, 3.87, 3.8, 3.93, 4.] {
        for height in [0., 0.1, 1.5, 1.9] {
            let field = Field::new(&relief, &[Edge { cell, past, height }], &[]);
            assert!((field.lift[cell] - high).abs() < 0.08, "{past} {height}");
        }
    }
}

#[test]
fn the_ground_steps_up_behind_a_measured_wall_only() {
    let relief = relief(site(|e, _| if e > 6. { 404. } else { 400. }).0);
    let edges = |height: f32| -> Vec<Edge> {
        (0..SIZE * SIZE).filter(|&i| centre(i).length() < 30.).map(|cell| Edge { cell, past: (centre(cell).x - 6.).clamp(-4., 4.), height }).collect()
    };
    let [bare, low, wall] = [0.1, 0.7, 1.9].map(|h| Field::new(&relief, &edges(h), &[]));
    // The 1.5 m sensor ceiling rounds up in the 8-bit verge mask.
    // Alternating between open railings and a kerb must never lift
    // the same bank, even away from the protected roadway.
    let rail = Field::new(&relief, &edges(191. / 127.), &[]);
    assert_eq!(rail.lift, bare.lift);
    for e in [0., 3., 5., 6.] { assert_eq!((lift(&wall, e), lift(&bare, e)), (0., 0.), "{e}"); }
    assert!(lift(&wall, 9.) > 3. && lift(&bare, 9.) < 1., "{} {}", lift(&wall, 9.), lift(&bare, 9.));
    assert!(lift(&low, 9.) < 1., "{}", lift(&low, 9.));
    assert!((lift(&wall, 14.) - 4.).abs() < 0.2);
    let mut hills = Hillside::default();
    hills.replace((0., 0.), wall);
    hills.ease(None);
    assert!((hills.land([8., 0.]) - 4.).abs() < 0.1 && hills.land([3., 0.]) == 0.);
}

/// The land with more roads (east, north) beside our street.
fn beside(roads: &[&[[f32; 2]]], height: impl Fn(f32, f32) -> f32) -> (Site, (f64, f64)) {
    let mut plan = plan(&[]);
    plan.roads = std::iter::once(&[[0., -300.], [0., 300.]][..]).chain(roads.iter().copied()).map(road).collect();
    built(&frame(), &plan, height, north)
}

#[test]
fn a_road_on_the_terrace_above_ours_is_level_and_carried() {
    // It climbs away from ours, on land that also leans to the west.
    let (site, _) = beside(&[&[[24., -300.], [24., 300.]]], |e, n| 400. + smoothstep(e, 8., 20.) * (5. + 0.02 * n + 0.1 * (e - 24.)));
    let field = Field::new(&relief(site), &[], &[]);
    for n in [-60., 0., 60.] {
        let across: Vec<f32> = (0..=40).map(|e| field.at([e as f32, n])).collect();
        assert!(across[..=4].iter().all(|&h| h == 0.), "{across:?}");
        let up = 5. + 0.02 * n;
        assert!(across[21..=27].iter().all(|h| (h - up).abs() < 0.25), "{n}: {across:?}");
        assert!(across.windows(2).all(|w| (w[1] - w[0]).abs() < 1.), "{across:?}");
    }
    assert!(field.carries(Vec2::new(24., 0.)) && !field.carries(Vec2::ZERO) && !field.carries(Vec2::new(14., 0.)));
    // Whatever drives up there doesn't press the road down.
    let relief = field.relief.unwrap();
    let spot = Field::new(&relief, &[], &[Level { at: Vec2::new(24., 0.), radius: 2. }]);
    assert!((spot.at([24., 0.]) - 5.).abs() < 0.25);
}

/// A cutting too steep for a bank gets a wall along the footway, in a line.
#[test]
fn a_wall_holds_what_a_bank_cannot() {
    let walls = |rise: f32| {
        let (site, _) = site(move |e, _| if e > 4. { 400. + rise } else { 400. });
        Field::new(&relief(site), &[], &[]).cuts().to_vec()
    };
    // Banks do for what the tiles know: they are a metre or two off.
    assert!(walls(1.5).is_empty());
    // A road right above ours does need one.
    let (site, _) = beside(&[&[[11.5, -300.], [11.5, 300.]]], |e, _| if e > 6. { 406. } else { 400. });
    let terrain = relief(site);
    let before = Field::new(&terrain, &[], &[]);
    let held = before.cuts();
    // A later observation flattens the local field. The inferred cut
    // still belongs to the same road, in the same place.
    let after = Field::new(&terrain, &[], &[Level { at: Vec2::new(6., 0.), radius: 4. }]);
    assert!(std::ptr::eq(held, after.cuts()));
    let ours: Vec<_> = held.iter().filter(|w| w.foot[0].x.abs() < 8.).collect();
    assert!(ours.len() > 60, "{}", ours.len());
    let (lo, hi) = ours.iter().flat_map(|w| w.foot).fold((f32::MAX, 0_f32), |(a, b), p| (a.min(p.x), b.max(p.x)));
    assert!(lo > 3.5 && hi - lo < 1.3, "{lo}..{hi}");
}

/// No room for a bank, and no wall seen yet.
#[test]
fn a_road_right_above_ours_keeps_its_height_and_ours_stays_down() {
    let (site, _) = beside(&[&[[9.5, -300.], [9.5, 300.]]], |e, _| if e > 5.5 { 405.5 } else { 400. });
    let field = Field::new(&relief(site), &[], &[]);
    for e in -35..=35 { assert_eq!(lift(&field, e as f32 * 0.1), 0., "{e}"); }
    for e in [8., 9.5, 11.] { assert!((lift(&field, e) - 5.5).abs() < 0.3, "{e}: {}", lift(&field, e)); }
}

/// The map may pave more than there is room for: up to a wall and past it.
#[test]
fn a_wall_on_the_mapped_road_knows_the_hill_behind_it_and_our_way_stays_down() {
    let (site, _) = site(|e, _| if e > 2. { 406. } else { 400. });
    let wall: Vec<Edge> = (-20..=20).flat_map(|n| (0..5).map(move |k| (2.2 + k as f32 * STEP, n as f32 * STEP)))
        .map(|(e, n)| Edge { cell: cell(Vec2::new(e, n)).unwrap(), past: e - 1.2, height: 2. }).collect();
    let relief = relief(site);
    let field = Field::new(&relief, &wall, &[]);
    for e in -30..=30 { assert_eq!(lift(&field, e as f32 * 0.1), 0., "{e}"); }
    // The wall is drawn as high as the land behind it.
    assert!(between(&relief.rise, [4., 0.]) > 5.);
}

/// Only the ground about what was seen is shaped again.
#[test]
fn what_was_seen_changes_nothing_farther_off() {
    let (site, _) = site(|e, n| 400. + if (6. ..100.).contains(&e) { 12. + 0.02 * n } else { 0. });
    let relief = relief(site);
    let wall: Vec<Edge> = (-10..=10).map(|n| Edge { cell: cell(Vec2::new(6.8, n as f32 * STEP)).unwrap(), past: 2.5, height: 3. }).collect();
    // Nothing rises there anyway, but now all of the field is.
    let far = [[-185., -185.], [185., 185.]].map(|at| Level { at: at.into(), radius: 1. });
    let (near, all) = (Field::new(&relief, &wall, &[]), Field::new(&relief, &wall, &far));
    assert!(near.differs(&Field::new(&relief, &[], &[])));
    for (i, (a, b)) in near.lift.iter().zip(&all.lift).enumerate() { assert!((a - b).abs() < 0.01, "{}: {a} {b}", centre(i)); }
}

#[test]
fn between_two_roads_as_near_the_lower_one_counts() {
    let mut road = vec![f32::NAN; SIZE * SIZE];
    let at = |x: usize, y: usize| y * SIZE + x;
    (road[at(97, 100)], road[at(103, 100)], road[at(100, 104)]) = (6., 2., 0.);
    assert_eq!([at(100, 100), at(97, 100), at(98, 100), at(100, 103)].map(|i| nearest(&road, i)), [2., 6., 6., 0.]);
}

#[test]
fn a_side_street_climbs_from_where_it_leaves_ours() {
    let (site, _) = beside(&[&[[0., 10.], [120., 10.]]], |e, _| 400. + 0.1 * e.max(0.));
    let field = Field::new(&relief(site), &[], &[]);
    let up: Vec<f32> = (0..=100).map(|e| lift(&field, e as f32)).collect();
    assert!(up[..4].iter().all(|&h| h == 0.) && (up[60] - 6.).abs() < 0.3, "{up:?}");
    assert!(up.windows(2).all(|w| w[1] >= w[0] - 0.02 && w[1] - w[0] < 0.3), "{up:?}");
}

/// The terrain under a bridge is the valley's. The town on either side
/// lies as high as the bridge, not on a mountain.
#[test]
fn a_bridge_we_drive_over_does_not_lower_our_road() {
    let valley = |_: f32, n: f32| if (-40. ..60.).contains(&n) { 385. } else { 400. };
    let mut plan = plan(&[]);
    plan.roads = [[-300., -40.], [-40., 60.], [60., 300.]].map(|[a, b]| road(&[[0., a], [0., b]])).into();
    plan.roads.push(road(&[[30., -300.], [30., 300.]]));
    plan.roads[1].structure = true;
    let (site, _) = built(&frame(), &plan, valley, north);
    let field = Field::new(&relief(site), &[], &[]);
    let most = field.lift.iter().fold(0_f32, |a, &b| a.max(b));
    assert!(most < 0.05, "{most}");
}

/// A loop leads up to the bridge over the road it began on.
#[test]
fn a_road_we_pass_under_now_and_over_later_has_no_hump() {
    let mut plan = plan(&[]);
    let lines: [&[[f32; 2]]; 4] = [&[[0., -300.], [0., 150.]], &[[0., 150.], [150., 150.], [150., 0.], [40., 0.]], &[[40., 0.], [-40., 0.]], &[[-40., 0.], [-300., 0.]]];
    plan.roads = lines.map(road).into();
    plan.roads[2].structure = true;
    // Up to 7 m on the way around, and the survey shows the road below.
    let land = |e: f32, n: f32| 400. + if e.abs() > 30. && n.abs() < 25. { 7. } else { 7. * smoothstep(e, 0., 140.) };
    let route = |anchor| {
        let (e, n) = local_position(anchor, place().center());
        let line: Vec<Vec2> = lines.iter().flat_map(|l| l.windows(2)).map(|w| [w[0], w[1]].map(Vec2::from)).flat_map(|w| {
            let steps = (w[0].distance(w[1]) / 4.).ceil() as usize;
            (0..steps).map(move |k| w[0].lerp(w[1], k as f32 / steps as f32))
        }).collect();
        line.into_iter().map(|p| p + Vec2::new(e as f32, n as f32)).collect()
    };
    let (site, _) = built(&frame(), &plan, land, route);
    let climb = site.land.climb();
    // Along north through the anchor.
    for k in 0..41 { let up = climb[(FINE / 2 - 20 + k) * FINE + FINE / 2]; assert!(up.abs() < 0.8, "{k}: {up}"); }
}

/// A hill above us, with a street on it that crosses.
#[test]
fn nothing_comes_down_into_a_tunnel() {
    let hill = |_: f32, n: f32| if (-90. ..90.).contains(&n) { 415. } else { 400. };
    let mut plan = plan(&[]);
    plan.roads = [[-300., -100.], [-100., 100.], [100., 300.]].map(|[a, b]| road(&[[0., a], [0., b]])).into();
    plan.roads.push(road(&[[-150., 0.], [150., 0.]]));
    (plan.roads[1].structure, plan.roads[1].tunnel) = (true, true);
    let (site, anchor) = built(&frame(), &plan, hill, north);
    let field = Field::new(&relief(site), &[], &[]);
    let (e, n) = local_position(anchor, place().center());
    let at = |x: f32, y: f32| field.at([x + e as f32, y + n as f32]);
    // From wall to wall, and the hill beyond them.
    for y in -80..=80 { for x in -11..=11 { assert_eq!(at(0.5 * x as f32, y as f32), 0., "{x} {y}"); } }
    assert!(at(40., 0.) > 10.);
}

/// The two carriageways of a motorway, ours along north and the other to the west.
fn motorway(height: impl Fn(f32, f32) -> f32) -> Field {
    let mut plan = plan(&[]);
    plan.roads = [0., -11.6].map(|e| street_map::network::tests::road(Class::Motorway, true, &[[e, -330.], [e, 330.]])).into();
    Field::new(&relief(built(&frame(), &plan, height, north).0), &[], &[])
}

/// The survey shows the slope below it, and a bench for the other half.
#[test]
fn half_a_viaduct_on_a_hillside_is_as_high_as_the_other_carriageway() {
    let bench = |e: f32| if e < -18. { 6. - 0.5 * (e + 18.) } else if e < -5. { 6. } else { 6. - 0.45 * (e + 5.) };
    let field = motorway(|e, _| 400. + bench(e));
    for e in -17..=5 { assert!(lift(&field, e as f32) < 0.1, "{e}: {}", lift(&field, e as f32)); }
    assert!(lift(&field, -45.) > 8.);
}

/// It can still be in a tunnel, with the survey on its roof.
#[test]
fn there_is_no_room_for_a_hill_between_two_carriageways() {
    let field = motorway(|e, _| if e < -5.8 { 409. } else { 400. });
    for e in -17..=5 { assert!(lift(&field, e as f32) < 0.3, "{e}: {}", lift(&field, e as f32)); }
    assert!(lift(&field, -45.) > 7.);
}

/// GPS is off by 25 m under a mountain, right below a street on it.
#[test]
fn a_position_astray_in_a_tunnel_does_not_climb_the_mountain() {
    let mountain = |_: f32, n: f32| 400. + 90. * smoothstep(n.abs(), 200., 80.);
    let mut plan = plan(&[]);
    plan.roads = [[-330., -200.], [-200., 200.], [200., 330.]].map(|[a, b]| road(&[[0., a], [0., b]])).into();
    plan.roads.push(road(&[[26., -40.], [26., 40.]]));
    (plan.roads[1].structure, plan.roads[1].tunnel) = (true, true);
    let astray = |anchor| north(anchor).into_iter().map(|p| p + Vec2::X * 25. * smoothstep(p.y.abs(), 180., 100.)).collect();
    let (site, anchor) = built(&frame(), &plan, mountain, astray);
    let (e, n) = local_position(anchor, place().center());
    let by = Vec2::new(e as f32, n as f32);
    let climb = site.land.climb();
    let at = |p: Vec2| { let i = (p / SPACING + (FINE / 2) as f32).round(); climb[i.y as usize * FINE + i.x as usize] };
    for n in (-300..=300).step_by(20) { assert!(at(Vec2::new(0., n as f32)).abs() < 2., "{n}: {}", at(Vec2::new(0., n as f32))); }
    let field = Field::new(&relief(site), &[], &[]);
    for e in -4..=4 { assert_eq!(field.at((Vec2::new(25. + e as f32, 0.) + by).into()), 0.); }
}

/// Streets above end over the tunnel, one of them right where the known way
/// does. On the map that looks like a fork.
#[test]
fn the_way_on_through_a_tunnel_does_not_turn_up_into_a_street_above() {
    let mountain = |_: f32, n: f32| 400. + 90. * smoothstep(n, 60., 160.);
    let mut plan = plan(&[]);
    plan.roads = [[-330., 50.], [50., 330.]].map(|[a, b]| road(&[[0., a], [0., b]])).into();
    (plan.roads[1].structure, plan.roads[1].tunnel) = (true, true);
    // In two pieces, and the street's end right above the joint.
    plan.roads[1].line = vec![[0., 50.], [0., 180.]];
    plan.roads.push(crate::scenery::details::Road { line: vec![[0., 180.], [-40., 330.]], ..plan.roads[1].clone() });
    plan.roads.push(road(&[[0.5, 180.], [0.5, 330.]]));
    plan.roads.push(road(&[[2., 92.], [2., 330.]]));
    let (site, anchor) = built(&frame(), &plan, mountain, |anchor| north(anchor).into_iter().filter(|p| p.y < 100.).map(|p| p + 1.5 * Vec2::X).collect());
    let (e, n) = local_position(anchor, place().center());
    let climb = site.land.climb();
    let at = |y: f32| { let i = ((Vec2::new(0., y) + Vec2::new(e as f32, n as f32)) / SPACING + (FINE / 2) as f32).round(); climb[i.y as usize * FINE + i.x as usize] };
    for y in (-100..=100).step_by(20) { assert!((at(y as f32) - at(-100.)).abs() < 1., "{y}: {}", at(y as f32)); }
}

/// The raised ground ends some 190 m from the anchor, and comes down before.
#[test]
fn no_house_stands_higher_than_the_ground_drawn_around_it() {
    let (site, anchor) = site(|e, _| 400. + (e - 20.).clamp(0., 60.) * 0.5);
    let land = site.land.clone();
    let field = Field::new(&relief(site), &[], &[]);
    let (e, n) = local_position(anchor, place().center());
    let by = Vec2::new(e as f32, n as f32);
    let ats: Vec<f32> = (6..32).map(|k| k as f32 * 10.).collect();
    let houses = plan(&ats.iter().map(|&e| ([e, 0.], [e + 9., 9.], 0.)).collect::<Vec<_>>());
    for (id, e) in ats.iter().enumerate() {
        let (stand, ground) = (land.stand(&houses, id as u32, by), field.at((Vec2::new(e + 4.5, 4.5) + by).into()));
        assert!((stand - ground).abs() < 5., "{e}: {stand} on {ground}");
        assert!(*e < 200. || stand == 0., "{e}: {stand}");
    }
}

#[test]
fn houses_stand_level_on_their_terrace_and_the_street_front_stays_down() {
    let hill = |e: f32, _: f32| 400. + (e - 8.).clamp(0., 40.) * 0.5;
    let (site, anchor) = site(hill);
    let land = site.land.clone();
    let field = Field::new(&relief(site), &[], &[]);
    let plan = plan(&[
        ([20., 0.], [32., 12.], 0.),
        ([22., 2.], [28., 8.], 6.),  // a tower on it
        ([3.6, -30.], [16., -18.], 0.), // at the kerb
        ([-30., 0.], [-14., 12.], 0.),
    ]);
    let mut hills = Hillside::default();
    // Known ahead of time, they are the same.
    let mut ahead = Raised::default();
    hills.coming = Some((anchor, land));
    while ahead.prepare(&hills, &plan) {}
    let known = ahead.next.as_ref().unwrap().1.clone();
    hills.replace(anchor, field);
    let mut raised = Raised::default();
    assert!(raised.follow(&hills, &plan) && !raised.follow(&hills, &plan));
    assert_eq!(raised.parts.iter().map(|p| p[1]).collect::<Vec<_>>(), known);
    let heights = |raised: &Raised| {
        let mut bytes = [0; 16];
        raised.texels(&mut bytes);
        [3, 7, 11, 15].map(|i| (f32::from(bytes[i]) - 105.) / 7.5)
    };
    // They rise with the ground.
    assert_eq!(heights(&raised), [0.; 4]);
    hills.ease(None);
    raised.follow(&hills, &plan);
    let [house, tower, front, across] = heights(&raised);
    assert!((house - 8.1).abs() < 0.6 && tower == house, "{house} {tower}");
    assert_eq!((front, across), (0., 0.));
    assert!((raised.reach()[1] - house).abs() < 0.1);
}

/// A house on a slope halfway between a low and a high street: which one
/// is nearer is a matter of centimetres.
#[test]
fn a_house_stands_as_high_wherever_the_map_was_drawn_from() {
    let house = plan(&[([30., -46.], [42., -34.], 0.)]);
    let mut streets = plan(&[]);
    streets.roads = [-60., -20.].map(|n| road(&[[-300., n], [300., n]])).into();
    let stood: Vec<f32> = (0..12).map(|k| {
        let (site, anchor) = built(&frame_at(18. + f64::from(k) * 0.37), &streets, |_, n| 400. + 0.3 * (n + 60.).clamp(0., 40.), north);
        let (e, n) = local_position(anchor, place().center());
        carried(&house, |id| site.land.stand(&house, id, Vec2::new(e as f32, n as f32)))[0]
    }).collect();
    assert!(stood.iter().all(|h| (h - stood[0]).abs() < 0.05), "{stood:?}");
}

/// What each step costs that has a frame to itself, in a dense town on a
/// slope. WebAssembly takes about twice as long. Run in release:
/// `cargo test --release --features native --lib relief_cost -- --ignored --nocapture`.
#[test]
#[ignore = "measures"]
fn relief_cost() {
    let hill = |e: f32, n: f32| 400. + 0.12 * e + 4. * (e * 0.02).sin() * (n * 0.015).cos();
    let houses: Vec<_> = (-15..15).flat_map(|i| (-15..15).map(move |j| {
        let at = [i as f32 * 25. + 6., j as f32 * 25. + 6.];
        (at, at.map(|v| v + 13.), 0.)
    })).collect();
    let mut town = plan(&houses);
    town.roads = (-7..=7).flat_map(|k| [[[k as f32 * 50., -360.], [k as f32 * 50., 360.]], [[-360., k as f32 * 50.], [360., k as f32 * 50.]]]).map(|l| road(&l)).collect();
    let mut map = StreetMap::default();
    map.update(&frame(), |_| vec![], street_map::loaded([&town]), &Nearby::default(), || true);
    let anchor = map.anchor().unwrap();
    let height: Vec<f32> = (0..WIDE * WIDE).map(|i| hill((i % WIDE) as f32 * STEP, (i / WIDE) as f32 * STEP)).collect();
    let seen: Vec<Edge> = near(Vec2::ZERO, 46.).map(|cell| Edge { cell, past: centre(cell).x - 5., height: 1.4 }).collect();
    let mut best = ["places", "survey", "roads", "site", "rows", "", "", "", "support", "banks", "field", "houses"].map(|name| (name, f64::MAX));
    for _ in 0..5 {
        let mut spent = vec![];
        let mut clock = std::time::Instant::now();
        let mut lap = || { spent.push(clock.elapsed().as_secs_f64() * 1000.); clock = std::time::Instant::now(); };
        let land = Land::new(height.clone(), ways(&map, anchor), north(anchor), [Vec2::ZERO, Vec2::Y]);
        lap();
        let land = land.surveyed().unwrap();
        lap();
        let land = Rc::new(land.raised());
        lap();
        let site = Site::new(&map, land.clone(), &[]);
        lap();
        let mut draft = Draft::new(site);
        let relief = loop {
            let done = draft.step();
            lap();
            match done { ControlFlow::Break(done) => break done, ControlFlow::Continue(more) => draft = more }
        };
        let field = Field::new(&relief, &seen, &[]);
        lap();
        let mut hills = Hillside::default();
        hills.replace(anchor, field);
        Raised::default().follow(&hills, &town);
        lap();
        for (b, s) in best.iter_mut().zip(spent) { b.1 = b.1.min(s); }
    }
    for (name, ms) in best { println!("{name:>7} {ms:6.2} ms"); }
}

#[test]
fn a_new_field_takes_over_where_the_old_one_stood() {
    let geo = frame();
    let (site, anchor) = site(|e, _| 400. + if e > 12. { 5. } else { 0. });
    let field = Field::new(&relief(site), &[], &[]);
    let mut hills = Hillside::default();
    assert!(hills.flat());
    hills.replace(anchor, field.clone());
    assert!(!hills.flat() && hills.at([40., 0.]) == 0.);
    while hills.ease(Some(0.1)) {}
    let shown = hills.at([40., 0.]);
    assert!((shown - 5.).abs() < 0.1);
    // The same land about another anchor, 30 m to the north.
    let next = geographic(anchor, 0., 30.);
    hills.replace(next, field);
    assert!((hills.at([40., -30.]) - shown).abs() < 0.1);
    // Scene to texture: 40 m to the right of the car, which drives north.
    let rows = hills.placement(&geo, 1.);
    let p = geo.enu_to_scene(next).transform_point3(glam::Vec3::new(40., 0., 0.));
    let [u, v] = rows.map(|m| m[0] * p.x + m[1] * p.z + m[2]);
    assert!((u - 0.5 - 40. / SPAN).abs() < 1e-4 && (v - 0.5).abs() < 1e-4 && rows[0][3] == 1. && rows[1][3] == 0.);
    let quad = |x: f32| [[x, -20.], [x + 9., -20.], [x + 9., -11.], [x, -11.]];
    let inv = geo.enu_to_scene(hills.anchor).inverse();
    assert!(hills.raises(&inv, &quad(40.)) && !hills.raises(&inv, &quad(-90.)));
    // Off again, it sinks and is gone.
    hills.replace(next, Field::default());
    assert!(!hills.flat() && hills.at([40., 0.]) > 4.9);
    while hills.ease(Some(0.1)) {}
    assert!(hills.flat() && hills.at([40., 0.]) == 0.);
}
