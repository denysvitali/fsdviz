use super::*;
use crate::render::layers::street_map::{NEAR, STEP};

fn square(low: f32, high: f32) -> Vec<[f32; 2]> {
    vec![[low, low], [high, low], [high, high], [low, high]]
}

fn areas(points: Vec<[f32; 2]>, surface: Surface) -> Areas {
    let rings: Vec<_> = (0..points.len().div_ceil(4)).map(|i| i * 4..((i + 1) * 4).min(points.len())).collect();
    Areas { points, patches: vec![Patch::new(0..rings.len(), surface)], rings, tracks: vec![] }
}

#[test]
fn diagonal_and_flat_borders_have_fractional_coverage() {
    let areas = areas(vec![[0., 0.25], [4., 0.25], [0., 4.25]], Surface::Water);
    let mut painter = Painter::new(NEAR, Land::default());
    painter.cover(&areas, |p| p);
    let land = painter.land;
    let water = |i: usize| land.kinds[i][3];
    assert_eq!([1, SIZE + 1, SIZE + 2, SIZE + 3, SIZE + 4].map(water), [191, 255, 183, 8, 0]);
    assert_eq!(land.cover[SIZE + 1][..3], style(Surface::Water).0);
}

/// Its light comes from the sky it mirrors (`water_lit`).
#[test]
fn water_is_darker_than_any_land() {
    let light = |s: Surface| style(s).0.iter().map(|&v| u32::from(v)).sum::<u32>();
    let land = [Surface::Railway, Surface::Wood, Surface::Scrub, Surface::Asphalt, Surface::Paving, Surface::Ballast];
    assert!(land.into_iter().all(|s| light(s) > 2 * light(Surface::Water)));
}

#[test]
fn clipped_lake_leaves_island_and_outside_unpainted() {
    let mut points = square(-3., 9.);
    points.extend(square(3., 6.));
    let areas = areas(points, Surface::Water);
    let mut painter = Painter::new(NEAR, Land::default());
    painter.cover(&areas, |p| p);
    let land = painter.land;
    assert_eq!([0, 4 * SIZE + 5, 4 * SIZE + 6, 9].map(|i| land.kinds[i]), [WET, GREEN, WET, GREEN]);
    let mut limited = Painter::new(NEAR, land);
    limited.crossings = 1;
    limited.cover(&areas, |p| p);
    assert!(limited.land.kinds.iter().all(|&k| k == GREEN));
}

#[test]
fn farms_keep_their_meadow_and_town_blocks_are_paved() {
    let paint = |step: usize, zone: Option<Surface>| {
        let mut painter = Painter::new(NEAR, Land::default());
        if let Some(zone) = zone {
            painter.zones(&areas(square(0., SIZE as f32), zone), |p| p);
        }
        for i in (0..SIZE).step_by(step) {
            for j in (0..SIZE).step_by(step) {
                let (x, y) = (i as f32, j as f32);
                painter.roof(&[[x, y], [x + 14., y], [x + 14., y + 14.], [x, y + 14.]], std::slice::from_ref(&(0..4)), |p| p);
            }
        }
        painter.settle();
        painter.land
    };
    // Midway between four houses near the centre of the grid.
    let between = |step: usize| {
        let k = SIZE / 2 / step * step + 14 + (step - 14) / 2;
        k * SIZE + k
    };
    let farm = paint(256, None);
    assert_eq!(farm.kinds[between(256)], GREEN);
    assert!(farm.cover[between(256)][3] < 20);
    let suburb = paint(40, Some(Surface::Residential));
    assert!(suburb.kinds[between(40)][0] > 200 && suburb.cover[between(40)][3] > 200);
    let centre = paint(20, Some(Surface::Commercial));
    assert!(centre.kinds[between(20)][1] > 230);
}

#[test]
fn a_lone_house_leaves_a_trace_of_town_without_paving() {
    let mut painter = Painter::new(NEAR, Land::default());
    let (a, b) = (SIZE as f32 / 2., SIZE as f32 / 2. + 14.);
    painter.roof(&[[a, a], [b, a], [b, b], [a, b]], std::slice::from_ref(&(0..4)), |p| p);
    painter.settle();
    let at = |metres: usize| (SIZE / 2 + 7) * SIZE + SIZE / 2 + 14 + metres * 4 / 3;
    assert_eq!([20, 40, 55, 75].map(|m| painter.land.cover[at(m)][3]), [1, 1, 1, 0]);
    assert!([20, 40, 55].iter().all(|&m| painter.land.kinds[at(m)] == GREEN));
}

#[test]
fn parking_aisles_open_onto_paving_but_leave_grass_and_the_next_street_alone() {
    let aisle = Segment { a: Vec2::new(-30., 0.), b: Vec2::new(30., 0.), half: 2.1, ends: [false; 2], structure: false, class: Class::Service };
    let shift = Vec2::new(0., 9.);
    let street = Segment { a: aisle.a + shift, b: aisle.b + shift, class: Class::Residential, ..aisle };
    let segments = [aisle, street];
    let mut roads = vec![0; SIZE * SIZE];
    raster::draw(&segments, &mut roads, &mut { MAX_WORK });
    let at = |row| (SIZE / 2 + row) * SIZE + SIZE / 2;
    let mut painter = Painter::new(NEAR, Land::default());
    painter.land.kinds.fill(PAVED);
    painter.land.kinds[at(4)] = GREEN;
    painter.aisles(&segments, &roads, &mut { MAX_WORK });
    assert_eq!([3, 4, 5, 7, 9].map(|row| painter.land.kinds[at(row)]), [TAR, GREEN, TAR, PAVED, PAVED]);

    painter.zones(&areas(square(0., SIZE as f32), Surface::Commercial), |p| p);
    let bay = at(0) - 9 * SIZE;
    painter.land.kinds[bay] = GREEN;
    painter.aisles(&segments, &roads, &mut { MAX_WORK });
    assert_eq!(painter.land.kinds[bay], TAR);
    assert_eq!(painter.land.kinds[at(4)], TAR);
    assert_eq!(painter.land.kinds[at(7)], PAVED);
    painter.cover(&areas(square(0., SIZE as f32), Surface::Grass), |p| p);
    assert_eq!(painter.land.kinds[at(4)], GREEN);
}

#[test]
fn only_close_roofs_reach_their_shared_drive_and_mapped_grass_still_wins() {
    let lane = Segment { a: Vec2::new(-50., 0.), b: Vec2::new(50., 0.), half: 2.5, ends: [false; 2], structure: false, class: Class::Restricted };
    let mut roads = vec![0; SIZE * SIZE];
    raster::draw(&[lane], &mut roads, &mut { MAX_WORK });
    let mut painter = Painter::new(NEAR, Land::default());
    for edge in [5., -21.] {
        let roof = [[-6., edge], [6., edge], [6., edge + 8.], [-6., edge + 8.]];
        painter.roof(&roof, std::slice::from_ref(&(0..roof.len())), |p| NEAR.place(p));
    }
    painter.settle();
    let sample = |x, y| NEAR.index(y) * SIZE + NEAR.index(x);
    let yard = sample(0., 3.);
    assert_eq!(painter.land.kinds[yard], GREEN);
    painter.aisles(&[lane], &roads, &mut { MAX_WORK });
    assert_eq!(painter.land.kinds[yard], PAVED);
    assert_eq!(painter.land.kinds[sample(0., 1.)], PAVED);
    assert_eq!(painter.land.kinds[sample(0., -1.)], GREEN);
    assert_eq!(painter.land.kinds[sample(0., -3.)], GREEN);
    assert_eq!(painter.land.kinds[sample(15., 3.)], GREEN);
    painter.cover(&areas(square(0., SIZE as f32), Surface::Grass), |p| p);
    assert_eq!(painter.land.kinds[yard], GREEN);
}

#[test]
fn join_close_garages_but_leave_the_garden_between_houses() {
    let lane = Segment { a: Vec2::new(-50., 0.), b: Vec2::new(50., 0.), half: 2.5, ends: [false; 2], structure: false, class: Class::Restricted };
    let mut roads = vec![0; SIZE * SIZE];
    raster::draw(&[lane], &mut roads, &mut { MAX_WORK });
    let mut painter = Painter::new(NEAR, Land::default());
    for x in [-17., 0., 24.] {
        let roof = [[x - 6., 5.], [x + 6., 5.], [x + 6., 13.], [x - 6., 13.]];
        painter.roof(&roof, std::slice::from_ref(&(0..roof.len())), |p| NEAR.place(p));
    }
    painter.settle();
    let sample = |x, y| NEAR.index(y) * SIZE + NEAR.index(x);
    let gate = sample(-8.5, 3.);
    let hold = [sample(12., 3.), sample(-8.5, -3.)];
    let before = hold.map(|i| painter.land.kinds[i]);
    assert!(painter.land.kinds[gate][0] > 200 && before.iter().all(|kind| kind[0] > 200));
    painter.aisles(&[lane], &roads, &mut { MAX_WORK });
    assert_eq!(painter.land.kinds[gate], PAVED);
    assert_eq!(hold.map(|i| painter.land.kinds[i]), before);
    painter.cover(&areas(square(0., SIZE as f32), Surface::Grass), |p| p);
    assert_eq!(painter.land.kinds[gate], GREEN);
}

#[test]
fn opens_only_unconnected_local_street_ends_in_town() {
    let street = Segment { a: Vec2::new(-30., 0.), b: Vec2::ZERO, half: 3., ends: [true; 2], structure: false, class: Class::Residential };
    let draw = |segments: &[Segment], town| {
        let mut land = Land { cover: vec![[0, 0, 0, town]; SIZE * SIZE], kinds: vec![GREEN; SIZE * SIZE] };
        let mut roads = vec![0; SIZE * SIZE];
        raster::draw(segments, &mut roads, &mut { MAX_WORK });
        land.street_ends(NEAR, segments, &roads, &mut { MAX_WORK });
        let at = |x: isize, y: usize| land.kinds[(SIZE / 2 + y) * SIZE + (SIZE as isize / 2 + x) as usize];
        [at(4, 0), at(0, 5), at(-20, 5)]
    };
    assert_eq!(draw(&[street], 255), [TAR, TAR, GREEN]);
    assert_eq!(draw(&[street], 0), [GREEN; 3]);
    let split = Segment { a: Vec2::ZERO, b: -street.a, ..street };
    let crossing = Segment { a: street.a.perp(), b: -street.a.perp(), ..street };
    for other in [split, crossing] {
        assert_eq!(draw(&[street, other], 255), [GREEN; 3]);
    }
}

#[test]
fn highways_lose_their_sidewalk_and_the_street_beside_keeps_it() {
    let mut land = Land { cover: vec![[0, 0, 0, 255]; SIZE * SIZE], kinds: vec![] };
    let road = |y: f32, half| Segment { a: Vec2::new(-90., y), b: Vec2::new(90., y), half, ends: [true; 2], structure: false, class: crate::scenery::details::Class::Residential };
    let (motorway, street) = (road(0., 5.6), road(16., 3.));
    let mut roads = vec![0; SIZE * SIZE];
    raster::draw(&[motorway, street], &mut roads, &mut { MAX_WORK });
    land.open_highways(NEAR, &[motorway], &roads, &mut { MAX_WORK });
    let town = |y: f32| land.cover[((y / 0.75) as usize + SIZE / 2) * SIZE + SIZE / 2][3];
    assert_eq!([0., 6.5, 8., 12., 16., 20.].map(town), [1, 1, 1, 255, 255, 255]);
}

#[test]
fn a_level_spreads_as_far_as_asked_and_no_further() {
    for reach in [1, 4, 10, 20] {
        let mut field = vec![0; BLOCKS * BLOCKS];
        (field[60 * BLOCKS + 50], field[3]) = (9, 7);
        spread(&mut field, reach);
        for (i, &v) in field.iter().enumerate() {
            let (x, y) = (i % BLOCKS, i / BLOCKS);
            let within = |a: usize, b: usize| x.abs_diff(a) <= reach && y.abs_diff(b) <= reach;
            assert_eq!(v, if within(50, 60) { 9 } else if within(3, 0) { 7 } else { 0 }, "{x} {y} {reach}");
        }
    }
}

#[test]
fn a_sidewalk_tapers_away_and_takes_the_corner() {
    use super::super::walks::Beside;
    let street = |a: [f32; 2], b: [f32; 2]| Segment { a: a.into(), b: b.into(), half: 3., ends: [true; 2], structure: false, class: Class::Residential };
    let none = Beside { width: [0.; 2], never: true };
    let along = |width: [f32; 2]| Beside { width, never: false };
    // Along the north until 4 m past the middle, and none along the south.
    let pieces = [
        Piece { road: street([-180., 0.], [0., 0.]), sides: [along([1.; 2]), none] },
        Piece { road: street([0., 0.], [4., 0.]), sides: [along([1., 0.]), none] },
        Piece { road: street([4., 0.], [180., 0.]), sides: [along([0.; 2]), none] },
        Piece { road: street([-60., 180.], [-60., 0.]), sides: [along([1.; 2]); 2] },
    ];
    let mut roads = vec![0; SIZE * SIZE];
    raster::draw(&pieces.map(|p| p.road), &mut roads, &mut { MAX_WORK });
    let mut painter = Painter::new(NEAR, Land { cover: vec![], kinds: vec![] });
    painter.land.cover.fill([0, 0, 0, 200]);
    for rows in [0..200, 200..SIZE] { painter.sidewalks(rows, &pieces, &roads, &mut { MAX_WORK }); }
    let at = |x: f32, y: f32| painter.land.cover[((y / STEP) as isize + SIZE as isize / 2) as usize * SIZE + ((x / STEP) as isize + SIZE as isize / 2) as usize][3];
    assert_eq!([-100., -30., -2., 7., 90.].map(|x| at(x, 4.)), [255, 255, 255, EDGED, EDGED]);
    assert!((130..220).contains(&at(2., 4.)), "{}", at(2., 4.));
    assert_eq!([-100., 90.].map(|x| at(x, -4.)), [BARE; 2]);
    for i in 0..40 {
        let (x, y) = (-56.5 + 0.25 * (i % 7) as f32, 3.5 + 0.25 * (i / 7) as f32);
        assert_eq!(at(x, y), 255, "{x} {y}");
    }
}

#[test]
fn only_patches_that_meet_the_grid_are_traced() {
    let meets = |low, high| {
        let areas = areas(square(low, high), Surface::Water);
        on_grid(&areas, &areas.patches[0], |p| p)
    };
    assert!(meets(-900., 900.) && meets(-9., 3.) && meets(500., 900.));
    assert!(!meets(-90., -5.) && !meets(520., 900.));
}

#[test]
fn blur_is_the_mean_along_the_rows_then_the_columns() {
    // As an exact division rounds it.
    let rough: Vec<u8> = (0..32 * 32).map(|i| (i * i * 37 % 256) as u8).collect();
    for reach in [1, 2, 4, 7] {
        let mean = |field: &[u8], step: usize, x: usize, first: usize| {
            let sum: usize = (0..2 * reach + 1).map(|k| usize::from(field[first + (x + k).saturating_sub(reach).min(31) * step])).sum();
            (sum / (2 * reach + 1)) as u8
        };
        let rows: Vec<u8> = (0..32 * 32).map(|i| mean(&rough, 1, i % 32, i / 32 * 32)).collect();
        let both: Vec<u8> = (0..32 * 32).map(|i| mean(&rows, 32, i / 32, i % 32)).collect();
        let mut soft = rough.clone();
        box_blur(&mut soft, 32, reach);
        assert!(soft == both, "{reach}");
    }
}

#[test]
fn regional_surfaces_adjust_only_existing_edges() {
    let mut painter = Painter::new(NEAR, Land::default());
    painter.cover(&areas(square(0., 6.), Surface::Carriageway), |p| p);
    painter.cover(&areas(square(6., 9.), Surface::Sidewalk), |p| p);
    painter.cover(&areas(square(9., 12.), Surface::Hard), |p| p);
    let mut roads = vec![128; SIZE * SIZE];
    roads[0] = 0;
    roads[1] = 255;
    painter.adjust_edges(&mut roads);
    assert_eq!(&roads[..2], &[0, 255]);
    assert!(roads[2] > 128 && roads[6 * SIZE + 6] < 128);
    assert_eq!(roads[9 * SIZE + 9], 128);
    assert_eq!(roads[20], 128);
}

/// Offline check of the published catalog through the real detail loader.
/// GPS can drift. A miss need not mean the polygon is wrong.
#[test]
#[ignore = "needs FSDVIZ_FSDLOG recording"]
fn surface_replay() {
    use crate::analysis::route::local_position;
    use crate::render::layers::buildings_mesh::winds;
    use crate::scenery::{details::Nearby, mvt::surfaces::pack, nearby::{Loader, Theme}, TileId, TileState};
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../public/surfaces");
    let (_, log) = crate::log::parity::recording();
    let (mut loader, mut near) = (Loader::default(), Nearby::default());
    let (mut sampled, mut covered, mut inside) = (0, 0, 0);
    let mut last = None;
    for fix in log.route {
        let at = (fix.lat, fix.lon);
        if last.is_some_and(|p| {
            let (x, y) = local_position(p, at);
            x.hypot(y) < 5.
        }) { continue; }
        last = Some(at);
        sampled += 1;
        let tile = TileId::containing(at.0, at.1, 14);
        if pack(tile).is_none() { continue; }
        covered += 1;
        while loader.update(at, &[], &mut near, |theme, id| {
            if theme != Theme::Surfaces { return TileState::Missing; }
            let path = root.join(format!("{}/{}-{}.pbf", pack(id).unwrap(), id.x, id.y));
            TileState::Ready(std::fs::read(path).unwrap().into())
        }) {}
        let (x, y) = local_position(tile.center(), at);
        let p = [x as f32, y as f32];
        inside += usize::from(near.tiles.iter().any(|(id, d)| {
            let land = &d.land;
            *id == tile && land.patches.iter().any(|patch| {
                patch.surface == Surface::Carriageway && land.rings[patch.rings.clone()].iter()
                    .filter(|r| winds(&land.points[(*r).clone()], p)).count() % 2 == 1
            })
        }));
    }
    println!("{sampled} GPS samples, {covered} in published tiles, {inside} on road/path polygons");
}
