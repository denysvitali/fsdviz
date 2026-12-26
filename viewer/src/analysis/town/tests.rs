use super::*;

/// A straight street along east with 6 m of pavement either side of
/// the centre line and a side street to the north at 100 m.
fn street() -> (Grid, Vec<Sample>) {
    let mut grid = Grid::default();
    for e in -20..240 {
        for n in -40..40 {
            let (e, n) = (e as f64, n as f64);
            let road = (n + 0.5).abs() < 6.0 || (n > 0.0 && (e + 0.5 - 100.0).abs() < 4.0);
            grid.set(e, n, if road { 3 } else { 1 });
        }
    }
    let path = (0..=200).map(|e| Sample { east: e as f64, north: 0.0, dx: 1.0, dy: 0.0, time: e as f64 / 10.0 }).collect();
    (grid, path)
}

fn corners(l: &Lot) -> Vec<(f64, f64)> {
    let (s, c) = l.angle.sin_cos();
    let mut out = vec![];
    for a in [-1.0, 1.0] {
        for b in [-1.0, 1.0] {
            out.push((l.east + c * a * l.width / 2.0 - s * b * l.depth / 2.0, l.north + s * a * l.width / 2.0 + c * b * l.depth / 2.0));
        }
    }
    out
}

fn one(_: f64) -> f64 {
    1.0
}

#[test]
fn lines_both_sides_behind_the_curb_and_a_sidewalk_clear_of_the_side_street() {
    let (grid, path) = street();
    let lots = frontage(&mut grid.clone_cells(), &path, &one, None);
    assert!(lots.iter().filter(|l| l.north > 0.0).count() > 4);
    assert!(lots.iter().filter(|l| l.north < 0.0).count() > 4);
    for l in &lots {
        for (e, n) in corners(l) {
            assert!(n.abs() > 6.0 + 2.6);
            if n > 0.0 {
                assert!((e - 100.0).abs() > 4.0);
            }
        }
    }
}

#[test]
fn is_deterministic_and_builds_nothing_in_open_country() {
    let ((mut a, pa), (mut b, pb)) = (street(), street());
    assert_eq!(frontage(&mut a, &pa, &one, None), frontage(&mut b, &pb, &one, None));
    let (mut g, p) = street();
    assert!(frontage(&mut g, &p, &|_| 0.0, None).is_empty());
}

#[test]
fn never_overlaps_another_lot() {
    let (grid, path) = street();
    let mut plan = grid.clone_cells();
    let lots = frontage(&mut plan, &path, &one, None);
    for l in &lots {
        assert_eq!(plan.get(l.east, l.north) & BUILT, BUILT);
    }
    for i in 0..lots.len() {
        for j in i + 1..lots.len() {
            assert!((lots[i].east - lots[j].east).hypot(lots[i].north - lots[j].north) > 4.0);
        }
    }
}

#[test]
fn cached_lots_yield_to_the_current_heading_and_traffic() {
    let pose = PoseSample::default();
    let lot = Lot { east: 40.0, north: 0.0, angle: 0.0, width: 18.0, depth: 12.0, height: 10.0, style: 0, pitched: false };
    assert!(!lot.clear_of_traffic(&pose, &[]));
    let side = Lot { north: 20.0, ..lot };
    assert!(side.clear_of_traffic(&pose, &[]));
    let car = crate::analysis::velocity::test_track(1, 1, 40.0, 20.0, 0.0);
    assert!(!side.clear_of_traffic(&pose, &[car]));
    let turned = PoseSample { heading: std::f64::consts::FRAC_PI_2, ..pose };
    let crossing = Lot { east: 17.0, north: 40.0, ..lot };
    assert!(!crossing.clear_of_traffic(&turned, &[]));
}

#[test]
fn a_curb_does_not_establish_the_ground_behind_it() {
    let (_, path) = street();
    let mut g = Grid::default();
    for e in -20..240 {
        for n in -9..9 {
            g.set(e as f64, n as f64, if (-6..6).contains(&n) { OBSERVED | PAVED } else { OBSERVED });
        }
    }
    assert!(frontage(&mut g, &path, &one, None).is_empty());
}

#[test]
fn a_single_unknown_cell_inside_a_rotated_lot_blocks_it() {
    let mut grid = Grid::default();
    let axis = std::f64::consts::FRAC_1_SQRT_2;
    for x in -10..10 {
        for y in -10..10 {
            if (x, y) != (3, 2) {
                grid.set(x as f64, y as f64, OBSERVED);
            }
        }
    }
    assert!(!grid.rect(0.0, 0.0, axis, axis, 5.0, 3.0, BLOCKED, BUILT));
    assert_eq!(grid.get(0.0, 0.0), OBSERVED);
    grid.set(3.0, 2.0, OBSERVED);
    assert!(grid.rect(0.0, 0.0, axis, axis, 5.0, 3.0, BLOCKED, BUILT));
}

#[test]
fn no_town_ahead_of_an_urban_drive_without_area_scans() {
    let mut log = Log::default();
    for i in 0..=100 {
        crate::analysis::route::add_pose(&mut log.poses, i as f64 * 0.1, 0, i as f32, 0.0, 0.0);
    }
    let mut plan = TownPlan::default();
    plan.update(&log, &Timeline::new(&log), Section { time: 0.0, end: 10.0 }, &one, &|_| false, 0.0);
    assert!(plan.lots().is_empty());
}

/// Channel 107 beyond the verge: `left` and `right` give the value
/// seen 8–40 m out on each side, five scans per cell.
fn tallied(left: impl Fn(i32) -> u8, right: impl Fn(i32) -> u8) -> (Grid, Vec<Sample>) {
    let (mut grid, path) = street();
    for e in -20..240 {
        for n in 8..40 {
            for _ in 0..5 {
                grid.tally(e as f64 + 0.5, n as f64 + 0.5, left(e));
                grid.tally(e as f64 + 0.5, -n as f64 - 0.5, right(e));
            }
        }
    }
    (grid, path)
}

#[test]
fn opens_a_side_of_saturated_non_drivable_ground_and_keeps_gardens_built() {
    // A field on the left; on the right gardens and driveways the
    // network is never quite sure about, then a car park from 120 m.
    let (grid, path) = tallied(|_| 240, |e| if e >= 120 { 40 } else { 225 });
    let sides = open_sides(&grid, &path);
    assert!(sides[0].iter().all(|&v| v == FIELD));
    assert_eq!((sides[1][40], sides[1][180]), (0, CAR_PARK));
    // No street front on the open side, both sides otherwise.
    let lots = frontage(&mut grid.clone_cells(), &path, &one, Some(&sides));
    assert!(!lots.iter().any(|l| l.north > 0.0));
    assert!(lots.iter().filter(|l| l.north < 0.0 && l.east < 100.0).count() > 2);
}

#[test]
fn ignores_short_open_gaps_and_leaves_unobserved_sides_unclassified() {
    let (grid, path) = tallied(|e| if e > 90 && e < 100 { 240 } else { 220 }, |_| 220);
    let sides = open_sides(&grid, &path);
    assert!(sides.iter().all(|s| s.iter().all(|&v| v == 0)));
    assert!(open_sides(&Grid::default(), &path)[0].iter().all(|&v| v == 0));
}

#[test]
fn eases_fields_and_places_around_the_centre() {
    let (grid, path) = tallied(|_| 240, |_| 225);
    let mut plan = TownPlan { sides: open_sides(&grid, &path), path, ..TownPlan::default() };
    assert_eq!(plan.fields(10.0), [1.0, 0.0]);
    assert_eq!(plan.fields(-1.0), [0.0, 0.0]);
    plan.lots = vec![Lot { east: 50.0, north: 20.0, angle: 0.0, width: 10.0, depth: 10.0, height: 9.4, style: 1, pitched: true }];
    assert_eq!(plan.placed(0.0, 0.0, 92.0).count(), 1);
    assert_eq!(plan.placed(200.0, 0.0, 92.0).count(), 0);
    let tint = plan.lots[0].roof_tint();
    assert!((0.9..1.1).contains(&tint));
    assert_eq!(centre(&PoseSample { east: 13.0, north: -20.0, ..PoseSample::default() }, true), (16.0, 16.0));
}
