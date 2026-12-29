use super::tests::{plan, site};
use super::*;
use map_core::Polygon;

const OPEN: &str = "tunnel=avalanche_protector avalanche_protector:left=open";

fn footprint(a: P, b: P) -> map_core::Shape {
    let normal = (b - a).normalize().perp() * 0.2;
    Polygon::quad([a + normal, b + normal, b - normal, a - normal]).into()
}

#[test]
fn reversed_surface_roads_keep_the_mapped_side_and_clear_the_shoulders() {
    for reverse in [false, true] {
        let tags = format!("{OPEN} maxheight=5.6 oneway={}", if reverse { "-1" } else { "yes" });
        let (inputs, roads, ground) = site(&[(&tags, -60, 60, 0)], 0.);
        let g = Galleries::new(&inputs, &roads, &ground);
        let [run] = g.shelters() else { panic!("a continuous roof") };
        assert_eq!(roads.roads[run.road].structure, Structure::Ground);
        assert_eq!(run.open_left, !reverse);
        assert!(run.sections.first().unwrap().station < 0.1 && run.sections.last().unwrap().station > 119.9);
        for pair in run.sections.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            assert!(a.open.y > 4.25 && a.wall.y < -4.25);
            assert!(a.station < b.station && a.ceiling >= 405.6);
            assert_eq!((a.open_z, a.wall_z), (400., 400.));
            assert!(footprint(a.open, b.open).and(&roads.asphalt).is_empty());
            assert!(footprint(a.wall, b.wall).and(&roads.asphalt).is_empty());
        }
    }
}

#[test]
fn only_positive_evidence_can_put_a_roof_on_a_surface_road() {
    for (tags, slope, expected) in [
        ("avalanche_protector:left=open", 0., true),
        ("tunnel=avalanche_protector", 0.15, true),
        ("tunnel=avalanche_protector", 0., false),
        ("tunnel=avalanche_protector avalanche_protector:left=closed", 0.15, false),
        ("tunnel=avalanche_protector avalanche_protector:left=open avalanche_protector:right=open", 0.15, false),
        ("tunnel=building_passage avalanche_protector:left=open", 0., false),
        ("tunnel=no avalanche_protector:left=open", 0., false),
        ("tunnel=yes avalanche_protector:left=open", 0., false),
        ("covered=yes name=Galerie", 0.15, false),
        ("bridge=yes layer=1", 0.15, false),
    ] {
        let (inputs, roads, ground) = site(&[(tags, -60, 60, 0)], slope);
        let g = Galleries::new(&inputs, &roads, &ground);
        assert_eq!(!g.shelters().is_empty(), expected, "{tags}");
        if expected { assert_eq!(g.shelters()[0].open_left, slope == 0.); }
    }
}

#[test]
fn a_roofed_bridge_lands_on_its_own_aprons_above_the_cross_street() {
    let mut inputs = plan(&[
        ("", &[[-120, 0], [-10, 0]]),
        ("tunnel=yes layer=-1 avalanche_protector:left=open", &[[-10, 0], [10, 0]]),
        ("", &[[10, 0], [120, 0]]),
        ("bridge=yes layer=1", &[[10, 10], [-10, 10]]),
        ("highway=tertiary", &[[0, -120], [0, 120]]),
    ]);
    inputs.terrain.heights.fill(400.);
    let (roads, ground) = crate::build(&inputs);
    let g = Galleries::new(&inputs, &roads, &ground);
    let [run] = g.shelters() else { panic!("just the signed carriageway") };
    let d = roads.decks.iter().find(|d| d.roads.contains(&run.road)).unwrap();
    assert_eq!(d.structure, Structure::Bridge);
    assert!(run.open_left && !g.open(d, P::new(0., 4.)));
    assert!(run.sections.first().unwrap().station < 0.1 && run.sections.last().unwrap().station > 19.9);
    for pair in run.sections.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        assert_eq!((a.open_z, a.wall_z), (d.height(a.open), d.height(a.wall)));
        assert!(a.ceiling >= d.height(a.open) + 5.1);
        for strip in [footprint(a.open, b.open), footprint(a.wall, b.wall)] {
            assert!(strip.and(&d.asphalt).is_empty() && strip.minus(&d.outline).is_empty());
        }
    }
}

#[test]
fn a_cross_street_or_overpass_interrupts_the_roof() {
    for other in ["highway=secondary", "highway=secondary bridge=yes layer=1"] {
        let inputs = plan(&[(OPEN, &[[-100, 0], [100, 0]]), (other, &[[0, -80], [0, 80]])]);
        let (roads, ground) = crate::build(&inputs);
        let g = Galleries::new(&inputs, &roads, &ground);
        let [before, after] = g.shelters() else { panic!("split at {other}") };
        assert!(before.sections.last().unwrap().open.x < -3.);
        assert!(after.sections[0].open.x > 3.);
    }
}

#[test]
fn ground_supports_follow_each_triangle_and_stop_at_a_drop() {
    let (inputs, roads, mut ground) = site(&[(OPEN, -80, 80, 1)], 0.);
    for i in 0..ground.heights.len() {
        let p = ground.node(i);
        ground.heights[i] += (p.x * 0.44 + p.y * 0.25).sin();
    }
    let g = Galleries::new(&inputs, &roads, &ground);
    let [run] = g.shelters() else { panic!("a continuous slope") };
    for pair in run.sections.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        for (p, q, za, zb) in [(a.open, b.open, a.open_z, b.open_z), (a.wall, b.wall, a.wall_z, b.wall_z)] {
            assert!((ground.floor((p + q) / 2.) - (za + zb) / 2.).abs() < 1e-5);
        }
    }
    let bank = Polygon::rectangle([P::new(-10., -12.), P::new(10., -3.)]);
    let low = (0..ground.heights.len()).map(|i| (i, 392.)).collect();
    ground.cuts.push(map_core::Cut::new(0, bank.into(), low));
    let g = Galleries::new(&inputs, &roads, &ground);
    let [a, b] = g.shelters() else { panic!("no wall in the cut") };
    assert!(a.sections.last().unwrap().wall.x < -10. && b.sections[0].wall.x > 10.);
}

#[test]
fn merged_asphalt_does_not_put_columns_in_the_next_carriageway() {
    let (inputs, roads, ground) = site(&[(OPEN, -60, 60, 0), ("", 60, -60, 8)], 0.);
    assert!(Galleries::new(&inputs, &roads, &ground).shelters().is_empty());
}
