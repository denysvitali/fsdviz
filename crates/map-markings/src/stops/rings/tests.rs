//! Synthetic roads in the central Zurich fixture.
use super::*;
use crate::{build, tests::{road, site, town}};
use map_core::{fixture, Country, Feature, Geometry, Inputs, Markings, Material, Paint, Photo, P};

fn input(country: Country) -> Inputs {
    Inputs { country, features: vec![], ..fixture::town() }
}

fn marks(m: &Markings, kind: Marking) -> impl Iterator<Item = &Paint> {
    m.paint.iter().filter(move |p| p.kind == kind)
}

fn node(k: usize) -> u64 { 100 + (k % 96) as u64 }

/// Cut the same circle at different nodes, optionally with different tags.
fn circle(radius: f64, ends: &[(usize, u32)]) -> Vec<Road> {
    let mut first = 0;
    ends.iter().map(|&(last, lanes)| {
        let arc: Vec<_> = (first..=last).map(|k| (P::from_angle(TAU * (k % 96) as f64 / 96.) * radius).to_array()).collect();
        let r = Road {
            id: Id::new(Kind::OsmWay, node(first)), from: node(first), to: node(last), roundabout: true, oneway: true, lanes, forward: lanes,
            divider: if lanes > 1 { Divider::Dashed } else { Divider::None }, width: f64::from(lanes) * 3.4, ..road(&arc)
        };
        first = last;
        r
    }).collect()
}

fn quarters() -> Vec<Road> {
    circle(20., &[(24, 2), (48, 2), (72, 2), (96, 2)])
}

fn one_way(a: u64, b: u64, line: &[[f64; 2]]) -> Road {
    Road { from: a, to: b, oneway: true, forward: 2, width: 6.8, ..road(line) }
}

#[test]
fn a_plain_split_does_not_move_or_restart_a_dash() {
    let mut split = circle(20., &[(5, 2), (7, 2), (24, 2), (40, 2), (48, 2), (72, 2), (85, 2), (96, 2)]);
    split.reverse();
    let positions = |mut ways: Vec<Road>| {
        ways.push(one_way(1, node(24), &[[0., 49.], [0., 20.]]));
        let roads = town(ways, vec![]);
        let m = build(&input(Country::SI), &roads);
        let mut centres: Vec<_> = marks(&m, Marking::Lane).map(|p| p.polygon.centroid()).filter(|c| c.length() < 22.).collect();
        centres.sort_by(|a, b| a.to_angle().total_cmp(&b.to_angle()));
        centres
    };
    let (a, b) = (positions(quarters()), positions(split));
    assert!(a.len() > 20);
    assert_eq!(a.len(), b.len());
    assert!(a.iter().zip(&b).all(|(a, b)| a.distance(*b) < 0.01));
}

#[test]
fn opening_and_priority_follow_the_direction_even_at_shallow_forks() {
    let mut ways = quarters();
    // The last metre and a half of the approach is a way of its own.
    ways.push(one_way(1, 2, &[[30., -30.], [20.5, -1.5]]));
    ways.push(one_way(2, node(0), &[[20.5, -1.5], [20., 0.]]));
    ways.push(one_way(node(48), 3, &[[-20., 0.], [-30., -30.]]));
    let roads = town(ways, vec![site(4, 9.)]);
    for country in [Country::CH, Country::IT, Country::AT, Country::SI] {
        let input = input(country);
        let scene = Scene::new(&input, &roads);
        assert!(scene.junctions.cuts[5][1] < 2.);
        assert_eq!(scene.junctions.cuts[6][0], 0.);
        let m = build(&input, &roads);
        let row: Vec<_> = marks(&m, Marking::GiveWay).collect();
        assert_eq!(row.len(), if country == Country::AT { 7 } else { 9 }, "{country:?}");
        assert!(row.iter().all(|p| {
            let c = p.polygon.centroid();
            p.evidence == Evidence::Inferred && c.x > 0. && c.length() > 23.3 && p.polygon.rings[0].len() == if country == Country::AT { 4 } else { 3 }
        }));
        let zebra = m.crossings[0].at;
        assert!(m.crossings[0].zebra);
        let lines: Vec<_> = marks(&m, Marking::Lane).collect();
        assert!(lines.len() > 15);
        for p in lines {
            assert_eq!(p.material, Material::PaintWhite);
            for &q in &p.polygon.rings[0] {
                assert!((q - zebra).dot(m.crossings[0].along).abs() > 1.99 || q.distance(zebra) > 5.);
                if q.length() < 23.3 {
                    assert!(geom::project(&roads.roads[6].line, q).1 > 3.3, "exit: {q}");
                    assert!(geom::project(&roads.roads[4].line, q).1 > 3.3, "entry: {q}");
                }
            }
        }
    }
}

#[test]
fn no_lane_beyond_its_tags_or_across_a_zebra() {
    let mut ways = circle(20., &[(24, 1), (48, 2), (72, 3), (96, 2)]);
    ways[3].divider = Divider::None;
    let roads = town(ways, vec![site(1, 15.)]);
    let m = build(&input(Country::IT), &roads);
    let mut count = [0; 3];
    assert!(m.crossings[0].zebra);
    for p in marks(&m, Marking::Lane) {
        let q = p.polygon.centroid();
        let j = if q.y > 0. { 0 } else if q.length() < 20. { 1 } else { 2 };
        count[j] += 1;
        let radius = [20., 18.3, 21.7][j];
        assert_eq!(p.evidence, Evidence::Inferred);
        for &v in &p.polygon.rings[0] {
            assert!(v.x < 0. && (v.length() - radius).abs() < 0.18, "lane escaped its arc: {v}");
            assert!(v.distance(m.crossings[0].at) > 1.99);
        }
    }
    assert!(count.iter().all(|&n| n >= 4), "{count:?}");
}

#[test]
fn no_guesses_on_ambiguous_unmarked_or_small_circles() {
    let blank = |ways| {
        let m = build(&input(Country::CH), &town(ways, vec![]));
        assert!(marks(&m, Marking::Lane).next().is_none());
    };
    blank(circle(6., &[(48, 2), (96, 2)]));
    blank(circle(65., &[(48, 2), (96, 2)]));
    let mut open = quarters();
    open.pop();
    blank(open);
    let mut fork = quarters();
    fork.push(Road { to: 12, ..fork[1].clone() });
    blank(fork);
    let mut reversed = quarters();
    reversed[0].oneway = false;
    blank(reversed);
    let mut bridge = quarters();
    bridge[2].layer = 1;
    blank(bridge);
    let mut unmarked = quarters();
    for part in &mut unmarked { part.divider = Divider::None; }
    blank(unmarked);
}

fn picture(paint: impl Fn(P) -> u8) -> Photo {
    colour_picture(|q| [paint(q); 3])
}

fn colour_picture(paint: impl Fn(P) -> [u8; 3]) -> Photo {
    let pixels: Vec<_> = (0..600 * 600).map(|i| {
        let q = P::new(f64::from(i % 600) - 299.5, 299.5 - f64::from(i / 600)) / 10.;
        paint(q)
    }).collect();
    Photo::new(600, &pixels, P::splat(300.), glam::DMat2::from_diagonal(P::new(10., -10.)), 0.1, 0)
}

/// A faint broken divider runs inside the mapped centreline. A bright
/// continuous kerb and isolated glints are not additional lane borders.
#[test]
fn only_repeated_paint_is_measured_and_bare_asphalt_stays_bare() {
    let mut ways = quarters();
    ways.push(one_way(node(0), 2, &[[20., 0.], [45., 0.]]));
    let roads = town(ways, vec![]);
    let mut input = input(Country::IT);
    for painted in [false, true] {
        input.photo = Some(picture(|p| {
            let u = p.to_angle().rem_euclid(TAU);
            if (p.length() - 16.65).abs() < 0.11 || u < 0.11 && (p.length() - 20.7).abs() < 0.1 { 225 }
            else if painted && (p.length() - 19.1).abs() < 0.11 && (0.2..5.1).contains(&u) && (u * 20.) % 6. < 2.4 { 171 }
            else { 160 }
        }));
        let m = build(&input, &roads);
        let ring: Vec<_> = marks(&m, Marking::Lane).filter(|l| l.polygon.centroid().length() < 23.4).collect();
        if !painted {
            assert!(ring.is_empty(), "glint or kerb became a divider");
            continue;
        }
        assert!(ring.len() >= 12, "only {} measured dashes", ring.len());
        for paint in ring {
            assert_eq!(paint.evidence, Evidence::Detected);
            assert!(paint.confidence > 0.);
            assert!(paint.polygon.rings[0].iter().all(|q| (q.length() - 19.1).abs() < 0.2 && (0.19..5.11).contains(&q.to_angle().rem_euclid(TAU))));
        }
    }
}

#[test]
fn the_far_side_of_a_solid_line_can_leave_the_photo() {
    let roads = town(quarters(), vec![]);
    let north = |colour, limit| {
        let mut input = input(Country::CH);
        input.photo = Some(colour_picture(|p| {
            if p.y < limit { [0; 3] }
            else if (p.length() - 19.4).abs() < 0.11 { colour }
            else { [100; 3] }
        }));
        let m = build(&input, &roads);
        marks(&m, Marking::Lane).filter_map(|p| {
            let at = p.polygon.centroid();
            if at.y <= 16. { return None; }
            assert_eq!(p.evidence, Evidence::Detected);
            Some(at)
        }).collect::<Vec<_>>()
    };
    let whole = north([180; 3], -30.);
    assert!(whole.len() >= 4);
    assert_eq!(north([180; 3], -18.), whole);
    assert!(north([240, 208, 124], -30.).is_empty());
}

#[test]
fn an_explicit_stop_or_give_way_takes_precedence_over_an_inferred_row() {
    let mut ways = quarters();
    ways.push(one_way(3, node(0), &[[55., 0.], [20., 0.]]));
    let roads = town(ways, vec![]);
    for kind in ["stop", "give_way"] {
        let mut input = input(Country::SI);
        input.features.push(Feature {
            id: Id::new(Kind::OsmNode, 6), source: 0, evidence: Evidence::Mapped,
            geometry: Geometry::Point(P::new(26., 0.)), tags: [("highway".into(), kind.into())].into(),
        });
        let m = build(&input, &roads);
        let rows: Vec<_> = m.paint.iter().filter(|p| matches!(p.kind, Marking::Stop | Marking::GiveWay)).collect();
        assert_eq!(rows.len(), if kind == "stop" { 1 } else { 9 });
        assert!(rows.iter().all(|p| p.evidence == Evidence::Mapped));
    }
}

#[test]
fn explicit_tags_and_mini_roundabouts() {
    let mut input = input(Country::CH);
    let way = |i: u64, junction: &str, markings: &str| {
        let nodes = (0..=24).map(|j| {
            let k = i as usize * 24 + j;
            (node(k), P::from_angle(TAU * (k % 96) as f64 / 96.) * 20.)
        }).collect();
        Feature {
            id: Id::new(Kind::OsmWay, i + 1), source: 0, evidence: Evidence::Mapped,
            geometry: Geometry::Line(nodes),
            tags: [("highway".into(), "primary".into()), ("lanes".into(), "2".into()), ("junction".into(), junction.into()), ("lane_markings".into(), markings.into())].into(),
        }
    };
    for (junction, markings, mini) in [("roundabout", "yes", false), ("roundabout", "no", false), ("circular", "yes", false), ("roundabout", "yes", true)] {
        input.features = (0..4).map(|i| way(i, junction, markings)).collect();
        if mini {
            input.features.insert(0, Feature {
                id: Id::new(Kind::OsmNode, node(24)), source: 0, evidence: Evidence::Mapped, geometry: Geometry::Point(P::Y * 20.),
                tags: [("highway".into(), "mini_roundabout".into())].into(),
            });
        }
        let (roads, _) = map_roads::build(&input);
        let m = build(&input, &roads);
        assert_eq!(marks(&m, Marking::Lane).next().is_some(), junction == "roundabout" && markings == "yes" && !mini);
    }
}

#[test]
fn neighbouring_units_count_the_same_dashes_in_true_metres() {
    let frame = input(Country::SI).frame;
    let (lat, lon) = frame.unproject(P::new(0., -frame.side / 2.));
    let south = map_core::Frame::new(map_format::TileId { y: frame.tile.y + 1, ..frame.tile });
    let positions = |frame: map_core::Frame| {
        let centre = frame.project(lat, lon);
        let m = frame.metre(centre);
        // Just below a rounding boundary for the number of dashes.
        let radius = 27.499 * 4.5 / (192. * (TAU / 192.).sin());
        let mut ways = circle(radius, &[(24, 2), (48, 2), (72, 2), (96, 2)]);
        for way in &mut ways {
            way.width *= m;
            for p in &mut way.line { *p = centre + *p * m; }
        }
        let marks = build(&Inputs { frame, ..input(Country::SI) }, &town(ways, vec![]));
        marks.paint.into_iter().filter(|p| p.kind == Marking::Lane).map(|p| (p.polygon.centroid() - centre) / m).collect::<Vec<_>>()
    };
    let (a, b) = (positions(frame), positions(south));
    assert_eq!((a.len(), b.len()), (27, 27));
    assert!(a.iter().zip(b).all(|(p, q)| p.distance(q) < 0.005));
}

#[test]
fn a_mapped_row_on_the_previous_way_is_not_repeated_after_a_split() {
    let mut ways = quarters();
    ways.push(one_way(1, 2, &[[55., 0.], [22., 0.]]));
    ways.push(one_way(2, node(0), &[[22., 0.], [20., 0.]]));
    let roads = town(ways.clone(), vec![]);
    let mut input = input(Country::IT);
    input.features.push(Feature {
        id: Id::new(Kind::OsmNode, 6), source: 0, evidence: Evidence::Mapped, geometry: Geometry::Point(P::new(32., 0.)),
        tags: [("highway".into(), "give_way".into())].into(),
    });
    let m = build(&input, &roads);
    assert_eq!(marks(&m, Marking::GiveWay).count(), 9);
    assert!(marks(&m, Marking::GiveWay).all(|p| p.evidence == Evidence::Mapped));
    // A signalled zebra several metres before the mouth is a separate stop.
    input.features.clear();
    let roads = town(ways, vec![map_core::Site { signals: true, ..site(4, 26.) }]);
    let m = build(&input, &roads);
    assert_eq!(marks(&m, Marking::Stop).count(), 1);
    assert_eq!(marks(&m, Marking::GiveWay).count(), 9);
}

#[test]
fn a_two_way_arm_yields_only_on_the_incoming_half() {
    for reverse in [false, true] {
        let mut ways = quarters();
        let mut arm = Road { from: 2, to: node(0), ..road(&[[55., 0.], [20., 0.]]) };
        if reverse {
            (arm.from, arm.to) = (arm.to, arm.from);
            arm.line.reverse();
        }
        ways.push(arm);
        let m = build(&input(Country::SI), &town(ways, vec![]));
        let row: Vec<_> = marks(&m, Marking::GiveWay).collect();
        assert_eq!(row.len(), 4);
        assert!(row.iter().all(|p| p.polygon.rings[0].iter().all(|v| v.x > 23.4 && v.y > 0. && v.y < 3.25)));
    }
}

#[test]
fn the_photo_can_move_and_rotate_an_entry_row_but_a_zebra_cannot() {
    let mut ways = quarters();
    ways.push(one_way(2, node(0), &[[55., 0.], [20., 0.]]));
    let roads = town(ways, vec![]);
    for country in [Country::CH, Country::IT, Country::SI, Country::AT] {
        let mut input = input(country);
        let along = -P::from_angle(0.2);
        let base = P::new(25.6, 0.);
        let blocks = country == Country::AT;
        let pitch = if blocks { 0.9 } else { 0.75 };
        for zebra in [false, true] {
            input.photo = Some(picture(|p| {
                let s = (p - base).dot(along);
                let d = (p - base).dot(along.perp());
                let width = if zebra { 0.25 } else if blocks { 0.3 } else { 0.3 * (1. + s / 0.7) };
                let depth = if zebra { -2. ..=2. } else if blocks { -0.5..=0. } else { -0.7..=0. };
                if depth.contains(&s) && (-3..=3).any(|k| (d - f64::from(k) * pitch).abs() < width) { 190 } else { 160 }
            }));
            let m = build(&input, &roads);
            let row: Vec<_> = marks(&m, Marking::GiveWay).collect();
            if zebra {
                assert!(!row.is_empty() && row.iter().all(|p| p.evidence == Evidence::Inferred), "{country:?}");
            } else {
                assert_eq!(row.len(), 7, "{country:?}");
                assert!(row.iter().all(|p| p.evidence == Evidence::Detected && p.polygon.rings[0].len() == if blocks { 4 } else { 3 }
                    && ((p.polygon.centroid() - base).dot(along) + 0.25).abs() < 0.15), "{country:?}");
            }
        }
    }
}
