//! Free-flow toll portals. The whole frame belongs to one detail tile and
//! the matching part of the overview, even when the posts straddle a seam.
use super::{mesh, Builder, Local, Material, Meshes, Surface, P};
use map_environment::TollGantry;

const STEEL: u32 = 0x60717a;
const ZINC: u32 = 0xaab4ba;
const CASE: u32 = 0xd5dbda;
const GLASS: u32 = 0x24323b;

pub fn draw(meshes: &mut Meshes, local: &Local, overview: &Surface, spans: &[TollGantry]) {
    // Snapping to the overview's 20 cm grid can move a leg off its seat.
    let local = Local { grain: [1.; 2], ..*local };
    for span in spans {
        let centre = (span.left + span.right) / 2.;
        if !local.owns(centre) { continue; }
        portal(mesh(meshes, Material::Metal), &local, overview, span, centre);
    }
}

fn portal(out: &mut Builder, local: &Local, overview: &Surface, span: &TollGantry, centre: P) {
    let part = local.part(centre);
    out.part(part);
    let close = part == 0;
    let across = (span.left - span.right).normalize();
    let along = -across.perp();
    // Closed steel sections with a hard edge at each fold. Half widths
    // across the road, half depths along it at the bottom and top.
    let mut piece = |at: P, half: f64, [base, cap]: [f64; 2], [low, high]: [f64; 2], rgb| {
        let [right, left] = [-half, half].map(|side| {
            let p = at + across * side;
            [local.at(p - along * base, low), local.at(p + along * base, low),
             local.at(p + along * cap, high), local.at(p - along * cap, high)]
        });
        let mut face = |[a, b, c, d]: [[i32; 3]; 4]| {
            out.edge();
            out.face([a, b, c], rgb);
            out.face([a, c, d], rgb);
        };
        face(right);
        face([left[3], left[2], left[1], left[0]]);
        for i in 0..4 {
            let j = (i + 1) % 4;
            face([right[i], left[i], left[j], right[j]]);
        }
    };

    let h = span.underside;
    let half = span.left.distance(span.right) / 2.;
    for (p, foot) in [span.left, span.right].into_iter().zip(span.foot) {
        // Either post can stand on a neighbouring tile still showing the
        // overview. Meet both verges without moving the beam or cabinet.
        let bed = foot.min(overview.at(p));
        piece(p, 0.16, [0.18; 2], [bed - 0.14, h + 0.6], ZINC);
        if close {
            // Base plate and a control cabinet around the upright.
            piece(p, 0.24, [0.24; 2], [bed - 0.16, foot + 0.22], STEEL);
            piece(p, 0.22, [0.23; 2], [foot + 0.64, foot + 1.53], CASE);
            piece(p, 0.24, [0.24; 2], [foot + 1.5, foot + 1.59], STEEL);
        }
    }
    piece(centre, half + 0.20, [0.28; 2], [h + 0.48, h + 1.15], ZINC);
    if close {
        piece(centre, half + 0.24, [0.33; 2], [h + 0.45, h + 0.55], STEEL);
    }
    for &p in &span.readers {
        // A hood over two downward-facing windows, one per approach.
        if close {
            piece(p, 0.16, [0.20; 2], [h + 0.34, h + 0.50], STEEL);
            piece(p, 0.42, [0.62; 2], [h + 0.24, h + 0.38], CASE);
        }
        piece(p, 0.33, [0.39, 0.54], [h, h + if close { 0.27 } else { 0.53 }], GLASS);
    }
    out.part(0);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drape::rise;
    use map_core::{fixture, Ground, Id};
    use map_format::{TileId, RENDER_EXTENT};
    use std::collections::BTreeSet;

    #[test]
    fn a_lamp_in_the_next_tile_excludes_the_whole_portal() {
        use crate::tiles::World;
        use map_core::{Environment, Evidence, Feature, Geometry, Kind, Markings, Model, Prop};

        let mut town = fixture::town();
        let p = P::new(60., 0.5);
        town.features = vec![
            Feature {
                id: Id::new(Kind::OsmNode, 2), source: 0, evidence: Evidence::Mapped, geometry: Geometry::Point(p),
                tags: [("highway".into(), "toll_gantry".into())].into(),
            },
            Feature {
                id: Id::new(Kind::OsmWay, 4), source: 0, evidence: Evidence::Mapped,
                geometry: Geometry::Line(vec![(1, p - P::X * 120.), (2, p), (3, p + P::X * 120.)]),
                tags: [("highway", "motorway"), ("lanes", "2"), ("oneway", "yes")].map(|(k, v)| (k.into(), v.into())).into(),
            },
        ];
        let (roads, ground) = map_roads::build(&town);
        let spans = map_environment::toll_gantries(&town, &roads, &ground);
        let [span] = spans.as_slice() else { panic!("expected one span") };
        // The shoulder can put the beam centre in a different tile from
        // the mapped point. Put a lamp at the post outside the owner's tile.
        let centre = (span.left + span.right) / 2.;
        let other = if centre.y < 0. { span.left } else { span.right };
        let marks = Markings::default();
        let rendered = |env: &mut Environment| {
            let world = World::new(&town, &roads, &ground, &marks, env);
            let [owner, neighbour] = [centre, other].map(|q| {
                town.frame.tile.descendants(16).find(|&id| world.frame_of(id).owns(q)).unwrap()
            });
            assert_ne!(owner, neighbour);
            [world.detail(owner), world.detail(neighbour), world.overview()].map(|tile| tile.meshes.iter().any(|m| {
                m.kind() == Material::Metal && m.decode().unwrap().runs.iter().any(|r| r.rgb == GLASS)
            }))
        };
        let mut env = Environment::default();
        assert_eq!(rendered(&mut env), [true, false, true]);
        env.props.push(Prop {
            at: other, model: Model::Lamp, evidence: Evidence::Inferred, height: 9.,
            width: 0.3, yaw: 0., foot: None, crown: 0.,
        });
        assert_eq!(rendered(&mut env), [false; 3]);
    }

    #[test]
    fn a_shared_span_at_four_tile_corners_stays_whole_and_clear() {
        let town = fixture::town();
        let frame = town.frame;
        let mut ground = Ground::new(&frame, &town.terrain);
        ground.heights.fill(410.2);
        let along = P::new(0.8, 0.6);
        let side = along.perp();
        let span = TollGantry {
            id: Id(1), left: side * 13., right: -side * 13., foot: [410.74, 409.85], underside: 416.37,
            readers: [7.9, 4.2, -4.2, -7.9].map(|d| side * d).into(),
        };
        let render = |tile: TileId| {
            let bounds = frame.bounds(tile);
            let grain = if tile == frame.tile { [8., 50.] } else { [1.; 2] };
            let local = Local { tile, bounds, rim: bounds, base: 408., grain };
            let mut meshes = Meshes::new();
            let overview = Surface { ground: &ground, stride: 4 };
            draw(&mut meshes, &local, &overview, std::slice::from_ref(&span));
            let metal = meshes.remove(&(Material::Metal as i32))?.finish();
            Some((local, metal.encode(Material::Metal).decode().unwrap()))
        };
        let detail: Vec<_> = frame.tile.descendants(16).filter_map(render).collect();
        let [near] = detail.as_slice() else { panic!("expected one owner") };
        let far = render(frame.tile).unwrap();
        assert!(near.1.runs.iter().all(|r| r.part == 0));
        assert!(far.1.runs.iter().all(|r| 1 << (r.part - 1) == near.0.tile.slot()));
        assert!(far.1.indices.len() < near.1.indices.len());

        for (local, t) in [near, &far] {
            let [lo, hi] = local.bounds;
            let scale = (hi.x - lo.x) / RENDER_EXTENT;
            let mut feet = [f64::INFINITY; 2];
            for v in &t.vertices {
                let [x, y, h] = v.at.map(f64::from);
                let p = P::new(lo.x + x * scale, hi.y - y * scale);
                let z = local.base + h / 1000.;
                assert!(p.dot(along).abs() <= 0.75 && z <= span.underside + 1.25);
                if z < span.underside {
                    let i = usize::from(p.dot(side) < 0.);
                    assert!(p.distance([span.left, span.right][i]) <= 0.36);
                    feet[i] = feet[i].min(z);
                }
            }
            // The overview is lower under one foot, detail under the other.
            for (z, bed) in feet.into_iter().zip([410.2, span.foot[1]]) { assert!((bed - 0.2..=bed).contains(&z)); }
            let faces = || t.indices.chunks_exact(3).map(|f| [f[0], f[1], f[2]].map(|i| t.vertices[i as usize].at));
            for &reader in &span.readers {
                let p = local.at(reader, local.base);
                // Only count faces visible from below. Tile y points south.
                let bottom = faces().filter(|face| {
                    let [a, b, c] = face.map(|[x, y, _]| P::new(x.into(), y.into()));
                    (b - a).perp_dot(c - a) > 0.
                }).filter_map(|face| rise(face, p)).fold(f64::INFINITY, f64::min);
                assert!((local.base + bottom - span.underside).abs() < 0.001);
            }
            // Every edge has a mate in the opposite winding, including
            // the underside and both ends of every reader.
            let mut open = BTreeSet::new();
            for [a, b, c] in faces() {
                for (p, q) in [(a, b), (b, c), (c, a)] {
                    if !open.remove(&(q, p)) { assert!(open.insert((p, q))); }
                }
            }
            assert!(open.is_empty());
        }
    }
}
