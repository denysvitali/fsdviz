//! A roundabout on a tile border: each tile has an arc of it, and none a ring.
//! The tiles on both sides put it together in the same way, so that both draw
//! their part of one circle.
use crate::scenery::details::Road;
use crate::scenery::mvt::roundabouts::{cut, loops};
use glam::Vec2;

/// How far an arc reaches past the border: longer loops are no roundabouts.
pub const REACH: f32 = 90.;
/// Each tile rounds the place where a road leaves it, metres.
const SNAP: f32 = 1.;

/// The roads of a tile about the centre of ours, and its bounds there.
pub struct Piece {
    pub roads: Vec<Road>,
    pub bounds: [Vec2; 2],
}

impl Piece {
    fn cuts(&self, p: Vec2) -> bool {
        let [lo, hi] = self.bounds;
        (p - lo).abs().min_element().min((p - hi).abs().min_element()) < SNAP
    }
}

fn nearest(p: Vec2, ends: impl Iterator<Item = (Vec2, Vec2)>) -> Option<Vec2> {
    ends.map(|(end, to)| (end.distance_squared(p), to)).filter(|e| e.0 < SNAP * SNAP).min_by(|a, b| a.0.total_cmp(&b.0)).map(|e| e.1)
}

/// Our roads with the roundabouts marked, and the arcs `beside` us that
/// complete one of ours.
pub fn join(own: Piece, beside: Vec<Piece>) -> [Vec<Road>; 2] {
    let (roads, ours) = (own.roads.clone(), own.roads.len());
    let mut all: Vec<Road> = vec![];
    // Where the roads so far leave their tile.
    let mut met: Vec<Vec2> = vec![];
    for mut piece in std::iter::once(own).chain(beside) {
        let ends: Vec<_> = piece.roads.iter().flat_map(|r| [r.line.first(), r.line.last()]).flatten().map(|&p| Vec2::from(p))
            .filter(|&p| piece.cuts(p)).map(|p| (p, nearest(p, met.iter().map(|&q| (q, q))).unwrap_or(p))).collect();
        // What lies right before the border goes along: rounding would turn
        // so short a piece any way.
        for p in piece.roads.iter_mut().flat_map(|r| &mut r.line) {
            if let Some(to) = nearest(Vec2::from(*p), ends.iter().copied()) { *p = to.into(); }
        }
        met.extend(ends.into_iter().map(|e| e.1));
        all.extend(piece.roads);
    }
    let mut found = loops(&all, 1.);
    found.retain(|path| path.iter().any(|e| e.0 < ours));
    let arcs = found.iter().flat_map(|path| path.chunk_by(|a, b| a.0 == b.0 && a.1 + 1 == b.1)).filter(|run| run[0].0 >= ours).map(|run| {
        let road = &all[run[0].0];
        Road { line: road.line[run[0].1..run[0].1 + run.len() + 1].to_vec(), roundabout: true, oneway: true, ..*road }
    }).collect();
    // With what we moved into one place at the border.
    let ring: Vec<[f32; 2]> = found.iter().flatten().map(|&(i, j)| all[i].line[j]).collect();
    let stubs = all[..ours].iter().enumerate().flat_map(|(i, r)| r.line.windows(2).enumerate().filter(|(_, w)| w[0] == w[1] && ring.contains(&w[0])).map(move |(j, _)| (i, j)));
    [cut(roads, found.iter().flatten().copied().filter(|e| e.0 < ours).chain(stubs)), arcs]
}

#[cfg(test)]
mod tests {
    use super::super::{junctions::Near, network::tests::road, tiles::{refresh, Tile}};
    use super::*;
    use crate::analysis::route::local_position;
    use crate::render::layers::buildings_mesh::{tile_bounds, Plan};
    use crate::scenery::{details::{Class::*, Nearby}, TileId};

    const WEST: TileId = TileId { z: 14, x: 8580, y: 5737 };
    const EAST: TileId = TileId { x: WEST.x + 1, ..WEST };

    fn plan(tile: TileId, roads: Vec<Road>) -> Plan {
        let mut plan = Plan::new(tile, &Default::default());
        plan.roads = roads;
        plan
    }

    /// Cuts a line at the border between the tiles, `x` = 0. Each rounds to
    /// its own grid about its own centre.
    fn split(class: crate::scenery::details::Class, lines: &[Vec<Vec2>]) -> [Plan; 2] {
        [(WEST, 1.), (EAST, -1.)].map(|(tile, side)| {
            let (lo, hi) = tile_bounds(tile);
            let border = if side > 0. { hi[0] } else { lo[0] };
            let shift = 0.1 * side;
            let mut out: Vec<Road> = vec![];
            for line in lines {
                let mut run: Vec<[f32; 2]> = vec![];
                for w in line.windows(2) {
                    let [a, b] = [w[0], w[1]];
                    let at = |p: Vec2| [border + p.x, p.y + shift];
                    let cross = a.lerp(b, a.x / (a.x - b.x));
                    let here = |p: Vec2| p.x * side < 0.;
                    if here(a) && run.is_empty() { run.push(at(a)); }
                    if here(a) != here(b) { run.push(at(cross)); }
                    if here(b) { run.push(at(b)); } else if run.len() > 1 { out.push(road(class, false, &std::mem::take(&mut run))); }
                }
                if run.len() > 1 { out.push(road(class, false, &run)); }
            }
            plan(tile, out)
        })
    }

    fn circle(middle: f32) -> Vec<Vec2> {
        (0..=16).map(|i| Vec2::new(middle, 0.) + Vec2::from_angle((i % 16) as f32 / 16. * std::f32::consts::TAU + 0.1) * 14.).collect()
    }

    /// One street to each side and one to the north, which joins the ring.
    fn roundabout(middle: f32) -> Vec<Vec<Vec2>> {
        let ring = circle(middle);
        let arm = |i: usize, to: [f32; 2]| vec![ring[i], to.into()];
        vec![arm(0, [120., 5.]), arm(4, [middle - 2., 90.]), arm(8, [-120., 5.]), ring]
    }

    fn settle(tiles: &mut Vec<Tile>, plans: &[Plan]) -> usize {
        (0..20).position(|_| !refresh(tiles, plans.iter(), &Nearby::default())).unwrap()
    }

    fn near(tiles: &[Tile]) -> Near {
        let corner = tile_bounds(WEST).1[0];
        Near::gather(tiles.iter().map(|t| {
            let (e, n) = local_position(WEST.center(), t.id.center());
            (Vec2::new(e as f32 - corner, n as f32), &*t.network)
        }), |_, _| false)
    }

    #[test]
    fn a_roundabout_cut_by_a_border_is_one_ring_for_both_tiles() {
        // Halved, and mostly on one side.
        for middle in [0., -4., 11.] {
            let plans = split(Tertiary, &roundabout(middle));
            let mut tiles = vec![];
            settle(&mut tiles, &plans[..1]);
            assert!(tiles[0].network.rings.is_empty());
            let alone = tiles[0].network.clone();
            settle(&mut tiles, &plans);
            assert!(!std::rc::Rc::ptr_eq(&alone, &tiles[0].network), "the first tile hears of the second, {middle}");
            for t in &tiles {
                let ring = t.network.rings[0];
                assert!(t.network.rings.len() == 1 && (ring.radius - 14.).abs() < 0.6 && ring.left, "{middle} {ring:?}");
            }
            let near = near(&tiles);
            assert_eq!(near.clusters.len(), 1, "{middle}");
            let [j] = near.clusters[0].parts.as_slice() else { panic!("{middle} {:?}", near.clusters) };
            assert!(j.ring > 14. && j.at.distance(Vec2::new(middle, 0.)) < 1. && j.arms.len() == 3, "{middle} {j:?}");
        }
    }

    #[test]
    fn other_roads_on_a_border_stay_as_they_are() {
        let block = [[-40., -40.], [40., -40.], [40., 40.], [-40., 40.], [-40., -40.]].map(Vec2::from).to_vec();
        let street = |y: f32| vec![Vec2::new(-90., y), Vec2::new(90., y)];
        // A roundabout of the next tile is its own business.
        let mut lines = roundabout(30.);
        lines.extend([block, street(60.), street(64.)]);
        let plans = split(Residential, &lines);
        let mut tiles = vec![];
        settle(&mut tiles, &plans[..1]);
        let alone = tiles[0].network.clone();
        settle(&mut tiles, &plans);
        assert!(std::rc::Rc::ptr_eq(&alone, &tiles[0].network) && alone.rings.is_empty());
        assert_eq!(tiles[1].network.rings.len(), 1);
    }

    #[test]
    fn the_plain_map_draws_a_ring_two_way_and_in_one_line_with_its_street() {
        let ring = circle(-200.);
        let mut line = vec![Vec2::new(-90., 20.)];
        line.extend(&ring);
        let plans = split(Tertiary, &[line, vec![ring[7], Vec2::new(-300., 0.)], vec![ring[11], Vec2::new(-200., -90.)]]);
        let mut tiles = vec![];
        settle(&mut tiles, &plans[..1]);
        assert_eq!(tiles[0].network.rings.len(), 1);
        assert_eq!(near(&tiles).clusters[0].parts[0].arms.len(), 3);
    }
}
