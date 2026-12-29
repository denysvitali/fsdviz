//! The surface everything stands on.
//!
//! Heights sit on the corners of z22 tiles, about 7 m apart in central Europe,
//! with a diagonal from north-west to south-east across each cell. The grid is
//! global, so neighbouring units share their nodes. Whatever is draped over it
//! is cut along the same triangles and lies in them exactly: surfaces that
//! meet have no cracks, and nothing sinks into the ground between vertices.
//!
//! One height per node can't hold two levels side by side. A road that leaves
//! the level of the ground beside it, as a ramp between walls does, lies on a
//! [`Cut`]: a sheet of its own on the same nodes, and a hole in the ground.
use crate::frame::{Frame, P};
use crate::geom::{overlaps, project, Rows, Shape};
use crate::inputs::Terrain;
use map_format::UNIT;
use std::collections::HashMap;

/// The level whose tile corners are the nodes.
pub const LEVEL: u8 = 22;
/// Cells along a unit's edge.
pub const CELLS: usize = 1 << (LEVEL - UNIT);
/// Cells kept beyond each edge, more than [`MARGIN`](crate::MARGIN) at any
/// latitude with roads.
pub const APRON: usize = 40;
const NODES: usize = CELLS + 2 * APRON + 1;

#[derive(Clone, Debug)]
pub struct Ground {
    /// Metres between nodes.
    pub step: f64,
    /// The south-west node.
    pub origin: P,
    /// Row by row from the south, [`Self::NODES`] each way. Metres above sea
    /// level.
    pub heights: Vec<f64>,
    /// Disjoint.
    pub cuts: Vec<Cut>,
}

/// Roads below or above the ground beside them.
#[derive(Clone, Debug)]
pub struct Cut {
    /// Among those of its unit.
    pub id: usize,
    pub shape: Shape,
    pub bounds: [P; 2],
    pub rows: Rows,
    /// Heights that differ from the ground's, by node.
    pub heights: HashMap<usize, f64>,
}

impl Cut {
    pub fn new(id: usize, mut shape: Shape, heights: HashMap<usize, f64>) -> Self {
        // Subtracting the same edge twice can leave a thread of the
        // lower cut across the upper road. Even a sub-millimetre remnant
        // gets a 5 cm rim in contains() and can pull down an entire lane.
        shape.0.retain(|p| {
            let [lo, hi] = p.bounds();
            p.area() > 0.001 * lo.distance(hi)
        });
        Self { id, bounds: shape.bounds(), rows: Rows::new(&shape), shape, heights }
    }

    pub fn at(&self, ground: &Ground, p: P) -> f64 {
        ground.corners(p).iter().map(|&(i, w)| self.heights.get(&i).unwrap_or(&ground.heights[i]) * w).sum()
    }

    /// With its rim, where roads enter tunnels.
    pub fn contains(&self, p: P) -> bool {
        const RIM: f64 = 0.05;
        let near = [p - RIM, p + RIM];
        overlaps(self.bounds, near) && (self.rows.contains(p) || self.rows.edges(near).any(|e| project(&e, p).1 < RIM))
    }
}

impl Ground {
    pub const NODES: usize = NODES;

    /// The terrain at each node. Unknown heights take the nearest known one in
    /// their row or column, 0 without any.
    pub fn new(frame: &Frame, terrain: &Terrain) -> Self {
        let step = frame.side / CELLS as f64;
        let origin = P::splat(-frame.side / 2. - APRON as f64 * step);
        let at = |i: usize| origin + P::new((i % NODES) as f64, (i / NODES) as f64) * step;
        let known: Vec<Option<f64>> = (0..NODES * NODES).map(|i| terrain.at(at(i))).collect();
        let heights = (0..known.len()).map(|i| known[i].unwrap_or_else(|| {
            let (x, y) = (i % NODES, i / NODES);
            (1..NODES).find_map(|d| {
                [(x.checked_sub(d), Some(y)), (Some(x + d), Some(y)), (Some(x), y.checked_sub(d)), (Some(x), Some(y + d))].into_iter()
                    .find_map(|(x, y)| known[y.filter(|&y| y < NODES)? * NODES + x.filter(|&x| x < NODES)?])
            }).unwrap_or(0.)
        })).collect();
        Self { step, origin, heights, cuts: vec![] }
    }

    pub fn node(&self, i: usize) -> P {
        self.origin + P::new((i % NODES) as f64, (i / NODES) as f64) * self.step
    }

    /// The nodes within `reach` of a place, with their distances from it.
    pub fn around(&self, p: P, reach: f64, mut visit: impl FnMut(usize, f64)) {
        let lo = ((p - reach - self.origin) / self.step).ceil().max(P::ZERO);
        let hi = ((p + reach - self.origin) / self.step).floor().min(P::splat((NODES - 1) as f64));
        if !(lo.x <= hi.x && lo.y <= hi.y) { return; }
        for y in lo.y as usize..=hi.y as usize {
            for x in lo.x as usize..=hi.x as usize {
                let i = y * NODES + x;
                let d = self.node(i).distance(p);
                if d <= reach { visit(i, d); }
            }
        }
    }

    /// The corners of the triangle around `p` and their weights. Clamped at
    /// the grid's rim.
    pub fn corners(&self, p: P) -> [(usize, f64); 3] {
        let q = ((p - self.origin) / self.step).clamp(P::ZERO, P::splat((NODES - 1) as f64));
        let (x, y) = ((q.x as usize).min(NODES - 2), (q.y as usize).min(NODES - 2));
        let (fx, fy) = (q.x - x as f64, q.y - y as f64);
        let i = y * NODES + x;
        if fx + fy <= 1. {
            [(i, 1. - fx - fy), (i + 1, fx), (i + NODES, fy)]
        } else {
            [(i + NODES + 1, fx + fy - 1.), (i + NODES, 1. - fx), (i + 1, 1. - fy)]
        }
    }

    /// The ground itself, also where a cut has taken it away.
    pub fn at(&self, p: P) -> f64 {
        self.corners(p).iter().map(|&(i, w)| self.heights[i] * w).sum()
    }

    /// Where one stands: in a cut on its floor, the lower one between two.
    pub fn floor(&self, p: P) -> f64 {
        self.cuts.iter().filter(|c| c.contains(p)).map(|c| c.at(self, p)).reduce(f64::min).unwrap_or_else(|| self.at(p))
    }

    /// Cuts a counterclockwise triangle along the grid. Calls `emit` with
    /// convex pieces, each within one plane of the ground.
    pub fn cut(&self, triangle: [P; 3], mut emit: impl FnMut(&[P])) {
        // In cells. The three families of lines are x, y and x + y constant.
        let cells = triangle.map(|p| (p - self.origin) / self.step);
        let mut pieces = vec![cells.to_vec()];
        for axis in [P::X, P::Y, P::ONE] {
            let mut next = vec![];
            for piece in pieces {
                let reach = piece.iter().map(|p| p.dot(axis)).fold([f64::INFINITY, f64::NEG_INFINITY], |[a, b], d| [a.min(d), b.max(d)]);
                let mut rest = piece;
                for k in (reach[0] + 1e-9).ceil() as i64..=(reach[1] - 1e-9).floor() as i64 {
                    let (below, above) = split(&rest, axis, k as f64);
                    if below.len() > 2 { next.push(below); }
                    rest = above;
                }
                if rest.len() > 2 { next.push(rest); }
            }
            pieces = next;
        }
        for piece in pieces {
            let back: Vec<P> = piece.into_iter().map(|p| self.origin + p * self.step).collect();
            emit(&back);
        }
    }
}

/// A convex polygon on both sides of `p · axis = level`.
fn split(polygon: &[P], axis: P, level: f64) -> (Vec<P>, Vec<P>) {
    let (mut below, mut above) = (vec![], vec![]);
    for (i, &a) in polygon.iter().enumerate() {
        let b = polygon[(i + 1) % polygon.len()];
        let (da, db) = (a.dot(axis) - level, b.dot(axis) - level);
        if da <= 0. { below.push(a); }
        if da >= 0. { above.push(a); }
        if da * db < 0. {
            // The same point whichever way round the edge runs.
            let p = if (a.x, a.y) < (b.x, b.y) { a + (b - a) * (da / (da - db)) } else { b + (a - b) * (db / (db - da)) };
            below.push(p);
            above.push(p);
        }
    }
    (below, above)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{ring_area, Polygon};
    use map_format::TileId;

    fn hills() -> (Frame, Ground) {
        let frame = Frame::new(TileId { z: 14, x: 8599, y: 5828 });
        let mut g = Ground::new(&frame, &Terrain::default());
        for i in 0..g.heights.len() {
            let p = g.node(i);
            g.heights[i] = 300. + (p.x * 0.03).sin() * 9. + (p.y * 0.05).cos() * 6.;
        }
        (frame, g)
    }

    #[test]
    fn a_clipping_sliver_does_not_take_a_strip_out_of_the_next_lane() {
        let (_, mut g) = hills();
        let road = Polygon::rectangle([P::new(-6., -6.), P::new(6., -2.)]);
        let sliver = Polygon::new(vec![vec![P::new(-4., 0.), P::new(4., 0.), P::new(1., 0.00024)]]);
        let (lane, rim) = (P::new(0., 0.03), P::new(0., -1.97));
        let heights = [lane, rim].into_iter().flat_map(|p| g.corners(p)).map(|(i, _)| (i, 295.)).collect();
        g.cuts.push(Cut::new(0, Shape(vec![road, sliver]), heights));
        assert_eq!(g.floor(lane), g.at(lane));
        assert!((g.floor(rim) - 295.).abs() < 0.001, "lost the real rim");
    }

    #[test]
    fn pieces_lie_in_the_ground() {
        let (_, g) = hills();
        let triangle = [P::new(3., 4.), P::new(95., 21.), P::new(40., 77.)];
        let mut area = 0.;
        g.cut(triangle, |piece| {
            area += ring_area(piece);
            let middle = piece.iter().sum::<P>() / piece.len() as f64;
            // Any fan of a piece is flat, so the middle fits its corners.
            let (a, b, c) = (piece[0], piece[1], piece[2]);
            let n = (b - a).perp_dot(c - a);
            if n.abs() > 1e-6 {
                let (s, t) = ((middle - a).perp_dot(c - a) / n, (b - a).perp_dot(middle - a) / n);
                let h = g.at(a) * (1. - s - t) + g.at(b) * s + g.at(c) * t;
                assert!((h - g.at(middle)).abs() < 1e-3 / n.abs().min(1.), "{h} {}", g.at(middle));
            }
        });
        assert!((area - ring_area(&triangle)).abs() < 1e-6);
    }

    #[test]
    fn neighbouring_units_share_nodes() {
        let tile = TileId { z: 14, x: 8599, y: 5828 };
        let (a, b) = (Frame::new(tile), Frame::new(TileId { x: tile.x + 1, ..tile }));
        let (ga, gb) = (Ground::new(&a, &Terrain::default()), Ground::new(&b, &Terrain::default()));
        let edge = |f: &Frame, g: &Ground, col: usize| f.unproject(g.node((APRON + 7) * NODES + col));
        let (p, q) = (edge(&a, &ga, APRON + CELLS), edge(&b, &gb, APRON));
        assert!((p.0 - q.0).abs() < 1e-12 && (p.1 - q.1).abs() < 1e-12);
    }
}
