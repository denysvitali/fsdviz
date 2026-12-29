//! Flat shapes laid over the ground, and the meshes they become.
use map_core::geom::{bounds, overlaps};
use map_core::{Ground, Polygon, Shape, P};
use map_format::mesh::{Triangles, Vertex};
use map_format::proto::{Finish, Run};
use map_format::{TileId, LEVELS, RENDER_EXTENT};
use std::collections::HashMap;

/// A render tile's own units about its place in the unit's frame.
#[derive(Clone, Copy, Debug)]
pub struct Local {
    pub tile: TileId,
    /// South-west and north-east corners in the frame.
    pub bounds: [P; 2],
    /// The part in work, also of a tile's own.
    pub rim: [P; 2],
    /// Metres above sea level of h = 0.
    pub base: f64,
    /// Coordinates are multiples of these: tile units along, millimetres up.
    /// The first divides a sixteenth of the tile.
    pub grain: [f64; 2],
}

impl Local {
    pub fn at(&self, p: P, height: f64) -> [i32; 3] {
        let scale = RENDER_EXTENT / (self.bounds[1].x - self.bounds[0].x);
        let round = |v: f64, k: usize| ((v / self.grain[k]).round() * self.grain[k]) as i32;
        [round((p.x - self.bounds[0].x) * scale, 0), round((self.bounds[1].y - p.y) * scale, 0), round((height - self.base) * 1000., 1)]
    }

    pub fn owns(&self, p: P) -> bool {
        p.cmpge(self.bounds[0]).all() && p.cmplt(self.bounds[1]).all()
    }

    pub fn shape(&self) -> Shape {
        Polygon::rectangle(self.rim).into()
    }

    /// `Run::part` of what stands there, 0 in the finest tiles.
    pub fn part(&self, p: P) -> u32 {
        if self.tile.z == LEVELS[2] { return 0; }
        let at = ((p - self.bounds[0]) / (self.bounds[1] - self.bounds[0]) * 4.).floor().clamp(P::ZERO, P::splat(3.));
        (3 - at.y as u32) * 4 + at.x as u32 + 1
    }
}

/// Collects triangles. Vertices with equal coordinates are shared, so smooth
/// surfaces shade smoothly. [`Self::edge`] starts afresh where they mustn't.
#[derive(Default)]
pub struct Builder {
    out: Triangles,
    seen: HashMap<Vertex, u32>,
    part: u32,
}

impl Builder {
    pub fn vertex(&mut self, vertex: Vertex, rgb: u32) -> u32 {
        self.coloured(vertex, rgb, Finish::Unspecified)
    }

    fn coloured(&mut self, vertex: Vertex, rgb: u32, finish: Finish) -> u32 {
        *self.seen.entry(vertex).or_insert_with(|| {
            self.out.vertices.push(vertex);
            match self.out.runs.last_mut() {
                Some(run) if run.rgb == rgb && run.finish == finish as i32 && run.part == self.part => run.vertices += 1,
                _ => self.out.runs.push(Run { vertices: 1, rgb, finish: finish as i32, part: self.part, ..Default::default() }),
            }
            self.out.vertices.len() as u32 - 1
        })
    }

    /// What comes next is another feature, looking like `run`.
    pub fn begin(&mut self, run: Run) {
        self.seen.clear();
        self.out.runs.push(Run { part: self.part, ..run });
    }

    /// What comes next belongs to this sixteenth ([`Local::part`]).
    pub fn part(&mut self, part: u32) {
        self.part = part;
    }

    /// Starts another wall with these bits of `Run::walls`.
    pub fn wall(&mut self, bits: u32) {
        self.seen.clear();
        if let Some(run) = self.out.runs.last_mut() { run.walls.push(bits); }
    }

    pub fn edge(&mut self) {
        self.seen.clear();
    }

    /// Counterclockwise seen from outside. Drops what rounding collapsed.
    pub fn face(&mut self, [a, b, c]: [[i32; 3]; 3], rgb: u32) {
        self.textured([a, b, c].map(|at| Vertex { at, uv: [0; 2] }), rgb);
    }

    pub fn textured(&mut self, points: [Vertex; 3], rgb: u32) {
        self.finished(points, rgb, Finish::Unspecified);
    }

    pub fn finished(&mut self, [a, b, c]: [Vertex; 3], rgb: u32, finish: Finish) {
        let area = [(0, 1), (1, 2), (2, 0)].map(|(i, j)| {
            let d = |v: Vertex, k: usize| i64::from(v.at[k] - a.at[k]);
            d(b, i) * d(c, j) - d(b, j) * d(c, i)
        });
        if area == [0; 3] { return; }
        let ids = [a, b, c].map(|v| self.coloured(v, rgb, finish));
        self.out.indices.extend(ids);
    }

    /// One two-sided sheet. Subtract whole periods before packing so a
    /// pattern remains continuous across spans, including at tile seams.
    pub fn net(&mut self, span: [([i32; 3], P); 4], rgb: u32) {
        let offset = span[0].1.floor();
        let [a, b, c, d] = span.map(|(at, grid)| Vertex {
            at, uv: ((grid - offset) * 64.).to_array().map(|v| v.round() as i32),
        });
        self.edge();
        self.finished([a, b, c], rgb, Finish::WireMesh);
        self.finished([a, c, d], rgb, Finish::WireMesh);
    }

    /// A convex piece of something flat, seen from above or below. Rounding can
    /// turn a sliver over. Those are left out.
    pub fn fan(&mut self, up: bool, piece: &[P], at: impl Fn(P) -> [i32; 3]) {
        self.tinted_fan(up, piece, at, 0);
    }

    pub fn tinted_fan(&mut self, up: bool, piece: &[P], at: impl Fn(P) -> [i32; 3], rgb: u32) {
        self.mapped_fan(up, piece, |p| Vertex { at: at(p), uv: [0; 2] }, rgb);
    }

    pub fn mapped_fan(&mut self, up: bool, piece: &[P], at: impl Fn(P) -> Vertex, rgb: u32) {
        self.finished_fan(up, piece, at, rgb, Finish::Unspecified);
    }

    pub fn finished_fan(&mut self, up: bool, piece: &[P], at: impl Fn(P) -> Vertex, rgb: u32, finish: Finish) {
        for i in 1..piece.len() - 1 {
            let [a, b, c] = [piece[0], piece[i], piece[i + 1]].map(&at);
            let side = |p: Vertex, k: usize| i64::from(p.at[k] - a.at[k]);
            // y runs south.
            if side(b, 0) * side(c, 1) >= side(b, 1) * side(c, 0) { continue; }
            self.finished(if up { [a, b, c] } else { [a, c, b] }, rgb, finish);
        }
    }

    /// The actual triangles may differ from the terrain grid, for example
    /// where the beach meets the water. Sample the mesh we're about to ship.
    pub fn height_at(&self, local: &Local, p: P) -> Option<f64> {
        let foot = local.at(p, local.base);
        self.out.indices.chunks_exact(3).find_map(|f| {
            let t = [f[0], f[1], f[2]].map(|i| self.out.vertices[i as usize].at);
            rise(t, foot).map(|up| local.base + up)
        })
    }

    pub fn finish(self) -> Triangles {
        self.out
    }
}

/// Signed metres from a point to a triangle directly above or below it.
/// The nearly vertical faces in a millimetre sliver are not ground.
pub fn rise(t: [[i32; 3]; 3], [x, y, h]: [i32; 3]) -> Option<f64> {
    let [a, b, c] = t.map(|c| [f64::from(c[0] - x), f64::from(c[1] - y), f64::from(c[2] - h)]);
    let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    if area.abs() < 40. { return None; }
    let w = [b[0] * c[1] - b[1] * c[0], c[0] * a[1] - c[1] * a[0], a[0] * b[1] - a[1] * b[0]].map(|v| v / area);
    w.iter().all(|w| *w >= 0.).then(|| (w[0] * a[2] + w[1] * b[2] + w[2] * c[2]) * 1e-3)
}

/// The ground at one level of detail: every `stride`th node of the grid.
#[derive(Clone, Copy)]
pub struct Surface<'a> {
    pub ground: &'a Ground,
    pub stride: usize,
}

impl Surface<'_> {
    pub fn step(&self) -> f64 {
        self.ground.step * self.stride as f64
    }

    pub fn at(&self, p: P) -> f64 {
        if self.stride == 1 { return self.ground.at(p); }
        let step = self.step();
        let q = (p - self.ground.origin) / step;
        // The apron is a whole number of strides, so tile corners are nodes.
        let last = ((Ground::NODES - 1) / self.stride) as f64;
        let q = q.clamp(P::ZERO, P::splat(last));
        let cell = q.floor().min(P::splat(last - 1.));
        let (fx, fy) = ((q - cell).x, (q - cell).y);
        let h = |dx: f64, dy: f64| {
            let (x, y) = ((cell.x + dx) as usize * self.stride, (cell.y + dy) as usize * self.stride);
            self.ground.heights[y * Ground::NODES + x]
        };
        if fx + fy <= 1. {
            h(0., 0.) + (h(1., 0.) - h(0., 0.)) * fx + (h(0., 1.) - h(0., 0.)) * fy
        } else {
            h(1., 1.) + (h(0., 1.) - h(1., 1.)) * (1. - fx) + (h(1., 0.) - h(1., 1.)) * (1. - fy)
        }
    }
}

/// Splits a shape into cells of `step` metres from the corner of `area`, each
/// further cut by its diagonal. Whole cells cost no overlay, so the pieces
/// follow the outline and stay few inside. Pieces are counterclockwise.
pub fn cells(shape: &Shape, area: [P; 2], step: f64, emit: &mut impl FnMut(&[P])) {
    let count = ((area[1].x - area[0].x) / step).round() as i64;
    split(shape, area[0], step, [0, 0, count, count], emit);
}

fn split(shape: &Shape, origin: P, step: f64, [x0, y0, x1, y1]: [i64; 4], emit: &mut impl FnMut(&[P])) {
    let corner = |x: i64, y: i64| origin + P::new(x as f64, y as f64) * step;
    let rect = [corner(x0, y0), corner(x1, y1)];
    if shape.is_empty() || !overlaps(shape.bounds(), rect) { return; }
    if !crossed(shape, rect) {
        if !shape.contains((rect[0] + rect[1]) / 2.) { return; }
        for y in y0..y1 {
            for x in x0..x1 {
                let [sw, se, ne, nw] = [corner(x, y), corner(x + 1, y), corner(x + 1, y + 1), corner(x, y + 1)];
                emit(&[sw, se, nw]);
                emit(&[se, ne, nw]);
            }
        }
        return;
    }
    let (w, h) = (x1 - x0, y1 - y0);
    if w <= 1 && h <= 1 {
        let [sw, se, ne, nw] = [corner(x0, y0), corner(x1, y0), corner(x1, y1), corner(x0, y1)];
        for half in [vec![sw, se, nw], vec![se, ne, nw]] {
            for piece in &shape.and(&Polygon::new(vec![half]).into()).0 {
                let (points, faces) = piece.triangulate();
                for f in faces { emit(&f.map(|i| points[i as usize])); }
            }
        }
        return;
    }
    let halves = if w >= h { [[x0, y0, x0 + w / 2, y1], [x0 + w / 2, y0, x1, y1]] } else { [[x0, y0, x1, y0 + h / 2], [x0, y0 + h / 2, x1, y1]] };
    for half in halves {
        let part = shape.and(&Polygon::rectangle([corner(half[0], half[1]), corner(half[2], half[3])]).into());
        split(&part, origin, step, half, emit);
    }
}

/// Whether any outline runs through the inside of a rectangle, rather than
/// along its rim.
fn crossed(shape: &Shape, [lo, hi]: [P; 2]) -> bool {
    const RIM: f64 = 2e-3;
    let inner = [lo + RIM, hi - RIM];
    shape.0.iter().flat_map(|p| &p.rings).any(|ring| (0..ring.len()).any(|i| {
        let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
        overlaps(bounds([&a, &b]), inner) && through(a, b, inner)
    }))
}

fn through(a: P, b: P, [lo, hi]: [P; 2]) -> bool {
    let d = b - a;
    let (mut from, mut to) = (0f64, 1f64);
    for (p, d, lo, hi) in [(a.x, d.x, lo.x, hi.x), (a.y, d.y, lo.y, hi.y)] {
        if d == 0. {
            if p < lo || p > hi { return false; }
            continue;
        }
        let (s, t) = ((lo - p) / d, (hi - p) / d);
        from = from.max(s.min(t));
        to = to.min(s.max(t));
    }
    from < to
}

/// The points where a segment crosses the grid's three families of lines,
/// with its ends, in order. Between them the ground is straight.
pub fn stations(surface: &Surface, a: P, b: P) -> Vec<P> {
    let step = surface.step();
    let (p, q) = ((a - surface.ground.origin) / step, (b - surface.ground.origin) / step);
    let mut at = vec![0., 1.];
    for axis in [P::X, P::Y, P::ONE] {
        let (s, t) = (p.dot(axis), q.dot(axis));
        let (lo, hi) = (s.min(t), s.max(t));
        for k in lo.ceil() as i64..=hi.floor() as i64 {
            let f = (k as f64 - s) / (t - s);
            if f > 1e-6 && f < 1. - 1e-6 { at.push(f); }
        }
    }
    at.sort_by(f64::total_cmp);
    at.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
    at.into_iter().map(|f| a.lerp(b, f)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::geom::ring_area;

    #[test]
    fn a_foot_follows_its_own_triangle_and_stops_at_the_edge() {
        let t = [[0, 0, 0], [100, 0, 1200], [0, 100, 600]];
        assert_eq!(rise(t, [0, 0, 1000]), Some(-1.));
        assert_eq!(rise(t, [50, 50, 0]), Some(0.9));
        assert_eq!(rise(t, [50, 51, 0]), None);
        assert_eq!(rise([t[0], t[1], [0, 0, 3000]], [0, 0, 0]), None);
    }

    #[test]
    fn cells_cover_a_shape_once() {
        let area = [P::ZERO, P::splat(64.)];
        let hole = Polygon::rectangle([P::splat(20.3), P::splat(31.7)]).into();
        let shape = Shape::from(Polygon::new(vec![vec![P::new(3., 1.), P::new(60., 9.), P::new(50., 63.), P::new(5., 40.)]])).minus(&hole);
        let (mut total, mut count) = (0., 0);
        cells(&shape, area, 4., &mut |piece| {
            assert!(ring_area(piece) > 0.);
            total += ring_area(piece);
            count += 1;
        });
        assert!((total - shape.area()).abs() < 0.1, "{total} {}", shape.area());
        assert!(count < 700, "{count}");
    }

    #[test]
    fn strides_agree_at_shared_nodes() {
        let town = map_core::fixture::town();
        let ground = Ground::new(&town.frame, &town.terrain);
        let coarse = Surface { ground: &ground, stride: 4 };
        let corner = town.frame.bounds(town.frame.tile)[0];
        for k in [0., 4., 100.] {
            let p = corner + P::splat(k * ground.step);
            assert!((coarse.at(p) - ground.at(p)).abs() < 1e-6);
        }
        let cuts = stations(&coarse, P::new(1., 1.), P::new(90., 30.));
        assert!(cuts.windows(2).all(|w| {
            let middle = (w[0] + w[1]) / 2.;
            (coarse.at(middle) - (coarse.at(w[0]) + coarse.at(w[1])) / 2.).abs() < 1e-6
        }));
    }
}
