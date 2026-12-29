//! The inside corners of a road tunnel, above its raised walks.
use super::{cells, stations, Bore, Builder, Deck, Local, Shape, Surface, P};
use glam::DVec3;
use map_core::geom::{self, Rows};

/// Opposing single lanes have one low divider inside the common roof.
/// Only its first road builds the divider. Sample both ways in travel
/// order, independently of the direction the deck was assembled in.
pub(super) fn median(out: &mut Builder, local: &Local, deck: &Deck, roads: &map_core::Roads) {
    for &[i, j] in &roads.shared_bores {
        if !deck.roads.contains(&i) { continue; }
        let (a, b) = (&roads.roads[i], &roads.roads[j]);
        if a.lanes != 1 || b.lanes != 1 { continue; }
        let (x, y) = (geom::length(&a.line), geom::length(&b.line));
        let n = (x.max(y) / 2.).ceil() as usize;
        let line: Vec<_> = (0..=n).filter_map(|k| {
            let t = k as f64 / n as f64;
            Some(geom::at(&a.line, x * t)?.0.midpoint(geom::at(&b.line, y * (1. - t))?.0))
        }).collect();
        for part in local.shape().clip(&line, true) {
            for w in part.windows(2) {
                let ends = [w[0], w[1]];
                let Some(along) = (w[1] - w[0]).try_normalize() else { continue };
                // Reserve three clear metres at each lane axis, including
                // on a bend where the middle of the chord cuts the corner.
                if [ends[0], ends[0].midpoint(ends[1]), ends[1]].iter().any(|&p|
                    geom::project(&a.line, p).1.min(geom::project(&b.line, p).1) < 1.71) { continue; }
                let floor = ends.map(|p| deck.height(p));
                let step = floor.map(|z| z + 0.24);
                super::block(out, local, ends, along.perp() * 0.20, floor.map(|z| z - 0.06), step, 0);
                super::block(out, local, ends, along.perp() * 0.13, step, floor.map(|z| z + 0.78), 0);
            }
        }
    }
}

/// Foot, projecting plinth, return to the wall and top of slab.
type Section = [DVec3; 4];

/// Two chords of a quarter ellipse over a typical 1.4 m walk, in metres
/// out from the kerb and down from the ceiling.
const KNEE: f64 = 1.;
const KNEE_DROP: f64 = 0.22;
const DROP: f64 = 0.75;

pub(super) struct Profile<'a> {
    deck: &'a Deck,
    length: f64,
    kerbs: Rows,
    joins: Vec<Rows>,
    knee: Shape,
    cuts: Vec<P>,
    axis: usize,
    step: f64,
    panels: Vec<[Section; 2]>,
}

/// Closest point on an edge within reach, even beside a bend.
fn nearest(edges: &Rows, p: P, reach: f64) -> Option<P> {
    edges.edges([p - reach, p + reach]).map(|[a, b]| {
        let d = b - a;
        a + d * ((p - a).dot(d) / d.length_squared().max(1e-12)).clamp(0., 1.)
    }).min_by(|a, b| a.distance_squared(p).total_cmp(&b.distance_squared(p)))
        .filter(|q| q.distance_squared(p) <= reach * reach)
}

/// Between two joined bores only the common opening is clear. The slab
/// above a low side road and a step between diverging carriageways both
/// need a return. The road stage leaves a narrow cut between the outlines
/// to prevent slivers of one becoming full-height walls in the other.
pub(super) struct Join<'a> {
    deck: &'a Deck,
    edges: Rows,
}

impl<'a> Join<'a> {
    pub(super) fn new(deck: &'a Deck) -> Self {
        Self { deck, edges: Rows::new(&deck.outline) }
    }

    pub(super) fn touches(&self, p: P, height: f64) -> bool {
        (self.deck.height(p) - height).abs() < 1.5 && self.edges.contains(p)
    }

    /// Cut the wall where the opening actually starts. A single terrain
    /// panel can straddle a side street. Testing only its midpoint can
    /// leave a hole outside the corner or a wall across part of a lane.
    pub(super) fn split(&self, a: P, b: P, points: &mut Vec<P>) {
        let side = b - a;
        let area = [a.min(b) - 0.03, a.max(b) + 0.03];
        for [u, v] in self.edges.edges(area) {
            let edge = v - u;
            let det = side.perp_dot(edge);
            if det.abs() > 1e-9 {
                let s = (u - a).perp_dot(edge) / det;
                let t = (u - a).perp_dot(side) / det;
                if (0. ..=1.).contains(&s) && (0. ..=1.).contains(&t) { points.push(a + side * s); }
            }
            // Collinear, or only separated by the road stage's 2 cm cut.
            for q in [u, v] {
                let t = (q - a).dot(side) / side.length_squared().max(1e-12);
                let p = a + side * t;
                if (0. ..=1.).contains(&t) && p.distance(q) < 0.03 { points.push(p); }
            }
        }
    }

    pub(super) fn close(&self, out: &mut Builder, local: &Local, surface: &Surface, from: &Deck, side: [P; 2]) {
        let other = side.map(|p| nearest(&self.edges, p, 0.16).unwrap_or(p));
        let height = |deck: &Deck, p: P| [deck.height(p), deck.ceiling(p, surface.at(p))];
        let [a, b] = side.map(|p| height(from, p));
        let [c, d] = other.map(|p| height(self.deck, p));
        for k in 0..2 {
            // Exactly one of the two decks closes each level. A level
            // join can still have horizontal separation.
            let diff = (a[k] + b[k]) - (c[k] + d[k]);
            if diff < 0. || diff == 0. && from.roads > self.deck.roads { continue; }
            let [p, q] = [local.at(side[0], a[k]), local.at(side[1], b[k])];
            let [r, s] = [local.at(other[0], c[k]), local.at(other[1], d[k])];
            out.edge();
            out.face([p, r, s], 0);
            out.face([p, s, q], 0);
        }
    }
}

impl<'a> Profile<'a> {
    pub(super) fn new(deck: &'a Deck, near: &[&Deck], local: &Local, surface: &Surface) -> Option<Self> {
        let length = geom::length(&deck.line);
        if length < 100. || deck.bore.inside < Bore::STREET.inside || deck.bore.inside - deck.bore.low < 0.3
            || deck.asphalt.is_empty() || deck.asphalt == deck.outline { return None; }
        let knee = deck.asphalt.buffer(KNEE);
        // Where the walk runs out, leave room for the entire wall panel
        // beside the opening, even if both its ends have a wide walk.
        let mut joins = vec![Rows::new(&knee.minus(&deck.outline))];
        joins.extend(near.iter().map(|d| Rows::new(&d.outline)));
        // Clipping the three bands independently rounds a shared point
        // slightly differently. Use the original edges' grid intersections,
        // including on tile boundaries, before rounding to render units.
        let area = [local.rim[0] - 0.01, local.rim[1] + 0.01];
        let mut cuts = vec![];
        for shape in [&deck.outline, &deck.asphalt, &knee] {
            for ring in shape.0.iter().flat_map(|s| &s.rings) {
                for (i, &a) in ring.iter().enumerate() {
                    let b = ring[(i + 1) % ring.len()];
                    if geom::overlaps(geom::bounds([&a, &b]), area) {
                        cuts.extend(stations(surface, a, b).into_iter().filter(|p| p.cmpge(area[0]).all() && p.cmple(area[1]).all()));
                    }
                }
            }
        }
        let [lo, hi] = geom::bounds(&cuts);
        let axis = usize::from(hi.y - lo.y > hi.x - lo.x);
        cuts.sort_unstable_by(|a, b| a[axis].total_cmp(&b[axis]).then_with(|| a[1 - axis].total_cmp(&b[1 - axis])));
        cuts.dedup();
        Some(Self { deck, length, kerbs: Rows::new(&deck.asphalt), joins, knee, cuts, axis, step: surface.step(), panels: vec![] })
    }

    fn cut(&self, p: P) -> Option<usize> {
        const TOL: f64 = 0.006;
        let k = self.axis;
        let start = self.cuts.partition_point(|q| q[k] < p[k] - TOL);
        (start..self.cuts.len()).take_while(|&i| self.cuts[i][k] <= p[k] + TOL)
            .find(|&i| p.distance_squared(self.cuts[i]) < TOL * TOL)
    }

    // The terrain grid runs through the frame origin. At a grid corner
    // sub-centimetre slivers can disappear from just one of the bands.
    fn node(&self, p: P) -> P {
        let q = (p / self.step).round() * self.step;
        if q.distance_squared(p) < 0.012_f64.powi(2) { q } else { p }
    }

    fn snap(&self, p: P) -> P {
        self.node(self.cut(p).map_or(p, |i| self.cuts[i]))
    }

    /// Fade to the square section at the mouths, at a fork and where the
    /// bore narrows or loses headroom. Always measured before tile clipping.
    fn scale(&self, p: P, kerb: P, clearance: f64) -> f64 {
        // A nominally tall bore can duck under a shallow bank. Use only
        // the last half metre of headroom and respect a higher signed limit.
        let room = (1. - (Bore::STREET.inside - clearance) / 0.5).min((clearance - self.deck.bore.low) / DROP);
        if room <= 0. { return 0.; }
        // At least 3 m of asphalt on this side of the road axis.
        let (s, half) = geom::project(&self.deck.line, kerb);
        let mut away = s.min(self.length - s);
        for join in &self.joins {
            if let Some(q) = nearest(join, p, 18.) { away = away.min(q.distance(p)); }
        }
        ((away - 10.) / 8.).min((half - 3.) / 0.5).min(room).clamp(0., 1.)
    }

    fn section(&self, surface: &Surface, p: P) -> Section {
        let road = self.deck.height(p);
        let ground = surface.at(p);
        let clearance = self.deck.bore.height(ground - road);
        // Measure towards the kerb at the shared endpoint, so successive
        // panels meet even on a bend. Keep the original foot and slab.
        let lip = nearest(&self.kerbs, p, 3.).filter(|q| q.distance(p) > 0.5)
            .map_or(p, |q| p + (q - p).normalize() * (0.1 * self.scale(p, q, clearance)));
        [p.extend(road.min(ground - 0.1)), lip.extend(road + 0.72), p.extend(road + 0.8), p.extend(road + clearance + Bore::COVER)]
    }

    pub(super) fn side(&mut self, surface: &Surface, a: P, b: P) {
        let a = self.snap(a);
        let b = self.snap(b);
        if a == b { return; }
        let end = self.section(surface, b);
        let start = if let Some([first, last]) = self.panels.last_mut().filter(|pair| pair[1][0].truncate() == a) {
            // Drop a terrain station only if all four edges continue
            // straight through it to within a fraction of a millimetre.
            let t = first[0].distance(last[0]) / first[0].distance(end[0]);
            if t < 1. && (0..4).all(|i| last[i].distance(first[i].lerp(end[i], t)) < 0.0001) {
                *last = end;
                return;
            }
            *last
        } else { self.section(surface, a) };
        self.panels.push([start, end]);
    }

    pub(super) fn draw(self, out: &mut Builder, local: &Local, surface: &Surface, asphalt: &Shape, walk: &Shape) {
        // Share vertices along the wall, with sharp edges at the bevel.
        for k in 0..3 {
            out.edge();
            for [a, b] in &self.panels {
                let plain = [a, b].iter().all(|s| s[0].truncate() == s[1].truncate());
                if plain && k < 2 { continue; }
                let low = if plain { 0 } else { k };
                let [p, q, r, s] = [b[low], a[low], a[k + 1], b[k + 1]].map(|v| local.at(v.truncate(), v.z));
                out.face([p, q, r], 0);
                out.face([p, r, s], 0);
            }
        }
        out.edge();
        // Insert the knee in plan so even a whole walk inside one terrain
        // triangle gets both faces. Keep the full ceiling over all asphalt.
        let shoulder = |p| {
            let p = self.node(p);
            let road = self.deck.height(p);
            let clearance = self.deck.bore.height(surface.at(p) - road);
            let drop = nearest(&self.kerbs, p, 3.).map_or(0., |q| {
                let d = q.distance(p);
                if d < 0.015 { return 0.; }
                let drop = KNEE_DROP * (d / KNEE).min(1.) + (DROP - KNEE_DROP) * ((d - KNEE) / 0.4).clamp(0., 1.);
                drop * self.scale(p, q, clearance)
            });
            local.at(p, road + clearance - drop)
        };
        // Project each shared corner onto the long road line only once.
        let corners: Vec<_> = self.cuts.iter().copied().map(shoulder).collect();
        let at = |p| self.cut(p).map_or_else(|| shoulder(p), |i| corners[i]);
        for part in [walk.and(&self.knee), walk.minus(&self.knee)] {
            cells(&part, local.rim, surface.step(), &mut |piece| {
                // Rounding may flip a thin triangle in plan while it
                // still spans a substantial height on the steep face.
                for i in 1..piece.len() - 1 {
                    out.face([piece[0], piece[i + 1], piece[i]].map(at), 0);
                }
            });
        }
        cells(asphalt, local.rim, surface.step(), &mut |piece| out.fan(false, piece, |p| {
            let p = self.snap(p);
            local.at(p, self.deck.ceiling(p, surface.at(p)))
        }));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::solid::{deck, Meshes};
    use map_core::{fixture, Ground, Material, Structure, Terrain};
    use map_format::{mesh::Triangles, RENDER_EXTENT};

    fn site(p: P) -> (Local, Ground) {
        let frame = fixture::town().frame;
        let tile = frame.tile.descendants(16).find(|&t| {
            let [lo, hi] = frame.bounds(t);
            lo.cmple(p).all() && hi.cmpgt(p).all()
        }).unwrap();
        let bounds = frame.bounds(tile);
        let local = Local { tile, bounds, rim: bounds, base: 400., grain: [1.; 2] };
        let ground = Ground::new(&frame, &Terrain { origin: P::splat(-2000.), step: 4000., columns: 2, heights: vec![420.; 4] });
        (local, ground)
    }

    fn tunnel(line: Vec<P>, width: f64) -> Deck {
        let asphalt = geom::stroke(&line, width, geom::Cap::Butt);
        let outline = geom::stroke(&line, width + 2.8, geom::Cap::Butt);
        Deck { structure: Structure::Tunnel, layer: -1, heights: vec![400.; line.len()], line, outline, asphalt, roads: vec![0], bore: Bore::STREET }
    }

    fn render(local: &Local, ground: &Ground, decks: &[Deck]) -> Triangles {
        let mut meshes = Meshes::new();
        let roads = map_core::Roads { decks: decks.to_vec(), ..Default::default() };
        for d in &roads.decks {
            deck(&mut meshes, local, &Surface { ground, stride: 1 }, d, (&Shape::default(), &Default::default()), &roads, (&Shape::default(), &[]));
        }
        meshes.remove(&(Material::TunnelLining as i32)).unwrap().finish().encode(Material::TunnelLining).decode().unwrap()
    }

    /// Cut across the finished triangles at x. Intersect upwards at y, or
    /// sideways at height h, retaining every hit (including double skins).
    fn hits(mesh: &Triangles, local: &Local, x: f64, at: f64, up: bool) -> Vec<f64> {
        let metre = (local.bounds[1].x - local.bounds[0].x) / RENDER_EXTENT;
        let mut hits = vec![];
        for f in mesh.indices.chunks_exact(3) {
            let points = [f[0], f[1], f[2]].map(|i| {
                let [u, v, z] = mesh.vertices[i as usize].at.map(f64::from);
                let (y, h) = (local.bounds[1].y - v * metre, z / 1000.);
                (local.bounds[0].x + u * metre, if up { P::new(y, h) } else { P::new(h, y) })
            });
            let mut cut = (0..3).filter_map(|i| {
                let ((a, p), (b, q)) = (points[i], points[(i + 1) % 3]);
                ((a < x) != (b < x)).then(|| p.lerp(q, (x - a) / (b - a)))
            });
            let (Some(a), Some(b)) = (cut.next(), cut.next()) else { continue };
            if (a.x < at) != (b.x < at) { hits.push(a.lerp(b, (at - a.x) / (b.x - a.x)).y); }
        }
        hits.sort_by(f64::total_cmp);
        hits
    }

    #[test]
    fn a_single_lining_turns_above_the_walk_and_returns_at_the_plinth() {
        let (local, ground) = site(P::splat(80.));
        let d = tunnel(vec![P::new(20., 80.), P::new(320., 80.)], 7.4);
        let mesh = render(&local, &ground, std::slice::from_ref(&d));
        let x = 147.35;
        for side in [-1., 1.] {
            for mouth in [20.05, 319.95] {
                let roof = hits(&mesh, &local, mouth, 80. + side * 5., true);
                assert!(matches!(roof.as_slice(), [h] if (h - 5.2).abs() < 0.001), "{mouth}: {roof:?}");
            }
            for (off, expected) in [(0., 5.2), (2., 5.2), (3.69, 5.2), (4.65, 4.99), (4.95, 4.65)] {
                let above: Vec<_> = hits(&mesh, &local, x, 80. + side * off, true).into_iter().filter(|h| *h > 1.).collect();
                assert_eq!(above.len(), 1, "{off}: {above:?}");
                assert!((above[0] - expected).abs() < 0.02, "{off}: {above:?}");
            }
        }
        for (h, expected) in [(0.7, 5.), (0.76, 5.05), (1.4, 5.1), (4.3, 5.1)] {
            let walls = hits(&mesh, &local, x, h, false);
            assert_eq!(walls.len(), 2, "{h}: {walls:?}");
            assert!(walls.iter().all(|y| ((y - 80.).abs() - expected).abs() < 0.01), "{h}: {walls:?}");
        }
        // Same section with no spare headroom, for a mesh budget comparison.
        let plain = render(&local, &ground, &[Deck { bore: Bore { low: 5.2, ..Bore::STREET }, ..d }]);
        assert!(mesh.indices.len() <= 2 * plain.indices.len());
    }

    #[test]
    fn a_box_stays_square_when_short_low_or_narrow() {
        let (local, ground) = site(P::splat(80.));
        for (bore, length, width, depth) in [
            (Bore::STREET, 45., 7.4, 20.),
            (Bore::SERVICE, 240., 7.4, 20.),
            (Bore { low: 3.9, inside: 4.5 }, 240., 7.4, 20.),
            (Bore::STREET, 240., 7.4, 4.),
            (Bore::STREET, 240., 7.4, 5.1),
            (Bore::STREET, 240., 4.5, 20.),
        ] {
            let mut d = tunnel(vec![P::new(20., 80.), P::new(20. + length, 80.)], width);
            d.bore = bore;
            d.heights.fill(420. - depth);
            let mesh = render(&local, &ground, &[d]);
            let mut heights: Vec<_> = mesh.vertices.iter().map(|v| v.at[2]).collect();
            heights.sort_unstable();
            heights.dedup();
            assert_eq!(heights.len(), 3, "{bore:?} {length} {width}: {heights:?}");
        }
    }

    #[test]
    fn a_higher_signed_clearance_limits_the_drop_even_over_the_walk() {
        let (local, ground) = site(P::splat(80.));
        let mut d = tunnel(vec![P::new(20., 80.), P::new(320., 80.)], 7.4);
        d.bore.low = 4.8;
        let mesh = render(&local, &ground, &[d]);
        for y in [74.93, 85.07] {
            let roof = hits(&mesh, &local, 147.5, y, true);
            assert!(matches!(roof.last(), Some(h) if (4.8..4.9).contains(h)), "{roof:?}");
        }
    }

    #[test]
    fn a_gap_in_the_walk_between_two_wall_stations_is_kept_clear() {
        let (local, ground) = site(P::splat(80.));
        let mut d = tunnel(vec![P::new(20., 80.), P::new(320., 80.)], 7.4);
        let bay = map_core::Polygon::rectangle([P::new(147., 83.), P::new(148., 85.1)]);
        d.asphalt = d.asphalt.or(&bay.into());
        let mesh = render(&local, &ground, &[d]);
        for h in [0.5, 0.72, 1.4, 4.9] {
            let walls = hits(&mesh, &local, 147.5, h, false);
            assert!((walls.last().unwrap() - 85.1).abs() < 0.01, "{h}: {walls:?}");
        }
        let roof = hits(&mesh, &local, 147.5, 85.05, true);
        assert!(matches!(roof.as_slice(), [h] if (h - 5.2).abs() < 0.001), "{roof:?}");
    }

    #[test]
    fn both_tiles_cut_the_same_section_on_a_bend_and_grade() {
        let (west, ground) = site(P::new(-50., 80.));
        let (east, _) = site(P::new(50., 80.));
        let mut d = tunnel(vec![P::new(-150., 50.), P::new(-30., 74.), P::new(45., 89.), P::new(160., 125.)], 7.4);
        d.heights = vec![393., 399., 403., 409.];
        let seam = |local: &Local, border: i32| {
            let mesh = render(local, &ground, std::slice::from_ref(&d));
            // A sloping wall's bevel can project a few cm over the cut.
            let mut points: Vec<_> = mesh.vertices.iter().map(|v| {
                let [x, y, h] = v.at;
                [x - border, y, h]
            }).filter(|p| p[0].abs() <= 16).collect();
            points.sort_unstable();
            points.dedup();
            points
        };
        let left = seam(&west, RENDER_EXTENT as i32);
        assert!(left.len() >= 14, "{left:?}");
        assert_eq!(left, seam(&east, 0));
    }

    #[test]
    fn the_ceiling_has_no_free_edge_between_the_walls_on_a_bend() {
        let (local, ground) = site(P::splat(80.));
        for width in [7.4, 10.5, 11.25] {
            let d = tunnel(vec![P::new(20., 80.), P::new(120., 80.), P::new(190., 92.), P::new(240., 109.), P::new(340., 117.)], width);
            let mesh = render(&local, &ground, std::slice::from_ref(&d));
            let mut edges = std::collections::BTreeMap::new();
            for f in mesh.indices.chunks_exact(3) {
                let t = [f[0], f[1], f[2]].map(|i| mesh.vertices[i as usize].at);
                if t.iter().any(|p| p[2] < 4000) { continue; }
                for i in 0..3 {
                    let mut e = [t[i], t[(i + 1) % 3]];
                    e.sort_unstable();
                    *edges.entry(e).or_insert(0) += 1;
                }
            }
            let walls = Rows::new(&d.outline);
            let metre = (local.bounds[1].x - local.bounds[0].x) / RENDER_EXTENT;
            for (edge, count) in edges {
                if count == 2 { continue; }
                let [a, b] = edge.map(|[x, y, _]| P::new(local.bounds[0].x + f64::from(x) * metre, local.bounds[1].y - f64::from(y) * metre));
                assert!(count == 1 && nearest(&walls, a.lerp(b, 0.5), 0.01).is_some(), "{edge:?} used {count} times");
            }
        }
    }

    #[test]
    fn a_branch_that_starts_part_way_across_a_panel_has_a_closed_corner() {
        let (local, ground) = site(P::splat(80.));
        let main = tunnel(vec![P::new(20., 80.), P::new(95., 80.)], 7.2);
        let mut branch = tunnel(vec![P::new(47.239, 80.), P::new(47.239, 144.)], 5.2);
        branch.roads = vec![1];
        let mesh = render(&local, &ground, &[main, branch]);
        // The branch is 4 m from axis to outside wall.
        for (x, closed) in [(43.17, true), (43.31, false), (51.16, false), (51.31, true)] {
            let wall = hits(&mesh, &local, x, 1.6, false).into_iter().any(|y| (y - 85.).abs() < 0.05);
            assert_eq!(wall, closed, "x={x}");
        }
    }

    #[test]
    fn the_opening_between_two_passages_has_a_sill_and_a_lintel() {
        let (local, ground) = site(P::splat(80.));
        let one = tunnel(vec![P::new(20., 80.), P::new(95., 80.)], 7.2);
        let mut two = tunnel(vec![P::new(20., 90.02), P::new(95., 90.02)], 7.2);
        // Both leave the same junction but on different grades.
        two.line.push(one.line[1]);
        two.heights = vec![401., 401., 400.];
        two.bore = Bore::SERVICE;
        two.roads = vec![1];
        let mesh = render(&local, &ground, &[one, two]);
        let across = |h| hits(&mesh, &local, 69.45, h, false).into_iter().filter(|y| (y - 85.).abs() < 0.05).count();
        assert_eq!(across(0.58), 1);
        assert_eq!(across(2.30), 0);
        assert_eq!(across(4.54), 1);
    }

    #[test]
    fn a_buried_motorway_fork_has_neither_a_lip_nor_a_wall_in_the_exit() {
        let (local, ground) = site(P::splat(80.));
        let mut inputs = fixture::town();
        inputs.features = ["motorway", "motorway_link"].into_iter().enumerate().map(|(i, class)| {
            let line = if i == 0 { [(1, 20., 80.), (2, 120., 80.), (3, 340., 80.)] }
                else { [(2, 120., 80.), (4, 240., 140.), (5, 320., 185.)] };
            map_core::Feature {
                id: map_core::Id::new(map_core::Kind::OsmWay, i as u64 + 1), source: 0, evidence: map_core::Evidence::Mapped,
                tags: [("highway", class), ("lanes", "2"), ("oneway", "yes"), ("tunnel", "yes"), ("layer", "-1")].map(|(k, v)| (k.into(), v.into())).into(),
                geometry: map_core::Geometry::Line(line.into_iter().map(|(id, x, y)| (id, P::new(x, y))).collect()),
            }
        }).collect();
        let (mut roads, _) = map_roads::build(&inputs);
        assert_eq!(roads.decks.len(), 2);
        for d in &mut roads.decks { d.heights.fill(400.); }
        let mesh = render(&local, &ground, &roads.decks);
        for x in [127., 132., 136.] {
            for h in [0.55, 0.75, 1.4, 4.4] {
                let walls = hits(&mesh, &local, x, h, false);
                assert_eq!(walls.len(), 2, "{x} {h}: {walls:?}");
            }
            for y in [80., 83., 85., 87.] {
                let roof = hits(&mesh, &local, x, y, true);
                assert_eq!(roof.len(), 1, "{x} {y}: {roof:?}");
                assert!((roof[0] - 5.2).abs() < 0.01, "{x} {y}: {roof:?}");
            }
        }
        let tile = map_format::proto::RenderTile { meshes: vec![mesh.encode(Material::TunnelLining)], ..Default::default() };
        let notes = crate::headroom::check(&roads, &ground, &local, &tile);
        assert!(notes.is_empty(), "{notes:?}");
    }
}
