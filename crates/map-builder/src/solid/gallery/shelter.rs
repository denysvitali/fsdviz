//! Roofs carried by the existing road or bridge, above the ground.
use super::{columns, faces, geom, mesh, stations, Bore, Builder, Deck, Frame, Local, Material, Member, Meshes, Polygon, Roads, Shape, Strip, Surface, BAY, COLUMN, PARAPET, P};
use glam::DVec3;
use map_core::{Ground, Model, Prop, Structure};
use map_roads::{Shelter, ShelterSection};
use std::collections::BTreeMap;

// Allow for rounding into render coordinates inside the 40 cm reserved
// for each support. On narrow bridges the whole ledge can be just 50 cm.
const HALF: f64 = 0.19;
const BEAM: f64 = 0.42;

#[derive(Default)]
pub struct Shelters {
    spans: Vec<Span>,
    grade: geom::Rows,
}

struct Span {
    sections: [ShelterSection; 2],
    ends: [bool; 2],
    bounds: [P; 2],
    feet: [[f64; 2]; 2],
    pitch: f64,
}

fn inward(s: ShelterSection) -> P {
    (s.wall - s.open).normalize_or_zero()
}

fn strips(run: &Shelter) -> impl Iterator<Item = Polygon> + '_ {
    run.sections.windows(2).map(|w| {
        let [a, b] = [w[0], w[1]];
        let [u, v] = [a, b].map(|s| inward(s) * 0.3);
        Polygon::quad([a.open - u, b.open - v, b.wall + v, a.wall + u])
    })
}

/// Keep the rail outside the part where the parapet or wall takes its place.
pub(super) fn covered(shelters: &[Shelter], deck: &Deck) -> Shape {
    if shelters.is_empty() { return Shape::default(); }
    Shape::union(shelters.iter().filter(|s| deck.roads.contains(&s.road)).flat_map(strips))
}

/// Work in one direction, with the opening on the right, so a change
/// in way direction does not reverse the faces or restart the spacing.
struct Run {
    points: Vec<ShelterSection>,
    ends: [Option<(u64, P)>; 2],
    pitch: f64,
    bridge: bool,
}

impl Run {
    fn new(shelter: &Shelter, roads: &Roads, frame: &Frame) -> Self {
        let road = &roads.roads[shelter.road];
        let scale = frame.scale(road.line[0]);
        let length = geom::length(&road.line) * scale;
        // Fit whole bays to the complete road. A post straddles a
        // shared node. Neither a tile cut nor a missing neighbour in
        // another unit can move the posts on this road.
        let pitch = length / (length / BAY).round().max(1.);
        let mut points = shelter.sections.clone();
        for s in &mut points { s.station *= scale; }
        // The road stage samples just inside the end of the pavement.
        // Never fill an interruption at a crossing or along a drop.
        let mut ends = [
            (points[0].station < 0.1).then_some((road.from, road.line[0])),
            (length - points[points.len() - 1].station < 0.1).then_some((road.to, road.line[road.line.len() - 1])),
        ];
        for s in &mut points { s.station += pitch / 2.; }
        if shelter.open_left {
            points.reverse();
            ends.reverse();
            for s in &mut points { s.station = -s.station; }
        }
        Self { points, ends, pitch, bridge: road.structure == Structure::Bridge }
    }

    fn end(&self, side: usize) -> ShelterSection {
        self.points[side * (self.points.len() - 1)]
    }
}

/// The tunnel can be wider, skew to the bridge and lower at the
/// mouth. Return the slab into its cover, above the clear opening.
fn portal(s: ShelterSection, at: P, sign: f64, roads: &Roads, ground: &Ground) -> Option<ShelterSection> {
    let forward = -inward(s).perp() * sign;
    for d in &roads.decks {
        if d.structure != Structure::Tunnel || d.line[0].distance(at).min(d.line[d.line.len() - 1].distance(at)) > 0.01 { continue; }
        for [a, b] in crate::solid::ends_of(d) {
            let into = (b - a).normalize_or_zero().perp();
            if into.dot(forward) < 0.99 || geom::project(&[a, b], at).1 > 0.1 { continue; }
            // The far corner can already be over the cut on a bend.
            let reach = 0.05 + (s.open - a).dot(into).max((s.wall - a).dot(into)).max(0.);
            let meet = |p: P| p + into * (reach - (p - a).dot(into));
            let (open, wall) = (meet(s.open), meet(s.wall));
            let ceiling = d.ceiling(at, ground.at(at)) + 0.08;
            if (ceiling - s.ceiling).abs() > 1.5 { continue; }
            return Some(ShelterSection { station: s.station + sign * reach, open, wall, ceiling, ..s });
        }
    }
    None
}

impl Shelters {
    pub fn new(shelters: &[Shelter], roads: &Roads, frame: &Frame, ground: &Ground) -> Self {
        if shelters.is_empty() { return Self::default(); }
        let mut spans = vec![];
        let runs: Vec<_> = shelters.iter().filter(|s| s.sections.len() >= 2).map(|s| Run::new(s, roads, frame)).collect();
        let mut nodes = BTreeMap::<_, Vec<_>>::new();
        let mut caps = vec![[true; 2]; runs.len()];
        for (i, run) in runs.iter().enumerate() {
            for (side, end) in run.ends.into_iter().enumerate() {
                if let Some((node, p)) = end { nodes.entry(node).or_default().push((i, side, p)); }
            }
        }
        for ends in nodes.values() {
            match ends[..] {
                // Only tie a pair of aligned ends. At a fork each roof
                // keeps its own cap clear of the intersection.
                [(i, 1, _), (j, 0, _)] | [(j, 0, _), (i, 1, _)] if i != j => {
                    let (a, mut b) = (runs[i].end(1), runs[j].end(0));
                    if inward(a).dot(inward(b)) < 0.99 || (a.ceiling - b.ceiling).abs() > 1.5 { continue; }
                    // Like a round join, the return between two different
                    // ledge widths is part of a single column.
                    b.station = a.station;
                    spans.push(Span::new([a, b], [false; 2], runs[i].pitch, None));
                    caps[i][1] = false;
                    caps[j][0] = false;
                }
                [(i, side, at)] => {
                    let run = &runs[i];
                    let s = run.end(side);
                    let Some(tie) = portal(s, at, [-1., 1.][side], roads, ground) else { continue };
                    let points = if side == 0 { [tie, s] } else { [s, tie] };
                    spans.push(Span::new(points, [side == 0, side == 1], run.pitch, None));
                    caps[i][side] = false;
                }
                _ => {}
            }
        }
        for (run, cap) in runs.iter().zip(caps) {
            for (k, w) in run.points.windows(2).enumerate() {
                let ends = [cap[0] && k == 0, cap[1] && k + 2 == run.points.len()];
                spans.push(Span::new([w[0], w[1]], ends, run.pitch, (!run.bridge).then_some(ground)));
            }
        }
        // Include the shoulder and the nearest approach vertices of
        // the simplified pavement. Bridges carry their own road.
        let grade = shelters.iter().filter(|s| roads.roads[s.road].structure == Structure::Ground);
        let grade = geom::Rows::new(&Shape::union(grade.flat_map(strips)).buffer(ground.step / 2.));
        Self { spans, grade }
    }

    pub fn on_grade(&self, p: P) -> bool {
        !self.spans.is_empty() && self.grade.contains(p)
    }

    // The two coarse samples either side of a narrow shelf may both
    // be on the hillside. Don't stretch a vertical skirt across it.
    pub fn split_skirt(&self, surface: &Surface, [a, b]: [P; 2], points: &mut Vec<P>) {
        if surface.stride == 1 || self.spans.is_empty() { return; }
        let fine = Surface { stride: 1, ..*surface };
        for p in stations(&fine, a, b) {
            if self.grade.contains(p) { crate::solid::split(points, a, p); }
        }
    }

    pub fn draw(&self, meshes: &mut Meshes, local: &Local) {
        if self.spans.is_empty() { return; }
        // A support is barely two overview steps wide. Keep the
        // horizontal precision and the owner of each clipped piece.
        let part = local.part((local.rim[0] + local.rim[1]) / 2.);
        let fine = Local { grain: [1., local.grain[1]], ..*local };
        for span in &self.spans {
            if geom::overlaps(local.rim, span.bounds) { span.draw(meshes, &fine, part); }
        }
    }

    /// Keep lamps on other levels. A light in this passage hangs on
    /// the soffit. A mast through the roof cannot stand here.
    pub fn lamp(&self, prop: &Prop, foot: f64) -> Option<f64> {
        if !matches!(prop.model, Model::Lamp | Model::LampSuspended | Model::Lantern | Model::LampWall) { return Some(prop.height); }
        for span in &self.spans {
            if !geom::overlaps(span.bounds, [prop.at; 2]) { continue; }
            let inside = span.ceiling(prop.at, HALF);
            let Some(ceiling) = inside.or_else(|| span.ceiling(prop.at, -HALF)) else { continue; };
            let h = ceiling - foot;
            let lower = span.sections.iter().map(|s| s.open_z.min(s.wall_z)).fold(f64::INFINITY, f64::min);
            if h < 2. || foot < lower - 2. { continue; }
            // A fixture inside a wall or beam has no room on this level.
            inside?;
            if prop.model == Model::LampSuspended { return Some(h - 0.02); }
            if prop.height > h - 0.15 { return None; }
        }
        Some(prop.height)
    }
}

impl Span {
    fn new(sections: [ShelterSection; 2], ends: [bool; 2], pitch: f64, ground: Option<&Ground>) -> Self {
        let [a, b] = sections;
        let [lo, hi] = geom::bounds([&a.open, &b.open, &a.wall, &b.wall]);
        let feet = sections.map(|s| {
            let u = inward(s) * HALF;
            // Seat the outer corners in the hillside too. A bridge
            // always carries its own feet, above the street below it.
            let bed = |p, z: f64| ground.map_or(z, |g| z.min(g.floor(p - u)).min(g.floor(p + u))) - 0.08;
            [bed(s.open, s.open_z), bed(s.wall, s.wall_z)]
        });
        Self { sections, ends, pitch, bounds: [lo - HALF, hi + HALF], feet }
    }

    fn slab(&self, inset: f64) -> [DVec3; 4] {
        let [[a, b], [d, c]] = self.sections.map(|s| {
            let u = inward(s) * inset;
            [(s.open + u).extend(s.ceiling), (s.wall - u).extend(s.ceiling)]
        });
        [a, b, c, d]
    }

    // Use exactly the same two triangles as the underside. The
    // diagonal matters when the road changes width on a grade.
    fn ceiling(&self, p: P, inset: f64) -> Option<f64> {
        let [a, b, c, d] = self.slab(inset);
        for (q, r) in [(b, c), (c, d)] {
            let [u, v] = [q, r].map(|q| (q - a).truncate());
            let det = u.perp_dot(v);
            if det.abs() < 1e-9 { continue; }
            let w = p - a.truncate();
            let (i, j) = (w.perp_dot(v) / det, u.perp_dot(w) / det);
            if i >= -1e-9 && j >= -1e-9 && i + j <= 1. + 1e-9 { return Some(a.z + i * (q.z - a.z) + j * (r.z - a.z)); }
        }
        None
    }

    fn draw(&self, meshes: &mut Meshes, local: &Local, part: u32) {
        let sections = self.sections;
        let [start, end] = self.ends;
        let out = mesh(meshes, Material::Concrete);
        out.part(part);
        let mut face = |quad| clipped(out, local, quad);
        // The entire slab, including the exposed top and ends. Nothing
        // across the carriageway below the soffit.
        let [u, v, w, x] = self.slab(-HALF);
        let [a, b] = [[u, v], [x, w]].map(|[p, q]| {
            let cover = DVec3::Z * Bore::COVER;
            [p, p + cover, q + cover, q]
        });
        face([a[1], b[1], b[2], a[2]]);
        face([a[0], b[0], b[1], a[1]]);
        face([a[2], b[2], b[3], a[3]]);
        // At a skewed end the inner corners need not stay on the
        // outer edge after rounding. Match the underside, beam and wall
        // vertex for vertex. The overview has a full-width underside.
        let soffit = self.slab(HALF);
        let mut cap = |[p, top, far, q]: [DVec3; 4], u, v| {
            if part != 0 { return face([p, top, far, q]); }
            face([top, far, q, v]);
            face([top, v, u, p]);
        };
        if start { cap(a, soffit[0], soffit[1]); }
        if end { cap([b[3], b[2], b[1], b[0]], soffit[2], soffit[3]); }

        let member = |m| [0, 1].map(|i| {
            let s = sections[i];
            let foot = self.feet[i][0];
            let at = |d: f64, h| (s.open + inward(s) * d).extend(h);
            let base = s.open_z;
            let beam = s.ceiling - BEAM;
            let sill = base + PARAPET;
            match m {
                Member::Parapet => [at(-HALF, foot), at(-0.15, sill), at(0.15, sill), at(HALF, foot)],
                Member::Beam => [at(-HALF, beam), at(-HALF, s.ceiling), at(HALF, s.ceiling), at(HALF, beam)],
                Member::Column => [at(-0.14, sill - 0.08), at(-0.17, beam + 0.05), at(0.17, beam + 0.05), at(0.14, sill - 0.08)],
            }
        });
        // At a distance keep the silhouette of each member.
        let mut draw = |[l, r]: Strip, ends, m| {
            if part == 0 { faces([l, r], ends, m, &mut face); }
            else { face([l[0], r[0], r[1], l[1]]); }
        };
        for m in [Member::Parapet, Member::Beam] { draw(member(m), self.ends, m); }
        columns(sections.map(|s| s.station), [self.pitch, COLUMN], member(Member::Column), self.ends, |strip, ends| draw(strip, ends, Member::Column));

        let [l, r] = [0, 1].map(|i| {
            let s = sections[i];
            let u = inward(s) * HALF;
            let bottom = self.feet[i][1];
            [(s.wall - u).extend(bottom), (s.wall - u).extend(s.ceiling), (s.wall + u).extend(s.ceiling), (s.wall + u).extend(bottom)]
        });
        face([l[2], r[2], r[3], l[3]]);
        if part != 0 {
            face([a[0], a[3], b[3], b[0]]);
            out.part(0);
            return;
        }
        if start { face(l); }
        if end { face([r[3], r[2], r[1], r[0]]); }
        let lining = mesh(meshes, Material::TunnelLining);
        clipped(lining, local, [l[0], r[0], r[1], l[1]]);
        clipped(lining, local, soffit);
    }
}

/// Clip each original triangle in 3D. Both tiles see the same diagonal
/// even on a bend, and a tile cut never produces an end face.
fn clipped(out: &mut Builder, local: &Local, quad: [DVec3; 4]) {
    let at = |p: DVec3| local.at(p.truncate(), p.z);
    out.edge();
    let [a, b, c, d] = quad;
    'triangle: for tri in [[a, b, c], [a, c, d]] {
        if tri.iter().all(|p| p.truncate().cmpge(local.rim[0]).all() && p.truncate().cmplt(local.rim[1]).all()) {
            out.face(tri.map(at), 0);
            continue;
        }
        let mut face = tri.to_vec();
        for axis in 0..2 {
            for side in 0..2 {
                let limit = local.rim[side][axis];
                let inside = |p: DVec3| (p[axis] < limit) == (side == 1);
                let mut a = face[face.len() - 1];
                let mut next = vec![];
                for b in face {
                    if inside(a) != inside(b) { next.push(a.lerp(b, (limit - a[axis]) / (b[axis] - a[axis]))); }
                    if inside(b) { next.push(b); }
                    a = b;
                }
                if next.len() < 3 { continue 'triangle; }
                face = next;
            }
        }
        for t in face[1..].windows(2) { out.face([at(face[0]), at(t[0]), at(t[1])], 0); }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::Evidence;

    fn span() -> Span {
        let sections = [-7., 7.].map(|x| ShelterSection {
            station: x + 9., open: P::new(x, 76.), wall: P::new(x, 84.),
            open_z: 400. + 0.03 * x, wall_z: 400. + 0.03 * x, ceiling: 405.2 + 0.03 * x,
        });
        Span::new(sections, [true; 2], BAY, None)
    }

    #[test]
    fn the_cut_through_a_column_matches_on_both_tiles() {
        let mut seams = vec![];
        for west in [-32., 0.] {
            let bounds = [P::new(west, 64.), P::new(west + 32., 96.)];
            let local = Local { tile: map_core::fixture::town().frame.tile, bounds, rim: bounds, base: 400., grain: [1.; 2] };
            let mut meshes = Meshes::new();
            span().draw(&mut meshes, &local, 0);
            let x = local.at(P::new(0., 80.), 400.)[0];
            let mut seam = vec![];
            for (material, m) in meshes {
                let mesh = m.finish();
                for t in mesh.indices.chunks_exact(3) {
                    let points = [t[0], t[1], t[2]].map(|i| mesh.vertices[i as usize].at);
                    assert!(!points.iter().all(|p| p[0] == x), "cap on the tile cut");
                }
                for v in mesh.vertices {
                    assert!((0..=map_format::RENDER_EXTENT as i32).contains(&v.at[0]));
                    if v.at[0] == x { seam.push((material, v.at)); }
                }
            }
            let mut edge: Vec<_> = seam.into_iter().map(|(m, [_, y, h])| (m, y, h)).collect();
            edge.sort_unstable();
            edge.dedup();
            assert!(edge.iter().any(|&(_, _, h)| h == 5800));
            assert!(edge.iter().any(|&(_, _, h)| h == 5200));
            assert!(edge.iter().any(|&(_, _, h)| (700..800).contains(&h)));
            seams.push(edge);
        }
        assert_eq!(seams[0], seams[1]);
    }

    #[test]
    fn the_skewed_end_caps_share_the_rounded_soffit_edges() {
        let mut sections = span().sections;
        sections[0].wall.x += 3.13;
        sections[1].open.x -= 1.37;
        let span = Span::new(sections, [true; 2], BAY, None);
        let bounds = [P::new(-200., -120.), P::new(200., 280.)];
        let local = Local { tile: map_core::fixture::town().frame.tile, bounds, rim: bounds, base: 400., grain: [1.; 2] };
        let mut meshes = Meshes::new();
        span.draw(&mut meshes, &local, 0);
        let [a, b, c, d] = span.slab(HALF).map(|p| local.at(p.truncate(), p.z));
        for material in [Material::Concrete, Material::TunnelLining] {
            let mesh = meshes.remove(&(material as i32)).unwrap().finish();
            for (u, v) in [(a, b), (c, d)] {
                let shared = mesh.indices.chunks_exact(3).filter(|tri| {
                    let points = [tri[0], tri[1], tri[2]].map(|k| mesh.vertices[k as usize].at);
                    points.contains(&u) && points.contains(&v)
                });
                assert_eq!(shared.count(), 1, "missing edge on {material:?}");
            }
        }
    }

    #[test]
    fn a_light_on_a_widening_uses_the_drawn_diagonal() {
        let [a, mut b] = span().sections;
        b.open.x -= 2.;
        b.wall.y += 2.;
        let run = Span::new([a, b], [true; 2], BAY, None);
        let [u, v, w, x] = run.slab(HALF);
        for q in [v, x] {
            let p = (u + w + q) / 3.;
            assert!((run.ceiling(p.truncate(), HALF).unwrap() - p.z).abs() < 1e-9);
        }
    }

    #[test]
    fn seat_both_edges_of_a_support_on_a_steep_bank() {
        let town = map_core::fixture::town();
        let mut ground = Ground::new(&town.frame, &town.terrain);
        for i in 0..ground.heights.len() { ground.heights[i] = 400. + 0.8 * (ground.node(i).y - 80.); }
        let mut sections = span().sections;
        for s in &mut sections {
            s.open_z = ground.floor(s.open);
            s.wall_z = ground.floor(s.wall);
        }
        let on_grade = Span::new(sections, [true; 2], BAY, Some(&ground));
        let bridge = Span::new(sections, [true; 2], BAY, None);
        for (s, (land, deck)) in sections.into_iter().zip(on_grade.feet.into_iter().zip(bridge.feet)) {
            for (p, foot, bed) in [(s.open, land[0], deck[0]), (s.wall, land[1], deck[1])] {
                for sign in [-1., 1.] { assert!(foot < ground.floor(p + inward(s) * sign * HALF)); }
                assert!((bed - ground.floor(p)).abs() < 0.1);
            }
        }
    }

    #[test]
    fn lights_meet_the_roof_on_their_own_level() {
        let run = Shelters { spans: vec![span()], ..Default::default() };
        let mut lamp = Prop {
            at: P::new(5., 80.), model: Model::LampSuspended, foot: None, yaw: 0., height: 7.,
            evidence: Evidence::Inferred, width: 0.7, crown: 0.,
        };
        assert!((run.lamp(&lamp, 400.15).unwrap() - 5.18).abs() < 1e-6);
        lamp.at.y = 84.;
        assert_eq!(run.lamp(&lamp, 400.15), None);
        lamp.at.y = 80.;
        lamp.model = Model::Lamp;
        assert_eq!(run.lamp(&lamp, 400.15), None);
        for foot in [395., 406.] { assert_eq!(run.lamp(&lamp, foot), Some(7.)); }
        lamp.at.y = 85.;
        assert_eq!(run.lamp(&lamp, 400.15), Some(7.));
    }
}
