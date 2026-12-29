//! Parking decks. The outer edge of every band stays on the footprint.
//! Recess the openings into it, including beside a ramp or an inner well.
use super::{geom, wall, Around, Builder, Building, Geometry, Inputs, Local, Polygon, Shape, Surface, P};
use std::f64::consts::TAU;

const BAY: f64 = 7.5;
const SHADOW: u32 = 0x455053;
const SOFFIT: u32 = 0x827f79;
const RAIL: u32 = 0x757c7e;
const GUARD: u32 = 0x9ea5a7;
const JOIN: f64 = 0.25;

pub(super) fn parking(b: &Building) -> bool {
    matches!(b.usage.as_str(), "parking" | "parking_garage")
}

/// A drive ending at the wall. Inside the setback made for its paved
/// end, the opening starts at the road, even on an upper storey.
struct Door {
    at: P,
    into: P,
    step: P,
    floor: f64,
}

impl Door {
    fn entrances(around: &Around, surface: &Surface, home: &Shape, [bottom, top]: [f64; 2]) -> Vec<Self> {
        let [lo, hi] = home.bounds();
        let mut doors = vec![];
        for f in &around.inputs.features {
            let Geometry::Line(nodes) = &f.geometry else { continue };
            let n = nodes.len();
            if n < 2 || !f.is("highway", "service") || f.is("bridge", "yes") || f.is("tunnel", "yes") { continue; }
            for (at, next) in [(nodes[0].1, nodes[1].1), (nodes[n - 1].1, nodes[n - 2].1)] {
                if !geom::overlaps([lo - 3., hi + 3.], [at, at]) { continue; }
                let into = (at - next).normalize_or_zero();
                let street = at - into * 2.;
                if home.contains(street) || !home.contains(at + into * 3.) || !around.streets[0].contains(street) { continue; }
                let road = surface.ground.floor(at);
                let floor = road.max(bottom);
                if road + 0.3 >= bottom && floor + 2.5 < top { doors.push(Self::fit(home, at, into, floor)); }
            }
        }
        doors
    }

    /// An approach can meet the garage at a corner. Turn the whole
    /// recess together so the jambs stay in the building and the
    /// ceiling joins across all facets of the driveway end.
    fn fit(home: &Shape, at: P, into: P, floor: f64) -> Self {
        let straight = Self { at, into, step: into * 3., floor };
        let edges: Vec<_> = home.0.iter().flat_map(|p| &p.rings).flat_map(|r| {
            r.iter().enumerate().map(move |(i, &p)| [p, r[(i + 1) % r.len()]])
        }).filter(|&ends| straight.faces(ends)).collect();
        for degrees in [0_f64, -45., 45., -60., 60.] {
            let step = P::from_angle(degrees.to_radians()).rotate(straight.step);
            let door = Self { step, ..straight };
            if edges.iter().all(|&ends| door.reveal(home, ends).is_some()) { return door; }
        }
        straight
    }

    /// Recess the threshold along the direction of approach. A narrow
    /// strip in front of a well can only carry a flush shadow.
    fn reveal(&self, home: &Shape, [a, b]: [P; 2]) -> Option<[P; 4]> {
        let corners = [a, b, b + self.step, a + self.step];
        (self.faces([a, b]) && (b - a).perp().dot(self.step) > 0. && fits(home, corners)).then_some(corners)
    }

    fn faces(&self, [a, b]: [P; 2]) -> bool {
        let wall = b - a;
        let v = (a + b) / 2. - self.at;
        wall.length() <= 5.5 && wall.normalize_or_zero().perp().dot(self.into) > 0.4
            && (-0.5..3.).contains(&v.dot(self.into)) && v.dot(self.into.perp()).abs() < 2.4
    }

    /// The half-metre setback can expose grass or a drop at the end
    /// of a raised drive. Only the floor may cross this short gap.
    fn apron(&self, [a, b]: [P; 2], home: &Shape, [road, walk]: [&Shape; 2]) -> Shape {
        // An oblique mouth can be much further back at one jamb.
        let [p, q] = [a, b].map(|v| v - self.into * ((v - self.at).dot(self.into) + 0.1).clamp(1.25, 2.5));
        if !road.contains((p + q) / 2.) { return Shape::default(); }
        Shape::from(Polygon::quad([p, q, b, a])).minus(road).minus(walk).minus(home)
    }

    /// At a drop, rounding the two edges separately can leave a crack
    /// through to the ground below. Tuck the lip under the raised road.
    /// On level ground keep the paving above the turf instead.
    fn join(&self, p: P, ground: &map_core::Ground, [road, walk]: [&Shape; 2]) -> Option<(P, f64)> {
        let q = p - self.into * 0.015;
        let z = ground.floor(q);
        if z <= ground.at(q) + 0.05 || (z - self.floor).abs() > JOIN { return None; }
        (road.contains(q) && !walk.contains(q)).then_some((q, z - 0.01))
    }
}

/// Pavement continuing beyond the end of a raised cut. The driveway
/// and the centre of the garage can belong to different detail tiles.
pub struct Landing {
    pub(super) cut: usize,
    apron: Shape,
    bounds: [P; 2],
    floor: f64,
    into: P,
}

impl Landing {
    pub fn collect(around: &Around, surface: &Surface, include: impl Fn(&Building) -> bool) -> Vec<Self> {
        let mut landings = vec![];
        let cuts = &surface.ground.cuts;
        if cuts.is_empty() { return landings; }
        for b in around.buildings {
            if !parking(b) || !include(b) || b.polygon.rings.first().is_none_or(|r| r.len() < 3) { continue; }
            let [lo, hi] = b.polygon.bounds();
            if !cuts.iter().any(|c| geom::overlaps(c.bounds, [lo - 3., hi + 3.])) { continue; }
            let [bottom, _, top] = super::wall_heights(surface, b, &super::planes(b));
            let home = Shape::from(b.polygon.clone());
            let doors = Door::entrances(around, surface, &home, [bottom, top]);
            let mut aprons = vec![vec![]; doors.len()];
            for ring in &b.polygon.rings {
                for (i, &a) in ring.iter().enumerate() {
                    let ends = [a, ring[(i + 1) % ring.len()]];
                    let Some((k, door)) = doors.iter().enumerate().find(|(_, d)| d.faces(ends)) else { continue; };
                    if door.reveal(&home, ends).is_none() { continue; }
                    aprons[k].extend(door.apron(ends, &home, around.streets).0);
                }
            }
            for (door, pieces) in doors.iter().zip(aprons) {
                if pieces.is_empty() { continue; }
                let approach = door.at - door.into * 0.1;
                let Some(cut) = cuts.iter().find(|c| c.rows.contains(approach)
                    && (c.at(surface.ground, approach) - door.floor).abs() <= JOIN) else { continue; };
                // All facets make one sill. Include the overlap under the
                // asphalt made by join() so the cut edge lies inside it.
                let apron = Shape::union(pieces).buffer(0.01);
                if apron.is_empty() { continue; }
                landings.push(Self { cut: cut.id, bounds: apron.bounds(), apron, floor: door.floor, into: door.into });
            }
        }
        landings
    }

    pub(super) fn split(&self, panels: &mut Vec<P>, edge: [P; 2], out: P) {
        if self.into.dot(out) <= 0.4 || !geom::overlaps(self.bounds, geom::bounds(&edge)) { return; }
        for p in self.apron.clip(&edge, true).into_iter().flatten() { super::split(panels, edge[0], p); }
    }

    pub(super) fn joins(&self, p: P, out: P, height: f64) -> bool {
        self.into.dot(out) > 0.4 && (height - self.floor).abs() <= JOIN && self.apron.contains(p)
    }
}

struct Front<'a> {
    out: &'a mut Builder,
    local: &'a Local,
    ground: &'a map_core::Ground,
    streets: [&'a Shape; 2],
    bottom: f64,
    top: f64,
    colour: u32,
}

impl Front<'_> {
    fn face(&mut self, ends: [P; 2], low: f64, high: f64, rgb: u32) {
        self.band(ends, [low; 2], [high; 2], rgb);
    }

    fn band(&mut self, ends: [P; 2], low: [f64; 2], high: [f64; 2], rgb: u32) {
        self.out.edge();
        wall(self.out, self.local, ends, low, high, rgb);
    }

    fn upright(&mut self, ends: [P; 2], rgb: u32) {
        self.face(ends, self.bottom, self.top, rgb);
    }

    fn ledge(&mut self, corners: &[P; 4], h: f64, up: bool) {
        self.out.edge();
        self.out.tinted_fan(up, corners, |p| self.local.at(p, h), if up { self.colour } else { SOFFIT });
    }

    fn post(&mut self, point: P, along: P, half: f64) {
        let inward = along.perp();
        let [l, r] = [point - along * half, point + along * half].map(|p| p + inward * 0.11);
        self.upright([l, r], self.colour);
        self.upright([l + inward * 0.46, l], SOFFIT);
        self.upright([r, r + inward * 0.46], SOFFIT);
    }

    /// Corner piers, splayed reveals and posts set just behind the edge
    /// beam. Each post spans all levels, irrespective of their number.
    fn frame(&mut self, ends: [P; 2], [a, b, c, d]: [P; 4]) {
        self.upright([ends[0], a], self.colour);
        self.upright([b, ends[1]], self.colour);
        self.upright([a, d], SOFFIT);
        self.upright([c, b], SOFFIT);
        self.upright([d, c], SHADOW);
        let count = (a.distance(b) / BAY).round().min(100.) as u32;
        let along = (b - a).normalize_or_zero();
        for i in 1..count {
            self.post(a.lerp(b, f64::from(i) / f64::from(count)), along, 0.22);
        }
    }
}

/// No recess across an acute corner, a narrow pier or a courtyard.
fn pocket(home: &Shape, [a, b]: [P; 2]) -> Option<[P; 4]> {
    if a.distance(b) < 4.5 { return None; }
    let u = (b - a).normalize();
    let [p, q] = [a + u * 0.24, b - u * 0.24];
    let [l, r] = [p + (u.perp() + u) * 1.35, q + (u.perp() - u) * 1.35];
    // A point interpolated on a long wall can round to just outside it
    // on the overlay grid. Start checking a centimetre inside.
    let corners = [p, q, r, l];
    fits(home, corners).then_some(corners)
}

fn fits(home: &Shape, [p, q, r, l]: [P; 4]) -> bool {
    let inside = Polygon::quad([p.lerp(l, 0.01), q.lerp(r, 0.01), r, l]);
    Shape::from(inside).minus(home).is_empty()
}

/// A round void is not enough. Require a service way winding round it,
/// with a lower connection identifying which way the ramp rises.
struct Ramp {
    centre: P,
    radius: f64,
    start: P,
    rise: f64,
}

impl Ramp {
    fn mapped(inputs: &Inputs, home: &Shape, hole: &[P]) -> Option<Self> {
        if hole.len() < 8 { return None; }
        let [lo, hi] = geom::bounds(hole);
        let centre = (lo + hi) / 2.;
        let radius = (hi - lo).max_element() / 2.;
        if !(1.5..=8.).contains(&radius) || hole.iter().any(|p| (p.distance(centre) - radius).abs() > 0.15 * radius) { return None; }
        let near = |p: P| p.distance(centre) <= radius + 5.;
        let lower = |(id, p): (u64, P)| near(p) && inputs.features.iter().any(|f| {
            f.is("highway", "service") && f.is("tunnel", "yes")
                && matches!(&f.geometry, Geometry::Line(n) if [n.first(), n.last()].into_iter().flatten().any(|a| a.0 == id))
        });
        inputs.features.iter().find_map(|f| {
            let one_way = matches!(f.tag("oneway"), Some("yes" | "1" | "true" | "-1" | "reverse"));
            if !one_way || !f.is("highway", "service") || f.is("tunnel", "yes") || f.is("bridge", "yes") { return None; }
            let Geometry::Line(nodes) = &f.geometry else { return None };
            let mut turn = 0.;
            for w in nodes.windows(2) {
                let (a, b) = (w[0].1, w[1].1);
                if !near(a) || !near(b) { continue; }
                if !home.contains((a + b) / 2.) { return None; }
                turn += (a - centre).angle_to(b - centre);
            }
            // Avoid flipping a half-turn in adjacent projections.
            if !turn.is_finite() || turn.abs().to_degrees().round() <= 180. { return None; }
            let (a, b) = (*nodes.first()?, *nodes.last()?);
            let (door, direction) = match (lower(a), lower(b)) {
                (true, false) => (a.1, 1.),
                (false, true) => (b.1, -1.),
                _ => return None,
            };
            Some(Self { centre, radius, start: centre - door, rise: turn.signum() * direction })
        })
    }

    /// The exposed arc only. Keep the break between revolutions at the
    /// door, where the spiral joins the flat decks.
    fn arc(&self, home: &Shape, ends: [P; 2]) -> Option<([P; 2], [f64; 2])> {
        let radial = ends.map(|p| p - self.centre);
        let [a, b] = radial.map(P::length);
        let width = ends[0].distance(ends[1]);
        if !(1.0..6.).contains(&width) || (a - b).abs() > width * 0.25
            || a.min(b) < self.radius + 2.5 || a.max(b) > self.radius + 7. { return None; }
        let phase = radial.map(|p| self.start.angle_to(p) * self.rise / TAU);
        if (phase[0] - phase[1]).abs() > 0.25 { return None; }
        let back = radial.map(|p| self.centre + p.normalize() * (self.radius + 0.5));
        fits(home, [ends[0], ends[1], back[1], back[0]]).then_some((back, phase))
    }
}

impl Front<'_> {
    /// Open between slab edges. One storey per turn, with a level base
    /// and roof so the mapped height and the headroom beneath never move.
    fn spiral(&mut self, ends: [P; 2], back: [P; 2], phase: [f64; 2], levels: u32, pitch: f64) {
        let along = (ends[1] - ends[0]).normalize();
        let rail = ends.map(|p| p + along.perp() * 0.07);
        let base = self.top - f64::from(levels) * pitch;
        self.face(ends, self.bottom, base + 0.68, self.colour);
        for i in 1..levels {
            let h = phase.map(|t| base + (f64::from(i) + t) * pitch);
            let low = h.map(|z| z - 0.3);
            self.band(ends, low, h.map(|z| z + 0.08), self.colour);
            self.band(rail, h.map(|z| z + 0.22), h.map(|z| z + 0.64), GUARD);
            self.band(rail, h.map(|z| z + 0.92), h.map(|z| z + 1.), RAIL);
            // An inner kerb and the underside of the actual turn. Keep
            // daylight through the centre between successive turns.
            self.band([back[1], back[0]], [low[1], low[0]], [h[1] + 0.55, h[0] + 0.55], SOFFIT);
            let [a, b] = [0, 1].map(|k| self.local.at(ends[k], low[k]));
            let [c, d] = [0, 1].map(|k| self.local.at(back[k], low[k]));
            self.out.edge();
            self.out.face([a, c, b], SOFFIT);
            self.out.face([b, c, d], SOFFIT);
        }
        self.face(ends, self.top - 0.3, self.top, self.colour);
        if (phase[0] * 12.).floor() != (phase[1] * 12.).floor() {
            self.post((ends[0] + ends[1]) / 2., along, 0.14);
        }
    }

    fn entrance(&mut self, home: &Shape, ring: &[P], i: usize, door: &Door) -> f64 {
        let n = ring.len();
        let segment = |j| [ring[j % n], ring[(j + 1) % n]];
        let (foot, head) = (door.floor, door.floor + 2.4);
        if let Some(corners @ [a, b, c, d]) = door.reveal(home, segment(i)) {
            // Follow the crossfall at the threshold without losing
            // headroom or dropping down to the ground below a cut.
            let ground = self.ground;
            let grade = |p| (ground.floor(p) + 0.03).clamp(foot, head - 2.2);
            self.band([a, b], [self.bottom; 2], [grade(a), grade(b)], self.colour);
            let at = |p| self.local.at(p, grade(p));
            self.out.edge();
            self.out.tinted_fan(true, &corners, at, 0x737577);
            for piece in door.apron([a, b], home, self.streets).0 {
                let (points, faces) = piece.triangulate();
                let points: Vec<_> = points.into_iter().map(|p| {
                    door.join(p, ground, self.streets).map_or_else(|| at(p), |(q, z)| self.local.at(q, z))
                }).collect();
                for f in faces { self.out.face(f.map(|i| points[i as usize]), 0x737577); }
            }
            self.ledge(&corners, head, false);
            self.face([d, c], foot, head, SHADOW);
            // A rounded driveway end has several facets. Only close
            // the two outside jambs so the whole mouth stays open.
            if door.reveal(home, segment(i + n - 1)).is_none() { self.face([a, d], foot, head, SOFFIT); }
            if door.reveal(home, segment(i + 1)).is_none() { self.face([c, b], foot, head, SOFFIT); }
        } else {
            self.face(segment(i), self.bottom, foot, self.colour);
            self.face(segment(i), foot, head, SHADOW);
        }
        head
    }

    fn ring(&mut self, home: &Shape, ring: &[P], ramps: &[Ramp], doors: &[Door], base: f64, levels: u32) {
        let (bottom, top, colour) = (self.bottom, self.top, self.colour);
        for (i, &a) in ring.iter().enumerate() {
            let ends = [a, ring[(i + 1) % ring.len()]];
            let door = doors.iter().find(|d| d.faces(ends));
            let mut low = door.map_or(bottom, |d| self.entrance(home, ring, i, d));
            if levels == 0 || a.distance(ends[1]) < 0.75 {
                self.face(ends, low, top, colour);
                continue;
            }
            let pitch = (top - base) / f64::from(levels);
            if let Some((back, phase)) = ramps.iter().filter(|_| door.is_none()).find_map(|r| r.arc(home, ends)) {
                self.spiral(ends, back, phase, levels, pitch);
                continue;
            }
            let recess = if door.is_none() { pocket(home, ends) } else { None };
            if let Some(corners) = recess { self.frame(ends, corners); }
            let edge = recess.map_or(ends, |[p, q, ..]| [p, q]);
            for k in 0..levels {
                let floor = base + f64::from(k) * pitch;
                let (sill, beam) = (floor + 0.76, floor + pitch - 0.33);
                if sill <= low { continue; }
                self.face(edge, low, sill, colour);
                if let Some(corners) = recess {
                    self.ledge(&corners, sill, true);
                    self.ledge(&corners, beam, false);
                    let rail = edge.map(|p| p + (edge[1] - edge[0]).normalize().perp() * 0.07);
                    self.face(rail, floor + 1.02, floor + 1.10, RAIL);
                } else {
                    self.face(edge, sill, beam, SHADOW);
                }
                low = beam;
            }
            self.face(edge, low, top, colour);
        }
    }
}

/// The close mesh only. Short facets around curves keep the same bands
/// without paying for posts and reveals on every little edge.
pub(super) fn walls(out: &mut Builder, local: &Local, surface: &Surface, around: &Around, building: &Building, [bottom, base, top]: [f64; 3]) {
    let home = Shape::from(building.polygon.clone());
    let levels = building.levels.min(((top - base) / 2.3) as u32).min(16);
    let mut front = Front { out, local, ground: surface.ground, streets: around.streets, bottom, top, colour: building.wall_rgb };
    let doors = Door::entrances(around, surface, &home, [bottom, top]);
    let ramps: Vec<_> = building.polygon.rings.iter().skip(1).filter(|_| levels >= 2)
        .filter_map(|hole| Ramp::mapped(around.inputs, &home, hole)).collect();
    for (i, ring) in building.polygon.rings.iter().enumerate() {
        if i > 0 && ramps.iter().any(|r| geom::ring_contains(ring, r.centre)) {
            // The lip around the opening in the flat roof.
            for (i, &p) in ring.iter().enumerate() {
                front.face([p, ring[(i + 1) % ring.len()]], top - 0.3, top, SOFFIT);
            }
        } else {
            front.ring(&home, ring, &ramps, &doors, base, levels);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::solid::{building, tests::house, Material, Meshes, Roof};
    use map_core::{fixture, Evidence, Feature, Ground, Id, Kind};

    fn draw(b: &Building, part: u32) -> Meshes {
        scene(b, part, fixture::town())
    }

    fn local(inputs: &Inputs) -> Local {
        let bounds = [P::ZERO, P::splat(655.36)];
        Local { tile: inputs.frame.tile, bounds, rim: bounds, base: 400., grain: [1.; 2] }
    }

    fn scene(b: &Building, part: u32, mut inputs: Inputs) -> Meshes {
        inputs.terrain.heights.fill(400.);
        let ground = Ground::new(&inputs.frame, &inputs.terrain);
        let surface = Surface { ground: &ground, stride: 1 };
        let mut meshes = Meshes::new();
        building(&mut meshes, &local(&inputs), &surface, &Around::new(&inputs, &[], [&Shape::default(); 2]), b, part);
        assert!(!meshes.contains_key(&(Material::Facade as i32)));
        meshes
    }

    #[test]
    fn open_bays_stay_behind_the_parapets_and_above_the_passage() {
        let b = Building { usage: "parking".into(), height: 15., min_height: 6., roof_height: 0., ..house(Roof::Flat) };
        let mut meshes = draw(&b, 0);
        let t = meshes.remove(&(Material::Wall as i32)).unwrap().finish();
        assert!(t.indices.len() / 3 < 220);
        let mut outer = vec![];
        let mut behind = vec![];
        for v in &t.vertices {
            let [x, y, h] = v.at;
            assert!((6000..=15000).contains(&h));
            let y = 65536 - y;
            assert!((1000..=3000).contains(&x) && (1000..=2000).contains(&y));
            if y == 1000 { outer.push(h); }
            if (1400..2600).contains(&x) { behind.push(y); }
        }
        // Each opening has a sill and a beam. Both a post and the back
        // of the recess can be seen through it.
        for h in [6760, 8670, 9760, 11670, 12760, 14670] { assert!(outer.contains(&h)); }
        assert!(behind.contains(&1011));
        assert!(t.vertices.iter().any(|v| 65536 - v.at[1] == 1135));
        let far = draw(&b, 9);
        assert!(far.into_values().map(Builder::finish).all(|m| m.indices.len() <= 24 && m.runs.iter().all(|r| r.part == 9)));
    }

    #[test]
    fn a_gable_starts_above_the_decks_and_keeps_its_ridge() {
        let b = Building { usage: "parking".into(), ..house(Roof::Gabled) };
        let mut meshes = draw(&b, 0);
        let t = meshes.remove(&(Material::Wall as i32)).unwrap().finish();
        assert!(t.runs.iter().all(|r| r.vertices > 0));
        let heights: Vec<_> = t.vertices.iter().map(|v| v.at[2]).collect();
        // The three decks fit below 8 m. The 4 m gable still closes
        // the ends all the way to the original 12 m ridge.
        for h in [760, 3427, 6093, 8000, 12000] { assert!(heights.contains(&h)); }
        assert!(meshes.remove(&(Material::RoofTile as i32)).unwrap().finish().vertices.iter().any(|v| v.at[2] == 12000));
    }

    #[test]
    fn a_narrow_strip_beside_a_well_keeps_its_open_centre() {
        let strip = Polygon::new(vec![
            Polygon::rectangle([P::splat(10.), P::splat(30.)]).rings.remove(0),
            Polygon::rectangle([P::splat(11.), P::splat(29.)]).rings.remove(0),
        ]);
        let b = Building { usage: "parking_garage".into(), polygon: strip, roof_height: 0., ..house(Roof::Flat) };
        let t = draw(&b, 0).remove(&(Material::Wall as i32)).unwrap().finish();
        assert!(t.vertices.iter().all(|v| {
            let [x, y, _] = v.at;
            !(1101..2900).contains(&x) || !(1101..2900).contains(&(65536 - y))
        }));
    }

    #[test]
    fn an_uphill_door_follows_the_actual_approach() {
        let mut inputs = fixture::town();
        inputs.terrain.heights.fill(405.);
        let line = [P::new(20., 0.), P::new(20., 10.)];
        inputs.features = vec![Feature {
            id: Id::new(Kind::OsmWay, 45), evidence: Evidence::Mapped, source: 0,
            tags: [("highway".into(), "service".into())].into(),
            geometry: Geometry::Line(vec![(46, line[0]), (47, line[1])]),
        }];
        let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
        let surface = Surface { ground: &ground, stride: 1 };
        let home = Shape::from(house(Roof::Flat).polygon);
        let street = geom::stroke(&line, 4., geom::Cap::Butt);
        let empty = Shape::default();
        let doors = |roads| Door::entrances(&Around::new(&inputs, &[], [roads, &empty]), &surface, &home, [399.7, 409.4]);
        let opening = doors(&street);
        assert_eq!(opening.len(), 1);
        assert!((opening[0].floor - 405.).abs() < 0.01);
        let mouth = [P::new(18., 10.6), P::new(22., 10.6)];
        let [_, _, a, b] = opening[0].reveal(&home, mouth).unwrap();
        assert_eq!([a, b], [P::new(22., 13.6), P::new(18., 13.6)]);
        let narrow = Polygon::rectangle([P::splat(10.), P::new(30., 11.)]);
        assert!(opening[0].reveal(&narrow.into(), mouth).is_none());
        assert!(!opening[0].faces([P::new(18., 10.6), P::new(18., 11.6)]));
        assert!(doors(&empty).is_empty());

        // Two facets around a driveway tip share a single opening.
        for i in 0..ground.heights.len() {
            ground.heights[i] = 405. + (ground.node(i).x - 20.) * 0.12;
        }
        let mut builder = Builder::default();
        let mut front = Front { out: &mut builder, local: &local(&inputs), ground: &ground, streets: [&street, &empty], bottom: 399.7, top: 409.4, colour: 0xbcbab0 };
        let ring = [mouth[0], P::new(20., 10.8), mouth[1], P::new(28., 12.)];
        for i in 0..2 { front.entrance(&home, &ring, i, &opening[0]); }
        let t = builder.finish();
        // Floor, soffit, back and footing per facet. Only two jambs.
        assert_eq!(t.indices.len() / 3, 20);
        assert!(t.vertices.iter().any(|v| v.at == [2000, 65536 - 1380, 7400]));
        for (x, z) in [(1800, 5000), (2000, 5030), (2200, 5200)] {
            assert!(t.vertices.iter().any(|v| v.at[0] == x && v.at[2] == z));
        }
    }

    #[test]
    fn only_the_gap_between_the_drive_and_the_door_gets_an_apron() {
        let area = |x0, y0, x1, y1| Shape::from(Polygon::rectangle([P::new(x0, y0), P::new(x1, y1)]));
        let home = area(10., 10.5, 30., 30.);
        let road = area(18., 0., 22., 10.);
        let walk = area(17., 0., 18.5, 11.);
        let door = Door::fit(&home, P::new(20., 10.), P::Y, 405.);
        let mouth = [P::new(18., 10.5), P::new(22., 10.5)];
        let gap = door.apron(mouth, &home, [&road, &walk]);
        assert!((gap.area() - 1.75).abs() < 0.01);
        for other in [&road, &walk, &home] { assert!(gap.and(other).is_empty()); }
        assert!(door.apron(mouth, &home, [&area(18., 0., 22., 7.), &walk]).is_empty());
    }

    #[test]
    fn an_angled_apron_tapers_below_the_road_across_its_full_width() {
        let mut inputs = fixture::town();
        inputs.terrain.heights.fill(405.);
        let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
        let [a, b] = [P::new(18., 12.2), P::new(22., 10.6)];
        let home = Shape::from(Polygon::quad([a, b, b + P::Y * 5., a + P::Y * 5.]));
        let road = Shape::from(Polygon::rectangle([P::new(18., 5.), P::new(22., 10.)]));
        let streets = [&road, &Shape::default()];
        let door = Door::fit(&home, P::new(20., 10.), P::Y, 405.);
        let gap = door.apron([a, b], &home, streets);
        assert!((gap.area() - 5.6).abs() < 0.01);
        assert!(door.join(P::new(20., 10.), &ground, streets).is_none());
        ground.heights.fill(403.);
        let levels = (0..ground.heights.len()).map(|i| (i, 405. + (ground.node(i).x - 20.) * 0.04)).collect();
        ground.cuts.push(map_core::Cut::new(0, road.clone(), levels));
        for x in [18.5, 20., 21.5] {
            let (q, z) = door.join(P::new(x, 10.), &ground, streets).unwrap();
            assert!(road.contains(q) && z < ground.floor(q) && ground.floor(q) - z < 0.02);
        }
        assert!(door.join(a, &ground, streets).is_none());
    }

    #[test]
    fn a_raised_drive_keeps_its_abutment_and_only_opens_the_supported_width() {
        let mut inputs = fixture::town();
        inputs.terrain.heights.fill(400.);
        let end = P::new(20., 10.);
        let line = [P::new(20., 0.), end];
        inputs.features = vec![Feature {
            id: Id::new(Kind::OsmWay, 45), evidence: Evidence::Mapped, source: 0,
            tags: [("highway".into(), "service".into())].into(),
            geometry: Geometry::Line(vec![(46, line[0]), (47, end)]),
        }];
        let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
        let mut heights = std::collections::HashMap::new();
        ground.around(end, 18., |i, _| { heights.insert(i, 402.); });
        ground.cuts.push(map_core::Cut::new(0, geom::stroke(&line, 10., geom::Cap::Butt), heights));
        let surface = Surface { ground: &ground, stride: 1 };
        let roads = map_core::Roads { asphalt: geom::stroke(&line, 4., geom::Cap::Butt), ..Default::default() };
        let mut b = house(Roof::Flat);
        b.usage = "parking".into();
        b.polygon = Polygon::new(vec![vec![
            P::new(10., 10.8), P::new(18., 10.8), P::new(20., 10.5), P::new(22., 10.8),
            P::new(30., 10.8), P::new(30., 20.), P::new(10., 20.),
        ]]);
        let buildings = [b];
        let around = Around::new(&inputs, &buildings, [&roads.asphalt, &roads.sidewalk]);
        assert!(Landing::collect(&around, &surface, |_| false).is_empty());
        let landings = Landing::collect(&around, &surface, |_| true);
        assert!(landings.iter().all(|l| !l.joins(end, -P::Y, 402.) && !l.joins(end, P::Y, 401.)));
        let mut local = local(&inputs);
        // The garage belongs to the adjacent tile.
        local.bounds[0].y = 11. - 655.36;
        local.bounds[1].y = 11.;
        local.rim = local.bounds;
        assert!(!local.owns(buildings[0].polygon.centroid()));
        let [x, y, z] = local.at(end, 402.);
        let mut meshes = Meshes::new();
        crate::solid::retain(&mut meshes, &local, &surface, &roads, &[], &landings, |_| 0.);
        let concrete = meshes.remove(&(Material::Concrete as i32)).unwrap();
        let coping = |x| concrete.height_at(&local, P::new(x, 9.9));
        for x in [17.8, 22.2] { assert!(coping(x).unwrap() > 402.8); }
        for x in [18.1, 19., 20., 21., 21.9] { assert_eq!(coping(x), None); }
        let wall = concrete.finish();
        assert!(wall.indices.chunks_exact(3).any(|f| {
            let v = [f[0], f[1], f[2]].map(|i| wall.vertices[i as usize].at);
            v.iter().all(|p| p[1] == y && p[2] <= z)
                && v.iter().any(|p| p[0] < x) && v.iter().any(|p| p[0] > x)
                && v.iter().any(|p| p[2] == z) && v.iter().any(|p| p[2] < 0)
        }));
    }

    #[test]
    fn a_door_beside_an_oblique_corner_turns_inside_as_one_piece() {
        let [a, b, c] = [P::new(18., 10.), P::new(20., 10.2), P::new(22., 10.)];
        let home = Shape::from(Polygon::new(vec![vec![a, b, c, P::new(32., 10.), P::new(32., 20.), P::new(24., 20.)]]));
        let door = Door::fit(&home, P::new(20., 10.), P::Y, 405.);
        assert!(!home.contains(a + P::Y * 3.));
        assert!(door.step.x > 1.);
        let left = door.reveal(&home, [a, b]).unwrap();
        let right = door.reveal(&home, [b, c]).unwrap();
        assert_eq!(left[2], right[3]);
        assert!(home.contains(left[3]));
    }

    #[test]
    fn a_spiral_needs_both_a_winding_way_and_its_lower_connection() {
        let centre = P::splat(20.);
        let radial = |i: u64, radius: f64| centre + P::from_angle(i as f64 * TAU / 20.) * radius;
        let circle = |r| (0..20).map(|i| radial(i, r)).collect();
        let polygon = Polygon::new(vec![circle(9.5), circle(4.)]);
        let b = Building { usage: "parking".into(), polygon, height: 9., roof_height: 0., ..house(Roof::Flat) };
        let home = Shape::from(b.polygon.clone());
        let hole = &b.polygon.rings[1];
        let way = |id, key: &str, nodes| Feature {
            id: Id::new(Kind::OsmWay, id), evidence: Evidence::Mapped, source: 0,
            tags: [("highway".into(), "service".into()), (key.into(), "yes".into())].into(),
            geometry: Geometry::Line(nodes),
        };
        let mut inputs = Inputs { features: vec![way(40, "oneway", (0..16).map(|i| (100 + i, radial(i, 6.5))).collect())], ..fixture::town() };
        assert!(Ramp::mapped(&inputs, &home, hole).is_none());
        inputs.features.push(way(41, "tunnel", vec![(99, radial(0, 10.)), (100, radial(0, 6.5))]));
        let ramp = Ramp::mapped(&inputs, &home, hole).unwrap();
        let (_, phase) = ramp.arc(&home, [radial(8, 9.5), radial(9, 9.5)]).unwrap();
        assert!((phase[1] - phase[0] - 0.05).abs() < 0.001);
        let t = scene(&b, 0, inputs.clone()).remove(&(Material::Wall as i32)).unwrap().finish();
        assert!(t.indices.len() / 3 < 600);
        assert!(t.vertices.iter().all(|v| {
            let [x, y, h] = v.at;
            let radius = (P::new(f64::from(x), f64::from(65536 - y)) / 100.).distance(centre);
            (3.99..=9.51).contains(&radius) && (-300..=9000).contains(&h) && (radius > 4.1 || h >= 8700)
        }));
        assert!(t.indices.chunks_exact(3).any(|face| {
            let [a, b, c] = [face[0], face[1], face[2]].map(|i| t.vertices[i as usize].at[2]);
            a == b && (a - c).abs() == 150
        }));
        inputs.features[1] = way(42, "tunnel", vec![(115, radial(15, 6.5)), (116, radial(15, 10.))]);
        assert_eq!(Ramp::mapped(&inputs, &home, hole).unwrap().rise, -ramp.rise);
    }
}
