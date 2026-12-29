//! A concrete frame in place of the lining on the open side of a gallery.
use super::{cells, curtain, geom, joined, joining, mesh, on_rim, rim, stations, Bore, Builder, Deck, Local, Material, Meshes, Polygon, Roads, Shape, Structure, Surface, KERB, PARAPET, P};
use glam::DVec3;
use map_core::Frame;
use map_roads::Galleries;

mod shelter;
pub use shelter::Shelters;

/// Metres between column centres, along a column and across the edge beam.
const BAY: f64 = 6.;
const COLUMN: f64 = 0.72;
const DEPTH: f64 = 0.62;

#[derive(Clone, Copy)]
enum Member { Parapet, Beam, Column }

#[derive(Clone, Copy)]
struct Section {
    at: P,
    inward: P,
    station: f64,
    foot: f64,
    road: f64,
    beam: f64,
    top: f64,
    inside: f64,
}

impl Section {
    fn new(deck: &Deck, surface: &Surface, at: P) -> Self {
        // Both neighbours of a bend must choose the same cross section,
        // including when they belong to different tiles.
        let station = geom::project(&deck.line, at).0;
        let inward = geom::at(&deck.line, station).map_or(P::ZERO, |(p, _)| (p - at).normalize_or_zero());
        let road = deck.height(at);
        let bank = surface.at(at);
        let foot = road.min(bank).min(surface.ground.floor(at)) - 0.1;
        // One face up to the higher of roof and soil. Joining separately
        // clipped strips there leaves cracks on steep terrain.
        let top = (road + deck.bore.low + Bore::COVER).max(bank);
        let p = at + inward * DEPTH;
        let inside = deck.ceiling(p, surface.at(p)) + 0.15;
        let beam = road + deck.bore.low - 0.45;
        Self { at, inward, station, foot, road, beam, top, inside }
    }

    /// From the outside bottom corner, up the fascia and back down inside.
    fn corners(self, member: Member) -> [DVec3; 4] {
        let corner = |d: f64, h| (self.at + self.inward * d).extend(h);
        let sill = self.road + KERB + PARAPET;
        match member {
            // A small batter keeps the retaining face off the kerb.
            Member::Parapet => [corner(0., self.foot), corner(-0.035, sill), corner(0.32, sill), corner(0.4, self.road)],
            // Return under the full slab. Embed the inside edge in it.
            Member::Beam => [corner(0., self.beam), corner(0., self.top), corner(DEPTH, self.inside), corner(DEPTH, self.beam)],
            // Stand on the deck, projecting in past the coping.
            Member::Column => [corner(0.04, self.road), corner(0.04, self.beam + 0.1), corner(0.54, self.beam + 0.1), corner(0.54, self.road)],
        }
    }

    // Where the hillside falls below the walk, within about one
    // terrain cell. Don't cut any farther down the slope than that.
    fn outside(self, surface: &Surface) -> P {
        let end = self.at - self.inward * 8.;
        let mut a = self.at;
        let above = |p| surface.at(p) - self.road - KERB;
        if above(a) <= 0. { return a; }
        for b in stations(surface, self.at, end).into_iter().skip(1) {
            if above(b) <= 0. { return a.lerp(b, above(a) / (above(a) - above(b))); }
            a = b;
        }
        end
    }
}

/// The terrain grid also cuts at every tile boundary. Decide on each
/// panel once, before clipping, so both sides of a cut share the frame
/// and a column or beam gets end faces only at its real ends.
#[derive(Default)]
pub struct Gallery {
    panels: Vec<[Section; 2]>,
    walls: Vec<[P; 2]>,
    joins: Vec<f64>,
    above: Vec<usize>,
    pub bank: Shape,
    /// Part of a bridge where the gallery provides its own barriers.
    pub covered: Shape,
}

fn owns(local: &Local, [a, b]: [P; 2]) -> bool {
    let p = (a + b) / 2.;
    // A line right on the boundary belongs to the tile on the inside.
    if on_rim(local, a, b) { local.owns(p + (b - a).normalize_or_zero().perp() * 0.01) } else { local.owns(p) }
}

// Ground and concrete are clipped and rounded separately. Return a
// narrow ledge beneath both sides of the joint to close hairline gaps.
fn ledge(part: &Shape) -> Shape {
    part.buffer(0.025).minus(&part.buffer(-0.025))
}

impl Gallery {
    pub fn new(galleries: &Galleries, deck: &Deck, roads: &Roads, surface: &Surface, hood: &mut Shape, taken: &Shape, land: &[(Material, Shape)]) -> Self {
        if deck.structure == Structure::Bridge && !galleries.shelters().is_empty() {
            return Self { covered: shelter::covered(galleries.shelters(), deck), ..Self::default() };
        }
        if deck.structure != Structure::Tunnel { return Self::default(); }
        let mut result = Self::default();
        let mut station = 0.;
        for pair in deck.roads.windows(2) {
            station += geom::length(&roads.roads[pair[0]].line);
            result.joins.push(station);
        }
        let mut near = None;
        for ([a, b], _) in rim(deck).filter(|e| !e.1) {
            for pair in result.cuts(deck, surface, &roads.decks, a, b).windows(2) {
                let (a, b) = (pair[0], pair[1]);
                if !galleries.open(deck, (a + b) / 2.)
                    || joined(deck, near.get_or_insert_with(|| joining(deck, roads)), a, b)
                    || !result.add(deck, surface, [a, b]) {
                    result.walls.push([a, b]);
                }
            }
        }
        if result.panels.is_empty() { return Self::default(); }
        result.expose(deck, surface, hood);
        let banks = result.panels.iter().map(|&[a, b]| Polygon::quad([a.at, b.at, b.outside(surface), a.outside(surface)]));
        let mut bank = Shape::union(banks).minus(&deck.outline);
        // The hood and bank meet along the frame. After separate cuts
        // even a submillimetre seam can round to a strip of hillside
        // suspended in the opening. Overlap only at this shared edge.
        if !bank.is_empty() && !hood.is_empty() {
            let seam = bank.buffer(0.01).and(&hood.buffer(0.01));
            bank = bank.or(&seam);
        }
        // A road, trail or railway beside the gallery keeps its own
        // level. Use the same footprint for the slope, its skirt and props.
        let area = bank.bounds();
        let paths = land.iter().filter(|(m, _)| matches!(m, Material::Asphalt | Material::Paving | Material::Gravel | Material::Rail | Material::Ballast | Material::Pitch));
        let fixed = [taken, &roads.asphalt, &roads.sidewalk, &roads.island].into_iter()
            .chain(roads.decks.iter().filter(|d| !std::ptr::eq(*d, deck)).map(|d| &d.outline))
            .chain(surface.ground.cuts.iter().map(|c| &c.shape)).chain(paths.map(|(_, s)| s));
        for shape in fixed.filter(|s| geom::overlaps(area, s.bounds())) { bank = bank.minus(shape); }
        result.bank = bank;
        result
    }

    /// A low corner of a steep terrain triangle can fall between all
    /// the samples in the hood. Trim that face over the lanes, leaving
    /// graded cuts and the gallery's edge alone.
    fn expose(&self, deck: &Deck, surface: &Surface, hood: &mut Shape) {
        if self.panels.is_empty() { return; }
        let ground = surface.ground;
        let area = [ground.origin, ground.origin + ground.step * (map_core::Ground::NODES - 1) as f64];
        let mut buried = deck.asphalt.minus(hood);
        let bounds = buried.bounds();
        for cut in ground.cuts.iter().filter(|c| geom::overlaps(bounds, c.bounds)) { buried = buried.minus(&cut.shape); }
        let mut low = vec![];
        cells(&buried, area, ground.step, &mut |piece| {
            let sample = |p: P| p.extend(ground.at(p) - deck.height(p) - deck.bore.low - Bore::COVER);
            let mut a = sample(piece[piece.len() - 1]);
            let mut edge = vec![];
            for b in piece.iter().copied().map(sample) {
                if (a.z < 0.) != (b.z < 0.) { edge.push(a.lerp(b, a.z / (a.z - b.z)).truncate()); }
                if b.z < 0. { edge.push(b.truncate()); }
                a = b;
            }
            if edge.len() >= 3 { low.push(Polygon::new(vec![edge])); }
        });
        if !low.is_empty() { *hood = hood.or(&Shape(low)); }
        // Adjacent cross-sections can end at different widths. After
        // rounding, a hairline between them can carry a terrain triangle
        // right through the lanes, even where the slab covers both sides.
        *hood = hood.close(0.01).and(&deck.outline);
    }

    /// A lower bore can remove the ground over a buried part of the
    /// gallery. Give that part a slab too, and stop the lower cut's
    /// retaining face at the gallery floor.
    pub fn roofs(galleries: &mut [Self], decks: &[Deck], hoods: &mut [Shape]) {
        for (i, deck) in decks.iter().enumerate() {
            if galleries[i].panels.is_empty() { continue; }
            let mut extra = vec![];
            for (j, (other, hood)) in decks.iter().zip(hoods.iter()).enumerate() {
                if i == j || hood.is_empty() { continue; }
                let before = extra.len();
                for piece in hood.and(&deck.outline).0 {
                    let p = piece.centroid();
                    if other.height(p) + other.bore.depth() < deck.height(p) { extra.push(piece); }
                }
                if extra.len() > before { galleries[j].above.push(i); }
            }
            if !extra.is_empty() { hoods[i] = hoods[i].or(&Shape(extra)); }
        }
    }

    pub(super) fn bank_height(&self, deck: &Deck, decks: &[Deck], surface: &Surface, ends: [P; 2]) -> [f64; 2] {
        let mut high = ends.map(|p| surface.at(p));
        for &i in &self.above {
            let gallery = &decks[i];
            let p = (ends[0] + ends[1]) / 2.;
            if gallery.outline.contains(p) && deck.height(p) + deck.bore.depth() < gallery.height(p) {
                for k in 0..2 { high[k] = high[k].min(gallery.height(ends[k])); }
            }
        }
        high
    }

    pub(super) fn seal(&self, out: &mut Builder, local: &Local, surface: &Surface, deck: &Deck, hood: &Shape) {
        if self.panels.is_empty() { return; }
        let joint = ledge(hood).and(&deck.outline);
        cells(&joint, local.rim, surface.step(), &mut |piece| out.fan(true, piece, |p| {
            local.at(p, deck.ceiling(p, surface.at(p)) + Bore::COVER - 0.1)
        }));
    }

    /// A straight rim can lose a collinear vertex between ways. Keep
    /// both the opening and its fascia on the gallery side of that cut.
    pub(super) fn cuts(&self, deck: &Deck, surface: &Surface, decks: &[Deck], a: P, b: P) -> Vec<P> {
        let mut cuts = stations(surface, a, b);
        let mut insert = |p| super::split(&mut cuts, a, p);
        for &i in &self.above {
            for p in decks[i].outline.clip(&[a, b], true).into_iter().flatten() { insert(p); }
        }
        if !self.joins.is_empty() {
            let [from, to] = [a, b].map(|p| geom::project(&deck.line, p).0);
            for &s in &self.joins {
                if s > from.min(to) && s < from.max(to) { insert(a.lerp(b, (s - from) / (to - from))); }
            }
        }
        cuts
    }

    /// A terrain triangle can bridge from the roof straight to the
    /// hillside, across the windows. Cut only the exposed strip outside
    /// the deck, matching the ground again along all three other edges.
    pub fn slope(meshes: &mut Meshes, local: &Local, surface: &Surface, deck: &Deck, part: &Shape) {
        if part.is_empty() { return; }
        let floor = |p| surface.at(p).min(deck.height(p) + KERB);
        let rock = mesh(meshes, Material::Rock);
        rock.edge();
        cells(part, local.rim, surface.step(), &mut |piece| rock.fan(true, piece, |p| local.at(p, floor(p))));
        cells(&ledge(part), local.rim, surface.step(), &mut |piece| rock.fan(true, piece, |p| local.at(p, floor(p) - 0.05)));
        let beyond = |a: P, b: P| (a + b) / 2. - (b - a).normalize_or_zero().perp() * 0.02;
        curtain(rock, local, surface, part, |a, b| !deck.outline.contains(beyond(a, b)), |p| [floor(p), surface.at(p)]);
    }

    /// Even the buried half of a gallery can share a terrain edge with
    /// the cut for a higher bore. Keep the skirt above the lining where
    /// there is cover, or below the floor if the cut has already lowered it.
    pub fn skirt(&self, deck: &Deck, surface: &Surface, ends: [P; 2], low: &mut [f64; 2], high: &mut [f64; 2]) {
        if self.panels.is_empty() { return; }
        let [a, b] = ends;
        if ![a, b, (a + b) / 2.].iter().any(|&p| deck.outline.contains(p)) { return; }
        let ceiling = ends.map(|p| deck.ceiling(p, surface.at(p)) + 0.05);
        if (0..2).all(|k| high[k] >= ceiling[k]) {
            for k in 0..2 { low[k] = low[k].max(ceiling[k]); }
        } else {
            for k in 0..2 {
                let drop = (high[k] - deck.height(ends[k]) + 0.05).max(0.);
                high[k] -= drop;
                low[k] -= drop;
            }
        }
    }

    /// The fascia replaces the outer face of the hood on this side.
    pub(super) fn framed(&self, [a, b]: [P; 2]) -> bool {
        let p = (a + b) / 2.;
        self.panels.iter().any(|&[l, r]| geom::project(&[l.at, r.at], p).1 < 0.002)
    }

    pub(super) fn walls(&self, local: &Local, emit: &mut dyn FnMut(P, P)) -> bool {
        if self.panels.is_empty() { return false; }
        for &span in &self.walls {
            if owns(local, span) { emit(span[0], span[1]); }
        }
        true
    }

    /// Keep the normal wall if even a part of the beam would overhang
    /// asphalt. A fork can use up the walk between two terrain stations.
    pub(super) fn add(&mut self, deck: &Deck, surface: &Surface, span: [P; 2]) -> bool {
        let [a, b] = span.map(|p| Section::new(deck, surface, p));
        let along = (b.at - a.at).normalize_or_zero();
        if [a, b].iter().any(|s| along.perp_dot(s.inward) < 0.7) { return false; }
        let inside = |s: Section| s.at + s.inward * (DEPTH + 0.04);
        let footprint = Polygon::quad([a.at, b.at, inside(b), inside(a)]);
        if !deck.asphalt.and(&footprint.into()).is_empty() { return false; }
        self.panels.push([a, b]);
        true
    }

    pub(super) fn draw(&self, out: &mut Builder, local: &Local, deck: &Deck) {
        if self.panels.is_empty() { return; }
        let frame = Frame::new(local.tile.ancestor(map_format::UNIT));
        let metre = frame.metre(deck.line[0]);
        let n = self.panels.len();
        for (i, &[a, b]) in self.panels.iter().enumerate() {
            if !owns(local, [a.at, b.at]) { continue; }
            let ends = [a.at.distance(self.panels[(i + n - 1) % n][1].at) > 0.001, b.at.distance(self.panels[(i + 1) % n][0].at) > 0.001];
            for member in [Member::Parapet, Member::Beam] {
                draw(out, local, [a, b].map(|s| s.corners(member)), ends, member);
            }

            let column = [a, b].map(|s| s.corners(Member::Column));
            columns([a.station, b.station], [BAY * metre, COLUMN * metre], column, ends, |part, caps| draw(out, local, part, caps, Member::Column));
        }
    }
}

type Strip = [[DVec3; 4]; 2];

/// Intersect each column with the span, also when the rim runs
/// against the road. The full road sets the spacing before clipping.
fn columns([a, b]: [f64; 2], [pitch, width]: [f64; 2], column: Strip, ends: [bool; 2], mut emit: impl FnMut(Strip, [bool; 2])) {
    let (lo, hi) = (a.min(b), a.max(b));
    for k in (lo / pitch).floor() as i64..=(hi / pitch).floor() as i64 {
        let centre = (k as f64 + 0.5) * pitch;
        let (from, to) = (centre - width / 2., centre + width / 2.);
        if to <= lo || from >= hi { continue; }
        // A round join on the outside of a bend projects onto a
        // single station. Carry a column at that station around it.
        let part = if hi - lo < 1e-6 { column } else {
            let mut limits = [from.max(lo), to.min(hi)];
            if a > b { limits.reverse(); }
            limits.map(|s| {
                let t = (s - a) / (b - a);
                std::array::from_fn(|k| column[0][k].lerp(column[1][k], t))
            })
        };
        let cap = |s| s <= from || s >= to;
        emit(part, [cap(a) || ends[0], cap(b) || ends[1]]);
    }
}

/// Long faces, exposed ends and either the coping or the soffit.
fn faces([a, b]: Strip, ends: [bool; 2], member: Member, mut face: impl FnMut([DVec3; 4])) {
    face([a[0], b[0], b[1], a[1]]);
    face([a[2], b[2], b[3], a[3]]);
    if ends[0] { face(a); }
    if ends[1] { face([b[3], b[2], b[1], b[0]]); }
    match member {
        Member::Parapet => face([a[1], b[1], b[2], a[2]]),
        Member::Beam => face([a[3], b[3], b[0], a[0]]),
        Member::Column => {}
    }
}

fn draw(out: &mut Builder, local: &Local, strip: Strip, ends: [bool; 2], member: Member) {
    faces(strip, ends, member, |quad| {
        let [a, b, c, d] = quad.map(|p| local.at(p.truncate(), p.z));
        out.edge();
        out.face([a, b, c], 0);
        out.face([a, c, d], 0);
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::solid::{deck, hood};
    use map_core::{fixture, Evidence, Feature, Geometry, Ground, Id, Kind, Material, Structure};

    fn local(frame: Frame, p: P) -> Local {
        let tile = frame.tile.descendants(16).find(|&t| {
            let [lo, hi] = frame.bounds(t);
            p.cmpge(lo).all() && p.cmplt(hi).all()
        }).unwrap();
        let bounds = frame.bounds(tile);
        Local { tile, bounds, rim: bounds, base: 400., grain: [1.; 2] }
    }

    fn tunnel(line: Vec<P>) -> Deck {
        Deck {
            structure: Structure::Tunnel, layer: -1, heights: vec![400.; line.len()],
            asphalt: geom::stroke(&line, 7.2, geom::Cap::Butt), outline: geom::stroke(&line, 10., geom::Cap::Butt),
            line, roads: vec![0], bore: Bore::STREET,
        }
    }

    #[test]
    fn keep_the_beam_out_of_a_widening_between_two_sections() {
        let town = fixture::town();
        let ground = Ground::new(&town.frame, &town.terrain);
        let surface = Surface { ground: &ground, stride: 1 };
        let mut d = tunnel(vec![P::new(20., 80.), P::new(140., 80.)]);
        let edge = [P::new(72., 75.), P::new(78., 75.)];
        assert!(Gallery::default().add(&d, &surface, edge));
        let bay = Polygon::rectangle([P::new(76., 75.57), P::new(76.3, 77.)]);
        d.asphalt = d.asphalt.or(&bay.into());
        assert!(!Gallery::default().add(&d, &surface, edge));
    }

    #[test]
    fn the_open_cut_of_a_lower_tunnel_exposes_the_gallery_roof() {
        let town = fixture::town();
        let mut ground = Ground::new(&town.frame, &town.terrain);
        ground.heights.fill(407.);
        let surface = Surface { ground: &ground, stride: 1 };
        let gallery = tunnel(vec![P::new(20., 80.), P::new(140., 80.)]);
        // Both the portal and part of the lower cut's side lie under
        // the gallery. Neither can extend into its lanes.
        let mut crossing = tunnel(vec![P::new(80., 20.), P::new(80., 82.)]);
        let edge = [P::new(72., 75.), P::new(78., 75.)];
        let exposed = Shape::from(Polygon::rectangle([P::new(20., 75.), P::new(65., 85.)]));
        for drop in [0., 15.] {
            crossing.heights.fill(400. - drop);
            let decks = [gallery.clone(), crossing.clone()];
            let mut roofs = [exposed.clone(), crossing.outline.clone()];
            let mut frames = [Gallery::default(), Gallery::default()];
            Gallery::roofs(&mut frames, &decks, &mut roofs);
            assert!(!roofs[0].contains(P::splat(80.)));
            assert!(frames[0].add(&gallery, &surface, edge));
            Gallery::roofs(&mut frames, &decks, &mut roofs);
            assert_eq!(roofs[0].contains(P::splat(80.)), drop > 0.);
            assert!(roofs[0].contains(P::new(55., 80.)));
            assert!(!roofs[0].contains(P::new(70., 80.)));
            assert!(!roofs[0].contains(P::new(80., 90.)));
            assert_eq!(roofs[1].area(), crossing.outline.area());
            if drop > 0. {
                let roads = Roads { decks: decks.into(), ..Default::default() };
                let tile = local(town.frame, P::splat(80.));
                let mut meshes = Meshes::new();
                deck(&mut meshes, &tile, &surface, &roads.decks[1], (&roofs[1], &frames[1]), &roads, (&roads.asphalt, &[]));
                let concrete = meshes.remove(&(Material::Concrete as i32)).unwrap().finish();
                let at = |y| tile.at(P::new(80., y), 400.)[1];
                // A tall face outside the gallery still reaches the soil.
                assert!(concrete.vertices.iter().any(|v| v.at[1] > at(75.) && v.at[2] == 7000));
                assert!(concrete.vertices.iter().any(|v| v.at[1] < at(81.) && v.at[2] == 0));
                for t in concrete.indices.chunks_exact(3) {
                    let points = [t[0], t[1], t[2]].map(|i| concrete.vertices[i as usize].at);
                    if points.iter().any(|v| v[1] < at(75.01)) { assert!(points.iter().all(|v| v[2] <= 0)); }
                }
            }
        }
    }

    #[test]
    fn a_low_grid_corner_between_hood_samples_stays_out_of_the_lanes() {
        let town = fixture::town();
        let mut ground = Ground::new(&town.frame, &town.terrain);
        let i = (Ground::NODES / 2 + 12) * (Ground::NODES + 1);
        let p = ground.node(i);
        ground.heights.fill(418.);
        ground.heights[i] = 403.8;
        let surface = Surface { ground: &ground, stride: 1 };
        let d = tunnel(vec![p + P::new(-60., 0.75), p + P::new(60., 0.75)]);
        let mut roof = hood(&d, &surface);
        assert!(!roof.contains(p));
        let mut frame = Gallery::default();
        assert!(frame.add(&d, &surface, [p + P::new(-3., -4.25), p + P::new(3., -4.25)]));
        frame.expose(&d, &surface, &mut roof);
        assert!(roof.contains(p));
        assert!(!roof.contains(p + P::Y));
    }

    #[test]
    fn the_column_continues_around_the_outside_of_a_bend() {
        let town = fixture::town();
        let mut ground = Ground::new(&town.frame, &town.terrain);
        ground.heights.fill(400.);
        let surface = Surface { ground: &ground, stride: 1 };
        let corner = P::new(35., 80.);
        let d = tunnel(vec![P::new(20., 80.), corner, P::new(55., 95.)]);
        let mut opening = Gallery::default();
        let arc = [corner - P::Y * 5., corner + P::new(3., -4.)];
        assert!(opening.add(&d, &surface, arc));
        let mut out = Builder::default();
        opening.draw(&mut out, &local(town.frame, corner), &d);
        let mesh = out.finish();
        let columns = mesh.indices.chunks_exact(3).filter(|f| {
            let h = [f[0], f[1], f[2]].map(|k| mesh.vertices[k as usize].at[2]);
            h.iter().max().unwrap() - h.iter().min().unwrap() > 3000
        });
        assert_eq!(columns.count(), 8);
    }

    #[test]
    fn neighbouring_units_share_a_column_even_when_the_road_runs_backwards() {
        let south = fixture::town().frame;
        let north = Frame::new(map_format::TileId { y: south.tile.y - 1, ..south.tile });
        for direction in [-1., 1.] {
            let mut width = 0.;
            for (frame, sign) in [(south, -1.), (north, 1.)] {
                let p = |along| {
                    let (lat, lon) = south.unproject(P::new(60., south.side / 2. + along));
                    frame.project(lat, lon)
                };
                let mut ground = Ground::new(&frame, &map_core::Terrain::default());
                ground.heights.fill(400.);
                let tile = local(frame, p(sign));
                let d = tunnel(vec![p(-501. * direction), p(501. * direction)]);
                let mut opening = Gallery::default();
                for span in [[-5., 0.], [0., 5.]] {
                    assert!(opening.add(&d, &Surface { ground: &ground, stride: 1 }, span.map(|s| p(s) + 5. * P::X)));
                }
                let mut out = Builder::default();
                opening.draw(&mut out, &tile, &d);
                let t = out.finish();
                // Two long faces and one exposed end. No cap on the cut.
                let mut reach = 0_f64;
                let mut count = 0;
                let step = (tile.bounds[1].y - tile.bounds[0].y) / map_format::RENDER_EXTENT;
                for f in t.indices.chunks_exact(3) {
                    let points = [f[0], f[1], f[2]].map(|k| t.vertices[k as usize].at);
                    let heights = points.map(|v| v[2]);
                    if heights.iter().max().unwrap() - heights.iter().min().unwrap() < 3000 { continue; }
                    count += 1;
                    for [_, y, _] in points {
                        let offset = tile.bounds[1].y - f64::from(y) * step - p(0.).y;
                        reach = reach.max(offset * sign);
                    }
                }
                assert_eq!(count, 6);
                width += reach * frame.scale(p(0.));
            }
            assert!((width - COLUMN).abs() < 0.01, "{width}");
        }
    }

    fn roadside_gallery(town: &mut map_core::Inputs, y: f64) -> (Roads, Ground) {
        town.features = vec![Feature {
            id: Id::new(Kind::OsmWay, 1), source: 0, evidence: Evidence::Mapped,
            tags: [("highway", "motorway"), ("lanes", "2"), ("tunnel", "avalanche_protector"), ("covered", "yes"), ("layer", "-1"), ("avalanche_protector:right", "open")]
                .map(|(k, v)| (k.into(), v.into())).into(),
            geometry: Geometry::Line(vec![(1, P::new(20., y + 5.)), (2, P::new(140., y + 5.))]),
        }];
        let (mut roads, ground) = map_roads::build(town);
        roads.decks[0].outline = geom::stroke(&roads.decks[0].line, 10., geom::Cap::Butt);
        roads.decks[0].heights.fill(400.);
        (roads, ground)
    }

    #[test]
    fn rounded_cuts_leave_no_strip_of_hillside_across_a_gallery() {
        let mut town = fixture::town();
        let step = town.frame.side / (4. * map_format::RENDER_EXTENT);
        let y = step / 2. - 0.0005;
        let (roads, mut ground) = roadside_gallery(&mut town, y);
        for i in 0..ground.heights.len() {
            ground.heights[i] = 401.5 + ground.node(i).y.clamp(-6., 6.);
        }
        let surface = Surface { ground: &ground, stride: 1 };
        let sides = Galleries::new(&town, &roads, &ground);
        let d = &roads.decks[0];
        // Two almost coincident edges round to separate render vertices.
        let p = P::new(80., y);
        let tile = local(town.frame, p);
        assert_ne!(tile.at(p, 400.), tile.at(p + P::Y * 0.001, 400.));
        let slit = Polygon::rectangle([P::new(73., -1.), P::new(73.001, 4.)]);
        let mut roof = d.outline.buffer(-0.001).minus(&slit.into());
        let path = Polygon::rectangle([P::new(90., -3.), P::new(96., y)]);
        let gallery = Gallery::new(&sides, d, &roads, &surface, &mut roof, &Shape::default(), &[(Material::Paving, path.into())]);
        let edge = Shape::from(Polygon::rectangle([p - P::new(1., 0.1), p + P::new(1., 0.1)]));
        assert!(edge.minus(&roof).minus(&gallery.bank).is_empty());
        assert!(roof.contains(P::new(73.0005, 0.7)));
        assert!(!gallery.bank.contains(P::new(92., y - 0.005)));
    }

    #[test]
    fn a_gallery_along_a_tile_boundary_keeps_its_edge_beam() {
        let mut town = fixture::town();
        let (roads, mut ground) = roadside_gallery(&mut town, 0.);
        // The roof is under the bank, which falls away immediately
        // outside it. There is no exposed slab to close the upper seam.
        for i in 0..ground.heights.len() {
            ground.heights[i] = 406.7 + ground.node(i).y.clamp(-12., 12.);
        }
        let surface = Surface { ground: &ground, stride: 1 };
        let galleries = Galleries::new(&town, &roads, &ground);
        let d = &roads.decks[0];
        assert!(galleries.open(d, P::new(80., 0.)));
        let path = Polygon::rectangle([P::new(72., -4.), P::new(88., -2.)]);
        let mut roof = hood(d, &surface);
        let gallery = Gallery::new(&galleries, d, &roads, &surface, &mut roof, &Shape::default(), &[(Material::Paving, path.into())]);
        assert!(gallery.bank.contains(P::new(80., -1.)));
        assert!(!gallery.bank.contains(P::new(80., -3.)));
        for y in [-1., 1.] {
            let tile = local(town.frame, P::new(80., y));
            let mut meshes = Meshes::new();
            deck(&mut meshes, &tile, &surface, d, (&roof, &gallery), &roads, (&roads.asphalt, &[]));
            let concrete = meshes.remove(&(Material::Concrete as i32)).unwrap_or_default().finish();
            let edge = tile.at(P::new(80., 0.), 400.)[1];
            for height in [3850, 6700] {
                assert_eq!(concrete.vertices.iter().any(|v| v.at[1] == edge && v.at[2] == height), y > 0.);
            }
        }
    }
}
