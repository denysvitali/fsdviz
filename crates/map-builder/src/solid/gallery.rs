//! A concrete frame in place of the lining on the open side of a gallery.
use super::{cells, curtain, geom, joined, joining, mesh, on_rim, rim, stations, Bore, Builder, Deck, Local, Material, Meshes, Polygon, Roads, Shape, Structure, Surface, KERB, PARAPET, P};
use glam::DVec3;
use map_core::Frame;
use map_roads::Galleries;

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
    pub bank: Shape,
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
    pub fn new(galleries: &Galleries, deck: &Deck, roads: &Roads, surface: &Surface, taken: &Shape, land: &[(Material, Shape)]) -> Self {
        if deck.structure != Structure::Tunnel { return Self::default(); }
        let mut result = Self::default();
        let mut station = 0.;
        for pair in deck.roads.windows(2) {
            station += geom::length(&roads.roads[pair[0]].line);
            result.joins.push(station);
        }
        let mut near = None;
        for ([a, b], _) in rim(deck).filter(|e| !e.1) {
            for pair in result.cuts(deck, surface, a, b).windows(2) {
                let (a, b) = (pair[0], pair[1]);
                if !galleries.open(deck, (a + b) / 2.)
                    || joined(deck, near.get_or_insert_with(|| joining(deck, &roads.decks)), a, b)
                    || !result.add(deck, surface, [a, b]) {
                    result.walls.push([a, b]);
                }
            }
        }
        if result.panels.is_empty() { return Self::default(); }
        let banks = result.panels.iter().map(|&[a, b]| Polygon::quad([a.at, b.at, b.outside(surface), a.outside(surface)]));
        let mut bank = Shape::union(banks);
        // A road, trail or railway beside the gallery keeps its own
        // level. Use the same footprint for the slope, its skirt and props.
        let area = bank.bounds();
        let paths = land.iter().filter(|(m, _)| matches!(m, Material::Asphalt | Material::Paving | Material::Gravel | Material::Rail | Material::Ballast | Material::Pitch));
        let fixed = [taken, &roads.asphalt, &roads.sidewalk, &roads.island].into_iter()
            .chain(roads.decks.iter().map(|d| &d.outline)).chain(surface.ground.cuts.iter().map(|c| &c.shape)).chain(paths.map(|(_, s)| s));
        for shape in fixed.filter(|s| geom::overlaps(area, s.bounds())) { bank = bank.minus(shape); }
        result.bank = bank;
        result
    }

    /// A lower bore can remove the ground over a buried part of the
    /// gallery. Give just that part a slab too, on the gallery's grade.
    pub fn roof(&self, index: usize, decks: &[Deck], hoods: &mut [Shape]) {
        if self.panels.is_empty() { return; }
        let deck = &decks[index];
        let mut extra = vec![];
        for (other, hood) in decks.iter().zip(hoods.iter()) {
            if std::ptr::eq(deck, other) || hood.is_empty() { continue; }
            for piece in hood.and(&deck.outline).0 {
                let p = piece.centroid();
                if other.height(p) + other.bore.depth() < deck.height(p) { extra.push(piece); }
            }
        }
        if !extra.is_empty() { hoods[index] = hoods[index].or(&Shape(extra)); }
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
    pub(super) fn cuts(&self, deck: &Deck, surface: &Surface, a: P, b: P) -> Vec<P> {
        let mut cuts = stations(surface, a, b);
        if self.joins.is_empty() { return cuts; }
        let [from, to] = [a, b].map(|p| geom::project(&deck.line, p).0);
        for &s in &self.joins {
            if s <= from.min(to) || s >= from.max(to) { continue; }
            let p = a.lerp(b, (s - from) / (to - from));
            if cuts.iter().any(|q| q.distance(p) < 0.001) { continue; }
            let i = cuts.partition_point(|q| q.distance_squared(a) < p.distance_squared(a));
            cuts.insert(i, p);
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
        let pitch = BAY * metre;
        let width = COLUMN * metre;
        let n = self.panels.len();
        for (i, &[a, b]) in self.panels.iter().enumerate() {
            if !owns(local, [a.at, b.at]) { continue; }
            let ends = [a.at.distance(self.panels[(i + n - 1) % n][1].at) > 0.001, b.at.distance(self.panels[(i + 1) % n][0].at) > 0.001];
            for member in [Member::Parapet, Member::Beam] {
                draw(out, local, [a, b].map(|s| s.corners(member)), ends, member);
            }

            // The complete deck sets the rhythm. Intersect each column
            // with this span, also when the rim runs against the road.
            let (lo, hi) = (a.station.min(b.station), a.station.max(b.station));
            let column = [a, b].map(|s| s.corners(Member::Column));
            for k in (lo / pitch).floor() as i64..=(hi / pitch).floor() as i64 {
                let centre = (k as f64 + 0.5) * pitch;
                let (from, to) = (centre - width / 2., centre + width / 2.);
                if to <= lo || from >= hi { continue; }
                // A round join on the outside of a bend projects onto a
                // single station. Carry a column at that station around it.
                let part = if hi - lo < 1e-6 { column } else {
                    let mut limits = [from.max(lo), to.min(hi)];
                    if a.station > b.station { limits.reverse(); }
                    limits.map(|s| {
                        let t = (s - a.station) / (b.station - a.station);
                        std::array::from_fn(|k| column[0][k].lerp(column[1][k], t))
                    })
                };
                let cap = |s: Section| s.station <= from || s.station >= to;
                draw(out, local, part, [cap(a) || ends[0], cap(b) || ends[1]], Member::Column);
            }
        }
    }
}

/// Long faces, exposed ends and either the coping or the soffit.
fn draw(out: &mut Builder, local: &Local, strip: [[DVec3; 4]; 2], ends: [bool; 2], member: Member) {
    let [a, b] = strip.map(|s| s.map(|p| local.at(p.truncate(), p.z)));
    let mut face = |[a, b, c, d]: [[i32; 3]; 4]| {
        out.edge();
        out.face([a, b, c], 0);
        out.face([a, c, d], 0);
    };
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
        let ground = Ground::new(&town.frame, &town.terrain);
        let gallery = tunnel(vec![P::new(20., 80.), P::new(140., 80.)]);
        let mut crossing = tunnel(vec![P::new(80., 20.), P::new(80., 140.)]);
        let mut opening = Gallery::default();
        let edge = [P::new(72., 75.), P::new(78., 75.)];
        assert!(opening.add(&gallery, &Surface { ground: &ground, stride: 1 }, edge));
        let exposed = Shape::from(Polygon::rectangle([P::new(20., 75.), P::new(65., 85.)]));
        for drop in [0., 15.] {
            crossing.heights.fill(400. - drop);
            let decks = [gallery.clone(), crossing.clone()];
            let mut roofs = [exposed.clone(), crossing.outline.clone()];
            Gallery::default().roof(0, &decks, &mut roofs);
            assert!(!roofs[0].contains(P::splat(80.)));
            opening.roof(0, &decks, &mut roofs);
            assert_eq!(roofs[0].contains(P::splat(80.)), drop > 0.);
            assert!(roofs[0].contains(P::new(55., 80.)));
            assert!(!roofs[0].contains(P::new(70., 80.)));
            assert!(!roofs[0].contains(P::new(80., 90.)));
            assert_eq!(roofs[1].area(), crossing.outline.area());
        }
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

    #[test]
    fn a_gallery_along_a_tile_boundary_keeps_its_edge_beam() {
        let mut town = fixture::town();
        town.features = vec![Feature {
            id: Id::new(Kind::OsmWay, 1), source: 0, evidence: Evidence::Mapped,
            tags: [("highway", "motorway"), ("lanes", "2"), ("tunnel", "avalanche_protector"), ("covered", "yes"), ("layer", "-1"), ("avalanche_protector:right", "open")]
                .map(|(k, v)| (k.into(), v.into())).into(),
            geometry: Geometry::Line(vec![(1, P::new(20., 5.)), (2, P::new(140., 5.))]),
        }];
        let (mut roads, mut ground) = map_roads::build(&town);
        roads.decks[0].outline = geom::stroke(&roads.decks[0].line, 10., geom::Cap::Butt);
        roads.decks[0].heights.fill(400.);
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
        let gallery = Gallery::new(&galleries, d, &roads, &surface, &Shape::default(), &[(Material::Paving, path.into())]);
        assert!(gallery.bank.contains(P::new(80., -1.)));
        assert!(!gallery.bank.contains(P::new(80., -3.)));
        let roof = hood(d, &surface);
        for y in [-1., 1.] {
            let tile = local(town.frame, P::new(80., y));
            let mut meshes = Meshes::new();
            deck(&mut meshes, &tile, &surface, d, &roof, &roads, &gallery);
            let concrete = meshes.remove(&(Material::Concrete as i32)).unwrap_or_default().finish();
            let edge = tile.at(P::new(80., 0.), 400.)[1];
            for height in [3850, 6700] {
                assert_eq!(concrete.vertices.iter().any(|v| v.at[1] == edge && v.at[2] == height), y > 0.);
            }
        }
    }
}
