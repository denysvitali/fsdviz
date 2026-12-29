//! One unit's world as tiles.
use crate::drape::{cells, Builder, Local, Surface};
use crate::solid::{self, landmarks::{Grounds, Landmarks, Pitches, Pools}, mesh, Meshes};
use map_core::geom::{offset, stroke, Cap, Rows};
use map_core::{Environment, Evidence, Geometry, Ground, Inputs, Markings, Marking, Material, Model, Polygon, Prop, Roads, Shape, Structure, P, RAISED};
use map_format::mesh::{Copy, Vertex};
use map_format::proto::{self, Instances, Line, RenderTile};
use map_format::{TileId, SEMANTIC_EXTENT};
use map_roads::Galleries;
use rayon::prelude::*;
use std::collections::BTreeMap;

mod shore;

/// Paint above what it is on: enough to survive rounding to millimetres.
const PAINT: f64 = 0.012;

/// Material, height above the ground and shape, from the top down. Disjoint
/// once each has given way to those before it.
type Layers = Vec<(Material, f64, Shape)>;
/// Among them all that is raised by a kerb.
const WALKS: usize = 4;
/// Width of the visible stone edge, including around planted islands.
const KERB: f64 = 0.15;
/// Steeper than soil or paving lies, height over distance.
const STEEP: f64 = 1.1;

/// What lies on the ground in one tile, and in each cut.
struct Cover {
    ground: Layers,
    cuts: Vec<(usize, Layers)>,
}

struct Banks {
    shore: shore::Banks,
    bridges: solid::Abutments,
}

/// What a surface is made of where it is too steep for that.
fn steep(material: Material) -> Material {
    match material {
        // A hillside can carry forest well past the grade of a man-made
        // bank. Keep the mapped cover so cliffs can emerge gradually as
        // the slope increases, without outlining individual triangles.
        Material::Woodland | Material::Asphalt | Material::Kerb => material,
        Material::Rock | Material::Gravel => Material::Rock,
        _ => Material::Concrete,
    }
}

/// Rails set into a street.
struct Tram {
    line: Vec<P>,
    gauge: f64,
    bridge: bool,
}

fn trams(inputs: &Inputs) -> Vec<Tram> {
    inputs.features.iter().filter(|f| f.is("railway", "tram") && f.tag("tunnel").is_none_or(|t| t == "no")).filter_map(|f| {
        let Geometry::Line(nodes) = &f.geometry else { return None };
        let gauge = f.tag("gauge").and_then(|g| g.parse::<f64>().ok()).map_or(1.435, |mm| mm / 1000.);
        (0.6..=2.).contains(&gauge).then(|| Tram { line: nodes.iter().map(|n| n.1).collect(), gauge, bridge: f.tag("bridge").is_some_and(|b| b != "no") })
    }).collect()
}

pub struct World<'a> {
    pub inputs: &'a Inputs,
    pub roads: &'a Roads,
    pub ground: &'a Ground,
    pub markings: &'a Markings,
    pub environment: &'a Environment,
    /// For each z16 tile.
    covers: BTreeMap<TileId, Cover>,
    hoods: Vec<Shape>,
    galleries: Vec<solid::Gallery>,
    shelters: solid::Shelters,
    gantries: Vec<map_environment::TollGantry>,
    planted: Shape,
    trams: Vec<Tram>,
    around: solid::Around<'a>,
    landings: Vec<solid::Landing>,
    barriers: solid::Barriers<'a>,
    pub landmarks: Landmarks,
    pub pools: Pools,
    pub pitches: Pitches,
    pub grounds: Grounds,
    banks: Banks,
}

/// Narrower than anyone plants: where a surveyed kerb and a road's assumed
/// width don't quite meet.
const GAP: f64 = 1.5;
/// Known around a tile while its layers are made, so that nothing in it
/// depends on where the tile ends.
const AROUND: f64 = 10.;
/// What paving encloses is paved, too, if it is no larger, m².
const POCKET: f64 = 12.;
/// Between two tracks that share their ballast at most.
const TRACKS: f64 = 2.5;
/// From some hundred metres an outline may be off by this much, metres, and
/// a patch so small doesn't show, m².
const AFAR: f64 = 0.9;
const SPECK: f64 = 30.;
/// How far water goes on under a tile's edge.
const SEAM: f64 = 0.5;

/// Strips of bare ground between paved surfaces that are really paved, too.
fn gaps(paved: &Shape, taken: &Shape) -> Shape {
    let closed = paved.close(GAP);
    let pockets = closed.or(paved).or(taken).0.iter().flat_map(|p| &p.rings[1..]).map(|r| Polygon::new(vec![r.clone()])).filter(|p| p.area() < POCKET).collect();
    closed.or(&Shape(pockets)).minus(paved).minus(taken)
}

/// Clipping two nearly identical outlines can leave a strip a few
/// millimetres wide. Raising that strip would stand a kerb across a
/// forecourt. Measure whole pieces before cutting them at a tile edge.
fn raised_walks(mut walks: Shape) -> Shape {
    walks.0.retain(|p| {
        let ring = &p.rings[0];
        let perimeter = map_core::geom::length(ring) + ring[0].distance(ring[ring.len() - 1]);
        p.area() > 0.01 * perimeter
    });
    walks
}

/// Keep the survey's island height and kerb. A mapped bed or a narrow
/// planted median seen in the aerial can replace just the inner paving.
/// A surrounding park alone says nothing about a traffic island.
fn planted(inputs: &Inputs, roads: &Roads) -> Shape {
    if roads.island.is_empty() { return Shape::default(); }
    let mapped = inputs.features.iter().filter_map(|f| {
        let Geometry::Area(p) = &f.geometry else { return None };
        (f.evidence == Evidence::Mapped && matches!(f.tag("landuse"), Some("grass" | "flowerbed" | "greenery"))).then(|| p.clone())
    });
    let medians = roads.island.0.iter().filter(|p| inputs.photo.as_ref().is_some_and(|photo| map_environment::planted_median(photo, p)));
    let beds = Shape::union(mapped.chain(medians.cloned()));
    if beds.is_empty() { return beds; }
    roads.island.buffer(-KERB).and(&beds)
}

/// A bridge entering a tunnel can be metres below the surrounding
/// terrain. Even if its vertices are clear, a hillside triangle can
/// cross the last metres of pavement. Split the bank at the portal.
fn portal_bed(deck: &map_core::Deck, roads: &Roads, ground: &Ground, bounds: [P; 2]) -> Shape {
    if deck.structure != Structure::Bridge { return Shape::default(); }
    let mut bed = Shape::default();
    let reach = deck.roads.iter().map(|&i| roads.roads[i].width).fold(10., f64::max) + ground.step;
    for k in [0, deck.line.len() - 1] {
        let (p, h) = (deck.line[k], deck.heights[k]);
        let area = [p - reach, p + reach];
        if !map_core::geom::overlaps(area, bounds) || ground.at(p) < h - 0.5 { continue; }
        let joins = roads.decks.iter().any(|d| d.structure == Structure::Tunnel
            && [0, d.line.len() - 1].into_iter().any(|i| d.line[i].distance(p) < 0.1 && (d.heights[i] - h).abs() < 0.25));
        if !joins { continue; }
        // Include the corners of a skew joint and the sliver between
        // the two differently oriented end caps.
        let end = Polygon::rectangle(area);
        bed = bed.or(&deck.outline.and(&end.into()).buffer(0.5));
    }
    bed
}

/// Approach asphalt or raised paving can continue beyond an abutment.
/// Let the deck own that overlap while keeping streets passing underneath.
fn approach_overlap(paving: &Shape, decks: &[map_core::Deck], ground: &Ground, cut: Option<&map_core::Cut>, joint: f64) -> Shape {
    if paving.is_empty() { return Shape::default(); }
    let [lo, hi] = paving.bounds();
    let bounds = [lo - joint, hi + joint];
    let mut overlaps = vec![];
    for deck in decks.iter().filter(|d| d.structure == Structure::Bridge && map_core::geom::overlaps(bounds, d.asphalt.bounds())) {
        let length = map_core::geom::length(&deck.line);
        let apron = if joint > 0. { &deck.asphalt.buffer(joint) } else { &deck.asphalt };
        for piece in paving.and(apron).0 {
            let station = map_core::geom::project(&deck.line, piece.centroid()).0;
            if station.min(length - station) > 12. { continue; }
            let gap = |p| cut.map_or_else(|| ground.at(p), |c| c.at(ground, p)) - deck.height(p);
            let near = |&p: &P| gap(p).abs() < 1.5;
            if piece.rings[0].iter().all(near) {
                overlaps.push(piece);
            } else if piece.rings[0].iter().any(near) {
                // The toe of a rounded approach can run down a steep
                // embankment. Its low tip must not keep the high part
                // above the paint. Split on the same planes as the road.
                let (points, faces) = piece.triangulate();
                for face in faces {
                    ground.cut(face.map(|i| points[i as usize]), |part| {
                        let mut clipped = part.to_vec();
                        for side in [-1., 1.] {
                            let mut ring = vec![];
                            for (&a, &b) in clipped.iter().zip(clipped.iter().cycle().skip(1)) {
                                let (u, v) = (side * gap(a) - 1.5, side * gap(b) - 1.5);
                                if u <= 0. { ring.push(a); }
                                if u * v < 0. { ring.push(a.lerp(b, u / (u - v))); }
                            }
                            clipped = ring;
                        }
                        if clipped.len() >= 3 { overlaps.push(Polygon::new(vec![clipped])); }
                    });
                }
            }
        }
    }
    Shape::union(overlaps)
}

impl<'a> World<'a> {
    pub fn new(inputs: &'a Inputs, roads: &'a Roads, ground: &'a Ground, markings: &'a Markings, environment: &'a mut Environment) -> Self {
        let pools = Pools::place(inputs, environment);
        let pitches = Pitches::place(inputs, &mut environment.notes);
        let mut grounds = Grounds::place(inputs, &mut environment.notes);
        let landmarks = Landmarks::place(&inputs.frame, &mut environment.buildings, &mut environment.notes);
        let surface = Surface { ground, stride: 1 };
        landmarks.plant(&surface, environment);
        let mut hoods: Vec<Shape> = roads.decks.iter().map(|d| solid::hood(d, &surface)).collect();
        let sides = Galleries::new(inputs, roads, ground);
        let shelters = solid::Shelters::new(sides.shelters(), roads, &inputs.frame, ground);
        let solid = environment.buildings.iter().filter(|b| b.min_height < 0.5).map(|b| &b.polygon);
        let taken = Shape(solid.chain(environment.water.iter().flat_map(|w| &w.0.0)).cloned().collect());
        let abutments = solid::Abutments::new(inputs, roads, &surface, environment, &taken);
        let mut galleries: Vec<_> = roads.decks.iter().zip(&mut hoods).map(|(d, hood)| {
            solid::Gallery::new(&sides, d, roads, &surface, hood, &taken, &environment.land)
        }).collect();
        let open = Shape(hoods.iter().flat_map(|c| c.0.iter().cloned()).collect());
        let paved = Shape(roads.sidewalk.0.iter().chain(&roads.island.0).cloned().collect());
        let paved = landmarks.paving(paved, &environment.buildings);
        let mut around = solid::Around::new(inputs, &environment.buildings, [&roads.asphalt, &roads.sidewalk]);
        let paved = grounds.forecourts(paved, &mut around);
        let planted = planted(inputs, roads);
        let whole: Vec<Shape> = [open, taken, paved, roads.asphalt.clone(), planted.clone()].into_iter().chain(environment.land.iter().rev().map(|l| l.1.clone())).collect();
        // By quarters, and only then anything slow: overlays and buffers take
        // much longer the more there is.
        let mut parts = vec![(inputs.frame.tile, whole)];
        for z in inputs.frame.tile.z + 1..=16 {
            let next: Vec<(TileId, &Vec<Shape>)> = parts.iter().flat_map(|(tile, shapes)| tile.descendants(z).map(move |t| (t, shapes))).collect();
            parts = next.into_par_iter().map(|(t, shapes)| {
                let [lo, hi] = inputs.frame.bounds(t);
                let window = Polygon::rectangle([lo - AROUND, hi + AROUND]).into();
                (t, shapes.iter().map(|s| s.and(&window)).collect())
            }).collect();
        }
        let covers = parts.into_par_iter().map(|(t, shapes)| {
            let area: Shape = Polygon::rectangle(inputs.frame.bounds(t)).into();
            let [open, taken, paved, asphalt, beds, land @ ..] = &shapes[..] else { unreachable!() };
            // Joined, or a kerb would stand along every hairline between them.
            let walks = raised_walks(paved.or(&gaps(&paved.or(asphalt), taken)).close(0.06).minus(asphalt).minus(open));
            let kerbs = walks.and(&asphalt.buffer(KERB));
            let within = |area: &Shape, cut| -> Layers {
                // A skew end can leave a few centimetres of the median
                // across a lane. Trim the kerb on its own grade, including
                // at the rim of a different street passing underneath.
                let walks = walks.and(area);
                // The two overlays round independently. Clear the rim as
                // well, or a paper-thin remnant still gets a full riser.
                let joint = approach_overlap(&walks, &roads.decks, ground, cut, 0.05).buffer(0.003);
                vec![
                    // The hoods themselves: nothing, so that the tunnel shows.
                    (Material::Unspecified, 0., open.and(area)),
                    (Material::Asphalt, 0., asphalt.minus(open).and(area)),
                    (Material::Kerb, RAISED, kerbs.and(area).minus(&joint)),
                    (Material::Grass, RAISED, beds.and(area).minus(&joint)),
                    (Material::Paving, RAISED, walks.minus(&joint)),
                ]
            };
            let mut rest = area.clone();
            let mut cuts = vec![];
            for (i, cut) in ground.cuts.iter().enumerate() {
                let part = cut.shape.and(&area);
                if part.is_empty() { continue; }
                rest = rest.minus(&part);
                // The first layer reserves an exposed tunnel for its deck.
                // Subtract the entire cut from the original terrain or the
                // strip under that roof reappears as land inside the bore.
                cuts.push((i, [within(&part, Some(cut)), vec![(Material::Paving, 0., part)]].concat()));
            }
            let mut layers = within(&rest, None);
            layers.extend(environment.land.iter().rev().zip(land).map(|(l, s)| {
                let s = if l.0 == Material::Ballast { &s.close(TRACKS) } else { s };
                (l.0, 0., s.minus(open).and(&rest))
            }));
            (t, Cover { ground: layers, cuts })
        }).collect();
        let barriers = solid::Barriers::new(inputs, &environment.barriers, ground, &roads.decks, &hoods);
        let mut gantries = map_environment::toll_gantries(inputs, roads, ground);
        gantries.retain(|span| span.clear(environment));
        solid::Gallery::roofs(&mut galleries, &roads.decks, &mut hoods);
        let banks = Banks { shore: shore::Banks::surveyed(inputs, roads, &environment.water), bridges: abutments };
        let landings = solid::Landing::collect(&around, &surface, |b| !landmarks.replaces(b));
        Self { inputs, roads, ground, markings, environment, covers, hoods, galleries, shelters, gantries, planted, landmarks, pools, pitches, grounds, banks, barriers, trams: trams(inputs), around, landings }
    }

    fn local(&self, tile: TileId, surface: &Surface) -> Local {
        let bounds = self.inputs.frame.bounds(tile);
        let base = surface.at((bounds[0] + bounds[1]) / 2.).round();
        Local { tile, bounds, rim: bounds, base, grain: [1.; 2] }
    }

    /// The finest level: everything.
    pub fn detail(&self, tile: TileId) -> RenderTile {
        let surface = Surface { ground: self.ground, stride: 1 };
        let local = self.local(tile, &surface);
        let mut meshes = Meshes::new();
        self.cover(&mut meshes, &local, &surface, &self.covers[&tile], true);
        let cover = &self.covers[&tile];
        let walks = Rows::new(&Shape(cover.cuts.iter().map(|c| &c.1).chain([&cover.ground]).flat_map(|l| l[WALKS].2.0.iter().cloned()).collect()));
        solid::retain(&mut meshes, &local, &surface, self.roads, &self.banks.bridges.beds, &self.landings, |p| if walks.contains(p) { RAISED } else { 0. });
        self.banks.bridges.draw(&mut meshes, &local, &surface, self.roads);
        let area = local.shape();
        let pavement: Vec<_> = self.roads.decks.iter().zip(&self.hoods).zip(&self.galleries).map(|((deck, open), gallery)| {
            solid::deck(&mut meshes, &local, &surface, deck, (open, gallery), self.roads, (&cover.ground[1].2, &self.barriers.approaches))
        }).collect();
        self.shelters.draw(&mut meshes, &local);
        solid::dividers::approaches(&mut meshes, &local, &surface, self.inputs, self.roads, self.environment);
        for paint in &self.markings.paint {
            if !map_core::geom::overlaps(paint.polygon.bounds(), local.bounds) { continue; }
            let part = area.and(&paint.polygon.clone().into());
            let deck = paint.deck.and_then(|d| self.roads.decks.get(d));
            let out = mesh(&mut meshes, paint.material);
            // Neighbouring pigments must not share vertices at a seam.
            if paint.rgb != 0 { out.edge(); }
            if let Some(i) = paint.deck.filter(|_| deck.is_some_and(|d| d.structure == Structure::Bridge)) {
                pavement[i].paint(out, &local, &part, PAINT, paint.rgb);
            } else {
                self.lay(out, &local, &surface, deck, &part, paint.rgb);
            }
            if paint.rgb != 0 { out.edge(); }
        }
        for tram in &self.trams {
            let out = mesh(&mut meshes, Material::Rail);
            for part in area.clip(&tram.line, true) {
                let deck = tram.bridge.then(|| self.roads.decks.iter().find(|d| d.structure == Structure::Bridge && d.outline.contains(part[part.len() / 2]))).flatten();
                // A bridge of its own isn't modelled.
                if tram.bridge && deck.is_none() { continue; }
                for side in [-0.5, 0.5] {
                    let rail = stroke(&offset(&part, tram.gauge * side), 0.07, Cap::Butt).and(&area);
                    self.lay(out, &local, &surface, deck, &rail, 0);
                }
            }
        }
        self.pools.draw(&mut meshes, &local, self.environment);
        self.landmarks.draw(&mut meshes, &local, &surface, &self.environment.buildings);
        for b in &self.environment.buildings {
            if local.owns(b.polygon.centroid()) && !self.landmarks.replaces(b) { solid::building(&mut meshes, &local, &surface, &self.around, b, 0); }
        }
        let roofs: Vec<_> = self.roads.decks.iter().zip(&self.hoods).filter(|r| !r.1.is_empty()).collect();
        let mut shrubs = vec![];
        for b in &self.barriers.plain { solid::barrier(&mut meshes, &local, &surface, b, &roofs, &mut shrubs); }
        self.barriers.screens(&mut meshes, &local, &surface);
        for p in &self.environment.platforms {
            if map_core::geom::overlaps(p.polygon.bounds(), local.bounds) { solid::platform(&mut meshes, &local, p); }
        }
        for w in &self.environment.wires {
            if !map_core::geom::overlaps(map_core::geom::bounds(&w.line), local.bounds) { continue; }
            solid::wire(&mut meshes, &local, w, |p| match w.base {
                map_core::WireBase::Ground => self.ground.floor(p),
                map_core::WireBase::Road(index) => self.roads.decks[index].height(p),
                map_core::WireBase::Span(height) => height,
            });
        }
        self.skirt(&mut meshes, &local, &surface, 1.5);
        let props = self.environment.props.iter().filter(|p| local.owns(p.at));
        self.finish(&local, meshes, props, &surface, shrubs)
    }

    /// Paint and the like, just above a deck or whatever the ground is there.
    fn lay(&self, out: &mut Builder, local: &Local, surface: &Surface, deck: Option<&map_core::Deck>, shape: &Shape, rgb: u32) {
        let mut drape = |part: &Shape, height: &dyn Fn(P) -> f64| cells(part, local.bounds, surface.step(), &mut |piece| out.tinted_fan(true, piece, |p| local.at(p, height(p) + PAINT), rgb));
        if let Some(deck) = deck { return drape(shape, &|p| deck.height(p)); }
        let mut rest = shape.clone();
        for (i, layers) in self.covers.get(&local.tile).map_or(&[][..], |c| &c.cuts) {
            let cut = &self.ground.cuts[*i];
            let bounds = shape.bounds();
            if !map_core::geom::overlaps(cut.bounds, bounds) { continue; }
            // Mostly all of it or nothing.
            if cut.rows.edges(bounds).next().is_none() {
                if !cut.rows.contains((bounds[0] + bounds[1]) / 2.) { continue; }
                return drape(shape, &|p| cut.at(self.ground, p));
            }
            let part = &layers[layers.len() - 1].2;
            drape(&rest.and(part), &|p| cut.at(self.ground, p));
            rest = rest.minus(part);
        }
        drape(&rest, &|p| surface.at(p));
    }

    fn overview_surface(&self) -> Surface<'_> {
        Surface { ground: self.ground, stride: 4 }
    }

    /// A unit seen from some hundred metres and farther.
    pub fn overview(&self) -> RenderTile {
        let surface = self.overview_surface();
        // 0.2 m and 5 cm.
        let local = Local { grain: [8., 50.], ..self.local(self.inputs.frame.tile, &surface) };
        let mut meshes = Meshes::new();
        for (&tile, cover) in &self.covers {
            let local = Local { rim: self.inputs.frame.bounds(tile), ..local };
            self.cover(&mut meshes, &local, &surface, &self.afar(cover, &local), false);
            self.shelters.draw(&mut meshes, &local);
            self.barriers.screens(&mut meshes, &local, &surface);
            for p in self.environment.platforms.iter().filter(|p| p.polygon.area() > SPECK && map_core::geom::overlaps(p.polygon.bounds(), local.rim)) {
                solid::platform(&mut meshes, &local, &map_core::Platform { piles: None, ..p.clone() });
            }
        }
        for deck in self.roads.decks.iter().filter(|d| d.structure == Structure::Bridge) {
            let out = mesh(&mut meshes, Material::Asphalt);
            cells(&deck.outline.and(&local.shape()), local.bounds, surface.step(), &mut |piece| out.fan(true, piece, |p| local.at(p, deck.height(p))));
        }
        self.pools.draw(&mut meshes, &local, self.environment);
        self.landmarks.draw(&mut meshes, &local, &surface, &self.environment.buildings);
        let mut buildings: Vec<_> = self.environment.buildings.iter().filter(|b| b.polygon.area() > 25. && local.owns(b.polygon.centroid()) && !self.landmarks.replaces(b))
            .map(|b| (local.part(b.polygon.centroid()), b)).collect();
        buildings.sort_by_key(|b| b.0);
        for (part, b) in buildings {
            let polygon = simplified(&b.polygon.clone().into(), AFAR).0.swap_remove(0);
            solid::building(&mut meshes, &local, &surface, &self.around, &map_core::Building { polygon, ..b.clone() }, part);
        }
        self.skirt(&mut meshes, &local, &surface, 8.);
        // Trees keep their silhouettes. Street lights still show across
        // a lake at night, even after the poles disappear. Long strips
        // under tunnel ceilings are local to the detailed tiles.
        let skyline = self.environment.props.iter().filter(|p| {
            let keep = match p.model {
                Model::TreeBroadleaf | Model::TreeConifer | Model::TreePalm | Model::Lamp | Model::Lantern | Model::LampWall => true,
                Model::LampSuspended => p.width <= 1.,
                _ => false,
            };
            keep && local.owns(p.at)
        });
        self.finish(&local, meshes, skyline, &surface, vec![])
    }

    /// The layers as they show from some hundred metres: kerbs with the paving,
    /// smooth outlines, no rails, and the ground goes on under houses.
    fn afar(&self, cover: &Cover, local: &Local) -> Cover {
        let all = |which: std::ops::Range<usize>| Shape::union(cover.cuts.iter().map(|c| &c.1).chain([&cover.ground])
            .flat_map(|l| &l[which.clone()]).flat_map(|l| l.2.0.iter().cloned()));
        // A cutting is open only where its road shows, and whatever else a cut
        // holds is paved.
        let walks = Shape::union(all(WALKS..WALKS + 1).0.into_iter().chain(cover.cuts.iter().flat_map(|c| c.1[WALKS + 1].2.0.iter().cloned())));
        let mut layers: Layers = [(Material::Asphalt, 0., all(0..2)), (Material::Grass, 0., all(3..WALKS)), (Material::Paving, 0., walks)].into_iter()
            .chain(cover.ground[WALKS + 1..].iter().filter(|l| l.0 != Material::Rail).cloned()).collect();
        let rows: Vec<Rows> = layers.iter().map(|l| Rows::new(&l.2)).collect();
        for b in self.environment.buildings.iter().filter(|b| b.min_height < 0.5 && map_core::geom::overlaps(b.polygon.bounds(), local.rim)) {
            let ring = &b.polygon.rings[0];
            // What most of its walls face, 0 for plain land.
            let mut beside = vec![0.; layers.len() + 1];
            for (i, a) in ring.iter().enumerate() {
                let d = ring[(i + 1) % ring.len()] - a;
                let p = a + d / 2. - d.normalize_or_zero().perp() * 0.6;
                beside[rows.iter().position(|r| r.contains(p)).map_or(0, |k| k + 1)] += d.length();
            }
            let most = (0..beside.len()).max_by(|&a, &b| beside[a].total_cmp(&beside[b])).unwrap_or(0);
            if most > 0 { layers[most - 1].2.0.push(b.polygon.clone()); }
        }
        let area = local.shape();
        for l in &mut layers {
            let whole = Shape::union(std::mem::take(&mut l.2.0)).close(GAP).and(&area);
            let large = |ring: &[P]| map_core::geom::ring_area(ring).abs() > SPECK;
            l.2 = Shape::union(simplified(&whole, AFAR).0.into_iter().filter(|p| large(&p.rings[0]))
                .map(|p| Polygon { rings: p.rings.into_iter().filter(|r| large(r)).collect() }));
        }
        let nothing = |m| (m, 0., Shape::default());
        layers.insert(0, nothing(Material::Unspecified));
        layers.insert(2, nothing(Material::Kerb));
        Cover { ground: layers, cuts: vec![] }
    }

    // The coarse grid can miss a mountainside road completely, carrying
    // the road itself over its roof. Keep the fitted height at the shared
    // vertices of the road and bank, including tile edges.
    fn surface_height(&self, surface: &Surface, p: P) -> f64 {
        if surface.stride > 1 && self.shelters.on_grade(p) { self.ground.floor(p) } else { surface.at(p) }
    }

    fn cover(&self, meshes: &mut Meshes, local: &Local, surface: &Surface, cover: &Cover, close: bool) {
        // A measured change in pavement colour still belongs to the
        // road mesh. Split on the same terrain planes as all other
        // asphalt, including where the approach is in a cut.
        let pavement = |meshes: &mut Meshes, rest: &mut Shape, (kind, rise, shape): &(Material, f64, Shape), height: &dyn Fn(P) -> f64| {
            let slabs = &self.roads.toll_slabs;
            if *kind == Material::Paving {
                self.grounds.pave(meshes, local, surface.step(), rest, shape, |p| height(p) + rise);
            } else if *kind == Material::Asphalt && !slabs.is_empty() && map_core::geom::overlaps(local.rim, slabs.bounds()) {
                let light = rest.and(shape).and(slabs);
                if !light.is_empty() {
                    let out = mesh(meshes, Material::Asphalt);
                    out.edge();
                    cells(&light, local.rim, surface.step(), &mut |piece| {
                        out.tinted_fan(true, piece, |p| local.at(p, height(p) + rise), 0x898885);
                    });
                    out.edge();
                    *rest = rest.minus(&light);
                }
            }
            spread(meshes, local, surface, rest, *kind, *rise, shape, height, None);
        };
        for (i, layers) in &cover.cuts {
            let cut = &self.ground.cuts[*i];
            let height = |p: P| cut.at(self.ground, p);
            let mut rest = layers[layers.len() - 1].2.clone();
            for layer in layers { pavement(meshes, &mut rest, layer, &height); }
            self.kerb(meshes, local, surface, &layers[WALKS].2, |p| cut.rows.contains(p), &height);
        }
        let layers = &cover.ground;
        let mut rest = cover.cuts.iter().fold(local.shape(), |rest, c| rest.minus(&c.1[c.1.len() - 1].2));
        if close && !layers[1].2.is_empty() {
            let overlap = approach_overlap(&layers[1].2, &self.roads.decks, self.ground, None, 0.);
            if !overlap.is_empty() { rest = rest.minus(&overlap); }
        }
        let base = |p| self.surface_height(surface, p);
        // Asphalt shares the terrain triangles with its paint.
        for layer in &layers[..2] { pavement(meshes, &mut rest, layer, &base); }
        // A coarse river bank can poke through the deck at either end.
        // Keep the land and its edge together, below the running surface.
        let bridges: Vec<_> = self.roads.decks.iter().zip(&self.banks.bridges.beds).filter(|(d, _)| d.structure == Structure::Bridge)
            .map(|(d, bed)| {
                let shape = if close && bed.split { &bed.clearance } else { &d.outline };
                (shape.bounds(), shape, d)
            }).filter(|(b, _, _)| map_core::geom::overlaps(*b, local.rim)).collect();
        let height = |p: P| {
            let mut h = base(p);
            for &(bounds, shape, deck) in &bridges {
                if map_core::geom::overlaps(bounds, [p, p]) && shape.contains(p) {
                    h = h.min(solid::bank_limit(deck, p));
                }
            }
            h
        };
        for layer in &layers[2..=WALKS] { pavement(meshes, &mut rest, layer, &height); }
        let mut lay = |meshes: &mut Meshes, material, raise, shape: &Shape| spread(meshes, local, surface, &mut rest, material, raise, shape, &height, Some(&self.banks));
        // Water lies under roads but over any land.
        let mut wet = vec![];
        for (index, (shape, level)) in self.environment.water.iter().enumerate() {
            let part = lay(meshes, Material::Unspecified, 0., shape);
            if part.is_empty() { continue; }
            let out = mesh(meshes, Material::Water);
            let pool = self.pools.water(index, out, local, &part, *level);
            if !pool { self.banks.shore.draw(out, local, &part, *level); }
            wet.push((part, *level, pool));
        }
        self.pools.decks(meshes, local, surface, &mut rest);
        self.landmarks.walks(meshes, local, surface, &mut rest);
        self.pitches.draw(meshes, local, surface, &mut rest);
        // Only natural ground remains. Leave water, cuts and paving alone.
        if close {
            for ((deck, gallery), bridge) in self.roads.decks.iter().zip(&self.galleries).zip(&self.banks.bridges.beds) {
                let mut bed = portal_bed(deck, self.roads, self.ground, local.rim);
                if bridge.split && map_core::geom::overlaps(deck.outline.bounds(), local.rim) {
                    bed = bed.or(&deck.outline);
                }
                if !gallery.covered.is_empty() && map_core::geom::overlaps(gallery.covered.bounds(), local.rim) {
                    bed = bed.or(&gallery.covered.buffer(0.1).and(&deck.outline.buffer(-0.01)));
                }
                if !bed.is_empty() {
                    let height = |p| height(p).min(solid::bank_limit(deck, p));
                    for (m, raise, shape) in &layers[WALKS + 1..] {
                        spread(meshes, local, surface, &mut rest, *m, *raise, &shape.and(&bed), &height, Some(&self.banks));
                    }
                    spread(meshes, local, surface, &mut rest, Material::Land, 0., &bed, &height, Some(&self.banks));
                }
                if gallery.bank.is_empty() { continue; }
                // Subtract the whole footprint. Cutting again along
                // the clipped edge would lose its overlap with the hood.
                let part = rest.and(&gallery.bank);
                if part.is_empty() { continue; }
                rest = rest.minus(&gallery.bank);
                solid::Gallery::slope(meshes, local, surface, deck, &part);
            }
        }
        for (material, raise, shape) in &layers[WALKS + 1..] {
            spread(meshes, local, surface, &mut rest, *material, *raise, shape, &height, Some(&self.banks));
        }
        spread(meshes, local, surface, &mut rest, Material::Land, 0., &local.shape(), &height, Some(&self.banks));
        solid::shore(meshes, local, surface, &wet, &self.environment.water, &|p| self.banks.shore.profile(p, height(p)).0);
        let cuts: Vec<_> = cover.cuts.iter().map(|c| &self.ground.cuts[c.0].rows).collect();
        if close { self.kerb(meshes, local, surface, &layers[WALKS].2, |p| !cuts.iter().any(|c| c.contains(p)), &height); }
    }

    /// Around all that is raised, but not along a cut, where walls stand:
    /// `near` says whether a place just beyond is still on the same surface.
    fn kerb(&self, meshes: &mut Meshes, local: &Local, surface: &Surface, walks: &Shape, near: impl Fn(P) -> bool, height: &dyn Fn(P) -> f64) {
        let sides = |a: P, b: P| near((a + b) / 2. - (b - a).normalize_or_zero().perp() * 0.03);
        solid::curtain(mesh(meshes, Material::Kerb), local, surface, walks, sides, |p| {
            let h = height(p);
            [h - 0.02, h + RAISED]
        });
    }

    /// Hides what shows between tiles of different levels.
    fn skirt(&self, meshes: &mut Meshes, local: &Local, surface: &Surface, depth: f64) {
        let [lo, hi] = local.bounds;
        let corners = [lo, P::new(hi.x, lo.y), hi, P::new(lo.x, hi.y)];
        let out = mesh(meshes, Material::Land);
        // Just under whatever is drawn there, on either side: a river's steps
        // end on the edge itself, where rounding would choose one.
        let level = |p: P| {
            let beside = [P::new(-0.01, -0.01), P::new(0.01, -0.01), P::new(-0.01, 0.01), P::new(0.01, 0.01)].map(|d| p + d);
            self.environment.water.iter().filter(|w| beside.iter().any(|&q| w.0.contains(q))).map(|w| w.1).fold(f64::INFINITY, f64::min)
        };
        for i in 0..4 {
            out.edge();
            let (a, b) = (corners[i], corners[(i + 1) % 4]);
            let mut edge = crate::drape::stations(surface, a, b);
            self.shelters.split_skirt(surface, [a, b], &mut edge);
            for w in edge.windows(2) {
                let levels = [w[0], w[1], (w[0] + w[1]) / 2.].map(level);
                // Water is as high at every level. From above, rounding would
                // bring a skirt seen edge-on through it: a bright line.
                if levels.iter().all(|l| l.is_finite()) { continue; }
                // Nor may it stand across a road below the ground.
                let below = |p: P| {
                    let on = |shape: &Shape| [0., 0.5, 1.].iter().any(|&t| shape.contains(w[0].lerp(w[1], t)));
                    let cuts = self.ground.cuts.iter().filter(|c| map_core::geom::overlaps(c.bounds, [p - 9., p + 9.]) && [0., 0.5, 1.].iter().any(|&t| c.rows.contains(w[0].lerp(w[1], t)))).map(|c| c.at(self.ground, p));
                    let decks = self.roads.decks.iter().zip(&self.hoods).zip(&self.galleries)
                        .filter(|((_, hood), gallery)| on(hood) || surface.stride == 1 && on(&gallery.bank)).map(|((d, _), _)| d.height(p));
                    cuts.chain(decks).fold(self.surface_height(surface, p), f64::min)
                };
                let mut high = [0, 1].map(|k| below(w[k]).min(levels[k]) - 0.05);
                let mut low = high.map(|h| h - depth);
                if surface.stride == 1 {
                    for (d, gallery) in self.roads.decks.iter().zip(&self.galleries) {
                        gallery.skirt(d, surface, [w[0], w[1]], &mut low, &mut high);
                    }
                }
                solid::wall(out, local, [w[0], w[1]], low, high, 0);
            }
        }
        // Under the hairline between two tiles lies more water.
        let rim = Shape::from(Polygon::rectangle([lo - SEAM, hi + SEAM])).minus(&Polygon::rectangle([lo + SEAM, hi - SEAM]).into());
        let out = mesh(meshes, Material::Water);
        for (index, (shape, level)) in self.environment.water.iter().enumerate() {
            for piece in &shape.and(&rim).0 {
                let (points, faces) = piece.triangulate();
                for f in faces { out.tinted_fan(true, &f.map(|i| points[i as usize]), |p| local.at(p, level - 0.01), self.pools.tint(index)); }
            }
        }
    }

    fn finish<'p>(&self, local: &Local, mut meshes: Meshes, props: impl Iterator<Item = &'p Prop>, surface: &Surface, shrubs: Vec<Copy>) -> RenderTile {
        let mut copies: BTreeMap<i32, Vec<Copy>> = BTreeMap::new();
        if !shrubs.is_empty() { copies.insert(Model::Shrub as i32, shrubs); }
        self.grounds.furnish(&mut meshes, local, &mut copies);
        solid::gantries::draw(&mut meshes, local, &self.overview_surface(), &self.gantries);
        let cover = self.covers.get(&local.tile);
        let banks: Vec<_> = self.roads.decks.iter().zip(&self.galleries)
            .filter(|(_, g)| cover.is_some() && map_core::geom::overlaps(g.bank.bounds(), local.rim)).collect();
        for p in props {
            let cut = cover.and_then(|c| c.cuts.iter().find(|c| self.ground.cuts[c.0].contains(p.at)));
            let walks = cut.map(|c| &c.1).or(cover.map(|c| &c.ground)).map(|l| &l[WALKS].2);
            let raise = if walks.is_some_and(|w| w.contains(p.at)) { RAISED } else { 0. } + cut.map_or(0., |c| self.ground.cuts[c.0].at(self.ground, p.at) - surface.at(p.at));
            let foot = p.foot.unwrap_or_else(|| {
                let ground = self.surface_height(surface, p.at) + raise;
                if raise != 0. || cut.is_some() { return ground; }
                banks.iter().filter(|(_, g)| g.bank.contains(p.at)).fold(ground, |z, (d, _)| z.min(d.height(p.at) + RAISED))
            });
            let Some(height) = self.shelters.lamp(p, foot) else { continue; };
            if self.grounds.draw(&mut meshes, local, p, foot) { continue; }
            copies.entry(p.model as i32).or_default().push(Copy {
                at: local.at(p.at, foot), yaw: (p.yaw * 1000.).round() as i32,
                height: (height * 1000.).round() as i32, width: (p.width * 1000.).round() as i32, crown: (p.crown * 1000.).round() as i32,
            });
        }
        let mut lamps = self.landmarks.lamps(local, surface, &self.environment.buildings);
        self.pools.lamps(local, self.environment, &mut lamps);
        if !lamps.is_empty() { copies.entry(Model::LampSuspended as i32).or_default().extend(lamps); }
        pack(local, meshes, copies)
    }

    #[cfg(test)]
    pub fn frame_of(&self, tile: TileId) -> Local {
        self.local(tile, &Surface { ground: self.ground, stride: 1 })
    }

    /// What is wrong above the roads of a finished tile of the finest level.
    pub fn headroom(&self, tile: TileId, made: &RenderTile) -> Vec<map_core::Note> {
        let local = self.local(tile, &Surface { ground: self.ground, stride: 1 });
        let mut notes = crate::headroom::check(self.roads, self.ground, &local, made);
        notes.extend(crate::headroom::pavement(self.roads, self.ground, &local, made));
        notes
    }

    /// What the car reads.
    pub fn semantic(&self) -> proto::SemanticTile {
        let frame = &self.inputs.frame;
        let area: Shape = Polygon::rectangle(frame.bounds(frame.tile)).into();
        let unit = |p: P| frame.fraction(p).map(|v| (v * SEMANTIC_EXTENT).round() as i32);
        let inside = |p: P| frame.fraction(p).iter().all(|v| (0. ..1.).contains(v));
        let polygons = |shape: &Shape| -> Vec<proto::Polygon> {
            shape.0.iter().map(|p| proto::Polygon { rings: p.rings.iter().map(|r| Line::new(r.iter().map(|&p| unit(p)))).collect() }).collect()
        };
        let mut out = proto::SemanticTile { x: frame.tile.x, y: frame.tile.y, ..Default::default() };
        for r in &self.roads.roads {
            for line in area.clip(&r.line, true) {
                out.roads.push(proto::Road {
                    id: r.id.0, line: Some(Line::new(line.iter().map(|&p| unit(p)))), class: r.class.clone(), name: r.name.clone(),
                    width_cm: (r.width * 100.).round() as u32, lanes: r.lanes, lanes_forward: r.forward, oneway: r.oneway, roundabout: r.roundabout,
                    layer: r.layer, structure: r.structure as i32, speed: r.speed, unpaved: r.unpaved, width_evidence: r.width_evidence as i32,
                    from: r.from, to: r.to,
                });
            }
        }
        // Broad land first, as the decoder paints later areas over earlier.
        let piers = Shape::union(self.environment.platforms.iter().filter(|p| p.piles.is_some()).map(|p| p.polygon.clone()));
        let land = self.environment.land.iter().map(|(m, s)| (*m, s)).chain(self.environment.water.iter().map(|w| (Material::Water, &w.0)))
            .chain([(Material::Paving, &piers)]);
        let paved = [(Material::Paving, &self.roads.sidewalk), (Material::Kerb, &self.roads.island), (Material::Grass, &self.planted), (Material::Asphalt, &self.roads.asphalt)];
        for (material, shape) in land.chain(paved) {
            out.areas.extend(polygons(&simplified(&shape.and(&area), 0.05)).into_iter().map(|p| proto::Area { material: material as i32, polygon: Some(p) }));
        }
        for p in &self.markings.paint {
            for polygon in polygons(&area.and(&p.polygon.clone().into())) {
                out.paint.push(proto::Paint {
                    material: p.material as i32, kind: p.kind as i32, polygon: Some(polygon), evidence: p.evidence as i32,
                    confidence: percent(p.confidence), rgb: p.rgb,
                });
            }
        }
        for (site, c) in self.roads.sites.iter().zip(&self.markings.crossings) {
            if !inside(c.at) { continue; }
            let [x, y] = unit(c.at);
            out.crossings.push(proto::Crossing {
                id: site.id.0, x, y, zebra: c.zebra, yellow: c.yellow, signals: site.signals, island: site.island, stripes: c.stripes,
                evidence: c.evidence as i32, confidence: percent(c.confidence),
            });
        }
        for b in &self.environment.buildings {
            for polygon in polygons(&area.and(&b.polygon.clone().into())) {
                out.buildings.push(proto::Building {
                    id: b.id.0, polygon: Some(polygon), height_cm: (b.height * 100.).round() as u32, min_height_cm: (b.min_height * 100.).round() as u32,
                    levels: b.levels, roof: b.roof as i32, roof_height_cm: (b.roof_height * 100.).round() as u32, wall_rgb: b.wall_rgb,
                    roof_rgb: b.roof_rgb, r#use: b.usage.clone(), height_evidence: b.height_evidence as i32, levels_evidence: b.levels_evidence as i32,
                    ground_use: b.ground_use.clone(), built_from: b.built[0], built_to: b.built[1],
                });
            }
        }
        for t in &self.trams {
            out.tracks.extend(area.clip(&t.line, true).into_iter().map(|line| proto::Track {
                line: Some(Line::new(line.iter().map(|&p| unit(p)))), gauge_mm: (t.gauge * 1000.).round() as u32, bridge: t.bridge,
            }));
        }
        for w in &self.environment.wires {
            out.wires.extend(area.clip(&w.line, true).into_iter().map(|line| proto::Wire {
                height_cm: line.iter().map(|&p| (map_core::geom::value(&w.line, &w.heights, p) * 100.).round() as u32).collect(),
                line: Some(Line::new(line.iter().map(|&p| unit(p)))), contact: w.kind == map_core::WireKind::Contact, evidence: w.evidence as i32,
            }));
        }
        // What lies flush with the ground is nothing to a car.
        let flush = |m: Model| matches!(m, Model::Drain | Model::Manhole | Model::TreeGrate | Model::TreePit);
        for p in self.environment.props.iter().filter(|p| inside(p.at) && !flush(p.model)) {
            let [x, y] = unit(p.at);
            out.props.push(proto::Prop {
                model: p.model as i32, x, y, yaw: (p.yaw * 1000.).round() as i32, height_mm: (p.height * 1000.).round() as u32,
                width_mm: (p.width * 1000.).round() as u32, evidence: p.evidence as i32,
            });
        }
        out
    }

    /// Where it came from. `dataset` maps the inputs' sources to the
    /// snapshot's.
    pub fn debug(&self, dataset: &[u32], flaws: &[map_core::Note]) -> proto::DebugTile {
        let frame = &self.inputs.frame;
        let unit = |p: P| frame.fraction(p).map(|v| (v * SEMANTIC_EXTENT).round() as i32);
        let inside = |p: P| frame.fraction(p).iter().all(|v| (0. ..1.).contains(v));
        let features: BTreeMap<_, _> = self.inputs.features.iter().map(|f| (f.id, f)).collect();
        let mut out = proto::DebugTile { x: frame.tile.x, y: frame.tile.y, ..Default::default() };
        let mut add = |id: map_core::Id, line: &[P], evidence: Evidence, confidence: f64| {
            if !line.iter().any(|&p| inside(p)) { return; }
            let origin = features.get(&id);
            out.features.push(proto::Feature {
                id: id.0, source: id.describe(), dataset: origin.and_then(|f| dataset.get(f.source as usize)).copied().unwrap_or_default(),
                evidence: evidence as i32, confidence: percent(confidence), tags: origin.map(|f| f.tags.clone()).unwrap_or_default(),
                line: Some(Line::new(line.iter().map(|&p| unit(p)))),
            });
        };
        for r in &self.roads.roads { add(r.id, &r.line, r.width_evidence, 0.); }
        for f in self.inputs.features.iter().filter(|f| f.is("barrier", "toll_booth")) {
            if let map_core::Geometry::Point(p) = f.geometry { add(f.id, &[p], f.evidence, 0.); }
        }
        for (site, c) in self.roads.sites.iter().zip(&self.markings.crossings) { add(site.id, &[c.at], c.evidence, c.confidence); }
        for b in &self.environment.buildings { add(b.id, &b.polygon.rings[0], b.height_evidence, 0.); }
        let notes = self.roads.notes.iter().chain(&self.markings.notes).chain(&self.environment.notes).chain(flaws);
        out.notes = notes.filter(|n| inside(n.at)).map(|n| {
            let [x, y] = unit(n.at);
            proto::Note { x, y, stage: n.stage.into(), text: n.text.clone() }
        }).collect();
        out
    }

    /// Detected zebras out of all, for the build's report.
    pub fn zebras(&self) -> [usize; 2] {
        let zebras = self.markings.crossings.iter().filter(|c| c.zebra);
        [zebras.clone().filter(|c| c.evidence == Evidence::Detected).count(), zebras.count()]
    }

    pub fn marks(&self, kind: Marking) -> usize {
        self.markings.paint.iter().filter(|p| p.kind == kind).count()
    }
}

/// Covers what is left of an area with a material, as far as a shape goes.
/// Returns that part.
#[expect(clippy::too_many_arguments)]
fn spread(meshes: &mut Meshes, local: &Local, surface: &Surface, rest: &mut Shape, material: Material, raise: f64, shape: &Shape, height: &dyn Fn(P) -> f64, banks: Option<&Banks>) -> Shape {
    // Millimetre slivers between simplified layers aren't worth a face.
    let part = rest.and(shape);
    if part.is_empty() { return part; }
    *rest = rest.minus(&part);
    if material == Material::Unspecified { return part; }
    let bank = steep(material);
    cells(&part, local.rim, surface.step(), &mut |piece| {
        // On a graded bridge approach neighbouring triangles of one
        // embankment can lie either side of STEEP. Let the actual cut
        // and abutment form the concrete face and keep the soil intact.
        let grade = if bank == material { 0. } else { slope(piece, height) };
        let material = match (material, banks) {
            (Material::Land | Material::Grass, Some(b)) if grade > STEEP && piece.iter().any(|&p| b.bridges.soil.contains(p)) => material,
            // On a grade too steep for a walk, grey pixels can be the
            // roadway overhead. Keep mapped walks and raised paving.
            (Material::Paving, Some(b)) if raise == 0. && grade > 0.35 && b.bridges.aerial.contains(piece.iter().sum::<P>() / piece.len() as f64) => Material::Land,
            _ if grade > STEEP => bank,
            _ => material,
        };
        let out = mesh(meshes, material);
        if let Some(banks) = banks.filter(|_| material == Material::Sand) {
            out.mapped_fan(true, piece, |p| {
                let (h, damp) = banks.shore.profile(p, height(p));
                Vertex { at: local.at(p, h + raise), uv: [damp, 0] }
            }, 0);
        } else {
            out.fan(true, piece, |p| local.at(p, height(p) + raise));
        }
    });
    part
}

/// Of a flat piece, height over distance.
fn slope(piece: &[P], height: &dyn Fn(P) -> f64) -> f64 {
    let (u, v) = (piece[1] - piece[0], piece[2] - piece[0]);
    let n = u.perp_dot(v);
    if n.abs() < 1e-6 { return 0.; }
    let [a, b, c] = [piece[0], piece[1], piece[2]].map(height);
    ((v.perp() * -(b - a) + u.perp() * (c - a)) / n).length()
}

/// Terrain alone: distant mountains, and the rest of a z12 tile around units.
/// `heights` as [`map_ingest::Relief`].
pub fn relief(tile: TileId, relief: &map_ingest::Relief, cells: usize) -> RenderTile {
    let base = f64::from(relief.heights[relief.heights.len() / 2]).round();
    // Only the tile's own units matter here, so a unit square will do.
    let local = Local { tile, bounds: [P::ZERO, P::ONE], rim: [P::ZERO, P::ONE], base, grain: [1.; 2] };
    let mut out = Builder::default();
    let at = |x: usize, y: usize, down: f64| {
        let i = y * (cells + 1) + x;
        let p = P::new(x as f64 / cells as f64, 1. - y as f64 / cells as f64);
        let rgb = relief.rgb.get(i).map_or(0, |c| {
            // The photo's noise would cost more than the shape. 0 is "none".
            c.iter().fold(0, |all, &v| all << 8 | u32::from(v & 0xf8)).max(1)
        });
        (local.at(p, f64::from(relief.heights[i]) - down), rgb)
    };
    let mut face = |corners: [([i32; 3], u32); 3]| {
        corners.map(|(at, rgb)| out.vertex(map_format::mesh::Vertex { at, uv: [0; 2] }, rgb))
    };
    let mut indices = vec![];
    for y in 0..cells {
        for x in 0..cells {
            let [nw, ne, sw, se] = [at(x, y, 0.), at(x + 1, y, 0.), at(x, y + 1, 0.), at(x + 1, y + 1, 0.)];
            indices.extend(face([sw, se, nw]));
            indices.extend(face([se, ne, nw]));
        }
    }
    let drop = tile.metres() / cells as f64;
    for i in 0..cells {
        // North, south, west and east rims, each seen from outside.
        for (a, b) in [([i + 1, 0], [i, 0]), ([i, cells], [i + 1, cells]), ([0, i], [0, i + 1]), ([cells, i + 1], [cells, i])] {
            let [la, lb, ha, hb] = [at(a[0], a[1], drop), at(b[0], b[1], drop), at(a[0], a[1], 0.), at(b[0], b[1], 0.)];
            indices.extend(face([la, lb, hb]));
            indices.extend(face([la, hb, ha]));
        }
    }
    let mut triangles = out.finish();
    triangles.indices = indices;
    pack_meshes(&local, vec![triangles.encode(Material::Land)], vec![])
}

fn percent(v: f64) -> u32 {
    (v.clamp(0., 1.) * 100.).round() as u32
}

fn simplified(shape: &Shape, tolerance: f64) -> Shape {
    Shape(shape.0.iter().map(|p| Polygon {
        rings: p.rings.iter().map(|r| {
            let mut closed = r.clone();
            closed.push(r[0]);
            let mut ring = map_core::geom::simplify(&closed, tolerance);
            ring.pop();
            if ring.len() < 3 { r.clone() } else { ring }
        }).collect(),
    }).collect())
}

fn pack(local: &Local, meshes: Meshes, copies: BTreeMap<i32, Vec<Copy>>) -> RenderTile {
    let meshes = meshes.into_iter().map(|(m, b)| (m, b.finish())).filter(|(_, t)| !t.indices.is_empty())
        .map(|(m, t)| t.encode(Material::try_from(m).unwrap_or_default())).collect();
    let instances = copies.into_iter().map(|(m, c)| Instances::new(Model::try_from(m).unwrap_or_default(), &c)).collect();
    pack_meshes(local, meshes, instances)
}

fn pack_meshes(local: &Local, meshes: Vec<proto::Mesh>, instances: Vec<Instances>) -> RenderTile {
    let TileId { z, x, y } = local.tile;
    RenderTile { z: z.into(), x, y, base_cm: (local.base * 100.).round() as i32, meshes, instances }
}

/// The lowest and highest point of a tile in centimetres above sea level.
pub fn range(tile: &RenderTile) -> [i32; 2] {
    let heights = tile.meshes.iter().flat_map(|m| map_format::mesh::sums(&m.h)).chain(tile.instances.iter().flat_map(|i| {
        map_format::mesh::sums(&i.h).zip(map_format::mesh::sums(&i.height)).map(|(h, tall)| h + tall)
    }));
    let [lo, hi] = heights.fold([i32::MAX, i32::MIN], |[lo, hi], h| [lo.min(h), hi.max(h)]);
    if lo > hi { return [tile.base_cm; 2]; }
    [tile.base_cm + lo.div_euclid(10), tile.base_cm + hi.div_euclid(10) + 1]
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DVec3;

    type Faces = Vec<(Material, [DVec3; 3])>;

    /// Everything about a place, and its finest tiles with their triangles.
    fn build(inputs: &Inputs) -> (Roads, Ground, Environment, Vec<(TileId, Faces)>) {
        let (roads, mut ground) = map_roads::build(inputs);
        let markings = map_markings::build(inputs, &roads);
        let mut environment = map_environment::build(inputs, &roads, &mut ground);
        let world = World::new(inputs, &roads, &ground, &markings, &mut environment);
        let tiles = inputs.frame.tile.descendants(16).map(|id| (id, faces(&world, id))).collect();
        (roads, ground, environment, tiles)
    }

    fn faces(world: &World, id: TileId) -> Faces {
        decoded(&world.detail(id), world.inputs.frame.bounds(id))
    }

    fn decoded(tile: &RenderTile, [lo, hi]: [P; 2]) -> Faces {
        let scale = (hi.x - lo.x) / map_format::RENDER_EXTENT;
        tile.meshes.iter().flat_map(|m| {
            let t = m.decode().unwrap();
            let at = |i: u32| { let [x, y, h] = t.vertices[i as usize].at.map(f64::from); DVec3::new(lo.x + x * scale, hi.y - y * scale, h / 1000. + f64::from(tile.base_cm) / 100.) };
            t.indices.chunks(3).map(|f| (m.kind(), [at(f[0]), at(f[1]), at(f[2])])).collect::<Vec<_>>()
        }).collect()
    }

    fn hit(a: DVec3, b: DVec3, [p, q, r]: [DVec3; 3]) -> bool {
        let (d, u, v) = (b - a, q - p, r - p);
        let n = u.cross(v);
        let along = d.dot(n);
        if along.abs() < 1e-9 { return false; }
        let t = (p - a).dot(n) / along;
        let c = a + d * t - p;
        let (s, w) = (c.cross(v).dot(n) / n.length_squared(), u.cross(c).dot(n) / n.length_squared());
        (0. ..=1.).contains(&t) && s >= 0. && w >= 0. && s + w <= 1.
    }

    fn gallery_town(ways: &[(&str, [[i32; 2]; 2])]) -> Inputs {
        let mut town = map_core::fixture::town();
        town.terrain.heights.fill(400.);
        town.features = ways.iter().enumerate().map(|(i, (tags, line))| map_core::Feature {
            id: map_core::Id::new(map_core::Kind::OsmWay, i as u64 + 1), source: 0, evidence: Evidence::Mapped,
            tags: format!("highway=motorway lanes=2 oneway=yes {tags}").split_whitespace().map(|t| {
                let (k, v) = t.split_once('=').unwrap();
                (k.into(), v.into())
            }).collect(),
            geometry: Geometry::Line(line.map(|[x, y]| (((x + 500) * 1000 + y + 500) as u64, P::new(f64::from(x), f64::from(y)))).into()),
        }).collect();
        town
    }

    #[test]
    fn an_exposed_roof_in_a_cut_keeps_the_original_ground_out_of_the_bore() {
        let town = gallery_town(&[("tunnel=yes layer=-1", [[-32, 2], [32, 2]])]);
        let (mut roads, mut ground) = map_roads::build(&town);
        roads.decks[0].heights.fill(400.);
        ground.heights.fill(403.);
        let ramp = Polygon::rectangle([P::new(-21., 0.), P::new(9., 12.)]);
        let floor = (0..ground.heights.len()).map(|i| (i, 400.)).collect();
        ground.cuts = vec![map_core::Cut::new(0, ramp.into(), floor)];
        let marks = Markings::default();
        let mut env = Environment::default();
        let world = World::new(&town, &roads, &ground, &marks, &mut env);
        let point = P::new(-7.5, 3.);
        let tile = town.frame.tile.descendants(16).find(|&id| map_core::geom::overlaps(town.frame.bounds(id), [point, point])).unwrap();
        let triangles = faces(&world, tile);
        let crosses = |kind, low, high| triangles.iter().any(|(m, t)| *m == kind && hit(point.extend(low), point.extend(high), *t));
        assert!(crosses(Material::Asphalt, 399.8, 400.2));
        assert!(crosses(Material::TunnelLining, 404., 406.));
        assert!(!crosses(Material::Land, 400.2, 404.));
    }

    #[test]
    fn a_skew_bridge_enters_a_tunnel_below_the_hillside() {
        let town = gallery_town(&[
            ("bridge=yes layer=1", [[-56, 31], [11, 5]]),
            ("tunnel=yes layer=-1", [[11, 5], [70, -22]]),
        ]);
        let (mut roads, mut ground) = map_roads::build(&town);
        ground.cuts.clear();
        for road in &mut roads.roads { road.heights.fill(400.); }
        for deck in &mut roads.decks { deck.heights.fill(400.); }
        let marks = Markings::default();
        let p = P::new(11., 5.);
        let along = P::new(67., -26.).normalize();
        for over in [3.8, 6.4] {
            ground.heights.fill(400. + over);
            let mut env = Environment::default();
            let world = World::new(&town, &roads, &ground, &marks, &mut env);
            let area = [p - 7., p + 7.];
            for id in town.frame.tile.descendants(16).filter(|&id| map_core::geom::overlaps(town.frame.bounds(id), area)) {
                let triangles = faces(&world, id);
                for side in [-3., -1.6, 0., 1.6, 3.] {
                    let q = p + side * along.perp();
                    for z in [400.1, 401.5, 403.5] {
                        let from = (q - along * 5.).extend(z);
                        let to = (q + along * 2.).extend(z);
                        for (material, face) in &triangles {
                            if matches!(material, Material::Concrete | Material::Land | Material::TunnelLining) {
                                assert!(!hit(from, to, *face), "{material:?} at {side}, {z} under {over} m: {face:.2?}");
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn a_tile_skirt_stays_out_of_both_lanes_of_a_half_buried_gallery() {
        // One terrain edge spans the covered lane and the other bore.
        // First the higher bore cuts into it, then both roads have cover.
        let town = gallery_town(&[
            ("tunnel=avalanche_protector layer=-1 covered=yes avalanche_protector:right=open", [[-32, 0], [32, 0]]),
            ("tunnel=yes layer=-1", [[32, 10], [-32, 10]]),
        ]);
        let (mut roads, mut ground) = map_roads::build(&town);
        for i in 0..ground.heights.len() {
            ground.heights[i] = 405.2 + (ground.node(i).y + ground.step).clamp(-8., 0.);
        }
        let marks = Markings::default();
        for (rise, seam) in [(0.6, 399.7), (0., 404.9)] {
            for d in &mut roads.decks { d.heights.fill(if d.line[0].y < 5. { 400. } else { 400. + rise }); }
            let mut env = Environment::default();
            let world = World::new(&town, &roads, &ground, &marks, &mut env);
            assert!(world.galleries.iter().any(|g| !g.bank.is_empty()));
            for (y, z) in [(1.5, seam), (-1.5, 399.7)] {
                let across = [P::new(-1., y), P::new(1., y)];
                for id in town.frame.tile.descendants(16).filter(|&id| map_core::geom::overlaps(town.frame.bounds(id), across)) {
                    let tile = faces(&world, id);
                    let skirt = |z| tile.iter().any(|(m, t)| *m == Material::Land && hit(across[0].extend(z), across[1].extend(z), *t));
                    assert!(!skirt(400.3) && !skirt(404.1));
                    assert!(skirt(z), "missing seam at {z} in {id}");
                }
            }
        }
    }

    #[test]
    fn a_surface_gallery_has_an_open_end_and_a_solid_slab_on_either_heading() {
        let grade = |x: f64| 400. + 0.03 * x;
        for (sign, side) in [(-1., "right"), (1., "left")] {
            // A post at x=0 crosses both a section break and the tile cut.
            let tags = format!("tunnel=avalanche_protector avalanche_protector:{side}=open");
            let town = gallery_town(&[(&tags, [[-18, 80], [18, 80]])]);
            let (roads, mut ground) = map_roads::build(&town);
            for i in 0..ground.heights.len() { ground.heights[i] = grade(ground.node(i).x); }
            let mut env = Environment::default();
            let marks = Markings::default();
            let world = World::new(&town, &roads, &ground, &marks, &mut env);
            let mut triangles = vec![];
            let area = [P::new(-19., 72.), P::new(19., 88.)];
            for id in town.frame.tile.descendants(16).filter(|&id| map_core::geom::overlaps(town.frame.bounds(id), area)) {
                triangles.extend(faces(&world, id).into_iter().filter(|(m, _)| matches!(m, Material::Concrete | Material::TunnelLining)));
            }
            let at = |x, y, h| DVec3::new(x, 80. + y * sign, grade(x) + h);
            let overview = world.overview();
            let far = decoded(&overview, town.frame.bounds(town.frame.tile));
            let slab = overview.meshes.iter().find(|m| m.kind() == Material::Concrete).unwrap().decode().unwrap();
            let owners = slab.runs.iter().map(|run| run.part).collect::<std::collections::BTreeSet<_>>();
            assert_eq!(owners.len(), 2);
            assert!(!owners.contains(&0));
            for x in [-17.94, -0.15, 0.15, 17.94] {
                let cover = far.iter().filter(|(m, t)| *m == Material::Concrete && hit(at(x, 0., 5.65), at(x, 0., 5.96), *t));
                assert_eq!(cover.count(), 1, "the zoomed-out slab at {x}");
            }
            let hits = |a, b| triangles.iter().filter_map(|(m, t)| hit(a, b, *t).then_some(*m)).collect::<Vec<_>>();
            for dir in [-1., 1.] {
                for dx in [0.17, 1.52] {
                    let x = dx * dir;
                    let across = |h, y| hits(at(x, 0., h), at(x, y, h));
                    assert_eq!(across(1.51, 7.).len(), if dx < 0.3 { 2 } else { 0 });
                    assert!(across(1.51, -7.).contains(&Material::TunnelLining));
                    for h in [0.6, 5.] { assert_eq!(across(h, 7.), [Material::Concrete; 2]); }
                    for y in [-4.24, 0., 4.24] {
                        assert!(hits(at(x, y, 0.1), at(x, y, 5.18)).is_empty());
                        for (h, face, up) in [(5.2, Material::TunnelLining, false), (5.8, Material::Concrete, true)] {
                            let (a, b) = (at(x, y, h - 0.01), at(x, y, h + 0.01));
                            assert_eq!(hits(a, b), [face]);
                            let (_, [u, v, w]) = triangles.iter().find(|(_, t)| hit(a, b, *t)).unwrap();
                            assert_eq!((*v - *u).cross(*w - *u).z > 0., up);
                        }
                    }
                }
                let end = |h| hits(at(17.5 * dir, 0., h), at(18.5 * dir, 0., h));
                assert!(end(1.51).is_empty());
                assert!(end(4.3).is_empty());
                assert_eq!(end(5.5), [Material::Concrete]);
            }
        }
    }

    #[test]
    fn a_mountainside_road_stays_under_its_gallery_in_the_overview() {
        let edge = map_core::fixture::town().frame.side / 2.;
        let x = edge.round() as i32;
        let town = gallery_town(&[("avalanche_protector:right=open", [[x - 60, 65], [x + 50, 65]])]);
        let (roads, mut ground) = map_roads::build(&town);
        // A road cut into a shelf between two overview rows.
        for i in 0..ground.heights.len() {
            ground.heights[i] = if ground.node(i).y > 74. { 416. } else { 400. };
        }
        let coarse = Surface { ground: &ground, stride: 4 };
        assert!(coarse.at(P::new(edge, 65.)) > 406.);
        let mut env = Environment::default();
        let marks = Markings::default();
        let world = World::new(&town, &roads, &ground, &marks, &mut env);
        let faces = decoded(&world.overview(), town.frame.bounds(town.frame.tile));
        for y in [62.1, 65.1, 67.9] {
            for h in [400.55, 401.55, 403.5, 405.] {
                let (a, b) = (DVec3::new(edge - 0.2, y, h), DVec3::new(edge + 0.2, y, h));
                assert!(faces.iter().all(|(_, t)| !hit(a, b, *t)), "skirt across the road at {a}");
            }
            for x in [edge - 39.2, edge - 12.4, edge - 0.17] {
                let p = P::new(x, y);
                let over = |z, h| faces.iter().filter_map(|(m, t)| hit(p.extend(z), p.extend(h), *t).then_some(*m)).collect::<Vec<_>>();
                assert!(over(399.9, 400.1).contains(&Material::Asphalt), "road at {p}");
                assert!(over(400.1, 405.1).is_empty(), "lane at {p}");
                assert_eq!(over(405.7, 405.9), [Material::Concrete], "roof at {p}");
                assert!(over(405.95, 417.).is_empty(), "above the roof at {p}");
            }
        }
    }

    #[test]
    fn a_median_tip_cannot_raise_a_kerb_across_the_bridge_joint() {
        let town = gallery_town(&[
            ("", [[-90, 80], [-24, 80]]),
            ("bridge=yes layer=1", [[-24, 80], [24, 80]]),
        ]);
        let (mut roads, mut ground) = map_roads::build(&town);
        roads.decks[0].heights.fill(400.);
        ground.heights.fill(394.);
        let approach = Polygon::rectangle([P::new(-90., 74.), P::new(-23.8, 86.)]);
        let level = (0..ground.heights.len()).map(|i| (i, 400.)).collect();
        ground.cuts = vec![map_core::Cut::new(0, approach.into(), level)];
        roads.asphalt = Polygon::rectangle([P::new(-90., 76.25), P::new(-24., 83.75)]).into();
        // A few centimetres across the lane, joined to a real island.
        roads.island = Polygon::new(vec![vec![
            P::new(-38., 83.75), P::new(-24., 83.75), P::new(-24., 80.),
            P::new(-23.96, 83.75), P::new(-23.96, 85.), P::new(-38., 85.),
        ]]).into();
        // A walk passes underneath, also near the end of the deck.
        roads.sidewalk = Polygon::rectangle([P::new(-18., 60.), P::new(-16., 100.)]).into();
        let mut env = Environment::default();
        let marks = Markings::default();
        let world = World::new(&town, &roads, &ground, &marks, &mut env);
        let tile = town.frame.tile.descendants(16).find(|&id| map_core::geom::overlaps(town.frame.bounds(id), [P::new(-24., 80.); 2])).unwrap();
        let triangles = faces(&world, tile);
        let crosses = |kind, a, b| triangles.iter().any(|(m, t)| *m == kind && hit(a, b, *t));
        for y in [80.6, 81.8, 83.4] {
            assert!(!crosses(Material::Kerb, DVec3::new(-25., y, 400.08), DVec3::new(-23., y, 400.08)));
        }
        assert!(crosses(Material::Kerb, DVec3::new(-30., 83., 400.08), DVec3::new(-30., 84., 400.08)));
        assert!(crosses(Material::Paving, DVec3::new(-17., 80., 394.), DVec3::new(-17., 80., 394.2)));
    }

    #[test]
    fn a_bridge_bears_on_the_high_side_of_the_cut_across_tile_edges() {
        let (town, roads, ground) = bridge_landing();
        let mut env = Environment::default();
        let marks = Markings::default();
        let world = World::new(&town, &roads, &ground, &marks, &mut env);
        let area = [P::new(-3.3, -5.), P::new(-1., 5.)];
        let mut edges = vec![];
        for id in town.frame.tile.descendants(16).filter(|&id| map_core::geom::overlaps(town.frame.bounds(id), area)) {
            // The bearing is west of x = 0. The slab probes go as far as
            // x = 3.7 and the clearance check reaches x = 8 in the next tile.
            let mut triangles = faces(&world, id);
            triangles.extend(faces(&world, TileId { x: id.x + 1, ..id }));
            let concrete = || triangles.iter().filter(|(m, _)| *m == Material::Concrete).map(|t| t.1);
            let crosses = |a, b| concrete().any(|t| hit(a, b, t));
            let y = if town.frame.bounds(id)[0].y < 0. { -1.6 } else { 1.5 };
            for z in [398.6, 399.08] {
                // Both faces rise from the bank into the 90 cm slab.
                let along = |x| DVec3::new(x, y, z);
                assert!(crosses(along(-3.3), along(-2.2)));
                assert!(crosses(along(-2.2), along(-1.52)));
            }
            for x in [-1.1, 0., 3.7] {
                let p = P::new(x, y);
                assert!(!crosses(p.extend(394.2), p.extend(399.05)));
                assert!(crosses(p.extend(399.05), p.extend(399.15)), "missing slab at {p:?}");
            }
            assert!(!crosses(DVec3::new(-8., y, 400.08), DVec3::new(8., y, 400.08)));
            // Matching vertical edges, no extra wall along the seam.
            let mut edge = std::collections::BTreeSet::new();
            for t in concrete() {
                let bearing = |p: &DVec3| (-3.3..-1.52).contains(&p.x) && (p.z - 399.2).abs() < 0.002;
                if !t.iter().any(bearing) { continue; }
                assert!(!t.iter().all(|p| p.y.abs() < 0.001));
                for p in t.iter().filter(|p| p.y.abs() < 0.001) {
                    edge.insert(((p.x * 1000.).round() as i32, (p.z * 1000.).round() as i32));
                }
            }
            assert_eq!(edge.len(), 4);
            edges.push(edge);
        }
        assert_eq!(edges.len(), 2);
        assert_eq!(edges[0], edges[1]);
    }

    fn bridge_landing() -> (Inputs, Roads, Ground) {
        let town = gallery_town(&[
            ("", [[-42, 0], [-6, 0]]),
            ("bridge=yes layer=1", [[-6, 0], [34, 0]]),
        ]);
        let (mut roads, mut ground) = map_roads::build(&town);
        roads.decks[0].heights.fill(400.);
        for i in 0..ground.heights.len() {
            ground.heights[i] = 396. + 4. * (-ground.node(i).x / ground.step).clamp(0., 1.);
        }
        let strip = |a, b| Polygon::rectangle([P::new(a, -40.), P::new(b, 40.)]);
        let level = (0..ground.heights.len()).map(|i| (i, 394.)).collect();
        ground.cuts = vec![map_core::Cut::new(0, strip(-1.5, 5.5).into(), level)];
        let approach = Polygon::rectangle([P::new(-42., -3.75), P::new(-6., 3.75)]);
        roads.asphalt = Shape(vec![approach, strip(-0.8, 4.8)]);
        roads.sidewalk = strip(-1.4, -0.8).into();
        roads.island = Shape::default();
        (town, roads, ground)
    }

    #[test]
    fn a_wing_wall_follows_the_free_bank_across_a_tile_edge() {
        let (town, roads, ground) = bridge_landing();
        let marks = Markings::default();
        let area = [P::new(-1.6, -1.), P::new(-1.4, 1.)];
        for obstacle in [None, Some(Material::Paving), Some(Material::Rail), Some(Material::Water), Some(Material::Asphalt)] {
            let mut env = Environment::default();
            if let Some(kind) = obstacle {
                // A strip running right up to the cut, or one behind
                // the bearing but within a single terrain cell.
                let strip = if kind == Material::Asphalt { [P::new(-1.5, -1.), P::new(-1.4, 1.)] }
                    else { [P::new(-5., -5.), P::new(-3.25, 5.)] };
                env.land.push((kind, Polygon::rectangle(strip).into()));
            }
            let world = World::new(&town, &roads, &ground, &marks, &mut env);
            let mut tops = vec![];
            for id in town.frame.tile.descendants(16).filter(|&id| map_core::geom::overlaps(town.frame.bounds(id), area)) {
                let triangles = faces(&world, id);
                let concrete = || triangles.iter().filter(|t| t.0 == Material::Concrete).map(|t| t.1);
                let y = if town.frame.bounds(id)[0].y < 0. { -0.35 } else { 0.35 };
                let crosses = |z| concrete().any(|t| hit(DVec3::new(-1.56, y, z), DVec3::new(-1.44, y, z), t));
                assert!(crosses(397.6));
                assert_eq!(crosses(398.), obstacle.is_none());
                assert!(!crosses(399.05));
                let rim = concrete().flatten().filter(|p| (p.x + 1.5).abs() < 0.005 && p.y.abs() < 0.001 && p.z < 399.05);
                tops.push(rim.map(|p| (p.z * 1000.).round() as i32).max().unwrap());
            }
            assert_eq!(tops.len(), 2);
            assert_eq!(tops[0], tops[1]);
        }
    }

    #[test]
    fn the_exposed_slab_ends_at_the_lane_and_keeps_its_thickness() {
        let (town, mut roads, mut ground) = bridge_landing();
        // The approach reaches the road but drops away under the walks.
        // A separate piece left by clipping is only half a millimetre wide.
        for i in 0..ground.heights.len() {
            ground.heights[i] = if ground.node(i).y.abs() < 0.1 { 400. } else { 397. };
        }
        let strip = |a, b| Polygon::rectangle([P::new(-6., a), P::new(34., b)]);
        roads.decks[0].outline = Shape(vec![strip(-8., 8.), strip(10., 10.0005)]);
        roads.decks[0].asphalt = strip(-3.75, 3.75).into();
        let area = [P::new(-6.5, -11.), P::new(-5., 11.)];
        for junction in [false, true] {
            if junction {
                let mut fork = roads.roads.iter().find(|r| r.structure == Structure::Ground).unwrap().clone();
                fork.line[0].y = 20.;
                roads.roads.push(fork);
            }
            let marks = Markings::default();
            let mut env = Environment::default();
            let world = World::new(&town, &roads, &ground, &marks, &mut env);
            let triangles: Vec<_> = town.frame.tile.descendants(16).filter(|&id| map_core::geom::overlaps(town.frame.bounds(id), area))
                .flat_map(|id| faces(&world, id)).filter(|t| t.0 == Material::Concrete).collect();
            let crosses = |a, b| triangles.iter().any(|(_, t)| hit(a, b, *t));
            let front = |y, z| crosses(DVec3::new(-6.5, y, z), DVec3::new(-5.5, y, z));
            for y in [-7.7, -3.8, 3.8, 7.7] {
                assert_eq!(front(y, 399.11), !junction);
                assert_eq!(front(y, 399.99), !junction);
                assert!(!front(y, 399.09) && !front(y, 400.01));
            }
            for y in [-3.7, -0.1, 0.1, 3.7] { assert!(!front(y, 399.5)); }
            let side = |y| crosses(DVec3::new(-5.3, y - 0.1, 399.5), DVec3::new(-5.3, y + 0.1, 399.5));
            assert!(side(8.) && !side(10.));
        }
    }

    #[test]
    fn an_earth_bank_keeps_its_ground_cover_beside_an_abutment() {
        let (mut town, roads, mut ground) = bridge_landing();
        // A single-cell slope steeper than STEEP, continuing well
        // beyond the bridge. Grass, a grey patch seen from above,
        // bare earth and a mapped strip of paving over the grey.
        for i in 0..ground.heights.len() {
            let p = ground.node(i);
            if p.x < -5. && p.y > 16. { ground.heights[i] = 391.; }
        }
        town.photo = Some(map_core::Photo::new(128, &[[112; 3]; 128 * 128], P::new(96., 32.), glam::DMat2::IDENTITY, 1., 0));
        let strip = |a, b| Polygon::rectangle([P::new(-80., a), P::new(-5., b)]).into();
        let mut env = Environment {
            land: vec![(Material::Paving, strip(16., 19.)), (Material::Grass, strip(13., 15.)), (Material::Paving, strip(17., 19.))],
            ..Default::default()
        };
        let marks = Markings::default();
        let world = World::new(&town, &roads, &ground, &marks, &mut env);
        let tile = town.frame.tile.descendants(16).find(|&id| map_core::geom::overlaps(town.frame.bounds(id), [P::new(-15., 16.); 2])).unwrap();
        let triangles = faces(&world, tile);
        let slope = |x| [14.3, 15.4, 16.5, 17.9].map(|y| {
            let p = P::new(x, y);
            let h = ground.at(p);
            triangles.iter().find(|(_, t)| hit(p.extend(h - 0.02), p.extend(h + 0.02), *t)).unwrap().0
        });
        assert_eq!(slope(-13.8), [Material::Grass, Material::Land, Material::Land, Material::Concrete]);
        assert_eq!(slope(-61.3), [Material::Concrete; 4]);
    }

    #[test]
    fn an_abutment_needs_an_unoccupied_bank_and_one_ground_approach() {
        let (town, mut roads, ground) = bridge_landing();
        let tile = town.frame.tile;
        let bounds = town.frame.bounds(tile);
        let local = Local { tile, bounds, rim: bounds, base: 400., grain: [1.; 2] };
        let mut env = Environment::default();
        let bank: Shape = Polygon::rectangle([P::new(-4., -6.), P::new(-1.5, 6.)]).into();
        let draw = |inputs: &Inputs, roads: &Roads, env: &Environment, ground: &Ground| {
            let surface = Surface { ground, stride: 1 };
            let taken = Shape(env.water.iter().flat_map(|w| w.0.0.iter().cloned()).collect());
            let mut meshes = Meshes::new();
            solid::Abutments::new(inputs, roads, &surface, env, &taken).draw(&mut meshes, &local, &surface, roads);
            meshes.into_values().any(|m| !m.finish().indices.is_empty())
        };
        let mut deep = ground.clone();
        for h in deep.cuts[0].heights.values_mut() { *h -= 12.; }
        assert!(!draw(&town, &roads, &env, &deep));
        let supports = |town: &Inputs, roads: &Roads, env: &Environment| draw(town, roads, env, &ground);
        assert!(supports(&town, &roads, &env));
        env.water.push((bank.clone(), 396.));
        assert!(!supports(&town, &roads, &env));
        env.water.clear();
        for kind in [Material::Rail, Material::Paving, Material::Water] {
            env.land = vec![(kind, bank.clone())];
            assert!(!supports(&town, &roads, &env));
        }
        env.land.clear();
        // A dirt path without paving, including where an aerial
        // shows only the bridge, also has to stay usable.
        let path = gallery_town(&[
            ("", [[-42, 0], [-6, 0]]),
            ("bridge=yes layer=1", [[-6, 0], [34, 0]]),
            ("highway=footway surface=earth", [[-2, -15], [-2, 15]]),
        ]);
        assert!(!supports(&path, &roads, &env));
        let mut other = roads.decks[0].clone();
        other.outline = bank;
        other.line = vec![P::new(-2., -6.), P::new(-2., 6.)];
        roads.decks.push(other);
        assert!(!supports(&town, &roads, &env));
        roads.decks.pop();
        // The tunnel ends short of the bearing. Keep its entrance clear.
        let mut tunnel = roads.decks[0].clone();
        tunnel.structure = Structure::Tunnel;
        tunnel.line = vec![P::new(-1.2, 0.), P::new(20., 0.)];
        tunnel.outline = Polygon::rectangle([P::new(-1.2, -5.), P::new(20., 5.)]).into();
        roads.decks.push(tunnel);
        assert!(!supports(&town, &roads, &env));
        roads.decks.pop();
        let mut fork = roads.roads.iter().find(|r| r.structure == Structure::Ground).unwrap().clone();
        fork.line[0].y = 20.;
        roads.roads.push(fork);
        assert!(!supports(&town, &roads, &env));
    }

    #[test]
    fn a_bridge_keeps_both_the_approach_and_the_lower_cut_open() {
        let town = gallery_town(&[
            ("", [[-70, 80], [-20, 80]]),
            ("bridge=yes layer=1", [[-20, 80], [20, 80]]),
            ("highway=tertiary", [[0, 20], [0, 140]]),
        ]);
        let (mut roads, mut ground) = map_roads::build(&town);
        roads.decks[0].heights.fill(400.);
        // One bank reaches above the deck, the other only with its
        // parapet. The upper street approaches through a cut of its own.
        for i in 0..ground.heights.len() {
            ground.heights[i] = if (-14. ..=0.).contains(&ground.node(i).x) { 399.6 } else { 402.5 };
        }
        let cut = |id, bounds, h| map_core::Cut::new(id, Polygon::rectangle(bounds).into(), (0..ground.heights.len()).map(|i| (i, h)).collect());
        ground.cuts = vec![
            cut(0, [P::new(-5.5, 20.), P::new(5.5, 140.)], 394.),
            cut(1, [P::new(-70., 74.), P::new(-20., 86.)], 400.),
        ];
        let mut env = Environment::default();
        let marks = Markings::default();
        let world = World::new(&town, &roads, &ground, &marks, &mut env);
        let area = [P::new(-30., 67.), P::new(19., 94.)];
        let tiles = town.frame.tile.descendants(16).filter(|&id| map_core::geom::overlaps(town.frame.bounds(id), area));
        let triangles: Faces = tiles.flat_map(|id| faces(&world, id)).collect();
        let crosses = |a, b| triangles.iter().any(|(m, t)| matches!(m, Material::Land | Material::Concrete) && hit(a, b, *t));
        for y in [76.9, 79.8, 82.9] {
            let along = |z| crosses(DVec3::new(-28., y, z), DVec3::new(17., y, z));
            assert!(!along(400.15) && !along(401.6), "obstruction on the bridge at {y}");
            for x in [-9., 9.] {
                assert!(crosses(DVec3::new(0., y, 395.6), DVec3::new(x, y, 395.6)), "no retaining face at {y}");
            }
            for x in [-2.1, 0.9, 2.8] {
                let p = P::new(x, y);
                assert!(!crosses(p.extend(394.2), p.extend(399.05)));
                assert!(crosses(p.extend(399.05), p.extend(399.15)));
            }
        }
        // Outside the bridge the parapet still guards the drop.
        assert!(crosses(DVec3::new(-2., 91., 400.2), DVec3::new(-8., 91., 400.2)));
    }

    #[test]
    fn a_gallery_on_a_bridge_keeps_the_street_below_and_the_lanes_above_clear() {
        let town = gallery_town(&[
            ("", [[-120, 80], [-15, 80]]),
            ("tunnel=yes layer=-1 avalanche_protector:left=open", [[-15, 80], [15, 80]]),
            ("", [[15, 80], [120, 80]]),
            ("bridge=yes layer=1", [[15, 90], [-15, 90]]),
            ("highway=tertiary", [[0, 20], [0, 140]]),
        ]);
        let (mut roads, mut ground) = map_roads::build(&town);
        for d in &mut roads.decks { d.heights.fill(400.); }
        // The parapet on the west side of the cut would rise through
        // the lanes. To the east the soil itself is above the bridge.
        for i in 0..ground.heights.len() {
            ground.heights[i] = 399.6 + (0.5 * (ground.node(i).x + 2.)).clamp(0., 1.8);
        }
        let street = Polygon::rectangle([P::new(-4.5, 20.), P::new(4.5, 140.)]);
        let low = (0..ground.heights.len()).map(|i| (i, 394.)).collect();
        ground.cuts = vec![map_core::Cut::new(0, street.into(), low)];
        let mut env = Environment::default();
        env.land.push((Material::Grass, Polygon::rectangle([P::new(-10., 75.), P::new(10., 85.)]).into()));
        let marks = Markings::default();
        let world = World::new(&town, &roads, &ground, &marks, &mut env);
        let area = [P::new(-9., 74.), P::new(9., 95.)];
        let tiles = town.frame.tile.descendants(16).filter(|&id| map_core::geom::overlaps(town.frame.bounds(id), area));
        let triangles: Faces = tiles.flat_map(|id| faces(&world, id)).collect();
        let hits = |a, b| triangles.iter().filter_map(|(m, t)| hit(a, b, *t).then_some(*m)).collect::<Vec<_>>();
        let across = |y| hits(DVec3::new(1.6, y - 4.6, 400.94), DVec3::new(1.6, y + 4.6, 400.94));
        assert!(!across(80.).contains(&Material::Metal));
        assert!(across(90.).contains(&Material::Metal));
        for y in [76.31, 80.11, 83.69] {
            for side in [-1., 1.] {
                let along = |z| hits(DVec3::new(side, y, z), DVec3::new(9. * side, y, z));
                assert!(along(395.5).contains(&Material::Concrete));
                assert!(along(400.25).is_empty(), "wall across y={y} on side {side}");
                let bank = P::new(4.55 * side, y);
                assert!(hits(bank.extend(399.), bank.extend(400.)).contains(&Material::Grass), "bank below {bank}");
                assert!(hits(bank.extend(400.05), bank.extend(405.1)).is_empty(), "bank at {bank}");
            }
            let vertical = |lo, hi| hits(DVec3::new(0.14, y, lo), DVec3::new(0.14, y, hi));
            assert!(vertical(394.2, 398.6).is_empty());
            assert!(vertical(398.6, 399.2).contains(&Material::Concrete));
            assert!(vertical(399.95, 400.05).contains(&Material::Asphalt));
            assert!(vertical(400.1, 405.18).is_empty());
            assert_eq!(vertical(405.18, 405.3), [Material::TunnelLining]);
            assert_eq!(vertical(405.3, 405.9), [Material::Concrete]);
        }
    }

    #[test]
    fn a_gallery_continues_from_grade_over_a_bridge_into_a_lower_bore() {
        let town = gallery_town(&[
            ("avalanche_protector:right=open", [[-15, 80], [0, 80]]),
            ("avalanche_protector:right=open bridge=yes layer=1", [[0, 80], [33, 80]]),
            ("tunnel=yes layer=-1", [[33, 80], [150, 80]]),
        ]);
        let (mut roads, mut ground) = map_roads::build(&town);
        for d in &mut roads.decks { d.heights.fill(400.); }
        // Soil approaching the tunnel stands higher than the bridge.
        for i in 0..ground.heights.len() { ground.heights[i] = 400. + ((ground.node(i).x - 15.) * 0.04).clamp(0., 0.25); }
        ground.cuts.clear();
        let mut env = Environment::default();
        let marks = Markings::default();
        // One lamp is on the soffit. A post through the roof and the
        // street light beneath the bridge are on different levels.
        let lamp = |model, foot| Prop {
            model, foot: Some(foot), at: P::new(10., 80.), height: 7., width: 0.7, crown: 0., yaw: 0., evidence: Evidence::Inferred,
        };
        env.props = vec![lamp(Model::LampSuspended, 400.), lamp(Model::Lamp, 400.), lamp(Model::Lamp, 392.)];
        let world = World::new(&town, &roads, &ground, &marks, &mut env);
        let check_lamps = |made: &RenderTile| {
            let heights = |model| made.instances.iter().filter(|i| i.model == model as i32)
                .flat_map(|i| i.decode().unwrap()).map(|p| p.height).collect::<Vec<_>>();
            assert_eq!(heights(Model::LampSuspended), [5180]);
            assert_eq!(heights(Model::Lamp), [7000]);
        };
        check_lamps(&world.overview());
        let mut triangles = vec![];
        for id in town.frame.tile.descendants(16).filter(|&id| map_core::geom::overlaps(town.frame.bounds(id), [P::new(-2., 75.), P::new(35., 85.)])) {
            let made = world.detail(id);
            if world.frame_of(id).owns(P::new(10., 80.)) { check_lamps(&made); }
            triangles.extend(decoded(&made, town.frame.bounds(id)));
        }
        let hits = |a, b| triangles.iter().filter_map(|(m, t)| hit(a, b, *t).then_some(*m)).collect::<Vec<_>>();
        // An adjacent unit can see the bridge but not the approach.
        // All the interior columns must still land in the same places.
        let runs = Galleries::new(&town, &roads, &ground);
        let bridge = runs.shelters().iter().find(|s| roads.roads[s.road].structure == Structure::Bridge).unwrap();
        let alone = solid::Shelters::new(std::slice::from_ref(bridge), &roads, &town.frame, &ground);
        let local = town.frame.tile.descendants(16).map(|id| world.frame_of(id)).find(|l| l.owns(P::new(10., 80.))).unwrap();
        let columns = |scene: &solid::Shelters| {
            let mut meshes = Meshes::new();
            scene.draw(&mut meshes, &local);
            let bridge = meshes.remove(&(Material::Concrete as i32)).unwrap().finish();
            let limit = |x| local.at(P::new(x, 80.), 400.)[0];
            let floor = local.at(P::new(10., 80.), 400.)[2];
            bridge.vertices.iter().filter_map(|v| {
                let [x, _, z] = v.at;
                ((limit(1.)..limit(32.)).contains(&x) && z - floor == 770).then_some(x)
            }).collect::<Vec<_>>()
        };
        let all = columns(&world.shelters);
        assert!(!all.is_empty());
        assert_eq!(all, columns(&alone));
        // The first split is through a post. The next one is between
        // the high slab and the lower tunnel mouth.
        for dx in [-0.21, -0.013, 0.017, 0.18] {
            let column = hits(DVec3::new(dx, 80., 401.5), DVec3::new(dx, 72., 401.5));
            assert!(column.contains(&Material::Concrete), "missing column at {dx}");
            for x in [dx, 33. + dx] {
                for y in [76.32, 80., 83.68] {
                    let at = |h| DVec3::new(x, y, 400. + h);
                    assert!(hits(at(0.05), at(4.27)).is_empty(), "blocked at {x}, {y} {:?}", hits(at(0.05), at(4.27)));
                    let roof = hits(at(4.27), at(6.2));
                    assert!(roof.contains(&Material::TunnelLining), "gap at {x}, {y}: {roof:?}");
                    assert!(roof.contains(&Material::Concrete), "slab at {x}, {y}: {roof:?}");
                }
            }
        }
    }

    #[test]
    fn a_gallery_roof_and_post_meet_on_a_bend_at_a_tile_cut() {
        let tags = "highway=primary oneway=no width=7.5 sidewalk=separate tunnel=avalanche_protector";
        let right = format!("{tags} avalanche_protector:right=open");
        let left = format!("{tags} avalanche_protector:left=open");
        for reverse in [false, true] {
            let next = if reverse { [[60, 89], [0, 80]] } else { [[0, 80], [60, 89]] };
            let town = gallery_town(&[(&right, [[-24, 80], [0, 80]]), (if reverse { &left } else { &right }, next)]);
            let (roads, mut ground) = map_roads::build(&town);
            ground.heights.fill(400.);
            let marks = Markings::default();
            let mut env = Environment::default();
            let world = World::new(&town, &roads, &ground, &marks, &mut env);
            let area = [P::new(-2., 74.), P::new(2., 86.)];
            let tiles = town.frame.tile.descendants(16).filter(|&id| map_core::geom::overlaps(town.frame.bounds(id), area));
            let tris: Faces = tiles.flat_map(|id| faces(&world, id)).collect();
            let hits = |a, b| tris.iter().filter_map(|(m, t)| hit(a, b, *t).then_some(*m)).collect::<Vec<_>>();
            let axis = (P::X + P::new(60., 9.).normalize()).normalize();
            for dx in [-0.125, -0.044, -0.017, 0.013, 0.053, 0.118] {
                let p = P::new(0., 80.) + axis * dx;
                for dy in [-3.65, -1.82, 0., 1.82, 3.65] {
                    let q = p + axis.perp() * dy;
                    let over = |z, h| hits(q.extend(z), q.extend(h));
                    assert!(over(400.1, 405.15).is_empty(), "lane at {q}");
                    assert_eq!(over(405.15, 405.25), [Material::TunnelLining], "soffit at {q}");
                    assert_eq!(over(405.75, 405.85), [Material::Concrete], "roof at {q}");
                }
                let post = hits(p.extend(401.5), (p - axis.perp() * 7.).extend(401.5));
                assert_eq!(post, [Material::Concrete; 2], "post at {p}");
            }
        }
    }

    #[test]
    fn a_signed_gallery_on_a_bridge_keeps_the_rails_on_both_approaches() {
        let bridge = "bridge=yes layer=1";
        let middle = format!("{bridge} tunnel=avalanche_protector avalanche_protector:left=open oneway=-1 maxheight=5.6");
        let town = gallery_town(&[
            (bridge, [[-60, 80], [-20, 80]]), (&middle, [[20, 80], [-20, 80]]), (bridge, [[20, 80], [60, 80]]),
        ]);
        let (mut roads, mut ground) = map_roads::build(&town);
        assert_eq!(roads.decks.len(), 1);
        roads.decks[0].heights.fill(400.);
        ground.heights.fill(394.);
        ground.cuts.clear();
        let marks = Markings::default();
        let mut env = Environment::default();
        let world = World::new(&town, &roads, &ground, &marks, &mut env);
        let area = [P::new(-36., 70.), P::new(36., 90.)];
        let tiles = town.frame.tile.descendants(16).filter(|&id| map_core::geom::overlaps(town.frame.bounds(id), area));
        let tris: Faces = tiles.flat_map(|id| faces(&world, id)).collect();
        let hits = |a, b| tris.iter().filter_map(|(m, t)| hit(a, b, *t).then_some(*m)).collect::<Vec<_>>();
        for x in [-35.2_f64, -20.13, -19.8, -10.7, 10.7, 19.8, 20.13, 35.2] {
            let covered = x.abs() < 20.;
            for side in [-1., 1.] {
                let rail = hits(DVec3::new(x, 80., 400.94), DVec3::new(x, 80. + 9. * side, 400.94));
                assert_eq!(rail.contains(&Material::Metal), !covered, "rail at {x} on side {side}");
            }
            for y in [76.35, 80.2, 83.65] {
                let p = P::new(x, y);
                assert!(hits(p.extend(400.1), p.extend(405.7)).is_empty(), "traffic at {p}");
                assert_eq!(hits(p.extend(405.7), p.extend(405.9)).contains(&Material::TunnelLining), covered, "soffit at {p}");
                assert_eq!(hits(p.extend(406.3), p.extend(406.5)).contains(&Material::Concrete), covered, "roof at {p}");
            }
        }
    }

    #[test]
    fn the_gallery_stops_on_both_sides_of_an_upper_street() {
        let town = gallery_town(&[
            ("avalanche_protector:left=open", [[-60, 80], [60, 80]]),
            ("highway=secondary bridge=yes layer=1", [[0, 10], [0, 150]]),
        ]);
        let (mut roads, mut ground) = map_roads::build(&town);
        assert_eq!(roads.decks.len(), 1);
        roads.decks[0].heights.fill(405.5);
        ground.heights.fill(400.);
        ground.cuts.clear();
        let mut env = Environment::default();
        let marks = Markings::default();
        let world = World::new(&town, &roads, &ground, &marks, &mut env);
        let area = [P::new(-31., 75.), P::new(31., 85.)];
        let tiles = town.frame.tile.descendants(16).filter(|&id| map_core::geom::overlaps(town.frame.bounds(id), area));
        let triangles: Faces = tiles.flat_map(|id| faces(&world, id)).collect();
        for sign in [-1., 1.] {
            let over = |x, y, lo, hi| {
                let p = P::new(x * sign, y);
                triangles.iter().filter_map(|(m, t)| hit(p.extend(lo), p.extend(hi), *t).then_some(*m)).collect::<Vec<_>>()
            };
            assert_eq!(over(29., 80.1, 405.1, 405.25), [Material::TunnelLining]);
            assert_eq!(over(29., 80.1, 405.25, 406.), [Material::Concrete]);
            for y in [76.4, 80.1, 83.6] {
                // The slab of the upper street takes the roof's place.
                assert!(over(1.6, y, 400.2, 404.45).is_empty());
                assert_eq!(over(1.6, y, 404.45, 405.4), [Material::Concrete]);
                assert!(over(1.6, y, 405.4, 405.55).contains(&Material::Asphalt));
                assert!(over(1.6, y, 405.6, 410.).is_empty());
            }
        }
    }

    #[test]
    fn a_gallery_opens_only_downhill_and_keeps_its_frame_across_way_and_tile_cuts() {
        let mut town = map_core::fixture::town();
        let road = |x: f64| 400. + 0.035 * x;
        // Two gallery ways between ordinary tunnels on the same grade.
        // The tile edge and the way split both pass through a column.
        let (start, end) = (-74.41, 76.61);
        // The steeper bank covers the roof at the rim and only falls
        // below the road a little farther downhill.
        for (tunnel, rise) in [("avalanche_protector", 2.), ("avalanche_protector", 11.), ("yes", 2.)] {
            town.features = [-153., start, 17.86, end, 165.].windows(2).enumerate().map(|(i, pair)| map_core::Feature {
                id: map_core::Id::new(map_core::Kind::OsmWay, i as u64 + 1), source: 0, evidence: Evidence::Mapped,
                tags: [("highway", "motorway"), ("oneway", "yes"), ("lanes", "2"), ("tunnel", if matches!(i, 1 | 2) { tunnel } else { "yes" }), ("covered", "yes"), ("layer", "-1")]
                    .map(|(k, v)| (k.into(), v.into())).into(),
                geometry: Geometry::Line(pair.iter().enumerate().map(|(k, &x)| ((i + k + 1) as u64, P::new(x, 80.))).collect()),
            }).collect();
            let (mut roads, mut ground) = map_roads::build(&town);
            assert_eq!(roads.decks.len(), 1);
            for d in &mut roads.decks { d.heights = d.line.iter().map(|p| road(p.x)).collect(); }
            for r in &mut roads.roads { r.heights = r.line.iter().map(|p| road(p.x)).collect(); }
            for i in 0..ground.heights.len() {
                let p = ground.node(i);
                ground.heights[i] = road(p.x) + rise + (0.9 * (p.y - 80.)).clamp(-15., 15.);
            }
            let mut env = Environment::default();
            let marks = Markings::default();
            let world = World::new(&town, &roads, &ground, &marks, &mut env);
            let mut triangles = vec![];
            for id in town.frame.tile.descendants(16).filter(|&id| map_core::geom::overlaps(town.frame.bounds(id), roads.decks[0].outline.bounds())) {
                let tile = world.detail(id);
                let notes = world.headroom(id, &tile);
                assert!(notes.is_empty(), "{notes:?}");
                triangles.extend(decoded(&tile, town.frame.bounds(id)).into_iter().filter(|(m, t)| {
                    matches!(m, Material::Concrete | Material::TunnelLining | Material::Rock | Material::Land)
                        && t.iter().any(|p| p.x.abs() < 85. && (p.y - 80.).abs() < 22.)
                }));
            }
            let hits = |x, h, dy| {
                let at = |y| DVec3::new(x, y, road(x) + h);
                triangles.iter().filter_map(|(m, f)| hit(at(80.), at(80. + dy), *f).then_some(*m)).collect::<Vec<_>>()
            };
            for x in [start - 0.08, start + 0.08, end - 0.08, end + 0.08] {
                let closed = tunnel == "yes" || x < start || x > end;
                assert_eq!(hits(x, 1.61, -6.).contains(&Material::TunnelLining), closed, "wall at {x}");
            }
            for i in -12..=12 {
                let x = f64::from(i) * 6.;
                for dx in [-0.25, 0.25, 0.55, 2.57] {
                    // Just inside the asphalt, the whole lane clearance
                    // must survive even alongside the lower edge beam.
                    let low = roads.decks[0].bore.low;
                    let half = roads.roads[0].width / 2. - 0.04;
                    for offset in [-half, 0., half] {
                        let at = |h| DVec3::new(x + dx, 80. + offset, road(x + dx) + h);
                        let over = |lo, hi| triangles.iter().any(|(_, t)| hit(at(lo), at(hi), *t));
                        assert!(!over(0.05, low - 0.01), "intrusion at {x} + {dx}, offset {offset}");
                        assert!(over(low - 0.01, 5.3), "no roof at {x} + {dx}, offset {offset}");
                        let slab = low + map_core::Bore::COVER;
                        assert!(triangles.iter().any(|(m, t)| *m != Material::TunnelLining && hit(at(slab - 0.01), at(20.), *t)),
                            "no cover over the lining at {x} + {dx}, offset {offset}");
                    }
                    let up = hits(x + dx, 1.61, 7.);
                    assert_eq!(up, [Material::TunnelLining], "uphill at {x} + {dx}");
                    let down = hits(x + dx, 1.61, -13.);
                    if tunnel == "yes" {
                        assert_eq!(down, [Material::TunnelLining]);
                    } else if dx < 0.5 {
                        assert_eq!(down, [Material::Concrete; 2], "column at {x} + {dx}");
                    } else {
                        assert!(down.is_empty(), "blocked at {x} + {dx}: {down:?}");
                        let edge = roads.decks[0].outline.bounds()[0].y;
                        let bank = rise + 0.9 * (edge - 80.);
                        let top = roads.decks[0].bore.height(bank) + map_core::Bore::COVER;
                        for h in [bank.min(0.) * 0.5, 0.68, 4.06, top - 0.05] {
                            assert!(hits(x + dx, h, -7.).contains(&Material::Concrete), "gap at {x} + {dx}, height {h}");
                        }
                        for d in [0.08, 1.73, 4.22, 7.45, 8.35] {
                            let at = |h| DVec3::new(x + dx, edge - d, road(x + dx) + h);
                            assert!(triangles.iter().any(|(_, t)| hit(at(-20.), at(1.5), *t)), "missing bank at {x} + {dx}, offset {d}");
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn lane_pigment_reaches_both_the_inspector_and_the_shared_mesh() {
        let town = map_core::fixture::town();
        let ground = Ground::new(&town.frame, &map_core::Terrain::default());
        let patch = |x| Polygon::rectangle([P::new(x, 10.), P::new(x + 1., 12.)]);
        let roads = Roads { asphalt: Shape::from(Polygon::rectangle([P::ZERO, P::splat(30.)])), ..Default::default() };
        let mut markings = Markings::default();
        for (x, rgb) in [(10., 0), (11., 0x248abc), (12., 0)] {
            markings.paint.push(map_core::Paint {
                deck: None, material: Material::PaintWhite, kind: Marking::Arrow, evidence: Evidence::Detected,
                confidence: 0.9, rgb, polygon: patch(x),
            });
        }
        let mut environment = Environment::default();
        let world = World::new(&town, &roads, &ground, &markings, &mut environment);
        let id = town.frame.tile.descendants(16).find(|&id| town.frame.bounds(id)[0] == P::ZERO).unwrap();
        let tile = world.detail(id);
        let paint = tile.meshes.iter().find(|m| m.kind() == Material::PaintWhite).unwrap();
        assert_eq!(paint.runs.iter().map(|r| r.rgb).collect::<Vec<_>>(), [0, 0x248abc, 0]);
        assert_eq!(world.semantic().paint.iter().map(|p| p.rgb).collect::<Vec<_>>(), [0, 0x248abc, 0]);
    }

    #[test]
    fn approach_asphalt_cannot_cover_an_arrow_on_the_deck() {
        let town = map_core::fixture::town();
        let mut ground = Ground::new(&town.frame, &map_core::Terrain::default());
        ground.heights.fill(0.035);
        let strip = |a, b, half| Shape::from(Polygon::rectangle([P::new(a, 30. - half), P::new(b, 30. + half)]));
        let deck = map_core::Deck {
            structure: Structure::Bridge, layer: 1, line: vec![P::new(60., 30.), P::new(80., 30.)],
            heights: vec![0.; 2], asphalt: strip(60., 80., 5.), outline: strip(60., 80., 6.),
            roads: vec![], bore: map_core::Bore::STREET,
        };
        let roads = Roads { asphalt: strip(40., 62., 5.), decks: vec![deck], ..Default::default() };
        // A six-metre shaft split at the abutment. The surveyed bank
        // extends two metres into the span, higher than the paint.
        let mut markings = Markings::default();
        for (deck, a, b) in [(None, 59., 60.), (Some(0), 60., 65.)] {
            markings.paint.push(map_core::Paint {
                deck, material: Material::PaintWhite, kind: Marking::Arrow, evidence: Evidence::Detected,
                confidence: 1., rgb: 0, polygon: strip(a, b, 0.09).0.remove(0),
            });
        }
        let mut environment = Environment::default();
        let world = World::new(&town, &roads, &ground, &markings, &mut environment);
        let id = town.frame.tile.descendants(16).find(|&id| {
            let [lo, hi] = town.frame.bounds(id);
            lo.x == 0. && lo.y == 0. && hi.x > 80.
        }).unwrap();
        let triangles = faces(&world, id);
        for i in 0..60 {
            let x = 59.05 + i as f64 * 0.1;
            let ray = |h| DVec3::new(x, 30., h);
            let top = |kind| triangles.iter().filter(|(m, f)| *m == kind && hit(ray(1.), ray(-1.), *f))
                .map(|(_, [a, b, c])| {
                    let n = (*b - *a).cross(*c - *a);
                    n.dot(*a - ray(0.)) / n.z
                }).reduce(f64::max).unwrap();
            let gap = top(Material::PaintWhite) - top(Material::Asphalt);
            assert!((gap - PAINT).abs() < 0.002, "shaft at {x}, gap {gap}");
        }
        // The joint must be level, without a vertical patch between
        // disconnected paint surfaces.
        for (material, z) in [(Material::Asphalt, 0.035), (Material::PaintWhite, 0.035 + PAINT)] {
            let seam: Vec<_> = triangles.iter().filter(|(m, _)| *m == material).flat_map(|(_, face)| face)
                .filter(|v| (v.x - 60.).abs() < 0.01).collect();
            assert!(!seam.is_empty());
            assert!(seam.iter().all(|v| (v.z - z).abs() < 0.001));
        }
        // An apron running down the bank, still above the paint at the
        // joint, several metres below the road at its far end.
        let apron = strip(50., 70., 4.);
        for i in 0..ground.heights.len() {
            ground.heights[i] = 0.035 - (ground.node(i).x - 60.) * 0.5;
        }
        let cut = approach_overlap(&apron, &roads.decks, &ground, None, 0.);
        assert!(cut.contains(P::new(61., 30.)));
        assert!(!cut.contains(P::new(69., 30.)));
        ground.heights.fill(-5.);
        assert!(approach_overlap(&roads.asphalt, &roads.decks, &ground, None, 0.).is_empty());
    }

    #[test]
    fn a_railway_contact_wire_clears_the_motorway_shoulder_across_a_tile_edge() {
        // The track crosses on a skew. The tile edge x = 0 runs down the
        // right shoulder, outside the two traffic lanes.
        let mut town = gallery_town(&[("bridge=yes layer=1 width=7 shoulder:right=yes", [[-5, 100], [-5, 200]])]);
        let track = |x| P::new(x, 150. - 3. * x);
        let rail = [track(-28.), track(32.)];
        town.features.push(map_core::Feature {
            id: map_core::Id::new(map_core::Kind::OsmWay, 2), source: 0, evidence: Evidence::Mapped,
            tags: [("railway".into(), "rail".into()), ("electrified".into(), "contact_line".into())].into(),
            geometry: Geometry::Line(vec![(1, rail[0]), (2, rail[1])]),
        });
        let (mut roads, mut ground) = map_roads::build(&town);
        // Terrain samples pick up the bridge. A straight span from the high
        // sample at x = -4 to the low one at x = 2 would pierce the asphalt
        // west of the seam and the underside east of it. Both ends miss.
        for i in 0..ground.heights.len() {
            if (156. ..188.).contains(&ground.node(i).y) { ground.heights[i] = 405.4; }
        }
        let marks = Markings::default();
        let cuts = |[a, b, c]: [DVec3; 3], face| hit(a, b, face) || hit(b, c, face) || hit(c, a, face);
        for (height, clear) in [(407.75, false), (415., true)] {
            roads.decks[0].heights.fill(height);
            roads.roads[0].heights.fill(height);
            let mut ground = ground.clone();
            let mut env = map_environment::build(&town, &roads, &mut ground);
            // Isolate the contact wire from its carrier and support arms.
            env.wires.retain(|w| w.kind == map_core::WireKind::Contact);
            let world = World::new(&town, &roads, &ground, &marks, &mut env);
            let mut seam = None;
            for side in [-1., 1.] {
                let shoulder = track(side * 0.3);
                let id = town.frame.tile.descendants(16).find(|&id| world.frame_of(id).owns(shoulder)).unwrap();
                let triangles = faces(&world, id);
                // Exclude metal guardrails. Allow for the wire's 13 mm radius
                // and the rounding of each vertex to tile coordinates.
                let contact: Vec<_> = triangles.iter().filter(|(m, t)| *m == Material::Metal
                    && t.iter().all(|p| map_core::geom::project(&rail, p.truncate()).1 < 0.025)).map(|t| t.1).collect();
                let slab: Vec<_> = triangles.into_iter().filter(|(m, _)| matches!(m, Material::Asphalt | Material::Concrete)).collect();
                for material in [Material::Asphalt, Material::Concrete] {
                    assert!(slab.iter().any(|(m, t)| *m == material && hit(shoulder.extend(height - 1.), shoulder.extend(height + 0.1), *t)),
                        "missing {material:?} on the shoulder in {id}");
                }
                for &wire in &contact {
                    if let Some((material, panel)) = slab.iter().find(|(_, t)| cuts(wire, *t) || cuts(*t, wire)) {
                        panic!("contact wire {wire:.3?} hits {material:?} {panel:.3?} in {id}");
                    }
                }
                // There is room below the shoulder even on the low bridge.
                let wired = |p: P| contact.iter().any(|&t| hit(p.extend(404.), p.extend(height - solid::SLAB), t));
                assert!(wired(track(side * 21.)), "missing approach wire in {id}");
                assert!(wired(shoulder), "missing wire below the shoulder in {id}");
                if clear && side < 0. {
                    assert!(wired(track(-4.5)), "missing wire above the rise under the high bridge in {id}");
                }
                // The top vertex of the wire prism lies on the cut.
                let tip = contact.iter().flatten().find(|p| p.x.abs() < 0.001).expect("wire ends before the seam");
                if let Some(other) = seam.replace(*tip) { assert!(tip.distance(other) < 0.01, "wire steps at {tip}"); }
            }
        }
    }

    #[test]
    fn nothing_stands_across_a_lane() {
        let mut town = map_core::fixture::town();
        // Under the main street, between walls.
        for (i, (kind, ends)) in [("no", [-140., -36.]), ("yes", [-36., -4.]), ("no", [-4., 90.])].into_iter().enumerate() {
            let nodes = [0, 1].map(|k| ((1 << 50) + (i + k) as u64, P::new(-600., ends[k]))).to_vec();
            let tags = [("highway", "tertiary"), ("name", "Under"), ("tunnel", kind)].map(|(k, v)| (k.into(), v.into())).into();
            town.features.push(map_core::Feature { id: map_core::Id::new(map_core::Kind::OsmWay, (1 << 40) + i as u64), source: 0, evidence: Evidence::Mapped, tags, geometry: Geometry::Line(nodes) });
        }
        let (roads, ground, _, tiles) = build(&town);
        assert!(!ground.cuts.is_empty());
        let half = tiles[0].0.metres() * 2.;
        for road in &roads.roads {
            for off in [-0.3, 0., 0.3] {
                let line = offset(&road.line, road.width * off);
                let eye: Vec<DVec3> = line.iter().zip(&road.heights).map(|(p, h)| p.extend(h + 1.3)).collect();
                for w in eye.windows(2).filter(|w| w[0].truncate().abs().max_element() < half - 1.) {
                    let (lo, hi) = (w[0].min(w[1]), w[0].max(w[1]));
                    for (material, face) in tiles.iter().flat_map(|t| &t.1) {
                        if !matches!(material, Material::Land | Material::Concrete | Material::TunnelLining | Material::Kerb) { continue; }
                        let [a, b] = [face[0].min(face[1]).min(face[2]), face[0].max(face[1]).max(face[2])];
                        if a.cmpgt(hi).any() || b.cmplt(lo).any() { continue; }
                        assert!(!hit(w[0], w[1], *face), "{material:?} across {} at {:.0}", road.name, w[0]);
                    }
                }
            }
        }
    }

    #[test]
    fn a_tiles_edge_does_not_show_in_water() {
        let mut town = map_core::fixture::town();
        // The town's middle is a corner of four tiles.
        let lake = Polygon::rectangle([P::new(-40., -480.), P::new(40., -390.)]);
        let edge = town.frame.bounds(town.frame.tile.descendants(16).next().unwrap())[1];
        let lake = Polygon { rings: vec![lake.rings[0].iter().map(|p| P::new(p.x, p.y + 430. + edge.y - 80.)).collect()] };
        let id = map_core::Id::new(map_core::Kind::OsmWay, 1 << 40);
        let tags = [("natural", "water"), ("water", "lake")].map(|(k, v)| (k.into(), v.into())).into();
        town.features.retain(|f| !matches!(&f.geometry, Geometry::Area(p) if map_core::geom::overlaps(p.bounds(), lake.bounds())));
        town.features.push(map_core::Feature { id, source: 0, evidence: Evidence::Mapped, tags, geometry: Geometry::Area(lake.clone()) });
        let (_, _, environment, tiles) = build(&town);
        assert!(environment.water.iter().any(|w| w.0.contains(lake.centroid())));
        let inner = Shape::from(lake).buffer(-10.);
        let mut water = 0;
        for (material, face) in tiles.iter().flat_map(|t| &t.1) {
            let middle = ((face[0] + face[1] + face[2]) / 3.).truncate();
            if !inner.contains(middle) { continue; }
            water += usize::from(*material == Material::Water);
            assert!(*material != Material::Land, "a skirt under water at {middle:.0}");
        }
        assert!(water > 4);
    }

    #[test]
    fn from_afar_the_ground_is_whole_and_of_the_same_stuff() {
        let mut town = map_core::fixture::town();
        // A basin in a square: the paving of land lies under water.
        for (i, (kind, side)) in [(("natural", "water"), 40.), (("place", "square"), 60.)].into_iter().enumerate() {
            let area = Polygon::rectangle([P::new(300. - side, -300. - side), P::new(300. + side, -300. + side)]);
            let tags = [(kind.0.into(), kind.1.into())].into();
            town.features.push(map_core::Feature { id: map_core::Id::new(map_core::Kind::OsmWay, (1 << 40) + i as u64), source: 0, evidence: Evidence::Mapped, tags, geometry: Geometry::Area(area) });
        }
        let (roads, mut ground) = map_roads::build(&town);
        let markings = map_markings::build(&town, &roads);
        let mut environment = map_environment::build(&town, &roads, &mut ground);
        let world = World::new(&town, &roads, &ground, &markings, &mut environment);
        // Shares of the unit, seen from above.
        let areas = |tile: &RenderTile, share: f64| -> BTreeMap<Material, f64> {
            tile.meshes.iter().filter(|m| !matches!(m.kind(), Material::Facade | Material::RoofTile | Material::RoofFlat | Material::Concrete | Material::Wall)).map(|m| {
                let t = m.decode().unwrap();
                let sum: f64 = t.indices.chunks(3).map(|f| {
                    let [a, b, c] = [f[0], f[1], f[2]].map(|i| t.vertices[i as usize].at.map(f64::from));
                    ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs() / 2.
                }).sum();
                (m.kind(), sum / map_format::RENDER_EXTENT.powi(2) * share)
            }).collect()
        };
        let far = world.overview();
        let from_afar = areas(&far, 1.);
        let mut close: BTreeMap<Material, f64> = BTreeMap::new();
        for id in town.frame.tile.descendants(16) { for (m, a) in areas(&world.detail(id), 1. / 16.) { *close.entry(m).or_default() += a; } }
        let whole: f64 = from_afar.values().sum();
        assert!((whole - 1.).abs() < 0.003, "{whole}");
        assert!(close[&Material::Water] > 0.001 && (from_afar[&Material::Water] / close[&Material::Water] - 1.).abs() < 0.03, "{from_afar:?} {close:?}");
        assert!((from_afar[&Material::Asphalt] / close[&Material::Asphalt] - 1.).abs() < 0.1, "{from_afar:?} {close:?}");
        // Houses say which sixteenth they go with.
        let runs = far.meshes.iter().filter(|m| matches!(m.kind(), Material::Facade | Material::RoofTile | Material::RoofFlat)).flat_map(|m| &m.runs);
        assert!(runs.clone().count() > 3 && runs.clone().all(|r| (1..=16).contains(&r.part)));
    }

    #[test]
    fn mapped_planting_keeps_the_island_height_and_kerb() {
        let mut town = map_core::fixture::town();
        let centre = P::new(40., 40.);
        let square = |half: f64| Polygon::rectangle([centre - half, centre + half]);
        let island = Shape::from(square(5.));
        let roads = Roads { asphalt: Shape::from(square(12.)).minus(&island), island, ..Roads::default() };
        let mut environment = Environment { land: vec![(Material::Grass, square(20.).into())], ..Environment::default() };
        town.features.clear();
        assert!(planted(&town, &roads).is_empty());
        town.features.push(map_core::Feature {
            id: map_core::Id::new(map_core::Kind::OsmWay, 1), source: 0, evidence: Evidence::Inferred,
            tags: [("landuse".into(), "grass".into())].into(), geometry: Geometry::Area(square(6.)),
        });
        assert!(planted(&town, &roads).is_empty());
        town.features[0].evidence = Evidence::Mapped;
        let ground = Ground::new(&town.frame, &town.terrain);
        let markings = Markings::default();
        let world = World::new(&town, &roads, &ground, &markings, &mut environment);
        let at = |p: P| world.covers.values().flat_map(|c| &c.ground).find(|l| l.2.contains(p)).map(|l| (l.0, l.1));
        assert_eq!(at(centre), Some((Material::Grass, RAISED)));
        assert_eq!(at(centre + P::X * 4.95), Some((Material::Kerb, RAISED)));
        assert_eq!(at(centre + P::X * 5.2), Some((Material::Asphalt, 0.)));
    }

    #[test]
    fn slivers_and_pockets_between_paving_close_and_verges_stay() {
        let strip = |from: f64, to: f64| Polygon::rectangle([P::new(0., from), P::new(50., to)]);
        // A road, a sidewalk 0.6 m beside it and another behind a 2 m verge.
        let paved = Shape::union([strip(0., 6.), strip(6.6, 8.6), strip(10.6, 12.6)]);
        let sliver = gaps(&paved, &Shape::default());
        assert!((sliver.area() - 30.).abs() < 1., "{}", sliver.area());
        assert!(sliver.contains(P::new(25., 6.3)) && !sliver.contains(P::new(25., 9.6)));
        // A notch of 2 by 3 m that the sidewalk leaves at the kerb, and a lawn.
        let hole = |x: f64, side: P| Shape::from(Polygon::rectangle([P::new(x, 1.), P::new(x, 1.) + side]));
        let hairline = Polygon::rectangle([P::new(6., 0.), P::new(6.01, 2.)]).into();
        let paved = Shape::from(strip(0., 12.)).minus(&hole(5., P::new(3., 2.))).minus(&hole(20., P::new(8., 8.))).minus(&hairline);
        let pocket = gaps(&paved, &Shape::default());
        assert!(pocket.contains(P::new(6.5, 2.)) && !pocket.contains(P::new(24., 5.)));
    }

    #[test]
    fn clipping_hairlines_do_not_raise_kerbs() {
        let sliver = Polygon::rectangle([P::ZERO, P::new(9., 0.004)]);
        let kerb = Polygon::rectangle([P::new(0., 2.), P::new(9., 2.15)]);
        let walks = raised_walks(Shape(vec![sliver, kerb]));
        assert_eq!(walks.0.len(), 1);
        assert!(walks.contains(P::new(3., 2.1)));
    }

    #[test]
    fn ground_too_steep_for_grass_is_a_wall_or_rock() {
        let piece = [P::ZERO, P::new(4., 0.), P::new(0., 4.)];
        assert!((slope(&piece, &|p| p.x * 1.5) - 1.5).abs() < 1e-9 && (slope(&piece, &|p| 3. * p.x - 4. * p.y) - 5.).abs() < 1e-9);
        assert_eq!([Material::Grass, Material::Paving, Material::Gravel].map(steep), [Material::Concrete, Material::Concrete, Material::Rock]);
        assert_eq!(steep(Material::Woodland), Material::Woodland);
    }
}
