//! One unit's world as tiles.
use crate::drape::{cells, Builder, Local, Surface};
use crate::solid::{self, mesh, Meshes};
use map_core::geom::{offset, stroke, Cap};
use map_core::{Environment, Evidence, Geometry, Ground, Inputs, Markings, Marking, Material, Model, Polygon, Prop, Roads, Shape, Structure, P, RAISED};
use map_format::mesh::Copy;
use map_format::proto::{self, Instances, Line, RenderTile};
use map_format::{TileId, SEMANTIC_EXTENT};
use rayon::prelude::*;
use std::collections::BTreeMap;

/// Paint above what it is on: enough to survive rounding to millimetres.
const PAINT: f64 = 0.012;

/// Material, height above the ground and shape, from the top down. Disjoint
/// once each has given way to those before it.
type Layers = Vec<(Material, f64, Shape)>;
/// Among them all that is raised by a kerb.
const WALKS: usize = 3;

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
    layers: BTreeMap<TileId, Layers>,
    cuttings: Vec<Shape>,
    trams: Vec<Tram>,
    around: solid::Around<'a>,
}

/// Narrower than anyone plants: where a surveyed kerb and a road's assumed
/// width don't quite meet.
const GAP: f64 = 1.5;
/// Known around a tile while its layers are made, so that nothing in it
/// depends on where the tile ends.
const AROUND: f64 = 5.;

/// Strips of bare ground between paved surfaces that are really paved, too.
fn gaps(paved: &Shape, taken: &Shape) -> Shape {
    paved.buffer(GAP / 2.).buffer(-GAP / 2.).minus(paved).minus(taken)
}

impl<'a> World<'a> {
    pub fn new(inputs: &'a Inputs, roads: &'a Roads, ground: &'a Ground, markings: &'a Markings, environment: &'a Environment) -> Self {
        let surface = Surface { ground, stride: 1 };
        let cuttings: Vec<Shape> = roads.decks.iter().map(|d| solid::cutting(d, &surface)).collect();
        let solid = environment.buildings.iter().filter(|b| b.min_height < 0.5).map(|b| &b.polygon);
        let taken = Shape(solid.chain(environment.water.iter().flat_map(|w| &w.0.0)).cloned().collect());
        let open = Shape(cuttings.iter().flat_map(|c| c.0.iter().cloned()).collect());
        let paved = Shape(roads.sidewalk.0.iter().chain(&roads.island.0).cloned().collect());
        let whole: Vec<Shape> = [open, taken, paved, roads.asphalt.clone()].into_iter().chain(environment.land.iter().rev().map(|l| l.1.clone())).collect();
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
        let layers = parts.into_par_iter().map(|(t, shapes)| {
            let area: Shape = Polygon::rectangle(inputs.frame.bounds(t)).into();
            let [open, taken, paved, asphalt, land @ ..] = &shapes[..] else { unreachable!() };
            // Joined, or a kerb would stand along every hairline between them.
            let walks = paved.or(&gaps(&paved.or(asphalt), taken)).buffer(0.03).buffer(-0.03).minus(asphalt).minus(open);
            let mut layers = vec![
                // The cuttings themselves: nothing, so that the tunnel shows.
                (Material::Unspecified, 0., open.and(&area)),
                (Material::Asphalt, 0., asphalt.minus(open).and(&area)),
                (Material::Kerb, RAISED, walks.and(&asphalt.buffer(0.15)).and(&area)),
                (Material::Paving, RAISED, walks.and(&area)),
            ];
            layers.extend(environment.land.iter().rev().zip(land).map(|(l, s)| (l.0, 0., s.minus(open).and(&area))));
            (t, layers)
        }).collect();
        Self { inputs, roads, ground, markings, environment, layers, cuttings, trams: trams(inputs), around: solid::Around::new(inputs, &environment.buildings, [&roads.asphalt, &roads.sidewalk]) }
    }

    fn local(&self, tile: TileId, surface: &Surface) -> Local {
        let bounds = self.inputs.frame.bounds(tile);
        let base = surface.at((bounds[0] + bounds[1]) / 2.).round();
        Local { tile, bounds, rim: bounds, base }
    }

    /// The finest level: everything.
    pub fn detail(&self, tile: TileId) -> RenderTile {
        let surface = Surface { ground: self.ground, stride: 1 };
        let local = self.local(tile, &surface);
        let mut meshes = Meshes::new();
        self.cover(&mut meshes, &local, &surface, &self.layers[&tile], true);
        for (deck, open) in self.roads.decks.iter().zip(&self.cuttings) {
            solid::deck(&mut meshes, &local, &surface, deck, open);
        }
        let area = local.shape();
        for paint in &self.markings.paint {
            if !map_core::geom::overlaps(paint.polygon.bounds(), local.bounds) { continue; }
            let part = area.and(&paint.polygon.clone().into());
            let deck = paint.deck.and_then(|d| self.roads.decks.get(d));
            let out = mesh(&mut meshes, paint.material);
            cells(&part, local.bounds, surface.step(), &mut |piece| {
                out.fan(true, piece, |p| local.at(p, deck.map_or_else(|| surface.at(p), |d| d.height(p)) + PAINT));
            });
        }
        for tram in &self.trams {
            let out = mesh(&mut meshes, Material::Rail);
            for part in area.clip(&tram.line, true) {
                let deck = tram.bridge.then(|| self.roads.decks.iter().find(|d| d.structure == Structure::Bridge && d.outline.contains(part[part.len() / 2]))).flatten();
                // A bridge of its own isn't modelled.
                if tram.bridge && deck.is_none() { continue; }
                for side in [-0.5, 0.5] {
                    let rail = stroke(&offset(&part, tram.gauge * side), 0.07, Cap::Butt).and(&area);
                    cells(&rail, local.bounds, surface.step(), &mut |piece| {
                        out.fan(true, piece, |p| local.at(p, deck.map_or_else(|| surface.at(p), |d| d.height(p)) + PAINT));
                    });
                }
            }
        }
        for b in &self.environment.buildings {
            if local.owns(b.polygon.centroid()) { solid::building(&mut meshes, &local, &surface, &self.around, b); }
        }
        for b in &self.environment.barriers { solid::barrier(&mut meshes, &local, &surface, b); }
        for p in &self.environment.platforms {
            if local.owns(p.polygon.centroid()) { solid::platform(&mut meshes, &local, p); }
        }
        for w in &self.environment.wires {
            if !map_core::geom::overlaps(map_core::geom::bounds(&w.line), local.bounds) { continue; }
            let deck = w.deck.and_then(|d| self.roads.decks.get(d));
            solid::wire(&mut meshes, &local, w, |p| deck.map_or_else(|| surface.at(p), |d| d.height(p)));
        }
        self.skirt(&mut meshes, &local, &surface, 1.5);
        let props = self.environment.props.iter().filter(|p| local.owns(p.at));
        self.finish(&local, meshes, props, &surface)
    }

    /// A unit seen from some hundred metres and farther.
    pub fn overview(&self) -> RenderTile {
        let surface = Surface { ground: self.ground, stride: 4 };
        let local = self.local(self.inputs.frame.tile, &surface);
        let mut meshes = Meshes::new();
        for (&tile, layers) in &self.layers {
            self.cover(&mut meshes, &Local { rim: self.inputs.frame.bounds(tile), ..local }, &surface, layers, false);
        }
        for deck in self.roads.decks.iter().filter(|d| d.structure == Structure::Bridge) {
            let out = mesh(&mut meshes, Material::Asphalt);
            cells(&deck.outline.and(&local.shape()), local.bounds, surface.step(), &mut |piece| out.fan(true, piece, |p| local.at(p, deck.height(p))));
        }
        for b in &self.environment.buildings {
            if b.polygon.area() > 25. && local.owns(b.polygon.centroid()) { solid::building(&mut meshes, &local, &surface, &self.around, b); }
        }
        self.skirt(&mut meshes, &local, &surface, 8.);
        // Fewer but wider trees keep the look of a wood.
        let trees: Vec<Prop> = self.environment.props.iter()
            .filter(|p| matches!(p.model, Model::TreeBroadleaf | Model::TreeConifer | Model::TreePalm) && local.owns(p.at))
            .filter(|p| scatter(self.inputs.frame.unproject(p.at)).is_multiple_of(4))
            .map(|p| Prop { width: p.width * 1.7, ..p.clone() }).collect();
        self.finish(&local, meshes, trees.iter(), &surface)
    }

    fn cover(&self, meshes: &mut Meshes, local: &Local, surface: &Surface, layers: &Layers, close: bool) {
        let mut rest = local.shape();
        let mut lay = |meshes: &mut Meshes, material: Material, raise: f64, shape: &Shape| {
            // Millimetre slivers between simplified layers aren't worth a face.
            let part = rest.and(shape);
            if part.is_empty() { return part; }
            rest = rest.minus(&part);
            if material == Material::Unspecified { return part; }
            let out = mesh(meshes, material);
            // Nothing is raised from afar.
            let raise = if close { raise } else { 0. };
            cells(&part, local.rim, surface.step(), &mut |piece| out.fan(true, piece, |p| local.at(p, surface.at(p) + raise)));
            part
        };
        // Water lies under roads but over any land.
        for (material, raise, shape) in &layers[..4] { lay(meshes, *material, *raise, shape); }
        let mut wet = vec![];
        for (shape, level) in &self.environment.water {
            let part = lay(meshes, Material::Unspecified, 0., shape);
            wet.push((part, *level));
        }
        for (material, raise, shape) in &layers[4..] { lay(meshes, *material, *raise, shape); }
        lay(meshes, Material::Land, 0., &local.shape());
        for (part, level) in &wet {
            let out = mesh(meshes, Material::Water);
            for piece in &part.0 {
                let (points, faces) = piece.triangulate();
                for f in faces { out.fan(true, &f.map(|i| points[i as usize]), |p| local.at(p, *level)); }
            }
            // The shore, seen from the water.
            solid::curtain(mesh(meshes, Material::Concrete), local, surface, part, true, |p| [level - 0.3, surface.at(p)]);
        }
        if close {
            solid::curtain(mesh(meshes, Material::Kerb), local, surface, &layers[WALKS].2, false, |p| {
                let h = surface.at(p);
                [h - 0.02, h + RAISED]
            });
        }
    }

    /// Hides what shows between tiles of different levels.
    fn skirt(&self, meshes: &mut Meshes, local: &Local, surface: &Surface, depth: f64) {
        let [lo, hi] = local.bounds;
        let corners = [lo, P::new(hi.x, lo.y), hi, P::new(lo.x, hi.y)];
        let out = mesh(meshes, Material::Land);
        // Just under whatever is drawn there, on either side: a river's steps
        // end on the edge itself, where rounding would choose one.
        let top = |p: P| {
            let beside = [P::new(-0.01, -0.01), P::new(0.01, -0.01), P::new(-0.01, 0.01), P::new(0.01, 0.01)].map(|d| p + d);
            let level = self.environment.water.iter().filter(|w| beside.iter().any(|&q| w.0.contains(q))).map(|w| w.1).fold(f64::INFINITY, f64::min);
            surface.at(p).min(level) - 0.05
        };
        for i in 0..4 {
            out.edge();
            for w in crate::drape::stations(surface, corners[i], corners[(i + 1) % 4]).windows(2) {
                let h = [w[0], w[1]].map(top);
                solid::wall(out, local, [w[0], w[1]], h.map(|h| h - depth), h, 0);
            }
        }
    }

    fn finish<'p>(&self, local: &Local, meshes: Meshes, props: impl Iterator<Item = &'p Prop>, surface: &Surface) -> RenderTile {
        let mut copies: BTreeMap<i32, Vec<Copy>> = BTreeMap::new();
        let walks = self.layers.get(&local.tile).map(|l| &l[WALKS].2);
        for p in props {
            let raise = if walks.is_some_and(|w| w.contains(p.at)) { RAISED } else { 0. };
            copies.entry(p.model as i32).or_default().push(Copy {
                at: local.at(p.at, p.foot.unwrap_or_else(|| surface.at(p.at) + raise)), yaw: (p.yaw * 1000.).round() as i32,
                height: (p.height * 1000.).round() as i32, width: (p.width * 1000.).round() as i32,
            });
        }
        pack(local, meshes, copies)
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
        let paved = [(Material::Paving, &self.roads.sidewalk), (Material::Kerb, &self.roads.island), (Material::Asphalt, &self.roads.asphalt)];
        for (material, shape) in land.chain(paved) {
            out.areas.extend(polygons(&simplified(&shape.and(&area), 0.05)).into_iter().map(|p| proto::Area { material: material as i32, polygon: Some(p) }));
        }
        for p in &self.markings.paint {
            for polygon in polygons(&area.and(&p.polygon.clone().into())) {
                out.paint.push(proto::Paint {
                    material: p.material as i32, kind: p.kind as i32, polygon: Some(polygon), evidence: p.evidence as i32,
                    confidence: percent(p.confidence),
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
                line: Some(Line::new(line.iter().map(|&p| unit(p)))), contact: w.contact, evidence: w.evidence as i32,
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
    pub fn debug(&self, dataset: &[u32]) -> proto::DebugTile {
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
        for (site, c) in self.roads.sites.iter().zip(&self.markings.crossings) { add(site.id, &[c.at], c.evidence, c.confidence); }
        for b in &self.environment.buildings { add(b.id, &b.polygon.rings[0], b.height_evidence, 0.); }
        let notes = self.roads.notes.iter().chain(&self.markings.notes).chain(&self.environment.notes);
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

/// Terrain alone: distant mountains, and the rest of a z12 tile around units.
/// `heights` as [`map_ingest::Relief`].
pub fn relief(tile: TileId, relief: &map_ingest::Relief, cells: usize) -> RenderTile {
    let base = f64::from(relief.heights[relief.heights.len() / 2]).round();
    // Only the tile's own units matter here, so a unit square will do.
    let local = Local { tile, bounds: [P::ZERO, P::ONE], rim: [P::ZERO, P::ONE], base };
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

/// Even, but independent of the unit.
fn scatter((lat, lon): (f64, f64)) -> u64 {
    map_core::Id::derived("thin", lat, lon).number() >> 7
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

    #[test]
    fn slivers_between_paving_close_and_verges_stay() {
        let strip = |from: f64, to: f64| Polygon::rectangle([P::new(0., from), P::new(50., to)]);
        // A road, a sidewalk 0.6 m beside it and another behind a 2 m verge.
        let paved = Shape::union([strip(0., 6.), strip(6.6, 8.6), strip(10.6, 12.6)]);
        let gaps = gaps(&paved, &Shape::default());
        assert!((gaps.area() - 30.).abs() < 1., "{}", gaps.area());
        assert!(gaps.contains(P::new(25., 6.3)) && !gaps.contains(P::new(25., 9.6)));
    }
}
