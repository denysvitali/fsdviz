//! Streets from a store of the map platform (docs/maps.md): on the car a
//! folder, on a page whatever serves `__FSDVIZ_MAPS__`. Scenery like the other
//! regional sources. Whatever is wrong with a store, those take over.
use super::TileId;
use crate::scenery::details::{Class, Crossing, Details, Road, Tree};
use crate::scenery::mvt::{ground::{Patch, Surface, TrackBed}, overture, segments, Buildings, Footprint, DEFAULT_HEIGHT};
use crate::scenery::region::{Colour, Fixture, Item, Paint, Region, Wire};
use map_format::object::snapshot_id;
use map_format::proto::{self, Channel, Evidence, Material, Model, Object, Roof, SemanticTile, Snapshot, Structure, TileIndex};
use map_format::{Message, FORMAT, SEMANTIC_EXTENT, SHARD, UNIT};
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::ops::Range;
use std::sync::Arc;

#[cfg(feature = "native")]
pub(in crate::scenery) mod folder;
#[cfg(target_arch = "wasm32")]
pub mod web;

const MAX_CHANNEL: usize = 64 << 10;
const MAX_SNAPSHOT: usize = 16 << 20;
/// Of a decompressed tile. The format allows more than a car should unpack.
const MAX_RAW: u32 = 16 << 20;
const MAX_SHARDS: usize = 4;

// Per tile, as for the other regional vectors.
const PAINT: usize = 1 << 18;
const ROADS: usize = 1 << 17;
const PROPS: usize = 1 << 16;
const WALLS: usize = 1 << 18;
const WIRES: usize = 1 << 15;
const STREETS: [usize; 2] = [1 << 17, 1 << 14];
const COVER: [usize; 2] = [1 << 15, 1 << 12];

pub(super) trait Files {
    /// None when it isn't there or larger.
    async fn get(&self, path: &str, max: usize) -> Option<Vec<u8>>;
}

type Index = BTreeMap<(u32, u32), Object>;

/// One snapshot. It stays the same until the viewer restarts.
pub(super) struct Store<F> {
    files: F,
    shards: Index,
    /// Those read last, latest at the end.
    indices: RefCell<Vec<((u32, u32), Index)>>,
}

impl<F: Files> Store<F> {
    pub async fn open(files: F) -> Option<Self> {
        for channel in ["stable", "rolling"] {
            let Some(bytes) = files.get(&format!("channels/{channel}.pb"), MAX_CHANNEL).await else { continue };
            let Ok(channel) = Channel::decode(&bytes[..]) else { continue };
            for id in std::iter::once(channel.snapshot).chain(channel.previous).take(4) {
                if id.len() != 20 || !id.bytes().all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b)) { continue; }
                let Some(bytes) = files.get(&format!("snapshots/{id}.pb"), MAX_SNAPSHOT).await else { continue };
                if snapshot_id(&bytes) != id { continue; }
                let Ok(snapshot) = Snapshot::decode(&bytes[..]) else { continue };
                if snapshot.format != FORMAT { continue; }
                let shards = snapshot.shards.into_iter().filter_map(|s| Some(((s.x, s.y), s.index?))).collect();
                return Some(Self { files, shards, indices: RefCell::default() });
            }
        }
        None
    }

    async fn object<M: Message + Default>(&self, object: &Object) -> Option<M> {
        if !object.valid() || object.raw > MAX_RAW { return None; }
        let bytes = self.files.get(&object.path(), object.size as usize).await?;
        object.open(&bytes).ok()
    }

    pub async fn read(&self, id: TileId) -> Option<SemanticTile> {
        let key = shard(id);
        let held = |indices: &[((u32, u32), Index)]| indices.iter().find(|i| i.0 == key).map(|i| i.1.get(&(id.x, id.y)).cloned());
        let known = held(&self.indices.borrow());
        let object = match known {
            Some(object) => object,
            None => {
                let index: TileIndex = self.object(self.shards.get(&key)?).await?;
                let tiles = index.tiles.into_iter().filter(|t| t.z == u32::from(UNIT)).filter_map(|t| Some(((t.x, t.y), t.semantic?))).collect();
                let mut indices = self.indices.borrow_mut();
                // Another request may have read it meanwhile.
                indices.retain(|i| i.0 != key);
                if indices.len() == MAX_SHARDS { indices.remove(0); }
                indices.push((key, tiles));
                held(&indices).flatten()
            }
        }?;
        self.object(&object).await.filter(|t: &SemanticTile| (t.x, t.y) == (id.x, id.y))
    }
}

fn shard(id: TileId) -> (u32, u32) {
    let d = id.z.saturating_sub(SHARD);
    (id.x >> d, id.y >> d)
}

type Points = Vec<[f32; 2]>;

/// Of the tile, 0 to 1. None with one outside.
fn unit([x, y]: [i32; 2]) -> Option<[f32; 2]> {
    let edge = SEMANTIC_EXTENT as i32;
    ((0..=edge).contains(&x) && (0..=edge).contains(&y)).then(|| [x, y].map(|v| (f64::from(v) / SEMANTIC_EXTENT) as f32))
}

/// Takes its length off `left`, the points a tile may still have.
fn line(line: &proto::Line, left: &mut usize) -> Option<Points> {
    if line.x.len() != line.y.len() { return None; }
    *left = left.checked_sub(line.x.len())?;
    line.points().map(unit).collect()
}

fn area(ring: &[[f32; 2]]) -> f64 {
    let at = |i: usize| ring[i % ring.len()].map(f64::from);
    (0..ring.len()).map(|i| at(i)[0] * at(i + 1)[1] - at(i + 1)[0] * at(i)[1]).sum()
}

/// Rings with an area: the outline, winding positively, then its holes,
/// which wind the other way.
fn rings(polygon: Option<&proto::Polygon>, left: &mut usize) -> Option<Vec<Points>> {
    let mut out = Vec::new();
    for (i, ring) in polygon?.rings.iter().enumerate() {
        let mut ring = line(ring, left)?;
        ring.dedup();
        if ring.len() > 1 && ring.first() == ring.last() { ring.pop(); }
        let a = if ring.len() < 3 { 0. } else { area(&ring) };
        if a == 0. {
            // Rounded away.
            if i == 0 { break; }
            continue;
        }
        if (a > 0.) != (i == 0) { ring.reverse(); }
        out.push(ring);
    }
    Some(out)
}

/// One ring around it all. It runs to each hole and back on the same line,
/// which has no area.
fn joined(rings: Vec<Points>) -> Option<Points> {
    let mut rings = rings.into_iter();
    let mut out = rings.next()?;
    for hole in rings {
        let from = out[0];
        out.push(from);
        out.extend_from_slice(&hole);
        out.push(hole[0]);
    }
    Some(out)
}

fn surface(material: Material) -> Option<Surface> {
    Some(match material {
        Material::Grass => Surface::Grass,
        Material::Woodland => Surface::Wood,
        Material::Farmland => Surface::Field,
        Material::Sand | Material::Gravel => Surface::Sand,
        Material::Rock => Surface::Rock,
        Material::Water => Surface::Water,
        Material::Pitch => Surface::Pitch,
        Material::Ballast => Surface::Ballast,
        Material::Concrete => Surface::Hard,
        Material::Asphalt => Surface::Carriageway,
        Material::Paving => Surface::Sidewalk,
        Material::Kerb => Surface::TrafficIsland,
        _ => return None,
    })
}

fn rgb(c: u32) -> Option<[u8; 3]> {
    (c != 0).then_some([(c >> 16) as u8, (c >> 8) as u8, c as u8])
}

fn push(points: &mut Points, rings: &mut Vec<Range<usize>>, new: &[Points]) -> Range<usize> {
    let first = rings.len();
    for ring in new {
        let start = points.len();
        points.extend_from_slice(ring);
        rings.push(start..points.len());
    }
    first..rings.len()
}

/// The same as from the other regional vectors. None for a tile that is
/// empty or breaks its own rules: it mustn't hide what else is known.
fn details(tile: &SemanticTile) -> Option<Details> {
    let mut out = Details::default();
    if tile.roads.is_empty() && tile.areas.is_empty() && tile.buildings.is_empty() { return None; }
    let mut left = ROADS;
    for r in &tile.roads {
        let link = r.class.ends_with("_link");
        let class = match r.class.strip_suffix("_link").unwrap_or(&r.class) {
            "road" => Class::Unclassified,
            name => match segments::class(name.as_bytes()) {
                Some(class) => class,
                None => continue,
            },
        };
        let line = line(r.line.as_ref()?, &mut left)?;
        if line.len() < 2 { continue; }
        out.roads.push(Road {
            line, class, width: (r.width_cm as f32 / 100.).min(80.), oneway: r.oneway, link,
            structure: r.structure() != Structure::Ground, roundabout: r.roundabout, unpaved: r.unpaved,
            covered: false, tunnel: r.structure() == Structure::Tunnel,
        });
    }

    let mut paint = Vec::new();
    let mut left = PAINT;
    for p in &tile.paint {
        let colour = match p.material() {
            Material::PaintWhite => Colour::White,
            Material::PaintYellow => Colour::Yellow,
            Material::PaintRed => Colour::Red,
            _ => continue,
        };
        if p.evidence() == Evidence::Procedural { continue; }
        paint.extend(joined(rings(p.polygon.as_ref(), &mut left)?).map(|points| Paint { points, colour }));
    }

    // Streets first and on their own budget, so that a long shore can't
    // displace them.
    let street = |s: Surface| s >= Surface::Hard;
    for (streets, [points, count]) in [(true, STREETS), (false, COVER)] {
        let (points, count) = (out.land.points.len() + points, out.land.rings.len() + count);
        for a in &tile.areas {
            let Some(surface) = surface(a.material()).filter(|s| street(*s) == streets) else { continue };
            let rings = rings(a.polygon.as_ref(), &mut { usize::MAX })?;
            let size: usize = rings.iter().map(Vec::len).sum();
            if rings.is_empty() || out.land.points.len() + size > points || out.land.rings.len() + rings.len() > count { continue; }
            let rings = push(&mut out.land.points, &mut out.land.rings, &rings);
            out.land.patches.push(Patch::new(rings, surface));
        }
    }

    let mut left = ROADS;
    for t in &tile.tracks {
        let line = line(t.line.as_ref()?, &mut left)?;
        let bed = if t.bridge { TrackBed::Bridge } else { TrackBed::Street };
        if (600..=2000).contains(&t.gauge_mm) { out.land.track(line, t.gauge_mm as f32 / 1000., bed, 1.); }
    }

    let mut buildings = Buildings::default();
    let mut left = WALLS;
    for b in &tile.buildings {
        let rings = rings(b.polygon.as_ref(), &mut left)?;
        let metres = |cm: u32| (cm as f32 / 100.).min(1000.);
        let guessed = matches!(b.height_evidence(), Evidence::Unknown | Evidence::Inferred | Evidence::Procedural);
        let height = if b.height_cm == 0 { DEFAULT_HEIGHT + metres(b.min_height_cm) } else { metres(b.height_cm) };
        let min_height = metres(b.min_height_cm);
        if rings.is_empty() || height <= min_height { continue; }
        let rings = push(&mut buildings.points, &mut buildings.rings, &rings);
        buildings.footprints.push(Footprint {
            rings, height, min_height, colour: rgb(b.wall_rgb),
            design: overture::Design {
                usage: overture::usage(b.r#use.as_bytes()),
                roof: match b.roof() {
                    Roof::Flat => overture::Roof::Flat,
                    Roof::Gabled => overture::Roof::Gable,
                    Roof::Hipped | Roof::Pyramidal => overture::Roof::Hip,
                },
                rise: metres(b.roof_height_cm).min(24.),
                roof_colour: rgb(b.roof_rgb),
                floors: b.levels.min(255) as u8,
                height: if guessed && b.levels == 0 || b.height_cm == 0 { overture::Height::Missing } else { overture::Height::Mapped },
                ..Default::default()
            },
        });
    }

    if tile.props.len() + tile.crossings.len() > PROPS { return None; }
    for c in &tile.crossings {
        out.crossings.push(Crossing { at: unit([c.x, c.y])?, zebra: c.zebra, yellow: c.yellow, signals: c.signals, island: c.island });
    }
    let mut furniture = Vec::new();
    for p in &tile.props {
        let at = unit([p.x, p.y])?;
        let height = p.height_mm as f32 / 1000.;
        // Where it faces, east and north.
        let (east, north) = (p.yaw as f32 / 1000.).sin_cos();
        // To its left, along a bench. The seat's back is behind.
        let along = |usual: f32| {
            let half = if (100..=20_000).contains(&p.width_mm) { p.width_mm as f32 / 2000. } else { usual / 2. };
            [-north * half, east * half]
        };
        let made_up = p.evidence() == Evidence::Procedural;
        match p.model() {
            Model::TreeBroadleaf | Model::TreeConifer | Model::TreePalm => {
                out.trees.push(Tree { at, height: if height <= 80. { height } else { 0. }, conifer: p.model() == Model::TreeConifer });
            }
            Model::Lamp if !made_up => {
                out.lamps.push(at);
                // Only a surveyed one stands where the car would see it.
                if p.evidence() == Evidence::Surveyed { furniture.push(Fixture { at, half: [east * 0.09, north * 0.09], kind: Item::Lamp }); }
            }
            Model::Bollard if !made_up => furniture.push(Fixture { at, half: [0., -0.04], kind: Item::Bollard }),
            Model::Bench if !made_up => furniture.push(Fixture { at, half: along(2.), kind: Item::Bench }),
            Model::Railing if !made_up => furniture.push(Fixture { at, half: along(2.1), kind: Item::Railing }),
            Model::BicycleRack if !made_up => furniture.push(Fixture { at, half: along(2.48), kind: Item::Rack }),
            _ => {}
        }
    }
    let mut wires = Vec::new();
    let mut left = WIRES;
    for w in tile.wires.iter().filter(|w| w.evidence() != Evidence::Procedural) {
        let line = line(w.line.as_ref()?, &mut left)?;
        if line.len() != w.height_cm.len() { return None; }
        let highest = if w.contact { 700 } else { 1600 };
        wires.extend(line.windows(2).zip(w.height_cm.windows(2)).filter(|(l, h)| l[0] != l[1] && h.iter().all(|h| (400..=highest).contains(h)))
            .map(|(l, h)| Wire { ends: [l[0], l[1]], heights: [h[0], h[1]].map(|cm| cm as f32 / 100.), contact: w.contact }));
    }
    out.regional = Some(Region { bounds: [[0.; 2], [1.; 2]], paint, furniture, wires, buildings: Some(Arc::new(buildings)) });
    Some(out)
}

#[cfg(test)]
mod tests;
