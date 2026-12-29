//! From a region's cached sources to its tiles. Work whose inputs
//! didn't change comes from an earlier build.
use crate::store::{objects, Result, Store};
use crate::tiles::{self, World};
use map_core::{Inputs, Marking};
use map_format::proto::{Object, Region as Listed, RenderTile, TileEntry, TileIndex};
use map_format::{Message, TileId};
use map_ingest::{Library, Region};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Instant;

pub mod highways;
#[cfg(test)]
mod plazas;

/// Cells along a terrain tile's edge, by level.
const DISTANT: usize = 128;
const FILLER: usize = 64;

pub struct Job<'a> {
    pub store: &'a Store,
    /// Where earlier results are noted.
    pub memory: PathBuf,
    pub threads: usize,
}

#[derive(Clone, Copy)]
enum Task {
    Unit(TileId),
    Relief(TileId, usize),
}

/// Any change to the compiler invalidates what it built.
fn compiler() -> Result<[u8; 32]> {
    Ok(map_format::object::hash(&std::fs::read(std::env::current_exe()?)?))
}

/// Works through a list on several threads. Results keep its order.
fn spread<T: Sync, R: Send>(threads: usize, items: &[T], work: impl Fn(&T) -> Result<R> + Sync) -> Result<Vec<R>> {
    let next = AtomicUsize::new(0);
    let run = || -> Result<Vec<(usize, R)>> {
        let mut done = vec![];
        loop {
            let i = next.fetch_add(1, Ordering::Relaxed);
            let Some(item) = items.get(i) else { return Ok(done) };
            done.push((i, work(item)?));
        }
    };
    let mut all = std::thread::scope(|s| {
        let threads: Vec<_> = (0..threads.clamp(1, items.len().max(1))).map(|_| s.spawn(run)).collect();
        threads.into_iter().map(|t| t.join().map_err(|_| "a worker failed")?).collect::<Result<Vec<_>>>()
    })?.into_iter().flatten().collect::<Vec<_>>();
    all.sort_by_key(|r| r.0);
    Ok(all.into_iter().map(|r| r.1).collect())
}

/// The tiles of one unit: 16 in detail and one from afar.
pub fn unit(store: &Store, inputs: &mut Inputs, dataset: &[u32], threads: usize) -> Result<(Vec<TileEntry>, String)> {
    let mut clock = Instant::now();
    crate::solid::landmarks::Pools::summer(inputs);
    map_ingest::recognize_plazas(inputs);
    let mut lap = || std::mem::replace(&mut clock, Instant::now()).elapsed().as_secs_f32();
    let (roads, mut ground) = map_roads::build(inputs);
    let t_roads = lap();
    let markings = map_markings::build(inputs, &roads);
    let t_paint = lap();
    let anchors = crate::solid::landmarks::Landmarks::anchors(&inputs.frame);
    let mut environment = map_environment::build_with_anchors(inputs, &roads, &mut ground, &markings.paint, &anchors);
    let t_env = lap();
    // A barrier node lies in a lane, the cabin beside it. Count the
    // source id just once even though the cabin consists of several solids.
    let mut booths = 0;
    let mut inferred = 0;
    let mut placed = 0;
    for f in inputs.features.iter().filter(|f| f.toll_stop()) {
        let map_core::Geometry::Point(p) = f.geometry else { continue };
        if !inputs.frame.fraction(p).iter().all(|v| (0. ..1.).contains(v)) { continue; }
        booths += 1;
        inferred += usize::from(f.evidence == map_core::Evidence::Inferred);
        if environment.platforms.iter().any(|part| part.id == f.id) {
            placed += 1;
        } else {
            let text = format!("no cabin placed at {}", f.id.describe());
            eprintln!("{}: {text}", inputs.frame.tile);
            environment.notes.push(map_core::Note { at: p, stage: "toll", text });
        }
    }
    let world = World::new(inputs, &roads, &ground, &markings, &mut environment);
    for name in world.landmarks.names().chain(world.pools.names()).chain(world.pitches.names()).chain(world.grounds.names()) {
        eprintln!("{}: {name}", inputs.frame.tile);
    }
    for n in world.environment.notes.iter().filter(|n| n.stage == crate::solid::landmarks::STAGE) {
        eprintln!("{}: {}", inputs.frame.tile, n.text);
    }
    let entry = |tile: RenderTile| -> Result<TileEntry> {
        let [min_cm, max_cm] = tiles::range(&tile);
        Ok(TileEntry { z: tile.z, x: tile.x, y: tile.y, render: Some(store.put(&tile)?), min_cm, max_cm, ..Default::default() })
    };
    let id = inputs.frame.tile;
    let all: Vec<TileId> = [id].into_iter().chain(id.descendants(16)).collect();
    let made = spread(threads, &all, |&t| {
        let tile = if t == id { world.overview() } else { world.detail(t) };
        let flaws = if t == id { vec![] } else { world.headroom(t, &tile) };
        Ok((entry(tile)?, flaws))
    })?;
    let (mut out, flaws): (Vec<_>, Vec<_>) = made.into_iter().unzip();
    let flaws = flaws.concat();
    (out[0].semantic, out[0].debug) = (Some(store.put(&world.semantic())?), Some(store.put(&world.debug(dataset, &flaws))?));
    let [measured, zebras] = world.zebras();
    let report = format!(
        "{id}: {} roads, {zebras} zebras ({measured} measured), {} lane lines, {} buildings, {} props, {placed}/{booths} toll nodes with cabins ({inferred} inferred nodes), {} road surface or headroom issues · roads {t_roads:.1} s, paint {t_paint:.1} s, environment {t_env:.1} s, tiles {:.1} s",
        roads.roads.len(), world.marks(Marking::Lane), world.environment.buildings.len(), world.environment.props.len(), flaws.len(), lap(),
    );
    Ok((out, report))
}

fn terrain(store: &Store, tile: TileId, heights: &map_ingest::Relief, cells: usize) -> Result<TileEntry> {
    let tile = tiles::relief(tile, heights, cells);
    let [min_cm, max_cm] = tiles::range(&tile);
    Ok(TileEntry { z: tile.z, x: tile.x, y: tile.y, render: Some(store.put(&tile)?), min_cm, max_cm, ..Default::default() })
}

/// The hills around the synthetic town, up to its z12 tile.
pub fn surroundings(store: &Store, frame: map_core::Frame) -> Result<Vec<TileEntry>> {
    let far = frame.tile.ancestor(12);
    let others = far.descendants(14).filter(|t| *t != frame.tile).map(|t| (t, FILLER));
    others.chain([(far, DISTANT)]).map(|(tile, cells)| {
        let nodes = (0..=cells).flat_map(|y| (0..=cells).map(move |x| [x, y].map(|v| v as f64 / cells as f64)));
        let heights = nodes.map(|[u, v]| {
            let (lat, lon) = tile.at(u, v);
            map_core::fixture::height(frame.project(lat.to_degrees(), lon.to_degrees())) as f32
        }).collect();
        terrain(store, tile, &map_ingest::Relief { heights, rgb: vec![] }, cells)
    }).collect()
}

impl Job<'_> {
    /// The region's entry for a snapshot and its sources.
    pub fn region(&self, region: &Region, cache: &Path, sources: &mut BTreeMap<String, map_format::proto::Source>) -> Result<(Listed, Vec<String>)> {
        let library = Library::open(region, cache)?;
        let mut ids = vec![];
        for s in library.sources() {
            sources.insert(s.id.clone(), map_format::proto::Source {
                id: s.id.clone(), version: s.version.clone(), credit: s.credit.clone(), license: s.license.clone(), url: s.url.clone(),
            });
            ids.push(s.id.clone());
        }
        for s in crate::solid::landmarks::Landmarks::sources(library.units()) {
            ids.push(s.id.clone());
            sources.insert(s.id.clone(), s);
        }
        ids.sort();
        ids.dedup();
        let units: BTreeSet<TileId> = library.units().iter().copied().collect();
        let mut tasks: Vec<Task> = units.iter().map(|&u| Task::Unit(u)).collect();
        for &far in library.backdrop() {
            tasks.push(Task::Relief(far, DISTANT));
            // A tile only gives way to its children once it has all of them.
            if units.iter().any(|u| u.ancestor(far.z) == far) {
                tasks.extend(far.descendants(14).filter(|t| !units.contains(t)).map(|t| Task::Relief(t, FILLER)));
            }
        }
        let compiler = compiler()?;
        let work = |task: &Task, threads: usize| -> Result<(Vec<TileEntry>, bool)> {
            let (kind, tile, inputs) = match *task {
                Task::Unit(t) => (0, t, library.digest(t)?),
                Task::Relief(t, cells) => (cells as u8, t, library.relief_digest(t)?),
            };
            // Debug tiles point into the region's list of sources.
            let mut key = Sha256::new();
            key.update(compiler);
            if kind == 0 { crate::solid::landmarks::digest(&map_core::Frame::new(tile), &mut key); }
            key.update([kind, tile.z]);
            key.update(tile.x.to_le_bytes());
            key.update(tile.y.to_le_bytes());
            key.update(inputs);
            key.update(ids.join("\n"));
            let note = self.memory.join(format!("{}.pb", map_format::object::hex(&key.finalize()[..16])));
            let old = std::fs::read(&note).ok().and_then(|b| TileIndex::decode(&b[..]).ok())
                .filter(|i| i.tiles.iter().flat_map(objects).all(|o| self.store.has(o)));
            if let Some(index) = old { return Ok((index.tiles, true)); }
            let tiles = match *task {
                Task::Unit(t) => {
                    let start = Instant::now();
                    let mut inputs = library.inputs(t)?;
                    let read = start.elapsed().as_secs_f32();
                    let dataset: Vec<u32> = inputs.sources.iter().map(|s| ids.iter().position(|i| i == s).unwrap_or_default() as u32).collect();
                    let (tiles, report) = unit(self.store, &mut inputs, &dataset, threads)?;
                    println!("{report}, inputs {read:.1} s");
                    tiles
                }
                Task::Relief(t, cells) => library.relief(t, cells)?.map(|r| terrain(self.store, t, &r, cells)).transpose()?.into_iter().collect(),
            };
            std::fs::create_dir_all(&self.memory)?;
            std::fs::write(&note, TileIndex { tiles: tiles.clone() }.encode_to_vec())?;
            Ok((tiles, false))
        };
        // A unit's sources fill the memory, so units take turns and share
        // out their tiles.
        let (streets, hills) = tasks.split_at(units.len());
        let mut results = streets.iter().map(|t| work(t, self.threads)).collect::<Result<Vec<_>>>()?;
        results.extend(spread(self.threads, hills, |t| work(t, 1))?);
        let reused = results.iter().filter(|r| r.1).count();
        let mut tiles: Vec<TileEntry> = results.into_iter().flat_map(|r| r.0).collect();
        tiles.sort_by_key(|t| (t.z, t.x, t.y));
        println!("{}: {} units, {} terrain tiles, {reused} of {} tasks unchanged", region.id, units.len(), tasks.len() - units.len(), tasks.len());
        Ok((self.listed(region.id.split('.').next().unwrap_or_default(), &region.name, region.start, tiles)?, ids))
    }

    pub fn listed(&self, id: &str, name: &str, start: (f64, f64, f32), tiles: Vec<TileEntry>) -> Result<Listed> {
        let index: Object = self.store.put(&TileIndex { tiles })?;
        Ok(Listed {
            id: id.into(), name: name.into(), units: vec![], index: Some(index), sources: vec![],
            start: Some(map_format::proto::Place { latitude: start.0, longitude: start.1, heading: start.2 }),
        })
    }
}
