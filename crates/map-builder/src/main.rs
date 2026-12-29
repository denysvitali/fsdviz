//! `map-builder`: see [`USAGE`] and docs/maps.md.
mod archive;
mod compare;
mod compile;
mod drape;
mod headroom;
mod remote;
mod solid;
mod store;
mod tiles;
mod validate;

use map_format::proto::{Material, RenderTile, SemanticTile, Source};
use map_format::TileId;
use map_ingest::Region;
use std::collections::BTreeMap;
use std::path::PathBuf;
use store::{Result, Store};

const USAGE: &str = "\
map-builder fetch REGION...              download and pin the sources
map-builder build REGION...              compile cached sources, offline
map-builder highways REGION...           check cached highway coverage, seams and grades
  --to FILE                              save the outside edges of one part
map-builder highway-seams FILE...        check joins across all parts of each corridor
map-builder fixture                      build the synthetic town
map-builder validate                     check every object of a channel
map-builder compare REGION LAT,LON,M... --to DIR   audit paint against cached orthophotos
map-builder inspect [Z/X/Y]              list what a channel holds
map-builder merge STORE...               take over the regions of other stores
map-builder point SNAPSHOT               move the channel, also back
map-builder prune KEEP                   drop all but the latest snapshots
map-builder pack --to DIR                write seekable assets into an empty folder
map-builder unpack DIR                   restore a store from release assets
map-builder pull URL --to DIR            copy the --area or --around parts of a
                                         store on the web, for a car
map-builder upload BUCKET[/PREFIX]       put a channel on an S3-compatible host:
                                         AWS_ENDPOINT_URL, AWS_ACCESS_KEY_ID,
                                         AWS_SECRET_ACCESS_KEY, AWS_REGION

REGION is ch-lugano for regions/ch/lugano.toml, or a path. REGION@2/9 is the
second of nine parts, which merge joins again.
  --store DIR      the map store, default maps/ in the cache
  --cache DIR      sources and earlier work, default $FSDVIZ_MAP_CACHE or
                   ~/.cache/fsdviz-maps
  --channel NAME   default rolling
  --drop 'ID ID'   regions that merge leaves out
  --jobs N         threads or connections, default 4
  --area W,S,E,N   degrees, also several times
  --around LAT,LON,KM
  --dry-run        only say what pull or upload would transfer";

struct Options {
    words: Vec<String>,
    store: Store,
    cache: PathBuf,
    channel: String,
    jobs: usize,
    to: Option<Store>,
    areas: Vec<remote::Area>,
    dry: bool,
    drop: Vec<String>,
}

fn options() -> Result<Options> {
    let mut args = std::env::args().skip(1);
    let mut drop: Vec<String> = vec![];
    let (mut words, mut store, mut cache, mut channel, mut jobs) = (vec![], None, None, "rolling".to_string(), 4usize);
    let (mut to, mut areas, mut dry) = (None, vec![], false);
    while let Some(arg) = args.next() {
        let mut value = || args.next().ok_or(format!("{arg} needs a value"));
        match arg.as_str() {
            "--store" => store = Some(PathBuf::from(value()?)),
            "--cache" => cache = Some(PathBuf::from(value()?)),
            "--channel" => channel = value()?,
            "--drop" => drop = value()?.split_whitespace().map(Into::into).collect(),
            "--jobs" => jobs = value()?.parse()?,
            "--to" => to = Some(Store::new(value()?)),
            "--area" | "--around" => areas.push(remote::Area::parse(&arg, &value()?)?),
            "--dry-run" => dry = true,
            "-h" | "--help" => return Err(USAGE.into()),
            a if a.starts_with('-') => return Err(format!("unknown option {a}\n\n{USAGE}").into()),
            _ => words.push(arg),
        }
    }
    let home = || Some(PathBuf::from(std::env::var_os("HOME")?).join(".cache/fsdviz-maps"));
    let cache = cache.or_else(|| std::env::var_os("FSDVIZ_MAP_CACHE").map(PathBuf::from)).or_else(home).ok_or("no --cache")?;
    Ok(Options { words, store: Store::new(store.unwrap_or_else(|| cache.join("maps"))), cache, channel, jobs: jobs.max(1), to, areas, dry, drop })
}

fn regions(names: &[String]) -> Result<Vec<Region>> {
    if names.is_empty() { return Err("which region?".into()); }
    names.iter().map(|name| {
        let (name, part) = match name.rsplit_once('@') {
            Some((name, part)) => (name, Some(part.split_once('/').and_then(|(i, n)| Some((i.parse().ok()?, n.parse().ok()?))).ok_or("a part is REGION@I/N")?)),
            None => (name.as_str(), None),
        };
        let path = match name.split_once('-') {
            Some((country, place)) if !name.contains(['/', '.']) => PathBuf::from(format!("regions/{country}/{place}.toml")),
            _ => PathBuf::from(name),
        };
        let region = Region::read(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        match part {
            Some((i, n)) => region.part(i, n).map_err(Into::into),
            None => Ok(region),
        }
    }).collect()
}

fn current(o: &Options) -> Result<map_format::proto::Snapshot> {
    let channel = o.store.channel(&o.channel)?.ok_or_else(|| format!("no channel {} in {}", o.channel, o.store.root.display()))?;
    println!("{} → {}", o.channel, channel.snapshot);
    o.store.snapshot(&channel.snapshot)
}

fn run() -> Result<()> {
    let o = options()?;
    let (command, rest) = o.words.split_first().ok_or(USAGE)?;
    match command.as_str() {
        "fetch" => {
            for region in regions(rest)? {
                for s in map_ingest::fetch(&region, &o.cache)? { println!("{}: {} {}", region.id, s.id, s.version); }
            }
        }
        "highways" => compile::highways::check(&regions(rest)?, &o.cache, o.jobs, o.to.as_ref().map(|s| s.root.as_path()))?,
        "highway-seams" => compile::highways::parts::check(rest)?,
        "build" => {
            let job = compile::Job { store: &o.store, memory: o.cache.join("built"), threads: o.jobs };
            let mut sources = BTreeMap::new();
            let listed = regions(rest)?.iter().map(|r| job.region(r, &o.cache, &mut sources)).collect::<Result<_>>()?;
            publish(&o, listed, &sources)?;
        }
        "fixture" => {
            let mut inputs = map_core::fixture::town();
            let (mut tiles, report) = compile::unit(&o.store, &mut inputs, &[0], o.jobs)?;
            println!("{report}");
            tiles.extend(compile::surroundings(&o.store, inputs.frame)?);
            tiles.sort_by_key(|t| (t.z, t.x, t.y));
            let job = compile::Job { store: &o.store, memory: o.cache.join("built"), threads: 1 };
            let listed = job.listed("synthetic", "Synthetic town", (47.377, 8.54, 90.), tiles)?;
            let source = Source { id: "synthetic".into(), version: "1".into(), credit: "Made up".into(), license: "CC0-1.0".into(), url: String::new() };
            publish(&o, vec![(listed, vec!["synthetic".into()])], &BTreeMap::from([("synthetic".into(), source)]))?;
        }
        "compare" => {
            let (name, sites) = rest.split_first().ok_or(USAGE)?;
            let region = regions(std::slice::from_ref(name))?.remove(0);
            let out = &o.to.as_ref().ok_or("choose an output folder with --to")?.root;
            if compare::run(&o, &region, name.contains('@'), sites, out)? {
                std::process::exit(2);
            }
        }
        "validate" => {
            let report = validate::check(&o.store, &current(&o)?)?;
            report.print();
            if !report.problems.is_empty() { return Err(format!("{} problems", report.problems.len()).into()); }
        }
        "inspect" => inspect(&o, rest.first())?,
        "merge" => {
            let others: Vec<Store> = rest.iter().map(Store::new).collect();
            let id = o.store.merge(&o.channel, &others, &o.drop)?;
            println!("{id}");
            // Never point readers at something unchecked.
            let report = validate::check(&o.store, &o.store.snapshot(&id)?)?;
            report.print();
            if !report.problems.is_empty() { return Err("not published".into()); }
            o.store.point(&o.channel, &id)?;
        }
        "point" => o.store.point(&o.channel, rest.first().ok_or("which snapshot?")?)?,
        "prune" => println!("{:.1} MB freed", o.store.prune(rest.first().ok_or("keep how many?")?.parse()?)? as f64 / 1e6),
        "pack" => archive::transfer(archive::Direction::Pack, &o.store, &o.to.as_ref().ok_or("where --to?")?.root, &o.channel)?,
        "unpack" => archive::transfer(archive::Direction::Unpack, &o.store, std::path::Path::new(rest.first().ok_or("which folder?")?), &o.channel)?,
        "pull" => remote::pull(rest.first().ok_or("from which address?")?, o.to.as_ref().ok_or("where --to?")?, &o.channel, &o.areas, o.jobs, o.dry)?,
        "upload" => remote::upload(&o.store, &o.channel, rest.first().ok_or("to which bucket?")?, o.jobs, o.dry)?,
        _ => return Err(USAGE.into()),
    }
    Ok(())
}

type Listed = Vec<(map_format::proto::Region, Vec<String>)>;

fn publish(o: &Options, regions: Listed, sources: &BTreeMap<String, Source>) -> Result<()> {
    let id = o.store.put_snapshot(&o.store.assemble(regions, sources)?)?;
    o.store.point(&o.channel, &id)?;
    println!("{} → {id} in {}", o.channel, o.store.root.display());
    Ok(())
}

fn inspect(o: &Options, which: Option<&String>) -> Result<()> {
    let snapshot = current(o)?;
    let tiles = o.store.tiles(&snapshot)?;
    if let Some(which) = which {
        let n: Vec<u32> = which.split('/').map(str::parse).collect::<std::result::Result<_, _>>()?;
        let id = match n[..] { [z, x, y] => TileId::new(u8::try_from(z)?, x, y), _ => None }.ok_or("a tile is Z/X/Y")?;
        let entry = tiles.get(&id).ok_or("no such tile")?;
        let render: RenderTile = o.store.get(entry.render.as_ref().ok_or("no render tile")?)?;
        println!("{id}: {} to {} m", entry.min_cm / 100, entry.max_cm / 100);
        for m in &render.meshes { println!("  {:<12} {:>7} vertices {:>7} triangles", format!("{:?}", Material::try_from(m.material)), m.x.len(), m.indices.len() / 3); }
        for i in &render.instances { println!("  {:<12} {:>7} copies", format!("{:?}", i.model()), i.x.len()); }
        if let Some(s) = &entry.semantic {
            let s: SemanticTile = o.store.get(s)?;
            println!("  {} roads, {} areas, {} paint, {} crossings, {} buildings, {} props", s.roads.len(), s.areas.len(), s.paint.len(), s.crossings.len(), s.buildings.len(), s.props.len());
        }
        return Ok(());
    }
    for r in &snapshot.regions {
        let p = r.start.unwrap_or_default();
        println!("{} ({}) at {:.4}, {:.4}", r.id, r.name, p.latitude, p.longitude);
    }
    for s in &snapshot.sources { println!("  {} {} · {} · {}", s.id, s.version, s.credit, s.license); }
    for z in map_format::LEVELS {
        let level = tiles.iter().filter(|t| t.0.z == z);
        let bytes: u64 = level.clone().flat_map(|t| store::objects(t.1)).map(|o| u64::from(o.size)).sum();
        println!("z{z}: {} tiles, {:.2} MB", level.count(), bytes as f64 / 1e6);
    }
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("{e}");
        std::process::exit(1);
    }
}
