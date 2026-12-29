use crate::areas::{self, Item};
use crate::{border, spans};
use crate::cache::{hash, hex, Check, Lock, Store};
use crate::dem::{self, Layer};
use crate::osm::{self, Extract};
use crate::photo::{self, Provider};
use crate::scan;
use crate::{Error, PhotoSource, Region, Relief, SourceInfo, SurveySource};
use map_core::{Evidence, Feature, Frame, Geometry, Inputs, Structure, MARGIN, P};
use map_format::{geo, TileId, UNIT};
use md5::Md5;
use rayon::prelude::*;
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

/// Raise it when the same files give different inputs than before.
const VERSION: u32 = 19;
/// Raise it when an [`Extract`] holds something else than before.
const EXTRACT: u32 = 8;
/// The coarsest tiles that viewers draw.
const BACKDROP: u8 = 12;
/// Downloads at a time.
const CONNECTIONS: usize = 6;

/// Of all that decides which files a region needs.
fn config(region: &Region) -> String {
    let Region { id, name: _, country: _, start: _, units, backdrop, osm, photo, plaza_photo_bbox, survey, scan, neighbour, part, corridor: _ } = region;
    // A local file is locked under its name. The path from the process
    // to the checkout can differ between fetch and the offline build.
    let mut photo = photo.clone();
    let mut survey = survey.clone();
    for source in &mut photo {
        if let PhotoSource::File(f) = source { f.path = f.cached("photo").into(); }
    }
    for source in &mut survey {
        if let SurveySource::File(f) = source { f.path = f.cached("survey").into(); }
    }
    let scope = match plaza_photo_bbox {
        None => String::new(),
        Some(crate::PlazaBounds::All(area)) => format!(" plazas {area:?}"),
        Some(crate::PlazaBounds::BySource(areas)) => format!(" plazas {areas:?}"),
    };
    hex(&Sha256::digest(format!("{VERSION} {EXTRACT} {id} {units:?} {backdrop} {osm:?} {photo:?} {survey:?} {scan:?} {neighbour:?} {part:?}{scope}")))
}

/// Restoring the cached copy alone would ignore edits to a local survey.
/// Only fetch needs the originals. Build can use the locked files offline.
fn originals_match(region: &Region, lock: &Lock) -> bool {
    let matches = |f: &crate::LocalFile, folder| lock.files.get(&f.cached(folder))
        .is_some_and(|entry| hash::<Sha256>(&f.path).is_ok_and(|h| h.0 == entry.sha256));
    region.photo.iter().all(|s| match s { PhotoSource::File(f) => matches(f, "photo"), _ => true })
        && region.survey.iter().all(|s| match s { SurveySource::File(f) => matches(f, "survey"), _ => true })
}

/// Downloads what is missing and locks it. Repeating it verifies the files.
/// Sources a region can do without are left out if they fail, with a word on
/// stderr, and tried again the next time.
pub fn fetch(region: &Region, cache: &Path) -> Result<Vec<SourceInfo>, Error> {
    if region.corridor && region.units.len() > 64 {
        return Err(Error(format!("{}: fetch the corridor in parts (REGION@I/N) to bound the OSM extract", region.id)));
    }
    let pool = rayon::ThreadPoolBuilder::new().num_threads(CONNECTIONS).build().map_err(Error::at(cache))?;
    pool.install(|| {
        let path = Lock::path(cache, &region.id);
        let mut catalogue = crate::stac::Catalogue::new();
        if let Some(lock) = Lock::read(&path).ok().filter(|l| l.config == config(region) && originals_match(region, l)) {
            if lock.missing.is_empty() && restore(&lock, cache)? { return Ok(lock.sources); }
            catalogue = lock.catalogue;
        }
        let lock = resolve(region, cache, catalogue)?;
        lock.write(&path)?;
        Ok(lock.sources)
    })
}

/// Brings back the files of a lock, exactly. False if one was made here.
fn restore(lock: &Lock, cache: &Path) -> Result<bool, Error> {
    let store = Store::new(cache);
    lock.files.par_iter().map(|(path, entry)| {
        if entry.url.is_empty() {
            return Ok(hash::<Sha256>(&cache.join(path)).is_ok_and(|h| h.0 == entry.sha256));
        }
        let found = store.get(path, &entry.url, Check::Sha256(&entry.sha256)).map_err(|e| {
            Error(format!("{e}. If it was published anew, delete {}", cache.join("regions").display()))
        })?;
        if found { Ok(true) } else { Err(Error(format!("{} is gone from {}", path, entry.url))) }
    }).try_reduce(|| true, |a, b| Ok(a && b))
}

/// The region with those of its units that have a public road at home. The
/// others are drawn as plain terrain.
fn settled(region: &Region, items: &[Item]) -> Region {
    const PUBLIC: [&str; 9] = ["motorway", "trunk", "primary", "secondary", "tertiary", "unclassified", "residential", "living_street", "road"];
    let mut seen = BTreeSet::new();
    for item in items {
        let areas::Shape::Line(line) = &item.shape else { continue };
        if !item.tags.get("highway").is_some_and(|h| PUBLIC.contains(&h.trim_end_matches("_link"))) { continue; }
        // Long bridges and tunnels can cross a whole unit without a node.
        // Even a short segment can clip the corner of a third unit.
        let mut previous: Option<(TileId, P)> = None;
        for &(_, [lat, lon]) in line {
            let p = P::from(geo::mercator(lat.to_radians(), lon.to_radians(), UNIT));
            let tile = TileId { z: UNIT, x: p.x as u32, y: p.y as u32 };
            if let Some((old, q)) = previous {
                if tile != old {
                    for x in old.x.min(tile.x)..=old.x.max(tile.x) {
                        for y in old.y.min(tile.y)..=old.y.max(tile.y) {
                            let centre = P::new(f64::from(x), f64::from(y)) + 0.5;
                            if areas::crosses(q - centre, p - centre, 0.5) {
                                seen.insert(TileId { z: UNIT, x, y });
                            }
                        }
                    }
                }
            } else {
                seen.insert(tile);
            }
            previous = Some((tile, p));
        }
    }
    let home = |unit: &TileId| {
        if region.neighbour.is_none() { return true; }
        let frame = Frame::new(*unit);
        let own = map_core::Polygon::rectangle(frame.bounds(*unit)).into();
        let swiss = border::abroad(&frame).and(&own).area() < 0.98 * frame.side * frame.side;
        if region.country == map_core::Country::CH { swiss } else { !swiss }
    };
    let units: Vec<_> = region.units.iter().filter(|u| seen.contains(u)).filter(|u| home(u)).copied().collect();
    // By column, so that a part shares its photo and laser sheets.
    let units = region.part.map_or(units.clone(), |(i, n)| units[units.len() * (i - 1) / n..units.len() * i / n].to_vec());
    Region { units, ..region.clone() }
}

/// Plan with the pinned road extract alone. The same decision is
/// reproducible offline, including parts without a single plaza.
fn photo_plan(region: &Region, items: &[Item]) -> Vec<photo::Targets> {
    if region.photo.is_empty() { return vec![]; }
    region.units.iter().filter_map(|&u| {
        let frame = Frame::new(u);
        let features: Vec<_> = items.iter().filter_map(|i| i.feature(&frame, 0, Evidence::Mapped)).collect();
        let wanted = photo::roads(&frame, &features, region.plaza_photo_bbox.as_ref());
        (region.plaza_photo_bbox.is_none() || !wanted.is_empty()).then_some((frame, wanted))
    }).collect()
}

fn scoped_targets(region: &Region, source: &PhotoSource, mut units: Vec<photo::Targets>) -> Vec<photo::Targets> {
    if let (Some(bounds @ crate::PlazaBounds::BySource(_)), PhotoSource::Named(name)) = (&region.plaza_photo_bbox, source) {
        units.retain_mut(|(frame, targets)| {
            targets.retain(|&(p, _)| {
                let (lat, lon) = frame.unproject(p);
                bounds.covers(Some(name), lat, lon)
            });
            !targets.is_empty()
        });
    }
    units
}

fn resolve(region: &Region, cache: &Path, mut catalogue: crate::stac::Catalogue) -> Result<Lock, Error> {
    let mut index = crate::stac::Index::new(&mut catalogue);
    let store = Store::new(cache);
    let extract = fetch_osm(region, &store)?;
    let (items, _) = extract.items();
    let config = config(region);
    let local = settled(region, &items);
    if region.corridor && local.units != region.units {
        return Err(Error(format!("{}: a corridor unit lost its road, regenerate the columns", region.id)));
    }
    let region = &local;
    let osm_version = region.osm.iter()
        .map(|s| s.url.rsplit('/').next().unwrap_or_default().trim_end_matches(".osm.pbf"))
        .collect::<Vec<_>>().join(", ");
    let mut sources = vec![
        SourceInfo {
            id: "osm".into(), version: osm_version,
            credit: "© OpenStreetMap contributors".into(), license: "https://opendatacommons.org/licenses/odbl/".into(), url: region.osm[0].url.clone(),
        },
        mapterhorn("terrain", "https://mapterhorn.com/attribution"),
    ];
    let mut missing = vec![];
    let mut optional = |id: &str, result: Result<SourceInfo, Error>| match result {
        Ok(info) => Some(info),
        Err(e) => {
            eprintln!("Without {id}: {e}");
            missing.push(id.to_owned());
            None
        }
    };
    let far: BTreeSet<TileId> = distant(region).into_iter().flat_map(dem::relief_tiles).collect();
    let mut near: BTreeSet<TileId> = region.units.iter().flat_map(|u| dem::terrain_tiles(*u)).collect();
    near.extend(spans::runs(&items).into_iter().flat_map(|r| r.ends.into_iter().flatten()).flat_map(dem::point_tiles));
    Layer::Terrain.fetch(&store, &near.union(&far).copied().collect())?;
    sources.extend(optional("imagery", Layer::Imagery.fetch(&store, &far).map(|()| mapterhorn("imagery", "https://mapterhorn.com/attribution"))));
    let units = photo_plan(region, &items);
    // Kerbs and paint must survive a refresh. A failed download leaves the
    // previous lock in place and lets the caller retry. Secondary providers
    // only fetch where earlier ones left road points uncovered.
    let mut fetched_photos: Vec<(u32, Provider)> = vec![];
    for (i, source) in region.photo.iter().enumerate() {
        let mut wanted = scoped_targets(region, source, units.clone());
        if !fetched_photos.is_empty() && !wanted.is_empty() {
            wanted = photo::needed(cache, &store.snapshot(), wanted, &fetched_photos)?;
        }
        if (i > 0 || region.plaza_photo_bbox.is_some()) && wanted.is_empty() { continue; }
        let (info, provider) = match source {
            crate::PhotoSource::Named(id) => {
                let provider = Provider::named(id)?.scoped(region.plaza_photo_bbox.as_ref());
                (provider.fetch(&store, &wanted, &mut index)?, provider)
            }
            // The user's own file must be there.
            crate::PhotoSource::File(file) => (photo::adopt(&store, file, "photo")?, Provider::local(cache, file)?),
        };
        fetched_photos.push((sources.len() as u32, provider));
        sources.push(info);
    }
    for source in &region.survey {
        match source {
            crate::SurveySource::Named(id) if id.starts_with("gwr-") => sources.extend(optional(id, source.fetch(&store, &region.id, &region.units))),
            _ => sources.push(source.fetch(&store, &region.id, &region.units)?),
        }
    }
    for id in &region.scan { sources.extend(optional(id, scan::fetch(&store, &region.id, &region.units, &items, &mut index))); }
    let files = store.files();
    // Its tiles have no version: say which these are.
    for source in &mut sources {
        let prefix = format!("{}/", source.id);
        if source.version.is_empty() {
            let mut all = Sha256::new();
            files.iter().filter(|f| f.0.starts_with(&prefix) || f.0.starts_with(&format!("photo/{prefix}"))).for_each(|f| all.update(&f.1.sha256));
            source.version = hex(&all.finalize()[..6]);
        }
    }
    Ok(Lock { config, sources, files, missing, catalogue })
}

fn mapterhorn(id: &str, license: &str) -> SourceInfo {
    let credit = if id == "terrain" { "Mapterhorn, from national terrain models" } else { "Mapterhorn, from national aerial photos and satellites" };
    SourceInfo { id: id.into(), version: String::new(), credit: credit.into(), license: license.into(), url: "https://mapterhorn.com".into() }
}

fn extract_path(region: &Region) -> String {
    let md5s: Vec<_> = region.osm.iter().map(|s| s.md5.as_str()).collect();
    let key = Sha256::digest(format!("{EXTRACT} {} {:?}", md5s.join(" "), region.units));
    format!("regions/{}/osm-{}.gz", region.id, hex(&key[..6]))
}

/// The country's file is only needed for the first extract of a region.
fn fetch_osm(region: &Region, store: &Store) -> Result<Extract, Error> {
    let path = extract_path(region);
    let full = store.root.join(&path);
    if let Ok(extract) = Extract::read(&full) {
        store.made(&path)?;
        return Ok(extract);
    }
    let bounds = |margin| region.units.iter().map(|unit| {
        let frame = Frame::new(*unit);
        // A metre more, for rounding.
        let reach = P::splat(frame.side / 2. + margin + 1.);
        let ((s, w), (n, e)) = (frame.unproject(-reach), frame.unproject(reach));
        [w, s, e, n]
    }).collect::<Vec<_>>();
    let (local, terrain) = (bounds(MARGIN), bounds(MARGIN + dem::APRON));
    let mut extracts = Vec::with_capacity(region.osm.len());
    for source in &region.osm {
        let url = &source.url;
        let pbf = store.root.join("osm").join(url.rsplit('/').next().unwrap_or_default());
        let mut md5 = hash::<Md5>(&pbf).ok().map(|h| h.0);
        if md5.as_ref() != Some(&source.md5) {
            md5 = store.download::<Md5>(&pbf, url, Check::Starts(&[0, 0, 0]))?.map(|h| h.0);
        }
        match md5 {
            Some(md5) if md5 == source.md5 => {}
            Some(md5) => return Err(Error(format!("{url}: MD5 is {md5} instead of {}", source.md5))),
            None => return Err(Error(format!("{url}: not found. Old extracts are deleted: pin a newer one"))),
        }
        extracts.push(osm::extract(&pbf, &local, &terrain)?);
    }
    let extract = Extract::merge(extracts);
    extract.write(&full)?;
    store.made(&path)?;
    Ok(extract)
}

/// Kilometres between two tiles, on a sphere flat enough for it.
fn apart(a: TileId, b: TileId) -> f64 {
    let ((n1, w1), (s1, e1)) = (a.at(0., 0.), a.at(1., 1.));
    let ((n2, w2), (s2, e2)) = (b.at(0., 0.), b.at(1., 1.));
    let gap = |a: f64, b: f64| a.max(b).max(0.);
    let (y, x) = (gap(s1 - n2, s2 - n1), gap(w1 - e2, w2 - e1) * ((n1 + n2) / 2.).cos());
    6371. * x.hypot(y)
}

fn backdrop(region: &Region) -> Vec<TileId> {
    let mut out = BTreeSet::new();
    for unit in &region.units {
        let (lat, lon) = unit.at(0.5, 0.5);
        // Generous: exact below.
        let angle = (region.backdrop + 10.) / 6371.;
        let (lo, hi) = (geo::mercator(lat + angle, lon - angle / lat.cos(), BACKDROP), geo::mercator(lat - angle, lon + angle / lat.cos(), BACKDROP));
        for x in lo[0] as u32..=hi[0] as u32 {
            for y in lo[1] as u32..=hi[1] as u32 {
                let Some(tile) = TileId::new(BACKDROP, x, y) else { continue };
                if unit.ancestor(BACKDROP) == tile || apart(*unit, tile) <= region.backdrop { out.insert(tile); }
            }
        }
    }
    out.into_iter().collect()
}

/// Tiles that relief may be asked for: the backdrop, and the finer ones in
/// each of its tiles that contains a unit.
fn distant(region: &Region) -> BTreeSet<TileId> {
    let around: BTreeSet<_> = region.units.iter().map(|u| u.ancestor(BACKDROP)).collect();
    backdrop(region).into_iter().chain(around.into_iter().flat_map(|t| t.descendants(UNIT))).collect()
}

/// A region's cached sources.
pub struct Library {
    region: Region,
    cache: PathBuf,
    lock: Lock,
    /// By source, sorted by id, each id once.
    items: Vec<(u32, Evidence, Item)>,
    /// Motorway bridges and tunnels by shared OSM node, including ramp splits.
    spans: BTreeMap<u64, Vec<usize>>,
    /// Ground motorway ways that meet at a node.
    branches: BTreeMap<u64, Vec<usize>>,
    deck_heights: BTreeMap<(Structure, u64), f64>,
    photos: Vec<(u32, Provider)>,
    backdrop: Vec<TileId>,
    distant: BTreeSet<TileId>,
}

impl Library {
    /// Never touches the network: run [`fetch`] before.
    pub fn open(region: &Region, cache: &Path) -> Result<Self, Error> {
        let path = Lock::path(cache, &region.id);
        let lock = Lock::read(&path).map_err(|e| Error(format!("{e}. Fetch {} first", region.id)))?;
        if lock.config != config(region) { return Err(Error(format!("{} has changed. Fetch it again", region.id))); }
        for (file, entry) in &lock.files {
            if std::fs::metadata(cache.join(file)).map(|m| m.len()).ok() != Some(entry.bytes) {
                return Err(Error(format!("{file} is missing or damaged. Fetch {} again", region.id)));
            }
        }
        let source = |id: &str| lock.sources.iter().position(|s| s.id == id).map(|i| i as u32);
        let (found, broken) = Extract::read(&cache.join(extract_path(region)))?.items();
        let deck_heights = spans::profiles(&found, cache, &lock)?;
        if broken > 0 { eprintln!("{}: {broken} multipolygons aren't closed or reach beyond the extract", region.id); }
        let region = &settled(region, &found);
        let mut photos = vec![];
        for (i, photo) in region.photo.iter().enumerate() {
            let id = match photo { PhotoSource::Named(id) => id.clone(), PhotoSource::File(f) => f.id()? };
            let Some(source) = source(&id) else {
                let unused = if region.plaza_photo_bbox.is_some() {
                    let targets = scoped_targets(region, photo, photo_plan(region, &found));
                    photo::needed(cache, &lock.files, targets, &photos)?.is_empty()
                } else { i > 0 };
                if unused && !lock.missing.contains(&id) { continue; }
                return Err(Error(format!("{}: missing aerial photos {id}", region.id)));
            };
            photos.push((source, Provider::read(cache, photo)?.scoped(region.plaza_photo_bbox.as_ref())));
        }
        let mut items: Vec<_> = found.into_iter().map(|i| (0, Evidence::Mapped, i)).collect();
        for survey in &region.survey {
            let id = match survey { crate::SurveySource::Named(id) => id.clone(), crate::SurveySource::File(f) => f.id()? };
            let Some(source) = source(&id) else {
                if id.starts_with("gwr-") { continue; }
                return Err(Error(format!("{}: missing survey {id}", region.id)));
            };
            items.extend(survey.items(cache, &region.id)?.into_iter().map(|i| (source, Evidence::Surveyed, i)));
        }
        for id in &region.scan {
            let Some(source) = source(id) else { continue };
            scan::roofs::attach(cache, &region.id, items.iter_mut().map(|i| &mut i.2))?;
            items.extend(scan::items(cache, &region.id, &region.units)?.into_iter().map(|i| (source, Evidence::Measured, i)));
        }
        items.sort_by_key(|i| i.2.id);
        items.dedup_by_key(|i| i.2.id);
        let mut spans = BTreeMap::<u64, Vec<usize>>::new();
        let mut branches = BTreeMap::<u64, Vec<usize>>::new();
        for (i, (source, _, item)) in items.iter().enumerate() {
            let areas::Shape::Line(line) = &item.shape else { continue };
            if *source != 0 || !item.tags.get("highway").is_some_and(|v| spans::motorway(v)) { continue; }
            let index = if spans::structure(&item.tags).is_some() { &mut spans } else { &mut branches };
            for &(node, _) in line { index.entry(node).or_default().push(i); }
        }
        branches.retain(|_, ways| ways.len() > 1);
        Ok(Self { region: region.clone(), cache: cache.into(), lock, items, spans, branches, deck_heights, photos, backdrop: backdrop(region), distant: distant(region) })
    }

    /// Those of the region's units that have streets.
    pub fn units(&self) -> &[TileId] {
        &self.region.units
    }

    /// In the order that [`Inputs::sources`] has.
    pub fn sources(&self) -> &[SourceInfo] {
        &self.lock.sources
    }

    /// Optional sources that the last fetch couldn't get.
    pub fn missing(&self) -> &[String] {
        &self.lock.missing
    }

    fn features(&self, unit: TileId) -> Result<(Frame, Vec<Feature>), Error> {
        if !self.region.units.contains(&unit) { return Err(Error(format!("{unit} isn't in {}", self.region.id))); }
        let frame = Frame::new(unit);
        let mut features: Vec<_> = self.items.par_iter().filter_map(|(source, evidence, item)| item.feature(&frame, *source, *evidence)).collect();
        self.approaches(&frame, &mut features);
        Ok((frame, features))
    }

    /// A portal, abutment or fork can set the grade of the whole approach
    /// back across the edge. Only follow shared nodes covered by terrain.
    fn approaches(&self, frame: &Frame, features: &mut Vec<Feature>) {
        if self.spans.is_empty() && self.branches.is_empty() { return; }
        let reach = frame.side / 2. + MARGIN;
        let apron = |p: P| {
            let offset = p.abs().max_element() - reach;
            offset > 0. && offset <= dem::APRON
        };
        let mut extra = BTreeSet::<usize>::new();
        let mut first_leg = BTreeSet::new();
        let mut todo = Vec::new();
        for f in features.iter() {
            let Geometry::Line(line) = &f.geometry else { continue };
            if f.source != 0 || !f.tag("highway").is_some_and(spans::motorway) { continue; }
            if spans::structure(&f.tags).is_some() { continue; }
            // A third arm can attach to two ways or to the middle of one.
            for &(node, p) in line.windows(2).flatten() {
                if !apron(p) { continue; }
                if let Some(spans) = self.spans.get(&node) {
                    extra.extend(spans);
                } else if self.branches.contains_key(&node) && !first_leg.insert(node) {
                    todo.push(node);
                }
            }
        }
        let local = |i: usize| features.binary_search_by_key(&self.items[i].2.id, |f| f.id).is_ok();
        let mut visited = BTreeSet::new();
        while let Some(node) = todo.pop() {
            if !visited.insert(node) { continue; }
            // Follow only the missing ground arm through its way splits.
            // Stop at a selected span, even when a larger extract happens
            // to know about more spans further along the road.
            if self.spans.get(&node).is_some_and(|ways| ways.iter().any(|&i| local(i) || extra.contains(&i))) { continue; }
            for &i in self.branches.get(&node).into_iter().flatten() {
                if local(i) || !extra.insert(i) { continue; }
                let areas::Shape::Line(line) = &self.items[i].2.shape else { continue };
                for &(n, [lat, lon]) in line {
                    if self.branches.contains_key(&n) && apron(frame.project(lat, lon)) { todo.push(n); }
                }
            }
        }
        extra.retain(|&i| !local(i));
        if extra.is_empty() { return; }
        features.extend(extra.into_iter().filter_map(|i| {
            let (source, evidence, item) = &self.items[i];
            item.with_margin(frame, *source, *evidence, MARGIN + dem::APRON)
        }));
        features.sort_by_key(|f| f.id);
    }

    fn deck_heights(&self, features: &[Feature]) -> BTreeMap<(Structure, u64), f64> {
        if self.deck_heights.is_empty() { return BTreeMap::new(); }
        features.iter().filter_map(|f| {
            let Geometry::Line(nodes) = &f.geometry else { return None };
            if f.tag("tunnel").is_none() && f.tag("bridge").is_none() { return None; }
            let kind = spans::structure(&f.tags)?;
            Some(nodes.iter().map(move |&(node, _)| (kind, node)))
        }).flatten().filter_map(|key| Some((key, *self.deck_heights.get(&key)?))).collect()
    }

    pub fn inputs(&self, unit: TileId) -> Result<Inputs, Error> {
        let (frame, features) = self.features(unit)?;
        let photo = if self.photos.is_empty() { None } else {
            let wanted = photo::roads(&frame, &features, self.region.plaza_photo_bbox.as_ref());
            photo::load(&self.cache, &self.lock.files, &frame, &wanted, &self.photos)?
        };
        let borders = self.region.neighbour.map(|n| {
            (n, if self.region.country == map_core::Country::CH { border::outside(&frame) } else { border::inside(&frame) })
        }).into_iter().collect();
        Ok(Inputs {
            deck_heights: self.deck_heights(&features),
            frame, country: self.region.country, borders, features, photo,
            terrain: dem::terrain(&self.cache, &self.lock.files, unit)?,
            sources: self.lock.sources.iter().map(|s| s.id.clone()).collect(),
        })
    }

    /// Changes whenever [`inputs`](Self::inputs) may, for much less work. The
    /// same in another region with the same sources.
    pub fn digest(&self, unit: TileId) -> Result<[u8; 32], Error> {
        let (frame, features) = self.features(unit)?;
        let mut all = Sha256::new();
        all.update(format!("{VERSION} {unit} {:?} ", self.region.country));
        for source in &self.lock.sources { text(&mut all, &source.id); }
        // Includes the effect of way splits and terrain at remote deck ends.
        for ((kind, node), height) in self.deck_heights(&features) {
            all.update([kind as u8]);
            all.update(node.to_le_bytes());
            all.update(height.to_le_bytes());
        }
        for f in &features {
            all.update(f.id.0.to_le_bytes());
            all.update([f.source as u8, f.evidence as u8, f.tags.len() as u8]);
            for (k, v) in &f.tags {
                text(&mut all, k);
                text(&mut all, v);
            }
            let mut place = |p: &P| all.update([p.x.to_le_bytes(), p.y.to_le_bytes()].concat());
            match &f.geometry {
                Geometry::Point(p) => place(p),
                Geometry::Line(line) => line.iter().for_each(|(id, p)| { place(p); place(&P::new(f64::from_bits(*id), 0.)); }),
                Geometry::Area(polygon) => polygon.rings.iter().for_each(|r| { place(&P::splat(r.len() as f64)); r.iter().for_each(&mut place); }),
            }
        }
        for sha in dem::hashes(&self.lock.files, Layer::Terrain, dem::terrain_tiles(unit)) { all.update(sha); }
        if !self.photos.is_empty() {
            let roads = photo::roads(&frame, &features, self.region.plaza_photo_bbox.as_ref());
            for (_, provider) in &self.photos {
                for sha in provider.hashes(&self.lock.files, &frame, &roads) { all.update(sha); }
            }
        }
        Ok(all.finalize().into())
    }

    /// z12 tiles to draw around the units: those that contain one, and all
    /// that are near enough. Sorted.
    pub fn backdrop(&self) -> &[TileId] {
        &self.backdrop
    }

    /// Terrain on `cells` + 1 nodes along each edge, a divisor of 512. Tiles
    /// of a level agree along their edges. For the backdrop, and all z14
    /// tiles in those of its tiles that contain a unit. None without data.
    pub fn relief(&self, tile: TileId, cells: usize) -> Result<Option<Relief>, Error> {
        self.check(tile)?;
        if cells == 0 || 512 % cells != 0 { return Err(Error(format!("{cells} isn't a divisor of 512"))); }
        dem::relief(&self.cache, &self.lock.files, tile, cells)
    }

    /// Changes whenever [`relief`](Self::relief) may.
    pub fn relief_digest(&self, tile: TileId) -> Result<[u8; 32], Error> {
        self.check(tile)?;
        let mut all = Sha256::new();
        all.update(format!("{VERSION} {tile} "));
        for layer in [Layer::Terrain, Layer::Imagery] {
            for sha in dem::hashes(&self.lock.files, layer, dem::relief_tiles(tile)) { all.update(sha); }
            all.update(" ");
        }
        Ok(all.finalize().into())
    }

    fn check(&self, tile: TileId) -> Result<(), Error> {
        if self.distant.contains(&tile) { Ok(()) } else { Err(Error(format!("{tile} isn't around {}", self.region.id))) }
    }
}

fn text(all: &mut Sha256, text: &str) {
    all.update((text.len() as u32).to_le_bytes());
    all.update(text);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cache::{tests::Temp, write, Entry};

    /// A cache as `fetch` leaves it, from a made-up extract and no terrain.
    fn stage(temp: &Temp) -> Region {
        stage_osm(temp, osm::tests::sample(), None)
    }

    fn stage_osm(temp: &Temp, pbf: Vec<u8>, units: Option<Vec<TileId>>) -> Region {
        let md5 = hex(&Md5::digest(&pbf));
        write(&temp.0.join("osm/x.osm.pbf"), &pbf).unwrap();
        let text = crate::tests::REGION.replace("md5 = \"00\"", &format!("md5 = \"{md5}\"")).replace("47.377, 8.54,", "47.37, 8.54,")
            .replace("[8.53, 47.375, 8.54, 47.378]", "[8.5385, 47.3695, 8.5405, 47.3705]");
        let mut region = Region::parse(&text, Path::new("")).unwrap();
        if let Some(units) = units { region.units = units; }
        region.photo.clear();
        region.survey.clear();
        let store = Store::new(&temp.0);
        fetch_osm(&region, &store).unwrap();
        let sources = vec![SourceInfo { id: "osm".into(), version: String::new(), credit: String::new(), license: String::new(), url: String::new() }];
        Lock { config: config(&region), sources, files: store.files(), ..Default::default() }.write(&Lock::path(&temp.0, "town")).unwrap();
        region
    }

    #[test]
    fn a_second_provider_can_be_the_only_photo_at_a_plaza() {
        let temp = Temp::new("second-provider");
        let mut region = stage(&temp);
        let frame = map_core::fixture::town().frame;
        let (lat, lon) = frame.unproject(P::ZERO);
        let first = PhotoSource::Named("swissimage".into());
        let second = PhotoSource::Named("lombardy".into());
        region.plaza_photo_bbox = Some(crate::PlazaBounds::BySource(BTreeMap::from([
            ("swissimage".into(), [lon - 0.002, lat - 0.01, lon - 0.001, lat + 0.01]),
            ("lombardy".into(), [lon - 0.001, lat - 0.01, lon + 0.001, lat + 0.01]),
        ])));
        let targets = vec![(frame, vec![(P::ZERO, 96.)])];
        let scoped = |source| scoped_targets(&region, source, targets.clone());
        assert!(scoped(&first).is_empty());
        let earlier = Provider::named("swissimage").unwrap().scoped(region.plaza_photo_bbox.as_ref());
        let wanted = photo::needed(&temp.0, &BTreeMap::new(), scoped(&second), &[(1, earlier)]).unwrap();
        assert_eq!(wanted[0].1, targets[0].1);
    }

    #[test]
    fn a_part_without_plazas_needs_no_aerial_files() {
        let temp = Temp::new("plaza-scope");
        let mut region = stage(&temp);
        let path = Lock::path(&temp.0, "town");
        let mut lock = Lock::read(&path).unwrap();
        region.photo.push(PhotoSource::Named("swissimage".into()));
        let all = config(&region);
        region.plaza_photo_bbox = Some(crate::PlazaBounds::All([8.53, 47.36, 8.55, 47.38]));
        lock.config = config(&region);
        assert_ne!(lock.config, all);
        lock.write(&path).unwrap();
        let library = Library::open(&region, &temp.0).unwrap();
        assert!(library.photos.is_empty());
        assert!(library.inputs(library.units()[0]).unwrap().photo.is_none());
        lock.missing.push("swissimage".into());
        lock.write(&path).unwrap();
        assert!(Library::open(&region, &temp.0).is_err());
    }

    #[test]
    fn motorway_approaches_keep_the_same_spans_without_the_next_unit() {
        let temp = Temp::new("approaches");
        let frame = map_core::fixture::town().frame;
        let north = frame.tile;
        let south = TileId { y: north.y + 1, ..north };
        let [alone, together] = [vec![north], vec![north, south]].map(|units| {
            let region = stage_osm(&temp, osm::tests::approaches(frame), Some(units));
            let mut lib = Library::open(&region, &temp.0).unwrap();
            if region.units.len() == 1 {
                // Keep the complete bridge to estimate its grade, but
                // don't fetch a distant bore or the other ground roads.
                assert_eq!(lib.items.iter().map(|i| i.2.id.number()).collect::<Vec<_>>(), [1, 2, 3, 7, 8, 9, 10]);
            }
            lib.deck_heights = [2, 3, 4].map(|n| ((Structure::Bridge, n), 420.)).into();
            let inputs = lib.inputs(north).unwrap();
            // Only the first bridge piece and the bore at the link
            // junction should reach back along the local approaches.
            assert_eq!(inputs.features.iter().map(|f| f.id.number()).collect::<Vec<_>>(), [1, 3, 7, 8, 9, 10]);
            assert_eq!(inputs.deck_heights, [2, 3].map(|n| ((Structure::Bridge, n), 420.)).into());
            (inputs.features, lib.digest(north).unwrap())
        });
        assert_eq!(alone, together);
    }

    #[test]
    fn ground_forks_keep_their_branches_through_way_splits() {
        let temp = Temp::new("forks");
        let frame = map_core::fixture::town().frame;
        let north = frame.tile;
        let south = TileId { y: north.y + 1, ..north };
        let [alone, together] = [vec![north], vec![north, south]].map(|units| {
            let region = stage_osm(&temp, osm::tests::forks(frame), Some(units));
            let lib = Library::open(&region, &temp.0).unwrap();
            let inputs = lib.inputs(north).unwrap();
            // Keep the split and unsplit forks, stop at the terrain limit
            // and the abutment. A simple continuation stays outside.
            assert_eq!(inputs.features.iter().map(|f| f.id.number()).collect::<Vec<_>>(),
                [1, 2, 3, 4, 5, 7, 8, 9, 12, 13, 14]);
            (inputs.features, lib.digest(north).unwrap())
        });
        assert_eq!(alone, together);
    }

    #[test]
    fn local_locks_follow_file_content_across_checkouts() {
        let temp = Temp::new("local-lock");
        let mut region = stage(&temp);
        let file = crate::LocalFile { path: temp.0.join("first/site.geojson"), credit: "Town".into(), license: "Open".into() };
        write(&file.path, b"{}").unwrap();
        region.survey.push(SurveySource::File(file.clone()));
        let store = Store::new(&temp.0);
        photo::adopt(&store, &file, "survey").unwrap();
        let lock = Lock { config: config(&region), files: store.files(), ..Default::default() };
        assert!(originals_match(&region, &lock));
        let second = temp.0.join("other/site.geojson");
        write(&second, b"{}").unwrap();
        region.survey[0] = SurveySource::File(crate::LocalFile { path: second.clone(), ..file });
        assert_eq!(lock.config, config(&region));
        assert!(originals_match(&region, &lock));
        write(&second, b"[]").unwrap();
        assert!(!originals_match(&region, &lock));
    }

    #[test]
    fn opens_offline_and_repeats() {
        let temp = Temp::new("library");
        let region = stage(&temp);
        // The lock is complete, so this doesn't need the network either.
        assert_eq!(fetch(&region, &temp.0).unwrap().len(), 1);
        let unit = region.units[0];
        let (a, b) = (Library::open(&region, &temp.0).unwrap(), Library::open(&region, &temp.0).unwrap());
        let inputs = a.inputs(unit).unwrap();
        assert!(inputs.features.len() >= 3 && inputs.features.windows(2).all(|w| w[0].id < w[1].id));
        assert_eq!(inputs.features, b.inputs(unit).unwrap().features);
        assert!(inputs.photo.is_none() && inputs.terrain.at(P::ZERO).is_none());
        assert_eq!(a.digest(unit).unwrap(), b.digest(unit).unwrap());
        assert!(a.inputs(TileId { x: 1, ..unit }).is_err());
        let mut other = region.clone();
        other.backdrop = 1.;
        assert!(Library::open(&other, &temp.0).is_err());
    }

    #[test]
    fn a_partial_lock_cannot_replace_roads_or_paint_with_guesses() {
        let temp = Temp::new("incomplete");
        let mut region = stage(&temp);
        let path = Lock::path(&temp.0, "town");
        let mut lock = Lock::read(&path).unwrap();
        let check = |lock: &mut Lock, region: &Region, missing: Option<&str>| {
            lock.config = config(region);
            lock.missing = missing.map(str::to_owned).into_iter().collect();
            lock.write(&path).unwrap();
            Library::open(region, &temp.0)
        };
        region.survey.push(crate::SurveySource::Named("av-zh".into()));
        assert!(check(&mut lock, &region, Some("av-zh")).err().unwrap().0.contains("av-zh"));
        region.survey.clear();
        region.photo.push(crate::PhotoSource::Named("swissimage".into()));
        assert!(check(&mut lock, &region, Some("swissimage")).err().unwrap().0.contains("swissimage"));
        // Secondary photo skipped because earlier coverage sufficed (not in lock.missing) is allowed,
        // while one that failed (in lock.missing) is still rejected.
        lock.sources.push(SourceInfo { id: "swissimage".into(), version: String::new(), credit: String::new(), license: String::new(), url: String::new() });
        region.photo.push(crate::PhotoSource::Named("lombardy".into()));
        assert!(check(&mut lock, &region, Some("lombardy")).err().unwrap().0.contains("lombardy"));
        assert!(check(&mut lock, &region, None).is_ok());
        region.photo.clear();
        lock.sources.retain(|s| s.id != "swissimage");
        region.survey.push(crate::SurveySource::Named("gwr-zh".into()));
        assert!(check(&mut lock, &region, Some("gwr-zh")).is_ok());
    }

    #[test]
    fn border_regions_partition_units_strictly() {
        let ch_text = r#"
            id = "ch-border"
            name = "Border"
            country = "CH"
            neighbour = "IT"
            start = [45.836, 9.025, 0.0]
            bbox = [9.01, 45.80, 9.09, 45.85]
            osm = { url = "https://example.org/x.osm.pbf", md5 = "00" }
        "#;
        let it_text = ch_text.replace("country = \"CH\"", "country = \"IT\"").replace("neighbour = \"IT\"", "neighbour = \"CH\"");
        let ch = Region::parse(ch_text, Path::new("")).unwrap();
        let it = Region::parse(&it_text, Path::new("")).unwrap();
        assert_eq!(ch.units, it.units);
        let roads: Vec<_> = ch.units.iter().enumerate().map(|(i, u)| {
            let (a, b) = (u.at(0.2, 0.5), u.at(0.8, 0.5));
            let tags = [("highway".into(), "residential".into())].into();
            Item::way(i as u64 + 1, tags, vec![(1, [a.0.to_degrees(), a.1.to_degrees()]), (2, [b.0.to_degrees(), b.1.to_degrees()])]).unwrap()
        }).collect();
        let ch_units = settled(&ch, &roads).units;
        let it_units = settled(&it, &roads).units;
        assert!(!ch_units.is_empty() && !it_units.is_empty());
        assert!(ch_units.iter().all(|u| !it_units.contains(u)));
        let mut combined: Vec<_> = ch_units.into_iter().chain(it_units).collect();
        combined.sort();
        assert_eq!(combined, ch.units);
    }

    #[test]
    fn digest_follows_the_files_used() {
        let temp = Temp::new("digest");
        let region = stage(&temp);
        let unit = region.units[0];
        let mut library = Library::open(&region, &temp.0).unwrap();
        let before = library.digest(unit).unwrap();
        let mut add = |tile: TileId| {
            library.lock.files.insert(format!("terrain/{tile}.webp"), Entry { sha256: tile.to_string(), bytes: 0, url: String::new() });
            library.digest(unit).unwrap()
        };
        assert_eq!(add(TileId { z: 12, x: 0, y: 0 }), before);
        assert_ne!(add(unit.ancestor(12)), before);
    }

    #[test]
    fn sparse_motorways_keep_the_units_between_nodes_in_both_directions() {
        let mut region = Region::parse(crate::tests::REGION, Path::new("")).unwrap();
        let origin = region.units[0];
        let tile = |x, y| TileId { x: origin.x + x, y: origin.y + y, ..origin };
        region.units = (0..4).flat_map(|x| (0..2).map(move |y| tile(x, y))).collect();
        let point = |x, y| {
            let (lat, lon) = origin.at(x, y);
            [lat.to_degrees(), lon.to_degrees()]
        };
        let mut nodes = vec![(1, point(0.2, 0.3)), (2, point(3.8, 1.5))];
        for class in ["motorway", "motorway_link"] {
            let tags = [("highway".into(), class.into()), ("tunnel".into(), "yes".into())].into();
            let way = Item::way(1, tags, nodes.clone()).unwrap();
            assert_eq!(settled(&region, &[way]).units, [tile(0, 0), tile(1, 0), tile(2, 0), tile(2, 1), tile(3, 1)]);
            nodes.reverse();
        }
    }

    #[test]
    fn backdrop_surrounds_the_units() {
        let mut region = Region::parse(crate::tests::REGION, Path::new("")).unwrap();
        let home = region.units[0].ancestor(12);
        let tiles = backdrop(&region);
        assert!(tiles.contains(&home) && tiles.windows(2).all(|w| w[0] < w[1]));
        // Tiles are 6.6 km here: two or three each way.
        assert!((20..=36).contains(&tiles.len()), "{}", tiles.len());
        assert_eq!(distant(&region).len(), tiles.len() + 16);
        region.backdrop = 0.;
        assert!(backdrop(&region).len() <= 2);
    }
}
