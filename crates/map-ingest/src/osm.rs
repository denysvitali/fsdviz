//! OpenStreetMap: from a country's extract to the few objects around a
//! region's units, whole and with all their nodes.
use crate::areas::Item;
use crate::{spans, Error};
use osmpbf::{BlobDecode, BlobReader, ByteOffset, PrimitiveBlock, RelMemberType};
use prost::Message;
use rayon::prelude::*;
use std::collections::{BTreeMap, HashMap};
use std::path::Path;

mod coverage;
use coverage::{common, Coverage, NOWHERE};

/// Blobs decoded at a time, one thread each. A blob is up to 32 MB.
const THREADS: usize = 4;
/// Degrees to the units of the file format.
const DEGREE: f64 = 1e7;

/// West, south, east, north in degrees.
pub type Bounds = [f64; 4];

/// The cached result of [`extract`], still as in the source.
#[derive(Clone, PartialEq, Message)]
pub struct Extract {
    /// Sorted, as differences. So are the coordinates, in 1e-7 degrees.
    #[prost(sint64, repeated, tag = "1")]
    pub nodes: Vec<i64>,
    #[prost(sint32, repeated, tag = "2")]
    pub latitudes: Vec<i32>,
    #[prost(sint32, repeated, tag = "3")]
    pub longitudes: Vec<i32>,
    /// With tags and within the bounds.
    #[prost(message, repeated, tag = "4")]
    pub points: Vec<Object>,
    #[prost(message, repeated, tag = "5")]
    pub ways: Vec<Object>,
    /// Multipolygons.
    #[prost(message, repeated, tag = "6")]
    pub relations: Vec<Object>,
    #[prost(string, repeated, tag = "7")]
    pub strings: Vec<String>,
}

#[derive(Clone, PartialEq, Message)]
pub struct Object {
    #[prost(int64, tag = "1")]
    pub id: i64,
    /// Keys and values in turn, from the strings.
    #[prost(uint32, repeated, tag = "2")]
    pub tags: Vec<u32>,
    /// A way's nodes or a relation's ways, as differences.
    #[prost(sint64, repeated, tag = "3")]
    pub refs: Vec<i64>,
    /// Of a relation's members, those that are explicitly holes.
    #[prost(uint32, repeated, tag = "4")]
    pub inner: Vec<u32>,
}

/// Ids in ascending order with a byte each, five bytes an entry. Switzerland
/// alone has 60 million nodes.
#[derive(Default)]
struct Codes(Vec<Chunk>);

struct Chunk {
    first: i64,
    last: i64,
    blob: ByteOffset,
    offsets: Vec<u32>,
    codes: Vec<u8>,
}

impl Codes {
    /// One blob's.
    fn push(&mut self, blob: ByteOffset, ids: &[(i64, u8)]) -> Result<(), Error> {
        let mut rest = ids;
        while let Some(&(first, _)) = rest.first() {
            let n = rest.partition_point(|i| i.0 - first <= i64::from(u32::MAX));
            let part = &rest[..n];
            if self.0.last().is_some_and(|c| c.last >= first) || part.windows(2).any(|w| w[0].0 >= w[1].0) {
                return Err(Error("The OpenStreetMap extract isn't sorted by type and id".into()));
            }
            self.0.push(Chunk {
                first, last: part[n - 1].0, blob,
                offsets: part.iter().map(|i| (i.0 - first) as u32).collect(),
                codes: part.iter().map(|i| i.1).collect(),
            });
            rest = &rest[n..];
        }
        Ok(())
    }

    fn get(&self, id: i64) -> Option<u8> {
        let chunk = &self.0[..self.0.partition_point(|c| c.first <= id)].last()?;
        let offset = u32::try_from(id - chunk.first).ok()?;
        Some(chunk.codes[chunk.offsets.binary_search(&offset).ok()?])
    }

    /// Blobs that may hold any of these sorted ids.
    fn blobs(&self, ids: &[i64]) -> Vec<ByteOffset> {
        let mut out: Vec<_> = self.0.iter().filter(|c| ids.get(ids.partition_point(|i| *i < c.first)).is_some_and(|i| *i <= c.last)).map(|c| c.blob).collect();
        out.dedup();
        out
    }
}

type Tagged = (i64, Vec<(String, String)>);
type Way = (Tagged, Vec<i64>);

fn tags<'a>(tags: impl Iterator<Item = (&'a str, &'a str)>) -> Vec<(String, String)> {
    let dull = |k: &str| matches!(k, "created_by" | "source" | "note" | "fixme" | "attribution") || k.starts_with("source:") || k.starts_with("note:");
    tags.filter(|t| !dull(t.0)).map(|(k, v)| (k.into(), v.into())).collect()
}

fn each_node(block: &PrimitiveBlock, mut f: impl FnMut(i64, i32, i32, &mut dyn FnMut() -> Vec<(String, String)>)) {
    for group in block.groups() {
        for n in group.dense_nodes() { f(n.id(), n.decimicro_lat(), n.decimicro_lon(), &mut || tags(n.tags())); }
        for n in group.nodes() { f(n.id(), n.decimicro_lat(), n.decimicro_lon(), &mut || tags(n.tags())); }
    }
}

struct Ways {
    codes: Vec<(i64, u8)>,
    kept: Vec<Way>,
    spans: Vec<Way>,
    ground: Vec<Way>,
}

struct Relation {
    tagged: Tagged,
    /// Ways, and whether they are holes.
    members: Vec<(i64, bool)>,
}

fn ways(block: &PrimitiveBlock, nodes: &Codes, apron: &[i64]) -> Ways {
    let mut out = Ways { codes: vec![], kept: vec![], spans: vec![], ground: vec![] };
    for way in block.groups().flat_map(|g| g.ways()) {
        let code = way.refs().filter_map(|n| nodes.get(n)).fold(NOWHERE, common);
        out.codes.push((way.id(), code));
        if code == 0 {
            let tags = tags(way.tags());
            if !tags.is_empty() { out.kept.push(((way.id(), tags), way.refs().collect())); }
        } else if way.tags().any(|(k, v)| k == "highway" && spans::motorway(v)) {
            let extra = if spans::highway(way.tags()).is_some() {
                &mut out.spans
            } else if way.refs().any(|n| apron.binary_search(&n).is_ok()) {
                &mut out.ground
            } else {
                continue;
            };
            extra.push(((way.id(), tags(way.tags())), way.refs().collect()));
        }
    }
    out
}

/// Mark whole ways reachable from the given nodes, in input order.
fn connected(ways: &[&Way], mut by_node: HashMap<i64, Vec<usize>>, mut todo: Vec<i64>) -> Vec<bool> {
    let mut seen = vec![false; ways.len()];
    while let Some(n) = todo.pop() {
        for i in by_node.remove(&n).into_iter().flatten() {
            if std::mem::replace(&mut seen[i], true) { continue; }
            todo.extend(&ways[i].1);
        }
    }
    seen
}

/// Retain complete spans for their reference grades. On the ground only
/// the terrain apron is useful. Keep the branches of forks there, including
/// way splits that a larger extract might already have inside its bounds.
fn complete_motorways(kept: &mut Vec<Way>, spans: Vec<Way>, ground: Vec<Way>, apron: &[i64]) {
    let mut starts = Vec::new();
    // Put the candidates first so the marks below line up with them.
    let mut roads: Vec<_> = ground.iter().collect();
    for way @ ((_, tags), line) in kept.iter() {
        if !tags.iter().any(|(k, v)| k == "highway" && spans::motorway(v)) { continue; }
        let span = spans::highway(tags.iter().map(|(k, v)| (k.as_str(), v.as_str()))).is_some();
        starts.extend(line.iter().filter(|n| span || apron.binary_search(n).is_ok()));
        if !span && !ground.is_empty() { roads.push(way); }
    }
    let mut by_node = HashMap::<i64, Vec<usize>>::new();
    for (i, way) in spans.iter().enumerate() {
        for &node in &way.1 { by_node.entry(node).or_default().push(i); }
    }
    let structures = connected(&spans.iter().collect::<Vec<_>>(), by_node, starts);
    // Count incident legs, including two for an unsplit through way.
    // A regular way split or an abutment alone doesn't qualify.
    let mut by_node = HashMap::<i64, Vec<usize>>::new();
    for (i, way) in roads.iter().enumerate() {
        for edge in way.1.windows(2) {
            for &node in edge { by_node.entry(node).or_default().push(i); }
        }
    }
    let forks = by_node.iter().filter_map(|(&n, legs)| (legs.len() >= 3).then_some(n)).collect();
    let branches = connected(&roads, by_node, forks);
    kept.extend(spans.into_iter().zip(structures).filter_map(|(w, keep)| keep.then_some(w)));
    kept.extend(ground.into_iter().zip(branches).filter_map(|(w, keep)| keep.then_some(w)));
}

fn relations(block: &PrimitiveBlock, ways: &Codes) -> Vec<Relation> {
    block.groups().flat_map(|g| g.relations()).filter(|r| r.tags().any(|t| t == ("type", "multipolygon"))).filter_map(|r| {
        let members: Vec<_> = r.members().filter(|m| m.member_type == RelMemberType::Way)
            .map(|m| (m.member_id, m.role().is_ok_and(|r| r == "inner"))).collect();
        let code = members.iter().filter(|m| !m.1).filter_map(|m| ways.get(m.0)).fold(NOWHERE, common);
        let mut tags = tags(r.tags());
        tags.retain(|t| t.0 != "type");
        (code == 0 && !tags.is_empty()).then(|| Relation { tagged: (r.id(), tags), members })
    }).collect()
}

fn failed(e: osmpbf::Error) -> Error {
    Error(format!("OpenStreetMap extract: {e}"))
}

/// Decodes blobs a few at a time, in order.
fn batches<'a>(blobs: impl Iterator<Item = Result<osmpbf::Blob, osmpbf::Error>> + 'a) -> impl Iterator<Item = Result<Vec<(ByteOffset, PrimitiveBlock)>, Error>> + 'a {
    let mut blobs = blobs.peekable();
    std::iter::from_fn(move || {
        blobs.peek()?;
        let batch: Result<Vec<_>, _> = blobs.by_ref().take(THREADS).collect();
        Some(batch.and_then(|batch| batch.par_iter().map(|blob| Ok(match blob.decode()? {
            BlobDecode::OsmData(block) => Some((blob.offset().expect("a seekable reader"), block)),
            _ => None,
        })).collect::<Result<Vec<_>, osmpbf::Error>>()).map(|v| v.into_iter().flatten().collect()).map_err(failed))
    })
}

/// Everything tagged that touches a requested box and the spans needed
/// for its approaches. Only keep additional node ids in the terrain apron.
pub fn extract(pbf: &Path, units: &[Bounds], terrain: &[Bounds]) -> Result<Extract, Error> {
    let coverage = Coverage::new(units);
    let terrain = Coverage::new(terrain);
    let pool = rayon::ThreadPoolBuilder::new().num_threads(THREADS).build().map_err(Error::at(pbf))?;
    pool.install(|| {
        let (mut node_codes, mut way_codes) = (Codes::default(), Codes::default());
        let (mut points, mut kept, mut multipolygons) = (vec![], vec![], vec![]);
        let (mut spans, mut ground, mut apron) = (vec![], vec![], vec![]);
        for batch in batches(BlobReader::seekable_from_path(pbf).map_err(failed)?) {
            let batch = batch?;
            let nodes: Vec<_> = batch.par_iter().map(|(_, block)| {
                let (mut codes, mut points, mut nearby) = (vec![], vec![], vec![]);
                each_node(block, |id, lat, lon, tags| {
                    let (lat, lon) = (f64::from(lat) / DEGREE, f64::from(lon) / DEGREE);
                    let code = coverage.code(lat, lon);
                    codes.push((id, code));
                    if code == 0 {
                        let tags = tags();
                        if !tags.is_empty() { points.push((id, tags)); }
                    } else if terrain.code(lat, lon) == 0 {
                        nearby.push(id);
                    }
                });
                (codes, points, nearby)
            }).collect();
            for ((blob, _), (codes, found, nearby)) in batch.iter().zip(nodes) {
                node_codes.push(*blob, &codes)?;
                points.extend(found);
                // Codes::push checks node order across and within blobs.
                apron.extend(nearby);
            }
            let found: Vec<_> = batch.par_iter().map(|(_, block)| ways(block, &node_codes, &apron)).collect();
            for ((blob, _), found) in batch.iter().zip(found) {
                way_codes.push(*blob, &found.codes)?;
                kept.extend(found.kept);
                spans.extend(found.spans);
                ground.extend(found.ground);
            }
            multipolygons.par_extend(batch.par_iter().flat_map_iter(|(_, block)| relations(block, &way_codes)));
        }
        complete_motorways(&mut kept, spans, ground, &apron);
        drop(apron);
        let mut reader = BlobReader::seekable_from_path(pbf).map_err(failed)?;
        let mut again = |offsets: Vec<ByteOffset>, f: &mut dyn FnMut(&PrimitiveBlock)| -> Result<(), Error> {
            for batch in batches(offsets.into_iter().map(|o| reader.blob_from_offset(o))) {
                for (_, block) in batch? { f(&block); }
            }
            Ok(())
        };
        // Members that are nothing by themselves, or lie elsewhere.
        kept.sort_by_key(|w: &(Tagged, _)| w.0 .0);
        let mut wanted: Vec<i64> = multipolygons.iter().flat_map(|r: &Relation| r.members.iter().map(|m| m.0))
            .filter(|id| kept.binary_search_by_key(id, |w| w.0 .0).is_err()).collect();
        wanted.sort_unstable();
        wanted.dedup();
        again(way_codes.blobs(&wanted), &mut |block| {
            for way in block.groups().flat_map(|g| g.ways()).filter(|w| wanted.binary_search(&w.id()).is_ok()) {
                kept.push(((way.id(), tags(way.tags())), way.refs().collect()));
            }
        })?;
        let mut ids: Vec<i64> = kept.iter().flat_map(|w| &w.1).copied().chain(points.iter().map(|p: &Tagged| p.0)).collect();
        ids.sort_unstable();
        ids.dedup();
        let mut nodes = vec![];
        again(node_codes.blobs(&ids), &mut |block| each_node(block, |id, lat, lon, _| {
            if ids.binary_search(&id).is_ok() { nodes.push((id, lat, lon)); }
        }))?;
        Ok(pack(nodes, points, kept, multipolygons))
    })
}

fn differences(values: impl Iterator<Item = i64>) -> Vec<i64> {
    let mut last = 0;
    values.map(|v| v - std::mem::replace(&mut last, v)).collect()
}

fn sums(values: &[i64]) -> impl Iterator<Item = i64> + '_ {
    values.iter().scan(0, |sum, v| { *sum += v; Some(*sum) })
}

fn pack(nodes: Vec<(i64, i32, i32)>, mut points: Vec<Tagged>, mut ways: Vec<(Tagged, Vec<i64>)>, mut relations: Vec<Relation>) -> Extract {
    points.sort_by_key(|p| p.0);
    ways.sort_by_key(|w| w.0 .0);
    relations.sort_by_key(|r| r.tagged.0);
    let mut strings: Vec<String> = points.iter().chain(ways.iter().map(|w| &w.0)).chain(relations.iter().map(|r| &r.tagged))
        .flat_map(|t| t.1.iter().flat_map(|(k, v)| [k.clone(), v.clone()])).collect();
    strings.sort_unstable();
    strings.dedup();
    let object = |(id, tags): &Tagged, refs, inner| Object {
        id: *id, refs, inner,
        tags: tags.iter().flat_map(|(k, v)| [k, v]).map(|s| strings.binary_search(s).expect("collected above") as u32).collect(),
    };
    let narrow = |values: Vec<i64>| values.into_iter().map(|v| v as i32).collect();
    Extract {
        points: points.iter().map(|p| object(p, vec![], vec![])).collect(),
        ways: ways.iter().map(|(t, refs)| object(t, differences(refs.iter().copied()), vec![])).collect(),
        relations: relations.iter().map(|r| object(
            &r.tagged, differences(r.members.iter().map(|m| m.0)),
            r.members.iter().enumerate().filter(|m| m.1 .1).map(|m| m.0 as u32).collect(),
        )).collect(),
        nodes: differences(nodes.iter().map(|n| n.0)),
        // Wraps around at the date line, and back in `items`.
        latitudes: narrow(differences(nodes.iter().map(|n| i64::from(n.1)))),
        longitudes: narrow(differences(nodes.iter().map(|n| i64::from(n.2)))),
        strings,
    }
}

impl Extract {
    pub fn read(path: &Path) -> Result<Self, Error> {
        let mut raw = vec![];
        let file = std::fs::File::open(path).map_err(Error::at(path))?;
        std::io::Read::read_to_end(&mut flate2::read::GzDecoder::new(file), &mut raw).map_err(Error::at(path))?;
        Self::decode(&*raw).map_err(Error::at(path))
    }

    pub fn write(&self, path: &Path) -> Result<(), Error> {
        let mut out = flate2::write::GzEncoder::new(vec![], flate2::Compression::new(6));
        std::io::Write::write_all(&mut out, &self.encode_to_vec()).and_then(|()| out.finish()).map_err(Error::at(path))
            .and_then(|bytes| crate::cache::write(path, &bytes))
    }

    /// Combines extracts from adjacent countries so cross-border ways and
    /// multipolygons keep all their nodes and members.
    pub fn merge(mut extracts: Vec<Self>) -> Self {
        if extracts.len() == 1 { return extracts.pop().unwrap(); }
        type Tags = Vec<(String, String)>;
        let mut nodes: BTreeMap<i64, (i32, i32)> = BTreeMap::new();
        let mut points: BTreeMap<i64, Tags> = BTreeMap::new();
        let mut ways: BTreeMap<i64, (Tags, Vec<i64>)> = BTreeMap::new();
        let mut relations: BTreeMap<i64, (Tags, Vec<(i64, bool)>)> = BTreeMap::new();
        fn coords(v: &[i32]) -> impl Iterator<Item = i32> + '_ {
            v.iter().scan(0_i32, |sum, v| { *sum = sum.wrapping_add(*v); Some(*sum) })
        }
        for extract in extracts {
            for (id, (lat, lon)) in sums(&extract.nodes).zip(coords(&extract.latitudes).zip(coords(&extract.longitudes))) {
                nodes.entry(id).or_insert((lat, lon));
            }
            let decode_tags = |o: &Object| -> Tags {
                o.tags.chunks_exact(2).map(|t| (extract.strings[t[0] as usize].clone(), extract.strings[t[1] as usize].clone())).collect()
            };
            for o in &extract.points {
                let tags = decode_tags(o);
                if points.get(&o.id).is_none_or(|old| tags.len() > old.len()) { points.insert(o.id, tags); }
            }
            for o in &extract.ways {
                let (tags, refs): (_, Vec<i64>) = (decode_tags(o), sums(&o.refs).collect());
                if ways.get(&o.id).is_none_or(|old| (refs.len(), tags.len()) > (old.1.len(), old.0.len())) {
                    ways.insert(o.id, (tags, refs));
                }
            }
            for o in &extract.relations {
                let tags = decode_tags(o);
                let members: Vec<_> = sums(&o.refs).enumerate().map(|(i, id)| (id, o.inner.contains(&(i as u32)))).collect();
                if relations.get(&o.id).is_none_or(|old| (members.len(), tags.len()) > (old.1.len(), old.0.len())) {
                    relations.insert(o.id, (tags, members));
                }
            }
        }
        pack(
            nodes.into_iter().map(|(id, (lat, lon))| (id, lat, lon)).collect(),
            points.into_iter().collect(),
            ways.into_iter().map(|(id, (tags, refs))| ((id, tags), refs)).collect(),
            relations.into_iter().map(|(id, (tags, members))| Relation { tagged: (id, tags), members }).collect(),
        )
    }

    /// The objects as points, lines and areas, and how many multipolygons
    /// are broken or cut off at the extract's border.
    pub fn items(&self) -> (Vec<Item>, usize) {
        let places = |v: &[i32]| v.iter().scan(0_i32, |sum, v| { *sum = sum.wrapping_add(*v); Some(f64::from(*sum) / DEGREE) }).collect::<Vec<_>>();
        let (lat, lon) = (places(&self.latitudes), places(&self.longitudes));
        let nodes: HashMap<i64, [f64; 2]> = sums(&self.nodes).zip(lat.into_iter().zip(lon).map(|(a, b)| [a, b])).collect();
        // Only the locked laser survey can provide scan measurements.
        let tags = |o: &Object| o.tags.chunks_exact(2).filter_map(|t| {
            let key = &self.strings[t[0] as usize];
            (key != "scan" && !key.starts_with("scan:")).then(|| (key.clone(), self.strings[t[1] as usize].clone()))
        }).collect();
        // At the border of the extract some nodes are missing.
        let line = |o: &Object| sums(&o.refs).filter_map(|id| Some((id as u64, *nodes.get(&id)?))).collect::<Vec<_>>();
        let mut items: Vec<Item> = self.points.iter().filter_map(|o| Some(Item::point(o.id as u64, tags(o), *nodes.get(&o.id)?))).collect();
        items.extend(self.ways.iter().filter(|o| !o.tags.is_empty()).filter_map(|o| Item::way(o.id as u64, tags(o), line(o))));
        let mut broken = 0;
        for o in &self.relations {
            let members: Vec<_> = sums(&o.refs).enumerate().filter_map(|(i, id)| {
                let way = &self.ways[self.ways.binary_search_by_key(&id, |w| w.id).ok()?];
                Some((line(way), o.inner.contains(&(i as u32))))
            }).collect();
            let (areas, whole) = Item::relation(o.id as u64, tags(o), &members);
            broken += usize::from(!whole || members.len() < o.refs.len());
            items.extend(areas);
        }
        items.sort_by_key(|i| i.id);
        (items, broken)
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use map_core::world::{Id, Kind};

    #[test]
    fn a_tunnel_extract_follows_only_its_connected_pieces() {
        let bore = |id, a, b| ((id, tags([("highway", "motorway"), ("tunnel", "yes")].into_iter())), vec![a, b]);
        let mut kept = vec![bore(1, 10, 20), ((2, tags([("highway", "motorway")].into_iter())), vec![1, 2])];
        complete_motorways(&mut kept, vec![bore(3, 5, 10), bore(4, 30, 20), bore(5, 40, 30), bore(6, 2, 3)], vec![], &[]);
        assert_eq!(kept.iter().map(|((id, _), _)| *id).collect::<Vec<_>>(), [1, 2, 3, 4, 5]);
    }

    #[test]
    fn a_ramp_can_join_the_middle_of_an_unsplit_bore() {
        let way = |id, class, nodes| ((id, tags([("highway", class), ("tunnel", "yes")].into_iter())), nodes);
        let mut kept = vec![way(1, "trunk_link", vec![10, 20])];
        complete_motorways(&mut kept, vec![
            way(2, "trunk", vec![30, 20, 40]),
            way(3, "trunk_link", vec![5, 10]),
            way(4, "motorway", vec![60, 70]),
        ], vec![], &[]);
        assert_eq!(kept.len(), 3);
        assert_eq!(kept[1].1, [30, 20, 40]);
    }

    /// The file format's fields that matter, written by hand: a header blob
    /// and one with everything.
    mod pbf {
        use prost::Message;
        #[derive(Clone, PartialEq, Message)]
        pub struct BlobHeader { #[prost(string, tag = "1")] pub kind: String, #[prost(int32, tag = "3")] pub size: i32 }
        #[derive(Clone, PartialEq, Message)]
        pub struct Blob { #[prost(bytes = "vec", optional, tag = "1")] pub raw: Option<Vec<u8>> }
        #[derive(Clone, PartialEq, Message)]
        pub struct Header { #[prost(string, repeated, tag = "4")] pub features: Vec<String> }
        #[derive(Clone, PartialEq, Message)]
        pub struct Strings { #[prost(bytes = "vec", repeated, tag = "1")] pub s: Vec<Vec<u8>> }
        #[derive(Clone, PartialEq, Message)]
        pub struct Block { #[prost(message, required, tag = "1")] pub strings: Strings, #[prost(message, repeated, tag = "2")] pub groups: Vec<Group> }
        #[derive(Clone, PartialEq, Message)]
        pub struct Group {
            #[prost(message, repeated, tag = "1")] pub nodes: Vec<Node>,
            #[prost(message, repeated, tag = "3")] pub ways: Vec<Way>,
            #[prost(message, repeated, tag = "4")] pub relations: Vec<Relation>,
        }
        #[derive(Clone, PartialEq, Message)]
        pub struct Node {
            #[prost(sint64, required, tag = "1")] pub id: i64,
            #[prost(uint32, repeated, tag = "2")] pub keys: Vec<u32>,
            #[prost(uint32, repeated, tag = "3")] pub vals: Vec<u32>,
            #[prost(sint64, required, tag = "8")] pub lat: i64,
            #[prost(sint64, required, tag = "9")] pub lon: i64,
        }
        #[derive(Clone, PartialEq, Message)]
        pub struct Way {
            #[prost(int64, required, tag = "1")] pub id: i64,
            #[prost(uint32, repeated, tag = "2")] pub keys: Vec<u32>,
            #[prost(uint32, repeated, tag = "3")] pub vals: Vec<u32>,
            #[prost(sint64, repeated, tag = "8")] pub refs: Vec<i64>,
        }
        #[derive(Clone, PartialEq, Message)]
        pub struct Relation {
            #[prost(int64, required, tag = "1")] pub id: i64,
            #[prost(uint32, repeated, tag = "2")] pub keys: Vec<u32>,
            #[prost(uint32, repeated, tag = "3")] pub vals: Vec<u32>,
            #[prost(int32, repeated, tag = "8")] pub roles: Vec<i32>,
            #[prost(sint64, repeated, tag = "9")] pub members: Vec<i64>,
            #[prost(int32, repeated, tag = "10")] pub types: Vec<i32>,
        }

        pub fn blob(kind: &str, data: Vec<u8>) -> Vec<u8> {
            let blob = Blob { raw: Some(data) }.encode_to_vec();
            let header = BlobHeader { kind: kind.into(), size: blob.len() as i32 }.encode_to_vec();
            [&(header.len() as u32).to_be_bytes()[..], &header, &blob].concat()
        }
    }

    fn way(id: i64, refs: &[i64], tag: &[u32]) -> pbf::Way {
        pbf::Way {
            id, refs: differences(refs.iter().copied()),
            keys: tag.iter().step_by(2).copied().collect(), vals: tag.iter().skip(1).step_by(2).copied().collect(),
        }
    }

    fn file(words: &[&str], nodes: Vec<pbf::Node>, ways: Vec<pbf::Way>, relations: Vec<pbf::Relation>) -> Vec<u8> {
        let block = |group| pbf::blob("OSMData", pbf::Block {
            strings: pbf::Strings { s: words.iter().map(|w| w.as_bytes().to_vec()).collect() }, groups: vec![group],
        }.encode_to_vec());
        [
            pbf::blob("OSMHeader", pbf::Header { features: vec!["OsmSchema-V0.6".into()] }.encode_to_vec()),
            block(pbf::Group { nodes, ..Default::default() }),
            block(pbf::Group { ways, ..Default::default() }),
            block(pbf::Group { relations, ..Default::default() }),
        ].concat()
    }

    fn south_of(frame: map_core::Frame) -> impl Fn(i64, f64, f64) -> pbf::Node {
        move |id, x, beyond| {
            let (lat, lon) = frame.unproject(map_core::P::new(x, -frame.side / 2. - beyond));
            pbf::Node { id, lat: (lat * DEGREE).round() as i64, lon: (lon * DEGREE).round() as i64, ..Default::default() }
        }
    }

    /// A motorway and a link reach a bridge and a tunnel just beyond
    /// the south margin. Several unrelated roads also lie in the apron.
    pub fn approaches(frame: map_core::Frame) -> Vec<u8> {
        let node = south_of(frame);
        let nodes = vec![
            node(1, -150., -120.), node(2, -150., 280.), node(3, -150., 330.), node(4, -150., 650.),
            node(5, 0., -120.), node(6, 0., 270.), node(7, -40., 290.), node(8, 40., 290.),
            node(9, 150., -120.), node(10, 150., 600.), node(11, 150., 680.),
            node(12, 300., -120.), node(13, 300., 280.), node(14, 300., 320.), node(15, -220., 410.),
        ];
        let words = ["", "highway", "motorway", "trunk_link", "residential", "bridge", "tunnel", "yes"];
        let ways = vec![
            way(1, &[2, 3], &[1, 2, 5, 7]), way(2, &[3, 4], &[1, 2, 5, 7]), // split bridge
            way(3, &[7, 6, 8], &[1, 2, 6, 7]), // ramp at an interior node
            way(4, &[10, 11], &[1, 2, 6, 7]), // beyond the terrain
            way(5, &[13, 14], &[1, 2, 5, 7]), // only a residential approach
            way(6, &[2, 15], &[1, 3]), // ground road sharing the abutment
            way(7, &[1, 2], &[1, 2]), way(8, &[5, 6], &[1, 3]),
            way(9, &[9, 10], &[1, 2]), way(10, &[12, 13], &[1, 4]),
        ];
        file(&words, nodes, ways, vec![])
    }

    pub fn forks(frame: map_core::Frame) -> Vec<u8> {
        let node = south_of(frame);
        let nodes = vec![
            node(1, 0., -120.), node(2, 0., 270.), node(3, -50., 120.),
            node(4, 0., 310.), node(5, 0., 390.), node(6, 0., 580.), node(7, 0., 640.),
            node(8, 120., -120.), node(9, 180., 295.), node(10, 240., 180.), node(11, 180., 355.),
            node(12, 320., -120.), node(13, 320., 270.), node(14, 320., 340.),
            node(15, -120., 300.), node(16, -150., -120.), node(17, -160., 275.),
            node(18, -200., 120.), node(19, -160., 310.), node(20, -180., 350.),
        ];
        let words = ["", "highway", "motorway", "motorway_link", "trunk", "trunk_link", "residential", "bridge", "yes"];
        let ways = vec![
            // The third arm continues through several way splits in either direction.
            way(1, &[1, 2], &[1, 2]), way(2, &[3, 2], &[1, 3]),
            way(3, &[4, 2], &[1, 2]), way(4, &[4, 5], &[1, 2]), way(5, &[6, 5], &[1, 2]),
            way(6, &[6, 7], &[1, 2]), // the next split is beyond the available terrain
            way(7, &[8, 9, 10], &[1, 4]), way(8, &[9, 11], &[1, 5]), // unsplit through way
            way(9, &[12, 13], &[1, 2]), way(10, &[13, 14], &[1, 2]), // ordinary continuation
            way(11, &[2, 15], &[1, 6]), // a side street at the fork
            way(12, &[16, 17], &[1, 2]), way(13, &[18, 17], &[1, 3]),
            way(14, &[17, 19], &[1, 2, 7, 8]), way(15, &[17, 20], &[1, 3]), // abutment
        ];
        file(&words, nodes, ways, vec![])
    }

    /// Around 47.37 N, 8.54 E in units of 0.001°: a road that crosses the box
    /// without a node inside, one far away, and a wood with a clearing whose
    /// outline is two ways and surrounds the box.
    pub fn sample() -> Vec<u8> {
        const WORDS: [&str; 11] = ["", "highway", "residential", "natural", "wood", "type", "multipolygon", "inner", "outer", "crossing", "source"];
        let node = |id, x: i64, y: i64, tag: &[u32]| pbf::Node {
            id, lat: 473_700_000 + y * 10_000, lon: 85_400_000 + x * 10_000,
            keys: tag.iter().step_by(2).copied().collect(), vals: tag.iter().skip(1).step_by(2).copied().collect(),
        };
        let nodes = vec![
            node(1, -5, 0, &[]), node(2, 5, 0, &[]), node(3, 50, 0, &[]), node(4, 60, 0, &[1, 9]), node(5, 0, 0, &[1, 9]), node(6, 0, 0, &[10, 9]),
            node(11, -20, -20, &[]), node(12, 20, -20, &[]), node(13, 20, 20, &[]), node(14, -20, 20, &[]),
            node(21, 10, 10, &[]), node(22, 12, 10, &[]), node(23, 12, 12, &[]),
        ];
        let ways = vec![
            way(100, &[1, 2], &[1, 2]), way(101, &[3, 4], &[1, 2]),
            way(102, &[11, 12, 13], &[]), way(103, &[11, 14, 13], &[]), way(104, &[21, 22, 23, 21], &[]),
        ];
        let relation = pbf::Relation {
            id: 7, keys: vec![3, 5], vals: vec![4, 6], roles: vec![8, 8, 7], members: differences([102, 103, 104].into_iter()), types: vec![1; 3],
        };
        file(&WORDS, nodes, ways, vec![relation])
    }

    #[test]
    fn extracts_whole_objects() {
        let temp = crate::cache::tests::Temp::new("osm");
        let (pbf, out) = (temp.0.join("a.osm.pbf"), temp.0.join("a.gz"));
        std::fs::write(&pbf, sample()).unwrap();
        let bounds = [8.538, 47.368, 8.542, 47.372];
        // A second, empty unit lies beyond way 101 and its tagged node.
        // Leave both in the gap while retaining the crossing road and
        // every member of the enclosing wood, including its clearing.
        let units = [bounds, [8.62, 47.368, 8.625, 47.372]];
        let sparse = extract(&pbf, &units, &units).unwrap();
        let extract = extract(&pbf, &[bounds], &[bounds]).unwrap();
        assert_eq!(extract, sparse);
        extract.write(&out).unwrap();
        let read = Extract::read(&out).unwrap();
        assert_eq!(read, extract);
        let (items, broken) = read.items();
        assert_eq!(broken, 0);
        assert_eq!(items.iter().map(|i| i.id).collect::<Vec<_>>(), [Id::new(Kind::OsmNode, 5), Id::new(Kind::OsmWay, 100), Id::new(Kind::OsmRelation, 7)]);
        let crate::areas::Shape::Line(line) = &items[1].shape else { panic!() };
        assert_eq!(line[0].0, 1);
        assert!((line[0].1[1] - 8.535).abs() < 1e-9);
        let crate::areas::Shape::Area(rings) = &items[2].shape else { panic!() };
        assert_eq!(rings.iter().map(Vec::len).collect::<Vec<_>>(), [4, 3]);
        assert_eq!(items[2].tags.len(), 1);
    }

    #[test]
    fn merges_cross_border_extracts() {
        let road = vec![("highway".into(), "primary".into())];
        let wood = vec![("natural".into(), "wood".into())];
        let a = pack(
            vec![(1, 458_350_000, 90_250_000), (2, 458_340_000, 90_260_000), (10, 458_350_000, 90_240_000), (11, 458_350_000, 90_270_000)],
            vec![(1, vec![("highway".into(), "crossing".into())])],
            vec![((100, road.clone()), vec![1, 2, 3, 4]), ((200, vec![]), vec![10, 11, 12])],
            vec![Relation { tagged: (7, wood.clone()), members: vec![(200, false), (201, false)] }],
        );
        let b = pack(
            vec![(3, 458_330_000, 90_270_000), (4, 458_320_000, 90_280_000), (12, 458_320_000, 90_270_000), (13, 458_320_000, 90_240_000)],
            vec![(1, vec![("highway".into(), "crossing".into()), ("crossing".into(), "marked".into())])],
            vec![((100, road), vec![3, 4]), ((201, vec![]), vec![12, 13, 10])],
            vec![Relation { tagged: (7, wood), members: vec![(200, false), (201, false)] }],
        );
        assert_eq!(a.items().1, 1);
        let merged = Extract::merge(vec![a, b]);
        let (items, broken) = merged.items();
        assert_eq!(broken, 0);
        assert_eq!(items.iter().map(|i| i.id).collect::<Vec<_>>(), [Id::new(Kind::OsmNode, 1), Id::new(Kind::OsmWay, 100), Id::new(Kind::OsmRelation, 7)]);
        assert_eq!(items[0].tags.len(), 2);
        let crate::areas::Shape::Line(line) = &items[1].shape else { panic!() };
        assert_eq!(line.iter().map(|n| n.0).collect::<Vec<_>>(), [1, 2, 3, 4]);
    }
}
