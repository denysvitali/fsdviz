//! Replies of the car's map service, `QtCarTMServer` (docs/map-service.md):
//! which road edge the car is on and what the car's map knows about it.
//! Field numbers and the coordinate scale are from 2026.44.3.2.
use super::details::{Put, Sink, Value};
use super::model::{LatLon, Log};
use std::borrow::Cow;
use crate::protobuf::{Malformed, Reader};

type Result<T> = std::result::Result<T, Malformed>;

/// Most edges and points per edge read from one reply. A city's graph has
/// over 2000 edges.
const MAX_EDGES: usize = 8192;
const MAX_POINTS: usize = 1024;
/// Most edges kept, and carried into the next live window.
const MAX_KEPT: usize = 1 << 14;
const MAX_CARRIED: usize = 4096;
/// Most edges the inspector lists.
const MAX_LISTED: usize = 100;
/// Matches this far either side of a time trace the road there, seconds,
/// where they are this far apart, metres.
const TRAIL: f64 = 3.;
const STEP: f64 = 2.;
/// Radians per unit: ±180° east and ±90° north span ±(2³¹ − 8).
const LONGITUDE: f64 = std::f64::consts::PI / 2_147_483_640.;
const LATITUDE: f64 = LONGITUDE / 2.;
/// Valhalla's mark for a road without a speed limit.
const UNLIMITED: u16 = 255;

/// `valhalla.api.MapMatchResult`.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, Default, PartialEq)]
pub struct MapMatch {
    /// `Type`: 1 matched, 2 interpolated, 3 unmatched, 4 dead reckoning.
    pub kind: u8,
    pub edge: u64,
    /// The matched point, on the road's line.
    pub at: LatLon,
    /// GPS to matched point, metres.
    pub off: f32,
}

/// `valhalla.api.Edge`: one road between two junctions.
#[derive(bincode::Encode, bincode::Decode, Clone, Debug, Default, PartialEq)]
pub struct MapEdge {
    pub id: u64,
    /// When a reply last described it.
    pub seen: f64,
    pub line: Vec<LatLon>,
    /// An index into [`CLASSES`].
    pub class: Option<u8>,
    pub lanes: u8,
    /// km/h, 0 when unknown or unlimited.
    pub limit: u16,
    pub bridge: bool,
    pub tunnel: bool,
}

/// The road the car's map service has the car on, as far as we can tell.
pub struct MapRoad<'a> {
    pub line: Cow<'a, [LatLon]>,
    /// On a bridge or in a tunnel. None when nothing described the road.
    pub raised: Option<bool>,
}

impl<'a> From<&'a MapEdge> for MapRoad<'a> {
    fn from(e: &'a MapEdge) -> Self {
        MapRoad { line: Cow::Borrowed(&e.line), raised: Some(e.bridge || e.tunnel) }
    }
}

/// `valhalla.api.RoadClass`.
pub const CLASSES: [&str; 8] = ["Motorway", "Trunk road", "Primary road", "Secondary road", "Tertiary road", "Minor road", "Residential street", "Service road"];
const KINDS: [&str; 5] = ["Unknown", "Matched", "Interpolated", "Unmatched", "Dead reckoning"];

impl MapEdge {
    /// "Primary road · 2 lanes · bridge".
    pub fn describe(&self) -> String {
        let class = self.class.and_then(|c| CLASSES.get(usize::from(c))).copied().unwrap_or("Road");
        let lanes = match self.lanes {
            0 => String::new(),
            1 => " · 1 lane".into(),
            n => format!(" · {n} lanes"),
        };
        let place = if self.tunnel { " · tunnel" } else if self.bridge { " · bridge" } else { "" };
        format!("{class}{lanes}{place}")
    }
}

/// The reply `body` to a request for `path`. None when we don't read that
/// endpoint or the reply is damaged.
pub(super) fn reply<S: Sink>(log: &mut Log, time: f64, path: &str, body: &[u8], s: &mut S) -> Option<()> {
    s.text("Endpoint", path);
    match path.split('?').next()? {
        "/tm_server/getMapMatchResultProto" => {
            let m = matched(body).ok()?;
            s.text("Match", KINDS.get(usize::from(m.kind)).copied().unwrap_or(KINDS[0]));
            s.text_with("Edge", || m.edge.to_string());
            s.num("GPS to road (m)", m.off);
            log.matches.push(time, m);
        }
        "/tm_server/trace_attributes" => edges(log, time, attributes(body).ok()?, s),
        _ => return None,
    }
    Some(())
}

fn edges<S: Sink>(log: &mut Log, time: f64, edges: Vec<MapEdge>, s: &mut S) {
    s.num("Edges", edges.len() as f64);
    for (i, edge) in edges.iter().enumerate().take(MAX_LISTED) {
        s.value_with(|| format!("Edge {}", i + 1), || Value::Text(format!("{} · {} · {} km/h", edge.id, edge.describe(), edge.limit)));
    }
    log.keep_edges(time, edges);
}

impl Log {
    /// The road edge the car's map service has the car on.
    pub fn map_edge(&self, time: f64) -> Option<&MapEdge> {
        let m = self.matches.sample(time).filter(|m| m.kind != 3)?;
        self.map_edges.binary_search_by_key(&m.edge, |e| e.id).ok().map(|i| &self.map_edges[i])
    }

    /// The line of the road the car is on. Recordings that began after the
    /// car asked for its graph lack the edges: the matched points trace it.
    pub fn map_road(&self, time: f64) -> Option<MapRoad<'_>> {
        if let Some(edge) = self.map_edge(time) {
            return Some(edge.into());
        }
        self.matches.sample(time).filter(|m| m.kind != 3)?;
        let mut line: Vec<LatLon> = vec![];
        for (_, m) in self.recent_matches(time).filter(|(_, m)| m.kind != 3 && m.at != LatLon::default()) {
            if line.last().is_none_or(|p| apart(p, &m.at) >= STEP) {
                line.push(m.at);
            }
        }
        (line.len() > 1).then_some(MapRoad { line: line.into(), raised: None })
    }

    /// The matches around `time`.
    pub(super) fn recent_matches(&self, time: f64) -> impl Iterator<Item = (f64, &MapMatch)> + '_ {
        self.matches.within(time - TRAIL, time + TRAIL)
    }

    /// Of a complete recording, only the edges the car was on are read.
    pub(super) fn drop_unmatched_edges(&mut self) {
        let mut on: Vec<u64> = self.matches.iter().map(|(_, m)| m.edge).collect();
        on.sort_unstable();
        self.map_edges.retain(|e| on.binary_search(&e.id).is_ok());
    }

    /// Newer descriptions replace older ones. Some replies repeat the edges
    /// of the last one without their points, class or limit: skip those.
    fn keep_edges(&mut self, time: f64, mut edges: Vec<MapEdge>) {
        edges.retain(|e| !e.line.is_empty());
        if edges.is_empty() {
            return;
        }
        edges.iter_mut().for_each(|e| e.seen = time);
        edges.append(&mut self.map_edges);
        // Stable, so the new one of two comes first and stays.
        edges.sort_by_key(|e| e.id);
        edges.dedup_by_key(|e| e.id);
        self.map_edges = newest(edges, MAX_KEPT);
    }

    /// The edges for the next live window. The car asks for a region's graph
    /// once and may not repeat it for the rest of the drive, so age alone
    /// drops none.
    #[cfg(any(test, target_arch = "wasm32", feature = "native"))]
    pub(super) fn carried_edges(&self) -> Vec<MapEdge> {
        newest(self.map_edges.clone(), MAX_CARRIED)
    }
}

/// Metres between two points close together.
fn apart(a: &LatLon, b: &LatLon) -> f64 {
    let (east, north) = crate::analysis::route::local_position((a.lat, a.lon), (b.lat, b.lon));
    east.hypot(north)
}

/// The `most` edges described last, by ascending id.
fn newest(mut edges: Vec<MapEdge>, most: usize) -> Vec<MapEdge> {
    if edges.len() > most {
        edges.sort_by(|a, b| b.seen.total_cmp(&a.seen));
        edges.truncate(most);
        edges.sort_unstable_by_key(|e| e.id);
    }
    edges
}

/// The last embedded message in `field`, empty when absent.
fn message(b: &[u8], field: u64) -> Result<&[u8]> {
    let (mut r, mut found) = (Reader::new(b), &b[..0]);
    while !r.done() {
        match r.key()? {
            (f, 2) if f == field => found = r.bytes()?,
            (_, wire) => r.skip(wire)?,
        }
    }
    Ok(found)
}

fn float(r: &mut Reader) -> Result<f32> {
    Ok(f32::from_le_bytes(r.take(4)?.try_into().unwrap_or_default()))
}

fn matched(b: &[u8]) -> Result<MapMatch> {
    let (mut r, mut m) = (Reader::new(b), MapMatch::default());
    while !r.done() {
        match r.key()? {
            (1, 0) => m.kind = r.varint()?.try_into().unwrap_or(0),
            (2, 2) => m.at = point(r.bytes()?)?,
            (3, 0) => m.edge = r.varint()?,
            (5, 5) => m.off = float(&mut r)?,
            (_, wire) => r.skip(wire)?,
        }
    }
    Ok(m)
}

/// `Attributes.attributes.edges`.
fn attributes(b: &[u8]) -> Result<Vec<MapEdge>> {
    let (mut r, mut out) = (Reader::new(message(b, 1)?), vec![]);
    while !r.done() {
        match r.key()? {
            (4, 2) if out.len() < MAX_EDGES => out.push(edge(r.bytes()?)?),
            (_, wire) => r.skip(wire)?,
        }
    }
    Ok(out)
}

fn edge(b: &[u8]) -> Result<MapEdge> {
    let (mut r, mut e) = (Reader::new(b), MapEdge::default());
    while !r.done() {
        match r.key()? {
            (4, 0) => e.class = r.varint()?.try_into().ok(),
            (13, 0) => e.tunnel = r.varint()? != 0,
            (14, 0) => e.bridge = r.varint()? != 0,
            (26, 0) => e.id = r.varint()?,
            (31, 0) => e.lanes = r.varint()?.try_into().unwrap_or(0),
            (36, 0) => e.limit = r.varint()?.try_into().ok().filter(|&l| l < UNLIMITED).unwrap_or(0),
            (64, 2) if e.line.len() < MAX_POINTS => e.line.push(point(r.bytes()?)?),
            (_, wire) => r.skip(wire)?,
        }
    }
    Ok(e)
}

/// `CompactGeoPoint`.
fn point(b: &[u8]) -> Result<LatLon> {
    let (mut r, mut p) = (Reader::new(b), LatLon { lat: 0., lon: 0. });
    while !r.done() {
        let key = r.key()?;
        let to = match key {
            (1, 5) => (&mut p.lat, LATITUDE),
            (2, 5) => (&mut p.lon, LONGITUDE),
            (_, wire) => {
                r.skip(wire)?;
                continue;
            }
        };
        *to.0 = f64::from(i32::from_le_bytes(r.take(4)?.try_into().unwrap_or_default())) * to.1;
    }
    Ok(p)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::log::details::{Details, Skip};

    fn varint(mut v: u64) -> Vec<u8> {
        let mut out = vec![];
        while v > 0x7f {
            out.push(v as u8 | 0x80);
            v >>= 7;
        }
        out.push(v as u8);
        out
    }

    fn uint(field: u64, v: u64) -> Vec<u8> {
        [varint(field << 3), varint(v)].concat()
    }

    fn nested(field: u64, body: &[u8]) -> Vec<u8> {
        [varint(field << 3 | 2), varint(body.len() as u64), body.to_vec()].concat()
    }

    fn fixed(field: u64, v: [u8; 4]) -> Vec<u8> {
        [varint(field << 3 | 5), v.to_vec()].concat()
    }

    pub(crate) const MATCH: &str = "/tm_server/getMapMatchResultProto";
    pub(crate) const GRAPH: &str = "/tm_server/trace_attributes";

    pub(crate) fn on(kind: u64, edge: u64) -> Vec<u8> {
        on_at(kind, edge, 0)
    }

    /// Matched to `lon` on the equator, in the units of the format.
    fn on_at(kind: u64, edge: u64, lon: i32) -> Vec<u8> {
        // An unread field (correlated_edges) comes last.
        let at = [fixed(1, 0i32.to_le_bytes()), fixed(2, lon.to_le_bytes())].concat();
        [uint(1, kind), nested(2, &at), uint(3, edge), fixed(5, 1.5f32.to_le_bytes()), nested(8, &uint(1, edge))].concat()
    }

    /// `Attributes` with one bridge per id, along the equator.
    pub(crate) fn graph(ids: &[u64]) -> Vec<u8> {
        let point = |lon: i32| nested(64, &[fixed(1, 0i32.to_le_bytes()), fixed(2, lon.to_le_bytes())].concat());
        let edges: Vec<u8> = ids.iter().flat_map(|&id| {
            nested(4, &[uint(4, 2), uint(14, 1), uint(26, id), uint(31, 2), uint(36, 50), point(0), point(1_073_741_820)].concat())
        }).collect();
        nested(1, &edges)
    }

    #[test]
    fn a_match_finds_its_edge_until_it_goes_stale() {
        let mut log = Log::default();
        reply(&mut log, 1., GRAPH, &graph(&[1 << 45, 7]), &mut Skip).unwrap();
        reply(&mut log, 1.1, MATCH, &on(1, 7), &mut Skip).unwrap();
        let e = log.map_edge(1.2).unwrap();
        assert_eq!((e.id, e.class, e.lanes, e.limit, e.bridge, e.tunnel), (7, Some(2), 2, 50, true, false));
        assert_eq!(e.describe(), "Primary road · 2 lanes · bridge");
        // Half of the longitude range is 90°.
        assert!((e.line[1].lon - std::f64::consts::FRAC_PI_2).abs() < 1e-12 && e.line[1].lat == 0.);
        assert!(log.map_edge(1.).is_none() && log.map_edge(4.).is_none());
        reply(&mut log, 5., MATCH, &on(1, 1 << 45), &mut Skip).unwrap();
        assert_eq!(log.map_edge(5.).unwrap().id, 1 << 45);
        // Off the road network the last edge is still named.
        reply(&mut log, 6., MATCH, &on(3, 7), &mut Skip).unwrap();
        assert!(log.map_edge(6.).is_none());
        // Described again: replaced, not added.
        reply(&mut log, 7., GRAPH, &graph(&[7]), &mut Skip).unwrap();
        assert_eq!(log.map_edges.iter().map(|e| (e.id, e.seen)).collect::<Vec<_>>(), [(7, 7.), (1 << 45, 1.)]);
    }

    #[test]
    fn a_whole_city_is_kept_and_a_bare_repeat_takes_nothing_away() {
        let ids: Vec<u64> = (1..=3000).collect();
        let mut log = Log::default();
        reply(&mut log, 1., GRAPH, &graph(&ids), &mut Skip).unwrap();
        let bare: Vec<u8> = ids.iter().chain(&[9999]).flat_map(|&id| nested(4, &uint(26, id))).collect();
        reply(&mut log, 1.1, &format!("{GRAPH}?type=main"), &nested(1, &bare), &mut Skip).unwrap();
        reply(&mut log, 2., MATCH, &on(1, 3000), &mut Skip).unwrap();
        let e = log.map_edge(2.).unwrap();
        assert_eq!((log.map_edges.len(), e.line.len(), e.limit, e.bridge), (3000, 2, 50, true));
        // The next region: a live window drops the oldest roads first.
        reply(&mut log, 3., GRAPH, &graph(&(2001..=5000).collect::<Vec<_>>()), &mut Skip).unwrap();
        let next = log.carried_edges();
        assert_eq!((log.map_edges.len(), next.len()), (5000, MAX_CARRIED));
        assert!(next.is_sorted_by_key(|e| e.id) && (2001..=5000).all(|id| next.binary_search_by_key(&id, |e| e.id).is_ok()));
        // The inspector counts them all and lists the first.
        let mut d = Details::new();
        reply(&mut Log::default(), 0., GRAPH, &graph(&ids), &mut d).unwrap();
        assert!(d.len() == MAX_LISTED + 2 && d.iter().any(|(l, v)| l == "Edges" && *v == Value::Num(3000.)));
    }

    #[test]
    fn matched_points_trace_a_road_nobody_described() {
        // 10 m along the equator, and the car waiting at the end.
        let step = 10. / 6_371_000. / LONGITUDE;
        let mut log = Log::default();
        for (t, x) in [(1., 1.), (2., 2.), (3., 3.), (4., 3.), (5., 3.), (20., 9.)] {
            reply(&mut log, t, MATCH, &on_at(1, 7, (x * step) as i32), &mut Skip).unwrap();
        }
        let road = log.map_road(3.5).unwrap();
        assert_eq!((road.line.len(), road.raised), (3, None));
        // One point is no line, and an old match no road.
        assert!(log.map_road(20.).is_none() && log.map_road(9.).is_none());
        // Off the road network.
        reply(&mut log, 21., MATCH, &on_at(3, 7, 0), &mut Skip).unwrap();
        assert!(log.map_road(21.).is_none());
        // A description says more.
        reply(&mut log, 22., GRAPH, &graph(&[7, 8]), &mut Skip).unwrap();
        assert_eq!(log.map_road(3.5).unwrap().raised, Some(true));
        // The recording is complete: nobody drove on 8.
        log.drop_unmatched_edges();
        assert_eq!(log.map_edges.iter().map(|e| e.id).collect::<Vec<_>>(), [7]);
    }

    #[test]
    fn damaged_and_unknown_replies_change_nothing() {
        for (name, whole) in [(MATCH, on(1, 300)), (GRAPH, graph(&[7, 8]))] {
            for n in 0..whole.len() {
                let mut log = Log::default();
                // A cut between two fields reads as a shorter reply.
                reply(&mut log, 0., name, &whole[..n], &mut Skip);
                assert!(log.map_edges.is_empty(), "{n}");
            }
        }
        let mut log = Log::default();
        assert!(reply(&mut log, 0., "/tm_server/getVehicleState", &on(1, 7), &mut Skip).is_none());
        assert!(log.matches.is_empty());
    }

    #[test]
    fn the_inspector_names_what_it_read() {
        let mut d = Details::new();
        reply(&mut Log::default(), 0., GRAPH, &graph(&[7]), &mut d).unwrap();
        assert!(d.iter().any(|(l, v)| l == "Edge 1" && format!("{v:?}").contains("7 · Primary road · 2 lanes · bridge · 50 km/h")), "{d:?}");
    }
}
