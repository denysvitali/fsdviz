//! The terrain far from a long deck's ends can be a mountain ridge
//! above a tunnel or a river valley below a viaduct. Estimate a common
//! profile from both ends, including way splits outside the unit.
use crate::areas::{Item, Place, Shape};
use crate::cache::Lock;
use crate::{dem, Error};
use map_core::{geom, Bore, Frame, Structure};
use map_format::{TileId, UNIT};
use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

pub fn highway<'a>(tags: impl Iterator<Item = (&'a str, &'a str)>) -> Option<Structure> {
    let (mut road, mut tunnel, mut bridge) = (false, false, false);
    for tag in tags {
        match tag {
            ("highway", "motorway" | "trunk" | "motorway_link" | "trunk_link") => road = true,
            ("tunnel", "yes" | "true" | "1") => tunnel = true,
            ("bridge", value) if !matches!(value, "no" | "false" | "0") => bridge = true,
            _ => {}
        }
    }
    match (road, tunnel, bridge) {
        (true, true, false) => Some(Structure::Tunnel),
        (true, false, true) => Some(Structure::Bridge),
        _ => None,
    }
}

pub struct Run {
    ramp: bool,
    kind: Structure,
    stations: Vec<(u64, f64)>,
    pub ends: [[Place; 4]; 2],
}

type Vertex = (Structure, u64);
type Graph = BTreeMap<Vertex, (Place, BTreeSet<u64>)>;

/// Solve mainlines first. Follow the links separately up to each fork
/// on a mainline, irrespective of the drawing direction of either road.
pub fn runs(items: &[Item]) -> Vec<Run> {
    let mut main = Graph::new();
    let mut links = Graph::new();
    for item in items {
        let Shape::Line(line) = &item.shape else { continue };
        let Some(kind) = highway(item.tags.iter().map(|(k, v)| (k.as_str(), v.as_str()))) else { continue };
        let graph = if item.tags["highway"].ends_with("_link") { &mut links } else { &mut main };
        for w in line.windows(2) {
            if w[0].0 == w[1].0 { continue; }
            for i in [0, 1] {
                graph.entry((kind, w[i].0)).or_insert_with(|| (w[i].1, BTreeSet::new())).1.insert(w[1 - i].0);
            }
        }
    }
    let mut out = vec![];
    follow(&main, None, &mut out);
    follow(&links, Some(&main), &mut out);
    out
}

fn follow(graph: &Graph, main: Option<&Graph>, out: &mut Vec<Run>) {
    let attached = |v| main.is_some_and(|g| g.contains_key(&v));
    let mut used = BTreeSet::new();
    for (&(kind, start), (_, links)) in graph {
        if links.len() != 1 && !attached((kind, start)) { continue; }
        for &next in links {
            if used.contains(&(kind, start, next)) { continue; }
            let mut nodes = vec![start];
            let (mut previous, mut here) = (start, next);
            loop {
                if !used.insert((kind, here, previous)) { break; }
                nodes.push(here);
                let (_, neighbours) = &graph[&(kind, here)];
                if neighbours.len() == 1 || attached((kind, here)) {
                    if let Some(run) = Run::new(graph, kind, &nodes, main.is_some()) { out.push(run); }
                    break;
                }
                // Unknown height at an ambiguous underground fork.
                if neighbours.len() != 2 { break; }
                (previous, here) = (here, *neighbours.iter().find(|&&n| n != previous).unwrap());
            }
        }
    }
}

impl Run {
    fn new(graph: &Graph, kind: Structure, nodes: &[u64], ramp: bool) -> Option<Self> {
        let (place, _) = &graph[&(kind, nodes[0])];
        let frame = Frame::new(TileId::containing(place[0].to_radians(), place[1].to_radians(), UNIT));
        let mut line = vec![];
        let mut stations = vec![];
        let mut length = 0.;
        for &id in nodes {
            let ([lat, lon], _) = &graph[&(kind, id)];
            let p = frame.project(*lat, *lon);
            if let Some(&q) = line.last() { length += p.distance(q); }
            stations.push((id, length));
            line.push(p);
        }
        if length <= map_core::MARGIN { return None; }
        // Inside a bore look for cover. At a bridge sample
        // the approach, away from the drop into the valley.
        let ends = [false, true].map(|far| {
            let point = |d| geom::at(&line, if far { length - d } else { d }).unwrap().0;
            let end = point(0.);
            let back = (end - point(10.)).normalize_or_zero();
            [0., 4., 7., 10.].map(|d| {
                let p = if kind == Structure::Bridge { end + back * d } else { point(d) };
                let (lat, lon) = frame.unproject(p);
                [lat, lon]
            })
        });
        Some(Self { ramp, kind, stations, ends })
    }

    fn heights(&self, terrain: &[f64], out: &mut BTreeMap<(Structure, u64), f64>) {
        if terrain.iter().any(|v| !v.is_finite()) { return; }
        let depth = Bore::STREET.depth();
        let mut ends = [0, 4].map(|i| {
            let surface = terrain[i];
            if self.kind == Structure::Bridge {
                let approach = (terrain[i + 1] + terrain[i + 2] + terrain[i + 3]) / 3.;
                return surface.max(approach - 0.7);
            }
            let over = terrain[i + 1..i + 4].iter().copied().fold(surface, f64::max);
            (over - depth).min(surface)
        });
        let &(last, length) = self.stations.last().unwrap();
        // The terrain over a ramp junction is often a mountain. Use
        // the bore shared by the two roads as the height of the fork.
        let anchors = [self.stations[0].0, last].map(|node| {
            if self.ramp { out.get(&(self.kind, node)).copied() } else { None }
        });
        for (end, h) in ends.iter_mut().zip(anchors) { *end = h.unwrap_or(*end); }
        // A country extract can stop in mid-span at the border.
        if anchors.contains(&None) && (ends[0] - ends[1]).abs() > 0.1 * length {
            let z = if self.kind == Structure::Bridge { ends[0].max(ends[1]) } else { ends[0].min(ends[1]) };
            ends = [anchors[0].or(anchors[1]).unwrap_or(z); 2];
        }
        for &(id, s) in &self.stations {
            out.insert((self.kind, id), ends[0] + (ends[1] - ends[0]) * (s / length));
        }
    }
}

pub fn profiles(items: &[Item], cache: &Path, lock: &Lock) -> Result<BTreeMap<(Structure, u64), f64>, Error> {
    let mut out = BTreeMap::new();
    // Bound the number of DEM tiles decoded at a time.
    for batch in runs(items).chunks(8) {
        let places: Vec<_> = batch.iter().flat_map(|r| r.ends.into_iter().flatten()).collect();
        let heights = dem::points(cache, &lock.files, &places)?;
        for (run, terrain) in batch.iter().zip(heights.chunks_exact(8)) { run.heights(terrain, &mut out); }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::fixture;

    fn way(from: u64, to: u64, class: &str) -> Item {
        let frame = fixture::town().frame;
        let nodes = [from, to].map(|id| {
            let (lat, lon) = frame.unproject(map_core::P::new(id as f64 * 100., 0.));
            (id, [lat, lon])
        });
        Item::way(from * 100 + to, [("tunnel".into(), "yes".into()), ("highway".into(), class.into())].into(), nodes.to_vec()).unwrap()
    }

    #[test]
    fn a_reversed_way_and_a_service_fork_preserve_the_portal_grade() {
        let runs = runs(&[way(4, 2, "motorway"), way(1, 2, "motorway"), way(2, 7, "service")]);
        let [run] = runs.as_slice() else { panic!("expected one bore") };
        let mut heights = BTreeMap::new();
        run.heights(&[400., 406., 408., 410., 415., 419., 417., 420.8], &mut heights);
        assert!((heights[&(Structure::Tunnel, 2)] - 405.).abs() < 1e-3);
        assert_eq!(heights.len(), 3);
        run.heights(&[400., 400., 400., 400., 880., 885., 890., 895.], &mut heights);
        // The extract stopped inside the mountain.
        assert!(heights.values().all(|&z| (z - (400. - Bore::STREET.depth())).abs() < 1e-6));
    }

    #[test]
    fn a_viaduct_uses_its_banks_and_stops_at_a_tunnel() {
        let mut bridge = way(1, 4, "trunk");
        bridge.tags.remove("tunnel");
        bridge.tags.insert("bridge".into(), "viaduct".into());
        let runs = runs(&[bridge, way(4, 7, "trunk")]);
        assert_eq!(runs.len(), 2);
        let viaduct = runs.iter().find(|r| r.kind == Structure::Bridge).unwrap();
        let mut heights = BTreeMap::new();
        viaduct.heights(&[412., 420., 420., 420., 425., 424., 425., 425.], &mut heights);
        assert_eq!(heights[&(Structure::Bridge, 1)], 419.3);
        assert_eq!(heights[&(Structure::Bridge, 4)], 425.);
        assert!(heights.keys().all(|k| k.0 == Structure::Bridge));
    }

    #[test]
    fn short_disconnected_and_ambiguous_ways_supply_no_reference() {
        assert!(runs(&[way(1, 2, "motorway"), way(4, 5, "trunk")]).is_empty());
        assert!(runs(&[way(1, 4, "trunk"), way(4, 7, "trunk"), way(4, 8, "trunk")]).is_empty());
        assert!(runs(&[way(1, 5, "service")]).is_empty());
    }

    #[test]
    fn split_exit_ramps_start_at_the_main_bore_beneath_the_mountain() {
        let runs = runs(&[way(1, 4, "motorway"), way(4, 7, "motorway"), way(4, 6, "motorway_link"), way(8, 6, "trunk_link")]);
        let [through, exit] = runs.as_slice() else { panic!("expected two profiles") };
        let mut heights = BTreeMap::new();
        through.heights(&[400., 406., 408., 410., 410., 418., 417., 420.], &mut heights);
        let shared = heights[&(Structure::Tunnel, 4)];
        exit.heights(&[800., 800., 800., 800., 420., 428., 427., 430.], &mut heights);
        assert!((shared - 405.).abs() < 0.001);
        assert_eq!(heights[&(Structure::Tunnel, 4)], shared);
        assert!((heights[&(Structure::Tunnel, 6)] - 412.5).abs() < 0.001);
    }
}
