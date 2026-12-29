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

pub fn mainline<'a>(tags: impl Iterator<Item = (&'a str, &'a str)>) -> Option<Structure> {
    let (mut road, mut tunnel, mut bridge) = (false, false, false);
    for tag in tags {
        match tag {
            ("highway", "motorway" | "trunk") => road = true,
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
    kind: Structure,
    stations: Vec<(u64, f64)>,
    pub ends: [[Place; 4]; 2],
}

/// Follow a continuous mainline through way splits, regardless of the
/// drawing direction. Stop at branches. Links and access roads keep their
/// own profiles and join the mainline at its solved height.
pub fn runs(items: &[Item]) -> Vec<Run> {
    let mut graph: BTreeMap<(Structure, u64), (Place, BTreeSet<u64>)> = BTreeMap::new();
    for item in items {
        let Shape::Line(line) = &item.shape else { continue };
        let Some(kind) = mainline(item.tags.iter().map(|(k, v)| (k.as_str(), v.as_str()))) else { continue };
        for w in line.windows(2) {
            if w[0].0 == w[1].0 { continue; }
            for i in [0, 1] {
                graph.entry((kind, w[i].0)).or_insert_with(|| (w[i].1, BTreeSet::new())).1.insert(w[1 - i].0);
            }
        }
    }
    let mut used = BTreeSet::new();
    let mut out = vec![];
    for (&(kind, start), (place, links)) in &graph {
        if links.len() != 1 || used.contains(&(kind, start)) { continue; }
        let frame = Frame::new(TileId::containing(place[0].to_radians(), place[1].to_radians(), UNIT));
        let (mut here, mut previous) = (start, None);
        let mut points = vec![];
        let mut stations = vec![];
        let mut distance = 0.;
        loop {
            let ([lat, lon], next) = &graph[&(kind, here)];
            let p = frame.project(*lat, *lon);
            if let Some(&q) = points.last() { distance += p.distance(q); }
            stations.push((here, distance));
            points.push(p);
            if next.len() > 2 || !used.insert((kind, here)) { break; }
            let Some(&other) = next.iter().find(|&&n| Some(n) != previous) else {
                if distance > map_core::MARGIN {
                    // Inside a bore look for cover. At a bridge sample
                    // the approach, away from the drop into the valley.
                    let ends = [false, true].map(|far| {
                        let point = |d| geom::at(&points, if far { distance - d } else { d }).unwrap().0;
                        let end = point(0.);
                        let back = (end - point(10.)).normalize_or_zero();
                        [0., 4., 7., 10.].map(|d| {
                            let p = if kind == Structure::Bridge { end + back * d } else { point(d) };
                            let (lat, lon) = frame.unproject(p);
                            [lat, lon]
                        })
                    });
                    out.push(Run { kind, stations, ends });
                }
                break;
            };
            (previous, here) = (Some(here), other);
        }
    }
    out
}

impl Run {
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
        let length = self.stations.last().unwrap().1;
        // A country extract can stop in mid-span at the border.
        if (ends[0] - ends[1]).abs() > 0.1 * length {
            let z = if self.kind == Structure::Bridge { ends[0].max(ends[1]) } else { ends[0].min(ends[1]) };
            ends = [z; 2];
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
        assert!(runs(&[way(1, 5, "motorway_link")]).is_empty());
    }
}
