//! Audit the road compiler directly, including way splits before clipping,
//! and both sides of unit boundaries. No render tiles or store required.
use super::{spread, Library, Region, Result};
use map_core::{geom, Frame, Geometry, Ground, Id, Inputs, Road, Roads, Structure, TollFan, TollTaper, P};
use map_format::TileId;
use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

mod clearance;
pub mod parts;

#[derive(Clone, Copy, PartialEq, prost::Message)]
struct Crossing {
    #[prost(double, tag = "1")]
    along: f64,
    #[prost(double, tag = "2")]
    height: f64,
    #[prost(double, tag = "3")]
    width: f64,
    #[prost(uint32, tag = "4")]
    lanes: u32,
    #[prost(uint32, tag = "5")]
    forward: u32,
    #[prost(enumeration = "Structure", tag = "6")]
    structure: i32,
}

#[derive(Default)]
struct Unit {
    pieces: BTreeMap<Structure, (usize, f64)>,
    ways: BTreeSet<Id>,
    edges: BTreeMap<(TileId, Id), Vec<Crossing>>,
    banks: BTreeMap<Id, u32>,
    junctions: usize,
    crossings: usize,
    steep: Vec<(f64, String)>,
    errors: Vec<String>,
}

fn highway(class: &str) -> bool {
    matches!(class, "motorway" | "motorway_link" | "trunk" | "trunk_link")
}

/// Parameter interval inside the unit. A long bore can cross the entire
/// square with neither of its mapped endpoints inside it.
fn clip(a: P, b: P, half: f64) -> Option<[f64; 2]> {
    let (mut lo, mut hi) = (0f64, 1f64);
    for i in 0..2 {
        let d = b[i] - a[i];
        if d.abs() < 1e-9 {
            if a[i].abs() > half { return None; }
        } else {
            let (x, y) = ((-half - a[i]) / d, (half - a[i]) / d);
            lo = lo.max(x.min(y));
            hi = hi.min(x.max(y));
        }
    }
    (hi > lo).then_some([lo, hi])
}

/// Walk the source way from split to split. Check the original node IDs,
/// since smoothing and adjusting a bridge end can move its coordinates.
fn missing(nodes: &[(u64, P)], ends: &[(u64, u64)], half: f64) -> Option<P> {
    let mut start = 0;
    for (i, &(to, _)) in nodes.iter().enumerate().skip(1) {
        if i + 1 < nodes.len() && !ends.iter().any(|&(a, b)| a == to || b == to) { continue; }
        let from = nodes[start].0;
        let run = &nodes[start..=i];
        start = i;
        if ends.contains(&(from, to)) || ends.contains(&(to, from)) { continue; }
        for w in run.windows(2) {
            let (a, b) = (w[0].1, w[1].1);
            if let Some([s, t]) = clip(a, b, half) {
                if a.distance(b) * (t - s) >= 0.05 { return Some(a.lerp(b, (s + t) / 2.)); }
            }
        }
    }
    None
}

fn place(frame: Frame, p: P) -> String {
    let (lat, lon) = frame.unproject(p);
    format!("{lat:.6},{lon:.6}")
}

impl Unit {
    fn inspect(inputs: &Inputs, roads: &Roads, ground: &Ground) -> Self {
        let mut unit = Self::default();
        let frame = inputs.frame;
        let mut ends: BTreeMap<Id, Vec<_>> = BTreeMap::new();
        let mut nodes: BTreeMap<u64, Vec<_>> = BTreeMap::new();
        for (i, r) in roads.roads.iter().enumerate().filter(|(_, r)| highway(&r.class)) {
            ends.entry(r.id).or_default().push((r.from, r.to));
            for (node, i) in [(r.from, 0), (r.to, r.line.len() - 1)] {
                let p = r.line[i];
                if p.abs().max_element() <= frame.side / 2. {
                    nodes.entry(node).or_default().push((r.heights[i], r.id, p));
                }
            }
            unit.road(frame, r, ground, roads.toll_tapers.get(&i));
        }
        for fan in &roads.toll_fans {
            unit.bank(frame, fan, |p| ground.floor(p));
        }
        // Check only shared graph nodes. Two stacked roads can cross
        // on the map without joining, even within a single tunnel.
        for (node, mut arms) in nodes {
            if arms.len() < 2 { continue; }
            unit.junctions += 1;
            arms.sort_by(|a, b| a.0.total_cmp(&b.0));
            let (lo, a, p) = arms[0];
            let (hi, b, _) = arms[arms.len() - 1];
            if hi - lo > 0.05 {
                unit.errors.push(format!("node {node} between ways {} and {} steps {:.3} m at {}", a.number(), b.number(), hi - lo, place(frame, p)));
            }
        }
        for f in &inputs.features {
            if !f.tag("highway").is_some_and(highway) || !map_roads::drivable(&f.tags) { continue; }
            let Geometry::Line(nodes) = &f.geometry else { continue };
            if let Some(p) = missing(nodes, ends.get(&f.id).map_or(&[], Vec::as_slice), frame.side / 2.) {
                unit.errors.push(format!("way {} missing at {}", f.id.number(), place(frame, p)));
            }
        }
        unit.crossings = clearance::check(frame, roads, ground, &mut unit.errors);
        unit
    }

    fn edge(&mut self, frame: Frame, p: P, id: Id, crossing: impl Fn(f64) -> Crossing) {
        let [x, y] = frame.fraction(p);
        for (dx, dy, along) in [(-1, 0, y), (1, 0, y), (0, -1, x), (0, 1, x)] {
            let tile = frame.tile;
            let edge = if dx == 0 { y } else { x };
            if (edge - if dx + dy < 0 { 0. } else { 1. }).abs() > 1e-9 { continue; }
            let other = TileId { x: tile.x.saturating_add_signed(dx), y: tile.y.saturating_add_signed(dy), ..tile };
            self.edges.entry((other, id)).or_default().push(crossing(along));
        }
    }

    /// A single mapped link can feed an entire row of toll lanes. Its
    /// centreline can agree while a channel vanishes at the tile edge.
    /// Keep the booth ID distinct from the road ID in part reports.
    fn bank(&mut self, frame: Frame, bank: &TollFan, floor: impl Fn(P) -> f64) {
        if frame.fraction(bank.centre).iter().all(|x| (0. ..1.).contains(x)) {
            self.banks.insert(bank.booth, bank.channels);
        }
        for [a, b] in bank.paths() {
            let Some([s, t]) = clip(a, b, frame.side / 2.) else { continue };
            if a.distance(b) * (t - s) < 1e-6 { continue; }
            for u in [s, t] {
                let p = a.lerp(b, u);
                self.edge(frame, p, bank.booth, |along| Crossing {
                    along, height: floor(p), width: bank.pitch * f64::from(bank.channels) * frame.scale(p),
                    lanes: bank.channels, forward: bank.channels, structure: Structure::Ground as i32,
                });
            }
        }
    }

    fn road(&mut self, frame: Frame, road: &Road, ground: &Ground, taper: Option<&TollTaper>) {
        let (mut length, mut worst) = (0., (0., P::ZERO));
        for (w, h) in road.line.windows(2).zip(road.heights.windows(2)) {
            let (a, b) = (w[0], w[1]);
            let Some([s, t]) = clip(a, b, frame.side / 2.) else { continue };
            let level = |u: f64| match road.structure {
                Structure::Ground => ground.floor(a.lerp(b, u)),
                _ => h[0] + (h[1] - h[0]) * u,
            };
            let span = a.distance(b) * (t - s);
            if span < 1e-6 { continue; }
            length += span;
            for u in [s, t] {
                let p = a.lerp(b, u);
                self.edge(frame, p, road.id, |along| {
                    let extra = taper.map_or(0., |t| t.extra(geom::project(&road.line, p).0 / geom::length(&road.line).max(0.01)));
                    Crossing {
                        along, height: level(u), width: (road.width + 2. * extra) * frame.scale(p),
                        lanes: road.lanes, forward: road.forward, structure: road.structure as i32,
                    }
                });
            }
            if span < 0.3 { continue; }
            let n = (span / 3.).ceil();
            let mut previous = level(s);
            for j in 1..=n as usize {
                let u = s + (t - s) * (j as f64 / n);
                let z = level(u);
                let grade = (z - previous).abs() * n / span;
                if grade > worst.0 { worst = (grade, a.lerp(b, u)); }
                previous = z;
            }
        }
        if length == 0. { return; }
        self.ways.insert(road.id);
        let total = self.pieces.entry(road.structure).or_default();
        total.0 += 1;
        total.1 += length;
        if worst.0 > 0.15 {
            self.steep.push((worst.0, format!("{} {:?} way {} at {}", road.class, road.structure, road.id.number(), place(frame, worst.1))));
        }
    }
}

/// Compare by position along the edge. One way can cross it several times
/// and the two frames can have slightly different metres per unit.
fn seams(units: &BTreeMap<TileId, Unit>) -> (usize, Vec<String>) {
    let mut checked = 0;
    let mut errors = vec![];
    for (&tile, unit) in units {
        for (&(other, id), a) in &unit.edges {
            let Some(neighbour) = units.get(&other) else { continue };
            let b = neighbour.edges.get(&(tile, id));
            if other < tile && b.is_some() { continue; }
            let sorted = |mut v: Vec<Crossing>| {
                v.sort_by(|a, b| a.along.total_cmp(&b.along));
                v.dedup_by(|a, b| (a.along - b.along).abs() < 1e-9 && (a.height - b.height).abs() < 0.001
                    && a.lanes == b.lanes && a.forward == b.forward && a.structure == b.structure && (a.width - b.width).abs() < 0.001);
                v
            };
            let (a, b) = (sorted(a.clone()), sorted(b.cloned().unwrap_or_default()));
            if a.len() != b.len() {
                errors.push(format!("{tile} / {other} {} has {} vs {} crossings", id.describe(), a.len(), b.len()));
                continue;
            }
            for (a, b) in a.into_iter().zip(b) {
                checked += 1;
                let (dx, dz) = ((a.along - b.along).abs() * tile.metres(), (a.height - b.height).abs());
                if a.lanes != b.lanes || a.forward != b.forward || a.structure != b.structure || (a.width - b.width).abs() > 0.05 {
                    let describe = |c: Crossing| format!("{:?} {}/{} lanes forward, {:.3} m wide", c.structure(), c.forward, c.lanes, c.width);
                    errors.push(format!("{tile} / {other} {} changes from {} to {}", id.describe(), describe(a), describe(b)));
                }
                if dx > 0.05 || dz > 0.05 {
                    errors.push(format!("{tile} / {other} {} differs by {dx:.3} m across and {dz:.3} m vertically", id.describe()));
                }
            }
        }
    }
    (checked, errors)
}

pub fn check(regions: &[Region], cache: &Path, threads: usize, report: Option<&Path>) -> Result<()> {
    if report.is_some() && regions.len() != 1 { return Err("write a highway report for one region or part at a time".into()); }
    let mut units = BTreeMap::new();
    for region in regions {
        let library = Library::open(region, cache)?;
        let reports = spread(threads, library.units(), |&tile| {
            let mut inputs = library.inputs(tile)?;
            map_ingest::recognize_plazas(&mut inputs);
            let (roads, ground) = map_roads::build(&inputs);
            Ok((tile, Unit::inspect(&inputs, &roads, &ground)))
        })?;
        println!("{} reviewed {} units", region.id, reports.len());
        for (tile, report) in reports {
            if units.insert(tile, report).is_some() { return Err(format!("duplicate unit {tile}, check overlapping regions separately").into()); }
        }
    }
    let (checked, mut errors) = seams(&units);
    let mut ways = BTreeSet::new();
    let mut pieces = BTreeMap::<_, (usize, f64)>::new();
    let mut steep = vec![];
    let mut banks = BTreeMap::new();
    let mut junctions = 0;
    let mut crossings = 0;
    for (tile, unit) in &units {
        banks.extend(unit.banks.iter().map(|(&id, &n)| (id, n)));
        junctions += unit.junctions;
        crossings += unit.crossings;
        errors.extend(unit.errors.iter().map(|e| format!("{tile} {e}")));
        steep.extend(unit.steep.iter().cloned());
        ways.extend(unit.ways.iter().copied());
        for (&structure, &(count, length)) in &unit.pieces {
            let total = pieces.entry(structure).or_default();
            total.0 += count;
            total.1 += length;
        }
    }
    println!("{} highway ways, {checked} edge crossings, {junctions} shared nodes", ways.len());
    println!("{crossings} bridge and tunnel crossings checked for clearance");
    if !banks.is_empty() {
        println!("{} payment channels in {} reconstructed toll banks", banks.values().sum::<u32>(), banks.len());
    }
    for (structure, (count, metres)) in pieces { println!("   {structure:?}  {count} pieces, {:.2} km", metres / 1000.); }
    // The terrain is an estimate. Report high gradients for inspection
    // separately from hard failures in coverage or continuity.
    steep.sort_by(|a, b| b.0.total_cmp(&a.0));
    println!("{} pieces with a local grade over 15%", steep.len());
    for (grade, label) in steep { println!("   {:.1}% {label}", grade * 100.); }
    for e in &errors { eprintln!("{e}"); }
    if !errors.is_empty() { return Err(format!("{} highway geometry errors", errors.len()).into()); }
    if ways.is_empty() { return Err("no highways in the selected units".into()); }
    if let Some(path) = report { parts::save(&regions[0].id, &units, path)?; }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_missing_middle_piece_crosses_the_unit_between_distant_nodes() {
        let line = [(-40., 1), (-30., 2), (30., 3), (40., 4)].map(|(x, id)| (id, P::new(x, 5.)));
        assert_eq!(missing(&line, &[(1, 2), (4, 3)], 10.), Some(P::new(0., 5.)));
        assert_eq!(missing(&line, &[(3, 2)], 10.), None);
        assert_eq!(missing(&line, &[(4, 1)], 10.), None);
        assert_eq!(missing(&line, &[], 4.), None);
    }

    #[test]
    fn a_motorway_exit_must_meet_the_deck_even_away_from_a_tile_edge() {
        let mut inputs = map_core::fixture::town();
        inputs.features.truncate(2);
        let middle = (2, P::ZERO);
        for (feature, (class, nodes)) in inputs.features.iter_mut().zip([
            ("motorway", [(1, P::new(-60., 0.)), middle, (3, P::new(60., 0.))]),
            ("motorway_link", [middle, (4, P::new(25., 8.)), (5, P::new(60., 35.))]),
        ]) {
            feature.id = Id::new(map_core::Kind::OsmWay, nodes[0].0);
            feature.tags = [("highway".into(), class.into()), ("bridge".into(), "yes".into())].into();
            feature.geometry = Geometry::Line(nodes.to_vec());
        }
        let (mut roads, ground) = map_roads::build(&inputs);
        let before = Unit::inspect(&inputs, &roads, &ground);
        assert_eq!(before.junctions, 1);
        assert!(before.errors.is_empty());
        let exit = roads.roads.iter().position(|r| r.class == "motorway_link").unwrap();
        roads.roads[exit].heights[0] += 1.5;
        let report = Unit::inspect(&inputs, &roads, &ground);
        assert_eq!(report.errors.len(), 1);
        assert!(report.errors[0].contains("1.500 m"));
        roads.roads[exit].heights[0] -= 1.5;
        assert!(Unit::inspect(&inputs, &roads, &ground).errors.is_empty());
    }

    #[test]
    fn toll_channels_must_match_even_when_the_through_road_is_unchanged() {
        let a = map_core::fixture::town().frame.tile;
        let b = TileId { x: a.x + 1, ..a };
        let unit = |tile, side, channels| {
            let mut u = Unit::default();
            let frame = Frame::new(tile);
            let centre = P::X * (side * frame.side / 2. - 10.);
            let fan = TollFan {
                booth: Id::new(map_core::Kind::OsmNode, 55), register: None, centre, along: P::X, channels, pitch: 5.,
                edges: map_core::TollEdges::Median, approach: [38.; 2], merges: [None; 2], bars: vec![], noses: vec![],
                apron: map_core::Polygon::rectangle([centre - 48., centre + 48.]),
            };
            u.bank(frame, &fan, |_| 400.);
            u
        };
        let mut units = BTreeMap::from([(a, unit(a, 1., 4)), (b, unit(b, -1., 4))]);
        assert_eq!(seams(&units), (4, vec![]));
        assert_eq!(units[&a].banks.len(), 1);
        assert!(units[&b].banks.is_empty());
        units.insert(b, unit(b, -1., 3));
        assert!(seams(&units).1[0].contains("osm node 55 has 4 vs 3 crossings"));
        units.insert(b, Unit::default());
        assert_eq!(seams(&units).1.len(), 1);
    }

    #[test]
    fn repeated_edge_crossings_must_match_in_both_units() {
        let a = map_core::fixture::town().frame.tile;
        let b = TileId { x: a.x + 1, ..a };
        let mut units = BTreeMap::from([(a, Unit::default()), (b, Unit::default())]);
        let id = Id(7);
        let at = |along, height| Crossing { along, height, width: 7.5, lanes: 2, forward: 2, structure: Structure::Tunnel as i32 };
        units.get_mut(&a).unwrap().edges.insert((b, id), vec![at(0.4, 440.), at(0.2, 410.), at(0.2, 410.)]);
        assert_eq!(seams(&units).1.len(), 1);
        units.get_mut(&b).unwrap().edges.insert((a, id), vec![at(0.2, 410.04), at(0.4, 440.)]);
        assert_eq!(seams(&units), (2, vec![]));
        let original = at(0.4, 440.);
        for changed in [
            Crossing { height: 440.06, ..original },
            Crossing { lanes: 3, ..original },
            Crossing { forward: 1, ..original },
            Crossing { width: 7.56, ..original },
            Crossing { structure: Structure::Bridge as i32, ..original },
        ] {
            units.get_mut(&b).unwrap().edges.get_mut(&(a, id)).unwrap()[1] = changed;
            assert_eq!(seams(&units).1.len(), 1);
        }
    }
}
