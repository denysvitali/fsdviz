//! Checks what was actually written, with the readers' own decoder.
use crate::store::{objects, Result, Store};
use map_format::proto::{DebugTile, Line, Material, RenderTile, SemanticTile, Snapshot, TileEntry};
use map_format::{TileId, RENDER_EXTENT, SEMANTIC_EXTENT};
use std::collections::{BTreeMap, HashMap, HashSet};

#[derive(Default)]
pub struct Report {
    /// The map must not be published with these.
    pub problems: Vec<String>,
    /// Seen at one place only. A few in a whole district don't keep the rest
    /// from being published.
    pub flaws: Vec<String>,
    /// Roads that ground, a wall or a missing roof is in the way of, from the
    /// compiler. Garages below a city have some whatever the rules do.
    pub shut: Vec<String>,
    pub triangles: usize,
    pub copies: usize,
    pub bytes: BTreeMap<&'static str, [u64; 2]>,
    pub area: f64,
    pub road: f64,
    /// Clipped pieces and centreline metres, including both carriageways.
    highways: BTreeMap<(String, String), (usize, f64)>,
    pavement: Vec<String>,
    booths: usize,
    missing_booths: Vec<String>,
    /// Catalogue entries that didn't fit the map, by name.
    unplaced: Vec<String>,
}

/// Along a tile's edge: position to heights of the ground there, in mm above
/// sea level.
type Rim = HashMap<i32, Vec<i32>>;

/// Problems worth listing before they repeat themselves.
const LISTED: usize = 48;

fn on_ground(m: Material) -> bool {
    use Material::*;
    matches!(m, Land | Grass | Woodland | Farmland | Sand | Rock | Gravel | Asphalt | Ballast | Pitch)
}

pub fn check(store: &Store, snapshot: &Snapshot) -> Result<Report> {
    let mut r = Report::default();
    let tiles = store.tiles(snapshot)?;
    for (i, region) in snapshot.regions.iter().enumerate() {
        if region.sources.is_empty() || region.sources.iter().any(|&s| s as usize >= snapshot.sources.len()) {
            r.problems.push(format!("region {i} {:?} has no valid sources", region.id));
        }
    }
    for s in &snapshot.sources {
        if s.credit.is_empty() || s.license.is_empty() { r.problems.push(format!("source {} lacks a credit or license", s.id)); }
    }
    for id in tiles.keys() {
        // A tile gives way to its children, so they have to cover it.
        for z in [12, 14] {
            if id.z <= z { continue; }
            let parent = id.ancestor(z);
            if !tiles.contains_key(&parent) { r.problems.push(format!("{id} has no parent {parent}")); }
            if id.z == z + 2 {
                let missing = parent.descendants(id.z).filter(|c| !tiles.contains_key(c)).count();
                if missing > 0 && parent.descendants(id.z).next() == Some(*id) { r.problems.push(format!("{parent} lacks {missing} children")); }
            }
        }
    }
    let mut rims: HashMap<(TileId, char), Rim> = HashMap::new();
    for (&id, entry) in &tiles {
        let known = r.problems.len();
        tile(store, id, entry, &mut r, &mut rims)?;
        for p in &mut r.problems[known..] { *p = format!("{id}: {p}"); }
    }
    for (id, _) in tiles.iter().filter(|t| t.0.z == 16) {
        for (mine, theirs, next) in [('e', 'w', TileId { x: id.x + 1, ..*id }), ('s', 'n', TileId { y: id.y + 1, ..*id })] {
            let (Some(a), Some(b)) = (rims.get(&(*id, mine)), rims.get(&(next, theirs))) else { continue };
            let gap = step(a, b);
            if gap > 20 { r.flaws.push(format!("{id} and {next} are {gap} mm apart in height")); }
        }
    }
    let close = tiles.keys().filter(|t| t.z == 16).count();
    if r.flaws.len() > (close / 100).max(3) { r.problems.push(format!("{} flaws in {close} tiles are too many", r.flaws.len())); }
    if !r.pavement.is_empty() {
        r.problems.push(format!("{} highway lanes missing pavement", r.pavement.len()));
    }
    if r.shut.len() > (close / 4).max(4) { r.problems.push(format!("{} roads without headroom in {close} tiles are too many", r.shut.len())); }
    Ok(r)
}

/// The most that two tiles differ in height along their common edge.
fn step(a: &Rim, b: &Rim) -> i32 {
    // A wall that crosses the edge or has a corner there has two heights a
    // hair apart, and the two tiles may round them to different places.
    let near = |rim: &Rim, k: i32| -> Vec<i32> { (k - 2..=k + 2).filter_map(|k| rim.get(&k)).flatten().copied().collect() };
    a.keys().filter(|k| b.contains_key(k)).filter_map(|&k| {
        let theirs = near(b, k);
        near(a, k).into_iter().flat_map(|x| theirs.iter().map(move |y| (x - y).abs())).min()
    }).max().unwrap_or(0)
}

fn tile(store: &Store, id: TileId, entry: &TileEntry, r: &mut Report, rims: &mut HashMap<(TileId, char), Rim>) -> Result<()> {
    for (name, object) in [("render", &entry.render), ("semantic", &entry.semantic), ("debug", &entry.debug)] {
        if let Some(o) = object {
            let sum = r.bytes.entry(name).or_default();
            *sum = [sum[0] + u64::from(o.size), sum[1] + u64::from(o.raw)];
        }
    }
    let Some(object) = &entry.render else {
        r.problems.push("no render tile".into());
        return Ok(());
    };
    let render: RenderTile = store.get(object)?;
    if (render.z, render.x, render.y) != (id.z.into(), id.x, id.y) { r.problems.push("render tile of another place".into()); }
    if render.meshes.is_empty() { r.problems.push("nothing to draw".into()); }
    let extent = RENDER_EXTENT as i32;
    let far = |v: i32| v < -extent || v > 2 * extent;
    for mesh in &render.meshes {
        let kind = mesh.kind();
        let t = match mesh.decode() {
            Ok(t) => t,
            Err(e) => {
                r.problems.push(format!("{kind:?}: {e}"));
                continue;
            }
        };
        r.triangles += t.indices.len() / 3;
        if t.vertices.iter().any(|v| far(v.at[0]) || far(v.at[1])) { r.flaws.push(format!("{id}: {kind:?} strays from the tile")); }
        let up = t.indices.chunks(3).map(|f| {
            let [a, b, c] = [f[0], f[1], f[2]].map(|i| t.vertices[i as usize].at.map(i64::from));
            // y runs south.
            -((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
        });
        if (on_ground(kind) || matches!(kind, Material::PaintWhite | Material::PaintYellow | Material::PaintRed | Material::Water)) && up.clone().any(|n| n < 0) {
            r.problems.push(format!("{kind:?} faces down"));
        }
        if id.z == 16 && on_ground(kind) {
            for v in &t.vertices {
                let [x, y, h] = v.at;
                let h = render.base_cm * 10 + h;
                for (side, on, along) in [('w', x == 0, y), ('e', x == extent, y), ('n', y == 0, x), ('s', y == extent, x)] {
                    if on { rims.entry((id, side)).or_default().entry(along).or_default().push(h); }
                }
            }
        }
    }
    for set in &render.instances {
        match set.decode() {
            Ok(copies) => {
                r.copies += copies.len();
                if copies.iter().any(|c| !(0..extent + 1).contains(&c.at[0]) || !(0..extent + 1).contains(&c.at[1]) || !(1..=120_000).contains(&c.height) || c.width < 1) {
                    r.problems.push(format!("{:?} out of place or size", set.model()));
                }
            }
            Err(e) => r.problems.push(format!("{:?}: {e}", set.model())),
        }
    }
    let [lo, hi] = crate::tiles::range(&render);
    if [lo, hi] != [entry.min_cm, entry.max_cm] { r.problems.push("the index has other heights".into()); }
    if hi - lo > 500_000 || lo < -50_000 { r.problems.push(format!("heights from {lo} to {hi} cm")); }
    let roads = entry.semantic.as_ref().map(|o| store.get::<SemanticTile>(o)).transpose()?;
    if let Some(t) = &roads { semantic(t, id, r); }
    if let Some(o) = &entry.debug {
        let d: DebugTile = store.get(o)?;
        if (d.x, d.y) != (id.x, id.y) { r.problems.push("debug tile of another place".into()); }
        if let Some(t) = &roads { check_lanes(t, &d, r); }
        r.booths += d.features.iter().filter(|f| f.tags.get("barrier").is_some_and(|s| s == "toll_booth")).count();
        for n in &d.notes {
            let list = match n.stage.as_str() {
                "pavement" => &mut r.pavement,
                crate::headroom::STAGE => &mut r.shut,
                "toll" => &mut r.missing_booths,
                crate::solid::landmarks::STAGE => &mut r.unplaced,
                _ => continue,
            };
            let (lat, lon) = id.at(f64::from(n.x) / SEMANTIC_EXTENT, f64::from(n.y) / SEMANTIC_EXTENT);
            list.push(format!("{:.6}, {:.6}: {}", lat.to_degrees(), lon.to_degrees(), n.text));
        }
    }
    if id.z == 14 && entry.semantic.is_some() { r.area += (id.metres() / 1000.).powi(2); }
    debug_assert!(objects(entry).count() > 0);
    Ok(())
}

/// Pavement probes only see the lanes that survived compilation. Cross-check
/// each piece of a wide carriageway against the original total as well.
fn check_lanes(t: &SemanticTile, debug: &DebugTile, r: &mut Report) {
    let declared: HashMap<_, _> = debug.features.iter().filter_map(|f| {
        let class = f.tags.get("highway")?.as_str();
        if !matches!(class, "motorway" | "motorway_link" | "trunk" | "trunk_link") { return None; }
        let lanes = f.tags.get("lanes")?.trim().parse::<u32>().ok()?;
        (4..=24).contains(&lanes).then_some((f.id, (lanes, &f.source)))
    }).collect();
    for road in &t.roads {
        if let Some(&(lanes, source)) = declared.get(&road.id) {
            if road.lanes != lanes {
                r.problems.push(format!("{source} has {lanes} tagged lanes but a piece has {}", road.lanes));
            }
        }
    }
}

fn semantic(t: &SemanticTile, id: TileId, r: &mut Report) {
    if (t.x, t.y) != (id.x, id.y) { r.problems.push("semantic tile of another place".into()); }
    let extent = SEMANTIC_EXTENT as i32;
    let inside = |l: &Line| l.x.len() == l.y.len() && l.points().all(|p| p.iter().all(|v| (0..=extent).contains(v)));
    let polygons = t.areas.iter().map(|a| ("area", &a.polygon)).chain(t.paint.iter().map(|p| ("paint", &p.polygon))).chain(t.buildings.iter().map(|b| ("building", &b.polygon)));
    let mut bad: BTreeMap<&str, usize> = BTreeMap::new();
    for (what, polygon) in polygons {
        let ok = polygon.as_ref().is_some_and(|p| !p.rings.is_empty() && p.rings.iter().all(|r| r.x.len() > 2 && inside(r)));
        if !ok { *bad.entry(what).or_default() += 1; }
    }
    let metres = id.metres() / SEMANTIC_EXTENT;
    let mut ends: HashMap<u64, usize> = HashMap::new();
    for road in &t.roads {
        let Some(line) = road.line.as_ref().filter(|l| l.x.len() > 1 && inside(l)) else {
            *bad.entry("road").or_default() += 1;
            continue;
        };
        let points: Vec<_> = line.points().collect();
        let length = points.windows(2).map(|w| f64::from(w[1][0] - w[0][0]).hypot(f64::from(w[1][1] - w[0][1]))).sum::<f64>() * metres;
        r.road += length;
        if matches!(road.class.as_str(), "motorway" | "motorway_link" | "trunk" | "trunk_link") {
            let total = r.highways.entry((road.class.clone(), format!("{:?}", road.structure()))).or_default();
            total.0 += 1;
            total.1 += length;
            if road.lanes_forward > road.lanes || road.oneway && road.lanes_forward != road.lanes {
                *bad.entry("highway lane directions").or_default() += 1;
            }
        }
        // The unit's plane and the way's true metres can differ a little.
        let limit = (map_roads::width_limit(&road.class, road.lanes) * 100.1).ceil() as u32;
        if !(100..=limit).contains(&road.width_cm) || road.lanes == 0 { *bad.entry("road width").or_default() += 1; }
        for n in [road.from, road.to] { *ends.entry(n).or_default() += 1; }
    }
    let mut ids = HashSet::new();
    for c in &t.crossings {
        if !ids.insert(c.id) { *bad.entry("repeated crossing").or_default() += 1; }
        if c.zebra && c.stripes == 0 { *bad.entry("zebra without bars").or_default() += 1; }
    }
    r.problems.extend(bad.into_iter().map(|(what, n)| format!("{n} × bad {what}")));
}

impl Report {
    pub fn print(&self) {
        let [render, _] = self.bytes.get("render").copied().unwrap_or_default();
        println!("{} triangles, {} props, {:.1} km² of streets, {:.1} km of road", self.triangles, self.copies, self.area, self.road / 1000.);
        for (name, [size, raw]) in &self.bytes { println!("{name:>9}: {:.2} MB stored, {:.2} MB raw", *size as f64 / 1e6, *raw as f64 / 1e6); }
        if self.area > 0. { println!("   render: {:.2} MB per km²", render as f64 / 1e6 / self.area); }
        for ((class, structure), (pieces, metres)) in &self.highways {
            println!("   {class} {structure}: {pieces} pieces, {:.2} km", metres / 1000.);
        }
        if self.booths > 0 {
            println!("   {} toll nodes, {} without a cabin", self.booths, self.missing_booths.len());
        }
        for list in [&self.pavement, &self.flaws, &self.shut, &self.missing_booths, &self.unplaced] {
            for f in list.iter().take(LISTED) { println!("△ {f}"); }
            if list.len() > LISTED { println!("△ … {} more", list.len() - LISTED); }
        }
        for p in self.problems.iter().take(LISTED) { println!("✗ {p}"); }
        if self.problems.len() > LISTED { println!("✗ … {} more", self.problems.len() - LISTED); }
        match (self.problems.len(), self.flaws.len() + self.shut.len() + self.missing_booths.len() + self.unplaced.len()) {
            (0, 0) => println!("✓ valid"),
            (0, n) => println!("✓ usable, {n} flaws to fix"),
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validation_catches_a_lost_toll_bank_even_when_the_remaining_lane_is_paved() {
        let mut source = map_format::proto::Feature { id: 7, source: "way 7".into(), ..Default::default() };
        source.tags.insert("highway".into(), "motorway_link".into());
        source.tags.insert("lanes".into(), "22".into());
        let d = DebugTile { features: vec![source], ..Default::default() };
        let road = |lanes| map_format::proto::Road { id: 7, lanes, ..Default::default() };
        let t = SemanticTile { roads: vec![road(22), road(1), road(22)], ..Default::default() };
        let mut r = Report::default();
        check_lanes(&t, &d, &mut r);
        assert_eq!(r.problems, ["way 7 has 22 tagged lanes but a piece has 1"]);
    }

    #[test]
    fn a_wall_on_the_edge_is_no_gap_but_a_step_between_tiles_is() {
        let rim = |points: &[(i32, i32)]| { let mut r = Rim::new(); for &(k, h) in points { r.entry(k).or_default().push(h); } r };
        // The wall's foot and top, in one tile a unit further on.
        let one = rim(&[(0, 100), (400, 104), (401, 3900), (900, 3910)]);
        let other = rim(&[(0, 100), (401, 104), (402, 3900), (900, 3910)]);
        assert_eq!([step(&one, &other), step(&other, &one)], [0, 0]);
        assert_eq!(step(&one, &rim(&[(0, 130), (400, 134), (401, 3930), (900, 3940)])), 30);
        assert_eq!(step(&one, &rim(&[(0, 100), (900, 104)])), 3806);
    }
}
