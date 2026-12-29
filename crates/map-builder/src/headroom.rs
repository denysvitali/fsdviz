//! Looks up from every road in a finished tile: nothing of the ground may lie
//! on a road in the open, every tunnel has a roof and room for its lanes, and
//! nothing stands across a road. Whatever stage went wrong, it shows here.
use crate::drape::Local;
use map_core::{geom, Note, Road, Roads, Structure, P};
use map_format::proto::{Material, RenderTile};
use map_format::RENDER_EXTENT;
use std::collections::BTreeMap;

pub const STAGE: &str = "headroom";

/// Metres between two places on a road, and how many of them in a row count.
const STEP: f64 = 2.;
const FEWEST: usize = 3;
/// Ground this far above a road lies on it, metres.
const ABOVE: f64 = 0.5;
/// Where the ceiling of a tunnel can be.
const CEILING: [f64; 2] = [1.9, 9.];
/// Where a wall across a road is looked for, metres above it.
const EYE: f64 = 1.4;
/// Bins along a tile's edge.
const BINS: i32 = 64;

fn earth(m: Material) -> bool {
    use Material::*;
    matches!(m, Land | Grass | Woodland | Farmland | Sand | Rock | Gravel | Ballast | Pitch)
}

/// Triangles by where they lie, in the tile's units.
struct Lid {
    bins: Vec<Vec<[[i32; 3]; 3]>>,
}

impl Lid {
    fn new(tile: &RenderTile, of: impl Fn(Material) -> bool) -> Self {
        let mut bins = vec![vec![]; (BINS * BINS) as usize];
        let bin = |v: i32| (v * BINS).div_euclid(RENDER_EXTENT as i32).clamp(0, BINS - 1);
        for mesh in tile.meshes.iter().filter(|m| of(m.kind())) {
            let Ok(t) = mesh.decode() else { continue };
            for f in t.indices.chunks_exact(3) {
                let corners = [f[0], f[1], f[2]].map(|i| t.vertices[i as usize].at);
                let [lo, hi] = [0, 1].map(|side| [0, 1].map(|k| { let v = corners.map(|c| c[k]); bin(if side == 0 { v.into_iter().min().unwrap_or(0) } else { v.into_iter().max().unwrap_or(0) }) }));
                for y in lo[1]..=hi[1] { for x in lo[0]..=hi[0] { bins[(y * BINS + x) as usize].push(corners); } }
            }
        }
        Self { bins }
    }

    /// Metres from a place up to each triangle above or below it.
    fn over(&self, [x, y, h]: [i32; 3]) -> impl Iterator<Item = f64> + '_ {
        let bin = |v: i32| (v * BINS).div_euclid(RENDER_EXTENT as i32).clamp(0, BINS - 1);
        self.bins[(bin(y) * BINS + bin(x)) as usize].iter().filter_map(move |t| crate::drape::rise(*t, [x, y, h]))
    }
}

impl Lid {
    /// Whether a triangle stands between two places near each other.
    fn between(&self, from: [i32; 3], to: [i32; 3], metre: f64) -> bool {
        let bin = |v: i32| (v * BINS).div_euclid(RENDER_EXTENT as i32).clamp(0, BINS - 1);
        let place = |p: [i32; 3]| glam::DVec3::new(f64::from(p[0] - from[0]) * metre, f64::from(p[1] - from[1]) * metre, f64::from(p[2] - from[2]) * 1e-3);
        let way = place(to);
        // A diagonal can cross a third bin even when both endpoints
        // are close together. Include every bin in the probe's bounds.
        let span = |axis: usize| bin(from[axis].min(to[axis]))..=bin(from[axis].max(to[axis]));
        span(1).flat_map(|y| span(0).map(move |x| y * BINS + x)).any(|i| self.bins[i as usize].iter().any(|t| {
            let [a, b, c] = t.map(place);
            let (u, v) = (b - a, c - a);
            let n = u.cross(v);
            // Upright: floors and ceilings are looked for elsewhere.
            if n.z.abs() > 0.5 * n.length() { return false; }
            let slant = n.dot(way);
            if slant.abs() < 1e-9 { return false; }
            let s = n.dot(a) / slant;
            if !(0. ..=1.).contains(&s) { return false; }
            let q = way * s - a;
            let area = n.length_squared();
            let (i, j) = (q.cross(v).dot(n) / area, u.cross(q).dot(n) / area);
            i >= 0. && j >= 0. && i + j <= 1.
        }))
    }
}

/// Runs of `true` that are long enough, by their first and last place.
fn runs(marks: &[bool]) -> Vec<[usize; 2]> {
    let mut out = vec![];
    let mut at = 0;
    for part in marks.chunk_by(|a, b| a == b) {
        if part[0] && part.len() >= FEWEST { out.push([at, at + part.len() - 1]); }
        at += part.len();
    }
    out
}

pub fn check(roads: &Roads, terrain: &map_core::Ground, local: &Local, tile: &RenderTile) -> Vec<Note> {
    let (ground, roof) = (Lid::new(tile, earth), Lid::new(tile, |m| matches!(m, Material::TunnelLining | Material::Concrete)));
    let walls = Lid::new(tile, |m| earth(m) || matches!(m, Material::TunnelLining | Material::Concrete | Material::Wall | Material::Metal));
    let inside = |p: P| local.owns(p);
    // Of the frame, which is near enough to tell what is upright.
    let metre = (local.bounds[1].x - local.bounds[0].x) / RENDER_EXTENT;
    let mut out = vec![];
    let mut look = |line: &[P], heights: &[f64], road: &Road, width: &dyn Fn(P) -> f64, tunnel: bool| {
        let length = geom::length(line);
        let places: Vec<(P, P, f64)> = (0..(length / STEP) as usize).filter_map(|k| {
            let (p, along) = geom::at(line, (k as f64 + 0.5) * STEP)?;
            // A sparse line may have both vertices on the banks of a
            // cutting. Between them the surface follows the cut floor.
            let h = if tunnel { geom::value(line, heights, p) } else { terrain.floor(p) };
            Some((p, along, h))
        }).collect();
        let mut worst: BTreeMap<usize, f64> = BTreeMap::new();
        let marks: Vec<bool> = places.iter().enumerate().map(|(k, &(p, along, h))| inside(p) && {
            let across = [-0.4, 0., 0.4].map(|side| p + along.perp() * (side * width(p)));
            if tunnel {
                across.into_iter().filter(|&q| inside(q)).any(|q| {
                    !roof.over(local.at(q, h)).any(|up| (CEILING[0]..CEILING[1]).contains(&up))
                })
            } else {
                let up = across.iter().filter(|q| inside(**q)).flat_map(|&q| ground.over(local.at(q, h))).fold(0., f64::max);
                worst.insert(k, up);
                up > ABOVE
            }
        }).collect();
        let name = format!("{} {} ({})", road.class, road.name, road.id.describe());
        // A tunnel from before its first metre to beyond its last, as its mouths
        // are there. A road that ends below a bank ends at a wall.
        let ends = [(0., -1.), (length, 1.)].into_iter().filter(|_| tunnel).filter_map(|(s, side)| geom::at(line, s).map(|(p, along)| (p + along * side, along, geom::value(line, heights, p))));
        let mut all: Vec<_> = ends.collect();
        all.splice(all.len().min(1)..all.len().min(1), places.iter().copied());
        for w in all.windows(2) {
            let ((p, along, h), (q, _, g)) = (w[0], w[1]);
            if !inside(p) || !inside(q) { continue; }
            let blocked = |side: f64| {
                let off = along.perp() * (side * width(p));
                walls.between(local.at(p + off, h + EYE), local.at(q + off, g + EYE), metre)
            };
            // A toll island belongs between lanes. On wide motorways
            // generic probes can hit two such islands and miss every car.
            let shut = if !tunnel && road.lanes >= 3 && matches!(road.class.as_str(), "motorway" | "motorway_link" | "trunk" | "trunk_link") {
                (0..road.lanes).any(|k| blocked(0.5 - (f64::from(k) + 0.5) / f64::from(road.lanes)))
            } else {
                [-0.3, 0., 0.3].into_iter().filter(|&side| blocked(side)).count() > 1
            };
            if shut { out.push(Note { at: p, stage: STAGE, text: format!("{name}: a wall stands across the road") }); }
        }
        if tunnel {
            let tight: Vec<bool> = places.iter().map(|&(p, along, h)| [-0.5, 0.5].iter().any(|side| {
                let q = p + along.perp() * (*side * width(p));
                inside(p) && inside(q) && walls.between(local.at(p, h + EYE), local.at(q, h + EYE), metre)
            })).collect();
            for [a, b] in runs(&tight) { out.push(Note { at: places[(a + b) / 2].0, stage: STAGE, text: format!("{name}: a wall in a lane for {:.0} m of tunnel", (b - a + 1) as f64 * STEP) }); }
        }
        for [a, b] in runs(&marks) {
            let metres = (b - a + 1) as f64 * STEP;
            let text = if tunnel { format!("{name}: {metres:.0} m of tunnel without a roof") } else {
                format!("{name}: ground up to {:.1} m above {metres:.0} m of road", worst.range(a..=b).map(|w| *w.1).fold(0., f64::max))
            };
            out.push(Note { at: places[(a + b) / 2].0, stage: STAGE, text });
        }
    };
    for (i, road) in roads.roads.iter().enumerate().filter(|(_, r)| r.structure == Structure::Ground) {
        let bank = roads.toll_tapers.get(&i).filter(|t| t.bank.is_some());
        let width = |p| road.width + bank.map_or(0., |t| {
            2. * t.extra(geom::project(&road.line, p).0 / geom::length(&road.line).max(0.01))
        });
        look(&road.line, &road.heights, road, &width, false);
    }
    for deck in roads.decks.iter().filter(|d| d.structure == Structure::Tunnel) {
        let parts: Vec<&Road> = deck.roads.iter().map(|&r| &roads.roads[r]).collect();
        let Some(road) = parts.first() else { continue };
        // Of the part that is there, the narrower where two meet.
        let width = |p: P| parts.iter().filter(|r| geom::project(&r.line, p).1 < 1.).map(|r| r.width).fold(f64::INFINITY, f64::min);
        look(&deck.line, &deck.heights, road, &|p| if width(p).is_finite() { width(p) } else { road.width }, true);
    }
    // The mapped through lanes can cover only a fraction of a payment
    // plaza. Walk each measured channel separately, between its islands.
    for bank in &roads.toll_fans {
        for (i, [a, b]) in bank.paths().enumerate() {
            let steps = (a.distance(b) / STEP).ceil();
            for k in 0..steps as usize {
                let p = a.lerp(b, k as f64 / steps);
                let q = a.lerp(b, (k + 1) as f64 / steps);
                if !inside(p) || !inside(q) { continue; }
                if walls.between(local.at(p, terrain.floor(p) + EYE), local.at(q, terrain.floor(q) + EYE), metre) {
                    out.push(Note { at: p, stage: STAGE, text: format!("{}: a wall blocks payment channel {}", bank.booth.describe(), i + 1) });
                    break;
                }
            }
        }
    }
    out
}

/// A centreline in the graph is no guarantee that a lane got a floor.
/// Check the actual triangles at each lane centre, at the right elevation
/// so the road under a viaduct cannot stand in for its missing deck.
pub fn pavement(roads: &Roads, ground: &map_core::Ground, local: &Local, tile: &RenderTile) -> Vec<Note> {
    let mut asphalt = None;
    let mut out = vec![];
    // On ground roads, surveyed kerbs or aerial-photo lane fitting can shift
    // the real carriageway up to ~2.5 m laterally from OSM's centreline.
    let metre = 1. / local.tile.at(0.5, 0.5).0.cos();
    let shifts = [0., 0.5, -0.5, 1., -1., 1.5, -1.5, 2., -2., 2.5, -2.5];
    for (i, road) in roads.roads.iter().enumerate().filter(|(_, r)| matches!(r.class.as_str(), "motorway" | "motorway_link" | "trunk" | "trunk_link") && !r.unpaved) {
        let bank = roads.toll_tapers.get(&i).filter(|t| t.bank.is_some());
        let margin = P::splat(road.width + 2. * bank.and_then(|t| t.bank).unwrap_or(0.) + 2.5 * metre);
        if !geom::overlaps(geom::bounds(&road.line), [local.bounds[0] - margin, local.bounds[1] + margin]) { continue; }
        let floor = asphalt.get_or_insert_with(|| Lid::new(tile, |m| m == Material::Asphalt));
        let lanes = f64::from(road.lanes);
        if road.structure == Structure::Ground {
            let total = geom::length(&road.line).max(0.01);
            let sides: Vec<f64> = (0..road.lanes).map(|lane| 0.5 - (f64::from(lane) + 0.5) / lanes).collect();
            let mut station = 0.;
            let mut gap = 0.;
            let mut worst = (0., P::ZERO);
            for w in road.line.windows(2) {
                let delta = w[1] - w[0];
                let length = delta.length();
                let n = (length / STEP).ceil().max(1.);
                let perp = delta.normalize_or_zero().perp();
                for k in 0..n as usize {
                    let t = (k as f64 + 0.5) / n;
                    let c = w[0] + delta * t;
                    let width = road.width + bank.map_or(0., |taper| 2. * taper.extra((station + length * t) / total));
                    let owned0 = sides.iter().filter(|&&s| local.owns(c + perp * (s * width))).count();
                    if owned0 == 0 { gap = 0.; continue; }
                    let ok = shifts.iter().any(|&sh| {
                        let shift = sh * metre;
                        let mut seen = 0;
                        let covered = sides.iter().all(|&s| {
                            let p = c + perp * (s * width + shift);
                            if !local.owns(p) { return true; }
                            seen += 1;
                            floor.over(local.at(p, ground.floor(p))).any(|up| up.abs() < ABOVE)
                        });
                        covered && seen >= owned0
                    });
                    if ok {
                        gap = 0.;
                    } else {
                        gap += length / n;
                        if gap > worst.0 { worst = (gap, c); }
                    }
                }
                station += length;
            }
            if worst.0 >= STEP * FEWEST as f64 {
                out.push(Note { at: worst.1, stage: "pavement", text: format!("{} {} ({}), {:?}: {:.0} m without asphalt",
                    road.class, road.name, road.id.describe(), road.structure, worst.0) });
            }
            continue;
        }
        for lane in 0..road.lanes {
            let side = 0.5 - (f64::from(lane) + 0.5) / lanes;
            let offset = |fraction| side * (road.width + bank.map_or(0., |t| 2. * t.extra(fraction)));
            let worst = longest_gap(floor, ground, local, &road.line, Some(road.heights.as_slice()), offset);
            if worst.0 >= STEP * FEWEST as f64 {
                out.push(Note { at: worst.1, stage: "pavement", text: format!("{} {} ({}), {:?} lane {}: {:.0} m without asphalt",
                    road.class, road.name, road.id.describe(), road.structure, lane + 1, worst.0) });
            }
        }
    }
    for bank in &roads.toll_fans {
        if !geom::overlaps(bank.apron.bounds(), local.bounds) { continue; }
        let floor = asphalt.get_or_insert_with(|| Lid::new(tile, |m| m == Material::Asphalt));
        for (i, path) in bank.paths().enumerate() {
            let (gap, at) = longest_gap(floor, ground, local, &path, None, |_| 0.);
            if gap >= STEP * FEWEST as f64 {
                out.push(Note { at, stage: "pavement", text: format!("{} payment channel {}: {gap:.0} m without asphalt", bank.booth.describe(), i + 1) });
            }
        }
    }
    out
}

fn longest_gap(floor: &Lid, ground: &map_core::Ground, local: &Local, line: &[P], heights: Option<&[f64]>, offset: impl Fn(f64) -> f64) -> (f64, P) {
    let total = geom::length(line).max(0.01);
    let mut station = 0.;
    let mut gap = 0.;
    let mut worst = (0., P::ZERO);
    for (j, w) in line.windows(2).enumerate() {
        let delta = w[1] - w[0];
        let length = delta.length();
        let n = (length / STEP).ceil().max(1.);
        let side = delta.normalize_or_zero().perp();
        for k in 0..n as usize {
            let t = (k as f64 + 0.5) / n;
            let p = w[0] + delta * t + side * offset((station + length * t) / total);
            if !local.owns(p) { gap = 0.; continue; }
            let height = heights.map_or_else(|| ground.floor(p), |h| h[j] + (h[j + 1] - h[j]) * t);
            if floor.over(local.at(p, height)).any(|up| up.abs() < ABOVE) {
                gap = 0.;
            } else {
                gap += length / n;
                if gap > worst.0 { worst = (gap, p); }
            }
        }
        station += length;
    }
    worst
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tiles::World;
    use map_core::{fixture, Evidence, Feature, Geometry, Id, Inputs, Kind, Terrain};

    fn place(height: fn(P) -> f64, ways: &[(&str, &[[f64; 2]])]) -> Inputs {
        let mut inputs = fixture::town();
        let node = |[x, y]: [f64; 2]| ((x * 10.) as i64 + 100_000) as u64 * 1_000_000 + ((y * 10.) as i64 + 100_000) as u64;
        inputs.features = ways.iter().enumerate().map(|(i, (tags, line))| Feature {
            id: Id::new(Kind::OsmWay, i as u64 + 1), source: 0, evidence: Evidence::Mapped,
            tags: tags.split_whitespace().filter_map(|t| t.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect(),
            geometry: Geometry::Line(line.iter().map(|&p| (node(p), P::from(p))).collect()),
        }).collect();
        let Terrain { origin, step, columns, heights } = &mut inputs.terrain;
        for (i, h) in heights.iter_mut().enumerate() { *h = height(*origin + P::new((i % *columns) as f64, (i / *columns) as f64) * *step) as f32; }
        inputs
    }

    /// Everything about the roads, and what lies above a place on one, looked up
    /// in the tile it is in.
    fn built(inputs: &Inputs, prepare: impl FnOnce(&mut Roads), look: impl Fn(&Roads, &dyn Fn(P, f64, &[Material]) -> Vec<f64>)) -> Vec<Note> {
        let (mut roads, mut ground) = map_roads::build(inputs);
        prepare(&mut roads);
        let markings = map_markings::build(inputs, &roads);
        let mut environment = map_environment::build(inputs, &roads, &mut ground);
        let world = World::new(inputs, &roads, &ground, &markings, &mut environment);
        let tiles: Vec<_> = inputs.frame.tile.descendants(16).map(|t| (t, world.detail(t))).collect();
        look(&roads, &|p, h, of| {
            let (t, tile) = tiles.iter().find(|(t, _)| world.frame_of(*t).owns(p)).expect("in the unit");
            Lid::new(tile, |m| of.contains(&m)).over(world.frame_of(*t).at(p, h)).collect()
        });
        tiles.iter().flat_map(|(t, tile)| world.headroom(*t, tile)).collect()
    }

    #[test]
    fn missing_bridge_pavement_cannot_hide_above_another_road() {
        let inputs = place(|_| 400., &[
            ("highway=motorway lanes=2 ref=A1", &[[-380., -150.], [-280., -150.]]),
            ("highway=motorway lanes=2 ref=A1 bridge=yes", &[[-280., -150.], [-100., -150.]]),
            ("highway=motorway lanes=2 ref=A1", &[[-100., -150.], [-20., -150.]]),
            ("highway=motorway_link lanes=1", &[[-180., -300.], [-180., -20.]]),
        ]);
        let (mut roads, mut ground) = map_roads::build(&inputs);
        let marks = map_markings::build(&inputs, &roads);
        let mut env = map_environment::build(&inputs, &roads, &mut ground);
        let world = World::new(&inputs, &roads, &ground, &marks, &mut env);
        let tile = inputs.frame.tile.descendants(16).find(|&t| world.frame_of(t).owns(P::new(-180., -150.))).unwrap();
        let local = world.frame_of(tile);
        let made = world.detail(tile);
        assert!(pavement(&roads, &ground, &local, &made).is_empty());
        // Move only the expected deck. Asphalt is still present in plan.
        let bridge = roads.roads.iter_mut().find(|r| r.structure == Structure::Bridge).unwrap();
        for h in &mut bridge.heights { *h += 5.; }
        let notes = pavement(&roads, &ground, &local, &made);
        assert_eq!(notes.len(), 2);
        assert!(notes.iter().all(|n| n.text.contains("Bridge")));
    }

    #[test]
    fn shallow_bridge_merge_keeps_continuous_pavement() {
        // A ramp climbing from ground onto a higher viaduct at a shallow angle
        // shares a long gore with the viaduct; both must stay flush across it.
        let inputs = place(|p| if p.x < -120. { 400. } else { 406. }, &[
            ("highway=trunk lanes=2 oneway=yes bridge=yes layer=1", &[[-260., -150.], [-120., -150.], [40., -150.]]),
            ("highway=trunk lanes=2 oneway=yes", &[[-360., -150.], [-260., -150.]]),
            ("highway=trunk lanes=2 oneway=yes", &[[40., -150.], [140., -150.]]),
            ("highway=trunk_link lanes=1 oneway=yes", &[[-260., -175.], [-200., -164.]]),
            ("highway=trunk_link lanes=1 oneway=yes bridge=yes layer=1", &[[-200., -164.], [-120., -150.]]),
        ]);
        let (roads, mut ground) = map_roads::build(&inputs);
        let marks = map_markings::build(&inputs, &roads);
        let mut env = map_environment::build(&inputs, &roads, &mut ground);
        let world = World::new(&inputs, &roads, &ground, &marks, &mut env);
        let notes: Vec<_> = inputs.frame.tile.descendants(16).flat_map(|t| {
            let made = world.detail(t);
            pavement(&roads, &ground, &world.frame_of(t), &made)
        }).collect();
        assert!(notes.is_empty(), "{notes:?}");
    }

    #[test]
    fn surveyed_ground_highway_shifted_from_centreline_passes_pavement_while_narrow_fails() {
        let mut inputs = place(|_| 400., &[
            ("highway=motorway lanes=4 oneway=yes ref=A1", &[[-200., -150.], [200., -150.]]),
        ]);
        // Full 16 m surveyed carriageway shifted 2 m south of OSM's centreline,
        // with a real median island starting 5.5 m north of the centreline.
        let m = inputs.frame.metre(P::new(0., -150.));
        let rect = |y0: f64, y1: f64| map_core::Polygon::rectangle([P::new(-220., -150. + y0 * m), P::new(220., -150. + y1 * m)]);
        inputs.features.push(Feature {
            id: Id::new(Kind::Survey, 100), source: 0, evidence: Evidence::Surveyed,
            tags: [("survey:surface".into(), "road".into())].into(),
            geometry: Geometry::Area(rect(-11., 5.5)),
        });
        inputs.features.push(Feature {
            id: Id::new(Kind::Survey, 101), source: 0, evidence: Evidence::Surveyed,
            tags: [("survey:surface".into(), "island".into())].into(),
            geometry: Geometry::Area(rect(5.5, 8.5)),
        });
        let (roads, mut ground) = map_roads::build(&inputs);
        let marks = map_markings::build(&inputs, &roads);
        let mut env = map_environment::build(&inputs, &roads, &mut ground);
        let world = World::new(&inputs, &roads, &ground, &marks, &mut env);
        let check_all = |world: &World, roads: &Roads, ground: &map_core::Ground| -> Vec<Note> {
            inputs.frame.tile.descendants(16).flat_map(|t| {
                let made = world.detail(t);
                pavement(roads, ground, &world.frame_of(t), &made)
            }).collect()
        };
        assert!(check_all(&world, &roads, &ground).is_empty());

        // Narrow the surveyed road to only 6 m for a 4-lane motorway: must fail.
        inputs.features[1].geometry = Geometry::Area(rect(-3., 3.));
        let (roads, mut ground) = map_roads::build(&inputs);
        let marks = map_markings::build(&inputs, &roads);
        let mut env = map_environment::build(&inputs, &roads, &mut ground);
        let world = World::new(&inputs, &roads, &ground, &marks, &mut env);
        let notes = check_all(&world, &roads, &ground);
        assert!(!notes.is_empty(), "narrow carriageway should fail pavement check");
    }

    #[test]
    fn a_sparse_road_passes_under_the_bridge_at_floor_height() {
        let inputs = place(|_| 400., &[("highway=primary", &[[4., 32.], [60., 32.]])]);
        let (mut roads, terrain) = map_roads::build(&inputs);
        // Endpoints alone would put the car at the height of the parapet.
        roads.roads[0].heights.fill(405.);
        let bounds = [P::ZERO, P::splat(64.)];
        let local = Local { tile: inputs.frame.tile, bounds, rim: bounds, base: 400., grain: [1.; 2] };
        let wall = |height| {
            let mut concrete = crate::drape::Builder::default();
            crate::solid::wall(&mut concrete, &local, [P::new(32., 24.), P::new(32., 40.)], [height; 2], [height + 2.; 2], 0);
            RenderTile { meshes: vec![concrete.finish().encode(Material::Concrete)], ..Default::default() }
        };
        assert!(check(&roads, &terrain, &local, &wall(405.)).is_empty());
        assert!(!check(&roads, &terrain, &local, &wall(400.)).is_empty());
    }

    const ROOF: [Material; 2] = [Material::TunnelLining, Material::Concrete];

    #[test]
    fn wide_links_probe_each_lane_clear_of_toll_dividers() {
        let inputs = place(|_| 400., &[("highway=motorway_link lanes=5 width=20", &[[10., 32.], [54., 32.]])]);
        let (mut roads, terrain) = map_roads::build(&inputs);
        let bounds = [P::ZERO, P::splat(64.)];
        let local = Local { tile: inputs.frame.tile, bounds, rim: bounds, base: 400., grain: [1.; 2] };
        let walls = |offsets: &[f64]| {
            let mut mesh = crate::drape::Builder::default();
            for &off in offsets {
                let at = |y, h| local.at(P::new(32., 32. + off + y), 400. + h);
                mesh.face([at(-0.7, 0.), at(0.7, 0.), at(0., 3.)], 0);
            }
            RenderTile { meshes: vec![mesh.finish().encode(Material::Concrete)], ..Default::default() }
        };
        for class in ["motorway", "motorway_link", "trunk", "trunk_link"] {
            roads.roads[0].class = class.into();
            let notes = check(&roads, &terrain, &local, &walls(&[-6., 6.]));
            assert!(notes.is_empty(), "{class} {notes:?}");
            for lane in [-8., -4., 0., 4., 8.] {
                assert!(!check(&roads, &terrain, &local, &walls(&[lane])).is_empty(), "{class} lane at {lane}");
            }
        }
    }

    #[test]
    fn payment_channels_need_a_clear_path_beyond_the_two_through_lanes() {
        let inputs = place(|_| 400., &[("highway=motorway lanes=2", &[[10., 64.], [118., 64.]])]);
        let (mut roads, ground) = map_roads::build(&inputs);
        let bounds = [P::ZERO, P::splat(128.)];
        let local = Local { tile: inputs.frame.tile, bounds, rim: bounds, base: 400., grain: [1.; 2] };
        roads.toll_fans.push(map_core::TollFan {
            booth: Id::new(Kind::OsmNode, 7), centre: P::splat(64.), along: P::X, channels: 8, pitch: 5.,
            register: None, edges: map_core::TollEdges::InteriorOnly, approach: [38.; 2], merges: [None; 2], bars: vec![], noses: vec![],
            apron: map_core::Polygon::rectangle([P::new(26., 44.), P::new(102., 84.)]),
        });
        // The top channel is missing its asphalt. The bottom one has
        // a wall. Neither fault crosses a lane in the routing graph.
        let mut asphalt = crate::drape::Builder::default();
        let at = |x, y| local.at(P::new(x, y), 400.);
        asphalt.face([at(1., 40.), at(127., 40.), at(127., 79.)], 0);
        asphalt.face([at(1., 40.), at(127., 79.), at(1., 79.)], 0);
        let mut wall = crate::drape::Builder::default();
        crate::solid::wall(&mut wall, &local, [P::new(65., 45.), P::new(65., 48.)], [400.; 2], [402.; 2], 0);
        let tile = RenderTile {
            meshes: vec![asphalt.finish().encode(Material::Asphalt), wall.finish().encode(Material::Concrete)],
            ..Default::default()
        };
        let gaps = pavement(&roads, &ground, &local, &tile);
        assert_eq!(gaps.len(), 1);
        assert!(gaps[0].text.contains("payment channel 1"));
        let blocked = check(&roads, &ground, &local, &tile);
        assert_eq!(blocked.len(), 1);
        assert!(blocked[0].text.contains("payment channel 8"));
    }

    #[test]
    fn a_roof_over_only_the_middle_lane_fails_headroom() {
        let inputs = place(|_| 400., &[
            ("highway=motorway lanes=3 oneway=yes tunnel=yes", &[[10., 32.], [54., 32.]]),
        ]);
        let (mut roads, terrain) = map_roads::build(&inputs);
        roads.decks[0].heights.fill(400.);
        let bounds = [P::ZERO, P::splat(64.)];
        let local = Local { tile: inputs.frame.tile, bounds, rim: bounds, base: 400., grain: [1.; 2] };
        let mut lining = crate::drape::Builder::default();
        let strip = [P::new(10., 30.), P::new(54., 30.), P::new(54., 34.), P::new(10., 34.)];
        lining.fan(false, &strip, |p| local.at(p, 405.));
        let tile = RenderTile { meshes: vec![lining.finish().encode(Material::TunnelLining)], ..Default::default() };
        let notes = check(&roads, &terrain, &local, &tile);
        assert!(notes.iter().any(|n| n.text.contains("44 m of tunnel without a roof")), "{notes:?}");
    }

    #[test]
    fn opposing_mainlines_can_cross_a_way_split_on_one_tunnel_floor() {
        let main = "highway=trunk lanes=2 oneway=yes tunnel=yes layer=-1 name=Town maxspeed=60";
        let inputs = place(|p| 405. + p.x * 0.03 + p.y * 0.07, &[
            (main, &[[-185., 70.], [190., 70.]]),
            (main, &[[190., 75.2], [40., 75.5]]),
            (main, &[[40., 75.5], [-185., 75.2]]),
        ]);
        let flaws = built(&inputs, |_| {}, |roads, over| {
            assert_eq!(roads.decks.len(), 2);
            assert_eq!(roads.shared_bores.len(), 2);
            for x in -155..165 {
                let p = P::new(f64::from(x), 72.65);
                let z = roads.decks[0].height(p);
                let rise = (z - roads.decks[1].height(p)).abs();
                assert!(rise < 0.05, "{rise:.3} m step at {p}");
                assert!(over(p, z, &[Material::TunnelLining]).iter().any(|up| (4. ..6.5).contains(up)), "no roof at {p}");
            }
        });
        assert!(flaws.is_empty(), "{flaws:?}");
    }

    #[test]
    fn the_shared_divider_tracks_the_approach_but_stops_before_an_opening() {
        let trunk = "highway=trunk lanes=1 oneway=yes ref=A1 maxspeed=80";
        let tube = format!("{trunk} tunnel=yes layer=-1");
        let inputs = place(|p| 401. + (36. - p.x.abs()).clamp(0., 28.) * 0.22, &[
            (&tube, &[[-36., 70.], [36., 70.]]),
            (&format!("{tube} placement=left_of:1"), &[[36., 73.6], [-36., 73.6]]),
            (trunk, &[[36., 70.], [63., 70.], [85., 70.]]),
            (&format!("{trunk} placement=left_of:1"), &[[85., 73.6], [63., 73.6], [36., 73.6]]),
            ("highway=service", &[[63., 60.], [63., 70.], [63., 73.6], [63., 86.]]),
            (trunk, &[[-85., 70.], [-36., 70.]]),
            (&format!("{trunk} placement=left_of:1"), &[[-36., 73.6], [-85., 73.6]]),
            ("barrier=gate", &[[-68., 70.], [-68., 73.6]]),
        ]);
        let issues = built(&inputs, |_| {}, |roads, over| {
            assert_eq!(roads.shared_bores.len(), 1);
            for x in [38.5, -38.5, 52.5, -52.5, 62.5, -66.5, 73.5, -73.5] {
                let p = P::new(x, 71.85);
                let lane = over(P::new(x, 70.), 400., &[Material::Asphalt]);
                let heights = over(p, 400. + lane[0], &[Material::Concrete]);
                assert_eq!(heights.iter().any(|h| (0.60..0.95).contains(h)), x.abs() < 60., "{p} {heights:?}");
            }
        });
        assert!(issues.is_empty(), "{issues:?}");
    }

    #[test]
    fn a_close_pair_of_single_lanes_can_share_a_roof_and_a_low_divider() {
        let trunk = "highway=trunk lanes=1 oneway=yes tunnel=yes layer=-1 ref=A1 maxspeed=80";
        let other = format!("{trunk} placement=left_of:1");
        let inputs = place(|p| 410. - (p.x.abs() - 20.).clamp(0., 60.) * 0.14, &[
            (trunk, &[[-56., 70.], [58., 70.]]),
            (&other, &[[58., 73.8], [10., 73.6], [-56., 73.6]]),
        ]);
        let flaws = built(&inputs, |_| {}, |roads, over| {
            assert_eq!(roads.decks.len(), 2);
            assert_eq!(roads.shared_bores.len(), 1);
            for x in [-45., -1., 1., 42.] {
                let p = P::new(x, 71.85);
                let h = roads.decks[0].height(p);
                let divider = over(p, h, &[Material::Concrete]);
                assert!(divider.iter().any(|z| (0.6..0.95).contains(z)), "missing median at {p}: {divider:?}");
                for y in [69., 70., 71.48, 72.2, 73.6, 74.6] {
                    let q = P::new(x, y);
                    let obstruction = over(q, h, &[Material::Concrete, Material::TunnelLining]);
                    assert!(obstruction.iter().all(|&z| !(0.25..4.).contains(&z)), "obstruction at {q}: {obstruction:?}");
                }
            }
        });
        assert!(flaws.is_empty(), "{flaws:?}");
    }

    #[test]
    fn one_lane_bores_need_matching_alignment_on_the_full_length() {
        let main = "highway=trunk lanes=1 oneway=yes tunnel=yes layer=-1 ref=A1 maxspeed=80";
        let placed = format!("{main} placement=left_of:1");
        for (tags, x, y) in [
            (main.to_string(), -60., 73.7),
            (placed.replace("A1", "A2"), -60., 73.7),
            (placed.replace("-1", "-2"), -60., 73.7),
            (format!("{placed} dual_carriageway=yes"), -60., 73.7),
            (placed.clone(), -49., 73.7),
            (placed.clone(), -60., 75.2),
            (placed, -60., 73.2),
        ] {
            let inputs = place(|_| 400., &[
                (main, &[[-60., 70.], [60., 70.]]),
                (&tags, &[[60., 73.7], [0., y], [x, 73.7]]),
            ]);
            assert!(map_roads::build(&inputs).0.shared_bores.is_empty(), "wrong join at {x}, {y} for {tags}");
        }
    }

    #[test]
    fn nearby_tubes_without_evidence_of_a_shared_floor_stay_separate() {
        let main = "highway=trunk lanes=2 oneway=yes tunnel=yes layer=-1 name=Town maxspeed=60";
        for (tags, x, y) in [
            (main.replace("Town", "City"), -95., 75.2),
            (main.replace("name", "ref"), -95., 75.2),
            (main.replace("60", "80"), -95., 75.2),
            (main.replace("-1", "-2"), -95., 75.2),
            (main.to_string(), 80., 75.2),
            (main.to_string(), -95., 77.3),
            (main.to_string(), -95., 70.5),
            (format!("{main} divider=barrier"), -95., 75.2),
        ] {
            let inputs = place(|_| 400., &[
                (main, &[[-95., 70.], [95., 70.]]),
                (&tags, &[[95., y], [x, y]]),
            ]);
            let (roads, _) = map_roads::build(&inputs);
            assert!(roads.shared_bores.is_empty(), "wrong join at {x}, {y} for {tags}");
        }
    }

    #[test]
    fn an_independent_motorway_exit_can_share_a_tunnel() {
        let inputs = place(|_| 400., &[
            ("highway=motorway lanes=2 oneway=yes tunnel=yes layer=-1", &[[10., 80.], [175., 80.]]),
            ("highway=motorway_link lanes=1 oneway=yes tunnel=yes layer=-1", &[[10., 75.], [95., 75.], [175., 74.]]),
        ]);
        let flaws = built(&inputs, |roads| {
            for deck in &mut roads.decks { deck.heights.fill(398.); }
            for road in &mut roads.roads { road.heights.fill(398.); }
        }, |roads, over| {
            assert_eq!(roads.decks.len(), 2);
            for x in 11..175 {
                for y in [75., 76.5, 78., 80., 82.] {
                    let p = P::new(f64::from(x), y);
                    assert!(over(p, 398., &[Material::TunnelLining]).iter().any(|up| (4. ..6.).contains(up)), "missing ceiling at {p}");
                }
            }
        });
        assert!(flaws.is_empty(), "{flaws:?}");
    }

    #[test]
    fn a_motorway_exit_through_an_exposed_tunnel_wall_stays_open() {
        let inputs = place(|_| 400., &[
            ("highway=motorway lanes=3 oneway=yes tunnel=yes layer=-1", &[[45., 80.], [60., 80.], [120., 80.]]),
            ("highway=motorway_link lanes=2 oneway=yes tunnel=yes layer=-1", &[[60., 80.], [140., 120.], [230., 180.]]),
        ]);
        // Keep the shell exposed all the way through the fork, even if
        // the grade solver would normally bury it below this flat terrain.
        let level = |roads: &mut Roads| {
            for deck in &mut roads.decks { deck.heights.fill(400.); }
            for road in &mut roads.roads { road.heights.fill(400.); }
        };
        let flaws = built(&inputs, level, |roads, over| {
            assert_eq!(roads.decks.len(), 2);
            let ramp = roads.decks.iter().find(|d| d.line[0] == P::new(60., 80.)).unwrap();
            for k in 1..40 {
                let (p, _) = geom::at(&ramp.line, f64::from(k)).unwrap();
                assert!(over(p, ramp.height(p), &[Material::TunnelLining]).iter().any(|up| (4. ..6.).contains(up)), "missing ceiling at {p}");
            }
        });
        assert!(flaws.is_empty(), "{flaws:?}");
    }

    /// Long and short, below a railway or a hill, for cars or on foot: a tunnel
    /// has its roof and room for its lanes, and what leads there stays open.
    #[test]
    fn every_tunnel_has_a_roof_on_any_ground() {
        let ways: &[(&str, &[[f64; 2]])] = &[
            ("highway=motorway oneway=yes lanes=2 name=East", &[[-420., -300.], [-150., -300.]]),
            // Bent, and close to the other.
            ("highway=motorway oneway=yes lanes=2 name=East tunnel=yes layer=-1", &[[-150., -300.], [-80., -304.], [0., -309.], [80., -304.], [150., -300.]]),
            ("highway=motorway oneway=yes lanes=2 name=East", &[[150., -300.], [420., -300.]]),
            ("highway=motorway oneway=yes lanes=3 name=West", &[[420., -284.], [150., -284.]]),
            ("highway=motorway oneway=yes lanes=3 name=West tunnel=yes layer=-1", &[[150., -284.], [80., -288.], [0., -293.], [-80., -288.], [-150., -284.]]),
            ("highway=motorway oneway=yes lanes=3 name=West", &[[-150., -284.], [-420., -284.]]),
            ("highway=secondary lanes=3 lanes:forward=2 lanes:backward=1 name=Under", &[[-200., 0.], [-12., 0.]]),
            // Its lanes only follow from the street.
            ("highway=secondary name=Under tunnel=yes layer=-1", &[[-12., 0.], [12., 0.]]),
            ("highway=secondary lanes=2 name=Under", &[[12., 0.], [200., 0.]]),
            ("railway=rail", &[[0., -140.], [0., 140.]]),
            // No room for a ramp, so that the roof shows. A wall stands on it.
            ("highway=residential name=Side", &[[-360., 40.], [-360., 90.], [-360., 125.]]),
            ("highway=residential name=Low", &[[-360., 90.], [-348., 90.]]),
            ("highway=residential name=Low tunnel=yes layer=-1", &[[-348., 90.], [-318., 92.]]),
            ("highway=residential name=Low", &[[-318., 92.], [-240., 96.]]),
            ("barrier=wall", &[[-345., 75.], [-347., 105.]]),
            ("highway=residential name=Above", &[[-300., 160.], [100., 160.], [300., 160.]]),
            ("highway=footway tunnel=yes layer=-1", &[[250., 130.], [250., 190.]]),
            ("highway=service covered=yes layer=-1", &[[-100., 240.], [-60., 240.]]),
            ("highway=service", &[[-180., 240.], [-100., 240.]]),
            ("highway=service", &[[100., 160.], [100., 190.]]),
            ("highway=service tunnel=yes layer=-1", &[[100., 190.], [100., 240.]]),
        ];
        type Heights = fn(P) -> f64;
        let grounds: [(&str, Heights); 5] = [
            ("flat", |_| 400.), ("along a slope", |p| 400. + 0.07 * p.x), ("across a slope", |p| 400. + 0.12 * p.y),
            ("into a bank", |p| 400. + (0.7 * (p.x + 347.)).clamp(0., 9.)),
            ("hills", |p| 420. + 7. * (p.x / 45.).sin() * (p.y / 60.).cos()),
        ];
        for (ground, height) in grounds {
            let flaws = built(&place(height, ways), |_| {}, |roads, over| {
                let tunnels: Vec<_> = roads.decks.iter().filter(|d| d.structure == Structure::Tunnel).collect();
                assert_eq!(tunnels.len(), 6, "{ground}");
                for d in &tunnels {
                    let road = &roads.roads[d.roads[0]];
                    if road.name == "Under" { assert_eq!((road.lanes, road.forward), (3, 2), "{ground}"); }
                    let long = geom::length(&d.line);
                    for k in 1..10 {
                        let (p, along) = geom::at(&d.line, long * f64::from(k) / 10.).unwrap();
                        for side in [-0.48, 0., 0.48] {
                            let q = p + along.perp() * side * road.width;
                            let (h, low) = (d.height(p), d.bore.low);
                            assert!(over(q, h, &ROOF).iter().any(|up| (low - 0.1..low + 1.5).contains(up) || (low..d.bore.inside + 0.1).contains(up)), "{ground}: {} at {q:.0} has no roof: {:?}", road.name, over(q, h, &ROOF));
                            assert!(over(q, h, &[Material::Asphalt]).iter().any(|up| up.abs() < 0.3), "{ground}: {} at {q:.0} has no floor", road.name);
                        }
                    }
                }
                for road in roads.roads.iter().filter(|r| r.structure == Structure::Ground) {
                    let long = geom::length(&road.line);
                    for k in 1..(long / 4.) as usize {
                        let (p, _) = geom::at(&road.line, k as f64 * 4.).unwrap();
                        let up = over(p, geom::value(&road.line, &road.heights, p), &ROOF);
                        assert!(!up.iter().any(|u| (0.5..9.).contains(u)), "{ground}: {} {} at {p:.0} is not open: {up:?}", road.class, road.name);
                    }
                }
            });
            assert!(flaws.is_empty(), "{ground}: {:?}", flaws.iter().map(|f| &f.text).collect::<Vec<_>>());
        }
    }
}
