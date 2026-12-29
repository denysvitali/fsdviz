//! Where paving ends at water: quays, railings and piers. And steps.
use crate::index::{panels, yaw, Blocks, Points, Segments};
use crate::land::{path, water_area};
use crate::tags::{hidden, length, one_of, yes};
use crate::{prop, Site, CLEAR};
use map_core::geom::{at, offset, stroke, Cap};
use map_core::{Barrier, Evidence, Feature, Geometry, Ground, Inputs, Material, Model, Platform, Polygon, Prop, Shape, P, RAISED};

/// A panel of a railing, metres.
const PANEL: f64 = 2.1;
/// The least drop that has one, and that ends in a coping.
const DROP: f64 = 0.8;
const STEP: f64 = 0.45;
/// From the edge to a railing's posts.
const INSET: f64 = 0.22;
const PLANKS: u32 = 0x8b7a67;

/// Lifts the ground just off a shore to the height of its bank: the grid is
/// coarser than a quay, which would become a slope.
pub fn banks(inputs: &Inputs, footprint: &Shape, asphalt: &Segments, ground: &mut Ground) {
    if footprint.is_empty() { return; }
    let shore = Segments::of(&inputs.frame, footprint);
    let reach = ground.step * 1.5;
    for i in 0..ground.heights.len() {
        let p = ground.node(i);
        let Some((q, _, d)) = shore.nearest(p, reach) else { continue };
        let wet = shore.contains(p);
        if !wet && d > 2.5 { continue; }
        // One grid node supports triangles up to a diagonal away. Lifting
        // any of them after road grading can put a step across a bridge.
        if asphalt.within(p, ground.step * std::f64::consts::SQRT_2) { continue; }
        let Some(land) = (if wet { q - p } else { p - q }).try_normalize() else { continue };
        let [near, far] = [2.5, 4.5].map(|s| inputs.terrain.at(q + land * s));
        let (Some(near), Some(far)) = (near, far) else { continue };
        // A beach goes on down to the water.
        let bank = near - ((far - near) * 1.25).max(0.);
        ground.heights[i] = ground.heights[i].max(bank);
    }
}

fn line_of(f: &Feature) -> Option<Vec<P>> {
    let Geometry::Line(nodes) = &f.geometry else { return None };
    Some(nodes.iter().map(|n| n.1).collect())
}

/// Piers and pontoons: where they are over water, and a little of the shore.
fn piers(site: &Site) -> Vec<(Platform, Shape)> {
    let blocks: Vec<(Blocks, f64)> = site.water.iter().filter(|w| w.0.area() > 200.).map(|(s, h)| (Blocks::new(&site.inputs.frame, s), *h)).collect();
    let mut out = vec![];
    for f in site.inputs.features.iter().filter(|f| f.is("man_made", "pier") && !hidden(f)) {
        let floating = yes(f, "floating");
        let whole = match &f.geometry {
            Geometry::Area(a) => Shape::from(a.clone()),
            Geometry::Line(_) => stroke(&line_of(f).unwrap_or_default(), length(f, "width").unwrap_or(if floating { 2.4 } else { 2. }).clamp(0.8, 20.), Cap::Butt),
            Geometry::Point(_) => continue,
        };
        let [lo, hi] = whole.bounds();
        if (lo.max(-hi)).max_element() > site.half + 60. || whole.is_empty() { continue; }
        for (water, level) in &blocks {
            let near = water.near([lo - 2., hi + 2.]);
            let shape = whole.and(&near.buffer(0.7));
            if shape.area() < 1.5 { continue; }
            // As high as the bank it starts from.
            let mut banks: Vec<f64> = shape.0.iter().flat_map(|p| &p.rings[0]).filter(|&&p| !near.contains(p)).map(|&p| site.ground.at(p)).collect();
            banks.sort_by(f64::total_cmp);
            let top = if floating { level + 0.45 } else { banks.get(banks.len() / 2).map_or(level + 0.8, |b| b.clamp(level + 0.35, level + 2.4)) } + 0.03;
            for polygon in &shape.0 {
                let platform = Platform { id: f.id, material: Material::Concrete, rgb: PLANKS, polygon: polygon.clone(), top, bottom: top - 0.32, piles: Some(level - 0.6) };
                out.push((platform, whole.clone()));
            }
        }
    }
    out
}

/// Separate, nearly level spans over water. Use each mapped outline once,
/// even with two tracks. Mixed road bridges belong to the road stage.
fn separate_bridges(site: &Site, out: &mut Vec<Platform>) {
    let ways: Vec<_> = site.inputs.features.iter().filter(|f| (f.is("railway", "rail") || f.is("highway", "footway")) && yes(f, "bridge") && !hidden(f))
        .filter_map(|f| Some((f, line_of(f)?))).filter(|(_, line)| line.len() >= 2).collect();
    if ways.is_empty() { return; }
    for f in site.inputs.features.iter().filter(|f| f.is("man_made", "bridge") && !hidden(f)) {
        let Geometry::Area(span) = &f.geometry else { continue };
        let [lo, hi] = span.bounds();
        if (hi - lo).length() > 180. || !site.wet.contains(span.centroid()) { continue; }
        let mut shape = Shape::from(span.clone());
        let on: Vec<_> = ways.iter().filter(|(way, line)| {
            if matches!((way.tag("layer"), f.tag("layer")), (Some(a), Some(b)) if a != b) { return false; }
            let n = map_core::geom::length(line);
            // A short walkway crossing a larger structure cannot account for the whole deck.
            if way.is("highway", "footway") && n < (hi - lo).length() * 0.8 { return false; }
            n > 3. && n < 180. && shape.clip(line, true).iter().map(|l| map_core::geom::length(l)).sum::<f64>() > n * 0.8
        }).collect();
        if on.is_empty() || site.roads.roads.iter().any(|r| {
            map_core::geom::overlaps([lo, hi], map_core::geom::bounds(&r.line)) && !shape.clip(&r.line, true).is_empty()
        }) { continue; }
        let heights = on.iter().flat_map(|(_, line)| [line[0], line[line.len() - 1]]).map(|p| site.ground.at(p));
        let low = heights.clone().fold(f64::INFINITY, f64::min);
        let top = heights.fold(f64::NEG_INFINITY, f64::max) + 0.04;
        if top - low > 1. { continue; }
        // The neighbouring road deck can extend a little beyond its survey.
        for d in &site.roads.decks {
            if map_core::geom::overlaps([lo, hi], d.outline.bounds()) { shape = shape.minus(&d.outline); }
        }
        let (material, depth) = if on.iter().any(|(way, _)| way.is("railway", "rail")) {
            (Material::Ballast, 0.8)
        } else {
            (Material::Paving, 0.32)
        };
        for polygon in &shape.0 {
            out.push(Platform { id: f.id, material, rgb: 0, polygon: polygon.clone(), top, bottom: top - depth, piles: None });
        }
        for (track, line) in on.into_iter().filter(|(way, _)| way.is("railway", "rail")) {
            for rail in crate::land::rails(track, line) {
                for polygon in rail.and(&shape).0 {
                    out.push(Platform { id: track.id, material: Material::Rail, rgb: 0, polygon, top: top + 0.08, bottom: top, piles: None });
                }
            }
        }
    }
}

/// Each step of a flight on the ground, as deep as the terrain has it rise.
fn steps(site: &Site, out: &mut Vec<Platform>) {
    for f in site.inputs.features.iter().filter(|f| f.is("highway", "steps") && !yes(f, "conveying")) {
        let (Some((_, width)), Some(line)) = (path(f), line_of(f)) else { continue };
        let total = map_core::geom::length(&line);
        if !(0.6..=200.).contains(&total) || line.iter().all(|p| p.abs().max_element() > site.half + 30.) { continue; }
        let height = |s: f64| at(&line, s).map_or(0., |a| site.ground.at(a.0));
        // By stretches: a landing or a slope between two flights has no steps.
        let m = site.inputs.frame.metre(line[0]);
        let parts = (total / m / 4.).ceil();
        for k in 0..parts as u32 {
            let [from, to] = [0., 1.].map(|i| (f64::from(k) + i) / parts * total);
            let rise = (height(to) - height(from)).abs();
            let n = (rise / 0.16).round().min((to - from) / m / 0.26);
            for i in 0..n as u32 {
                let [a, b] = [0., 1.].map(|j| from + (to - from) * (f64::from(i) + j) / n);
                let Some((p, along)) = at(&line, (a + b) / 2.) else { continue };
                // Tiles cut them, so those on an edge belong to both units.
                if p.abs().max_element() > site.half + width || site.asphalt.within(p, 0.3) || site.wet.contains(p) || site.built(p, 0., 2.) { continue; }
                let (u, v) = (along * (b - a) / 2., along.perp() * width / 2.);
                let corners = [p - u - v, p + u - v, p + u + v, p - u + v];
                let ground = corners.map(|q| site.ground.at(q));
                let (low, high) = (ground.into_iter().fold(f64::INFINITY, f64::min), ground.into_iter().fold(f64::NEG_INFINITY, f64::max));
                out.push(Platform { id: f.id, material: Material::Concrete, rgb: 0, polygon: Polygon::quad(corners), top: high + 0.015 + if site.walks.contains(p) { RAISED } else { 0. }, bottom: low - 0.05, piles: None });
            }
        }
    }
}

/// Gaps in a railing, and what stands there already.
struct Openings {
    piers: Segments,
    ways: Segments,
    fences: Segments,
    /// Mapped ones.
    lamps: Points,
}

impl Openings {
    fn new(site: &Site, piers: &[(Platform, Shape)], barriers: &[Barrier]) -> Self {
        let new = || Segments::new(&site.inputs.frame);
        let mut out = Self { piers: new(), ways: new(), fences: new(), lamps: Points::default() };
        for (_, shape) in piers { out.piers.area(shape.0.iter().flat_map(|p| &p.rings), 0); }
        // A mapped screen can have moved out to clear the motorway shoulder.
        let mut screens = std::collections::BTreeSet::new();
        for f in &site.inputs.features {
            if let (true, Geometry::Point(p)) = (f.is("highway", "street_lamp"), &f.geometry) { out.lamps.push(*p, 0); }
            let line = line_of(f).or_else(|| match &f.geometry { Geometry::Area(a) => Some(a.rings[0].clone()), _ => None });
            let Some(line) = line.filter(|_| !hidden(f)) else { continue };
            if f.is("highway", "steps") || f.is("leisure", "slipway") || f.tags.contains_key("highway") && yes(f, "bridge") { out.ways.line(&line, 0); }
            let screen = crate::street::is_noise_screen(f);
            if screen { screens.insert(f.id); }
            if screen || one_of(f, "barrier", &["wall", "hedge", "retaining_wall", "guard_rail"]) || is_railing(f) || f.is("barrier", "fence") { out.fences.line(&line, 0); }
        }
        for b in barriers.iter().filter(|b| screens.contains(&b.id)) { out.fences.line(&b.line, 0); }
        out
    }

    fn at(&self, p: P) -> bool {
        self.piers.within(p, 0.9) || self.ways.nearest(p, 1.7).is_some()
    }
}

pub fn is_railing(f: &Feature) -> bool {
    one_of(f, "barrier", &["railing", "handrail"]) || f.is("barrier", "fence") && one_of(f, "fence_type", &["railing", "handrail"])
}

#[derive(Clone, Copy, PartialEq)]
enum Rail {
    Yes,
    No,
    Open,
}

/// Also the paving nobody mapped between a promenade and its edge.
pub fn build(site: &Site, props: &mut Vec<Prop>, barriers: &mut Vec<Barrier>) -> (Vec<Platform>, Shape) {
    let piers = piers(site);
    let openings = Openings::new(site, &piers, barriers);
    let mut strips = vec![];
    for f in &site.inputs.features {
        let Geometry::Area(area) = &f.geometry else { continue };
        if water_area(f, area).is_none() || f.is("leisure", "swimming_pool") || f.is("amenity", "fountain") { continue; }
        for ring in &area.rings { shore(site, f, ring, &openings, props, barriers, &mut strips); }
    }
    slopes(site, &openings, props, barriers);
    motorway_rails(site, &openings, barriers);
    let mut out: Vec<Platform> = piers.into_iter().map(|p| p.0).collect();
    separate_bridges(site, &mut out);
    steps(site, &mut out);
    (out, Shape::union(strips))
}

/// How far from a shore the paving begins: where lawns or the like lie
/// between, not far. Maps draw shores and kerbs from different sources.
fn paving(site: &Site, m: P, land: P) -> Option<f64> {
    let mut bare = true;
    (1..=20).map(|i| f64::from(i) * 0.4).take_while(|&s| {
        bare &= site.land.at(m + land * s).is_none();
        s < 3.6 || bare || site.paved(m + land * s)
    }).find(|&s| site.paved(m + land * s))
}

fn shore(site: &Site, f: &Feature, ring: &[P], openings: &Openings, props: &mut Vec<Prop>, barriers: &mut Vec<Barrier>, strips: &mut Vec<Polygon>) {
    let panels = panels(&site.inputs.frame, ring, true, PANEL);
    let near = |p: P| p.abs().max_element() < site.half + 30.;
    // Towards land where the edge has a coping, how far the paving is, and
    // whether there is a railing.
    let seen: Vec<Option<(P, f64, Rail)>> = panels.iter().map(|&[a, b]| {
        let m = (a + b) / 2.;
        if !near(m) { return None; }
        let n = (b - a).try_normalize()?.perp();
        let land = match [n, -n].map(|n| site.wet.contains(m + n * 0.6)) { [false, true] => n, [true, false] => -n, _ => return None };
        let level = site.level(m - land * 0.6)?;
        let drop = site.ground.at(m + land * 0.3) - level;
        if drop < STEP || site.keep.within(m, 0.5) || site.built(m + land * 0.4, 0.3, 2.) { return None; }
        let gap = paving(site, m, land)?;
        let rail = if openings.at(m) { Rail::Open } else if drop < DROP || site.asphalt.within(m + land * INSET, 0.15) || openings.fences.nearest(m, 3.).is_some() { Rail::No } else { Rail::Yes };
        Some((land, gap, rail))
    }).collect();
    let n = panels.len();
    let rail = |i: usize| seen[i % n].map_or(Rail::No, |s| s.2);
    for i in 0..n {
        let Some((land, gap, _)) = seen[i] else { continue };
        let [a, b] = panels[i];
        if gap > 0.5 { strips.push(Polygon::quad([a, b, b + land * (gap + 0.2), a + land * (gap + 0.2)])); }
        // Neither a lone panel nor a lone gap.
        let on = match rail(i) {
            Rail::Open => false,
            Rail::Yes => rail(i + 1) == Rail::Yes || rail(i + n - 1) == Rail::Yes,
            Rail::No => rail(i + 1) == Rail::Yes && rail(i + n - 1) == Rail::Yes && !site.asphalt.within((a + b) / 2. + land * INSET, 0.15),
        };
        let m = (a + b) / 2. + land * INSET;
        if !on || !site.owns_near(m) { continue; }
        props.push(prop(Model::Railing, m, yaw(land), [1.05, a.distance(b)], Evidence::Inferred));
        // A promenade is lit, on its railing.
        if i % 7 == 3 && rail(i + 1) == Rail::Yes && !openings.lamps.any(m, 30.) && site.asphalt.nearest(m, 3.).is_none() {
            props.push(prop(Model::Lantern, a + land * INSET, yaw(land), [4.2, 0.48], Evidence::Procedural));
        }
    }
    // Stones along the edge, over what the paving leaves open.
    let mut i = 0;
    while i < n {
        let Some((land, ..)) = seen[i] else { i += 1; continue };
        let mut line = vec![panels[i][0], panels[i][1]];
        let left = land.dot((line[1] - line[0]).perp()) > 0.;
        i += 1;
        while i < n && seen[i].is_some() && panels[i][0].distance(line[line.len() - 1]) < 0.01 { line.push(panels[i][1]); i += 1; }
        let line = offset(&line, if left { 0.2 } else { -0.2 });
        if line.len() > 1 { barriers.push(Barrier { id: f.id, material: Material::Concrete, line, height: 0.15, thickness: 0.44, tops: vec![] }); }
    }
}

/// Railings that someone mapped, panel by panel.
pub fn mapped(site: &Site, f: &Feature, screens: Option<&Segments>, out: &mut Vec<Prop>) {
    let Some(line) = line_of(f) else { return };
    let height = length(f, "height").unwrap_or(1.05).clamp(0.6, 2.);
    for [a, b] in panels(&site.inputs.frame, &line, false, PANEL) {
        let m = (a + b) / 2.;
        if !site.free(m, CLEAR.min(0.25), 0.05, height) || crate::street::coincides(screens, m, (b - a).normalize_or_zero()) { continue; }
        out.push(prop(Model::Railing, m, yaw((b - a).perp()), [height, a.distance(b)], f.evidence));
    }
}

/// Runs of at least three where `yes` holds, as ranges of indices.
fn runs(yes: &[bool]) -> impl Iterator<Item = std::ops::Range<usize>> + '_ {
    let mut at = 0;
    yes.chunk_by(|a, b| a == b).filter_map(move |c| {
        at += c.len();
        (c[0] && c.len() > 2).then(|| at - c.len()..at)
    })
}

/// The road into a garage can pass below the sidewalk within one ground cell.
pub fn underground(inputs: &Inputs) -> Points {
    let mut entrances = Points::default();
    for f in &inputs.features {
        let Geometry::Point(p) = f.geometry else { continue };
        if f.is("amenity", "parking_entrance") && f.is("parking", "underground") {
            entrances.push(p, 0);
        }
    }
    entrances
}

/// A wall that holds up the ground on one side, with a railing where people
/// walk above. False if there is no such drop.
pub fn retaining(site: &Site, f: &Feature, line: &[P], thickness: f64, screens: Option<&Segments>, props: &mut Vec<Prop>, out: &mut Vec<Barrier>) -> bool {
    let panels = panels(&site.inputs.frame, line, false, PANEL);
    // Up the slope, and how high it is on both sides.
    let sides: Vec<Option<(P, f64, f64)>> = panels.iter().map(|&[a, b]| {
        let (m, n) = ((a + b) / 2., (b - a).try_normalize()?.perp());
        if crate::street::coincides(screens, m, n.perp()) { return None; }
        if m.abs().max_element() > site.half + 20. || site.keep.within(m, 0.1) || site.asphalt.within(m, 0.3) || site.wet.contains(m) || site.built(m, 0., 1.5) { return None; }
        let [l, r] = [n, -n].map(|n| site.inputs.terrain.at(m + n * 1.7));
        let (l, r) = (l?, r?);
        Some(if l > r { (n, l, r) } else { (-n, r, l) })
    }).collect();
    let deep: Vec<bool> = sides.iter().map(|s| s.is_some_and(|s| s.1 - s.2 > STEP)).collect();
    if !deep.contains(&true) { return false; }
    // At a short ramp with a mapped underground entrance on the low
    // side, continue the parapet along the sidewalk to the shallow end.
    // Keep the checks for driveways, other barriers and buildings above.
    let garage = map_core::geom::length(line) <= 36. && panels.iter().zip(&sides).any(|(&[a, b], &s)| {
        let Some((up, high, low)) = s else { return false };
        let m = (a + b) / 2.;
        high - low > DROP && site.paved(m + up * 1.7) && site.garages.within(m, 5.).any(|(p, _)| (p - m).dot(up) < -0.5)
    });
    let spans = if garage { sides.iter().map(Option::is_some).collect() } else { deep };
    for range in runs(&spans) {
        let line: Vec<P> = panels[range.start][..1].iter().copied().chain(panels[range.clone()].iter().map(|p| p[1])).collect();
        let top = |i: usize| sides[i.clamp(range.start, range.end - 1)].map_or(0., |s| s.1);
        let tops: Vec<f64> = line.iter().enumerate().map(|(k, &p)| {
            let bank = top(range.start + k).max(top((range.start + k).saturating_sub(1)));
            let base = site.ground.at(p);
            if garage { bank.max(base) + 1. } else { (bank + 0.08).max(base + 0.2) }
        }).collect();
        if !garage {
            for i in range.clone() {
                let Some((up, high, low)) = sides[i] else { continue };
                let [a, b] = panels[i];
                let m = (a + b) / 2.;
                if high - low < DROP || ![1., 2.2].iter().any(|&d| site.paved(m + up * d)) { continue; }
                let k = i - range.start;
                props.push(Prop { foot: Some((tops[k] + tops[k + 1]) / 2.), ..prop(Model::Railing, m, yaw(up), [1., a.distance(b)], Evidence::Inferred) });
            }
        }
        out.push(Barrier { id: f.id, material: Material::Concrete, line, height: 1., thickness, tops });
    }
    true
}

/// Where the ground falls away beside a street: a railing for people on its
/// sidewalk, or else a crash barrier.
fn slopes(site: &Site, openings: &Openings, props: &mut Vec<Prop>, barriers: &mut Vec<Barrier>) {
    for f in &site.inputs.features {
        let (Some(line), true) = (line_of(f), one_of(f, "highway", &["primary", "secondary", "tertiary", "unclassified", "residential", "living_street"])) else { continue };
        let panels = panels(&site.inputs.frame, &line, false, PANEL);
        for side in [1., -1.] {
            let edge: Vec<Option<([P; 2], P, bool)>> = panels.iter().map(|&[a, b]| {
                let m = (a + b) / 2.;
                if m.abs().max_element() > site.half + 20. { return None; }
                let (_, i, _) = site.lines.nearest_of(m, 3., |r| site.road(r).id == f.id)?;
                let road = site.road(i);
                let out = (b - a).try_normalize()?.perp() * side;
                // Its sides, as the way runs.
                let along = at(&road.line, map_core::geom::project(&road.line, m).0)?.1;
                let walk = if along.perp().dot(out) > 0. { road.left } else { road.right }.sidewalk;
                let by = road.width / 2. + walk + if walk > 0. { 0.15 } else { 0.5 };
                let q = m + out * by;
                let height = |d: f64| site.inputs.terrain.at(q + out * d);
                let drop = height(-0.5)? - height(2.5)?;
                let free = !site.asphalt.within(q, 0.3) && !site.asphalt.within(q + out * 3., 0.5) && !site.keep.within(q, 1.5) && !site.wet.within(q, 3.) && site.solids.nearest(q, 4.).is_none()
                    && !site.solids.contains(q) && openings.fences.nearest(q, 3.).is_none() && openings.ways.nearest(q, 1.7).is_none();
                (drop > 1.3 && free).then_some(([a + out * by, b + out * by], out, walk > 0.))
            }).collect();
            let deep: Vec<bool> = edge.iter().map(Option::is_some).collect();
            for range in runs(&deep) {
                let part: Vec<_> = edge[range].iter().flatten().copied().collect();
                if part.iter().filter(|p| p.2).count() * 2 > part.len() {
                    props.extend(part.iter().map(|&([a, b], out, _)| prop(Model::Railing, (a + b) / 2., yaw(-out), [1.05, a.distance(b)], Evidence::Inferred)));
                } else {
                    let line = part.iter().map(|p| p.0[0]).chain(part.last().map(|p| p.0[1])).collect();
                    barriers.push(Barrier { id: f.id, material: Material::Metal, line, height: 0.75, thickness: 0.1, tops: vec![] });
                }
            }
        }
    }
}

/// Passages through buildings and covered galleries can be ground roads.
fn mainline(site: &Site, i: usize) -> bool {
    let r = &site.roads.roads[i];
    let features = &site.inputs.features;
    let covered = |k: usize| yes(&features[k], "covered") || yes(&features[k], "tunnel");
    r.class == "motorway" && r.oneway && (2..=5).contains(&r.lanes) && !r.roundabout && !r.unpaved
        && (r.speed == 0 || r.speed >= 80) && r.structure == map_core::Structure::Ground
        && !features.binary_search_by_key(&r.id, |f| f.id).is_ok_and(covered)
}

/// A plaza taper can continue onto a fast road, then run out long
/// before the next way split. The widths are linear until they hit zero.
fn toll_taper(site: &Site, i: usize, p: P) -> bool {
    let Some(taper) = site.roads.toll_tapers.get(&i) else { return false };
    let line = &site.roads.roads[i].line;
    let s = map_core::geom::project(line, p).0;
    taper.extra(s / map_core::geom::length(line).max(0.01)) > 0.
}

/// Signed distance left of p where a segment crosses the normal. Count
/// shared vertices just once, including across a split in an OSM way.
fn across(p: P, along: P, a: P, b: P) -> Option<f64> {
    let (u, v) = ((a - p).dot(along), (b - p).dot(along));
    ((u > 0.) != (v > 0.)).then(|| along.perp_dot(a.lerp(b, u / (u - v)) - p))
}

/// The two rail offsets, positive outwards on each side. Look across
/// the road, not for the nearest way: it is often our own continuation.
fn rail_offsets(site: &Site, pavement: &map_core::geom::Rows, eligible: &[usize], i: usize, p: P, along: P) -> [Option<f64>; 2] {
    let empty = [None; 2];
    if p.abs().max_element() > site.half + 45. || toll_taper(site, i, p) { return empty; }
    let road = &site.roads.roads[i];
    let m = site.inputs.frame.metre(p);
    // Two butt caps can round to adjacent overlay cells. Read just
    // inside the way only if the road continues across that join.
    let p = if pavement.contains(p) { p } else {
        let step = along * (0.01 * m);
        if !pavement.contains(p - step) || !pavement.contains(p + step) { return empty; }
        p + step
    };
    let left = along.perp();
    let reach = road.width / 2. + 5. * m;
    let (a, b) = (p - left * reach, p + left * (30. * m));
    let bounds = [a.min(b), a.max(b)];
    let mut separation = f64::INFINITY;
    let mut between = f64::INFINITY;
    let mut outside = f64::INFINITY;
    for j in site.lines.around(bounds) {
        let other = site.road(j);
        let j = j as usize;
        if j == i || other.layer != road.layer { continue; }
        for w in other.line.windows(2) {
            let Some(d) = across(p, along, w[0], w[1]) else { continue };
            let dir = (w[1] - w[0]).normalize_or_zero();
            if d > 0. && d <= 30. * m && dir.dot(along) < -0.95
                && eligible.binary_search(&j).is_ok() && !toll_taper(site, j, p + left * d) {
                separation = separation.min(d);
            } else if d.abs() > 0.01 * m || other.class.ends_with("_link") {
                // No following the outside of a slip road, nor jumping
                // over another lane to find a median beyond it.
                if d >= 0. { between = between.min(d); }
                if d <= 0. { outside = outside.min(-d - other.width / 2.); }
            }
        }
    }
    // A branch can itself be tagged motorway. It cannot be part of this
    // pair if its normal crosses the through lanes first.
    if !separation.is_finite() || between <= separation { return empty; }
    let (mut right, mut near, mut far) = (f64::INFINITY, f64::INFINITY, 0_f64);
    for [a, b] in pavement.edges(bounds) {
        let Some(d) = across(p, along, a, b) else { continue };
        if d < 0. { right = right.min(-d); }
        if d > 0. && d < separation {
            near = near.min(d);
            far = far.max(d);
        }
    }
    let outer = (right <= reach && right + 1.5 * m < outside).then_some(right + 0.65 * m);
    let gap = far - near;
    // Two independent rails only on a broad reservation. Otherwise
    // the carriageways share one beam halfway between the paved edges.
    let median = if near > reach || gap < 0.6 * m { None }
        else if gap >= 3.25 * m { Some(near + 0.5 * m) }
        else { Some((near + far) / 2.) };
    [median, outer]
}

/// Extra obstacles on a motorway. The ordinary openings already include
/// mapped fences, guard rails and both positions of a shifted screen.
struct RailGaps {
    gates: Segments,
    blocked: Segments,
    areas: Segments,
    booths: Points,
}

impl RailGaps {
    fn new(site: &Site, barriers: &[Barrier]) -> Self {
        let new = || Segments::new(&site.inputs.frame);
        let mut out = Self { gates: new(), blocked: new(), areas: new(), booths: Points::default() };
        for (i, f) in site.inputs.features.iter().enumerate() {
            if f.toll_stop() && !hidden(f) {
                if let Geometry::Point(p) = f.geometry { out.booths.push(site.roads.toll_point(f.id, p), 0); }
            }
            let wall = if crate::street::is_gate(f) { &mut out.gates }
                else if yes(f, "barrier") && !hidden(f) { &mut out.blocked }
                else { continue };
            match &f.geometry {
                Geometry::Point(p) => wall.push(*p, *p, 0),
                Geometry::Line(nodes) => for w in nodes.windows(2) { wall.push(w[0].1, w[1].1, 0); },
                Geometry::Area(a) => out.areas.area(&a.rings, (site.roads.decks.len() + i) as u32),
            }
        }
        for b in barriers { out.blocked.line(&b.line, 0); }
        for fan in &site.roads.toll_fans { out.booths.push(fan.centre, 0); }
        for (i, deck) in site.roads.decks.iter().enumerate() {
            if deck.structure == map_core::Structure::Tunnel {
                out.areas.area(deck.outline.0.iter().flat_map(|p| &p.rings), i as u32);
            }
        }
        out
    }

    /// Cover the whole beam, including its thickness. An opening can
    /// lie between any two samples, even at a very shallow angle.
    fn clear(&self, site: &Site, openings: &Openings, a: P, b: P, m: f64) -> bool {
        let len = a.distance(b);
        let mid = (a + b) / 2.;
        if mid.abs().max_element() > site.half + 15. || self.booths.any(mid, 100. * m)
            || self.gates.nearest(mid, 3.5 * m + len / 2.).is_some() { return false; }
        let n = (len / (0.5 * m)).ceil().max(1.);
        let radius = (len / (2. * n)).hypot(0.06 * m) + 0.02 * m;
        (0..n as u32).all(|i| {
            let p = a.lerp(b, (f64::from(i) + 0.5) / n);
            // Sink the post into the actual road surface. Even a buried
            // roof can be flush with the road, or sit in a terrain cut.
            let blocks = |i: u32| site.roads.decks.get(i as usize).is_none_or(|deck| {
                site.ground.floor(p) - deck.height(p) < deck.bore.depth() + 0.75
            });
            self.blocked.nearest(p, 1.7 * m).is_none() && openings.fences.nearest(p, 1.7 * m).is_none()
                && !site.asphalt.within(p, radius) && !site.walks.within(p, radius) && !site.wet.within(p, radius)
                && !site.solids.within(p, radius) && !site.keep.within(p, 0.5 * m) && !openings.at(p)
                && self.areas.nearest_of(p, 1.7 * m, blocks).is_none() && !self.areas.containing(p).into_iter().any(blocks)
        })
    }
}

/// Join simple continuations for a common tangent, flare and minimum
/// run length. Keep each road index for attribution when cutting the rail.
fn carriageways(site: &Site, eligible: &[usize]) -> Vec<Vec<usize>> {
    let roads = &site.roads.roads;
    let mut ends = std::collections::BTreeMap::<_, Vec<_>>::new();
    for &i in eligible {
        for node in [roads[i].from, roads[i].to] { ends.entry(node).or_default().push(i); }
    }
    let next = |i: usize, forward: bool| {
        let node = if forward { roads[i].to } else { roads[i].from };
        let pair = ends.get(&node)?;
        if pair.len() != 2 { return None; }
        let &j = pair.iter().find(|&&j| j != i)?;
        let other = &roads[j];
        (other.layer == roads[i].layer && (if forward { other.from } else { other.to }) == node).then_some(j)
    };
    let mut chains = vec![];
    let mut seen = vec![false; roads.len()];
    for &start in eligible.iter().filter(|&&i| next(i, false).is_none()).chain(eligible) {
        if seen[start] { continue; }
        let mut chain = vec![];
        let mut current = Some(start);
        while let Some(i) = current.filter(|&i| !seen[i]) {
            seen[i] = true;
            chain.push(i);
            current = next(i, true);
        }
        chains.push(chain);
    }
    chains
}

struct RailStation {
    at: P,
    left: P,
    /// Outwards, at the median and the verge.
    offsets: [Option<f64>; 2],
}

impl RailStation {
    /// Run both ways to ease out before a wider shoulder and back after
    /// it. Only increase offsets, never cut into the observed pavement.
    fn ease<'a>(stations: impl Iterator<Item = &'a mut Self>) {
        let mut previous: Option<&Self> = None;
        for station in stations {
            if let Some(last) = previous {
                let change = last.at.distance(station.at) * 0.15;
                for (offset, before) in station.offsets.iter_mut().zip(last.offsets) {
                    if let (Some(b), Some(a)) = (offset, before) { *b = b.max(a - change); }
                }
            }
            previous = Some(station);
        }
    }

    fn point(&self, side: usize) -> Option<P> {
        Some(self.at + self.left * self.offsets[side]? * if side == 0 { 1. } else { -1. })
    }
}

fn motorway_rails(site: &Site, openings: &Openings, barriers: &mut Vec<Barrier>) {
    let roads = &site.roads.roads;
    let eligible: Vec<_> = (0..roads.len()).filter(|&i| mainline(site, i)).collect();
    if eligible.len() < 2 { return; }
    let chains = carriageways(site, &eligible);
    if chains.len() < 2 { return; }
    let pavement = map_core::geom::Rows::new(&site.roads.asphalt);
    let mut gaps = RailGaps::new(site, barriers);
    for chain in chains {
        let parts: Vec<_> = chain.into_iter().flat_map(|i| {
            panels(&site.inputs.frame, &roads[i].line, false, PANEL).into_iter().map(move |part| (i, part))
        }).collect();
        if parts.is_empty() { continue; }
        let mut stations: Vec<_> = (0..=parts.len()).map(|k| {
            let (i, [a, b]) = parts[k.min(parts.len() - 1)];
            let p = if k == parts.len() { b } else { a };
            let [u, v] = [k.saturating_sub(1), k.min(parts.len() - 1)].map(|j| {
                let [a, b] = parts[j].1;
                (b - a).normalize_or_zero()
            });
            let along = (u + v).normalize_or_zero();
            RailStation { at: p, left: along.perp(), offsets: rail_offsets(site, &pavement, &eligible, i, p, along) }
        }).collect();
        RailStation::ease(stations.iter_mut());
        RailStation::ease(stations.iter_mut().rev());
        for side in 0..2 {
            let ok: Vec<_> = stations.windows(2).map(|w| {
                let (Some(a), Some(b)) = (w[0].point(side), w[1].point(side)) else { return false };
                let length = w[0].at.distance(w[1].at);
                a.distance(b) <= length * 1.2 && gaps.clear(site, openings, a, b, site.inputs.frame.metre(a))
            }).collect();
            let start = barriers.len();
            for range in runs(&ok) {
                let mut first = range.start;
                while first < range.end {
                    let id = roads[parts[first].0].id;
                    let mut end = first + 1;
                    while end < range.end && roads[parts[end].0].id == id { end += 1; }
                    let line = stations[first..=end].iter().filter_map(|s| s.point(side)).collect();
                    barriers.push(Barrier { id, material: Material::Metal, line, height: 0.75, thickness: 0.12, tops: vec![] });
                    first = end;
                }
            }
            // Let a whole continuous run claim the median. Choosing a
            // side by compass heading would switch owners in a bend,
            // and choosing by way id would switch at each short split.
            if side == 0 {
                for b in &barriers[start..] { gaps.blocked.line(&b.line, 0); }
            }
        }
    }
}
