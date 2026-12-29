//! A booth node locates a stop in a lane. The cabin and columns stand
//! beside it, on protected islands, under the ordinary mapped roof.
use crate::tags::{colour, hidden, length, metres, yes};
use crate::{index::Points, street::is_street, Site};
use map_core::geom::{self, at, project};
use map_core::{Barrier, Building, Evidence, Feature, Geometry, Id, Inputs, Marking, Material, Paint, Platform, Polygon, Road, Roads, Roof, Shape, P};
use std::collections::BTreeSet;

mod median;
mod roof;
mod tips;

// Even a 110 m carriageway or a roof over opposing banks can cross a
// unit edge. Keep the whole structure within the 250 m input margin.
const HALF_ROAD: f64 = 61.;
const ROOF_SPAN: f64 = 180.;

fn booth(roads: &Roads, f: &Feature) -> Option<P> {
    let Geometry::Point(p) = f.geometry else { return None };
    (f.toll_stop() && !hidden(f) && !yes(f, "bridge")).then(|| roads.toll_point(f.id, p))
}

fn feature(inputs: &Inputs, id: Id) -> Option<&Feature> {
    let index = inputs.features.binary_search_by_key(&id, |f| f.id).ok()?;
    Some(&inputs.features[index])
}

fn canopy(inputs: &Inputs, b: &Building) -> bool {
    if !matches!(b.usage.as_str(), "roof" | "canopy") || b.levels != 0 || b.min_height < crate::buildings::HEADROOM { return false; }
    let [lo, hi] = b.polygon.bounds();
    lo.distance(hi) <= ROOF_SPAN * inputs.frame.metre(lo)
}

/// Keep the ordinary Building (including its underside, semantic volume,
/// roof shape and colour). A plaza needs height for trucks. Adding generic
/// building storeys to a tagged clearance would produce a wall above it.
pub(super) fn canopies(inputs: &Inputs, roads: &Roads, buildings: &mut [Building]) {
    let gates: Vec<_> = inputs.features.iter().filter_map(|f| {
        let p = booth(roads, f)?;
        let gap = 0.6 * inputs.frame.metre(p);
        let limit = |f| length(f, "maxheight:physical").or_else(|| length(f, "maxheight")).filter(|h| *h < 9.).unwrap_or(0.);
        let headroom = roads.roads.iter().filter(|r| is_street(r) && project(&r.line, p).1 < gap)
            .map(|r| feature(inputs, r.id).map_or(0., limit)).reduce(f64::max)?.max(limit(f));
        Some((p, (headroom + 0.45).max(5.5)))
    }).collect();
    if gates.is_empty() { return; }
    for b in buildings.iter_mut().filter(|b| canopy(inputs, b)) {
        let Some(f) = feature(inputs, b.id) else { continue };
        let ring = &b.polygon.rings[0];
        let low = ring.iter().filter_map(|&p| inputs.terrain.at(p)).reduce(f64::min);
        let Some(clear) = gates.iter().filter(|(p, _)| b.polygon.contains(*p)).map(|&(p, h)| {
            // The building is level, relative to the lowest corner.
            h + inputs.terrain.at(p).zip(low).map_or(0., |(z, foot)| (z - foot).clamp(0., 3.))
        }).reduce(f64::max) else { continue };
        let written = ["height", "building:height", "est_height"].iter().any(|key| length(f, key).is_some());
        let underside = length(f, "min_height").or_else(|| length(f, "building:min_level")).is_some();
        let levels = length(f, "building:levels").is_some();
        let eaves = b.height - b.roof_height;
        // A high mapped top can accommodate a deeper truss above the
        // clearance. A pitched roof already accounts for its own rise.
        let depth = length(f, "roof:height").filter(|h| b.roof == Roof::Flat && (0.2..=2.5).contains(h))
            .unwrap_or(if written || levels { (eaves - clear).clamp(1.28, 2.4) } else { 1.28 });
        if !underside {
            b.min_height = if written {
                // Leave the tagged top in place, including a low one.
                (eaves - depth).max(clear.min(b.min_height))
            } else if levels {
                clear.max(eaves - depth)
            } else {
                clear
            };
        }
        if !written && (!levels || (b.min_height + depth - eaves).abs() > 0.001) {
            b.height = b.min_height + depth + b.roof_height;
            b.height_evidence = Evidence::Inferred;
        }
        if f.tag("building:colour").is_none() && f.tag("building:material").is_none() {
            b.wall_rgb = f.tag("colour").and_then(colour).unwrap_or(0x6b8597);
        }
        if let Some(record) = roof::record(inputs, roads, b) {
            roof::apply(b, f, record, written || levels);
        }
    }
}

/// Along and to the left, in true metres.
#[derive(Clone, Copy)]
struct Axis {
    centre: P,
    unit: P,
}

impl Axis {
    fn point(self, x: f64, y: f64) -> P {
        self.centre + self.unit * x + self.unit.perp() * y
    }

    fn offset(self, by: f64) -> Self {
        Self { centre: self.point(0., by), ..self }
    }

    /// Infer only the casing colour. The geometry says nothing about
    /// payment options or which gates are open. A row must be on this
    /// approach and no other colour may compete for the same channel.
    fn trim(self, arrows: &[(P, u32)]) -> u32 {
        let mut seen: Vec<f64> = vec![];
        let mut trim = None;
        for &(at, rgb) in arrows {
            let v = (self.centre - at) / self.unit.length_squared();
            let distance = v.dot(self.unit);
            if !(12. ..=66.).contains(&distance) || v.perp_dot(self.unit).abs() > 1.5 { continue; }
            if trim.replace(rgb).is_some_and(|c| c != rgb) { return GRAPHITE; }
            if seen.iter().all(|d| (d - distance).abs() >= 3.) { seen.push(distance); }
        }
        trim.filter(|_| seen.len() >= 3).unwrap_or(GRAPHITE)
    }

    fn rect(self, x: f64, y: f64, length: f64, width: f64) -> Polygon {
        let p = self.point(x, y);
        let (u, v) = (self.unit * (length / 2.), self.unit.perp() * (width / 2.));
        Polygon::quad([p - u - v, p + u - v, p + u + v, p - u + v])
    }
}

/// A bank has regular lanes all the way across. A parking strip, a
/// shared turn lane or different tagged widths invalidate that assumption.
fn bank(inputs: &Inputs, road: &Road) -> bool {
    let separate = road.class == "service" && road.oneway && road.lanes == 1
        && feature(inputs, road.id).is_some_and(|w| w.is("toll", "yes"));
    if !separate && !matches!(road.class.as_str(), "motorway" | "motorway_link" | "trunk" | "trunk_link")
        || road.roundabout || road.unpaved
        || road.carriageway() != [road.width / 2., -road.width / 2.] { return false; }
    let Some(f) = feature(inputs, road.id) else { return true };
    // Two lanes can be just the road compiler's default for a two-way
    // road, without any mapped division at the stop.
    if !road.oneway && road.lanes == 2 && !f.tags.keys().any(|k| k == "lanes" || k.starts_with("lanes:") || k.starts_with("width:lanes")) {
        return false;
    }
    let pitch = road.width / (inputs.frame.metre(road.line[0]) * f64::from(road.lanes));
    f.tag("lanes:both_ways").is_none_or(|v| v == "0") && ["width:lanes", "width:lanes:forward", "width:lanes:backward"].iter()
        .filter_map(|key| f.tag(key)).all(|list| list.split('|').all(|v| metres(v).is_some_and(|w| (w - pitch).abs() < 0.02)))
}

/// On a two-way bank the first lanes from the left face the other way.
/// Require the direction split to be explicit before fitting lane hardware.
fn backward(inputs: &Inputs, road: &Road) -> Option<u32> {
    if road.oneway { return Some(0); }
    let f = feature(inputs, road.id)?;
    let count = |key| f.tag(key)?.trim().parse::<u32>().ok();
    let n = road.lanes - road.forward;
    (count("lanes:backward") == Some(n) && count("lanes:forward") == Some(road.forward)).then_some(n)
}

/// One stop may be on a way boundary, or on a very short way just
/// under the eaves. Follow at most one matching way on either end.
struct Passage {
    covered: bool,
    lengths: [f64; 2],
    traffic: Shape,
}

impl Passage {
    fn new(site: &Site, i: u32, station: f64, axis: Axis, width: f64) -> Option<Self> {
        let metre = axis.unit.length();
        let road = site.road(i);
        // A motorway can resume its normal speed at the booth node.
        // Either way may be nearest. Only accept a fast exit if a
        // matching slow approach reaches the very same stop.
        let at_stop = 0.6 * metre;
        let bank_width = |j: u32, s| site.road(j).toll_width(s, site.roads.toll_tapers.get(&(j as usize)));
        let through = bank_width(i, station);
        if road.speed > 80 && station > at_stop { return None; }
        let known = |i| feature(site.inputs, site.road(i).id).is_some_and(|w| w.is("covered", "yes"));
        let mut covered = known(i);
        let mut ways = vec![i];
        let mut lengths = [tips::LIMIT; 2];
        for (start, node, point, dist) in [
            (true, road.from, *road.line.first()?, station),
            (false, road.to, *road.line.last()?, geom::length(&road.line) - station),
        ] {
            if dist >= (tips::LIMIT + 2.) * metre { continue; }
            let mut adjacent = site.lines.around([point, point]).into_iter().filter(|&j| {
                let r = site.road(j);
                i != j && (r.from == node || r.to == node)
            });
            let next = adjacent.next().filter(|&j| {
                let r = site.road(j);
                let same = (if start { r.to } else { r.from }) == node;
                let entry = if start { r } else { road };
                let slow = road.speed.max(r.speed) <= 80
                    || same && road.oneway && road.lanes >= 3 && dist <= at_stop && entry.speed <= 80;
                slow && adjacent.next().is_none() && bank(site.inputs, r) && r.oneway == road.oneway
                    && r.lanes == road.lanes && (if same { r.forward } else { r.lanes - r.forward }) == road.forward
                    && (bank_width(j, if r.from == node { 0. } else { geom::length(&r.line) }) - through).abs() <= 0.15 * metre
            });
            if let Some(j) = next {
                covered |= dist <= at_stop && known(j);
                ways.push(j);
            }
            let end = dist + next.map_or(0., |j| geom::length(&site.road(j).line));
            lengths[usize::from(!start)] = (end / metre).min(tips::LIMIT);
        }
        if lengths.iter().any(|&d| d < 3.2) { return None; }

        // Keep a full three metres clear along each actual offset path,
        // including the mitres at bends. Reserve other ways at full width,
        // even when the centre of the opposing bank is many lanes away.
        let reach = width / 2. + (HALF_ROAD + tips::LIMIT) * metre;
        let bounds = [axis.centre - reach, axis.centre + reach];
        let window = Shape::from(Polygon::rectangle(bounds));
        let mut paths = vec![];
        for j in site.lines.around(bounds) {
            let r = site.road(j);
            let (s, distance) = project(&r.line, axis.centre);
            let w = bank_width(j, s);
            if distance > (width + w) / 2. + tips::LIMIT * metre { continue; }
            // Two measured rows under a common roof share an edge
            // island. Reserve the actual neighbouring lanes there,
            // leaving the kerb between the rows available exactly once.
            let shares = site.roads.toll_fans.iter().any(|fan| {
                if fan.edges == map_core::TollEdges::InteriorOnly || fan.along.perp_dot(axis.unit).abs() > 0.01 { return false; }
                let expected = (width + fan.pitch * f64::from(fan.channels)) / 2.;
                let delta = fan.centre - axis.centre;
                delta.dot(axis.unit).abs() < 0.3 && (delta.length() - expected).abs() < 0.15
                    && site.roads.toll_centres.get(&fan.booth).is_some_and(|&p| project(&r.line, p).1 <= at_stop)
            });
            if ways.contains(&j) || shares {
                // A long island can reach the start of a taper. Follow
                // the changing lane width all the way to its tip.
                let mut points = r.line.clone();
                points.dedup_by(|a, b| a.distance(*b) <= 1e-6);
                let length = geom::length(&points).max(0.01);
                let taper = site.roads.toll_tapers.get(&(j as usize)).filter(|t| t.bank.is_some());
                let mut station = 0.;
                let sides: Vec<_> = geom::offset(&points, 1.).into_iter().enumerate().map(|(k, q)| {
                    if k > 0 { station += points[k - 1].distance(points[k]); }
                    let extra = taper.map_or(0., |t| t.extra(station / length));
                    (q - points[k]) * (r.width + 2. * extra)
                }).collect();
                for k in 0..r.lanes {
                    let by = 0.5 - (f64::from(k) + 0.5) / f64::from(r.lanes);
                    let path: Vec<_> = points.iter().zip(&sides).map(|(&p, &v)| p + v * by).collect();
                    for line in window.clip(&path, true) {
                        paths.extend(geom::stroke(&line, 3.02 * metre, geom::Cap::Butt).0);
                    }
                }
            } else {
                for line in window.clip(&r.line, true) {
                    paths.extend(geom::stroke(&line, w, geom::Cap::Butt).0);
                }
            }
        }
        // A verge island can sit in a channel of the opposing bank.
        // Reserve all nearby payment paths as well as the through lanes.
        for fan in &site.roads.toll_fans {
            if !geom::overlaps(bounds, fan.apron.bounds()) { continue; }
            for line in fan.paths() {
                paths.extend(geom::stroke(&line, 3.02 * metre, geom::Cap::Butt).0);
            }
        }
        Some(Self { covered, lengths, traffic: Shape::union(paths) })
    }
}

struct Island {
    axis: Axis,
    width: f64,
    lengths: [f64; 2],
    outline: Polygon,
    bottom: f64,
    top: f64,
}

impl Island {
    /// Check the actual tapers against the lane paths. On the verge
    /// overlapping discs keep even the corners off the asphalt.
    fn fit(site: &Site, axis: Axis, width: f64, passage: Option<&Passage>, cover: Option<Canopy>) -> Option<Self> {
        // A stop can sit close to an eave. Check the whole footprint
        // before accepting a length, so the shorter island can still fit.
        [5.2, 3.2].into_iter().find_map(|n| {
            Self::check(site, axis, width, passage, [n; 2])
                .filter(|island| cover.is_none_or(|roof| roof.covers(&island.outline)))
        })
    }

    fn check(site: &Site, axis: Axis, width: f64, passage: Option<&Passage>, lengths: [f64; 2]) -> Option<Self> {
        let radius = (width / 2.).hypot(0.2) * axis.unit.length();
        let outline = Self::outline(axis, lengths, width);
        if let Some(path) = passage {
            if lengths.iter().zip(path.lengths).any(|(&n, max)| n > max)
                || !path.traffic.and(&Shape::from(outline.clone())).is_empty() { return None; }
        }
        let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
        let length = lengths[0] + lengths[1];
        let steps = (length / 0.4).ceil() as u32;
        for j in 0..=steps {
            let x = length * f64::from(j) / f64::from(steps) - lengths[0];
            let p = axis.point(x, 0.);
            // A seam can open between two butt ends at a slight bend.
            let fits = if passage.is_some() { site.asphalt.within(p, 0.02 * axis.unit.length()) } else { !site.asphalt.within(p, radius) };
            if !fits || site.keep.within(p, radius) || site.built(p, radius, 3.)
                || site.wet.within(p, radius) || site.walks.within(p, radius) { return None; }
            for y in [-width / 2., 0., width / 2.] {
                let h = site.ground.floor(axis.point(x, y));
                low = low.min(h);
                high = high.max(h);
            }
        }
        (high - low < 0.55).then_some(Self { axis, width, lengths, outline, bottom: low - 0.1, top: high + 0.17 })
    }

    fn verge(site: &Site, axis: Axis, half: f64, pitch: f64, paved: Option<(&Passage, Canopy)>, compact: bool) -> Option<Self> {
        // The kerb may flare on either approach. Stay within arm's reach
        // of the asphalt, even if a survey makes it narrower than the way.
        let edge = half + (3.02 - pitch).max(0.) / 2.;
        let widths: &[f64] = if compact { &[0.78] } else { &[1.36, 1.08, 0.84] };
        for side in [1., -1.] {
            for gap in [0.04, 0.29, 0.54] {
                for &width in widths {
                    let by = edge + (width / 2.).hypot(0.2) + gap;
                    let a = axis.offset(side * by);
                    if paved.is_none() && site.asphalt.nearest(a.centre, (width / 2. + 0.8) * axis.unit.length()).is_none() { continue; }
                    let island = if compact {
                        Self::check(site, a, width, None, [1.7; 2])
                    } else {
                        let (passage, cover) = paved.unzip();
                        Self::fit(site, a, width, passage, cover)
                    };
                    if island.is_some() { return island; }
                }
            }
        }
        None
    }

    fn between(site: &Site, axis: Axis, passage: &Passage, pitch: f64) -> Option<Self> {
        let max = (pitch - 3.08).min(1.36);
        [max, 0.84, 0.6].into_iter().filter(|&w| w <= max).find_map(|w| Self::fit(site, axis, w, Some(passage), None))
    }

    /// Stay out of unrelated buildings, even a raised building part.
    /// A low tagged canopy can also leave too little space for a cabin.
    fn clear(&self, site: &Site, roof: Option<Canopy>) -> bool {
        let blocked = |i| roof.is_none_or(|r| r.index != i || r.bottom < self.top + 2.45);
        let bounds = self.outline.bounds();
        !site.solids.containing(self.axis.centre).into_iter().any(blocked)
            && !site.solids.around(bounds).into_iter().any(|i| {
                let b = &site.buildings[i as usize];
                blocked(i) && geom::overlaps(bounds, b.polygon.bounds())
                    && !Shape::from(self.outline.clone()).and(&Shape::from(b.polygon.clone())).is_empty()
            })
    }
}

struct Parts<'a> {
    out: &'a mut Vec<Platform>,
    id: Id,
}

impl Parts<'_> {
    fn add(&mut self, polygon: Polygon, bottom: f64, top: f64, material: Material, rgb: u32) {
        self.out.push(Platform { id: self.id, polygon, bottom, top, material, rgb, piles: None });
    }
}

const STEEL: u32 = 0x60717a;
const ALLOY: u32 = 0xb7c2c3;
const GRAPHITE: u32 = 0x303c45;
const CONCRETE: u32 = 0xbab8ae;

impl Island {
    fn outline(a: Axis, [back, end]: [f64; 2], w: f64) -> Polygon {
        let edge = |side: f64| [
            a.point(-back, side * 0.12 * w), a.point(-back + 0.3, side * 0.31 * w),
            a.point(1.25 - back, side * w / 2.), a.point(end - 1.25, side * w / 2.),
            a.point(end - 0.3, side * 0.31 * w), a.point(end, side * 0.12 * w),
        ];
        Polygon::new(vec![edge(-1.).into_iter().chain(edge(1.).into_iter().rev()).collect()])
    }

    /// A self-service pedestal on a parking aisle. Face the reader
    /// toward the car whichever side has space for the plinth.
    fn terminal(self, parts: &mut Parts, lane: P) {
        let (a, z) = (self.axis, self.top);
        let face = (lane - a.centre).dot(a.unit.perp()).signum();
        parts.add(self.outline, self.bottom, z, Material::Concrete, CONCRETE);
        let mut panel = |x, y, l, w, lo, hi, rgb| {
            parts.add(a.rect(x, face * y, l, w), z + lo, z + hi, Material::Metal, rgb);
        };
        panel(0., 0., 0.4, 0.34, 0., 0.78, STEEL);
        panel(0., 0.04, 0.54, 0.45, 0.78, 1.36, ALLOY);
        panel(0., 0.28, 0.42, 0.04, 0.89, 1.29, GRAPHITE);
        panel(0., 0.31, 0.25, 0.04, 0.95, 1.0, ALLOY);
        panel(0., 0.08, 0.64, 0.56, 1.36, 1.42, STEEL);
        for x in [-0.92, 0.92] {
            panel(x, 0., 0.18, 0.18, 0., 0.61, GRAPHITE);
            panel(x, 0., 0.18, 0.18, 0.61, 0.72, 0xe5b744);
        }
    }

    fn build(self, parts: &mut Parts, roof: Option<Canopy>) {
        let (a, w, z) = (self.axis, self.width, self.top);
        parts.add(self.outline, self.bottom, z, Material::Concrete, CONCRETE);
        // A raised plinth, metal skirt, counter, inset wraparound glazing
        // with corner posts and a sliding pane, then a projecting drip cap.
        let mut band = |length, width, lo, hi, rgb| parts.add(a.rect(0., 0., length, width), z + lo, z + hi, Material::Metal, rgb);
        band(2.56, w - 0.06, 0., 0.18, GRAPHITE);
        band(2.42, w - 0.14, 0.18, 0.78, 0xd5d8d2);
        band(2.42, w - 0.14, 0.78, 0.92, 0x486879);
        band(2.48, w - 0.05, 0.92, 1.02, ALLOY);
        band(2.34, w - 0.24, 1.02, 2.13, 0x395e73);
        band(2.46, w - 0.10, 2.13, 2.32, STEEL);
        band(2.72, w, 2.32, 2.43, ALLOY);
        for side in [-1., 1.] {
            for x in [-1.12, 0.24, 1.12] {
                parts.add(a.rect(x, side * (w / 2. - 0.09), 0.1, 0.06), z + 1.02, z + 2.13, Material::Metal, ALLOY);
            }
        }
        // A skewed eave can leave only one of the posts under the roof.
        let girder = roof.and_then(|r| {
            let beam = [2. * self.lengths[0].min(self.lengths[1]) - 1.2, 4.6].map(|l| a.rect(0., 0., l, 0.42)).into_iter().find(|beam| r.covers(beam))?;
            parts.add(beam, r.bottom - 0.4, r.bottom - 0.08, Material::Metal, STEEL);
            for sign in [-1., 1.] {
                parts.add(a.rect(sign * 1.86, 0., 0.64, 0.4), r.bottom - 0.08, r.bottom, Material::Metal, GRAPHITE);
            }
            Some(r.bottom - 0.4)
        });
        let mut carried = false;
        for sign in [-1., 1.] {
            // Tapered concrete crash cushion, twin rub rails and end cap.
            let nose = |x, y| a.point(sign * x, y * w);
            let tip = self.lengths[usize::from(sign > 0.)] - 0.24;
            let shield = Polygon::quad([nose(2.26, -0.34), nose(tip, -0.18), nose(tip, 0.18), nose(2.26, 0.34)]);
            let rail = Polygon::quad([nose(2.26, -0.39), nose(tip, -0.22), nose(tip, 0.22), nose(2.26, 0.39)]);
            parts.add(shield.clone(), z, z + 0.36, Material::Concrete, CONCRETE);
            parts.add(rail.clone(), z + 0.36, z + 0.51, Material::Metal, ALLOY);
            parts.add(shield, z + 0.51, z + 0.6, Material::Metal, GRAPHITE);
            parts.add(rail, z + 0.6, z + 0.76, Material::Metal, ALLOY);
            parts.add(a.rect(sign * (tip + 0.05), 0., 0.1, 0.4 * w), z + 0.24, z + 0.78, Material::Metal, 0xf1b334);
            // Either a column with a foot and bearing, or a short equipment
            // pedestal. Nothing extends laterally into the lane.
            let post = |length, width| a.rect(sign * 1.86, 0., length, width);
            parts.add(post(0.56, 0.5), z, z + 0.82, Material::Concrete, 0xa8a8a0);
            let cap = post(0.8, 0.44);
            if let Some(top) = girder.or_else(|| roof.filter(|r| r.covers(&cap)).map(|r| r.bottom)) {
                carried = true;
                parts.add(post(0.36, 0.32), z + 0.82, top - 0.22, Material::Metal, ALLOY);
                parts.add(cap, top - 0.22, top, Material::Metal, GRAPHITE);
            } else {
                parts.add(post(0.36, 0.32), z + 0.82, z + 1.58, Material::Metal, STEEL);
            }
            parts.add(a.rect(sign * 2.12, 0., 0.16, 0.44), z + 0.99, z + 1.55, Material::Metal, ALLOY);
            parts.add(a.rect(sign * 2.22, 0., 0.04, 0.33), z + 1.08, z + 1.47, Material::Metal, 0x18232b);
        }
        // A narrow canopy can end before both equipment pedestals. In
        // that case carry its bearing on the frame of the cabin itself.
        if let Some(r) = roof.filter(|_| !carried) {
            let bearing = a.rect(0., 0., 1.8, 0.44);
            if r.covers(&bearing) {
                for x in [-0.65, 0.65] {
                    parts.add(a.rect(x, 0., 0.3, 0.32), z + 2.43, r.bottom - 0.24, Material::Metal, ALLOY);
                }
                parts.add(bearing, r.bottom - 0.24, r.bottom, Material::Metal, GRAPHITE);
            }
        }
    }
}

#[derive(Clone, Copy)]
struct Canopy<'a> {
    index: u32,
    building: &'a Building,
    bottom: f64,
    depth: f64,
}

impl<'a> Canopy<'a> {
    fn at(site: &Site<'a>, p: P) -> Option<Self> {
        let roofs = site.solids.containing(p);
        let &[index] = roofs.as_slice() else { return None };
        let b = &site.buildings[index as usize];
        if !canopy(site.inputs, b) { return None; }
        // As in the building mesh, use the lowest corner of the surface,
        // not the elevation of this particular lane or a cut under it.
        let foot = b.polygon.rings[0].iter().map(|&q| site.ground.at(q)).reduce(f64::min)?;
        Some(Self { index, building: b, bottom: foot + b.min_height, depth: b.height - b.roof_height - b.min_height })
    }

    fn covers(self, beam: &Polygon) -> bool {
        Shape::from(beam.clone()).minus(&Shape::from(self.building.polygon.clone())).is_empty()
    }

    fn lip(self) -> f64 {
        (self.depth * 0.14).min(0.14)
    }

    /// Folded metal edges, not another roof. Follow the actual perimeter,
    /// including the returns of an irregular fascia.
    fn trim(self, site: &Site, parts: &mut Parts, metre: f64) {
        let roof = Shape::from(self.building.polygon.clone());
        let lip = self.lip();
        let top = self.bottom + self.depth;
        let record = roof::record(site.inputs, site.roads, self.building);
        let mapped = feature(site.inputs, self.building.id);
        let solar = record.is_some_and(|r| r.is("roof:solar", "yes"))
            && !mapped.is_some_and(|r| r.is("roof:solar", "no"));
        let timber = record.is_some_and(|r| r.is("building:material", "wood"))
            && !mapped.is_some_and(|f| f.tag("building:material").is_some_and(|s| s != "wood") || f.tag("building:colour").is_some());
        let mut edges = roof.buffer(0.08 * metre);
        // A side of a canopy can end flush against the office wall.
        let bounds = edges.bounds();
        for i in site.solids.around(bounds) {
            let b = &site.buildings[i as usize];
            if i != self.index && geom::overlaps(bounds, b.polygon.bounds()) {
                // Leave a small joint even after both clip operations round.
                edges = edges.minus(&Shape::from(b.polygon.clone()).buffer(0.005 * metre));
            }
        }
        if solar { roof::array(parts, self.building, &edges, top, metre); }
        for rim in edges.minus(&roof).0 {
            if timber && self.depth > 0.6 {
                let low = (top - lip - 1.1).max(self.bottom + lip);
                parts.add(rim.clone(), low, top - lip, Material::Wall, 0xc08b52);
            }
            parts.add(rim.clone(), self.bottom, self.bottom + lip, Material::Metal, GRAPHITE);
            parts.add(rim, top - lip, top, Material::Metal, ALLOY);
        }
    }

    /// The first eave a driver reaches. Bolt a hooded, unlit housing
    /// directly to its face, entirely above the clear height. Neither a
    /// payment method nor a gate state can be read from the lane count.
    fn housing(self, site: &Site, lane: Axis, pitch: f64, parts: &mut Parts, seen: &mut Points, arrows: &[(P, u32)]) {
        if self.depth < 0.55 || !self.building.polygon.contains(lane.centre) { return; }
        let ring = &self.building.polygon.rings[0];
        let metre = lane.unit.length();
        let edge = (0..ring.len()).filter_map(|i| {
            let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
            let y = |p: P| lane.unit.perp_dot(p - lane.centre);
            let (u, v) = (y(a), y(b));
            if (u > 0.) == (v > 0.) { return None; }
            let centre = a.lerp(b, u / (u - v));
            let back = (lane.centre - centre).dot(lane.unit) / metre.powi(2);
            let normal = (b - a).perp().try_normalize()?;
            (back > 0.).then_some((back, Axis { centre, unit: normal * metre }))
        }).min_by(|a, b| a.0.total_cmp(&b.0));
        let Some((back, a)) = edge else { return };
        if back > 22. || a.unit.dot(lane.unit) < 0.9 * metre.powi(2) || seen.any(a.centre, 2.4 * metre) { return; }
        if site.solids.containing(a.centre).iter().any(|&i| i != self.index) { return; }
        // Fit the back of the case to the eave. A return in the middle of
        // the span can obstruct the visor even when both corners are clear.
        let roof = Shape::from(self.building.polygon.clone());
        let Some(width) = [(pitch * 0.78).min(4.1), 1.54].into_iter().find(|&w| {
            self.covers(&a.rect(0.08, 0., 0.04, w))
                && roof.and(&Shape::from(a.rect(-0.27, 0., 0.42, w))).is_empty()
                && !seen.any(a.centre, (2.1 + w / 2.) * metre)
                && site.solids.nearest_of(a.centre, (w / 2.).hypot(0.5) * metre, |i| i != self.index).is_none()
                && [-0.5, 0., 0.5].iter().all(|y| self.bottom >= site.ground.floor(a.point(0., y * w)) + map_core::Bore::STREET.low)
        }) else { return };
        // The bracket sits between the two folded lips. Its upright
        // supports hold the box clear of the upper lip even on a thin
        // canopy. Nothing hangs below the underside or enters the roof.
        let mut bracket = Shape::from(a.rect(-0.07, 0., 0.26, width)).minus(&roof).0;
        if bracket.len() != 1 { return; }
        seen.push(a.centre, 0);
        let trim = lane.trim(arrows);
        let bottom = self.bottom + self.lip() + 0.02;
        let face = (width * 0.36).clamp(0.82, 1.28);
        let room = self.bottom + self.depth - bottom - 0.08;
        let raised = trim != GRAPHITE && self.building.height_evidence == Evidence::Inferred && self.depth >= 1.2;
        let face = if raised { face } else { face.min(room) };
        let top = bottom + face + if raised { 0.64 } else { 0. };
        parts.add(bracket.remove(0), bottom, bottom + 0.26, Material::Metal, STEEL);
        for side in [-1., 1.] {
            let post = a.rect(-0.15, side * width * 0.32, 0.1, 0.12);
            parts.add(post, bottom + 0.26, top, Material::Metal, ALLOY);
        }
        // Extruded bezel, recessed face and overhanging visor. Repeated
        // coloured approach arrows warrant a taller identification panel
        // with its own blank display. No live symbols, fees or brands.
        parts.add(a.rect(-0.26, 0., 0.12, width), bottom, top, Material::Metal, GRAPHITE);
        parts.add(a.rect(-0.29, 0., 0.38, width), top, top + 0.08, Material::Metal, ALLOY);
        parts.add(a.rect(-0.37, 0., 0.1, width), bottom, bottom + 0.08, Material::Metal, STEEL);
        let screen = |w, y| a.rect(-0.35, y, 0.06, w);
        let inner = width - 0.16;
        let dark = 0x17242a;
        if trim == GRAPHITE {
            parts.add(screen(inner, 0.), bottom + 0.1, top - 0.08, Material::Wall, dark);
        } else {
            let size = (face - 0.18).min(inner * 0.36);
            parts.add(screen(inner, 0.), bottom + 0.1, bottom + face - 0.08, Material::Metal, trim);
            let indicator = a.rect(-0.41, (inner - size) / 2., 0.06, size);
            parts.add(indicator, bottom + 0.1, bottom + face - 0.08, Material::Wall, dark);
            if raised { parts.add(screen(inner, 0.), bottom + face, top - 0.08, Material::Wall, dark); }
        }
    }
}

pub fn build(site: &mut Site, paint: &[Paint]) -> (Vec<Platform>, Vec<Barrier>) {
    let arrows = std::cell::OnceCell::new();
    let mut edges = vec![];
    let mut out = vec![];
    let mut seen = Points::default();
    let mut housings = Points::default();
    let mut trimmed = BTreeSet::new();
    for f in &site.inputs.features {
        let Some(p) = booth(site.roads, f) else { continue };
        let metre = site.inputs.frame.metre(p);
        // Platforms are clipped to tiles, unlike the roof itself. A wide
        // bank can reach into this unit from a node well outside it.
        if p.abs().max_element() > site.half + ROOF_SPAN * metre || seen.any(p, metre) { continue; }
        let Some((_, i, _)) = site.lines.nearest_of(p, 0.6 * metre, |i| is_street(site.road(i))) else { continue };
        let road = &site.roads.roads[i as usize];
        let station = project(&road.line, p).0;
        let Some((centre, mut direction)) = at(&road.line, station) else { continue };
        // At an OSM vertex the incoming tangent can differ from the exit.
        // Use both sides of the stop when lining up a straight cabin.
        if let (Some((a, _)), Some((b, _))) = (at(&road.line, station - 3. * metre), at(&road.line, station + 3. * metre)) {
            direction = (b - a).try_normalize().unwrap_or(direction);
        }
        let fan = site.roads.toll_fans.iter().find(|fan| fan.booth == f.id);
        let (axis, channels, width) = match fan {
            Some(fan) => (Axis { centre: fan.centre, unit: fan.along * metre }, fan.channels, fan.pitch * f64::from(fan.channels)),
            None => (Axis { centre, unit: direction * metre }, road.lanes, road.toll_width(station, site.roads.toll_tapers.get(&(i as usize)))),
        };
        let half = width / (2. * metre);
        let roof = Canopy::at(site, centre);
        let pitch = 2. * half / f64::from(channels);
        let edge = fan.map_or(map_core::TollEdges::InteriorOnly, |fan| fan.edges);
        let ends = edge != map_core::TollEdges::InteriorOnly;
        let compact = roof.is_none() && channels == 1 && road.class == "service"
            && feature(site.inputs, road.id).is_some_and(|w| w.is("service", "parking_aisle"));
        let mut islands = vec![];
        if !ends { islands.extend(Island::verge(site, axis, half, pitch, None, compact)); }
        let regular = half <= HALF_ROAD && (2.8..=6.01).contains(&pitch) && bank(site.inputs, road);
        let paved = !ends && regular && islands.is_empty() && roof.is_some();
        let path = if regular && channels >= 2 && pitch >= 3.68 || paved { Passage::new(site, i, station, axis, width) } else { None };
        if let Some(path) = &path {
            // A shared forecourt has no grass verge between banks. Only
            // place a cabin there under the roof and outside every path.
            if let Some(roof) = roof.filter(|_| paved) {
                islands.extend(Island::verge(site, axis, half, pitch, Some((path, roof)), false));
            }
            let covered = f.is("covered", "yes") || path.covered;
            let mut tips = tips::measure(axis, pitch, channels, paint);
            if let Some(fan) = fan {
                // The other carriageway may supply most of the evidence
                // for a short row. Never follow paint into the merge.
                for nose in &fan.noses {
                    let side = usize::from(nose.start > 0.);
                    tips[nose.divider as usize][side] = nose.start.abs().min(fan.approach[side]);
                }
            }
            // At a measured edge, put the island directly on its
            // boundary. The opposite bank shares the central island.
            let skip = u32::from(!ends);
            let last = channels - u32::from(edge != map_core::TollEdges::Both);
            for lane in skip..=last {
                let fraction = 0.5 - f64::from(lane) / f64::from(channels);
                let divider = axis.offset(2. * half * fraction);
                if !covered && !roof.is_some_and(|r| r.building.polygon.contains(divider.centre)) { continue; }
                if let Some(mut island) = Island::between(site, divider, path, pitch) {
                    island.extend(site, path, roof, tips[lane as usize]);
                    islands.push(island);
                }
            }
        }
        islands.retain(|island| island.clear(site, roof));
        if islands.is_empty() { continue; }
        seen.push(p, 0);
        for island in islands {
            site.keep.area(&island.outline.rings, u32::MAX - out.len() as u32);
            let support = roof.filter(|r| r.bottom > island.top + 3.);
            let mut parts = Parts { out: &mut out, id: f.id };
            if compact { island.terminal(&mut parts, centre); } else { island.build(&mut parts, support); }
        }
        let Some(roof) = roof else { continue };
        if road.oneway && (channels >= 3 || edge == map_core::TollEdges::Median) && path.is_some() {
            edges.push(median::Edge { roof: roof.index, axis: axis.offset(half), road: i,
                reach: fan.filter(|_| ends).map(|f| f.approach), divided: edge == map_core::TollEdges::Median });
        }
        let mut parts = Parts { out: &mut out, id: roof.building.id };
        if trimmed.insert(roof.index) { roof.trim(site, &mut parts, metre); }
        if regular && (channels == 1 || path.is_some()) {
            let Some(back) = backward(site.inputs, road) else { continue };
            let arrows = arrows.get_or_init(|| paint.iter().filter_map(|p| {
                if p.deck.is_some() || p.kind != Marking::Arrow || p.evidence != Evidence::Detected || p.confidence < 0.75 { return None; }
                let rgb = match p.material {
                    Material::PaintYellow => 0xffc127,
                    Material::PaintWhite if p.rgb != 0 => p.rgb,
                    _ => return None,
                };
                Some((p.polygon.centroid(), rgb))
            }).collect::<Vec<_>>());
            for lane in 0..channels {
                let mut approach = axis.offset(half - (f64::from(lane) + 0.5) * pitch);
                if lane < back { approach.unit = -approach.unit; }
                roof.housing(site, approach, pitch, &mut parts, &mut housings, arrows);
            }
        }
    }
    (out, median::build(site, &edges))
}

#[cfg(test)]
mod tests;
