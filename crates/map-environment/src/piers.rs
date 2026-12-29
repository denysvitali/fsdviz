//! Concrete piers for long motorway spans. Keep a clear column of space
//! all the way up to one deck, even for the wider head of a pier.
mod room;
#[cfg(test)]
mod tests;

use crate::index::Points;
use map_core::{geom, Deck, Environment, Feature, Frame, Geometry, Ground, Id, Inputs, Material, Platform, Polygon, Road, Roads, Shape, Structure, P};
use room::Room;

// Metres. The builder puts the underside this far below Deck::height.
const SLAB: f64 = 0.9;
const BAY: f64 = 38.;
const MIN_SPACING: f64 = 24.;

fn beam(f: &Feature) -> bool {
    matches!(f.tag("bridge:structure"), None | Some("beam" | "girder" | "box_girder"))
        && matches!(f.tag("bridge"), None | Some("yes" | "viaduct" | "true" | "1"))
        && f.tag("bridge:movable").is_none_or(|s| s == "no")
}

fn mainline(road: &Road) -> bool {
    matches!(road.class.as_str(), "motorway" | "trunk") && road.structure == Structure::Bridge && !road.unpaved && road.lanes >= 2
}

fn eligible(inputs: &Inputs, roads: &Roads, deck: &Deck) -> bool {
    if deck.structure != Structure::Bridge || deck.outline.is_empty() || deck.line.len() < 2
        || deck.line.len() != deck.heights.len() || !deck.heights.iter().all(|h| h.is_finite()) { return false; }
    // At a fork the chain can include a maintenance road at one end.
    let mut length = 0.;
    for &i in &deck.roads {
        let Some(road) = roads.roads.get(i) else { return false };
        if !mainline(road) { continue; }
        let Ok(k) = inputs.features.binary_search_by_key(&road.id, |f| f.id) else { return false };
        let feature = &inputs.features[k];
        if !beam(feature) { return false; }
        // The far end of a long way can be outside the terrain apron.
        // Local fitting may lift the surface for clearance. A difference
        // of more than two road clearances from the common profile is ambiguous.
        if let Geometry::Line(nodes) = &feature.geometry {
            for &(node, p) in nodes {
                if p.abs().max_element() > inputs.frame.side / 2. + MIN_SPACING { continue; }
                let Some(&h) = inputs.deck_heights.get(&(Structure::Bridge, node)) else { continue };
                if geom::project(&road.line, p).1 < 0.1 && (deck.height(p) - h).abs() > 12. { return false; }
            }
        }
        length += geom::length(&road.line);
    }
    length >= 55. * inputs.frame.metre(deck.line[0])
}

/// Even a mapped location must pass the fit checks. Small closed
/// outlines are sometimes imported as lines.
fn mapped(f: &Feature) -> Option<(&Feature, P)> {
    if !f.is("bridge:support", "pier") { return None; }
    let centre = |a: &Polygon| {
        // The same narrow pier can have a much larger bounding box
        // on a diagonal. Limit its radius independently of bearing.
        let [ring] = a.rings.as_slice() else { return None };
        if ring.len() < 3 { return None; }
        let c = a.centroid();
        (a.contains(c) && ring.iter().all(|q| q.distance(c) <= 6.)).then_some(c)
    };
    let p = match &f.geometry {
        Geometry::Point(p) => *p,
        Geometry::Area(a) => centre(a)?,
        Geometry::Line(n) if (4..=32).contains(&n.len()) && n.first() == n.last() =>
            centre(&Polygon::new(vec![n.iter().map(|n| n.1).collect()]))?,
        _ => return None,
    };
    Some((f, p))
}

/// Split at the actual unit edges before counting spans. The first and
/// last bay stop halfway at a seam. Neither the phase nor the number in
/// this unit depends on how much of a long chain was kept beyond it.
fn stations(frame: &Frame, unit: &Shape, deck: &Deck) -> Vec<Vec<P>> {
    let mut out = vec![];
    for mut line in unit.clip(&deck.line, true) {
        if line.len() < 2 { continue; }
        let (a, b) = (line[0], line[line.len() - 1]);
        if (a.x, a.y) > (b.x, b.y) { line.reverse(); }
        let m = frame.metre(a.midpoint(b));
        let half = |p: P| if frame.side / 2. - p.abs().max_element() < 0.01 { 0. } else { 0.5 };
        let length = geom::length(&line);
        let start = half(line[0]);
        let ends = start + half(line[line.len() - 1]);
        let count = (length / (BAY * m) - ends).round().max(1.);
        let pitch = length / (count + ends);
        for i in 0..count as usize {
            let s = (i as f64 + 0.5 + start) * pitch;
            // Prefer an even row. Try nearby stations along the curve
            // when that would put a pier in a crossing.
            out.push([0., 5., -5., 10., -10.].into_iter()
                .filter_map(|shift| geom::at(&line, s + shift * m).map(|a| a.0)).collect());
        }
    }
    out
}

struct Span<'a> {
    deck: &'a Deck,
    index: u32,
    room: &'a Room<'a>,
    inputs: &'a Inputs,
    roads: &'a Roads,
    ground: &'a Ground,
}

#[derive(Clone, Copy)]
enum Support<'a> {
    Mapped(&'a Feature),
    Blade,
    Column,
}

impl Support<'_> {
    /// Measure a mapped blade across the deck, never along the map axes.
    fn half_width(self, p: P, across: P) -> Option<f64> {
        let Self::Mapped(f) = self else { return None };
        let side = |q: P| (q - p).dot(across).abs();
        match &f.geometry {
            Geometry::Area(a) => a.rings.first()?.iter().copied().map(side).reduce(f64::max),
            Geometry::Line(n) => n.iter().map(|&(_, q)| side(q)).reduce(f64::max),
            Geometry::Point(_) => None,
        }
    }
}

impl Span<'_> {
    /// The cap must fit as well as the shaft. Nothing can straddle the
    /// unit boundary, including two different placements on either side.
    fn fit(&self, p: P, placed: &Points, support: Support<'_>) -> Option<[Platform; 2]> {
        let frame = &self.inputs.frame;
        let m = frame.metre(p);
        if p.abs().max_element() + MIN_SPACING * 0.5 * m >= frame.side / 2.
            || placed.within(p, MIN_SPACING * m).any(|(q, i)| i == self.index || q.distance(p) < 8. * m) { return None; }
        let (s, off) = geom::project(&self.deck.line, p);
        if s.min(geom::length(&self.deck.line) - s) < 15. * m { return None; }
        let (centre, along) = geom::at(&self.deck.line, s)?;
        let road = self.deck.roads.iter().map(|&i| &self.roads.roads[i])
            .find(|r| mainline(r) && geom::project(&r.line, centre).1 < 0.1 * m)?;
        let column = matches!(support, Support::Column);
        if off > road.width * if column { 0.65 } else { 0.25 } { return None; }
        let height = self.deck.height(p) - SLAB - self.ground.at(p);
        if !(3.5..=55.).contains(&height) || column && height > 8. { return None; }

        // A chamfered blade across the carriageway. Increase its section
        // under wider or higher decks, leaving a short bearing cap.
        let (depth, across) = if column { (0.54 * m, 0.54 * m) } else {
            let depth = (0.87 + 0.012 * height) * m;
            let width = support.half_width(p, along.perp()).unwrap_or(road.width * 0.17);
            let across = width.clamp(1.25 * m, 2.65 * m).max(depth + 0.2 * m);
            (depth, across)
        };
        // With a bevel of half the depth, these are the farthest
        // corners. On a narrow two-lane deck the section is nearly round.
        if !self.room.clear(p, across.hypot(depth / 2.), self.index, m) { return None; }
        let u = along * depth;
        let v = along.perp() * across;
        let [a, b, c, d] = [p - u - v, p + u - v, p + u + v, p - u + v];
        // Ground is piecewise planar. A grid edge or node inside the
        // bounding rectangle can be lower than every corner. The builder
        // also interpolates the slab on this grid inside the bridge.
        let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
        let mut lowest = self.deck.height(p) - SLAB;
        let mut highest = lowest;
        for triangle in [[a, b, c], [a, c, d]] {
            self.ground.cut(triangle, |part| {
                for &q in part {
                    let z = self.ground.at(q);
                    if !z.is_finite() || self.inputs.terrain.at(q).is_none() { high = f64::INFINITY; return; }
                    low = low.min(z);
                    high = high.max(z);
                    let h = self.deck.height(q) - SLAB;
                    let grid = self.ground.corners(q).iter().map(|&(i, w)| self.deck.height(self.ground.node(i)) * w).sum::<f64>() - SLAB;
                    lowest = lowest.min(h).min(grid);
                    highest = highest.max(h).max(grid);
                }
            });
        }
        let top = highest + 0.12;
        if !low.is_finite() || high - low > 1.8 || lowest - high < 3. || top - lowest > 0.38 { return None; }

        let id = if let Support::Mapped(f) = support { f.id } else {
            let (lat, lon) = frame.unproject(p);
            Id::derived("motorway pier", lat, lon)
        };
        let part = |x: f64, y: f64, bottom, top| {
            let bevel = x / 2.;
            let ring = [(-x, -y + bevel), (-x + bevel, -y), (x - bevel, -y), (x, -y + bevel),
                (x, y - bevel), (x - bevel, y), (-x + bevel, y), (-x, y - bevel)];
            let polygon = Polygon::new(vec![ring.map(|(x, y)| p + along * x + along.perp() * y).to_vec()]);
            Platform { id, material: Material::Concrete, rgb: 0, polygon, bottom, top, piles: None }
        };
        let (x, y, bearing) = if column { (0.44 * m, 0.44 * m, 0.44) } else { (depth - 0.14 * m, across - 0.3 * m, 0.6) };
        Some([part(x, y, low - 0.2, top - bearing + 0.02), part(depth, across, top - bearing, top)])
    }

    /// A low beam can run nearly along a street in a cutting. If there's
    /// a continuous clear verge beyond its walk, line up slender columns
    /// there. Restrict this to a single bay and a mapped beam footprint.
    fn row(&self, p: P, placed: &Points, known: &[(&Feature, P)]) -> Option<Vec<(P, [Platform; 2])>> {
        let m = self.inputs.frame.metre(p);
        if geom::length(&self.deck.line) >= 2.5 * BAY * m || self.deck.height(p) - SLAB - self.ground.at(p) > 8.
            || known.iter().any(|&(_, q)| p.distance(q) < (BAY + 12.) * m) { return None; }
        let mut beams = self.inputs.features.iter().filter_map(|f| {
            let Geometry::Area(a) = &f.geometry else { return None };
            (f.is("man_made", "bridge") && f.is("bridge:structure", "beam")
                && f.tag("layer")?.parse::<i32>().ok()? == self.deck.layer && a.contains(p)).then_some(a)
        });
        let beam = beams.next()?;
        if beams.next().is_some() { return None; }
        let (_, along) = geom::at(&self.deck.line, geom::project(&self.deck.line, p).0)?;
        let mut streets = self.roads.roads.iter().filter_map(|r| {
            if r.structure != Structure::Ground || r.oneway || r.unpaved || r.roundabout { return None; }
            let (s, distance) = geom::project(&r.line, p);
            let (q, dir) = geom::at(&r.line, s)?;
            let offset = dir.perp().dot(p - q);
            let walk = if offset > 0. { r.left.sidewalk } else { r.right.sidewalk };
            (walk > 0. && distance <= r.width / 2. + walk + 4. * m && dir.dot(along).abs() > 0.9
                && self.ground.cuts.iter().any(|c| c.contains(q)) && beam.contains(q)).then_some((r, s, offset))
        });
        let (road, s, offset) = streets.next()?;
        if streets.next().is_some() { return None; }
        let row: Vec<_> = [-12., -4., 4., 12.].into_iter().filter_map(|shift| {
            let t = s + shift * m;
            if !(0. ..=geom::length(&road.line)).contains(&t) { return None; }
            let (q, dir) = geom::at(&road.line, t)?;
            if !self.ground.cuts.iter().any(|c| c.contains(q)) { return None; }
            let at = q + dir.perp() * offset;
            let parts = self.fit(at, placed, Support::Column)?;
            parts[1].polygon.rings[0].iter().all(|&v| beam.contains(v)).then_some((at, parts))
        }).collect();
        // Keep a single run. No gaps at obstructions or tight bends.
        (row.len() >= 3 && row.windows(2).all(|w| (7.9..8.1).contains(&(w[0].0.distance(w[1].0) / m)))).then_some(row)
    }
}

pub(super) fn build(inputs: &Inputs, roads: &Roads, ground: &Ground, env: &mut Environment) {
    let spans: Vec<_> = roads.decks.iter().enumerate().filter(|(_, d)| eligible(inputs, roads, d)).collect();
    if spans.is_empty() { return; }
    let frame = &inputs.frame;
    let unit = Shape::from(Polygon::rectangle(frame.bounds(frame.tile)));
    let room = Room::new(inputs, roads, ground, env);
    let known: Vec<_> = inputs.features.iter().filter_map(mapped).collect();
    let mut placed = Points::default();
    for (i, deck) in spans {
        let span = Span { deck, index: i as u32, room: &room, inputs, roads, ground };
        for &(feature, p) in &known {
            if let Some(parts) = span.fit(p, &placed, Support::Mapped(feature)) {
                placed.push(p, span.index);
                env.platforms.extend(parts);
            }
        }
        for candidates in stations(frame, &unit, deck) {
            // A mapped support keeps its place even when unsafe to draw.
            for q in candidates {
                if known.iter().any(|&(_, at)| q.distance(at) < BAY * frame.metre(q)) { continue; }
                if let Some(parts) = span.fit(q, &placed, Support::Blade) {
                    for (at, pair) in span.row(q, &placed, &known).unwrap_or_else(|| vec![(q, parts)]) {
                        placed.push(at, span.index);
                        env.platforms.extend(pair);
                    }
                    break;
                }
            }
        }
    }
}
