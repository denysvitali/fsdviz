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
        if !beam(&inputs.features[k]) { return false; }
        length += geom::length(&road.line);
    }
    length >= 55. * inputs.frame.metre(deck.line[0])
}

/// A location, not a licence to build there. Small closed outlines are
/// sometimes imported as lines. Never turn an abutment into a pier.
fn mapped(f: &Feature) -> Option<(Id, P)> {
    if !f.is("bridge:support", "pier") { return None; }
    let centre = |a: &Polygon| {
        let [lo, hi] = a.bounds();
        let c = a.centroid();
        (lo.distance(hi) <= 12. && a.contains(c)).then_some(c)
    };
    let p = match &f.geometry {
        Geometry::Point(p) => *p,
        Geometry::Area(a) => centre(a)?,
        Geometry::Line(n) if (4..=32).contains(&n.len()) && n.first() == n.last() =>
            centre(&Polygon::new(vec![n.iter().map(|n| n.1).collect()]))?,
        _ => return None,
    };
    Some((f.id, p))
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
    room: &'a Room,
    inputs: &'a Inputs,
    roads: &'a Roads,
    ground: &'a Ground,
}

impl Span<'_> {
    /// The cap must fit as well as the shaft. Nothing can straddle the
    /// unit boundary, including two different placements on either side.
    fn fit(&self, p: P, placed: &Points, id: Option<Id>) -> Option<[Platform; 2]> {
        let frame = &self.inputs.frame;
        let m = frame.metre(p);
        if p.abs().max_element() + MIN_SPACING * 0.5 * m >= frame.side / 2.
            || placed.within(p, MIN_SPACING * m).any(|(q, i)| i == self.index || q.distance(p) < 8. * m) { return None; }
        let (s, off) = geom::project(&self.deck.line, p);
        if s.min(geom::length(&self.deck.line) - s) < 15. * m { return None; }
        let (centre, along) = geom::at(&self.deck.line, s)?;
        let road = self.deck.roads.iter().map(|&i| &self.roads.roads[i])
            .find(|r| mainline(r) && geom::project(&r.line, centre).1 < 0.1 * m)?;
        if off > road.width * 0.25 { return None; }
        let height = self.deck.height(p) - SLAB - self.ground.at(p);
        if !(3.5..=55.).contains(&height) { return None; }

        // A chamfered blade across the carriageway. Increase its section
        // under wider or higher decks, leaving a short bearing cap.
        let depth = (0.87 + 0.012 * height) * m;
        let across = (road.width * 0.17).clamp(1.25 * m, 2.65 * m).max(depth + 0.2 * m);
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

        let id = id.unwrap_or_else(|| {
            let (lat, lon) = frame.unproject(p);
            Id::derived("motorway pier", lat, lon)
        });
        let part = |x: f64, y: f64, bottom, top| {
            let bevel = x / 2.;
            let ring = [(-x, -y + bevel), (-x + bevel, -y), (x - bevel, -y), (x, -y + bevel),
                (x, y - bevel), (x - bevel, y), (-x + bevel, y), (-x, y - bevel)];
            let polygon = Polygon::new(vec![ring.map(|(x, y)| p + along * x + along.perp() * y).to_vec()]);
            Platform { id, material: Material::Concrete, rgb: 0, polygon, bottom, top, piles: None }
        };
        Some([part(depth - 0.14 * m, across - 0.3 * m, low - 0.2, top - 0.58), part(depth, across, top - 0.6, top)])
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
        for &(id, p) in &known {
            if let Some(parts) = span.fit(p, &placed, Some(id)) {
                placed.push(p, span.index);
                env.platforms.extend(parts);
            }
        }
        for candidates in stations(frame, &unit, deck) {
            // A mapped support keeps its place even when unsafe to draw.
            for q in candidates {
                if known.iter().any(|&(_, at)| q.distance(at) < BAY * frame.metre(q)) { continue; }
                if let Some(parts) = span.fit(q, &placed, None) {
                    placed.push(q, span.index);
                    env.platforms.extend(parts);
                    break;
                }
            }
        }
    }
}
