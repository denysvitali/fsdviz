//! Free-standing avalanche roofs. Use the finished carriageway, including
//! shoulders and walks. A bridge carries its own supports above the road below.
use super::{downhill, feature, side, Opening, Shelter, ShelterSection};
use crate::grade::EDGE;
use crate::index::{cross, Index};
use crate::tags;
use map_core::geom::{self, Rows};
use map_core::{Bore, Deck, Feature, Ground, Inputs, Road, Roads, Structure, P};

/// Half a support with room for rounding, within a 0.5 m bridge apron.
const HALF: f64 = 0.21;
/// Largest extra width for a shoulder when casting through the pavement.
const SHOULDER: f64 = 3.5;

fn candidate<'a>(inputs: &'a Inputs, road: &Road) -> Option<(&'a Feature, Opening)> {
    if !matches!(road.structure, Structure::Ground | Structure::Bridge) || road.roundabout || road.unpaved { return None; }
    let f = feature(inputs, road)?;
    // A side tag alone also occurs on a surface road. An explicit
    // denial or an unrelated kind of passage takes precedence.
    if !matches!(f.tag("tunnel"), None | Some("avalanche_protector" | "yes" | "true" | "1"))
        || f.is("covered", "no") || matches!(f.tag("avalanche_protector"), Some("no" | "closed"))
        || f.tag("avalanche_protector:both").is_some() { return None; }
    Some((f, side(inputs, f)?))
}

pub(super) fn build(inputs: &Inputs, roads: &Roads, ground: &Ground) -> Vec<Shelter> {
    let mut out = vec![];
    let mut scene = None;
    for (i, road) in roads.roads.iter().enumerate() {
        let Some((f, opening)) = candidate(inputs, road) else { continue };
        // Long ways come in whole. Out beyond the apron the sampled
        // terrain is clamped to its rim and can suggest the wrong side.
        // Keep room for the widest shoulder and a full bay past the tile.
        let limit = inputs.frame.side / 2. + road.width / 2. + road.left.sidewalk.max(road.right.sidewalk) + 16.;
        if !geom::overlaps(geom::bounds(&road.line), [P::splat(-limit), P::splat(limit)]) { continue; }
        let scene = scene.get_or_insert_with(|| Scene::new(roads, ground));
        let deck = scene.decks[i];
        if road.structure == Structure::Bridge && deck.is_none() { continue; }
        let apron = deck.map(|d| (Rows::new(&d.asphalt), Rows::new(&d.outline)));
        let (asphalt, outline) = match &apron {
            Some((paved, rim)) => (paved, Some(rim)),
            None => (&scene.asphalt, None),
        };
        let site = Site { scene, i, road, asphalt, outline, opening, headroom: headroom(f) };
        site.runs(&mut out, inputs, limit);
    }
    out
}

fn headroom(f: &Feature) -> f64 {
    let usual = Bore::STREET.inside;
    // One slab has to serve the highest permitted lane in either direction.
    let signed = ["maxheight", "maxheight:forward", "maxheight:backward", "maxheight:physical",
        "maxheight:lanes", "maxheight:lanes:forward", "maxheight:lanes:backward"]
        .into_iter().filter_map(|key| f.tag(key)).flat_map(|v| v.split('|'))
        .filter_map(|v| tags::metres(v, 1.6, 9.)).reduce(f64::max);
    signed.map_or(usual, |h| (h + 0.2).max(usual.min(h + 0.8)))
}

/// Only built for units with a candidate.
struct Scene<'a> {
    roads: &'a Roads,
    ground: &'a Ground,
    decks: Vec<Option<&'a Deck>>,
    index: Index<'a>,
    widest: f64,
    asphalt: Rows,
    walks: Rows,
}

impl<'a> Scene<'a> {
    fn new(roads: &'a Roads, ground: &'a Ground) -> Self {
        let mut decks = vec![None; roads.roads.len()];
        for d in &roads.decks {
            for &i in &d.roads { decks[i] = Some(d); }
        }
        let widest = roads.roads.iter().map(|r| r.width / 2. + r.left.sidewalk.max(r.right.sidewalk))
            .fold(0., f64::max) + SHOULDER + 0.25 + 2. * HALF;
        Self {
            roads, ground, decks, index: Index::roads(&roads.roads), widest,
            asphalt: Rows::new(&roads.asphalt), walks: Rows::new(&roads.sidewalk),
        }
    }

    fn height(&self, i: usize, p: P) -> f64 {
        self.decks[i].map_or_else(|| self.ground.floor(p), |d| d.height(p))
    }
}

struct Site<'a> {
    scene: &'a Scene<'a>,
    i: usize,
    road: &'a Road,
    asphalt: &'a Rows,
    outline: Option<&'a Rows>,
    opening: Opening,
    headroom: f64,
}

impl Site<'_> {
    /// Sample at the actual bends and subdivide long tangents. The phase
    /// follows the source line, independent of the clipping window.
    fn runs(&self, out: &mut Vec<Shelter>, inputs: &Inputs, limit: f64) {
        let road = self.road;
        let m = inputs.frame.metre(road.line[0]);
        let length = geom::length(&road.line);
        let minimum = 6. * m;
        if length < minimum { return; }
        // Cast the end rays just inside the cap, clear of polygon rounding.
        let inset = 0.03 * m;
        let mut points = vec![];
        for w in geom::slice(&road.line, inset, length - inset).windows(2) {
            if points.is_empty() { points.push(w[0]); }
            let n = (w[0].distance(w[1]) / (3. * m)).ceil() as usize;
            points.extend((1..=n).map(|i| w[0].lerp(w[1], i as f64 / n as f64)));
        }
        let mut run = Shelter { road: self.i, open_left: false, sections: vec![] };
        let flush = |run: &mut Shelter, out: &mut Vec<Shelter>| {
            let s = &run.sections;
            if s.len() >= 2 && s[s.len() - 1].station - s[0].station >= minimum {
                out.push(Shelter { sections: std::mem::take(&mut run.sections), ..*run });
            } else { run.sections.clear(); }
        };
        let mut station = inset;
        for (i, q) in geom::offset(&points, 1.).into_iter().enumerate() {
            let p = points[i];
            if i > 0 { station += p.distance(points[i - 1]); }
            if p.abs().max_element() > limit {
                flush(&mut run, out);
                continue;
            }
            let normal = (q - p).normalize_or_zero();
            let Some((left, s)) = self.section(inputs, station, p, normal) else {
                flush(&mut run, out);
                continue;
            };
            if let Some(&a) = run.sections.last() {
                if run.open_left == left && self.clear(&a, &s) {
                    self.follow(&mut run.sections, a, s);
                } else { flush(&mut run, out); }
            }
            run.open_left = left;
            run.sections.push(s);
        }
        flush(&mut run, out);
    }

    /// Cast through the actual pavement. The first exit can be farther
    /// out than the nominal lane edge, particularly on a hard shoulder.
    fn support(&self, road: &Road, p: P, dir: P, walk: f64) -> Option<P> {
        let half = road.width / 2.;
        let reach = half + walk + 5.;
        let ray = [p, p + dir * reach];
        let edge = |rows: &Rows| rows.edges(geom::bounds(&ray))
            .filter_map(|e| cross(ray, e).map(|a| a.0 * reach)).reduce(f64::min);
        let width = edge(self.asphalt)?;
        if width < half - 0.25 || width > half + SHOULDER { return None; }
        let offset = if let Some(outline) = self.outline {
            let rim = edge(outline)?;
            if rim - width < 0.46 { return None; }
            (width + walk + 0.25).min(rim - 0.23)
        } else { width + walk + 0.25 };
        Some(p + dir * offset)
    }

    fn section(&self, inputs: &Inputs, station: f64, p: P, normal: P) -> Option<(bool, ShelterSection)> {
        let scene = self.scene;
        let h = |p| scene.height(self.i, p);
        let sign = match self.opening {
            Opening::Mapped(s) => s,
            Opening::Downhill => downhill(scene.ground, p, normal * inputs.frame.metre(p))?,
        };
        if !self.asphalt.contains(p) { return None; }
        let left = self.support(self.road, p, normal, self.road.left.sidewalk)?;
        let right = self.support(self.road, p, -normal, self.road.right.sidewalk)?;
        let (open, wall) = if sign > 0. { (left, right) } else { (right, left) };
        inputs.terrain.at(open)?;
        inputs.terrain.at(wall)?;
        let (z, open_z, wall_z) = (h(p), h(open), h(wall));
        // The solid side may stand on a high cut bank. The open side
        // needs daylight and neither side may drop to a road below.
        if (open_z - z).abs() > 1.5 || wall_z < z - 1.5 || wall_z > z + self.headroom - 0.5 { return None; }
        let half = self.road.width / 2.;
        let floor = [-half, -half / 2., 0., half / 2., half].map(|d| h(p + normal * d));
        let ceiling = floor.into_iter().fold(z, f64::max) + self.headroom;
        if [2., 4.].iter().all(|d| scene.ground.floor(open + normal * (sign * d)) > ceiling - 1.5) { return None; }
        if self.conflict(inputs, p, normal, open, wall, z) { return None; }
        if scene.roads.sites.iter().any(|s| s.road == self.i && (s.station - station).abs() < 5.) { return None; }
        Some((sign > 0., ShelterSection { station, open, wall, open_z, wall_z, ceiling }))
    }

    /// Leave intersections open. A lower road can pass beneath a bridge.
    /// A parallel carriageway can pass beside the supports if it fits.
    fn conflict(&self, inputs: &Inputs, p: P, normal: P, open: P, wall: P, z: f64) -> bool {
        let radius = open.distance(p).max(wall.distance(p));
        for near in self.scene.index.near(p, radius + self.scene.widest) {
            if near.line == self.i { continue; }
            let other = &self.scene.roads.roads[near.line];
            let delta = near.at - p;
            let facing = if delta.dot(open - p) > 0. { open } else { wall };
            let left = near.along.perp_dot(-delta) > 0.;
            let walk = if left { other.left } else { other.right }.sidewalk;
            let extra = match other.structure {
                Structure::Ground => walk,
                Structure::Bridge => walk + EDGE,
                Structure::Tunnel => walk.max(Bore::WALK) + EDGE,
            };
            let reach = facing.distance(p) + HALF + other.width / 2. + extra + 0.2;
            if near.distance > reach {
                // On a narrow median both rows can clear the asphalt
                // separately and still land on top of each other.
                if self.outline.is_none() && other.structure == Structure::Ground
                    && near.distance <= reach + SHOULDER + 0.3 && candidate(inputs, other).is_some() {
                    let dir = if left { near.along.perp() } else { -near.along.perp() };
                    if self.support(other, near.at, dir, walk).is_some_and(|q| facing.distance(q) <= 2. * HALF) { return true; }
                }
                continue;
            }
            // An aligned continuation ends at the common node. A road
            // doubling back from that node still needs its own space.
            let ends = [(other.from, other.line[0]), (other.to, other.line[other.line.len() - 1])];
            if near.along.dot(normal).abs() < 0.35 && ends.iter().any(|&(node, at)|
                (node == self.road.from || node == self.road.to) && near.at.distance(at) < 1e-5) { continue; }
            if let Some(d) = self.scene.decks[near.line].filter(|d| d.structure == Structure::Tunnel) {
                // Account for the lower roof, not just its lane height.
                if d.ceiling(near.at, self.scene.ground.at(near.at)) + Bore::COVER <= z { continue; }
            } else if self.outline.is_some() && self.scene.height(near.line, near.at) < z - 4. { continue; }
            return true;
        }
        false
    }

    /// Check the entire length of both supports. A side street or bend
    /// can consume the strip between two individually safe sections.
    fn clear(&self, a: &ShelterSection, b: &ShelterSection) -> bool {
        let along = (b.open - a.open).normalize_or_zero();
        if along.dot((b.wall - a.wall).normalize_or_zero()) < 0.85 { return false; }
        let [u, v] = [a, b].map(|s| (s.open - s.wall).normalize_or_zero() * HALF);
        for (p, q) in [(a.open, b.open), (a.wall, b.wall)] {
            let corners = [p + u, q + v, q - v, p - u];
            let bounds = geom::bounds(&corners);
            let cuts = |rows: &Rows| rows.edges(bounds).any(|edge| geom::ring_contains(&corners, edge[0])
                || (0..4).any(|k| cross([corners[k], corners[(k + 1) % 4]], edge).is_some()));
            let hits = |rows: &Rows| rows.contains(corners[0]) || cuts(rows);
            if hits(self.asphalt) { return false; }
            if let Some(outline) = self.outline {
                if !outline.contains(corners[0]) || cuts(outline) { return false; }
            } else {
                if hits(&self.scene.walks) { return false; }
                // A continuous wall cannot straddle a step down into
                // another sheet, even if both ends happen to be level.
                let ground = self.scene.ground;
                for cut in ground.cuts.iter().filter(|c| geom::overlaps(c.bounds, bounds)) {
                    if cut.rows.edges(bounds).any(|e| (0..4).any(|k| {
                        let Some((_, t)) = cross([corners[k], corners[(k + 1) % 4]], e) else { return false };
                        let p = e[0].lerp(e[1], t);
                        (cut.at(ground, p) - ground.at(p)).abs() > 0.1
                    })) { return false; }
                }
            }
        }
        true
    }

    /// Between crossings of the three families of terrain grid lines
    /// each base is straight. Carry the roof across them without kinks.
    fn follow(&self, sections: &mut Vec<ShelterSection>, a: ShelterSection, b: ShelterSection) {
        if self.outline.is_some() { return; }
        let ground = self.scene.ground;
        let mut cuts = vec![];
        for edge in [[a.open, b.open], [a.wall, b.wall]] {
            let [p, q] = edge.map(|p| (p - ground.origin) / ground.step);
            for axis in [P::X, P::Y, P::ONE] {
                let (s, t) = (p.dot(axis), q.dot(axis));
                for k in s.min(t).ceil() as i64..=s.max(t).floor() as i64 {
                    let f = (k as f64 - s) / (t - s);
                    if f > 1e-6 && f < 1. - 1e-6 { cuts.push(f); }
                }
            }
        }
        cuts.sort_by(f64::total_cmp);
        cuts.dedup_by(|x, y| (*x - *y).abs() < 1e-6);
        for f in cuts {
            let (open, wall) = (a.open.lerp(b.open, f), a.wall.lerp(b.wall, f));
            sections.push(ShelterSection {
                station: a.station + f * (b.station - a.station),
                open, wall, open_z: ground.floor(open), wall_z: ground.floor(wall),
                ceiling: a.ceiling + f * (b.ceiling - a.ceiling),
            });
        }
    }
}
