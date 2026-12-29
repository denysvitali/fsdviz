//! Free-standing avalanche roofs. Use the finished carriageway, including
//! shoulders and walks. A bridge carries its own supports above the road below.
use super::{downhill, feature, side, Opening, Shelter, ShelterSection};
use crate::grade::EDGE;
use crate::index::{cross, Index};
use crate::tags;
use map_core::geom::{self, Rows};
use map_core::{Bore, Deck, Feature, Ground, Inputs, Road, Roads, Structure, P};

/// Half a support and the space it needs after rounding.
const HALF: f64 = 0.20;
const RESERVED: f64 = HALF + 0.01;
/// The feet can cover a step up to their embedment depth.
const MAX_STEP: f64 = 0.08;
/// Largest extra width for a shoulder when casting through the pavement.
const SHOULDER: f64 = 3.5;

fn candidate<'a>(inputs: &'a Inputs, road: &Road) -> Option<(&'a Feature, Opening)> {
    if !matches!(road.structure, Structure::Ground | Structure::Bridge)
        || road.roundabout || road.unpaved || road.line.len() < 2 { return None; }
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
        let signed = signed_height(f);
        let usual = Bore::STREET.inside;
        let headroom = signed.map_or(usual, |h| (h + 0.2).max(usual.min(h + 0.8)));
        let joints = [true, false].map(|start| scene.joint(inputs, i, start));
        let site = Site { scene, i, road, joints, asphalt, outline, opening, headroom, signed };
        site.runs(&mut out, inputs, limit);
    }
    out
}

fn signed_height(f: &Feature) -> Option<f64> {
    // One slab has to serve the highest permitted lane in either direction.
    ["maxheight", "maxheight:forward", "maxheight:backward", "maxheight:physical",
        "maxheight:lanes", "maxheight:lanes:forward", "maxheight:lanes:backward"]
        .into_iter().filter_map(|key| f.tag(key)).flat_map(|v| v.split('|'))
        .filter_map(|v| tags::metres(v, 1.6, 9.)).reduce(f64::max)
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

#[derive(Clone, Copy)]
struct Joint {
    other: usize,
    at: P,
    face: P,
}

impl<'a> Scene<'a> {
    fn new(roads: &'a Roads, ground: &'a Ground) -> Self {
        let mut decks = vec![None; roads.roads.len()];
        for d in &roads.decks {
            for &i in &d.roads { decks[i] = Some(d); }
        }
        let widest = roads.roads.iter().map(|r| r.width / 2. + r.left.sidewalk.max(r.right.sidewalk))
            .fold(0., f64::max) + SHOULDER + 0.25 + 2. * RESERVED;
        Self {
            roads, ground, decks, index: Index::roads(&roads.roads), widest,
            asphalt: Rows::new(&roads.asphalt), walks: Rows::new(&roads.sidewalk),
        }
    }

    fn height(&self, i: usize, p: P) -> f64 {
        self.decks[i].map_or_else(|| self.ground.floor(p), |d| d.height(p))
    }

    /// Only one aligned arm can continue a roof. Judge the alignment at
    /// the node, even if the road bends away from it within a few metres.
    fn joint(&self, inputs: &Inputs, i: usize, start: bool) -> Option<Joint> {
        let r = &self.roads.roads[i];
        let last = r.line.len() - 1;
        let (node, at, along) = if start {
            (r.from, r.line[0], r.line[1] - r.line[0])
        } else {
            (r.to, r.line[last], r.line[last] - r.line[last - 1])
        };
        let mut hits = self.index.near(at, 0.01).into_iter().filter(|h| h.line != i);
        let hit = hits.next()?;
        if hits.next().is_some() { return None; }
        let other = &self.roads.roads[hit.line];
        let away = if other.from == node { hit.along } else if other.to == node { -hit.along } else { return None };
        let normal = along.normalize_or_zero().perp();
        let peer = if start { -away.perp() } else { away.perp() };
        if normal.dot(peer) < 0.94 { return None; }
        // Match the fixed face of a deck, or bisect a bend between
        // like roofs so their inner edges don't cross.
        let face = if r.structure == Structure::Ground && other.structure != Structure::Ground {
            peer
        } else if other.structure == r.structure && other.layer == r.layer && candidate(inputs, other).is_some() {
            (normal + peer).normalize_or_zero()
        } else { normal };
        Some(Joint { other: hit.line, at, face })
    }
}

struct Site<'a> {
    scene: &'a Scene<'a>,
    i: usize,
    road: &'a Road,
    joints: [Option<Joint>; 2],
    asphalt: &'a Rows,
    outline: Option<&'a Rows>,
    opening: Opening,
    headroom: f64,
    signed: Option<f64>,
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
            let joint = if i == 0 { self.joints[0] } else if i + 1 == points.len() { self.joints[1] } else { None };
            let face = joint.map_or(normal, |j| j.face);
            let Some((left, mut s)) = self.section(inputs, station, p, normal, face) else {
                flush(&mut run, out);
                continue;
            };
            if let Some(&a) = run.sections.last() {
                if run.open_left != left || !self.clear(&a, &s)
                    || !self.follow(&mut run.sections, a, &mut s, [points[i - 1], p]) { flush(&mut run, out); }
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

    fn section(&self, inputs: &Inputs, station: f64, p: P, normal: P, face: P) -> Option<(bool, ShelterSection)> {
        let scene = self.scene;
        let h = |p| scene.height(self.i, p);
        let sign = match self.opening {
            Opening::Mapped(s) => s,
            Opening::Downhill => downhill(scene.ground, p, normal * inputs.frame.metre(p))?,
        };
        if !self.asphalt.contains(p) { return None; }
        // Measure across our own pavement before moving the supports
        // along its edge to the join. An oblique ray can hit the cap.
        let fit = |q: P| if face == normal { q } else { p + face * ((q - p).dot(normal) / normal.dot(face)) };
        let left = fit(self.support(self.road, p, normal, self.road.left.sidewalk)?);
        let right = fit(self.support(self.road, p, -normal, self.road.right.sidewalk)?);
        let (open, wall) = if sign > 0. { (left, right) } else { (right, left) };
        inputs.terrain.at(open)?;
        inputs.terrain.at(wall)?;
        let z = h(p);
        let half = self.road.width / 2.;
        let floor = [-half, -half / 2., 0., half / 2., half].map(|d| h(p + normal * d));
        let ceiling = floor.into_iter().fold(z, f64::max) + self.headroom;
        let s = ShelterSection { station, open, wall, open_z: h(open), wall_z: h(wall), ceiling };
        if !self.seated(s, z) { return None; }
        if self.conflict(inputs, p, normal, open, wall, z) { return None; }
        if scene.roads.sites.iter().any(|s| s.road == self.i && (s.station - station).abs() < 5.) { return None; }
        Some((sign > 0., s))
    }

    /// The wall may stand on a high bank. The open side needs daylight
    /// and neither side may drop to a road below, even between stations.
    fn seated(&self, s: ShelterSection, z: f64) -> bool {
        let ground = self.scene.ground;
        if self.outline.is_none() && !ground.cuts.is_empty() && [(s.open, s.open_z), (s.wall, s.wall_z)]
            .into_iter().any(|(p, base)| (surface(ground, p) - base).abs() > MAX_STEP) { return false; }
        let outward = (s.open - s.wall).normalize_or_zero();
        (s.open_z - z).abs() <= 1.5 && s.wall_z >= z - 1.5 && s.wall_z <= z + self.headroom - 0.5
            && s.wall_z <= s.ceiling - 0.5
            && [2., 4.].into_iter().any(|d| ground.floor(s.open + outward * d) <= s.ceiling - 1.5)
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
            let clearance = RESERVED + other.width / 2. + extra + 0.2;
            let reach = facing.distance(p) + clearance;
            if near.distance > reach {
                // On a narrow median both rows can clear the asphalt
                // separately and still land on top of each other.
                if self.outline.is_none() && other.structure == Structure::Ground
                    && near.distance <= reach + SHOULDER + 0.3 && candidate(inputs, other).is_some() {
                    let dir = if left { near.along.perp() } else { -near.along.perp() };
                    if self.support(other, near.at, dir, walk).is_some_and(|q| facing.distance(q) <= 2. * RESERVED) { return true; }
                }
                continue;
            }
            // An aligned continuation ends at the common node. A road
            // doubling back from that node still needs its own space.
            let separated = (near.at - facing).dot(delta) > clearance * near.distance;
            if (near.along.dot(normal).abs() < 0.35 || separated) && self.joints.iter().flatten()
                .any(|joint| joint.other == near.line && joint.at.distance(near.at) < 1e-5) { continue; }
            if let Some(d) = self.scene.decks[near.line].filter(|d| d.structure == Structure::Tunnel) {
                // Account for the lower roof, not just its lane height.
                if d.ceiling(near.at, self.scene.ground.at(near.at)) + Bore::COVER <= z { continue; }
            } else if self.scene.height(near.line, near.at) < z - 4. {
                if self.outline.is_some() { continue; }
                // At a bridgehead the lower street can be straight ahead.
                // Measure the gap towards it, so the width of our roof
                // doesn't count as an overhang in the direction of travel.
                if other.structure == Structure::Ground && separated { continue; }
            }
            return true;
        }
        false
    }

    /// Check the entire length of both supports. A side street or bend
    /// can consume the strip between two individually safe sections.
    fn clear(&self, a: &ShelterSection, b: &ShelterSection) -> bool {
        let along = (b.open - a.open).normalize_or_zero();
        if along.dot((b.wall - a.wall).normalize_or_zero()) < 0.85 { return false; }
        let [u, v] = [a, b].map(|s| (s.open - s.wall).normalize_or_zero() * RESERVED);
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
                    let step = |p| (cut.at(ground, p) - ground.at(p)).abs() > MAX_STEP;
                    if cut.rows.edges(bounds).any(|e| geom::ring_contains(&corners, e[0]) && step(e[0])
                        || (0..4).any(|k| cross([corners[k], corners[(k + 1) % 4]], e)
                            .is_some_and(|(_, t)| step(e[0].lerp(e[1], t))))) { return false; }
                }
            }
        }
        true
    }

    /// On a signed road even a crest between two stations must fit. The
    /// highest point of each ground triangle lies at one of its corners.
    fn crest(&self, a: ShelterSection, b: ShelterSection, line: [P; 2]) -> f64 {
        let [p, q] = line;
        let [u, v] = [a, b].map(|s| {
            let d = (s.open - s.wall).normalize_or_zero() * (self.road.width / 2.);
            if (q - p).perp_dot(d) > 0. { d } else { -d }
        });
        let ground = self.scene.ground;
        let mut high = f64::NEG_INFINITY;
        for triangle in [[p - u, q - v, q + v], [q + v, p + u, p - u]] {
            ground.cut(triangle, |piece| {
                for &point in piece { high = high.max(ground.floor(point)); }
            });
        }
        high
    }

    /// Between crossings of the three families of terrain grid lines
    /// each base is straight. Carry the roof across them without kinks.
    fn follow(&self, sections: &mut Vec<ShelterSection>, mut a: ShelterSection, b: &mut ShelterSection, line: [P; 2]) -> bool {
        if self.outline.is_some() { return true; }
        let ground = self.scene.ground;
        let mut ceiling = b.ceiling;
        if let Some(height) = self.signed {
            let low = self.crest(a, *b, line) + height + 0.05;
            if low > a.ceiling.min(ceiling) + 1.5 { return false; }
            a.ceiling = a.ceiling.max(low);
            ceiling = ceiling.max(low);
        }
        let start = sections.len();
        let mut last = 0.;
        for (f, split) in breaks(ground, a, *b, line) {
            if f - last < 1e-6 { continue; }
            let (open, wall) = (a.open.lerp(b.open, f), a.wall.lerp(b.wall, f));
            let s = ShelterSection {
                station: a.station + f * (b.station - a.station),
                open, wall, open_z: ground.floor(open), wall_z: ground.floor(wall),
                ceiling: a.ceiling + f * (ceiling - a.ceiling),
            };
            if !self.seated(s, ground.floor(line[0].lerp(line[1], f))) {
                sections.truncate(start);
                return false;
            }
            if split {
                sections.push(s);
                last = f;
            }
        }
        sections[start - 1] = a;
        b.ceiling = ceiling;
        true
    }
}

/// The drawn surface stops at the actual cut. Ground::floor includes
/// a small rim for traffic entering it, which cannot carry a support.
fn surface(ground: &Ground, p: P) -> f64 {
    ground.cuts.iter().filter(|c| geom::overlaps(c.bounds, [p; 2]) && c.rows.contains(p))
        .map(|c| c.at(ground, p)).reduce(f64::min).unwrap_or_else(|| ground.at(p))
}

fn breaks(ground: &Ground, a: ShelterSection, b: ShelterSection, line: [P; 2]) -> Vec<(f64, bool)> {
    // A break in the centreline height matters to the support test
    // but only a break under a footing needs another mesh section.
    let mut cuts = vec![];
    let feet = [[a.open, b.open], [a.wall, b.wall]];
    for foot in feet { grid_crossings(ground, foot, |f| cuts.push((f, true))); }
    let [u, v] = [a, b].map(|s| (s.open - s.wall).normalize_or_zero() * HALF);
    // The corners can meet a crease before the centre. Test the
    // span between existing sections, leaving level edges alone.
    for [p, q] in feet {
        for edge in [[p - u, q - v], [p + u, q + v]] {
            grid_crossings(ground, edge, |f| {
                let (mut lo, mut hi) = (0_f64, 1_f64);
                for &(s, _) in &cuts {
                    if s < f { lo = lo.max(s); } else { hi = hi.min(s); }
                }
                let corner = |t| surface(ground, edge[0].lerp(edge[1], t));
                let base = |t| ground.floor(p.lerp(q, t)).min(corner(t));
                let height = (base(lo) * (hi - f) + base(hi) * (f - lo)) / (hi - lo);
                if height > corner(f) + MAX_STEP / 2. { cuts.push((f, true)); }
            });
        }
    }
    grid_crossings(ground, line, |f| cuts.push((f, false)));
    cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
    cuts
}

fn grid_crossings(ground: &Ground, edge: [P; 2], mut visit: impl FnMut(f64)) {
    let [p, q] = edge.map(|p| (p - ground.origin) / ground.step);
    for axis in [P::X, P::Y, P::ONE] {
        let (s, t) = (p.dot(axis), q.dot(axis));
        if s == t { continue; }
        for k in s.min(t).ceil() as i64..=s.max(t).floor() as i64 {
            let f = (k as f64 - s) / (t - s);
            if f > 1e-6 && f < 1. - 1e-6 { visit(f); }
        }
    }
}
