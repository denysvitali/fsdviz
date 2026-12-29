//! Overhead lines along streets and railways, and the wires that carry lamps.
use crate::crowd::Crowd;
use crate::index::{yaw, Lattice, Points, Segments};
use crate::street::right;
use crate::tags::{hidden, one_of, yes};
use crate::{prop, Site, CLEAR};
use map_core::geom::{at, bounds, offset, overlaps, project, simplify, Rows};
use map_core::{Bore, Deck, Evidence, Feature, Geometry, Ground, Material, Model, Platform, Roads, Structure, Wire, WireBase, WireKind, P};
use std::cell::OnceCell;
mod poles;
#[cfg(test)]
mod tests;

/// Above the rails, or the road.
const CONTACT: f64 = 5.5;
const CARRIER: f64 = 6.85;
const MAST: f64 = 8.;
/// Of a mast from the middle of a track, at least.
const TRACK: f64 = 1.9;
/// Cells along a unit's edge that hold one support at most, about 27 m each.
const CELLS: i64 = 64;

/// The builder puts the underside this far below the running surface.
const SLAB: f64 = 0.9;
/// Allow for the wire itself and interpolation between vertices of the slab.
const GAP: f64 = 0.2;
/// Don't infer a low contact line through a train when the mapped rail
/// bed rises into the bridge. Keep the approaches on both sides.
const LOW: f64 = 4.6;
/// Preferred change in contact height per metre of approach.
const TAPER: f64 = 0.035;
/// Allow a steep tram grade if the preferred taper would run out of room.
const GRADE: f64 = 0.12;
/// Include the outside shoulder, a mast foot and the tips of metal arms.
const EDGE: f64 = 0.35;

#[derive(Clone, Copy, PartialEq)]
enum Network { Street, Rail, Rack }

struct Crossing<'a> {
    deck: &'a Deck,
    bounds: [P; 2],
    shadow: OnceCell<Rows>,
}

impl Crossing<'_> {
    fn shadow(&self) -> &Rows {
        self.shadow.get_or_init(|| Rows::new(&self.deck.outline.buffer(EDGE)))
    }

    /// Fractions of a straight wire under the slab. A viaduct can have
    /// thousands of edges. Only intersect edges near this short segment.
    fn covered(&self, [a, b]: [P; 2]) -> Vec<[f64; 2]> {
        let rows = self.shadow();
        let u = b - a;
        let mut cuts = vec![0., 1.];
        for [p, q] in rows.edges(bounds(&[a, b])) {
            let v = q - p;
            let det = u.perp_dot(v);
            if det.abs() < 1e-10 { continue; }
            let t = (p - a).perp_dot(v) / det;
            let s = (p - a).perp_dot(u) / det;
            if t > 1e-8 && t < 1. - 1e-8 && (-1e-9..=1. + 1e-9).contains(&s) { cuts.push(t); }
        }
        // A vertex or an edge spanning several rows can occur more than
        // once. Classify each interval independently, including holes.
        cuts.sort_unstable_by(f64::total_cmp);
        cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-8);
        cuts.windows(2).filter(|w| rows.contains(a.lerp(b, (w[0] + w[1]) / 2.))).map(|w| [w[0], w[1]]).collect()
    }

    /// The builder samples the road grade at triangle vertices. Inside
    /// the outline these are the terrain grid, at the edge the polygon
    /// supplies additional vertices. Allow for the lower of the two.
    fn ceiling(&self, ground: &Ground, p: P) -> f64 {
        let grid: f64 = ground.corners(p).iter().map(|&(i, w)| self.deck.height(ground.node(i)) * w).sum();
        self.deck.height(p).min(grid) - SLAB - GAP
    }
}

/// One vertex of a pair of conductors. Where the carrier comes down to
/// the contact wire they share a single line.
#[derive(Clone, Copy)]
struct Knot {
    p: P,
    heights: [f64; 2],
    /// The rail bed or road, where a slab is overhead.
    level: Option<f64>,
    /// Highest contact line reachable within GRADE from both approaches.
    reach: f64,
    /// No room for the segment to the next point.
    stop: bool,
}

impl Knot {
    fn new(p: P) -> Self {
        Self { p, heights: [CONTACT, CARRIER], level: None, reach: CONTACT, stop: false }
    }

    fn limit(&mut self, level: f64, room: f64) {
        self.level = Some(level);
        self.heights = self.heights.map(|h| h.min(room));
        // A dip before a rise can need a little headroom above the
        // nominal height. Reserve it only for the final grade check.
        self.reach = self.heights[1].min(CONTACT + 0.3);
    }

    /// Taper the reduction above the track in both directions. The upper
    /// cable can change height faster than the wire a pantograph follows.
    fn approach(&mut self, from: Self) {
        let d = self.p.distance(from.p);
        // Under the span, smooth in absolute altitude. Otherwise a rise
        // of the terrain into the shoulder would pull the wire up too.
        let mut drop = 0.;
        if let Some((a, b)) = from.level.zip(self.level) {
            drop = a - b;
            self.reach = self.reach.min(from.reach + drop + d * GRADE);
        } else if self.level.is_some() {
            self.reach = self.reach.min(CONTACT + d * TAPER);
        }
        for (i, rate) in [TAPER, 0.075].into_iter().enumerate() {
            self.heights[i] = self.heights[i].min((from.heights[i] + drop + d * rate).max(LOW));
        }
    }

    /// If the wire had to rise to stay above LOW, start the climb
    /// earlier. The reach bound keeps it below every intervening slab.
    fn lift(&mut self, from: Self) {
        let Some((a, b)) = from.level.zip(self.level) else { return };
        let least = from.heights[0] + (a - b) - self.p.distance(from.p) * GRADE;
        self.heights[0] = self.heights[0].max(least).min(self.reach);
        self.heights[1] = self.heights[1].max(self.heights[0]);
    }

    fn both_ways(part: &mut [Self], step: fn(&mut Self, Self)) {
        for i in 1..part.len() { let from = part[i - 1]; step(&mut part[i], from); }
        for i in (1..part.len()).rev() { let from = part[i]; step(&mut part[i - 1], from); }
    }
}

struct Crossings<'a> {
    ground: &'a Ground,
    decks: &'a [Deck],
    bridges: Vec<Crossing<'a>>,
    tunnels: Vec<Crossing<'a>>,
    /// The arms on either approach have to reach the new wire heights.
    fitted: Vec<[Knot; 2]>,
    middles: Points,
}

impl<'a> Crossings<'a> {
    fn new(roads: &'a Roads, ground: &'a Ground) -> Self {
        let (bridges, tunnels) = roads.decks.iter().filter(|d| d.structure != Structure::Ground && d.roads.iter().filter_map(|&i| roads.roads.get(i)).any(|r| {
            matches!(r.class.as_str(), "motorway" | "motorway_link" | "trunk" | "trunk_link")
        })).map(|deck| {
            let [lo, hi] = deck.outline.bounds();
            Crossing { deck, bounds: [lo - EDGE, hi + EDGE], shadow: OnceCell::new() }
        }).partition(|s| s.deck.structure == Structure::Bridge);
        Self { ground, decks: &roads.decks, bridges, tunnels, fitted: vec![], middles: Points::default() }
    }

    /// Ground above a buried tunnel supports a mast. At a portal the
    /// terrain can be inside the bore, below its exposed concrete roof.
    fn footing(&self, p: P) -> bool {
        self.tunnels.iter().filter(|t| overlaps(t.bounds, [p, p])).all(|t| {
            let roof = t.deck.ceiling(p, self.ground.at(p)) + Bore::COVER;
            roof <= self.ground.floor(p) + 0.001 || !t.shadow().contains(p)
        })
    }

    /// A pole outside the deck can still reach through it, particularly
    /// the second of a pair on a skew crossing.
    fn clear(&self, arm: [P; 2], top: impl Fn() -> f64) -> bool {
        let area = bounds(&arm);
        for bridge in self.bridges.iter().filter(|b| overlaps(b.bounds, area)) {
            for span in bridge.covered(arm) {
                let z = top();
                let [a, b] = span.map(|t| arm[0].lerp(arm[1], t));
                let n = a.distance(b).ceil().max(1.);
                if (0..=n as u32).any(|i| bridge.ceiling(self.ground, a.lerp(b, f64::from(i) / n)) < z) { return false; }
            }
        }
        true
    }

    /// Look up the heights of the attachments only for supports that
    /// actually pass under a slab.
    fn clear_span(&self, points: &[(P, f64)]) -> bool {
        self.clear([points[0].0, points[points.len() - 1].0], || {
            points.iter().map(|&(p, h)| self.ground.floor(p) + h).fold(f64::NEG_INFINITY, f64::max)
        })
    }

    fn heights(&self, at: P) -> Option<[f64; 2]> {
        // Only changed segments, at most 20 m long. Allow the 4 cm by
        // which the simplified contact line can miss the mapped axis.
        if self.fitted.is_empty() { return Some([CONTACT, CARRIER]); }
        for (_, i) in self.middles.within(at, 10.1) {
            let [a, b] = self.fitted[i as usize];
            let (s, d) = project(&[a.p, b.p], at);
            if d > 0.06 { continue; }
            if a.stop { return None; }
            let t = s / a.p.distance(b.p);
            let h = self.ground.floor(a.p) * (1. - t) + self.ground.floor(b.p) * t - self.ground.floor(at);
            return Some([0, 1].map(|i| h + a.heights[i] + (b.heights[i] - a.heights[i]) * t));
        }
        Some([CONTACT, CARRIER])
    }

    /// Follow the same triangles on both sides of a unit boundary. Include
    /// their edges, where the bed can change slope, and sample about every
    /// metre along the dominant axis to catch changes in the bridge grade.
    fn stations(&self, a: P, dir: P, l: f64, r: f64, cuts: &mut Vec<f64>) {
        cuts.extend([l, r]);
        let (along, across) = if dir.x.abs() >= dir.y.abs() { (P::X, P::Y) } else { (P::Y, P::X) };
        let ends = [l, r].map(|s| (a + dir * s - self.ground.origin) / self.ground.step);
        for axis in [along * 8., across, P::ONE] {
            let [x, y] = ends.map(|p| p.dot(axis));
            if x == y { continue; }
            for k in x.min(y).ceil() as i64..=x.max(y).floor() as i64 {
                let t = (k as f64 - x) / (y - x);
                if t > 0. && t < 1. { cuts.push(l + (r - l) * t); }
            }
        }
    }

    /// Clip each straight piece to the actual outlines. A short corner of
    /// a deck can miss both endpoints and the middle of a 20 m wire.
    fn profile(&self, base: WireBase, line: &[P], railway: bool) -> Option<Vec<Knot>> {
        if self.bridges.is_empty() { return None; }
        let area = bounds(line);
        let near: Vec<_> = self.bridges.iter().filter(|b| overlaps(area, b.bounds)).collect();
        if near.is_empty() { return None; }
        let floor = |p| match base {
            WireBase::Ground => self.ground.floor(p),
            WireBase::Road(i) => self.decks[i].height(p),
            WireBase::Span(top) => top,
        };
        let nominal = if railway { CARRIER } else { CONTACT };
        let mut path = vec![Knot::new(line[0])];
        let mut changed = false;
        for edge in line.windows(2) {
            let (a, b) = (edge[0], edge[1]);
            let length = a.distance(b);
            if length < 1e-6 { continue; }
            let dir = (b - a) / length;
            let mut spans = vec![];
            let area = bounds(edge);
            for bridge in near.iter().filter(|b| overlaps(b.bounds, area)) {
                for span in bridge.covered([a, b]) {
                    let [l, r] = span.map(|t| t * length);
                    // The kerb lane's offset wire can reach onto a
                    // neighbouring deck where the street joins it.
                    if !railway && (a == line[0] && l == 0. || b == line[line.len() - 1] && r == length)
                        && [l, (l + r) / 2., r].map(|s| a + dir * s).iter().all(|&p| (bridge.deck.height(p) - floor(p)).abs() < 0.5) {
                        continue;
                    }
                    if r > l { spans.push((l, r, *bridge)); }
                }
            }
            if spans.is_empty() {
                path.push(Knot::new(b));
                continue;
            }
            // Partition at every entry and exit before asking which deck
            // is lowest. A joined median need not be at the same level on
            // both carriageways.
            let mut cuts = vec![0., length];
            for &(l, r, _) in &spans { self.stations(a, dir, l, r, &mut cuts); }
            cuts.sort_unstable_by(f64::total_cmp);
            cuts.dedup_by(|x, y| (*x - *y).abs() < 1e-5);
            let (start, end) = (floor(a), floor(b));
            let first = path.len() - 1;
            let original = path[first];
            path.extend(cuts[1..].iter().map(|&s| Knot::new(if s == length { b } else { a + dir * s })));
            let mut affected = false;
            for (l, r, bridge) in spans {
                // Sample each station only once per slab. At an entry or
                // exit a low ceiling applies only on the covered side.
                let mut previous = None;
                for (i, &s) in cuts.iter().enumerate() {
                    if s < l - 1e-5 || s > r + 1e-5 { continue; }
                    let p = path[first + i].p;
                    let level = floor(p);
                    // A tram or a railway can run on this very span, or
                    // pass over a lower road.
                    let ceiling = if base != WireBase::Ground && bridge.deck.height(p) <= level + 1. {
                        f64::INFINITY
                    } else { bridge.ceiling(self.ground, p) };
                    let room = ceiling - level;
                    // The mesh interpolates absolute wire altitudes, even
                    // when the ground dips between the two original points.
                    affected |= ceiling < start + (end - start) * s / length + nominal || room < LOW;
                    if let Some((bed, left)) = previous {
                        let j = first + i;
                        if room.min(left) < LOW { path[j - 1].stop = true; }
                        else {
                            path[j - 1].limit(bed, left);
                            path[j].limit(level, room);
                        }
                    }
                    previous = Some((level, room));
                }
            }
            // A low crossing far along this way may be known to only one
            // of two units. Keep every already-clear chord exactly as it was.
            if affected { changed = true; }
            else {
                path.truncate(first);
                path.extend([original, Knot::new(b)]);
            }
        }
        changed.then_some(path)
    }

    fn conductors(&mut self, base: WireBase, line: Vec<P>, network: Network, out: &mut Vec<Wire>) {
        let railway = network != Network::Street;
        let mut wire = |kind, line, heights| out.push(Wire { kind, line, heights, base, evidence: Evidence::Inferred });
        let Some(mut path) = self.profile(base, &line, railway) else {
            if railway { wire(WireKind::Cable, line.clone(), vec![CARRIER; line.len()]); }
            let heights = vec![CONTACT; line.len()];
            wire(WireKind::Contact, line, heights);
            return;
        };
        for part in path.chunk_by_mut(|a, _| !a.stop) {
            Knot::both_ways(part, Knot::approach);
            // The terrain can include the bridge itself. Don't follow
            // that cliff, but allow an intentionally steep rack railway.
            if network != Network::Rack {
                for i in 1..part.len() {
                    if part[i - 1].reach.min(part[i].reach) < LOW { part[i - 1].stop = true; }
                }
            }
        }
        for part in path.chunk_by_mut(|a, _| !a.stop) {
            let n = part.len();
            if n < 2 { continue; }
            // Don't leave an isolated stub above a narrow median.
            if part[0].p != line[0] && part[n - 1].stop && part.windows(2).map(|w| w[0].p.distance(w[1].p)).sum::<f64>() < 12. {
                for k in part { k.stop = true; }
                continue;
            }
            if network != Network::Rack { Knot::both_ways(part, Knot::lift); }
            if railway {
                let single = |k: &Knot| k.heights[1] <= k.heights[0];
                for top in part.chunk_by(|a, b| !single(a) || !single(b)).filter(|t| t.len() >= 2) {
                    wire(WireKind::Cable, top.iter().map(|k| k.p).collect(), top.iter().map(|k| k.heights[1]).collect());
                }
            }
            wire(WireKind::Contact, part.iter().map(|k| k.p).collect(), part.iter().map(|k| k.heights[0]).collect());
        }
        if base == WireBase::Ground {
            for w in path.windows(2).filter(|w| w[0].stop || w.iter().any(|k| k.heights != [CONTACT, CARRIER])) {
                self.middles.push(w[0].p.midpoint(w[1].p), self.fitted.len() as u32);
                self.fitted.push([w[0], w[1]]);
            }
        }
    }
}

/// The nearest wall from `p` along `d`, and how high up a wire can end there.
pub fn wall(site: &Site, p: P, d: P, reach: f64) -> Option<(P, f64)> {
    let far = (1..=(reach / 0.25) as i32).map(|i| f64::from(i) * 0.25).find(|&s| site.solids.contains(p + d * s))?;
    let i = site.solids.containing(p + d * far).into_iter().find(|&i| site.buildings[i as usize].min_height < 4. && site.buildings[i as usize].height > 7.)?;
    let b = &site.buildings[i as usize];
    Some((p + d * (far - 0.1), (b.height - b.roof_height - 0.8).min(9.)))
}

/// Where a mast can stand from `p` along `d`.
fn mast(site: &Site, tracks: &Segments, crossings: &Crossings, crowd: &Crowd, p: P, d: P) -> Option<P> {
    (6..=60).map(|i| p + d * (f64::from(i) * 0.25)).take_while(|&q| !site.solids.contains(q))
        .find(|&q| site.free(q, CLEAR, 0.25, MAST) && tracks.nearest(q, TRACK).is_none() && crowd.room(q, 0.25) && crossings.footing(q))
}

/// Contact wires along one way, and what they follow.
struct Run {
    /// The middle of the track or road.
    axis: Vec<P>,
    wires: Vec<Vec<P>>,
}

fn runs<'a>(site: &Site<'a>, railway: bool) -> Vec<(&'a Feature, Run)> {
    let near = |line: &[P]| { let [lo, hi] = map_core::geom::bounds(line); lo.max(-hi).max_element() < site.half + 60. };
    site.inputs.features.iter().filter_map(|f| {
        let Geometry::Line(nodes) = &f.geometry else { return None };
        if nodes.len() < 2 { return None; }
        if railway {
            if !one_of(f, "railway", &["rail", "light_rail", "narrow_gauge"]) || !f.is("electrified", "contact_line")
                || hidden(f) || yes(f, "tunnel") || yes(f, "covered") || one_of(f, "service", &["yard", "spur", "siding"]) { return None; }
        } else if !f.is("railway", "tram") && f.tag("trolley_wire").is_none() { return None; }
        let axis: Vec<P> = nodes.iter().map(|n| n.1).collect();
        if !near(&axis) || f.tag("tunnel").is_some_and(|t| t != "no" && t != "building_passage") { return None; }
        if railway || f.is("railway", "tram") {
            if one_of(f, "electrified", &["no", "rail", "ground-level_power_supply"]) || one_of(f, "service", &["yard"]) { return None; }
            return Some((f, Run { wires: vec![axis.clone()], axis }));
        }
        let ways = match f.tag("trolley_wire")? { "forward" => [true, false], "backward" => [false, true], "no" => return None, _ => [true, true] };
        let road = site.roads.roads.iter().find(|r| r.id == f.id)?;
        // The kerb lane, two wires above each.
        let lane = |i: usize| road.carriageway()[i].abs() - (road.width / f64::from(road.lanes.max(1))).clamp(2.6, 3.6) / 2.;
        let mut middles = vec![];
        if road.oneway { middles.push(-lane(1)); } else {
            if ways[0] { middles.push(-lane(1)); }
            if ways[1] { middles.push(lane(0)); }
        }
        let wires = middles.iter().flat_map(|m| [m - 0.3, m + 0.3]).map(|by| offset(&axis, by)).filter(|l| l.len() > 1).collect();
        Some((f, Run { axis, wires }))
    }).collect()
}

/// Count in true metres. A different number of 20 m chords in the unit
/// to the south would change the height of the same wire at their seam.
fn pieces(line: &[P], metre: f64) -> Vec<P> {
    let line = simplify(line, 0.04 * metre);
    let mut out = vec![line[0]];
    for w in line.windows(2) {
        let n = (w[0].distance(w[1]) / (20. * metre)).ceil().max(1.);
        out.extend((1..=n as u32).map(|i| w[0].lerp(w[1], f64::from(i) / n)));
    }
    out
}

pub fn build(site: &Site, crowd: &mut Crowd, platforms: &[Platform]) -> Vec<Wire> {
    let mut out = vec![];
    poles::build(site, crowd, &mut out);
    let mut crossings = None;
    for railway in [false, true] {
        let runs = runs(site, railway);
        if runs.is_empty() { continue; }
        let spans = crossings.get_or_insert_with(|| Crossings::new(site.roads, site.ground));
        connect(site, crowd, platforms, spans, &runs, railway, &mut out);
    }
    out
}

fn connect(site: &Site, crowd: &mut Crowd, platforms: &[Platform], crossings: &mut Crossings, runs: &[(&Feature, Run)], railway: bool, out: &mut Vec<Wire>) {
    // Share the bridge outlines. Keep the attachments separate so a tram
    // crossing a station can't carry the railway's contact wires.
    crossings.fitted.clear();
    crossings.middles = Points::default();
    let (mut axes, mut contacts) = (Segments::new(&site.inputs.frame), Segments::new(&site.inputs.frame));
    for (i, (f, run)) in runs.iter().enumerate() {
        let bridge = f.tag("bridge").is_some_and(|b| b != "no");
        let base = if bridge {
            let Some((p, _)) = at(&run.axis, map_core::geom::length(&run.axis) / 2.) else { continue };
            if railway {
                let Some(span) = platforms.iter().find(|s| s.material == Material::Ballast && s.polygon.contains(p)) else { continue };
                WireBase::Span(span.top)
            } else {
                let Some(index) = site.roads.decks.iter().position(|d| d.structure == Structure::Bridge && d.outline.contains(p)) else { continue };
                WireBase::Road(index)
            }
        } else {
            axes.line(&run.axis, i as u32);
            WireBase::Ground
        };
        let network = if !railway { Network::Street } else if yes(f, "rack") { Network::Rack } else { Network::Rail };
        for wire in &run.wires {
            contacts.line(wire, i as u32);
            let points = pieces(wire, site.inputs.frame.metre(wire[0]));
            // Not through what the map has built over the street.
            for part in points.windows(2).collect::<Vec<_>>().chunk_by(|a, b| [a, b].iter().all(|w| !site.built((w[0] + w[1]) / 2., 0., CONTACT))) {
                if site.built((part[0][0] + part[0][1]) / 2., 0., CONTACT) { continue; }
                let line: Vec<P> = part[0][..1].iter().copied().chain(part.iter().map(|w| w[1])).collect();
                crossings.conductors(base, line, network, out);
            }
        }
    }
    let lattice = Lattice { frame: site.inputs.frame, n: if railway { CELLS / 2 } else { CELLS } };
    let half = P::splat(site.half + 20.);
    // At most one in a cell, and of two neighbours too close together only one.
    let candidate = |x: i64, y: i64| {
        let (q, i, _) = axes.nearest(lattice.middle(x, y), lattice.step() * 0.75)?;
        (lattice.cell(q) == (x, y)).then_some((q, i))
    };
    for (x, y) in lattice.cells([-half, half], half.x - site.inputs.frame.side / 2. + lattice.step()) {
        let Some((q, i)) = candidate(x, y) else { continue };
        let rank = |x, y| lattice.seed(x, y);
        let close = (-1..=1).flat_map(|dy| (-1..=1).map(move |dx| (x + dx, y + dy))).filter(|c| *c != (x, y))
            .any(|(a, b)| rank(a, b) < rank(x, y) && candidate(a, b).is_some_and(|c| c.0.distance(q) < lattice.step() * 0.52));
        if close || site.keep.within(q, 0.5) { continue; }
        let Some((_, along)) = at(&runs[i as usize].1.axis, project(&runs[i as usize].1.axis, q).0) else { continue };
        if railway { cantilever(site, &axes, crossings, crowd, q, along, out); }
        else { support(site, (&axes, &contacts), crossings, crowd, q, along, out); }
    }
}

/// A braced arm over one track. On a pair the poles go on the two
/// outsides, never between trains. Only plant them on solid ground.
fn cantilever(site: &Site, axes: &Segments, crossings: &Crossings, crowd: &mut Crowd, q: P, along: P, out: &mut Vec<Wire>) {
    let side = along.perp();
    let other = [side, -side].into_iter().find_map(|d| axes.nearest(q + d * 4.4, 1.25).map(|(p, _, _)| (p, d)));
    let mut stand = |at: P, d: P| {
        let level = site.ground.floor(at);
        let Some([contact, carrier]) = crossings.heights(at) else { return false };
        let Some(p) = (10..=17).map(|i| at + d * (f64::from(i) * 0.25)).find(|&p| {
            axes.nearest(p, 2.45).is_none() && site.free(p, CLEAR, 0.3, MAST) && crowd.room(p, 0.35)
                && !matches!(site.land.at(p), Some(Material::Rail | Material::Ballast))
                && (site.ground.floor(p) - level).abs() < 1.5 && crossings.footing(p)
        }) else { return false };
        if site.built(at.lerp(p, 0.5), 0.1, MAST) || !crossings.clear([p, at - d * 0.35], || level + carrier + 0.08) { return false; }
        let base = site.ground.floor(p);
        crowd.add(prop(Model::Mast, p, yaw(-d), [MAST + level - base, 0.32], Evidence::Procedural));
        let mut arm = |kind, a, ha, b, hb| out.push(Wire {
            kind, line: vec![a, b], heights: vec![level + ha - site.ground.floor(a), level + hb - site.ground.floor(b)],
            evidence: Evidence::Procedural, base: WireBase::Ground,
        });
        arm(WireKind::Arm, p, carrier + 0.08, at - d * 0.35, carrier + 0.08);
        arm(WireKind::Arm, p, contact - 0.15, at + d * 0.6, carrier + 0.08);
        arm(WireKind::Cable, at + d * 0.04, carrier + 0.08, at, contact);
        true
    };
    if let Some((p, d)) = other {
        stand(q, -d);
        stand(p, d);
    } else if !stand(q, side) {
        stand(q, -side);
    }
}

/// A wire across the street that holds the contact wires, between walls or
/// masts, or an arm from the only mast there is room for.
fn support(site: &Site, (axes, contacts): (&Segments, &Segments), crossings: &Crossings, crowd: &mut Crowd, q: P, along: P, out: &mut Vec<Wire>) {
    let ends = [right(along), -right(along)].map(|d| {
        if let Some((p, h)) = wall(site, q, d, 14.).filter(|w| w.1 > 6.3) { return Some((p, h.min(MAST), false)); }
        mast(site, axes, crossings, crowd, q, d).map(|p| (p, MAST - 0.4, true))
    });
    let near = |e: &Option<(P, f64, bool)>| e.map_or(f64::INFINITY, |e| e.0.distance(q));
    let (first, second) = if near(&ends[0]) <= near(&ends[1]) { (ends[0], ends[1]) } else { (ends[1], ends[0]) };
    let Some(first) = first else { return };
    // A wall on one side alone has nothing to pull against.
    if second.is_none() && !first.2 { return; }
    let last = second.map_or_else(|| {
        // As far as the last wire above this side.
        let d = (q - first.0).normalize_or_zero();
        let beyond = (0..16).map(|i| q + d * (f64::from(i) * 0.25)).filter(|&p| contacts.nearest(p, 0.2).is_some()).next_back().unwrap_or(q);
        (beyond + d * 0.3, CONTACT + 0.25, false)
    }, |e| e);
    let length = first.0.distance(last.0);
    let mut points: Vec<(P, f64)> = vec![(first.0, first.1)];
    let mut held = f64::NEG_INFINITY;
    for i in 1..(length / 0.25) as i32 {
        let s = f64::from(i) * 0.25;
        let Some((p, _, d)) = contacts.nearest(first.0.lerp(last.0, s / length), 0.3) else { continue };
        if d < 0.3 && s - held > 1. {
            let Some([contact, _]) = crossings.heights(p) else { return };
            points.push((first.0.lerp(last.0, first.0.distance(p) / length), contact + 0.12));
            held = s;
        }
    }
    points.push((last.0, last.1));
    if !crossings.clear_span(&points) { return; }
    for e in [Some(first), second].into_iter().flatten().filter(|e| e.2) {
        crowd.add(prop(Model::Mast, e.0, yaw((q - e.0).normalize_or(P::Y)), [MAST, 0.28], Evidence::Procedural));
    }
    let (line, heights) = points.into_iter().unzip();
    out.push(Wire { line, heights, kind: WireKind::Cable, evidence: Evidence::Procedural, base: WireBase::Ground });
}

/// Between the houses on both sides of `p`, if there are any near enough.
pub fn between_walls(site: &Site, p: P, along: P, reach: f64) -> Option<[(P, f64); 2]> {
    let ends = [wall(site, p, right(along), reach)?, wall(site, p, -right(along), reach)?];
    // The middle can be open sky between parallel ramps while both
    // attachments would run through the concrete.
    if site.keep.within(p, reach + EDGE) && !Crossings::new(site.roads, site.ground).clear_span(&ends) { return None; }
    Some(ends)
}

/// The wire a lamp hangs from.
pub fn hanger([a, b]: [(P, f64); 2], p: P, height: f64) -> Wire {
    let middle = a.0.lerp(b.0, a.0.distance(p) / a.0.distance(b.0).max(1e-6));
    Wire { line: vec![a.0, middle, b.0], heights: vec![a.1.min(height + 1.2), height, b.1.min(height + 1.2)], kind: WireKind::Cable, evidence: Evidence::Procedural, base: WireBase::Ground }
}
