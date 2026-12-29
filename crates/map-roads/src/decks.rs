//! Bridges and tunnels: roads with a surface of their own.
//!
//! A long one can't be known to both units whose edge it crosses. So there are
//! two profiles: `level` takes all there is, `common` only what every unit
//! around a place has. On the edge itself the second one counts.
mod bores;
mod grades;
mod joints;
mod terrain;
mod viaducts;
use crate::grade::{on_grid, Profile, EDGE};
use crate::graph::{through, Arm, Network};
use crate::index::{cross, Index};
use crate::surfaces::band;
use crate::tags;
use map_core::{geom, Bore, Deck, Geometry, Ground, Inputs, Note, Polygon, Road, Shape, Structure, P};
use std::collections::{BTreeMap, BTreeSet, HashMap};

/// From one running surface to the next above it. A truck, its headroom and
/// the structure, a little more than the 4.7 m that must be left.
const CLEAR: f64 = 5.;
/// The steepest that clearance may make a deck.
const GRADE: f64 = 0.1;
/// How a ramp goes down to a tunnel: its depth by length, as `Profile::cut`
/// lets it fade, the level stretch at the mouth and the longest there is.
const RAMP: f64 = 0.07;
const LANDING: f64 = 10.;
const LONGEST: f64 = 96.;
/// Half the length over which a crest is rounded.
const ROUND: f64 = 8.;
const STEP: f64 = 4.;
/// The reach of `common`. With the two below it adds up to
/// [`MARGIN`](map_core::MARGIN), where it passes over a deck that itself has
/// to rise over a street: 60 + 60 + 110 and some road widths.
const RISE: f64 = 60.;
/// How far to follow a deck from way to way.
const FOLLOW: f64 = 110.;
/// And along a single way, as those are known in full. Terrain goes further
/// than the other inputs.
const FAR: f64 = 420.;
/// Between two decks of one bridge at most.
const SLOT: f64 = 2.;
/// Over which `common` gives way inside a unit.
const BLEND: f64 = 80.;

/// Where a deck's end meets another deck and yields its shared gore.
type Gore = (bool, usize, Shape);

/// Roads that share one deck, with whether each runs along it.
struct Chain {
    roads: Vec<(usize, bool)>,
    from: u64,
    to: u64,
    line: Vec<P>,
    stations: Vec<f64>,
    /// Where each point of each road's line is in `line`.
    marks: Vec<Vec<usize>>,
}

/// Where another road passes above or below.
struct Pass {
    station: f64,
    /// Distance to the far corner of the crossing along the deck.
    half: f64,
    /// The same distance along the crossing road.
    under: f64,
    line: usize,
    at: P,
    /// Two cross sections of the pavement under the slab. A crest
    /// on an outer lane can be well above the street centre.
    footprint: Option<[P; 4]>,
}

/// The limits of a short strip of street, including both kerbs.
fn street_strip(road: &Road, start: f64, end: f64) -> Option<[P; 4]> {
    let section = |s| {
        let (p, dir) = geom::at(&road.line, s)?;
        let side = dir.perp() * (road.width / 2.);
        Some([p - side, p + side])
    };
    let [a, b] = section(start)?;
    let [c, d] = section(end)?;
    Some([a, b, c, d])
}

fn bridge_areas(inputs: &Inputs) -> Vec<&Polygon> {
    inputs.features.iter().filter(|f| f.is("man_made", "bridge")).filter_map(|f| {
        if let Geometry::Area(p) = &f.geometry { Some(p) } else { None }
    }).collect()
}

/// Use the same mapped spans for clearance and the finished slab.
fn mapped_bridge(line: &[P], area: &Polygon) -> Option<Shape> {
    let whole = Shape::from(area.clone());
    let inside: f64 = whole.clip(line, true).iter().map(|l| geom::length(l)).sum();
    (inside >= geom::length(line) * 0.5).then_some(whole)
}

fn joined_at(a: &Road, b: &Road, at: P) -> bool {
    [(a.from, a.line[0]), (a.to, a.line[a.line.len() - 1])].iter()
        .any(|&(node, p)| (node == b.from || node == b.to) && p.distance(at) < 1.)
}

/// Two decks closer in height than this can share one's asphalt. A lane
/// farther from its own height counts as unpaved (`pavement` in map-builder).
const FLUSH: f64 = 0.45;

struct Decks<'a> {
    net: &'a Network,
    chains: Vec<Chain>,
    passes: Vec<Vec<Pass>>,
    /// Local bridges with a motorway overhead and their own streets below.
    middle: BTreeSet<usize>,
    /// Nodes where a deck meets the ground.
    heads: BTreeSet<u64>,
    /// The room in each that is a tunnel.
    bores: Vec<Bore>,
    /// The arm that a deck goes on to at the end of a road.
    next: HashMap<(usize, bool), Arm>,
    inputs: &'a Inputs,
}

/// A divided, single-lane cut-and-cover needs a common opening too.
/// For wider urban bores require the same actual name and sustained
/// overlap, with the opposing lanes on each other's left.
pub(super) fn shared_bores(inputs: &Inputs, net: &Network) -> Vec<[usize; 2]> {
    let mut candidates = vec![];
    let mut pairs = bores::divided(inputs, net);
    for (i, r) in net.roads.iter().enumerate() {
        if !r.oneway || r.structure != Structure::Tunnel || !(30..=60).contains(&r.speed)
            || !matches!(r.class.as_str(), "trunk" | "motorway") || r.lanes > 2 || r.name.is_empty()
            || r.left.sidewalk + r.left.cycle > 0. { continue; }
        let Some(f) = inputs.features.iter().find(|f| f.id == r.id) else { continue };
        if f.tag("name").is_none() || f.is("divider", "barrier") || f.is("dual_carriageway", "yes") { continue; }
        for &j in &candidates {
            let other: &map_core::Road = &net.roads[j];
            if r.id == other.id || r.name != other.name || r.class != other.class
                || r.layer != other.layer || r.lanes + other.lanes < 3 { continue; }
            let half = (r.width + other.width) / 2.;
            let [lo, hi] = geom::bounds(&r.line);
            if !geom::overlaps([lo - half, hi + half], geom::bounds(&other.line)) { continue; }
            let mut run = 0;
            for k in 0..=(geom::length(&other.line) / STEP) as usize {
                let Some((p, dir)) = geom::at(&other.line, k as f64 * STEP) else { break };
                let (s, distance) = geom::project(&r.line, p);
                if distance < half - 0.45 && geom::at(&r.line, s).is_some_and(|(q, v)| {
                    dir.dot(v) < -0.99 && dir.perp_dot(q - p) > half * 0.7
                }) {
                    run += 1;
                    if run == 8 {
                        pairs.push([j, i]);
                        break;
                    }
                } else { run = 0; }
            }
        }
        candidates.push(i);
    }
    pairs
}

pub fn build(inputs: &Inputs, net: &mut Network, profile: &mut Profile, bare: &Ground, pairs: &[[usize; 2]], notes: &mut Vec<Note>) -> (Vec<Deck>, Ground) {
    let mut decks = Decks::new(net, inputs);
    // A street too can extend far beyond the shaped ground. Keep its
    // crossings where the street has a real floor, and all deck pairs.
    for passes in &mut decks.passes {
        passes.retain(|p| p.line >= net.roads.len() || on_grid(bare, p.at));
    }
    let floors = grades::align(&mut decks, pairs);
    let groups = grades::groups(&decks, profile, &floors);
    let mut ground = profile.shape(bare);
    let wants = decks.wants(&ground);
    if !wants.is_empty() {
        for want in wants.iter().filter(|w| w.depth > 0.1) {
            notes.push(Note { at: want.at, stage: "roads", text: format!("terrain lowered by {:.1} m to pass a {}", want.depth, want.what) });
            profile.cut(&want.samples(profile), want.depth, want.flat);
        }
        ground = profile.shape(bare);
    }
    let (mut shapes, joins) = decks.shapes();
    let mut levels = decks.levels(&ground, &groups, &joins);
    // Fitting a cut or a bridge approach can lower the road over a
    // tunnel or the middle deck in a stack. Settle the levels underneath.
    for below in [false, true] {
        let cuts = grades::corrections(&decks, &ground, &levels, profile, below);
        if cuts.is_empty() { break; }
        for (index, depth) in cuts {
            profile.cut(&[(index, 0.)], depth, LANDING);
        }
        ground = profile.shape(bare);
        levels = decks.levels(&ground, &groups, &joins);
    }
    let wants = decks.wants(&ground);
    for want in wants.iter().filter(|w| w.short > 0.5) {
        notes.push(Note { at: want.at, stage: "roads", text: format!("{:.1} m short of clearance at a {}", want.short, want.what) });
    }
    for (chain, k) in decks.chains.iter().flat_map(|c| [(c, 0), (c, c.line.len() - 1)]) {
        let p = chain.line[k];
        if inputs.terrain.at(p).is_none() || !covered(inputs, p) {
            notes.push(Note { at: p, stage: "roads", text: "deck ends beyond the terrain".into() });
        }
    }
    decks.part(&levels, &mut shapes);
    decks.join(&levels, &mut shapes);
    let mut updates = vec![];
    let mut out = vec![];
    for ((chain, levels), [outline, asphalt]) in decks.chains.iter().zip(levels).zip(shapes) {
        let first = &net.roads[chain.roads[0].0];
        for (&(road, _), marks) in chain.roads.iter().zip(&chain.marks) {
            let mut line = vec![net.roads[road].line[0]];
            let mut heights = vec![levels[marks[0]]];
            for (i, w) in marks.windows(2).enumerate() {
                let (a, b) = (w[0], w[1]);
                let span = (chain.stations[b] - chain.stations[a]).abs();
                if a.abs_diff(b) > 1 && span > 1e-6 {
                    let (ha, hb, sa) = (levels[a], levels[b], chain.stations[a]);
                    let step: isize = if b > a { 1 } else { -1 };
                    let mut curved = false;
                    let mut k = (a as isize + step) as usize;
                    while k != b {
                        let t = (chain.stations[k] - sa).abs() / span;
                        if (levels[k] - (ha + (hb - ha) * t)).abs() > 0.1 { curved = true; break; }
                        k = (k as isize + step) as usize;
                    }
                    if curved {
                        let mut k = (a as isize + step) as usize;
                        while k != b {
                            line.push(chain.line[k]);
                            heights.push(levels[k]);
                            k = (k as isize + step) as usize;
                        }
                    }
                }
                line.push(net.roads[road].line[i + 1]);
                heights.push(levels[b]);
            }
            updates.push((road, line, heights));
        }
        out.push(Deck {
            structure: first.structure, layer: first.layer, line: chain.line.clone(), heights: levels, outline, asphalt,
            roads: chain.roads.iter().map(|r| r.0).collect(), bore: decks.bores[out.len()],
        });
    }
    for (road, line, heights) in updates {
        net.roads[road].line = line;
        net.roads[road].heights = heights;
    }
    (out, ground)
}

fn covered(inputs: &Inputs, p: P) -> bool {
    let t = &inputs.terrain;
    let rows = t.heights.len().checked_div(t.columns).unwrap_or(0);
    let far = t.origin + P::new(t.columns as f64, rows as f64) * t.step;
    p.cmpge(t.origin - t.step).all() && p.cmple(far).all()
}

/// Ground that has to go down for a deck to fit.
struct Want {
    at: P,
    depth: f64,
    /// What is missing in all.
    short: f64,
    flat: f64,
    what: &'static str,
    /// The road that gives way, or the node.
    road: Option<usize>,
    node: u64,
}

impl Want {
    fn samples(&self, profile: &Profile) -> Vec<(usize, f64)> {
        self.road.map_or_else(|| profile.node(self.node).map(|i| (i, 0.)).into_iter().collect(), |r| profile.around(r, self.at))
    }
}

impl<'a> Decks<'a> {
    fn new(net: &'a Network, inputs: &'a Inputs) -> Self {
        let on = |a: &Arm| net.roads[a.road].structure;
        let mut heads = BTreeSet::new();
        // Which arm a deck goes on to at each end of a road.
        let mut next: HashMap<(usize, bool), Arm> = HashMap::new();
        for (&node, arms) in &net.arms {
            if arms.iter().any(|a| on(a) == Structure::Ground) {
                heads.insert(node);
                continue;
            }
            for kind in [Structure::Bridge, Structure::Tunnel] {
                let mut same: Vec<Arm> = arms.iter().filter(|a| on(a) == kind).copied().collect();
                // A portal can meet both a viaduct and a maintenance
                // spur. Do not let that spur (or one arm of a fork)
                // replace an end of the shared mainline profile.
                if same.len() >= 2 && inputs.deck_heights.contains_key(&(kind, node)) {
                    same.retain(|a| matches!(tags::kind(&net.roads[a.road].class), "motorway" | "trunk"));
                    let main = |a: &Arm| !net.roads[a.road].class.ends_with("_link");
                    if same.iter().any(main) { same.retain(main); }
                }
                // When the two arms on the bridge both run away from
                // the bore on the same side, neither continues the
                // other. A U-turn here rounds the end over the portal.
                if same.len() == 2 && same.len() < arms.len() && same[0].away.dot(same[1].away) > 0.65 { continue; }
                let known: Vec<_> = same.iter().map(|a| (a.away, tags::rank(&net.roads[a.road].class))).collect();
                if let Some((i, j)) = through(&known).filter(|&(i, j)| same[i].road != same[j].road) {
                    next.insert((same[i].road, same[i].start), same[j]);
                    next.insert((same[j].road, same[j].start), same[i]);
                }
            }
        }
        let mut used = vec![false; net.roads.len()];
        let mut chains = vec![];
        for i in 0..net.roads.len() {
            if used[i] || net.roads[i].structure == Structure::Ground { continue; }
            // Back to one end, then all the way to the other.
            let (mut road, mut forward) = (i, true);
            while let Some(arm) = next.get(&(road, forward)) {
                (road, forward) = (arm.road, !arm.start);
                if road == i { break; }
            }
            let mut roads = vec![];
            loop {
                if used[road] { break; }
                used[road] = true;
                roads.push((road, forward));
                match next.get(&(road, !forward)) {
                    Some(arm) => (road, forward) = (arm.road, arm.start),
                    None => break,
                }
            }
            // A loop ramp can cross itself on a different level. Each
            // passage needs its own outline and an unambiguous station
            // at the crossing. The grade still connects at the way split.
            if Chain::crosses_itself(net, &roads) {
                for part in roads.chunk_by(|a, b| net.roads[a.0].layer == net.roads[b.0].layer) {
                    chains.push(Chain::new(net, part.to_vec()));
                }
            } else {
                chains.push(Chain::new(net, roads));
            }
        }
        // Lower bridges first, then tunnels from the top.
        let order = |c: &Chain| {
            let road = &net.roads[c.roads[0].0];
            (road.structure == Structure::Tunnel, if road.structure == Structure::Tunnel { -road.layer } else { road.layer }, road.id, c.from)
        };
        chains.sort_by_key(order);
        let known: HashMap<_, _> = inputs.features.iter().map(|f| (f.id, f)).collect();
        // The lowest sign counts, the largest of its roads else.
        let bores = chains.iter().map(|c| {
            let roads = || c.roads.iter().map(|r| &net.roads[r.0]);
            let usual = if roads().all(|r| r.class == "service") { Bore::SERVICE } else { Bore::STREET };
            let sign = roads().filter_map(|r| tags::metres(known.get(&r.id)?.tag("maxheight")?, 1.6, 9.)).reduce(f64::min);
            sign.map_or(usual, |h| { let low = (h + 0.2).min(usual.inside.max(Bore::STREET.low)); Bore { inside: low.max(usual.inside.min(h + 0.8)), low } })
        }).collect();
        let mut it = Self { net, chains, passes: vec![], middle: BTreeSet::new(), heads, bores, next, inputs };
        it.passes = it.passes();
        it.middle = grades::middle_bridges(&it);
        it.streets_below();
        it
    }

    /// The middle bridge must clear the street under its whole slab,
    /// including sidewalks and any wider mapped bridge outline.
    fn streets_below(&mut self) {
        if self.middle.is_empty() { return; }
        let mapped = bridge_areas(self.inputs);
        for &c in &self.middle {
            let chain = &self.chains[c];
            for pass in &mut self.passes[c] {
                let Some(street) = self.net.roads.get(pass.line) else { continue };
                let k = chain.stations.partition_point(|&s| s < pass.station).saturating_sub(1).min(chain.line.len() - 2);
                let road = &self.net.roads[chain.road_at(k)];
                let at = geom::project(&street.line, pass.at).0;
                let Some((_, across)) = geom::at(&street.line, at) else { continue };
                let along = (chain.line[k + 1] - chain.line[k]).normalize_or_zero();
                let extra = road.left.sidewalk.max(road.right.sidewalk) + EDGE;
                let half = pass.under + extra / along.perp_dot(across).abs().max(0.3);
                let (mut start, mut end) = (at - half, at + half);
                for area in mapped.iter().filter(|area| area.contains(pass.at)) {
                    let Some(whole) = mapped_bridge(&chain.line, area) else { continue };
                    for line in whole.clip(&street.line, true) {
                        let [first, .., last] = line.as_slice() else { continue };
                        let [a, b] = [first, last].map(|&p| geom::project(&street.line, p).0);
                        if a.min(b) <= at && at <= a.max(b) {
                            start = start.min(a.min(b));
                            end = end.max(a.max(b));
                        }
                    }
                }
                pass.under = pass.under.max(at - start).max(end - at);
                let reach = 24. * self.net.frame.metre(pass.at);
                pass.footprint = street_strip(street, start.max(at - reach), end.min(at + reach));
            }
        }
    }

    /// What each deck crosses. A continuous bore can change layer
    /// between crossings. The first way may even be in another unit.
    fn passes(&self) -> Vec<Vec<Pass>> {
        let roads = &self.net.roads;
        let lines = roads.iter().map(|r| if r.structure == Structure::Ground { &r.line[..] } else { &[] });
        let index = Index::new(lines.chain(self.chains.iter().map(|c| &c.line[..])));
        let shoulders = crate::surfaces::shoulders(self.inputs);
        self.chains.iter().enumerate().map(|(i, chain)| {
            let mut out = vec![];
            let edges: Vec<_> = chain.roads.iter().map(|&(r, forward)| {
                let road = &roads[r];
                let [left, right] = shoulders(road).unwrap_or_default();
                let half = road.width / 2. + EDGE;
                let sides = [half + left + road.left.sidewalk, half + right + road.right.sidewalk];
                if forward { sides } else { [sides[1], sides[0]] }
            }).collect();
            for (k, w) in chain.line.windows(2).enumerate() {
                let run = chain.run_at(k);
                let me = &roads[chain.roads[run].0];
                self.parallel_streets(&index, i, k, edges[run], &mut out);
                let deck_width = me.width;
                for (line, j) in index.segments(geom::bounds(w)) {
                    let (points, other) = match line.checked_sub(roads.len()) {
                        None => (&roads[line].line, &roads[line]),
                        Some(c) => {
                            if c == i { continue; }
                            let other = &roads[self.chains[c].road_at(j)];
                            let above = if me.structure == Structure::Bridge { me.layer > other.layer } else { me.layer < other.layer };
                            // A tunnel can also run under a bridge. Give the
                            // lower bore sole responsibility for that gap.
                            if !above || (other.structure != me.structure && me.structure != Structure::Tunnel) { continue; }
                            (&self.chains[c].line, other)
                        }
                    };
                    let segment = [points[j], points[j + 1]];
                    let Some((s, _)) = cross([w[0], w[1]], segment) else { continue };
                    let at = w[0].lerp(w[1], s);
                    // A ramp can meet a continuous span at an interior
                    // way split, including a bridge entering a tunnel.
                    if joined_at(me, other, at) { continue; }
                    let width = other.width;
                    let ends = [chain.line[0], chain.line[chain.line.len() - 1]];
                    if ends.iter().any(|e| e.distance(at) < 1. && [points[0], points[points.len() - 1]].iter().any(|p| p.distance(*e) < 1.)) { continue; }
                    let along = (w[1] - w[0]).normalize_or_zero();
                    let across = (segment[1] - segment[0]).normalize_or_zero();
                    let sin = along.perp_dot(across).abs();
                    // At a skew crossing the outside of the deck is still
                    // over a lane after its centreline has cleared the kerb.
                    let cos = along.dot(across).abs();
                    let m = self.net.frame.metre(at);
                    let highway = line < roads.len() && (chain.highway(self.net) || matches!(tags::kind(&other.class), "motorway" | "trunk"));
                    let sin = if highway { sin } else { sin.max(0.3) };
                    let under = (deck_width + width * cos) / (2. * sin);
                    if highway && under > LANDING * m {
                        self.long_crossing(chain, line, at, &mut out);
                        continue;
                    }
                    let half = (width / 2. + (deck_width / 2. * cos).max(m)) / sin;
                    out.push(Pass { station: chain.stations[k] + w[0].distance(at), half, under, line, at, footprint: None });
                }
            }
            out
        }).collect()
    }

    /// A shallow crossing can outlast the cut made at the intersection.
    /// Follow the street in both directions while the pavements overlap.
    /// Project each strip of street onto the deck so the two grades can
    /// rise together along the crossing.
    fn long_crossing(&self, chain: &Chain, line: usize, centre: P, out: &mut Vec<Pass>) {
        let street = &self.net.roads[line];
        let start = geom::project(&street.line, centre).0;
        let m = self.net.frame.metre(centre);
        // Leave room for the rise on either side in the common profile.
        let reach = (map_core::MARGIN - 2. * RISE) * m;
        for forward in [false, true] {
            let (mut line, mut a, mut left) = (line, start, reach);
            let mut end = if forward { geom::length(&street.line) } else { 0. };
            while left > 1e-6 {
                let street = &self.net.roads[line];
                if (end - a).abs() <= 1e-6 {
                    // A junction can split the same way between the
                    // centreline crossing and the edge of the portal.
                    let node = if forward { street.to } else { street.from };
                    let Some(next) = self.net.arms[&node].iter().find(|arm| {
                        let r = &self.net.roads[arm.road];
                        arm.road != line && arm.start == forward && r.id == street.id && r.structure == Structure::Ground
                    }) else { break };
                    line = next.road;
                    let length = geom::length(&self.net.roads[line].line);
                    if length <= 1e-6 { break; }
                    (a, end) = if forward { (0., length) } else { (length, 0.) };
                    continue;
                }
                let step = left.min(STEP * m);
                let b = a + (end - a).clamp(-step, step);
                let Some((at, across)) = geom::at(&street.line, (a + b) / 2.) else { break };
                let station = geom::project(&chain.line, at).0;
                let Some((p, along)) = geom::at(&chain.line, station) else { break };
                let sin = along.perp_dot(across).abs();
                let cos = along.dot(across).abs();
                let under = (b - a).abs() / 2.;
                let half = under * cos + street.width / 2. * sin;
                let k = chain.stations.partition_point(|&s| s < station).saturating_sub(1);
                let deck = &self.net.roads[chain.road_at(k)];
                let lateral = under * sin + street.width / 2. * cos;
                if (at - p).dot(along).abs() > half || (at - p).perp_dot(along).abs() > deck.width / 2. + lateral { break; }
                let footprint = if deck.structure == Structure::Bridge && chain.highway(self.net) {
                    street_strip(street, a.min(b), a.max(b))
                } else { None };
                out.push(Pass { station, half, under, line, at, footprint });
                left -= (b - a).abs();
                a = b;
            }
        }
    }

    /// A lane can run under one edge of a viaduct for the length of
    /// several streets without ever crossing the deck centreline.
    fn parallel_streets(&self, index: &Index, c: usize, k: usize, [left, right]: [f64; 2], out: &mut Vec<Pass>) {
        let roads = &self.net.roads;
        let chain = &self.chains[c];
        let deck = &roads[chain.road_at(k)];
        if deck.structure != Structure::Bridge || !deck.oneway || !matches!(tags::kind(&deck.class), "motorway" | "trunk") { return; }
        let (a, b) = (chain.line[k], chain.line[k + 1]);
        let at = (a + b) / 2.;
        let m = self.net.frame.metre(at);
        let station = (chain.stations[k] + chain.stations[k + 1]) / 2.;
        // Staggered abutments can put the approach of one carriageway
        // beside the other deck. Neither end is evidence of a lower road.
        let inside = |span: &Chain, s: f64| s.min(span.stations[span.stations.len() - 1] - s) >= 8. * m;
        if !inside(chain, station) { return; }
        let dir = (b - a).normalize_or_zero();
        for hit in index.near(at, left.max(right) + 8. * m) {
            let Some(lower) = roads.get(hit.line) else { continue };
            let cos = dir.dot(hit.along);
            if deck.layer <= lower.layer || tags::rank(&lower.class) > tags::rank("tertiary_link")
                || cos.abs() < 0.94 || (hit.at - at).dot(hit.along).abs() > m
                || [deck.from, deck.to].iter().any(|&n| n == lower.from || n == lower.to) { continue; }
            // Away from both approaches, a lower-class street on a
            // separate layer can run beneath just one carriageway.
            if station.min(chain.stations.last().unwrap() - station) >= RISE * m
                && !deck.class.ends_with("_link") && !matches!(tags::kind(&lower.class), "motorway" | "trunk") {
                // Intersect each end of this short slab with the strip of
                // street. The street can run in either direction.
                let radius = lower.width / (2. * cos.abs());
                let section = |p: P| {
                    let centre = (hit.at - p).dot(hit.along.perp()) / cos;
                    [-radius, radius].map(|x| p + dir.perp() * (centre + x).clamp(-right, left))
                };
                let [u, v] = section(a);
                let [w, z] = section(b);
                if u != v || w != z {
                    out.push(Pass { station, half: STEP * m, under: STEP * m, line: hit.line, at: hit.at, footprint: Some([u, v, w, z]) });
                }
                continue;
            }
            // Near an end or a possible merge, look for a second
            // elevated carriageway on the far side of the street.
            if hit.distance > deck.width / 2. + EDGE * m + lower.width * 0.4 { continue; }
            let other_side = index.near(hit.at, lower.width / 2. + 12. * m).iter().any(|o| {
                let Some(j) = o.line.checked_sub(roads.len()) else { return false };
                if j == c || o.along.dot(dir).abs() < 0.9 || (hit.at - at).dot(o.at - hit.at) <= 0. { return false; }
                let other = &self.chains[j];
                let s = geom::project(&other.line, o.at).0;
                if !inside(other, s) { return false; }
                let q = other.stations.partition_point(|&x| x < s).saturating_sub(1).min(other.line.len() - 2);
                let r = &roads[other.road_at(q)];
                r.structure == Structure::Bridge && r.layer > lower.layer && r.oneway
                    && matches!(tags::kind(&r.class), "motorway" | "trunk")
                    && o.distance <= (r.width + lower.width) / 2. + 1.5 * m
            });
            if other_side {
                out.push(Pass { station, half: STEP * m, under: STEP * m, line: hit.line, at: hit.at, footprint: None });
            }
        }
    }

    /// A stacked tunnel needs its full lining and some room for the
    /// change in height across the width of the road above.
    fn clearance(&self, c: usize) -> f64 {
        if self.sign(c) < 0. { CLEAR.max(self.bores[c].depth() + 0.5) } else { CLEAR }
    }

    /// Two long bores may cross deep below the terrain. A straight
    /// grade between the portals can put them in the wrong order.
    /// Let the upper one use the available cover and ease the remainder
    /// into the lower one, leaving both portals fixed.
    fn separate(&self, ground: &Ground, levels: &mut [Vec<f64>]) -> Vec<Vec<f64>> {
        let mut offsets = vec![vec![]; self.chains.len()];
        for (c, passes) in self.passes.iter().enumerate() {
            if self.sign(c) > 0. || self.reference(c).is_none() { continue; }
            let lower = &self.chains[c];
            for pass in passes {
                let Some(o) = pass.line.checked_sub(self.net.roads.len()) else { continue };
                if self.sign(o) > 0. || self.reference(o).is_none() { continue; }
                let upper = &self.chains[o];
                let station = geom::project(&upper.line, pass.at).0;
                let gap = self.clearance(c) + interpolate(&lower.stations, &levels[c], pass.station)
                    - interpolate(&upper.stations, &levels[o], station);
                if gap < GRADE * RISE { continue; }
                // A crossing can affect only stations whose units all
                // include both the crossing and its immediate approaches.
                let reach = map_core::MARGIN - RISE - 2. * ROUND;
                let cover = self.bores[o].depth();
                let room = upper.line.iter().zip(&upper.stations).zip(&levels[o])
                    .filter(|((_, s), _)| (**s - station).abs() <= reach)
                    .map(|((&p, _), &h)| ground.floor(p) - cover - h).fold(gap / 2., f64::min).max(0.);
                for (i, at, half, dz) in [(o, station, pass.under, room), (c, pass.station, pass.half, room - gap)] {
                    let line = &self.chains[i];
                    let span = reach.min(at).min(line.stations.last().unwrap() - at);
                    let flat = (half + ROUND).min(span * 0.5);
                    if span <= 0. { continue; }
                    let limit = (span - flat) * GRADE;
                    offsets[i].resize(line.stations.len(), 0.);
                    for (&s, z) in line.stations.iter().zip(&mut offsets[i]) {
                        let factor = ((span - (s - at).abs()) / (span - flat)).clamp(0., 1.);
                        let step = factor * dz.clamp(-limit, limit);
                        if step.abs() > f64::abs(*z) { *z = step; }
                    }
                }
            }
        }
        for (line, offset) in levels.iter_mut().zip(&offsets) {
            for (z, dz) in line.iter_mut().zip(offset) { *z += dz; }
        }
        offsets
    }

    /// The height at each point of each chain.
    fn levels(&self, ground: &Ground, groups: &[grades::Group<'_>], joins: &[Vec<Gore>]) -> Vec<Vec<f64>> {
        let mut alone = self.solve(|c, ends, _| self.common(c, ends, ground, None, &[]), ground);
        let offsets = self.separate(ground, &mut alone);
        let mut common = self.solve(|c, ends, _| self.common(c, ends, ground, Some(&alone), &offsets[c]), ground);
        let mut levels = self.solve(|c, ends, levels| {
            if self.reference(c).is_none() { return self.level(c, ends, ground, levels, &common); }
            // A ramp can have a reference even when the motorway it
            // meets has a local clearance adjustment. Match that height
            // at the junction before blending both decks at the edge.
            let h = &common[c];
            if ends == [h[0], h[h.len() - 1]] { return h.clone(); }
            self.common(c, ends, ground, Some(&alone), &offsets[c])
        }, ground);
        let mut ceilings = vec![vec![]; common.len()];
        grades::crossings(self, ground, &mut common, &mut levels, &mut ceilings, false);
        // A second bridge needs to clear the first one after the first
        // has been raised over the street. Read the same fitted heights
        // for all the crossings, regardless of their order in the graph.
        if self.passes.iter().flatten().any(|p| p.line >= self.net.roads.len()) {
            for group in groups { group.fit(&mut common, &[], &ceilings); }
            grades::crossings(self, ground, &mut common, &mut levels, &mut ceilings, true);
            // Spread the final width and crossfall allowance over the
            // approaches of a local overpass, keeping every required height.
            for (c, heights) in levels.iter_mut().enumerate() {
                if self.sign(c) < 0. || self.reference(c).is_some() { continue; }
                if !self.passes[c].iter().any(|p| p.line.checked_sub(self.net.roads.len())
                    .is_some_and(|o| self.chains[o].highway(self.net))) { continue; }
                let stations = &self.chains[c].stations;
                let (at, z) = taut(stations.iter().copied().zip(heights.iter().copied()));
                for (&s, h) in stations.iter().zip(heights) { *h = h.max(interpolate(&at, &z, s)); }
            }
        }
        // A street may cross only the ramp axis under a shared deck.
        // Spread its clearance to the mainline before pinning the ramp
        // to that height. Do this for both the common and local profiles.
        let merged = joins.iter().any(|arms| !arms.is_empty());
        if merged {
            for group in groups { group.fit(&mut common, &[], &ceilings); }
        }
        let pinned_common = self.flush_all(joins, ground, &mut common);
        grades::fit(self, groups, &mut common, &pinned_common, &ceilings);
        let mut shared = vec![vec![]; self.chains.len()];
        for (((chain, levels), common), fixed) in self.chains.iter().zip(&mut levels).zip(common).zip(&mut shared) {
            // Use one blend weight at a fork, even for a narrow exit off a
            // wide carriageway. Between nodes allow for the whole road width.
            let reach = |node: u64| self.net.arms[&node].iter().map(|arm| {
                let road = &self.net.roads[arm.road];
                road.width / 2. + road.left.sidewalk.max(road.right.sidewalk) + EDGE
            }).fold(0., f64::max);
            for (&(r, forward), marks) in chain.roads.iter().zip(&chain.marks) {
                let road = &self.net.roads[r];
                let (a, b) = if forward { (road.from, road.to) } else { (road.to, road.from) };
                let (a, b) = (reach(a), reach(b));
                let last = marks[marks.len() - 1];
                let (start, end) = (marks[0].min(last), marks[0].max(last));
                let length = chain.stations[end] - chain.stations[start];
                // Blend the shared sample only once.
                for k in start + usize::from(start != 0)..=end {
                    let f = (chain.stations[k] - chain.stations[start]) / length;
                    let near = STEP + 2. + a + (b - a) * f;
                    let t = ((self.inputs.frame.side / 2. - chain.line[k].abs().max_element() - near) / BLEND).clamp(0., 1.);
                    if t == 0. { fixed.push(k); }
                    levels[k] = common[k] + (levels[k] - common[k]) * t * t * (3. - 2. * t);
                }
            }
        }
        if merged {
            for group in groups { group.fit(&mut levels, &shared, &ceilings); }
        }
        let pinned_local = self.flush_all(joins, ground, &mut levels);
        for (fixed, pinned) in shared.iter_mut().zip(pinned_local) { fixed.extend(pinned); }
        grades::fit(self, groups, &mut levels, &shared, &ceilings);
        levels
    }

    /// A ramp whose end merges onto another deck rides flush with that deck
    /// across their shared gore, then eases smoothly onto its own grade.
    /// Returns the stations pinned to the joined deck so grade fitting keeps
    /// them flush while respecting slope limits on the rest of the ramp.
    fn flush_all(&self, joins: &[Vec<Gore>], ground: &Ground, levels: &mut [Vec<f64>]) -> Vec<Vec<usize>> {
        let mut pinned_all = vec![vec![]; self.chains.len()];
        let mut left: Vec<usize> = (0..self.chains.len()).filter(|&c| !joins[c].is_empty()).collect();
        while !left.is_empty() {
            let place = left.iter().position(|&c| joins[c].iter().all(|&(_, o, _)| !left.contains(&o))).unwrap_or(0);
            let c = left.remove(place);
            let chain = &self.chains[c];
            let len = chain.line.len();
            if len < 2 { continue; }
            let sign = self.sign(c);
            if sign < 0. { continue; }
            for &(start, o, ref near) in &joins[c] {
                if levels[o].is_empty() { continue; }
                let other = &self.chains[o];
                let other_h = |p: P| interpolate(&other.stations, &levels[o], geom::project(&other.line, p).0);
                // A short ramp may share its whole deck. Its other end
                // still has to meet the ground at its own abutment.
                let far = if start { chain.to } else { chain.from };
                let limit = len - usize::from(self.heads.contains(&far));
                // The two chains share this node by construction. It lies
                // on the cut edge, where polygon rounding can put it on
                // opposite sides in neighbouring units. Require the next
                // station to be inside before pinning any of the ramp.
                let mut count = 1;
                while count < limit {
                    let k = if start { count } else { len - 1 - count };
                    if near.contains(chain.line[k]) { count += 1; } else { break; }
                }
                if count <= 1 { continue; }
                let nose = if start { count - 1 } else { len - count };
                let old_nose = levels[c][nose];
                let range = if start { 0..nose + 1 } else { nose..len };
                let pinned: Vec<f64> = range.clone().map(|k| other_h(chain.line[k])).collect();
                levels[c][range.clone()].copy_from_slice(&pinned);
                pinned_all[c].extend(range);
                let delta = levels[c][nose] - old_nose;
                if delta.abs() < 1e-4 { continue; }
                let avail = if start { chain.stations[len - 1] - chain.stations[nose] } else { chain.stations[nose] };
                let reach = avail.min(28. * self.net.frame.metre(chain.line[nose]));
                if reach < 1e-6 { continue; }
                let tail = if start { nose + 1..len } else { 0..nose };
                for k in tail {
                    let d = (chain.stations[k] - chain.stations[nose]).abs();
                    if d >= reach { continue; }
                    let t = (d / reach).clamp(0., 1.);
                    let w = 1. - t * t * (3. - 2. * t);
                    let old = levels[c][k];
                    let mut next = old + delta * w;
                    if sign > 0. && delta < 0. {
                        next = next.max((ground.floor(chain.line[k]) + 0.05).min(old));
                    }
                    levels[c][k] = next;
                }
            }
        }
        pinned_all
    }

    /// Profiles by `level`, given a chain and the heights at its ends. A
    /// deck's end on another deck takes that one's height.
    fn solve(&self, level: impl Fn(usize, [f64; 2], &[Vec<f64>]) -> Vec<f64>, ground: &Ground) -> Vec<Vec<f64>> {
        let mut levels: Vec<Vec<f64>> = vec![vec![]; self.chains.len()];
        let mut on: BTreeMap<u64, f64> = BTreeMap::new();
        let mut left: Vec<usize> = (0..self.chains.len()).collect();
        // A branch shares the mainline height at its junction, even
        // when the branch was mapped first and has the lower way id.
        left.sort_by_key(|&c| match self.reference(c) {
            Some(_) => u8::from(self.net.roads[self.chains[c].roads[0].0].class.ends_with("_link")),
            None => 2,
        });
        while !left.is_empty() {
            let inner = |c: usize, node: u64| {
                let chain = &self.chains[c];
                chain.roads.iter().skip(1).any(|&(r, f)| node == if f { self.net.roads[r].from } else { self.net.roads[r].to })
            };
            let ready = |c: usize| [self.chains[c].from, self.chains[c].to].iter().all(|n| {
                self.heads.contains(n) || on.contains_key(n) || !left.iter().any(|&o| o != c && inner(o, *n))
            });
            let place = left.iter().position(|&c| ready(c)).unwrap_or(0);
            let c = left.remove(place);
            let chain = &self.chains[c];
            let reference = self.reference(c);
            let end = |i: usize, node: u64, p: P| {
                // Only a portal or abutment meets the ground. At a way
                // split or beyond the grid use the span's known grade.
                if self.heads.contains(&node) {
                    if on_grid(ground, p) { return ground.floor(p); }
                } else if let Some(&height) = on.get(&node) { return height; }
                reference.map_or_else(|| ground.floor(p), |h| h[i])
            };
            let mut ends = [end(0, chain.from, chain.line[0]), end(1, chain.to, chain.line[chain.line.len() - 1])];
            if reference.is_none() && self.sign(c) < 0. {
                // A garage's far end is as deep as its entrance.
                let blind = [chain.from, chain.to].map(|n| self.net.arms[&n].len() == 1);
                for (i, p) in [(0, chain.line[0]), (1, chain.line[chain.line.len() - 1])] {
                    if blind[i] && !blind[1 - i] { ends[i] = ends[1 - i].min(ground.floor(p) - self.bores[c].depth()); }
                }
            }
            levels[c] = level(c, ends, &levels);
            for (&(r, _), marks) in chain.roads.iter().zip(&chain.marks) {
                let road = &self.net.roads[r];
                on.entry(road.from).or_insert(levels[c][marks[0]]);
                on.entry(road.to).or_insert(levels[c][marks[marks.len() - 1]]);
            }
        }
        levels
    }

    fn sign(&self, c: usize) -> f64 {
        if self.net.roads[self.chains[c].roads[0].0].structure == Structure::Tunnel { -1. } else { 1. }
    }

    fn reference(&self, c: usize) -> Option<[f64; 2]> {
        let chain = &self.chains[c];
        let h = &self.inputs.deck_heights;
        if h.is_empty() { return None; }
        let kind = self.net.roads[chain.roads[0].0].structure;
        let ends = [*h.get(&(kind, chain.from))?, *h.get(&(kind, chain.to))?];
        chain.roads.iter().all(|&(i, _)| matches!(tags::kind(&self.net.roads[i].class), "motorway" | "trunk")).then_some(ends)
    }

    /// Where the ground has to give way. Only looks at the ends of decks and
    /// what passes near them, so that it is the same in every unit.
    fn wants(&self, ground: &Ground) -> Vec<Want> {
        let mut wants = vec![];
        for (c, (chain, passes)) in self.chains.iter().zip(&self.passes).enumerate() {
            let cover = self.bores[c].depth();
            let n = chain.stations[chain.stations.len() - 1];
            let tunnel = self.net.roads[chain.roads[0].0].structure == Structure::Tunnel;
            let sign = if tunnel { -1. } else { 1. };
            let ends = [(chain.from, chain.line[0]), (chain.to, chain.line[chain.line.len() - 1])];
            let [a, b] = ends.map(|e| ground.floor(e.1) * sign);
            let mut portals = [(0f64, 0f64); 2];
            for pass in passes.iter().filter(|p| p.line < self.net.roads.len()) {
                let m = self.net.frame.metre(pass.at);
                let away = [pass.station, n - pass.station].map(|d| d / m);
                let near = [0, 1].map(|i| self.heads.contains(&ends[i].0) && away[i] < RISE);
                if near == [false; 2] { continue; }
                let mut room = (0..2).filter(|&i| near[i]).map(|i| [a, b][i] + GRADE * (away[i] - pass.half / m).max(0.)).fold(f64::INFINITY, f64::min);
                // Ends that differ make a short deck steep anyway.
                if n < 2. * RISE * m { room = room.max(a + (b - a) * pass.station / n); }
                let road = &self.net.roads[pass.line];
                let under = pass.under.min(24. * m);
                // A sloping road reaches the edge of a wide, skew crossing
                // well before the centreline. Clear both edges.
                let reach = road.width / 2. + road.left.sidewalk.max(road.right.sidewalk) + EDGE;
                let separate = ends.iter().all(|e| geom::project(&road.line, e.1).1 > reach);
                let underpass = tunnel && separate && matches!(road.class.as_str(), "motorway" | "motorway_link" | "trunk" | "trunk_link");
                let surface = ground.floor(pass.at);
                let mut below = surface;
                if !tunnel || underpass {
                    let s = geom::project(&road.line, pass.at).0;
                    let last = geom::length(&road.line);
                    for x in [s - under, s + under] {
                        if let Some((p, _)) = geom::at(&road.line, x.clamp(0., last)) {
                            below = if tunnel { below.min(ground.floor(p)) } else { below.max(ground.floor(p)) };
                        }
                    }
                }
                if underpass {
                    // A motorway in a cut can already be well below the
                    // hillside. Allow the descent to its floor as well as
                    // the thickness of the bore, separately at each mouth.
                    let cutting = (ground.at(pass.at) - surface).max(0.);
                    for i in 0..2 {
                        if !near[i] { continue; }
                        let slope = GRADE * (away[i] - pass.half / m).max(0.);
                        let short = cover - below - [a, b][i] - slope;
                        if short < 0.3 { continue; }
                        portals[i] = (portals[i].0.max(short.min(cutting + cover)), portals[i].1.max(short));
                    }
                    continue;
                }
                let short = below * sign + if tunnel { cover } else { CLEAR } - room;
                if short < 0.3 { continue; }
                // The grid can't hold a cut right beside a road that stays up.
                let depth = short.min(((away[0].min(away[1]) - pass.half / m) * 0.6).max(0.));
                if tunnel {
                    for i in 0..2 {
                        if near[i] { portals[i] = (portals[i].0.max(depth.min(cover)), portals[i].1.max(short)); }
                    }
                } else {
                    // A cut with its own walls and floor can go all the way
                    // down, even a metre from the abutment. Keep the gentler
                    // slope where either end would sit inside that cut.
                    let depth = if separate { short } else { depth };
                    let flat = ROUND + under / m;
                    wants.push(Want { at: pass.at, depth: depth.min(CLEAR), short, flat, what: "bridge", road: Some(pass.line), node: 0 });
                }
            }
            // Its road is as deep where it begins: what leads down is the ramp
            // before it, as long as that has room.
            if tunnel {
                for (i, portal) in portals.iter_mut().enumerate() {
                    if !self.heads.contains(&ends[i].0) { continue; }
                    let m = self.net.frame.metre(ends[i].1);
                    let above = [4., 6., 8., 10.].iter().filter(|d| **d < n / m).filter_map(|d| {
                        self.inputs.terrain.at(geom::at(&chain.line, if i == 0 { d * m } else { n - d * m })?.0)
                    }).fold(f64::NEG_INFINITY, f64::max);
                    let short = cover - (above - ground.floor(ends[i].1));
                    if !short.is_finite() || short < 0.3 { continue; }
                    let node = ends[i].0;
                    // A service spur can split a continuous bore a few metres
                    // from its mouth. Its length says nothing about how far
                    // the motorway has had to descend before the portal.
                    let depth = if self.inside_bore(node) {
                        short
                    } else {
                        short.min(RAMP * (self.ramp(node) - LANDING).max(0.))
                    };
                    *portal = (portal.0.max(depth.min(cover)), portal.1.max(short));
                }
            }
            for ((node, at), (depth, short)) in ends.into_iter().zip(portals) {
                if short > 0. { wants.push(Want { at, depth, short, flat: LANDING, what: "tunnel", road: None, node }); }
            }
        }
        wants
    }

    fn inside_bore(&self, node: u64) -> bool {
        let mut bores = 0;
        for arm in &self.net.arms[&node] {
            let road = &self.net.roads[arm.road];
            match road.structure {
                Structure::Ground if road.class != "service" => return false,
                Structure::Tunnel if matches!(road.class.as_str(), "motorway" | "trunk") => bores += 1,
                _ => {}
            }
        }
        bores >= 2
    }

    /// Metres of road before a tunnel that nothing else joins, as far as a ramp
    /// can need them.
    fn ramp(&self, mut node: u64) -> f64 {
        let roads = &self.net.roads;
        let mut far = 0.;
        let mut last = None;
        while far < LONGEST {
            let arms: Vec<&Arm> = self.net.arms[&node].iter().filter(|a| Some(a.road) != last && (last.is_some() || roads[a.road].structure == Structure::Ground)).collect();
            let [arm] = arms[..] else { break };
            let road = &roads[arm.road];
            if road.structure != Structure::Ground { break; }
            far += geom::length(&road.line) / self.net.frame.metre(road.line[0]);
            (node, last) = (if arm.start { road.to } else { road.from }, Some(arm.road));
        }
        far.min(LONGEST)
    }

    /// The way along a deck from a place on the `i`th of its roads, `left`
    /// metres before that road's end: how far to its end and the terrain
    /// there. Farther than `FOLLOW` nobody knows what a node connects.
    fn end(&self, c: usize, i: usize, mut left: f64, onward: bool) -> (f64, f64) {
        let terrain = |p: P| self.inputs.terrain.at(p).unwrap_or(0.);
        let roads = &self.net.roads;
        let (mut road, along) = self.chains[c].roads[i];
        let mut forward = along == onward;
        loop {
            let line = &roads[road].line;
            if left > FAR {
                let back = left - FAR;
                let station = if forward { geom::length(line) - back } else { back };
                return (FAR, geom::at(line, station).map_or(0., |p| terrain(p.0)));
            }
            let (node, p) = if forward { (roads[road].to, line[line.len() - 1]) } else { (roads[road].from, line[0]) };
            let arm = if left < FOLLOW {
                self.next.get(&(road, !forward)).copied()
            } else {
                self.net.arms[&node].iter().find(|a| roads[a.road].id == roads[road].id && a.road != road).copied()
            };
            let Some(arm) = arm else { return (left, terrain(p)) };
            (road, forward) = (arm.road, arm.start);
            left += geom::length(&roads[road].line);
        }
    }

    /// A profile that depends on nothing farther than the margin.
    fn common(&self, c: usize, ends: [f64; 2], ground: &Ground, decks: Option<&[Vec<f64>]>, offset: &[f64]) -> Vec<f64> {
        let chain = &self.chains[c];
        let sign = self.sign(c);
        let n = chain.stations[chain.stations.len() - 1];
        let terrain = |p: P| self.inputs.terrain.at(p).unwrap_or(0.);
        // Every unit touching a short span sees both ends, even if the
        // local search would stop at an intermediate way split. Use the
        // actual junction levels. The terrain at that split can be the
        // bottom of a valley or the hillside above an underground exit.
        let reference = if n <= map_core::MARGIN
            && chain.roads.iter().all(|&(i, _)| matches!(tags::kind(&self.net.roads[i].class), "motorway" | "trunk")) {
            Some(ends)
        } else { self.reference(c) };
        let at = reference.unwrap_or_else(|| [terrain(chain.line[0]), terrain(chain.line[chain.line.len() - 1])]);
        let off = [ends[0] - at[0], ends[1] - at[1]];
        // Blend local cuts into the grade between actual ends. At
        // mid-span the terrain may be far above or below the road.
        let blend = if reference.is_some() { 2. * RISE } else { RISE };
        let fade = |d: f64| { let t = (d / blend.min(n)).min(1.); 1. - t * t * (3. - 2. * t) };
        let mut base = vec![0.; chain.line.len()];
        for (i, marks) in chain.marks.iter().enumerate() {
            let (first, last) = (marks[0].min(marks[marks.len() - 1]), marks[0].max(marks[marks.len() - 1]));
            for (&s, base) in chain.stations[first..=last].iter().zip(&mut base[first..=last]) {
                let ((back, a), (ahead, b)) = if let Some([a, b]) = reference {
                    ((s, a), (n - s, b))
                } else {
                    (self.end(c, i, s - chain.stations[first], false), self.end(c, i, chain.stations[last] - s, true))
                };
                let whole = (back + ahead).max(1e-6);
                *base = sign * ((a * ahead + b * back) / whole + off[0] * fade(s) + off[1] * fade(n - s));
            }
        }
        for (z, dz) in base.iter_mut().zip(offset) { *z += sign * dz; }
        // Humps over what is in the way.
        let mut humps: Vec<(f64, f64, f64)> = vec![];
        let mut need = |s: f64, half: f64, height: f64| {
            let free = s.min(n - s);
            let rise = (height - interpolate(&chain.stations, &base, s)).min(GRADE * free);
            if rise > 0. { humps.push((s, half, rise)); }
        };
        let mut ridges = self.ridges(c, reference);
        self.clear_terrain(c, ground, ridges.as_mut(), &mut need);
        for pass in &self.passes[c] {
            match pass.line.checked_sub(self.net.roads.len()) {
                None => need(pass.station, pass.half + ROUND, ground.floor(pass.at) * sign + if sign < 0. { self.bores[c].depth() } else { CLEAR }),
                Some(o) => if let Some(decks) = decks {
                    let line = &self.chains[o];
                    need(pass.station, pass.half + ROUND, sign * interpolate(&line.stations, &decks[o], geom::project(&line.line, pass.at).0) + self.clearance(c));
                }
            }
        }
        humps.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut risen: Vec<f64> = chain.stations.iter().zip(&base).map(|(&s, base)| {
            let from = humps.partition_point(|h| h.0 < s - 2. * RISE);
            base + humps[from..].iter().take_while(|h| h.0 < s + 2. * RISE).map(|&(at, half, rise)| {
                let free = if s < at { at } else { n - at };
                let half = half.min(free / 2.);
                // A wide crossing leaves less room for the climb. Limit the
                // rise at every sample, including the approach to the plateau.
                let hump = rise * (1. - ((s - at).abs() - half).max(0.) / RISE.min(free - half).max(1e-6)).max(0.);
                hump.min(GRADE * s.min(n - s))
            }).fold(0., f64::max)
        }).collect();
        if let Some(ridges) = ridges { ridges.raise(&base, &mut risen, fade); }
        rounded(&chain.stations, &chain.stations, &risen).map(|h| sign * h).collect()
    }

    /// The best profile, from end to end.
    fn level(&self, c: usize, ends: [f64; 2], ground: &Ground, levels: &[Vec<f64>], common: &[Vec<f64>]) -> Vec<f64> {
        let chain = &self.chains[c];
        let n = chain.stations[chain.stations.len() - 1];
        let tunnel = self.net.roads[chain.roads[0].0].structure == Structure::Tunnel;
        // A tunnel is a bridge upside down.
        let sign = if tunnel { -1. } else { 1. };
        let [a, b] = ends.map(|h| h * sign);
        // As high as the grade allows. Between ends that are steep already
        // there is still some play.
        let grade = GRADE.max((b - a).abs() / n + 0.04);
        let limit = |s: f64| (a + grade * s).min(b + grade * (n - s));
        let mut points = vec![(0., a), (n, b)];
        let mut need = |s: f64, half: f64, height: f64| {
            for s in [s - half - ROUND, s - half, s, s + half, s + half + ROUND] {
                if s > 0. && s < n { points.push((s, height.min(limit(s)))); }
            }
        };
        self.clear_terrain(c, ground, None, &mut need);
        for pass in &self.passes[c] {
            let other = match pass.line.checked_sub(self.net.roads.len()) {
                None => ground.floor(pass.at),
                Some(o) => {
                    let line = &self.chains[o];
                    // Highway bridges are fitted together below. A local
                    // crest on a lower ramp may still have to come down
                    // under another bridge. Don't inherit it by way order.
                    let stack = !tunnel && (chain.highway(self.net) || line.highway(self.net));
                    let heights = if stack || levels[o].is_empty() { &common[o] } else { &levels[o] };
                    let z = interpolate(&line.stations, heights, geom::project(&line.line, pass.at).0);
                    // A climbing bridge can already clear the crossing.
                    // Extending the same height a rounding radius before
                    // it would force a hump on the approach.
                    if !tunnel && line.highway(self.net) {
                        let straight = |s: f64| a + (b - a) * (s / n).clamp(0., 1.);
                        if straight(pass.station - pass.half).min(straight(pass.station + pass.half)) >= z + CLEAR { continue; }
                    }
                    z
                }
            };
            let height = other * sign + if tunnel && pass.line < self.net.roads.len() { self.bores[c].depth() } else { self.clearance(c) };
            need(pass.station, pass.half, height);
        }
        // The string pulled tight over all of it, its kinks rounded.
        points.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.total_cmp(&q.1)));
        let (at, height) = taut(points);
        rounded(&chain.stations, &at, &height).map(|h| sign * h).collect()
    }

    /// Decks side by side, as those of a dual carriageway, don't overlap.
    /// Asphalt comes before another deck's edge.
    fn part(&self, levels: &[Vec<f64>], shapes: &mut [[Shape; 2]]) {
        const OVERLAP: f64 = 0.02;
        let height = |c: usize, p: P| interpolate(&self.chains[c].stations, &levels[c], geom::project(&self.chains[c].line, p).0);
        for c in 1..shapes.len() {
            for o in 0..c {
                let shared = shapes[c][0].and(&shapes[o][0]);
                let level = Shape(shared.0.into_iter().filter(|s| {
                    // A shared end was already partitioned by shapes().
                    // Cutting a sub-millimetre remnant again can generate
                    // a full-height return across the mouth.
                    let [lo, hi] = s.bounds();
                    if self.sign(c) != self.sign(o) && s.area() < 0.001 * lo.distance(hi) { return false; }
                    let p = s.centroid();
                    let difference = height(c, p) - height(o, p);
                    let gap = difference.abs();
                    if gap < 1.5 { return true; }
                    // In neighbouring bores even a wall starting a few
                    // metres higher can cut through the other bore. Keep
                    // the outlines independent at crossings and where
                    // the lower roof fits entirely under the upper road.
                    let lower = if difference < 0. { c } else { o };
                    if self.sign(c) > 0. || self.sign(o) > 0. || gap >= self.bores[lower].depth() { return false; }
                    let outside = |i: usize| {
                        let chain = &self.chains[i];
                        let (x, d) = geom::project(&chain.line, p);
                        let k = chain.stations.partition_point(|&t| t < x).saturating_sub(1).min(chain.line.len() - 2);
                        let road = &self.net.roads[chain.road_at(k)];
                        if d < road.width * 0.3 { return None; }
                        Some(((chain.line[k + 1] - chain.line[k]).normalize_or_zero(), road.oneway))
                    };
                    let (Some((a, first)), Some((b, second))) = (outside(c), outside(o)) else { return false };
                    // A two-way bore can run beside one motorway tube.
                    // Partition their verges only if there is a clear
                    // strip between the carriageways, never a crossing.
                    a.dot(b).abs() > 0.94 && (first && second || shapes[c][1].and(&shapes[o][1]).is_empty())
                }).collect());
                if level.is_empty() { continue; }
                let kept = shapes[c][1].minus(&shapes[o][1]);
                let mut mine = level.and(&kept);
                let bores = self.sign(c) < 0. && self.sign(o) < 0.;
                if bores {
                    // Each has as much room beside its lanes as the other: what
                    // is nearer to its own.
                    let [lo, hi] = level.bounds();
                    let around = Shape::from(Polygon::rectangle([lo - 4., hi + 4.]));
                    let [a, b] = [&kept, &shapes[o][1]].map(|s| s.and(&around));
                    for near in [0.2, 0.4, 0.6, 0.8, 1., 1.2] { mine = mine.or(&level.and(&a.buffer(near)).minus(&b.buffer(near))); }
                }
                // A hair left at an edge would be a wall in a tunnel.
                // Confine that extra clearance to the verge. Cutting into
                // retained asphalt leaves a second wall inside the lane.
                let clean = |s: Shape, pavement: &Shape| if bores { s.buffer(OVERLAP).minus(pavement) } else { s };
                let theirs = clean(level.minus(&mine), &kept).minus(&mine);
                let apart = |p: P| (height(c, p) - height(o, p)).abs();
                if self.sign(c) > 0. && self.sign(o) > 0. {
                    // Asphalt without its slab is cut off with the outline, so
                    // where a lane keeps a level of its own both have to stay.
                    let own = self.own_level(c, &theirs, apart).and(&shapes[c][1]);
                    let lost = if own.is_empty() { theirs } else { theirs.minus(&own) };
                    shapes[c] = [shapes[c][0].minus(&lost), shapes[c][1].minus(&lost)];
                } else {
                    let flush = Shape(theirs.0.iter().filter(|s| apart(s.centroid()) < FLUSH).cloned().collect());
                    shapes[c] = [shapes[c][0].minus(&theirs), shapes[c][1].minus(&flush)];
                }
                shapes[o][0] = shapes[o][0].minus(&clean(mine, &shapes[o][1]));
            }
        }
        // At a shallow tunnel fork the two buffered verges can leave
        // pinholes beside the asphalt. Each would become a floor-to-roof
        // wall. Seal only small holes about twice the overlap in width.
        // Outside rings have positive signed area.
        for (i, [outline, _]) in shapes.iter_mut().enumerate() {
            if self.sign(i) > 0. { continue; }
            for polygon in &mut outline.0 {
                if polygon.rings.len() <= 1 { continue; }
                polygon.rings.retain(|ring| {
                    let hole = -geom::ring_area(ring);
                    if hole <= 0. || hole > 0.1 { return true; }
                    let perimeter = geom::length(ring) + ring[0].distance(ring[ring.len() - 1]);
                    hole > OVERLAP * perimeter
                });
            }
        }
    }

    /// Bridges side by side are one structure if the map says so, or if hardly
    /// anything is between them: what is left there becomes part of a deck.
    fn join(&self, levels: &[Vec<f64>], shapes: &mut [[Shape; 2]]) {
        let mapped = bridge_areas(self.inputs);
        let bridges: Vec<usize> = (0..shapes.len()).filter(|&c| self.sign(c) > 0.).collect();
        let height = |c: usize, p: P| interpolate(&self.chains[c].stations, &levels[c], geom::project(&self.chains[c].line, p).0);
        // Not beyond a deck's ends, where the ground takes over.
        let along = |c: usize| geom::stroke(&self.chains[c].line, 60., geom::Cap::Butt);
        for (k, &c) in bridges.iter().enumerate() {
            let [lo, hi] = shapes[c][0].bounds();
            let near: Vec<usize> = bridges.iter().copied().filter(|&o| o != c && geom::overlaps(shapes[o][0].bounds(), [lo - 30., hi + 30.])).collect();
            let level = |o: usize, p: P| (height(o, p) - height(c, p)).abs() < 1.5;
            let mut slots = vec![];
            for &o in near.iter().filter(|o| bridges[..k].contains(o)) {
                let both = shapes[c][0].or(&shapes[o][0]);
                slots.extend(both.close(SLOT).minus(&both).0.into_iter().filter(|p| level(o, p.centroid())));
            }
            let mut more = vec![];
            let line = &self.chains[c].line;
            for area in mapped.iter().filter(|a| geom::overlaps(a.bounds(), [lo, hi])) {
                if let Some(whole) = mapped_bridge(line, area) { more.extend(whole.0); }
            }
            if more.is_empty() && slots.is_empty() { continue; }
            let taken = Shape::union(near.iter().flat_map(|&o| shapes[o][0].0.iter().cloned()));
            let mut part = Shape::union(more).and(&along(c)).minus(&shapes[c][0]).minus(&taken);
            // Each piece to the nearest deck, the first of two as near.
            part.0.retain(|p| {
                let q = p.centroid();
                let off = |c: usize| geom::project(&self.chains[c].line, q).1;
                !near.iter().any(|&o| level(o, q) && off(o) < off(c) - 0.01) && p.area() > 0.05
            });
            // Each narrow slot is visited only by the later deck. A nearer
            // neighbour has already had its turn and cannot claim it.
            if !slots.is_empty() {
                let fill = Shape::union(slots).and(&along(c)).minus(&taken);
                part = part.or(&fill);
            }
            shapes[c][0] = shapes[c][0].or(&part);
        }
    }

    /// The survey commonly ends a few metres onto each bank of a bridge.
    /// Its road axis need not bisect the pavement (a merging lane or a
    /// shoulder can occupy a whole extra lane on one side). Carry each
    /// measured edge separately across a short, uninterrupted span.
    fn surveyed(&self, chain: &Chain, kerbs: &[([P; 2], &Polygon)], walks: &[([P; 2], &Polygon)]) -> Option<[Shape; 2]> {
        let road = &self.net.roads[chain.roads[0].0];
        let length = *chain.stations.last()?;
        let m = self.net.frame.metre(chain.line[0]);
        if kerbs.is_empty() || road.structure != Structure::Bridge || road.class.ends_with("_link")
            || !(12. ..=160.).contains(&(length / m)) || !self.heads.contains(&chain.from) || !self.heads.contains(&chain.to)
            || chain.roads.iter().any(|&(i, _)| {
                let r = &self.net.roads[i];
                r.width_evidence != map_core::Evidence::Inferred || r.class != road.class || r.lanes != road.lanes
                    || (r.width - road.width).abs() > 0.25 * m
            }) { return None; }
        let width = road.width / m;
        let axis = (*chain.line.last()? - chain.line[0]).normalize_or_zero();
        if chain.line.windows(2).any(|w| (w[1] - w[0]).normalize_or_zero().dot(axis) < 0.9) { return None; }
        let measure = |s| {
            let (p, along) = geom::at(&chain.line, s)?;
            let sides = crate::graph::clearance(kerbs, p, along, m)?;
            let total = sides[0] + sides[1];
            (total >= 0.78 * width && total <= width + 4.5 && sides.iter().all(|&w| w >= 0.28 * width)).then_some(sides)
        };
        // Both banks must confirm the section. Reject flares and crossings
        // under the span that only coincide with an end at one station.
        let end = |start: bool| {
            let at = |d| measure(if start { d * m } else { length - d * m });
            let (a, b) = (at(0.5)?, at(2.5)?);
            (0..2).all(|k| (a[k] - b[k]).abs() < 1.).then_some(a)
        };
        let (a, b) = (end(true)?, end(false)?);
        if (0..2).any(|k| (a[k] - b[k]).abs() > 2.) { return None; }
        // Only carry a surveyed footway if it abuts the same kerb at both ends.
        let footway = |s, sides: [f64; 2], k: usize| {
            let (p, along) = geom::at(&chain.line, s)?;
            let sign = if k == 0 { -1. } else { 1. };
            let probe = p + along.perp() * (sides[k] + 0.2) * sign * m;
            let widths = crate::graph::clearance(walks, probe, along, m)?;
            (widths[1 - k] < 0.4 && widths[k] < 5.).then_some((widths[k] + 0.2) * m)
        };
        let margin = [0, 1].map(|k| {
            let tagged = if (k == 0) == chain.roads[0].1 { road.right.sidewalk } else { road.left.sidewalk };
            footway(0.5 * m, a, k).zip(footway(length - 0.5 * m, b, k))
                .map_or(tagged + EDGE, |(start, end)| (start + end) / 2.)
        });
        let normals = geom::offset(&chain.line, 1.);
        if normals.len() != chain.line.len() { return None; }
        let normals = normals.as_slice();
        let ribbon = |extra: [f64; 2]| {
            let side = |k: usize| chain.line.iter().enumerate().map(move |(i, &p)| {
                let width = (a[k] + (b[k] - a[k]) * chain.stations[i] / length) * m + extra[k];
                p + (normals[i] - p) * if k == 0 { -width } else { width }
            });
            Shape::from(Polygon::new(vec![side(0).chain(side(1).rev()).collect()]))
        };
        Some([ribbon(margin), ribbon([0.; 2])])
    }

    /// Outline and asphalt of each deck, plus each joined end's shared gore
    /// where one deck yields to the deck it merges with.
    fn shapes(&self) -> (Vec<[Shape; 2]>, Vec<Vec<Gore>>) {
        let kerbs = crate::graph::surveyed_kerbs(self.inputs, "road");
        let walks = crate::graph::surveyed_kerbs(self.inputs, "walk");
        let shoulders = crate::surfaces::shoulders(self.inputs);
        let whole: Vec<[Shape; 2]> = self.chains.iter().zip(&self.bores).map(|(chain, bore)| {
            if let Some(measured) = self.surveyed(chain, &kerbs, &walks) { return measured; }
            let mut all = [vec![], vec![]];
            // The way it runs, then what is beside it on the left and right.
            let runs: Vec<_> = chain.roads.iter().map(|&(r, forward)| {
                let road = &self.net.roads[r];
                // Never a wall right beside a lane.
                let least = if road.structure == Structure::Tunnel && bore.inside > Bore::SERVICE.inside { Bore::WALK * self.net.frame.metre(road.line[0]) } else { 0. };
                let asphalt = shoulders(road).unwrap_or_default().map(|w| road.width / 2. + w);
                let outer = [0, 1].map(|i| asphalt[i] + [&road.left, &road.right][i].sidewalk.max(least) + EDGE);
                if forward { (road.line.clone(), outer, asphalt) } else {
                    (road.line.iter().rev().copied().collect(), [outer[1], outer[0]], [asphalt[1], asphalt[0]])
                }
            }).collect();
            let mut add = |line: &[P], outer: [f64; 2], asphalt: [f64; 2]| {
                all[0].extend(band(line, outer[0], outer[1]).0);
                all[1].extend(band(line, asphalt[0], asphalt[1]).0);
            };
            for (line, outer, asphalt) in &runs { add(line, *outer, *asphalt); }
            if self.net.roads[chain.roads[0].0].structure == Structure::Bridge {
                for node in [chain.from, chain.to] {
                    if let Some((bend, half)) = self.portal_corner(node) {
                        add(&bend, [half + EDGE; 2], [half; 2]);
                    }
                }
            }
            // Two that meet in a bend leave a gap outside of it.
            for w in runs.windows(2) {
                let [(a, wide, first), (b, other, second)] = w else { continue };
                add(&[a[a.len() - 2], b[0], b[1]], [0, 1].map(|i| wide[i].min(other[i])), [0, 1].map(|i| first[i].min(second[i])));
            }
            all.map(Shape::union)
        }).collect();
        let mut out = whole.clone();
        let mut joins: Vec<Vec<Gore>> = vec![vec![]; self.chains.len()];
        for (c, chain) in self.chains.iter().enumerate() {
            for (start, node, at) in [(true, chain.from, chain.line[0]), (false, chain.to, chain.line[chain.line.len() - 1])] {
                if self.heads.contains(&node) { continue; }
                for (o, other) in self.chains.iter().enumerate() {
                    let inner = other.roads.iter().any(|&(r, _)| [self.net.roads[r].from, self.net.roads[r].to].contains(&node));
                    if o == c || !inner { continue; }
                    // Keep a tunnel end square when it opens onto a
                    // skew bridge. The bridge takes the bevel, otherwise
                    // the tunnel lining follows it right across a lane.
                    if other.from == node || other.to == node {
                        let (mine, theirs) = (self.sign(c), self.sign(o));
                        if mine < theirs || mine == theirs && o > c { continue; }
                    }
                    let near = Shape(whole[c][0].and(&whole[o][0]).0.into_iter().filter(|p| {
                        // A wide mouth can have both corners far from the
                        // node, with the node right on its rounded edge.
                        let ring = &p.rings[0];
                        p.contains(at) || ring.iter().enumerate().any(|(i, &a)| {
                            a.distance(at) < 6. || geom::project(&[a, ring[(i + 1) % ring.len()]], at).1 < 0.001
                        })
                    }).collect());
                    if !near.is_empty() {
                        // Split the overlap before cutting either ramp surface.
                        // Keep the original gore for pinning the shared grade.
                        let cut = self.ramp_tail(chain, start, other, &near).map(|tail| {
                            let keep = near.and(&tail);
                            for surface in &mut out[o] { *surface = surface.minus(&keep); }
                            near.minus(&tail)
                        });
                        let mouth = cut.as_ref().unwrap_or(&near);
                        for surface in &mut out[c] { *surface = surface.minus(mouth); }
                        // The mouth has no parapet.
                        out[o][1] = out[o][1].or(&whole[c][1].and(mouth));
                        joins[c].push((start, o, near));
                    }
                }
            }
        }
        (out, joins)
    }
}

impl Chain {
    fn crosses_itself(net: &Network, roads: &[(usize, bool)]) -> bool {
        let first = &net.roads[roads[0].0];
        if first.structure != Structure::Bridge || roads.iter().all(|&(r, _)| net.roads[r].layer == first.layer) {
            return false;
        }
        let index = Index::new(roads.iter().map(|&(r, _)| net.roads[r].line.as_slice()));
        for (i, &(r, _)) in roads.iter().enumerate() {
            let a = &net.roads[r];
            for w in a.line.windows(2) {
                for (j, k) in index.segments(geom::bounds(w)) {
                    let b = &net.roads[roads[j].0];
                    if j >= i || b.layer == a.layer { continue; }
                    let Some((t, _)) = cross([w[0], w[1]], [b.line[k], b.line[k + 1]]) else { continue };
                    if !joined_at(a, b, w[0].lerp(w[1], t)) { return true; }
                }
            }
        }
        false
    }

    fn sample(&self, s: f64) -> usize {
        self.stations.partition_point(|&x| x < s - 1e-6)
    }

    /// Refine the profile without moving any original road vertex.
    fn add_stations(&mut self, extra: impl Iterator<Item = f64>) {
        let mut points: Vec<_> = self.stations.iter().copied().zip(self.line.iter().copied()).collect();
        for s in extra {
            let k = self.sample(s);
            if k == 0 || k == self.stations.len() || self.stations[k] <= s + 1e-6 { continue; }
            let a = self.stations[k - 1];
            let t = (s - a) / (self.stations[k] - a);
            points.push((s, self.line[k - 1].lerp(self.line[k], t)));
        }
        points.sort_by(|a, b| a.0.total_cmp(&b.0));
        points.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-6);
        let old = std::mem::take(&mut self.stations);
        (self.stations, self.line) = points.into_iter().unzip();
        let remap: Vec<_> = old.into_iter().map(|s| self.sample(s)).collect();
        for k in self.marks.iter_mut().flatten() { *k = remap[*k]; }
    }

    fn run_at(&self, segment: usize) -> usize {
        self.marks.partition_point(|m| m[0].max(m[m.len() - 1]) <= segment)
    }

    /// Road carrying the segment between two consecutive samples.
    fn road_at(&self, segment: usize) -> usize {
        self.roads[self.run_at(segment)].0
    }

    fn new(net: &Network, roads: Vec<(usize, bool)>) -> Self {
        let end = |&(r, forward): &(usize, bool), last: bool| if forward == last { net.roads[r].to } else { net.roads[r].from };
        let mut line: Vec<P> = vec![];
        let mut marks = vec![];
        for &(r, forward) in &roads {
            let points = &net.roads[r].line;
            let mut mine = vec![0; points.len()];
            for k in 0..points.len() {
                let k = if forward { k } else { points.len() - 1 - k };
                let p = points[k];
                if let Some(&q) = line.last() {
                    let n = (q.distance(p) / (STEP * net.frame.metre(q.min(p)))).ceil() as usize;
                    line.extend((1..n).map(|i| q.lerp(p, i as f64 / n as f64)));
                }
                if line.last().is_none_or(|q| q.distance(p) > 1e-6) { line.push(p); }
                mine[k] = line.len() - 1;
            }
            marks.push(mine);
        }
        let mut stations = vec![0.];
        for w in line.windows(2) { stations.push(stations[stations.len() - 1] + w[0].distance(w[1])); }
        Self { from: end(&roads[0], false), to: end(&roads[roads.len() - 1], true), roads, line, stations, marks }
    }
}

/// The upper hull of points ordered by station.
fn taut(points: impl IntoIterator<Item = (f64, f64)>) -> (Vec<f64>, Vec<f64>) {
    let mut hull: Vec<(f64, f64)> = vec![];
    for p in points {
        while hull.len() > 1 {
            let (u, v) = (hull[hull.len() - 2], hull[hull.len() - 1]);
            if (v.0 - u.0) * (p.1 - u.1) - (v.1 - u.1) * (p.0 - u.0) < 0. { break; }
            hull.pop();
        }
        if hull.last().is_some_and(|q| q.0 == p.0) { hull.pop(); }
        hull.push(p);
    }
    hull.into_iter().unzip()
}

/// A profile with its kinks rounded, at each of `stations`. Ends stay.
fn rounded<'a>(stations: &'a [f64], at: &'a [f64], heights: &'a [f64]) -> impl Iterator<Item = f64> + 'a {
    let n = stations[stations.len() - 1];
    stations.iter().map(move |&s| {
        let reach = ROUND.min(s).min(n - s);
        let (sum, weight) = (-4..=4).fold((0., 0.), |(sum, weight), k| {
            let w = 5. - f64::from(i32::abs(k));
            (sum + w * interpolate(at, heights, s + reach * f64::from(k) / 4.), weight + w)
        });
        sum / weight
    })
}

/// Between known points in ascending order.
fn interpolate(at: &[f64], values: &[f64], x: f64) -> f64 {
    let i = at.partition_point(|&a| a <= x).clamp(1, at.len() - 1);
    let t = ((x - at[i - 1]) / (at[i] - at[i - 1]).max(1e-9)).clamp(0., 1.);
    values[i - 1] + (values[i] - values[i - 1]) * t
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{fixture, Evidence, Feature, Id, Kind};

    pub(super) fn roads(ways: &[(&str, &[[i32; 2]])]) -> Inputs {
        let mut inputs = fixture::town();
        inputs.terrain.heights.fill(400.);
        inputs.features = ways.iter().enumerate().map(|(i, (tags, line))| {
            let nodes = line.iter().map(|&[x, y]| {
                let id = (x + 2000) as u64 * 10000 + (y + 2000) as u64;
                (id, P::new(x.into(), y.into()))
            }).collect();
            Feature {
                id: Id::new(Kind::OsmWay, i as u64 + 1), source: 0, evidence: Evidence::Mapped,
                geometry: Geometry::Line(nodes),
                tags: tags.split_whitespace().map(|t| t.split_once('=').unwrap()).map(|(k, v)| (k.into(), v.into())).collect(),
            }
        }).collect();
        inputs
    }

    const BRIDGE: &str = "highway=motorway lanes=3 bridge=yes layer=1";

    pub(super) fn terrain(inputs: &mut Inputs, height: impl Fn(f64) -> f64) {
        let t = &mut inputs.terrain;
        for (i, z) in t.heights.iter_mut().enumerate() {
            let x = t.origin.x + (i % t.columns) as f64 * t.step;
            *z = height(x) as f32;
        }
    }

    #[test]
    fn a_shallow_service_join_leaves_no_wall_in_the_bore() {
        let inputs = roads(&[
            ("highway=motorway_link lanes=1 oneway=yes layer=-2 tunnel=yes maxspeed=80",
                &[[-100, -80], [-64, -50], [0, 0], [64, 50], [100, 80]]),
            ("highway=service access=no layer=-1 tunnel=yes", &[[-120, -120], [-60, -61], [0, 0]]),
        ]);
        let (network, _) = crate::build(&inputs);
        assert_eq!(network.decks.len(), 2);
        for d in &network.decks {
            assert!(d.outline.area() > 200.);
            assert!(d.outline.0.iter().all(|p| p.rings.len() == 1), "internal wall at merge");
        }
    }

    #[test]
    fn the_low_end_of_a_climbing_bridge_clears_the_outside_motorway_lane() {
        let street = "highway=secondary width=7 lanes=2";
        let mut inputs = roads(&[
            (street, &[[-160, 0], [-9, 0]]),
            ("highway=secondary width=7 lanes=2 bridge=yes layer=1", &[[-9, 0], [72, 0]]),
            (street, &[[72, 0], [160, 0]]),
            ("highway=motorway lanes=4 width=16", &[[0, -120], [0, 120]]),
        ]);
        terrain(&mut inputs, |x| 400. + 0.08 * x);
        let (network, ground) = crate::build(&inputs);
        let deck = &network.decks[0];
        for x in [-6., -2., 2., 6.] {
            for y in [-3., 0., 3.] {
                let p = P::new(x, y);
                let gap = deck.height(p) - ground.floor(p);
                assert!(gap >= 4.7, "only {gap:.2} m at {p}");
            }
        }
    }

    #[test]
    fn a_short_bridge_out_of_a_bore_clears_a_street_on_the_hillside() {
        let mut inputs = roads(&[
            ("highway=motorway lanes=2 tunnel=yes layer=-1", &[[-160, 0], [-10, 0]]),
            ("highway=motorway lanes=2 bridge=yes layer=1", &[[-10, 0], [8, 0]]),
            ("highway=motorway lanes=2", &[[8, 0], [160, 0]]),
            ("highway=unclassified", &[[0, -180], [0, 180]]),
        ]);
        // The measured hill is higher than the bridge can reach from the bank.
        terrain(&mut inputs, |x| 400. + (8. - x).clamp(0., 8.));
        let (network, ground) = crate::build(&inputs);
        let bridge = network.decks.iter().find(|d| d.structure == Structure::Bridge).unwrap();
        for x in [-2., 0., 2.] {
            let p = P::new(x, 0.);
            assert!(bridge.height(p) - ground.floor(p) >= 4.7, "low bridge at {p}");
        }
    }

    #[test]
    fn a_local_bore_keeps_its_cover_beneath_a_slip_road() {
        let street = "highway=tertiary lanes=1 width=3.4 oneway=yes";
        let slip = "highway=trunk_link lanes=1 width=4";
        let mut inputs = roads(&[
            (street, &[[-140, 0], [-8, 0]]),
            ("highway=tertiary lanes=1 width=3.4 oneway=yes tunnel=yes layer=-1", &[[-8, 0], [13, 0]]),
            (street, &[[13, 0], [34, 0]]),
            (slip, &[[-55, -120], [55, 120]]),
            (slip, &[[34, -100], [34, 0], [34, 100]]),
        ]);
        terrain(&mut inputs, |x| 400. - 6. * ((x - 3.) / 8.).clamp(0., 1.));
        let (network, ground) = crate::build(&inputs);
        let deck = &network.decks[0];
        for x in [-1.5, 0., 1.5] {
            let p = P::new(x, 0.);
            assert!(ground.floor(p) - deck.height(p) >= deck.bore.low + Bore::COVER, "exposed roof at {p}");
        }
    }

    #[test]
    fn a_street_can_rejoin_the_motorway_above_its_underpass() {
        check_return("highway=service width=4", 4.1, 0.16);
    }

    #[test]
    fn a_ramp_can_pass_below_the_mainline_it_joins() {
        check_return("highway=motorway_link lanes=1 width=4", 4.7, 0.10);
    }

    fn check_return(link: &str, clearance: f64, grade: f64) {
        let motorway = "highway=motorway lanes=2 width=7.5";
        let inputs = roads(&[
            (motorway, &[[-180, 0], [-20, 0], [-7, 0]]),
            ("highway=motorway lanes=2 width=7.5 bridge=yes layer=1", &[[-7, 0], [90, 0]]),
            (motorway, &[[90, 0], [200, 0]]),
            (link, &[[-20, 0], [-20, -38], [0, -38], [0, 130]]),
        ]);
        let mut net = crate::graph::build(&inputs);
        let bare = Ground::new(&inputs.frame, &inputs.terrain);
        let mut profile = Profile::new(&net, &inputs, &bare);
        let street = net.roads.iter().position(|r| r.id.number() == 4).unwrap();
        // Both roads are already in one cutting, joined by the climb
        // around the end of the bridge. The street descends another 6 m.
        let junction = profile.node(net.roads[street].from).unwrap();
        profile.cut(&[(junction, 0.)], 3.5, 120.);
        profile.cut(&profile.around(street, P::ZERO), 9.5, LANDING);
        let (decks, ground) = build(&inputs, &mut net, &mut profile, &bare, &[], &mut vec![]);
        let bridge = &decks[0];
        let end = bridge.line[0];
        assert!((bridge.heights[0] - ground.floor(end)).abs() < 1e-6);
        assert!(!ground.cuts.iter().any(|cut| cut.contains(end) && cut.contains(P::ZERO)));
        for x in [-1.5, 0., 1.5] {
            for y in [-3., 0., 3.] {
                let p = P::new(x, y);
                let gap = bridge.height(p) - ground.floor(p);
                assert!(gap >= clearance, "only {gap} m at {p}");
            }
        }
        let line = &net.roads[street].line;
        let at = |s| ground.floor(geom::at(line, s).unwrap().0);
        for s in 0..geom::project(line, P::ZERO).0 as usize {
            let rise = at((s + 1) as f64) - at(s as f64);
            assert!(rise.abs() < grade, "climb of {rise} m at {s}");
        }
    }

    #[test]
    fn a_service_tunnel_clears_the_floor_of_a_motorway_cut() {
        let inputs = roads(&[
            ("highway=motorway lanes=2", &[[-220, 0], [220, 0]]),
            ("highway=service", &[[0, -160], [0, -12]]),
            ("highway=service tunnel=yes layer=-1", &[[0, -12], [0, 12]]),
            ("highway=service", &[[0, 12], [0, 160]]),
        ]);
        let mut net = crate::graph::build(&inputs);
        let bare = Ground::new(&inputs.frame, &inputs.terrain);
        let mut profile = Profile::new(&net, &inputs, &bare);
        let motorway = net.roads.iter().position(|r| r.class == "motorway").unwrap();
        // The motorway is already in a cutting before the street is fitted.
        profile.cut(&profile.around(motorway, P::ZERO), 14., LANDING);
        let (decks, ground) = build(&inputs, &mut net, &mut profile, &bare, &[], &mut vec![]);
        let tunnel = &decks[0];
        assert!(ground.floor(P::ZERO) < 390.);
        for x in [-1.8, 0., 1.8] {
            for y in [-3.6, 0., 3.6] {
                let p = P::new(x, y);
                let gap = ground.floor(p) - tunnel.height(p);
                assert!(gap >= tunnel.bore.low + Bore::COVER, "gap {gap} at {p}");
            }
        }
        for k in [0, tunnel.line.len() - 1] {
            assert!((tunnel.heights[k] - ground.floor(tunnel.line[k])).abs() < 1e-6);
        }
    }

    #[test]
    fn a_short_street_between_bores_clears_the_viaduct_slab() {
        let street = "highway=unclassified";
        let tunnel = "highway=unclassified tunnel=yes layer=-1";
        let inputs = roads(&[
            ("highway=trunk lanes=2", &[[-200, 0], [-120, 0]]),
            ("highway=trunk lanes=2 bridge=yes layer=1", &[[-120, 0], [120, 0]]),
            ("highway=trunk lanes=2", &[[120, 0], [200, 0]]),
            (street, &[[0, -150], [0, -18]]),
            (tunnel, &[[0, -18], [0, 6]]),
            (street, &[[0, 6], [0, 16]]),
            (tunnel, &[[0, 16], [0, 38]]),
            (street, &[[0, 38], [0, 150]]),
        ]);
        let (network, ground) = crate::build(&inputs);
        let top = network.decks.iter().find(|d| d.structure == Structure::Bridge).unwrap();
        let lower = network.decks.iter().find(|d| d.structure == Structure::Tunnel && d.asphalt.contains(P::ZERO)).unwrap();
        for y in [-3., 0., 3.] {
            let p = P::new(0., y);
            assert!(top.height(p) - lower.height(p) >= lower.bore.low + Bore::COVER + 0.9);
        }
        for y in [6., 16.] {
            let p = P::new(0., y);
            let bore = network.decks.iter().find(|d| d.line.contains(&p)).unwrap();
            assert!((bore.height(p) - ground.floor(p)).abs() < 1e-6);
        }
    }

    #[test]
    fn the_opening_between_underpasses_does_not_pull_down_either_carriageway() {
        let street = "highway=service width=4";
        let tunnel = "highway=service width=4 tunnel=yes layer=-1";
        let motorway = "highway=motorway lanes=2 width=7.5";
        let inputs = roads(&[
            (street, &[[-140, 0], [-19, 0]]),
            (tunnel, &[[-19, 0], [-1, 0]]),
            (street, &[[-1, 0], [1, 0]]),
            (tunnel, &[[1, 0], [19, 0]]),
            (street, &[[19, 0], [140, 0]]),
            (motorway, &[[-8, -140], [-8, 140]]),
            (motorway, &[[8, 140], [8, -140]]),
        ]);
        let (network, ground) = crate::build(&inputs);
        let opening = network.roads.iter().find(|r| r.id.number() == 3).unwrap();
        assert_eq!(opening.structure, Structure::Ground);
        assert_eq!(opening.line, [P::new(-1., 0.), P::new(1., 0.)]);
        for x in [-8., 8.] {
            let centre = P::new(x, 0.);
            let deck = network.decks.iter().find(|d| d.asphalt.contains(centre)).unwrap();
            let mouth = P::new(x.signum(), 0.);
            assert!((deck.height(mouth) - ground.floor(mouth)).abs() < 1e-6);
            for dx in [-3., 0., 3.] {
                let p = centre + P::X * dx;
                assert!(ground.floor(p) - deck.height(p) >= deck.bore.low + Bore::COVER, "exposed roof at {p}");
            }
        }
    }

    #[test]
    fn a_local_underpass_clears_the_last_lane_where_the_street_changes_class() {
        let motorway = "highway=motorway lanes=4 width=15";
        let inputs = roads(&[
            ("highway=residential lanes=2", &[[-140, 0], [-22, 0]]),
            ("highway=residential lanes=2 tunnel=yes layer=-1", &[[-22, 0], [16, 0]]),
            ("highway=unclassified lanes=2", &[[16, 0], [27, 0]]),
            ("highway=tertiary lanes=2", &[[27, -140], [27, 0], [27, 140]]),
            (motorway, &[[-9, -140], [-9, 140]]),
            (motorway, &[[9, 140], [9, -140]]),
        ]);
        let (network, ground) = crate::build(&inputs);
        let deck = &network.decks[0];
        let exit = network.roads.iter().find(|r| r.class == "unclassified").unwrap();
        assert!(exit.line[0].x > 16.5);
        assert!((deck.height(exit.line[0]) - exit.heights[0]).abs() < 1e-6);
        for centre in [-9., 9.] {
            for offset in [-6., 0., 6.] {
                let p = P::new(centre + offset, 0.);
                assert!(ground.floor(p) - deck.height(p) >= deck.bore.low + Bore::COVER, "exposed roof at {p}");
            }
        }
    }

    #[test]
    fn a_shared_bore_meets_all_four_approaches_at_staggered_portals() {
        let ramp = "highway=trunk lanes=2 oneway=yes maxspeed=60";
        let tunnel = "highway=trunk lanes=2 oneway=yes maxspeed=60 tunnel=yes layer=-1 name=Town";
        for shift in [-3, 1] {
            let (left, right) = (-167 + shift, 172 + shift);
            let mut inputs = roads(&[
                (ramp, &[[-300, 0], [-167, 0]]),
                (tunnel, &[[-167, 0], [-61, 0], [172, 0]]),
                (ramp, &[[172, 0], [300, 0]]),
                (ramp, &[[300, 6], [right, 6]]),
                (tunnel, &[[right, 6], [43, 6]]),
                (tunnel, &[[43, 6], [left, 6]]),
                (ramp, &[[left, 6], [-300, 6]]),
            ]);
            terrain(&mut inputs, |x| 400. + 0.04 * x);
            let (network, ground) = crate::build(&inputs);
            assert_eq!(network.shared_bores.len(), 2);
            let [a, b] = &network.decks[..] else { panic!("expected two directions") };
            for deck in [a, b] {
                for k in [0, deck.line.len() - 1] {
                    let p = deck.line[k];
                    let step = deck.heights[k] - ground.floor(p);
                    assert!(step.abs() < 1e-6, "step of {step} m at {p}");
                }
                for (w, h) in deck.line.windows(2).zip(deck.heights.windows(2)) {
                    assert!((h[1] - h[0]).abs() <= (GRADE + 0.001) * w[0].distance(w[1]));
                }
            }
            for x in left.max(-167)..=right.min(172) {
                let p = P::new(f64::from(x), 3.);
                assert!((a.height(p) - b.height(p)).abs() < 0.05, "split floor at {p}");
            }
        }
    }

    #[test]
    fn a_loop_ramp_has_two_surfaces_where_it_crosses_itself() {
        let ramp = "highway=motorway_link lanes=1 oneway=yes";
        let inputs = roads(&[
            (ramp, &[[-210, 0], [-100, 0]]),
            ("highway=motorway_link lanes=1 bridge=yes layer=1", &[[-100, 0], [75, 0], [100, 25], [100, 75], [75, 100], [50, 100]]),
            ("highway=motorway_link lanes=1 bridge=yes layer=2", &[[50, 100], [25, 100], [0, 75], [0, -100]]),
            (ramp, &[[0, -100], [0, -210]]),
        ]);
        let (network, _) = crate::build(&inputs);
        let [low, high] = &network.decks[..] else { panic!("expected both levels of the loop") };
        assert!(low.asphalt.contains(P::ZERO) && high.asphalt.contains(P::ZERO));
        assert!(high.height(P::ZERO) - low.height(P::ZERO) >= 4.7);
        let join = P::new(50., 100.);
        assert!((high.height(join) - low.height(join)).abs() < 1e-6);
    }

    fn valley(inputs: &mut Inputs) {
        let t = &mut inputs.terrain;
        for (i, h) in t.heights.iter_mut().enumerate() {
            let p = t.origin + P::new((i % t.columns) as f64, (i / t.columns) as f64) * t.step;
            *h = 400. - (20. - p.length()).clamp(0., 12.) as f32;
        }
    }

    #[test]
    fn a_low_abutment_limits_both_decks_below_a_flyover() {
        let motorway = "highway=motorway lanes=2";
        let street = "highway=secondary lanes=2";
        let mut inputs = roads(&[
            (motorway, &[[-180, 0], [-26, 0]]),
            ("highway=motorway lanes=2 bridge=yes layer=3", &[[-26, 0], [130, 0]]),
            (motorway, &[[130, 0], [210, 0]]),
            (motorway, &[[0, -210], [0, -140]]),
            ("highway=motorway lanes=2 bridge=yes layer=2", &[[0, -140], [0, 140]]),
            (motorway, &[[0, 140], [0, 210]]),
            (street, &[[-170, -170], [-110, -110]]),
            ("highway=secondary lanes=2 bridge=yes layer=1", &[[-110, -110], [110, 110]]),
            (street, &[[110, 110], [170, 170]]),
        ]);
        // All six approaches are on the rim of the same valley.
        valley(&mut inputs);
        let (network, ground) = crate::build(&inputs);
        assert_eq!(network.decks.len(), 3);
        for deck in &network.decks {
            for k in [0, deck.line.len() - 1] {
                assert!((deck.heights[k] - ground.floor(deck.line[k])).abs() < 1e-6);
            }
            let grade = if deck.layer == 1 { 0.14 } else { GRADE };
            for (w, h) in deck.line.windows(2).zip(deck.heights.windows(2)) {
                assert!((h[1] - h[0]).abs() <= (grade + 0.001) * w[0].distance(w[1]));
            }
        }
        for pair in network.decks.windows(2) {
            for x in [-2., 0., 2.] {
                for y in [-2., 0., 2.] {
                    let p = P::new(x, y);
                    let gap = pair[1].height(p) - pair[0].height(p);
                    assert!(gap >= 4.7, "gap {gap} at {p} above layer {}", pair[0].layer);
                }
            }
        }
    }

    #[test]
    fn a_flyover_lowers_both_lanes_of_a_shared_ramp_together() {
        let motorway = "highway=motorway lanes=2";
        let ramp = "highway=motorway_link lanes=1 oneway=yes width=4";
        let bridge = "highway=motorway_link lanes=1 oneway=yes width=4 bridge=yes layer=1";
        let mut inputs = roads(&[
            (motorway, &[[-160, 0], [-32, 0]]),
            ("highway=motorway lanes=2 bridge=yes layer=2", &[[-32, 0], [140, 0]]),
            (motorway, &[[140, 0], [210, 0]]),
            (ramp, &[[-2, -210], [-2, -140]]), (bridge, &[[-2, -140], [-2, 140]]), (ramp, &[[-2, 140], [-2, 210]]),
            (ramp, &[[2, 210], [2, 140]]), (bridge, &[[2, 140], [2, -140]]), (ramp, &[[2, -140], [2, -210]]),
            (ramp, &[[8, 210], [8, 140]]), (bridge, &[[8, 140], [8, -140]]), (ramp, &[[8, -140], [8, -210]]),
        ]);
        valley(&mut inputs);
        let (network, _) = crate::build(&inputs);
        let [left, right, separate, upper] = &network.decks[..] else { panic!("expected four bridge ways") };
        for (x, lower) in [(-2., left), (2., right), (8., separate)] {
            let at = P::new(x, 0.);
            assert!(upper.height(at) - lower.height(at) >= 4.7);
        }
        for y in [-16., -4., 0., 4., 16.] {
            let at = P::new(0., y);
            assert!((left.height(at) - right.height(at)).abs() < 0.03);
        }
        // The next ramp has a gap between its parapet and the shared deck.
        assert!(separate.height(P::ZERO) > right.height(P::ZERO) + 0.5);
    }

    #[test]
    fn the_order_of_two_spans_cannot_raise_a_flyover() {
        let crossing = |start| {
            let street = "highway=secondary lanes=2";
            let motorway = "highway=motorway lanes=2";
            let mut inputs = roads(&[
                (street, &[[-270, 0], [-200, 0]]),
                (start, &[[-200, 0], [-155, 0]]),
                ("highway=secondary lanes=2 bridge=yes layer=1", &[[-155, 0], [200, 0]]),
                (street, &[[200, 0], [270, 0]]),
                (motorway, &[[0, -200], [0, -130]]),
                ("highway=motorway lanes=2 bridge=yes layer=2", &[[0, -130], [0, 130]]),
                (motorway, &[[0, 130], [0, 200]]),
            ]);
            // The lower street has a ridge on either side of the crossing.
            // Its first way changes the processing order, away from both.
            terrain(&mut inputs, |x| 400. + (10. - 0.5 * (x.abs() - 105.).abs()).max(0.));
            let (network, _) = crate::build(&inputs);
            let upper = network.decks.iter().find(|d| d.layer == 2).unwrap();
            let lower = network.decks.iter().find(|d| d.layer != 2).unwrap();
            assert!(upper.height(P::ZERO) - lower.height(P::ZERO) >= 4.7);
            upper.height(P::ZERO)
        };
        let a = crossing("highway=secondary lanes=2 bridge=yes layer=1");
        let b = crossing("highway=secondary lanes=2 bridge=yes layer=3");
        assert!((a - b).abs() < 1e-6, "flyover changed from {a} to {b}");
    }

    fn check_skew_crossing(inputs: Inputs) {
        let (network, ground) = crate::build(&inputs);
        let deck = &network.decks[0];
        let street = network.roads.iter().find(|r| r.class == "secondary").unwrap();
        let (_, along) = geom::at(&street.line, 0.).unwrap();
        let reach = (geom::length(&street.line) / 2.) as i32;
        for i in -reach..=reach {
            for side in [-0.4, 0., 0.4] {
                let p = along * f64::from(i) + along.perp() * side * street.width;
                if !deck.asphalt.contains(p) { continue; }
                let gap = deck.height(p) - ground.floor(p);
                assert!(gap >= 4.7, "only {gap:.2} m at {p}");
            }
        }
        for (w, h) in deck.line.windows(2).zip(deck.heights.windows(2)) {
            assert!((h[1] - h[0]).abs() <= (GRADE + 0.001) * w[0].distance(w[1]));
        }
    }

    #[test]
    fn a_parallel_street_needs_clearance_only_under_the_overhanging_shoulder() {
        let approach = "highway=motorway lanes=2 width=8";
        for y in [-9, 9] {
            let inputs = roads(&[
                (approach, &[[-400, 0], [-300, 0]]),
                ("highway=motorway lanes=2 width=8 bridge=yes layer=1 shoulder:right:width=3", &[[-300, 0], [300, 0]]),
                (approach, &[[300, 0], [400, 0]]),
                ("highway=primary lanes=2 width=8 oneway=yes", &[[168, y], [-168, y]]),
            ]);
            let (network, ground) = crate::build(&inputs);
            let deck = &network.decks[0];
            for x in -160..=160 {
                let p = P::new(x.into(), f64::from(y.signum() * 7));
                assert_eq!(deck.outline.contains(p), y < 0);
                let gap = deck.height(p) - ground.floor(p);
                if y < 0 { assert!(gap >= CLEAR, "only {gap} m at {p}"); }
                else { assert!(gap < 1., "unnecessary rise at {p}"); }
            }
            for (w, h) in deck.line.windows(2).zip(deck.heights.windows(2)) {
                assert!((h[1] - h[0]).abs() <= (GRADE + 0.001) * w[0].distance(w[1]));
            }
            for k in [0, deck.line.len() - 1] {
                assert!((deck.heights[k] - ground.floor(deck.line[k])).abs() < 1e-6);
            }
        }
    }

    #[test]
    fn a_skew_crossing_needs_clearance_past_the_centreline_intersections() {
        let highway = "highway=motorway width=12 lanes=3";
        check_skew_crossing(roads(&[
            (highway, &[[-160, 0], [-56, 0]]),
            ("highway=motorway width=12 lanes=3 bridge=yes layer=1", &[[-56, 0], [72, 0]]),
            (highway, &[[72, 0], [160, 0]]),
            ("highway=secondary width=7 lanes=2", &[[-200, -120], [200, 120]]),
        ]));
    }

    #[test]
    fn a_long_skew_crossing_clears_the_lane_all_the_way_to_the_far_corner() {
        let highway = "highway=motorway width=24 lanes=6";
        check_skew_crossing(roads(&[
            (highway, &[[-320, 0], [-79, 0]]),
            ("highway=motorway width=24 lanes=6 bridge=yes layer=1", &[[-79, 0], [119, 0]]),
            (highway, &[[119, 0], [320, 0]]),
            ("highway=secondary width=8 lanes=2", &[[-400, -120], [400, 120]]),
        ]));
    }

    #[test]
    fn a_skew_service_bridge_keeps_a_square_tunnel_entrance() {
        let bridge = ("highway=motorway bridge=yes layer=1 lanes=2", &[[-140, 0], [0, 0]][..]);
        let service = ("highway=service bridge=yes layer=1 width=4.1", &[[-30, 8], [0, 0]][..]);
        let bore = ("highway=motorway tunnel=yes layer=-1 lanes=2", &[[0, 0], [140, 0]][..]);
        for ways in [[bridge, service, bore], [bore, service, bridge]] {
            let (network, _) = crate::build(&roads(&ways));
            let deck = network.decks.iter().find(|d| d.structure == Structure::Tunnel).unwrap();
            for y in -12..=12 {
                let at = P::new(0.06, f64::from(y) / 4.);
                assert!(deck.outline.contains(at) && deck.asphalt.contains(at), "wall at {at}");
            }
        }
    }

    #[test]
    fn short_three_lane_bores_leave_room_for_the_centre_wall() {
        let tunnel = "highway=motorway lanes=3 oneway=yes tunnel=yes layer=-1";
        let (network, _) = crate::build(&roads(&[
            (tunnel, &[[-30, 0], [30, 0]]), (tunnel, &[[30, 10], [-30, 10]]),
        ]));
        for road in &network.roads {
            assert_eq!(road.lanes, 3);
            assert!((9.4..9.6).contains(&road.width), "width {}", road.width);
        }
    }

    #[test]
    fn a_parallel_two_way_bore_keeps_its_wall_off_the_motorway() {
        let a = ("highway=motorway lanes=2 width=7.5 tunnel=yes layer=-2", &[[-80, 0], [80, 0]][..]);
        let b = ("highway=primary lanes=3 width=9.6 tunnel=yes layer=-1", &[[-80, 14], [0, 9], [80, 14]][..]);
        for ways in [[a, b], [b, a]] {
            let inputs = roads(&ways);
            let net = crate::graph::build(&inputs);
            let decks = Decks::new(&net, &inputs);
            assert_eq!(decks.chains.len(), 2);
            for gap in [2.4, 9.] {
                let (mut shapes, _) = decks.shapes();
                let levels: Vec<_> = decks.chains.iter().enumerate().map(|(i, chain)| {
                    vec![400. + i as f64 * gap; chain.stations.len()]
                }).collect();
                let overlap = |s: &[[Shape; 2]]| s[0][0].and(&s[1][1]).area() + s[1][0].and(&s[0][1]).area();
                assert!(overlap(&shapes) > 0.5);
                decks.part(&levels, &mut shapes);
                assert_eq!(overlap(&shapes) < 0.01, gap < 5., "gap {gap}, overlap {}", overlap(&shapes));
                for [shell, road] in shapes { assert!(road.minus(&shell).area() < 0.01); }
            }
        }
    }

    #[test]
    fn trimming_two_bores_never_slices_the_retained_pavement() {
        let tunnel = "highway=motorway lanes=2 width=7.5 oneway=yes tunnel=yes layer=-1";
        let a = (tunnel, &[[-50, 0], [50, 0]][..]);
        let b = (tunnel, &[[50, 7], [-50, 7]][..]);
        for ways in [[a, b], [b, a]] {
            let (network, _) = crate::build(&roads(&ways));
            assert_eq!(network.decks.len(), 2);
            for deck in &network.decks {
                let missing = deck.asphalt.minus(&deck.outline).area();
                assert!(missing < 0.01, "wall cuts across {missing:.2} m² of asphalt");
            }
        }
    }

    #[test]
    fn a_service_arm_at_the_portal_does_not_remove_the_viaduct_profile() {
        let mut inputs = roads(&[
            // The maintenance spur and the tunnel are outside the
            // neighbouring unit's margin. Its bridge is the same way.
            ("highway=service bridge=yes layer=1", &[[400, 0], [400, 40]]),
            (BRIDGE, &[[-400, 0], [400, 0]]),
            ("highway=motorway tunnel=yes", &[[400, 0], [700, 0]]),
        ]);
        let Geometry::Line(nodes) = &inputs.features[1].geometry else { unreachable!() };
        for &(node, _) in nodes { inputs.deck_heights.insert((Structure::Bridge, node), 414.); }
        let (full, _) = crate::build(&inputs);
        inputs.features.retain(|f| f.id.number() == 2);
        let (partial, _) = crate::build(&inputs);
        let at = |roads: &map_core::Roads| {
            let r = roads.roads.iter().find(|r| r.id.number() == 2).unwrap();
            geom::value(&r.line, &r.heights, P::ZERO)
        };
        assert!((at(&full) - at(&partial)).abs() < 0.001);
        for r in &full.roads {
            let h = geom::value(&r.line, &r.heights, P::new(400., 0.));
            assert!((h - 414.).abs() < 0.001, "{} {h}", r.class);
        }
    }

    #[test]
    fn split_link_bores_keep_their_reference_under_a_ridge() {
        let ramp = "highway=trunk_link tunnel=yes";
        let mut inputs = roads(&[
            (ramp, &[[-600, 0], [0, 0]]),
            (ramp, &[[0, 0], [600, 0]]),
        ]);
        // The terrain on the unit boundary has little bearing on
        // the elevation of the tunnel passing underneath it.
        inputs.terrain.heights.fill(640.);
        for f in &inputs.features {
            let Geometry::Line(nodes) = &f.geometry else { unreachable!() };
            for &(node, p) in nodes { inputs.deck_heights.insert((Structure::Tunnel, node), 395. + 0.01 * p.x); }
        }
        let (roads, _) = crate::build(&inputs);
        let [deck] = roads.decks.as_slice() else { panic!("split at an ordinary way boundary") };
        assert!((deck.height(P::ZERO) - 395.).abs() < 0.01);
        for (p, h) in deck.line.iter().zip(&deck.heights) {
            assert!((h - (395. + 0.01 * p.x)).abs() < 0.1);
        }
    }

    #[test]
    fn a_layer_change_beyond_the_unit_cannot_flip_two_crossing_bores() {
        let mut inputs = roads(&[
            ("highway=trunk tunnel=yes layer=-2", &[[-500, 0], [500, 0]]),
            ("highway=trunk_link tunnel=yes layer=-1", &[[0, -500], [0, 500]]),
            ("highway=trunk_link tunnel=yes layer=-2", &[[0, -700], [0, -500]]),
        ]);
        inputs.terrain.heights.fill(600.);
        for f in &inputs.features {
            let Geometry::Line(nodes) = &f.geometry else { unreachable!() };
            for &(node, p) in nodes {
                let z = if f.id.number() == 1 { 463. + 0.02 * p.x } else { 446. };
                inputs.deck_heights.insert((Structure::Tunnel, node), z);
            }
        }
        let mut seam = vec![];
        for _ in 0..2 {
            let (roads, _) = crate::build(&inputs);
            let [lower, upper] = [1, 2].map(|id| roads.decks.iter()
                .find(|d| d.roads.iter().any(|&i| roads.roads[i].id.number() == id)).unwrap());
            for p in [P::ZERO, P::new(2., 3.), P::new(-2., -3.)] {
                assert!(lower.height(p) + lower.bore.depth() <= upper.height(p));
            }
            for deck in [upper, lower] {
                for (w, h) in deck.line.windows(2).zip(deck.heights.windows(2)) {
                    let grade = (h[1] - h[0]).abs() / w[0].distance(w[1]);
                    assert!(grade < 0.12, "{grade}");
                }
            }
            seam.push(upper.height(P::new(0., 90.)));
            inputs.features.pop();
        }
        assert!((seam[0] - seam[1]).abs() < 0.001);
    }

    #[test]
    fn split_approach_continues_over_a_drop_at_the_abutment() {
        let mut inputs = roads(&[
            ("highway=motorway", &[[-100, 0], [-4, 0]]),
            ("highway=motorway", &[[-4, 0], [0, 0]]),
            (BRIDGE, &[[0, 0], [100, 0]]),
        ]);
        let t = &mut inputs.terrain;
        for row in t.heights.chunks_mut(t.columns) { row[t.columns / 2..t.columns / 2 + 10].fill(392.); }
        let (roads, ground) = crate::build(&inputs);
        let h = roads.decks[0].height(P::ZERO);
        assert!((h - 400.).abs() < 0.2, "{h}");
        assert!((h - ground.floor(P::ZERO)).abs() < 0.01);
    }

    #[test]
    fn short_bridge_at_unit_edge_respects_the_grade_up_to_the_crossing() {
        let y = (fixture::town().frame.side / 2.).round() as i32;
        let inputs = roads(&[
            (BRIDGE, &[[-36, y], [36, y]]),
            ("highway=secondary", &[[0, y - 100], [0, y + 100]]),
        ]);
        let (roads, _) = crate::build(&inputs);
        let deck = &roads.decks[0];
        assert!(deck.height(deck.line[0] + P::X * 36.) > 403.);
        for (w, h) in deck.line.windows(2).zip(deck.heights.windows(2)) {
            let slope = (h[1] - h[0]).abs() / w[0].distance(w[1]);
            assert!(slope < GRADE + 0.001, "{slope}");
        }
    }

    #[test]
    fn a_ramp_sharing_its_entire_bridge_still_meets_its_own_bank() {
        for reverse in [false, true] {
            let mut ramp = [[-46, 2], [0, 0]];
            let mut approach = [[-160, 32], [-46, 2]];
            if reverse { ramp.reverse(); approach.reverse(); }
            let mut inputs = roads(&[
                ("highway=motorway lanes=3", &[[-180, 0], [-51, 0]]),
                (BRIDGE, &[[-51, 0], [0, 0], [36, 0]]),
                ("highway=motorway lanes=3", &[[36, 0], [180, 0]]),
                ("highway=motorway_link lanes=1 width=4 bridge=yes layer=1", &ramp),
                ("highway=motorway_link lanes=1 width=4", &approach),
            ]);
            terrain(&mut inputs, |x| 400. + 0.04 * x);
            let (network, ground) = crate::build(&inputs);
            let [main, link] = &network.decks[..] else { panic!("expected two decks") };
            let bank = P::new(-46., 2.);
            let step = link.height(bank) - ground.floor(bank);
            assert!(step.abs() < 1e-6, "step at the ramp bank {step}");
            assert!((link.height(P::ZERO) - main.height(P::ZERO)).abs() < 1e-6);
            for (w, h) in link.line.windows(2).zip(link.heights.windows(2)) {
                assert!((h[1] - h[0]).abs() <= (GRADE + 0.001) * w[0].distance(w[1]));
            }
        }
    }

    #[test]
    fn wide_bridge_and_exit_share_the_same_height_in_the_edge_blend() {
        let y = (fixture::town().frame.side / 2.).round() as i32 - 50;
        let mut inputs = roads(&[
            (BRIDGE, &[[-200, y], [0, y], [200, y]]),
            ("highway=motorway_link lanes=1 bridge=yes layer=1", &[[0, y], [120, y - 60]]),
            ("highway=secondary", &[[-90, y - 100], [-90, y + 100]]),
        ]);
        for reference in [false, true] {
            if reference {
                let Geometry::Line(nodes) = &inputs.features[1].geometry else { unreachable!() };
                for &(node, _) in nodes { inputs.deck_heights.insert((Structure::Bridge, node), 400.); }
            }
            let (roads, _) = crate::build(&inputs);
            assert_eq!(roads.decks.len(), 2);
            let p = P::new(0., y.into());
            let step = roads.decks[0].height(p) - roads.decks[1].height(p);
            assert!(step.abs() < 1e-6, "{reference} {step}");
        }
    }
}
