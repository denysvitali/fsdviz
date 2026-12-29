//! Trace the bounded faces of the circulating roads. Each inner kerb
//! follows the hole left in the asphalt after drawing *all* the lanes.
use super::{whole, Survey};
use crate::graph::{Arm, Network};
use crate::tags;
use map_core::geom::{self, stroke, Cap};
use map_core::{Geometry, Inputs, Polygon, Shape, Structure, P};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

/// A road and whether we follow its line forwards.
type Edge = (usize, bool);

#[derive(Clone, Copy)]
struct Gap {
    line: [P; 2],
    width: f64,
}

struct Face {
    outline: Polygon,
    flat: bool,
    layer: Option<i32>,
}

#[derive(Default)]
pub(super) struct Circuits {
    pub lane: Vec<bool>,
    faces: Vec<Face>,
    gaps: Vec<Gap>,
}

/// A single end of a tagged arc. A change of structure is never a gap.
fn end(net: &Network, node: u64) -> Option<Arm> {
    let mut arms = net.arms[&node].iter().filter(|a| net.roads[a.road].roundabout);
    let &arm = arms.next()?;
    (arms.next().is_none() && net.roads[arm.road].structure == Structure::Ground).then_some(arm)
}

/// A short link may carry the traffic between two tagged arcs without
/// itself having a junction tag. Follow the mapped way, including its width.
fn link(net: &Network, i: usize) -> bool {
    let road = &net.roads[i];
    if !road.oneway || road.unpaved || road.structure != Structure::Ground { return false; }
    let (Some(a), Some(b)) = (end(net, road.from), end(net, road.to)) else { return false };
    let follows = |node, arm: Arm| {
        net.roads[arm.road].layer == road.layer && net.arms[&node].iter().any(|o| o.road == i && o.away.dot(arm.away) < -0.5)
    };
    !a.start && b.start && follows(road.from, a) && follows(road.to, b) && geom::length(&road.line) < 30. * net.frame.metre(road.line[0])
}

/// Only close a break if both free ends point along it, within half
/// a carriageway, with no other choice in either direction.
fn close_gaps(net: &Network, tips: &[(Arm, P)], next: &mut BTreeMap<Edge, Edge>) -> BTreeMap<Edge, Gap> {
    let mate = |a: Arm, p: P| {
        let r = &net.roads[a.road];
        let mut matches = tips.iter().filter(|&&(b, q)| {
            let s = &net.roads[b.road];
            if b.start == a.start || r.layer != s.layer { return false; }
            let limit = (r.width.min(s.width) / 2.).min(3. * net.frame.metre((p + q) / 2.));
            let d = (q - p).normalize_or_zero();
            p.distance(q) <= limit && -a.away.dot(d) > 0.8 && b.away.dot(d) > 0.8
        });
        let &pair = matches.next()?;
        matches.next().is_none().then_some(pair)
    };
    let mut gaps = BTreeMap::new();
    for &(a, p) in tips {
        if a.start { continue; }
        let Some((b, q)) = mate(a, p) else { continue };
        if mate(b, q).is_none() { continue; }
        next.insert((a.road, true), (b.road, true));
        next.insert((b.road, false), (a.road, false));
        let gap = Gap { line: [p, q], width: net.roads[a.road].width.min(net.roads[b.road].width) };
        gaps.insert((a.road, true), gap);
        gaps.insert((b.road, false), gap);
    }
    gaps
}

impl Circuits {
    pub fn new(inputs: &Inputs, net: &Network) -> Self {
        let lane: Vec<_> = net.roads.iter().map(|r| r.roundabout && r.structure == Structure::Ground).collect();
        let mut out = Self { lane, ..Self::default() };
        if !out.lane.contains(&true) { return out; }

        // Arriving at a node, take the next arm clockwise from the one
        // we came by. That keeps the face on the left even at a fork.
        let possible: Vec<_> = (0..net.roads.len()).map(|i| out.lane[i] || link(net, i)).collect();
        let mut next = BTreeMap::new();
        let mut tips = vec![];
        for (&node, arms) in &net.arms {
            let mut here: Vec<_> = arms.iter().copied().filter(|a| possible[a.road]).collect();
            if let &[a] = here.as_slice() {
                // Don't bypass a mapped continuation of the arc.
                if end(net, node).is_some() && !arms.iter().any(|o| o.away.dot(a.away) < -0.8) {
                    let line = &net.roads[a.road].line;
                    tips.push((a, line[if a.start { 0 } else { line.len() - 1 }]));
                }
            }
            here.sort_by(|a, b| a.away.to_angle().total_cmp(&b.away.to_angle()));
            for (i, &a) in here.iter().enumerate() {
                let b = here[(i + here.len() - 1) % here.len()];
                next.insert((a.road, !a.start), (b.road, b.start));
            }
        }
        let breaks = close_gaps(net, &tips, &mut next);
        let flat: BTreeSet<_> = inputs.features.iter().filter(|f| f.is("central_island:traversable", "yes")).map(|f| f.id).collect();
        let mini: Vec<_> = inputs.features.iter().filter_map(|f| match &f.geometry {
            Geometry::Point(p) if f.is("highway", "mini_roundabout") && tags::structure(&f.tags) == Structure::Ground => Some((f.id.number(), *p)),
            _ => None,
        }).collect();

        // Each side of each road is visited once. Open chains double back
        // on themselves with zero area. The outside tour runs clockwise.
        while let Some(&first) = next.keys().next() {
            let mut at = first;
            let (mut line, mut path) = (vec![], vec![]);
            let (mut tagged, mut links) = (0., 0.);
            while let Some(go) = next.remove(&at) {
                let (i, forward) = at;
                let r = &net.roads[i];
                if forward { line.extend_from_slice(&r.line); } else { line.extend(r.line.iter().rev()); }
                if r.roundabout { tagged += geom::length(&r.line); } else { links += geom::length(&r.line); }
                path.push(at);
                at = go;
            }
            // A few links may complete a circuit, never supply most of it.
            if links > tagged || geom::ring_area(&line) < net.frame.metre(line[0]).powi(2) { continue; }
            line.dedup();
            let outline = Polygon::new(vec![line]);
            if !whole(&outline, &net.frame) { continue; }
            // Mini-roundabouts can be marked in the middle or on a node
            // of the ring itself. Containment alone is ambiguous on an edge.
            let traversable = path.iter().any(|&(i, _)| flat.contains(&net.roads[i].id));
            let flat = traversable || mini.iter().any(|&(id, p)| {
                outline.contains(p) || path.iter().any(|&(i, _)| net.nodes[i].iter().any(|&(n, _)| n == id))
            });
            let layer = net.roads[first.0].layer;
            let level = path.iter().all(|&(i, _)| net.roads[i].layer == layer).then_some(layer);
            out.faces.push(Face { outline, flat, layer: level });
            for edge in path {
                out.lane[edge.0] = true;
                if let Some(&gap) = breaks.get(&edge) { out.gaps.push(gap); }
            }
        }
        out
    }

    pub fn interiors(&self) -> impl Iterator<Item = &Polygon> {
        self.faces.iter().map(|f| &f.outline)
    }

    pub fn encloses(&self, hole: &[P]) -> bool {
        self.interiors().any(|face| hole.iter().all(|&p| face.contains(p)))
    }

    pub fn paving(&self, survey: &Survey) -> Vec<Polygon> {
        self.gaps.iter().filter(|g| !g.line.iter().any(|&p| survey.road.contains(p)))
            .flat_map(|g| stroke(&g.line, g.width, Cap::Round).0).collect()
    }

    /// A round join only at a real split. The end tangents can differ
    /// from the headings measured a few metres along each bend.
    pub fn join(&self, arms: &[Arm], edges: &[[f64; 2]], node: P) -> Option<Polygon> {
        let mut radii = arms.iter().filter(|a| self.lane[a.road]).map(|a| edges[a.road][0].min(edges[a.road][1]));
        let first = radii.next()?.min(radii.next()?);
        let radius = radii.fold(first, f64::min);
        Some(Polygon::new(vec![(0..24).map(|i| node + P::from_angle(TAU * f64::from(i) / 24.) * radius).collect()]))
    }

    /// Circulating pavement and mapped islands. Surveyed edges prevail.
    /// A mapped area can provide more asphalt, never narrow a lane.
    pub fn surfaces(&self, inputs: &Inputs, survey: &Survey, bands: Vec<Polygon>) -> (Shape, Shape) {
        let lanes = Shape::union(bands);
        if self.faces.is_empty() { return (lanes, Shape::default()); }
        let areas: Vec<_> = inputs.features.iter().filter_map(|f| {
            let Geometry::Area(p) = &f.geometry else { return None };
            let class = f.tag("area:highway")?;
            if f.tag("survey:surface").is_some() || tags::structure(&f.tags) != Structure::Ground { return None; }
            if tags::rank(class) > tags::rank("living_street") && !matches!(class, "service" | "road" | "traffic_island") { return None; }
            if class != "traffic_island" && tags::unpaved(&f.tags) { return None; }
            let layer = f.tag("layer").and_then(|l| l.parse().ok()).unwrap_or(0);
            Some((layer, p, f))
        }).collect();
        let (mut mapped, mut asphalt) = (vec![], vec![]);
        for face in &self.faces {
            let outline = &face.outline;
            if face.flat { asphalt.push(outline.clone()); continue; }
            if areas.is_empty() || face.layer.is_none() { continue; }
            let inner = Shape::from(outline.clone());
            if [&survey.road, &survey.island, &survey.walk].into_iter().any(|s| !s.is_empty() && !inner.and(s).is_empty()) { continue; }
            let mut islands = vec![];
            let bounds = outline.bounds();
            for &(layer, p, f) in &areas {
                if face.layer != Some(layer) || !geom::overlaps(bounds, p.bounds()) { continue; }
                if f.is("area:highway", "traffic_island") {
                    if !p.rings[0].iter().all(|&q| outline.contains(q)) { continue; }
                    islands.push(p.clone());
                    if f.is("traffic_calming", "painted_island") { asphalt.push(p.clone()); }
                } else {
                    // Take both edges of a mapped annulus. For a road that
                    // extends beyond this junction, take only the inside.
                    let ring = p.rings.len() > 1 && whole(p, &inputs.frame) && outline.rings[0].iter().all(|&q| p.contains(q));
                    let surface = Shape::from(p.clone());
                    let road = if ring { surface } else { inner.and(&surface) };
                    if !road.and(&lanes).is_empty() { asphalt.extend(road.0); }
                }
            }
            if islands.is_empty() { continue; }
            let kerb = Shape::union(islands);
            // Only infer a short paved apron to an explicit inner kerb.
            let core = inner.minus(&lanes);
            if core.and(&kerb).is_empty() { continue; }
            if core.minus(&kerb.buffer(3. * inputs.frame.metre(outline.rings[0][0]))).is_empty() {
                asphalt.extend(inner.minus(&kerb).0);
            }
            mapped.extend(kerb.0);
        }
        let pavement = if asphalt.is_empty() { lanes } else { lanes.or(&Shape(asphalt)) };
        (pavement, Shape::union(mapped))
    }
}
