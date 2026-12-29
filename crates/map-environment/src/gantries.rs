//! Free-flow toll readers. Each mapped point belongs to a carriageway.
//! A pair across a median shares a span, with both feet on the outer verges.
use crate::tags::{hidden, length, metres, one_of, yes};
use map_core::geom::{self, Rows};
use map_core::{Environment, Evidence, Feature, Frame, Geometry, Ground, Id, Inputs, Kind, Material, Model, Polygon, Prop, Road, Roads, Shape, Structure, P};

/// In the unit's frame, looking along the direction of the first mapped
/// approach. Elevations are absolute metres above sea level.
#[derive(Clone, Debug, PartialEq)]
pub struct TollGantry {
    /// The smaller node id for a shared span.
    pub id: Id,
    pub left: P,
    pub right: P,
    /// Ground at the centres of the left and right posts, respectively.
    pub foot: [f64; 2],
    /// The lowest overhead part, including the readers.
    pub underside: f64,
    /// Lane centres on the beam axis, from left to right.
    pub readers: Vec<P>,
}

// The support fits in a 36 cm radius. The beam and equipment reach 75 cm
// along the road, up to 1.25 m above the underside. A 90 cm capsule about
// the axis covers even the outside corners.
const POST: f64 = 0.46;
const BEAM: f64 = 0.9;
const MAX_SPAN: f64 = 42.;
// A 26 m surveyed crown can widen by 35% in sparse woods, then the
// outer corners of its leaf cards reach 1.1 times that width.
const CROWN_REACH: f64 = 40.;
/// A central reservation may be grass, with no mapped or raised island.
const MEDIAN: f64 = 14.;

#[derive(Clone, Copy)]
struct Approach<'a> {
    id: Id,
    /// Incoming and outgoing road. Usually one continuous way.
    parts: [usize; 2],
    /// The motorway side at a change of class, for matching directions.
    road: &'a Road,
    at: P,
    along: P,
}

fn open(f: &Feature) -> bool {
    !hidden(f) && !one_of(f, "location", &["bridge", "tunnel"])
        && f.tag("layer").is_none_or(|v| v.trim() == "0")
        && !["bridge", "covered", "tunnel", "construction", "proposed", "disused", "abandoned"].iter().any(|k| yes(f, k))
        && !["motor_vehicle", "vehicle", "access"].iter().any(|k| f.is(k, "no"))
}

fn mainlines(a: &Road, b: &Road) -> bool {
    [a, b].iter().all(|r| matches!(r.class.as_str(), "motorway" | "trunk"))
}

/// Match the source node to its own way before projecting it. A motorway
/// mapped along a lane divider may have moved by more than a metre.
fn approach<'a>(inputs: &Inputs, roads: &'a Roads, f: &Feature) -> Option<Approach<'a>> {
    if !f.is("highway", "toll_gantry") || f.evidence != Evidence::Mapped
        || f.id != Id::new(Kind::OsmNode, f.id.number()) || !open(f) || yes(f, "barrier") { return None; }
    let Geometry::Point(p) = f.geometry else { return None };
    if !p.is_finite() || p.abs().max_element() > inputs.frame.side / 2. + MAX_SPAN + CROWN_REACH + BEAM { return None; }
    let m = inputs.frame.metre(p);
    let mut ways = inputs.features.iter().filter(|way| {
        matches!(&way.geometry, Geometry::Line(nodes) if way.tag("highway").is_some()
            && nodes.iter().any(|&(id, q)| id == f.id.number() && p.distance(q) < 0.05 * m))
    });
    let part = |way: &Feature| {
        if !open(way) || way.tag("lanes:both_ways").is_some_and(|v| v.trim() != "0") { return None; }
        let mut parts = roads.roads.iter().enumerate().filter(|(_, r)| r.id == way.id)
            .filter_map(|(i, r)| {
                let (s, d) = geom::project(&r.line, p);
                let limit = if way.tag("placement").is_some() { r.width / 2. } else { 0.6 * m };
                (d <= limit).then_some((i, r, s))
            });
        let (index, road, s) = parts.next()?;
        if parts.next().is_some() || road.structure != Structure::Ground || road.layer != 0 || road.roundabout || road.unpaved
            || !matches!(road.class.as_str(), "motorway" | "trunk" | "motorway_link" | "trunk_link")
            || !(1..=6).contains(&road.lanes) || way.tag("lanes")?.trim().parse::<u32>().ok()? != road.lanes
            || road.carriageway() != [road.width / 2., -road.width / 2.]
            || roads.toll_tapers.contains_key(&index) { return None; }
        // The same total width can conceal unequal lanes. Check the
        // individual widths before placing evenly spaced readers.
        let pitch = road.width / (f64::from(road.lanes) * m);
        let matches = |v: &str| metres(v).is_some_and(|w| (w - pitch).abs() < 0.02);
        let widths = ["width:lanes", "width:lanes:forward", "width:lanes:backward"];
        if !(2.7..=4.5).contains(&pitch)
            || way.tag("width:lanes").is_some_and(|list| list.split('|').count() != road.lanes as usize)
            || widths.iter().filter_map(|key| way.tag(key)).any(|list| !list.split('|').all(matches)) { return None; }
        Some((index, road, s))
    };
    let mut incoming = part(ways.next()?)?;
    let mut outgoing = incoming;
    if let Some(way) = ways.next() {
        // A gantry may mark the boundary of the tolled section. Only
        // follow a straight continuation with the very same lanes.
        outgoing = part(way)?;
        if incoming.1.from == f.id.number() { std::mem::swap(&mut incoming, &mut outgoing); }
        let (a, b) = (incoming.1, outgoing.1);
        // A motorway may become a trunk road at the toll boundary.
        // Their default lane widths differ even on the same pavement.
        let defaults = a.class != b.class && mainlines(a, b)
            && a.width_evidence == Evidence::Inferred && b.width_evidence == Evidence::Inferred;
        if ways.next().is_some() || a.to != f.id.number() || b.from != f.id.number()
            || !a.oneway || !b.oneway || a.lanes != b.lanes
            || !defaults && (a.class != b.class || (a.width - b.width).abs() > 0.1 * m)
            || a.line.last()?.distance(*b.line.first()?) > 0.05 * m { return None; }
        incoming.2 = geom::length(&a.line);
        outgoing.2 = 0.;
    }
    let ((i, road, s), (j, next, t)) = (incoming, outgoing);
    let reach = 4. * m;
    if s < reach || geom::length(&next.line) - t < reach { return None; }
    let at = geom::at(&road.line, s)?.0;
    let before = geom::at(&road.line, s - reach)?.0;
    let after = geom::at(&next.line, t + reach)?.0;
    let along = (after - before).try_normalize()?;
    let road = if next.class == "motorway" { next } else { road };
    ((after - before).length() >= 1.998 * reach).then_some(Approach { id: f.id, parts: [i, j], road, at, along })
}

impl Approach<'_> {
    /// The other carriageway must be directly opposite and on our left.
    fn paired(self, other: Self, frame: &Frame) -> bool {
        if !self.road.oneway || !other.road.oneway || self.road.class != other.road.class || self.along.dot(other.along) > -0.996 { return false; }
        let m = frame.metre((self.at + other.at) / 2.);
        let along = (self.along - other.along).normalize();
        let offset = other.at - self.at;
        let gap = along.perp_dot(offset) - (self.road.width + other.road.width) / 2.;
        offset.dot(along).abs() <= 2. * m && (0. ..=MEDIAN * m).contains(&gap)
    }

    /// If only one direction is tagged or the points are staggered, don't
    /// plant a post between two parallel carriageways.
    fn divided(self, road: &Road, m: f64) -> bool {
        if !self.road.oneway || !road.oneway || self.road.class != road.class && !mainlines(self.road, road) { return false; }
        let far = self.at + self.along.perp() * (self.road.width / 2. + MEDIAN * m);
        let median = Zone([self.at, far], road.width / 2. + BEAM);
        road.line.windows(2).any(|w| {
            let direction = w[1] - w[0];
            direction.dot(self.along) < -0.99 * direction.length() && median.edge(w[0], w[1])
        })
    }
}

/// Distances to asphalt edges on this ray. An edge can occupy several rows.
fn crossings(pavement: &Rows, p: P, out: P, limit: f64) -> impl Iterator<Item = f64> + '_ {
    let end = p + out * limit;
    pavement.edges([p.min(end), p.max(end)]).filter_map(move |[a, b]| {
        let (u, v) = (out.perp_dot(a - p), out.perp_dot(b - p));
        ((u > 0.) != (v > 0.)).then(|| out.dot(a.lerp(b, u / (u - v)) - p))
    }).filter(move |&d| d > 0. && d <= limit)
}

/// First edge of this carriageway, including its paved shoulder. The usual
/// motorway rail stands 65 cm beyond the edge. Leave room behind it.
fn post(pavement: &Rows, p: P, out: P, half: f64, m: f64) -> Option<P> {
    if !pavement.contains(p) { return None; }
    let edge = crossings(pavement, p, out, half + 5.1 * m).reduce(f64::min)?;
    if edge < half - 0.4 * m { return None; }
    Some(p + out * (edge + 1.5 * m))
}

/// A centre segment with a circular margin. Also used for a single foot.
/// Testing complete edges catches even a diagonal fence between the posts.
#[derive(Clone, Copy)]
struct Zone([P; 2], f64);

impl Zone {
    fn point(self, p: P) -> bool {
        geom::project(&self.0, p).1 <= self.1
    }

    fn edge(self, c: P, d: P) -> bool {
        let Self([a, b], gap) = self;
        if !geom::overlaps([a.min(b) - gap, a.max(b) + gap], [c.min(d), c.max(d)]) { return false; }
        let straddles = |a: P, b: P, c: P, d: P| (b - a).perp_dot(c - a) * (b - a).perp_dot(d - a) < 0.;
        straddles(a, b, c, d) && straddles(c, d, a, b)
            || self.point(c) || self.point(d) || geom::project(&[c, d], a).1 <= gap || geom::project(&[c, d], b).1 <= gap
    }

    fn area(self, area: &Polygon) -> bool {
        let Self([a, b], gap) = self;
        geom::overlaps([a.min(b) - gap, a.max(b) + gap], area.bounds()) && (area.contains(a)
            || area.rings.iter().any(|r| (0..r.len()).any(|i| self.edge(r[i], r[(i + 1) % r.len()]))))
    }

    fn hits(self, f: &Feature) -> bool {
        match &f.geometry {
            Geometry::Point(p) => self.point(*p),
            Geometry::Line(line) => line.windows(2).any(|w| self.edge(w[0].1, w[1].1)),
            Geometry::Area(a) => self.area(a),
        }
    }
}

impl TollGantry {
    fn beam(&self, extra: f64) -> Zone {
        Zone([self.right, self.left], BEAM + extra)
    }

    fn posts(&self, extra: f64) -> [Zone; 2] {
        [self.left, self.right].map(|p| Zone([p, p], POST + extra))
    }

    fn stands_on(&self, shape: &Shape) -> bool {
        self.posts(0.).into_iter().any(|z| shape.0.iter().any(|a| z.area(a)))
    }

    fn blocked(&self, f: &Feature) -> bool {
        if one_of(f, "barrier", &["toll_booth", "border_control"]) { return self.beam(20.).hits(f); }
        if one_of(f, "natural", &["tree", "tree_row"]) || f.is("scan", "yes") {
            return self.beam(length(f, "diameter_crown").unwrap_or(10.) / 2.).hits(f);
        }
        if yes(f, "building") || yes(f, "building:part") || yes(f, "bridge") || yes(f, "tunnel")
            || yes(f, "covered") || yes(f, "power") || crate::is_noise_screen(f)
            || one_of(f, "man_made", &["bridge", "canopy", "tower", "mast"])
            || one_of(f, "highway", &["street_lamp", "traffic_signals", "crossing"]) {
            return self.beam(0.5).hits(f);
        }
        if yes(f, "barrier") {
            let half = length(f, "width").unwrap_or(1.) / 2.;
            if length(f, "height").is_some_and(|h| h >= 4.) { return self.beam(half).hits(f); }
            return self.posts(half).into_iter().any(|z| z.hits(f));
        }
        if yes(f, "railway") || yes(f, "waterway") || f.is("natural", "water") || yes(f, "area:highway")
            || one_of(f, "highway", &["footway", "cycleway", "path", "steps", "track", "pedestrian", "bridleway"]) {
            return self.posts(length(f, "width").unwrap_or(4.) / 2.).into_iter().any(|z| z.hits(f));
        }
        false
    }

    fn conflicts(&self, p: &Prop) -> bool {
        // The renderer's rotating leaf cards extend beyond the
        // nominal crown. Bound their corners at every level of detail,
        // including the shader's variation. Zero means the usual size.
        let width = |usual| if p.width > 0. { p.width } else { usual };
        let radius = match p.model {
            Model::TreeBroadleaf => width(6.5) * 1.1,
            Model::TreeConifer => width(5.5),
            Model::TreePalm => width(3.8) * 0.75,
            Model::Shrub => width(1.7) * 1.25,
            Model::Lamp | Model::LampWall => p.width.max(1.4) + 0.2,
            _ => p.width / 2.,
        };
        self.beam(radius).point(p.at)
    }

    /// Check every remaining object, including any trees still present.
    pub fn clear(&self, environment: &Environment) -> bool {
        self.clear_except(environment, |_| false)
    }

    fn clear_except(&self, environment: &Environment, ignore: impl Fn(&Prop) -> bool) -> bool {
        let beam = self.beam(0.);
        !environment.props.iter().any(|p| !ignore(p) && self.conflicts(p))
            && !environment.water.iter().any(|(area, _)| self.stands_on(area))
            && !environment.land.iter().any(|(material, area)| *material == Material::Asphalt && self.stands_on(area))
            && !environment.buildings.iter().any(|b| beam.area(&b.polygon))
            && !environment.platforms.iter().any(|p| beam.area(&p.polygon))
            && !environment.barriers.iter().any(|b| {
                // The detailed mesh dresses a hedge with shrubs 1.12
                // times its thickness. Those plants belong to the barrier.
                let half = if b.material == Material::Woodland { b.thickness.max(0.48) * 1.12 * 1.25 } else { b.thickness / 2. };
                b.line.windows(2).any(|w| self.posts(half).into_iter().any(|z| z.edge(w[0], w[1]))
                    || (b.height >= 4. || !b.tops.is_empty()) && self.beam(half).edge(w[0], w[1]))
            })
            && !environment.wires.iter().any(|w| w.line.windows(2).any(|l| beam.edge(l[0], l[1])))
    }
}

/// Ground is planar inside each triangle, so its highest point under the
/// full depth of the equipment is one of the clipped vertices.
fn underside(ground: &Ground, left: P, right: P, along: P, m: f64) -> Option<f64> {
    let (u, v) = (along * (0.75 * m), along.perp() * (0.36 * m));
    let [a, b, c, d] = [right - v - u, right - v + u, left + v + u, left + v - u];
    let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
    for tri in [[a, b, c], [a, c, d]] {
        ground.cut(tri, |part| {
            for &p in part {
                let z = ground.at(p);
                if !z.is_finite() { high = f64::INFINITY; return; }
                low = low.min(z);
                high = high.max(z);
            }
        });
    }
    (high.is_finite() && high - low <= 2.).then_some(high + 5.6)
}

/// The structure can be a separate way above the road. Accept exact
/// membership, or two explicit toll nodes on the same straight beam.
fn same_gantry(f: &Feature, a: Approach, b: Option<Approach>, m: f64) -> bool {
    if f.tag("traffic_sign").is_some() { return false; }
    if f.id == a.id || b.is_some_and(|r| f.id == r.id) { return true; }
    let Geometry::Line(nodes) = &f.geometry else { return false };
    let attached = |r: Approach| nodes.iter().any(|n| n.0 == r.id.number());
    if attached(a) && b.is_none_or(attached) { return true; }
    let (Some(b), [first, .., last]) = (b, nodes.as_slice()) else { return false };
    let axis = Zone([first.1, last.1], 0.15 * m);
    axis.point(a.at) && axis.point(b.at) && nodes.iter().all(|n| axis.point(n.1))
}

fn fit(inputs: &Inputs, roads: &Roads, ground: &Ground, pavement: &Rows, a: Approach, b: Option<Approach>) -> Option<TollGantry> {
    let (centre, along) = b.map_or((a.at, a.along), |b| ((a.at + b.at) / 2., (a.along - b.along).normalize()));
    let m = inputs.frame.metre(centre);
    let across = along.perp();
    // Intersect the lane axes with one transverse line. A slight stagger
    // of the nodes must not pull the equipment out from under the beam.
    let lane = |r: Approach, by: f64| {
        let offset = r.along.perp_dot(r.at - centre) + by;
        centre + across * (offset / along.dot(r.along))
    };
    // Use the width on the side under the beam. Within a centimetre of
    // the boundary take the incoming side in both neighbouring units.
    let under = |r: Approach| {
        let downstream = (lane(r, 0.) - r.at).dot(r.along) > 0.01 * m;
        &roads.roads[r.parts[usize::from(downstream)]]
    };
    let l = b.unwrap_or(a);
    let (from, to) = (lane(a, 0.), lane(l, 0.));
    if b.is_some() {
        // There can be two inner edges or continuous pavement. A third
        // strip between the roads may have no centre line in the graph.
        let mut edges: Vec<_> = crossings(pavement, from, across, from.distance(to)).collect();
        edges.sort_by(f64::total_cmp);
        edges.dedup();
        if edges.len() > 2 { return None; }
    }
    let left = post(pavement, to, across, under(l).width / 2., m)?;
    let right = post(pavement, from, -across, under(a).width / 2., m)?;
    if left.distance(right) > MAX_SPAN * m { return None; }
    let mut readers = vec![];
    for r in [Some(a), b].into_iter().flatten() {
        let road = under(r);
        for k in 0..road.lanes {
            let by = road.width * (0.5 - (f64::from(k) + 0.5) / f64::from(road.lanes));
            let p = lane(r, by);
            if !pavement.contains(p) || roads.island.contains(p) || roads.sidewalk.contains(p) { return None; }
            readers.push(p);
        }
    }
    readers.sort_by(|p, q| q.dot(across).total_cmp(&p.dot(across)));
    let span = TollGantry {
        id: a.id, left, right, readers, foot: [left, right].map(|p| ground.floor(p)),
        underside: underside(ground, left, right, along, m)?,
    };
    if [&roads.asphalt, &roads.sidewalk, &roads.island].into_iter().any(|shape| span.stands_on(shape)) { return None; }
    let beam = span.beam(0.);
    // A booth approach can extend well beyond the barrier node. Its
    // measured channels replace the ordinary lane centres.
    if roads.toll_fans.iter().any(|f| beam.area(&f.apron)) || roads.toll_slabs.0.iter().any(|p| beam.area(p)) { return None; }
    if roads.decks.iter().any(|d| d.outline.0.iter().any(|p| beam.area(p)))
        || ground.cuts.iter().any(|c| c.shape.0.iter().any(|p| beam.area(p))) { return None; }
    for (i, road) in roads.roads.iter().enumerate() {
        if b.is_none() && a.divided(road, m) { return None; }
        if a.parts.contains(&i) || b.is_some_and(|b| b.parts.contains(&i)) { continue; }
        // No third carriageway. Leave extra room around a single span.
        let gap = road.width / 2. + if b.is_none() { 3. * m } else { 0. };
        if road.line.windows(2).any(|w| span.beam(gap).edge(w[0], w[1])) { return None; }
    }
    for f in &inputs.features {
        // A tag identifying this same gantry excuses only that tag. A
        // roof or fence on the same way must still block the placement.
        if span.blocked(f) || f.is("man_made", "gantry") && span.beam(0.5).hits(f) && !same_gantry(f, a, b, m) { return None; }
    }
    Some(span)
}

// Only the individual plants that were filled in. Mapped rows still
// constrain the footprint in blocked(), even when their spacing is inferred.
fn generated_plant(p: &Prop) -> bool {
    matches!(p.evidence, Evidence::Procedural | Evidence::Inferred)
        && matches!(p.model, Model::TreeBroadleaf | Model::TreeConifer | Model::TreePalm | Model::Shrub)
}

/// Wait until all utilities and other obstacles have their final positions.
/// A rejected span must not open a gap in the trees. A neighbouring unit
/// may own the entire beam while a crown here overhangs it.
pub(super) fn reserve(inputs: &Inputs, roads: &Roads, ground: &Ground, environment: &mut Environment) {
    for span in placements(inputs, roads, ground, CROWN_REACH) {
        if span.clear_except(environment, generated_plant) {
            environment.props.retain(|p| !generated_plant(p) || !span.conflicts(p));
        }
    }
}

/// Fit free-flow readers only at explicit, attached toll nodes. A span
/// crossing a unit edge is drawn whole by the tile containing its centre.
/// Check [`TollGantry::clear`] against the finished environment before drawing.
pub fn toll_gantries(inputs: &Inputs, roads: &Roads, ground: &Ground) -> Vec<TollGantry> {
    placements(inputs, roads, ground, 0.)
}

fn placements(inputs: &Inputs, roads: &Roads, ground: &Ground, margin: f64) -> Vec<TollGantry> {
    let mut approaches: Vec<_> = inputs.features.iter().filter_map(|f| approach(inputs, roads, f)).collect();
    if approaches.is_empty() { return vec![]; }
    approaches.sort_by_key(|a| a.id);
    let pavement = Rows::new(&roads.asphalt);
    let unit = Polygon::rectangle(inputs.frame.bounds(inputs.frame.tile));
    let mut neighbours = None;
    let mut out = vec![];
    for &a in &approaches {
        let m = inputs.frame.metre(a.at);
        let mut opposite = approaches.iter().copied().filter(|&b| a.paired(b, &inputs.frame));
        let b = opposite.next();
        // Both nodes must agree on a unique partner.
        if let Some(b) = b {
            if b.id <= a.id || opposite.next().is_some()
                || approaches.iter().any(|&c| c.id != a.id && b.paired(c, &inputs.frame)) { continue; }
        }
        let Some(span) = fit(inputs, roads, ground, &pavement, a, b) else { continue };
        if !span.beam(margin * m).area(&unit) { continue; }
        if out.iter().any(|other: &TollGantry| other.beam(2. * m).edge(span.left, span.right)) { continue; }
        // Each unit owns only its own props. Account for the far post
        // and any fixed obstacles beyond the edge. Each unit handles
        // its own generated vegetation in reserve().
        let reach = CROWN_REACH * m;
        if span.left.abs().max(span.right.abs()).max_element() + reach >= inputs.frame.side / 2. {
            let wider = neighbours.get_or_insert_with(|| {
                crate::compile(inputs, roads, &mut ground.clone(), (MAX_SPAN + BEAM + margin) * m + reach, &[], &[])
            });
            if !span.clear_except(wider, generated_plant) { continue; }
        }
        out.push(span);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::fixture;

    const DIR: P = P::new(0.8, 0.6);

    fn at(x: f64, y: f64) -> P {
        P::new(30., -40.) + DIR * x + DIR.perp() * y
    }

    fn feature(n: u64, tags: &str, geometry: Geometry) -> Feature {
        let kind = if matches!(geometry, Geometry::Point(_)) { Kind::OsmNode } else { Kind::OsmWay };
        let tags = tags.split_whitespace().filter_map(|s| s.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect();
        Feature { id: Id::new(kind, n), source: 0, evidence: Evidence::Mapped, geometry, tags }
    }

    fn motorway(pair: bool) -> Inputs {
        let mut inputs = fixture::town();
        inputs.features = vec![
            feature(1, "highway=toll_gantry", Geometry::Point(at(0., 0.))),
            feature(3, "highway=motorway lanes=2 oneway=yes toll=yes", Geometry::Line(vec![
                (10, at(-120., 0.)), (1, at(0., 0.)), (11, at(120., 0.)),
            ])),
        ];
        if pair {
            inputs.features.insert(1, feature(2, "highway=toll_gantry", Geometry::Point(at(0.4, 12.))));
            inputs.features.push(feature(4, "highway=motorway lanes=3 oneway=yes placement=right_of:1",
                Geometry::Line(vec![(12, at(120., 12.)), (2, at(0.4, 12.)), (13, at(-120., 12.))])));
        }
        inputs
    }

    fn place(inputs: &Inputs) -> Vec<TollGantry> {
        let (roads, ground) = map_roads::build(inputs);
        toll_gantries(inputs, &roads, &ground)
    }

    #[test]
    fn one_span_for_both_directions_with_readers_on_the_corrected_axes() {
        let mut inputs = motorway(true);
        inputs.features.push(feature(5, "man_made=gantry", Geometry::Line(vec![
            (14, at(0., -8.)), (1, at(0., 0.)), (2, at(0.4, 12.)), (15, at(0.4, 24.)),
        ])));
        let (roads, mut ground) = map_roads::build(&inputs);
        let environment = crate::build(&inputs, &roads, &mut ground);
        let spans = toll_gantries(&inputs, &roads, &ground);
        let [span] = spans.as_slice() else { panic!("{spans:?}") };
        assert!(span.clear(&environment));
        assert_eq!(span.id, inputs.features[0].id);
        assert!((span.left - span.right).normalize().dot(DIR.perp()) > 0.99999);
        assert_eq!(span.readers.len(), 5);
        for (&reader, y) in span.readers.iter().zip([17.625, 13.875, 10.125, 1.875, -1.875]) {
            assert!(reader.distance(at(0.2, y)) < 0.02, "{reader:?} vs {y}");
        }
        for (p, z) in [span.left, span.right].into_iter().zip(span.foot) {
            assert_eq!(z, ground.floor(p));
            for a in 0..64 {
                let q = p + P::from_angle(f64::from(a) * 0.1) * 0.36;
                assert!(!roads.asphalt.contains(q) && !roads.island.contains(q));
            }
        }
        for i in 0..=160 {
            let p = span.left.lerp(span.right, f64::from(i) / 160.);
            for side in [-0.75, 0., 0.75] {
                assert!(span.underside - ground.floor(p + DIR * side) >= 5.59);
            }
        }
    }

    #[test]
    fn an_attached_radio_reader_is_distinct_from_booths_fees_and_signs() {
        let mut tagged = motorway(false);
        tagged.features[0].tags.insert("man_made".into(), "gantry".into());
        assert_eq!(place(&tagged)[0].readers.len(), 2);
        for tags in [
            "toll=yes", "barrier=toll_booth", "barrier=toll_gantry", "man_made=gantry toll=yes",
            "highway=toll_gantry barrier=toll_booth", "highway=toll_gantry natural=tree", "highway=toll_gantry building=roof",
            "highway=toll_gantry tunnel=yes", "highway=toll_gantry covered=yes", "highway=toll_gantry disused=yes",
            "highway=toll_gantry layer=-1", "highway=toll_gantry location=underground", "highway=toll_gantry vehicle=no",
        ] {
            let mut inputs = motorway(false);
            inputs.features[0] = feature(1, tags, Geometry::Point(at(0., 0.)));
            assert!(place(&inputs).is_empty(), "{tags}");
        }
        let mut inputs = motorway(false);
        inputs.features[0].id = Id::new(Kind::OsmNode, 8);
        assert!(place(&inputs).is_empty());
        let mut inputs = motorway(false);
        inputs.features[0].evidence = Evidence::Inferred;
        assert!(place(&inputs).is_empty());
    }

    #[test]
    fn a_separately_mapped_beam_has_to_match_both_toll_nodes() {
        let mut inputs = motorway(true);
        let (roads, ground) = map_roads::build(&inputs);
        let span = toll_gantries(&inputs, &roads, &ground);
        assert_eq!(span.len(), 1);
        let way = |offset| Geometry::Line(vec![(70, at(-0.2, -7.)), (71, at(0.7 + offset, 24.))]);
        inputs.features.push(feature(7, "man_made=gantry layer=1", way(0.)));
        assert_eq!(toll_gantries(&inputs, &roads, &ground), span);
        inputs.features[4].geometry = way(0.8);
        assert!(toll_gantries(&inputs, &roads, &ground).is_empty());
        for tag in ["traffic_sign=variable_message", "building=roof", "barrier=fence"] {
            inputs.features[4] = feature(7, &format!("man_made=gantry {tag}"), way(0.));
            assert!(toll_gantries(&inputs, &roads, &ground).is_empty(), "{tag}");
        }
    }

    #[test]
    fn a_way_boundary_must_continue_the_same_lanes_in_the_same_direction() {
        let mut inputs = motorway(false);
        let tags = "highway=motorway_link oneway=yes lanes=3";
        // The smaller way id is downstream. The upstream one runs
        // against its mapped direction, as permitted by oneway=-1.
        inputs.features[1] = feature(3, tags, Geometry::Line(vec![(1, at(0., 0.)), (11, at(80., 0.))]));
        inputs.features.push(feature(4, "highway=motorway_link oneway=-1 lanes=3",
            Geometry::Line(vec![(1, at(0., 0.)), (10, at(-80., 0.))])));
        let spans = place(&inputs);
        let [span] = spans.as_slice() else { panic!("{spans:?}") };
        assert_eq!(span.readers.len(), 3);
        assert!(span.readers[1].distance(at(0., 0.)) < 0.01);
        assert!((span.left - span.right).normalize().dot(DIR.perp()) > 0.99999);
        for (k, v) in [("lanes", "2"), ("oneway", "-1"), ("covered", "yes"), ("bridge", "yes"), ("tunnel", "yes")] {
            let mut changed = inputs.clone();
            changed.features[1].tags.insert(k.into(), v.into());
            assert!(place(&changed).is_empty(), "{k}={v}");
        }
        inputs.features.push(feature(6, tags, Geometry::Line(vec![(1, at(0., 0.)), (21, at(60., 20.))])));
        assert!(place(&inputs).is_empty());
    }

    #[test]
    fn the_motorway_can_start_at_the_gantry() {
        let mut inputs = motorway(true);
        let fast = "highway=motorway lanes=2 oneway=yes";
        let trunk = "highway=trunk lanes=2 oneway=yes";
        inputs.features.truncate(2);
        inputs.features.extend([
            feature(3, fast, Geometry::Line(vec![(10, at(-100., 0.)), (1, at(0., 0.))])),
            feature(4, trunk, Geometry::Line(vec![(1, at(0., 0.)), (11, at(100., 0.))])),
            feature(5, trunk, Geometry::Line(vec![(12, at(100., 12.)), (2, at(0.4, 12.))])),
            feature(6, fast, Geometry::Line(vec![(2, at(0.4, 12.)), (13, at(-100., 12.))])),
        ]);
        let spans = place(&inputs);
        let [span] = spans.as_slice() else { panic!("{spans:?}") };
        assert_eq!(span.readers.len(), 4);
        for (&reader, y) in span.readers.iter().zip([13.875, 10.125, 1.7, -1.7]) {
            assert!(reader.distance(at(0.2, y)) < 0.02, "{reader:?} vs {y}");
        }
        inputs.features[3].tags.insert("width".into(), "6".into());
        assert!(place(&inputs).is_empty());
    }

    #[test]
    fn no_jumping_an_untagged_carriageway_or_standing_in_its_median() {
        let mut inputs = motorway(true);
        inputs.features.push(feature(5, "highway=service", Geometry::Line(vec![(24, at(-50., 6.)), (25, at(50., 6.))])));
        assert!(place(&inputs).is_empty());
        inputs.features.pop();
        inputs.features.remove(1);
        assert!(place(&inputs).is_empty());
    }

    #[test]
    fn a_wide_grass_median_must_have_one_unambiguous_pair() {
        let mut inputs = motorway(true);
        inputs.features[1].geometry = Geometry::Point(at(1.6, 20.));
        inputs.features[3].geometry = Geometry::Line(vec![(12, at(120., 20.)), (2, at(1.6, 20.)), (13, at(-120., 20.))]);
        let spans = place(&inputs);
        let [span] = spans.as_slice() else { panic!("{spans:?}") };
        assert_eq!(span.readers.len(), 5);
        assert!((span.left - span.right).length() > 35.);
        let (mut roads, ground) = map_roads::build(&inputs);
        roads.asphalt.0.push(Polygon::quad([at(-30., 7.), at(30., 7.), at(30., 11.), at(-30., 11.)]));
        assert!(toll_gantries(&inputs, &roads, &ground).is_empty());
        let mut single = inputs.clone();
        single.features.remove(1);
        assert!(place(&single).is_empty());
        // The far node could belong to either of two nearby nodes.
        let Geometry::Line(way) = &mut inputs.features[2].geometry else { unreachable!() };
        way.insert(2, (8, at(2., 0.)));
        inputs.features.push(feature(8, "highway=toll_gantry", Geometry::Point(at(2., 0.))));
        assert!(place(&inputs).is_empty());
    }

    #[test]
    fn reject_obstacles_even_between_the_readers_or_at_the_edge_of_a_foot() {
        let inputs = motorway(true);
        let (roads, ground) = map_roads::build(&inputs);
        let span = toll_gantries(&inputs, &roads, &ground).remove(0);
        for (tags, geometry) in [
            ("barrier=fence", Geometry::Line(vec![(24, span.left - DIR * 4.), (25, span.left + DIR * 4.)])),
            ("natural=tree", Geometry::Point(span.right - DIR.perp())),
            ("building=roof", Geometry::Area(Polygon::rectangle([at(0.2, 6.) - 0.1, at(0.2, 6.) + 0.1]))),
            ("highway=footway bridge=yes", Geometry::Line(vec![(26, at(-8., 5.)), (27, at(10., 7.))])),
            ("barrier=toll_booth", Geometry::Point(at(-12., 0.))),
        ] {
            let mut copy = inputs.clone();
            copy.features.push(feature(7, tags, geometry));
            assert!(toll_gantries(&copy, &roads, &ground).is_empty(), "{tags}");
        }
    }

    #[test]
    fn the_entire_support_needs_clear_ground_and_the_beam_no_cut() {
        let inputs = motorway(true);
        let (mut roads, mut ground) = map_roads::build(&inputs);
        let span = toll_gantries(&inputs, &roads, &ground).remove(0);
        let p = span.left + DIR * 0.35;
        let edge = Polygon::rectangle([p - 0.02, p + 0.02]);
        for n in 0..3 {
            let mut changed = roads.clone();
            [&mut changed.sidewalk, &mut changed.island, &mut changed.asphalt][n].0.push(edge.clone());
            assert!(toll_gantries(&inputs, &changed, &ground).is_empty());
        }
        let p = span.left.lerp(span.right, 0.4) + DIR * 0.72;
        let strip = Shape::from(Polygon::rectangle([p - 0.04, p + 0.04]));
        ground.cuts.push(map_core::Cut::new(0, strip.clone(), Default::default()));
        assert!(toll_gantries(&inputs, &roads, &ground).is_empty());
        ground.cuts.clear();
        roads.decks.push(map_core::Deck {
            structure: Structure::Bridge, layer: 1, line: vec![], heights: vec![], outline: strip,
            asphalt: Shape::default(), roads: vec![], bore: Default::default(),
        });
        assert!(toll_gantries(&inputs, &roads, &ground).is_empty());
    }

    #[test]
    fn the_same_total_width_can_hide_unequal_lanes() {
        let mut inputs = motorway(false);
        for (list, count) in [("3.5|3.5", 1), ("3|4", 0), ("3.5|", 0), ("3.75", 0)] {
            inputs.features[1].tags.insert("width:lanes".into(), list.into());
            assert_eq!(place(&inputs).len(), count, "{list}");
        }
    }

    #[test]
    fn a_reader_needs_a_through_lane_clear_of_booth_approaches() {
        let inputs = motorway(false);
        let (mut roads, ground) = map_roads::build(&inputs);
        let p = toll_gantries(&inputs, &roads, &ground)[0].readers[0];
        let strip = Polygon::rectangle([p - 0.25, p + 0.25]);
        for n in 0..3 {
            let mut changed = roads.clone();
            [&mut changed.sidewalk, &mut changed.island, &mut changed.toll_slabs][n].0.push(strip.clone());
            assert!(toll_gantries(&inputs, &changed, &ground).is_empty());
        }
        roads.toll_fans.push(map_core::TollFan {
            booth: Id::new(Kind::OsmNode, 40), register: None, centre: at(30., 0.), along: DIR,
            channels: 3, pitch: 5., edges: map_core::TollEdges::InteriorOnly, approach: [31.; 2], merges: [None; 2], bars: vec![], noses: vec![],
            apron: Polygon::quad([at(-1., -7.5), at(61., -7.5), at(61., 7.5), at(-1., 7.5)]),
        });
        assert!(toll_gantries(&inputs, &roads, &ground).is_empty());
    }

    #[test]
    fn the_highest_ground_under_the_full_depth_sets_the_clearance() {
        let (_, mut ground) = map_roads::build(&motorway(false));
        let i = ground.heights.len() / 2;
        let p = ground.node(i) + DIR * 0.7;
        let height = |g: &Ground| underside(g, p + DIR.perp() * 9., p - DIR.perp() * 8., DIR, 1.);
        ground.heights.fill(450.);
        ground.heights[i] += 1.7;
        assert!((height(&ground).unwrap() - 457.3).abs() < 1e-6);
        ground.heights[i] += 0.6;
        assert_eq!(height(&ground), None);
        ground.heights[i] = f64::NAN;
        assert_eq!(height(&ground), None);
    }

    #[test]
    fn check_generated_objects_as_well_as_mapped_ones() {
        use map_core::Barrier;
        let span = place(&motorway(true)).remove(0);
        let mut env = Environment::default();
        let mid = span.left.lerp(span.right, 0.5);
        let line = |p: P| vec![p - DIR * 4., p + DIR * 4.];
        env.barriers.push(Barrier { id: span.id, material: Material::Metal, line: line(mid), height: 0.75, thickness: 0.12, tops: vec![] });
        assert!(span.clear(&env));
        env.barriers[0].height = 6.;
        assert!(!span.clear(&env));
        env.barriers[0].height = 0.75;
        env.barriers[0].line = line(span.right - DIR.perp() * 0.4);
        assert!(!span.clear(&env));
        env.barriers[0].line = line(span.right - DIR.perp() * 1.);
        assert!(span.clear(&env));
        env.barriers[0].material = Material::Woodland;
        assert!(!span.clear(&env));
        env.barriers.clear();
        env.props.push(Prop {
            model: Model::TreeBroadleaf, at: span.left + DIR * 7., yaw: 0., width: 7., height: 11.,
            evidence: Evidence::Procedural, foot: None, crown: 0.,
        });
        assert!(!span.clear(&env));
        env.props[0].width = 0.;
        assert!(!span.clear(&env));
        env.props[0].at = span.left + DIR * 8.5;
        assert!(span.clear(&env));
        env.props[0].model = Model::Lamp;
        env.props[0].at = mid + DIR * 2.4;
        assert!(!span.clear(&env));
        env.props.clear();
        let patch = Shape::from(Polygon::rectangle([span.left - 0.2, span.left + 0.2]));
        env.land.push((Material::Asphalt, patch.clone()));
        assert!(!span.clear(&env));
        env.land.clear();
        env.water.push((patch, 450.));
        assert!(!span.clear(&env));
    }

    #[test]
    fn only_generated_plants_in_the_way_of_a_clear_span_yield() {
        let inputs = motorway(true);
        let (roads, ground) = map_roads::build(&inputs);
        let span = toll_gantries(&inputs, &roads, &ground).remove(0);
        let plant = Prop {
            model: Model::TreeBroadleaf, at: span.left + DIR * 7., yaw: 0., width: 7., height: 11.,
            evidence: Evidence::Procedural, foot: None, crown: 0.,
        };
        let neighbour = Prop { at: span.left + DIR * 9., ..plant.clone() };
        let row = Prop { model: Model::TreeConifer, at: span.right, evidence: Evidence::Inferred, ..plant.clone() };
        let mut env = Environment { props: vec![plant.clone(), neighbour.clone(), row], ..Environment::default() };
        assert!(!span.clear(&env));
        for (model, evidence) in [
            (Model::TreeBroadleaf, Evidence::Mapped), (Model::TreeConifer, Evidence::Measured),
            (Model::TreePalm, Evidence::Surveyed), (Model::TreeBroadleaf, Evidence::Detected),
            (Model::StreetCabinet, Evidence::Inferred), (Model::Lamp, Evidence::Procedural),
        ] {
            let mut blocked = env.clone();
            blocked.props.push(Prop { model, evidence, at: span.right, ..plant.clone() });
            let before = blocked.props.clone();
            reserve(&inputs, &roads, &ground, &mut blocked);
            assert_eq!(blocked.props, before);
            assert!(!span.clear(&blocked));
        }
        reserve(&inputs, &roads, &ground, &mut env);
        assert_eq!(env.props, [neighbour]);
        assert!(span.clear(&env));
    }

    #[test]
    fn rejected_spans_leave_the_woods_intact() {
        let inputs = motorway(false);
        let span = place(&inputs).remove(0);
        let p = span.left;
        let woods = feature(5, "landuse=forest", Geometry::Area(Polygon::rectangle([p - 35., p + 35.])));
        for tag in ["highway=footway", "highway=bridleway", "highway=motorway_link lanes=1", "highway=service", "power=line", "natural=tree_row"] {
            let mut inputs = inputs.clone();
            inputs.features.push(woods.clone());
            inputs.features.push(feature(6, tag, Geometry::Line(vec![(20, p - DIR * 50.), (21, p + DIR * 50.)])));
            let (roads, mut ground) = map_roads::build(&inputs);
            let before = crate::compile(&inputs, &roads, &mut ground.clone(), 0., &[], &[]);
            let env = crate::build(&inputs, &roads, &mut ground);
            assert!(toll_gantries(&inputs, &roads, &ground).is_empty(), "{tag}");
            assert!(before.props.iter().any(generated_plant));
            assert_eq!(env.props, before.props, "{tag}");
        }
    }

    #[test]
    fn both_units_leave_room_for_the_same_beam_in_a_forest() {
        let south = fixture::town().frame;
        let mut north = south.tile;
        north.y -= 1;
        let frames = [south, Frame::new(north)];
        let build = |frame: Frame, shift: f64, mapped| {
            let mut inputs = fixture::town();
            inputs.frame = frame;
            let p = |x, y| {
                let (lat, lon) = south.unproject(P::new(x, south.side / 2. + y + shift));
                frame.project(lat, lon)
            };
            let tags = "highway=motorway oneway=yes lanes=2";
            inputs.features = vec![
                feature(1, "highway=toll_gantry", Geometry::Point(p(0., -6.))),
                feature(2, "highway=toll_gantry", Geometry::Point(p(0., 6.))),
                feature(3, tags, Geometry::Line(vec![(10, p(-110., -6.)), (1, p(0., -6.)), (11, p(120., -6.))])),
                feature(4, tags, Geometry::Line(vec![(12, p(120., 6.)), (2, p(0., 6.)), (13, p(-120., 6.))])),
            ];
            let strip = Polygon::rectangle([p(-50., 11.), p(50., 60.)]);
            inputs.features.push(feature(5, "landuse=forest", Geometry::Area(strip)));
            if mapped {
                // The trunk misses the frame, but its drawn crown does not.
                inputs.features.push(feature(6, "natural=tree diameter_crown=10", Geometry::Point(p(8., 16.))));
            }
            let (roads, mut ground) = map_roads::build(&inputs);
            ground.heights.fill(400.);
            let before = crate::compile(&inputs, &roads, &mut ground.clone(), 0., &[], &[]);
            let env = crate::build(&inputs, &roads, &mut ground);
            if mapped {
                assert_eq!(env.props, before.props);
            } else if frame.tile == north {
                assert!(env.props.len() < before.props.len());
            }
            toll_gantries(&inputs, &roads, &ground).into_iter().filter(|s| s.clear(&env)).map(|s| {
                let (lat, lon) = frame.unproject(s.left);
                (s.id, south.project(lat, lon))
            }).collect::<Vec<_>>()
        };
        let [a, b] = frames.map(|frame| build(frame, 0., false));
        assert_eq!((a.len(), b.len()), (1, 1));
        assert_eq!(a[0].0, b[0].0);
        assert!(a[0].1.distance(b[0].1) < 0.01);
        // Only overhanging foliage reaches the unit containing the gantry.
        assert_eq!(frames.map(|frame| build(frame, -16., false).len()), [1, 0]);
        assert_eq!(frames.map(|frame| build(frame, 0., true).len()), [0, 0]);
    }
}
