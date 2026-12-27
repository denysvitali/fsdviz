//! Where public roads meet on the map, for the camera that makes room for
//! them ([`crate::render::camera::junction`]). Each tile knows its own
//! ([`find`]), [`Near`] puts those around the car together and tells which
//! lie on our way.
use super::network::{exits, Network, Nodes, Ring, Way};
use crate::analysis::geometry::foot;
use crate::scenery::details::Class;
use glam::Vec2;

/// Roads that part at less than this (the cosine) fork or merge.
const FORK: f32 = 0.82;
/// From the edge of the road we cross to behind the stop line, metres.
const STOP: f32 = 5.;
/// Junctions this wide or less are seen as one, metres between the middles.
const WIDEST: f32 = 45.;
/// Roads and junctions are gathered this far around, metres.
pub const REACH: f32 = 320.;

/// A road that leaves a junction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arm {
    /// Where the middle of the road meets the junction, and where to.
    pub at: Vec2,
    pub dir: Vec2,
    pub half: f32,
    pub class: Class,
}

#[derive(Clone, Debug)]
pub struct Junction {
    pub at: Vec2,
    /// Of the outer kerb of a roundabout, else 0.
    pub ring: f32,
    pub arms: Vec<Arm>,
    /// Up on a bridge or down in a tunnel, with all its roads.
    pub structure: bool,
}

impl Junction {
    /// Metres from the middle to the stop lines.
    pub fn radius(&self) -> f32 {
        if self.ring > 0. { return self.ring + STOP; }
        self.arms.iter().map(|a| self.mouth(a)).fold(0., f32::max)
    }

    /// How far down an arm the last of the roads across it ends.
    fn mouth(&self, arm: &Arm) -> f32 {
        if self.ring > 0. { return STOP; }
        self.arms.iter().map(|b| (b, arm.dir.perp_dot(b.dir).abs())).filter(|(_, sine)| *sine > 0.57)
            .map(|(b, sine)| b.half / sine).fold(0., f32::max) + STOP
    }

    /// The class of the road met by driving in along `dir`: neither the one
    /// we come from nor the one straight on. And whether there is one on.
    pub fn across(&self, dir: Vec2) -> (Option<Class>, bool) {
        let across = self.arms.iter().filter(|a| a.dir.dot(dir).abs() < FORK).map(|a| a.class).max();
        (across, self.arms.iter().any(|a| a.dir.dot(dir) >= FORK))
    }

    /// The corners of its arms and the outside of a ring: what to show.
    fn outline(&self) -> impl Iterator<Item = Vec2> + '_ {
        let corners = self.arms.iter().flat_map(|a| [-a.half, a.half].map(|side| a.at + a.dir * self.mouth(a) + a.dir.perp() * side));
        let ring = (0..if self.ring > 0. { 12 } else { 0 }).map(|i| self.at + Vec2::from_angle(i as f32 * std::f32::consts::TAU / 12.) * self.ring);
        corners.chain(ring)
    }
}

/// Public roads that others cross at grade. Driveways, yards and tracks make
/// no junction, nor does anything on a motorway.
fn public(way: &Way) -> bool {
    way.class >= Class::Living && (way.class != Class::Motorway || way.link)
}

/// One arm per direction. The two sides of a road that divides here are one.
fn distinct(arms: impl Iterator<Item = Arm>) -> Vec<Arm> {
    let mut out: Vec<Arm> = vec![];
    for arm in arms {
        match out.iter_mut().find(|a| a.dir.dot(arm.dir) > FORK) {
            Some(a) => (a.half, a.class) = (a.half.max(arm.half), a.class.max(arm.class)),
            None => out.push(arm),
        }
    }
    out
}

/// The junctions of a tile, from its ways as mapped.
pub(super) fn find(ways: &[Way], nodes: &Nodes, rings: &[Ring]) -> Vec<Junction> {
    let mut found = vec![];
    for node in &nodes.arms {
        if node.len() < 2 || node.iter().any(|&(w, _)| ways[w].ring.is_some()) { continue; }
        // A bridge that only passes over has no end here.
        let ends = |&(w, i): &(usize, usize)| i == 0 || i + 1 == ways[w].line.len();
        let structure = node.iter().all(|&(w, _)| ways[w].structure);
        let arms = distinct(node.iter().filter(|&&(w, _)| public(&ways[w])).filter(|n| structure || !ways[n.0].structure || ends(n))
            .flat_map(|&(w, i)| {
                let way = &ways[w];
                exits(&way.line, i).map(move |dir| Arm { at: way.line[i], dir, half: way.half, class: way.class })
            }).filter(|a| a.dir != Vec2::ZERO));
        if arms.len() >= 3 {
            found.push(Junction { at: arms[0].at, ring: 0., arms, structure });
        }
    }
    for (k, ring) in rings.iter().enumerate() {
        let arms: Vec<_> = ways.iter().filter(|w| public(w)).flat_map(|w| {
            [0, w.line.len() - 1].into_iter().zip(w.rings).filter(move |(_, r)| *r == Some(k))
                .filter_map(|(i, _)| Some(Arm { at: w.line[i], dir: exits(&w.line, i).next()?, half: w.half, class: w.class }))
        }).collect();
        found.push(Junction { at: ring.centre, ring: ring.radius + ring.half, arms, structure: false });
    }
    found
}

/// Junctions seen as one: the carriageways of a divided road, or a
/// roundabout and what lies right before it.
#[derive(Clone, Debug)]
pub struct Cluster {
    pub parts: Vec<Junction>,
    pub outline: Vec<Vec2>,
}

impl Cluster {
    pub fn roundabout(&self) -> bool {
        self.parts.iter().any(|j| j.ring > 0.)
    }
}

#[derive(Clone, Debug)]
struct Street {
    line: Vec<Vec2>,
    oneway: bool,
    ring: bool,
    structure: bool,
}

/// A point of the way we go: metres from the car, negative behind it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Step {
    pub at: Vec2,
    pub meters: f32,
}

/// The streets and junctions around an anchor, in metres east and north.
#[derive(Default)]
pub struct Near {
    streets: Vec<Street>,
    pub clusters: Vec<Cluster>,
    /// Changes with the map, not with the anchor.
    pub version: u64,
}

impl Near {
    /// `networks` with the middle of their tile about the anchor. `above`:
    /// the bridges over our road.
    pub fn gather<'a>(networks: impl Iterator<Item = (Vec2, &'a Network)>, above: impl Fn(Vec2, Vec2) -> bool) -> Self {
        let mut near = Near::default();
        let mut all: Vec<Junction> = vec![];
        for (by, network) in networks {
            for way in &network.ways {
                let line: Vec<Vec2> = way.line.iter().map(|&p| p + by).collect();
                if !line.windows(2).any(|w| foot(Vec2::ZERO, w[0], w[1]).length() < REACH) { continue; }
                let mid = line.len() / 2;
                if way.structure && above(line[mid - 1], line[mid]) { continue; }
                near.streets.push(Street { line, oneway: way.oneway, ring: way.ring.is_some(), structure: way.structure });
            }
            for j in network.junctions.iter().filter(|j| (j.at + by).length() < REACH) {
                let arms = j.arms.iter().map(|a| Arm { at: a.at + by, ..*a });
                // The next tile has those at the border too, with the arms on
                // its side.
                match all.iter_mut().find(|o| o.at.distance(j.at + by) < 2. && (o.ring > 0.) == (j.ring > 0.) && o.structure == j.structure) {
                    Some(o) if o.ring > 0. => o.arms.extend(arms),
                    Some(o) => o.arms = distinct(o.arms.iter().copied().chain(arms)),
                    None => all.push(Junction { at: j.at + by, arms: arms.collect(), ..*j }),
                }
            }
        }
        // The loop at the end of a road is none.
        all.retain(|j| j.ring == 0. || distinct(j.arms.iter().copied()).len() >= 2);
        // Roundabouts first, then the same order from any anchor.
        all.sort_by(|a, b| b.ring.total_cmp(&a.ring).then((a.at.x + a.at.y).total_cmp(&(b.at.x + b.at.y))));
        let mut groups: Vec<Vec<Junction>> = vec![];
        for j in all {
            let joins = |g: &Vec<Junction>| g.iter().all(|o| o.structure == j.structure && o.at.distance(j.at) < WIDEST.max(o.ring + 25.))
                && g.iter().any(|o| o.at.distance(j.at) < o.radius() + j.radius());
            match groups.iter_mut().find(|g| joins(g)) {
                Some(g) => g.push(j),
                None => groups.push(vec![j]),
            }
        }
        near.clusters = groups.into_iter().map(|parts| Cluster { outline: parts.iter().flat_map(Junction::outline).collect(), parts }).collect();
        near
    }

    /// The street at a place, heading along it: which, the piece of it, where,
    /// and whether we follow its line.
    fn street(&self, at: Vec2, heading: Vec2) -> Option<(&Street, usize, Vec2, bool)> {
        self.streets.iter().flat_map(|s| s.line.windows(2).enumerate().map(move |(i, w)| (s, i, w))).filter_map(|(s, i, w)| {
            let q = foot(at, w[0], w[1]);
            let d = q.distance_squared(at);
            if d > 64. { return None; }
            let dir = (w[1] - w[0]).normalize_or_zero();
            let (sine, along) = (dir.perp_dot(heading), dir.dot(heading) > 0.);
            if sine.abs() > 0.5 { return None; }
            // Bridges over us are gone: any other here is the one we are on.
            let odds = if s.structure { -1. } else { 0. } + if s.oneway && !along { 4. } else { 0. };
            Some((d / 16. + sine * sine * 16. + odds, (s, i, q, along)))
        }).min_by(|a, b| a.0.total_cmp(&b.0)).map(|found| found.1)
    }

    /// Whether the road at a place is a bridge or tunnel.
    pub fn structure(&self, at: Vec2, heading: Vec2) -> bool {
        self.street(at, heading).is_some_and(|s| s.0.structure)
    }

    /// The road ahead of `at` for `metres`, straight on where it can. It ends
    /// at a roundabout or a road across: whatever we do there, that comes
    /// first. True where it is a bridge or tunnel.
    pub fn ahead(&self, at: Vec2, heading: Vec2, metres: f32, path: &mut Vec<(Step, bool)>) {
        let Some((mut street, mut i, mut here, mut along)) = self.street(at, heading).filter(|s| !s.0.ring) else { return };
        path.push((Step { at: here, meters: 0. }, street.structure));
        let (mut done, mut dir) = (0., heading);
        // Bounds a loop of short pieces.
        for _ in 0..64 {
            let line = &street.line;
            let rest: &mut dyn Iterator<Item = Vec2> = if along { &mut line[i + 1..].iter().copied() } else { &mut line[..=i].iter().rev().copied() };
            for p in rest {
                let long = p.distance(here);
                if long < 0.05 { continue; }
                done += long;
                (dir, here) = ((p - here) / long, p);
                path.push((Step { at: p, meters: done }, street.structure));
                if done >= metres { return; }
            }
            let next = self.streets.iter().filter(|s| !s.ring && !std::ptr::eq(*s, street)).flat_map(|s| {
                let last = s.line.len() - 1;
                [(s, 0, true), (s, last - 1, false)].into_iter().filter(|(s, _, along)| *along || !s.oneway)
            }).filter_map(|(s, i, along)| {
                let [a, b] = if along { [s.line[0], s.line[1]] } else { [s.line[i + 1], s.line[i]] };
                let cos = (b - a).normalize_or_zero().dot(dir);
                // Each tile rounds its end at a border.
                let gap = a.distance(here);
                (gap < 1. && cos > 0.25).then_some((cos - 0.2 * gap, (s, i, along)))
            }).max_by(|a, b| a.0.total_cmp(&b.0));
            // A tile can go on a little past its border, so that the same road
            // in the next one begins before this one ends.
            let overlap = || self.streets.iter().filter(|s| !s.ring && !std::ptr::eq(*s, street)).find_map(|s| {
                s.line.windows(2).enumerate().find_map(|(i, w)| {
                    let cos = (w[1] - w[0]).normalize_or_zero().dot(dir);
                    let end = if cos > 0. { s.line[s.line.len() - 1] } else { s.line[0] };
                    let ours = cos.abs() > 0.95 && (cos > 0. || !s.oneway) && foot(here, w[0], w[1]).distance_squared(here) < 2.25;
                    (ours && end.distance_squared(here) > 4.).then_some((s, i, cos > 0.))
                })
            });
            let Some(found) = next.map(|n| n.1).or_else(overlap) else { return };
            (street, i, along) = found;
        }
    }
}

/// A cluster on the way.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Passage {
    /// Where the way enters and leaves it, in its metres.
    pub span: [f32; 2],
    /// The [`Junction::across`] of all of it that we drive through.
    pub across: Option<Class>,
    pub on: bool,
}

/// None if the way only passes by, above or below.
pub fn through(cluster: &Cluster, way: &[(Step, bool)]) -> Option<Passage> {
    let mut passage: Option<Passage> = None;
    for j in &cluster.parts {
        let radius = j.radius();
        // We drive over the middle of a crossing, or around it.
        let core = if j.ring > 0. { j.ring + 2. } else { radius - STOP + 2. };
        let near = |r: f32| way.windows(2).filter(move |w| foot(j.at, w[0].0.at, w[1].0.at).distance_squared(j.at) < r * r);
        let Some(first) = near(core).find(|w| w[0].1 == j.structure) else { continue };
        let (across, on) = j.across((first[1].0.at - first[0].0.at).normalize_or_zero());
        let p = passage.get_or_insert(Passage { span: [f32::MAX, f32::MIN], across: None, on: true });
        (p.across, p.on) = (p.across.max(across), p.on && on);
        for w in near(radius) {
            let [(a, _), (b, _)] = [w[0], w[1]];
            let d = b.at - a.at;
            let long = d.length();
            if long < 1e-3 { continue; }
            // Where the piece cuts the circle.
            let mid = (j.at - a.at).dot(d) / long;
            let half = (radius * radius - (a.at + d * (mid / long)).distance_squared(j.at)).max(0.).sqrt();
            let [enter, leave] = [mid - half, mid + half].map(|s| a.meters + s.clamp(0., long) / long * (b.meters - a.meters));
            p.span = [p.span[0].min(enter), p.span[1].max(leave)];
        }
    }
    passage.filter(|p| p.span[0] <= p.span[1])
}

#[cfg(test)]
mod tests;
