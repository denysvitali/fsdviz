//! Our road may itself be a bridge or a tunnel. The scene's ground follows
//! the drive, so a surface road that passes under that deck or over the tunnel
//! must not join it there, unless the land below is sunk (bridges/hollow.rs).
//! Service roads are hidden whole: the ends a cut leaves lead nowhere. Larger
//! roads keep a gap, to show what's below.
use super::bridges::{Overhead, ALONGSIDE};
use super::street_map::raster::Segment;
use crate::scenery::details::Class;
use glam::Vec2;

/// Route needed on a structure before it counts as the road we're on,
/// metres. Short structures need half their length.
const SHARED: f32 = 12.0;
const SAMPLE: f32 = 4.0;
/// Map and GPS disagreement allowed beside a structure.
const SLACK: f32 = 4.0;
/// Cut surface roads this far beyond the deck's edge, so their ends don't
/// read as turnings off it.
const CLEAR: f32 = 20.0;
/// Junctions at the abutments are real: cuts stay inside the span.
const ABUTMENT: f32 = 3.0;
const MAX_CUTS: usize = 64;

/// Distance to the edge, if it runs alongside `heading` within `reach`.
fn beside(p: Vec2, heading: Vec2, [a, b]: [Vec2; 2], reach: f32) -> Option<f32> {
    if p.cmplt(a.min(b) - reach).any() || p.cmpgt(a.max(b) + reach).any() || heading.perp_dot((b - a).normalize_or_zero()).abs() >= ALONGSIDE {
        return None;
    }
    let ab = b - a;
    let d = p.distance(a + ab * ((p - a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0., 1.));
    (d <= reach).then_some(d)
}

fn length(line: &[Vec2]) -> f32 {
    line.windows(2).map(|e| e[0].distance(e[1])).sum()
}

/// Metres of route running on `line`, apart from the samples `claimed` by
/// something nearer (given the point, heading and distance to the line).
fn shared(route: &[Vec2], line: &[Vec2], reach: f32, claimed: impl Fn(Vec2, Vec2, f32) -> bool) -> f32 {
    let mut shared = 0.0;
    for pair in route.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let (heading, long) = ((b - a).normalize_or_zero(), a.distance(b));
        if heading == Vec2::ZERO {
            continue;
        }
        let steps = ((long / SAMPLE).ceil() as usize).clamp(1, 128);
        for step in 0..steps {
            let p = a.lerp(b, (step as f32 + 0.5) / steps as f32);
            let near = line.windows(2).filter_map(|e| beside(p, heading, [e[0], e[1]], reach)).min_by(f32::total_cmp);
            if near.is_some_and(|d| !claimed(p, heading, d)) {
                shared += long / steps as f32;
            }
        }
    }
    shared
}

/// Whether the route runs on the structure. Each stretch of it goes to the
/// nearest road alongside, so a street under a viaduct keeps its junctions.
fn drives(route: &[Vec2], line: &[Vec2], half: f32, roads: &[Segment]) -> bool {
    let closer = |p, heading, d| roads.iter().any(|r| !r.structure && beside(p, heading, [r.a, r.b], d).is_some());
    shared(route, line, half + SLACK, closer) >= SHARED.min(length(line) * 0.5)
}

/// Segments of one mapped line are adjacent in the list.
fn joined(a: &Segment, b: &Segment) -> bool {
    a.structure == b.structure && a.class == b.class && a.b == b.a
}

fn points(chain: &[Segment]) -> Vec<Vec2> {
    std::iter::once(chain[0].a).chain(chain.iter().map(|s| s.b)).collect()
}

/// Where a–b passes under the deck, and how far around to cut.
fn crossings<'a>(deck: &'a [Vec2], half: f32, &Segment { a, b, .. }: &'a Segment) -> impl Iterator<Item = (Vec2, f32)> + 'a {
    let (total, road) = (length(deck), b - a);
    let mut start = 0.0;
    deck.windows(2).filter_map(move |edge| {
        let along = edge[1] - edge[0];
        let long = along.length();
        let before = start;
        start += long;
        let sine = along.normalize_or_zero().perp_dot(road.normalize_or_zero()).abs();
        if sine < ALONGSIDE {
            return None;
        }
        let denominator = road.perp_dot(along);
        let t = (edge[0] - a).perp_dot(along) / denominator;
        let u = (edge[0] - a).perp_dot(road) / denominator;
        let span = before + u * long;
        let inside = span.min(total - span);
        ((0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) && inside >= ABUTMENT)
            .then(|| (a + road * t, ((half + CLEAR) / sine).min(inside)))
    })
}

/// Discs around the places where surface roads pass under our deck.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Cuts(Vec<(Vec2, f32)>);

impl Cuts {
    /// Removes the service roads passing under from `roads`, and finds
    /// where to cut the others, but for the decks `above` the ground. All
    /// share a frame.
    pub fn under(roads: &mut Vec<Segment>, route: &[Vec2], above: &[Vec<Vec2>]) -> Self {
        let mut cuts = Self::default();
        let mut hidden = vec![false; roads.len()];
        // A mapped line's segments are adjacent: chain them back into decks.
        for deck in roads.chunk_by(|a, b| a.structure && b.structure && a.b == b.a).filter(|d| d[0].structure) {
            let (line, half) = (points(deck), deck[0].half);
            if deck.iter().any(|s| Overhead::holds(above, s.a, s.b)) || !drives(route, &line, half, roads) {
                continue;
            }
            let mut at = 0;
            for road in roads.chunk_by(joined) {
                let range = at..at + road.len();
                at = range.end;
                if road[0].structure {
                    continue;
                }
                let mut found = road.iter().flat_map(|s| crossings(&line, half, s)).peekable();
                // One we drive ourselves, before or after, stays.
                if road[0].class == Class::Service && found.peek().is_some() && shared(route, &points(road), road[0].half + SLACK, |_, _, _| false) < SHARED {
                    hidden[range].fill(true);
                } else {
                    let room = MAX_CUTS - cuts.0.len();
                    cuts.0.extend(found.take(room));
                }
            }
        }
        let mut hidden = hidden.into_iter();
        roads.retain(|_| hidden.next() != Some(true));
        cuts
    }

    /// The same discs in another frame of the same scale.
    pub fn placed(&self, to: impl Fn(Vec2) -> Vec2) -> Self {
        Self(self.0.iter().map(|&(centre, radius)| (to(centre), radius)).collect())
    }

    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    pub fn covers(&self, p: Vec2) -> bool {
        self.0.iter().any(|&(centre, radius)| p.distance_squared(centre) < radius * radius)
    }

    /// Calls `keep` with each part of the segment outside every disc.
    pub fn outside(&self, a: Vec2, b: Vec2, mut keep: impl FnMut(Vec2, Vec2)) {
        let ab = b - a;
        let norm = ab.length_squared();
        let mut hidden: Vec<[f32; 2]> = self
            .0
            .iter()
            .filter(|_| norm > 0.0)
            .filter_map(|&(centre, radius)| {
                let middle = (centre - a).dot(ab) / norm;
                let off = centre.distance_squared(a + ab * middle);
                let half = ((radius * radius - off) / norm).sqrt();
                // NaN (the line misses the disc) fails both comparisons.
                (middle + half > 0.0 && middle - half < 1.0).then_some([middle - half, middle + half])
            })
            .collect();
        if hidden.is_empty() {
            return keep(a, b);
        }
        hidden.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let mut from = 0.0;
        for [lo, hi] in hidden {
            if lo > from {
                keep(a + ab * from, a + ab * lo);
            }
            from = f32::max(from, hi);
        }
        if from < 1.0 {
            keep(a + ab * from, b);
        }
    }
}

/// Bridges drawn as part of the ground, piece by piece: the railway they
/// span must not come through.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Decks(Vec<([Vec2; 2], f32)>);

impl Decks {
    /// Hides the railway this far beyond the lanes, metres: the shoulder, and
    /// what is left between two carriageways.
    const SHOULDER: f32 = 2.5;

    /// From the ends of each piece and half its width.
    pub fn new(pieces: impl Iterator<Item = ([Vec2; 2], f32)>) -> Self {
        Self(pieces.map(|(ends, half)| (ends, half + Self::SHOULDER)).collect())
    }

    pub fn cover(&self, line: [Vec2; 2]) -> bool {
        self.0.iter().any(|deck| Self::under(deck, line).is_some())
    }

    /// Those over any of `lines`, in another frame of the same scale.
    pub fn over(&self, lines: impl Iterator<Item = [Vec2; 2]> + Clone, to: impl Fn(Vec2) -> Vec2) -> Self {
        let decks = self.0.iter().map(|&(ends, half)| (ends.map(&to), half));
        Self(decks.filter(|deck| lines.clone().any(|line| Self::under(deck, line).is_some())).collect())
    }

    /// The part of a line below a deck, 0..1 along it.
    fn under(&([from, to], half): &([Vec2; 2], f32), [a, b]: [Vec2; 2]) -> Option<[f32; 2]> {
        let along = (to - from).normalize_or_zero();
        let [p, q] = [a, b].map(|p| Vec2::new((p - from).dot(along), (p - from).dot(along.perp())));
        let (low, high) = (Vec2::new(0., -half), Vec2::new(from.distance(to), half));
        let mut part = [0f32, 1.];
        for k in 0..2 {
            let step = q[k] - p[k];
            if step.abs() < 1e-6 {
                if p[k] <= low[k] || p[k] >= high[k] { return None; }
                continue;
            }
            let (s, t) = ((low[k] - p[k]) / step, (high[k] - p[k]) / step);
            part = [part[0].max(s.min(t)), part[1].min(s.max(t))];
        }
        (part[1] > part[0]).then_some(part)
    }

    /// Calls `keep` with each part of the line that no deck covers, 0..1
    /// along it.
    pub fn outside(&self, line: [Vec2; 2], mut keep: impl FnMut([f32; 2])) {
        let mut under: Vec<_> = self.0.iter().filter_map(|deck| Self::under(deck, line)).collect();
        under.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let mut from = 0.;
        for [lo, hi] in under {
            if lo > from { keep([from, lo]); }
            from = hi.max(from);
        }
        if from < 1. { keep([from, 1.]); }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn road(a: [f32; 2], b: [f32; 2], structure: bool) -> Segment {
        Segment { a: a.into(), b: b.into(), half: 5.0, ends: [false; 2], structure, class: Class::Residential }
    }

    fn service(a: [f32; 2], b: [f32; 2]) -> Segment {
        Segment { half: 2.0, class: Class::Service, ..road(a, b, false) }
    }

    // A 100 m bridge northwards, mapped as two segments.
    fn bridge() -> Vec<Segment> {
        vec![road([0., 0.], [0., 50.], true), road([0., 50.], [0., 100.], true)]
    }

    // Driving north, 2 m right of the mapped centreline.
    const ROUTE: [Vec2; 2] = [Vec2::new(2., -100.), Vec2::new(2., 150.)];

    fn parts(cuts: &Cuts, r: &Segment) -> Vec<[f32; 2]> {
        let mut out = Vec::new();
        cuts.outside(r.a, r.b, |a, b| out.push([a.x, b.x]));
        out
    }

    #[test]
    fn a_railway_goes_under_the_deck_we_drive_and_comes_out_again() {
        let motorway = road([0., -40.], [0., 40.], true);
        let rails = [[Vec2::new(-20., 0.), Vec2::new(20., 0.)], [Vec2::new(-20., 60.), Vec2::new(20., 60.)]];
        let decks = Decks::new(std::iter::once(([motorway.a, motorway.b], motorway.half)));
        let part = |line| {
            let mut parts = vec![];
            decks.outside(line, |[a, b]| parts.push([a * 40. - 20., b * 40. - 20.].map(f32::round)));
            parts
        };
        assert_eq!(part(rails[0]), [[-20., -8.], [8., 20.]]);
        assert_eq!(part(rails[1]), [[-20., 20.]]);
        // Beside the deck, and along the whole of it.
        assert_eq!(part([Vec2::new(9., -20.), Vec2::new(9., 20.)]).len(), 1);
        assert!(part([Vec2::new(1., -20.), Vec2::new(1., 20.)]).is_empty());
        assert_eq!(rails.map(|line| decks.cover(line)), [true, false]);
        assert_eq!(decks.over(rails[1..].iter().copied(), |p| p), Decks::default());
        assert_ne!(decks.over(rails.iter().copied(), |p| p + Vec2::X), Decks::default());
    }

    #[test]
    fn roads_under_our_deck_are_cut_and_abutment_junctions_stay() {
        let under = road([-50., 40.], [50., 40.], false);
        let near_end = road([-50., 92.], [50., 92.], false);
        let abutment = road([-50., 1.], [50., 1.], false);
        let joining = road([-50., 60.], [-20., 60.], false);
        let mut roads = bridge();
        roads.extend([under, near_end, abutment, joining]);
        let cuts = Cuts::under(&mut roads, &ROUTE, &[]);
        assert_eq!(parts(&cuts, &under), [[-50., -25.], [25., 50.]]);
        assert_eq!(parts(&cuts, &near_end), [[-50., -8.], [8., 50.]]);
        assert_eq!(parts(&cuts, &abutment), [[-50., 50.]]);
        assert_eq!(parts(&cuts, &joining), [[-50., -20.]]);
        // Paint goes with the road, in any frame.
        let moved = cuts.placed(|p| p + Vec2::X * 100.);
        assert!(moved.covers(Vec2::new(110., 40.)) && !moved.covers(Vec2::new(130., 40.)) && !Cuts::default().covers(Vec2::ZERO));
    }

    #[test]
    fn a_viaduct_beside_our_road_keeps_its_junctions() {
        let cross = road([-50., 40.], [50., 40.], false);
        // Our street runs under the viaduct, closer to the route than it is.
        let mut roads = bridge();
        roads.extend([road([2., -100.], [2., 150.], false), cross]);
        assert_eq!(parts(&Cuts::under(&mut roads, &ROUTE, &[]), &cross), [[-50., 50.]]);
        // And one we never come near.
        let mut roads = bridge();
        roads.push(cross);
        let route = ROUTE.map(|p| p + Vec2::X * 30.);
        assert_eq!(parts(&Cuts::under(&mut roads, &route, &[]), &cross), [[-50., 50.]]);
    }

    #[test]
    fn service_roads_under_our_deck_are_hidden_whole() {
        // A driveway bending under the deck, and one that stays beside it.
        let driveway = [service([-90., 90.], [-50., 40.]), service([-50., 40.], [50., 40.])];
        let yard = service([20., 0.], [60., 0.]);
        let mut roads = bridge();
        roads.extend(driveway);
        roads.push(yard);
        let cuts = Cuts::under(&mut roads, &ROUTE, &[]);
        assert_eq!(roads.iter().filter(|r| r.class == Class::Service).map(|r| r.a).collect::<Vec<_>>(), [yard.a]);
        assert_eq!(parts(&cuts, &yard), [[20., 60.]]);
        // The same driveway stays, cut, when we drive along it later.
        let mut roads = bridge();
        roads.extend(driveway);
        let route = [ROUTE[0], ROUTE[1], Vec2::new(50., 150.), Vec2::new(50., 40.), Vec2::new(10., 40.)];
        let cuts = Cuts::under(&mut roads, &route, &[]);
        assert_eq!(roads.len(), 4);
        assert_eq!(parts(&cuts, &driveway[1]), [[-50., -25.], [25., 50.]]);
    }
}
