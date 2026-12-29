//! Inferred paint follows a carriageway through way boundaries. A link has
//! its own chain, even where it shares a node with the main carriageway.
use crate::{junctions::Junctions, lines::{self, Line, Run}, track::Track};
use map_core::{geom, Country, Divider, Evidence, Marking, Road, Structure, P};
use std::collections::BTreeMap;

/// Look down the two legs and back along the common carriageway. Even the
/// two far ends of this window must fit inside the unit's 250 m margin.
const REACH: f64 = 100.;

struct Piece {
    length: f64,
    neighbour: [Option<usize>; 2],
    // An ordinary two-arm continuation, also safe to follow with a ramp.
    plain: [bool; 2],
    origin: f64,
    // Lane borders in driving order from the left, including the two edges.
    stripes: Vec<f64>,
    adjust: Vec<[f64; 2]>,
    edits: Vec<Edit>,
}

struct Edit {
    stripe: usize,
    span: [f64; 2],
    // No paint, or the different rhythm of an acceleration/deceleration lane.
    dash: Option<[f64; 2]>,
}

impl Piece {
    fn edge(&self, side: usize) -> usize {
        side * (self.stripes.len() - 1)
    }

    fn offset(&self, stripe: usize, s: f64) -> f64 {
        let taper = self.taper();
        let [a, b] = self.adjust[stripe];
        self.stripes[stripe] + a * (1. - s / taper).max(0.) + b * (1. - (self.length - s) / taper).max(0.)
    }

    fn taper(&self) -> f64 {
        (self.length / 2.).min(18.)
    }

    fn stripe(&self, line: &Line) -> Option<usize> {
        match line.kind {
            Marking::Edge => Some(self.edge(usize::from(line.left < 0.))),
            Marking::Lane => self.stripes.iter().position(|&left| left == line.left),
            _ => None,
        }
    }
}

/// Stations on a chain always count away from the fork, even at a merge.
struct Arm {
    start: bool,
    // Road index, distance to its near end and usable length.
    parts: Vec<(usize, f64, f64)>,
}

impl Arm {
    fn trace(&self, net: &Network, tracks: &[Option<Track>], stripe: usize) -> Vec<(f64, P)> {
        let mut points = vec![];
        for &(i, d, length) in &self.parts {
            let piece = &net.0[&i];
            let track = tracks[i].as_ref().unwrap();
            let steps = (length / 2.).ceil();
            for k in 0..=steps as usize {
                let along = length * k as f64 / steps;
                let s = if self.start { along } else { piece.length - along };
                points.push((d + along, track.at(s, piece.offset(stripe, s))));
            }
        }
        points
    }

    fn edit(&self, net: &mut Network, stripe: usize, [from, to]: [f64; 2], dash: Option<[f64; 2]>) {
        for &(i, d, length) in &self.parts {
            let a = (from - d).max(0.);
            let b = (to - d).min(length);
            if a >= b { continue; }
            let piece = net.0.get_mut(&i).unwrap();
            let span = if self.start { [a, b] } else { [piece.length - b, piece.length - a] };
            piece.edits.push(Edit { stripe, span, dash });
        }
    }
}

struct Ramp {
    common: usize,
    main: usize,
    link: usize,
    exit: bool,
}

pub struct Network(BTreeMap<usize, Piece>);

impl Network {
    pub fn new(roads: &[Road], countries: &[Country], junctions: &Junctions, tracks: &mut [Option<Track>]) -> Self {
        let mut net = Self(BTreeMap::new());
        for (i, road) in roads.iter().enumerate() {
            if !matches!(countries[i], Country::CH | Country::IT | Country::AT | Country::SI)
                || road.unpaved || !road.oneway || road.roundabout || road.lanes == 0 || !matches!(road.class.as_str(), "motorway" | "motorway_link") { continue; }
            let Some(track) = &tracks[i] else { continue };
            let mut stripes = lines::borders(road);
            if stripes[0] - stripes[1] < 2. { continue; }
            let [left, right] = lines::edges(road, &stripes);
            stripes[0] = left;
            *stripes.last_mut().unwrap() = right;
            net.0.insert(i, Piece {
                length: track.length(), neighbour: [None; 2], plain: [false; 2], origin: 0.,
                adjust: vec![[0.; 2]; stripes.len()], stripes, edits: vec![],
            });
        }
        if net.0.is_empty() { return net; }
        let mut ramps = vec![];
        for arms in junctions.arms.values() {
            if !(2..=3).contains(&arms.len()) || arms.iter().any(|&(i, start)| !net.0.contains_key(&i)
                || countries[i] != countries[arms[0].0] || junctions.cuts[i][usize::from(!start)] > 0.) { continue; }
            let through: Vec<_> = arms.iter().copied().filter(|&(i, _)| arms.len() == 2 || roads[i].class == "motorway").collect();
            let (a, b) = match through[..] {
                [(a, false), (b, true)] | [(b, true), (a, false)] => (a, b),
                _ => continue,
            };
            if roads[a].class != roads[b].class { continue; }
            let Ok([Some(before), Some(after)]) = tracks.get_disjoint_mut([a, b]).map(|pair| pair.map(Option::as_mut)) else { continue };
            if !before.join(after) { continue; }
            for (i, j, end) in [(a, b, 1), (b, a, 0)] {
                let edges = net.edges(j).unwrap();
                let piece = net.0.get_mut(&i).unwrap();
                piece.neighbour[end] = Some(j);
                piece.plain[end] = arms.len() == 2 && roads[i].lanes == roads[j].lanes
                    && roads[i].structure == roads[j].structure && roads[i].layer == roads[j].layer;
                // Taper only inferred shoulders. A tagged or surveyed
                // width can include a full hard shoulder on just one way.
                if roads[i].width_evidence != Evidence::Inferred { continue; }
                for (side, offset) in edges.into_iter().enumerate() {
                    let k = piece.edge(side);
                    let own = piece.stripes[k];
                    let delta = offset - own;
                    if offset.abs() < own.abs() && delta.abs() < 2. { piece.adjust[k][end] = delta; }
                }
            }
            if let Some(&(link, start)) = arms.iter().find(|&&(i, _)| i != a && i != b) {
                let (common, main) = if start { (a, b) } else { (b, a) };
                let (r, l) = (&roads[main], &roads[link]);
                if r.structure == l.structure && r.layer == l.layer && l.lanes <= 3 && r.lanes <= 5 && roads[common].lanes <= 6 {
                    ramps.push(Ramp { common, main, link, exit: start });
                }
            }
        }
        for i in net.0.keys().copied().collect::<Vec<_>>() {
            let origin = net.phase(roads, i);
            net.0.get_mut(&i).unwrap().origin = origin;
        }
        for ramp in ramps { net.open_ramp(tracks, roads, countries[ramp.common], &ramp); }
        net
    }

    pub fn edges(&self, i: usize) -> Option<[f64; 2]> {
        let piece = self.0.get(&i)?;
        Some([0, 1].map(|side| piece.stripes[piece.edge(side)]))
    }

    pub fn origin(&self, i: usize) -> Option<f64> {
        Some(self.0.get(&i)?.origin)
    }

    /// Anchor short runs on their first node. If it lies outside the
    /// window, count from the end of the longest local piece. Short cuts
    /// after a long piece then share a phase, even on partial extracts.
    fn phase(&self, roads: &[Road], first: usize) -> f64 {
        let (mut i, mut distance) = (first, 0.);
        let mut anchor = (0., 0, 0.);
        while let Some(j) = self.0[&i].neighbour[0] {
            let length = self.0[&j].length;
            let candidate = (length.min(180. - distance), roads[i].from, distance);
            if candidate > anchor { anchor = candidate; }
            distance += length;
            if j == first || distance > 180. { return anchor.2; }
            i = j;
        }
        distance
    }

    pub fn offset(&self, i: usize, line: &Line, s: f64) -> f64 {
        if line.evidence != Evidence::Inferred { return line.left; }
        let Some(piece) = self.0.get(&i) else { return line.left };
        piece.stripe(line).map_or(line.left, |stripe| piece.offset(stripe, s))
    }

    /// Only change the fallback runs. The photo is applied afterwards.
    pub fn trim(&self, i: usize, line: &Line, runs: &mut Vec<Run>) {
        if line.evidence != Evidence::Inferred { return; }
        let Some(piece) = self.0.get(&i) else { return };
        let Some(stripe) = piece.stripe(line) else { return };
        for edit in piece.edits.iter().filter(|e| e.stripe == stripe) {
            let [a, b] = edit.span;
            let mut kept = vec![];
            for run in runs.drain(..) {
                if edit.dash.is_some() && run.dash.is_none() { kept.push(run); continue; }
                if run.from < a { kept.push(Run { to: run.to.min(a), ..run }); }
                if edit.dash.is_some() && run.from < b && run.to > a {
                    kept.push(Run { from: run.from.max(a), to: run.to.min(b), dash: edit.dash });
                }
                if run.to > b { kept.push(Run { from: run.from.max(b), ..run }); }
            }
            *runs = kept;
        }
    }

    fn arm(&self, mut i: usize, start: bool) -> Arm {
        let mut parts = vec![];
        let mut d = 0.;
        let end = usize::from(start);
        while d < REACH {
            let piece = &self.0[&i];
            let length = piece.length.min(REACH - d);
            parts.push((i, d, length));
            d += length;
            if !piece.plain[end] { break; }
            let Some(next) = piece.neighbour[end] else { break };
            if next == parts[0].0 { break; }
            i = next;
        }
        Arm { start, parts }
    }

    /// The inner ramp edge meets the main edge at the nose. A ramp as
    /// wide as the main road can already straddle the latter at the node.
    /// Its individual lane stripes must also wait until clear of traffic.
    fn open_ramp(&mut self, tracks: &[Option<Track>], roads: &[Road], country: Country, fork: &Ramp) {
        let Ramp { main, link, exit: start, .. } = *fork;
        let near = |i: usize| if start { 0. } else { self.0[&i].length };
        let (Some(t), Some(r)) = (&tracks[main], &tracks[link]) else { return };
        if t.at(near(main), 0.).distance(r.at(near(link), 0.)) > 0.01
            || t.along(near(main)).dot(r.along(near(link))) < 0.7 { return; }
        let through = self.arm(main, start);
        let ramp = self.arm(link, start);
        let n = roads[link].lanes as usize;
        let [left, right] = self.edges(link).unwrap();
        'sides: for side in 0..2 {
            let index = self.0[&main].edge(side);
            let edge = through.trace(self, tracks, index);
            let inner = (1 - side) * n;
            let trace = ramp.trace(self, tracks, inner);
            let sign = if side == 0 { 1. } else { -1. };
            let out = if start { sign } else { -sign };
            let Some((nose, tip)) = cross(&edge, &trace, out)
                .or_else(|| shared(&edge, &trace, out, left - right)) else { continue };
            let mut opening = 0.;
            let mut cuts = vec![(inner, tip)];
            for k in 1..=n {
                let stripe = k.abs_diff(inner);
                let offset = self.0[&link].offset(stripe, near(link)) - self.0[&main].offset(index, near(main));
                let (a, b) = if sign * offset >= -0.01 { (0., 0.) } else {
                    let Some(hit) = cross(&edge, &ramp.trace(self, tracks, stripe), out) else { continue 'sides };
                    hit
                };
                if a >= nose || b >= tip { continue 'sides; }
                cuts.push((stripe, b));
                if k == n { opening = a; }
            }
            let tagged = self.guide(roads, country, fork, side);
            if tagged && roads[fork.common].lanes == roads[main].lanes + roads[link].lanes
                && [main, link, fork.common].iter().all(|&i| roads[i].width_evidence == Evidence::Inferred
                    && roads[i].structure == Structure::Ground && roads[i].layer == roads[main].layer)
            {
                if let Some(at) = self.transition(tracks, roads, fork, side, cuts[n - 1].1) {
                    opening = 0.;
                    cuts[n].1 = at;
                }
            }
            through.edit(self, index, [opening, nose], None);
            for (stripe, end) in cuts { ramp.edit(self, stripe, [0., end], None); }
            return;
        }
    }

    /// Change the divider beside the tagged lane group. Two lanes leaving
    /// together keep their ordinary divider inside.
    fn guide(&mut self, roads: &[Road], country: Country, fork: &Ramp, side: usize) -> bool {
        let Ramp { common, main, link, exit } = *fork;
        let n = roads[common].lanes as usize;
        let through = roads[main].lanes as usize;
        let added = n.saturating_sub(through);
        if added == 0 || added > roads[link].lanes as usize { return false; }
        // At a multi-lane entry one lane may continue on the motorway
        // while only the outside lane is tagged as merging.
        let group = if exit { added } else { 1 };
        let stripe = if side == 0 { group } else { n - group };
        let matches = |turn: &str| match (exit, side) {
            (true, 0) => matches!(turn, "slight_left" | "left"),
            (true, _) => matches!(turn, "slight_right" | "right"),
            (false, 0) => turn == "merge_to_right",
            (false, _) => turn == "merge_to_left",
        };
        // Short ways without turns may share the evidence of their
        // continuation. Stop at the first contradictory tag.
        let arm = self.arm(common, !exit);
        let mut tagged = false;
        let mut end = 0.;
        for &(i, d, length) in &arm.parts {
            let road = &roads[i];
            if road.divider != Divider::Dashed { break; }
            if !road.turns.is_empty() {
                if road.turns.len() != n || road.turns.iter().enumerate().any(|(k, t)| {
                    let auxiliary = (k < stripe) == (side == 0);
                    matches(t) != auxiliary
                }) { break; }
                tagged = true;
            }
            end = d + length;
        }
        if !tagged { return false; }
        let [a, b] = roads[common].carriageway();
        let dash = match country {
            // SSV annex 1, 6.04 c/d. CdS art. 138 e. Bodenmarkierungsverordnung §8.
            Country::CH if !exit => [6., 12.],
            Country::AT => [4., 2.],
            // TSC 02.401 table 5.
            Country::SI if a - b < n as f64 * 3.5 => [1., 1.],
            _ => [3., 3.],
        };
        arm.edit(self, stripe, [0., end], Some(dash));
        true
    }

    /// Where each lane has a known continuation, carry the two outside
    /// shoulders and through dividers into the split from the shared leg.
    /// The lane centres on either side of a fork are offset by up to a
    /// whole lane. Only adjust inferred paint on the paved surface.
    fn transition(&mut self, tracks: &[Option<Track>], roads: &[Road], fork: &Ramp, side: usize, tip: f64) -> Option<f64> {
        let Ramp { common, main, link, exit } = *fork;
        let (c, t, r) = (&self.0[&common], &self.0[&main], &self.0[&link]);
        if t.length.min(r.length) < 24. || r.edge(1) > 2 { return None; }
        let joint = usize::from(exit);
        let (outer, shoulder) = (c.edge(side), r.edge(side));

        // The ramp turns at the fork. Its outside edge therefore meets
        // the incoming shoulder a little way along the ramp.
        let goal = tracks[common].as_ref()?.at(if exit { c.length } else { 0. }, c.stripes[outer]);
        let ramp = tracks[link].as_ref()?;
        let start = if exit { 0. } else { r.length };
        let along = ramp.along(start);
        let delta = goal - ramp.at(start, 0.);
        let (s, off) = (start + along.dot(delta), along.perp_dot(delta));
        let d = if exit { s } else { r.length - s };
        if !(0. ..=4.).contains(&d) || d >= tip || ramp.at(s, off).distance(goal) > 0.1 { return None; }
        let shift = (off - r.stripes[shoulder]) / (1. - d / r.taper());
        if shift * off <= 0. || shift.abs() > 5. { return None; }

        // The ramp-side main edge stays open up to the nose. Its
        // opposite edge and all through dividers turn together.
        let facing = t.edge(side);
        let first = (1 - side) * r.edge(1);
        let offsets: Vec<_> = t.stripes.iter().enumerate().map(|(i, left)| c.stripes[first + i] - left).collect();
        if offsets.iter().any(|delta| delta.abs() > 4.) { return None; }

        let far = t.edge(1 - side);
        let mut path = vec![];
        for (i, k, by, begin) in [(main, far, offsets[far], 0.), (link, shoulder, shift, d)] {
            let piece = &self.0[&i];
            let track = tracks[i].as_ref()?;
            for j in 0..=9 {
                let x = begin + (piece.taper() - begin) * f64::from(j) / 9.;
                let at = if exit { x } else { piece.length - x };
                path.push(track.at(at, piece.stripes[k] + by * (1. - x / piece.taper())));
            }
        }
        if self.crowded(roads, tracks, fork, &path) { return None; }

        let c = self.0.get_mut(&common)?;
        for adjust in &mut c.adjust { adjust[joint] = 0.; }
        let t = self.0.get_mut(&main)?;
        for (k, delta) in offsets.into_iter().enumerate() {
            if k != facing { t.adjust[k][1 - joint] = delta; }
        }
        self.0.get_mut(&link)?.adjust[shoulder][1 - joint] = shift;
        Some(d)
    }

    /// The pavement mask is a union. It alone cannot tell us that a
    /// shoulder would run into a neighbouring carriageway.
    fn crowded(&self, roads: &[Road], tracks: &[Option<Track>], fork: &Ramp, path: &[P]) -> bool {
        let Ramp { common, main, link, .. } = *fork;
        let bounds = geom::bounds(path);
        for (&i, other) in &self.0 {
            if [common, main, link].contains(&i) || roads[i].structure != Structure::Ground || roads[i].layer != roads[main].layer { continue; }
            let track = tracks[i].as_ref().unwrap();
            let [lo, hi] = track.bounds();
            let half = roads[i].width / 2.;
            if !geom::overlaps(bounds, [lo - half, hi + half]) { continue; }
            if path.iter().any(|&p| {
                let (s, off) = track.locate_extended(p);
                (0. ..=other.length).contains(&s) && off.abs() <= half
            }) { return true; }
        }
        false
    }
}

/// On a long parallel ramp the inner edge may still be shared. Only
/// open up to the last known station if the centre has clearly left
/// the through lanes and the ramp isn't already turning back.
fn shared(main: &[(f64, P)], inner: &[(f64, P)], out: f64, width: f64) -> Option<(f64, f64)> {
    let d = main.last()?.0.min(inner.last()?.0);
    if d < 20. { return None; }
    let (a, b) = (point(main, d), point(inner, d));
    let along = (a - point(main, d - 4.)).normalize_or_zero();
    let other = (b - point(inner, d - 4.)).normalize_or_zero();
    let overlap = along.perp_dot(a - b) * out;
    (along.dot(other) >= 0.9 && along.perp_dot(other) * out >= -0.04
        && overlap >= 0. && overlap + 1. <= width / 2.).then_some((d, d))
}

fn point(trace: &[(f64, P)], at: f64) -> P {
    let i = trace.partition_point(|&(s, _)| s <= at).clamp(1, trace.len() - 1);
    let ((a, p), (b, q)) = (trace[i - 1], trace[i]);
    p.lerp(q, ((at - a) / (b - a)).clamp(0., 1.))
}

/// The first outward crossing. A returning loop is not a gore.
fn cross(main: &[(f64, P)], ramp: &[(f64, P)], out: f64) -> Option<(f64, f64)> {
    for a in main.windows(2) {
        let u = a[1].1 - a[0].1;
        let start = ramp.partition_point(|&(s, _)| s < a[0].0 - 12.);
        for b in ramp[start..].windows(2).take_while(|b| b[0].0 <= a[0].0 + 12.) {
            let v = b[1].1 - b[0].1;
            let det = u.perp_dot(v);
            if det * out <= 1e-8 || u.dot(v) <= 0. { continue; }
            let delta = b[0].1 - a[0].1;
            let (t, s) = (delta.perp_dot(v) / det, delta.perp_dot(u) / det);
            if (0. ..=1.).contains(&t) && (0. ..=1.).contains(&s) {
                return Some((a[0].0 + t * (a[1].0 - a[0].0), b[0].0 + s * (b[1].0 - b[0].0)));
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{build, tests::{road, town}, Scene};
    use map_core::{fixture, Inputs, Markings, Roads};

    fn inputs(country: Country) -> Inputs {
        Inputs { country, features: vec![], ..fixture::town() }
    }

    // Distances count outwards from the fork. Traffic always heads east.
    fn way(from: f64, to: f64, slope: f64, lanes: u32, exit: bool) -> Road {
        let line = if exit { [[from, from * slope], [to, to * slope]] } else { [[-to, to * slope], [-from, from * slope]] };
        let link = slope != 0.;
        Road {
            class: if link { "motorway_link" } else { "motorway" }.into(), oneway: true, lanes, forward: lanes,
            width: if lanes == 1 { 4. } else { 3.75 * f64::from(lanes) }, speed: 100, ..road(&line)
        }
    }

    fn painted(m: &Markings, kind: Marking, at: P) -> bool {
        m.paint.iter().any(|p| p.kind == kind && p.polygon.contains(at))
    }

    fn split(exit: bool, slope: f64, common: u32, link: u32) -> Roads {
        let mut pieces = vec![way(-72., 0., 0., common, exit)];
        for (slope, n, ends) in [(0., 2, [0., 11., 26., 110.]), (slope, link, [0., 7., 22., 110.])] {
            pieces.extend(ends.windows(2).map(|w| way(w[0], w[1], slope, n, exit)));
        }
        pieces.rotate_left(3);
        town(pieces, vec![])
    }

    #[test]
    fn each_ramp_stripe_waits_until_it_clears_the_through_lanes() {
        for (country, on, pitch) in [(Country::CH, 6., 18.), (Country::IT, 4.5, 12.), (Country::AT, 6., 18.), (Country::SI, 6., 18.)] {
            for exit in [false, true] {
                for side in [-1., 1.] {
                    let roads = split(exit, side / 4., 4, 2);
                    let m = build(&inputs(country), &roads);
                    let at = |kind, d, y| painted(&m, kind, P::new(if exit { d } else { -d }, side * y));
                    // Equal width arms: the outer edge is already outside at the node.
                    assert!(!at(Marking::Edge, 6., 3.45) && at(Marking::Edge, 6., -3.45));
                    assert!(!at(Marking::Edge, 25., 3.45) && at(Marking::Edge, 31., 3.45));
                    let scale = 1.0625_f64.sqrt();
                    for sign in [-1., 1.] { assert!(at(Marking::Edge, 52., 13. + sign * 3.45 * scale)); }
                    // The centre stripe emerges at x=13.8, before the nose.
                    for k in 1..420 {
                        let x = (f64::from(k) + 0.5) / 10.;
                        let along = if exit { x } else { 110. - x } * scale;
                        if (x - 13.8).abs() < 0.2 || x < 1. { continue; }
                        let phase = along % pitch;
                        if phase < 0.1 || phase > pitch - 0.1 || (phase - on).abs() < 0.1 { continue; }
                        assert_eq!(at(Marking::Lane, x, x / 4.), x > 13.8 && phase < on, "{country:?} {exit} {side} {x}");
                    }
                }
            }
        }
    }

    #[test]
    fn only_the_tagged_auxiliary_divider_changes_rhythm() {
        for exit in [false, true] {
            for country in [Country::CH, Country::IT, Country::AT, Country::SI] {
                let mut roads = split(exit, -0.25, 3, 1);
                let common = roads.roads.iter_mut().find(|r| r.lanes == 3).unwrap();
                common.turns = vec![String::new(), String::new(), if exit { "slight_right" } else { "merge_to_left" }.into()];
                let m = build(&inputs(country), &roads);
                let (on, pitch) = match (country, exit) {
                    (Country::AT, _) => (4., 6.),
                    (Country::CH, false) => (6., 18.),
                    _ => (3., 6.),
                };
                let usual = if country == Country::IT { (4.5, 12.) } else { (6., 18.) };
                for k in 0..120 {
                    let d = 0.25 + f64::from(k) / 2.;
                    let x = if exit { d - 72. } else { d };
                    for (y, paint, period) in [(-1.875, on, pitch), (1.875, usual.0, usual.1)] {
                        let along = if exit { d } else { 110. + d };
                        assert_eq!(painted(&m, Marking::Lane, P::new(x, y)), along % period < paint, "{country:?} {exit} {x} {y}");
                    }
                }
            }
        }
    }

    #[test]
    fn no_ramp_opening_across_a_different_level_or_another_fork() {
        let input = inputs(Country::AT);
        for different_level in [false, true] {
            let mut roads = split(true, -0.25, 2, 1);
            if different_level {
                for r in &mut roads.roads {
                    if r.class == "motorway_link" { r.structure = Structure::Bridge; r.layer = 1; }
                }
            } else {
                roads.roads.push(way(7., 30., -0.25, 1, true));
            }
            let scene = Scene::new(&input, &roads);
            assert!(scene.motorway.0.values().all(|p| p.edits.is_empty()));
        }
    }

    #[test]
    fn two_tagged_exit_lanes_share_one_guide_across_a_short_untagged_cut() {
        for side in [0, 1] {
            let slope = if side == 0 { 0.25 } else { -0.25 };
            let mut roads = split(true, slope, 4, 2);
            roads.roads.retain(|r| r.lanes != 4);
            let mut approach = way(-63., -9., 0., 4, true);
            let turn = if side == 0 { "slight_left" } else { "slight_right" };
            approach.turns = vec!["through".into(); 4];
            approach.turns[2 * side..2 * side + 2].fill(turn.into());
            let before = Road { turns: vec!["through".into(); 4], ..way(-85., -63., 0., 4, true) };
            roads.roads.extend([before, approach, way(-9., 0., 0., 4, true)]);
            let input = inputs(Country::SI);
            let scene = Scene::new(&input, &roads);
            for (i, r) in roads.roads.iter().enumerate().filter(|(_, r)| r.lanes == 4) {
                let edits = &scene.motorway.0[&i].edits;
                if r.line[0].x < -64. { assert!(edits.is_empty()); continue; }
                assert_eq!(edits.len(), 1);
                assert_eq!((edits[0].stripe, edits[0].dash), (2, Some([3., 3.])));
                assert_eq!(edits[0].span, [0., r.line[1].x - r.line[0].x]);
            }
            // An ambiguous or suppressed lane group mustn't acquire paint.
            let idx = roads.roads.len() - 2;
            roads.roads[idx].turns[side * 3] = "through".into();
            let scene = Scene::new(&input, &roads);
            assert!(scene.motorway.0.values().flat_map(|p| &p.edits).all(|e| e.dash.is_none()));
        }
    }

    #[test]
    fn a_long_parallel_overlap_ends_at_the_local_limit() {
        for exit in [true, false] {
            let input = inputs(Country::IT);
            let roads = split(exit, -0.06, 3, 2);
            let scene = Scene::new(&input, &roads);
            // The ramp divider is outside by 60 m. The inner edge still
            // lies inside the through lanes at the end of the window.
            let m = build(&input, &roads);
            let at = |x, y| painted(&m, Marking::Edge, P::new(if exit { x } else { -x }, y));
            assert!(!at(80., -3.45) && at(80., 3.45));
            assert!(at(105., -3.45));
            for (i, r) in roads.roads.iter().enumerate().filter(|(_, r)| r.class == "motorway_link") {
                let piece = &scene.motorway.0[&i];
                for e in &piece.edits {
                    assert!(e.stripe <= 1 && e.span[0] >= 0. && e.span[1] <= piece.length);
                    let end = r.line[0].x + if exit { e.span[1] } else { e.span[0] } / 1.0036_f64.sqrt();
                    assert!(end.abs() <= REACH);
                }
            }
        }
    }

    #[test]
    fn short_cuts_after_a_long_way_share_a_local_phase() {
        for start in [-350., -900.] {
            let roads = town([start, 0., 5., 7., 31., 44.].windows(2)
                .map(|w| way(w[0], w[1], 0., 2, true)).collect(), vec![]);
            let input = inputs(Country::IT);
            let scene = Scene::new(&input, &roads);
            for i in 1..roads.roads.len() {
                assert_eq!(scene.motorway.origin(i), Some(roads.roads[i].line[0].x));
            }
        }
    }

    #[test]
    fn a_photo_line_wins_inside_the_ramp_opening() {
        let roads = town(vec![way(-30., 0., 0., 2, true), way(0., 50., 0., 2, true), way(0., 50., -0.25, 1, true)], vec![]);
        let mut input = inputs(Country::CH);
        let at = P::new(14., -3.2);
        assert!(!painted(&build(&input, &roads), Marking::Edge, P::new(at.x, -3.45)));
        let pixels: Vec<_> = (0..600 * 600).map(|i| {
            let y = (299.5 - f64::from(i / 600)) / 10.;
            [if (y - at.y).abs() < 0.11 { 240 } else { 105 }; 3]
        }).collect();
        input.photo = Some(map_core::Photo::new(600, &pixels, P::splat(300.), glam::DMat2::from_diagonal(P::new(10., -10.)), 0.1, 0));
        let m = build(&input, &roads);
        assert!(m.paint.iter().any(|p| p.kind == Marking::Edge && p.evidence == Evidence::Detected && p.polygon.contains(at)));
    }

    #[test]
    fn a_tagged_branch_joins_both_shoulders_without_shifting_surveyed_widths() {
        for (exit, lanes) in [(true, 1), (true, 2), (false, 1), (false, 2)] {
            for side in [0, 1] {
                let n = 2 + lanes as usize;
                let mut common = way(-80., 0., 0., 2 + lanes, exit);
                let turn = match (exit, side) {
                    (true, 0) => "slight_left", (true, _) => "slight_right",
                    (false, 0) => "merge_to_right", (false, _) => "merge_to_left",
                };
                common.turns = vec![String::new(); n];
                let group = if exit { n - 2 } else { 1 };
                let first = (n - group) * side;
                common.turns[first..first + group].fill(turn.into());
                let main = way(0., 80., 0., 2, exit);
                let link = way(0., 80., if side == 0 { 0.25 } else { -0.25 }, lanes, exit);
                let input = inputs(Country::AT);
                let mut roads = town(vec![common, main, link], vec![]);
                let (a, b) = if exit { (80., 0.) } else { (0., 80.) };
                for evidence in [Evidence::Inferred, Evidence::Mapped, Evidence::Surveyed] {
                    roads.roads[0].width_evidence = evidence;
                    let scene = Scene::new(&input, &roads);
                    let (c, m, link) = (&scene.motorway.0[&0], &scene.motorway.0[&1], &scene.motorway.0[&2]);
                    if evidence != Evidence::Inferred {
                        for k in 0..=n { assert_eq!(c.offset(k, a), c.stripes[k]); }
                        assert_eq!(m.offset(1, b), m.stripes[1]);
                        continue;
                    }
                    for (k, j) in [(n * (1 - side), 2 * (1 - side)), (1 + (1 - side) * (n - 2), 1)] {
                        assert!((c.offset(k, a) - m.offset(j, b)).abs() < 0.01);
                        assert_eq!(m.offset(j, 40.), m.stripes[j]);
                    }
                    let outer = side * (n - 2);
                    let start = link.edits.iter().find(|e| e.stripe == outer).unwrap().span[usize::from(exit)];
                    let endpoint = scene.tracks[2].as_ref().unwrap().at(start, link.offset(outer, start));
                    assert!(endpoint.distance(P::new(0., c.offset(n * side, a))) < 0.01);
                    if lanes == 2 {
                        let divider = link.edits.iter().find(|e| e.stripe == 1).unwrap();
                        assert!(divider.span[1] - divider.span[0] > 13.);
                        let guide = c.edits.iter().find(|e| e.dash.is_some()).unwrap();
                        assert_eq!(guide.stripe, if exit { 2 } else { 1 + 2 * side });
                    }
                }
            }
        }
    }

    #[test]
    fn narrow_guides_stop_at_a_country_boundary_or_a_no_markings_tag() {
        let tagged = |a, b| Road {
            width: 9.9, width_evidence: Evidence::Mapped, turns: vec![String::new(), String::new(), "slight_right".into()],
            ..way(a, b, 0., 3, true)
        };
        let mut roads = vec![tagged(-60., -10.), tagged(-10., 0.), way(0., 60., 0., 2, true), way(0., 60., -0.25, 1, true)];
        let network = |roads: &[Road]| {
            let mut tracks: Vec<_> = roads.iter().map(|r| Track::new(&r.line)).collect();
            let junctions = Junctions::new(roads, &tracks);
            Network::new(roads, &[Country::IT, Country::SI, Country::SI, Country::SI], &junctions, &mut tracks)
        };
        let net = network(&roads);
        assert_eq!(net.origin(1), Some(0.));
        assert!(net.0[&0].edits.is_empty());
        assert_eq!(net.0[&1].edits[0].dash, Some([1., 1.]));
        roads[1].divider = Divider::None;
        assert!(network(&roads).0[&1].edits.is_empty());
    }

    #[test]
    fn a_taper_cannot_borrow_the_opposite_carriageways_pavement() {
        let mut common = way(-80., 0., 0., 4, true);
        common.turns = vec!["through".into(), "through".into(), "right".into(), "right".into()];
        let other = Road {
            class: "motorway".into(), width: 7.5, oneway: true, forward: 2, ..road(&[[60., 9.], [0., 9.]])
        };
        let mut roads = town(vec![common, way(0., 80., 0., 2, true), way(0., 80., -0.25, 2, true), other], vec![]);
        let input = inputs(Country::SI);
        let scene = Scene::new(&input, &roads);
        assert_eq!(scene.motorway.0[&1].offset(0, 0.), 3.45);
        roads.roads[3].layer = 1;
        roads.roads[3].structure = Structure::Bridge;
        let scene = Scene::new(&input, &roads);
        assert_eq!(scene.motorway.0[&1].offset(0, 0.), 7.2);
    }
}
