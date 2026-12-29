//! A way split is no reason to restart the dashes. Walk the one-way ring
//! once, keeping the cross-section of each part and the mouths of its arms.
use super::{give_way, give_way_row};
use crate::{islands, rules, Canvas, Evidence, Id, Marking, Scene, Spot, Structure, Track};
use map_core::{geom, Divider, Kind, Road};
use std::collections::BTreeSet;
use std::f64::consts::TAU;

/// At most 180 m from any place on the loop to any other, within the
/// compiler's 250 m margin even with the approaches and the paint apron.
const LAP: f64 = 360.;
const ARM: f64 = 22.;

struct Part {
    road: usize,
    from: f64,
    to: f64,
    borders: Vec<f64>,
}

struct Ring {
    parts: Vec<Part>,
    track: Track,
    metre: f64,
}

/// Exactly one circulating way in and one out. A circular junction need
/// not give priority to circulating traffic.
fn pair(scene: &Scene, node: u64) -> Option<[usize; 2]> {
    let roads = &scene.roads.roads;
    let mut ways = scene.junctions.arms.get(&node)?.iter().filter(|a| roads[a.0].roundabout);
    let (&(a, start), &(b, other)) = (ways.next()?, ways.next()?);
    if start == other || ways.next().is_some() || roads[a].layer != roads[b].layer { return None; }
    for i in [a, b] {
        let r = &roads[i];
        if !r.oneway || r.structure != Structure::Ground || rules::access(r)
            || scene.feature(r.id).is_some_and(|f| f.is("junction", "circular")) { return None; }
    }
    if scene.feature(Id::new(Kind::OsmNode, node)).is_some_and(|f| f.is("highway", "mini_roundabout")) { return None; }
    Some(if start { [b, a] } else { [a, b] })
}

impl Ring {
    fn trace(scene: &Scene, first: usize, visited: &mut BTreeSet<usize>) -> Option<Self> {
        let roads = &scene.roads.roads;
        let mut order = vec![];
        let mut distance = 0.;
        let mut i = first;
        loop {
            if order.len() >= 64 || !visited.insert(i) { return None; }
            let r = &roads[i];
            distance += scene.tracks[i].as_ref()?.length();
            if distance > LAP + 1. { return None; }
            let [before, next] = pair(scene, r.to)?;
            if before != i || r.line.last()?.distance(*roads[next].line.first()?) > 0.01 { return None; }
            order.push(i);
            if next == first { break; }
            i = next;
        }
        // Prefer a real arm as the origin, so inserting a plain split does
        // not move paint. OSM node numbers also survive tiling and sorting.
        let start = (0..order.len()).min_by_key(|&k| {
            let n = roads[order[k]].from;
            (scene.junctions.arms[&n].len() == 2, n)
        })?;
        order.rotate_left(start);
        let metre = scene.inputs.frame.metre(roads[order[0]].line[0]);
        let mut points = vec![];
        let mut from = 0.;
        let mut parts = vec![];
        for road in order {
            let to = from + scene.tracks[road].as_ref()?.length();
            points.extend_from_slice(&roads[road].line[..roads[road].line.len() - 1]);
            parts.push(Part { road, from, to, borders: dividers(scene, &roads[road], metre) });
            from = to;
        }
        // Counterclockwise, with room for an island. Reject a folded or
        // doubled loop rather than drawing guides down a connecting road.
        let area = geom::ring_area(&points);
        if !(50. ..=LAP).contains(&(from / metre)) || 2. * TAU * area < 0.6 * from * from { return None; }
        let centre = geom::Polygon::new(vec![points.clone()]).centroid();
        points.push(points[0]);
        let mut sweep = 0.;
        for edge in points.windows(2) {
            let (a, b) = (edge[0] - centre, edge[1] - centre);
            if a.perp_dot(b) < 5. * metre * a.distance(b) { return None; }
            sweep += a.angle_to(b);
        }
        if (sweep - TAU).abs() > 0.01 { return None; }
        Some(Self { parts, track: Track::new(&points)?, metre })
    }

    /// Even a shallow merge needs an opening. Find the place where the
    /// approach clears the ring, looking across the whole incoming side.
    fn mouth(&self, scene: &Scene, canvas: &mut Canvas, i: usize, start: bool, half: f64) {
        let road = &scene.roads.roads[i];
        let Some(arm) = outward(scene, i, start, ARM * self.metre) else { return };
        let m = self.metre;
        let cut = |[a, b]: [f64; 2]| {
            (1..=(arm.length() / (0.25 * m)) as usize).map(|k| k as f64 * 0.25 * m).find(|&d| {
                [a, (a + b) / 2., b].iter().all(|&left| self.track.locate(arm.at(d, left)).1 < -half - 0.2 * m)
            })
        };
        let edge = road.width / 2.;
        let end = cut([edge, -edge]).unwrap_or(arm.length());
        let span = incoming(scene, i, start).filter(|_| !rules::access(road));
        if let (Some([a, b]), Some(d)) = (span, span.and_then(cut)) {
            let mid = (a + b) / 2.;
            let centre = Spot { at: arm.at(d, mid), along: -arm.along(d) };
            let width = (a - b).abs() / 2.;
            let node = if start { road.from } else { road.to };
            let controlled = scene.feature(Id::new(Kind::OsmNode, node))
                .is_some_and(|f| matches!(f.tag("highway"), Some("stop" | "traffic_signals")));
            // A mapped sign on the previous way can stand well back.
            // A stop across a zebra belongs to that crossing instead.
            let on_arm = |kind| canvas.paint.iter().filter(move |p| p.deck.is_none() && p.kind == kind).filter_map(|p| {
                let (s, off) = arm.locate_extended(p.polygon.centroid());
                ((off - mid).abs() < width && s > 0. && s < d + 10. * m).then_some(s)
            });
            let stopped = on_arm(Marking::Stop).any(|s| !on_arm(Marking::Zebra).any(|z| z > d && z < s));
            if !controlled && !stopped && on_arm(Marking::GiveWay).next().is_none() && scene.near(centre.at)
                && !islands::entry(scene, canvas, i, centre, width) && !islands::give_way(scene, canvas, i, centre, width) {
                give_way_row(scene, canvas, i, centre, [-width, width], Evidence::Inferred);
            }
        }
        // Reserve the mouth also for the later ordinary approach/exit
        // lines. The junction pass deliberately leaves merges open.
        canvas.block(None, arm.ribbon(-half, end, road.width + 0.6 * m, &|_| 0.).into());
    }
}

/// Left and right borders in the coordinates of the outward track.
fn incoming(scene: &Scene, i: usize, start: bool) -> Option<[f64; 2]> {
    if start { scene.approach(i, -1.) } else { scene.approach(i, 1.).map(|[a, b]| [-b, -a]) }
}

/// A short way can end between the mouth and its give-way row. Continue
/// only through a plain split of the same carriageway.
fn outward(scene: &Scene, mut i: usize, mut start: bool, reach: f64) -> Option<Track> {
    let roads = &scene.roads.roads;
    let mut points = vec![];
    let mut left = reach;
    let mut seen = vec![];
    while left > 0. && seen.len() < 12 && !seen.contains(&i) {
        seen.push(i);
        let Some(t) = &scene.tracks[i] else { break };
        let r = &roads[i];
        let n = t.length();
        let mut line = if start { geom::slice(&r.line, 0., left.min(n)) } else { geom::slice(&r.line, (n - left).max(0.), n) };
        if !start { line.reverse(); }
        points.extend(line);
        left -= n;
        let node = if start { r.to } else { r.from };
        let arms = &scene.junctions.arms[&node];
        if arms.len() != 2 || left <= 0. { break; }
        let Some(&(j, next)) = arms.iter().find(|a| a.0 != i) else { break };
        let other = &roads[j];
        if other.roundabout || other.layer != r.layer || other.structure != r.structure || rules::access(r) != rules::access(other)
            || other.lanes != r.lanes || other.oneway != r.oneway || r.oneway && start != next || (r.width - other.width).abs() > 0.5 { break; }
        match (incoming(scene, i, start), incoming(scene, j, next)) {
            (Some([a, b]), Some([c, d])) if (a - c).abs().max((b - d).abs()) <= 0.5 => (),
            (None, None) => (),
            _ => break,
        }
        let Some(u) = &scene.tracks[j] else { break };
        if t.at(if start { n } else { 0. }, 0.).distance(u.at(if next { 0. } else { u.length() }, 0.)) > 0.01 { break; }
        let away = |track: &Track, start| if start { track.along(0.) } else { -track.along(track.length()) };
        if away(t, !start).dot(away(u, next)) > -0.9 { break; }
        (i, start) = (j, next);
    }
    Track::new(&points)
}

/// A wide carriageway alone never adds a lane. On a one-way roundabout
/// the road graph defaults to one lane unless mapped otherwise.
fn dividers(scene: &Scene, r: &Road, metre: f64) -> Vec<f64> {
    if !(2..=3).contains(&r.lanes) || r.divider == Divider::None || r.left.bus || r.right.bus
        || scene.feature(r.id).is_some_and(|f| f.is("lane_markings", "no")) { return vec![]; }
    let [a, b] = r.carriageway();
    let pitch = (a - b) / f64::from(r.lanes);
    if !(2.3..=6.5).contains(&(pitch / metre)) { return vec![]; }
    (1..r.lanes).map(|k| a - f64::from(k) * pitch).collect()
}

impl Ring {
    fn part(&self, s: f64) -> &Part {
        let i = self.parts.partition_point(|p| p.to <= s);
        &self.parts[i.min(self.parts.len() - 1)]
    }

    fn lanes(&self, scene: &Scene, canvas: &mut Canvas) {
        let roads = &scene.roads.roads;
        let m = self.metre;
        let n = self.track.length();
        let count = self.parts.iter().map(|p| p.borders.len()).max().unwrap_or_default();
        if count == 0 { return; }
        let room = |canvas: &Canvas, s: f64, left: f64| {
            [-1.5, -0.75, 0., 0.75, 1.5].iter().all(|by| canvas.paved(None, self.track.at(s, left + m * by)))
        };
        let consistent = |a, b, j: usize| {
            let here = &self.part((a + b) / 2.).borders;
            j < here.len() && self.parts.iter().filter(|p| p.from < b && p.to > a)
                .all(|p| p.borders.len() == here.len() && (p.borders[j] - here[j]).abs() < 0.2 * m)
        };
        if let Some(photo) = &scene.inputs.photo {
            let rails = scene.rails(&self.track);
            for j in 0..count {
                let border = |s: f64| {
                    let offsets = &self.part(s * m).borders;
                    Some((*offsets.get(j)? / m, if offsets.len() == 1 { 2.6 } else { 1.1 }))
                };
                for piece in islands::stripes(photo, &self.track, m, border) {
                    let (a, b) = (piece.from * m, piece.to * m);
                    let left = |s| piece.slope * s + piece.intercept * m;
                    let s = (a + b) / 2.;
                    if !consistent(a, b, j) || !scene.near(self.track.at(s, 0.)) || ![a, s, b].iter().all(|&d| {
                        room(canvas, d, left(d)) && !rails.iter().any(|r| geom::project(r, self.track.at(d, left(d))).1 < m)
                    }) { continue; }
                    let road = self.part(s).road;
                    let ink = crate::Ink { confidence: 0.8, ..super::ink(scene, road, Marking::Lane, Evidence::Detected) };
                    canvas.put(ink, self.track.ribbon(a, b, rules::line_width(&roads[road]) * m, &left), 0.9);
                }
            }
        }

        // Short dashes on the bend, with one phase all the way round. Put
        // down whole dashes only, never bridging a change of lane count.
        let road = self.parts[0].road;
        let [on, off] = rules::dash(scene.countries[road], &roads[road]);
        let dashes = (n / ((on + off) * 0.5 * m)).round();
        let pitch = n / dashes;
        let half = pitch * on / (on + off) / 2.;
        for k in 0..dashes as usize {
            let s = (k as f64 + 0.5) * pitch;
            if !scene.near(self.track.at(s, 0.)) { continue; }
            let here = self.part(s);
            let road = here.road;
            for (j, &left) in here.borders.iter().enumerate() {
                let (a, b) = (s - half, s + half);
                if !consistent(a, b, j) || ![a, s, b].iter().all(|&d| room(canvas, d, left)) { continue; }
                // Bare asphalt is evidence too. Don't add a second, guessed
                // row beside a divider that the photo placed off-centre.
                if scene.inputs.photo.as_ref().is_some_and(|photo| [a, s, b].iter().any(|&d| {
                    [-2., -1., 0., 1., 2.].iter().any(|by| photo.at(self.track.at(d, left + m * by)).is_some())
                })) { continue; }
                let ink = super::ink(scene, road, Marking::Lane, Evidence::Inferred);
                canvas.put(ink, self.track.ribbon(a, b, rules::line_width(&roads[road]) * m, &|_| left), 0.98);
            }
        }
    }
}

pub fn roundabouts(scene: &Scene, canvas: &mut Canvas) {
    let roads = &scene.roads.roads;
    let mut seen = BTreeSet::new();
    for (&node, arms) in &scene.junctions.arms {
        let Some([a, b]) = pair(scene, node) else { continue };
        if roads[a].lanes > 1 || roads[b].lanes > 1 {
            let Some(ring) = Ring::trace(scene, b, &mut seen) else { continue };
            if !geom::overlaps(ring.track.bounds(), scene.within) { continue; }
            for (j, p) in ring.parts.iter().enumerate() {
                let r = &roads[p.road];
                let prev = &roads[ring.parts[(j + ring.parts.len() - 1) % ring.parts.len()].road];
                if r.lanes == 1 && prev.lanes == 1 { continue; }
                for &(i, start) in &scene.junctions.arms[&r.from] {
                    let arm = &roads[i];
                    if arm.roundabout || arm.structure != Structure::Ground || arm.layer != r.layer || arm.unpaved { continue; }
                    ring.mouth(scene, canvas, i, start, prev.width.max(r.width) / 2.);
                }
            }
            ring.lanes(scene, canvas);
            continue;
        }

        // Single-lane circles only need a give-way row at a junction cut.
        for &(i, start) in arms {
            let road = &roads[i];
            let Some(track) = &scene.tracks[i] else { continue };
            if road.roundabout || rules::access(road) || road.layer != roads[a].layer || road.structure != Structure::Ground { continue; }
            let cut = scene.junctions.cuts[i][usize::from(!start)];
            let (sign, station) = if start { (-1., cut + 0.3) } else { (1., track.length() - cut - 0.3) };
            if cut > 0. && scene.near(track.at(station, 0.)) { give_way(scene, canvas, i, sign, station, Evidence::Inferred); }
        }
    }
}

#[cfg(test)]
mod tests;
