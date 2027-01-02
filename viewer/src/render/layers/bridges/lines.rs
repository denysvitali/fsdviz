//! From a tile's loose bridge ways to continuous decks.
use super::{apart, bounds, foot, foot_near, length, Deck, Flow, Kind, Sample, Source, Station, ALONGSIDE, LEVEL, REACH};
use crate::render::layers::street_map::network::half as half_width;
use glam::Vec2;

/// Ends this close are the same point: tiles round to 40 cm.
pub const SAME: f32 = 1.5;
/// Cosine of the sharpest bend within one deck.
const BEND: f32 = 0.82;
/// Metres between cross-sections: on a bend, and at most.
const STEP: [f32; 2] = [5., 10.];
/// Between the middles of a road's two carriageways, metres.
const APART: f32 = 30.;
/// Two decks of one level this near share the structure, metres.
const GAP: f32 = 0.8;
/// Closer than this share of their half widths, one runs into the other.
const MERGING: f32 = 0.75;
/// They overlap by a little, or the ground shows through the seam.
const SEAM: f32 = 0.12;
/// Half the ballast of a track, metres.
const BALLAST: f32 = 3.;
/// Beside the lanes of our own bridge, metres: `WALK` in bridges.wgsl.
const WALK: f32 = 1.9;
/// From our path to the kerb there at least, metres.
const OURS: f32 = 2.2;

#[derive(Clone, Debug)]
pub struct Line {
    pub points: Vec<Vec2>,
    pub half: f32,
    pub layer: u8,
    pub kind: Kind,
    /// Cut off at a tile border or out of reach, not the end of the bridge.
    pub cut: [bool; 2],
    pub flow: Flow,
}

/// A road at ground level.
#[derive(Clone, Debug)]
pub struct Street {
    pub points: Vec<Vec2>,
    pub half: f32,
    pub bounds: [Vec2; 2],
    pub flow: Flow,
}

/// The parts of a polyline inside a box, and whether each end was cut.
pub fn clip(line: &[Vec2], [lo, hi]: [Vec2; 2]) -> Vec<(Vec<Vec2>, [bool; 2])> {
    let mut out: Vec<(Vec<Vec2>, [bool; 2])> = vec![];
    let mut open = false;
    for w in line.windows(2) {
        let d = w[1] - w[0];
        let (mut enter, mut leave) = (0_f32, 1_f32);
        for k in 0..2 {
            if d[k].abs() < 1e-6 {
                if w[0][k] < lo[k] || w[0][k] > hi[k] { leave = -1.; }
            } else {
                let (s, t) = ((lo[k] - w[0][k]) / d[k], (hi[k] - w[0][k]) / d[k]);
                enter = enter.max(s.min(t));
                leave = leave.min(s.max(t));
            }
        }
        if enter >= leave {
            open = false;
            continue;
        }
        if !open || enter > 0. {
            out.push((vec![w[0] + d * enter], [enter > 0. || !out.is_empty() || w[0] != line[0], false]));
        }
        let (points, cut) = out.last_mut().unwrap();
        points.push(w[0] + d * leave);
        (open, cut[1]) = (leave >= 1., leave < 1.);
    }
    out
}

/// A water polygon ring in anchor metres, with its bounding box.
#[derive(Clone, Debug)]
pub struct Water {
    pub bounds: [Vec2; 2],
    pub ring: Vec<Vec2>,
}

/// Features gathered from the tiles around an anchor.
pub struct Gathered {
    pub lines: Vec<Line>,
    pub streets: Vec<Street>,
    pub rails: Vec<Street>,
    pub banks: Vec<Street>,
    pub waters: Vec<Water>,
}

/// Every line once: tiles repeat what lies in their buffer, so each keeps
/// only its own square. Bridges, roads on the ground, railways there, roads
/// that have a level of their own, and water polygons.
pub fn gather(sources: &[Source]) -> Gathered {
    let (mut lines, mut streets, mut rails, mut banks, mut waters) = (vec![], vec![], vec![], vec![], vec![]);
    let window = [Vec2::splat(-REACH), Vec2::splat(REACH)];
    for s in sources {
        let area = [s.bounds[0].max(window[0] - s.offset), s.bounds[1].min(window[1] - s.offset)];
        if area[0].cmpge(area[1]).any() { continue; }
        let moved = |points: Vec<Vec2>| -> Vec<Vec2> { points.into_iter().map(|p| p + s.offset).collect() };
        let outside = |lo: Vec2, hi: Vec2| apart([lo, hi], area, 0.);
        for w in s.ways {
            for (points, cut) in clip(&w.line, area).into_iter().filter(|(p, _)| length(p) > 0.5) {
                lines.push(Line { points: moved(points), half: w.half, layer: w.layer, kind: w.kind, cut, flow: Flow::of(w.oneway) });
            }
        }
        let bridge = |line: &[[f32; 2]]| s.ways.iter().any(|w| w.line.len() == line.len() && w.line.iter().zip(line).all(|(a, &b)| a.distance(b.into()) < 0.1));
        for r in s.roads.iter().filter(|r| !r.structure || !r.tunnel && !bridge(&r.line)) {
            // Most of a tile is out of reach.
            let (lo, hi) = r.line.iter().fold((Vec2::MAX, Vec2::MIN), |(lo, hi), &p| (lo.min(p.into()), hi.max(p.into())));
            if outside(lo, hi) { continue; }
            let line: Vec<Vec2> = r.line.iter().map(|&p| p.into()).collect();
            for (points, _) in clip(&line, area) {
                let points = moved(points);
                let to = if r.structure { &mut banks } else { &mut streets };
                to.push(Street { bounds: bounds(&points), points, half: half_width(r), flow: Flow::of(r.oneway) });
            }
        }
        // Trams run in the street.
        for track in s.land.tracks.iter().filter(|t| t.bed == crate::scenery::mvt::ground::TrackBed::Ballast) {
            let line: Vec<Vec2> = s.land.points[track.line.clone()].iter().map(|&p| p.into()).collect();
            let [lo, hi] = bounds(&line);
            if outside(lo, hi) { continue; }
            rails.extend(clip(&line, area).into_iter().map(|(points, _)| {
                let points = moved(points);
                Street { bounds: bounds(&points), points, half: BALLAST, flow: Flow::Both }
            }));
        }
        // Rivers, canals and lakes beneath bridges.
        for patch in s.land.patches.iter().filter(|p| p.surface == crate::scenery::mvt::ground::Surface::Water) {
            for r in &s.land.rings[patch.rings.clone()] {
                let ring: Vec<Vec2> = s.land.points[r.clone()].iter().map(|&p| p.into()).collect();
                if ring.len() < 3 { continue; }
                let [lo, hi] = bounds(&ring);
                if outside(lo, hi) { continue; }
                let ring = moved(ring);
                waters.push(Water { bounds: bounds(&ring), ring });
            }
        }
    }
    Gathered { lines, streets, rails, banks, waters }
}

/// The end of a line and its direction outwards.
fn end(line: &Line, e: usize) -> (Vec2, Vec2) {
    let p = &line.points;
    let (at, before) = if e == 0 { (p[0], p[1]) } else { (p[p.len() - 1], p[p.len() - 2]) };
    (at, (at - before).normalize_or_zero())
}

/// Joins ways that continue each other, the straightest pairs first.
pub fn chains(mut lines: Vec<Line>) -> Vec<Line> {
    loop {
        let mut best: Option<(f32, usize, usize, usize, usize)> = None;
        for i in 0..lines.len() {
            for j in i + 1..lines.len() {
                let (a, b) = (&lines[i], &lines[j]);
                if a.kind != b.kind || a.layer != b.layer { continue; }
                for (e, f) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
                    let ((p, d), (q, g)) = (end(a, e), end(b, f));
                    let straight = -d.dot(g);
                    // Two carriageways that merge at a bridge are not one.
                    let flows = [a.flow, if e == f { b.flow.turned() } else { b.flow }];
                    let along = flows[0] == flows[1] || flows.contains(&Flow::Both);
                    if along && p.distance(q) < SAME && straight > BEND && best.is_none_or(|b| straight > b.0) {
                        best = Some((straight, i, j, e, f));
                    }
                }
            }
        }
        let Some((_, i, j, e, f)) = best else { break };
        let mut b = lines.swap_remove(j);
        let a = &mut lines[i];
        let turn = |l: &mut Line| { l.points.reverse(); l.cut.reverse(); l.flow = l.flow.turned(); };
        if e == 0 { turn(a); }
        if f == 1 { turn(&mut b); }
        a.points.extend_from_slice(&b.points[1..]);
        a.cut[1] = b.cut[1];
        a.half = a.half.max(b.half);
        if a.flow != b.flow { a.flow = Flow::Both; }
    }
    // A footway beside a road on the same bridge belongs on its deck, and
    // so does one that crosses that road up there, or a tram in its lanes.
    let roads: Vec<(Vec<Vec2>, f32, u8)> = lines.iter().filter(|l| l.kind == Kind::Road).map(|l| (l.points.clone(), l.half, l.layer)).collect();
    lines.retain(|l| l.kind == Kind::Road || !roads.iter().any(|(road, half, layer)| {
        let path = l.kind == Kind::Path;
        let reach = if path { half + l.half + 2.5 } else { *half };
        let beside = l.points.windows(2).flat_map(|w| [w[0], (w[0] + w[1]) * 0.5, w[1]])
            .map(|p| foot(p, road).is_some_and(|f| f.0 < reach));
        let (near, all) = beside.fold((0, 0), |(n, all), b| (n + usize::from(b), all + 1));
        *layer == l.layer && (near * 2 > all || path && cross(&l.points, road))
    }));
    lines
}

pub fn cross(a: &[Vec2], b: &[Vec2]) -> bool {
    !apart(bounds(a), bounds(b), 0.) && a.windows(2).any(|v| b.windows(2).any(|w| meeting([v[0], v[1]], [w[0], w[1]]).is_some()))
}

/// Where two segments cross.
fn meeting(v: [Vec2; 2], w: [Vec2; 2]) -> Option<Vec2> {
    let (d, e) = (v[1] - v[0], w[1] - w[0]);
    let norm = d.perp_dot(e);
    let (t, u) = ((w[0] - v[0]).perp_dot(e) / norm, (w[0] - v[0]).perp_dot(d) / norm);
    (norm.abs() > 1e-6 && (0.0..=1.).contains(&t) && (0.0..=1.).contains(&u)).then(|| v[0] + d * t)
}

/// Levels above the ground. A deck is one higher than the highest it
/// crosses over, whatever the map numbers it.
pub fn ranks(lines: &[Line], raised: &[bool]) -> Vec<u8> {
    let mut order: Vec<usize> = (0..lines.len()).collect();
    order.sort_by_key(|&i| lines[i].layer);
    let mut out = vec![1; lines.len()];
    for level in order.chunk_by(|&i, &j| lines[i].layer == lines[j].layer) {
        for &i in level {
            let below = order.iter().filter(|&&j| raised[j] && lines[j].layer < lines[i].layer && cross(&lines[i].points, &lines[j].points));
            out[i] = 1 + below.map(|&j| out[j]).max().unwrap_or(0);
        }
        // Two carriageways stay level, though only one may cross a path.
        for (k, &i) in level.iter().enumerate() {
            for &j in &level[k + 1..] {
                let twins = lines[i].kind == lines[j].kind && (beside(&lines[i].points, &lines[j].points) || beside(&lines[j].points, &lines[i].points));
                if twins { (out[i], out[j]) = (out[i].max(out[j]), out[i].max(out[j])); }
            }
        }
    }
    out
}

fn over_water(line: &[Vec2], area: [Vec2; 2], waters: &[Water]) -> bool {
    if waters.is_empty() || length(line) < 14. { return false; }
    let mid = line[line.len() / 2];
    waters.iter().filter(|w| !apart(area, w.bounds, 0.)).any(|w| {
        let last = [w.ring[w.ring.len() - 1], w.ring[0]];
        let edges = w.ring.windows(2).map(|e| [e[0], e[1]]).chain(std::iter::once(last));
        if line.windows(2).any(|v| edges.clone().any(|e| meeting([v[0], v[1]], e).is_some())) {
            return true;
        }
        // Or the whole bridge lies inside a wide river or lake polygon.
        let mut inside = false;
        let mut prev = *w.ring.last().unwrap();
        for &cur in &w.ring {
            if (cur.y > mid.y) != (prev.y > mid.y)
                && mid.x < (prev.x - cur.x) * (mid.y - cur.y) / (prev.y - cur.y) + cur.x
            {
                inside = !inside;
            }
            prev = cur;
        }
        inside
    })
}

/// Which decks something on the map passes below: a road, our own path or a
/// lower deck. Those that run into one of these, or beside it as its other
/// carriageway, are up there with it. A railway or river counts below our own
/// road: elsewhere the bridge is drawn on the ground.
pub fn raised(lines: &[Line], streets: [&[Street]; 2], rails: &[Street], waters: &[Water], route: &[Sample]) -> Vec<bool> {
    // The road that leads onto a deck touches its end, too.
    let inside = |l: &Line, p: Vec2| [l.points[0], l.points[l.points.len() - 1]].iter().all(|e| e.distance(p) > 2. * SAME);
    let below = |l: &Line, a: Vec2, b: Vec2| l.points.windows(2).any(|w| meeting([w[0], w[1]], [a, b]).is_some_and(|p| inside(l, p)));
    let mut out: Vec<bool> = lines.iter().map(|l| {
        let area = bounds(&l.points);
        lines.iter().any(|o| o.layer < l.layer && cross(&l.points, &o.points))
            || streets.into_iter().flatten().filter(|s| !apart(area, s.bounds, 0.)).any(|s| s.points.windows(2).any(|w| below(l, w[0], w[1])))
            || route.windows(2).any(|w| w[0].at.distance(w[1].at) < 20. && below(l, w[0].at, w[1].at))
            || l.kind == Kind::Road && driven(&l.points, l.half, route)
                && (rails.iter().any(|r| !apart(area, r.bounds, 0.) && cross(&l.points, &r.points))
                    || over_water(&l.points, area, waters))
    }).collect();
    let joined = |a: &Line, b: &Line| {
        let ends = |a: &Line, b: &Line| [a.points[0], a.points[a.points.len() - 1]].iter().any(|&p| foot(p, &b.points).is_some_and(|f| f.0 < 2. * SAME));
        a.layer == b.layer && a.kind == b.kind && (ends(a, b) || ends(b, a) || beside(&a.points, &b.points))
    };
    loop {
        let more: Vec<usize> = (0..lines.len()).filter(|&i| !out[i] && (0..lines.len()).any(|j| out[j] && joined(&lines[i], &lines[j]))).collect();
        if more.is_empty() { return out; }
        more.into_iter().for_each(|i| out[i] = true);
    }
}

/// Whether the route follows a line.
pub fn driven(line: &[Vec2], half: f32, route: &[Sample]) -> bool {
    let area = bounds(line);
    let on = route.iter().filter(|s| !apart([s.at; 2], area, half + 4.) && foot(s.at, line).is_some_and(|f| f.0 < half + 4. && f.2.perp_dot(s.heading).abs() < ALONGSIDE)).count();
    on as f32 * super::ride::STEP >= (0.5 * length(line)).min(12.)
}

/// Whether most of `line` runs alongside `of`, no farther than the two
/// carriageways of a road do.
pub fn beside(of: &[Vec2], line: &[Vec2]) -> bool {
    if apart(bounds(of), bounds(line), APART) { return false; }
    let near = line.windows(2).flat_map(|w| [0.25, 0.75].map(|t| (w[0].lerp(w[1], t), w[1] - w[0], w[0].distance(w[1]))));
    let share: f32 = near.filter(|(p, d, _)| foot(*p, of).is_some_and(|f| f.0 < APART && d.normalize_or_zero().perp_dot(f.2).abs() < ALONGSIDE)).map(|n| n.2 * 0.5).sum();
    share > 0.5 * length(line)
}

/// The ends of `n` equal parts of a line.
pub fn divided(line: &[Vec2], n: f32) -> Vec<Vec2> {
    let step = length(line) / n;
    let (mut out, mut left) = (vec![line[0]], step);
    for w in line.windows(2) {
        let long = w[0].distance(w[1]);
        while left < long && out.len() < n as usize {
            out.push(w[0].lerp(w[1], left / long));
            left += step;
        }
        left -= long;
    }
    out.push(line[line.len() - 1]);
    out
}

/// A smooth curve through the mapped points, finer where it bends.
pub fn smooth(line: &[Vec2]) -> Vec<Vec2> {
    let mut out = vec![line[0]];
    for i in 0..line.len() - 1 {
        let (b, c) = (line[i], line[i + 1]);
        let a = if i > 0 { line[i - 1] } else { b * 2. - c };
        let d = line.get(i + 2).copied().unwrap_or(c * 2. - b);
        let long = b.distance(c);
        let bent = (b - a).normalize_or_zero().dot((c - b).normalize_or_zero()).min((c - b).normalize_or_zero().dot((d - c).normalize_or_zero())) < 0.9995;
        let n = (long / STEP[usize::from(!bent)]).ceil().max(1.) as usize;
        // Tangents limited by the neighbours' lengths, or a short piece
        // beside a long one would loop.
        let slope = |p: Vec2, q: Vec2, r: Vec2| {
            let (l, m) = (p.distance(q).max(1e-3), q.distance(r).max(1e-3));
            ((q - p) / l * m + (r - q) / m * l) / (l + m)
        };
        let (from, to) = (slope(a, b, c) * long, slope(b, c, d) * long);
        for k in 1..=n {
            let t = k as f32 / n as f32;
            let (t2, t3) = (t * t, t * t * t);
            out.push(b * (2. * t3 - 3. * t2 + 1.) + from * (t3 - 2. * t2 + t) + c * (3. * t2 - 2. * t3) + to * (t3 - t2));
        }
    }
    out
}

/// From `at` on along the lines, turning as little as possible where one
/// ends, for `metres`. Also which lines it used. None without a line there.
pub fn follow<'a>(lines: impl Iterator<Item = (&'a [Vec2], Flow)> + Clone, at: Vec2, dir: Vec2, metres: f32) -> Option<(Vec<Vec2>, Vec<usize>)> {
    let (mut here, mut dir, mut left) = (at, dir, metres);
    let (mut path, mut used) = (vec![at], vec![]);
    while left > 0. {
        let next = lines.clone().enumerate().filter(|(i, _)| !used.contains(i)).flat_map(|(i, (l, flow))| {
            let last = l.len() - 1;
            [(i, l, 0, 1), (i, l, last, last - 1)].into_iter().filter(move |c| flow.allows(if c.2 == 0 { 1. } else { -1. }))
        }).filter(|(_, l, e, _)| l[*e].distance(here) < SAME)
            .map(|c| ((c.1[c.3] - c.1[c.2]).normalize_or_zero().dot(dir), c))
            .filter(|c| c.0 > BEND).max_by(|a, b| a.0.total_cmp(&b.0));
        let Some((_, (i, line, from, _))) = next else { break };
        used.push(i);
        let mut points = line.to_vec();
        if from != 0 { points.reverse(); }
        for w in points.windows(2) {
            let long = w[0].distance(w[1]);
            if long < 0.05 { continue; }
            dir = (w[1] - w[0]) / long;
            path.push(w[0] + dir * long.min(left));
            left -= long;
            if left <= 0. { break; }
        }
        here = *path.last().unwrap();
    }
    (path.len() > 1).then_some((path, used))
}

/// Cross-sections along a line at one height.
pub fn stations(line: &[Vec2], half: f32, top: f32) -> Vec<Station> {
    let mut along = 0.;
    (0..line.len()).map(|i| {
        let (a, b) = (line[i.saturating_sub(1)], line[(i + 1).min(line.len() - 1)]);
        if i > 0 { along += line[i - 1].distance(line[i]); }
        let dir = (b - a).normalize_or(Vec2::Y);
        Station { at: line[i], side: -dir.perp(), along, half: [half; 2], meets: [false; 2], laps: [0.; 2], top, solid: false }
    }).collect()
}

pub fn deck(line: &Line, rank: u8) -> Option<Deck> {
    let mut points = line.points.clone();
    points.dedup_by(|a, b| a.distance(*b) < 0.2);
    if points.len() < 2 { return None; }
    let stations = stations(&smooth(&points), line.half, LEVEL * f32::from(rank));
    // Nothing continues past a cut: it is out of sight.
    Some(Deck { kind: line.kind, rank, half: line.half, mapped: 0..stations.len(), stations, columns: vec![], cut: line.cut, abutment: [false; 2], ours: false, sunk: None, laid: false, gaps: Default::default(), flow: line.flow })
}

/// The map has the lanes of a bridge. Our own also carries a footway or a
/// shoulder on either side, and the way we drive, where the map is off.
pub fn widen(decks: &mut [Deck], route: &[Sample], owned: &[Option<usize>]) {
    for (k, deck) in decks.iter_mut().enumerate().filter(|(_, d)| d.laid && d.kind == Kind::Road) {
        let line = deck.line();
        let mut half = [deck.half; 2];
        for (s, _) in route.iter().zip(owned).filter(|(_, o)| **o == Some(k)) {
            let Some((_, q, dir, _)) = foot(s.at, &line) else { continue };
            // The side of a station points right.
            let right = -(s.at - q).dot(dir.perp());
            half = [half[0].max(OURS - right), half[1].max(OURS + right)];
        }
        deck.half += WALK;
        for s in &mut deck.stations { s.half = half.map(|h| h + WALK); }
    }
}

/// Lanes, slip roads and carriageways of one level side by side read as one:
/// each deck ends halfway to its neighbour. Where one merges into a wider
/// one, that keeps its width and the other ends at its edge.
pub fn meet(decks: &mut [Deck]) {
    let lines: Vec<_> = decks.iter().map(|d| { let l: Vec<Vec2> = d.stations.iter().map(|s| s.at).collect(); (bounds(&l), l, d.rank, d.half) }).collect();
    for (i, deck) in decks.iter_mut().enumerate() {
        for (j, (area, line, rank, half)) in lines.iter().enumerate() {
            let near = deck.half + half + GAP;
            if i == j || *rank != deck.rank || apart(lines[i].0, *area, near) { continue; }
            for s in &mut deck.stations {
                if apart([s.at; 2], *area, near) { continue; }
                let Some((d, q, dir)) = foot_near(s.at, line, near) else { continue };
                if dir.dot(s.side).abs() > ALONGSIDE { continue; }
                let k = usize::from((q - s.at).dot(s.side) > 0. || d < 0.05 && i < j);
                // Past the neighbour's end only the overlap counts.
                let across = (q - s.at).dot(s.side).abs().max(d.min(0.05));
                if d - across > 2. { continue; }
                let both = deck.half + half;
                let wider = deck.half > *half || deck.half == *half && i < j;
                if across > MERGING * both {
                    let edge = across * deck.half / both + SEAM;
                    // A slit between them closes, too.
                    if edge < s.half[k] || !s.meets[k] { (s.half[k], s.laps[k]) = (edge, SEAM); }
                    s.meets[k] = true;
                } else if wider {
                    // Its edge is the other's, until that is all inside.
                    s.meets[k] |= across + half > deck.half;
                } else {
                    let edge = (across - half).max(0.);
                    if edge + 5. * SEAM < s.half[k] { (s.half[k], s.laps[k]) = (edge + 5. * SEAM, 5. * SEAM); }
                    s.meets[k] = true;
                    s.meets[1 - k] |= across + deck.half <= *half;
                }
            }
        }
    }
}
