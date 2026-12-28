//! Which road the car was on, by the whole recording at once: a hidden Markov
//! model (Newson & Krumm 2009) whose states are a road, a direction and how far
//! GPS is off, since that drifts by metres over minutes and would otherwise
//! count as new evidence each second. Forward-backward says how sure it is.
use super::graph::{Edge, Graph};
use glam::DVec2;
use map_format::proto::Structure;
use std::f64::consts::{PI, TAU};

/// GPS may be off by so many cells of so many metres to each side.
const OFF: i32 = 3;
const GRID: f64 = 3.;
const SIDE: usize = 2 * OFF as usize + 1;
const CELLS: usize = SIDE * SIDE;
/// Metres it usually is, and how fast that changes: metres squared per second.
const ASTRAY: f64 = 3.5;
const DRIFT: f64 = 0.06;
/// Metres and radians that count as one deviation, for the car and the map
/// together, and how much of a place's evidence is new.
const ASIDE: f64 = 1.3;
const TURNED: f64 = 0.16;
const FRESH: f64 = 0.5;
/// Of no road at all: what each place costs, and leaving or finding the map.
const NOWHERE: f64 = 4.5;
const LEAVES: f64 = 6.;
/// To turn into a yard, and to turn around.
const YARD: f64 = 1.5;
const TURNS: f64 = 5.;
/// To have no fix under the open sky, and to have one in a tunnel.
const BLIND: f64 = 0.7;
const SEES: f64 = 0.15;
/// A place counts so many metres after the last.
const STEP: f64 = 2.;

/// A GPS fix or a pose of the car's own dead reckoning, headings
/// counterclockwise from the first axis or NaN.
#[derive(Clone, Copy)]
pub struct Sample {
    pub time: f64,
    pub at: DVec2,
    pub heading: f64,
    /// Doesn't continue the one before.
    pub gap: bool,
}

/// The car at one of the times asked for.
#[derive(Clone, Copy, Debug)]
pub struct Place {
    pub at: DVec2,
    pub heading: f64,
    pub fix: bool,
    /// Metres since the place before, backwards below zero.
    pub moved: f64,
    /// How far it came is a guess.
    pub loose: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct Found {
    pub edge: Edge,
    /// How likely it was this road and no other.
    pub sure: f64,
    /// Metres from the edge's start.
    pub s: f64,
}

fn turn(angle: f64) -> f64 {
    (angle + PI).rem_euclid(TAU) - PI
}

fn sample(all: &[Sample], time: f64, apart: f64) -> Option<Sample> {
    let i = all.partition_point(|s| s.time <= time);
    let (a, b) = (all.get(i.checked_sub(1)?)?, all.get(i));
    match b {
        Some(b) if !b.gap && b.time - a.time < apart => {
            let k = (time - a.time) / (b.time - a.time);
            Some(Sample { time, at: a.at.lerp(b.at, k), heading: a.heading + turn(b.heading - a.heading) * k, gap: false })
        }
        _ => (time - a.time < apart / 3.).then_some(*a),
    }
}

/// Smooths what is known at some of `times`, by those before and after alike.
/// Outliers lose their vote. Gaps are bridged in a straight line.
fn smooth(times: &[f64], values: &[Option<(DVec2, f64)>], tau: f64, scale: f64, part: &[usize]) -> Vec<Option<DVec2>> {
    let mean = |i: usize, reach: f64, last: Option<&Vec<Option<DVec2>>>| {
        let (mut sum, mut weight) = (DVec2::ZERO, 0.);
        let from = times.partition_point(|t| *t < times[i] - 3. * reach);
        for j in from..times.len() {
            if times[j] > times[i] + 3. * reach { break; }
            let Some((v, w)) = values[j].filter(|_| part[i] == part[j]) else { continue };
            let fits = last.and_then(|l| l[j]).map_or(1., |m| 1. / (1. + (v - m).length_squared() / (scale * scale)));
            let w = w * fits * (-(times[j] - times[i]).abs() / reach).exp();
            sum += v * w;
            weight += w;
        }
        (weight > 1e-6).then(|| sum / weight)
    };
    let mut last: Option<Vec<Option<DVec2>>> = None;
    for _ in 0..3 {
        // First more broadly, or an outlier would only fit itself.
        let reach = if last.is_none() { 3. * tau } else { tau };
        last = Some((0..times.len()).map(|i| values[i].and_then(|_| mean(i, reach, last.as_ref()))).collect());
    }
    let mut out = last.unwrap();
    let known: Vec<usize> = (0..out.len()).filter(|i| out[*i].is_some()).collect();
    for i in 0..out.len() {
        if out[i].is_some() { continue; }
        let k = known.partition_point(|j| *j < i);
        let beside = |k: Option<usize>| k.and_then(|k| known.get(k)).filter(|j| part[**j] == part[i]).map(|j| (times[*j], out[*j].unwrap()));
        out[i] = match (beside(k.checked_sub(1)), beside(Some(k))) {
            (Some((t, a)), Some((u, b))) => Some(a.lerp(b, (times[i] - t) / (u - t))),
            (a, b) => a.or(b).map(|v| v.1),
        };
    }
    out
}

/// The way driven: the shape of the car's own dead reckoning, where GPS has it.
pub fn places(times: &[f64], poses: &[Sample], fixes: &[Sample]) -> Vec<Option<Place>> {
    let local: Vec<Option<Sample>> = times.iter().map(|t| sample(poses, *t, 0.6)).collect();
    // A receiver without a signal may go on repeating its last place.
    let fixed: Vec<Option<Sample>> = times.iter().map(|t| sample(fixes, *t, 2.5)).collect();
    let fixed: Vec<Option<Sample>> = (0..times.len()).map(|i| {
        let j = i.checked_sub(1)?;
        let stuck = fixed[i]?.at.distance(fixed[j]?.at) < 0.01 && local[i]?.at.distance(local[j]?.at) > 1.;
        fixed[i].filter(|_| !stuck)
    }).collect();
    // Parts of the drive that dead reckoning connects.
    let mut part = vec![0; times.len()];
    for i in 1..times.len() {
        let [a, b] = [i - 1, i].map(|i| poses.partition_point(|p| p.time <= times[i]));
        let broken = local[i].is_none() || local[i - 1].is_none() || poses[a..b].iter().any(|p| p.gap);
        part[i] = part[i - 1] + usize::from(broken);
    }
    // How far its axes are turned from east and north, as a unit vector.
    let turned: Vec<Option<(DVec2, f64)>> = (0..times.len()).map(|i| {
        let (j, k) = (i.saturating_sub(3), (i + 3).min(times.len() - 1));
        let mut sum = DVec2::ZERO;
        if part[j] == part[k] {
            if let (Some(a), Some(b), Some(c), Some(d)) = (fixed[j], fixed[k], local[j], local[k]) {
                let (g, l) = (b.at - a.at, d.at - c.at);
                if l.length() > 8. && (g.length() / l.length() - 1.).abs() < 0.3 { sum += DVec2::new(l.x, -l.y).rotate(g).normalize() * l.length().min(60.); }
            }
        }
        if let (Some(f), Some(p)) = (fixed[i], local[i]) {
            let moving = i > 0 && local[i - 1].is_some_and(|q| q.at.distance(p.at) > 2.);
            if f.heading.is_finite() && moving { sum += DVec2::from_angle(f.heading - p.heading) * 6.; }
        }
        (sum.length() > 1.).then(|| (sum.normalize(), sum.length()))
    }).collect();
    let turned = smooth(times, &turned, 15., 0.2, &part);

    let mut reckoned = vec![DVec2::ZERO; times.len()];
    let mut moved = vec![0.; times.len()];
    let mut loose = vec![false; times.len()];
    let heading: Vec<Option<f64>> = (0..times.len()).map(|i| Some(local[i]?.heading + turned[i]?.to_angle())).collect();
    for i in 1..times.len() {
        let step = match (local[i - 1], local[i], turned[i]) {
            (Some(a), Some(b), Some(by)) if part[i] == part[i - 1] => {
                let step = by.normalize().rotate(b.at - a.at);
                let ahead = heading[i].map_or(1., |h| DVec2::from_angle(h).dot(step)) >= 0.;
                moved[i] = step.length() * if ahead { 1. } else { -1. };
                step
            }
            _ => {
                loose[i] = true;
                let step = fixed[i - 1].zip(fixed[i]).map_or(DVec2::ZERO, |(a, b)| b.at - a.at);
                moved[i] = step.length();
                step
            }
        };
        reckoned[i] = reckoned[i - 1] + step;
    }
    let off: Vec<Option<(DVec2, f64)>> = (0..times.len()).map(|i| Some((fixed[i]?.at - reckoned[i], 1.))).collect();
    let off = smooth(times, &off, 4., 3., &part);
    (0..times.len()).map(|i| {
        Some(Place { at: reckoned[i] + off[i]?, heading: heading[i]?, fix: fixed[i].is_some(), moved: moved[i], loose: loose[i] })
    }).collect()
}

/// How far GPS is off in a cell.
fn off(cell: usize) -> DVec2 {
    DVec2::new((cell % SIDE) as f64 - f64::from(OFF), (cell / SIDE) as f64 - f64::from(OFF)) * GRID
}

/// A road at a place, or none.
struct State {
    edge: Option<Edge>,
    minor: bool,
    /// Metres along it, and how likely the place is, for each cell.
    s: Vec<f64>,
    fits: Vec<f64>,
}

/// From a state to one of the next place: how likely, or the metres between
/// the start of the one and that of the other.
enum Link {
    Even(f64),
    Along { more: f64, chance: f64 },
    /// On the same road, so long, the other way.
    Around(f64),
}

struct Column {
    states: Vec<State>,
    /// By which states of the column before, and how.
    links: Vec<(usize, usize, Link)>,
    place: Place,
    seconds: f64,
}

fn states(graph: &Graph, place: &Place) -> Vec<State> {
    let ahead = DVec2::from_angle(place.heading);
    let worst = GRID * f64::from(OFF) * 1.5;
    let mut out: Vec<State> = graph.near(place.at, worst + 16.).into_iter().flat_map(|road| graph.edges(road)).filter_map(|edge| {
        let road = &graph.roads[edge.road];
        let middle = graph.spot(edge, place.at);
        if middle.right.abs() > worst + road.half || middle.beyond > worst || middle.ahead.dot(ahead) < -0.3 { return None; }
        let [own, other] = graph.lanes(edge);
        // Where the middle of a car may be. Narrow streets are shared.
        let left = graph.divide(edge) + if other == 0 || own + other > 2 { 0.8 } else { 0. };
        let right = (road.half - 0.8).max(left);
        let sky = match (road.structure, place.fix) { (Structure::Tunnel, true) => SEES, (Structure::Tunnel, false) | (_, true) => 0., _ => BLIND };
        let (s, fits): (Vec<f64>, Vec<f64>) = (0..CELLS).map(|cell| {
            let spot = graph.spot(edge, place.at + off(cell));
            let aside = (spot.right - spot.right.clamp(left, right)).hypot(spot.beyond) / ASIDE;
            let bend = turn(place.heading - spot.ahead.to_angle()) / TURNED;
            let held = |x: f64, most: f64| x / (1. + x / most);
            (spot.s, FRESH * (held(0.5 * aside * aside, 25.) + held(0.5 * bend * bend, 14.)) + sky)
        }).unzip();
        (fits.iter().any(|c| *c < 12.)).then(|| State { edge: Some(edge), minor: road.minor, s, fits: fits.into_iter().map(|c| (-c).exp()).collect() })
    }).collect();
    out.push(State { edge: None, minor: false, s: vec![0.; CELLS], fits: vec![(-FRESH * NOWHERE).exp(); CELLS] });
    out
}

fn links(graph: &Graph, before: &[State], now: &[State], place: &Place) -> Vec<(usize, usize, Link)> {
    let limit = (place.moved.abs() + 40.).min(1500.);
    let mut out = vec![];
    for (i, a) in before.iter().enumerate() {
        let Some(from) = a.edge else {
            out.extend(now.iter().enumerate().map(|(j, b)| (i, j, Link::Even(if b.edge.is_none() { 1. } else { (-LEAVES).exp() }))));
            continue;
        };
        let length = graph.length(from.road);
        let reach = graph.reach(graph.end(from), limit);
        for (j, b) in now.iter().enumerate() {
            let Some(to) = b.edge else {
                out.push((i, j, Link::Even((-LEAVES).exp())));
                continue;
            };
            let chance = if b.minor && !a.minor { (-YARD).exp() } else { 1. };
            if to == from {
                out.push((i, j, Link::Along { more: 0., chance }));
            } else if to == from.turned() {
                out.push((i, j, Link::Around(length)));
            } else if let Some((far, _)) = reach.get(&graph.start(to)) {
                out.push((i, j, Link::Along { more: length + far, chance }));
            }
        }
    }
    out
}

impl Column {
    /// How likely the way from one state to the other is where GPS is off alike.
    fn chance(&self, before: &Column, (i, j, link): &(usize, usize, Link), cell: usize) -> f64 {
        let (from, to) = (before.states[*i].s[cell], self.states[*j].s[cell]);
        let (moved, room) = (self.place.moved, if self.place.loose { 20. } else { 1.5 + 0.04 * self.place.moved.abs() });
        match link {
            Link::Even(chance) => *chance,
            Link::Along { more, chance } => chance * (-((more + to - from - moved).abs() / room).min(30.)).exp(),
            // Turning takes some metres itself.
            Link::Around(length) => (-TURNS - (((length - to - from).abs() - moved.abs()).max(0.) / room).min(30.)).exp(),
        }
    }
}

/// How the error drifts from cell to cell, so that it stays within reason.
fn drift(seconds: f64, fix: bool, chances: &mut [f64]) {
    let q = (DRIFT * seconds * if fix { 1. } else { 6. } / (2. * GRID * GRID)).min(0.2);
    let usual: Vec<f64> = (-OFF..=OFF).map(|i| (-0.5 * (f64::from(i) * GRID / ASTRAY).powi(2)).exp()).collect();
    let mut next = [0.; CELLS];
    for step in [1, SIDE] {
        next.copy_from_slice(chances);
        for cell in 0..CELLS {
            let i = if step == 1 { cell % SIDE } else { cell / SIDE };
            if i + 1 == SIDE { continue; }
            // Detailed balance between neighbours keeps the usual spread.
            let flow = chances[cell] * q * (usual[i + 1] / usual[i]).min(1.) - chances[cell + step] * q * (usual[i] / usual[i + 1]).min(1.);
            next[cell] -= flow;
            next[cell + step] += flow;
        }
        chances.copy_from_slice(&next);
    }
}

fn even(rows: &mut [Vec<f64>]) {
    let sum: f64 = rows.iter().flatten().sum();
    if sum > 0. { rows.iter_mut().flatten().for_each(|v| *v /= sum); }
}

/// For each of `times` the road, or none where it knows of no place.
pub fn matched(graph: &Graph, times: &[f64], places: &[Option<Place>]) -> Vec<Option<Found>> {
    let mut out = vec![None; times.len()];
    // Places apart enough to say something new, and those that stand for others.
    let mut stretches: Vec<Vec<(Column, Vec<usize>)>> = vec![];
    let (mut open, mut last, mut carried) = (false, 0., 0.);
    for (i, place) in places.iter().enumerate() {
        let Some(place) = place else { open = false; continue };
        if open {
            carried += place.moved;
            let columns = stretches.last_mut().unwrap();
            if f64::abs(carried) < STEP && !place.loose {
                columns.last_mut().unwrap().1.push(i);
                continue;
            }
            let place = Place { moved: carried, ..*place };
            let now = states(graph, &place);
            let links = links(graph, &columns.last().unwrap().0.states, &now, &place);
            columns.push((Column { states: now, links, place, seconds: times[i] - last }, vec![i]));
        } else {
            stretches.push(vec![(Column { states: states(graph, place), links: vec![], place: *place, seconds: 0. }, vec![i])]);
        }
        (open, last, carried) = (true, times[i], 0.);
    }
    for columns in &stretches { solve(columns, &mut out); }
    out
}

fn solve(columns: &[(Column, Vec<usize>)], out: &mut [Option<Found>]) {
    let usual = |cell: usize| (-0.5 * off(cell).length_squared() / (ASTRAY * ASTRAY)).exp();
    // Forward.
    let mut forward: Vec<Vec<Vec<f64>>> = Vec::with_capacity(columns.len());
    for (k, (c, _)) in columns.iter().enumerate() {
        let mut now: Vec<Vec<f64>> = if k == 0 {
            c.states.iter().map(|s| (0..CELLS).map(|cell| usual(cell) * if s.minor { (-YARD).exp() } else { 1. }).collect()).collect()
        } else {
            let before = &columns[k - 1].0;
            let mut now = vec![vec![0.; CELLS]; c.states.len()];
            for link in &c.links {
                let from = &forward[k - 1][link.0];
                for cell in 0..CELLS { if from[cell] > 1e-14 { now[link.1][cell] += from[cell] * c.chance(before, link, cell); } }
            }
            now.iter_mut().for_each(|row| drift(c.seconds, c.place.fix, row));
            now
        };
        for (row, s) in now.iter_mut().zip(&c.states) { for (v, f) in row.iter_mut().zip(&s.fits) { *v *= f; } }
        even(&mut now);
        forward.push(now);
    }
    // Backward, and both together.
    let mut found: Vec<Vec<(Edge, f64, f64)>> = vec![vec![]; columns.len()];
    let mut none = vec![0.; columns.len()];
    let mut after = vec![vec![1.; CELLS]; columns[columns.len() - 1].0.states.len()];
    for k in (0..columns.len()).rev() {
        let c = &columns[k].0;
        let both: Vec<Vec<f64>> = forward[k].iter().zip(&after).map(|(a, b)| a.iter().zip(b).map(|(a, b)| a * b).collect()).collect();
        let sum: f64 = both.iter().flatten().sum();
        for (s, row) in c.states.iter().zip(&both) {
            let chance: f64 = row.iter().sum();
            let at = row.iter().zip(&s.s).map(|(w, s)| w * s).sum::<f64>() / chance.max(1e-300);
            match s.edge { Some(e) => found[k].push((e, chance / sum, at)), None => none[k] = chance / sum }
        }
        if k == 0 { break; }
        let before = &columns[k - 1].0;
        for (row, s) in after.iter_mut().zip(&c.states) {
            for (v, f) in row.iter_mut().zip(&s.fits) { *v *= f; }
            // The same both ways once weighed by what is usual.
            for (cell, v) in row.iter_mut().enumerate() { *v *= usual(cell); }
            drift(c.seconds, c.place.fix, row);
            for (cell, v) in row.iter_mut().enumerate() { *v /= usual(cell); }
        }
        let mut next = vec![vec![0.; CELLS]; before.states.len()];
        for link in &c.links {
            for cell in 0..CELLS { if after[link.1][cell] > 1e-300 { next[link.0][cell] += after[link.1][cell] * c.chance(before, link, cell); } }
        }
        even(&mut next);
        after = next;
    }
    let best: Vec<Option<(Edge, f64, f64)>> = found.iter().zip(&none).map(|(f, none)| f.iter().copied().max_by(|a, b| a.1.total_cmp(&b.1)).filter(|b| b.1 > *none)).collect();
    for (k, (_, seconds)) in columns.iter().enumerate() {
        let Some((edge, _, s)) = best[k] else { continue };
        // Where one road leads on to the next it matters little which it is.
        let way: Vec<Edge> = best[k.saturating_sub(2)..(k + 3).min(best.len())].iter().flatten().map(|b| b.0).collect();
        let sure = found[k].iter().filter(|f| way.contains(&f.0)).map(|f| f.1).sum();
        for i in seconds { out[*i] = Some(Found { edge, sure, s }); }
    }
}
