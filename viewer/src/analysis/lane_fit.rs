//! Presentation of recorded lane paint in Replay's map view. One scan's
//! trace (`markings`) carries raster noise, gaps and stray fragments. This
//! pools the last scans, keeps lines several of them agree on and draws
//! each as one smooth curve that stays within [`tolerance`] of the
//! observations. The traces themselves stay as they are: Signals only, the
//! inspector and the cycle-lane and crossing inference read those.
use super::lane_field::{Field, Seg, Taken};
use super::markings::{Cells, Line, Style};
use super::pose::Relative;
use super::smoothing::smooth;
use std::rc::Rc;

/// Node spacing along a curve, metres.
pub const STEP: f64 = 1.0;
/// Samples in so many metres.
const fn over(metres: f64) -> usize {
    (metres / STEP) as usize
}
/// Another scan's trace of the same stripe lies this close.
const SAME: f64 = 0.45;
/// A lesser line running this close beside a longer one is its ghost.
const GHOST: f64 = 0.8;
/// Both widen this much per metre beyond 20 m: scans disagree further out,
/// and sooner across the road than along it. Lanes stay well apart.
const SPREAD: f64 = 0.045;
/// Longest hole in one line that is bridged.
const BRIDGE: f64 = 4.5;

const POOLED: f64 = 0.55;
/// Behind the front axle a scan hardly has a say on the look of a line.
const PASSED: f64 = -1.0;

/// How far a curve may leave the observed line `r` metres from the car.
/// Perception itself is coarser further out. Pooling and smoothing each
/// get a share, so together they respect it.
pub fn tolerance(r: f64) -> f64 {
    0.12 + 0.012 * (r - 20.0).max(0.0)
}

fn widened(reach: f64, p: [f64; 2], most: f64) -> f64 {
    (reach + SPREAD * ((3.0 * p[0]).hypot(p[1]) - 20.0).max(0.0)).min(most)
}

/// How far another scan's trace of the line through `p` may lie. Range is
/// perception's weak axis, so lines across the road differ the most.
fn matching(p: [f64; 2], dir: [f64; 2], most: f64) -> f64 {
    if dir[0].abs() > dir[1].abs() && p[0].abs() < p[1].abs() { 1.0 } else { widened(SAME, p, most) }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Look {
    pub style: Style,
    pub yellow: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Node {
    pub p: [f64; 2],
    /// Unit tangent toward the next node.
    pub dir: [f64; 2],
    pub alpha: f64,
    pub look: Look,
}

/// Nodes about [`STEP`] apart.
pub type Curve = Vec<Node>;

/// One scan's traced paint, indexed, in its own car frame.
pub struct Traced {
    chains: Vec<Vec<usize>>,
    points: Vec<[f64; 2]>,
    looks: Vec<Look>,
    field: Field,
    /// The look of each segment in `field`.
    drawn: Vec<Look>,
}

fn dist(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn unit(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    let n = dist(a, b).max(1e-9);
    [(b[0] - a[0]) / n, (b[1] - a[1]) / n]
}

fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

impl Traced {
    /// Joins traced segments that share an end into polylines.
    pub fn new(lines: &[Line]) -> Traced {
        let look = |l: &Line| Look { style: Style { dash: l.dash, gap: l.gap, width: l.width }, yellow: l.yellow };
        let mut ids = Cells::default();
        let (mut points, mut looks, mut links) = (vec![], vec![], Vec::<[usize; 2]>::new());
        const NONE: usize = usize::MAX;
        for l in lines {
            let ends = [[l.x, l.z], [l.x + l.dx * l.length, l.z + l.dz * l.length]].map(|p| {
                // Millimetres, within 85 m, and the class.
                let mm = |v: f64| (v * 1000.0).round() as i64 & 0xf_ffff;
                *ids.entry((mm(p[0]) << 40) | (mm(p[1]) << 20) | ((l.dash * 10.0) as i64 * 2) | i64::from(l.yellow)).or_insert_with(|| {
                    points.push(p);
                    looks.push(look(l));
                    links.push([NONE; 2]);
                    points.len() - 1
                })
            });
            for (a, b) in [(ends[0], ends[1]), (ends[1], ends[0])] {
                if let Some(slot) = links[a].iter_mut().find(|s| **s == NONE) {
                    *slot = b;
                }
            }
        }
        let mut seen = vec![false; points.len()];
        let mut chains = vec![];
        // Open ends first, then closed loops.
        for loops in [false, true] {
            for start in 0..points.len() {
                if seen[start] || (!loops && links[start][1] != NONE) {
                    continue;
                }
                let (mut chain, mut at) = (vec![start], start);
                seen[start] = true;
                while let Some(&next) = links[at].iter().find(|&&n| n != NONE && !seen[n]) {
                    seen[next] = true;
                    chain.push(next);
                    at = next;
                }
                if chain.len() > 1 {
                    chains.push(chain);
                }
            }
        }
        let field = Field::new(lines.iter().map(|l| Seg { a: [l.x, l.z], dir: [l.dx, l.dz], length: l.length }).collect());
        Traced { chains, points, looks, field, drawn: lines.iter().map(look).collect() }
    }
}

/// A traced scan placed in the fit's frame.
pub struct Source {
    pub scan: Rc<Traced>,
    /// Scan to fit frame and back.
    pub place: Relative,
    pub back: Relative,
    pub weight: f64,
    /// Taken further back: only for the road behind the car.
    pub trail: bool,
}

/// The raster behind a recorder, and the reach to each side and ahead.
const SIGHT: [f64; 3] = [17.0, 42.0, 85.0];

impl Source {
    /// How much this scan has to say about `p`: nothing out of its sight,
    /// and less further away, where perception is coarser.
    fn say(&self, p: [f64; 2]) -> f64 {
        let [x, z] = moved(&self.back, p);
        if (self.trail && p[1] < TRAIL) || z > SIGHT[0] || x.abs() > SIGHT[1] || z < -SIGHT[2] {
            return 0.0;
        }
        // Ease out over the last metres behind: scans hand over gradually.
        self.weight * ((SIGHT[0] - z) / 5.0).clamp(0.05, 1.0) / (1.0 + (x.hypot(z) / 30.0).powi(2))
    }
}

/// `Relative` applied to a point, and to a direction.
pub fn moved(r: &Relative, p: [f64; 2]) -> [f64; 2] {
    let d = turned(r, p);
    [d[0] + r.dx, d[1] + r.dz]
}

pub fn turned(r: &Relative, d: [f64; 2]) -> [f64; 2] {
    [d[0] * r.c + d[1] * r.s, d[1] * r.c - d[0] * r.s]
}

/// A polyline sample while fitting. `seen` is the share of scans that
/// traced it, 0 where a hole is bridged.
#[derive(Clone, Copy)]
struct Sample {
    p: [f64; 2],
    seen: f64,
    /// Which scans traced it, one bit each.
    by: u8,
    look: Look,
}

/// Even samples along a polyline.
fn resample(points: &[([f64; 2], Look)]) -> Vec<([f64; 2], Look)> {
    let length: f64 = points.windows(2).map(|w| dist(w[0].0, w[1].0)).sum();
    let n = (length / STEP).round() as usize;
    if n == 0 {
        return vec![];
    }
    let step = length / n as f64;
    let mut out = Vec::with_capacity(n + 1);
    let mut at = 0.0;
    for w in points.windows(2) {
        let d = dist(w[0].0, w[1].0);
        while out.len() as f64 * step <= at + d && out.len() < n {
            let t = if d > 0.0 { (out.len() as f64 * step - at) / d } else { 0.0 };
            out.push(([0, 1].map(|k| w[0].0[k] + (w[1].0[k] - w[0].0[k]) * t), w[0].1));
        }
        at += d;
    }
    out.extend(points.last());
    out
}

fn tangent(p: &[Sample], i: usize, reach: usize) -> [f64; 2] {
    unit(p[i.saturating_sub(reach)].p, p[(i + reach).min(p.len() - 1)].p)
}

/// Pools the lines of a few scans in small steps, so a phone can spread
/// one fit over several frames. The outcome doesn't depend on the split.
pub struct Fitting {
    /// Newest first.
    sources: Vec<Source>,
    stage: Stage,
    pieces: Vec<Vec<Sample>>,
    curves: Vec<Curve>,
}

enum Stage {
    /// Collect the lines of source `0`, with the ground covered so far.
    Collect(usize, Box<Taken>),
    Pool(usize),
    Join,
    Finish(usize),
    Prune,
}

/// Samples handled per step.
const BATCH: usize = 150;

impl Fitting {
    #[cfg(test)]
    pub fn name(&self) -> &'static str {
        match self.stage {
            Stage::Collect(..) => "collect",
            Stage::Pool(_) => "pool",
            Stage::Join => "join",
            Stage::Finish(_) => "finish",
            Stage::Prune => "prune",
        }
    }

    pub fn new(sources: Vec<Source>) -> Fitting {
        Fitting { sources, stage: Stage::Collect(0, Box::default()), pieces: vec![], curves: vec![] }
    }

    /// Does one step. Returns its size in samples visited, about
    /// proportional to its time, and the curves once complete.
    pub fn step(&mut self) -> (usize, Option<Vec<Curve>>) {
        let samples = |p: &[Vec<Sample>]| p.iter().map(Vec::len).sum::<usize>();
        // The pieces from `from` that fill a batch.
        let batch = |p: &[Vec<Sample>], from: usize| {
            let mut n = 0;
            from + p[from..].iter().take_while(|p| (n < BATCH, n += p.len()).0).count()
        };
        let stage = std::mem::replace(&mut self.stage, Stage::Prune);
        let work;
        (work, self.stage) = match stage {
            Stage::Collect(age, mut taken) => match self.sources.get(age) {
                Some(source) => {
                    let n = collect(source, age, &mut taken, &mut self.pieces);
                    (n, Stage::Collect(age + 1, taken))
                }
                None => (0, Stage::Pool(0)),
            },
            Stage::Pool(from) if from < self.pieces.len() => {
                let to = batch(&self.pieces, from);
                for piece in &mut self.pieces[from..to] {
                    pool(piece, &self.sources);
                }
                (samples(&self.pieces[from..to]) * self.sources.len() / 2, Stage::Pool(to))
            }
            Stage::Pool(_) => (0, Stage::Join),
            Stage::Join => {
                self.pieces = join(std::mem::take(&mut self.pieces));
                (samples(&self.pieces) / 4, Stage::Finish(0))
            }
            Stage::Finish(from) if from < self.pieces.len() => {
                let to = batch(&self.pieces, from);
                self.curves.extend(self.pieces[from..to].iter().filter_map(|p| finish(p, self.sources.len())));
                (samples(&self.pieces[from..to]) * 2, Stage::Finish(to))
            }
            Stage::Finish(_) => (0, Stage::Prune),
            Stage::Prune => {
                let mut curves = std::mem::take(&mut self.curves);
                prune(&mut curves);
                weld(&mut curves);
                return (curves.iter().map(Vec::len).sum(), Some(curves));
            }
        };
        (work, None)
    }
}

#[cfg(test)]
fn fit(sources: Vec<Source>) -> Vec<Curve> {
    let mut job = Fitting::new(sources);
    loop {
        if let Some(curves) = job.step().1 {
            return curves;
        }
    }
}

/// Where the trail behind the car starts to use scans taken further back,
/// and where it ends.
const TRAIL: f64 = 8.0;
/// A scan of the trail adds lines this close to it. Further out it only
/// confirms those of others.
const CLEAR: f64 = 32.0;
pub const BEHIND: f64 = 52.0;

/// Adds the stretches of one scan's lines that no earlier line covers.
/// Returns the samples visited.
fn collect(source: &Source, age: usize, taken: &mut Taken, pieces: &mut Vec<Vec<Sample>>) -> usize {
    let scan = &source.scan;
    let mut chains: Vec<_> = scan
        .chains
        .iter()
        .map(|c| resample(&c.iter().map(|&i| (moved(&source.place, scan.points[i]), scan.looks[i])).collect::<Vec<_>>()))
        .filter(|c| c.len() > over(1.0))
        .collect();
    chains.sort_by_key(|c| std::cmp::Reverse(c.len()));
    let mut visited = 0;
    for chain in chains {
        let n = chain.len();
        visited += n;
        let dir = |i: usize| unit(chain[i.saturating_sub(1)].0, chain[(i + 1).min(n - 1)].0);
        let double = age == 0 && beside(taken, &chain);
        let mut free = vec![false; n];
        for i in 0..n {
            let p = chain[i].0;
            // The trail continues lines, however far off its scan was registered.
            let reach = if age == 0 { SAME } else if source.trail { 1.8 } else { matching(p, dir(i), 1.8) };
            free[i] = p[1] < BEHIND && (!source.trail || (p[1] > TRAIL && { let [x, z] = moved(&source.back, p); x.hypot(z) < CLEAR })) && (double || !taken.near(p, dir(i), reach));
        }
        let mut i = 0;
        while i < n {
            let end = i + free[i..].iter().take_while(|&&f| f).count();
            if end - i > over(1.0) {
                pieces.push(chain[i..end].iter().map(|&(p, look)| Sample { p, seen: 0.0, by: 0, look }).collect());
            }
            // Too short to keep: leave the spot to the next scan.
            if end - i <= over(1.0) {
                free[i..end].fill(false);
            }
            i = end + 1;
        }
        for (i, &(p, _)) in chain.iter().enumerate() {
            // Known stretches of older scans are covered already.
            if (age == 0 || free[i]) && p[1] < BEHIND {
                taken.add(p, dir(i));
            }
        }
    }
    visited
}

/// The second stripe of a double line: one scan shows both, evenly spaced
/// over at least 12 m.
fn beside(taken: &Taken, chain: &[([f64; 2], Look)]) -> bool {
    if chain.len() < over(12.0) {
        return false;
    }
    evenly_spaced(over(12.0), (0..chain.len()).filter_map(|i| {
        let dir = unit(chain[i.saturating_sub(1)].0, chain[(i + 1).min(chain.len() - 1)].0);
        taken.gap(chain[i].0, dir, SAME)
    }))
}

fn evenly_spaced(min_hits: usize, gaps: impl Iterator<Item = f64>) -> bool {
    let (mut lo, mut hi, mut hits) = (f64::INFINITY, f64::NEG_INFINITY, 0);
    for d in gaps {
        (lo, hi, hits) = (lo.min(d), hi.max(d), hits + 1);
    }
    hits >= min_hits && hi - lo < 0.12 && lo.abs().min(hi.abs()) > 0.18
}

/// Moves samples to the weighted mean of the scans that show the line,
/// counts them and lets them vote on the look.
fn pool(piece: &mut [Sample], sources: &[Source]) {
    let dirs: Vec<_> = (0..piece.len()).map(|i| tangent(piece, i, over(2.0))).collect();
    for (s, d) in piece.iter_mut().zip(dirs) {
        let (mut offset, mut hits, mut total) = (0.0, 0.0, 0.0);
        let mut votes: Vec<(Look, f64)> = Vec::with_capacity(4);
        let mut newest = None;
        for (age, source) in sources.iter().enumerate() {
            let weight = source.say(s.p);
            if weight <= 0.0 {
                continue;
            }
            total += weight;
            if let Some((o, k)) = source.scan.field.at(moved(&source.back, s.p), turned(&source.back, d), matching(s.p, d, 1.0)) {
                if age == 0 {
                    newest = Some(o);
                }
                offset += weight * o;
                hits += weight;
                s.by |= 1 << age;
                // Lines lose their dashes once the car has passed them.
                let weight = if moved(&source.back, s.p)[1] > PASSED { 0.05 * weight } else { weight };
                let look = source.scan.drawn[k];
                match votes.iter_mut().find(|v| v.0 == look) {
                    Some(v) => v.1 += weight,
                    None => votes.push((look, weight)),
                }
            }
        }
        if hits > 0.0 {
            let room = POOLED * tolerance(s.p[0].hypot(s.p[1]));
            let mean = offset / hits;
            let o = newest.map_or(mean, |n: f64| mean.clamp(n - room, n + room));
            s.p = [s.p[0] + d[1] * o, s.p[1] - d[0] * o];
            s.seen = hits / total;
            s.look = votes.iter().max_by(|a, b| a.1.total_cmp(&b.1)).map_or(s.look, |v| v.0);
        }
    }
}

/// Links ends that continue one another, best fit first.
fn join(mut pieces: Vec<Vec<Sample>>) -> Vec<Vec<Sample>> {
    pieces.sort_by_key(|p| std::cmp::Reverse(p.len()));
    pieces.truncate(160);
    // Per piece its head and tail: the point and the outward direction.
    let ends: Vec<[([f64; 2], [f64; 2]); 2]> = pieces.iter().map(|p| {
        let (n, k) = (p.len() - 1, over(3.0).min(p.len() - 1));
        [(p[0].p, unit(p[k].p, p[0].p)), (p[n].p, unit(p[n - k].p, p[n].p))]
    }).collect();
    let mut pairs = vec![];
    for i in 0..2 * pieces.len() {
        for j in 2 * (i / 2 + 1)..2 * pieces.len() {
            let ((p, u), (q, v)) = (ends[i / 2][i % 2], ends[j / 2][j % 2]);
            let d = [q[0] - p[0], q[1] - p[1]];
            // Most pairs are far apart.
            if d[1].abs() > BRIDGE || d[0].abs() > BRIDGE {
                continue;
            }
            let gap = d[0].hypot(d[1]);
            if gap > BRIDGE || dot(d, u) < -0.6 || dot(u, v) > -0.96 {
                continue;
            }
            let miss = (d[0] * u[1] - d[1] * u[0]).abs().max((d[0] * v[1] - d[1] * v[0]).abs());
            if miss < 0.22 + 0.10 * gap + slack(p) {
                pairs.push((gap + 4.0 * miss, i, j));
            }
        }
    }
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut links = vec![None; ends.len() * 2];
    // The other end of the line that finishes at each free end.
    let mut far: Vec<usize> = (0..links.len()).map(|e| e ^ 1).collect();
    for (_, i, j) in pairs {
        // Never close a line onto itself.
        if links[i].is_none() && links[j].is_none() && far[i] != j {
            (links[i], links[j]) = (Some(j), Some(i));
            let (a, b) = (far[i], far[j]);
            (far[a], far[b]) = (b, a);
        }
    }
    let mut out = vec![];
    for start in 0..links.len() {
        if links[start].is_some() || pieces[start / 2].is_empty() {
            continue;
        }
        let (mut line, mut enter) = (vec![], start);
        loop {
            let mut piece = std::mem::take(&mut pieces[enter / 2]);
            if enter % 2 == 1 {
                piece.reverse();
            }
            meet(&mut line, &mut piece);
            bridge(&mut line, &piece[0]);
            line.append(&mut piece);
            let Some(next) = links[enter ^ 1] else { break };
            enter = next;
        }
        out.push(line);
    }
    out
}

/// Extra sideways miss allowed where two parts of a line meet `p`: away
/// from the car they come from scans that disagree on its place.
fn slack(p: [f64; 2]) -> f64 {
    (0.25 * (p[0].hypot(p[1]) - 14.0)).clamp(0.0, 1.5)
}

/// Takes the step out of a joint beyond what noise explains: the part that
/// reaches further from the car leans over gradually, about 1 in 12.
fn meet(line: &mut [Sample], next: &mut [Sample]) {
    let n = line.len();
    if n < 2 || next.len() < 2 {
        return;
    }
    let (p, q) = (line[n - 1].p, next[0].p);
    let u = unit(line[n - 1 - over(3.0).min(n - 1)].p, p);
    let side = [u[1], -u[0]];
    let miss = dot([q[0] - p[0], q[1] - p[1]], side);
    let step = miss.signum() * (miss.abs() - 0.15).max(0.0).min(slack(p));
    if step == 0.0 {
        return;
    }
    let far = |s: &Sample| s.p[0].hypot(s.p[1]);
    let outward = far(&next[next.len() - 1]) >= far(&line[0]);
    let reach = (12.0 * step.abs()).max(6.0);
    let lean = |s: &mut Sample, i: usize, by: f64| {
        let k = by * (1.0 - super::terrain::smoothstep(i as f64 * STEP, 0.0, reach));
        s.p = [s.p[0] + side[0] * k, s.p[1] + side[1] * k];
    };
    if outward {
        next.iter_mut().enumerate().for_each(|(i, s)| lean(s, i, -step));
    } else {
        line.iter_mut().rev().enumerate().for_each(|(i, s)| lean(s, i, step));
    }
}

/// Unseen samples across the hole before `to`.
fn bridge(line: &mut Vec<Sample>, to: &Sample) {
    let Some(&from) = line.last() else { return };
    let n = (dist(from.p, to.p) / STEP).round() as usize;
    for k in 1..n {
        let t = k as f64 / n as f64;
        let look = if 2 * k < n { from.look } else { to.look };
        line.push(Sample { p: [0, 1].map(|i| from.p[i] + (to.p[i] - from.p[i]) * t), seen: 0.0, by: 0, look });
    }
}

/// Smooths a line, settles its style and fades its ends.
fn finish(line: &[Sample], sources: usize) -> Option<Curve> {
    let n = line.len();
    let length = (n - 1) as f64 * STEP;
    let seen: f64 = line.iter().map(|s| s.seen).sum::<f64>() / n as f64;
    // Each scan may trace only a part of a stop line: three that saw any of
    // it settle the matter. What only one of several saw isn't there.
    let scans = line.iter().fold(0, |by, s| by | s.by).count_ones();
    if length < 2.0 || (scans < 2 && sources > 2) || (scans < 3 && seen < 0.55 - 0.04 * length.min(10.0)) {
        return None;
    }
    let raw: Vec<[f64; 2]> = line.iter().map(|s| s.p).collect();
    let weights: Vec<f64> = line.iter().map(|s| if s.seen == 0.0 { 1e-4 } else { s.seen.max(0.2) / (1.0 + (s.p[0].hypot(s.p[1]) / 45.0).powi(2)) }).collect();
    let limits: Vec<f64> = line.iter().map(|s| if s.seen == 0.0 { f64::INFINITY } else { (1.0 - POOLED) * tolerance(s.p[0].hypot(s.p[1])) }).collect();
    let points = smooth(&raw, &weights, &limits, STEP);
    let looks = settle(line);
    // Evidence averaged over ±4 m, so a line doesn't blink node by node.
    let near = |i: usize| {
        let w = &line[i.saturating_sub(over(4.0))..(i + over(4.0) + 1).min(n)];
        w.iter().map(|s| s.seen).sum::<f64>() / w.len() as f64
    };
    let taper = |p: [f64; 2]| (length * 0.25).min(if p[0].hypot(p[1]) > 25.0 { 7.0 } else { 1.5 });
    let (head, tail) = (taper(points[0]), taper(points[n - 1]));
    Some((0..n).map(|i| {
        let ease = |m: f64, over: f64| super::terrain::smoothstep(m, -0.25, over);
        let ends = ease(i as f64 * STEP, head) * ease((n - 1 - i) as f64 * STEP, tail);
        let dir = unit(points[i.saturating_sub(1)], points[(i + 1).min(n - 1)]);
        Node { p: points[i], dir, alpha: ends * super::terrain::smoothstep(near(i), 0.04, 0.3), look: looks[i] }
    }).collect())
}

/// The prevailing look over ±8 m: APE flips classes along one line.
fn settle(line: &[Sample]) -> Vec<Look> {
    let mut kinds: Vec<Look> = vec![];
    let codes: Vec<usize> = line.iter().map(|s| kinds.iter().position(|k| *k == s.look).unwrap_or_else(|| {
        kinds.push(s.look);
        kinds.len() - 1
    })).collect();
    if kinds.len() == 1 {
        return line.iter().map(|s| s.look).collect();
    }
    let mut counts = vec![0i32; kinds.len()];
    let r = over(8.0);
    for &c in codes.iter().take(r) {
        counts[c] += 1;
    }
    // The class of the first stretch, not of its first sample.
    let mut last = (0..counts.len()).max_by_key(|&k| counts[k]).unwrap_or(codes[0]);
    (0..line.len()).map(|i| {
        if i + r < line.len() { counts[codes[i + r]] += 1; }
        if i > r { counts[codes[i - r - 1]] -= 1; }
        let best = (0..counts.len()).max_by_key(|&k| counts[k]).unwrap_or(last);
        // Hold the current look until another clearly prevails.
        if counts[best] > counts[last] + over(3.0) as i32 { last = best; }
        kinds[last]
    }).collect()
}

/// Drops ghosts beside a longer line and lone fragments.
fn prune(curves: &mut Vec<Curve>) {
    curves.sort_by_key(|c| std::cmp::Reverse(c.len()));
    let mut kept = Taken::default();
    curves.retain(|c| {
        let beside = c.iter().filter(|n| kept.near(n.p, n.dir, widened(GHOST, n.p, 1.9))).count();
        // Joining fragments from different scans can create a second
        // curve that wanders across the first. Apply the same spacing
        // check as for a double line in one scan.
        if beside * 2 > c.len() && !evenly_spaced(over(12.0).max(c.len() * 9 / 10 + 1), c.iter().filter_map(|n| kept.gap(n.p, n.dir, SAME))) {
            return false;
        }
        for n in c {
            kept.add(n.p, n.dir);
        }
        true
    });
}

/// Another line this close to an end can be the one it parts from.
const PARTING: f64 = 1.6;
/// Longest stretch added until the two meet.
const WELD: f64 = 14.0;

/// Leads a line that parts from another back onto it. Traces keep the two
/// apart only from about half a metre on, so the branch would start with a
/// blunt end beside a line it touches in reality.
fn weld(curves: &mut [Curve]) {
    for i in 0..curves.len() {
        for head in [true, false] {
            let Some(added) = parting(curves, i, head) else { continue };
            let curve = &mut curves[i];
            // The end no longer fades.
            let n = curve.len();
            let at = |k: usize| if head { k } else { n - 1 - k };
            for k in (0..(n / 3).min(over(7.0))).rev() {
                curve[at(k)].alpha = curve[at(k)].alpha.max(curve[at(k + 1)].alpha);
            }
            let alpha = curve[at(0)].alpha;
            let led = added.len();
            let added = added.into_iter().map(|n| Node { alpha, ..n });
            if head { curve.splice(0..0, added.rev()); } else { curve.extend(added); }
            let n = curve.len();
            // Traces waver where they part. Lay the joint in one sweep.
            let limits: Vec<f64> = (0..n).map(|k| {
                let from = if head { k } else { n - 1 - k };
                if from == 0 { 0.02 } else if from < led + over(5.0) { 0.35 } else { 0.03 }
            }).collect();
            let swept = smooth(&curve.iter().map(|n| n.p).collect::<Vec<_>>(), &vec![1.0; n], &limits, STEP);
            for (node, p) in curve.iter_mut().zip(swept) { node.p = p; }
            for k in 0..n {
                curve[k].dir = unit(curve[k.saturating_sub(1)].p, curve[(k + 1).min(n - 1)].p);
            }
        }
    }
}

/// What leads one end of a curve onto the line it parts from, outwards.
fn parting(curves: &[Curve], i: usize, head: bool) -> Option<Vec<Node>> {
    let curve = &curves[i];
    let n = curve.len();
    let inner = over(6.0);
    if n < inner + 3 { return None; }
    let at = |k: usize| if head { &curve[k] } else { &curve[n - 1 - k] };
    let out = at(0).dir.map(|v| if head { -v } else { v });
    let from = at(0).p;
    // Signed distance to the side of `line`, and its node there.
    let beside = |line: &Curve, p: [f64; 2]| {
        let k = (0..line.len()).min_by(|&a, &b| dist(line[a].p, p).total_cmp(&dist(line[b].p, p)))?;
        let (q, d) = (line[k].p, line[k].dir);
        let r = [p[0] - q[0], p[1] - q[1]];
        (dot(r, d).abs() < 0.8 * STEP).then_some((r[0] * d[1] - r[1] * d[0], k))
    };
    let (gap, k, main) = curves.iter().enumerate().filter(|&(j, _)| j != i).filter_map(|(_, line)| {
        let (gap, k) = beside(line, from)?;
        (gap.abs() < PARTING && dot(line[k].dir, out).abs() > 0.94).then_some((gap, k, line))
    }).min_by(|a, b| a.0.abs().total_cmp(&b.0.abs()))?;
    // It has to come closer all the way, or it is a double line.
    let [middle, far] = [inner / 2, inner].map(|k| beside(main, at(k).p).map(|b| b.0 * gap.signum()));
    let (middle, far) = (middle?, far?);
    let slope = (far - gap.abs()) / (inner as f64 * STEP);
    if slope < 0.04 || middle < gap.abs() || far < middle { return None; }
    let on = dot(main[k].dir, out) > 0.0;
    let rest = if on { main.len() - 1 - k } else { k };
    // Starts out with the slope it has and ends along the other line.
    let steps = over((2.0 * gap.abs() / slope).clamp(3.0, WELD)).min(rest);
    if steps < over(3.0) { return None; }
    Some((1..=steps).map(|s| {
        let q = &main[if on { k + s } else { k - s }];
        let left = gap * (1.0 - s as f64 / steps as f64).powi(2);
        Node { p: [q.p[0] + q.dir[1] * left, q.p[1] - q.dir[0] * left], ..*at(0) }
    }).collect())
}

/// A curve through points already known to form one line, each with the
/// opacity there.
pub fn follow(points: &[([f64; 2], Look, f64)]) -> Option<Curve> {
    let (mut raw, mut from, mut length) = (vec![], vec![], 0.0);
    // Even steps, each remembering its place between two points.
    let total: f64 = points.windows(2).map(|w| dist(w[0].0, w[1].0)).sum();
    let n = (total / STEP).round() as usize;
    if n < 2 {
        return None;
    }
    let mut k = 0;
    for i in 0..=n {
        let at = total * i as f64 / n as f64;
        while k + 2 < points.len() && at > length + dist(points[k].0, points[k + 1].0) {
            length += dist(points[k].0, points[k + 1].0);
            k += 1;
        }
        let (a, b) = (points[k], points[k + 1]);
        let t = ((at - length) / dist(a.0, b.0).max(1e-9)).clamp(0.0, 1.0);
        raw.push([0, 1].map(|j| a.0[j] + (b.0[j] - a.0[j]) * t));
        from.push((if t < 0.5 { a.1 } else { b.1 }, a.2 + (b.2 - a.2) * t));
    }
    let line = smooth(&raw, &vec![1.0; n + 1], &vec![0.2; n + 1], STEP);
    Some((0..=n).map(|i| {
        let ends = super::terrain::smoothstep(i.min(n - i) as f64 * STEP, -0.25, 1.5);
        Node { p: line[i], dir: unit(line[i.saturating_sub(1)], line[(i + 1).min(n)]), alpha: from[i].1 * ends, look: from[i].0 }
    }).collect())
}

/// The curve as line segments, for inference on the drawn geometry.
pub fn lines(curve: &Curve) -> impl Iterator<Item = Line> + '_ {
    curve.windows(2).map(|w| {
        let [dx, dz] = unit(w[0].p, w[1].p);
        let Look { style, yellow } = w[0].look;
        Line { x: w[0].p[0], z: w[0].p[1], dx, dz, length: dist(w[0].p, w[1].p), width: style.width, dash: style.dash, gap: style.gap, yellow }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const SOLID: Style = Style { dash: 0.0, gap: 0.0, width: 0.13 };

    fn polyline(points: &[[f64; 2]], style: Style) -> Vec<Line> {
        points.windows(2).map(|w| {
            let [dx, dz] = unit(w[0], w[1]);
            Line { x: w[0][0], z: w[0][1], dx, dz, length: dist(w[0], w[1]), width: style.width, dash: style.dash, gap: style.gap, yellow: false }
        }).collect()
    }

    fn sources(scans: Vec<Vec<Line>>) -> Vec<Source> {
        scans.iter().enumerate().map(|(i, l)| Source {
            scan: Rc::new(Traced::new(l)),
            place: Relative::default(),
            back: Relative::default(),
            weight: 0.9f64.powi(i as i32),
            trail: false,
        }).collect()
    }

    /// Repeatable noise in ±1.
    fn noise(i: usize) -> f64 {
        ((i as f64 * 12.9898).sin() * 43758.5453).fract()
    }

    fn turn(c: &Curve) -> f64 {
        c.windows(2).map(|w| (w[0].dir[0] * w[1].dir[1] - w[0].dir[1] * w[1].dir[0]).abs()).fold(0.0, f64::max)
    }

    #[test]
    fn a_noisy_line_becomes_smooth_and_stays_on_the_observations() {
        for radius in [12.0, 40.0, 1e6] {
            let at = |s: f64, off: f64| {
                let a = s / radius;
                [2.0 + radius * (1.0 - a.cos()) + off * a.cos(), -radius * a.sin() + off * a.sin()]
            };
            let n = if radius < 20.0 { 50 } else { 160 };
            let scans: Vec<_> = (0..5).map(|k| polyline(&(0..n).map(|i| at(i as f64 * 0.33, 0.06 * noise(i + 1000 * k))).collect::<Vec<_>>(), SOLID)).collect();
            let curves = fit(sources(scans.clone()));
            assert_eq!(curves.len(), 1, "{radius}");
            let c = &curves[0];
            // A tangent turns by STEP / radius per node.
            assert!(turn(c) < STEP / radius * 1.5 + 0.012, "{radius} {}", turn(c));
            let field = Field::new(scans[0].iter().map(|l| Seg { a: [l.x, l.z], dir: [l.dx, l.dz], length: l.length }).collect());
            for q in &c[1..c.len() - 1] {
                let near = q.p[0].hypot(q.p[1]) < 20.0;
                let (d, _) = field.at(q.p, q.dir, 1.0).expect("on the line");
                assert!(!near || d.abs() <= 0.12, "{radius} {d}");
            }
        }
    }

    #[test]
    fn only_evenly_spaced_double_lines_survive_pooling() {
        let line = |slope: f64| (0..24).map(|i| Node {
            p: [0.32 - slope * f64::from(i), -f64::from(i)], dir: [0., -1.], alpha: 1.,
            look: Look { style: SOLID, yellow: false },
        }).collect::<Curve>();
        let mut main = line(0.);
        for n in &mut main { n.p[0] = 0.; }
        for (slope, count) in [(0., 2), (0.006, 1), (0.02, 1)] {
            let mut curves = vec![main.clone(), line(slope)];
            prune(&mut curves);
            assert_eq!(curves.len(), count);
        }
    }

    #[test]
    fn a_line_keeps_the_dashes_it_had_ahead() {
        let dashed = Style { dash: 3.0, gap: 6.0, width: 0.13 };
        let part = |from: i32, to: i32, style| polyline(&(from..=to).map(|i| [1.8, -f64::from(i) * 0.5]).collect::<Vec<_>>(), style);
        // The newest scan reads what it has passed as solid. The one from
        // further back still had it ahead.
        let newest = [part(-32, 0, SOLID), part(0, 12, dashed)].concat();
        let mut all = sources(vec![newest, part(-4, 40, dashed)]);
        (all[1].place.dz, all[1].back.dz) = (14.0, -14.0);
        let curves = fit(all);
        assert!(curves[0].len() > 18 && curves[0].iter().all(|n| n.look.style == dashed));
    }

    #[test]
    fn a_branch_starts_on_the_line_it_parts_from() {
        let line = |x: &dyn Fn(f64) -> f64, from: i32, to: i32| {
            let p = |i: i32| [x(f64::from(i)), -f64::from(i)];
            (from..=to).map(|i| Node { p: p(i), dir: unit(p(i - 1), p(i + 1)), alpha: 1., look: Look { style: SOLID, yellow: false } }).collect::<Curve>()
        };
        let main = line(&|_| 1.8, 0, 60);
        // Seen apart from half a metre on, driving towards or away from it.
        let branch = line(&|m| 1.8 - 0.008 * (m - 12.).powi(2), 20, 45);
        let back: Curve = branch.iter().rev().map(|n| Node { dir: n.dir.map(|v| -v), ..*n }).collect();
        for branch in [branch, back] {
            let mut curves = vec![main.clone(), branch.clone()];
            weld(&mut curves);
            assert!(curves[0] == main);
            let nearest = curves[1].iter().map(|n| (n.p[0] - 1.8).abs()).fold(f64::INFINITY, f64::min);
            assert!(nearest < 0.02 && curves[1].len() > branch.len() + 4, "{nearest}");
            assert!(turn(&curves[1]) < 0.05, "{}", turn(&curves[1]));
        }
        // A double line and one that crosses stay as they are.
        for other in [line(&|_| 1.2, 20, 45), line(&|m| 1.8 - 0.4 * (m - 20.), 20, 45)] {
            let mut curves = vec![main.clone(), other.clone()];
            weld(&mut curves);
            assert!(curves[1] == other);
        }
    }

    #[test]
    fn duplicates_and_lone_fragments_disappear() {
        let main = |x: f64| polyline(&(0..60).map(|i| [x, -(i as f64) * 0.5]).collect::<Vec<_>>(), SOLID);
        let mut newest = main(1.8);
        // A ghost 0.6 m beside the line and a stray 3 m fragment, seen once.
        newest.extend(polyline(&(0..12).map(|i| [2.4, -5.0 - i as f64 * 0.5]).collect::<Vec<_>>(), SOLID));
        newest.extend(polyline(&(0..7).map(|i| [7.0 + i as f64 * 0.5, -9.0]).collect::<Vec<_>>(), SOLID));
        let curves = fit(sources(vec![newest.clone(), main(1.85), main(1.75), main(1.8)]));
        assert_eq!(curves.len(), 1);
        assert!(curves[0].iter().all(|n| (n.p[0] - 1.8).abs() < 0.06));
        // However long, one scan of several is not enough.
        let far = polyline(&(0..40).map(|i| [-6.0, -20.0 - i as f64 * 0.5]).collect::<Vec<_>>(), SOLID);
        let curves = fit(sources(vec![[main(1.8), far].concat(), main(1.85), main(1.75), main(1.8)]));
        assert_eq!(curves.len(), 1);
        // A second observation keeps a short line, such as a stop line.
        let curves = fit(sources(vec![newest.clone(), newest, main(1.85), main(1.75)]));
        assert!(curves.iter().any(|c| c.iter().all(|n| (n.p[1] + 9.0).abs() < 0.01)));
    }

    #[test]
    fn the_trail_behind_continues_without_a_step() {
        // On a bend, scans taken 15 and 30 m back are registered 0.5 m and
        // a degree off. The recent ones end 17 m behind the car.
        let radius = 25.0;
        let at = |s: f64| [radius - (radius + 1.8) * (s / radius).cos(), (radius + 1.8) * (s / radius).sin()];
        let arc = |from: f64, to: f64, off: f64, turn: f64| {
            let n = ((to - from) / 0.34) as usize;
            polyline(&(0..=n).map(|i| {
                let p = at(from + (to - from) * i as f64 / n as f64);
                [p[0] + off + turn * p[1], p[1] - turn * p[0]]
            }).collect::<Vec<_>>(), SOLID)
        };
        let recent = |i: i32| Source { scan: Rc::new(Traced::new(&arc(-30.0, 20.0, 0.0, 0.0))), place: Relative::default(), back: Relative::default(), weight: 0.88f64.powi(i), trail: false };
        // Its own frame lies `back` metres behind, so it sees further back.
        let older = |back: f64, off: f64, turn: f64| {
            let local: Vec<_> = arc(-30.0, 34.0, off, turn).into_iter().map(|l| Line { z: l.z - back, ..l }).collect();
            Source {
                scan: Rc::new(Traced::new(&local)),
                place: Relative { dz: back, ..Relative::default() },
                back: Relative { dz: -back, ..Relative::default() },
                weight: 0.5,
                trail: true,
            }
        };
        let mut all: Vec<_> = (0..5).map(recent).collect();
        all.extend([older(15.0, 0.5, 0.017), older(30.0, -0.3, -0.01)]);
        let curves = fit(all);
        let line = curves.iter().max_by_key(|c| c.len()).unwrap();
        let far = line.iter().map(|n| n.p[1]).fold(f64::MIN, f64::max);
        assert!(far > 22.0, "{far}");
        // One line past the handover.
        let spans: Vec<_> = curves.iter().map(|c| (c[0].p, c[c.len() - 1].p)).collect();
        assert_eq!(curves.len(), 1, "{spans:.1?}");
        // Half a metre and a degree ease in over a few metres, without a kink.
        assert!(turn(line) < STEP / radius * 2.2, "{}", turn(line));
        // The evidence beside the car hasn't moved.
        for n in line.iter().filter(|n| n.p[1].abs() < 8.0) {
            assert!(((n.p[0] - radius).hypot(n.p[1]) - radius - 1.8).abs() < 0.05);
        }
    }

    #[test]
    fn a_patchy_stop_line_seen_by_three_scans_stays() {
        let bar = |a: usize, b: usize| polyline(&(a..=b).map(|i| [-1.5 + i as f64 * 0.34, -15.0]).collect::<Vec<_>>(), SOLID);
        // As recorded: one scan traces it whole, the others a metre each.
        let patchy = |parts: [Vec<Line>; 3]| {
            let [a, b, c] = parts;
            fit(sources(vec![a, vec![], b, c, vec![]]))
        };
        assert_eq!(patchy([bar(0, 3), bar(0, 9), bar(5, 8)]).len(), 1);
        assert!(patchy([vec![], bar(0, 9), vec![]]).is_empty());
    }

    #[test]
    fn a_missing_scan_or_row_leaves_no_hole() {
        let part = |a: usize, b: usize| polyline(&(a..b).map(|i| [-1.7, -(i as f64) * 0.5]).collect::<Vec<_>>(), SOLID);
        // Every scan misses 3 m; the newest also misses the last stretch.
        let holed = || [part(0, 30), part(36, 80)].concat();
        let curves = fit(sources(vec![[part(0, 30), part(36, 50)].concat(), holed(), holed()]));
        assert_eq!(curves.len(), 1);
        let ends = [curves[0][0].p[1], curves[0][curves[0].len() - 1].p[1]];
        assert!(ends[0].min(ends[1]) < -38.0 && ends[0].max(ends[1]) > -0.5);
        // Both ends ease out.
        assert!(curves[0][0].alpha < 0.3 && curves[0][curves[0].len() / 4].alpha > 0.9);
    }
}

#[cfg(test)]
mod recording {
    use super::*;
    use crate::analysis::lane_history::LaneHistory;
    use crate::analysis::markings::trace_packet;
    use crate::analysis::pose::relative;
    use crate::analysis::terrain::Timeline;

    fn recording() -> crate::log::Log {
        use std::io::Read;
        let mut file = std::fs::File::open(std::env::var("FSDVIZ_FSDLOG").unwrap()).unwrap();
        let mut builder = crate::log::LogBuilder::new();
        let mut buf = vec![0; 1 << 20];
        loop {
            let n = file.read(&mut buf).unwrap();
            if n == 0 { break; }
            builder.push(&buf[..n]);
        }
        builder.finish().unwrap()
    }

    /// Over a whole clip: how far fits lie from their own scan's trace
    /// within 20 m, and how far lines move sideways from scan to scan.
    #[test]
    #[ignore = "needs FSDVIZ_FSDLOG recording"]
    fn lane_fit_stability() {
        let log = recording();
        let tl = Timeline::new(&log);
        let mut history = LaneHistory::default();
        let (mut off, mut fitted, mut traced) = (vec![], vec![], vec![]);
        let mut spent = std::time::Duration::ZERO;
        for w in tl.keys.windows(2) {
            let (a, b) = (tl.scan(&w[0]), tl.scan(&w[1]));
            let (Some(p), Some(q), false) = (a.points, b.points, b.gap) else { continue };
            let old = history.fit(&log, &tl, &w[0]);
            let started = std::time::Instant::now();
            let new = history.fit(&log, &tl, &w[1]);
            spent += started.elapsed();
            let raw = [p, q].map(|p| Traced::new(&trace_packet(&log.points, p as usize)));
            let back = relative(b.pose.as_ref(), a.pose.as_ref());
            for n in new.curves.iter().flatten().filter(|n| n.p[0].hypot(n.p[1]) < 20.0 && n.alpha > 0.5) {
                let (there, dir) = (moved(&back, n.p), turned(&back, n.dir));
                off.extend(raw[1].field.at(n.p, n.dir, SAME).map(|v| v.0.abs()));
                fitted.extend(old.at(there, dir, SAME).map(|v| v.0.abs()));
                if let Some((d, _)) = raw[1].field.at(n.p, n.dir, SAME) {
                    traced.extend(raw[0].field.at(there, dir, SAME).map(|v| (v.0 - d).abs()));
                }
            }
        }
        println!("{} scans, {:?} each", tl.keys.len(), spent / tl.keys.len() as u32);
        for (name, v) in [("off trace", &mut off), ("fit moves", &mut fitted), ("trace moves", &mut traced)] {
            v.sort_by(f64::total_cmp);
            let at = |q: f64| v[(q * (v.len() - 1) as f64) as usize];
            println!("{name}: n {} median {:.3} p95 {:.3} p99 {:.3} m", v.len(), at(0.5), at(0.95), at(0.99));
        }
    }

    fn spread(name: &str, mut v: Vec<f64>) {
        if v.is_empty() { return; }
        v.sort_by(f64::total_cmp);
        let at = |q: f64| v[(q * (v.len() - 1) as f64) as usize];
        println!("{name}: n {} median {:.3} p95 {:.3} worst {:.3} ms", v.len(), at(0.5), at(0.95), at(1.0));
    }

    /// Run in release: milliseconds per scan and per step.
    #[test]
    #[ignore = "needs FSDVIZ_FSDLOG recording"]
    fn lane_fit_cost() {
        let log = recording();
        let tl = Timeline::new(&log);
        let time = |f: &mut dyn FnMut()| {
            let started = std::time::Instant::now();
            f();
            started.elapsed().as_secs_f64() * 1e3
        };
        let (mut trace, mut index, mut whole) = (vec![], vec![], vec![]);
        let mut history = LaneHistory::default();
        for k in &tl.keys {
            let Some(p) = tl.scan(k).points else { continue };
            let mut lines = vec![];
            trace.push(time(&mut || lines = trace_packet(&log.points, p as usize)));
            index.push(time(&mut || { std::hint::black_box(Traced::new(&lines)); }));
            whole.push(time(&mut || { history.fit(&log, &tl, k); }));
        }
        let mut stages = std::collections::BTreeMap::<&str, Vec<f64>>::new();
        for w in tl.keys.windows(1).skip(10) {
            history.steps(&log, &tl, &w[0], |name, units, ms| {
                stages.entry(name).or_default().push(ms);
                stages.entry("us per unit").or_default().push(if units > 50 { ms * 1e3 / units as f64 } else { 0.0 });
            });
        }
        for (name, v) in stages {
            println!("{name}: {:.3} ms per scan", v.iter().sum::<f64>() / tl.keys.len() as f64);
            spread(name, v);
        }
        println!("{:.1} scans/s", tl.keys.len() as f64 / log.duration);
        spread("trace", trace);
        spread("index", index);
        spread("scan, trace included", whole);
    }

    /// `FSDVIZ_FSDLOG=clip FSDVIZ_AT=14,24 FSDVIZ_OUT=/tmp/x`: traces of the last scans
    /// (`x-14.txt`: scan, x, z, x2, z2, dash, yellow) and the fitted curves
    /// (`x-14-fit.txt`, alpha for the scan), to plot side by side.
    #[test]
    #[ignore = "needs FSDVIZ_FSDLOG recording"]
    fn lane_fit_dump() {
        use std::io::Write;
        let log = recording();
        let out = std::env::var("FSDVIZ_OUT").unwrap();
        for t in std::env::var("FSDVIZ_AT").unwrap().split(',') {
            let time: f64 = t.parse().unwrap();
            let mut tl = Timeline::default();
            tl.update_at(&log, time);
            let Some(last) = tl.keys.last() else { println!("{t}: no scans"); continue };
            let mut file = std::fs::File::create(format!("{out}-{t}.txt")).unwrap();
            for (age, (packet, r)) in LaneHistory::pooled(&tl, last).into_iter().enumerate() {
                println!("{t} scan {age} from ({:.1}, {:.1})", r.dx, r.dz);
                for l in trace_packet(&log.points, packet as usize) {
                    let (a, b) = (moved(&r, [l.x, l.z]), moved(&r, [l.x + l.dx * l.length, l.z + l.dz * l.length]));
                    writeln!(file, "{age} {:.3} {:.3} {:.3} {:.3} {} {}", a[0], a[1], b[0], b[1], l.dash, l.yellow as u8).unwrap();
                }
            }
            let started = std::time::Instant::now();
            let fitted = LaneHistory::default().fit(&log, &tl, last);
            println!("{t} fit in {:?}", started.elapsed());
            let mut file = std::fs::File::create(format!("{out}-{t}-fit.txt")).unwrap();
            for c in &fitted.curves {
                println!("  {:.1} m from {:.1?} to {:.1?} dash {}", (c.len() - 1) as f64 * STEP, c[0].p, c[c.len() - 1].p, c[0].look.style.dash);
                for w in c.windows(2) {
                    writeln!(file, "{} {:.3} {:.3} {:.3} {:.3} {} 0", w[0].alpha, w[0].p[0], w[0].p[1], w[1].p[0], w[1].p[1], w[0].look.style.dash).unwrap();
                }
            }
        }
    }
}
