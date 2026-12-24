//! Painted lines as smooth centrelines: thin the ink, join what continues
//! through junctions and gaps, then read where the line is really painted.
use super::memory::{Field, CELL};
use glam::Vec2;

/// Spacing of a centreline's points, metres.
pub const STEP: f32 = 0.1;
/// Points of a centreline that thinning bends next to a junction.
const BENT: usize = 5;
/// Ink that may belong to a line, before its own peak decides.
const FAINT: f32 = 0.35;
/// Lanes and dashes are thinner than this, however blurred.
pub const BAND: f32 = 0.36;

/// One marking along a centreline.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(any(test, target_arch = "wasm32"), derive(serde::Serialize, serde::Deserialize))]
pub struct Line {
    /// Points every `STEP` metres.
    pub path: Vec<Vec2>,
    /// Painted stretches in metres along `path`, in order.
    pub ink: Vec<[f32; 2]>,
    pub width: f32,
    /// Two lines side by side, `width` over both.
    pub double: bool,
    /// Where the line keeps most of its width. Far ends taper to a guess.
    pub full: [f32; 2],
    pub bounds: [Vec2; 2],
    /// Mean probability of the painted stretches.
    pub clear: f32,
}

impl Line {
    pub fn at(&self, s: f32) -> Vec2 {
        let u = (s / STEP).clamp(0., (self.path.len() - 1) as f32);
        let i = (u as usize).min(self.path.len() - 2);
        self.path[i].lerp(self.path[i + 1], u - i as f32)
    }

    /// Whether the ink thins out along the middle. The slit of a double line
    /// is narrower than the scans resolve, but over metres it shows. Stop
    /// lines are as wide and evenly filled.
    fn hollow(&self, field: &Field) -> bool {
        const LONG: f32 = 4.;
        const FINE: f32 = 0.05;
        if !(BAND..0.7).contains(&self.width) || self.ink.iter().all(|[a, b]| b - a < LONG) { return false; }
        let half = (self.width * 0.5 / FINE) as usize;
        let mut rows = vec![0.; 2 * half + 1];
        let mut count = 0.;
        for &[a, b] in self.ink.iter().filter(|[a, b]| b - a >= LONG) {
            for k in 1..((b - a) / 0.2) as usize {
                let s = a + k as f32 * 0.2;
                let (p, side) = (self.at(s), self.dir(s).perp());
                for (i, r) in rows.iter_mut().enumerate() { *r += field.sample(p + side * ((i as f32 - half as f32) * FINE)); }
                count += 1.;
            }
        }
        let peak = |rows: &[f32]| rows.iter().copied().fold(0., f32::max);
        let middle = rows[half - 1..=half + 1].iter().copied().fold(f32::MAX, f32::min);
        let shoulder = peak(&rows[..half]).min(peak(&rows[half + 1..]));
        shoulder > 0.65 * count && shoulder - middle > 0.045 * count
    }

    pub fn dir(&self, s: f32) -> Vec2 {
        (self.at(s + 0.15) - self.at(s - 0.15)).normalize_or(Vec2::X)
    }

    /// Flag the field's cells within `reach` of the painted centreline.
    pub fn cover(&self, field: &Field, reach: f32, on: &mut [bool]) {
        let r = (reach / CELL).ceil() as i32;
        for &[a, b] in &self.ink {
            let n = ((b - a) / CELL).ceil() as usize;
            for i in 0..=n {
                let Some(at) = field.index(self.at(a + (b - a) * i as f32 / n as f32)) else { continue };
                let (x, y) = ((at % field.w) as i32, (at / field.w) as i32);
                for v in (y - r).max(0)..=(y + r).min(field.h as i32 - 1) {
                    let half = ((r * r - (v - y) * (v - y)) as f32).sqrt() as i32;
                    let row = v as usize * field.w;
                    on[row + (x - half).max(0) as usize..=row + (x + half).min(field.w as i32 - 1) as usize].fill(true);
                }
            }
        }
    }

    pub fn painted(&self) -> f32 {
        self.ink.iter().map(|[a, b]| b - a).sum()
    }

    /// Distance from the painted centreline, or a large number when it is
    /// over a metre from the line's bounds.
    pub fn distance(&self, p: Vec2) -> f32 {
        self.nearest(p, &self.ink)
    }

    /// Whether a broken line runs through `p`, or would after a dash or two.
    pub fn leads_to(&self, p: Vec2, reach: f32) -> bool {
        let n = self.ink.len();
        if n < 3 { return false; }
        let (first, last) = (self.ink[0][0], self.ink[n - 1][1]);
        let on = (last - first) / n as f32 * 2.;
        self.off(p) < reach || [(first, first + on), (last, last - on)].iter().any(|&(end, inner)| {
            let (end, inner) = (self.at(end), self.at(inner));
            let (d, q) = ((end - inner).normalize_or_zero(), p - end);
            (0. ..on).contains(&q.dot(d)) && q.perp_dot(d).abs() < reach
        })
    }

    /// Distance from the whole line, gaps included.
    pub fn off(&self, p: Vec2) -> f32 {
        self.nearest(p, &[[self.ink[0][0], self.ink[self.ink.len() - 1][1]]])
    }

    fn nearest(&self, p: Vec2, spans: &[[f32; 2]]) -> f32 {
        let mut best = f32::MAX;
        if (self.bounds[0] - p).max(p - self.bounds[1]).max_element() > 1. { return best; }
        for &[a, b] in spans {
            let (i, j) = ((a / STEP) as usize, ((b / STEP).ceil() as usize).min(self.path.len() - 1));
            for q in self.path[i..=j].windows(2) {
                let d = q[1] - q[0];
                let t = ((p - q[0]).dot(d) / d.length_squared().max(1e-6)).clamp(0., 1.);
                best = best.min(p.distance_squared(q[0] + d * t));
            }
        }
        best.sqrt()
    }
}

/// Connected ink, each patch as a list of field cells.
pub fn patches(field: &Field) -> Vec<Vec<usize>> {
    let w = field.w;
    let mut open: Vec<bool> = field.ink.iter().map(|&p| p > FAINT).collect();
    let mut out = vec![];
    for start in 0..open.len() {
        if !std::mem::take(&mut open[start]) { continue; }
        let mut cells = vec![start];
        let mut k = 0;
        while k < cells.len() {
            // The field keeps a blank margin all round.
            let p = cells[k];
            for q in [p - w - 1, p - w, p - w + 1, p - 1, p + 1, p + w - 1, p + w, p + w + 1] {
                if std::mem::take(&mut open[q]) { cells.push(q); }
            }
            k += 1;
        }
        if cells.len() >= 14 { out.push(cells); }
    }
    out
}

/// A raw centreline. An end on a junction doesn't look for a continuation.
struct Path {
    points: Vec<Vec2>,
    node: [u32; 2],
    /// Junctions passed on the way.
    joints: Vec<Vec2>,
}

impl Path {
    fn length(&self) -> f32 {
        self.points.windows(2).map(|w| w[0].distance(w[1])).sum()
    }

    fn reversed(mut self) -> Self {
        self.points.reverse();
        self.node.reverse();
        self
    }

    /// Outward direction at an end, past the bend a junction causes.
    fn heading(&self, end: usize, skip: f32) -> Vec2 {
        let n = self.points.len();
        let at = |i: usize| self.points[if end == 0 { i } else { n - 1 - i }];
        let (mut from, mut s) = (None, 0.);
        for i in 1..n {
            s += at(i).distance(at(i - 1));
            if s >= skip && from.is_none() { from = Some(at(i)); }
            if s >= skip + 0.8 { return (from.unwrap_or(at(0)) - at(i)).normalize_or(Vec2::X); }
        }
        (at(0) - at(n - 1)).normalize_or(Vec2::X)
    }
}

/// Zhang and Suen's thinning on the cells of one patch.
fn thin(field: &Field, cells: &[usize], on: &mut [bool]) -> Vec<usize> {
    let w = field.w;
    for &i in cells { on[i] = true; }
    let mut left = cells.to_vec();
    loop {
        let before = left.len();
        for phase in 0..2 {
            let gone: Vec<usize> = left.iter().copied().filter(|&i| {
                let n = around(i, w).map(|q| on[q]);
                let count = n.iter().filter(|&&v| v).count();
                let (a, b) = if phase == 0 { ((0, 2, 4), (2, 4, 6)) } else { ((0, 2, 6), (0, 4, 6)) };
                (2..=6).contains(&count) && turns(&n) == 1
                    && !(n[a.0] && n[a.1] && n[a.2]) && !(n[b.0] && n[b.1] && n[b.2])
            }).collect();
            for i in gone { on[i] = false; }
            left.retain(|&i| on[i]);
        }
        if left.len() == before { break; }
    }
    for &i in &left { on[i] = false; }
    left
}

/// Neighbours clockwise from north.
fn around(i: usize, w: usize) -> [usize; 8] {
    [i - w, i - w + 1, i + 1, i + w + 1, i + w, i + w - 1, i - 1, i - w - 1]
}

fn turns(n: &[bool; 8]) -> usize {
    (0..8).filter(|&k| !n[k] && n[(k + 1) % 8]).count()
}

fn skeleton(field: &Field, cells: &[usize], on: &mut [bool], node: &mut [u32], nodes: &mut u32) -> Vec<Path> {
    let w = field.w;
    let line = thin(field, cells, on);
    for &i in &line { on[i] = true; }
    let mut forks: Vec<usize> = line.iter().copied().filter(|&i| turns(&around(i, w).map(|q| on[q])) >= 3).collect();
    let mut centres = std::collections::BTreeMap::new();
    while let Some(start) = forks.pop() {
        if node[start] != 0 { continue; }
        *nodes += 1;
        let mut group = vec![start];
        node[start] = *nodes;
        let mut k = 0;
        while k < group.len() {
            for q in around(group[k], w) {
                if node[q] == 0 && on[q] && forks.contains(&q) {
                    node[q] = *nodes;
                    group.push(q);
                }
            }
            k += 1;
        }
        centres.insert(*nodes, group.iter().map(|&i| field.point(i)).sum::<Vec2>() / group.len() as f32);
    }
    let mut out = vec![];
    let ends: Vec<usize> = line.iter().copied().filter(|&i| {
        node[i] == 0 && {
            let n = around(i, w);
            turns(&n.map(|q| on[q])) <= 1 || n.iter().any(|&q| node[q] != 0)
        }
    }).collect();
    let mut used = vec![];
    for start in ends {
        if !on[start] { continue; }
        let mut walk = vec![start];
        on[start] = false;
        used.push(start);
        let first = around(start, w).into_iter().map(|q| node[q]).max().unwrap_or(0);
        let last = loop {
            let here = walk[walk.len() - 1];
            let n = around(here, w);
            // Square steps before diagonal ones, so a staircase is one path.
            let next = [0, 2, 4, 6, 1, 3, 5, 7].into_iter().map(|k| n[k]).find(|&q| on[q] && node[q] == 0);
            match next {
                Some(q) => {
                    on[q] = false;
                    walk.push(q);
                }
                None => break if walk.len() > 1 { n.iter().map(|&q| node[q]).max().unwrap_or(0) } else { 0 },
            }
        };
        let mut points: Vec<_> = walk.iter().map(|&i| field.point(i)).collect();
        if let Some(&c) = centres.get(&first) { points.insert(0, c); }
        if let Some(&c) = centres.get(&last) { points.push(c); }
        if points.len() > 1 { out.push(Path { points, node: [first, last], joints: vec![] }); }
    }
    for &i in &line {
        on[i] = false;
        node[i] = 0;
    }
    out
}

/// Paint turns a corner only where two markings meet.
fn corners(path: Path, nodes: &mut u32) -> Vec<Path> {
    let line = resample(&path.points);
    const ARM: usize = 7;
    let n = line.len();
    let turn = |i: usize| {
        let (a, b) = (line[i.saturating_sub(ARM)], line[(i + ARM).min(n - 1)]);
        (line[i] - a).normalize_or(Vec2::X).dot((b - line[i]).normalize_or(Vec2::X))
    };
    let worst = (3..n.saturating_sub(3)).map(|i| (i, turn(i))).min_by(|a, b| a.1.total_cmp(&b.1));
    let Some((i, _)) = worst.filter(|w| w.1 < 0.75) else { return vec![path] };
    *nodes += 1;
    let node = *nodes;
    let mut out = corners(Path { points: line[..=i].to_vec(), node: [path.node[0], node], joints: vec![] }, nodes);
    out.extend(corners(Path { points: line[i..].to_vec(), node: [node, path.node[1]], joints: vec![] }, nodes));
    out
}

/// Drop the whiskers thinning leaves at corners, then carry each line
/// straight through its junctions.
fn untangle(paths: Vec<Path>, nodes: &mut u32) -> Vec<Path> {
    let mut paths: Vec<_> = paths.into_iter().flat_map(|p| corners(p, nodes)).collect();
    paths.retain(|p| {
        let free = p.node.iter().filter(|&&n| n == 0).count();
        free != 1 || p.length() >= 0.55
    });
    // Wide paint thins to several forks around a single junction.
    let end = |p: &Path, e: usize| if e == 0 { p.points[0] } else { p.points[p.points.len() - 1] };
    let ends: Vec<_> = (0..paths.len()).flat_map(|i| [(i, 0), (i, 1)]).filter(|&(i, e)| paths[i].node[e] != 0).collect();
    for (k, &(i, a)) in ends.iter().enumerate() {
        for &(j, b) in &ends[..k] {
            let (from, to) = (paths[i].node[a], paths[j].node[b]);
            if from == to || end(&paths[i], a).distance(end(&paths[j], b)) > 0.4 { continue; }
            for p in &mut paths { for n in &mut p.node { if *n == from { *n = to; } } }
        }
    }
    // Only a stub is left between the forks.
    paths.retain(|p| p.node[0] == 0 || p.node[0] != p.node[1] || p.length() > 1.);
    loop {
        let mut best: Option<(f32, usize, usize, usize, usize)> = None;
        for i in 0..paths.len() {
            for a in 0..2 {
                let node = paths[i].node[a];
                if node == 0 { continue; }
                for j in i + 1..paths.len() {
                    for b in 0..2 {
                        if paths[j].node[b] != node { continue; }
                        let straight = -paths[i].heading(a, 0.5).dot(paths[j].heading(b, 0.5));
                        if best.is_none_or(|x| straight > x.0) { best = Some((straight, i, a, j, b)); }
                    }
                }
            }
        }
        let Some((straight, i, a, j, b)) = best else { break };
        if straight < 0.85 { break; }
        let second = paths.swap_remove(j);
        let first = paths.swap_remove(i);
        let mut first = if a == 0 { first.reversed() } else { first };
        let second = if b == 1 { second.reversed() } else { second };
        first.joints.push(second.points[0]);
        first.joints.extend_from_slice(&second.joints);
        first.points.extend_from_slice(&second.points[1..]);
        first.node[1] = second.node[1];
        paths.push(first);
    }
    paths
}

/// Rows of alike small patches at an even spacing, as a direction for each
/// patch. A tooth or a block has none of its own.
fn rows(field: &Field, small: &[&Vec<usize>]) -> Vec<Option<Vec2>> {
    let dots: Vec<_> = small.iter().map(|c| (c.iter().map(|&i| field.point(i)).sum::<Vec2>() / c.len() as f32, c.len() as f32)).collect();
    let mut best = vec![(2, None); dots.len()];
    for (i, &(a, size)) in dots.iter().enumerate() {
        for &(b, _) in &dots {
            let step = b - a;
            if !(0.4..=1.5).contains(&step.length()) { continue; }
            let (mut row, mut at, mut last) = (vec![i], a, step);
            while let Some(j) = (0..dots.len()).find(|&j| {
                let off = dots[j].0 - at - last;
                off.length() < 0.2 * step.length() && (0.5..2.).contains(&(dots[j].1 / size)) && !row.contains(&j)
            }) {
                last = dots[j].0 - at;
                at = dots[j].0;
                row.push(j);
            }
            for &j in &row {
                if row.len() > best[j].0 { best[j] = (row.len(), Some((at - a).normalize_or(Vec2::X))); }
            }
        }
    }
    best.into_iter().map(|b| b.1).collect()
}

/// A dot or a short dash has no usable skeleton. Its moments do.
fn blob(field: &Field, cells: &[usize], row: Option<Vec2>) -> Path {
    let points: Vec<_> = cells.iter().map(|&i| field.point(i)).collect();
    let mean = points.iter().sum::<Vec2>() / points.len() as f32;
    let moment = || Vec2::from_angle(0.5 * points.iter().map(|&p| (p - mean).rotate(p - mean)).sum::<Vec2>().to_angle());
    let axis = row.unwrap_or_else(moment);
    let (lo, hi) = points.iter().map(|&p| (p - mean).dot(axis)).fold((0f32, 0f32), |(a, b), u| (a.min(u), b.max(u)));
    Path { points: vec![mean + axis * lo, mean + axis * hi], node: [0; 2], joints: vec![] }
}

fn resample(points: &[Vec2]) -> Vec<Vec2> {
    let total: f32 = points.windows(2).map(|w| w[0].distance(w[1])).sum();
    let n = ((total / STEP).round() as usize).max(1);
    let (mut out, mut i, mut s) = (vec![], 0, 0.);
    for k in 0..=n {
        let goal = total * k as f32 / n as f32;
        while i + 2 < points.len() && s + points[i].distance(points[i + 1]) < goal {
            s += points[i].distance(points[i + 1]);
            i += 1;
        }
        let d = points[i].distance(points[i + 1]).max(1e-6);
        out.push(points[i].lerp(points[i + 1], ((goal - s) / d).clamp(0., 1.)));
    }
    out
}

/// Peak, offset of the middle and width of the ink across a centreline.
fn section(field: &Field, p: Vec2, dir: Vec2) -> Option<(f32, f32, f32)> {
    const HALF: i32 = 32;
    const FINE: f32 = 0.025;
    let side = dir.perp();
    let ink = |i: i32| field.sample(p + side * (i as f32 * FINE));
    let (top, peak) = (-6..=6).map(|i| (i, ink(i))).fold((0, 0.), |a, b| if b.1 > a.1 { b } else { a });
    if peak < 0.2 { return None; }
    let edge = |sign: i32| {
        let mut last = peak;
        for k in 1..=HALF {
            let v = ink(top + sign * k);
            if v < peak * 0.5 {
                return Some((top + sign * (k - 1)) as f32 + sign as f32 * (last - peak * 0.5) / (last - v).max(1e-6));
            }
            last = v;
        }
        None
    };
    let (a, b) = (edge(-1)?, edge(1)?);
    Some((peak, (a + b) * 0.5 * FINE, (b - a) * FINE))
}

/// Smooth a curve by its second differences, trusting `weight` per point:
/// Gauss–Seidel would crawl through a long gap, so solve the bands directly.
fn smooth(points: &[Vec2], weight: &[f32], stiff: f32) -> Vec<Vec2> {
    let n = points.len();
    if n < 4 { return points.to_vec(); }
    let (mut d, mut e, mut f) = (weight.to_vec(), vec![0.; n], vec![0.; n]);
    for i in 0..n - 2 {
        for (k, a) in [1., -2., 1.].into_iter().enumerate() {
            d[i + k] += stiff * a * a;
        }
        e[i] -= 2. * stiff;
        e[i + 1] -= 2. * stiff;
        f[i] += stiff;
    }
    let mut x: Vec<Vec2> = points.iter().zip(weight).map(|(&p, &w)| p * w).collect();
    for i in 0..n {
        for (k, a) in [(1, e[i]), (2, f[i])] {
            if i + k >= n { continue; }
            let m = a / d[i];
            d[i + k] -= m * a;
            if k == 1 && i + 2 < n { e[i + 1] -= m * f[i]; }
            x[i + k] = x[i + k] - x[i] * m;
        }
    }
    for i in (0..n).rev() {
        if i + 1 < n { x[i] = x[i] - x[i + 1] * e[i]; }
        if i + 2 < n { x[i] = x[i] - x[i + 2] * f[i]; }
        x[i] /= d[i];
    }
    x
}

fn tangent(path: &[Vec2], i: usize) -> Vec2 {
    (path[(i + 2).min(path.len() - 1)] - path[i.saturating_sub(2)]).normalize_or(Vec2::X)
}

/// Pull a raw path onto the middle of its ink and out to its real ends.
fn settle(field: &Field, raw: &Path) -> (Vec<Vec2>, f32) {
    let mut path = resample(&raw.points);
    // Thinning bends a line where it meets another. Keep its own direction.
    for end in 0..2 {
        if raw.node[end] == 0 { continue; }
        path.reverse();
        let n = path.len();
        if n > 2 * BENT + 4 {
            // Its far end may be bent as well.
            let last = n - 1 - BENT;
            let (p, dir) = (path[last], (path[last] - path[last.saturating_sub(15).max(BENT)]).normalize_or(Vec2::X));
            for (k, q) in path[last + 1..].iter_mut().enumerate() { *q = p + dir * (STEP * (k + 1) as f32); }
        }
    }
    let mut widths = vec![];
    for _ in 0..2 {
        let cuts: Vec<_> = (0..path.len()).map(|i| section(field, path[i], tangent(&path, i))).collect();
        widths = cuts.iter().flatten().map(|c| c.2).collect();
        widths.sort_unstable_by(f32::total_cmp);
        let usual = widths.get(widths.len() / 2).copied().unwrap_or(0.2);
        let mut weight = vec![0.05; path.len()];
        for (i, cut) in cuts.iter().enumerate() {
            // Across a junction the section runs along the other line.
            let bend = raw.node[0] != 0 && i < BENT || raw.node[1] != 0 && i + BENT >= cuts.len();
            if let Some((_, off, _)) = cut.filter(|c| c.2 < usual * 1.6 && !bend) {
                let side = tangent(&path, i).perp();
                path[i] += side * off;
                weight[i] = 1.;
            }
        }
        path = smooth(&path, &weight, 60.);
    }
    for end in 0..2 {
        if raw.node[end] != 0 { continue; }
        path.reverse();
        for _ in 0..8 {
            let n = path.len();
            let next = path[n - 1] + (path[n - 1] - path[n - 1 - 4.min(n - 1)]).normalize_or(Vec2::X) * STEP;
            if field.sample(next) < FAINT { break; }
            path.push(next);
        }
    }
    (path, widths.get(widths.len() / 2).copied().unwrap_or(0.2))
}

struct Piece {
    path: Vec<Vec2>,
    width: f32,
    free: [bool; 2],
    joints: Vec<Vec2>,
}

/// Join pieces of the same line across gaps, closest and straightest first.
fn chain(mut pieces: Vec<Piece>) -> Vec<Vec<Piece>> {
    let length = |p: &Piece| (p.path.len() - 1) as f32 * STEP;
    let end = |p: &Piece, e: usize| {
        let n = p.path.len();
        let back = 8.min(n - 1);
        if e == 0 { (p.path[0], (p.path[0] - p.path[back]).normalize_or(Vec2::X)) }
        else { (p.path[n - 1], (p.path[n - 1] - p.path[n - 1 - back]).normalize_or(Vec2::X)) }
    };
    let mut links = vec![];
    for i in 0..pieces.len() {
        for j in i + 1..pieces.len() {
            let (a, b) = (&pieces[i], &pieces[j]);
            if a.width.max(b.width) > 1.7 * a.width.min(b.width) { continue; }
            let short = length(a).min(length(b));
            let limit = (1.2 + 2.2 * short).min(6.6);
            for (x, y) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
                let free = a.free[x] && b.free[y];
                let ((p, d), (q, e)) = (end(a, x), end(b, y));
                let gap = q - p;
                let g = gap.length();
                if g > if free { limit } else { 1.6 } { continue; }
                let bend = |dir: Vec2, len: f32| {
                    let angle = dir.angle_to(gap.normalize_or(dir)).abs();
                    // A dot barely has a direction.
                    (angle < if len < 0.8 { 0.75 } else if free { 0.32 } else { 0.15 }).then_some(angle)
                };
                let (Some(u), Some(v)) = (bend(d, length(a)), bend(-e, length(b))) else { continue };
                links.push((g * (1. + 4. * (u * u + v * v)), [i, x], [j, y]));
            }
        }
    }
    links.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut joined = vec![[None; 2]; pieces.len()];
    let mut group: Vec<usize> = (0..pieces.len()).collect();
    for (_, a, b) in links {
        if joined[a[0]][a[1]].is_some() || joined[b[0]][b[1]].is_some() || group[a[0]] == group[b[0]] { continue; }
        joined[a[0]][a[1]] = Some(b);
        joined[b[0]][b[1]] = Some(a);
        let (from, to) = (group[b[0]], group[a[0]]);
        for g in &mut group { if *g == from { *g = to; } }
    }
    let mut taken: Vec<Option<Piece>> = pieces.drain(..).map(Some).collect();
    let mut out = vec![];
    for start in 0..taken.len() {
        if taken[start].is_none() || joined[start].iter().all(Option::is_some) { continue; }
        let mut row = vec![];
        let mut at = Some([start, if joined[start][0].is_none() { 0 } else { 1 }]);
        while let Some([i, enter]) = at {
            let Some(mut p) = taken[i].take() else { break };
            if enter == 1 {
                p.path.reverse();
                p.free.reverse();
            }
            row.push(p);
            at = joined[i][1 - enter];
        }
        out.push(row);
    }
    out
}

/// Read the paint along a joined centreline.
fn read(field: &Field, row: &[Piece]) -> Vec<Line> {
    let (mut points, mut weight) = (vec![], vec![]);
    let mut joints: Vec<Vec2> = row.iter().flat_map(|p| p.joints.iter().copied()).collect();
    for (k, p) in row.iter().enumerate() {
        if k > 0 {
            let from: Vec2 = points[points.len() - 1];
            if !p.free[0] || !row[k - 1].free[1] { joints.push(p.path[0]); }
            let to = p.path[0];
            let n = (from.distance(to) / STEP).round() as usize;
            for i in 1..n {
                points.push(from.lerp(to, i as f32 / n as f32));
                weight.push(0.002);
            }
        }
        points.extend_from_slice(&p.path);
        weight.resize(points.len(), 1.);
    }
    let path = resample(&smooth(&points, &weight, 400.));
    if path.len() < 3 { return vec![]; }
    let cuts: Vec<_> = (0..path.len()).map(|i| section(field, path[i], tangent(&path, i))).collect();
    let peak: Vec<f32> = cuts.iter().map(|c| c.map_or(0., |c| c.0)).collect();
    let top = |a: usize, b: usize| peak[a..b.min(peak.len())].iter().fold(0f32, |a, &b| a.max(b));
    // Short dashes seen from afar leave only shallow dips. Believe those
    // when they repeat.
    let dips: Vec<(usize, f32, f32)> = (1..peak.len() - 1).filter_map(|i| {
        let rim = top(i.saturating_sub(8), i + 1).min(top(i, i + 9));
        let low = peak[i] < peak[i - 1] && peak[i] <= peak[i + 1];
        (low && rim > 0.45 && peak[i] < 0.8 * rim).then_some((i, peak[i], rim))
    }).collect();
    let regular_dip = |k: usize| {
        let apart = |j: usize| (5..=16).contains(&dips[k].0.abs_diff(dips[j].0));
        (0..dips.len()).filter(|&j| apart(j)).count() >= if dips[k].1 < 0.55 * dips[k].2 { 0 } else { 2 }
    };
    let mut on: Vec<f32> = (0..peak.len()).map(|i| (top(i.saturating_sub(12), i + 13) * 0.55).max(0.45)).collect();
    for (k, &(i, low, rim)) in dips.iter().enumerate() {
        if !regular_dip(k) { continue; }
        for v in &mut on[i.saturating_sub(5)..(i + 6).min(peak.len())] { *v = v.max((low + rim) * 0.5); }
    }
    let mut ink: Vec<[f32; 2]> = vec![];
    let level: Vec<f32> = (0..peak.len()).map(|i| peak[i] - on[i]).collect();
    for i in 0..level.len() {
        let before = if i > 0 { level[i - 1] } else { -1. };
        let cross = |a: f32, b: f32| (i as f32 - 1. + a / (a - b)) * STEP;
        if level[i] > 0. && before <= 0. { ink.push([if i > 0 { cross(before, level[i]) } else { 0. }, 0.]); }
        if level[i] <= 0. && before > 0. { ink.last_mut().unwrap()[1] = cross(before, level[i]); }
    }
    let end = (path.len() - 1) as f32 * STEP;
    if let Some(last) = ink.last_mut().filter(|l| l[1] == 0.) { last[1] = end; }
    ink.dedup_by(|b, a| {
        let close = b[0] - a[1] < 0.18;
        if close { a[1] = b[1]; }
        close
    });
    ink.retain(|[a, b]| b - a > 0.22);

    // A thick band and a thin line can continue each other, usually from a
    // junction on. That is a step in width, unlike the taper of a far end.
    let width = |a: f32, b: f32| {
        let inside = |i: usize| ink.iter().any(|[p, q]| (*p..=*q).contains(&(i as f32 * STEP)));
        let (i, j) = ((a.max(0.) / STEP) as usize, ((b / STEP) as usize).min(cuts.len()));
        let mut w: Vec<_> = (i..j).filter(|&i| inside(i)).filter_map(|i| cuts[i].map(|c| c.2)).collect();
        w.sort_unstable_by(f32::total_cmp);
        (w.len() >= 6).then(|| w[w.len() / 2])
    };
    let differ = |s: f32, reach: f32| {
        let (Some(a), Some(b)) = (width(s - reach, s - 0.3), width(s + 0.3, s + reach)) else { return 1. };
        a.max(b) / a.min(b)
    };
    let mut splits = vec![0.];
    for p in &joints {
        let i = (0..path.len()).min_by(|&a, &b| path[a].distance(*p).total_cmp(&path[b].distance(*p))).unwrap_or(0);
        if differ(i as f32 * STEP, 6.) > 1.3 { splits.push(i as f32 * STEP); }
    }
    let widest = (12..path.len().saturating_sub(12)).map(|i| (i as f32 * STEP, differ(i as f32 * STEP, 1.2)))
        .filter(|(s, _)| splits.iter().all(|t| (s - t).abs() > 1.5)).max_by(|a, b| a.1.total_cmp(&b.1));
    if let Some((s, _)) = widest.filter(|w| w.1 > 1.55) { splits.push(s); }
    splits.sort_unstable_by(f32::total_cmp);
    splits.push(end);
    let bounds = path.iter().fold([Vec2::MAX, Vec2::MIN], |[a, b], &p| [a.min(p), b.max(p)]);
    let mut parts: Vec<Vec<[f32; 2]>> = vec![];
    for s in splits.windows(2) {
        let mut before: Option<f32> = None;
        for &[a, b] in &ink {
            let (a, b) = (a.max(s[0]), b.min(s[1]));
            if b - a <= 0.22 { continue; }
            // Blocks after a band are a marking of their own, too.
            let mut w: Vec<_> = cuts[(a / STEP) as usize..((b / STEP) as usize + 1).min(cuts.len())].iter().flatten().map(|c| c.2).collect();
            w.sort_unstable_by(f32::total_cmp);
            let wide = w.get(w.len() / 2).copied();
            let same = before.zip(wide).is_none_or(|(u, v)| u.max(v) < BAND || u.max(v) < 1.35 * u.min(v));
            match parts.last_mut().filter(|_| same && before.is_some()) {
                Some(part) => part.push([a, b]),
                None => parts.push(vec![[a, b]]),
            }
            before = wide.or(before);
        }
    }
    parts.into_iter().filter_map(|mut ink| {
        let inside = |i: usize| ink.iter().any(|[a, b]| (*a..=*b).contains(&(i as f32 * STEP)));
        let mut widths: Vec<_> = (0..cuts.len()).filter(|&i| inside(i)).filter_map(|i| cuts[i].map(|c| c.2)).collect();
        if widths.is_empty() { return None; }
        widths.sort_unstable_by(f32::total_cmp);
        let shown: Vec<_> = (0..peak.len()).filter(|&i| inside(i)).map(|i| peak[i]).collect();
        let clear = shown.iter().sum::<f32>() / shown.len() as f32;
        let usual = widths[widths.len() / 2];
        let whole = |i: &usize| inside(*i) && cuts[*i].is_some_and(|c| c.2 > 0.75 * usual);
        let first = (0..cuts.len()).find(whole).unwrap_or(0) as f32 * STEP;
        let last = (0..cuts.len()).rev().find(whole).unwrap_or(0) as f32 * STEP;
        regular(&mut ink);
        let mut line = Line { path: path.clone(), ink, width: usual, double: false, full: [first, last], bounds, clear };
        line.double = line.hollow(field);
        Some(line)
    }).collect()
}

/// Paint crews measure: three or more similar dashes in step are equal and
/// evenly spaced. Longer solid stretches of the same line stay as they are.
fn regular(ink: &mut [[f32; 2]]) {
    let length = |[a, b]: &[f32; 2]| b - a;
    let mut from = 0;
    while from + 3 <= ink.len() {
        let mut best = 0;
        for to in (from + 3..=ink.len()).rev() {
            let row = &ink[from..to];
            let mut sizes: Vec<_> = row.iter().map(length).collect();
            sizes.sort_unstable_by(f32::total_cmp);
            let dash = sizes[sizes.len() / 2];
            let mid = |k: usize| (row[k][0] + row[k][1]) * 0.5;
            let mut gaps: Vec<_> = (1..row.len()).map(|k| mid(k) - mid(k - 1)).collect();
            gaps.sort_unstable_by(f32::total_cmp);
            let pitch = gaps[gaps.len() / 2];
            // The ends may be cut off by the scan or worn.
            if sizes[0] < 0.45 * dash || sizes[sizes.len() - 1] > 1.6 * dash || dash > 0.85 * pitch { continue; }
            let index: Vec<f32> = (0..row.len()).map(|k| ((mid(k) - mid(0)) / pitch).round()).collect();
            let n = row.len() as f32;
            let (mk, mc) = (index.iter().sum::<f32>() / n, (0..row.len()).map(mid).sum::<f32>() / n);
            let (mut top, mut low) = (0., 0.);
            for (k, i) in index.iter().enumerate() {
                top += (i - mk) * (mid(k) - mc);
                low += (i - mk) * (i - mk);
            }
            if low == 0. { continue; }
            let pitch = top / low;
            if (0..row.len()).any(|k| (mc + (index[k] - mk) * pitch - mid(k)).abs() > 0.22 * pitch) { continue; }
            for (k, i) in index.iter().enumerate() {
                let c = mc + (i - mk) * pitch;
                ink[from + k] = [c - dash * 0.5, c + dash * 0.5];
            }
            best = to;
            break;
        }
        from = best.max(from + 1);
    }
}

/// The lines in these patches of the field.
pub fn lines(field: &Field, patches: &[&Vec<usize>]) -> Vec<Line> {
    let mut on = vec![false; field.ink.len()];
    let mut node = vec![0u32; field.ink.len()];
    let mut nodes = 0;
    let mut pieces = vec![];
    let small = |cells: &Vec<usize>| {
        let size = cells.iter().fold((Vec2::MAX, Vec2::MIN), |(a, b), &i| (a.min(field.point(i)), b.max(field.point(i))));
        (size.1 - size.0).length() < 1.1
    };
    let (dots, long): (Vec<_>, Vec<_>) = patches.iter().copied().partition(|c| small(c));
    let mut raw: Vec<Vec<Path>> = dots.iter().zip(rows(field, &dots)).map(|(c, row)| vec![blob(field, c, row)]).collect();
    for cells in long {
        let paths = skeleton(field, cells, &mut on, &mut node, &mut nodes);
        raw.push(untangle(paths, &mut nodes));
    }
    for paths in raw {
        for raw in paths {
            let (path, width) = settle(field, &raw);
            if path.len() < 3 { continue; }
            pieces.push(Piece { path, width, free: raw.node.map(|n| n == 0), joints: raw.joints });
        }
    }
    chain(pieces).iter().flat_map(|row| read(field, row)).collect()
}
