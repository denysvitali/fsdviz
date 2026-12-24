//! Zebra crossings in the accumulated paint: equal bars at a regular pitch
//! with common ends.
use super::memory::{Field, CELL};
use glam::Vec2;
use std::f32::consts::{PI, TAU};

/// Bars painted `width` wide every `pitch` metres along `axis`.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(any(test, target_arch = "wasm32"), derive(serde::Serialize, serde::Deserialize))]
pub struct Zebra {
    /// Middle of the first bar.
    pub first: Vec2,
    pub axis: Vec2,
    /// Half a bar along its long side. Oblique crossings shear their ends.
    pub half: Vec2,
    pub pitch: f32,
    pub width: f32,
    pub count: usize,
    /// Contrast between the bars and their gaps, 0–1.
    pub clear: f32,
}

impl Zebra {
    pub fn centre(&self) -> Vec2 {
        self.first + self.axis * (self.pitch * (self.count - 1) as f32 * 0.5)
    }

    /// Both ends of the crossing along its axis.
    pub fn ends(&self) -> [Vec2; 2] {
        let side = self.axis * (self.width * 0.5);
        [self.first - side, self.first + self.axis * (self.pitch * (self.count - 1) as f32) + side]
    }

    pub fn bars(&self) -> impl Iterator<Item = [Vec2; 4]> + '_ {
        let side = self.axis * (self.width * 0.5);
        (0..self.count).map(move |i| {
            let c = self.first + self.axis * (self.pitch * i as f32);
            [c - side - self.half, c - side + self.half, c + side - self.half, c + side + self.half]
        })
    }

    /// Add bars that most scans show but a gap in single scans cut off.
    pub fn complete(mut self, paint: &Field) -> Self {
        let step = self.axis * self.pitch;
        for back in [false, true] {
            for _ in 0..4 {
                let next = if back { self.first - step } else { self.first + step * self.count as f32 };
                let ink = (-3..=3).map(|i| paint.sample(next + self.half * (i as f32 * 0.25))).sum::<f32>() / 7.;
                if ink < 0.55 { break; }
                self.count += 1;
                if back { self.first = next; }
            }
        }
        self
    }

    /// Inside the crossing's outline with `margin` metres around it.
    pub fn covers(&self, p: Vec2, margin: f32) -> bool {
        // Along the crossing and along its bars, which need not be square.
        let d = p - self.centre();
        let area = self.axis.perp_dot(self.half);
        let (u, v) = (d.perp_dot(self.half) / area, self.axis.perp_dot(d) / area);
        (v.abs() - 1.) * self.half.length() < margin && u.abs() < (self.pitch * (self.count - 1) as f32 + self.width) * 0.5 + margin
    }

    pub fn reach(&self) -> f32 {
        self.pitch * self.count as f32 * 0.5 + self.half.length() + 0.5
    }
}

/// What one scan shows of a crossing, in the memory's frame.
#[derive(Clone, Copy, Debug)]
struct Sighting {
    axis: Vec2,
    half: Vec2,
    /// Both ends of the painted area along the axis, and how much to trust
    /// each. An end behind a parked car says nothing.
    ends: [Vec2; 2],
    trust: [f32; 2],
    pitch: f32,
    clear: f32,
}

impl Sighting {
    fn centre(&self) -> Vec2 {
        (self.ends[0] + self.ends[1]) * 0.5
    }

    /// The whole crossing as a single bar.
    fn area(&self) -> Zebra {
        let span = self.ends[0].distance(self.ends[1]);
        Zebra { first: self.centre(), axis: self.axis, half: self.half, pitch: span, width: span, count: 1, clear: self.clear }
    }
}

/// Bars blur into each other differently in every scan, so an average of the
/// scans keeps the rhythm of whichever came first. Let each scan vote on the
/// spacing and the extent instead, and count the bars from the medians.
#[derive(Default)]
pub struct Crossings {
    seen: Vec<Vec<Sighting>>,
}

impl Crossings {
    /// Votes kept per crossing.
    const VOTES: usize = 40;

    /// `clarity` is how well the car sees a place, zero where it is hidden.
    pub fn look(&mut self, scan: &Field, clarity: impl Fn(Vec2) -> f32) {
        for mut s in find(scan) {
            let view = clarity(s.centre());
            // Look just past the last bar: is that the end, or the scan's?
            s.trust = [-1., 1.].map(|side| {
                let end = s.ends[usize::from(side > 0.)];
                if clarity(end + s.axis * (0.4 * side)) > 0. { view.max(0.01) } else { 0. }
            });
            let near = |last: &Sighting| last.area().covers(s.centre(), 0.5) && last.axis.dot(s.axis).abs() > 0.9;
            let Some(votes) = self.seen.iter_mut().find(|v| v.iter().any(near)) else {
                self.seen.push(vec![s]);
                continue;
            };
            if votes[0].axis.dot(s.axis) < 0. {
                s.axis = -s.axis;
                s.ends.reverse();
                s.trust.reverse();
            }
            if votes[0].half.dot(s.half) < 0. { s.half = -s.half; }
            if votes.len() == Self::VOTES { votes.remove(1); }
            votes.push(s);
        }
    }

    /// Crossings behind the car leave with the rest of the paint.
    pub fn forget(&mut self, car: Vec2, reach: f32) {
        self.seen.retain(|v| v[0].centre().distance(car) < reach);
    }

    /// Places that at least one scan took for a crossing. Nothing else is
    /// read into the paint there while the votes come in.
    pub fn suspected(&self) -> impl Iterator<Item = Zebra> + '_ {
        self.seen.iter().map(|v| v[v.len() - 1].area())
    }

    pub fn zebras(&self) -> impl Iterator<Item = Zebra> + '_ {
        self.seen.iter().filter(|v| v.len() >= 3).map(|v| {
            let mid = |weight: &dyn Fn(&Sighting) -> f32, f: &dyn Fn(&Sighting) -> f32| {
                let mut votes: Vec<_> = v.iter().map(|s| (f(s), weight(s))).collect();
                votes.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
                let mut left = votes.iter().map(|v| v.1).sum::<f32>() * 0.5;
                votes.iter().find(|v| { left -= v.1; left <= 0. }).map_or(votes[0].0, |v| v.0)
            };
            let view = |s: &Sighting| s.trust[0].max(s.trust[1]).max(0.001);
            let point = |f: &dyn Fn(&Sighting) -> Vec2| Vec2::new(mid(&view, &|s| f(s).x), mid(&view, &|s| f(s).y));
            let (axis, half) = (point(&|s| s.axis).normalize_or(Vec2::X), point(&|s| s.half));
            let origin = v[0].centre();
            let [from, to] = [0, 1].map(|i| mid(&|s| s.trust[i], &|s| (s.ends[i] - origin).dot(axis)));
            let across = mid(&view, &|s| (s.centre() - origin).dot(axis.perp()));
            // Bars and gaps are equally wide, with a bar at either end.
            let span = (to - from).max(1.);
            let count = (span / mid(&view, &|s| s.pitch) + 0.5).round().max(3.);
            let pitch = span / (count - 0.5);
            Zebra {
                first: origin + axis * (from + pitch * 0.25) + axis.perp() * across, axis, half,
                pitch, width: pitch * 0.5, count: count as usize, clear: mid(&view, &|s| s.clear),
            }
        })
    }
}

/// Peaks of the bars' projection repeat once per pitch: one Fourier
/// coefficient finds the axis without outlining each bar.
#[derive(Clone, Copy, Default)]
struct Row {
    angle: f32,
    pitch: f32,
    phase: f32,
    score: f32,
}

const PITCH: [f32; 2] = [0.75, 1.5];

fn search(points: &[Vec2], angles: impl Iterator<Item = f32>, pitches: &[f32]) -> Row {
    let mut best = Row::default();
    let reach = points.iter().map(|p| p.length()).fold(0., f32::max) + CELL;
    let mut bins = vec![0f32; (2. * reach / CELL) as usize + 2];
    for angle in angles {
        let axis = Vec2::from_angle(angle);
        bins.fill(0.);
        for p in points { bins[((p.dot(axis) + reach) / CELL).round() as usize] += 1.; }
        for &pitch in pitches {
            let rot = Vec2::from_angle(TAU * CELL / pitch);
            let sum = bins.iter().rev().fold(Vec2::ZERO, |s, &n| rot.rotate(s) + Vec2::X * n);
            if sum.length() > best.score {
                best = Row { angle, pitch, phase: (sum.to_angle() / TAU - reach / pitch).rem_euclid(1.), score: sum.length() };
            }
        }
    }
    best
}

fn steps(from: f32, to: f32, step: f32) -> Vec<f32> {
    (0..=((to - from) / step).round() as usize).map(|i| from + i as f32 * step).collect()
}

fn median(v: &mut [f32]) -> f32 {
    v.sort_unstable_by(f32::total_cmp);
    (v[v.len() / 2] + v[(v.len() - 1) / 2]) * 0.5
}

/// Paint at least 30 cm across: lines never are.
fn broad(field: &Field) -> Vec<usize> {
    let (w, r) = (field.w, (0.15 / CELL) as usize);
    let ink = |i: usize| field.ink[i] > 0.5;
    let mut out = vec![];
    for y in (r..field.h.saturating_sub(r)).step_by(2) {
        for i in (y * w + r..(y + 1) * w - r).step_by(2) {
            if ink(i) && ink(i - r) && ink(i + r) && ink(i - r * w) && ink(i + r * w) { out.push(i); }
        }
    }
    out
}

/// Groups of broad paint that the gaps between bars cannot separate.
fn clusters(field: &Field, cells: &[usize]) -> Vec<Vec<Vec2>> {
    const BLOCK: usize = 25;
    let (w, h) = (field.w / BLOCK + 3, field.h / BLOCK + 3);
    let block = |i: usize| (i / field.w / BLOCK + 1) * w + i % field.w / BLOCK + 1;
    let mut label = vec![0u32; w * h];
    for &i in cells { label[block(i)] = u32::MAX; }
    let mut out = vec![];
    let mut queue = vec![];
    for start in 0..label.len() {
        if label[start] != u32::MAX { continue; }
        out.push(vec![]);
        let id = out.len() as u32;
        label[start] = id;
        queue.push(start);
        while let Some(p) = queue.pop() {
            for q in [p - w - 1, p - w, p - w + 1, p - 1, p + 1, p + w - 1, p + w, p + w + 1] {
                if label[q] == u32::MAX {
                    label[q] = id;
                    queue.push(q);
                }
            }
        }
    }
    for &i in cells { out[label[block(i)] as usize - 1].push(field.point(i)); }
    out
}

fn find(field: &Field) -> Vec<Sighting> {
    let cells = broad(field);
    let mut out = vec![];
    for mut points in clusters(field, &cells) {
        // An island or a junction can join several crossings.
        for _ in 0..3 {
            // Three bars of 1.5 m, on the 10 cm sampling grid.
            if points.len() < 120 { break; }
            let Some(z) = fit(field, &points) else { break };
            points.retain(|&p| !z.area().covers(p, 0.3));
            out.push(z);
        }
    }
    out
}

fn fit(field: &Field, points: &[Vec2]) -> Option<Sighting> {
    let mid = points.iter().sum::<Vec2>() / points.len() as f32;
    let every = points.len().div_ceil(1500);
    let local: Vec<_> = points.iter().step_by(every).map(|&p| p - mid).collect();
    let row = search(&local, (0..45).map(|i| i as f32 * PI / 45.), &steps(PITCH[0], PITCH[1], 0.05));
    if row.score < 0.2 * local.len() as f32 { return None; }
    let near = |v: f32, by: f32, n: i32| (-n..=n).map(move |i| v + i as f32 * by / n as f32);
    let pitches: Vec<_> = near(row.pitch, 0.05, 5).filter(|p| (PITCH[0]..=PITCH[1]).contains(p)).collect();
    let row = search(&local, near(row.angle, 0.07, 8), &pitches);
    let axis = Vec2::from_angle(row.angle);
    let across = axis.perp();
    let at = |k: i32| mid + axis * ((k as f32 + row.phase) * row.pitch);

    // Follow each bar's middle to its ends. Skip a gap the size of a
    // speckle, not one the size of a refuge.
    let reach = local.iter().map(|p| p.length()).fold(0., f32::max);
    let n = (reach / row.pitch) as i32 + 2;
    let run = |k: i32| {
        let c = at(k);
        let (mut best, mut start, mut last): ([f32; 2], Option<f32>, f32) = ([0.; 2], None, 0.);
        for i in 0..=(2. * reach / CELL) as i32 {
            let v = i as f32 * CELL - reach;
            let ink = [-0.12, 0., 0.12].iter().map(|&u| field.sample(c + axis * u + across * v)).sum::<f32>() / 3.;
            if ink > 0.5 {
                if start.is_none_or(|_| v - last > 0.25) { start = Some(v); }
                last = v;
                let from = start.unwrap_or(v);
                if v - from > best[1] - best[0] { best = [from, v]; }
            }
        }
        best
    };
    let runs: Vec<_> = (-n..=n).map(|k| (k, run(k))).filter(|(_, r)| r[1] - r[0] >= 1.2).collect();
    if runs.len() < 3 { return None; }
    // Paint attached to one bar must not move the common ends. An oblique
    // crossing slides both ends along the axis together.
    let slope = |end: usize| {
        let mut s = vec![];
        for (i, a) in runs.iter().enumerate() {
            for b in &runs[i + 1..] { s.push((b.1[end] - a.1[end]) / ((b.0 - a.0) as f32 * row.pitch)); }
        }
        median(&mut s)
    };
    let tilt = (slope(0) + slope(1)) * 0.5;
    let tilt = if runs.len() >= 4 && tilt.abs() > 0.08 { tilt.clamp(-1., 1.) } else { 0. };
    let end = |i: usize| median(&mut runs.iter().map(|(k, r)| r[i] - tilt * *k as f32 * row.pitch).collect::<Vec<_>>());
    let [lo, hi] = [end(0), end(1)];
    if !(1.5..=9.).contains(&(hi - lo)) { return None; }

    // Bars must fill the common length. Take the longest unbroken row.
    let mean = |u: f32| {
        let c = at(0) + axis * u;
        let (a, b) = (lo + tilt * u, hi + tilt * u);
        (0..=12).map(|i| field.sample(c + across * (a + (b - a) * (0.1 + i as f32 / 15.)))).sum::<f32>() / 13.
    };
    let filled = |k: i32| mean(k as f32 * row.pitch) > 0.55;
    let (mut best, mut from) = ((0, 0), None);
    for k in -n..=n + 1 {
        match (filled(k), from) {
            (true, None) => from = Some(k),
            (false, Some(a)) => {
                if k - a > best.1 - best.0 { best = (a, k); }
                from = None;
            }
            _ => {}
        }
    }
    let (a, b) = best;
    if b - a < 3 { return None; }
    // Solid hatching or a wide stop line has no gaps to show.
    let mut gaps: Vec<_> = (a..b - 1).map(|k| {
        let u = k as f32 * row.pitch;
        (mean(u) + mean(u + row.pitch)) * 0.5 - mean(u + row.pitch * 0.5)
    }).collect();
    gaps.sort_unstable_by(|a, b| b.total_cmp(a));
    let clear = (gaps[0] + gaps[1]) * 0.5;
    if clear < 0.3 { return None; }
    // Blurred outer bars hide their gaps, not the edge of the crossing.
    let edge = |from: f32, step: f32| {
        let mut u = from;
        while (u - from).abs() < 3. && mean(u + step) > 0.5 { u += step; }
        u
    };
    let (u, v) = (edge(a as f32 * row.pitch, -CELL), edge((b - 1) as f32 * row.pitch, CELL));
    let end = |u: f32| at(0) + axis * u + across * ((lo + hi) * 0.5 + tilt * u);
    Some(Sighting {
        axis: (axis + across * tilt).normalize(), half: across * (hi - lo) * 0.5,
        ends: [end(u), end(v)], trust: [0.; 2], pitch: row.pitch * (1. + tilt * tilt).sqrt(), clear,
    })
}
