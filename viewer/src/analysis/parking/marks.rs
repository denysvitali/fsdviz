//! Turns the accumulated paint into markings and keeps them steady. A
//! marking changes only when several observations in a row agree on it.
use super::bars::Zebra;
use super::memory::{Field, Memory, Place, CELL};
use super::symbol::Yield;
use super::trace::{lines, patches, Line, BAND};
use crate::analysis::markings::{cycle_lanes, Line as Segment};
use glam::Vec2;

/// A row of give-way triangles.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(any(test, target_arch = "wasm32"), derive(serde::Serialize, serde::Deserialize))]
pub struct Teeth {
    /// Middle of the first triangle's base.
    pub first: Vec2,
    pub axis: Vec2,
    /// From a base to its tip.
    pub tip: Vec2,
    pub base: f32,
    pub pitch: f32,
    pub count: usize,
    pub clear: f32,
    /// Ends of the paint the row stands for.
    band: [Vec2; 2],
}

impl Teeth {
    pub fn triangles(&self) -> impl Iterator<Item = [Vec2; 3]> + '_ {
        let half = self.axis * (self.base * 0.5);
        (0..self.count).map(move |i| {
            let c = self.first + self.axis * (self.pitch * i as f32);
            [c - half, c + half, c + self.tip]
        })
    }

    fn end(&self) -> Vec2 {
        self.first + self.axis * (self.pitch * (self.count - 1) as f32)
    }
}

/// Crisp paint of no known kind, such as an arrow: its measured outline.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(any(test, target_arch = "wasm32"), derive(serde::Serialize, serde::Deserialize))]
pub struct Shape {
    pub rings: Vec<Vec<Vec2>>,
    centre: Vec2,
    area: f32,
    clear: f32,
}

#[cfg(test)]
impl Shape {
    /// A square of paint.
    pub fn at(centre: Vec2) -> Self {
        let ring = [Vec2::ZERO, Vec2::X, Vec2::ONE, Vec2::Y].map(|p| centre + p - 0.5).to_vec();
        Self { rings: vec![ring], centre, area: 1., clear: 1. }
    }
}

/// Why a line might be yellow. The country decides which of them count.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(any(test, target_arch = "wasm32"), derive(serde::Serialize, serde::Deserialize))]
pub struct Hue {
    /// The points stream calls it yellow.
    pub reported: bool,
    /// It leaves a strip as wide as a cycle lane before the kerb.
    pub cycle_lane: bool,
}

#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(any(test, target_arch = "wasm32"), derive(serde::Serialize, serde::Deserialize))]
pub enum Mark {
    Zebra(Zebra),
    Yield(Yield),
    Teeth(Teeth),
    Line(Line, Hue),
    Shape(Shape),
}

/// Longer paint is a solid line.
const DASH: f32 = 4.;

/// A stop line keeps its width for this many times as long. An oval smear
/// tapers.
const EVEN: f32 = 3.6;
/// Dashes and smears fill more of an ellipse than any symbol does.
const OVAL: f32 = 0.75;

/// Teeth are 50 cm wide, 25 cm apart where the scans can't separate them.
const TOOTH: f32 = 0.5;
const TOOTH_PITCH: f32 = 0.75;

impl Mark {
    fn strength(&self) -> f32 {
        match self {
            Mark::Zebra(z) => z.clear * z.count as f32,
            Mark::Yield(y) => y.fit,
            Mark::Teeth(t) => t.clear * t.count as f32 * TOOTH_PITCH,
            Mark::Line(l, _) => l.clear * l.painted(),
            Mark::Shape(s) => s.clear * s.area,
        }
    }

    /// Segments through the paint, for the paving under it.
    pub fn spine(&self) -> Vec<[Vec2; 2]> {
        match self {
            Mark::Zebra(z) => z.bars().map(|[a, b, c, d]| [(a + c) * 0.5, (b + d) * 0.5]).collect(),
            Mark::Yield(y) => vec![[y.base, y.tip]],
            Mark::Teeth(t) => vec![t.band],
            Mark::Line(..) => self.trail().windows(2).filter(|w| w[0].distance(w[1]) < 0.35).map(|w| [w[0], w[1]]).collect(),
            Mark::Shape(s) => s.rings.iter().flat_map(|r| r.windows(2).map(|w| [w[0], w[1]])).collect(),
        }
    }

    /// Middle of a symbol, as opposed to a line or a crossing.
    pub fn symbol(&self) -> Option<Vec2> {
        match self {
            Mark::Yield(y) => Some(y.base.lerp(y.tip, 0.4)),
            Mark::Shape(s) => Some(s.centre),
            _ => None,
        }
    }

    /// Points on the paint, to find the same marking again.
    fn trail(&self) -> Vec<Vec2> {
        match self {
            Mark::Zebra(z) => (0..z.count).map(|i| z.first + z.axis * (z.pitch * i as f32)).collect(),
            Mark::Yield(y) => vec![y.base, y.base.lerp(y.tip, 0.3), y.base.lerp(y.tip, 0.6)],
            Mark::Teeth(t) => (0..t.count).map(|i| t.first + t.axis * (t.pitch * i as f32) + t.tip * 0.5).collect(),
            Mark::Line(l, _) => l.ink.iter().flat_map(|&[a, b]| {
                let n = ((b - a) / 0.3).ceil().max(1.) as usize;
                (0..=n).map(move |i| l.at(a + (b - a) * i as f32 / n as f32))
            }).collect(),
            Mark::Shape(s) => vec![s.centre],
        }
    }

    fn distance(&self, p: Vec2) -> f32 {
        let along = |a: Vec2, b: Vec2| {
            let d = b - a;
            p.distance(a + d * ((p - a).dot(d) / d.length_squared().max(1e-6)).clamp(0., 1.))
        };
        match self {
            Mark::Zebra(z) => if z.covers(p, 0.1) { 0. } else { p.distance(z.centre()) },
            Mark::Yield(y) => along(y.base, y.tip),
            Mark::Teeth(t) => along(t.band[0], t.band[1]),
            Mark::Line(l, _) => l.distance(p),
            Mark::Shape(s) => p.distance(s.centre),
        }
    }

    /// Share of this marking that lies on `other`.
    fn within(&self, other: &Self) -> f32 {
        let linear = |m: &Self| matches!(m, Mark::Line(..) | Mark::Teeth(_));
        let same = std::mem::discriminant(self) == std::mem::discriminant(other) || linear(self) && linear(other);
        if !same { return 0.; }
        let near = if linear(self) { 0.35 } else { 1. };
        let trail = self.trail();
        trail.iter().filter(|&&p| other.distance(p) < near).count() as f32 / trail.len().max(1) as f32
    }

    /// Two readings of a line that differ only in how much of it they show.
    fn resembles(&self, new: &Self) -> bool {
        match (self, new) {
            (Mark::Line(a, _), Mark::Line(b, _)) => {
                (a.ink.len() > 2) == (b.ink.len() > 2) && self.within(new) > 0.75 && new.within(self) > 0.75
            }
            _ => self.agrees(new),
        }
    }

    /// Shapes with a count or a fixed outline, as opposed to lines.
    fn figure(&self) -> bool {
        matches!(self, Mark::Zebra(_) | Mark::Yield(_) | Mark::Teeth(_))
    }

    /// How clearly the paint was seen at best, averaged along the marking.
    fn view(&self, memory: &Memory, field: &Field) -> f32 {
        let trail = self.trail();
        trail.iter().map(|&p| field.view(memory, p)).sum::<f32>() / trail.len() as f32
    }

    /// Whether `new` marks leave out paint that the scans still show, there or
    /// smeared up to 30 cm to the side. Paint may have moved by `reach`.
    fn lost(&self, new: &[Self], field: &Field, reach: f32) -> bool {
        let trail = self.trail();
        let (mut gone, mut ink) = (0, 0.);
        for (i, &p) in trail.iter().enumerate() {
            // The gaps of a line now read as dashes are not lost paint.
            if new.iter().any(|m| if let Mark::Line(l, _) = m { l.off(p) } else { m.distance(p) } <= reach) { continue; }
            let side = match self {
                Mark::Line(..) => (trail[(i + 1).min(trail.len() - 1)] - trail[i.saturating_sub(1)]).normalize_or_zero().perp(),
                _ => Vec2::ZERO,
            };
            gone += 1;
            ink += (-2..=2).map(|k| field.sample(p + side * (k as f32 * 0.15))).fold(0., f32::max);
        }
        // Bare road reads as nothing at all.
        gone > 1 && ink > 0.08 * gone as f32
    }

    /// Share of this marking that a larger one of another kind explains.
    fn under(&self, other: &Self) -> f32 {
        let trail = self.trail();
        let speck = matches!(self, Mark::Shape(s) if s.area < 0.6);
        let hit = |p: &&Vec2| match other {
            Mark::Zebra(z) => z.covers(**p, 0.3),
            Mark::Yield(y) => y.covers(**p, 0.2),
            Mark::Line(..) | Mark::Teeth(_) => speck && other.distance(**p) < 0.3,
            Mark::Shape(_) => false,
        };
        if matches!(self, Mark::Zebra(_) | Mark::Yield(_)) { return 0.; }
        trail.iter().filter(hit).count() as f32 / trail.len().max(1) as f32
    }

    /// Whether the scans still show paint under most of this marking.
    fn supported(&self, memory: &Memory, field: &Field) -> bool {
        let trail = self.trail();
        let (mut seen, mut ink) = (0, 0.);
        for &p in &trail {
            if field.known(memory, p) { (seen, ink) = (seen + 1, ink + field.sample(p)); }
        }
        ink >= 0.4 * seen as f32
    }

    /// The same marking within what a scan can measure. Keep the old one.
    fn agrees(&self, new: &Self) -> bool {
        match (self, new) {
            (Mark::Zebra(a), Mark::Zebra(b)) => {
                let swap = a.axis.dot(b.axis) < 0.;
                let [s, e] = b.ends();
                let [s, e] = if swap { [e, s] } else { [s, e] };
                let [p, q] = a.ends();
                a.count == b.count && s.distance(p) < 0.12 && e.distance(q) < 0.12 && (a.half.length() - b.half.length()).abs() < 0.12
            }
            (Mark::Yield(a), Mark::Yield(b)) => a.base.distance(b.base) < 0.15 && a.tip.distance(b.tip) < 0.25 && (a.width - b.width).abs() < 0.2,
            (Mark::Teeth(a), Mark::Teeth(b)) => {
                let swap = a.axis.dot(b.axis) < 0.;
                let (s, e) = if swap { (b.end(), b.first) } else { (b.first, b.end()) };
                a.count == b.count && a.tip.dot(b.tip) > 0. && s.distance(a.first) < 0.15 && e.distance(a.end()) < 0.15
            }
            (Mark::Line(a, x), Mark::Line(b, y)) => {
                let ends = |l: &Line| -> Vec<[Vec2; 2]> { l.ink.iter().map(|i| i.map(|s| l.at(s))).collect() };
                let (p, mut q) = (ends(a), ends(b));
                if p.len() != q.len() || x.reported != y.reported || a.double != b.double || (a.width - b.width).abs() > 0.08 { return false; }
                if p[0][0].distance(q[0][0]) > p[0][0].distance(q[q.len() - 1][1]) {
                    q.reverse();
                    q.iter_mut().for_each(|e| e.reverse());
                }
                p.iter().zip(&q).all(|(p, q)| p[0].distance(q[0]) < 0.12 && p[1].distance(q[1]) < 0.12)
                    && new.trail().iter().all(|&t| a.distance(t) < 0.12)
            }
            (Mark::Shape(a), Mark::Shape(b)) => a.centre.distance(b.centre) < 0.08 && (a.area / b.area - 1.).abs() < 0.08,
            _ => false,
        }
    }
}

/// How lopsided the shapes in a row are, positive when they narrow towards
/// the side of `line.dir().perp()`. Triangles have four times the paint along
/// one edge, blocks and dashes the same along both. Only what reaches half
/// the row's peak counts: a faint smear on one side means nothing.
fn taper(field: &Field, line: &Line) -> f32 {
    const FINE: f32 = CELL * 0.5;
    let mut rows = [0usize; 65];
    for &[a, b] in &line.ink {
        let n = ((b - a + 0.3) / FINE) as usize;
        for k in 0..=n {
            let s = a - 0.15 + k as f32 * FINE;
            let (p, side) = (line.at(s), line.dir(s).perp());
            for (i, count) in rows.iter_mut().enumerate() {
                *count += usize::from(field.sample(p + side * ((i as f32 - 32.) * FINE)) > 0.5 * line.clear);
            }
        }
    }
    let least = line.ink.len();
    let (Some(lo), Some(hi)) = (rows.iter().position(|&n| n > least), rows.iter().rposition(|&n| n > least)) else { return 0. };
    let edge = ((hi - lo) as f32 * 0.4) as usize;
    let sum = |rows: &[usize]| rows.iter().sum::<usize>() as f32;
    let (low, high) = (sum(&rows[lo..=lo + edge]), sum(&rows[hi - edge..=hi]));
    (low - high) / (low + high).max(1.)
}

/// Wide paint across a lane: teeth where the scans separate them, or where
/// a give-way triangle on the road points away from the band. Otherwise a
/// stop line.
fn teeth(field: &Field, line: &Line, symbols: &[Yield]) -> Option<Teeth> {
    let (a, b) = (line.ink[0][0], line.ink[line.ink.len() - 1][1]);
    let (p, q) = (line.at(a), line.at(b));
    let axis = (q - p).normalize_or(Vec2::X);
    // The rows are straight. A wide curve is something else.
    if line.ink.iter().any(|&[a, b]| (line.at((a + b) * 0.5) - p).perp_dot(axis).abs() > 0.25) { return None; }
    let depth = line.width.clamp(0.45, 0.8);
    let row = |side: f32, first: f32, pitch: f32, base: f32, count| Teeth {
        first: p + axis * first - axis.perp() * (side * depth * 0.5), axis,
        tip: axis.perp() * (side * depth), base, pitch, count, clear: line.clear, band: [line.at(a), line.at(b)],
    };
    if line.ink.len() >= 3 {
        let mid = |i: usize| (line.ink[i][0] + line.ink[i][1]) * 0.5;
        let n = line.ink.len();
        let pitch = (mid(n - 1) - mid(0)) / (n - 1) as f32;
        let even = (1..n).all(|i| (mid(i) - mid(i - 1) - pitch).abs() < 0.12 * pitch);
        let narrowing = taper(field, line);
        if even && (0.45..=1.3).contains(&pitch) && line.width > 0.4 && narrowing.abs() > 0.2 {
            // The line runs up the middle, where a triangle has half its base.
            let dash = line.ink[0][1] - line.ink[0][0];
            return Some(row(narrowing.signum(), mid(0) - a, pitch, (dash * 1.2).clamp(0.3, 0.9 * pitch), n));
        }
    }
    // The scans merged them into one band. Measure it where it keeps its width.
    let longest = |a: &&[f32; 2], b: &&[f32; 2]| (a[1] - a[0]).total_cmp(&(b[1] - b[0]));
    let &[a, b] = line.ink.iter().max_by(longest)?;
    let band = [line.at(a), line.at(b)];
    let p = line.at(line.full[0].max(a));
    let length = p.distance(line.at(line.full[1].min(b)));
    if length < 1.4 { return None; }
    let row = |side: f32, first: f32, pitch: f32, base: f32, count| Teeth {
        first: p + axis * first - axis.perp() * (side * depth * 0.5), band, ..row(side, 0., pitch, base, count)
    };
    let side = symbols.iter().find_map(|s| {
        let point = (s.tip - s.base).normalize_or(Vec2::X);
        let (d, u) = ((s.base - p).perp_dot(axis), (s.base - p).dot(axis));
        let facing = point.perp_dot(axis) * d.signum();
        (facing > 0.64 && (0.3..=9.).contains(&d.abs()) && (-0.5..length + 0.5).contains(&u)).then(|| -d.signum())
    })?;
    let gap = TOOTH_PITCH - TOOTH;
    let count = ((length + gap) / TOOTH_PITCH).round().max(2.);
    let pitch = (length + gap) / count;
    let base = pitch * TOOTH / TOOTH_PITCH;
    Some(row(side, base * 0.5, pitch, base, count as usize))
}

/// Outline of a patch where the ink crosses one half.
fn outline(field: &Field, cells: &[usize]) -> Vec<Vec<Vec2>> {
    use std::collections::{BTreeMap, BTreeSet};
    let w = field.w;
    let squares: BTreeSet<usize> = cells.iter().flat_map(|&i| [i, i - 1, i - w, i - w - 1]).collect();
    let on = |i: usize| field.ink[i] > 0.5;
    // Each crossed cell edge, by its lower corner and direction.
    let cut = |a: usize, b: usize| {
        let (p, q) = (field.ink[a], field.ink[b]);
        field.point(a).lerp(field.point(b), (0.5 - p) / (q - p))
    };
    let mut next: BTreeMap<(usize, usize), (usize, usize)> = BTreeMap::new();
    for i in squares {
        let c = [i, i + 1, i + w + 1, i + w];
        let edges: Vec<_> = (0..4).filter(|&k| on(c[k]) != on(c[(k + 1) % 4])).collect();
        let key = |k: usize| (c[k].min(c[(k + 1) % 4]), c[k].max(c[(k + 1) % 4]));
        // Walk with the ink on one side. Saddles keep their corners apart.
        for &k in &edges {
            if on(c[k]) { continue; }
            let out = (1..4).map(|d| (k + d) % 4).find(|o| edges.contains(o)).unwrap_or(k);
            next.insert(key(k), key(out));
        }
    }
    let mut rings = vec![];
    while let Some((&start, _)) = next.iter().next() {
        let (mut ring, mut at) = (vec![], start);
        while let Some(to) = next.remove(&at) {
            ring.push(cut(at.0, at.1));
            at = to;
        }
        if at == start && ring.len() >= 6 { rings.push(simplify(&ring)); }
    }
    rings.retain(|r| r.len() >= 3);
    rings
}

/// Douglas and Peucker on a closed ring, 1.5 cm.
fn simplify(ring: &[Vec2]) -> Vec<Vec2> {
    let far = (0..ring.len()).max_by(|&a, &b| ring[a].distance(ring[0]).total_cmp(&ring[b].distance(ring[0]))).unwrap_or(0);
    let mut keep = vec![false; ring.len() + 1];
    (keep[0], keep[far]) = (true, true);
    let mut work = vec![(0, far), (far, ring.len())];
    while let Some((a, b)) = work.pop() {
        let (p, q) = (ring[a], ring[b % ring.len()]);
        let dir = (q - p).normalize_or(Vec2::X);
        let Some((i, d)) = (a + 1..b).map(|i| (i, (ring[i] - p).perp_dot(dir).abs())).max_by(|x, y| x.1.total_cmp(&y.1)) else { continue };
        if d > 0.015 {
            keep[i] = true;
            work.extend([(a, i), (i, b)]);
        }
    }
    ring.iter().zip(&keep).filter(|(_, &k)| k).map(|(&p, _)| p).collect()
}

fn ring_area(ring: &[Vec2]) -> f32 {
    (0..ring.len()).map(|i| ring[i].perp_dot(ring[(i + 1) % ring.len()])).sum::<f32>() * 0.5
}

/// The area of a patch over that of an ellipse with the same spread.
fn filled(points: impl Iterator<Item = Vec2> + Clone) -> f32 {
    let n = points.clone().count() as f32;
    let middle = points.clone().sum::<Vec2>() / n;
    let [xx, yy, xy] = points.map(|p| p - middle).fold([0.; 3], |[a, b, c], d| [a + d.x * d.x, b + d.y * d.y, c + d.x * d.y]).map(|v| v / n);
    n * CELL * CELL / (4. * std::f32::consts::PI * (xx * yy - xy * xy).max(1e-9).sqrt())
}

fn shape(field: &Field, cells: &[usize]) -> Option<Shape> {
    let strong = cells.iter().filter(|&&i| field.ink[i] > 0.5).count();
    let sure = cells.iter().filter(|&&i| field.ink[i] > 0.75).count();
    let area = strong as f32 * CELL * CELL;
    // Text and half-seen symbols smear out. Leave them out.
    if area < 0.12 || sure * 2 < cells.len() { return None; }
    if filled(cells.iter().filter(|&&i| field.ink[i] > 0.5).map(|&i| field.point(i))) > OVAL { return None; }
    let rings = outline(field, cells);
    let size = rings.iter().map(|r| ring_area(r).abs()).fold(0., f32::max);
    if size < 0.1 { return None; }
    let centre = cells.iter().map(|&i| field.point(i)).sum::<Vec2>() / cells.len() as f32;
    Some(Shape { rings, centre, area, clear: sure as f32 / cells.len() as f32 })
}

fn recognise(memory: &Memory, field: &Field, held: &[Held]) -> Vec<Mark> {
    if field.ink.is_empty() { return vec![]; }
    let mut out = vec![];
    let zebras: Vec<_> = memory.crossings.zebras().map(|z| z.complete(field)).collect();
    let mut field = field.clone();
    let settled = held.iter().filter(|h| h.hits >= SETTLED);
    let known = settled.clone().filter_map(|h| if let Mark::Zebra(z) = &h.mark { Some(*z) } else { None });
    for z in known.chain(memory.crossings.suspected()).chain(zebras.iter().copied()) {
        let r = Vec2::splat(z.reach());
        field.clear(z.centre() - r, z.centre() + r, |p| z.covers(p, 0.12));
    }
    out.extend(zebras.into_iter().map(Mark::Zebra));
    let all = patches(&field);
    let mut symbols = vec![];
    let mut rest = vec![];
    for cells in &all {
        if let Some(y) = Yield::fit(&field, cells) {
            symbols.push(y);
        } else {
            rest.push(cells);
        }
    }
    // A settled triangle keeps its paint even when a scan blurs it.
    let own: Vec<_> = settled.filter_map(|h| if let Mark::Yield(y) = &h.mark { Some(*y) } else { None }).collect();
    rest.retain(|cells| {
        let taken = cells.iter().filter(|&&i| own.iter().any(|y| y.covers(field.point(i), 0.2))).count();
        taken * 2 < cells.len()
    });
    symbols.extend(own.iter().filter(|y| symbols.iter().all(|s| s.base.distance(y.base) > 1.5)).copied().collect::<Vec<_>>());
    let mut found = lines(&field, &rest);
    // Dots alone are speckles, and a broad smear is text seen from afar.
    found.retain(|l| {
        let longest = l.ink.iter().map(|[a, b]| b - a).fold(0., f32::max);
        l.clear > if l.width > 0.4 { 0.7 } else { 0.55 } && l.width < 0.85
            && (l.ink.len() > 2 || longest > 0.8f32.max(2.5 * l.width))
            && (l.width < 0.4 || l.ink.len() > 1 || l.full[1] - l.full[0] > EVEN * l.width)
    });
    let broken: Vec<_> = found.iter().filter(|l| l.ink.len() > 2).cloned().collect();
    // What the lines leave unexplained is a symbol, or nothing.
    let mut explained = vec![false; field.ink.len()];
    for l in &found { l.cover(&field, l.width * 0.5 + 0.12, &mut explained); }
    for cells in &rest {
        let odd = cells.iter().filter(|&&i| field.ink[i] > 0.5 && !explained[i]).count();
        if odd * 6 < cells.len() || (odd as f32) * CELL * CELL < 0.1 { continue; }
        let (lo, hi) = cells.iter().fold((Vec2::MAX, Vec2::MIN), |(a, b), &i| (a.min(field.point(i)), b.max(field.point(i))));
        if (hi - lo).length() > 8. { continue; }
        // Where two broken lines meet, their dashes touch. That is no symbol.
        let along = cells.iter().filter(|&&i| broken.iter().any(|b| b.leads_to(field.point(i), 0.3))).count();
        if along * 3 > cells.len() { continue; }
        if let Some(s) = shape(&field, cells) {
            let inside = |p: Vec2| field.index(p).is_some_and(|i| cells.contains(&i));
            found.retain(|l| {
                let trail = Mark::Line(l.clone(), Hue::default()).trail();
                trail.iter().filter(|&&p| inside(p)).count() * 10 < trail.len() * 7
            });
            out.push(Mark::Shape(s));
        }
    }
    for l in found {
        match teeth(&field, &l, &own).filter(|_| l.width > BAND) {
            Some(t) => out.push(Mark::Teeth(t)),
            None => {
                let hue = Hue { reported: memory.yellow(&l.path), cycle_lane: false };
                out.push(Mark::Line(l, hue));
            }
        }
    }
    out.extend(symbols.into_iter().map(Mark::Yield));
    out
}

struct Held {
    mark: Mark,
    hits: u32,
    /// Observations in a row that disagree in the same way.
    against: Option<(Mark, u32)>,
    missed: u32,
    view: f32,
    /// Kerb rasters that place a cycle lane beside the line, and all of them.
    kerbs: [u32; 2],
}

/// The markings on display.
#[derive(Default)]
pub struct Marks {
    held: Vec<Held>,
    pub revision: u64,
}

/// Observations before a marking shows, and before it resists change.
const SHOWN: u32 = 2;
const SETTLED: u32 = 4;

impl Marks {
    pub fn after(revision: u64) -> Self {
        Self { revision, ..Self::default() }
    }

    pub fn shown(&self) -> impl Iterator<Item = &Mark> {
        self.held.iter().filter(|h| h.hits >= SHOWN).map(|h| &h.mark)
    }

    /// A cycle lane is a broken line with a narrow strip of road before the
    /// kerb. An edge line is solid.
    /// Most rasters must agree: parked cars and driveways fake such strips.
    fn cycle_lanes(&mut self, (area, place): (Vec<u8>, Place)) {
        let to_raster = place.inverse();
        let (mut pieces, mut owner) = (vec![], vec![]);
        for (i, h) in self.held.iter().enumerate() {
            let Mark::Line(l, _) = &h.mark else { continue };
            for &[a, b] in &l.ink {
                let n = ((b - a) / 0.5).ceil().max(1.) as usize;
                for k in 0..n {
                    let [p, q] = [k, k + 1].map(|k| to_raster.point(l.at(a + (b - a) * k as f32 / n as f32)).as_dvec2());
                    let d = (q - p).normalize_or_zero();
                    let style = Segment { x: p.x, z: p.y, dx: d.x, dz: d.y, length: p.distance(q), width: 0.13, dash: 0., gap: 0., yellow: false };
                    pieces.push(style);
                    owner.push(i);
                }
            }
        }
        let flags = cycle_lanes(&pieces, &area, None);
        for (i, h) in self.held.iter_mut().enumerate() {
            let own = || owner.iter().zip(&flags).filter(|(&o, _)| o == i);
            let (all, yes) = (own().count(), own().filter(|(_, &f)| f != 0).count());
            let Mark::Line(line, hue) = &mut h.mark else { continue };
            if all == 0 { continue; }
            h.kerbs = [h.kerbs[0] + u32::from(yes * 2 > all), h.kerbs[1] + 1];
            hue.cycle_lane = h.kerbs[0] >= 3 && h.kerbs[0] * 5 > h.kerbs[1] * 3 && line.ink.iter().all(|[a, b]| b - a < DASH);
        }
    }

    pub fn update(&mut self, memory: &mut Memory) {
        let before: Vec<Mark> = self.shown().cloned().collect();
        let field = memory.field();
        let mut new = recognise(memory, &field, &self.held);
        // The strongest claims first.
        new.sort_by(|a, b| b.strength().total_cmp(&a.strength()));
        let mut met = vec![false; self.held.len()];
        for mark in new.clone() {
            let best = (0..met.len()).map(|i| {
                let h = &self.held[i].mark;
                (i, mark.within(h).max(h.within(&mark)))
            }).max_by(|a, b| a.1.total_cmp(&b.1)).filter(|b| b.1 > 0.5);
            let Some((i, _)) = best else {
                let view = mark.view(memory, &field);
                // The scans have voted on a crossing already.
                let hits = if matches!(mark, Mark::Zebra(_)) { SHOWN } else { 1 };
                self.held.push(Held { mark, hits, against: None, missed: 0, view, kerbs: [0; 2] });
                continue;
            };
            // Another part of a line that hasn't given way yet.
            if std::mem::replace(&mut met[i], true) { continue; }
            let h = &mut self.held[i];
            h.hits += 1;
            h.missed = 0;
            // Blurred teeth still look like a band. That is no news.
            let known = matches!((&h.mark, &mark), (Mark::Teeth(_), Mark::Line(..)));
            if known || h.mark.agrees(&mark) {
                h.against = None;
                continue;
            }
            // A clearer look, or more of the marking, may correct it.
            let same = std::mem::discriminant(&h.mark) == std::mem::discriminant(&mark);
            let view = mark.view(memory, &field);
            let count = match &h.against {
                Some((m, n)) if m.resembles(&mark) => n + 1,
                _ => 1,
            };
            let (old, now) = (h.mark.strength(), mark.strength());
            // Dashes that a closer scan resolves were never a solid line.
            let resolved = matches!((&h.mark, &mark), (Mark::Line(a, _), Mark::Line(b, _)) if a.ink.len() < 3 && b.ink.len() > 2);
            // From afar a line can lie half a metre off.
            let clearer = view > 1.25 * h.view;
            let lost = h.mark.lost(&new, &field, if clearer { 0.7 } else { 0.35 });
            // The whole of what was known in part needs no second opinion.
            let whole = same && !lost && view >= h.view && now > 1.3 * old && h.mark.within(&mark) > 0.9;
            let needed = if whole { 1 }
                else if h.hits < SETTLED || !same || clearer && !lost { 2 }
                else if mark.figure() && now < old || lost { u32::MAX }
                else if resolved || now > 1.05 * old { 3 }
                else { 6 };
            if count < needed {
                h.against = Some((mark, count));
                continue;
            }
            if !same { h.kerbs = [0; 2]; }
            (h.mark, h.against, h.view) = (mark, None, view);
        }
        for (i, met) in met.into_iter().enumerate() {
            if !met { self.held[i].missed += 1; }
        }
        // A marking leaves when the scans show bare road there, when it was
        // never more than a guess, or when a larger one includes it.
        let inside: Vec<bool> = (0..self.held.len()).map(|i| {
            let a = &self.held[i];
            self.held.iter().enumerate().any(|(j, b)| {
                let (p, q) = (a.mark.within(&b.mark), b.mark.within(&a.mark));
                j != i && b.hits >= SHOWN && (a.mark.under(&b.mark) > 0.6 || p > 0.6 && (a.rank(), p, j) < (b.rank(), q, i))
            })
        }).collect();
        // So does one that the scans keep reading as something else.
        let replaced: Vec<bool> = self.held.iter().map(|a| {
            let trail = a.mark.trail();
            let other = |p: &&Vec2| self.held.iter().any(|b| b.missed == 0 && b.hits >= SHOWN && b.mark.distance(**p) < 0.5);
            a.missed >= 3 && trail.iter().filter(other).count() * 5 > trail.len() * 4
        }).collect();
        let mut i = 0;
        self.held.retain(|h| {
            i += 1;
            !inside[i - 1] && !replaced[i - 1] && if h.hits < SETTLED { h.missed < 2 } else { h.missed < 3 || h.mark.supported(memory, &field) }
        });
        if let Some(kerb) = memory.kerb.take() { self.cycle_lanes(kerb); }
        if !self.shown().eq(before.iter()) { self.revision += 1; }
    }
}

impl Held {
    /// Teeth say more than a band. Otherwise the stronger marking stays.
    fn rank(&self) -> (bool, u32) {
        (matches!(self.mark, Mark::Teeth(_)), (self.mark.strength() * 1000.) as u32)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dashes_that_touch_where_two_lines_part_are_no_symbol() {
        // Metre dashes a metre apart. The next touches a dash that turns off.
        let shapes = |fork: Vec2| {
            let mut field = Field { from: [-100, -50], w: 200, h: 400, ..Field::default() };
            let dash = |p: Vec2, from: Vec2, to: Vec2| {
                let (d, q) = (to - from, p - from);
                q.distance(d * (q.dot(d) / d.length_squared()).clamp(0., 1.)) < 0.09
            };
            field.ink = (0..field.w * field.h).map(|i| field.point(i)).map(|p| {
                let line = (0..4).any(|n| dash(p, Vec2::Y * (n as f32 * 2.), Vec2::Y * (n as f32 * 2. + 1.)));
                f32::from(u8::from(line || [Vec2::Y, Vec2::from_angle(0.5)].iter().any(|&d| dash(p, fork, fork + d * 0.7))))
            }).collect();
            recognise(&Memory::default(), &field, &[]).iter().filter(|m| matches!(m, Mark::Shape(_))).count()
        };
        assert_eq!(shapes(Vec2::Y * 8.), 0);
        assert_eq!(shapes(Vec2::new(2., 5.)), 1, "beside the line it is one");
    }
}
