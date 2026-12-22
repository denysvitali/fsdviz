//! Lane markings from type 23 point groups: tangent-chain
//! fitting, dash clipping, line styles, scan-to-scan matching and the Swiss
//! cycle-lane inference. Styles and evidence: docs/signals.md.
use std::collections::HashMap;

use super::pose::Relative;
use super::terrain::{js_round, COL, COUNT, HEIGHT, ROW, SCALE, WIDTH};
use super::road_paint::PaintRules;
use crate::log::model::{BevPoint, BevPoints};

// A detection group can contain several interleaved lines. Use a local
// tangent fit, ignoring points that are across the road or at right angles.
#[derive(Clone, Copy)]
struct Point {
    x: f64,
    z: f64,
    dx: f64,
    dz: f64,
    px: f64,
    pz: f64,
    id: u32,
    next: Option<u32>,
    previous: Option<u32>,
}

const RADIUS: f64 = 2.8;
const NONE: u32 = u32::MAX;

/// JavaScript `Math.sign` (0 for ±0, unlike `f64::signum`).
pub(crate) fn js_sign(x: f64) -> f64 {
    if x > 0.0 {
        1.0
    } else if x < 0.0 {
        -1.0
    } else {
        x
    }
}

/// Cell keys are small and trusted: one multiplication spreads them well
/// enough, at a fraction of the default hash's cost.
#[derive(Clone, Copy, Default)]
pub(super) struct CellHasher(u64);

impl std::hash::Hasher for CellHasher {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.write_i64(i64::from(b));
        }
    }
    fn write_i64(&mut self, v: i64) {
        let h = (self.0 ^ v as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15);
        self.0 = h ^ (h >> 32);
    }
}

pub(super) type Cells<T> = HashMap<i64, T, std::hash::BuildHasherDefault<CellHasher>>;

fn key(x: f64, z: f64) -> i64 {
    (x / 3.0).floor() as i64 * 1024 + (z / 3.0).floor() as i64
}

/// Fits segments `[x, z, x2, z2]` (Three coordinates: x right, z back) along
/// chains of samples that select one another as neighbours. `points` are
/// one group's samples (forward/left cm, tangent mrad).
pub fn markings(points: &[BevPoint], mut segment: impl FnMut([f64; 4])) {
    let mut cells: Cells<Vec<u32>> = Cells::default();
    let mut samples: Vec<Point> = Vec::with_capacity(points.len());
    for (i, p) in points.iter().enumerate() {
        let (x, z) = (-(p.y as f64) / 100.0, -(p.x as f64) / 100.0);
        if x * x + z * z > 85.0 * 85.0 {
            continue;
        }
        let a = p.direction as f64 / 1000.0;
        let bucket = cells.entry(key(x, z)).or_default();
        // Bound work even on degenerate groups of colocated returns.
        if bucket.len() >= 48 {
            continue;
        }
        bucket.push(samples.len() as u32);
        samples.push(Point { x, z, dx: a.sin(), dz: a.cos(), px: x, pz: z, id: i as u32, next: None, previous: None });
    }
    for pi in 0..samples.len() {
        let p = samples[pi];
        let (mut forward, mut backward) = (f64::INFINITY, f64::INFINITY);
        let (mut narrow_forward, mut narrow_backward) = (f64::INFINITY, f64::INFINITY);
        let (mut next, mut previous) = (None, None);
        let (mut narrow_next, mut narrow_previous) = (None, None);
        let mut paired = false;
        // The tests below fail beyond 1.21 m: skip cells further off.
        let near = |v: f64| [((v - 1.21) / 3.0).floor() as i64, ((v + 1.21) / 3.0).floor() as i64];
        let ([left, right], [low, high]) = (near(p.x), near(p.z));
        for j in left..=right {
            for k in low..=high {
                let Some(cell) = cells.get(&(j * 1024 + k)) else { continue };
                for &qi in cell {
                    let q = &samples[qi as usize];
                    let (x, z) = (q.x - p.x, q.z - p.z);
                    let along = x * p.dx + z * p.dz;
                    if along.abs() >= 1.06 {
                        continue;
                    }
                    let across = x * p.dz - z * p.dx;
                    let alignment = p.dx * q.dx + p.dz * q.dz;
                    if alignment.abs() < 0.95 {
                        continue;
                    }
                    let tilt = (q.dx * p.dz - q.dz * p.dx) / (alignment + js_sign(alignment));
                    let residual = (across - along * tilt).abs();
                    if residual > 0.4 {
                        continue;
                    }
                    if along.abs() < 0.09 && residual > 0.2 {
                        paired = true;
                    }
                    if along.abs() <= 0.12 {
                        continue;
                    }
                    // Accept one-cell lateral quantization, but skip a missing
                    // row instead of jumping onto a known parallel stripe.
                    let score = along.abs() + residual;
                    if along > 0.0 && score < forward {
                        next = Some(qi);
                        forward = score;
                    } else if along < 0.0 && score < backward {
                        previous = Some(qi);
                        backward = score;
                    }
                    if residual < 0.12 {
                        if along > 0.0 && along < narrow_forward {
                            narrow_next = Some(qi);
                            narrow_forward = along;
                        } else if along < 0.0 && -along < narrow_backward {
                            narrow_previous = Some(qi);
                            narrow_backward = -along;
                        }
                    }
                }
            }
        }
        if paired {
            next = narrow_next.or(next);
            previous = narrow_previous.or(previous);
        }
        samples[pi].next = next;
        samples[pi].previous = previous;
    }

    // Smooth only along mutually connected samples. A second branch of a
    // fork or an adjacent stripe must never pull the fit sideways.
    let links = |q: &Point, other: u32| q.next == Some(other) || q.previous == Some(other);
    for pi in 0..samples.len() {
        let p = samples[pi];
        let (mut offset, mut weight) = (0.0, 1.0);
        for first in [p.previous, p.next] {
            let (mut q, mut last) = (first.unwrap_or(NONE), pi as u32);
            let mut i = 0;
            while i < 10 && q != NONE && q != pi as u32 {
                let s = &samples[q as usize];
                if !links(s, last) {
                    break;
                }
                let (x, z) = (s.x - p.x, s.z - p.z);
                let along = x * p.dx + z * p.dz;
                let alignment = p.dx * s.dx + p.dz * s.dz;
                if along.abs() >= RADIUS || alignment.abs() < 0.95 {
                    break;
                }
                // A chord on a bend follows the average of its two tangents.
                let tilt = (s.dx * p.dz - s.dz * p.dx) / (alignment + js_sign(alignment));
                let residual = x * p.dz - z * p.dx - along * tilt;
                if residual.abs() > 0.55 {
                    break;
                }
                let fade = 1.0 - (along * along) / (RADIUS * RADIUS);
                let w = fade * fade * (1.0 - residual * residual);
                weight += w;
                offset += w * residual;
                let next = if s.next == Some(last) { s.previous } else { s.next };
                last = q;
                q = next.unwrap_or(NONE);
                i += 1;
            }
        }
        let p = &mut samples[pi];
        p.px += p.dz * (offset / weight);
        p.pz -= p.dx * (offset / weight);
    }
    // Each end must choose the other. This collapses duplicate returns
    // without drawing short parallel spurs, even if tangent signs reverse.
    for pi in 0..samples.len() {
        let p = &samples[pi];
        for qi in [p.previous, p.next].into_iter().flatten() {
            let q = &samples[qi as usize];
            if p.id >= q.id || !links(q, pi as u32) {
                continue;
            }
            if Some(qi) == p.next {
                segment([p.px, p.pz, q.px, q.pz]);
            } else {
                segment([q.px, q.pz, p.px, p.pz]);
            }
        }
    }
}

/// Paint fraction `[u, v]` of the segment from `a` to `b` (positions along
/// the road) that lies on a dash. Paint covers `[k·period, k·period + dash)`
/// for every integer k. Each fitted segment is shorter than a dash or gap;
/// clipping to the exact boundary keeps the ends from jumping with the scan
/// rows. `None`: the segment lies in a gap.
pub fn dash_interval(a: f64, b: f64, dash: f64, gap: f64) -> Option<[f64; 2]> {
    let period = dash + gap;
    let (lo, hi) = (a.min(b), a.max(b));
    let mut start = (lo / period).floor() * period;
    let mut from = lo.max(start);
    let mut to = hi.min(start + dash);
    if to <= from {
        start += period;
        from = lo.max(start);
        to = hi.min(start + dash);
        if to <= from {
            return None;
        }
    }
    if from == lo && to == hi {
        return Some([0.0, 1.0]);
    }
    let (u, v) = ((from - a) / (b - a), (to - a) / (b - a));
    Some(if u < v { [u, v] } else { [v, u] })
}

/// Dash, gap and width in metres; a dash of 0 is a solid stroke.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Style {
    pub dash: f64,
    pub gap: f64,
    pub width: f64,
}

/// The inferred style of a point group class; `None` for groups that don't
/// seed lane lines (13, 14: crosswalk boundaries). Group 10 uses the common
/// 1:2 rhythm (3 m and 6 m measured on Swiss centre lines; German towns use
/// the same); group 11 occurs on short merge/exit dividers.
pub fn line_style(kind: u8) -> Option<Style> {
    match kind {
        10 => Some(Style { dash: 3.0, gap: 6.0, width: 0.13 }),
        11 => Some(Style { dash: 1.5, gap: 1.5, width: 0.2 }),
        12 | 16 | 19 | 20 => Some(Style { dash: 0.0, gap: 0.0, width: 0.13 }),
        _ => None,
    }
}

/// Swiss cycle lanes: a broken yellow line (≈1–2.4 m paint, 3–4 m gap on
/// SWISSIMAGE along one drive).
pub const CYCLE_LINE: Style = Style { dash: 1.5, gap: 3.0, width: 0.12 };

/// One fitted marking segment in the scan's car frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    pub x: f64,
    pub z: f64,
    pub dx: f64,
    pub dz: f64,
    pub length: f64,
    pub width: f64,
    pub dash: f64,
    pub gap: f64,
    /// APE's colour class (field 2 == 2).
    pub yellow: bool,
}

impl Line {
    fn mid(&self) -> (f64, f64) {
        (self.x + self.dx * self.length * 0.5, self.z + self.dz * self.length * 0.5)
    }
}

/// Lines of the given point groups `(class, colour, points)`.
pub fn trace_lines<'a>(groups: impl IntoIterator<Item = (u8, u8, &'a [BevPoint])>) -> Vec<Line> {
    let mut lines = vec![];
    for (kind, color, points) in groups {
        let Some(style) = line_style(kind) else { continue };
        markings(points, |[x, z, x2, z2]| {
            let length = (x2 - x).hypot(z2 - z);
            if length < 0.01 {
                return;
            }
            let (dx, dz) = ((x2 - x) / length, (z2 - z) / length);
            lines.push(Line { x, z, dx, dz, length, width: style.width, dash: style.dash, gap: style.gap, yellow: color == 2 });
        });
    }
    lines
}

/// [`trace_lines`] of type 23 packet `i`.
pub fn trace_packet(bev: &BevPoints, i: usize) -> Vec<Line> {
    trace_lines(bev.packets.items(i).iter().map(|g| (g.kind, g.color, bev.points(g))))
}

fn cell(x: f64, z: f64) -> i64 {
    x.floor() as i64 * 1024 + z.floor() as i64
}

/// Another scan's lines registered in the selected scan's frame. Moves the
/// selected stripe sideways toward a matching stripe instead of drawing two
/// ghosts; uses the unbroken centreline so dash gaps stay empty.
pub struct LineMatch {
    grid: Cells<Vec<Line>>,
    /// Widest lateral offset matched, metres (grid cells are 1 m, so ≤ 1).
    reach: f64,
    /// Match across APE's white/yellow classes (all paint drawn white).
    any_colour: bool,
}

/// Neighbouring scans of one pair: only small offsets are the same stripe.
const PAIR_REACH: f64 = 0.34;
/// Front and rear pairs are registered 24–48 m apart, so odometry and
/// perception differ more. Distinct stripes are rarely this close.
pub const SEAM_REACH: f64 = 0.9;
const TAPER: f64 = 0.18;

impl LineMatch {
    /// `lines` from the other scan; `transform` maps them into this frame.
    pub fn new(lines: &[Line], transform: Relative) -> Self {
        let Relative { c, s, dx, dz } = transform;
        let mut grid = Cells::<Vec<Line>>::default();
        for p in lines {
            let line = Line {
                x: p.x * c + p.z * s + dx,
                z: p.z * c - p.x * s + dz,
                dx: p.dx * c + p.dz * s,
                dz: p.dz * c - p.dx * s,
                ..*p
            };
            let (mx, mz) = line.mid();
            let bucket = grid.entry(cell(mx, mz)).or_default();
            if bucket.len() < 48 {
                bucket.push(line);
            }
        }
        Self { grid, reach: PAIR_REACH, any_colour: false }
    }

    /// Match up to `reach` metres sideways (clamped to the 1 m grid).
    pub fn reach(self, reach: f64) -> Self {
        Self { reach: reach.clamp(0.0, 1.0), ..self }
    }

    /// Ignore APE's colour class when the paint is drawn in one colour.
    pub fn any_colour(self, any: bool) -> Self {
        Self { any_colour: any, ..self }
    }

    /// Lateral shift (along the line's normal `(dz, −dx)`) at `along` metres.
    /// An exact match has zero shift. A missing stripe has no correction.
    pub fn correction(&self, line: &Line, along: f64) -> Option<f64> {
        self.correction_at([line.x + along * line.dx, line.z + along * line.dz], [line.dx, line.dz], line.yellow)
    }

    /// The same at point `p` of a stripe heading `dir` (unit vector).
    pub fn correction_at(&self, p: [f64; 2], dir: [f64; 2], yellow: bool) -> Option<f64> {
        let ([x, z], [lx, lz]) = (p, dir);
        let key = cell(x, z);
        let (mut offset, mut best) = (0.0, self.reach);
        for i in -1..=1 {
            for j in -1..=1 {
                let Some(bucket) = self.grid.get(&(key + i * 1024 + j)) else { continue };
                for q in bucket {
                    let dot = q.dx * lx + q.dz * lz;
                    if (!self.any_colour && yellow != q.yellow) || dot.abs() < 0.96 {
                        continue;
                    }
                    // Intersect the local normal with the neighbouring segment.
                    let u = ((x - q.x) * lx + (z - q.z) * lz) / dot;
                    if !(-0.02..=q.length + 0.02).contains(&u) {
                        continue;
                    }
                    let d = (q.x + u * q.dx - x) * lz - (q.z + u * q.dz - z) * lx;
                    if d.abs() < best {
                        offset = d;
                        best = d.abs();
                    }
                }
            }
        }
        // Taper the last 18 cm where neighbouring scans diverge at a fork.
        let t = ((self.reach - best) / TAPER.min(self.reach)).min(1.0);
        (best < self.reach).then_some(offset * t * t * (3.0 - 2.0 * t))
    }
}

/// Per stroke end, the lateral shift (along its normal) that puts it on the
/// matching stripe of `other`: joins two slots' paint at a seam.
pub fn seams(strokes: &[Stroke], other: &LineMatch) -> Vec<[Option<f64>; 2]> {
    strokes
        .iter()
        .map(|s| {
            let yellow = s.paint != Paint::White;
            [0, 1].map(|end| {
                let n = s.normals[end];
                let len = n[0].hypot(n[1]);
                (len > 1e-9).then(|| other.correction_at([s.a, s.b][end], [-n[1] / len, n[0] / len], yellow)).flatten()
            })
        })
        .collect()
}

/// Swiss cycle lanes, one flag per line (1: a cycle lane). APE's colour and
/// style classes miss them (the broken yellow line reads as solid white), so
/// infer them from the road: a line with 0.9–2.6 m of drivable surface
/// outside it, then the kerb in channel 107 (`area`, ≥ 120 beyond the paved
/// edge), and no other line in between, or the mirror image of such a line
/// across the centre line. `to_raster` maps line coordinates into the
/// scan raster's frame (identity when the lines are the scan's own).
pub fn cycle_lanes(lines: &[Line], area: &[u8], to_raster: Option<Relative>) -> Vec<u8> {
    infer_cycle_lanes(lines, area, to_raster, false)
}

/// Fitted replay bands vote along the visible line, so a borderline
/// width can be checked against a cycle lane on the opposite side.
pub(super) fn fitted_cycle_lanes(lines: &[Line], area: &[u8]) -> Vec<u8> {
    infer_cycle_lanes(lines, area, None, true)
}

fn infer_cycle_lanes(lines: &[Line], area: &[u8], to_raster: Option<Relative>, fitted: bool) -> Vec<u8> {
    let mut flags = vec![0u8; lines.len()];
    if area.len() < COUNT {
        return flags;
    }
    let t = to_raster.unwrap_or_default();
    let beyond = |x: f64, z: f64| -> Option<bool> {
        let (rx, rz) = (x * t.c + z * t.s + t.dx, z * t.c - x * t.s + t.dz);
        let u = js_round(COL + rx * SCALE);
        let v = js_round(ROW + rz * SCALE);
        if u < 0.0 || u >= WIDTH as f64 || v < 0.0 || v >= HEIGHT as f64 {
            return None;
        }
        Some(area[v as usize * WIDTH + u as usize] >= 120)
    };
    let mut grid: Cells<Vec<usize>> = Cells::default();
    for (i, l) in lines.iter().enumerate() {
        let (mx, mz) = l.mid();
        let bucket = grid.entry(cell(mx, mz)).or_default();
        if bucket.len() < 48 {
            bucket.push(i);
        }
    }
    // Kerb distance beyond each line whose outside strip holds no other line.
    let mut kerbs = vec![f32::NAN; lines.len()];
    'lines: for (i, l) in lines.iter().enumerate() {
        if l.length < 0.05 {
            continue;
        }
        let (mx, mz) = l.mid();
        // Outward: the side of the line away from the observing car.
        let (mut nx, mut nz) = (l.dz, -l.dx);
        if nx * mx + nz * mz < 0.0 {
            (nx, nz) = (-nx, -nz);
        }
        let mut kerb = None;
        let mut d = 0.33;
        while d <= 4.0 {
            let Some(near) = beyond(mx + nx * d, mz + nz * d) else { continue 'lines };
            if near && beyond(mx + nx * (d + 0.33), mz + nz * (d + 0.33)) == Some(true) {
                kerb = Some(d);
                break;
            }
            d += 0.33;
        }
        let Some(kerb) = kerb.filter(|&k| k >= 0.9 || (fitted && k >= 0.9 - 1. / SCALE)) else { continue };
        // Another longitudinal line inside the strip means a lane, not a bike lane.
        let base = cell(mx + nx * 1.2, mz + nz * 1.2);
        for a in -2..=2 {
            for b in -2..=2 {
                for &j in grid.get(&(base + a * 1024 + b)).into_iter().flatten() {
                    let q = &lines[j];
                    if j == i || (q.dx * l.dx + q.dz * l.dz).abs() < 0.9 {
                        continue;
                    }
                    let (qx, qz) = q.mid();
                    let across = (qx - mx) * nx + (qz - mz) * nz;
                    let along = ((qx - mx) * l.dx + (qz - mz) * l.dz).abs();
                    if along < 2.0 && across > 0.4 && across < kerb - 0.2 {
                        continue 'lines;
                    }
                }
            }
        }
        kerbs[i] = kerb as f32;
        if (0.9..=2.6).contains(&kerb) {
            flags[i] = 1;
        }
    }
    // The far side's strip can read as wide as a traffic lane in channel 107.
    // Accept it when it mirrors a cycle lane on the car's side about the
    // centre line: same lane width (±0.5 m) at the same distance ahead.
    let near: Vec<(&Line, (f64, f64))> =
        lines.iter().zip(&flags).filter(|(_, &f)| f != 0).map(|(l, _)| (l, l.mid())).collect();
    if near.is_empty() {
        return flags;
    }
    for (i, l) in lines.iter().enumerate() {
        // NaN (no kerb found) fails too.
        if flags[i] != 0 || kerbs[i].is_nan() || kerbs[i] as f64 > 3.8 {
            continue;
        }
        let (lx, lz) = l.mid();
        let mut centre: Option<f64> = None;
        for q in lines {
            let (qx, qz) = q.mid();
            if (qz - lz).abs() > 3.0 || (q.dx * l.dx + q.dz * l.dz).abs() < 0.9 {
                continue;
            }
            if js_sign(qx) != js_sign(lx) || qx.abs() > lx.abs() - 2.0 {
                continue;
            }
            if centre.is_none_or(|c| qx.abs() > c.abs()) {
                centre = Some(qx);
            }
        }
        let Some(axis) = centre else {
            // A two-way street may have no centre line. Allow one cell
            // of uncertainty on the far kerb only opposite a measured
            // cycle lane, with room for two traffic lanes between them.
            if fitted && lx.abs() >= 3. && l.dz.abs() > 0.9 && kerbs[i] as f64 <= 2.6 + 1. / SCALE
                && near.iter().any(|(f, (fx, fz))| {
                    (fz - lz).abs() < 2. && fx * lx < 0. && fx.abs() <= 2.5
                        && (4.5..=6.5).contains(&(fx - lx).abs())
                        && (f.dx * l.dx + f.dz * l.dz).abs() > 0.95
                }) {
                flags[i] = 1;
            }
            continue;
        };
        if kerbs[i] < 0.9 { continue; }
        let lane = (lx - axis).abs();
        if near.iter().any(|(f, (fx, fz))| {
            (fz - lz).abs() < 6.0
                && js_sign(*fx) != js_sign(lx)
                && (f.dx * l.dx + f.dz * l.dz).abs() > 0.9
                && ((fx - axis).abs() - lane).abs() < 0.5
        }) {
            flags[i] = 1;
        }
    }
    flags
}

/// Paint colour of a stroke or crossing stripe.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Paint {
    White,
    Yellow,
    /// Swiss crossing yellow (slightly paler than line yellow).
    CrossingYellow,
}

impl Paint {
    /// sRGB hex as in scene.ts.
    pub fn hex(self) -> u32 {
        match self {
            Paint::White => 0xe3e1d9,
            Paint::Yellow => 0xf1be42,
            Paint::CrossingYellow => 0xe2b854,
        }
    }
}

/// One drawable paint quad (scene.ts `paintLayer`): from `a` to `b` in the
/// scan's car frame, `width` across the unit normal `normal`. The matched
/// other scan shifts each end by `shift[k]` metres along `normal`; the
/// renderer scales the shift by the blend weight toward that scan.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stroke {
    pub a: [f64; 2],
    pub b: [f64; 2],
    pub normals: [[f64; 2]; 2],
    pub width: f64,
    pub paint: Paint,
    pub shift: [f64; 2],
    /// Per end, the opacity lost by the time the blend switches scans: 1
    /// when the neighbouring scan doesn't show this line.
    pub fade: [f64; 2],
    pub alpha: [f64; 2],
}

impl Stroke {
    /// Corners a-left, a-right, b-left, b-right at blend weight `w`
    /// (triangles 0-1-2, 2-1-3).
    pub fn corners(&self, w: f64) -> [[f64; 2]; 4] {
        std::array::from_fn(|k| {
            let end = k / 2;
            let p = [self.a, self.b][end];
            let cross = if k % 2 == 0 { 0.5 } else { -0.5 } * self.width;
            [0, 1].map(|i| p[i] + self.normals[end][i] * (cross + self.shift[end] * w))
        })
    }
}

/// Paint strokes for the lines of one scan: dash clipping (phased by world
/// position, `meters` = distance driven at the frame's origin), cycle-lane
/// restyling, country colours and the lateral match toward the other scan.
pub fn strokes(lines: &[Line], cycle: Option<&[u8]>, rules: PaintRules, motorway: bool, meters: f64, matcher: Option<&LineMatch>, live: bool) -> Vec<Stroke> {
    let mut out: Vec<Stroke> = Vec::with_capacity(lines.len());
    let mut joins = HashMap::<[i32; 2], (usize, usize)>::new();
    for (i, line) in lines.iter().enumerate() {
        let bike = !motorway && cycle.and_then(|c| c.get(i)) == Some(&1);
        let Line { x, z, dx, dz, length, .. } = *line;
        let style = if motorway && line.dash == 3.0 && line.gap == 6.0 {
            Style { dash: 6.0, gap: 12.0, width: 0.15 }
        } else if bike {
            CYCLE_LINE
        } else {
            Style { dash: line.dash, gap: line.gap, width: line.width }
        };
        let (mut start, mut end) = (-0.015, length + 0.015);
        if style.dash != 0.0 {
            let interval = if dx.abs() > dz.abs() {
                dash_interval(x, x + dx * length, style.dash, style.gap)
            } else {
                dash_interval(z - meters, z + dz * length - meters, style.dash, style.gap)
            };
            let Some([u, v]) = interval else { continue };
            if u > 0.0 {
                start = u * length;
            }
            if v < 1.0 {
                end = v * length;
            }
        }
        let matches = [start, end].map(|d| matcher.and_then(|m| m.correction(line, d)));
        let fade = live && matcher.is_some() && matches == [None, None];
        let normal = [dz, -dx];
        let mut normals = [normal; 2];
        if fade {
            // Opaque paint overlaps its neighbours by 15 mm at each end.
            // During a fade that paints bright bars. Meet at the measured
            // point with a common edge, even if the tangent reverses.
            for (side, d) in [0., length].into_iter().enumerate() {
                if (side == 0 && start > 0.) || (side == 1 && end < length) { continue; }
                let key = [x + dx * d, z + dz * d].map(|v| (v * 1000.).round() as i32);
                let Some((prev, other)) = joins.remove(&key) else {
                    joins.insert(key, (out.len(), side));
                    continue;
                };
                let Some(q) = out.get_mut(prev) else { continue };
                let n = q.normals[other];
                let dot = normal[0] * n[0] + normal[1] * n[1];
                if dot.abs() < 0.9 || q.width != style.width { continue; }
                normals[side] = [0, 1].map(|k| (normal[k] + dot.signum() * n[k]) / (1. + dot.abs()));
                q.normals[other] = normals[side].map(|v| dot.signum() * v);
            }
            start = start.max(0.);
            end = end.min(length);
        }
        out.push(Stroke {
            a: [x + dx * start, z + dz * start],
            b: [x + dx * end, z + dz * end],
            normals,
            width: style.width,
            paint: if bike || (line.yellow && rules.yellow_lines) { Paint::Yellow } else { Paint::White },
            shift: matches.map(Option::unwrap_or_default),
            fade: [f64::from(u8::from(fade)); 2],
            alpha: [1.; 2],
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pts(samples: &[[i32; 3]]) -> Vec<BevPoint> {
        samples.iter().map(|&[x, y, d]| BevPoint { x: x as i16, y: y as i16, direction: d as i16 }).collect()
    }
    fn lines(samples: &[[i32; 3]]) -> Vec<[f64; 4]> {
        let mut out = vec![];
        markings(&pts(samples), |s| out.push(s));
        out
    }
    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 0.005
    }

    #[test]
    fn connects_scan_rows_along_each_marking_without_bridging_lanes() {
        let s = lines(&[[100, 150, 3141], [100, -150, 3141], [67, 150, 3141], [67, -150, 3141], [34, 150, 3141], [34, -150, 3141]]);
        assert_eq!(s.len(), 4);
        for [x, z, x2, z2] in s {
            assert!(close(x, x2));
            assert!(close(z2 - z, -0.33));
        }
    }

    #[test]
    fn leaves_gaps_and_rejects_cross_traffic_even_in_the_same_cell() {
        assert!(lines(&[[0, 0, 0], [40, 0, 1571], [200, 0, 0]]).is_empty());
    }

    #[test]
    fn connects_horizontal_markings_that_cross_the_ego_axis() {
        let s = lines(&[[0, 34, 1571], [0, 0, 1571], [0, -34, 1571]]);
        assert_eq!(s.len(), 2);
        for [x, z, x2, z2] in s {
            assert!(close(z, z2));
            assert!(close(x2 - x, 0.34));
        }
    }

    #[test]
    fn smooths_a_one_cell_lateral_quantization_error() {
        let s = lines(&[[100, 0, 3141], [67, 0, 3141], [34, 33, 3141], [0, 0, 3141], [-33, 0, 3141]]);
        assert_eq!(s.len(), 4);
        for [x, _, end_x, _] in s {
            assert!((end_x - x).abs() < 0.12);
        }
    }

    #[test]
    fn draws_each_interval_once_across_duplicates_and_reversed_tangents() {
        let s = lines(&[[100, 0, 3141], [67, 0, 3141], [67, 0, 3141], [34, 0, 0], [0, 0, 0]]);
        assert_eq!(s.len(), 3);
        let mut lo: Vec<i64> = s.iter().map(|[_, z, _, e]| (100.0 * z.min(*e)).round() as i64).collect();
        lo.sort();
        assert_eq!(lo, [-100, -67, -34]);
    }

    #[test]
    fn eases_a_14_cm_lateral_raster_step() {
        let samples: Vec<[i32; 3]> = (0..25).map(|i| [33 * i, if i < 12 { -174 } else { -160 }, 3141]).collect();
        let s = lines(&samples);
        assert_eq!(s.len(), 24);
        for [x, _, x2, _] in &s {
            assert!((x2 - x).abs() < 0.018);
        }
        assert!(close(s[0][0], 1.74));
        assert!(close(s[23][2], 1.6));
    }

    #[test]
    fn preserves_a_constant_radius_turn() {
        let samples: Vec<[i32; 3]> = (0..25)
            .map(|i| {
                let a = (i - 12) as f64 * 0.033;
                [js_round(1000.0 * a.sin()) as i32, js_round(1000.0 * (1.0 - a.cos())) as i32, js_round(1000.0 * a) as i32]
            })
            .collect();
        let s = lines(&samples);
        assert_eq!(s.len(), 24);
        for [x, z, _, _] in s {
            assert!(((10.0 + x).hypot(z) - 10.0).abs() < 0.01);
        }
    }

    #[test]
    fn retains_both_parallel_stripes_in_one_row() {
        let rows: Vec<[i32; 3]> = [0, 33, 67, 100].iter().flat_map(|&x| [[x, 0, 0], [x, 30, 0]]).collect();
        let s = lines(&rows);
        assert_eq!(s.len(), 6);
        assert_eq!(s.iter().filter(|l| l[0].abs() < 0.01).count(), 3);
        assert_eq!(s.iter().filter(|l| (l[0] + 0.3).abs() < 0.01).count(), 3);
    }

    #[test]
    fn clips_dashes_at_the_same_boundary_both_ways() {
        for start in [2.75, 2.91, 2.999] {
            let end = start + 0.33;
            let f = dash_interval(start, end, 3.0, 3.0).unwrap();
            let r = dash_interval(end, start, 3.0, 3.0).unwrap();
            assert!((start + f[1] * 0.33 - 3.0).abs() < 1e-9);
            assert!((end - r[0] * 0.33 - 3.0).abs() < 1e-9);
        }
        assert_eq!(dash_interval(-6.5, -5.5, 3.0, 3.0), Some([0.5, 1.0]));
        assert_eq!(dash_interval(-3.0, -2.8, 3.0, 3.0), None);
        assert_eq!(dash_interval(-3.0, -3.3, 3.0, 3.0), Some([0.0, 1.0]));
        assert_eq!(dash_interval(3.1, 3.0, 3.0, 3.0), None);
    }

    #[test]
    fn keeps_a_missing_sample_on_a_paired_stripe_from_bending() {
        let rows: Vec<[i32; 3]> = [0, 33, 66, 99, 132]
            .iter()
            .flat_map(|&x| if x == 66 { vec![[x, 0, 0]] } else { vec![[x, 0, 0], [x, 27, 0]] })
            .collect();
        let s = lines(&rows);
        assert_eq!(s.len(), 7);
        for [x, _, end, _] in s {
            assert!(close(end, x));
        }
    }

    #[test]
    fn styles_and_colours_independently_and_skips_crossing_boundaries() {
        let group = pts(&[[0, 0, 0], [-33, 0, 0]]);
        let kinds = [10u8, 11, 12, 13, 14, 16, 19, 20, 99];
        let paint =
            trace_lines(kinds.iter().map(|&k| (k, if k == 10 || k == 19 { 2 } else { 1 }, group.as_slice())));
        let got: Vec<(f64, bool)> = paint.iter().map(|p| (p.dash, p.yellow)).collect();
        assert_eq!(got, [(3.0, true), (1.5, false), (0.0, false), (0.0, false), (0.0, true), (0.0, false)]);
        assert!(paint[1].width > paint[0].width);
        assert_eq!(dash_interval(1.25, 1.75, paint[1].dash, paint[1].dash), Some([0.0, 0.5]));
        assert_eq!(dash_interval(1.75, 1.25, paint[1].dash, paint[1].dash), Some([0.5, 1.0]));
    }

    fn line(x: f64, z: f64, dx: f64, dz: f64, length: f64, dash: f64) -> Line {
        Line { x, z, dx, dz, length, width: 0.13, dash, gap: dash, yellow: false }
    }

    #[test]
    fn matches_a_rotated_scan_and_leaves_unmatched_paint() {
        let p = line(0.0, 0.0, 0.0, 1.0, 0.5, 0.0);
        let rotated = line(2.0, 1.0, -1.0, 0.0, 0.5, 0.0);
        let m = LineMatch::new(&[rotated], Relative { c: 0.0, s: 1.0, dx: -0.88, dz: 2.0 });
        assert!(close(m.correction(&p, 0.25).unwrap(), 0.12));
        assert_eq!(m.correction(&p, 0.6), None);
        assert_eq!(m.correction(&Line { yellow: true, ..p }, 0.25), None);
        assert_eq!(m.correction(&Line { dx: 1.0, dz: 0.0, ..p }, 0.0), None);
        assert_eq!(m.correction(&Line { x: 0.7, ..p }, 0.25), None);
    }

    #[test]
    fn chooses_the_closer_of_two_adjacent_stripes() {
        let p = line(0.0, 0.0, 0.0, 1.0, 0.5, 3.0);
        let m = LineMatch::new(&[Line { x: 0.27, ..p }, Line { x: -0.05, z: 0.5, dz: -1.0, ..p }], Relative::default());
        assert!(close(m.correction(&p, 0.25).unwrap(), -0.05));
        assert!(close(m.correction(&Line { x: 0.23, ..p }, 0.25).unwrap(), 0.04));
    }

    #[test]
    fn rear_paint_joins_the_front_lines_at_the_seam() {
        // The rear scan's registration puts its lines 0.6 m right of the
        // front slot's (and one colour class off): beyond a pair's reach.
        // Traced lines are short segments, bucketed by their midpoints.
        let front: Vec<_> = (0..6).flat_map(|k| [-1.8, 1.8].map(|x| line(x, f64::from(k), 0., 1., 1., 0.))).collect();
        let rear = [Line { x: -1.2, z: 1.5, length: 3., yellow: true, ..front[0] }, Line { x: 2.4, z: 1.5, length: 3., ..front[1] }];
        let drawn = strokes(&rear, None, PaintRules { yellow_lines: false, ..PaintRules::default() }, false, 0., None, false);
        let pair = LineMatch::new(&front, Relative::default());
        assert_eq!(pair.correction(&rear[1], 1.), None);
        let seam = LineMatch::new(&front, Relative::default()).reach(SEAM_REACH).any_colour(true);
        for (s, join) in drawn.iter().zip(seams(&drawn, &seam)) {
            for (end, p) in [s.a, s.b].into_iter().enumerate() {
                let d = join[end].expect("matched");
                let x = p[0] + s.normals[end][0] * d;
                assert!((x.abs() - 1.8).abs() < 1e-6, "{x}");
            }
        }
        // A stripe without a counterpart stays where its scan put it.
        let lone = strokes(&[Line { x: 5.0, ..rear[1] }], None, PaintRules::default(), false, 0., None, false);
        assert_eq!(seams(&lone, &seam), [[None, None]]);
    }

    #[test]
    fn only_paint_missing_from_the_other_scan_fades() {
        let left = line(-1.8, 0., 0., 1., 0.5, 0.);
        let right = Line { x: 1.8, ..left };
        let both = [left, right];
        let draw = |other| strokes(&both, None, PaintRules::default(), false, 0., other, true);
        let solo = draw(None);
        let matched = LineMatch::new(&[left], Relative::default());
        let changed = draw(Some(&matched));
        assert_eq!(changed[0], solo[0]); // Zero correction is still a match.
        assert_eq!(changed[1].fade, [1.; 2]);
        assert_eq!(solo[1].fade, [0.; 2]);
        let replay = strokes(&both, None, PaintRules::default(), false, 0., Some(&matched), false);
        assert_eq!(replay, solo);
        let overlap = LineMatch::new(&[Line { z: 0.25, ..right }], Relative::default());
        assert_eq!(draw(Some(&overlap))[1], solo[1]);
    }

    #[test]
    fn fading_segments_share_one_edge_even_with_reversed_tangents() {
        let a = line(1.8, 0., 0., 1., 0.5, 0.);
        let angle = 0.18_f64;
        let (s, c) = angle.sin_cos();
        let matcher = LineMatch::new(&[], Relative::default());
        for reverse in [false, true] {
            let b = if reverse {
                line(1.8 + s, 0.5 + c, -s, -c, 1., 0.)
            } else {
                line(1.8, 0.5, s, c, 1., 0.)
            };
            let segments = strokes(&[a, b], None, PaintRules::default(), false, 0., Some(&matcher), true);
            let first = segments[0].corners(0.35);
            let second = segments[1].corners(0.35);
            for (j, k) in if reverse { [(2, 3), (3, 2)] } else { [(2, 0), (3, 1)] } {
                for axis in 0..2 {
                    assert!((first[j][axis] - second[k][axis]).abs() < 1e-9);
                }
            }
        }
    }

    #[test]
    fn dash_intervals_support_unequal_paint_and_gaps() {
        assert_eq!(dash_interval(1.0, 2.0, 3.0, 6.0), Some([0.0, 1.0]));
        assert_eq!(dash_interval(4.0, 8.0, 3.0, 6.0), None);
        assert_eq!(dash_interval(2.0, 4.0, 3.0, 6.0), Some([0.0, 0.5]));
        assert_eq!(dash_interval(8.0, 10.0, 3.0, 6.0), Some([0.5, 1.0]));
        assert_eq!(dash_interval(-7.0, -5.0, 3.0, 6.0), Some([0.0, 0.5]));
    }

    fn lane(x: f64) -> Line {
        line(x, -10.0, 0.0, -1.0, 1.0, 0.0)
    }
    fn area(paved: impl Fn(f64) -> bool) -> Vec<u8> {
        let mut a = vec![0u8; COUNT];
        for v in 0..HEIGHT {
            for u in 0..WIDTH {
                if !paved(u as f64) {
                    a[v * WIDTH + u] = 200;
                }
            }
        }
        a
    }

    #[test]
    fn a_narrow_paved_strip_before_the_kerb_is_a_cycle_lane() {
        // Drivable everywhere except beyond 5 m left (x < -5).
        let a = area(|u| u >= js_round(COL - 5.0 * SCALE));
        assert_eq!(cycle_lanes(&[lane(-3.5), lane(-1.5), lane(1.7)], &a, None), [1, 0, 0]);
        assert_eq!(cycle_lanes(&[lane(-3.5), lane(-4.7)], &a, None), [0, 0]);
    }

    #[test]
    fn mirrors_a_cycle_lane_across_the_centre_line() {
        let a = area(|u| (COL - 8.0 * SCALE..=COL + 3.0 * SCALE).contains(&u));
        assert_eq!(cycle_lanes(&[lane(-4.8), lane(-1.7), lane(1.5)], &a, None), [1, 0, 1]);
        assert_eq!(cycle_lanes(&[lane(-4.8), lane(-1.7)], &a, None), [0, 0]);
    }

    #[test]
    fn a_borderline_far_kerb_needs_a_cycle_lane_across_the_street() {
        let lines = [lane(-4.), lane(1.5)];
        for left in [14., 20.] {
            let a = area(|u| u > COL - left && u < COL + 9.);
            assert_eq!(cycle_lanes(&lines, &a, None), [0, 1]);
            assert_eq!(fitted_cycle_lanes(&lines, &a), [1, 1]);
            assert_eq!(fitted_cycle_lanes(&lines[..1], &a), [0]);
        }
        let wide = area(|u| u > COL - 22. && u < COL + 9.);
        assert_eq!(fitted_cycle_lanes(&lines, &wide), [0, 1]);
    }

    #[test]
    fn registers_live_lines_into_the_scan_raster() {
        let a = area(|u| u >= js_round(COL - 5.0 * SCALE));
        let shift = Relative { c: 1.0, s: 0.0, dx: -2.0, dz: 0.0 };
        assert_eq!(cycle_lanes(&[lane(-1.5), lane(0.5)], &a, Some(shift)), [1, 0]);
        assert_eq!(cycle_lanes(&[lane(-1.5), lane(0.5)], &a, None), [0, 0]);
    }

    #[test]
    fn strokes_clip_dashes_restyle_cycle_lanes_and_pick_colours() {
        let rules = PaintRules { yellow_lines: false, yellow_crossings: true, yellow_cycle_lanes: true };
        let solid = Line { yellow: true, ..lane(1.0) };
        // Phased by world position: z − meters runs from -11.5 to -12.5, a gap
        // of the 3/6 dash but half on the 1.5/3 cycle dash [-13.5, -12).
        let dashed = Line { dash: 3.0, gap: 6.0, ..lane(-1.0) };
        let s = strokes(&[solid, dashed, lane(-3.0)], Some(&[0, 0, 1]), rules, false, 1.5, None, false);
        assert_eq!(s.len(), 2);
        assert_eq!(s[0].paint, Paint::White);
        assert!((s[0].a[1] + 9.985).abs() < 1e-9 && (s[0].b[1] + 11.015).abs() < 1e-9);
        assert_eq!(s[1].paint, Paint::Yellow);
        assert_eq!(s[1].width, CYCLE_LINE.width);
        assert!((s[1].a[1] + 10.5).abs() < 1e-9 && (s[1].b[1] + 11.015).abs() < 1e-9);
        let motorway = strokes(&[solid, dashed], Some(&[1, 0]), rules, true, 4.0, None, false);
        assert_eq!(motorway.len(), 2);
        assert_eq!(motorway[0].paint, Paint::White);
        assert_eq!(motorway[1].width, 0.15);
        let yellow = PaintRules { yellow_lines: true, ..rules };
        assert_eq!(strokes(&[solid], None, yellow, false, 0.0, None, false)[0].paint, Paint::Yellow);
        let c = s[0].corners(1.0);
        assert!(((c[0][0] - c[1][0]).abs() - 0.13).abs() < 1e-9);
    }
}
