//! Display estimate for recordings without a fresh inverse-drivable raster.
//! Never add inferred scans to the log or expose them in the raw layers.
use super::road_wear::curve;
use crate::analysis::barriers::EdgePoint;
use crate::analysis::footprints::footprints;
use crate::analysis::pose::{relative, PoseSample};
use crate::analysis::terrain::{COL, HEIGHT, ROW, SCALE, WIDTH};
use crate::analysis::world::{Kind, Line, Section, Station, DRIVEN_HALF_WIDTH};
use crate::log::model::{Log, Track};
use std::ops::Range;

fn disk(area: &mut [u8], x: f64, z: f64, r: f64) {
    let (x, z, r) = (COL + SCALE * x, ROW + SCALE * z, r * SCALE);
    if z + r < -1. || z - r > HEIGHT as f64 || x + r < -1. || x - r > WIDTH as f64 {
        return;
    }
    // A busy junction can stamp thousands of these overlapping discs into
    // the same section. Only the rim needs a distance: it reaches 0 this
    // far inside the edge and 240 as far outside.
    const RIM: f64 = 1.71;
    let half = |r: f64, dz2: f64| (r > 0. && r * r > dz2).then(|| (r * r - dz2).sqrt());
    let column = |x: f64| (x.ceil() as usize).min(WIDTH);
    let left = (x - (r + RIM)) as usize;
    let right = column(x + (r + RIM));
    if left >= right { return; }
    for j in (z - r - RIM).ceil() as usize..=((z + r + RIM) as usize).min(HEIGHT - 1) {
        let row = &mut area[j * WIDTH..(j + 1) * WIDTH];
        // Repeated sweeps of a lane often land entirely on pavement.
        // Zero is final, so check the widest span before finding the rim.
        if row[left..right] == [0; WIDTH][left..right] { continue; }
        let dz2 = (j as f64 - z).powi(2);
        let Some(outer) = half(r + RIM, dz2) else { continue };
        let (lo, hi) = (column(x - outer), column(x + outer));
        let (from, to) = half(r - RIM, dz2).map_or((hi, hi), |inner| (column(x - inner), column(x + inner)));
        row[from..to].fill(0);
        for i in (lo..from).chain(to..hi) {
            if row[i] != 0 {
                let d = ((i as f64 - x).powi(2) + dz2).sqrt() - r;
                row[i] = row[i].min((120.5 + 70. * d) as u8);
            }
        }
    }
}

/// Type 4 boundary codes inferred from the shared edges on the motorway.
/// Tie dash phase to travel distance, independent of the moving spline ends.
pub fn boundaries(log: &Log, packet: usize, meters: f64, all: bool, mut emit: impl FnMut([f64; 2], [f64; 2])) {
    let motorway = log.speed.sample(log.lanes.packets.time(packet)).is_some_and(|v| *v >= 70.0);
    let dash = if motorway { 6.0 } else { 3.0 };
    for lane in log.lanes.packets.items(packet) {
        for (edge, style) in log.lanes.lines(lane)[1..].iter().zip(lane.styles) {
            if !all && crate::log::Lane::paint(style).is_none() {
                continue;
            }
            for segment in curve(edge).windows(2) {
                let (a, b) = (segment[0], segment[1]);
                let length = (b[0] - a[0]).hypot(b[1] - a[1]);
                if length == 0.0 || length > 100.0 {
                    continue;
                }
                if all || style != 6 {
                    emit(a, b);
                    continue;
                }
                let at = |s: f64| [0, 1].map(|k| a[k] + (b[k] - a[k]) * s / length);
                let mut offset = -(meters - a[1]).rem_euclid(3.0 * dash);
                while offset < length {
                    if offset + dash > 0.0 {
                        emit(at(offset.max(0.0)), at((offset + dash).min(length)));
                    }
                    offset += 3.0 * dash;
                }
            }
        }
    }
}

fn local(p: &Station, origin: &PoseSample, x: f64) -> [f64; 2] {
    let r = relative(Some(&p.pose), Some(origin));
    [r.dx + r.c * x, r.dz - r.s * x]
}

/// Join the two sides independently. A short triangular kernel removes
/// single-sample jaggies; the two carriageways never share a kernel.
fn strip(section: &Section, i: usize, opposing: Option<usize>) -> Option<([f64; 2], f64)> {
    let [left, right] = span(section, i, opposing)?;
    Some((local(&section.samples[i], &section.origin, 0.5 * (left + right)), 0.5 * (right - left)))
}

/// Left and right edge of a carriageway at station `i`, metres to the right.
pub fn span(section: &Section, i: usize, opposing: Option<usize>) -> Option<[f64; 2]> {
    let samples = &section.samples;
    let s = &samples[i];
    let bounds = |p: &Station| match opposing {
        None => (p.extent[1] - p.extent[0] > 1.).then_some(p.extent),
        Some(k) => p.opposing[k],
    };
    let own = bounds(s);
    let (mut lo, mut hi, mut weight) = (0., 0., 0.);
    let radius = if opposing.is_some() {
        16
    } else if s.motorway || s.multilane() {
        7
    } else {
        3
    };
    for (j, p) in samples.iter().enumerate().skip(i.saturating_sub(radius)).take_while(|(j, _)| *j <= i + radius) {
        if let Some([l, r]) = bounds(p) {
            let w = (radius + 1 - i.abs_diff(j)) as f64;
            lo += w * l;
            hi += w * r;
            weight += w;
        }
    }
    if own.is_none() && (opposing.is_none() || weight < 25.) {
        return None;
    }
    let (mut left, mut right) = (lo / weight, hi / weight);
    if let Some([l, r]) = own {
        left = left.min(l + 0.8);
        right = right.max(r - 0.8);
    }
    Some([left, right])
}

fn carriageway(area: &mut [u8], section: &Section, side: Option<usize>) {
    let mut prev: Option<([f64; 2], f64)> = None;
    for i in 0..section.samples.len() {
        let next = strip(section, i, side);
        if let Some((b, r)) = next {
            if let Some((a, q)) = prev {
                let n = ((b[0] - a[0]).hypot(b[1] - a[1]) * 1.4).ceil() as usize;
                if n <= 12 {
                    for k in 1..n {
                        let t = k as f64 / n as f64;
                        disk(area, a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), q + t * (r - q));
                    }
                }
            }
            disk(area, b[0], b[1], r);
        }
        prev = next;
    }
}

fn roads(area: &mut [u8], section: &Section) {
    area.fill(240);
    carriageway(area, section, None);
    // A stop or a fresh pose after a gap can lie between grid points.
    // Keep the measured car position on pavement without extending the trace.
    if !section.samples.iter().any(|s| s.driven) {
        disk(area, 0., 0., DRIVEN_HALF_WIDTH);
    }
    for side in 0..2 {
        carriageway(area, section, Some(side));
    }
    branches(area, section);
}

fn branches(area: &mut [u8], section: &Section) {
    let o = &section.origin;
    let (s, c) = o.heading.sin_cos();
    let point = |[e, n]: [f64; 2]| [(e - o.east) * s - (n - o.north) * c, -(e - o.east) * c - (n - o.north) * s];
    for leg in &section.branches {
        let (a, b) = (point(leg.a), point(leg.b));
        let n = ((b[0] - a[0]).hypot(b[1] - a[1]).ceil() as usize).clamp(1, 16);
        for k in 0..=n {
            let t = k as f64 / n as f64;
            disk(area, a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), leg.radius);
        }
    }
}

/// Accumulate only the outer edge on this side. In particular, a solid
/// line between turn lanes says nothing about either shoulder.
#[derive(Clone, Copy, Default)]
struct Shoulder {
    position: f32,
    weight: f32,
}

impl Shoulder {
    fn strength(self, column: f32) -> f32 {
        // Only sharpen the area near a corroborated road edge. A short
        // trace of opposing traffic beyond it should blend into the ground.
        let offset = (column - self.position).abs() / (SCALE as f32 * 9.);
        self.weight * (1.25 - offset).clamp(0., 1.)
    }

    /// Every column with some strength.
    fn columns(self) -> Range<usize> {
        if self.weight == 0. { return 0..0; }
        let reach = SCALE as f32 * 9. * 1.25 + 1.;
        ((self.position - reach) as usize).min(WIDTH)..((self.position + reach + 1.) as usize).min(WIDTH)
    }
}

/// Spread lane evidence longitudinally. The triangular window tapers at
/// the last observation so the road doesn't close across the traffic.
fn shoulders(origin: &PoseSample, samples: &[Station]) -> [[Shoulder; 2]; HEIGHT] {
    let mut rows = [[Shoulder::default(); 2]; HEIGHT];
    let radius = (SCALE * 16.) as f32;
    for s in samples {
        if s.lines.is_empty() { continue; }
        // A crossing or earlier turn cannot define this cross section.
        let facing = (s.pose.heading - origin.heading).cos().max(0.) as f32;
        let multi = s.multilane();
        for (side, &x) in s.extent.iter().enumerate() {
            let solid = s.lines.iter().any(|l| l.kind == Kind::Solid && l.confidence >= 0.38 && (l.x - x).abs() < 1.45);
            let rail = s.rail[side].is_some_and(|[r, _]| (r - x).abs() < 1.45);
            let evidence = if multi && solid { 1. } else if solid || (rail && multi) { 0.6 } else if multi { 0.24 } else { continue };
            let [u, v] = local(s, origin, x);
            let center = (ROW + SCALE * v) as f32;
            let start = (center - radius).ceil() as usize;
            let end = ((center + radius).ceil() as usize).min(HEIGHT);
            for (j, row) in rows.iter_mut().enumerate().take(end).skip(start) {
                let weight = (1. - (j as f32 - center).abs() / radius) * evidence * facing * facing;
                row[side].weight += weight;
                row[side].position += weight * (COL + SCALE * u) as f32;
            }
        }
    }
    for edge in rows.iter_mut().flatten() {
        // 2 m station spacing gives a full 16 m triangular kernel mass 8.
        edge.position /= edge.weight.max(0.001);
        edge.weight = (edge.weight / 8.).min(1.);
    }
    rows
}

/// Writes the stronger of a row's two shoulders to its cleared alpha.
fn define(row: &mut [u8], edges: [Shoulder; 2]) {
    for edge in edges {
        let columns = edge.columns();
        for (i, p) in columns.clone().zip(row[4 * columns.start..4 * columns.end].chunks_exact_mut(4)) {
            p[3] = p[3].max((255. * edge.strength(i as f32)) as u8);
        }
    }
}

/// In the flat estimate only, use the two unused slope channels for
/// surrounding pavement density and shoulder definition. A separable
/// running sum costs the same for any footprint. Keep the result in the
/// section texture so camera moves and individual track updates are free.
fn surroundings(pixels: &mut [u8], area: &[u8], section: &Section, scratch: &mut [u8], span: Range<usize>) {
    const R: usize = 21; // 7 m in each direction
    const N: u16 = (2 * R + 1) as u16;
    let shoulders = shoulders(&section.origin, &section.samples);
    let columns = span.start.saturating_sub(R)..(span.end + R).min(WIDTH);
    let width = columns.len();
    let scratch = &mut scratch[..width * HEIGHT];
    // A zero border on both ends keeps the running sum branchless.
    let mut padded = [0; WIDTH + 2 * R + 1];
    for (row, dst) in area.chunks_exact(WIDTH).zip(scratch.chunks_exact_mut(width)) {
        let row = &row[columns.clone()];
        padded[R + 1..R + 1 + width].copy_from_slice(row);
        let mut sum: u16 = row.iter().take(R).map(|&v| u16::from(v)).sum();
        for ((d, &enter), &leave) in dst.iter_mut().zip(&padded[2 * R + 1..]).zip(&padded) {
            sum = sum + u16::from(enter) - u16::from(leave);
            *d = (sum / N) as u8;
        }
    }
    let mut sums = [0u16; WIDTH];
    let sums = &mut sums[..width];
    for row in scratch.chunks_exact(width).take(R) {
        for (s, &v) in sums.iter_mut().zip(row) { *s += u16::from(v); }
    }
    if width < WIDTH { pixels.fill(0); }
    for (j, (row, own)) in pixels.chunks_exact_mut(WIDTH * 4).zip(area.chunks_exact(WIDTH)).enumerate() {
        if j + R < HEIGHT {
            for (s, &v) in sums.iter_mut().zip(&scratch[(j + R) * width..]) { *s += u16::from(v); }
        }
        if j > R {
            for (s, &v) in sums.iter_mut().zip(&scratch[(j - R - 1) * width..]) { *s -= u16::from(v); }
        }
        let strip = &mut row[4 * columns.start..4 * columns.end];
        for ((p, &opacity), sum) in strip.chunks_exact_mut(4).zip(&own[columns.clone()]).zip(sums.iter()) {
            p.copy_from_slice(&[opacity, 0, (sum / N) as u8, 0]);
        }
        define(row, shoulders[j]);
    }
}

/// R is coverage, not confidence. Use the same surface on both sides
/// of a divider and wherever moving traffic crosses the lane envelope.
/// Leaves 0..=240 in `area` and returns all columns the filter can reach.
fn cover(log: &Log, section: &Section, area: &mut [u8], scratch: &mut [u8]) -> Range<usize> {
    roads(area, section);
    if let Some(i) = log.autopark.sample(section.origin.time) {
        footprints(area, &[], log.autopark.items(i), None, None, None);
    }
    filter_coverage(area, scratch)
}

// Most of the grid is empty on straight roads. Reduce whole rows so
// SIMD can find the occupied columns, including junctions and aprons.
// Use a compact scratch row for each pass, including its filter radius.
fn filter_coverage(area: &mut [u8], scratch: &mut [u8]) -> Range<usize> {
    let mut columns = [240u8; WIDTH];
    for row in area.chunks_exact(WIDTH) {
        for (v, &p) in columns.iter_mut().zip(row) { *v = (*v).min(p); }
    }
    let lo = columns.iter().position(|&p| p < 240).unwrap_or(0);
    let hi = columns.iter().rposition(|&p| p < 240).map_or(0, |i| i + 1);
    let span = lo.saturating_sub(2).max(2)..(hi + 2).min(WIDTH - 2);
    // Separable five-tap filter at three samples per metre. Keep this
    // smoothing in the section frame, independent of orbit and zoom.
    let smooth = |taps: [u8; 5]| {
        let [a, b, c, d, e] = taps.map(u16::from);
        ((a + 4 * b + 6 * c + 4 * d + e) / 16) as u8
    };
    let width = span.len();
    if width == 0 {
        area.fill(0);
        return span;
    }
    let scratch = &mut scratch[..width * HEIGHT];
    for (row, dst) in area.chunks_exact(WIDTH).zip(scratch.chunks_exact_mut(width)) {
        let source = &row[span.start - 2..span.end + 2];
        for (taps, value) in source.windows(5).zip(dst) {
            *value = 240 - smooth([taps[0], taps[1], taps[2], taps[3], taps[4]]);
        }
    }
    area.fill(0);
    for (rows, dst) in scratch.windows(5 * width).step_by(width).zip(area.chunks_exact_mut(WIDTH).skip(2)) {
        let mut rows = rows.chunks_exact(width);
        let [a, b, c, d, e] = std::array::from_fn(|_| rows.next().expect("five rows"));
        for ((((v, a), b), (c, d)), e) in dst[span.clone()].iter_mut().zip(a).zip(b).zip(c.iter().zip(d)).zip(e) {
            *v = smooth([*a, *b, *c, *d, *e]);
        }
    }
    span
}

/// [`cover`] as a surface layer with its surroundings.
pub fn flat(layer: &mut crate::analysis::surface::Layer, log: &Log, section: &Section, area: &mut [u8], scratch: &mut [u8]) {
    let span = cover(log, section, area, scratch);
    surroundings(&mut layer.data, area, section, scratch, span);
    layer.version = layer.version.wrapping_add(1);
    // Reuse both work buffers for the current and previous apron.
    area.fill(0);
}

pub(crate) fn vehicle(t: &Track) -> bool {
    use crate::analysis::traffic_body::{shape, Shape};
    let body = shape(t);
    (body.vehicle().is_some() || body == Shape::Motorcycle)
        && (0.1..=25.).contains(&t.length) && (0.1..=6.).contains(&t.width)
}

/// A vehicle can be stopped or have just entered the frame since the
/// last road fit. Keep this evidence separate from the persistent road.
/// G is a soft apron around unsupported tyres, with no painted boundary.
/// Returns the columns and rows it changed.
pub fn aprons(
    layer: &mut crate::analysis::surface::Layer,
    tracks: &[Track],
    previous: &mut [u8],
    apron: &mut [u8],
) -> Option<[Range<usize>; 2]> {
    apron.fill(0);
    let [c, s, dx, dz] = layer.transform;
    let mut support = |x: f64, z: f64, yaw: f64, length: f64, width: f64| {
        let u = COL + SCALE * (dx + x * c + z * s);
        let v = ROW + SCALE * (dz + z * c - x * s);
        let (sy, cy) = yaw.sin_cos();
        let (a, b) = (sy * c - cy * s, cy * c + sy * s);
        let half = SCALE * length * 0.36;
        let radius = SCALE * (width * 0.5 + 0.55);
        let outer = radius + SCALE * 4.;
        let rx = half * a.abs() + outer;
        let ry = half * b.abs() + outer;
        if u + rx < 0. || v + ry < 0. || u - rx >= WIDTH as f64 || v - ry >= HEIGHT as f64 {
            return;
        }
        // Leave covered lanes and the median alone. Check centre and axles
        // against the filtered base, independently of other vehicles.
        let mut least = 240;
        if u >= 0. && u < WIDTH as f64 && v >= 0. && v < HEIGHT as f64 {
            least = layer.data[4 * (v as usize * WIDTH + u as usize)];
        }
        for end in [-half, half] {
            for side in [-0.42, 0.42] {
                let cross = side * width * SCALE;
                let i = (u + cross * b - end * a).round();
                let j = (v + cross * a + end * b).round();
                if (0.0..WIDTH as f64).contains(&i) && (0.0..HEIGHT as f64).contains(&j) {
                    least = least.min(layer.data[4 * (j as usize * WIDTH + i as usize)]);
                }
            }
        }
        // The flat shader reaches full opacity at 0.62 × 240. Fade
        // support out over the next 35 levels to avoid flicker at edges.
        if least >= 185 { return; }
        let weight = (f64::from(185 - least) / 35.).min(1.);
        // Rounded falloff, accumulated across a row of parked cars.
        // A lone observation must not draw a rectangular island.
        let from = (u - rx) as usize;
        let end = ((u + rx) as usize).min(WIDTH - 1);
        for j in (v - ry) as usize..=((v + ry) as usize).min(HEIGHT - 1) {
            let row = &mut apron[j * WIDTH..(j + 1) * WIDTH];
            let z = j as f64 - v;
            let (za, zb) = (z * a, z * b);
            for (i, pixel) in row[from..=end].iter_mut().enumerate() {
                if *pixel == 255 { continue; }
                let x = (from + i) as f64 - u;
                // Comparisons let WebAssembly use select for both clamps.
                // Its floating-point min/max must also handle signed zero.
                let past = (zb - x * a).abs() - half;
                let along = if past > 0. { past } else { 0. };
                let d2 = (x * b + za).powi(2) + along * along;
                if d2 >= outer * outer { continue; }
                let fade = (outer - d2.sqrt()) / (outer - radius);
                let f = if fade < 1. { fade } else { 1. };
                *pixel = pixel.saturating_add((255. * weight * f * f * (3. - 2. * f)) as u8);
            }
        }
    };
    support(0., 0., 0., 4.7, 1.9);
    for t in tracks {
        if vehicle(t) {
            support(-f64::from(t.y), -f64::from(t.x), f64::from(t.yaw), f64::from(t.length), f64::from(t.width));
        }
    }
    let mut part: Option<[Range<usize>; 2]> = None;
    for (j, (old, new)) in previous.chunks_exact_mut(WIDTH).zip(apron.chunks_exact(WIDTH)).enumerate() {
        if old == new { continue; }
        let differs = |i: &usize| old[*i] != new[*i];
        let (Some(from), Some(last)) = ((0..WIDTH).find(differs), (0..WIDTH).rfind(differs)) else { continue };
        for (pixel, &opacity) in layer.data[4 * (j * WIDTH + from)..=4 * (j * WIDTH + last) + 3].chunks_exact_mut(4).zip(&new[from..=last]) {
            pixel[1] = opacity;
        }
        old[from..=last].copy_from_slice(&new[from..=last]);
        let [columns, rows] = part.get_or_insert([from..last + 1, j..j + 1]);
        *columns = columns.start.min(from)..columns.end.max(last + 1);
        rows.end = j + 1;
    }
    if part.is_some() { layer.version = layer.version.wrapping_add(1); }
    part
}

pub fn estimate(area: &mut [u8], log: &Log, section: &Section) {
    roads(area, section);
    let t = section.origin.time;
    let tracks = log.tracks.sample(t).map_or(&[][..], |i| log.tracks.items(i));
    let bays = log.autopark.sample(t).map_or(&[][..], |i| log.autopark.items(i));
    let speed = log.speed.sample(t).map(|&v| f64::from(v));
    let yaw = log.motion.sample(t).map(|m| f64::from(m.yaw_rate));
    // A stopped queue, parking row or first observation may have no
    // displacement yet. Only include vehicle bodies, never people or props.
    let vehicles: Vec<_> = tracks.iter().copied().filter(vehicle).collect();
    footprints(area, &vehicles, bays, None, speed, yaw);
}

fn nearest(s: &Station, l: Line) -> Option<Line> {
    s.lines
        .iter()
        .copied()
        .filter(|q| (l.kind == Kind::Centre) == (q.kind == Kind::Centre) && (l.x - q.x).abs() < 1.2)
        .min_by(|a, b| (a.x - l.x).abs().total_cmp(&(b.x - l.x).abs()))
}

fn smooth(section: &Section, i: usize, l: Line) -> [f64; 2] {
    let mut x = 2. * l.x;
    let mut n = 2.;
    for j in [i.wrapping_sub(1), i + 1] {
        if let Some(other) = section.samples.get(j).and_then(|s| nearest(s, l)) {
            x += other.x;
            n += 1.;
        }
    }
    local(&section.samples[i], &section.origin, x / n)
}

/// Mutual matches avoid double-painting shared edges or drawing a
/// diagonal across a lane split. Dash phase follows world arc distance.
pub fn markings(section: &Section, mut emit: impl FnMut([f64; 2], [f64; 2], f64)) {
    for (i, w) in section.samples.windows(2).enumerate() {
        let (s, t) = (&w[0], &w[1]);
        for &l in &s.lines {
            if !matches!(l.kind, Kind::Broken | Kind::Solid) {
                continue;
            }
            let Some(q) = nearest(t, l) else { continue };
            if q.kind == Kind::Unknown || nearest(s, q).is_none_or(|v| v.x != l.x) {
                continue;
            }
            let confidence = l.confidence.min(q.confidence);
            if confidence < 0.38 {
                continue;
            }
            let (a, b) = (smooth(section, i, l), smooth(section, i + 1, q));
            if l.kind == Kind::Solid {
                emit(a, b, confidence);
                continue;
            }
            let dash = if s.motorway { 6. } else { 3. };
            let length = t.pose.meters - s.pose.meters;
            let at = |d: f64| [0, 1].map(|k| a[k] + (b[k] - a[k]) * d / length);
            let phase = s.pose.meters.rem_euclid(dash * 3.);
            if phase < dash {
                emit(a, at(length.min(dash - phase)), confidence)
            }
            if phase + length > dash * 3. {
                emit(at(dash * 3. - phase), b, confidence)
            }
        }
    }
}

/// Stations (2 m) without a painted style that a line still runs through.
const UNSTYLED: usize = 8;

/// The painted lines as chains of smoothed points, each with its reading at
/// that station and whether that is on a motorway. The car often stops
/// naming the style of a line for a few metres: short of [`UNSTYLED`] the
/// line keeps the one before. The dashes are left to the caller.
pub fn lines(section: &Section) -> Vec<Vec<([f64; 2], Line, bool)>> {
    let edge = |l: &Line| l.kind != Kind::Centre && l.confidence >= 0.25;
    let next = |i: usize, l: Line| {
        let t = section.samples.get(i + 1)?;
        nearest(t, l).filter(|&q| edge(&q) && nearest(&section.samples[i], q).is_some_and(|v| v.x == l.x))
    };
    let mut out = vec![];
    for (i, s) in section.samples.iter().enumerate() {
        for &l in s.lines.iter().filter(|l| edge(l)) {
            let mut before = i.checked_sub(1).into_iter().flat_map(|j| section.samples[j].lines.iter().map(move |&q| (j, q)));
            if before.any(|(j, q)| edge(&q) && next(j, q).is_some_and(|n| n.x == l.x)) {
                continue;
            }
            let mut line: Vec<([f64; 2], Line, bool)> = vec![];
            let mut unstyled = vec![];
            let (mut at, mut last) = (i, Some(l));
            while let Some(l) = last {
                let point = (smooth(section, at, l), l, section.samples[at].motorway);
                if l.kind == Kind::Unknown {
                    unstyled.push(point);
                } else {
                    let gap = std::mem::take(&mut unstyled);
                    match line.last().map(|p| p.1.kind) {
                        Some(kind) if gap.len() <= UNSTYLED => line.extend(gap.into_iter().map(|(p, l, m)| (p, Line { kind, ..l }, m))),
                        Some(_) => out.push(std::mem::take(&mut line)),
                        None => {}
                    }
                    line.push(point);
                }
                last = next(at, l);
                at += 1;
            }
            if !line.is_empty() {
                out.push(line);
            }
        }
    }
    out
}

pub fn centres(section: &Section) -> Vec<Vec<[f64; 2]>> {
    let mut paths = vec![];
    for (i, s) in section.samples.iter().enumerate() {
        for &l in s.lines.iter().filter(|p| p.kind == Kind::Centre) {
            if i != 0 && nearest(&section.samples[i - 1], l).and_then(|q| nearest(s, q)).is_some_and(|q| q.x == l.x) {
                continue;
            }
            let mut path = vec![smooth(section, i, l)];
            let mut prev = l;
            for j in i + 1..section.samples.len() {
                let Some(q) = nearest(&section.samples[j], prev) else { break };
                if nearest(&section.samples[j - 1], q).is_none_or(|p| p.x != prev.x) {
                    break;
                }
                path.push(smooth(section, j, q));
                prev = q;
            }
            if path.len() > 2 {
                paths.push(path)
            }
        }
    }
    paths
}

pub fn rails(section: &Section) -> Vec<Vec<EdgePoint>> {
    let mut runs = vec![];
    for side in 0..2 {
        let mut run: Vec<EdgePoint> = vec![];
        for s in &section.samples {
            let Some([x, h]) = s.rail[side] else { continue };
            let [x, z] = local(s, &section.origin, x);
            if !(-85.0..=27.0).contains(&z) {
                continue;
            }
            if run.last().is_some_and(|p| (p.x - x).hypot(p.z - z) > 4.2) {
                if run.len() >= 4 {
                    runs.push(std::mem::take(&mut run))
                }
                run.clear();
            }
            run.push(EdgePoint::new(x, z, h));
        }
        if run.len() >= 4 {
            runs.push(run)
        }
    }
    runs
}

/// Inferred geometry already has a clean signed profile. It needs neither
/// the two confidence-distance fields nor the dense-edge flood used for
/// real scans. Spread the sidewalk outwards by ~2.7 m. Encode the single
/// GPU layer (no CPU projection is used for estimated sections).
pub fn encode(layer: &mut crate::analysis::surface::Layer, area: &[u8], scratch: &mut [u8]) {
    for (d, &v) in scratch.iter_mut().zip(area) {
        *d = if v < 120 { 0 } else { 255 };
    }
    for i in WIDTH..area.len() {
        if scratch[i] != 0 {
            scratch[i] = scratch[i - WIDTH].min(if !i.is_multiple_of(WIDTH) { scratch[i - 1] } else { 255 }).saturating_add(10);
        }
    }
    for i in (0..area.len() - WIDTH).rev() {
        if scratch[i] != 0 {
            let n = scratch[i + WIDTH].min(if i % WIDTH < WIDTH - 1 { scratch[i + 1] } else { 255 });
            scratch[i] = scratch[i].min(n.saturating_add(10));
        }
    }
    let out = &mut layer.data;
    for (i, q) in out.chunks_exact_mut(4).enumerate() {
        let v = area[i];
        let profile = if v == 240 && scratch[i] >= 4 {
            55u8.saturating_add(scratch[i]).max(88)
        } else {
            let value = if i >= WIDTH && i < area.len() - WIDTH && !i.is_multiple_of(WIDTH) && i % WIDTH != WIDTH - 1 {
                (4 * u16::from(v) + u16::from(area[i - 1]) + u16::from(area[i + 1]) + u16::from(area[i - WIDTH]) + u16::from(area[i + WIDTH])) / 8
            } else {
                u16::from(v)
            };
            (value * 17 / 30) as u8
        };
        let profile = if v >= 120 { profile.min(88u8.max(55u8.saturating_add(scratch[i]))) } else { profile };
        q.copy_from_slice(&[0, profile, 128, 128]);
    }
    if let Some(mask) = &mut layer.mask {
        let slope = |a: u8, b: u8| {
            let delta = i16::from(a.clamp(56, 80)) - i16::from(b.clamp(56, 80));
            (128 + delta * 90 / 24) as u8
        };
        for i in WIDTH + 1..area.len() - WIDTH - 1 {
            let j = 4 * i;
            out[j + 2] = slope(out[j - 3], out[j + 5]);
            out[j + 3] = slope(out[j + 1 - 4 * WIDTH], out[j + 1 + 4 * WIDTH]);
        }
        mask.update(out);
    }
    layer.version = layer.version.wrapping_add(1);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::log::model::{Lane, LanePoint};

    #[test]
    fn road_discs_clip_at_both_edges_without_wrapping_to_another_row() {
        let mut area = vec![240; WIDTH * HEIGHT];
        let row = ROW as usize;
        for (edge, other) in [(0, WIDTH - 1), (WIDTH - 1, 0)] {
            area.fill(240);
            disk(&mut area, (edge as f64 - COL) / SCALE, (row as f64 - ROW) / SCALE, 2.);
            assert_eq!(area[row * WIDTH + edge], 0);
            assert_eq!(area[(row - 6) * WIDTH + edge], 120);
            assert!(area.chunks_exact(WIDTH).all(|r| r[other] == 240));
        }
    }

    #[test]
    fn cropped_coverage_keeps_the_full_blur_at_either_edge_and_clears_old_pixels() {
        let mut log = Log::default();
        crate::analysis::route::add_pose(&mut log.poses, 0., 0, 0., 0., 0.);
        let mut shown = None;
        crate::analysis::world::World::default().section(&log, 0., &mut shown);
        let section = shown.unwrap();
        let mut scratch = vec![99; WIDTH * HEIGHT];
        let mut image = vec![255; 4 * WIDTH * HEIGHT];
        for col in [0, WIDTH / 2, WIDTH - 1, WIDTH] {
            let mut area = vec![240; WIDTH * HEIGHT];
            if col < WIDTH {
                for row in area.chunks_exact_mut(WIDTH) { row[col] = 0; }
            }
            let span = filter_coverage(&mut area, &mut scratch);
            let centre = &area[WIDTH * 8..WIDTH * 9];
            for (x, &v) in centre.iter().enumerate() {
                let want = if col < WIDTH && (2..WIDTH - 2).contains(&x) && x.abs_diff(col) <= 2 {
                    [90, 60, 15][x.abs_diff(col)]
                } else { 0 };
                assert_eq!(v, want, "line at {col}, sample {x}");
            }
            surroundings(&mut image, &area, &section, &mut scratch, span);
            let mut full = vec![0; image.len()];
            surroundings(&mut full, &area, &section, &mut scratch, 0..WIDTH);
            assert!(full == image, "line at {col}");
        }
    }

    #[test]
    fn overlapping_discs_match_a_distance_per_texel() {
        let plain = |area: &mut [u8], x: f64, z: f64, r: f64| {
            let (x, z, r) = (COL + SCALE * x, ROW + SCALE * z, r * SCALE);
            for (i, v) in area.iter_mut().enumerate() {
                let d = ((i % WIDTH) as f64 - x).hypot((i / WIDTH) as f64 - z) - r;
                *v = (*v).min((120.5 + 70. * d) as u8);
            }
        };
        let (mut fast, mut slow) = (vec![240; WIDTH * HEIGHT], vec![240; WIDTH * HEIGHT]);
        for i in 0..120 {
            let k = f64::from(i);
            let (x, z, r) = (50. * (k * 1.7).sin(), -50. + 75. * (k * 0.9).cos(), 0.02 * k * (k * 0.31).cos().abs() * 6.);
            disk(&mut fast, x, z, r);
            plain(&mut slow, x, z, r);
        }
        assert!(fast == slow);
    }

    #[test]
    fn a_line_runs_on_where_its_style_is_missing_for_a_few_metres() {
        let mut log = Log::default();
        for i in 0..60 {
            crate::analysis::route::add_pose(&mut log.poses, f64::from(i) * 0.1, 0, i as f32 * 2., 0., 0.);
        }
        let mut shown = None;
        crate::analysis::world::World::default().section(&log, 5.9, &mut shown);
        let mut section = shown.unwrap();
        for (missing, chains) in [(8, vec![40]), (9, vec![10, 21])] {
            for (i, s) in section.samples.iter_mut().enumerate() {
                let kind = if (20..20 + missing).contains(&i) { Kind::Unknown } else { Kind::Solid };
                s.lines = if (10..50).contains(&i) { vec![Line { x: 2., kind, confidence: 0.9 }] } else { vec![] };
            }
            let lines = lines(&section);
            assert_eq!(lines.iter().map(Vec::len).collect::<Vec<_>>(), chains);
            assert!(lines.iter().flatten().all(|p| p.1.kind == Kind::Solid));
        }
    }

    #[test]
    fn stopping_between_stations_keeps_pavement_under_the_car_after_a_gap() {
        let mut log = Log::default();
        for (time, x) in [(0., 0.), (0.1, 1.), (1., 10.), (1.1, 10.)] {
            crate::analysis::route::add_pose(&mut log.poses, time, 0, x, 0., 0.);
        }
        let mut shown = None;
        crate::analysis::world::World::default().section(&log, 1.1, &mut shown);
        let section = shown.unwrap();
        assert!(section.samples.iter().all(|s| !s.driven));
        let mut area = vec![0; WIDTH * HEIGHT];
        roads(&mut area, &section);
        let centre = ROW as usize * WIDTH + COL as usize;
        assert_eq!(area[centre], 0);
        assert_eq!(area[centre - 8 * WIDTH], 240);
    }

    #[test]
    fn shoulder_definition_is_local_to_a_supported_outer_edge() {
        let mut samples = vec![];
        let line = |x, kind| Line { x, kind, confidence: 1. };
        for i in -12..=12 {
            samples.push(Station {
                pose: PoseSample { east: f64::from(i) * 2., ..Default::default() },
                extent: [-2.5, 6.5],
                lines: vec![line(0., Kind::Centre), line(4., Kind::Centre), line(2., Kind::Solid)],
                ..Default::default()
            });
        }
        let at = |x| (COL + SCALE * x) as f32;
        let row = ROW as usize;
        let weak = shoulders(&PoseSample::default(), &samples);
        assert!(weak[row][0].strength(at(-2.)) < 0.3);
        assert!(weak[row][1].strength(at(6.)) < 0.3);
        for s in &mut samples { s.lines.push(line(-2., Kind::Solid)); }
        let strong = shoulders(&PoseSample::default(), &samples);
        assert!(strong[row][0].strength(at(-2.)) > 0.98);
        assert!(strong[row][0].strength(at(-15.)) < 0.01);
        assert_eq!(strong[row][1].weight, weak[row][1].weight);
        assert_eq!(strong[0][0].weight, 0.);
    }

    #[test]
    fn shoulders_are_drawn_wherever_they_have_strength() {
        for k in 0..400 {
            let at = |s: f32| Shoulder { position: 128. + 190. * (k as f32 * s).sin(), weight: (k % 7) as f32 / 6. };
            let edges = [at(1.3), at(0.7)];
            let mut row = vec![0; 4 * WIDTH];
            define(&mut row, edges);
            for (i, p) in row.chunks_exact(4).enumerate() {
                let [a, b] = edges.map(|e| e.strength(i as f32));
                assert_eq!(p, [0, 0, 0, (255. * a.max(b)) as u8]);
            }
        }
    }

    #[test]
    fn aprons_change_nothing_outside_the_part_they_report() {
        let mut layer = crate::analysis::surface::Layer::coverage();
        let (mut previous, mut apron) = (vec![0; WIDTH * HEIGHT], vec![0; WIDTH * HEIGHT]);
        let mut resident = layer.data.clone();
        for k in 0..12 {
            let x = 10. + 0.3 * k as f32;
            let tracks = [crate::analysis::velocity::test_track(1, 1, x, 8., 0.), crate::analysis::velocity::test_track(2, 1, 40., -9., 0.)];
            let part = aprons(&mut layer, &tracks[..k % 3], &mut previous, &mut apron);
            if let Some([columns, rows]) = part {
                for j in rows {
                    let row = 4 * (j * WIDTH + columns.start)..4 * (j * WIDTH + columns.end);
                    resident[row.clone()].copy_from_slice(&layer.data[row]);
                }
            }
            assert!(resident == layer.data && previous == apron);
            assert!(layer.data.chunks_exact(4).zip(&apron).all(|(p, &v)| p[1] == v));
        }
    }

    #[test]
    fn draws_lane_splines_without_creating_observations() {
        let mut log = Log::default();
        for y in [0.0, 2.0, -2.0] {
            for x in [-10.0, 30.0] {
                log.lanes.points.push(LanePoint { x, y, dx: 40.0, dy: 0.0 });
            }
        }
        log.lanes.packets.stage(Lane { ego: true, start: 0, len: [2; 3], styles: [4, 6] }).unwrap();
        log.lanes.packets.commit(0.0, ());
        crate::analysis::route::add_pose(&mut log.poses, 0., 0, 0., 0., 0.);
        let mut world = crate::analysis::world::World::default();
        let mut section = None;
        world.section(&log, 0., &mut section);
        let mut area = vec![0; WIDTH * HEIGHT];
        let mut scratch = area.clone();
        let mut section = section.unwrap();
        estimate(&mut area, &log, &section);
        let i = (ROW - 10. * SCALE).round() as usize * WIDTH + COL as usize;
        assert_eq!((area[i], area[i + 15]), (0, 240));
        let mut surface = crate::analysis::surface::Surface::new(false);
        let layer = &mut surface.layers[0];
        encode(layer, &area, &mut scratch);
        assert!(layer.data[4 * i + 1] < 10 && layer.data[4 * (i + 15) + 1] > 100);
        // A separate carriageway gets asphalt while the gap stays clear.
        let o = &section.origin;
        let point = |f: f64| [
            o.east + f * o.heading.cos() + 8. * o.heading.sin(),
            o.north + f * o.heading.sin() - 8. * o.heading.cos(),
        ];
        section.branches.push(crate::analysis::world::Branch { a: point(5.), b: point(15.), radius: 2. });
        flat(layer, &log, &section, &mut area, &mut scratch);
        assert_eq!(layer.data[4 * i], 240);
        assert_eq!(layer.data[4 * (i + 24)], 240);
        assert_eq!(layer.data[4 * (i + 12)], 0);
        assert!(log.raster.is_empty());
        let painted = |meters| {
            let mut hit = false;
            boundaries(&log, 0, meters, false, |a, b| {
                hit |= a[0] > 0.0 && a[1] >= -2.0 && b[1] <= -2.0;
            });
            hit
        };
        assert!(painted(0.0));
        assert!(!painted(4.0));
        assert!(painted(9.0));
    }

    #[test]
    fn stationary_and_crossing_cars_support_asphalt_without_paint_or_a_bridge() {
        use crate::analysis::velocity::test_track;
        let mut log = Log::default();
        crate::analysis::route::add_pose(&mut log.poses, 0., 0, 0., 0., 0.);
        let stopped = test_track(1, 1, 7., -3.7, 0.);
        let crossing = test_track(2, 8, 20., 12., std::f32::consts::FRAC_PI_2);
        let walker = test_track(3, 7, 10., 8., 0.);
        for t in [stopped, crossing, walker] {
            log.tracks.stage(t).unwrap();
        }
        log.tracks.commit(0., ());
        let mut section = None;
        crate::analysis::world::World::default().section(&log, 0., &mut section);
        let section = section.unwrap();
        let mut surface = crate::analysis::surface::Surface::new(false);
        let layer = &mut surface.layers[0];
        let mut area = vec![0; WIDTH * HEIGHT];
        let mut scratch = area.clone();
        flat(layer, &log, &section, &mut area, &mut scratch);
        aprons(layer, log.tracks.items(0), &mut area, &mut scratch);
        let coverage = |x: f64, y: f64| {
            let row = (ROW - x * SCALE).round() as usize;
            let col = (COL - y * SCALE).round() as usize;
            let idx = 4 * (row * WIDTH + col);
            layer.data[idx].max(layer.data[idx + 1])
        };
        for x in [-1., 1.] {
            for y in [-1., 1.] {
                assert!(coverage(7. + x * 1.7, -3.7 + y * 0.85) > 150);
                assert!(coverage(20. + x * 0.85, 12. + y * 1.7) > 150);
            }
        }
        assert_eq!(coverage(10., 8.), 0);
        assert_eq!(coverage(20., 4.), 0);
        // Repeated frames don't upload the texture again. Removing the
        // packet must also remove its support, even within a section.
        let version = layer.version;
        aprons(layer, log.tracks.items(0), &mut area, &mut scratch);
        assert_eq!(layer.version, version);
        aprons(layer, &[], &mut area, &mut scratch);
        assert_eq!(layer.version, version + 1);
        let i = (ROW - 20. * SCALE).round() as usize * WIDTH + (COL - 12. * SCALE) as usize;
        assert_eq!(layer.data[4 * i + 1], 0);
        markings(&section, |_, _, _| panic!("traffic inferred a lane marking"));
    }

    fn recording() -> Log {
        use std::io::Read;

        let mut file = std::fs::File::open(std::env::var("FSDVIZ_FSDLOG").unwrap()).unwrap();
        let mut builder = crate::log::LogBuilder::new();
        let mut buf = vec![0; 1 << 20];
        loop {
            let n = file.read(&mut buf).unwrap();
            if n == 0 { break; }
            builder.push(&buf[..n]);
        }
        let log = builder.finish().unwrap();
        assert!(log.warning.is_empty());
        log
    }

    /// Display consistency, not an independent prediction. Check points
    /// near all four wheels on the actual flat mask, including stopped cars.
    #[test]
    #[ignore = "needs FSDVIZ_FSDLOG recording"]
    fn road_coverage_display() {
        use crate::analysis::pose::{display_pose, through, Poses};
        use crate::analysis::traffic_body::shape;
        use crate::analysis::velocity::velocity;
        use crate::analysis::world::World;

        let log = recording();
        let mut world = World::default();
        let mut shown = None;
        let mut area = vec![0; WIDTH * HEIGHT];
        let mut scratch = area.clone();
        let mut surface = crate::analysis::surface::Surface::new(false);
        let layer = &mut surface.layers[0];
        let mut bins = [(0usize, 0usize); 2];
        for i in 0..(log.duration * 2.) as usize {
            let time = i as f64 / 2. + 0.25;
            let Some(idx) = log.tracks.sample(time) else { continue };
            if log.raster.sample(time).is_some() || log.lanes.packets.index_at(time).is_none() { continue; }
            let Some(p) = display_pose(&log, Poses::Local(through(&log.poses, time)), time, false) else { continue };
            let changed = world.section(&log, time, &mut shown);
            let Some(section) = &shown else { continue };
            if changed {
                flat(layer, &log, section, &mut area, &mut scratch);
            }
            let r = relative(Some(&p), Some(&section.origin));
            layer.transform = [r.c, r.s, r.dx, r.dz];
            let drawn = crate::analysis::track_motion::display_tracks(
                &log.tracks, through(&log.poses, time), time, Some(&p), crate::analysis::pose::Sampling::Live, false,
            );
            let tracks = drawn.as_ref();
            let raw = log.tracks.items(idx);
            assert_eq!(tracks.len(), raw.len());
            for (a, b) in tracks.iter().zip(raw) {
                assert_eq!(a.id, b.id);
                assert!((a.x - b.x).hypot(a.y - b.y) <= 0.1201);
            }
            aprons(layer, tracks, &mut area, &mut scratch);
            let speed = log.speed.sample(time).map(|&v| f64::from(v));
            let yaw = log.motion.sample(time).map(|v| f64::from(v.yaw_rate));
            for t in tracks {
                if shape(t).vehicle().is_none() || !(-10.0..55.).contains(&t.x) || t.y.abs() > 25. { continue; }
                let (s, c) = f64::from(t.yaw).sin_cos();
                let paved = |(side, end): (f64, f64)| {
                    let x = side * 0.4 * f64::from(t.width);
                    let z = end * 0.34 * f64::from(t.length);
                    let (x, z) = (-f64::from(t.y) + x * c - z * s, -f64::from(t.x) + z * c + x * s);
                    let col = (COL + (r.dx + x * r.c + z * r.s) * SCALE).round();
                    let row = (ROW + (r.dz + z * r.c - x * r.s) * SCALE).round();
                    if !(0.0..WIDTH as f64).contains(&col) || !(0.0..HEIGHT as f64).contains(&row) { return false; }
                    let j = 4 * (row as usize * WIDTH + col as usize);
                    // At least 80% asphalt from one channel before fog or tile fade.
                    layer.data[j] >= 125 || layer.data[j + 1] >= 204
                };
                let moving = velocity(t, speed, yaw).speed.is_some_and(|v| v >= 7.);
                let bin = &mut bins[usize::from(moving)];
                bin.0 += usize::from([(-1., -1.), (-1., 1.), (1., -1.), (1., 1.)].into_iter().all(paved));
                bin.1 += 1;
            }
        }
        assert!(bins.iter().any(|(_, count)| *count > 0), "needs vehicle tracks and local poses outside raster coverage");
        for (label, (hits, total)) in ["slow or unknown", "moving"].into_iter().zip(bins) {
            eprintln!("{label}: {hits}/{total} nearby vehicle samples with all four wheel areas on asphalt");
        }
    }

    /// Sample twice per second and remove 200 ms of traffic around
    /// each sample from reconstruction. Coverage is a consistency check,
    /// not surveyed road truth. Report area too so expansion is visible.
    #[test]
    #[ignore = "needs FSDVIZ_FSDLOG recording"]
    fn road_coverage() {
        use crate::analysis::pose::pose_at;
        use crate::analysis::velocity::velocity;
        use crate::analysis::world::World;
        let mut log = recording();
        let tracks = std::mem::take(&mut log.tracks);
        for i in 0..tracks.len() {
            let time = tracks.time(i);
            if ((time * 2.).fract() - 0.5).abs() >= 0.2 {
                for &item in tracks.items(i) {
                    log.tracks.stage(item).unwrap();
                }
                log.tracks.commit(time, ());
            }
        }
        let mut world = World::default();
        let mut shown = None;
        let mut area = vec![0; WIDTH * HEIGHT];
        let mut elapsed = Vec::new();
        let mut ranges = [(0usize, 0usize); 3];
        let (mut misses, mut total, mut paved, mut sections) = (0, 0, 0usize, 0);
        for i in 0..(log.duration * 2.) as usize {
            let time = i as f64 / 2. + 0.25;
            let Some(idx) = tracks.sample(time) else { continue };
            let ts = tracks.time(idx);
            if time - ts >= 0.1 || log.raster.sample(ts).is_some() { continue; }
            let Some(p) = pose_at(crate::analysis::pose::through(&log.poses, ts), ts) else { continue };
            let start = std::time::Instant::now();
            let changed = world.section(&log, ts, &mut shown);
            let Some(section) = &shown else { continue };
            if changed {
                estimate(&mut area, &log, section);
                elapsed.push(start.elapsed().as_secs_f64() * 1000.);
                paved += area.iter().filter(|&&v| v < 120).count();
                sections += 1;
            }
            let r = relative(Some(&p), Some(&section.origin));
            let speed = log.speed.sample(ts).map(|&v| f64::from(v));
            let yaw = log.motion.sample(ts).map(|v| f64::from(v.yaw_rate));
            for t in tracks.items(idx) {
                if !matches!(t.kind, 1..=5 | 8..=18) || !velocity(t, speed, yaw).speed.is_some_and(|v| (7.0..185.).contains(&v)) {
                    continue;
                }
                let (f, l) = (f64::from(t.x), f64::from(t.y));
                let x = (COL + (r.dx - l * r.c - f * r.s) * SCALE).round();
                let z = (ROW + (r.dz - f * r.c + l * r.s) * SCALE).round();
                if (0.0..WIDTH as f64).contains(&x) && (0.0..HEIGHT as f64).contains(&z) {
                    total += 1;
                    let miss = usize::from(area[z as usize * WIDTH + x as usize] >= 120);
                    misses += miss;
                    let bin = &mut ranges[usize::from(f >= 40.) + usize::from(f >= 80.)];
                    bin.0 += miss;
                    bin.1 += 1;
                }
            }
        }
        assert!(total > 0, "needs moving tracks and local poses outside raster coverage");
        elapsed.sort_unstable_by(f64::total_cmp);
        let ms = |percent| elapsed[elapsed.len() * percent / 100];
        eprintln!("Road rebuild including mask, median {:.2} ms, p95 {:.2} ms", ms(50usize), ms(95usize));
        for (label, (n, count)) in ["behind or <40 m", "40–80 m", "≥80 m"].into_iter().zip(ranges) {
            eprintln!("{label}: {n}/{count} misses");
        }
        eprintln!("{misses}/{total} held-out moving centres outside road, {paved} road pixels across {sections} sections");
    }
}
