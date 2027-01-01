//! Lane packets registered with each other and voted into stations.
use super::{Axes, Kind, Line, Station, Votes};
use crate::analysis::pose::{pose_at, PoseSample, Relative};
use crate::analysis::route::Pose;
use crate::log::{LanePoint, Log};

// Evaluate the logged cubic Hermite spline at a cross-section through
// the target station. Only accept crossings inside the measured segment.
pub(super) fn crossing(knots: &[LanePoint], t: Relative, z: f64) -> Option<f64> {
    let depth = |p: &LanePoint| t.dz + t.c * -f64::from(p.x) - t.s * -f64::from(p.y) - z;
    let transform = |p: &LanePoint| {
        let (x, y, dx, dy) = (-f64::from(p.y), -f64::from(p.x), -f64::from(p.dy), -f64::from(p.dx));
        [t.dx + t.c * x + t.s * y, depth(p), t.c * dx + t.s * dy, t.c * dy - t.s * dx]
    };
    // Few segments reach the station. Transform the rest of a knot only then.
    let mut end = depth(knots.first()?);
    for pair in knots.windows(2) {
        let start = std::mem::replace(&mut end, depth(&pair[1]));
        if !(start >= 0. && end <= 0. && (0.01..160.).contains(&(start - end))) {
            continue;
        }
        let (a, b) = (transform(&pair[0]), transform(&pair[1]));
        let at = |u: f64, i: usize| {
            let v = 1. - u;
            a[i] * (1. + 2. * u) * v * v + b[i] * (1. + 2. * v) * u * u + u * v * (v * a[i + 2] - u * b[i + 2])
        };
        // Lane knots are usually almost linear in the longitudinal
        // direction. Start at the chord intersection and refine inside
        // a bracket. A flat derivative falls back to bisection.
        let (mut lo, mut hi) = (0., 1.);
        let mut u = a[1] / (a[1] - b[1]);
        for _ in 0..12 {
            let residual = at(u, 1);
            if residual.abs() < 0.001 {
                break;
            }
            if residual > 0. {
                lo = u;
            } else {
                hi = u;
            }
            let derivative = 6. * u * (1. - u) * (b[1] - a[1])
                + (1. - u) * (1. - 3. * u) * a[3] + u * (3. * u - 2.) * b[3];
            let step = u - residual / derivative;
            u = if step > lo && step < hi { step } else { (lo + hi) * 0.5 };
        }
        let x = at(u, 0);
        if x.abs() < 20. {
            return Some(x);
        }
    }
    None
}

/// One lane packet.
pub(super) struct Frame {
    pub(super) axes: Axes,
    pub(super) packet: usize,
}

fn lines<const EDGES: bool>(log: &Log, f: &Frame, to: &Axes, z: f64, emit: impl FnMut(f64, Kind)) {
    lane_lines::<EDGES>(log, f.packet, to.relative(&f.axes), z, emit);
}

/// Lane centres and boundaries across one row in the caller's frame.
pub(crate) fn lane_lines<const EDGES: bool>(log: &Log, packet: usize, t: Relative, z: f64, mut emit: impl FnMut(f64, Kind)) {
    if t.c < 0.7 {
        return;
    }
    // A single style 5 also occurs at ordinary edges. Only a left and
    // right report from different lanes can describe a shared divider.
    let mut dividers = [[None; 2]; 10];
    for (i, l) in log.lanes.packets.items(packet).iter().take(10).enumerate() {
        let [mid, left, right] = log.lanes.lines(l);
        if let Some(x) = crossing(mid, t, z) {
            emit(x, Kind::Centre)
        }
        if !EDGES {
            continue;
        }
        for (side, (edge, style)) in [left, right].into_iter().zip(l.styles).enumerate() {
            if let Some(x) = crossing(edge, t, z) {
                if style == 5 {
                    dividers[i][side] = Some(x);
                    continue;
                }
                emit(
                    x,
                    match crate::log::Lane::paint(style) {
                        Some(true) => Kind::Solid,
                        Some(false) => Kind::Broken,
                        None => Kind::Unknown,
                    },
                );
            }
        }
    }
    if EDGES {
        for (i, pair) in dividers.iter().enumerate() {
            for (side, &x) in pair.iter().enumerate() {
                let Some(x) = x else { continue };
                let shared = dividers.iter().enumerate().any(|(j, other)| {
                    i != j && other[1 - side].is_some_and(|u| (x - u).abs() < 0.25)
                });
                emit(x, if shared { Kind::Double } else { Kind::Solid });
            }
        }
    }
}

// A small local pose graph. Constrain each observation by matching the
// lanes in overlapping views at two baselines. Solve the lateral/yaw
// normal equations with an odometry prior; longitudinal drift cannot be
// determined from parallel stripes. Never alter the recorded ego trace.
pub(super) fn register(log: &Log, frames: &mut [Frame]) {
    let moved: Vec<_> = frames.iter().enumerate().map(|(i, f)| {
        let (mut a, mut b, mut c, mut x, mut y) = (5., 0., 1500., 0., 0.);
        for z in [-5., 5.] {
            let mut own = Vec::new();
            lines::<false>(log, f, &f.axes, z, |x, _| own.push(x));
            for other in &frames[i.saturating_sub(3)..(i + 4).min(frames.len())] {
                if other.packet == f.packet {
                    continue;
                }
                lines::<false>(log, other, &f.axes, z, |v, _| {
                    let Some(delta) = own.iter().map(|&u| v - u).min_by(|u, v| u.abs().total_cmp(&v.abs())) else { return };
                    let w = (1. - (delta / 0.75).powi(2)).max(0.);
                    a += w;
                    b += w * z;
                    c += w * z * z;
                    x += w * delta;
                    y += w * z * delta;
                });
            }
        }
        let den = a * c - b * b;
        let dx = ((c * x - b * y) / den).clamp(-0.35, 0.35);
        let angle = ((a * y - b * x) / den).clamp(-0.018, 0.018);
        let Axes { pose, sin, cos } = f.axes;
        PoseSample { east: pose.east + sin * dx, north: pose.north - cos * dx, heading: pose.heading + angle, ..pose }
    }).collect();
    for (f, pose) in frames.iter_mut().zip(moved) { f.axes = Axes::new(pose); }
}

pub(super) fn lane_votes(log: &Log, frames: &[Frame], axes: &Axes, s: &mut Station, votes: &mut Votes) {
    let mut last = None;
    for f in frames {
        let distance = (f.axes.pose.meters - s.pose.meters).abs();
        let reach = if s.driven { 20. } else { 95. };
        if distance > reach || Some(f.packet) == last {
            continue;
        }
        last = Some(f.packet);
        let w = 1. / (1. + (distance / 7.).powi(2));
        votes.total += w;
        let start = votes.lanes.len();
        lines::<true>(log, f, axes, 0., |x, k| {
            // Adjacent lanes typically report the same edge twice.
            if !votes.lanes[start..].iter().any(|&(u, kind, _)| (kind == Kind::Centre) == (k == Kind::Centre) && (x - u).abs() < 0.25) {
                votes.lanes.push((x, k, w));
            }
        });
    }
    votes.lanes.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    for centre in [false, true] {
        let mut iter = votes.lanes.iter().filter(|v| (v.1 == Kind::Centre) == centre).peekable();
        while let Some(&(start, _, _)) = iter.peek().copied() {
            let (mut double, mut pairs) = (0., 0);
            let (mut x, mut solid, mut broken, mut n) = (0., 0., 0., 0.);
            while let Some(&(u, k, w)) = iter.next_if(|v| v.0 - start < 0.9) {
                x += u * w;
                n += w;
                if k == Kind::Double {
                    double += w;
                    pairs += 1;
                }
                if matches!(k, Kind::Solid | Kind::Double) {
                    solid += w
                }
                if k == Kind::Broken {
                    broken += w
                }
            }
            let confidence = (n / votes.total).min(1.);
            if confidence < 0.27 {
                continue;
            }
            let kind = if centre {
                Kind::Centre
            } else if solid.max(broken) < 0.5 * n {
                Kind::Unknown
            } else if pairs >= 3 && double >= 0.7 * n {
                Kind::Double
            } else if solid > broken {
                Kind::Solid
            } else {
                Kind::Broken
            };
            s.lines.push(Line { x: x / n, kind, confidence });
        }
    }
}

// Align a single set of observations across the whole visible area.
pub(super) fn lane_frames<P: Pose>(log: &Log, r: &[P], first: usize) -> Vec<Frame> {
    let mut frames = vec![];
    let mut meters = f64::INFINITY;
    let mut time = f64::INFINITY;
    let stream = &log.lanes.packets;
    // Start at the playhead so a long stationary interval cannot crowd
    // out the most recent observations.
    for p in r[first..].iter().rev().step_by((r.len() - first).div_ceil(3000)) {
        if meters - p.meters() < 1.9 && time - p.time() < 1. {
            continue;
        }
        let Some(packet) = stream.sample(p.time()).filter(|&i| stream.time(i) >= r[0].time()) else { continue };
        let Some(pose) = pose_at(r, stream.time(packet)) else { continue };
        meters = p.meters();
        time = p.time();
        frames.push(Frame { axes: Axes::new(pose), packet });
        if frames.len() >= 384 {
            break;
        }
    }
    frames.reverse();
    register(log, &mut frames);
    frames
}
