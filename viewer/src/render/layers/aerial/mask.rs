//! The road that imagery stays off: the driven path near the car and the
//! widths beside it.
use super::{half_widths, street_widths, MAX_POINTS, MAX_STEPS, PAD, PATH};
use crate::analysis::manoeuvre::manoeuvring;
use crate::analysis::pose::{with_poses, PoseSample, Poses};
use crate::analysis::route::{route_index, Pose};
use crate::log::model::Log;

/// The road imagery must stay off: a path in the scene frame and the
/// half-widths left and right of it. Preserve the photo in unmarked
/// parking areas. At road speed a gap in lane packets keeps the driven lane.
#[derive(Clone, Debug, PartialEq)]
pub struct RoadMask {
    pub points: Vec<[f32; 2]>,
    /// Left, right of the direction of travel, metres.
    pub half: [f64; 2],
}

impl RoadMask {
    /// Distance beyond the road's edge at scene (x, z), as aerial.wgsl.
    pub fn beyond(&self, x: f32, z: f32) -> f64 {
        self.beyond_widths(x, z, self.half)
    }

    pub(super) fn beyond_widths(&self, x: f32, z: f32, half: [f64; 2]) -> f64 {
        let mut best = f64::INFINITY;
        let mut side = 0;
        for w in self.points.windows(2) {
            let (a, b) = (glam::Vec2::from(w[0]), glam::Vec2::from(w[1]));
            let (ab, ap) = (b - a, glam::Vec2::new(x, z) - a);
            let t = (ap.dot(ab) / ab.length_squared().max(1e-6)).clamp(0.0, 1.0);
            // Compute a shared endpoint identically from either side.
            // At a change of direction, a one-ulp difference decides
            // which side of the street an entire patch of ground is on.
            let off = if t >= 1. { glam::Vec2::new(x, z) - b } else { ap - ab * t };
            let d = f64::from(off.length());
            let left = ab.perp_dot(ap) < 0.0;
            if d < best {
                best = d;
                side = usize::from(!left);
            }
        }
        best - half[side]
    }

    /// The mask at `time` for the car at `pose`.
    pub fn at(log: &Log, poses: Poses<'_>, pose: &PoseSample, time: f64) -> RoadMask {
        Self::along(log, time, || Self::route(log, poses, pose, time))
    }

    /// The mask at `time` about the [`Self::route`] there.
    pub fn along(log: &Log, time: f64, route: impl FnOnce() -> Vec<[f32; 2]>) -> RoadMask {
        let Some(half) = half_widths(log, time) else {
            return RoadMask { points: vec![], half: [0.0; 2] };
        };
        RoadMask { points: route(), half }
    }

    /// Manoeuvring (`still`), a pad along the driven path alone. It stays
    /// put on the ground, unlike the lanes guessed from there.
    pub fn settle(&mut self, still: f32, path: impl FnOnce() -> Vec<[f32; 2]>) {
        if still <= 0. { return; }
        if self.points.is_empty() {
            (self.points, self.half) = (path(), [PAD; 2]);
        }
        self.half = self.half.map(|h| h + (PAD - h) * f64::from(still));
    }

    /// The path from the car on, and from it back. Empty without lanes.
    pub fn split(&self) -> [Vec<[f32; 2]>; 2] {
        let car = self.points.iter().position(|p| p[1] <= 0.).unwrap_or(0);
        [self.points[car..].to_vec(), self.points.iter().take(car + 1).rev().copied().collect()]
    }

    /// Continue only the photo mask, never paint or the forecast. The
    /// observed spline must already follow the matched straight street.
    pub fn follow_street(&mut self, street: crate::scenery::street::Street) {
        self.half = street.half;
        let Some(&[x, z]) = self.points.last() else { return };
        if self.points.len() < MAX_POINTS && -z >= 15. && -z < street.straight && x.abs() < 1.2 {
            self.points.push([x, -street.straight.min(30. - z)]);
        }
    }

    /// Median road brightness from the aligned tiles. Sample five strips
    /// through the lanes. Blend the sunlit and shaded medians so neither
    /// an isolated car nor a few samples changing sides can cause a flash.
    pub fn asphalt(&self, field: &dyn crate::scenery::snap::photo::Field) -> Option<f64> {
        let mut samples = Vec::with_capacity(205);
        let mut shade = Vec::new();
        for z in -24..=16 {
            let centre = self.points.windows(2).find_map(|w| {
                let [[x, a], [y, b]] = [w[0], w[1]];
                let t = (z as f32 - a) / (b - a);
                (0.0..=1.0).contains(&t).then_some(f64::from(x + t * (y - x)))
            });
            let Some(x) = centre else { continue };
            for i in 0..5 {
                let side = (f64::from(i) + 0.5) / 5.0 * (self.half[0] + self.half[1]) - self.half[0];
                if let Some(v) = field.luma(x + side, f64::from(z)) {
                    if (60.0..=190.0).contains(&v) {
                        samples.push(v);
                    } else if (8.0..60.0).contains(&v) {
                        shade.push(v);
                    }
                }
            }
        }
        let total = samples.len() + shade.len();
        if samples.len() < 40 && total < 80 {
            return None;
        }
        fn median(values: &mut [f64], floor: f64) -> f64 {
            if values.is_empty() { return floor; }
            let mid = values.len() / 2;
            values.select_nth_unstable_by(mid, f64::total_cmp).1.clamp(floor, 165.)
        }
        let shadow = crate::analysis::terrain::smoothstep(shade.len() as f64 / total as f64, 0.4, 0.8);
        let light = median(&mut samples, 95.);
        let srgb = (light + shadow * (median(&mut shade, 46.) - light)) / 255.;
        Some(((srgb + 0.055) / 1.055).powf(2.4))
    }

    /// About the driven path alone, which holds still.
    pub fn on_route(route: Vec<[f32; 2]>) -> Self {
        Self { points: route, half: [PAD; 2] }
    }

    /// The driven path is also useful for bridge crossings without lane data.
    pub fn route(log: &Log, poses: Poses<'_>, pose: &PoseSample, time: f64) -> Vec<[f32; 2]> {
        Self::route_within(PATH, log, poses, pose, time)
    }

    /// Up to `reach` metres each way.
    pub fn route_within(reach: f64, log: &Log, poses: Poses<'_>, pose: &PoseSample, time: f64) -> Vec<[f32; 2]> {
        let mut ahead = with_poses!(poses, route => path(route, pose, 1, reach));
        let behind = with_poses!(poses, route => path(route, pose, -1, reach));
        // Live has no future poses: the ego lane shows the road ahead.
        if ahead.last().is_none_or(|p| -p[1] < 40.0) && manoeuvring(log, time) < 0.5 {
            let lane = with_poses!(poses, route => ego_lane(log, route, pose, time));
            // The lane centre may sit beside the car. Ease the lateral
            // difference in to keep the kerb continuous at the join.
            let [start, end] = ahead.last().copied().unwrap_or_default();
            for [x, z] in lane.into_iter().flatten().filter(|p| p[1] < end - 1.0) {
                let blend = crate::analysis::terrain::smoothstep(f64::from(end - z), 0., 9.) as f32;
                ahead.push([start + (x - start) * blend, z]);
            }
        }
        let mut points: Vec<[f32; 2]> = behind.into_iter().rev().collect();
        points.push([0.0, 0.0]);
        points.extend(ahead);
        if points.len() < 2 {
            points.push([0.0, -1.0]);
        }
        simplify(points)
    }
}

/// Scene-frame (x, z) of poses from the car's run within `reach`
/// metres, walking `dir` (+1 ahead, −1 behind), nearest first.
pub(super) fn path<P: Pose>(route: &[P], pose: &PoseSample, dir: i64, reach: f64) -> Vec<[f32; 2]> {
    // A replay can already have several reports beyond the displayed
    // pose. Putting them behind the car then joining back to (0, 0)
    // folds the path over and reverses left and right at its tip.
    let Some(i) = route_index(route, pose.time) else { return vec![] };
    let (s, c) = pose.heading.sin_cos();
    let mut out = vec![];
    let mut j = i as i64 + i64::from(dir > 0);
    for _ in 0..MAX_STEPS {
        let Some(p) = usize::try_from(j).ok().and_then(|j| route.get(j)) else { break };
        // A gap starts a new run: it ends the path either way.
        let next_gap = if dir > 0 { p.gap() } else { route.get(j as usize + 1).is_some_and(|q| q.gap()) && j as usize != i };
        if next_gap || (p.meters() - pose.meters).abs() > reach {
            break;
        }
        // The distance correction can also move the split a packet
        // either way. Leave the shared origin to the caller.
        if (p.meters() - pose.meters) * dir as f64 > 0.01 {
            let (e, n) = (p.east() - pose.east, p.north() - pose.north);
            out.push([(e * s - n * c) as f32, (-e * c - n * s) as f32]);
        }
        j += dir;
    }
    out
}

/// A dropped lane packet must not cut the ground off at the bumper.
/// Carry only the last 0.4 s of centreline, in the current pose frame.
pub(super) fn ego_lane<P: Pose>(log: &Log, route: &[P], pose: &PoseSample, time: f64) -> Option<Vec<[f32; 2]>> {
    use crate::analysis::pose::{crosses_pose_gap, interpolate, relative, Relative};
    let packets = &log.lanes.packets;
    let i = packets.sample(time)?;
    let (j, ego) = (i.saturating_sub(12)..=i).rev()
        .take_while(|&j| j == i || time - packets.time(j) <= 0.4)
        .find_map(|j| packets.items(j).iter().find(|l| l.ego).map(|lane| (j, lane)))?;
    let r = if i == j {
        Relative::default()
    } else {
        let t = packets.time(j);
        if crosses_pose_gap(route, route_index(route, t), route_index(route, time)) {
            return None;
        }
        relative(Some(&interpolate(route, t)?), Some(pose))
    };
    Some(super::super::road_wear::curve(log.lanes.lines(ego)[0]).into_iter()
        .map(|[x, z]| [(x * r.c + z * r.s + r.dx) as f32, (z * r.c - x * r.s + r.dz) as f32])
        .filter(|p| p[1] < 0.).collect())
}

/// A registration hint only, never a lane to draw while parking.
pub(in crate::render::layers) fn straight_exit(log: &Log, pose: &PoseSample, time: f64, held: f64, survey: impl FnOnce() -> crate::scenery::street::Survey) -> Option<crate::scenery::street::Street> {
    if !(10. ..18.).contains(log.speed.sample(time)?) || log.engaged.index_at(time).is_none_or(|i| *log.engaged.value(i) != 1) { return None; }
    let (_, plan) = crate::analysis::forecast::current_forecast(log, time)?;
    let section = crate::scenery::section::Section::at(log, time)?;
    let half = street_widths(log, time)?;
    let mut trace = path(&log.poses, pose, -1, 12.);
    trace.reverse();
    trace.push([0., 0.]);
    trace.extend(ego_lane(log, &log.poses, pose, time)?);
    survey().straight_exit(section, half, &trace, plan, held as f32)
}

/// Ramer–Douglas–Peucker down to [`MAX_POINTS`], loosening the tolerance
/// from 0.12 m until the path fits (then plain decimation).
pub(super) fn simplify(points: Vec<[f32; 2]>) -> Vec<[f32; 2]> {
    let mut tolerance = 0.12;
    for _ in 0..8 {
        if points.len() <= MAX_POINTS {
            break;
        }
        let mut keep = vec![false; points.len()];
        keep[0] = true;
        keep[points.len() - 1] = true;
        rdp(&points, 0, points.len() - 1, tolerance, &mut keep);
        let kept: Vec<_> = points.iter().zip(&keep).filter(|(_, k)| **k).map(|(p, _)| *p).collect();
        if kept.len() <= MAX_POINTS {
            return kept;
        }
        tolerance *= 2.0;
    }
    if points.len() <= MAX_POINTS {
        return points;
    }
    let step = points.len().div_ceil(MAX_POINTS - 1);
    let mut out: Vec<_> = points.iter().step_by(step).copied().collect();
    out.push(*points.last().unwrap());
    out.truncate(MAX_POINTS);
    out
}

fn rdp(points: &[[f32; 2]], a: usize, b: usize, tolerance: f32, keep: &mut [bool]) {
    // Explicit stack: a path is a few thousand points at most.
    let mut stack = vec![(a, b)];
    while let Some((a, b)) = stack.pop() {
        if b <= a + 1 {
            continue;
        }
        let (pa, pb) = (glam::Vec2::from(points[a]), glam::Vec2::from(points[b]));
        let ab = pb - pa;
        let (mut worst, mut at) = (0.0, a);
        for (k, p) in points.iter().enumerate().take(b).skip(a + 1) {
            let ap = glam::Vec2::from(*p) - pa;
            let t = (ap.dot(ab) / ab.length_squared().max(1e-6)).clamp(0.0, 1.0);
            let d = (ap - ab * t).length();
            if d > worst {
                (worst, at) = (d, k);
            }
        }
        if worst > tolerance {
            keep[at] = true;
            stack.push((a, at));
            stack.push((at, b));
        }
    }
}
