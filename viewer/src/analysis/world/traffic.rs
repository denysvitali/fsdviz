//! What other road users show of the road: queues, oncoming and parallel
//! traffic, and the paths of those crossing.
use super::{project, transforms, Axes, Branch, Section, Votes, REACH, STATIONS, STEP, ZONE};
use crate::analysis::pose::{pose_at, PoseSample};
use crate::analysis::route::Pose;
use crate::analysis::velocity::velocity;
use crate::log::{Log, Track};
use std::cell::LazyCell;
use std::collections::{HashMap, HashSet};

// At a standstill a distance-only trace collapses to one point. Cars
// queued in the same direction provide evidence of a continuous surface
// even where the lane stream is empty. Reject isolated parked vehicles,
// opposing traffic and side streets. Never infer paint from this.
fn queue(tracks: &[Track]) -> Option<[f64; 4]> {
    let mut cars = vec![0.0];
    let (mut back, mut front) = (-4.0f64, 4.0f64);
    let mut inline = false;
    for t in tracks.iter().take(64) {
        if !matches!(t.kind, 1..=5 | 8..=18) || t.yaw.cos() < 0.96 || !(-15.0..=27.0).contains(&t.x) || t.y.abs() > 9.0 {
            continue;
        }
        inline |= t.y.abs() < 1.8;
        cars.push(-f64::from(t.y));
        back = back.min(f64::from(t.x) - 3.0);
        front = front.max(f64::from(t.x) + 3.0);
    }
    if !inline || cars.len() < 3 {
        return None;
    }
    cars.sort_unstable_by(f64::total_cmp);
    let mut lo = cars.partition_point(|x| *x < 0.0);
    let mut hi = lo;
    while lo > 0 && cars[lo] - cars[lo - 1] < 4.6 { lo -= 1; }
    while hi + 1 < cars.len() && cars[hi + 1] - cars[hi] < 4.6 { hi += 1; }
    Some([back, front, cars[lo], cars[hi]])
}

fn eligible(t: &Track) -> bool {
    matches!(t.kind, 1..=5 | 8..=18) && (-84.0..=REACH as f32).contains(&t.x) && t.y.abs() <= 48.
}

// Consecutive sections reuse most of the same packets. Velocities, duplicate
// IDs, lights and queues are local to the packet. The pose, lane votes and
// every projection are still recomputed from the current prefix.
pub(super) struct Observations {
    lights: bool,
    pub(super) queue: Option<[f64; 4]>,
    moving: Vec<(usize, f64, bool)>,
}

impl Observations {
    fn new(log: &Log, time: f64, packet: &[Track]) -> Self {
        let speed = log.speed.sample(time).map(|&v| f64::from(v));
        let yaw = log.motion.sample(time).map(|v| f64::from(v.yaw_rate));
        // Multiple lanes also occur at lights. A nearby signal and a
        // slow approach distinguish that case from a motorway queue.
        let lights = speed.is_some_and(|v| v < 55.) && log.signals.sample(time).is_some_and(|j| {
            log.signals.items(j).iter().any(|s| (0.0..60.).contains(&s.x) && s.y.abs() < 20.)
        });
        let queue = speed.filter(|&v| v < 10.).and_then(|_| queue(packet));
        let moving = packet.iter().enumerate().filter_map(|(i, t)| {
            if !eligible(t) { return None; }
            let v = velocity(t, speed, yaw).speed.filter(|v| (7.0..185.).contains(v))?;
            let unique = packet.iter().filter(|o| o.id == t.id).nth(1).is_none();
            Some((i, v, unique))
        }).collect();
        Self { lights, queue, moving }
    }
}

pub(super) fn traffic<P: Pose>(log: &Log, r: &[P], t0: f64, axes: &[Axes], section: &mut Section, votes: &mut [Votes], cache: &mut HashMap<usize, Observations>) {
    let t1 = section.origin.time;
    let stream = &log.tracks;
    let first = stream.index_at(t0).unwrap_or(0);
    let end = stream.index_at(t1).map_or(0, |i| i + 1);
    let mut last = f64::NEG_INFINITY;
    let mut previous: Option<(&[Track], PoseSample)> = None;
    // Count repeated crossings once per metre of observed ground.
    let mut seen = HashSet::new();
    // Keep crossing support local. Traffic on a neighbouring ramp
    // cannot be used to connect an unrelated junction.
    let mut approaches = Vec::new();
    let mut crossings = [0usize; STATIONS.div_ceil(ZONE) + 1];
    let shift = (section.samples[0].pose.meters / STEP).round().rem_euclid(ZONE as f64) as usize;
    if first >= end {
        return;
    }
    // Keep recent motion at higher resolution, including the latest
    // packet. A long stop must not decimate away a newly arriving car.
    let latest = end - 1;
    let tail = stream.index_at(t1 - 0.5).unwrap_or(first).max(first).min(latest);
    let stride = (tail - first).div_ceil(1600).max(1);
    cache.retain(|&i, _| (tail..end).contains(&i) || ((first..tail).contains(&i) && (i - first).is_multiple_of(stride)));
    for i in (first..tail).step_by(stride).chain(tail..end) {
        let time = stream.time(i);
        let interval = if i < tail { 0.105 } else { 0.05 };
        if time < t0 || (i != latest && time - last < interval) {
            continue;
        }
        let Some(p) = pose_at(r, time) else { continue };
        // Most packets of a quiet road have no car to place.
        let table = LazyCell::new(|| transforms(axes, &p));
        let packet = stream.items(i);
        let packet = &packet[..packet.len().min(64)];
        // Live input may still append speed, yaw or signals at the last timestamp.
        let pending;
        let observed: &Observations = if time < log.duration {
            cache.entry(i).or_insert_with(|| Observations::new(log, time, packet))
        } else {
            pending = Observations::new(log, time, packet);
            &pending
        };
        let (sin, cos) = p.heading.sin_cos();
        if let Some([back, front, lo, hi]) = observed.queue {
            for ((r, offset), v) in table.iter().zip(&mut *votes) {
                if r.c < 0.96 || !(back..=front).contains(offset) {
                    continue;
                }
                let x = r.dx - offset * r.s;
                v.signalled += usize::from(observed.lights);
                v.queue.push([x + lo * r.c - 2.0, x + hi * r.c + 2.0]);
            }
        }
        let prior_axes = LazyCell::new(|| previous.map(|(_, p)| p.heading.sin_cos()));
        for &(index, v, unique) in &observed.moving {
            let t = &packet[index];
            let (f, l) = (f64::from(t.x), f64::from(t.y));
            let point = [p.east + f * cos - l * sin, p.north + f * sin + l * cos];
            // Assign the path by along-track distance, independently of
            // the tangent projection below. An oblique crossing on a bend
            // need not project onto any of the nearby lane normals.
            let station = p.meters + f - section.samples[0].pose.meters;
            let crossing = t.yaw.cos().abs() < 0.93;
            let recent = t1 - time <= 4.;
            if (0.0..STEP * STATIONS as f64).contains(&station)
                && time - last <= 0.4 && seen.len() < 4096
                && unique
            {
                let index = (station / STEP) as usize;
                let zone = (index + shift) / ZONE;
                let expected = v / 3.6 * (time - last);
                let leg = previous.and_then(|(packet, pose)| {
                    let mut prior = packet.iter().filter(|o| o.id == t.id && eligible(o));
                    let old = prior.next().filter(|o| o.kind == t.kind && prior.next().is_none())?;
                    let (s, c) = (*prior_axes)?;
                    let (x, y) = (f64::from(old.x), f64::from(old.y));
                    let a = [pose.east + x * c - y * s, pose.north + x * s + y * c];
                    Branch::sweep(t, p.heading, a, point, expected)
                });
                if let Some(path) = leg {
                    if seen.insert((point[0].round() as i32, point[1].round() as i32)) {
                        if crossing {
                            crossings[zone] += 1;
                            section.branches.push(path);
                        } else if recent {
                            // Pave only the strip the vehicle occupied, never
                            // the space between it and the ego carriageway.
                            section.branches.push(path);
                        } else if observed.lights || !(section.samples[index].motorway || section.samples[index].multilane()) {
                            approaches.push((zone, path));
                        }
                    }
                }
            }
            let Some((k, x, z)) = project(&table[..], f, l) else { continue };
            let angle = p.heading - section.samples[k].pose.heading - f64::from(t.yaw);
            let along = angle.cos();
            if along.abs() > 0.93 && table[k].0.c > 0.75 {
                if along > 0. && (1.5..13.).contains(&x.abs()) && z.abs() < 2. {
                    let width = f64::from(t.width).clamp(1.5, 3.);
                    let side = usize::from(x > 0.);
                    for bin in votes.iter_mut().take(k + 3).skip(k.saturating_sub(2)) {
                        bin.parallel[side].push(x.abs() + 0.5 * width + 0.85);
                    }
                } else if along < 0. && x.abs() > 3. && z.abs() < 2. && v > 15. {
                    // Use each vehicle's yaw for a short interpolation at
                    // speed. Keep opposite lanes separate from the median.
                    let radius = if v > 55. { 7 } else { 2 };
                    for j in k.saturating_sub(radius)..(k + radius + 1).min(votes.len()) {
                        let t = table[j].0;
                        let x = t.dx - l * t.c - f * t.s;
                        let z = t.dz - f * t.c + l * t.s;
                        let a = section.samples[k].pose.heading - section.samples[j].pose.heading;
                        let slope = (angle + a).tan();
                        if slope.abs() < 0.32 && z.abs() < 15. {
                            votes[j].traffic[usize::from(x > 0.)].push(x - z * slope);
                        }
                    }
                }
            }
        }
        previous = Some((packet, p));
        last = time;
    }
    // Require several metres of observed crossing traffic before joining
    // approach paths. A solitary parallel track is not a junction.
    section.branches.extend(approaches.into_iter().filter_map(|(zone, path)| {
        (crossings[zone] >= 4).then_some(path)
    }));
}
