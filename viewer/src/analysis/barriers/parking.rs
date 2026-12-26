//! A park-assist contour has no heights. It can contradict the placement
//! of a remembered wall, but cannot establish that a wall exists.
use super::outline::Lip;
use crate::analysis::clearance::{correcting, Contour};
use crate::analysis::geometry::smoothstep;
use crate::analysis::parking::CONTOUR_ORIGIN;
use crate::analysis::pose::{crosses_pose_gap, pose_at, through, PoseSample};
use crate::analysis::route::route_index;
use crate::log::{ape::REVERSE, Log};
use glam::Vec2;

/// A straight row of confirmed returns, in the same grid as the road.
#[derive(Clone, Copy)]
struct Row {
    mid: Vec2,
    out: Vec2,
}

impl Row {
    fn from(points: &[Vec2], centre: Vec2) -> Option<Self> {
        let (first, last) = (points[0], points[points.len() - 1]);
        let chord = last - first;
        if chord.length_squared() < 0.25 { return None; }
        let normal = chord.normalize().perp();
        if points.iter().any(|p| (*p - first).dot(normal).abs() > 0.08) { return None; }
        let mid = (first + last) * 0.5;
        Some(Self { mid, out: normal * (mid - centre).dot(normal).signum() })
    }

    fn agrees(self, other: Self) -> bool {
        let d = other.mid - self.mid;
        self.out.dot(other.out) > 0.99 && d.length_squared() < 16.
            && d.dot(self.out).abs().max(d.dot(other.out).abs()) < 0.4
    }
}

fn rows(log: &Log, i: usize, axle: Vec2, facing: Vec2, mut add: impl FnMut(Row)) {
    let centre = axle - facing * CONTOUR_ORIGIN[1] as f32;
    log.with_proximity(i, |ring, cm| {
        let Some(cm) = cm else { return };
        let c = Contour { ring, cm: Some(cm) };
        let mut hits: Vec<_> = c.segments().filter_map(|(k, [[x, z], _], _)| {
            let point = axle + facing.perp() * x as f32 - facing * z as f32;
            (c.confirmed(k) && point.distance_squared(centre) < 25.).then_some(point)
        }).collect();
        // The front of the car straddles the wrap of the contour.
        let near = |a: &Vec2, b: &Vec2| a.distance_squared(*b) < 0.25;
        if let Some(i) = hits.windows(2).position(|w| !near(&w[0], &w[1])) {
            hits.rotate_left(i + 1);
        }
        for row in hits.chunk_by(near).filter(|r| r.len() >= 5) {
            if let Some(row) = Row::from(row, centre) { add(row); }
        }
    });
}

/// Sample a fixed interval of past contours at the scan pose. Seeking and
/// playback see the same history. A long stop cannot add work per fit.
pub(super) fn constrain(log: &Log, car: &PoseSample, axle: Vec2, facing: Vec2, lines: &mut [Vec<Lip>]) {
    if log.gear_at(car.time) != REVERSE && !correcting(log, car.time) { return; }
    let centre = axle - facing * CONTOUR_ORIGIN[1] as f32;
    let poses = through(&log.poses, car.time);
    let mut after = route_index(poses, car.time);
    let mut samples: Vec<(Row, usize, f32)> = vec![];
    for step in 0..=20 {
        let target = car.time - step as f64 * 0.25;
        let Some(i) = log.proximity_index_at(target) else { break };
        let time = log.proximity_time(i);
        if target - time >= 0.1 { continue; }
        let (at, forward, travel) = if time == car.time { (axle, facing, 0.) } else {
            let i = route_index(poses, time);
            if crosses_pose_gap(poses, i, after) { break; }
            after = i;
            let Some(p) = pose_at(poses, time) else { break };
            let travel = (car.meters - p.meters) as f32;
            if travel > 9. { break; }
            let at = axle + Vec2::new((p.east - car.east) as f32, (car.north - p.north) as f32);
            (at, Vec2::from_angle(-p.heading as f32), travel)
        };
        rows(log, i, at, forward, |row| samples.push((row, step, travel)));
    }
    // A single view can clear the wall now. Holding it through a gap
    // requires agreement across several distinct contour packets.
    let mut moved = vec![];
    while !samples.is_empty() {
        let (first, age, travel) = samples.remove(0);
        let (mut mid, mut out, mut weight, mut count, mut last) = (first.mid, first.out, 1., 1, age);
        samples.retain(|&(row, step, distance)| {
            if !first.agrees(row) { return true; }
            if last != step {
                let w = 1. / (1. + (step - age) as f32 * 0.5 + 3. * (distance - travel).abs());
                mid += row.mid * w;
                out += row.out * w;
                weight += w;
                count += 1;
                last = step;
            }
            false
        });
        if age != 0 && count < 3 { continue; }
        // Fade before the oldest supporting reports leave the window.
        let strength = 1. - ((age as f32 - 2.) / 15.).max((travel - 1.) / 6.).clamp(0., 1.);
        if strength > 0. { constrain_row(lines, centre, Row { mid: mid / weight, out: out.normalize() }, strength, &mut moved); }
    }
}

/// Match the nearest facing panel whose perpendicular foot lies inside
/// it. A nearer row might be a parked vehicle, so never pull a wall in.
fn constrain_row(lines: &mut [Vec<Lip>], centre: Vec2, row: Row, strength: f32, moved: &mut Vec<(usize, usize, usize)>) {
    let Row { mid, out: normal } = row;
    let high = |pair: &[Lip]| pair[0].height > 0.5 && pair[1].height > 0.5;
    let mut best = None;
    let mut depth = 1.8;
    for (index, line) in lines.iter().enumerate() {
        for (i, pair) in line.windows(2).enumerate().filter(|(_, pair)| high(pair)) {
            let a = pair[0].at;
            let edge = pair[1].at - a;
            let out = edge.normalize_or_zero().perp();
            if out.dot(normal) < 0.97 || (a - centre).dot(out) <= 0. { continue; }
            let t = (mid - a).dot(edge) / edge.length_squared();
            if !(0. ..=1.).contains(&t) { continue; }
            let foot = a + t * edge;
            let distance = (mid - foot).dot(out);
            if (-0.14..depth).contains(&distance) {
                depth = distance;
                best = Some((index, i, foot));
            }
        }
    }
    let Some((index, i, foot)) = best else { return };
    // Project a straight stretch onto one plane. Moving each point by a
    // fraction of a fixed shift leaves a bulge travelling with the car.
    let line = &mut lines[index];
    let straight = |pair: &[Lip]| high(pair) && (pair[1].at - pair[0].at).normalize_or_zero().perp().dot(normal) > 0.94;
    let start = i - line[..=i].windows(2).rev().take_while(|p| straight(p)).count();
    let end = i + 1 + line[i + 1..].windows(2).take_while(|p| straight(p)).count();
    // Newest observation wins over any conflicting history.
    if end - start < 2 || moved.iter().any(|&(n, a, b)| n == index && a < end && b > start) { return; }
    moved.push((index, start, end));
    // Keep corners joined. Only an open end can move as a whole.
    let closed = line[0].at == line[line.len() - 1].at;
    let a = (start > 0 || closed).then_some(line[start].at);
    let b = (end + 1 < line.len() || closed).then_some(line[end].at);
    for p in &mut line[start..=end] {
        let to_end = |at: Vec2| (p.at.distance(at) / 2.).min(1.);
        let weight = 1. - smoothstep(p.at.distance_squared(foot), 64., 196.);
        let shift = ((mid - p.at).dot(normal) + 0.14).clamp(0., 2.);
        p.at += normal * (strength * shift * weight * a.map_or(1., to_end).min(b.map_or(1., to_end)));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn confirmed_rays_across_the_wrap_hold_a_wall_through_a_reverse() {
        let facing = Vec2::from_angle(0.7);
        let wall = |height| (-30..=30).map(|i| Lip {
            at: facing * 4.2 - facing.perp() * (i as f32 * 0.5), height, ..Default::default()
        }).collect::<Vec<_>>();
        let mut log = Log::default();
        log.gears.push(0., REVERSE);
        let mut ring = [0; 720];
        let mut cm = [-1; 360];
        for i in -4i16..=4 {
            let k = i.rem_euclid(360) as usize;
            ring[2 * k] = 500;
            ring[2 * k + 1] = 10 * i;
            cm[k] = 130;
        }
        let read = |log: &Log, time, height| {
            let mut lines = [wall(height)];
            constrain(log, &PoseSample { time, ..Default::default() }, Vec2::ZERO, facing, &mut lines);
            lines.into_iter().next().unwrap()
        };
        log.proximity.push(0.05, ring);
        log.proximity_cm.push(0.05, [-1; 360]);
        assert_eq!(read(&log, 0.1, 1.), wall(1.));
        log.proximity.push(0.1, ring);
        log.proximity_cm.push(0.1, cm);
        assert_eq!(read(&log, 0.1, 0.15), wall(0.15));
        assert_eq!(read(&log, 0.3, 1.), wall(1.));
        let corrected = read(&log, 0.1, 1.);
        for p in &corrected[25..=35] { assert!((p.at.dot(facing) - 5.14).abs() < 1e-5); }
        assert_eq!(corrected[0], wall(1.)[0]);
    }

    #[test]
    fn an_opening_or_a_nearer_object_cannot_pull_a_wall() {
        let hit = |z| (-4..=4).map(|i| Vec2::new(i as f32 * 0.1, z)).collect::<Vec<_>>();
        let wall = |x| (0..10).map(|i| Lip { at: Vec2::new(x - i as f32, -4.), height: 1., ..Default::default() }).collect::<Vec<_>>();
        for (x, z) in [(5., -3.), (-1., -5.), (5., -6.)] {
            let mut lines = [wall(x)];
            constrain_row(&mut lines, Vec2::ZERO, Row::from(&hit(z), Vec2::ZERO).unwrap(), 1., &mut vec![]);
            assert_eq!(lines[0], wall(x));
        }
    }

    #[test]
    fn hold_repeated_observations_at_their_packet_poses_until_a_gap() {
        let mut log = Log::default();
        log.gears.push(0., REVERSE);
        for k in 0..=100 {
            let t = k as f64 / 100.;
            crate::analysis::route::add_pose(&mut log.poses, t, 0, t as f32, 0., 0.);
        }
        // The car advances one metre a second. Three reports show
        // the same wall. The next two packets are missing.
        for k in 0..=2 {
            let mut cm = [-1; 360];
            let mut ring = [0; 720];
            for i in 0..=8 {
                cm[i] = 150 - 25 * k;
                ring[2 * i] = 500 - 25 * k;
                ring[2 * i + 1] = 10 * (i as i16 - 4);
            }
            log.proximity.push(f64::from(k) * 0.25, ring);
            log.proximity_cm.push(f64::from(k) * 0.25, cm);
        }
        let fit = |log: &Log, time| {
            let pose = pose_at(&log.poses, time).unwrap();
            let mut lines = [(-12..=12).map(|i| Lip { at: Vec2::new(4.2, -0.5 * i as f32), height: 1., ..Default::default() }).collect()];
            constrain(log, &pose, Vec2::X * pose.east as f32, Vec2::X, &mut lines);
            lines[0][12].at.x
        };
        for t in [0.58, 0.75, 1.] { assert!((fit(&log, t) - 5.14).abs() < 0.001); }
        log.poses[60].gap = true;
        assert_eq!(fit(&log, 1.), 4.2);
    }

    #[test]
    fn a_long_face_stays_straight_without_breaking_a_corner_or_following_two_rows() {
        let lip = |x, y| Lip { at: Vec2::new(x, y), height: 1., ..Default::default() };
        let mut face: Vec<_> = (-16..=16).map(|i| lip(-0.5 * i as f32, -4. + 0.01 * i as f32)).collect();
        face.extend((1..=5).map(|i| lip(-8., -3.84 - 0.5 * i as f32)));
        let mut lines = [face.clone()];
        let mut moved = vec![];
        for y in [-5., -5.7] {
            let row = Row { mid: Vec2::new(0., y), out: Vec2::NEG_Y };
            constrain_row(&mut lines, Vec2::ZERO, row, 1., &mut moved);
        }
        for p in &lines[0][8..=24] { assert!((p.at.y + 5.14).abs() < 0.001); }
        assert_eq!(lines[0][32..], face[32..]);
        assert!(lines[0].windows(2).all(|p| p[0].at.distance(p[1].at) < 0.65));
    }
}
