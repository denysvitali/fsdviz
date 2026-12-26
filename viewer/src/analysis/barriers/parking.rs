//! A park-assist contour has no heights. It can contradict the placement
//! of a remembered wall, but cannot establish that a wall exists.
use super::outline::Lip;
use crate::analysis::clearance::{correcting, Contour};
use crate::analysis::geometry::smoothstep;
use crate::analysis::parking::CONTOUR_ORIGIN;
use crate::log::{ape::REVERSE, Log};
use glam::Vec2;

/// Sample at the pose of the scan so the road, its planting and the wall
/// all move together. Only confirmed rays close to a manoeuvring car count.
pub(super) fn constrain(log: &Log, time: f64, axle: Vec2, facing: Vec2, lines: &mut [Vec<Lip>]) {
    if log.gear_at(time) != REVERSE && !correcting(log, time) { return; }
    // The overlay can hold a reading longer. Moving a wall requires a
    // reading from the scan pose, before the car travels much farther.
    let Some(i) = log.proximity_index_at(time).filter(|&i| time - log.proximity_time(i) < 0.1) else { return };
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
            constrain_row(lines, centre, row);
        }
    });
}

fn constrain_row(lines: &mut [Vec<Lip>], centre: Vec2, row: &[Vec2]) {
    let (first, last) = (row[0], row[row.len() - 1]);
    let chord = last - first;
    if chord.length_squared() < 0.25 { return; }
    let normal = chord.normalize().perp();
    if row.iter().any(|p| (*p - first).dot(normal).abs() > 0.08) { return; }
    let mid = (first + last) * 0.5;
    let normal = normal * (mid - centre).dot(normal).signum();
    // Match only a tall panel facing the car. Another object can stand
    // before a real wall, so a closer return never pulls one inward.
    let mut best = None;
    let mut depth = 1.8;
    for line in lines {
        for run in line.chunk_by_mut(|a, b| a.height > 0.5 && b.height > 0.5).filter(|r| r.len() >= 3) {
            for pair in run.windows(2) {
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
                    best = Some((run, foot, out));
                    break;
                }
            }
        }
    }
    let Some((run, foot, out)) = best else { return };
    // The wall's cap is 28.5 cm wide. Align the near edge, tapering the
    // correction to zero before the next stretch of the street.
    for p in run {
        let weight = 1. - smoothstep(p.at.distance_squared(foot), 9., 64.);
        p.at += out * ((depth + 0.14) * weight);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn confirmed_rays_across_the_wrap_hold_a_wall_through_a_reverse() {
        let facing = Vec2::from_angle(0.7);
        let wall = |height| (-20..=20).map(|i| Lip {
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
            constrain(log, time, Vec2::ZERO, facing, &mut lines);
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
        for p in &corrected[15..=25] { assert!((p.at.dot(facing) - 5.14).abs() < 1e-5); }
        assert_eq!(corrected[0], wall(1.)[0]);
    }

    #[test]
    fn an_opening_or_a_nearer_object_cannot_pull_a_wall() {
        let hit = |z| (-4..=4).map(|i| Vec2::new(i as f32 * 0.1, z)).collect::<Vec<_>>();
        let wall = |x| (0..10).map(|i| Lip { at: Vec2::new(x - i as f32, -4.), height: 1., ..Default::default() }).collect::<Vec<_>>();
        for (x, z) in [(5., -3.), (-1., -5.), (5., -6.)] {
            let mut lines = [wall(x)];
            constrain_row(&mut lines, Vec2::ZERO, &hit(z));
            assert_eq!(lines[0], wall(x));
        }
    }
}
