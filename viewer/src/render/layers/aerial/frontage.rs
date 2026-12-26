//! Shape the edge of the projected street around traffic. The lane model
//! can report just the two inner lanes of a longer queue. Parking belongs
//! on the apron, never in the map registration or the recorded paint.
use super::{RoadMask, MAX_HALF, MAX_POINTS};
use crate::analysis::pose::{crosses_pose_gap, pose_at, relative, PoseSample, Relative};
use crate::analysis::route::route_index;
use crate::log::{Log, Track};
use crate::render::layers::lane_road::vehicle;
use glam::Vec2;

// In sync with frontage_at in aerial.wgsl. At each station store the
// road widths and outer parking limits, left then right in each pair.
pub const STATIONS: usize = 24;
pub type Frontage = [[f32; 4]; STATIONS];
const STEP: f32 = 4.;
const START: f32 = -24.;

/// A short row of parked vehicles can face across a street, beyond
/// either end of the lane fit. Describe its own rectangle to the ground
/// shader. The shader clips it against the carriageway in all views.
/// Centre and heading, then half width, half length and fade.
pub type PullIn = [[f32; 4]; 2];

// A single parked vehicle suggests worn ground, not a street or even
// access to one. Remember the first supported footprint in the pose
// plane. Neither a new ID nor small revisions should move its edges.
struct Patch {
    at: PoseSample,
    row: PullIn,
    since: f64,
    seen: f64,
}

impl Patch {
    fn here(&self, now: &PoseSample) -> (Vec2, Vec2) {
        let m = relative(Some(&self.at), Some(now));
        let turn = Vec2::new(m.c as f32, -m.s as f32);
        let [x, z, u, v] = self.row[0];
        (turn.rotate(Vec2::new(x, z)) + Vec2::new(m.dx as f32, m.dz as f32), turn.rotate(Vec2::new(u, v)))
    }
}

pub type Patches = [PullIn; 6];

#[derive(Default)]
pub struct ParkingGround {
    patches: Vec<Patch>,
    last: Option<f64>,
}

impl ParkingGround {
    pub fn update(&mut self, time: f64, pose: &PoseSample, standing: &[&Track]) -> Patches {
        use crate::analysis::terrain::smoothstep;
        let mut result = Patches::default();
        let restart = self.last.replace(time).is_none_or(|t| !(0. ..=2.).contains(&(time - t)));
        if restart || pose.gap { self.patches.clear(); }
        if pose.gap { return result; }
        self.patches.retain(|p| time - p.seen < 6. && p.here(pose).0.length() < 26.);
        for &t in standing {
            let centre = Vec2::new(-t.y, -t.x);
            if centre.length() >= 25. || !(2.8..=7.).contains(&t.length) || !(1.3..=2.6).contains(&t.width) { continue; }
            let (s, c) = t.yaw.sin_cos();
            let axis = Vec2::new(s, -c);
            if let Some(p) = self.patches.iter_mut().find(|p| {
                let (at, along) = p.here(pose);
                at.distance(centre) < 1.3 && axis.dot(along).abs() > 0.85
            }) {
                p.seen = time;
            } else if self.patches.len() < result.len() {
                // The first look across a junction has more range error.
                // Reserve that margin once and keep the footprint fixed.
                let margin = 0.65 + 0.5 * smoothstep(centre.length().into(), 10., 25.) as f32;
                let row = [[centre.x, centre.y, axis.x, axis.y], [t.width * 0.5 + margin, t.length * 0.5 + 0.65, 0., 0.]];
                self.patches.push(Patch { at: *pose, row, since: if restart { time - 1. } else { time }, seen: time });
            }
        }
        for (out, p) in result.iter_mut().zip(&self.patches) {
            let (at, along) = p.here(pose);
            let fade = smoothstep(time - p.since, 0., 0.55) * smoothstep(6. - (time - p.seen), 0., 2.);
            let strength = fade * smoothstep(26. - f64::from(at.length()), 0., 6.);
            *out = [[at.x, at.y, along.x, along.y], [p.row[1][0], p.row[1][1], strength as f32, 0.]];
        }
        result
    }
}

/// Measure a track against its own recent position in the current frame.
/// Instantaneous rates on the outside of a tight turn are noisy. Only
/// register against local odometry, and never bridge a break in it.
pub fn earlier<'a>(log: &'a Log, time: f64, now: Option<&PoseSample>) -> Option<(&'a [Track], Relative)> {
    let i = log.tracks.sample(time - 1.)?;
    let t = log.tracks.time(i);
    let poses = &log.poses;
    if crosses_pose_gap(poses, route_index(poses, t), route_index(poses, time)) { return None; }
    let from = pose_at(poses, t)?;
    Some((log.tracks.items(i), relative(Some(&from), Some(now?))))
}

fn prior(t: &Track, old: Option<(&[Track], Relative)>) -> Option<Vec2> {
    let (tracks, m) = old?;
    let p = tracks.iter().take(128).find(|p| p.id == t.id && p.kind == t.kind)?;
    let (x, z) = (-p.y, -p.x);
    Some(Vec2::new(x * m.c as f32 + z * m.s as f32 + m.dx as f32, z * m.c as f32 - x * m.s as f32 + m.dz as f32))
}

pub fn pull_in(tracks: &[Track], speed: Option<f64>, yaw_rate: Option<f64>, old: Option<(&[Track], Relative)>) -> PullIn {
    use crate::analysis::velocity::velocity;
    let mut result = [[0.; 4]; 2];
    if speed.is_none_or(|s| s.abs() > 48.) { return result; }
    let mut closest = 26.;
    let parked: Vec<_> = tracks.iter().take(128)
        .filter(|t| vehicle(t) && (2.8..=6.5).contains(&t.length) && (1.3..=2.6).contains(&t.width))
        .filter(|t| t.x.hypot(t.y) < 30.)
        .filter_map(|t| {
            let point = Vec2::new(-t.y, -t.x);
            let was = prior(t, old);
            let drift = match was {
                Some(q) => q.distance(point),
                None => velocity(t, speed, yaw_rate).speed? as f32 / 3.6,
            };
            // A small heading error moves a distant car more than one at
            // the kerb. Allow up to two degrees over the second, tapering
            // the paving before losing the pair altogether.
            let uncertainty = (0.035 * point.length()).min(0.65);
            let confidence = ((1.85 + uncertainty - drift) / 0.5).clamp(0., 1.);
            let (s, c) = t.yaw.sin_cos();
            (confidence > 0.).then_some((point, Vec2::new(s, -c), t, was.is_some(), confidence))
        }).collect();
    for (i, &(a, axis, first, tracked, ca)) in parked.iter().enumerate() {
        for &(b, dir, second, both, cb) in &parked[i + 1..] {
            let parallel = axis.dot(dir);
            if parallel.abs() < 0.93 { continue; }
            let along = (axis + dir * parallel.signum()).normalize_or_zero();
            let across = (b - a).perp_dot(along).abs();
            let stagger = (b - a).dot(along).abs();
            if !(1.8..=4.2).contains(&across) || stagger > 1.6 { continue; }
            let centre = (a + b) * 0.5;
            let distance = centre.length();
            if distance >= closest || distance < 4. { continue; }
            // A parked row briefly lines up with the car as we turn
            // past it. A queue ahead stays in line in both frames.
            if centre.x.abs() < 3. && along.y.abs() > 0.85 {
                let Some((_, m)) = old.filter(|_| tracked && both) else { continue; };
                let x = (centre.x - m.dx as f32) * m.c as f32 - (centre.y - m.dz as f32) * m.s as f32;
                if x.abs() < 3. { continue; }
            }
            closest = distance;
            let width = (across + first.width.max(second.width)) * 0.5 + 1.1;
            let depth = (stagger + first.length.max(second.length)) * 0.5 + 1.7;
            result = [[centre.x, centre.y, along.x, along.y], [width, depth, ((26. - distance) / 6.).min(ca).min(cb), 0.]];
        }
    }
    result
}

/// Use the same footprint for vegetation as for the ground shader.
pub fn over_parking([row, size]: PullIn, p: Vec2, gap: f32) -> bool {
    if size[2] <= 0. { return false; }
    let d = p - Vec2::new(row[0], row[1]);
    let axis = Vec2::new(row[2], row[3]);
    d.perp_dot(axis).abs() < size[0] + gap && d.dot(axis).abs() < size[1] + gap
}

struct Position {
    ahead: f32,
    side: usize,
    lateral: f32,
    parallel: f32,
    depth: f32,
    length: f32,
}

impl RoadMask {
    /// A short spline may stop amidst a queue. Continue its last tangent
    /// only while consecutive, near-parallel observations support it.
    pub fn follow_queue(&mut self, tracks: &[Track]) {
        let n = self.points.len();
        if !(2..MAX_POINTS).contains(&n) { return; }
        let end = Vec2::from(self.points[n - 1]);
        if !(-45. ..=-14.).contains(&end.y) { return; }
        let Some(prev) = self.points.iter().rev().find(|&&p| end.distance(Vec2::from(p)) >= 5.) else { return };
        let tangent = (end - Vec2::from(*prev)).normalize();
        if tangent.y > -0.68 { return; }
        let mut distances = Vec::new();
        for t in tracks.iter().take(128).filter(|t| vehicle(t)) {
            let delta = Vec2::new(-t.y, -t.x) - end;
            let along = delta.dot(tangent);
            let (s, c) = t.yaw.sin_cos();
            if (0.0..=25.).contains(&along) && delta.dot(tangent.perp()).abs() < 5.
                && tangent.dot(Vec2::new(s, -c)).abs() > 0.92 {
                distances.push(along);
            }
        }
        distances.sort_unstable_by(f32::total_cmp);
        let mut reach = 0.;
        for d in distances {
            if d > reach + 10. { break; }
            reach = d;
        }
        if reach > 0. {
            self.points.push((end + tangent * (reach + 6.).min(25.)).to_array());
        }
    }

    fn offset(&self, centre: Vec2) -> Option<(f32, Vec2)> {
        self.points.windows(2).filter_map(|w| {
            let a = Vec2::from(w[0]);
            let ab = Vec2::from(w[1]) - a;
            let dir = ab.try_normalize()?;
            let delta = centre - a;
            let residual = delta - dir * delta.dot(dir).clamp(0., ab.length());
            Some((residual.length_squared(), dir.perp_dot(delta), dir))
        }).min_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, lateral, tangent)| (lateral, tangent))
    }

    fn position(&self, car: &Track) -> Option<Position> {
        let centre = Vec2::new(-car.y, -car.x);
        let (s, c) = car.yaw.sin_cos();
        // UISV track yaw is clockwise from forward.
        let heading = Vec2::new(s, -c);
        let (lateral, tangent) = self.offset(centre)?;
        let parallel = heading.dot(tangent).abs();
        let cross = heading.perp_dot(tangent).abs();
        Some(Position {
            ahead: car.x, side: usize::from(lateral > 0.), lateral: lateral.abs(), parallel,
            depth: (parallel * car.width + cross * car.length) * 0.5,
            length: (parallel * car.length + cross * car.width) * 0.5,
        })
    }

    /// Metres past the kerb and any bay, by the quadratic spline of the
    /// ground shader.
    #[cfg(test)]
    fn past_kerb(&self, x: f32, z: f32, rows: &Frontage) -> f64 {
        let station = ((-z - START) / STEP).clamp(0., (STATIONS - 1) as f32);
        let i = station.round() as usize;
        let t = station - i as f32;
        let width = |j: usize| {
            rows[i.saturating_sub(1)][j] * 0.5 * (0.5 - t).powi(2)
                + rows[i][j] * (0.75 - t * t)
                + rows[(i + 1).min(STATIONS - 1)][j] * 0.5 * (0.5 + t).powi(2)
        };
        self.beyond_widths(x, z, [0, 1].map(|j| f64::from(width(j).max(width(j + 2)))))
    }

    /// A crossing can span a cycle lane or shoulder outside the last
    /// lane stripe. Keep its measured ends on the road, tapering the kerb
    /// back into place locally. Never change the registration or paint.
    pub fn crossing(&self, rows: &mut Frontage, [a, b]: [Vec2; 2]) {
        let (Some((left, axis)), Some((right, _))) = (self.offset(a), self.offset(b)) else { return };
        if left > -0.5 || right < 0.5 || (b - a).normalize_or_zero().dot(axis).abs() > 0.5 { return; }
        for (j, (end, reach)) in [(a, -left), (b, right)].into_iter().enumerate() {
            let width = self.half[j] as f32;
            if reach <= width - 0.4 || reach > width + 2.5 { continue; }
            for (i, row) in rows.iter_mut().enumerate() {
                let gap = ((START + STEP * i as f32 + end.y).abs() - STEP - 2.).max(0.);
                row[j] = row[j].max(reach + 0.4 - gap * 0.18);
                row[j + 2] = row[j + 2].max(row[j]);
            }
        }
    }

    pub fn frontage(&self, tracks: &[Track]) -> Frontage {
        let [left, right] = self.half.map(|v| v as f32);
        let mut rows = [[left, right, 0., 0.]; STATIONS];
        let cars: Vec<_> = tracks.iter().take(128).filter(|t| vehicle(t) && (-25. ..=60.).contains(&t.x))
            .filter_map(|t| self.position(t)).collect();
        for car in &cars {
            let width = self.half[car.side] as f32;
            if car.lateral + car.depth < width - 0.4 || car.lateral > width + 6. { continue; }
            let queue = car.parallel > 0.93 && car.lateral <= width + 2.4 && cars.iter().any(|other|
                other.side == car.side && other.parallel > 0.93
                && (4. ..=18.).contains(&(car.ahead - other.ahead).abs())
                && (car.lateral - other.lateral).abs() < 1.35
            );
            let linked = queue || (car.parallel > 0.93 && car.lateral <= width + 1.25);
            // A perpendicular vehicle can stand in a separate yard.
            // The width comes from the street, not the far bumper across
            // a verge. Taper through the uncertainty in the near bumper
            // so a small change of yaw can't add a whole bay.
            let verge = car.lateral - car.depth - width;
            let detached = crate::analysis::terrain::smoothstep(verge.into(), 0.4, 1.35) as f32;
            let edge = car.lateral + car.depth + 0.65;
            let limit = if linked { edge } else { width + (edge - width) * (1. - detached) };
            for (i, row) in rows.iter_mut().enumerate() {
                let gap = ((START + STEP * i as f32 - car.ahead).abs() - car.length - STEP).max(0.);
                if linked {
                    // Taper gradually at the ends so a queue does not
                    // emboss individual cars into the kerb.
                    let width = limit.min(MAX_HALF as f32) - gap * 0.105;
                    row[car.side] = row[car.side].max(width);
                } else {
                    // Interpolate the extra depth relative to the kerb.
                    // Interpolating from zero pinches a bay near its ends.
                    let bay = limit - gap * 0.85;
                    row[car.side + 2] = row[car.side + 2].max(bay);
                }
            }
        }
        // Stations without a parked car still meet the main carriageway.
        for row in &mut rows {
            for side in [0, 1] {
                row[side + 2] = row[side + 2].max(row[side]);
            }
        }
        rows
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::velocity::test_track;

    fn road() -> RoadMask {
        RoadMask { points: vec![[0., 20.], [0., 0.], [1., -10.], [0., -20.]], half: [5., 2.75] }
    }

    #[test]
    fn worn_ground_stays_in_place_through_turns_and_id_changes() {
        let mut parking = ParkingGround::default();
        let east = PoseSample::default();
        let north = PoseSample { east: 1., heading: std::f64::consts::FRAC_PI_2, ..east };
        let a = test_track(1, 1, 8., -4., 0.);
        let b = test_track(9, 1, -3.6, -7.2, -1.48);
        parking.update(0., &east, &[]);
        let first = parking.update(0.1, &east, &[&a]);
        assert_eq!(first[0][1][2], 0.);
        let parked = parking.update(0.9, &north, &[&b]);
        assert!(parked[0][0].iter().zip([7., 4., 1., 0.]).all(|(a, b)| (a - b).abs() < 1e-5));
        assert_eq!(parked[0][1][2], 1.);
        assert_eq!(parked[1], PullIn::default());
        assert_eq!(parking.update(0.9, &north, &[]), parked);
        for i in 1..=4 { assert_eq!(parking.update(i as f64 + 0.9, &north, &[]), parked); }
        let fading = parking.update(5.9, &north, &[]);
        assert_eq!(fading[0][0], parked[0][0]);
        assert_eq!(fading[0][1][2], 0.5);
        assert_eq!(parking.update(0., &east, &[]), Patches::default());
    }

    #[test]
    fn parking_follows_a_stationary_pair_as_the_ego_frame_turns() {
        let car = |x, y, yaw| Track {
            vx: -3. - 0.5 * y, vy: 0.5 * x, ..test_track(1, 1, x, y, yaw)
        };
        let first = car(8., -7., std::f32::consts::FRAC_PI_2);
        let second = car(11., -7., -std::f32::consts::FRAC_PI_2);
        let pad = |tracks: &[Track]| pull_in(tracks, Some(10.8), Some(-0.5), None);
        let empty = [[0.; 4]; 2];
        assert_eq!(pad(&[first]), empty);
        assert_eq!(pad(&[first, Track { vx: 7., ..second }]), empty);
        assert_eq!(pad(&[car(10., 1.6, 0.), car(10., -1.6, 0.)]), empty);
        assert_eq!(pad(&[car(8., -6., 0.), car(15., -6., 0.)]), empty);
        let [row, size] = pad(&[first, second]);
        assert!(over_parking([row, size], Vec2::new(7., -8.), 0.));
        assert!(!over_parking([row, size], Vec2::new(1., -9.), 0.));
        assert_eq!(row, [7., -9.5, 1., 0.]);
        assert!(size[0] > 3. && size[1] > 4. && size[2] == 1.);
    }

    #[test]
    fn parking_stays_with_the_row_even_while_looking_straight_at_it() {
        let now = [test_track(1, 1, 10., 1.5, 0.), test_track(2, 1, 10., -1.5, 0.)];
        let old = now.map(|t| Track { y: t.y - 5., ..t });
        let shift = Relative { dx: -5., ..Default::default() };
        let pad = |m| pull_in(&now, Some(12.), Some(-0.5), Some((&old, m)));
        assert!(pad(shift)[1][2] > 0.);
        assert_eq!(pad(Relative { dz: 3., ..shift })[1][2], 0.);
    }

    #[test]
    fn small_heading_errors_keep_a_distant_apron_but_a_moving_pair_does_not() {
        let side = std::f32::consts::FRAC_PI_2;
        let now = [test_track(1, 1, 11., -13., side), test_track(2, 1, 14., -13., side)];
        let opacity = |drift| {
            let old = now.map(|t| Track { y: t.y - drift, ..t });
            pull_in(&now, Some(18.), Some(0.), Some((&old, Relative::default())))[1][2]
        };
        assert_eq!(opacity(1.75), 1.);
        assert!((0.1..0.9).contains(&opacity(2.2)));
        assert_eq!(opacity(3.), 0.);
    }

    #[test]
    fn only_a_crossing_over_our_lane_can_widen_the_near_kerb() {
        let road = road();
        let original = road.frontage(&[]);
        let mut rows = original;
        road.crossing(&mut rows, [Vec2::new(4., -6.), Vec2::new(9., -6.)]);
        road.crossing(&mut rows, [Vec2::new(-3., -8.), Vec2::new(4.5, 6.)]);
        assert_eq!(rows, original);
        let ends = [Vec2::new(-4., -8.), Vec2::new(5.2, -8.)];
        road.crossing(&mut rows, ends);
        assert!(road.past_kerb(5.2, -8., &original) > 1.);
        assert!(road.past_kerb(5.2, -8., &rows) < -0.25);
        assert_eq!(rows[0], original[0]);
        assert_eq!(rows.last(), original.last());
    }

    #[test]
    fn a_queue_on_either_side_is_clear_of_the_kerb_without_shifting_the_map() {
        let mut road = road();
        for sign in [1., -1.] {
            road.half = [2.75; 2];
            let side = usize::from(sign < 0.);
            let cars = [test_track(1, 1, 0., sign * 3., 0.), test_track(2, 1, 9., sign * 3. - 1., 0.)];
            let rows = road.frontage(&cars);
            assert!(rows[6][side] >= 4.25 && rows[8][side] >= 4.25);
            assert_eq!(rows[6][1 - side], 2.75);
            assert_eq!(rows[20][side], 2.75);
            assert_eq!(road.half, [2.75; 2]);
        }
    }

    #[test]
    fn track_yaw_follows_a_left_bend() {
        let mut road = road();
        road.points = vec![[0., 0.], [-10., -20.]];
        let car = test_track(1, 1, 26., 13., -0.46);
        assert!(road.position(&car).unwrap().parallel > 0.99);
        road.follow_queue(&[car]);
        assert_eq!(road.points.len(), 3);
        assert!(road.points[2][0] < -15.);
    }

    #[test]
    fn vehicles_across_a_verge_do_not_widen_the_street() {
        let road = RoadMask { points: vec![[0., 16.], [0., -32.]], half: [2.25; 2] };
        let cars = [test_track(1, 8, 8., -6.5, 1.55), test_track(2, 8, 7., 6.3, -1.51)];
        assert_eq!(road.frontage(&cars), road.frontage(&[]));
        let width = |y: f32| road.frontage(&[test_track(1, 8, 8., -y, std::f32::consts::FRAC_PI_2)])[8][3];
        assert!(width(4.9) > 7.5 && width(5.5) < 6. && width(5.5) > 3.);
        assert!((width(5.49) - width(5.51)).abs() < 0.25);
    }

    #[test]
    fn isolated_parking_stays_local_and_cannot_continue_the_street() {
        let mut road = road();
        let cars = [test_track(1, 1, 22., -4., 1.3), test_track(2, 1, 35., -4., 0.)];
        road.follow_queue(&cars);
        assert_eq!(road.points.len(), 4);
        let rows = road.frontage(&cars);
        assert_eq!(rows[11][1], 2.75);
        assert!(rows[11][3] > 5.);
        assert!(road.past_kerb(4., -20., &rows) < 0.);
        assert!(road.past_kerb(4., 0., &rows) > 0.);
        assert_eq!(rows[6][3], rows[6][1]);
        road.follow_queue(&[test_track(1, 1, 26., 0., 0.), test_track(2, 1, 34., 1., 0.)]);
        assert!(road.points.last().unwrap()[1] < -39.);
    }
}
