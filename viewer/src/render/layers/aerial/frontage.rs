//! Shape the edge of the projected street around traffic. The lane model
//! can report just the two inner lanes of a longer queue. Parking belongs
//! on the apron, never in the map registration or the recorded paint.
use super::{RoadMask, MAX_HALF, MAX_POINTS};
use crate::log::Track;
use crate::render::layers::lane_road::vehicle;
use glam::Vec2;

// In sync with frontage_at in aerial.wgsl. At each station store the
// road widths and outer parking limits, left then right in each pair.
pub const STATIONS: usize = 24;
pub type Frontage = [[f32; 4]; STATIONS];
const STEP: f32 = 4.;
const START: f32 = -24.;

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

    fn position(&self, car: &Track) -> Option<Position> {
        let centre = Vec2::new(-car.y, -car.x);
        let (s, c) = car.yaw.sin_cos();
        // UISV track yaw is clockwise from forward.
        let heading = Vec2::new(s, -c);
        let (_, lateral, tangent) = self.points.windows(2).filter_map(|w| {
            let a = Vec2::from(w[0]);
            let ab = Vec2::from(w[1]) - a;
            let dir = ab.try_normalize()?;
            let delta = centre - a;
            let residual = delta - dir * delta.dot(dir).clamp(0., ab.length());
            Some((residual.length_squared(), dir.perp_dot(delta), dir))
        }).min_by(|a, b| a.0.total_cmp(&b.0))?;
        let parallel = heading.dot(tangent).abs();
        let cross = heading.perp_dot(tangent).abs();
        Some(Position {
            ahead: car.x, side: usize::from(lateral > 0.), lateral: lateral.abs(), parallel,
            depth: (parallel * car.width + cross * car.length) * 0.5,
            length: (parallel * car.length + cross * car.width) * 0.5,
        })
    }

    /// Trees must also clear parking and the extra lane. Use the same
    /// quadratic spline as the ground shader to round parking transitions.
    pub fn past_kerb(&self, x: f32, z: f32, rows: &Frontage) -> f64 {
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
            let limit = car.lateral + car.depth + 0.65;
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
