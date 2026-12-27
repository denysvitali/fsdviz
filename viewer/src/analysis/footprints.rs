//! Vehicle and bay footprints in the averaged area mask. The broad surface channel can end at the
//! travel lane even where a parking apron continues: turf under measured
//! vehicles and bays is suppressed, with a one metre transition into the
//! unchanged scan.
use super::terrain::{COL, HEIGHT, ROW, SCALE, WIDTH};
use super::velocity::velocity;
use crate::log::{Bay, Track};

/// Pedestrians (class 7) leave the verge alone.
const PEDESTRIAN: u8 = 7;

/// Stamps `tracks` and `bays` (car frame, metres) into the averaged
/// `area` and, when given, the averaged `edges` (raised detections on
/// parked cars would bury the wheels in a curb). `speed` (km/h) and
/// `yaw_rate` decide which cars are parked.
pub fn footprints(
    area: &mut [u8],
    tracks: &[Track],
    bays: &[Bay],
    mut edges: Option<&mut [u8]>,
    speed: Option<f64>,
    yaw_rate: Option<f64>,
) {
    let mut clear = |x: f64, y: f64, dx: f64, dy: f64, l: f64, w: f64| {
        if l <= 0.0 || w <= 0.0 || l > 25.0 || w > 10.0 {
            return;
        }
        let (u, v) = (COL - y * SCALE, ROW - x * SCALE);
        let rx = (dy.abs() * l / 2.0 + dx.abs() * w / 2.0 + 2.0) * SCALE;
        let ry = (dx.abs() * l / 2.0 + dy.abs() * w / 2.0 + 2.0) * SCALE;
        let mut j = 0f64.max((v - ry).floor());
        while j < (HEIGHT as f64).min(v + ry) {
            let mut i = 0f64.max((u - rx).floor());
            while i < (WIDTH as f64).min(u + rx) {
                let along = ((v - j) * dx + (u - i) * dy).abs() / SCALE - l / 2.0;
                let cross = ((v - j) * dy - (u - i) * dx).abs() / SCALE - w / 2.0;
                let d = 0f64.max(along.max(cross) - 0.5);
                let k = j as usize * WIDTH + i as usize;
                area[k] = (area[k] as f64).min(255.0 * d) as u8;
                if let Some(e) = edges.as_deref_mut() {
                    e[k] = (e[k] as f64).min(255.0 * d) as u8;
                }
                i += 1.0;
            }
            j += 1.0;
        }
    };
    let f = |v: f32| v as f64;
    for o in tracks.iter().filter(|o| o.kind != PEDESTRIAN) {
        clear(f(o.x), f(o.y), f(o.yaw).cos(), -f(o.yaw).sin(), f(o.length), f(o.width));
    }
    // Bridge the narrow gaps between adjacent, aligned parked cars. Along
    // a diagonal row, separate rectangles would leave a scalloped verge.
    let mut parked: Vec<&Track> = tracks
        .iter()
        .filter(|o| {
            (o.kind == 1 || o.kind == 8)
                && o.y.abs() < 42.0
                && velocity(o, speed, yaw_rate).speed.unwrap_or(f64::INFINITY) < 2.0
        })
        .collect();
    parked.sort_by(|a, b| a.x.total_cmp(&b.x));
    for (i, a) in parked.iter().enumerate() {
        for b in parked[i + 1..].iter().take_while(|b| f(b.x) - f(a.x) < 3.8) {
            let (x, y) = (f(b.x) - f(a.x), f(b.y) - f(a.y));
            let distance = x.hypot(y);
            if !(2.0..=3.8).contains(&distance) || (f(a.yaw) - f(b.yaw)).cos().abs() < 0.95 {
                continue;
            }
            let across = (x * f(a.yaw).sin() + y * f(a.yaw).cos()).abs() / distance;
            if across < 0.72 {
                continue;
            }
            let extent = across * f(a.length.min(b.length))
                + 0f64.max(1.0 - across * across).sqrt() * f(a.width.min(b.width));
            clear((f(a.x) + f(b.x)) / 2.0, (f(a.y) + f(b.y)) / 2.0, x / distance, y / distance, distance, extent);
        }
    }
    for o in bays {
        clear(f(o.x), f(o.y), f(o.dx), f(o.dy), f(o.length), f(o.width));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::terrain::COUNT;

    fn car(x: f32, y: f32, kind: u8) -> Track {
        Track {
            x,
            y,
            yaw: 0.0,
            width: 1.8,
            height: 1.5,
            length: 4.5,
            vx: -10.0,
            vy: 0.0, yaw_rate: 0.,
            id: 0,
            kind,
            alert: Default::default(), indicator: None,
        }
    }

    fn at(x: f64, y: f64) -> usize {
        (ROW - x * SCALE).round() as usize * WIDTH + (COL - y * SCALE).round() as usize
    }

    #[test]
    fn clears_turf_under_vehicles_and_bays_with_a_soft_edge() {
        let mut area = vec![240; COUNT];
        let mut edges = vec![200; COUNT];
        let bay = Bay { x: -10.0, y: 6.0, dx: 1.0, dy: 0.0, length: 5.0, width: 2.5 };
        footprints(&mut area, &[car(10.0, 5.0, 1), car(10.0, -5.0, PEDESTRIAN)], &[bay], Some(&mut edges), None, None);
        assert_eq!((area[at(10.0, 5.0)], edges[at(10.0, 5.0)]), (0, 0));
        assert_eq!(area[at(10.0, -5.0)], 240);
        assert_eq!(area[at(-10.0, 6.0)], 0);
        // Half a metre beyond the outline the scan starts to return.
        let edge = area[at(10.0, 5.0 + 0.9 + 0.8)];
        assert!(edge > 0 && edge < 240);
        assert_eq!(area[at(10.0, 9.0)], 240);
    }

    #[test]
    fn bridges_parked_cars_in_a_row_but_not_moving_ones() {
        // Two cars side by side across a bay row, 3 m apart, stationary
        // over ground at 36 km/h (vx = -10 m/s).
        let narrow = |y| Track { width: 1.4, ..car(10.0, y, 1) };
        let row = [narrow(8.0), narrow(11.0)];
        let gap = at(10.0, 9.5);
        let mut area = vec![240; COUNT];
        footprints(&mut area, &row, &[], None, Some(36.0), Some(0.0));
        let mut alone = vec![240; COUNT];
        footprints(&mut alone, &row, &[], None, Some(0.0), Some(0.0));
        assert_eq!(area[gap], 0);
        assert!(alone[gap] > 0);
    }
}
