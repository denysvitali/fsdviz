//! Road centre lines around the viewer, to drive along.
use map_format::proto::{Road, SemanticTile};
use map_format::{TileId, SEMANTIC_EXTENT, UNIT};

/// Heading and place are radians, distances metres.
pub struct Aim {
    pub heading: f64,
    /// From the centre line to the middle of the lane one should be in.
    pub offset: f64,
}

pub fn drivable(road: &Road) -> bool {
    const NOT: [&str; 9] = ["footway", "path", "steps", "pedestrian", "cycleway", "track", "bridleway", "corridor", "construction"];
    !NOT.contains(&road.class.as_str())
}

/// From the centre line to the middle of the rightmost lane, metres.
pub fn lane(road: &Road) -> f64 {
    let (width, lanes) = (f64::from(road.width_cm.max(300)) * 0.01, f64::from(road.lanes.max(1)));
    if !road.oneway && road.lanes != 1 { width / lanes.max(2.) / 2. } else if road.lanes > 1 { width / lanes / 2. } else { 0. }
}

/// The point of a road about `ahead` metres away that needs the least turn.
/// `wish` in radians, positive to the right, prefers a turn at junctions.
pub fn aim<'a>(tiles: impl Iterator<Item = &'a SemanticTile>, (lat, lon): (f64, f64), heading: f64, ahead: f64, wish: f64) -> Option<Aim> {
    let mut best: Option<(f64, Aim)> = None;
    for tile in tiles {
        let id = TileId { z: UNIT, x: tile.x, y: tile.y };
        let metres = id.metres();
        let [u, v] = id.fraction(lat, lon);
        // Metres east and south of the viewer.
        let local = |[x, y]: [i32; 2]| [(f64::from(x) / SEMANTIC_EXTENT - u) * metres, (f64::from(y) / SEMANTIC_EXTENT - v) * metres];
        for road in tile.roads.iter().filter(|r| drivable(r)) {
            let Some(line) = &road.line else { continue };
            let points: Vec<_> = line.points().map(local).collect();
            for w in points.windows(2) {
                let ([ax, ay], [bx, by]) = (w[0], w[1]);
                let (dx, dy) = (bx - ax, by - ay);
                let long = dx.hypot(dy);
                if long < 1e-6 { continue; }
                // Where the segment crosses the circle of radius `ahead`.
                let (half, c) = ((ax * dx + ay * dy) / long, ax * ax + ay * ay - ahead * ahead);
                let root = half * half - c;
                if root < 0. { continue; }
                for t in [-half - root.sqrt(), -half + root.sqrt()] {
                    if !(0. ..=long).contains(&t) { continue; }
                    let (x, y) = (ax + dx / long * t, ay + dy / long * t);
                    let turn = wrap(x.atan2(-y) - heading);
                    if turn.abs() > 1.45 { continue; }
                    let along = dx.atan2(-dy);
                    let forward = wrap(along - heading - turn).abs() < std::f64::consts::FRAC_PI_2;
                    let direction = if forward { along } else { along + std::f64::consts::PI };
                    // A road that lies across the way is only touched.
                    let across = wrap(direction - heading - turn).abs();
                    let wrong = if road.oneway && !forward { 0.9 } else { 0. };
                    let cost = (turn - wish).abs() + 0.45 * across + wrong;
                    if best.as_ref().is_some_and(|b| b.0 <= cost) { continue; }
                    let offset = lane(road);
                    let (x, y) = (x + direction.cos() * offset, y + direction.sin() * offset);
                    best = Some((cost, Aim { heading: x.atan2(-y), offset }));
                }
            }
        }
    }
    best.map(|b| b.1)
}

/// To -π..π.
pub fn wrap(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_format::proto::Line;

    fn tile(lines: &[(&str, &[[i32; 2]])]) -> SemanticTile {
        let road = |(class, points): &(&str, &[[i32; 2]])| Road {
            class: class.to_string(), line: Some(Line::new(points.iter().copied())), width_cm: 700, lanes: 2, ..Default::default()
        };
        SemanticTile { x: 8599, y: 5828, roads: lines.iter().map(road).collect(), ..Default::default() }
    }

    const MIDDLE: i32 = 131_072;

    #[test]
    fn keeps_right_and_turns_when_asked() {
        let t = tile(&[
            ("residential", &[[MIDDLE, 200_000], [MIDDLE, 0]]),
            ("residential", &[[MIDDLE, MIDDLE - 1500], [MIDDLE + 60_000, MIDDLE - 1500]]),
            ("footway", &[[MIDDLE, MIDDLE], [MIDDLE - 9000, MIDDLE - 9000]]),
        ]);
        let at = TileId { z: 14, x: 8599, y: 5828 }.at(0.5, 0.5);
        let go = |heading: f64, wish: f64| aim([&t].into_iter(), at, heading, 20., wish);
        let north = go(0.1, 0.).unwrap();
        // 1.75 m to the right of the line at 20 m.
        assert!((north.heading - 0.0873).abs() < 0.01 && north.offset == 1.75, "{}", north.heading);
        let back = go(3.0, 0.).unwrap();
        assert!((wrap(back.heading - std::f64::consts::PI) - 0.0873).abs() < 0.01);
        assert!(go(0., 0.9).unwrap().heading > 0.9);
        assert!(go(-1.6, 0.).is_none());
    }
}
