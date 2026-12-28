//! Shapes painted in one place: arrows, triangles, hatching.
use crate::{rules, track::Spot};
use map_core::{geom, Country, Polygon, Shape};

/// One lane arrow of 5.4 m, seen in the direction of travel. `turns` as tagged.
pub fn arrow(turns: &str, spot: Spot) -> Vec<Polygon> {
    let quad = |a: [f64; 2], b: [f64; 2]| {
        let (d, n) = ([b[0] - a[0], b[1] - a[1]], (b[0] - a[0]).hypot(b[1] - a[1]));
        let side = [-d[1] / n * 0.095, d[0] / n * 0.095];
        spot.polygon(&[[a[0] + side[0], a[1] + side[1]], [a[0] - side[0], a[1] - side[1]], [b[0] - side[0], b[1] - side[1]], [b[0] + side[0], b[1] + side[1]]])
    };
    let mut parts = vec![];
    for turn in turns.split(';') {
        let left = match turn.trim() {
            "through" => {
                parts.push(quad([-2.65, 0.], [0.8, 0.]));
                parts.push(spot.polygon(&[[2.75, 0.], [0.78, 0.43], [0.78, -0.43]]));
                continue;
            }
            t if t.ends_with("left") => 1.,
            t if t.ends_with("right") => -1.,
            _ => continue,
        };
        parts.push(quad([-2.65, 0.], [-0.55, 0.]));
        parts.push(quad([-0.62, 0.], [0.36, 0.24 * left]));
        parts.push(spot.polygon(&[[1.61, 0.94 * left], [0.92, -0.07 * left], [-0.12, 0.53 * left]]));
    }
    Shape::union(parts).0
}

/// Swiss arrows have open heads. A turn alone bends at the end of
/// the shaft, while an optional turn branches off halfway along it.
pub fn swiss_arrow(turns: &str, spot: Spot) -> Vec<Polygon> {
    let straight = turns.split(';').any(|t| t == "through");
    let mut parts = vec![];
    if straight {
        parts.push(spot.polygon(&[
            [-3., -0.09], [1.98, -0.09], [0.95, -0.30], [0.95, -0.46], [3., 0.],
            [0.95, 0.46], [0.95, 0.30], [1.98, 0.09], [-3., 0.09],
        ]));
    }
    for t in turns.split(';') {
        let side = match t { "left" => 1., "right" => -1., _ => continue };
        let points = if straight {
            [[-1.7, 0.], [-1.35, 0.], [0.4, 0.78], [-0.1, 0.23], [0.27, 0.39], [1.38, 1.30],
             [-0.48, 0.91], [-0.73, 0.72], [0.28, 0.88]]
        } else {
            [[-3., -0.09], [1., -0.09], [2.35, 0.22], [1.86, -0.38], [2.86, 0.48],
             [1.05, 0.48], [2.03, 0.31], [0.98, 0.09], [-3., 0.09]]
        };
        parts.push(spot.polygon(&points.map(|[x, y]| [x, y * side])));
    }
    Shape::union(parts).0
}

/// Across the lanes from `left[0]` to `left[1]`, for whoever gives way. The
/// spot looks along the traffic and the paint ends there.
pub fn give_way(country: Country, spot: Spot, left: [f64; 2]) -> Vec<Polygon> {
    let (lo, hi) = (left[0].min(left[1]) + 0.1, left[0].max(left[1]) - 0.1);
    let pitch = if rules::teeth(country) || country == Country::DE { 0.75 } else if country == Country::AT { 0.9 } else { 1. };
    let count = ((hi - lo + 0.2) / pitch).floor().max(0.);
    (0..count as usize).map(|i| {
        let x = (lo + hi) / 2. + (i as f64 - (count - 1.) / 2.) * pitch;
        if rules::teeth(country) {
            spot.polygon(&[[0., x - 0.3], [0., x + 0.3], [-0.7, x]])
        } else {
            spot.rectangle([-0.5, 0.], [x - pitch / 3., x + pitch / 3.])
        }
    }).collect()
}

/// A wedge that leads traffic around an island. The spot is at its base and
/// looks away from the island.
pub fn wedge(spot: Spot, half: f64, depth: f64) -> Vec<Polygon> {
    let point = |along: f64, left: f64| spot.point(along, left);
    let area = Shape::from(Polygon::new(vec![vec![point(0., half), point(0., -half), point(depth, 0.)]]));
    let mut paint = geom::stroke(&[point(0., half), point(depth, 0.), point(0., -half)], 0.14, geom::Cap::Butt);
    for d in [2., 5., 8.] {
        let bar = Shape::from(spot.polygon(&[[d - 3.6 - 0.3, -2.], [d - 3.6 + 0.3, -2.], [d + 3.6 + 0.3, 2.], [d + 3.6 - 0.3, 2.]]));
        paint = paint.or(&bar.and(&area));
    }
    paint.0
}

/// Triangles pointing up the ramp of a raised crossing.
pub fn ramp(country: Country, spot: Spot, left: [f64; 2]) -> Vec<Polygon> {
    let pitch = if country == Country::FR { 0.7 } else { 1. };
    let (lo, hi) = (left[0].min(left[1]), left[0].max(left[1]));
    let count = ((hi - lo) / pitch).floor().max(0.);
    (0..count as usize).map(|i| {
        let x = (lo + hi) / 2. + (i as f64 - (count - 1.) / 2.) * pitch;
        spot.polygon(&[[-4., x - 0.49 * pitch], [-4., x + 0.49 * pitch], [-2.55, x]])
    }).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::P;

    const EAST: Spot = Spot { at: P::ZERO, along: P::X };

    #[test]
    fn arrows_point_where_they_say() {
        let reach = |turns| {
            let [lo, hi] = Shape(arrow(turns, EAST)).bounds();
            [lo.x, hi.x, lo.y, hi.y].map(|v| (v * 100.).round() / 100.)
        };
        assert_eq!(reach("through"), [-2.65, 2.75, -0.43, 0.43]);
        assert_eq!(reach("left")[3], 0.94);
        assert_eq!(reach("slight_right")[2], -0.94);
        assert_eq!(reach("through;right")[1..3], [2.75, -0.94]);
        assert!(arrow("none", EAST).is_empty());
    }

    #[test]
    fn teeth_face_the_driver() {
        let teeth = give_way(Country::CH, EAST, [0., -3.]);
        assert_eq!(teeth.len(), 4);
        assert!(teeth.iter().all(|t| t.rings[0].iter().filter(|p| p.x > -0.01).count() == 2 && t.bounds()[1].y < 0.));
        assert_eq!(wedge(EAST, 0.8, 10.).iter().filter(|p| p.area() > 0.).count(), wedge(EAST, 0.8, 10.).len());
    }
}
