//! Shapes painted in one place: arrows, triangles, hatching.
use crate::{rules, track::Spot};
use map_core::{geom, Country, Polygon, Shape};

/// One lane arrow of 5.4 m, seen in the direction of travel. `turns` as tagged.
pub fn arrow(turns: &str, spot: Spot) -> Vec<Polygon> {
    let straight = turns.split(';').any(|t| t.trim() == "through");
    let mut parts = vec![];
    if straight {
        parts.push(spot.rectangle([-2.65, 0.85], [-0.095, 0.095]));
        parts.push(spot.polygon(&[[2.75, 0.], [0.78, 0.43], [0.78, -0.43]]));
    }
    for turn in turns.split(';') {
        let side = match turn.trim() {
            t if t.ends_with("left") => 1.,
            t if t.ends_with("right") => -1.,
            _ => continue,
        };
        let (stem, head): (&[[f64; 2]], [[f64; 2]; 3]) = if straight {
            (&[[-0.95, 0.], [-0.62, 0.], [0.36, 0.56], [0.22, 0.69]],
             [[1.25, 0.94], [0.56, 0.16], [-0.04, 0.78]])
        } else {
            (&[[-2.65, -0.095], [-0.55, -0.095], [0.55, 0.19], [0.43, 0.36], [-0.58, 0.095], [-2.65, 0.095]],
             [[1.61, 0.94], [0.81, 0.03], [0.16, 0.65]])
        };
        parts.push(spot.polygon(&stem.iter().map(|&[x, y]| [x, y * side]).collect::<Vec<_>>()));
        parts.push(spot.polygon(&head.map(|[x, y]| [x, y * side])));
    }
    Shape::union(parts).0
}

/// Swiss arrows have open heads. A turn alone bends smoothly at the end of
/// the shaft, while an optional turn branches off halfway along it.
pub fn swiss_arrow(turns: &str, spot: Spot) -> Vec<Polygon> {
    let straight = turns.split(';').any(|t| t.trim() == "through");
    let mut parts = vec![];
    if straight {
        parts.push(spot.polygon(&[
            [-3., -0.09], [1.98, -0.09], [0.95, -0.30], [0.95, -0.46], [3., 0.],
            [0.95, 0.46], [0.95, 0.30], [1.98, 0.09], [-3., 0.09],
        ]));
    }
    for t in turns.split(';') {
        let side = match t.trim() {
            t if t.ends_with("left") => 1.,
            t if t.ends_with("right") => -1.,
            _ => continue,
        };
        let points: &[[f64; 2]] = if straight {
            &[[-0.80, 0.], [-0.50, 0.], [0.55, 0.80], [0.11, 0.26], [0.21, 0.15],
              [1.10, 1.35], [-0.30, 0.77], [-0.20, 0.65], [0.43, 0.94]]
        } else {
            &[[-3., -0.09], [-0.50, -0.09], [0.55, 0.08], [1.46, 0.59],
              [1.20, 0.07], [1.32, -0.02], [2.15, 1.25],
              [0.64, 0.69], [0.76, 0.58], [1.34, 0.73],
              [0.45, 0.24], [-0.54, 0.09], [-3., 0.09]]
        };
        parts.push(spot.polygon(&points.iter().map(|&[x, y]| [x, y * side]).collect::<Vec<_>>()));
    }
    Shape::union(parts).0
}

pub fn tooth(spot: Spot, left: f64) -> Polygon {
    spot.polygon(&[[0., left - 0.3], [0., left + 0.3], [-0.7, left]])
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
            tooth(spot, x)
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
    fn swiss_arrows_cover_turn_variants_with_one_stem() {
        for turns in ["through", "left", "right", "slight_left", "slight_right", "through;left", "through;right", "left;right", "slight_left;right"] {
            let polys = swiss_arrow(turns, EAST);
            assert_eq!(polys.len(), 1, "{turns}: expected one connected polygon, got {}", polys.len());
            assert!(polys[0].area() > 1.0, "{turns}: area {}", polys[0].area());
        }
        let [lo, hi] = Shape(swiss_arrow("slight_left;right", EAST)).bounds();
        assert!((lo.y + hi.y).abs() < 1e-6, "symmetric fork: lo={lo} hi={hi}");
        assert!(hi.y > 1.0 && lo.y < -1.0, "fork reaches both sides: lo={lo} hi={hi}");
    }

    #[test]
    fn teeth_face_the_driver() {
        let teeth = give_way(Country::CH, EAST, [0., -3.]);
        assert_eq!(teeth.len(), 4);
        assert!(teeth.iter().all(|t| t.rings[0].iter().filter(|p| p.x > -0.01).count() == 2 && t.bounds()[1].y < 0.));
        assert_eq!(wedge(EAST, 0.8, 10.).iter().filter(|p| p.area() > 0.).count(), wedge(EAST, 0.8, 10.).len());
    }
}
