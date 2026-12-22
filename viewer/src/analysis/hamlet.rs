//! Farmhouses scattered over the countryside.
use super::meadow::random;

/// Lattice pitch and farthest house in metres.
pub const PITCH: f64 = 28.0;
pub const RADIUS: f64 = 495.0;
/// Upper bound on houses per populate.
pub const CAPACITY: usize = 1600;

/// One farmhouse relative to the countryside centre (scene x, z).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct House {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    /// Rotation around Y, radians.
    pub rotation: f64,
    /// Facade row 0..4 (the TypeScript `style / 4` texture offset).
    pub style: u8,
    /// Model scale: width (x), height (y), depth (z).
    pub scale: [f64; 3],
}

impl House {
    /// The ground shadow as a stroke from the house away from the sun
    /// (`angle` in the x/z plane, `slope` its elevation tangent): end
    /// point and stroke width, for the baked shadow mask.
    pub fn shadow(&self, angle: f64, slope: f64) -> ([f64; 2], f64) {
        let length = self.scale[1] * 0.7 / slope;
        ([self.x - length * angle.cos(), self.z - length * angle.sin()], self.scale[0])
    }
}

/// Houses in clustered 4×4-cell villages on a 28 m lattice around scene
/// centre (cx, cz). `ground(x, z)` is [`super::valley::Countryside::foundation`].
pub fn houses(cx: f64, cz: f64, ground: impl Fn(f64, f64) -> Option<f64>, out: &mut Vec<House>) {
    out.clear();
    let (u, v) = ((cx / PITCH).floor() as i32, (cz / PITCH).floor() as i32);
    for i in u - 19..=u + 19 {
        for j in v - 19..=v + 19 {
            let (a, b) = (i.div_euclid(4), j.div_euclid(4));
            if random(a, b, 42) > 0.39 || random(i, j, 43) > 0.57 {
                continue;
            }
            let x = PITCH * i as f64 + random(i, j, 44) * 6.0 - cx;
            let z = PITCH * j as f64 + random(i, j, 45) * 6.0 - cz;
            if x * x + z * z > RADIUS * RADIUS {
                continue;
            }
            let Some(y) = ground(x, z) else { continue };
            let rotation = random(a, b, 46) * std::f64::consts::PI + (random(i, j, 47) + 0.5).floor() * std::f64::consts::FRAC_PI_2;
            let style = (random(i, j, 51) * 4.0).floor() as u8;
            let width = if style == 1 { 14.0 } else { 8.0 } + random(i, j, 48) * 5.0;
            let height = if style == 1 { 5.0 } else { 6.0 } + random(i, j, 49) * 3.1;
            out.push(House { x, y, z, rotation, style, scale: [width, height, 7.0 + random(i, j, 50) * 3.0] });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn places_the_same_villages_on_flat_ground_only() {
        let mut a = vec![];
        houses(100.0, -40.0, |x, _| (x > 0.0).then_some(1.5), &mut a);
        assert!(!a.is_empty() && a.len() <= CAPACITY);
        assert!(a.iter().all(|h| h.x > 0.0 && h.y == 1.5 && h.x.hypot(h.z) <= RADIUS && h.style < 4));
        let mut b = vec![];
        houses(100.0, -40.0, |x, _| (x > 0.0).then_some(1.5), &mut b);
        assert_eq!(a, b);
        let (end, width) = a[0].shadow(0.0, 1.0);
        assert!(end[0] < a[0].x && width == a[0].scale[0]);
    }
}
