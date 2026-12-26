//! Small plane geometry shared by the analysis and the layers drawing it.
use glam::Vec2;

/// The point of the segment from `a` to `b` nearest `p`.
pub fn foot(p: Vec2, a: Vec2, b: Vec2) -> Vec2 {
    let d = b - a;
    a + d * ((p - a).dot(d) / d.length_squared().max(1e-6)).clamp(0., 1.)
}

/// [`super::terrain::smoothstep`] in single precision; `from` may exceed `to`.
pub fn smoothstep(x: f32, from: f32, to: f32) -> f32 {
    let t = ((x - from) / (to - from)).clamp(0., 1.);
    t * t * (3. - 2. * t)
}

/// Metres along a line.
pub fn length(line: &[Vec2]) -> f32 {
    line.windows(2).map(|w| w[0].distance(w[1])).sum()
}
