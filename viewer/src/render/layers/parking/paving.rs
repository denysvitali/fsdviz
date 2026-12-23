//! A painted arrow or yield line is also evidence of paving. Keep the
//! ground under it, even where a junction is wider than the vector road.
//! Build once per visible surface, in the plane of the original decal.
use crate::analysis::parking::{broad_ink, SURFACE};

pub const SIZE: usize = 128;
const BLOCK: usize = 6;
const SPAN: f32 = SIZE as f32 * BLOCK as f32 * 0.0375;

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub struct Placement {
    pub rows: [[f32; 4]; 2],
    pub field: std::rc::Rc<[u8]>,
}

/// World (x, z, 1) to UV. Alpha follows the visible decal. The last
/// component converts the sampled UNORM distance to metres.
pub fn rows([c, s, x, z]: [f32; 4], alpha: f32) -> [[f32; 4]; 2] {
    [
        [c / SPAN, -s / SPAN, 0.5 + (z * s - x * c) / SPAN, alpha],
        [s / SPAN, c / SPAN, 0.5 - (x * s + z * c) / SPAN, SPAN / SIZE as f32 * 255. / 7.],
    ]
}

pub fn distance(mask: &[u8]) -> Vec<u8> {
    let [w, h] = SURFACE;
    let mut field = vec![255u8; SIZE * SIZE];
    if mask.len() != w * h * 4 { return field; }
    let cell = |p, extent| (p + (SIZE * BLOCK - extent) / 2) / BLOCK;
    // Ignore isolated noise and paint removed by the crossing stencil.
    // Narrow lines need a smaller margin than the centre of a symbol.
    let ink = |i: usize| mask[4 * i + 3] > 96 && mask[4 * i] > 96;
    for y in (3..h - 3).step_by(2) {
        let row = SIZE * cell(y, h);
        for x in (3..w - 3).step_by(2) {
            let i = y * w + x;
            if !ink(i) || !(ink(i - 2) && ink(i + 2) || ink(i - 2 * w) && ink(i + 2 * w)) { continue; }
            let d = if mask[i * 4 + 2] != 0 && broad_ink(mask, i, 96) { 0 } else { 26 };
            let value = &mut field[row + cell(x, w)];
            *value = (*value).min(d);
        }
    }
    propagate(field)
}

/// Between parking scans a traced lane stripe can still be visible at
/// the mouth of a junction. Only give it a narrow strip of paving.
pub fn strokes(lines: &[[[f32; 2]; 2]]) -> Vec<u8> {
    let mut field = vec![255u8; SIZE * SIZE];
    let units = SIZE as f32 / SPAN;
    for line in lines {
        let [a, b] = line.map(glam::Vec2::from);
        let length = a.distance(b);
        if !(0.01..=75.).contains(&length) { continue; }
        let steps = (length * units * 1.5).ceil() as usize;
        for i in 0..=steps {
            let p = a.lerp(b, i as f32 / steps as f32);
            if p.abs().max_element() > 11.5 { continue; }
            let [x, y] = (p * units + SIZE as f32 * 0.5).to_array();
            field[y as usize * SIZE + x as usize] = 30;
        }
    }
    propagate(field)
}

fn propagate(mut field: Vec<u8>) -> Vec<u8> {
    // Two chamfer passes. One cell costs 7 units, a diagonal 10.
    // The padded rim is outside the image and stays clear.
    for i in SIZE + 1..field.len() - SIZE - 1 {
        let side = field[i - 1].min(field[i - SIZE]).saturating_add(7);
        let corner = field[i - SIZE - 1].min(field[i - SIZE + 1]).saturating_add(10);
        field[i] = field[i].min(side).min(corner);
    }
    for i in (SIZE + 1..field.len() - SIZE - 1).rev() {
        let side = field[i + 1].min(field[i + SIZE]).saturating_add(7);
        let corner = field[i + SIZE - 1].min(field[i + SIZE + 1]).saturating_add(10);
        field[i] = field[i].min(side).min(corner);
    }
    field
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec4;

    #[test]
    fn the_registered_triangle_supports_paving_and_clear_ground_stays_clear() {
        let [w, h] = SURFACE;
        let mut mask = vec![0; w * h * 4];
        let mut draw = |x: usize, y: usize| mask[4 * (y * w + x)..][..4].fill(255);
        let (x, y) = (w / 2 + 120, h / 2 - 160);
        for j in 0..50 {
            for i in 0..=j / 3 { draw(x - i, y + j); draw(x + i, y + j); }
        }
        for i in 0..33 { draw(x - 16 + i, y + 49); }
        draw(w / 2, h / 2);
        let field = distance(&mask);
        let [u, v] = rows([0., 1., 2., -1.], 0.7);
        let sample = |x, z| {
            let p = Vec4::new(x, z, 1., 0.);
            let cell = |row| (p.dot(row) * SIZE as f32) as usize;
            field[cell(v.into()) * SIZE + cell(u.into())] as f32 * v[3] / 255.
        };
        assert!(sample(2. - 4.5, -1. - 4.5) < 0.3);
        assert!(sample(2. - 6., -1. - 4.5) < 1.2);
        assert!(sample(2., -1.) > 4.);
        assert_eq!(u[3], 0.7);
    }

    #[test]
    fn empty_and_trimmed_pixels_never_extend_the_road() {
        let mask = [0, 255, 255, 255].repeat(SURFACE[0] * SURFACE[1]);
        for data in [mask.as_slice(), &[]] {
            assert!(distance(data).iter().all(|&d| d == 255));
        }
    }

    #[test]
    fn a_stroke_paves_only_its_own_neighbourhood() {
        let field = strokes(&[[[-3., -2.], [3., 2.]], [[f32::NAN, 0.], [1., 1.]]]);
        let centre = SIZE * (SIZE / 2) + SIZE / 2;
        assert_eq!(field[centre], 30);
        assert!(field[centre + 9 * SIZE] > 60);
        assert_eq!(field[0], 255);
        assert!(strokes(&[]).iter().all(|&d| d == 255));
    }
}
