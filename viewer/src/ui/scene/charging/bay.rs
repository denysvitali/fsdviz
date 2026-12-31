//! A reusable parking bay in metres, centred on the car with its rear at +Z.
//! The same pavement and hardware are instanced along a reported row.
use crate::render::glb::Part;
use crate::render::layers::traffic_mesh::{hex, matte, mipped_texture, Ink, Mesh};
use crate::render::material::MaterialParams;
use crate::render::model::{GpuModel, Uploader};
use glam::{Mat4, Vec3};

pub(super) const WIDTH: f32 = 2.9;
pub(super) const FRONT: f32 = -6.25;
pub(super) const BACK: f32 = 0.67;
const SIZE: u32 = 512;

// Staggered concrete blocks. Separate scales for the aggregate, variations
// between pours, tyre wear and chipped paint. Bake once, including mip levels.
fn paving() -> Vec<u8> {
    let mut pixels = Vec::with_capacity((SIZE * SIZE * 4) as usize);
    let mut seed = 173_u32;
    for y in 0..SIZE {
        let row = y / 14;
        let end = y % 14;
        for x in 0..SIZE {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            let grain = (seed & 255) as i32 - 128;
            let along = x + (row % 2) * 34;
            let block = along / 68;
            let joint = along % 68;
            let tone = ((row * 79 + block * 137 + block * row * 53) % 19) as i32 - 9;
            let edge = x.min(SIZE - 1 - x) as i32;
            let rut = (38 - (edge - 118).abs()).max(0);
            let mut v = 116 + tone + grain / 6 - rut / 3;
            if (6..397).contains(&y) && edge < 8 + grain / 90 && grain > -117 {
                v = 209 + grain / 5 + tone;
            }
            if end == 0 || joint < 2 {
                v = v * 2 / 3;
            } else if end == 1 || joint == 2 {
                v += 12;
            }
            // Recess at the drainage channel and the expansion joint at the aisle.
            if (395..402).contains(&y) || y < 2 { v /= 2; }
            let grey = v.clamp(0, 253) as u8;
            pixels.extend_from_slice(&[grey + 2, grey + 1, grey, 255]);
        }
    }
    pixels
}

pub(super) fn surface(up: &Uploader) -> GpuModel {
    let w = WIDTH * 0.5;
    let vertices = [[-w, 0.01, FRONT], [w, 0.01, FRONT], [-w, 0.01, BACK], [w, 0.01, BACK]];
    let quad = Part::from_arrays(&vertices, &[[0., 1., 0.]; 4],
        &[[0., 0.], [1., 0.], [0., 1.], [1., 1.]], &[0, 2, 1, 1, 2, 3]);
    let finish = MaterialParams { base_texture: Some(0), casts_shadow: false, ..matte(0.94) };
    let texture = mipped_texture(up, SIZE, &paving(), wgpu::TextureFormat::Rgba8UnormSrgb);
    GpuModel::from_parts(up, &[(quad, finish)], Some(&texture))
}

pub(super) fn edging(up: &Uploader) -> GpuModel {
    let mut mesh = Mesh::new();
    let at = |x, y, z| Mat4::from_translation(Vec3::new(x, y, z));
    for i in -1..=1 {
        let length = WIDTH / 3.;
        let x = i as f32 * length;
        mesh.box_at(at(x, 0.087, BACK - 0.095), Vec3::new(length - 0.005, 0.21, 0.19),
            hex([0x94928e, 0x999793, 0x979691][(i + 1) as usize]), 0.018);
    }
    // Flush slotted drain across the downhill end of each bay.
    mesh.box_at(at(0., 0.008, -0.86), Vec3::new(WIDTH - 0.004, 0.016, 0.13), hex(0x222325), 0.003);
    for side in [-1., 1.] {
        mesh.box_at(at(0., 0.018, -0.86 + side * 0.059), Vec3::new(WIDTH, 0.009, 0.011), Ink::Metal(0x808180), 0.);
    }
    for i in 0..64 {
        let x = WIDTH * ((i as f32 + 0.5) / 64. - 0.5);
        mesh.box_at(at(x, 0.018, -0.86), Vec3::new(0.024, 0.008, 0.11), Ink::Metal(0x686969), 0.);
    }
    mesh.upload(up, matte(0.82), matte(0.82))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn even_the_lightest_paint_stays_in_gamut() {
        let pixels = paving();
        assert_eq!(pixels.len(), (SIZE * SIZE * 4) as usize);
        assert!(pixels.chunks_exact(4).all(|p| p[0] > p[1] && p[1] > p[2] && p[3] == 255));
    }
}
