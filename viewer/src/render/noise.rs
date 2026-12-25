//! The noise every material reads (scene.wgsl `cloud_noise`, `solid_noise`,
//! `noise_octaves`): one small tiling texture in the frame's bind group, in
//! place of four hashes and a blend per call. Red holds random values, one a
//! texel, which the shader blends smoothly. Green is red moved by [`SLICE`],
//! the next layer of solid noise. Blue and alpha hold smooth noise [`CELL`]
//! texels wide and a third of that, two octaves in one read. The mips fade
//! all of them to their mean.

pub const SIDE: usize = 256;
/// Texels per unit of the octaves. scene.wgsl `noise_octaves` has the same.
const CELL: usize = 8;
/// scene.wgsl `solid_noise` steps as far per layer.
const SLICE: [usize; 2] = [37, 17];

fn hash(x: usize, y: usize, seed: u32) -> f32 {
    let mut h = (x as u32).wrapping_mul(0x9e37_79b1) ^ (y as u32).wrapping_mul(0x85eb_ca77) ^ seed.wrapping_mul(0xc2b2_ae3d);
    h = (h ^ (h >> 15)).wrapping_mul(0x2c1b_3c6d);
    h = (h ^ (h >> 12)).wrapping_mul(0x297a_2d39);
    ((h ^ (h >> 15)) >> 24) as f32 / 255.
}

/// Value noise that repeats every `period` cells, as `cloud_noise` blends it.
fn smooth(x: f32, y: f32, period: usize, seed: u32) -> f32 {
    let (i, j) = (x.floor(), y.floor());
    let ease = |f: f32| f * f * (3. - 2. * f);
    let (u, v) = (ease(x - i), ease(y - j));
    let at = |di: usize, dj: usize| hash((i as usize + di) % period, (j as usize + dj) % period, seed);
    let mix = |a: f32, b: f32, t: f32| a + (b - a) * t;
    mix(mix(at(0, 0), at(1, 0), u), mix(at(0, 1), at(1, 1), u), v)
}

/// The largest level, RGBA rows.
pub fn bake() -> Vec<[u8; 4]> {
    let byte = |v: f32| (v * 255. + 0.5) as u8;
    let cells = SIDE / CELL;
    (0..SIDE * SIDE)
        .map(|i| {
            let (x, y) = (i % SIDE, i / SIDE);
            let (p, q) = (x as f32 / CELL as f32, y as f32 / CELL as f32);
            [
                byte(hash(x, y, 0)),
                byte(hash((x + SLICE[0]) % SIDE, (y + SLICE[1]) % SIDE, 0)),
                byte(smooth(p, q, cells, 1)),
                byte(smooth(3. * p, 3. * q, 3 * cells, 2)),
            ]
        })
        .collect()
}

/// The next level: each texel the mean of four.
fn halve(level: &[[u8; 4]], side: usize) -> Vec<[u8; 4]> {
    let half = side / 2;
    (0..half * half)
        .map(|i| {
            let at = 2 * (i / half) * side + 2 * (i % half);
            std::array::from_fn(|c| ((u32::from(level[at][c]) + u32::from(level[at + 1][c]) + u32::from(level[at + side][c]) + u32::from(level[at + side + 1][c]) + 2) / 4) as u8)
        })
        .collect()
}

pub struct Noise {
    view: wgpu::TextureView,
    sampler: wgpu::Sampler,
}

impl Noise {
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue) -> Self {
        let size = wgpu::Extent3d { width: SIDE as u32, height: SIDE as u32, depth_or_array_layers: 1 };
        let texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("noise"),
            size,
            mip_level_count: size.max_mips(wgpu::TextureDimension::D2),
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8Unorm,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let (mut level, mut side) = (bake(), SIDE);
        for mip in 0..texture.mip_level_count() {
            queue.write_texture(
                wgpu::TexelCopyTextureInfo { mip_level: mip, ..texture.as_image_copy() },
                bytemuck::cast_slice(&level),
                wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(4 * side as u32), rows_per_image: None },
                wgpu::Extent3d { width: side as u32, height: side as u32, depth_or_array_layers: 1 },
            );
            if side > 1 {
                level = halve(&level, side);
                side /= 2;
            }
        }
        Self {
            view: texture.create_view(&Default::default()),
            sampler: device.create_sampler(&wgpu::SamplerDescriptor {
                label: Some("noise"),
                address_mode_u: wgpu::AddressMode::Repeat,
                address_mode_v: wgpu::AddressMode::Repeat,
                mag_filter: wgpu::FilterMode::Linear,
                min_filter: wgpu::FilterMode::Linear,
                mipmap_filter: wgpu::MipmapFilterMode::Linear,
                ..Default::default()
            }),
        }
    }

    pub(super) fn entries(&self) -> [wgpu::BindGroupEntry<'_>; 2] {
        [
            wgpu::BindGroupEntry { binding: 10, resource: wgpu::BindingResource::TextureView(&self.view) },
            wgpu::BindGroupEntry { binding: 11, resource: wgpu::BindingResource::Sampler(&self.sampler) },
        ]
    }

    /// Leaves ask for the clouds' shade per vertex.
    pub(super) fn layout() -> [wgpu::BindGroupLayoutEntry; 2] {
        let entry = |binding, ty| wgpu::BindGroupLayoutEntry { binding, visibility: wgpu::ShaderStages::VERTEX_FRAGMENT, ty, count: None };
        [
            entry(10, wgpu::BindingType::Texture {
                sample_type: wgpu::TextureSampleType::Float { filterable: true },
                view_dimension: wgpu::TextureViewDimension::D2,
                multisampled: false,
            }),
            entry(11, wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering)),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tiles_and_keeps_the_mean() {
        let texels = bake();
        for c in 0..4 {
            let mean = texels.iter().map(|t| f32::from(t[c])).sum::<f32>() / (255. * texels.len() as f32);
            assert!((mean - 0.5).abs() < 0.02, "channel {c}: {mean}");
        }
        // Green is the layer after red.
        assert_eq!(texels[5 * SIDE + 9][1], texels[(5 + SLICE[1]) * SIDE + 9 + SLICE[0]][0]);
        // No seam: the last texel is as close to the first as to the one before it.
        let step = |a: usize, b: usize, c: usize| (0..SIDE).map(|y| (i32::from(texels[y * SIDE + a][c]) - i32::from(texels[y * SIDE + b][c])).abs()).max().unwrap();
        assert!(step(SIDE - 1, 0, 2) <= step(SIDE - 2, SIDE - 1, 2) + 8);
        assert!(step(SIDE - 1, 0, 3) < 128);
        let mut level = texels;
        let mut side = SIDE;
        while side > 1 {
            level = halve(&level, side);
            side /= 2;
        }
        assert!(level[0].iter().all(|&v| (i32::from(v) - 128).abs() < 6), "{:?}", level[0]);
    }
}
