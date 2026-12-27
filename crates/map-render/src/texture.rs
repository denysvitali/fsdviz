//! The two pictures the shaders look things up in. Made here, not loaded.
use wgpu::{Device, Queue, TextureView};

pub const SIZE: usize = 256;

/// Repeatable numbers from 0 to 1 (SplitMix64).
pub struct Random(pub u64);

impl Random {
    pub fn next(&mut self) -> f32 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 40) as f32 / (1u64 << 24) as f32
    }

    pub fn range(&mut self, lo: f32, hi: f32) -> f32 {
        lo + (hi - lo) * self.next()
    }
}

/// Four independent channels of white noise. Interpolated it is value noise,
/// and its mips fade to the average by themselves.
fn noise() -> Vec<[f32; 4]> {
    let mut random = Random(7);
    (0..SIZE * SIZE).map(|_| [0; 4].map(|_: i32| random.next())).collect()
}

/// A spray of leaves on transparent ground: brightness, warmth, depth and
/// coverage.
fn leaves() -> Vec<[f32; 4]> {
    let mut random = Random(23);
    let mut out = vec![[0.45, 0.5, 0., 0.]; SIZE * SIZE];
    let middle = SIZE as f32 / 2.;
    const COUNT: usize = 620;
    for i in 0..COUNT {
        // From the back of the spray to its front.
        let depth = i as f32 / COUNT as f32;
        let (angle, r) = (random.range(0., std::f32::consts::TAU), random.next().sqrt() * (0.94 - 0.16 * depth));
        let ragged = 0.86 + 0.05 * (angle * 3.).sin() + 0.09 * (angle * 8. + 1.).sin();
        let centre = [middle + angle.cos() * r * ragged * (middle - 17.), middle + angle.sin() * r * ragged * (middle - 17.)];
        let turn = angle + random.range(-1.1, 1.1);
        let (s, c) = turn.sin_cos();
        let (long, wide) = (random.range(9.5, 15.5), random.range(4.4, 7.2));
        let tone = 0.30 + 0.48 * depth + random.range(-0.13, 0.17);
        let warm = random.next();
        for y in (centre[1] - long) as usize..=(centre[1] + long) as usize {
            for x in (centre[0] - long) as usize..=(centre[0] + long) as usize {
                let d = [x as f32 + 0.5 - centre[0], y as f32 + 0.5 - centre[1]];
                let (u, v) = ((d[0] * c + d[1] * s) / long, (d[1] * c - d[0] * s) / wide);
                // Two arcs meeting in a point at either end.
                let edge = 1. - u * u - v.abs();
                if edge <= 0. || x >= SIZE || y >= SIZE { continue; }
                let rib = 1. - 0.24 * (1. - (v.abs() * 6.).min(1.));
                let half = if v > 0. { 1.1 } else { 0.92 };
                out[y * SIZE + x] = [(tone * rib * half).min(1.), warm, depth, 1.];
            }
        }
    }
    out
}

/// Averages by halves. With `cover` the last channel is coverage: it weighs
/// the others, and is raised so that distant sprays don't thin out.
fn levels(mut level: Vec<[f32; 4]>, cover: bool) -> Vec<Vec<u8>> {
    let mut size = SIZE;
    let mut out = vec![];
    loop {
        out.push(level.iter().flatten().map(|v| (v.clamp(0., 1.) * 255.).round() as u8).collect());
        if size == 1 { return out; }
        size /= 2;
        let wide = size * 2;
        level = (0..size * size).map(|i| {
            let (x, y) = (i % size * 2, i / size * 2);
            let four = [level[y * wide + x], level[y * wide + x + 1], level[(y + 1) * wide + x], level[(y + 1) * wide + x + 1]];
            let mean = |f: &dyn Fn(&[f32; 4]) -> f32| four.iter().map(f).sum::<f32>() / 4.;
            if !cover { return [0, 1, 2, 3].map(|c| mean(&|p| p[c])); }
            let weight = mean(&|p| p[3] + 1e-4);
            let [a, b, c] = [0, 1, 2].map(|c| mean(&|p| p[c] * (p[3] + 1e-4)) / weight);
            [a, b, c, (mean(&|p| p[3]) * 1.06).min(1.)]
        }).collect();
    }
}

fn upload(device: &Device, queue: &Queue, label: &str, levels: &[Vec<u8>]) -> TextureView {
    let extent = |size: u32| wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 1 };
    let texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: extent(SIZE as u32),
        mip_level_count: levels.len() as u32,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8Unorm,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
        texture_binding_view_dimension: None,
    });
    for (i, texels) in levels.iter().enumerate() {
        let size = SIZE as u32 >> i;
        queue.write_texture(
            wgpu::TexelCopyTextureInfo { texture: &texture, mip_level: i as u32, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
            texels,
            wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(size * 4), rows_per_image: None },
            extent(size),
        );
    }
    texture.create_view(&Default::default())
}

pub fn noise_and_leaves(device: &Device, queue: &Queue) -> [TextureView; 2] {
    [upload(device, queue, "noise", &levels(noise(), false)), upload(device, queue, "leaves", &levels(leaves(), true))]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sprays_keep_their_cover_and_their_rim_clear() {
        let all = levels(leaves(), true);
        assert_eq!(all.len(), 9);
        let cover = |l: &Vec<u8>| l.chunks(4).map(|p| f32::from(p[3])).sum::<f32>() / l.len() as f32 * 4. / 255.;
        assert!((0.3..0.8).contains(&cover(&all[0])) && cover(&all[5]) >= cover(&all[0]), "{} {}", cover(&all[0]), cover(&all[5]));
        assert!((0..SIZE).all(|x| all[0][x * 4 + 3] == 0 && all[0][x * SIZE * 4 + 3] == 0));
    }
}
