//! What the shaders look things up in: noise made here, and photographs the
//! host decodes.
use map_format::wire::{put, take};
use wgpu::{Device, Queue, TextureFormat, TextureView};

/// Four bytes a pixel, sRGB and coverage, from the top left.
pub struct Picture {
    pub size: [u32; 2],
    pub rgba: Vec<u8>,
}

/// Where the pictures are in the repository, in the order [`Pictures`] takes.
/// Together about 1.2 MB.
pub const PICTURES: [&str; 6] = [
    "assets/landscape/leaves.webp", "assets/landscape/bark.webp", "public/riva/asphalt.webp",
    "assets/landscape/facades.webp", "assets/landscape/turf.webp", "assets/landscape/hills.webp",
];
pub type Pictures = [Picture; PICTURES.len()];

const NOISE: usize = 256;
/// The sky's half of the panorama, as large as WebGL2 always takes.
const SKY: [usize; 2] = [2048, 512];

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

/// One of [`PICTURES`] as the GPU takes it, with all its mips. Making it needs
/// many times its size, on a page better in a worker.
pub struct Ready {
    size: [u32; 2],
    mips: Vec<Vec<u8>>,
}

impl Ready {
    /// `index` in [`PICTURES`].
    pub fn new(index: usize, picture: &Picture) -> Self {
        let mut level = Level::photo(picture);
        if index == 5 { level = level.resized(SKY, level.size[1] / 2); }
        if index == 0 { level.bleed(); }
        // Cells of an atlas must not run into each other.
        Self::mipped(level, true, if index == 0 { 6 } else { 12 })
    }

    fn mipped(mut level: Level, srgb: bool, most: u32) -> Self {
        let size = level.size.map(|s| s as u32);
        let count = (size[0].max(size[1]).ilog2() + 1).min(most);
        let mips = (0..count).map(|i| {
            if i > 0 { level = level.half(); }
            level.bytes(srgb)
        }).collect();
        Self { size, mips }
    }

    /// For [`Self::read`], in another memory of the same program.
    pub fn write(&self) -> Vec<u8> {
        let mut out = vec![];
        put(&mut out, &self.size);
        for m in &self.mips { put(&mut out, m); }
        out
    }

    pub fn read(mut bytes: &[u8]) -> Option<Self> {
        let size: [u32; 2] = take(&mut bytes)?.try_into().ok()?;
        let mut mips: Vec<Vec<u8>> = vec![];
        while !bytes.is_empty() { mips.push(take(&mut bytes)?); }
        let whole = |(i, m): (usize, &Vec<u8>)| m.len() as u64 == size.iter().map(|s| u64::from((s >> i).max(1))).product::<u64>() * 4;
        (!mips.is_empty() && mips.len() < 16 && mips.iter().enumerate().all(whole)).then_some(Self { size, mips })
    }
}

/// Texels in linear light.
struct Level {
    size: [usize; 2],
    texels: Vec<[f32; 4]>,
}

impl Level {
    /// Four independent channels of white noise. Interpolated it is value
    /// noise, and its mips fade to the average by themselves.
    fn noise() -> Self {
        let mut random = Random(7);
        Self { size: [NOISE; 2], texels: (0..NOISE * NOISE).map(|_| [0; 4].map(|_: i32| random.next())).collect() }
    }

    fn photo(p: &Picture) -> Self {
        let linear: Vec<f32> = (0..=255u8).map(|v| {
            let v = f32::from(v) / 255.;
            if v <= 0.04045 { v / 12.92 } else { ((v + 0.055) / 1.055).powf(2.4) }
        }).collect();
        let light = |v: u8| linear[v as usize];
        Self {
            size: p.size.map(|s| s as usize),
            texels: p.rgba.chunks_exact(4).map(|c| [light(c[0]), light(c[1]), light(c[2]), f32::from(c[3]) / 255.]).collect(),
        }
    }

    /// The average over the texels each new one covers.
    fn resized(&self, size: [usize; 2], rows: usize) -> Self {
        let share = |i: usize, n: usize, of: usize| (i * of / n)..((i + 1) * of).div_ceil(n);
        Self {
            size,
            texels: (0..size[0] * size[1]).map(|i| {
                let (xs, ys) = (share(i % size[0], size[0], self.size[0]), share(i / size[0], size[1], rows));
                let count = (xs.len() * ys.len()) as f32;
                let mut sum = [0.; 4];
                for y in ys { for c in &self.texels[y * self.size[0]..][xs.clone()] { for k in 0..4 { sum[k] += c[k] / count; } } }
                sum
            }).collect(),
        }
    }

    /// Averages by halves, weighted by coverage: what is see-through has no
    /// colour.
    fn half(&self) -> Self {
        let [wide, high] = self.size;
        let size = self.size.map(|s| (s / 2).max(1));
        let at = |x: usize, y: usize| self.texels[y.min(high - 1) * wide + x.min(wide - 1)];
        Self {
            size,
            texels: (0..size[0] * size[1]).map(|i| {
                let (x, y) = (i % size[0] * 2, i / size[0] * 2);
                let four = [at(x, y), at(x + 1, y), at(x, y + 1), at(x + 1, y + 1)];
                let cover: f32 = four.iter().map(|c| c[3] + 1e-4).sum();
                let mean = |k: usize| four.iter().map(|c| c[k] * (c[3] + 1e-4)).sum::<f32>() / cover;
                [mean(0), mean(1), mean(2), four.iter().map(|c| c[3]).sum::<f32>() / 4.]
            }).collect(),
        }
    }

    /// Gives what is see-through the colour of what is near, as filters mix it
    /// into the edges.
    fn bleed(&mut self) {
        let small = (0..3).fold(self.half(), |l, _| l.half());
        let [wide, _] = self.size;
        for (i, c) in self.texels.iter_mut().enumerate() {
            let near = small.texels[(i / wide / 16).min(small.size[1] - 1) * small.size[0] + (i % wide / 16).min(small.size[0] - 1)];
            for k in 0..3 { c[k] = near[k] + (c[k] - near[k]) * c[3]; }
        }
    }

    fn bytes(&self, srgb: bool) -> Vec<u8> {
        // Finer than a byte's steps near black, where the curve is steep.
        const FINE: usize = 4096;
        let curve: Vec<u8> = (0..=FINE).map(|i| {
            let v = i as f32 / FINE as f32;
            let v = if !srgb { v } else if v <= 0.003_130_8 { v * 12.92 } else { 1.055 * v.powf(1. / 2.4) - 0.055 };
            (v * 255.).round() as u8
        }).collect();
        let byte = |v: f32| curve[(v.clamp(0., 1.) * FINE as f32 + 0.5) as usize];
        self.texels.iter().flat_map(|c| [byte(c[0]), byte(c[1]), byte(c[2]), (c[3].clamp(0., 1.) * 255.).round() as u8]).collect()
    }
}

pub struct Textures {
    /// The noise, then in the order of [`PICTURES`].
    pub views: Vec<TextureView>,
    pub bytes: u64,
}

impl Textures {
    /// Each picture is let go once the GPU has it. Grey for those that lack.
    pub fn new(device: &Device, queue: &Queue, pictures: impl Iterator<Item = Ready>) -> Self {
        let mut out = Self { views: vec![], bytes: 0 };
        out.add(device, queue, "noise", Ready::mipped(Level::noise(), false, 9), false);
        for (picture, label) in pictures.chain(std::iter::repeat_with(|| Ready { size: [1; 2], mips: vec![vec![128; 4]] })).zip(PICTURES) { out.add(device, queue, label, picture, true); }
        out
    }

    fn add(&mut self, device: &Device, queue: &Queue, label: &str, picture: Ready, srgb: bool) {
        let extent = |i: u32| wgpu::Extent3d { width: (picture.size[0] >> i).max(1), height: (picture.size[1] >> i).max(1), depth_or_array_layers: 1 };
        let texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some(label), size: extent(0), mip_level_count: picture.mips.len() as u32, sample_count: 1, dimension: wgpu::TextureDimension::D2,
            format: if srgb { TextureFormat::Rgba8UnormSrgb } else { TextureFormat::Rgba8Unorm },
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST, view_formats: &[], texture_binding_view_dimension: None,
        });
        for (bytes, mip_level) in picture.mips.iter().zip(0..) {
            self.bytes += bytes.len() as u64;
            queue.write_texture(
                wgpu::TexelCopyTextureInfo { texture: &texture, mip_level, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
                bytes,
                wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(extent(mip_level).width * 4), rows_per_image: None },
                extent(mip_level),
            );
        }
        // Else the copies of all of them wait for the next frame together.
        queue.submit([]);
        self.views.push(texture.create_view(&Default::default()));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mips_average_light_and_ignore_what_is_see_through() {
        let p = Picture { size: [2, 2], rgba: [[255, 255, 255, 255], [0, 0, 0, 255], [9, 200, 9, 0], [9, 200, 9, 0]].concat() };
        let half = Level::photo(&p).half();
        assert_eq!(half.bytes(true), [188, 188, 188, 128]);
        assert_eq!(Level::photo(&p).bytes(true), p.rgba);
        let wide = Level { size: [6, 4], texels: (0..24).map(|i| [(i / 6) as f32, (i % 6) as f32, 0., 1.]).collect() };
        let ready = Ready::new(1, &p);
        let sent = ready.write();
        assert_eq!(Ready::read(&sent).unwrap().mips, ready.mips);
        assert!(ready.mips.len() == 2 && Ready::read(&sent[..sent.len() - 1]).is_none() && Ready::read(&[]).is_none());
        // The upper two rows, by threes.
        assert_eq!(wide.resized([2, 1], 2).texels[1][..2], [0.5, 4.]);
    }
}
