//! The raised ground every vertex shader can ask for (scene.wgsl `lift_at`):
//! a small texture in the frame's bind group with the lift before and after
//! the last change. Filled by layers/hillside_gpu.rs. 1 × 1 and off natively.
use crate::render::layers::hillside::SIZE;

pub struct Lift {
    texture: wgpu::Texture,
    pub(super) view: wgpu::TextureView,
    pub(super) sampler: wgpu::Sampler,
    /// `FrameUniform::hills`: all zero is flat.
    pub placement: [[f32; 4]; 2],
}

/// Half floats filter everywhere, full ones don't. Metres from 0 to `hillside::MOST`.
fn half(v: f32) -> u16 {
    // Minus zero too: its sign bit would read as two metres.
    if v.is_nan() || v <= 0. { return 0; }
    let bits = v.to_bits();
    // Below the smallest normal half nothing shows.
    ((bits >> 13) as i32 - (112 << 10)).max(0) as u16
}

impl Lift {
    pub fn new(device: &wgpu::Device) -> Self {
        let side = if cfg!(target_arch = "wasm32") { SIZE as u32 } else { 1 };
        let texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("raised ground"),
            size: wgpu::Extent3d { width: side, height: side, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rg16Float,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        Self {
            view: texture.create_view(&Default::default()),
            sampler: device.create_sampler(&wgpu::SamplerDescriptor {
                label: Some("raised ground"), mag_filter: wgpu::FilterMode::Linear, min_filter: wgpu::FilterMode::Linear, ..Default::default()
            }),
            texture,
            placement: [[0.; 4]; 2],
        }
    }

    /// Both fields, `SIZE`² metres each. Empty is flat.
    pub fn write(&self, queue: &wgpu::Queue, before: &[f32], after: &[f32]) {
        let at = |field: &[f32], i: usize| half(field.get(i).copied().unwrap_or(0.));
        let texels: Vec<[u16; 2]> = (0..SIZE * SIZE).map(|i| [at(before, i), at(after, i)]).collect();
        crate::render::texture::write_pixels(queue, &self.texture, bytemuck::cast_slice(&texels));
    }

    pub(super) fn entries(&self) -> [wgpu::BindGroupEntry<'_>; 2] {
        [
            wgpu::BindGroupEntry { binding: 7, resource: wgpu::BindingResource::TextureView(&self.view) },
            wgpu::BindGroupEntry { binding: 8, resource: wgpu::BindingResource::Sampler(&self.sampler) },
        ]
    }

    /// For the vertex stage of the frame and the shadow pass.
    pub(super) fn layout() -> [wgpu::BindGroupLayoutEntry; 2] {
        let entry = |binding, ty| wgpu::BindGroupLayoutEntry { binding, visibility: wgpu::ShaderStages::VERTEX, ty, count: None };
        [
            entry(7, wgpu::BindingType::Texture {
                sample_type: wgpu::TextureSampleType::Float { filterable: true },
                view_dimension: wgpu::TextureViewDimension::D2,
                multisampled: false,
            }),
            entry(8, wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering)),
        ]
    }
}

#[test]
fn halves_keep_centimetres() {
    let back = |h: u16| if h == 0 { 0. } else { f32::from_bits((u32::from(h) + (112 << 10)) << 13) };
    for v in [0., 0.05, 0.4, 1., 3.3, 6.52, 19.99] {
        assert!((back(half(v)) - v).abs() < 0.02, "{v}");
    }
    assert_eq!([1., -3., -0., f32::NAN].map(half), [0x3c00, 0, 0, 0]);
}
