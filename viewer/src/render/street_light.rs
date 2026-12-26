//! The street light every lit surface samples (scene.wgsl `street_lamps`):
//! one small ground texture in the frame's bind group. The lamp layer
//! (layers/lamps_gpu.rs) fills and places it. Black and 1 × 1 natively.
use crate::render::gpu::{linear, texture_2d};
use crate::render::layers::lamps::SIZE;

pub struct StreetLight {
    texture: wgpu::Texture,
    pub(super) view: wgpu::TextureView,
    pub(super) sampler: wgpu::Sampler,
    /// `FrameUniform::street`: all zero is dark.
    pub placement: [[f32; 4]; 2],
    /// `FrameUniform::city`.
    pub city: [f32; 4],
}

impl StreetLight {
    pub fn new(device: &wgpu::Device) -> Self {
        let side = if cfg!(target_arch = "wasm32") { SIZE as u32 } else { 1 };
        let texture = device.create_texture(&texture_2d(
            "street light", [side; 2], wgpu::TextureFormat::Rgba8Unorm, wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        ));
        Self {
            view: texture.create_view(&Default::default()),
            sampler: device.create_sampler(&linear("street light")),
            texture,
            placement: [[0.; 4]; 2],
            city: [0.; 4],
        }
    }

    /// Replaces the field, `SIZE`² texels.
    pub fn write(&self, queue: &wgpu::Queue, texels: &[[u8; 4]]) {
        crate::render::texture::write_pixels(queue, &self.texture, bytemuck::cast_slice(texels));
    }
}
