//! Fast rendering's background while playing (paint.wgsl `fs_backdrop`).
use crate::render::gpu::linear;
use crate::render::layers::env_gpu::{Binding, Kit, Pipe, Shader};
use crate::render::texture::{pixel_texture, write_pixels};

pub(super) struct Backdrop {
    layout: wgpu::BindGroupLayout,
    pipeline: wgpu::RenderPipeline,
    module: Shader,
    sampler: wgpu::Sampler,
    texture: Option<(wgpu::Texture, wgpu::BindGroup)>,
}

impl Backdrop {
    pub fn new(kit: &Kit) -> Backdrop {
        let module = kit.paint_module();
        let layout = kit.layout("road backdrop", &[(11, Binding::Texture), (12, Binding::Sampler)]);
        let pipeline = Self::build(kit, &module, &layout);
        let sampler = kit.device.create_sampler(&linear("road backdrop"));
        Backdrop { layout, pipeline, module, sampler, texture: None }
    }

    fn build(kit: &Kit, module: &Shader, layout: &wgpu::BindGroupLayout) -> wgpu::RenderPipeline {
        kit.pipeline(&Pipe {
            label: "road backdrop", module, vs: "vs_backdrop", fs: "fs_backdrop",
            buffers: &[], layout, blend: None, cull: None, depth_write: false,
        })
    }

    pub fn retarget(&mut self, kit: &Kit) {
        self.pipeline = Self::build(kit, &self.module, &self.layout);
    }

    pub fn upload(&mut self, kit: &Kit, rgba: &[u8], w: u32, h: u32) {
        if self.texture.as_ref().is_none_or(|(t, _)| (t.width(), t.height()) != (w, h)) {
            let texture = pixel_texture(&kit.device, w, h, wgpu::TextureFormat::Rgba8UnormSrgb);
            let view = texture.create_view(&Default::default());
            let group = kit.group(
                "road backdrop",
                &self.layout,
                &[(11, wgpu::BindingResource::TextureView(&view)), (12, wgpu::BindingResource::Sampler(&self.sampler))],
            );
            self.texture = Some((texture, group));
        }
        if let Some((t, _)) = &self.texture {
            write_pixels(&kit.queue, t, rgba);
        }
    }

    /// False until there is an image.
    pub fn draw(&self, pass: &mut wgpu::RenderPass<'_>) -> bool {
        let Some((_, group)) = &self.texture else { return false };
        pass.set_pipeline(&self.pipeline);
        pass.set_bind_group(1, group, &[]);
        pass.draw(0..3, 0..1);
        true
    }

    pub fn bytes(&self) -> u64 {
        self.texture.as_ref().map_or(0, |(t, _)| u64::from(t.width()) * u64::from(t.height()) * 4)
    }
}
