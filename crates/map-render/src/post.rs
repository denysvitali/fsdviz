//! The common camera finish for map, replay and live views. A host
//! applies it once, after all its layers have drawn into the same image.

/// A quarter of the resolution to a sixteenth. Wider halos cost little more,
/// half the resolution would cost as much as all the rest.
const LEVELS: usize = 3;

/// The chain keeps display-encoded colour, so 8 bits are enough. Alpha is the
/// scene's brightness, which fs_finish needs blurred for local contrast.
const BLOOM: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;

struct Image {
    view: wgpu::TextureView,
    group: wgpu::BindGroup,
}

struct Chain {
    size: (u32, u32),
    scene: Image,
    levels: Vec<Image>,
    /// The scene and the finished bloom.
    combine: wgpu::BindGroup,
}

/// Bloom, local contrast, vignette and grain after tone mapping.
pub struct Post {
    format: wgpu::TextureFormat,
    /// One texture for the blur, and the bloom too for the last pass: in
    /// WebGL every bound texture costs five calls.
    layouts: [wgpu::BindGroupLayout; 2],
    sampler: wgpu::Sampler,
    grade: (wgpu::Buffer, [f32; 4]),
    bright: wgpu::RenderPipeline,
    down: wgpu::RenderPipeline,
    up: wgpu::RenderPipeline,
    finish: wgpu::RenderPipeline,
    chain: Option<Chain>,
}

impl Post {
    pub fn new(device: &wgpu::Device, format: wgpu::TextureFormat) -> Self {
        let (layouts, [bright, down, up, finish]) = crate::pipelines::post(device, format, BLOOM);
        let grade = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("grade"), size: 16, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false,
        });
        Self {
            format, layouts, bright, down, up, finish, grade: (grade, [0.; 4]), chain: None,
            sampler: device.create_sampler(&wgpu::SamplerDescriptor {
                label: Some("post"), mag_filter: wgpu::FilterMode::Linear, min_filter: wgpu::FilterMode::Linear, ..Default::default()
            }),
        }
    }

    /// Keep the compiled shaders when scaling back, free the large images.
    pub fn release(&mut self) { self.chain = None; }

    pub fn bytes(&self) -> u64 {
        self.chain.as_ref().map_or(0, |c| {
            let (w, h) = c.size;
            let pixels = |i: usize| u64::from((w >> i).max(1)) * u64::from((h >> i).max(1));
            4 * (pixels(0) + (2..2 + LEVELS).map(pixels).sum::<u64>())
        })
    }

    fn group(&self, device: &wgpu::Device, source: &wgpu::TextureView, bloom: Option<&wgpu::TextureView>) -> wgpu::BindGroup {
        let mut entries = vec![
            wgpu::BindGroupEntry { binding: 0, resource: self.grade.0.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(source) },
            wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(&self.sampler) },
        ];
        entries.extend(bloom.map(|view| wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(view) }));
        device.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("post"), layout: &self.layouts[usize::from(bloom.is_some())], entries: &entries })
    }

    pub fn prepare(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, size: (u32, u32), night: f32) {
        // In 8 bits a sunlit wall can be as bright as a lamp. Raise the
        // threshold in daylight so the wall does not wash out its neighbours.
        let grade = [0.14 + 0.24 * night, 0.98 - 0.26 * night, 0.04 + 0.04 * night, night];
        if std::mem::replace(&mut self.grade.1, grade) != grade {
            queue.write_buffer(&self.grade.0, 0, bytemuck::bytes_of(&grade));
        }
        if self.chain.as_ref().is_some_and(|c| c.size == size) {
            return;
        }
        let usage = wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING;
        let view = |(width, height), format| device.create_texture(&wgpu::TextureDescriptor {
            label: Some("post"), size: wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
            mip_level_count: 1, sample_count: 1, dimension: wgpu::TextureDimension::D2, format, usage,
            view_formats: &[], texture_binding_view_dimension: None,
        }).create_view(&Default::default());
        let image = |view: wgpu::TextureView| Image { group: self.group(device, &view, None), view };
        let scene = image(view(size, self.format));
        let levels: Vec<_> = (2..2 + LEVELS).map(|i| image(view(((size.0 >> i).max(1), (size.1 >> i).max(1)), BLOOM))).collect();
        let combine = self.group(device, &scene.view, Some(&levels[0].view));
        self.chain = Some(Chain { size, scene, levels, combine });
    }

    /// Where the scene pass should draw.
    pub fn target(&self) -> &wgpu::TextureView {
        &self.chain.as_ref().expect("fitted").scene.view
    }

    pub fn draw(&self, encoder: &mut wgpu::CommandEncoder, output: &wgpu::TextureView) {
        let chain = self.chain.as_ref().expect("fitted");
        let mut pass = |target: &wgpu::TextureView, pipeline: &wgpu::RenderPipeline, source: &wgpu::BindGroup, keep: Option<f64>| {
            let load = if keep.is_some() { wgpu::LoadOp::Load } else { wgpu::LoadOp::Clear(wgpu::Color::BLACK) };
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("post"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: target, resolve_target: None, depth_slice: None, ops: wgpu::Operations { load, store: wgpu::StoreOp::Store },
                })],
                ..Default::default()
            });
            pass.set_pipeline(pipeline);
            pass.set_bind_group(0, source, &[]);
            if let Some(k) = keep {
                pass.set_blend_constant(wgpu::Color { r: k, g: k, b: k, a: k });
            }
            pass.draw(0..3, 0..1);
        };
        pass(&chain.levels[0].view, &self.bright, &chain.scene.group, None);
        for w in chain.levels.windows(2) {
            pass(&w[1].view, &self.down, &w[0].group, None);
        }
        // The share of the wider halos.
        for (w, share) in chain.levels.windows(2).rev().zip([0.62, 0.38]) {
            pass(&w[0].view, &self.up, &w[1].group, Some(share));
        }
        pass(output, &self.finish, &chain.combine, None);
    }
}
