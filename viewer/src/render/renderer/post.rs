//! Bloom, local contrast, a grade, a faint vignette and grain for the
//! recorded light. The scene resolves into a texture instead of the canvas,
//! its brightest parts blur down and back up a short chain, and one pass
//! combines them. Only Full spends it, and the frame budget drops it with
//! the shadows.
use super::{Gpu, Renderer};
use crate::render::quality::LiveLighting;
use crate::render::gpu::filled_buffer;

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

pub(super) struct Post {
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
    fn new(gpu: &Gpu) -> Self {
        let device = &gpu.device;
        let module = device.create_shader_module(wgpu::include_wgsl!("../shaders/post.wgsl"));
        let texture = |binding| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Texture {
                sample_type: wgpu::TextureSampleType::Float { filterable: true },
                view_dimension: wgpu::TextureViewDimension::D2,
                multisampled: false,
            },
            count: None,
        };
        let grade = wgpu::BindGroupLayoutEntry {
            binding: 0,
            visibility: wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
            count: None,
        };
        let filter = wgpu::BindGroupLayoutEntry { binding: 3, ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering), ..grade };
        let entries = [grade, texture(1), filter, texture(2)];
        let layouts = [3, 4].map(|count| device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("post"), entries: &entries[..count] }));
        let pipeline = |entry, format, blend| crate::render::gpu::render_pipeline(device, &wgpu::RenderPipelineDescriptor {
            label: Some(entry),
            layout: Some(&device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("post"), bind_group_layouts: &[Some(&layouts[usize::from(entry == "fs_finish")])], immediate_size: 0,
            })),
            vertex: wgpu::VertexState { module: &module, entry_point: Some("vs_post"), compilation_options: Default::default(), buffers: &[] },
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some(entry),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState { format, blend, write_mask: wgpu::ColorWrites::ALL })],
            }),
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview_mask: None,
            cache: None,
        });
        // A running average up the chain can't clip, unlike a sum. It leans
        // toward the wide levels.
        let average = wgpu::BlendComponent {
            src_factor: wgpu::BlendFactor::Constant, dst_factor: wgpu::BlendFactor::OneMinusConstant, operation: wgpu::BlendOperation::Add,
        };
        Self {
            bright: pipeline("fs_bright", BLOOM, None),
            down: pipeline("fs_down", BLOOM, None),
            up: pipeline("fs_up", BLOOM, Some(wgpu::BlendState { color: average, alpha: average })),
            finish: pipeline("fs_finish", gpu.view_format, None),
            sampler: device.create_sampler(&wgpu::SamplerDescriptor {
                label: Some("post"), mag_filter: wgpu::FilterMode::Linear, min_filter: wgpu::FilterMode::Linear, ..Default::default()
            }),
            grade: (filled_buffer(device, &gpu.queue, "grade", bytemuck::bytes_of(&[0f32; 4]), wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST), [0.; 4]),
            layouts,
            chain: None,
        }
    }

    fn group(&self, device: &wgpu::Device, source: &wgpu::TextureView, bloom: Option<&wgpu::TextureView>) -> wgpu::BindGroup {
        let mut entries = vec![
            wgpu::BindGroupEntry { binding: 0, resource: self.grade.0.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(source) },
            wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::Sampler(&self.sampler) },
        ];
        entries.extend(bloom.map(|view| wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::TextureView(view) }));
        device.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("post"), layout: &self.layouts[usize::from(bloom.is_some())], entries: &entries })
    }

    fn fit(&mut self, gpu: &Gpu, size: (u32, u32)) {
        if self.chain.as_ref().is_some_and(|c| c.size == size) {
            return;
        }
        let device = &gpu.device;
        let view = |(width, height): (u32, u32), format| {
            device.create_texture(&wgpu::TextureDescriptor {
                label: Some("post"),
                size: wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
                texture_binding_view_dimension: None,
            }).create_view(&Default::default())
        };
        let image = |view: wgpu::TextureView| Image { group: self.group(device, &view, None), view };
        let scene = image(view(size, gpu.view_format));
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
                    view: target, depth_slice: None, resolve_target: None,
                    ops: wgpu::Operations { load, store: wgpu::StoreOp::Store },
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

impl Renderer {
    /// Whether this frame ends in the post passes, sized and graded.
    pub(super) fn prepare_post(&mut self) -> bool {
        // Software renderers (Fast) and a slowed car view go without.
        let affordable = self.budget.tone_map && match self.live {
            Some(d) => matches!(d.lighting, LiveLighting::Full | LiveLighting::Compact),
            None => !self.constrained(),
        };
        let Some(recorded) = self.recorded.filter(|_| affordable && self.parked.is_none()) else {
            // Its textures are as large as the canvas.
            if let Some(post) = &mut self.post {
                post.chain = None;
            }
            return false;
        };
        let (gpu, size) = (&self.gpu, self.draw_size);
        let post = self.post.get_or_insert_with(|| Post::new(gpu));
        post.fit(gpu, size);
        let night = recorded.day.night;
        // Strength, threshold, vignette, night. In 8 bits a sunlit wall is as
        // bright as a lamp, so by day next to nothing blooms.
        let grade = [0.14 + 0.24 * night, 0.98 - 0.26 * night, 0.04 + 0.04 * night, night];
        if std::mem::replace(&mut post.grade.1, grade) != grade {
            gpu.queue.write_buffer(&post.grade.0, 0, bytemuck::bytes_of(&grade));
        }
        true
    }
}
