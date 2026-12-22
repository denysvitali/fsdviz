//! Bloom, a soft vignette and dither for the recorded light. The scene
//! resolves into a texture instead of the canvas, its brightest parts
//! blur down and back up a short chain, and one pass combines them. Only
//! Full spends it, and the frame budget drops it with the shadows.
use super::{Gpu, Renderer};
use crate::render::quality::LiveLighting;
use wgpu::util::DeviceExt;

/// Half resolution to a sixteenth. Wider halos cost little more.
const LEVELS: usize = 4;

/// The chain keeps display-encoded colour, so 8 bits are enough.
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
    layout: wgpu::BindGroupLayout,
    sampler: wgpu::Sampler,
    grade: wgpu::Buffer,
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
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("post"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
                    count: None,
                },
                texture(1),
                texture(2),
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("post"), bind_group_layouts: &[Some(&layout)], immediate_size: 0,
        });
        let pipeline = |entry, format, blend| device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some(entry),
            layout: Some(&pipeline_layout),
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
        // A running average up the chain can't clip, unlike a sum.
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
            grade: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("grade"), contents: bytemuck::bytes_of(&[0f32; 4]), usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            }),
            layout,
            chain: None,
        }
    }

    fn group(&self, device: &wgpu::Device, source: &wgpu::TextureView, bloom: &wgpu::TextureView) -> wgpu::BindGroup {
        device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("post"),
            layout: &self.layout,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: self.grade.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(source) },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::TextureView(bloom) },
                wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::Sampler(&self.sampler) },
            ],
        })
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
        let image = |view: wgpu::TextureView| Image { group: self.group(device, &view, &view), view };
        let scene = image(view(size, gpu.view_format));
        let levels: Vec<_> = (1..=LEVELS).map(|i| image(view(((size.0 >> i).max(1), (size.1 >> i).max(1)), BLOOM))).collect();
        let combine = self.group(device, &scene.view, &levels[0].view);
        self.chain = Some(Chain { size, scene, levels, combine });
    }

    /// Where the scene pass should draw.
    pub fn target(&self) -> &wgpu::TextureView {
        &self.chain.as_ref().expect("fitted").scene.view
    }

    pub fn draw(&self, encoder: &mut wgpu::CommandEncoder, output: &wgpu::TextureView) {
        let chain = self.chain.as_ref().expect("fitted");
        let mut pass = |target: &wgpu::TextureView, pipeline: &wgpu::RenderPipeline, source: &wgpu::BindGroup, keep: bool| {
            let load = if keep { wgpu::LoadOp::Load } else { wgpu::LoadOp::Clear(wgpu::Color::BLACK) };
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
            if keep {
                pass.set_blend_constant(wgpu::Color { r: 0.55, g: 0.55, b: 0.55, a: 0.55 });
            }
            pass.draw(0..3, 0..1);
        };
        pass(&chain.levels[0].view, &self.bright, &chain.scene.group, false);
        for w in chain.levels.windows(2) {
            pass(&w[1].view, &self.down, &w[0].group, false);
        }
        for w in chain.levels.windows(2).rev() {
            pass(&w[0].view, &self.up, &w[1].group, true);
        }
        pass(output, &self.finish, &chain.combine, false);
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
        // Strength, threshold, vignette.
        let grade = [0.24 + 0.42 * night, 0.92 - 0.32 * night, 0.05 + 0.11 * night, 0.];
        gpu.queue.write_buffer(&post.grade, 0, bytemuck::bytes_of(&grade));
        true
    }
}
