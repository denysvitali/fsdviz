//! GPU plumbing shared by the environment layers: shaders (shader.rs),
//! pipelines against the renderer's target, buffers, canvas
//! textures and the anchor that places world-fixed content in the scene.
use crate::render::shader::{self, Wgsl};
#[cfg(target_arch = "wasm32")]
use crate::render::gpu::copy_image;
use crate::render::gpu::{depth_test, filled_buffer, layout_entry, linear, pipeline_layout, render_pipeline, texture_2d, triangles, DEPTH, SAMPLER, TEXTURE, UNIFORM};
use crate::render::model::Resources;
use crate::render::renderer::{shadow_depth, Renderer, Target};
use crate::render::texture::{self, MipGen};
use std::rc::Rc;
#[cfg(target_arch = "wasm32")]
use wasm_bindgen::JsCast;

/// A layer's shader. Each look is a module of its own, made when a pipeline
/// first needs it: a page rarely switches.
#[derive(Clone)]
pub struct Shader(Rc<Looks>);

struct Looks {
    device: wgpu::Device,
    layer: Wgsl,
    modules: [std::cell::OnceCell<wgpu::ShaderModule>; 2],
}

impl Shader {
    pub fn module(&self, target: Target) -> &wgpu::ShaderModule {
        let Looks { device, layer, modules } = &*self.0;
        let recorded = target.recorded;
        modules[usize::from(recorded)].get_or_init(|| shader::compile(device, shader::Source::Layer { layer: *layer, recorded }))
    }
}

/// Device handles and what pipelines must match; cloned into each layer.
#[derive(Clone)]
pub struct Kit {
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    pub res: Rc<Resources>,
    pub target: Target,
    pub live: bool,
    anisotropic: bool,
    pub mips: Rc<MipGen>,
}

impl Kit {
    pub fn new(r: &Renderer) -> Kit {
        Kit {
            device: r.gpu.device.clone(), queue: r.gpu.queue.clone(), res: r.resources().clone(),
            target: r.target(), live: r.live.is_some(), anisotropic: r.gpu.anisotropic, mips: r.resources().mips.clone(),
        }
    }

    pub fn anisotropy(&self, samples: u16) -> u16 {
        if self.anisotropic { samples } else { 1 }
    }

    /// `layer`, compiled once a pipeline needs it.
    pub fn module(&self, layer: Wgsl) -> Shader {
        Shader(Rc::new(Looks { device: self.device.clone(), layer, modules: Default::default() }))
    }

    /// Four painters use different entry points in this same module.
    pub fn paint_module(&self) -> Shader {
        self.res.paint.get_or_init(|| self.module(Wgsl::Paint)).clone()
    }

    /// A group-1 layout from (binding, kind) entries visible to both stages.
    pub fn layout(&self, label: &str, entries: &[(u32, Binding)]) -> wgpu::BindGroupLayout {
        let entries: Vec<_> = entries
            .iter()
            .map(|&(binding, kind)| layout_entry(binding, wgpu::ShaderStages::VERTEX_FRAGMENT, match kind {
                Binding::Uniform => UNIFORM,
                Binding::Texture => TEXTURE,
                Binding::Sampler => SAMPLER,
            }))
            .collect();
        self.device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some(label), entries: &entries })
    }

    pub fn group(&self, label: &str, layout: &wgpu::BindGroupLayout, entries: &[(u32, wgpu::BindingResource)]) -> wgpu::BindGroup {
        let entries: Vec<_> =
            entries.iter().map(|(binding, resource)| wgpu::BindGroupEntry { binding: *binding, resource: resource.clone() }).collect();
        self.device.create_bind_group(&wgpu::BindGroupDescriptor { label: Some(label), layout, entries: &entries })
    }

    /// A scene-pass pipeline: group 0 the frame, group 1 `layout`.
    pub fn pipeline(&self, d: &Pipe) -> wgpu::RenderPipeline {
        self.scene_pipeline(d, None, wgpu::PrimitiveTopology::TriangleList, false)
    }

    /// [`Self::pipeline`] for what is opaque but has soft edges: the alpha says
    /// how many samples of a pixel it covers. Single-sampled, it says nothing.
    pub fn soft_pipeline(&self, d: &Pipe) -> wgpu::RenderPipeline {
        self.scene_pipeline(d, None, wgpu::PrimitiveTopology::TriangleList, self.target.samples > 1)
    }

    /// [`Self::pipeline`] with a group 2, for what changes between draws.
    pub fn pipeline_with(&self, d: &Pipe, extra: &wgpu::BindGroupLayout) -> wgpu::RenderPipeline {
        self.scene_pipeline(d, Some(extra), wgpu::PrimitiveTopology::TriangleList, false)
    }

    pub fn pipeline_with_topology(&self, d: &Pipe, topology: wgpu::PrimitiveTopology) -> wgpu::RenderPipeline {
        self.scene_pipeline(d, None, topology, false)
    }

    fn scene_pipeline(&self, d: &Pipe, extra: Option<&wgpu::BindGroupLayout>, topology: wgpu::PrimitiveTopology, soft: bool) -> wgpu::RenderPipeline {
        let groups = [Some(&self.res.frame_layout), Some(d.layout), extra];
        let layout = pipeline_layout(&self.device, d.label, &groups[..if extra.is_some() { 3 } else { 2 }]);
        // The canvas stays opaque.
        let write_mask = if soft { wgpu::ColorWrites::COLOR } else { wgpu::ColorWrites::ALL };
        let targets = [Some(wgpu::ColorTargetState { format: self.target.format, blend: d.blend, write_mask })];
        render_pipeline(&self.device, &wgpu::RenderPipelineDescriptor {
            primitive: wgpu::PrimitiveState { topology, cull_mode: d.cull, ..Default::default() },
            depth_stencil: Some(depth_test(DEPTH, d.depth_write)),
            multisample: wgpu::MultisampleState { count: self.target.samples, alpha_to_coverage_enabled: soft, ..Default::default() },
            ..triangles(d.label, Some(&layout), d.module.module(self.target), [d.vs, d.fs], d.buffers, &targets)
        })
    }

    /// The sun's depth pass: group 0 the frame uniform alone, group 1 `layout`.
    pub fn shadow_pipeline(&self, d: &Pipe) -> wgpu::RenderPipeline {
        let layout = pipeline_layout(&self.device, d.label, &[Some(&self.res.uniform_layout), Some(d.layout)]);
        render_pipeline(&self.device, &wgpu::RenderPipelineDescriptor {
            depth_stencil: Some(shadow_depth()),
            ..triangles(d.label, Some(&layout), d.module.module(self.target), [d.vs, d.fs], d.buffers, &[])
        })
    }

    pub fn uniform<T: bytemuck::Pod>(&self, label: &str, value: &T) -> wgpu::Buffer {
        filled_buffer(&self.device, &self.queue, label, bytemuck::bytes_of(value), wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST)
    }

    pub fn vertices<T: bytemuck::Pod>(&self, label: &str, data: &[T]) -> wgpu::Buffer {
        filled_buffer(&self.device, &self.queue, label, bytemuck::cast_slice(data), wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST)
    }

    pub fn indices<T: bytemuck::Pod>(&self, label: &str, data: &[T]) -> wgpu::Buffer {
        filled_buffer(&self.device, &self.queue, label, bytemuck::cast_slice(data), wgpu::BufferUsages::INDEX | wgpu::BufferUsages::COPY_DST)
    }

    #[track_caller]
    pub fn write<T: bytemuck::Pod>(&self, buffer: &wgpu::Buffer, value: &T) {
        crate::render::gpu::write_buffer(&self.queue, buffer, 0, bytemuck::bytes_of(value));
    }

    /// Repeat in u, clamp or repeat in v, trilinear.
    pub fn sampler(&self, repeat_v: bool) -> wgpu::Sampler {
        let v = if repeat_v { wgpu::AddressMode::Repeat } else { wgpu::AddressMode::ClampToEdge };
        self.device.create_sampler(&wgpu::SamplerDescriptor {
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: v,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            ..linear("env")
        })
    }

    /// A 1×1 placeholder until an image arrives.
    pub fn solid(&self, rgba: [u8; 4]) -> wgpu::TextureView {
        texture::solid(&self.device, &self.queue, rgba, wgpu::TextureFormat::Rgba8UnormSrgb)
    }

    /// Copies a 2D canvas into an sRGB texture with mips (or a single
    /// linear level, e.g. a mask).
    #[cfg(target_arch = "wasm32")]
    pub fn canvas_texture(&self, canvas: &web_sys::HtmlCanvasElement, srgb: bool, mips: bool) -> wgpu::Texture {
        let size = wgpu::Extent3d { width: canvas.width().max(1), height: canvas.height().max(1), depth_or_array_layers: 1 };
        let format = if srgb { wgpu::TextureFormat::Rgba8UnormSrgb } else { wgpu::TextureFormat::Rgba8Unorm };
        let usage = wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST | wgpu::TextureUsages::RENDER_ATTACHMENT;
        let texture = self.device.create_texture(&wgpu::TextureDescriptor {
            mip_level_count: if mips { size.max_mips(wgpu::TextureDimension::D2) } else { 1 },
            ..texture_2d("canvas", [size.width, size.height], format, usage)
        });
        // Refused only on a lost device: the player rebuilds the scene.
        let _ = copy_image(&self.queue, wgpu::ExternalImageSource::HTMLCanvasElement(canvas.clone()), &texture);
        if mips {
            self.mips.generate(&self.device, &self.queue, &texture);
        }
        texture
    }

    /// An R8 texture from CPU bytes (masks), one level.
    pub fn mask_texture(&self, width: u32, height: u32, bytes: &[u8]) -> wgpu::Texture {
        self.field_texture(width, height, wgpu::TextureFormat::R8Unorm, Some(bytes))
    }

    /// With no data, let wgpu zero the field on first use. Allow an
    /// attachment clear so a partial first write costs no full-size upload.
    pub fn field_texture(&self, width: u32, height: u32, format: wgpu::TextureFormat, bytes: Option<&[u8]>) -> wgpu::Texture {
        let mut usage = wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST;
        if bytes.is_none() {
            usage |= wgpu::TextureUsages::RENDER_ATTACHMENT;
        }
        let texture = self.device.create_texture(&texture_2d("mask", [width, height], format, usage));
        if let Some(bytes) = bytes {
            self.write_mask(&texture, bytes);
        }
        texture
    }

    #[track_caller]
    pub fn write_mask(&self, texture: &wgpu::Texture, bytes: &[u8]) {
        self.write_part(texture, 0, bytes);
    }

    /// Part `i` of a texture of equal ones, one below the other.
    #[track_caller]
    pub fn write_part(&self, texture: &wgpu::Texture, i: u32, bytes: &[u8]) {
        let row = texture.width() * texture.format().block_copy_size(None).unwrap();
        let height = bytes.len() as u32 / row;
        let mut to = texture.as_image_copy();
        to.origin.y = i * height;
        crate::render::gpu::write_texture(&self.queue,
            to,
            bytes,
            wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: None },
            wgpu::Extent3d { width: texture.width(), height, depth_or_array_layers: 1 },
        );
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Binding {
    Uniform,
    Texture,
    Sampler,
}

/// What [`Kit::pipeline`] needs beyond the renderer's target.
pub struct Pipe<'a> {
    pub label: &'static str,
    pub module: &'a Shader,
    pub vs: &'static str,
    pub fs: &'static str,
    pub buffers: &'a [Option<wgpu::VertexBufferLayout<'a>>],
    pub layout: &'a wgpu::BindGroupLayout,
    pub blend: Option<wgpu::BlendState>,
    pub cull: Option<wgpu::Face>,
    pub depth_write: bool,
}

/// A per-vertex buffer of `f32` attributes at consecutive locations.
pub fn floats(stride_floats: u64, step: wgpu::VertexStepMode, attributes: &[wgpu::VertexAttribute]) -> wgpu::VertexBufferLayout<'_> {
    wgpu::VertexBufferLayout { array_stride: stride_floats * 4, step_mode: step, attributes }
}

/// A canvas and its 2D context (facade atlases, the interior panorama).
#[cfg(target_arch = "wasm32")]
pub fn canvas(width: u32, height: u32) -> Option<(web_sys::HtmlCanvasElement, web_sys::CanvasRenderingContext2d)> {
    let canvas: web_sys::HtmlCanvasElement = web_sys::window()?.document()?.create_element("canvas").ok()?.dyn_into().ok()?;
    canvas.set_width(width);
    canvas.set_height(height);
    let ctx = canvas.get_context("2d").ok()??.dyn_into().ok()?;
    Some((canvas, ctx))
}

/// `fillRect` with a CSS colour.
#[cfg(target_arch = "wasm32")]
pub fn fill(ctx: &web_sys::CanvasRenderingContext2d, color: &str, x: f64, y: f64, w: f64, h: f64) {
    ctx.set_fill_style_str(color);
    ctx.fill_rect(x, y, w, h);
}
