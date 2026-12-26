//! GPU plumbing shared by the environment layers: shader assembly (each
//! layer's WGSL is appended to scene.wgsl and shaders/env_common.wgsl, so
//! it reads the same frame uniform, shadow map and finishing as the
//! models), pipelines against the renderer's target, buffers, canvas
//! textures and the anchor that places world-fixed content in the scene.
#[cfg(target_arch = "wasm32")]
use crate::render::gpu::copy_image;
use crate::render::gpu::{filled_buffer, DEPTH};
use crate::render::model::Resources;
use crate::render::renderer::{Renderer, Target, SHADOW_FORMAT};
use crate::render::texture::{self, MipGen};
use std::rc::Rc;
#[cfg(target_arch = "wasm32")]
use wasm_bindgen::JsCast;

/// The native AP pane never shows recorded light: its shaders drop those
/// branches at compile time.
const SCENE: &str = if crate::render::quality::BROWSER_DETAIL {
    concat!("const REPLAY: bool = true;\n", include_str!("../shaders/scene.wgsl"))
} else {
    concat!("const REPLAY: bool = false;\n", include_str!("../shaders/scene.wgsl"))
};
const COMMON: &str = include_str!("../shaders/env_common.wgsl");

// WebGL parses and validates every function in a module, even the ones
// unused by its entry points. Only the model pipelines need model.wgsl.
pub fn model_shader() -> String {
    format!("const RECORDED: i32 = -1;\n{SCENE}\n{}", include_str!("../shaders/model.wgsl"))
}

fn layer_shader(src: &str, recorded: bool) -> String {
    format!("const RECORDED: i32 = {};\n{SCENE}\n{COMMON}\n{src}", i32::from(recorded))
}

/// A layer's shader. Each look is a module of its own, made when a pipeline
/// first needs it: a page rarely switches.
#[derive(Clone)]
pub struct Shader(Rc<Looks>);

struct Looks {
    device: wgpu::Device,
    label: String,
    src: String,
    modules: [std::cell::OnceCell<wgpu::ShaderModule>; 2],
}

impl Shader {
    pub fn module(&self, target: Target) -> &wgpu::ShaderModule {
        let Looks { device, label, src, modules } = &*self.0;
        modules[usize::from(target.recorded)].get_or_init(|| device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some(label),
            source: wgpu::ShaderSource::Wgsl(layer_shader(src, target.recorded).into()),
        }))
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

    /// scene.wgsl + env_common.wgsl + `src`. Layer bindings use group 1
    /// from binding 8 up (model.wgsl declares the material's 0–3).
    pub fn module(&self, label: &str, src: &str) -> Shader {
        Shader(Rc::new(Looks { device: self.device.clone(), label: label.into(), src: src.into(), modules: Default::default() }))
    }

    /// Four painters use different entry points in this same module.
    pub fn paint_module(&self) -> Shader {
        self.res.paint.get_or_init(|| self.module("paint", include_str!("../shaders/paint.wgsl"))).clone()
    }

    /// A group-1 layout from (binding, kind) entries visible to both stages.
    pub fn layout(&self, label: &str, entries: &[(u32, Binding)]) -> wgpu::BindGroupLayout {
        let entries: Vec<_> = entries
            .iter()
            .map(|&(binding, kind)| wgpu::BindGroupLayoutEntry {
                binding,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: match kind {
                    Binding::Uniform => wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    Binding::Texture => wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    Binding::Sampler => wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                },
                count: None,
            })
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
        self.scene_pipeline(d, None, wgpu::PrimitiveTopology::TriangleList)
    }

    /// [`Self::pipeline`] with a group 2, for what changes between draws.
    pub fn pipeline_with(&self, d: &Pipe, extra: &wgpu::BindGroupLayout) -> wgpu::RenderPipeline {
        self.scene_pipeline(d, Some(extra), wgpu::PrimitiveTopology::TriangleList)
    }

    pub fn pipeline_with_topology(&self, d: &Pipe, topology: wgpu::PrimitiveTopology) -> wgpu::RenderPipeline {
        self.scene_pipeline(d, None, topology)
    }

    fn scene_pipeline(&self, d: &Pipe, extra: Option<&wgpu::BindGroupLayout>, topology: wgpu::PrimitiveTopology) -> wgpu::RenderPipeline {
        let groups = [Some(&self.res.frame_layout), Some(d.layout), extra];
        let layout = self.device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some(d.label),
            bind_group_layouts: &groups[..if extra.is_some() { 3 } else { 2 }],
            immediate_size: 0,
        });
        crate::render::gpu::render_pipeline(&self.device, &wgpu::RenderPipelineDescriptor {
            label: Some(d.label),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: d.module.module(self.target),
                entry_point: Some(d.vs),
                compilation_options: Default::default(),
                buffers: d.buffers,
            },
            fragment: Some(wgpu::FragmentState {
                module: d.module.module(self.target),
                entry_point: Some(d.fs),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: self.target.format,
                    blend: d.blend,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: wgpu::PrimitiveState { topology, cull_mode: d.cull, ..Default::default() },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH,
                depth_write_enabled: Some(d.depth_write),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState { count: self.target.samples, ..Default::default() },
            multiview_mask: None,
            cache: None,
        })
    }

    /// The sun's depth pass: group 0 the frame uniform alone, group 1 `layout`.
    pub fn shadow_pipeline(&self, d: &Pipe) -> wgpu::RenderPipeline {
        let layout = self.device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some(d.label),
            bind_group_layouts: &[Some(&self.res.uniform_layout), Some(d.layout)],
            immediate_size: 0,
        });
        crate::render::gpu::render_pipeline(&self.device, &wgpu::RenderPipelineDescriptor {
            label: Some(d.label),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: d.module.module(self.target),
                entry_point: Some(d.vs),
                compilation_options: Default::default(),
                buffers: d.buffers,
            },
            fragment: Some(wgpu::FragmentState {
                module: d.module.module(self.target),
                entry_point: Some(d.fs),
                compilation_options: Default::default(),
                targets: &[],
            }),
            primitive: Default::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: SHADOW_FORMAT,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: Default::default(),
                bias: wgpu::DepthBiasState { constant: 2, slope_scale: 2.0, clamp: 0.0 },
            }),
            multisample: Default::default(),
            multiview_mask: None,
            cache: None,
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

    pub fn write<T: bytemuck::Pod>(&self, buffer: &wgpu::Buffer, value: &T) {
        self.queue.write_buffer(buffer, 0, bytemuck::bytes_of(value));
    }

    /// Repeat in u, clamp or repeat in v, trilinear.
    pub fn sampler(&self, repeat_v: bool) -> wgpu::Sampler {
        let v = if repeat_v { wgpu::AddressMode::Repeat } else { wgpu::AddressMode::ClampToEdge };
        self.device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("env"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: v,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            anisotropy_clamp: 1,
            ..Default::default()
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
        let texture = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("canvas"),
            size,
            mip_level_count: if mips { size.max_mips(wgpu::TextureDimension::D2) } else { 1 },
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: if srgb { wgpu::TextureFormat::Rgba8UnormSrgb } else { wgpu::TextureFormat::Rgba8Unorm },
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST | wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
            texture_binding_view_dimension: None,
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
        let size = wgpu::Extent3d { width, height, depth_or_array_layers: 1 };
        let mut usage = wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST;
        if bytes.is_none() {
            usage |= wgpu::TextureUsages::RENDER_ATTACHMENT;
        }
        let texture = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("mask"),
            size,
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format,
            usage,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        if let Some(bytes) = bytes {
            self.write_mask(&texture, bytes);
        }
        texture
    }

    pub fn write_mask(&self, texture: &wgpu::Texture, bytes: &[u8]) {
        self.write_part(texture, 0, bytes);
    }

    /// Part `i` of a texture of equal ones, one below the other.
    pub fn write_part(&self, texture: &wgpu::Texture, i: u32, bytes: &[u8]) {
        let row = texture.width() * texture.format().block_copy_size(None).unwrap();
        let height = bytes.len() as u32 / row;
        let mut to = texture.as_image_copy();
        to.origin.y = i * height;
        self.queue.write_texture(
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

/// The browser only reports a broken shader as a panic at startup.
#[cfg(all(test, feature = "native"))]
mod tests {
    use super::{layer_shader, model_shader};
    use wgpu::naga::{front::wgsl, valid, ShaderStage};

    macro_rules! shaders {
        ($($label:literal: $($file:literal)+;)+) => { [$(($label, concat!($(include_str!(concat!("../shaders/", $file, ".wgsl")), "\n"),+))),+] };
    }

    /// Lines that mix `||` with `&&` outside parentheses. Naga and WebGL take
    /// them. Chrome's WebGPU rejects the whole shader.
    fn mixed(src: &str) -> impl Iterator<Item = &str> {
        let mut seen = vec![[false; 2]];
        src.lines().filter(move |line| {
            let code = line.split("//").next().unwrap_or("").as_bytes();
            let mut bad = false;
            for (i, c) in code.iter().enumerate() {
                match c {
                    b'(' | b'[' => seen.push([false; 2]),
                    b')' | b']' if seen.len() > 1 => { seen.pop(); }
                    b',' | b';' | b'{' | b'}' => *seen.last_mut().unwrap() = [false; 2],
                    b'|' | b'&' if code.get(i + 1) == Some(c) => {
                        let ops = seen.last_mut().unwrap();
                        ops[usize::from(*c == b'&')] = true;
                        bad |= *ops == [true; 2];
                    }
                    _ => {}
                }
            }
            bad
        })
    }

    #[test]
    fn mixed_logic_needs_parentheses() {
        assert_eq!(mixed("if (a || b && c) {").count(), 1);
        assert_eq!(mixed("let x = a &&\n    b || c;").count(), 1);
        assert_eq!(mixed("if (a || (b && c)) {\nlet x = f(a || b, c && d); // a || b && c\nlet y = e && g;").count(), 0);
    }

    #[test]
    fn every_layer_shader_validates() {
        let shaders = shaders! {
            "aerial": "aerial" "ground"; "bridges": "ortho_sample" "bridges"; "buildings": "ortho_sample" "buildings" "buildings_map";
            "canopy": "canopy"; "env sky": "env_sky"; "glow": "glow"; "heavens": "heavens"; "hedges": "hedges"; "horizon": "horizon";
            "lamps": "lamps"; "meadow": "meadow"; "paint": "paint"; "park": "park"; "road": "road"; "street paint": "street_paint";
            "town": "town"; "valley": "env_sky" "valley";
        };
        let mut broken = Vec::new();
        let layers = shaders.into_iter().flat_map(|(label, src)| [false, true].map(|recorded| (label, layer_shader(src, recorded))));
        for (label, src) in std::iter::once(("model", model_shader())).chain(layers) {
            let src = src.replace("REPLAY: bool = false", "REPLAY: bool = true");
            let checked = wgsl::parse_str(&src).map_err(|e| e.emit_to_string(&src)).and_then(|m| {
                // The pipeline descriptors refer to these by name, so a
                // missing shared entry still leaves a valid WGSL module.
                for (name, stage) in [("vs_sky", ShaderStage::Vertex), ("fs_shadow", ShaderStage::Fragment)] {
                    if !m.entry_points.iter().any(|p| p.name == name && p.stage == stage) {
                        return Err(format!("missing shared entry point {name}"));
                    }
                }
                let mut validator = valid::Validator::new(valid::ValidationFlags::all(), valid::Capabilities::empty());
                validator.validate(&m).map_err(|e| e.emit_to_string(&src))
            });
            if let Err(e) = checked {
                broken.push(format!("{label}: {e}"));
            }
            broken.extend(mixed(&src).map(|line| format!("{label}: WebGPU wants parentheses: {line}")));
        }
        assert!(broken.is_empty(), "{}", broken.join("\n"));
    }
}
