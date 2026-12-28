//! Bind groups and pipelines.
use crate::{models, texture, trim, Depth};
use wgpu::*;

pub const DEPTH: TextureFormat = TextureFormat::Depth32Float;

pub struct Pipelines {
    pub frame: BindGroupLayout,
    pub shadow: BindGroupLayout,
    pub tile: BindGroupLayout,
    pub designs: BindGroupLayout,
    pub sky: RenderPipeline,
    pub facade: RenderPipeline,
    pub trim: RenderPipeline,
    pub built: RenderPipeline,
    pub ground: RenderPipeline,
    pub solid: RenderPipeline,
    pub holed: RenderPipeline,
    pub tile_shadow: RenderPipeline,
    pub trim_shadow: RenderPipeline,
    pub solid_shadow: RenderPipeline,
    pub holed_shadow: RenderPipeline,
    #[cfg(feature = "inspector")]
    pub debug: RenderPipeline,
    #[cfg(feature = "inspector")]
    pub wire: RenderPipeline,
    #[cfg(feature = "inspector")]
    pub line: RenderPipeline,
}

const TILE: VertexBufferLayout = VertexBufferLayout {
    array_stride: 20, step_mode: VertexStepMode::Vertex, attributes: &vertex_attr_array![0 => Uint32x4, 1 => Uint32],
};
const MODEL: VertexBufferLayout = VertexBufferLayout {
    array_stride: size_of::<models::Vertex>() as u64, step_mode: VertexStepMode::Vertex,
    attributes: &vertex_attr_array![0 => Float32x3, 1 => Snorm16x4, 2 => Snorm8x4, 3 => Unorm8x4, 4 => Uint8x4],
};
const COPY: VertexBufferLayout = VertexBufferLayout {
    array_stride: 20, step_mode: VertexStepMode::Instance, attributes: &vertex_attr_array![5 => Float32x3, 6 => Uint32x2],
};
const CORNER: VertexBufferLayout = VertexBufferLayout {
    array_stride: 8, step_mode: VertexStepMode::Vertex, attributes: &vertex_attr_array![0 => Snorm8x4, 1 => Snorm8x4],
};
const SLAB: VertexBufferLayout = VertexBufferLayout {
    array_stride: size_of::<trim::Slab>() as u64, step_mode: VertexStepMode::Instance, attributes: &vertex_attr_array![2 => Sint16x4, 3 => Uint16x4, 4 => Uint8x4],
};
#[cfg(feature = "inspector")]
const LINE: VertexBufferLayout = VertexBufferLayout {
    array_stride: 32, step_mode: VertexStepMode::Instance, attributes: &vertex_attr_array![0 => Float32x3, 1 => Float32x4, 2 => Unorm8x4],
};

const COMMON: &str = include_str!("shaders/common.wgsl");
const SKY_WGSL: &str = include_str!("shaders/sky.wgsl");
const TILE_WGSL: &str = include_str!("shaders/tile.wgsl");
const FACADE_WGSL: &str = include_str!("shaders/facade.wgsl");
const TRIM_WGSL: &str = include_str!("shaders/trim.wgsl");
const MODEL_WGSL: &str = include_str!("shaders/model.wgsl");
#[cfg(feature = "inspector")]
const INSPECT_WGSL: &str = include_str!("shaders/inspect.wgsl");

/// All of them, for scripts/check-shaders.mjs too. clippy.toml keeps modules
/// from being compiled past this list.
const MODULES: &[(&str, &[&str])] = &[
    ("sky", &[COMMON, SKY_WGSL]),
    ("tile", &[COMMON, TILE_WGSL]),
    ("facade", &[COMMON, TILE_WGSL, FACADE_WGSL]),
    ("trim", &[COMMON, TRIM_WGSL]),
    ("model", &[COMMON, MODEL_WGSL]),
    #[cfg(feature = "inspector")]
    ("inspect", &[COMMON, TILE_WGSL, INSPECT_WGSL]),
];

#[allow(clippy::disallowed_methods)] // the one place
fn compile(device: &Device, name: &str) -> ShaderModule {
    let (label, parts) = MODULES.iter().find(|m| m.0 == name).expect("a module in MODULES");
    device.create_shader_module(ShaderModuleDescriptor { label: Some(label), source: ShaderSource::Wgsl(parts.concat().into()) })
}

/// Chrome compiles them from there.
#[test]
fn hands_its_shaders_to_chrome() {
    let Some(dir) = std::env::var_os("FSDVIZ_SHADERS") else { return };
    for (name, parts) in MODULES { std::fs::write(std::path::Path::new(&dir).join(format!("map {name}.wgsl")), parts.concat()).unwrap(); }
}

fn layout(device: &Device, label: &str, entries: &[(ShaderStages, BindingType)]) -> BindGroupLayout {
    let entries: Vec<_> = entries.iter().enumerate()
        .map(|(i, (visibility, ty))| BindGroupLayoutEntry { binding: i as u32, visibility: *visibility, ty: *ty, count: None }).collect();
    device.create_bind_group_layout(&BindGroupLayoutDescriptor { label: Some(label), entries: &entries })
}

impl Pipelines {
    pub fn new(device: &Device, format: TextureFormat, samples: u32, depth: Depth) -> Self {
        let uniform = |has_dynamic_offset| BindingType::Buffer { ty: BufferBindingType::Uniform, has_dynamic_offset, min_binding_size: None };
        let picture = |sample_type| BindingType::Texture { sample_type, view_dimension: TextureViewDimension::D2, multisampled: false };
        let filtered = picture(TextureSampleType::Float { filterable: true });
        let mut entries = vec![
            (ShaderStages::VERTEX_FRAGMENT, uniform(false)),
            (ShaderStages::FRAGMENT, BindingType::Sampler(SamplerBindingType::Filtering)),
        ];
        entries.extend([(ShaderStages::FRAGMENT, filtered); 1 + texture::PICTURES.len()]);
        entries.extend([
            (ShaderStages::VERTEX_FRAGMENT, BindingType::Sampler(SamplerBindingType::Filtering)),
            (ShaderStages::FRAGMENT, filtered),
            (ShaderStages::VERTEX_FRAGMENT, filtered),
        ]);
        let frame = layout(device, "frame", &entries);
        let shadow = layout(device, "shadow", &[
            (ShaderStages::FRAGMENT, picture(TextureSampleType::Depth)),
            (ShaderStages::FRAGMENT, BindingType::Sampler(SamplerBindingType::Comparison)),
            (ShaderStages::FRAGMENT, picture(TextureSampleType::Depth)),
            (ShaderStages::FRAGMENT, picture(TextureSampleType::Depth)),
        ]);
        let designs = layout(device, "designs", &[(ShaderStages::VERTEX, picture(TextureSampleType::Float { filterable: false }))]);
        let tile = layout(device, "tile", &[(ShaderStages::VERTEX_FRAGMENT, uniform(true))]);
        let module = |name| compile(device, name);
        let sky_module = module("sky");
        let tile_module = module("tile");
        let facade_module = module("facade");
        let trim_module = module("trim");
        let model_module = module("model");
        let groups = |label: &str, groups: &[Option<&BindGroupLayout>]| device.create_pipeline_layout(&PipelineLayoutDescriptor {
            label: Some(label), bind_group_layouts: groups, immediate_size: 0,
        });
        let model_layout = groups("model", &[Some(&frame), Some(&shadow)]);
        let tile_layout = groups("tile", &[Some(&frame), Some(&shadow), Some(&tile)]);
        let facade_layout = groups("facade", &[Some(&frame), Some(&shadow), Some(&tile), Some(&designs)]);
        let model_shadow = groups("model shadow", &[Some(&frame)]);
        let tile_shadow = groups("tile shadow", &[Some(&frame), None, Some(&tile)]);

        struct Look<'a> {
            label: &'a str,
            layout: &'a PipelineLayout,
            module: &'a ShaderModule,
            entries: [&'a str; 2],
            buffers: &'a [Option<VertexBufferLayout<'a>>],
            cover: bool,
        }
        let surface = |l: Look, topology, write, blend| {
            // Alpha is only coverage. In the picture it would let the page behind
            // shine through leaves and glass.
            let write_mask = if l.cover { ColorWrites::COLOR } else { ColorWrites::ALL };
            device.create_render_pipeline(&RenderPipelineDescriptor {
                label: Some(l.label),
                layout: Some(l.layout),
                vertex: VertexState { module: l.module, entry_point: Some(l.entries[0]), compilation_options: Default::default(), buffers: l.buffers },
                fragment: Some(FragmentState { module: l.module, entry_point: Some(l.entries[1]), compilation_options: Default::default(), targets: &[Some(ColorTargetState { format, blend, write_mask })] }),
                primitive: PrimitiveState { topology, ..Default::default() },
                depth_stencil: Some(DepthStencilState {
                    format: DEPTH, depth_write_enabled: Some(write), depth_compare: Some(depth.nearer()),
                    stencil: Default::default(), bias: Default::default(),
                }),
                multisample: MultisampleState { count: samples, mask: !0, alpha_to_coverage_enabled: l.cover },
                multiview_mask: None,
                cache: None,
            })
        };
        let make = |l: Look| surface(l, PrimitiveTopology::TriangleList, true, None);
        #[cfg(feature = "inspector")]
        let over = |l: Look, topology| surface(l, topology, false, Some(BlendState::ALPHA_BLENDING));

        let (tiles, copies, slabs) = ([Some(TILE)], [Some(MODEL), Some(COPY)], [Some(CORNER), Some(SLAB)]);
        // Only depth. A lone vertex stage where nothing has holes.
        let cast = |label: &str, layout: &PipelineLayout, module: &ShaderModule, vertex: &str, fragment: Option<&str>, buffers: &[Option<VertexBufferLayout>]| {
            device.create_render_pipeline(&RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(layout),
                vertex: VertexState { module, entry_point: Some(vertex), compilation_options: Default::default(), buffers },
                fragment: fragment.map(|f| FragmentState { module, entry_point: Some(f), compilation_options: Default::default(), targets: &[] }),
                primitive: Default::default(),
                depth_stencil: Some(DepthStencilState {
                    format: DEPTH, depth_write_enabled: Some(true), depth_compare: Some(CompareFunction::LessEqual),
                    stencil: Default::default(), bias: DepthBiasState { constant: 2, slope_scale: 1.6, clamp: 0. },
                }),
                multisample: Default::default(),
                multiview_mask: None,
                cache: None,
            })
        };
        #[cfg(feature = "inspector")]
        let inspect = module("inspect");
        Self {
            // Writing the far depth changes nothing.
            sky: make(Look { label: "sky", layout: &model_layout, module: &sky_module, entries: ["vs_sky", "fs_sky"], buffers: &[], cover: false }),
            facade: make(Look { label: "facade", layout: &facade_layout, module: &facade_module, entries: ["vs_facade", "fs_facade"], buffers: &tiles, cover: false }),
            trim: make(Look { label: "trim", layout: &tile_layout, module: &trim_module, entries: ["vs_trim", "fs_trim"], buffers: &slabs, cover: false }),
            built: make(Look { label: "built", layout: &tile_layout, module: &tile_module, entries: ["vs_tile", "fs_built"], buffers: &tiles, cover: false }),
            ground: make(Look { label: "ground", layout: &tile_layout, module: &tile_module, entries: ["vs_tile", "fs_ground"], buffers: &tiles, cover: false }),
            solid: make(Look { label: "solid", layout: &model_layout, module: &model_module, entries: ["vs_model", "fs_model"], buffers: &copies, cover: false }),
            holed: make(Look {
                label: "holed", layout: &model_layout, module: &model_module,
                entries: ["vs_model", if samples > 1 { "fs_cover" } else { "fs_cut" }], buffers: &copies, cover: samples > 1,
            }),
            tile_shadow: cast("tile shadow", &tile_shadow, &tile_module, "vs_tile_shadow", None, &tiles),
            trim_shadow: cast("trim shadow", &tile_shadow, &trim_module, "vs_trim", None, &slabs),
            solid_shadow: cast("solid shadow", &model_shadow, &model_module, "vs_model", None, &copies),
            holed_shadow: cast("holed shadow", &model_shadow, &model_module, "vs_model", Some("fs_model_shadow"), &copies),
            #[cfg(feature = "inspector")]
            debug: make(Look { label: "debug", layout: &tile_layout, module: &inspect, entries: ["vs_tile", "fs_debug"], buffers: &tiles, cover: false }),
            #[cfg(feature = "inspector")]
            wire: over(Look { label: "wire", layout: &tile_layout, module: &inspect, entries: ["vs_wire", "fs_wire"], buffers: &tiles, cover: false }, PrimitiveTopology::LineList),
            #[cfg(feature = "inspector")]
            line: over(Look { label: "line", layout: &model_layout, module: &inspect, entries: ["vs_line", "fs_line"], buffers: &[Some(LINE)], cover: false }, PrimitiveTopology::TriangleStrip),
            frame,
            shadow,
            tile,
            designs,
        }
    }
}
