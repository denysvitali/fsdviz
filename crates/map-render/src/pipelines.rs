//! Bind groups and pipelines.
use crate::{models, trim, Depth};
use wgpu::*;

pub const DEPTH: TextureFormat = TextureFormat::Depth32Float;
pub const REFLECTION: TextureFormat = TextureFormat::Rgba8UnormSrgb;

pub struct Pipelines {
    pub frame: BindGroupLayout,
    pub shadow: BindGroupLayout,
    pub sun: BindGroupLayout,
    pub sources: BindGroupLayout,
    pub contact: RenderPipeline,
    pub bounce: RenderPipeline,
    pub tile: BindGroupLayout,
    pub designs: BindGroupLayout,
    pub sky: RenderPipeline,
    pub glow: RenderPipeline,
    pub reflected_lens: RenderPipeline,
    pub facade: RenderPipeline,
    pub trim: RenderPipeline,
    pub built: RenderPipeline,
    pub ground: RenderPipeline,
    pub lawn: RenderPipeline,
    pub translucent: RenderPipeline,
    pub solid: RenderPipeline,
    pub holed: RenderPipeline,
    pub tile_depth: RenderPipeline,
    pub trim_depth: RenderPipeline,
    pub tile_shadow: RenderPipeline,
    pub trim_shadow: RenderPipeline,
    pub solid_shadow: RenderPipeline,
    pub holed_shadow: RenderPipeline,
    pub reflected_tile: RenderPipeline,
    pub reflected_facade: RenderPipeline,
    pub reflected_model: RenderPipeline,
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
const POINT: VertexBufferLayout = VertexBufferLayout {
    array_stride: 16, step_mode: VertexStepMode::Instance, attributes: &vertex_attr_array![0 => Float32x4],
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
    ("post", &[include_str!("shaders/post.wgsl")]),
    ("filter", &[COMMON, include_str!("shaders/filter.wgsl")]),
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

struct Look<'a> {
    label: &'a str,
    layout: &'a PipelineLayout,
    module: &'a ShaderModule,
    entries: [&'a str; 2],
    buffers: &'a [Option<VertexBufferLayout<'a>>],
    cover: bool,
}
fn surface(device: &Device, l: Look, topology: PrimitiveTopology, write: bool, blend: Option<BlendState>,
    (format, samples, depth): (TextureFormat, u32, Option<Depth>)) -> RenderPipeline {
    // Alpha is only coverage. In the picture it would let the page behind
    // shine through leaves and glass.
    let write_mask = if l.cover { ColorWrites::COLOR } else { ColorWrites::ALL };
    device.create_render_pipeline(&RenderPipelineDescriptor {
        label: Some(l.label),
        layout: Some(l.layout),
        vertex: VertexState { module: l.module, entry_point: Some(l.entries[0]), compilation_options: Default::default(), buffers: l.buffers },
        fragment: Some(FragmentState { module: l.module, entry_point: Some(l.entries[1]), compilation_options: Default::default(), targets: &[Some(ColorTargetState { format, blend, write_mask })] }),
        primitive: PrimitiveState { topology, ..Default::default() },
        depth_stencil: depth.map(|depth| DepthStencilState {
            format: DEPTH, depth_write_enabled: Some(write), depth_compare: Some(depth.nearer()),
            stencil: Default::default(), bias: Default::default(),
        }),
        multisample: MultisampleState { count: samples, mask: !0, alpha_to_coverage_enabled: l.cover },
        multiview_mask: None,
        cache: None,
    })
}

pub(super) fn post(device: &Device, format: TextureFormat, bloom: TextureFormat) -> ([BindGroupLayout; 2], [RenderPipeline; 4]) {
    let module = compile(device, "post");
    let texture = BindingType::Texture {
        sample_type: TextureSampleType::Float { filterable: true }, view_dimension: TextureViewDimension::D2, multisampled: false,
    };
    let entries = [
        BindingType::Buffer { ty: BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
        texture, BindingType::Sampler(SamplerBindingType::Filtering), texture,
    ].map(|ty| (ShaderStages::FRAGMENT, ty));
    // The blur passes only bind one image. The final pass reads both.
    let groups = [3, 4].map(|count| layout(device, "post", &entries[..count]));
    let pass = |entry, format, blend| {
        let layout = device.create_pipeline_layout(&PipelineLayoutDescriptor {
            label: Some(entry), bind_group_layouts: &[Some(&groups[usize::from(entry == "fs_finish")])], immediate_size: 0,
        });
        surface(device, Look { label: entry, layout: &layout, module: &module, entries: ["vs_post", entry], buffers: &[], cover: false },
            PrimitiveTopology::TriangleList, false, blend, (format, 1, None))
    };
    // Average instead of adding, so a strong light cannot clip the halo.
    let average = BlendComponent { src_factor: BlendFactor::Constant, dst_factor: BlendFactor::OneMinusConstant, operation: BlendOperation::Add };
    let passes = [
        pass("fs_bright", bloom, None), pass("fs_down", bloom, None),
        pass("fs_up", bloom, Some(BlendState { color: average, alpha: average })), pass("fs_finish", format, None),
    ];
    (groups, passes)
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
        entries.push((ShaderStages::FRAGMENT, BindingType::Texture {
            sample_type: TextureSampleType::Float { filterable: true }, view_dimension: TextureViewDimension::D2Array, multisampled: false,
        }));
        entries.extend([(ShaderStages::FRAGMENT, filtered); 5]);
        entries.extend([
            (ShaderStages::VERTEX_FRAGMENT, BindingType::Sampler(SamplerBindingType::Filtering)),
            (ShaderStages::FRAGMENT, filtered),
            (ShaderStages::VERTEX_FRAGMENT, filtered),
            (ShaderStages::FRAGMENT, filtered),
        ]);
        let frame = layout(device, "frame", &entries);
        let light = [
            (ShaderStages::FRAGMENT, picture(TextureSampleType::Depth)),
            (ShaderStages::FRAGMENT, BindingType::Sampler(SamplerBindingType::Comparison)),
            (ShaderStages::FRAGMENT, picture(TextureSampleType::Depth)),
            (ShaderStages::FRAGMENT, picture(TextureSampleType::Depth)),
            (ShaderStages::FRAGMENT, filtered),
            (ShaderStages::FRAGMENT, filtered),
            (ShaderStages::FRAGMENT, filtered),
        ];
        // The contact pass reads Depth32Float as ordinary texels. On GLES
        // a depth sampler only supports comparing, not texelFetch.
        let raw = picture(TextureSampleType::Float { filterable: false });
        let sources = layout(device, "filter inputs", &[(ShaderStages::FRAGMENT, raw), (ShaderStages::FRAGMENT, filtered)]);
        let shadow = layout(device, "shadow", &light);
        // The views drawn for indirect light read just the sun's shadows.
        let sun = layout(device, "sun", &light[..2]);
        let faces = [(ShaderStages::VERTEX, raw)];
        // wgpu's WebGL backend assigns each texture a unit, even in the
        // vertex stage. Check the largest layout also on desktop and in CI.
        debug_assert!(entries.iter().chain(&light).chain(&faces).filter(|e| matches!(e.1, BindingType::Texture { .. })).count() <= 16);
        let designs = layout(device, "designs", &faces);
        let tile = layout(device, "tile", &[(ShaderStages::VERTEX_FRAGMENT, uniform(true))]);
        let module = |name| compile(device, name);
        let filter = module("filter");
        let sky_module = module("sky");
        let tile_module = module("tile");
        let facade_module = module("facade");
        let trim_module = module("trim");
        let model_module = module("model");
        let groups = |label: &str, groups: &[Option<&BindGroupLayout>]| device.create_pipeline_layout(&PipelineLayoutDescriptor {
            label: Some(label), bind_group_layouts: groups, immediate_size: 0,
        });
        let filter_layout = groups("filter", &[Some(&frame), None, Some(&sources)]);
        let model_layout = groups("model", &[Some(&frame), Some(&shadow)]);
        let tile_layout = groups("tile", &[Some(&frame), Some(&shadow), Some(&tile)]);
        let facade_layout = groups("facade", &[Some(&frame), Some(&shadow), Some(&tile), Some(&designs)]);
        let model_shadow = groups("model shadow", &[Some(&frame)]);
        let tile_shadow = groups("tile shadow", &[Some(&frame), None, Some(&tile)]);
        let reflected_model = groups("reflected model", &[Some(&frame), Some(&sun)]);
        let reflected_tile = groups("reflected tile", &[Some(&frame), Some(&sun), Some(&tile)]);
        let reflected_facade = groups("reflected facade", &[Some(&frame), Some(&sun), Some(&tile), Some(&designs)]);

        let target = (format, samples, Some(depth));
        let screen = BlendState {
            color: BlendComponent { src_factor: BlendFactor::One, dst_factor: BlendFactor::OneMinusSrc, operation: BlendOperation::Add },
            alpha: BlendComponent { src_factor: BlendFactor::Zero, dst_factor: BlendFactor::One, operation: BlendOperation::Add },
        };
        let filter = |fragment: &'static str, format| surface(device, Look {
            label: fragment, layout: &filter_layout, module: &filter, entries: ["vs_filter", fragment], buffers: &[], cover: false,
        }, PrimitiveTopology::TriangleList, false, None, (format, 1, None));
        let make = |l: Look| surface(device, l, PrimitiveTopology::TriangleList, true, None, target);
        let reflection = |l: Look| surface(device, l, PrimitiveTopology::TriangleList, true, None, (REFLECTION, 1, Some(Depth::Usual)));
        #[cfg(feature = "inspector")]
        let over = |l: Look, topology| surface(device, l, topology, false, Some(BlendState::ALPHA_BLENDING), target);

        let (tiles, copies, slabs) = ([Some(TILE)], [Some(MODEL), Some(COPY)], [Some(CORNER), Some(SLAB)]);
        // The sun sees an offset to avoid self-shadowing. Occlusion
        // reconstructs positions from the true camera depth.
        let sun_bias = DepthBiasState { constant: 2, slope_scale: 1.6, clamp: 0. };
        let camera = DepthBiasState::default();
        // Only depth. A lone vertex stage where nothing has holes.
        let cast = |label: &str, bias, layout: &PipelineLayout, module: &ShaderModule, vertex: &str, fragment: Option<&str>, buffers: &[Option<VertexBufferLayout>]| {
            device.create_render_pipeline(&RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(layout),
                vertex: VertexState { module, entry_point: Some(vertex), compilation_options: Default::default(), buffers },
                fragment: fragment.map(|f| FragmentState { module, entry_point: Some(f), compilation_options: Default::default(), targets: &[] }),
                primitive: Default::default(),
                depth_stencil: Some(DepthStencilState {
                    format: DEPTH, depth_write_enabled: Some(true), depth_compare: Some(CompareFunction::LessEqual),
                    stencil: Default::default(), bias,
                }),
                multisample: Default::default(),
                multiview_mask: None,
                cache: None,
            })
        };
        #[cfg(feature = "inspector")]
        let inspect = module("inspect");
        Self {
            reflected_lens: surface(device, Look {
                label: "reflected lamp", layout: &reflected_model, module: &sky_module, entries: ["vs_lens", "fs_lens"], buffers: &[Some(POINT)], cover: false,
            }, PrimitiveTopology::TriangleList, false, Some(screen), (REFLECTION, 1, Some(Depth::Usual))),
            glow: surface(device, Look {
                label: "lamp glare", layout: &model_layout, module: &sky_module, entries: ["vs_glow", "fs_glow"], buffers: &[Some(POINT)], cover: false,
            }, PrimitiveTopology::TriangleList, false, Some(screen), target),
            translucent: surface(device, Look {
                label: "translucent", layout: &tile_layout, module: &tile_module, entries: ["vs_tile", "fs_translucent"], buffers: &tiles, cover: false,
            }, PrimitiveTopology::TriangleList, false, Some(BlendState::ALPHA_BLENDING), target),
            // Writing the far depth changes nothing.
            sky: make(Look { label: "sky", layout: &model_layout, module: &sky_module, entries: ["vs_sky", "fs_sky"], buffers: &[], cover: false }),
            facade: make(Look { label: "facade", layout: &facade_layout, module: &facade_module, entries: ["vs_facade", "fs_facade"], buffers: &tiles, cover: false }),
            trim: make(Look { label: "trim", layout: &tile_layout, module: &trim_module, entries: ["vs_trim", "fs_trim"], buffers: &slabs, cover: false }),
            built: make(Look { label: "built", layout: &tile_layout, module: &tile_module, entries: ["vs_tile", "fs_built"], buffers: &tiles, cover: false }),
            ground: make(Look { label: "ground", layout: &tile_layout, module: &tile_module, entries: ["vs_tile", "fs_ground"], buffers: &tiles, cover: false }),
            lawn: make(Look { label: "blades", layout: &model_layout, module: &tile_module, entries: ["vs_lawn", "fs_lawn"], buffers: &[Some(POINT)], cover: false }),
            solid: make(Look { label: "solid", layout: &model_layout, module: &model_module, entries: ["vs_model", "fs_model"], buffers: &copies, cover: false }),
            holed: make(Look {
                label: "holed", layout: &model_layout, module: &model_module,
                entries: ["vs_model", if samples > 1 { "fs_cover" } else { "fs_cut" }], buffers: &copies, cover: samples > 1,
            }),
            tile_depth: cast("tile depth", camera, &tile_shadow, &tile_module, "vs_tile_shadow", None, &tiles),
            trim_depth: cast("trim depth", camera, &tile_shadow, &trim_module, "vs_trim", None, &slabs),
            tile_shadow: cast("tile shadow", sun_bias, &tile_shadow, &tile_module, "vs_tile_shadow", None, &tiles),
            trim_shadow: cast("trim shadow", sun_bias, &tile_shadow, &trim_module, "vs_trim", None, &slabs),
            solid_shadow: cast("solid shadow", sun_bias, &model_shadow, &model_module, "vs_model", None, &copies),
            holed_shadow: cast("holed shadow", sun_bias, &model_shadow, &model_module, "vs_model", Some("fs_model_shadow"), &copies),
            reflected_tile: reflection(Look { label: "reflected tile", layout: &reflected_tile, module: &tile_module, entries: ["vs_tile", "fs_reflected_tile"], buffers: &tiles, cover: false }),
            reflected_facade: reflection(Look { label: "reflected facade", layout: &reflected_facade, module: &facade_module, entries: ["vs_facade", "fs_reflected_facade"], buffers: &tiles, cover: false }),
            reflected_model: reflection(Look { label: "reflected model", layout: &reflected_model, module: &model_module, entries: ["vs_model", "fs_reflected_model"], buffers: &copies, cover: false }),
            #[cfg(feature = "inspector")]
            debug: make(Look { label: "debug", layout: &tile_layout, module: &inspect, entries: ["vs_tile", "fs_debug"], buffers: &tiles, cover: false }),
            #[cfg(feature = "inspector")]
            wire: over(Look { label: "wire", layout: &tile_layout, module: &inspect, entries: ["vs_wire", "fs_wire"], buffers: &tiles, cover: false }, PrimitiveTopology::LineList),
            #[cfg(feature = "inspector")]
            line: over(Look { label: "line", layout: &model_layout, module: &inspect, entries: ["vs_line", "fs_line"], buffers: &[Some(LINE)], cover: false }, PrimitiveTopology::TriangleStrip),
            bounce: filter("fs_bounce", REFLECTION),
            contact: filter("fs_contact", TextureFormat::Rgba8Unorm),
            sources,
            frame,
            shadow,
            sun,
            tile,
            designs,
        }
    }
}
