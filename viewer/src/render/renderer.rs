//! The frame: sun shadow pass (Full), opaque models, sky, then blended
//! materials back to front, into a multisampled (Full) or direct (Fast)
//! sRGB target. Draws only when something changed (`request_redraw`).
use glam::Vec3;
use crate::render::camera::{CameraRig, Frustum, Lens, Orbit, View};
use crate::render::gpu::{Gpu, OnDemand, DEPTH};
use crate::render::light::Lighting;
use crate::render::material::{Alpha, Lamp, Role};
use crate::render::model::{vertex_layouts, Bound, GpuModel, Resources, Uploader};
use crate::render::quality::{Budget, FrameBudget, LiveDetail, LiveLighting, Quality, SceneryDetail, BROWSER_DETAIL};
use crate::render::touch::Settle;
use crate::render::trace;
use crate::render::turn::Turn;
use crate::render::daylight::Daylight;
use crate::render::layers::glow::Emitter;
use crate::render::layers::buildings_fit::Driven;
use crate::render::layers::hillside::Hillside;
use crate::render::layers::laid::course::{Course, Seen};
use crate::render::lift::Lift;
use crate::render::noise::Noise;
use crate::render::street_light::StreetLight;
use crate::render::uniforms::{FrameUniform, Headlamps};
use crate::ui::layers::DisplayMode;
use std::cell::RefCell;
use std::rc::Rc;
#[cfg(target_arch = "wasm32")]
use wasm_bindgen::prelude::*;
#[cfg(target_arch = "wasm32")]
use wasm_bindgen::JsCast;
#[cfg(target_arch = "wasm32")]
use web_sys::HtmlCanvasElement as Canvas;
#[cfg(feature = "native")]
use super::x11::Window as Canvas;

mod body;
#[cfg(target_arch = "wasm32")]
mod post;
mod studio;

/// Index of a model in the renderer (stable until replaced).
pub type ModelId = usize;

pub const SHADOW_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth16Unorm;

/// Custom drawing with its own pipelines, for scene layers that are more
/// than instanced models (render/layers/env*: sky, terrain, buildings).
/// The renderer calls it inside its passes with group 0 bound: the frame uniform,
/// shadow map and sampler (`Resources::frame_layout`), or in the shadow
/// pass the uniform alone (`Resources::uniform_layout`). Layers set their
/// pipeline and group 1 and up themselves. They must leave group 0 alone:
/// nothing restores it, as binding it again costs 16 WebGL calls.
pub trait Painter {
    /// Select geometry against the final camera and sun for this frame.
    fn cull(&mut self, _frame: &FrameUniform) {}
    /// Exercise pipelines that need an observation before they draw.
    /// Called only inside the discarded native material pass.
    #[cfg(feature = "native")]
    fn warm(&mut self, _pass: &mut wgpu::RenderPass<'_>) {}
    /// The same for the pipelines of `shadow`, in a sun pass.
    #[cfg(feature = "native")]
    fn warm_shadow(&mut self, _pass: &mut wgpu::RenderPass<'_>) {}
    /// Geometry outside the model list needs its own shadow draw.
    fn casts_shadow(&self) -> bool { false }
    /// Depth from the sun (Full only).
    fn shadow(&self, _pass: &mut wgpu::RenderPass<'_>) {}
    /// Opaque geometry, after the models'.
    fn opaque(&self, _pass: &mut wgpu::RenderPass<'_>) {}
    /// The background at the far plane, after opaque geometry; true
    /// replaces the built-in gradient sky.
    fn sky(&self, _pass: &mut wgpu::RenderPass<'_>) -> bool {
        false
    }
    /// Ground decals without depth (aerial imagery), after the sky and
    /// before every painter's `blend`.
    fn ground(&self, _pass: &mut wgpu::RenderPass<'_>) {}
    /// Blended geometry after the sky, before the models' glass.
    fn blend(&self, _pass: &mut wgpu::RenderPass<'_>) {}
    /// Interface over the finished scene, after the models' glass.
    fn overlay(&self, _pass: &mut wgpu::RenderPass<'_>) {}
}

/// Painters are shared: the scene layer that updates one keeps a handle.
pub type PainterRef = Rc<RefCell<dyn Painter>>;

/// What a painter's pipelines must match.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Target {
    pub format: wgpu::TextureFormat,
    pub samples: u32,
    /// Compiled for recorded light, or without it (scene.wgsl).
    pub recorded: bool,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Opaque { double: bool },
    Painted { double: bool },
    Recorded { double: bool },
    Matte { double: bool },
    Shell,
    Sign,
    Footprint,
    Blend { double: bool },
    /// Blended, unlit, pulled toward the camera (contact shadows on the ground).
    Decal,
    Mirror,
    /// A copy that fades: its depth first, then its colour wherever that is
    /// the nearest, so it shows the scene behind it and none of its inside.
    Hull,
    Ghost { sign: bool },
}

/// How a material is drawn. `fast` is the live look's cheap shading.
fn kind_of(p: &crate::render::material::MaterialParams, fast: bool, recorded: bool) -> Kind {
    let double = p.double_sided;
    if p.alpha == Alpha::Opaque {
        if p.lamp.surface == Lamp::SIGN {
            Kind::Sign
        } else if fast && p.lamp.surface == Lamp::SHELL && !double {
            Kind::Shell
        } else if fast && p.lamp.surface == 0 && (p.unlit || (p.roughness >= 0.35 && p.clearcoat == 0. && p.orm_texture.is_none())) {
            Kind::Matte { double }
        } else if !p.unlit && matches!(p.lamp.surface, 0 | Lamp::SHELL) {
            if recorded { Kind::Recorded { double } } else { Kind::Painted { double } }
        } else {
            Kind::Opaque { double }
        }
    } else if p.lamp.surface == Lamp::FOOTPRINT {
        Kind::Footprint
    } else if p.unlit {
        Kind::Decal
    } else {
        Kind::Blend { double }
    }
}

type Pipeline = OnDemand<wgpu::RenderPipeline>;

struct Pipelines {
    opaque: [Pipeline; 2],
    painted: [Pipeline; 2],
    recorded: Option<[Pipeline; 2]>,
    matte: [Pipeline; 2],
    blend: [Pipeline; 2],
    decal: Pipeline,
    mirror: Pipeline,
    studio: Pipeline,
    shell: Pipeline,
    sign: Pipeline,
    footprint: Pipeline,
    sky: Pipeline,
    meter: OnDemand<(wgpu::RenderPipeline, wgpu::BindGroup)>,
    resolve: Pipeline,
    shadow: Pipeline,
    /// Hull, body and sign. Only a replay fades anything, so the car's pane
    /// doesn't spend its start on them.
    ghost: Option<[Pipeline; 3]>,
}

impl Pipelines {
    fn model(gpu: &Gpu, res: &Resources, shader: &wgpu::ShaderModule, samples: u32, cache: bool)
        -> impl Fn(Kind) -> wgpu::RenderPipeline + use<>
    {
        let (device, shader, view_format) = (gpu.device.clone(), shader.clone(), gpu.view_format);
        let scene_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("scene"),
            bind_group_layouts: &[Some(&res.frame_layout), Some(&res.material_layout), Some(&res.instance_layout)],
            immediate_size: 0,
        });
        let premultiplied = wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING;
        move |kind: Kind| {
            let (double, blend) = match kind {
                Kind::Opaque { double } | Kind::Painted { double } | Kind::Recorded { double } | Kind::Matte { double } => (double, None),
                Kind::Shell | Kind::Sign | Kind::Mirror => (false, None),
                Kind::Blend { double } => (double, Some(premultiplied)),
                Kind::Decal | Kind::Footprint | Kind::Ghost { .. } => (true, Some(premultiplied)),
                Kind::Hull => (true, None),
            };
            let mut targets = vec![Some(wgpu::ColorTargetState {
                format: if kind == Kind::Mirror { wgpu::TextureFormat::Rgba8Unorm } else { view_format },
                blend,
                write_mask: if kind == Kind::Hull { wgpu::ColorWrites::empty() } else { wgpu::ColorWrites::ALL },
            })];
            if cache {
                targets.push(Some(wgpu::TextureFormat::R32Uint.into()));
                targets.push(targets[0].clone());
            }
            crate::render::gpu::render_pipeline(&device, &wgpu::RenderPipelineDescriptor {
                label: Some("scene"),
                layout: Some(&scene_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some(match kind {
                        Kind::Footprint => "vs_footprint",
                        Kind::Shell => "vs_shell",
                        Kind::Mirror => "vs_mirror",
                        _ => "vs_main",
                    }),
                    compilation_options: Default::default(),
                    buffers: &vertex_layouts(false),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some(match (cache, kind) {
                        (true, Kind::Blend { .. }) => "fs_body_glass",
                        (true, _) => "fs_body",
                        (false, Kind::Painted { .. }) => "fs_painted",
                        (false, Kind::Recorded { .. }) => "fs_recorded",
                        (false, Kind::Mirror) => "fs_mirror",
                        (false, Kind::Decal) => "fs_decal",
                        (false, Kind::Shell) => "fs_shell",
                        (false, Kind::Sign | Kind::Ghost { sign: true }) => "fs_sign",
                        (false, Kind::Hull) => "fs_shadow",
                        (false, Kind::Matte { .. }) => "fs_matte",
                        (false, Kind::Footprint) => "fs_footprint",
                        (false, _) => "fs_main",
                    }),
                    compilation_options: Default::default(),
                    targets: &targets,
                }),
                primitive: wgpu::PrimitiveState {
                    front_face: if kind == Kind::Mirror { wgpu::FrontFace::Cw } else { wgpu::FrontFace::Ccw },
                    cull_mode: (!double).then_some(wgpu::Face::Back),
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: DEPTH,
                    depth_write_enabled: Some(blend.is_none()),
                    depth_compare: Some(wgpu::CompareFunction::LessEqual),
                    stencil: Default::default(),
                    bias: match kind {
                        Kind::Decal | Kind::Footprint => wgpu::DepthBiasState { constant: -4, slope_scale: -2.0, clamp: 0.0 },
                        // Two pipelines may round the same vertex differently.
                        Kind::Hull => wgpu::DepthBiasState { constant: 2, slope_scale: 1.0, clamp: 0.0 },
                        _ => Default::default(),
                    },
                }),
                multisample: wgpu::MultisampleState { count: samples, ..Default::default() },
                multiview_mask: None,
                cache: None,
            })
        }
    }

    fn new(gpu: &Gpu, res: &Resources, shader: &wgpu::ShaderModule, budget: Budget) -> Pipelines {
        let samples = budget.msaa;
        let device = &gpu.device;
        let frame_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("frame"),
            bind_group_layouts: &[Some(&res.frame_layout)],
            immediate_size: 0,
        });
        let uniform_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("shadow"),
            // Group 1 is the material's.
            bind_group_layouts: &[Some(&res.uniform_layout), None, Some(&res.instance_layout)],
            immediate_size: 0,
        });
        let studio_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("studio"),
            bind_group_layouts: &[Some(&res.frame_layout), Some(&res.material_layout)],
            immediate_size: 0,
        });
        let (own, module, format) = (device.clone(), shader.clone(), gpu.view_format);
        let screen = Rc::new(move |label, vertex, fragment, blend, layout: Option<&wgpu::PipelineLayout>, overlay: bool| crate::render::gpu::render_pipeline(&own, &wgpu::RenderPipelineDescriptor {
            label: Some(label),
            layout,
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some(vertex),
                compilation_options: Default::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some(fragment),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState { format, blend, write_mask: wgpu::ColorWrites::ALL })],
            }),
            // Backgrounds instance one strip per grid row. The meter
            // and the resolve pass supply independent triangles.
            primitive: wgpu::PrimitiveState {
                topology: if overlay { wgpu::PrimitiveTopology::TriangleList } else { wgpu::PrimitiveTopology::TriangleStrip },
                ..Default::default()
            },
            depth_stencil: (!overlay).then_some(wgpu::DepthStencilState {
                format: DEPTH,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState { count: if overlay { 1 } else { samples }, ..Default::default() },
            multiview_mask: None,
            cache: None,
        }));
        let (own, module) = (device.clone(), shader.clone());
        let shadow = OnDemand::new(move || crate::render::gpu::render_pipeline(&own, &wgpu::RenderPipelineDescriptor {
            label: Some("shadow"),
            layout: Some(&uniform_layout),
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some("vs_shadow"),
                compilation_options: Default::default(),
                buffers: &vertex_layouts(true),
            },
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some("fs_fading_shadow"),
                compilation_options: Default::default(),
                targets: &[],
            }),
            // Both faces cast: car bodies are not all closed meshes.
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
        }));
        let model = Rc::new(Self::model(gpu, res, shader, samples, false));
        let scene = |kind| {
            let model = model.clone();
            OnDemand::new(move || model(kind))
        };
        let sides = |kind: fn(bool) -> Kind| [false, true].map(|double| scene(kind(double)));
        let filter = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("meter"), mag_filter: wgpu::FilterMode::Linear, min_filter: wgpu::FilterMode::Linear, ..Default::default()
        });
        let (own, glyphs, fps) = (device.clone(), res.glyphs.clone(), screen.clone());
        let meter = OnDemand::new(move || {
            let fps = fps("fps", "vs_fps", "fs_fps", Some(wgpu::BlendState::ALPHA_BLENDING), None, true);
            let group = own.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("meter"),
                layout: &fps.get_bind_group_layout(0),
                entries: &[
                    wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(&glyphs) },
                    wgpu::BindGroupEntry { binding: 4, resource: wgpu::BindingResource::Sampler(&filter) },
                ],
            });
            (fps, group)
        });
        let average = wgpu::BlendComponent {
            src_factor: wgpu::BlendFactor::Constant,
            dst_factor: wgpu::BlendFactor::OneMinusConstant,
            operation: wgpu::BlendOperation::Add,
        };
        let flat = |label, vertex, fragment, blend, layout: &wgpu::PipelineLayout, overlay| {
            let (screen, layout) = (screen.clone(), layout.clone());
            OnDemand::new(move || screen(label, vertex, fragment, blend, Some(&layout), overlay))
        };
        let reflected = Self::model(gpu, res, shader, 1, false);
        Pipelines {
            resolve: flat("resolve", "vs_sky", "fs_resolve",
                Some(wgpu::BlendState { color: average, alpha: wgpu::BlendComponent::REPLACE }), &studio_layout, true),
            painted: sides(|double| Kind::Painted { double }),
            recorded: BROWSER_DETAIL.then(|| sides(|double| Kind::Recorded { double })),
            opaque: sides(|double| Kind::Opaque { double }),
            matte: sides(|double| Kind::Matte { double }),
            blend: sides(|double| Kind::Blend { double }),
            decal: scene(Kind::Decal),
            mirror: OnDemand::new(move || reflected(Kind::Mirror)),
            studio: flat("studio", "vs_studio", "fs_studio", None, &studio_layout, false),
            shell: scene(Kind::Shell),
            sign: scene(Kind::Sign),
            footprint: scene(Kind::Footprint),
            sky: flat("sky", "vs_gradient", "fs_gradient", None, &frame_layout, false),
            meter,
            shadow,
            ghost: cfg!(target_arch = "wasm32")
                .then(|| [Kind::Hull, Kind::Ghost { sign: false }, Kind::Ghost { sign: true }].map(scene)),
        }
    }

    /// Compiles what these materials are drawn with. The first copy that
    /// fades comes up mid-drive.
    fn prepare<'a>(&self, materials: impl Iterator<Item = &'a crate::render::material::MaterialParams>, fast: bool, recorded: bool) {
        for p in materials { let _: &wgpu::RenderPipeline = self.get(kind_of(p, fast, recorded)); }
        for ghost in self.ghost.iter().flatten() { let _: &wgpu::RenderPipeline = ghost; }
    }

    fn get(&self, kind: Kind) -> &wgpu::RenderPipeline {
        match kind {
            Kind::Painted { double } => &self.painted[usize::from(double)],
            Kind::Recorded { double } => &self.recorded.as_ref().expect("recorded light")[usize::from(double)],
            Kind::Opaque { double } => &self.opaque[usize::from(double)],
            Kind::Matte { double } => &self.matte[usize::from(double)],
            Kind::Blend { double } => &self.blend[usize::from(double)],
            Kind::Decal => &self.decal,
            Kind::Mirror => &self.mirror,
            Kind::Shell => &self.shell,
            Kind::Sign => &self.sign,
            Kind::Footprint => &self.footprint,
            Kind::Hull => &self.ghost.as_ref().expect("replay")[0],
            Kind::Ghost { sign } => &self.ghost.as_ref().expect("replay")[1 + usize::from(sign)],
        }
    }
}

struct Reflection {
    stamp: Option<(ModelId, FrameUniform)>,
    color: wgpu::TextureView,
    depth: wgpu::TextureView,
    group: wgpu::BindGroup,
}

impl Reflection {
    fn capture(
        &mut self,
        encoder: &mut wgpu::CommandEncoder,
        pipeline: &wgpu::RenderPipeline,
        frame: &wgpu::BindGroup,
        m: &GpuModel,
        stamp: (ModelId, FrameUniform),
    ) {
        if self.stamp.as_ref() == Some(&stamp) {
            return;
        }
        self.stamp = Some(stamp);
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("floor reflection"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &self.color, depth_slice: None, resolve_target: None,
                ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT), store: wgpu::StoreOp::Store },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &self.depth,
                depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.), store: wgpu::StoreOp::Discard }),
                stencil_ops: None,
            }),
            ..Default::default()
        });
        if m.visible && !m.instances().is_empty() {
            pass.set_bind_group(0, frame, &[]);
            pass.set_pipeline(pipeline);
            let mut bound = Bound::default();
            for part in &m.parts {
                let p = &m.materials[part.material].params;
                if p.alpha == Alpha::Opaque && !matches!(p.role, Role::Interior | Role::Ground) {
                    m.draw_part(&mut pass, &mut bound, part, m.copies());
                }
            }
        }
    }
}

/// The light of a replayed moment (ui/view/scene.rs sets it every frame).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Recorded {
    pub day: Daylight,
    pub lamps: Headlamps,
    pub time: f64,
}

struct Targets {
    studio: Option<studio::Studio>,
    /// Multisampled colour (None when drawing straight to the canvas).
    msaa: Option<wgpu::TextureView>,
    #[cfg(feature = "native")]
    scaled: Option<wgpu::TextureView>,
    depth: wgpu::TextureView,
    size: (u32, u32),
}

/// The sun pass only reads the light projection and model transforms.
/// Reuse its depth texture while the car and all shadow casters are still.
#[derive(PartialEq)]
struct ShadowView {
    projection: [[f32; 4]; 4],
    compact: bool,
}

impl ShadowView {
    /// A custom shadow pass can overwrite the same depth texture.
    fn refresh(last: &mut Option<Self>, projection: [[f32; 4]; 4], compact: bool, reusable: bool) -> bool {
        let next = reusable.then_some(Self { projection, compact });
        let changed = next.is_none() || *last != next;
        *last = next;
        changed
    }
}

#[test]
fn sun_pass_reuses_only_the_same_projection_and_viewport() {
    let mut last = None;
    let a = glam::Mat4::IDENTITY.to_cols_array_2d();
    let b = glam::Mat4::from_rotation_y(0.25).to_cols_array_2d();
    assert!(ShadowView::refresh(&mut last, a, false, true));
    assert!(!ShadowView::refresh(&mut last, a, false, true));
    assert!(ShadowView::refresh(&mut last, a, true, true));
    assert!(ShadowView::refresh(&mut last, b, true, true));
    assert!(!ShadowView::refresh(&mut last, b, true, true));
    assert!(ShadowView::refresh(&mut last, b, true, false));
    assert!(ShadowView::refresh(&mut last, b, true, false));
    assert!(ShadowView::refresh(&mut last, b, true, true));
}

struct BlendDraw {
    order: u8,
    distance: f32,
    kind: Kind,
    model: ModelId,
    part: usize,
    instances: std::ops::Range<u32>,
}

fn batch_blends(draws: &mut Vec<BlendDraw>) {
    // Stable ties preserve the original material order. Only consecutive
    // ascending instances can share one draw after the depth sort.
    draws.sort_by(|a, b| a.order.cmp(&b.order).then(b.distance.total_cmp(&a.distance)));
    draws.dedup_by(|next, prev| {
        if next.model != prev.model || next.part != prev.part || next.instances.start != prev.instances.end {
            return false;
        }
        prev.instances.end = next.instances.end;
        true
    });
}

#[test]
fn batches_only_adjacent_instances_in_sorted_glass_order() {
    let draw = |model, i, distance| BlendDraw {
        order: 1, distance, kind: Kind::Decal, model, part: 0, instances: i..i + 1,
    };
    let mut draws = vec![draw(0, 0, 8.), draw(0, 1, 8.), draw(0, 2, 4.), draw(0, 3, 5.), draw(1, 2, 6.)];
    batch_blends(&mut draws);
    let ranges: Vec<_> = draws.into_iter().map(|d| (d.model, d.instances)).collect();
    assert_eq!(ranges, [(0, 0..2), (1, 2..3), (0, 3..4), (0, 2..3)]);
}

/// What the road layer shares in replay.
pub struct Pavement {
    pub asphalt: wgpu::TextureView,
    pub turf: wgpu::TextureView,
    /// Distance to the outline of the lanes the car has seen
    /// (street_map/seen.rs) and its texels, or a recording's whole road.
    pub lanes: wgpu::TextureView,
    pub outline: Option<Rc<Vec<u8>>>,
    pub course: Option<Rc<Course>>,
    /// Scene to that texture, zero while it holds something else.
    pub placement: [f32; 4],
}

impl Pavement {
    /// The road a recording laid. It holds still on the ground.
    pub fn laid(&self) -> Option<Seen<'_>> {
        Some(Seen { course: self.course.as_ref()?, placement: self.placement })
    }
}

pub struct Renderer {
    pub gpu: Gpu,
    canvas: Canvas,
    pub(crate) fps: Option<u32>,
    #[cfg(target_arch = "wasm32")]
    pub(crate) timer: Option<super::timer::Timer>,
    /// How far QtCar's pane has collapsed (0 full width … 1 collapsed).
    collapse: f32,
    // On X11 the surface stays at the size QtCar owns. Render only the
    // budgeted pixels and upscale on the GPU when the two sizes differ.
    pub(crate) draw_size: (u32, u32),
    #[cfg(feature = "native")]
    scaler: wgpu::util::TextureBlitter,
    body: Option<body::Body>,
    /// The recording car, cached as `body` while the live look is on.
    ego: Option<ModelId>,
    res: Rc<Resources>,
    shader: wgpu::ShaderModule,
    quality: Quality,
    budget: Budget,
    pipelines: Pipelines,
    frame_buffer: wgpu::Buffer,
    frame_group: wgpu::BindGroup,
    /// Group 0 for the shadow pass (uniform only).
    shadow_group: wgpu::BindGroup,
    shadow_view: wgpu::TextureView,
    noise: Noise,
    shadow_at: Option<ShadowView>,
    targets: Option<Targets>,
    pub camera: CameraRig,
    pub lighting: Lighting,
    models: Vec<GpuModel>,
    blended: Vec<BlendDraw>,
    painters: Vec<PainterRef>,
    dirty: bool,
    /// Last canvas CSS size and device pixel ratio.
    css: (f64, f64, f64),
    /// Fast playback lowers resolution further, and again on slow frames.
    moving: bool,
    slow_frames: FrameBudget,
    pub live: Option<LiveDetail>,
    pub night: bool,
    /// None keeps the display light of the live views.
    pub recorded: Option<Recorded>,
    /// Lamps lit this frame, gathered by the layers (layers/glow.rs).
    pub emitters: Vec<Emitter>,
    /// Set each frame by the lamp layer, dark without it.
    pub street_light: StreetLight,
    /// Where a recording's car passes. The buildings keep it current.
    pub driven: Driven,
    /// The ground beside the road, and its texture. Flat without its layer.
    pub hillside: Hillside,
    pub lift: Lift,
    /// Points along the measured walls and rails (scene x, z). Mapped
    /// barriers give way to them.
    pub rails: Vec<glam::Vec2>,
    /// On replay compare the rendered plan with the estimated wall panels.
    pub(crate) plan_check: crate::render::layers::ribbon::PlanCheck,
    /// The measured guard rails, for the greenery layer to draw, and what may
    /// be a hedge.
    pub roadside: crate::render::layers::greenery::hedges::Strips,
    pub planting: Vec<crate::render::layers::greenery::planting::Piece>,
    /// Only an explicitly marked replay overview can supply a driven path.
    #[cfg(feature = "capture")]
    pub driven_path: Option<Vec<crate::analysis::forecast::ForecastPoint>>,
    /// The remembered roadside for the live ground: the last state and the
    /// one taking over.
    pub kerbs: [Option<crate::render::layers::barriers::verge::Placement>; 2],
    /// From the buildings layer: what stands around the car.
    pub built: crate::render::layers::barriers::Built,
    /// From the road layer, for the map's streets.
    pub pavement: Option<Pavement>,
    #[cfg(target_arch = "wasm32")]
    post: Option<post::Post>,
    pub parked: Option<[ModelId; 2]>,
    /// Which layer does heavy work this frame.
    pub turn: Turn,
    /// Real scenery tiles and geographic registration, shared by layers.
    pub scenery: crate::scenery::Scenery,
    pub display_mode: DisplayMode,
    pub hybrid_mix: f32,
    /// The aerial layer drapes the ground this frame: road relief stays
    /// under it (road.wgsl), or raised verges would hide the photo.
    pub draped: bool,
    pub street_map: crate::render::layers::street_map::StreetMap,
    /// Real scenery drawn near the car opens the haze; layers report.
    pub scenery_haze: crate::render::haze::SceneryHaze,
    /// How far inside a mapped tunnel the car is, 0 to 1.
    pub enclosed: f32,
    /// The pose's east, north and heading: pins procedural materials.
    pub anchor: [f32; 3],
}

impl Renderer {
    /// Takes over `canvas`. `quality` None picks Fast on software renderers.
    pub async fn new(canvas: Canvas, quality: Option<Quality>) -> Result<Renderer, String> {
        let gpu = Gpu::new(&canvas).await?;
        Ok(Self::with_gpu(canvas, gpu, quality))
    }

    pub(crate) fn with_gpu(canvas: Canvas, gpu: Gpu, quality: Option<Quality>) -> Self {
        let quality = quality.unwrap_or_else(|| Quality::for_adapter(&gpu.adapter));
        let res = Rc::new(Resources::new(&gpu.device, &gpu.queue));
        let shader = gpu.device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("scene"),
            source: wgpu::ShaderSource::Wgsl(crate::render::layers::env_gpu::model_shader().into()),
        });
        let budget = effective(&gpu, quality);
        let pipelines = Pipelines::new(&gpu, &res, &shader, budget);
        let frame_buffer = gpu.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("frame"),
            size: std::mem::size_of::<FrameUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let shadow_view = shadow_map(&gpu.device, budget.shadow_map);
        let street_light = StreetLight::new(&gpu.device);
        let lift = Lift::new(&gpu.device);
        let noise = Noise::new(&gpu.device, &gpu.queue);
        let frame_group = frame_group(&gpu.device, &res, &frame_buffer, &shadow_view, &street_light, &lift, &noise);
        let [hills, sampler, bed, climb] = lift.entries();
        let [grain, grain_sampler] = noise.entries();
        let shadow_group = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("shadow frame"),
            layout: &res.uniform_layout,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: frame_buffer.as_entire_binding() }, hills, sampler, bed, climb, grain, grain_sampler],
        });
        #[cfg(target_arch = "wasm32")]
        let aspect = (canvas.client_width().max(1) as f32) / (canvas.client_height().max(1) as f32);
        #[cfg(feature = "native")]
        let aspect = canvas.width as f32 / canvas.height as f32;
        Renderer {
            fps: None,
            #[cfg(target_arch = "wasm32")]
            timer: super::timer::Timer::new(&gpu, &canvas),
            collapse: 0.,
            draw_size: (gpu.config.width, gpu.config.height),
            body: None,
            ego: None,
            #[cfg(feature = "native")]
            scaler: wgpu::util::TextureBlitterBuilder::new(&gpu.device, gpu.view_format)
                .sample_type(wgpu::FilterMode::Linear).build(),
            gpu,
            canvas,
            res,
            shader,
            quality,
            budget,
            pipelines,
            frame_buffer,
            frame_group,
            shadow_group,
            shadow_view,
            shadow_at: None,
            noise,
            targets: None,
            camera: if cfg!(target_arch = "wasm32") { CameraRig::new(View::Wide, aspect).on_page() } else { CameraRig::new(View::Wide, aspect) },
            lighting: Lighting::daylight(0.0, false),
            models: Vec::new(),
            blended: Vec::new(),
            painters: Vec::new(),
            dirty: true,
            css: (0.0, 0.0, 0.0),
            moving: false,
            slow_frames: FrameBudget::default(),
            live: None,
            night: false,
            recorded: None,
            emitters: Vec::new(),
            rails: Vec::new(),
            plan_check: Default::default(),
            roadside: Default::default(),
            planting: Vec::new(),
            #[cfg(feature = "capture")]
            driven_path: None,
            kerbs: [None, None],
            built: Default::default(),
            street_light,
            driven: Driven::default(),
            hillside: Hillside::default(),
            lift,
            pavement: None,
            #[cfg(target_arch = "wasm32")]
            post: None,
            parked: None,
            turn: Turn::default(),
            // The AP pane fetches through the controller (ui/native.rs).
            #[cfg(target_arch = "wasm32")]
            scenery: crate::scenery::Scenery::new(Box::new(crate::scenery::web::WebSource::new(true)), crate::scenery::Limits::BROWSER),
            #[cfg(feature = "native")]
            scenery: crate::scenery::Scenery::offline(),
            display_mode: DisplayMode::Satellite,
            hybrid_mix: 0.,
            draped: false,
            street_map: Default::default(),
            scenery_haze: Default::default(),
            enclosed: 0.,
            anchor: [0.; 3],
        }
    }

    pub fn css_height(&self) -> f32 {
        self.css.1 as f32
    }

    pub fn quality(&self) -> Quality {
        self.quality
    }

    /// Samples per pixel actually used (1 where 4× isn't supported).
    pub fn msaa(&self) -> u32 {
        self.budget.msaa
    }

    #[cfg(target_arch = "wasm32")]
    pub fn set_quality(&mut self, quality: Quality) {
        if quality == self.quality {
            return;
        }
        let old = self.budget;
        self.slow_frames = FrameBudget::default();
        self.quality = quality;
        self.budget = effective(&self.gpu, quality);
        if old.msaa != self.budget.msaa {
            self.pipelines = Pipelines::new(&self.gpu, &self.res, &self.shader, self.budget);
            self.targets = None;
            // The cached body's resolve pipeline matches the sample count.
            self.body_pipelines();
        }
        if old.shadow_map != self.budget.shadow_map {
            self.shadow_at = None;
            self.shadow_view = shadow_map(&self.gpu.device, self.budget.shadow_map);
            self.frame_group = frame_group(&self.gpu.device, &self.res, &self.frame_buffer, &self.shadow_view, &self.street_light, &self.lift, &self.noise);
        }
        self.refit();
        self.dirty = true;
    }

    pub fn cache_ego(&mut self, model: ModelId) {
        self.ego = Some(model);
        if let Some(body) = self.body.as_mut() {
            // A replacement can reuse both the id and the exact same pose.
            body.invalidate();
        }
    }

    /// Compile with the rest of the live look, even if the car is still
    /// downloading. Changing its model only invalidates the saved images.
    /// A recording at Full never gives up the shadows that rule them out.
    fn body_pipelines(&mut self) {
        if self.live.is_some_and(|d| !d.replay || d.unshadowed()) {
            let pipeline = Pipelines::model(&self.gpu, &self.res, &self.shader, 1, true);
            let capture = [false, true].map(|double| pipeline(Kind::Opaque { double }));
            let glass = self.gpu.independent_blend.then(|| pipeline(Kind::Blend { double: false }));
            self.body = Some(body::Body::new(&self.gpu, capture, glass, self.budget.msaa));
        }
    }

    /// The live look (the car's AP pane) at `detail`. Layers whose GPU
    /// state depends on the look rebuild it when it switches.
    pub fn set_live_detail(&mut self, detail: LiveDetail) {
        self.set_moving(true);
        if self.live.is_none_or(|old| old.scale != detail.scale) {
            self.refit();
        }
        self.dirty |= self.live != Some(detail);
        let entering = self.live.is_none();
        self.live = Some(detail);
        if entering {
            self.shadow_at = None;
        }
        if entering || self.body.is_none() && detail.unshadowed() {
            self.body_pipelines();
        }
    }

    /// Back to the replay look (replay camera presets).
    pub fn leave_live(&mut self) {
        if self.live.take().is_none() {
            return;
        }
        self.body = None;
        self.parked = None;
        self.targets = None;
        self.shadow_at = None;
        self.slow_frames = FrameBudget::default();
        self.refit();
        self.dirty = true;
    }

    /// Sets the light for the next frame and forgets the last one's lamps.
    pub fn set_recorded(&mut self, recorded: Option<Recorded>) {
        self.emitters.clear();
        self.dirty |= self.recorded != recorded;
        self.recorded = recorded;
    }

    /// How far vehicle lamps outshine a recorded daylight, 0..1.
    pub fn after_dark(&self) -> f32 {
        self.recorded.map_or(0., |r| r.day.lamps)
    }

    pub fn constrained(&self) -> bool {
        self.moving && self.live.map_or_else(|| self.slow_frames.constrained(), |d| d.scale < 0.75)
    }

    /// How high a road user at a scene (x, z) stands: on the ground as
    /// `lift_at` in scene.wgsl draws it, or on one of our own bridges.
    pub fn ground_at(&self, p: glam::Vec2) -> f32 {
        self.hill_at(p) - if self.lift.bridged(p, 2.) { 0. } else { self.lift.depth(p) }
    }

    fn hill_at(&self, p: glam::Vec2) -> f32 {
        let [u, v] = self.lift.placement;
        if u[3] <= 0. { return 0.; }
        let [e, n] = [u, v].map(|m| (m[0] * p.x + m[1] * p.y + m[2] - 0.5) * crate::render::layers::hillside::SPAN);
        // Same guard around the body as scene.wgsl, independent of the eye.
        let outside = ((p - glam::Vec2::new(0., -1.35)).abs() - glam::Vec2::new(1.2, 2.6)).max(glam::Vec2::ZERO);
        let clear = 1.25 * outside.length();
        (self.hillside.at([e, n]) * u[3]).min(clear)
    }

    /// Real scenery this frame may draw: live, the first casualty of slow
    /// frames.
    pub fn scenery_detail(&self) -> SceneryDetail {
        let map = self.display_mode.uses_map();
        match self.live {
            Some(detail) => detail.scenery(map),
            None => self.quality.scenery(),
        }
    }

    /// Reset the playback budget on pause, restoring full inspection detail.
    pub fn set_moving(&mut self, moving: bool) {
        if moving != self.moving {
            self.moving = moving;
            self.slow_frames = FrameBudget::default();
            self.refit();
        }
    }

    /// Handles for async model uploads (no renderer borrow across awaits).
    pub fn uploader(&self) -> Uploader {
        Uploader {
            device: self.gpu.device.clone(),
            queue: self.gpu.queue.clone(),
            res: self.res.clone(),
            max_texture: self.budget.max_texture,
        }
    }

    pub fn add_model(&mut self, model: GpuModel) -> ModelId {
        self.shadow_at = None;
        self.prepare_pipelines(&model);
        self.models.push(model);
        self.dirty = true;
        self.models.len() - 1
    }

    /// Compiles what a model needs as it arrives, not when it first shows.
    fn prepare_pipelines(&self, model: &GpuModel) {
        let fast = self.live.is_some() && self.quality == Quality::Fast;
        self.pipelines.prepare(model.materials.iter().map(|m| &m.params), fast, self.recorded_light());
    }

    // Match recorded_light() in scene.wgsl. Park uses the studio even
    // when the drive has a time of day.
    fn recorded_light(&self) -> bool {
        BROWSER_DETAIL && self.recorded.is_some() && self.parked.is_none()
    }

    pub fn replace_model(&mut self, id: ModelId, mut model: GpuModel) {
        self.shadow_at = None;
        self.prepare_pipelines(&model);
        model.set_instances(self.models[id].instances());
        *self.model_mut(id) = model;
    }

    /// Mutable access marks the frame dirty.
    pub fn model_mut(&mut self, id: ModelId) -> &mut GpuModel {
        self.dirty = true;
        // Instance updates include hinge motion, wheels and lamp channels.
        if let Some(studio) = self.targets.as_mut().and_then(|t| t.studio.as_mut()) {
            studio.samples.invalidate(id);
            if studio.reflection.stamp.as_ref().is_some_and(|(body, _)| *body == id) {
                studio.reflection.stamp = None;
            }
        }
        let m = &mut self.models[id];
        if self.shadow_at.is_some() && m.materials.iter().any(|m| m.params.casts_shadow) {
            self.shadow_at = None;
        }
        m
    }

    pub fn model(&self, id: ModelId) -> &GpuModel {
        &self.models[id]
    }

    /// Calls `painter` in every frame from now on, in insertion order.
    pub fn add_painter(&mut self, painter: PainterRef) {
        self.painters.push(painter);
        self.dirty = true;
    }

    /// Stops calling `painter` (a layer dropping look-specific GPU state).
    pub fn remove_painter<P: Painter + 'static>(&mut self, painter: &Rc<RefCell<P>>) {
        let target = Rc::as_ptr(painter).cast::<()>();
        self.painters.retain(|p| Rc::as_ptr(p).cast::<()>() != target);
        self.dirty = true;
    }

    /// Layouts and samplers shared with the models.
    pub fn resources(&self) -> &Rc<Resources> {
        &self.res
    }

    /// Colour format and sample count of the scene pass (rebuild painter
    /// pipelines when it changes, e.g. on a quality switch).
    pub fn target(&self) -> Target {
        Target { format: self.gpu.view_format, samples: self.budget.msaa, recorded: self.recorded.is_some() }
    }

    /// The current quality's limits (texture sizes, shadows).
    pub fn budget(&self) -> Budget {
        self.budget
    }

    fn draw_budget(&self) -> Budget {
        let mut budget = self.budget;
        if self.parked.is_some() || self.live.is_some_and(LiveDetail::unshadowed) {
            budget.shadow_map = 0;
        }
        budget
    }

    /// Keep offscreen casters in the same light volume used by the depth
    /// pass. A compact shadow map changes its viewport, not the projection.
    pub(super) fn sun_frustum(&self) -> Option<Frustum> {
        if self.draw_budget().shadow_map == 0 { return None; }
        let light = match self.recorded {
            Some(Recorded { day, .. }) => day.lighting,
            None if self.live.is_some() => Lighting::live(self.night),
            None => self.lighting,
        };
        Some(Frustum::new(light.shadow_matrix()))
    }

    pub fn request_redraw(&mut self) {
        self.dirty = true;
    }

    pub fn set_view(&mut self, view: View) {
        self.camera.set_view(view);
        self.dirty = true;
    }

    /// Restores the live framing of the car's camera (Follow or Park's Orbit).
    pub fn reset_live(&mut self) {
        self.camera.reset_live();
        self.dirty = true;
    }

    /// QtCar's collapsed pane shows the centred 740 × 1100 of the full
    /// width AP surface. Frame live views for what stays visible.
    pub fn set_collapse(&mut self, collapse: f32) {
        self.collapse = collapse.clamp(0., 1.);
        if self.css.0 >= 1. && self.camera.set_crop(self.crop()) {
            self.dirty = true;
        }
    }

    /// Visible share of the surface width.
    fn crop(&self) -> f32 {
        const COLLAPSED: f64 = 740. / 1100.;
        let narrow = (COLLAPSED * self.css.1 / self.css.0).min(1.) as f32;
        1. + (narrow - 1.) * self.collapse
    }

    /// Advances the way back after a drag. Returns whether that needs frames.
    pub fn settle(&mut self, settle: &mut Settle, now: f64, driving: bool) -> bool {
        // Keep scheduling through the pause after release, but the
        // canvas only needs updating once the return advances.
        let before = *settle;
        let active = settle.step(now, &mut self.camera, driving);
        self.dirty |= active && *settle != before;
        active
    }

    /// Applies pointer input to the orbit (ignored in Driver view).
    pub fn orbit(&mut self, input: impl FnOnce(&mut Orbit, &Lens, f32)) {
        self.dirty |= self.camera.glide(1.);
        let lens = self.camera.lens();
        let height = self.css.1 as f32;
        self.dirty |= self.camera.gesture(|orbit| input(orbit, &lens, height));
    }

    #[cfg(feature = "native")]
    pub fn resize(&mut self, width: u32, height: u32) {
        self.canvas.width = width;
        self.canvas.height = height;
    }

    // Invalidate just the pixel ratio. Layers choose detail from the
    // display height before tick() resizes the drawing buffer.
    fn refit(&mut self) {
        self.css.2 = 0.;
    }

    /// Matches the drawing buffer to the canvas's CSS size × pixel ratio.
    fn fit(&mut self) {
        #[cfg(target_arch = "wasm32")]
        let dpr = web_sys::window().map_or(1.0, |w| w.device_pixel_ratio());
        #[cfg(target_arch = "wasm32")]
        let css = (f64::from(self.canvas.client_width()), f64::from(self.canvas.client_height()), dpr);
        #[cfg(feature = "native")]
        let (css, dpr) = ((f64::from(self.canvas.width), f64::from(self.canvas.height), 1.0), 1.0);
        if css == self.css || css.0 < 1.0 || css.1 < 1.0 {
            return;
        }
        self.css = css;
        let ratio = match self.live {
            Some(detail) => detail.ratio(css.0, css.1, dpr),
            None => self.slow_frames.ratio(css.0, css.1, dpr, self.quality, self.moving),
        };
        let (w, h) = ((css.0 * ratio).round().max(1.0) as u32, (css.1 * ratio).round().max(1.0) as u32);
        self.draw_size = (w, h);
        #[cfg(target_arch = "wasm32")]
        {
            // Assigning even the same size resets the canvas and can
            // synchronously drain outstanding graphics work in Chromium.
            if self.canvas.width() != w {
                self.canvas.set_width(w);
            }
            if self.canvas.height() != h {
                self.canvas.set_height(h);
            }
            self.gpu.resize(w, h);
        }
        #[cfg(feature = "native")]
        {
            self.gpu.resize(self.canvas.width, self.canvas.height);
            let scale = self.draw_size != (self.canvas.width, self.canvas.height);
            if self.targets.as_ref().is_some_and(|t| t.scaled.is_some() != scale) {
                self.targets = None;
            }
        }
        let aspect = (css.0 / css.1) as f32;
        self.camera.set_crop(self.crop());
        if self.live.is_some() && matches!(self.camera.view(), View::Follow | View::Orbit) {
            self.camera.frame_live(aspect);
        } else {
            self.camera.set_aspect(aspect);
        }
        self.dirty = true;
    }

    fn targets(&mut self) {
        let size = self.draw_size;
        let texture = |size: (u32, u32), label, format, sample_count, usage| {
            self.gpu
                .device
                .create_texture(&wgpu::TextureDescriptor {
                    label: Some(label),
                    size: wgpu::Extent3d { width: size.0, height: size.1, depth_or_array_layers: 1 },
                    mip_level_count: 1,
                    sample_count,
                    dimension: wgpu::TextureDimension::D2,
                    format,
                    usage,
                    view_formats: &[],
                    texture_binding_view_dimension: None,
                })
                .create_view(&Default::default())
        };
        let target = wgpu::TextureUsages::RENDER_ATTACHMENT;
        if self.targets.as_ref().is_none_or(|t| t.size != size) {
            let samples = self.budget.msaa;
            self.targets = Some(Targets {
                studio: None,
                msaa: (samples > 1).then(|| texture(size, "msaa", self.gpu.view_format, samples, target)),
                #[cfg(feature = "native")]
                scaled: (size != (self.canvas.width, self.canvas.height))
                    .then(|| texture(size, "scaled", self.gpu.view_format, 1, target | wgpu::TextureUsages::TEXTURE_BINDING)),
                depth: texture(size, "depth", DEPTH, samples, target),
                size,
            });
        }
        // Shifting gear should not reallocate the full-size scene targets.
        let targets = self.targets.as_mut().expect("targets allocated above");
        if self.parked.is_none() {
            targets.studio = None;
        } else if targets.studio.is_none() {
            // Stretch reflected highlights vertically on the satin floor.
            let extent = (size.0.div_ceil(5), size.1.div_ceil(9));
            let color = texture(extent, "reflection", wgpu::TextureFormat::Rgba8Unorm, 1, target | wgpu::TextureUsages::TEXTURE_BINDING);
            let depth = texture(extent, "reflection depth", DEPTH, 1, target);
            let group = self.res.studio_group(&self.gpu.device, &color);
            let image = |label| {
                let view = texture(size, label, self.gpu.view_format, 1, target | wgpu::TextureUsages::TEXTURE_BINDING);
                let group = self.res.studio_group(&self.gpu.device, &view);
                studio::Image { view, group }
            };
            targets.studio = Some(studio::Studio {
                reflection: Reflection { color, depth, group, stamp: None },
                current: image("park sample"), average: image("park average"), samples: Default::default(),
            });
        }
    }

    /// Also advance work spread over several frames during capture pre-roll.
    pub(crate) fn prepare(&mut self, now: f64) {
        self.fit();
        self.dirty |= self.scenery_haze.step(now);
    }

    /// A resting replay still responds to camera input, model changes
    /// and a resize on the very next display callback.
    #[cfg(target_arch = "wasm32")]
    pub(crate) fn idle(&mut self, now: f64) -> bool {
        if self.dirty || self.camera.trailing() || self.camera.gliding() { return false; }
        self.prepare(now);
        // Keep the gesture clock current so a drag after a pause gets
        // the same easing as one during playback.
        self.camera.catch_up(now);
        !self.dirty
    }

    /// Per animation frame: resize, then draw if anything changed.
    /// `now` is performance.now() in ms. Returns whether it drew.
    pub fn tick(&mut self, now: f64) -> bool {
        self.prepare(now);
        if !self.dirty && self.parked.is_some() {
            self.dirty = self.targets.as_mut().and_then(|t| t.studio.as_mut()).is_none_or(|s| s.samples.due(now));
        }
        if !self.dirty {
            return false;
        }
        if self.moving && self.live.is_none() && self.slow_frames.adapt(now, self.quality) {
            self.refit();
            self.fit();
        }
        self.dirty = false;
        self.render(Some(now));
        !self.dirty
    }

    /// Models with a material that no draw in `ledger` covered.
    #[cfg(all(test, feature = "native"))]
    pub fn never_drawn(&self, ledger: &super::ledger::Ledger) -> Vec<String> {
        self.models.iter().enumerate().flat_map(|(id, m)| m.meshes().filter(|mesh| !ledger.drawn.contains(mesh))
            .map(move |(_, material)| format!("model {id}: {:?}", m.materials[material].params))).collect()
    }

    /// EGL drivers can defer compilation until a particular material and
    /// texture format are first drawn. Exercise the empty instance pools
    /// before capture starts, including rarely seen trucks and signals.
    /// This pass is discarded and never becomes a display submission.
    #[cfg(feature = "native")]
    pub fn warm_materials(&mut self) {
        let mut empty = vec![];
        for (id, model) in self.models.iter_mut().enumerate() {
            if model.instances().is_empty() {
                empty.push((id, model.traffic.take()));
                model.warm_copy();
            }
        }
        let fps = self.fps.replace(0);
        self.render(None);
        self.fps = fps;
        for (id, traffic) in empty {
            self.models[id].set_instances(&[]);
            self.models[id].traffic = traffic;
        }
        self.warm_shadows();
    }

    /// The first tree or building can cast its shadow mid-drive.
    #[cfg(feature = "native")]
    fn warm_shadows(&mut self) {
        let mut encoder = self.gpu.device.create_command_encoder(&Default::default());
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("warm shadow"),
                color_attachments: &[],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.shadow_view,
                    depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Store }),
                    stencil_ops: None,
                }),
                ..Default::default()
            });
            pass.set_bind_group(0, &self.shadow_group, &[]);
            for painter in &self.painters {
                painter.borrow_mut().warm_shadow(&mut pass);
            }
        }
        self.gpu.queue.submit([encoder.finish()]);
        // The map was cleared: draw it again before anyone reads it.
        self.shadow_at = None;
    }

    fn render(&mut self, present_at: Option<f64>) {
        let present = present_at.is_some();
        let budget = self.draw_budget();
        let compact = self.live.is_some_and(|d| d.lighting == LiveLighting::Compact);
        let parked = self.parked.is_some();
        let mut light = self.lighting;
        if parked {
            light = Lighting::daylight(0., false);
            light.sun_position = Vec3::new(-4., 6., -5.);
            light.sun_color = Vec3::new(0.95, 0.97, 1.);
            light.sun_intensity = 1.6;
            light.sky = Vec3::new(0.38, 0.44, 0.56);
            light.ground = Vec3::new(0.075, 0.087, 0.12);
        }
        let recorded = self.recorded.filter(|_| !parked);
        let mut uniform = if let Some(Recorded { mut day, lamps, time }) = recorded {
            if self.live.is_some() && budget.shadow_map == 0 {
                // Nothing casts a shadow: a key fixed to the car, like the
                // live look's, keeps its cached image.
                day.lighting.sun_position = Lighting::live(false).sun_position;
            }
            FrameUniform::recorded(&self.camera, &day, lamps, time, self.live.is_some(), &budget, self.gpu.encode_srgb)
        } else if self.live.is_some() && !parked {
            FrameUniform::live(&self.camera, self.night, &budget, self.gpu.encode_srgb)
        } else {
            FrameUniform::new(&self.camera, &light, &budget, self.gpu.encode_srgb)
        };
        if compact && !parked {
            uniform.camera[3] = 0.5;
        }
        if !parked {
            uniform.scenery[0] = self.scenery_haze.opening();
            uniform.scenery[1] = f32::from(self.display_mode.uses_map());
            uniform.scenery[2] = self.hybrid_mix;
            uniform.compass[3] = f32::from(self.draped);
            uniform.clouds[..3].copy_from_slice(&self.anchor);
            if self.display_mode.uses_map() && !self.night && recorded.is_none() {
                uniform.fog[..3].copy_from_slice(&[0.64, 0.773, 0.875]);
            }
        }
        if recorded.is_some() {
            (uniform.street, uniform.city) = (self.street_light.placement, self.street_light.city);
        }
        if !parked {
            uniform.enclose(self.enclosed);
            uniform.hills = self.lift.placement;
            uniform.hollow = self.lift.hollow;
            uniform.grade = self.lift.grade.rows;
        }
        if self.live.is_some() && self.quality == Quality::Fast && self.gpu.encode_srgb {
            uniform.fog[3] = 2.;
        }
        if let Some([body, _]) = self.parked {
            // Cloud shadows are off in the studio. Pass the floor origin
            // and actual running/brake channels to the light pools.
            uniform.clouds[0] = self.camera.center_z();
            if let Some(car) = self.models[body].instances().first() {
                uniform.clouds[1] = f32::from(car.lamps[2]) / 255.;
                uniform.clouds[2] = f32::from(u8::from(car.lamps[3] & crate::render::uniforms::Instance::BRAKE != 0));
            }
            uniform.to_sun[3] = 1.; // roll off softbox highlights on Fast too
            uniform.zenith[3] = 2.; // studio backdrop
        }
        let span = trace::span("instances");
        for m in &mut self.models {
            m.sync(&self.gpu.device, &self.res);
        }
        drop(span);
        let span = trace::span("acquire");
        let Some(frame) = self.gpu.frame() else {
            self.dirty = true;
            return;
        };
        let view = frame.texture.create_view(&wgpu::TextureViewDescriptor {
            format: Some(self.gpu.view_format),
            ..Default::default()
        });
        drop(span);
        self.targets();
        #[cfg(target_arch = "wasm32")]
        let bloom = self.prepare_post();
        let mut uploaded = uniform;
        let mut updated = true;
        if let (Some(ids), Some(studio), Some(now)) = (self.parked, self.targets.as_mut().and_then(|t| t.studio.as_mut()), present_at) {
            if let Some(offset) = studio.samples.next(ids, uniform, now) {
                studio::Studio::jitter(&mut uploaded, offset, self.draw_size);
            } else {
                updated = false;
            }
        }
        self.gpu.queue.write_buffer(&self.frame_buffer, 0, bytemuck::bytes_of(&uploaded));
        let span = trace::span("cull");
        for painter in &self.painters {
            painter.borrow_mut().cull(&uploaded);
        }
        drop(span);
        let encoding = trace::span("encode");
        let mut encoder = self.gpu.device.create_command_encoder(&Default::default());
        let signals = if !parked && budget.shadow_map == 0 { self.prepare_body(&mut encoder, uniform.for_body(self.lift.grade.tilt())) } else { None };
        let cached = self.body.as_ref().zip(signals);
        let targets = self.targets.as_mut().expect("targets created");
        let reuse = self.live.is_some() && budget.shadow_map > 0 && !self.painters.iter().any(|p| p.borrow().casts_shadow());
        if budget.shadow_map > 0 && ShadowView::refresh(&mut self.shadow_at, uniform.shadow, compact, reuse) {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("shadow"),
                color_attachments: &[],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.shadow_view,
                    depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Store }),
                    stencil_ops: None,
                }),
                ..Default::default()
            });
            // Use the centre of the resident 2048 map for 1024 shadows.
            // Switching this viewport requires no new textures or bindings.
            if compact {
                let side = budget.shadow_map as f32 * 0.5;
                pass.set_viewport(side * 0.5, side * 0.5, side, side, 0., 1.);
            }
            pass.set_pipeline(&self.pipelines.shadow);
            pass.set_bind_group(0, &self.shadow_group, &[]);
            let mut bound = Bound::default();
            for m in self.models.iter().filter(|m| m.visible && !m.instances().is_empty()) {
                m.draw_shadow(&mut pass, &mut bound);
            }
            for painter in &self.painters {
                painter.borrow().shadow(&mut pass);
            }
        }

        if let (Some([body, _]), Some(studio)) = (self.parked, &mut targets.studio) {
            studio.reflection.capture(&mut encoder, &self.pipelines.mirror, &self.frame_group, &self.models[body], (body, uniform));
        }
        let targets = self.targets.as_ref().expect("targets created");
        #[cfg(target_arch = "wasm32")]
        let output = self.post.as_ref().filter(|_| bloom).map_or(&view, post::Post::target);
        #[cfg(feature = "native")]
        let output = targets.scaled.as_ref().unwrap_or(&view);
        let mut blended = std::mem::take(&mut self.blended);
        if let Some(studio) = &targets.studio {
            if updated {
                self.draw_scene(&mut encoder, studio.target(), None, false, &mut blended);
            }
            studio.composite(&mut encoder, self, &view, updated);
        } else {
            self.draw_scene(&mut encoder, output, cached, !present, &mut blended);
        }
        self.blended = blended;
        #[cfg(target_arch = "wasm32")]
        if let Some(post) = self.post.as_ref().filter(|_| bloom) {
            post.draw(&mut encoder, &view);
        }
        #[cfg(feature = "native")]
        if present && targets.scaled.is_some() && targets.studio.is_none() {
            self.scaler.copy(&self.gpu.device, &mut encoder, output, &view);
        }
        if let Some(rate) = self.fps {
            self.draw_meter(&mut encoder, &view, rate);
        }
        drop(encoding);
        let _span = trace::span("submit");
        #[cfg(target_arch = "wasm32")]
        match &self.timer {
            Some(timer) => timer.submit(&self.gpu.queue, encoder),
            None => { self.gpu.queue.submit([encoder.finish()]); }
        }
        #[cfg(feature = "native")]
        self.gpu.queue.submit([encoder.finish()]);
        if present {
            self.gpu.present(frame);
        }
    }

    fn draw_scene(
        &self,
        encoder: &mut wgpu::CommandEncoder,
        output: &wgpu::TextureView,
        cached: Option<(&body::Body, body::Lamps)>,
        _warm: bool,
        blended: &mut Vec<BlendDraw>,
    ) {
        let targets = self.targets.as_ref().expect("targets created");
        let parked = self.parked.is_some();
        let recorded = self.recorded_light();
        let (color, resolve) = match &targets.msaa {
            Some(msaa) => (msaa, Some(output)),
            None => (output, None),
        };
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("scene"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: color,
                depth_slice: None,
                resolve_target: resolve,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                    // The resolved canvas is all that's kept.
                    store: if resolve.is_some() { wgpu::StoreOp::Discard } else { wgpu::StoreOp::Store },
                },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &targets.depth,
                depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Discard }),
                stencil_ops: None,
            }),
            ..Default::default()
        });
        pass.set_bind_group(0, &self.frame_group, &[]);
        let pipelines = &self.pipelines;
        let use_pipeline = |pass: &mut wgpu::RenderPass, current: &mut Option<Kind>, kind: Kind| {
            if *current != Some(kind) {
                pass.set_pipeline(pipelines.get(kind));
                *current = Some(kind);
            }
        };
        let mut current = None;
        let mut bound = Bound::default();
        let eye = self.camera.eye();
        let fast = !parked && self.live.is_some() && self.quality == Quality::Fast;
        let mut ghosts = vec![];
        for (mi, m) in self.models.iter().enumerate() {
            if !m.visible || m.instances().is_empty() || self.parked.is_some_and(|ids| !ids.contains(&mi)) {
                continue;
            }
            let saved = cached.filter(|_| self.ego == Some(mi));
            if pipelines.ghost.is_some() {
                ghosts.extend(m.ghosts().map(|copy| (m.joint(copy, 0).position().distance_squared(eye), mi, copy)));
            }
            for (pi, part) in m.parts.iter().enumerate() {
                let p = &m.materials[part.material].params;
                if super::wheels::fixed_panel(part.joint) && saved.is_some_and(|(b, _)| p.alpha == Alpha::Opaque || b.caches_glass(p)) {
                    continue;
                }
                let kind = kind_of(p, fast, recorded);
                if p.alpha == Alpha::Opaque {
                    use_pipeline(&mut pass, &mut current, kind);
                    for copies in m.solid() {
                        m.draw_part(&mut pass, &mut bound, part, copies);
                    }
                } else if p.alpha == Alpha::Batched {
                    blended.push(BlendDraw { order: p.order, distance: 0., kind, model: mi, part: pi, instances: m.copies() });
                } else {
                    for ii in m.copies() {
                        let distance = m.joint(ii, part.joint).position().distance_squared(eye);
                        blended.push(BlendDraw { order: p.order, distance, kind, model: mi, part: pi, instances: ii..ii + 1 });
                    }
                }
            }
        }
        let painters: Vec<_> = self.painters.iter().filter(|_| !parked).map(|p| p.borrow()).collect();
        for painter in &painters {
            painter.opaque(&mut pass);
        }
        // The sky after opaque geometry: depth rejects it under the scene.
        let mut drawn = false;
        for painter in &painters {
            drawn |= painter.sky(&mut pass);
        }
        if let Some(studio) = &targets.studio {
            pass.set_pipeline(&self.pipelines.studio);
            pass.set_bind_group(1, &studio.reflection.group, &[]);
            pass.draw(0..2 * (64 + 1), 0..80);
        } else if !drawn {
            pass.set_pipeline(&self.pipelines.sky);
            pass.draw(0..2 * (24 + 1), 0..32);
        }
        for painter in &painters {
            painter.ground(&mut pass);
        }
        // Resolve the cached silhouette over the real scene colour and
        // test against its depth before the remaining transparent layers.
        if let Some((body, signals)) = cached {
            body.draw(&mut pass, signals);
            pass.set_bind_group(0, &self.frame_group, &[]);
        }
        for painter in &painters {
            painter.blend(&mut pass);
        }
        drop(painters);
        #[cfg(feature = "native")]
        if _warm {
            for painter in &self.painters {
                painter.borrow_mut().warm(&mut pass);
            }
        }
        let mut current = None;
        let mut bound = Bound::default();
        // One part through every material pipeline Full draws, whichever the
        // resident models use: a sign or an obstacle can bring another.
        #[cfg(feature = "native")]
        if let Some(draw) = blended.first().filter(|_| _warm) {
            let sides = [false, true].into_iter().flat_map(|double| [Kind::Opaque { double }, Kind::Painted { double }, Kind::Blend { double }]);
            for kind in sides.chain([Kind::Sign, Kind::Footprint, Kind::Decal]) {
                use_pipeline(&mut pass, &mut current, kind);
                let m = &self.models[draw.model];
                m.draw_part(&mut pass, &mut bound, &m.parts[draw.part], draw.instances.clone());
            }
        }
        // Contact shadows first, then glass layers, each far to near.
        batch_blends(blended);
        for draw in blended.drain(..) {
            use_pipeline(&mut pass, &mut current, draw.kind);
            let m = &self.models[draw.model];
            m.draw_part(&mut pass, &mut bound, &m.parts[draw.part], draw.instances);
        }
        ghosts.sort_by(|a, b| b.0.total_cmp(&a.0));
        for (_, model, copy) in ghosts {
            let m = &self.models[model];
            for hull in [true, false] {
                for part in &m.parts {
                    let p = &m.materials[part.material].params;
                    if p.alpha != Alpha::Opaque { continue; }
                    let kind = if hull { Kind::Hull } else { Kind::Ghost { sign: p.lamp.surface == Lamp::SIGN } };
                    use_pipeline(&mut pass, &mut current, kind);
                    m.draw_part(&mut pass, &mut bound, part, copy..copy + 1);
                }
            }
        }
        for painter in self.painters.iter().filter(|_| !parked) {
            painter.borrow().overlay(&mut pass);
        }
    }

    // Draw at display resolution even when scaling. Keep the meter out
    // of the Park image so that each submission can show the current rate.
    fn draw_meter(&self, encoder: &mut wgpu::CommandEncoder, view: &wgpu::TextureView, rate: u32) {
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("meter"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store },
            })],
            ..Default::default()
        });
        let (w, h) = (self.gpu.config.width as f32, self.gpu.config.height as f32);
        // Stay inside the part of the surface QtCar shows.
        let crop = self.camera.crop();
        let unit = (h / 360.).clamp(1., 4.).min(w * crop / 100.).min(h / 16.);
        pass.set_viewport((w * (0.5 + 0.15 * crop) - 16. * unit).floor(), (h * 0.105).floor(), 32. * unit, 11. * unit, 0., 1.);
        let (fps, meter) = &*self.pipelines.meter;
        pass.set_pipeline(fps);
        pass.set_bind_group(0, meter, &[]);
        pass.draw(rate * 6..rate * 6 + 6, 0..1);
    }
}

/// The quality budget this device can honour.
fn effective(gpu: &Gpu, quality: Quality) -> Budget {
    let mut budget = quality.budget();
    if !gpu.msaa4 {
        budget.msaa = 1;
    }
    budget.max_texture = budget.max_texture.min(gpu.device.limits().max_texture_dimension_2d);
    budget
}

/// The sun's depth map; 1×1 when shadows are off (the binding must exist).
fn shadow_map(device: &wgpu::Device, size: u32) -> wgpu::TextureView {
    let size = size.max(1);
    device
        .create_texture(&wgpu::TextureDescriptor {
            label: Some("shadow"),
            size: wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: SHADOW_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
            texture_binding_view_dimension: None,
        })
        .create_view(&Default::default())
}

fn frame_group(device: &wgpu::Device, res: &Resources, buffer: &wgpu::Buffer, shadow: &wgpu::TextureView, street: &StreetLight, lift: &Lift, noise: &Noise) -> wgpu::BindGroup {
    let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
        label: Some("shadow"),
        mag_filter: wgpu::FilterMode::Linear,
        min_filter: wgpu::FilterMode::Linear,
        compare: Some(wgpu::CompareFunction::LessEqual),
        ..Default::default()
    });
    let [hills, field_sampler, bed, climb] = lift.entries();
    let [grain, grain_sampler] = noise.entries();
    device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("frame"),
        layout: &res.frame_layout,
        entries: &[
            wgpu::BindGroupEntry { binding: 0, resource: buffer.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(shadow) },
            wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(&sampler) },
            wgpu::BindGroupEntry { binding: 5, resource: wgpu::BindingResource::TextureView(&street.view) },
            wgpu::BindGroupEntry { binding: 6, resource: wgpu::BindingResource::Sampler(&street.sampler) },
            hills,
            field_sampler,
            bed,
            climb,
            grain,
            grain_sampler,
        ],
    })
}

/// A running requestAnimationFrame loop; stops when dropped.
#[cfg(target_arch = "wasm32")]
pub struct FrameLoop {
    running: Rc<std::cell::Cell<bool>>,
}

#[cfg(target_arch = "wasm32")]
impl Drop for FrameLoop {
    fn drop(&mut self) {
        self.running.set(false);
    }
}

#[cfg(target_arch = "wasm32")]
type FrameCallback = Closure<dyn FnMut(f64)>;

/// Calls `each(renderer, now)` then `renderer.tick(now)` every animation
/// frame (scene updates go in `each`; idle frames draw nothing).
#[cfg(target_arch = "wasm32")]
pub fn run(renderer: Rc<RefCell<Renderer>>, mut each: impl FnMut(&mut Renderer, f64) + 'static) -> FrameLoop {
    let running = Rc::new(std::cell::Cell::new(true));
    let alive = running.clone();
    let callback: Rc<RefCell<Option<FrameCallback>>> = Rc::new(RefCell::new(None));
    let again = callback.clone();
    *callback.borrow_mut() = Some(Closure::new(move |now: f64| {
        if !alive.get() {
            return;
        }
        if let Ok(mut r) = renderer.try_borrow_mut() {
            each(&mut r, now);
            r.tick(now);
        }
        if let (Some(window), Some(cb)) = (web_sys::window(), again.borrow().as_ref()) {
            let _ = window.request_animation_frame(cb.as_ref().unchecked_ref());
        }
    }));
    if let (Some(window), Some(cb)) = (web_sys::window(), callback.borrow().as_ref()) {
        let _ = window.request_animation_frame(cb.as_ref().unchecked_ref());
    }
    FrameLoop { running }
}
