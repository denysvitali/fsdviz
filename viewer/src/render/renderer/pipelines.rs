//! The pipelines the models and the backgrounds draw with, one per kind of
//! material.
use super::{Budget, Gpu, OnDemand, Resources, DEPTH};
use crate::render::gpu::{depth_test, linear, pipeline_layout, render_pipeline, triangles};
use crate::render::material::{Alpha, Lamp, MaterialParams};
use crate::render::model::vertex_layouts;
use crate::render::quality::BROWSER_DETAIL;
use std::rc::Rc;

pub(super) const SHADOW_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth16Unorm;

/// How anything draws into the sun's depth map.
pub fn shadow_depth() -> wgpu::DepthStencilState {
    wgpu::DepthStencilState { bias: wgpu::DepthBiasState { constant: 2, slope_scale: 2.0, clamp: 0.0 }, ..depth_test(SHADOW_FORMAT, true) }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Kind {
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
    /// What hides the charging cable, and the cable: how far along it is.
    Hides,
    Cable,
    /// A copy that fades: its depth first, then its colour wherever that is
    /// the nearest, so it shows the scene behind it and none of its inside.
    Hull,
    Ghost { sign: bool },
}

/// How a material is drawn. `fast` is the live look's cheap shading.
pub(super) fn kind_of(p: &MaterialParams, fast: bool, recorded: bool) -> Kind {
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

pub(super) struct Pipelines {
    opaque: [Pipeline; 2],
    painted: [Pipeline; 2],
    recorded: Option<[Pipeline; 2]>,
    matte: [Pipeline; 2],
    blend: [Pipeline; 2],
    decal: Pipeline,
    pub mirror: Pipeline,
    pub hides: Pipeline,
    pub cable: Pipeline,
    pub current: Pipeline,
    pub studio: Pipeline,
    shell: Pipeline,
    sign: Pipeline,
    footprint: Pipeline,
    pub sky: Pipeline,
    pub meter: OnDemand<(wgpu::RenderPipeline, wgpu::BindGroup)>,
    pub resolve: Pipeline,
    pub shadow: Pipeline,
    /// Hull, body and sign. Only a replay fades anything, so the car's pane
    /// doesn't spend its start on them.
    pub ghost: Option<[Pipeline; 3]>,
}

impl Pipelines {
    pub fn model(gpu: &Gpu, res: &Resources, shader: &wgpu::ShaderModule, samples: u32, cache: bool)
        -> impl Fn(Kind) -> wgpu::RenderPipeline + use<>
    {
        let (device, shader, view_format) = (gpu.device.clone(), shader.clone(), gpu.view_format);
        let scene_layout = pipeline_layout(&device, "scene", &[Some(&res.frame_layout), Some(&res.material_layout), Some(&res.instance_layout)]);
        let premultiplied = wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING;
        move |kind: Kind| {
            let (double, blend) = match kind {
                Kind::Opaque { double } | Kind::Painted { double } | Kind::Recorded { double } | Kind::Matte { double } => (double, None),
                Kind::Shell | Kind::Sign | Kind::Mirror | Kind::Cable => (false, None),
                Kind::Blend { double } => (double, Some(premultiplied)),
                Kind::Decal | Kind::Footprint | Kind::Ghost { .. } => (true, Some(premultiplied)),
                Kind::Hull | Kind::Hides => (true, None),
            };
            let mut targets = vec![Some(wgpu::ColorTargetState {
                format: if matches!(kind, Kind::Mirror | Kind::Hides | Kind::Cable) { wgpu::TextureFormat::Rgba8Unorm } else { view_format },
                blend,
                write_mask: if matches!(kind, Kind::Hull | Kind::Hides) { wgpu::ColorWrites::empty() } else { wgpu::ColorWrites::ALL },
            })];
            if cache {
                targets.push(Some(wgpu::TextureFormat::R32Uint.into()));
                targets.push(targets[0].clone());
            }
            let vertex = match kind {
                Kind::Footprint => "vs_footprint",
                Kind::Shell => "vs_shell",
                Kind::Mirror => "vs_mirror",
                _ => "vs_main",
            };
            let fragment = match (cache, kind) {
                (true, Kind::Blend { .. }) => "fs_body_glass",
                (true, _) => "fs_body",
                (false, Kind::Painted { .. }) => "fs_painted",
                (false, Kind::Recorded { .. }) => "fs_recorded",
                (false, Kind::Mirror) => "fs_mirror",
                (false, Kind::Decal) => "fs_decal",
                (false, Kind::Shell) => "fs_shell",
                (false, Kind::Sign | Kind::Ghost { sign: true }) => "fs_sign",
                (false, Kind::Hull | Kind::Hides) => "fs_shadow",
                (false, Kind::Cable) => "fs_cable",
                (false, Kind::Matte { .. }) => "fs_matte",
                (false, Kind::Footprint) => "fs_footprint",
                (false, _) => "fs_main",
            };
            render_pipeline(&device, &wgpu::RenderPipelineDescriptor {
                primitive: wgpu::PrimitiveState {
                    front_face: if kind == Kind::Mirror { wgpu::FrontFace::Cw } else { wgpu::FrontFace::Ccw },
                    cull_mode: (!double).then_some(wgpu::Face::Back),
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    bias: match kind {
                        Kind::Decal | Kind::Footprint => wgpu::DepthBiasState { constant: -4, slope_scale: -2.0, clamp: 0.0 },
                        // Two pipelines may round the same vertex differently.
                        Kind::Hull | Kind::Hides => wgpu::DepthBiasState { constant: 2, slope_scale: 1.0, clamp: 0.0 },
                        _ => Default::default(),
                    },
                    ..depth_test(DEPTH, blend.is_none())
                }),
                multisample: wgpu::MultisampleState { count: samples, ..Default::default() },
                ..triangles("scene", Some(&scene_layout), &shader, [vertex, fragment], &vertex_layouts(false), &targets)
            })
        }
    }

    pub fn new(gpu: &Gpu, res: &Resources, shader: &wgpu::ShaderModule, budget: Budget) -> Pipelines {
        let samples = budget.msaa;
        let device = &gpu.device;
        let frame_layout = pipeline_layout(device, "frame", &[Some(&res.frame_layout)]);
        // Group 1 is the material's.
        let uniform_layout = pipeline_layout(device, "shadow", &[Some(&res.uniform_layout), None, Some(&res.instance_layout)]);
        let studio_layout = pipeline_layout(device, "studio", &[Some(&res.frame_layout), Some(&res.material_layout)]);
        let (own, module, format) = (device.clone(), shader.clone(), gpu.view_format);
        let screen = Rc::new(move |label, vertex, fragment, blend, layout: Option<&wgpu::PipelineLayout>, overlay: bool| render_pipeline(&own, &wgpu::RenderPipelineDescriptor {
            // Backgrounds instance one strip per grid row. The meter
            // and the resolve pass supply independent triangles.
            primitive: wgpu::PrimitiveState {
                topology: if overlay { wgpu::PrimitiveTopology::TriangleList } else { wgpu::PrimitiveTopology::TriangleStrip },
                ..Default::default()
            },
            depth_stencil: (!overlay).then_some(depth_test(DEPTH, false)),
            multisample: wgpu::MultisampleState { count: if overlay { 1 } else { samples }, ..Default::default() },
            ..triangles(label, layout, &module, [vertex, fragment], &[], &[Some(wgpu::ColorTargetState { format, blend, write_mask: wgpu::ColorWrites::ALL })])
        }));
        let (own, module) = (device.clone(), shader.clone());
        // Both faces cast: car bodies are not all closed meshes.
        let shadow = OnDemand::new(move || render_pipeline(&own, &wgpu::RenderPipelineDescriptor {
            depth_stencil: Some(shadow_depth()),
            ..triangles("shadow", Some(&uniform_layout), &module, ["vs_shadow", "fs_fading_shadow"], &vertex_layouts(true), &[])
        }));
        let model = Rc::new(Self::model(gpu, res, shader, samples, false));
        let scene = |kind| {
            let model = model.clone();
            OnDemand::new(move || model(kind))
        };
        let sides = |kind: fn(bool) -> Kind| [false, true].map(|double| scene(kind(double)));
        let filter = device.create_sampler(&linear("meter"));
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
        let sketched = Rc::new(Self::model(gpu, res, shader, 1, false));
        let sketch = |kind| {
            let sketched = sketched.clone();
            OnDemand::new(move || sketched(kind))
        };
        Pipelines {
            resolve: flat("resolve", "vs_sky", "fs_resolve",
                Some(wgpu::BlendState { color: average, alpha: wgpu::BlendComponent::REPLACE }), &studio_layout, true),
            painted: sides(|double| Kind::Painted { double }),
            recorded: BROWSER_DETAIL.then(|| sides(|double| Kind::Recorded { double })),
            opaque: sides(|double| Kind::Opaque { double }),
            matte: sides(|double| Kind::Matte { double }),
            blend: sides(|double| Kind::Blend { double }),
            decal: scene(Kind::Decal),
            mirror: sketch(Kind::Mirror),
            hides: sketch(Kind::Hides),
            cable: sketch(Kind::Cable),
            current: flat("current", "vs_sky", "fs_current", Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING), &studio_layout, true),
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
    pub fn prepare<'a>(&self, materials: impl Iterator<Item = &'a MaterialParams>, fast: bool, recorded: bool) {
        for p in materials { let _: &wgpu::RenderPipeline = self.get(kind_of(p, fast, recorded)); }
        for ghost in self.ghost.iter().flatten() { let _: &wgpu::RenderPipeline = ghost; }
    }

    pub fn get(&self, kind: Kind) -> &wgpu::RenderPipeline {
        match kind {
            Kind::Painted { double } => &self.painted[usize::from(double)],
            Kind::Recorded { double } => &self.recorded.as_ref().expect("recorded light")[usize::from(double)],
            Kind::Opaque { double } => &self.opaque[usize::from(double)],
            Kind::Matte { double } => &self.matte[usize::from(double)],
            Kind::Blend { double } => &self.blend[usize::from(double)],
            Kind::Decal => &self.decal,
            Kind::Mirror => &self.mirror,
            Kind::Hides => &self.hides,
            Kind::Cable => &self.cable,
            Kind::Shell => &self.shell,
            Kind::Sign => &self.sign,
            Kind::Footprint => &self.footprint,
            Kind::Hull => &self.ghost.as_ref().expect("replay")[0],
            Kind::Ghost { sign } => &self.ghost.as_ref().expect("replay")[1 + usize::from(sign)],
        }
    }
}
