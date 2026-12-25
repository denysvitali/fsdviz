//! In Live Follow, cache the static body separately from moving wheels.
//! Without sun shadows, render just the car's projected bounds
//! at twice the panel resolution, resolving colour and depth on the GPU.
use super::{frame_group, Alpha, Gpu, Renderer, DEPTH};
use crate::render::material::{MaterialParams, Role};
use crate::render::model::Bound;
use crate::render::uniforms::{FrameUniform, Instance};
use glam::{Mat4, Vec2, Vec3};
use crate::render::gpu::filled_buffer;

pub(super) struct Body {
    capture: [wgpu::RenderPipeline; 2],
    glass: Option<wgpu::RenderPipeline>,
    pipeline: wgpu::RenderPipeline,
    stamp: Option<(FrameUniform, Instance, (u32, u32))>,
    images: [Option<wgpu::BindGroup>; 2],
}

// Colour, lit colour and depth at four samples per panel pixel.
const MAX_PIXELS: u32 = (12 * 1024 * 1024) / (3 * 4 * 4);

#[derive(Clone, Copy)]
pub(super) struct Lamps {
    turns: u32,
    brake: usize,
}

impl Lamps {
    // Remove only the cached phases from the key. The actual instance
    // buffer still holds the reported lamps for the capture pass.
    fn split(key: &mut Instance) -> Self {
        let [left, right, running, rear] = key.lamps;
        // Reverse stays in the key: it changes rarely, so recapture.
        key.lamps = [0, 0, running, rear & Instance::REVERSE];
        Self {
            turns: u32::from(left != 0) | (u32::from(right != 0) << 1),
            brake: usize::from(rear & Instance::BRAKE != 0),
        }
    }
}

impl Body {
    pub fn new(gpu: &Gpu, capture: [wgpu::RenderPipeline; 2], glass: Option<wgpu::RenderPipeline>, samples: u32) -> Self {
        let shader = gpu.device.create_shader_module(wgpu::include_wgsl!("../shaders/body.wgsl"));
        let pipeline = crate::render::gpu::render_pipeline(&gpu.device, &wgpu::RenderPipelineDescriptor {
            label: Some("static body"),
            layout: None,
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: None,
                compilation_options: Default::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: None,
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: gpu.view_format,
                    blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleStrip,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState { count: samples, ..Default::default() },
            multiview_mask: None,
            cache: None,
        });
        Self { capture, glass, pipeline, stamp: None, images: [None, None] }
    }

    pub fn invalidate(&mut self) {
        self.stamp = None;
        self.images = [None, None];
    }

    pub fn caches_glass(&self, p: &MaterialParams) -> bool {
        self.glass.is_some() && p.role == Role::Glass && p.alpha == Alpha::Blend && !p.double_sided
    }

    pub fn draw(&self, pass: &mut wgpu::RenderPass, signals: Lamps) {
        let group = self.images[signals.brake].as_ref().expect("body prepared");
        pass.set_pipeline(&self.pipeline);
        pass.set_bind_group(0, group, &[]);
        // Four procedural quads (off, left, right, hazards). Selecting
        // a quad switches lamps without an upload or a new render pass.
        let first = signals.turns * 4;
        pass.draw(first..first + 4, 0..1);
    }
}

impl Renderer {
    pub(super) fn prepare_body(&mut self, encoder: &mut wgpu::CommandEncoder, mut frame: FrameUniform) -> Option<Lamps> {
        let body = self.body.as_mut()?;
        let model = &self.models[self.ego?];
        // Capture closed panels with the shell. Draw directly while any hinge
        // is open.
        let panels = model.instances().get(crate::render::wheels::FIRST_PANEL..)?;
        if panels.iter().any(|p| p.model != model.instances()[0].model) { return None; }
        let mut instance = *model.instances().first().filter(|_| model.visible)?;
        let signals = Lamps::split(&mut instance);
        // A change in internal resolution doesn't move the camera. Keep
        // the same high-resolution image even during a quality probe.
        let (width, height, dpr) = self.css;
        let detail = self.live?;
        let ratio = detail.ratio(width, height, dpr) / detail.scale;
        let size = ((width * ratio).round().max(1.) as u32, (height * ratio).round().max(1.) as u32);
        let stamp = (frame, instance, size);
        if body.stamp != Some(stamp) {
            // While the camera or the body moves an image lasts for a frame:
            // draw directly, and capture once they hold.
            body.stamp = Some(stamp);
            body.images = [None, None];
            return None;
        } else if body.images[signals.brake].is_some() {
            return Some(signals);
        }
        let view = Mat4::from_cols_array_2d(&frame.view_proj);
        let clip = view * crate::render::lift::Grade::tilted(frame.grade) * Mat4::from_cols_array_2d(&instance.model);
        let rect = bounds(clip, model.min, model.max, size);
        let [_, _, w, h] = rect;
        // Bound the three cached attachments to 12 MiB. A zoomed-in browser
        // camera can always fall back to drawing the mesh directly.
        if w == 0 || h == 0 || w > 1024 || h > 1024 || w * h > MAX_PIXELS {
            return None;
        }
        // Keep each state only after observing it. A large crop can
        // evict the other state but never exceed the same memory budget.
        if w * h > MAX_PIXELS / 2 {
            body.images[1 - signals.brake] = None;
        }
        let device = &self.gpu.device;
        let texture = |label, format, usage| {
            device.create_texture(&wgpu::TextureDescriptor {
                label: Some(label),
                size: wgpu::Extent3d { width: w * 2, height: h * 2, depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT | usage,
                view_formats: &[],
                texture_binding_view_dimension: None,
            }).create_view(&Default::default())
        };
        let color = texture("body", self.gpu.view_format, wgpu::TextureUsages::TEXTURE_BINDING);
        let depth = texture("body depth", wgpu::TextureFormat::R32Uint, wgpu::TextureUsages::TEXTURE_BINDING);
        let lit = texture("body signals", self.gpu.view_format, wgpu::TextureUsages::TEXTURE_BINDING);
        let test = texture("body depth test", DEPTH, wgpu::TextureUsages::empty());
        frame.view_proj = (crop(size, rect) * view).to_cols_array_2d();
        let buffer = filled_buffer(device, &self.gpu.queue, "body projection", bytemuck::bytes_of(&frame), wgpu::BufferUsages::UNIFORM);
        let frame = frame_group(device, &self.res, &buffer, &self.shadow_view, &self.street_light, &self.lift, &self.noise);
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("cache body"),
            color_attachments: &[&color, &depth, &lit].map(|view| Some(wgpu::RenderPassColorAttachment {
                view,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT), store: wgpu::StoreOp::Store },
            })),
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &test,
                depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Discard }),
                stencil_ops: None,
            }),
            ..Default::default()
        });
        pass.set_bind_group(0, &frame, &[]);
        let mut glass = Vec::new();
        let mut bound = Bound::default();
        for part in &model.parts {
            let p = &model.materials[part.material].params;
            if !crate::render::wheels::fixed_panel(part.joint) {
                continue;
            }
            if p.alpha == Alpha::Opaque {
                pass.set_pipeline(&body.capture[usize::from(p.double_sided)]);
                model.draw_part(&mut pass, &mut bound, part, model.copies());
            } else if body.caches_glass(p) {
                glass.push((p.order, part));
            }
        }
        // Keep the normal cabin, window and lens ordering. WebGL devices
        // without separate attachment blending draw glass in the scene.
        if let Some(pipeline) = &body.glass {
            pass.set_pipeline(pipeline);
            glass.sort_by_key(|&(order, _)| order);
            for (_, part) in glass {
                model.draw_part(&mut pass, &mut bound, part, model.copies());
            }
        }
        drop(pass);
        let quad = filled_buffer(device, &self.gpu.queue, "body rectangle", bytemuck::bytes_of(&quad(size, rect)), wgpu::BufferUsages::UNIFORM);
        let group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("body image"),
            layout: &body.pipeline.get_bind_group_layout(0),
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&color) },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(&depth) },
                wgpu::BindGroupEntry { binding: 2, resource: quad.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(&lit) },
            ],
        });
        body.images[signals.brake] = Some(group);
        Some(signals)
    }
}

#[test]
fn cached_body_keeps_running_lights_and_selects_all_brake_and_turn_phases() {
    for running in [true, false] {
        for turns in 0..4 {
            for (brake, reverse) in [(false, false), (true, false), (false, true), (true, true)] {
                let base = Instance::new(Mat4::IDENTITY);
                let mut key = base.with_lamps([turns & 1 != 0, turns & 2 != 0], running, brake).with_reverse(reverse);
                let lamps = Lamps::split(&mut key);
                assert_eq!((lamps.turns, lamps.brake), (turns, usize::from(brake)));
                assert_eq!(key, base.with_lamps([false; 2], running, false).with_reverse(reverse));
            }
        }
    }
}

// Subpixel screen coordinates keep the image aligned with moving parts
// even on GLES, where an integer viewport would round the scaled edges.
fn quad((width, height): (u32, u32), [x, y, w, h]: [u32; 4]) -> [f32; 4] {
    let (dx, dy) = (2. / width as f32, -2. / height as f32);
    [x as f32 * dx - 1., y as f32 * dy + 1., w as f32 * dx, h as f32 * dy]
}

// Expand this pixel rectangle to the clip volume, leaving Z and W
// untouched so a cached depth can be tested against the live scene.
fn crop((width, height): (u32, u32), [x, y, w, h]: [u32; 4]) -> Mat4 {
    let (width, height, x, y, w, h) = (width as f32, height as f32, x as f32, y as f32, w as f32, h as f32);
    Mat4::from_translation(Vec3::new((width - 2. * x - w) / w, (2. * y + h - height) / h, 0.))
        * Mat4::from_scale(Vec3::new(width / w, height / h, 1.))
}

// Only sample the rectangle occupied by the car, with a pixel of margin.
fn bounds(clip: Mat4, min: Vec3, max: Vec3, (w, h): (u32, u32)) -> [u32; 4] {
    let size = Vec2::new(w as f32, h as f32);
    let (mut lo, mut hi) = (size, Vec2::ZERO);
    for x in [min.x, max.x] {
        for y in [min.y, max.y] {
            for z in [min.z, max.z] {
                let p = clip.project_point3(Vec3::new(x, y, z));
                let xy = (Vec2::new(p.x, -p.y) + 1.) * 0.5 * size;
                lo = lo.min(xy);
                hi = hi.max(xy);
            }
        }
    }
    if !lo.max(Vec2::ZERO).cmplt(hi.min(size)).all() {
        return [0; 4];
    }
    let lo = (lo.floor() - 1.).max(Vec2::ZERO);
    let hi = (hi.ceil() + 1.).min(size);
    [lo.x as u32, lo.y as u32, (hi.x - lo.x) as u32, (hi.y - lo.y) as u32]
}

#[test]
fn body_rect_includes_edges_and_stays_inside_the_target() {
    let min = Vec3::new(-0.5, -0.5, 0.);
    let max = Vec3::new(0.5, 0.5, 1.);
    assert_eq!(bounds(Mat4::IDENTITY, min, max, (740, 1100)), [184, 274, 372, 552]);
    let corner = Mat4::from_translation(Vec3::new(-1., 1., 0.));
    assert_eq!(bounds(corner, min, max, (740, 1100)), [0, 0, 186, 276]);
    let outside = Mat4::from_translation(Vec3::new(3., 0., 0.));
    assert_eq!(bounds(outside, min, max, (740, 1100))[2], 0);
}

#[test]
fn projected_crop_keeps_depth_and_screen_alignment() {
    let clip = crop((740, 1100), [213, 584, 261, 144]);
    let [left, top, width, height] = quad((740, 1100), [213, 584, 261, 144]);
    for (x, y, u, v) in [(213., 584., -1., 1.), (474., 728., 1., -1.), (343.5, 656., 0., 0.)] {
        let p = Vec3::new(x / 370. - 1., 1. - y / 550., 0.941);
        assert!(clip.project_point3(p).abs_diff_eq(Vec3::new(u, v, p.z), 1e-6));
        assert!((p.x - (left + width * (u + 1.) * 0.5)).abs() < 1e-6);
        assert!((p.y - (top + height * (1. - v) * 0.5)).abs() < 1e-6);
    }
}
