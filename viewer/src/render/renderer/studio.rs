//! Refine only identical Park frames. Start with a centred sample for
//! motion, then add symmetric subpixel pairs on subsequent live draws.
use super::{Alpha, Bound, FrameUniform, GpuModel, ModelId, Renderer};
use crate::render::gpu::{color_target, depth_target};
use crate::render::material::Role;

const OFFSETS: [[f32; 2]; 9] = [
    [0., 0.], [-0.38, 0.17], [0.38, -0.17], [0.17, 0.38], [-0.17, -0.38],
    [-0.39, -0.28], [0.39, 0.28], [-0.26, 0.41], [0.26, -0.41],
];

#[derive(Default)]
pub(super) struct Samples {
    key: Option<([ModelId; 2], FrameUniform)>,
    count: usize,
    last_draw: Option<f64>,
    refine_at: f64,
}

impl Samples {
    pub fn invalidate(&mut self, id: ModelId) {
        if self.key.as_ref().is_some_and(|(ids, _)| ids.contains(&id)) {
            self.key = None;
        }
    }

    /// A paused canvas keeps the last presentation between samples and
    /// after convergence. Check the deadline before acquiring the surface.
    pub fn due(&mut self, now: f64) -> bool {
        // A slow refinement can trigger a resolution change and discard
        // the entire average. If a sample missed the 50 Hz deadline, space
        // out optional samples to spend at most one interval in eight.
        if let Some(last) = self.last_draw.take() {
            let elapsed = now - last;
            if elapsed > 20. {
                self.refine_at = now + (7. * elapsed).min(1000.);
            }
        }
        self.key.is_none() || (self.count < OFFSETS.len() && now >= self.refine_at)
    }

    pub fn next(&mut self, ids: [ModelId; 2], frame: FrameUniform, now: f64) -> Option<[f32; 2]> {
        let due = self.due(now);
        if self.key.as_ref() != Some(&(ids, frame)) {
            self.key = Some((ids, frame));
            self.count = 0;
        } else if !due {
            return None;
        }
        let offset = *OFFSETS.get(self.count)?;
        self.count += 1;
        self.last_draw = Some(now);
        Some(offset)
    }
}

pub(super) struct Image {
    pub view: wgpu::TextureView,
    pub group: wgpu::BindGroup,
}

/// The car mirrored in the floor.
pub(super) struct Reflection {
    pub stamp: Option<(ModelId, FrameUniform)>,
    pub color: wgpu::TextureView,
    pub depth: wgpu::TextureView,
    pub group: wgpu::BindGroup,
}

impl Reflection {
    pub fn capture(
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
            color_attachments: &[Some(color_target(&self.color, wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT)))],
            depth_stencil_attachment: depth_target(&self.depth, wgpu::StoreOp::Discard),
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

/// A separate depth buffer keeps even a wall between the eye and the
/// car behind it. Reuse the same view across all the car's subpixel samples.
pub(super) struct Backdrop {
    pub stamp: Option<FrameUniform>,
    pub size: [u32; 2],
    pub color: wgpu::TextureView,
    pub msaa: Option<wgpu::TextureView>,
    pub depth: wgpu::TextureView,
    pub group: wgpu::BindGroup,
}

impl Renderer {
    pub(crate) fn invalidate_backdrop(&mut self) {
        if let Some(studio) = self.targets.as_mut().and_then(|t| t.studio.as_mut()) {
            if let Some(map) = &mut studio.backdrop { map.stamp = None; }
        }
    }

    pub(super) fn prepare_backdrop(&mut self, encoder: &mut wgpu::CommandEncoder, frame: &mut FrameUniform) {
        let Some(studio) = self.targets.as_mut().and_then(|t| t.studio.as_mut()) else { return };
        let (Some(map), Some(world)) = (&mut studio.backdrop, &mut self.world) else { return };
        frame.scenery[1] = 1.;
        // Give the map the same sun, but keep its lamps, shadows and
        // exposure separate from the portrait and its floor lighting.
        let mut light = *frame;
        light.zenith[3] = if self.night { 1. } else { -1. };
        light.clouds = [0.; 4];
        if map.stamp == Some(light) && !world.unfinished() { return; }
        map.stamp = Some(light);
        studio.samples.key = None;
        let eye = self.camera.eye();
        let seen = crate::render::world::Seen {
            forward: self.camera.forward(),
            fov: self.camera.lens().fov_y(),
            size: map.size,
            ground: self.lift.grade.at(glam::Vec2::new(eye.x, eye.z)),
            focus: Some((glam::Vec3::new(0., 0.8, self.camera.center_z()), 2.6)),
            climb: 0.,
        };
        world.prepare(encoder, &seen, self.lift.grade.tilt(), &mut light);
        let mut color = color_target(map.msaa.as_ref().unwrap_or(&map.color), wgpu::LoadOp::Clear(wgpu::Color::BLACK));
        if map.msaa.is_some() {
            color.resolve_target = Some(&map.color);
            color.ops.store = wgpu::StoreOp::Discard;
        }
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("park surroundings"),
            color_attachments: &[Some(color)],
            depth_stencil_attachment: depth_target(&map.depth, wgpu::StoreOp::Discard),
            ..Default::default()
        });
        world.renderer.draw(&mut pass);
    }
}

pub(super) struct Studio {
    pub backdrop: Option<Backdrop>,
    pub reflection: Reflection,
    pub samples: Samples,
    pub current: Image,
    pub average: Image,
}

impl Studio {
    pub fn target(&self) -> &wgpu::TextureView {
        if self.samples.count == 1 { &self.average.view } else { &self.current.view }
    }

    // The projection changes only for the geometry draw. Keep the capture
    // key and the floor's inverse projection stable across all samples.
    pub fn jitter(frame: &mut FrameUniform, [x, y]: [f32; 2], (w, h): (u32, u32)) {
        for col in &mut frame.view_proj {
            col[0] += col[3] * (2. * x / w as f32);
            col[1] += col[3] * (2. * y / h as f32);
        }
    }

    pub fn composite(
        &self,
        encoder: &mut wgpu::CommandEncoder,
        renderer: &Renderer,
        output: &wgpu::TextureView,
        updated: bool,
    ) {
        let mut draw = |target: &wgpu::TextureView, source: &Image, weight: f64| {
            let load = if weight == 1. { wgpu::LoadOp::Clear(wgpu::Color::BLACK) } else { wgpu::LoadOp::Load };
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("studio resolve"),
                color_attachments: &[Some(color_target(target, load))],
                ..Default::default()
            });
            pass.set_bind_group(0, &renderer.frame_group, &[]);
            pass.set_bind_group(1, &source.group, &[]);
            pass.set_pipeline(&renderer.pipelines.resolve);
            pass.set_blend_constant(wgpu::Color { r: weight, g: weight, b: weight, a: weight });
            pass.draw(0..3, 0..1);
        };
        if updated && self.samples.count > 1 {
            draw(&self.average.view, &self.current, 1. / self.samples.count as f64);
        }
        draw(output, &self.average, 1.);
    }
}

#[test]
fn stationary_samples_converge_and_changes_restart_at_pixel_center() {
    use bytemuck::Zeroable;
    let mut samples = Samples::default();
    let mut frame = FrameUniform::zeroed();
    let mut center = [0.; 2];
    for i in 0..OFFSETS.len() {
        let [x, y] = samples.next([2, 3], frame, i as f64 * 16.).unwrap();
        center[0] += x;
        center[1] += y;
    }
    assert_eq!(center, [0., 0.]);
    samples.invalidate(1);
    assert_eq!(samples.next([2, 3], frame, 144.), None);
    for id in [2, 3] {
        samples.invalidate(id);
        assert_eq!(samples.next([2, 3], frame, 160.), Some([0., 0.]));
    }
    frame.view_proj[0][0] = 1.;
    assert_eq!(samples.next([2, 3], frame, 176.), Some([0., 0.]));
}

#[test]
fn paused_studio_finishes_all_samples_without_presenting_in_between() {
    use bytemuck::Zeroable;
    let mut samples = Samples::default();
    let frame = FrameUniform::zeroed();
    let mut now = 0.;
    for offset in OFFSETS {
        assert!(samples.due(now));
        assert_eq!(samples.next([1, 2], frame, now), Some(offset));
        // A 50 ms draw leaves the next seven intervals free.
        assert!(!samples.due(now + 50.));
        assert!(!samples.due(now + 399.));
        now += 400.;
    }
    assert!(!samples.due(now));
    assert!(!samples.due(now + 60000.));
    samples.invalidate(1);
    assert!(samples.due(now + 60000.));
}

#[test]
fn slow_samples_defer_only_refinement_never_model_or_camera_updates() {
    use bytemuck::Zeroable;
    let mut samples = Samples::default();
    let mut frame = FrameUniform::zeroed();
    let ids = [1, 2];
    assert_eq!(samples.next(ids, frame, 0.), Some(OFFSETS[0]));
    for ms in [90., 107., 124., 719.] {
        assert_eq!(samples.next(ids, frame, ms), None);
    }
    assert_eq!(samples.next(ids, frame, 720.), Some(OFFSETS[1]));
    samples.invalidate(1);
    assert_eq!(samples.next(ids, frame, 810.), Some(OFFSETS[0]));
    frame.camera[0] += 0.1;
    assert_eq!(samples.next(ids, frame, 900.), Some(OFFSETS[0]));
    assert_eq!(samples.next(ids, frame, 990.), None);
}
