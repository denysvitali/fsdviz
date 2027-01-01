//! Refine only identical Park frames. Start with a centred sample for
//! motion, then add symmetric subpixel pairs on subsequent live draws.
use super::{Alpha, Bound, FrameUniform, GpuModel, ModelId, Plugged, Renderer};
use crate::render::gpu::{color_target, depth_target};
use crate::render::material::MaterialParams;
use glam::{Mat4, Vec2, Vec3};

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
    /// The last draw was of a new picture.
    pub fresh: bool,
    /// When the picture began to change, and when it last did, in ms.
    changed: Option<[f64; 2]>,
}

impl Samples {
    /// A pause this long ends a motion.
    const PAUSE: f64 = 500.;

    pub fn invalidate(&mut self) {
        self.key = None;
    }

    /// The same picture again, in textures of another size.
    pub fn restart(&mut self) {
        self.count = 0;
    }

    /// A drag or a door keeps the picture changing. One more map tile or a
    /// turn of the light does not.
    pub fn moving(&self, now: f64) -> bool {
        self.changed.is_some_and(|[first, last]| last - first > 100. && now - last < Self::PAUSE)
    }

    /// A paused canvas keeps the last presentation between samples and
    /// after convergence. Check the deadline before acquiring the surface.
    pub fn due(&mut self, now: f64) -> bool {
        // The current in a cable and the screen around us keep moving. If a
        // sample missed the 50 Hz deadline, space out the optional ones to
        // spend at most one interval in eight.
        if let Some(last) = self.last_draw.take() {
            let elapsed = now - last;
            if elapsed > 20. {
                self.refine_at = now + (7. * elapsed).min(1000.);
            }
        }
        self.key.is_none() || self.count == 0 || (self.count < OFFSETS.len() && now >= self.refine_at)
    }

    pub fn next(&mut self, ids: [ModelId; 2], frame: FrameUniform, now: f64) -> Option<[f32; 2]> {
        let due = self.due(now);
        if self.key.as_ref() != Some(&(ids, frame)) {
            self.key = Some((ids, frame));
            self.count = 0;
            let first = self.changed.filter(|[_, last]| now - last < Self::PAUSE).map_or(now, |[first, _]| first);
            self.changed = Some([first, now]);
        }
        self.fresh = self.count == 0;
        if !due && !self.fresh {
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

/// A small picture of its own, drawn again only when the view or a model
/// changes.
pub(super) struct Sketch {
    pub stamp: Option<FrameUniform>,
    pub color: wgpu::TextureView,
    pub depth: wgpu::TextureView,
    pub group: wgpu::BindGroup,
}

impl Sketch {
    pub fn capture(
        &mut self,
        encoder: &mut wgpu::CommandEncoder,
        frame: &wgpu::BindGroup,
        stamp: FrameUniform,
        draw: impl FnOnce(&mut wgpu::RenderPass),
    ) {
        if self.stamp.replace(stamp) == Some(stamp) {
            return;
        }
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("studio sketch"),
            color_attachments: &[Some(color_target(&self.color, wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT)))],
            depth_stencil_attachment: depth_target(&self.depth, wgpu::StoreOp::Discard),
            ..Default::default()
        });
        pass.set_bind_group(0, frame, &[]);
        draw(&mut pass);
    }
}

/// The opaque parts of `models` whose material passes `keep`.
pub(super) fn draw_solid(pass: &mut wgpu::RenderPass, models: &[&GpuModel], keep: impl Fn(&MaterialParams) -> bool) {
    let mut bound = Bound::default();
    for m in models.iter().filter(|m| !m.instances().is_empty()) {
        for part in &m.parts {
            let p = &m.materials[part.material].params;
            if p.alpha == Alpha::Opaque && keep(p) {
                m.draw_part(pass, &mut bound, part, m.copies());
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
        self.samples.invalidate();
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
    /// The car mirrored in the floor.
    pub reflection: Sketch,
    /// Where the charging cable shows.
    pub cable: Option<Sketch>,
    pub current: Image,
    pub average: Image,
}

impl Studio {
    /// A model changed.
    pub fn invalidate(&mut self) {
        self.reflection.stamp = None;
        if let Some(cable) = &mut self.cable { cable.stamp = None; }
    }

    pub fn target(&self, samples: &Samples) -> &wgpu::TextureView {
        if samples.count == 1 { &self.average.view } else { &self.current.view }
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
        let samples = renderer.samples.count;
        if updated && samples > 1 {
            self.copy(encoder, renderer, &self.average.view, &self.current, 1. / samples as f64);
        }
        let mut pass = self.copy(encoder, renderer, output, &self.average, 1.);
        let (Some(cable), Some(plugged)) = (&self.cable, &renderer.plugged) else { return };
        let size = Vec2::new(renderer.gpu.config.width as f32, renderer.gpu.config.height as f32);
        let Some([x, y, w, h]) = plugged.window(renderer.camera.view_projection(), size) else { return };
        pass.set_scissor_rect(x, y, w, h);
        pass.set_bind_group(1, &cable.group, &[]);
        pass.set_pipeline(&renderer.pipelines.current);
        pass.draw(0..3, 0..1);
        // In GL it would also cut the copy to the screen.
        pass.set_scissor_rect(0, 0, size.x as u32, size.y as u32);
    }

    fn copy<'e>(
        &self,
        encoder: &'e mut wgpu::CommandEncoder,
        renderer: &Renderer,
        target: &wgpu::TextureView,
        source: &Image,
        weight: f64,
    ) -> wgpu::RenderPass<'e> {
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
        pass
    }
}

impl Plugged {
    /// The pixels the cable can cover with its glow: x, y, width and height.
    /// None while it is out of the picture.
    fn window(&self, view: Mat4, size: Vec2) -> Option<[u32; 4]> {
        let mut lo = Vec2::INFINITY;
        let mut hi = Vec2::NEG_INFINITY;
        for i in 0..8 {
            let corner = Vec3::from_array(std::array::from_fn(|axis| self.reach[i >> axis & 1][axis]));
            let clip = view * corner.extend(1.);
            // Beside the eye, a corner could be anywhere.
            if clip.w < 0.1 { return Some([0, 0, size.x as u32, size.y as u32]); }
            let at = Vec2::new(0.5 + 0.5 * clip.x / clip.w, 0.5 - 0.5 * clip.y / clip.w) * size;
            (lo, hi) = (lo.min(at), hi.max(at));
        }
        let glow = Vec2::splat(0.03 * size.y);
        let pixel = |p: Vec2| p.clamp(Vec2::ZERO, size).to_array().map(|v| v as u32);
        let ([x, y], [right, bottom]) = (pixel(lo - glow), pixel(hi + glow));
        (right > x && bottom > y).then(|| [x, y, right - x, bottom - y])
    }
}

#[test]
fn the_glow_stays_within_the_picture() {
    let plugged = Plugged { models: vec![], cable: 0, reach: [Vec3::new(-0.5, -0.5, -1.), Vec3::new(0.5, 0.5, 1.)], phase: 0. };
    let size = Vec2::new(200., 100.);
    let at = |eye: Vec3, aim: Vec3| {
        let lens = glam::camera::rh::proj::directx::perspective(0.8, 2., 0.1, 100.);
        plugged.window(lens * glam::camera::rh::view::look_at_mat4(eye, aim, Vec3::Y), size)
    };
    let [x, y, w, h] = at(Vec3::Z * 10., Vec3::ZERO).unwrap();
    assert!(x > 70 && y > 20 && w < 60 && h < 60);
    assert!((99..=101).contains(&(x + w / 2)) && (49..=51).contains(&(y + h / 2)));
    // Cut off at the edge, from within the box, and looking away.
    let [x, _, w, _] = at(Vec3::Z * 10., Vec3::X * 8.).unwrap();
    assert!(x == 0 && w < 60);
    assert_eq!(at(Vec3::ZERO, Vec3::X), Some([0, 0, 200, 100]));
    assert_eq!(at(Vec3::Z * 10., Vec3::new(40., 0., 0.)), None);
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
    assert_eq!(samples.next([2, 3], frame, 144.), None);
    samples.invalidate();
    assert_eq!(samples.next([2, 3], frame, 160.), Some([0., 0.]));
    frame.view_proj[0][0] = 1.;
    assert_eq!(samples.next([2, 3], frame, 176.), Some([0., 0.]));
}

#[test]
fn only_a_lasting_change_is_motion_and_another_size_is_none() {
    use bytemuck::Zeroable;
    let mut samples = Samples::default();
    let mut frame = FrameUniform::zeroed();
    let mut draw = |samples: &mut Samples, now: f64, turn: f32| {
        frame.camera[0] += turn;
        samples.next([1, 2], frame, now);
        (samples.fresh, samples.moving(now))
    };
    assert_eq!(draw(&mut samples, 0., 0.), (true, false));
    assert_eq!(draw(&mut samples, 16., 0.), (false, false));
    samples.restart();
    assert_eq!(draw(&mut samples, 32., 0.), (true, false));
    // A single tile, then a drag.
    assert_eq!(draw(&mut samples, 1000., 1.), (true, false));
    for i in 0..10 { draw(&mut samples, 2000. + f64::from(i) * 16., 1.); }
    assert_eq!(draw(&mut samples, 2160., 1.), (true, true));
    // A finger that rests for a moment.
    for i in 0..OFFSETS.len() { draw(&mut samples, 2170. + i as f64 * 16., 0.); }
    assert_eq!(draw(&mut samples, 2400., 0.), (false, true));
    samples.restart();
    assert_eq!(draw(&mut samples, 2700., 0.), (true, false));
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
    samples.invalidate();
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
    samples.invalidate();
    assert_eq!(samples.next(ids, frame, 810.), Some(OFFSETS[0]));
    frame.camera[0] += 0.1;
    assert_eq!(samples.next(ids, frame, 900.), Some(OFFSETS[0]));
    assert_eq!(samples.next(ids, frame, 990.), None);
}
