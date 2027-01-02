//! The passes of one frame.
use super::pipelines::{kind_of, Kind};
use super::{body, studio, ModelId, Recorded, Renderer};
#[cfg(target_arch = "wasm32")]
use super::post;
use crate::render::gpu::{color_target, depth_target};
use crate::render::light::Lighting;
use crate::render::material::{Alpha, Lamp, Role};
use crate::render::model::Bound;
use crate::render::quality::{Budget, LiveLighting, Quality};
use crate::render::trace;
use crate::render::uniforms::{FrameUniform, Instance};

/// The sun pass only reads the light projection and model transforms.
/// Reuse its depth texture while the car and all shadow casters are still.
#[derive(PartialEq)]
pub(super) struct ShadowView {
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

pub(super) struct BlendDraw {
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

impl Renderer {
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
                depth_stencil_attachment: depth_target(&self.shadow_view, wgpu::StoreOp::Store),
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

    pub(super) fn render(&mut self, present_at: Option<f64>) {
        let present = present_at.is_some();
        let budget = self.draw_budget();
        let compact = self.live.is_some_and(|d| d.lighting == LiveLighting::Compact);
        let parked = self.parked.is_some();
        let mut uniform = self.frame_uniform(&budget, compact);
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
        let mut encoder = self.gpu.device.create_command_encoder(&Default::default());
        self.prepare_world(&mut encoder, &mut uniform);
        if parked { self.prepare_backdrop(&mut encoder, &mut uniform); }
        #[cfg(target_arch = "wasm32")]
        let bloom = self.prepare_post();
        let mut uploaded = uniform;
        let mut updated = true;
        if let (Some(ids), Some(now)) = (self.parked, present_at) {
            if let Some(offset) = self.samples.next(ids, uniform, now) {
                studio::Studio::jitter(&mut uploaded, offset, self.draw_size);
            } else {
                updated = false;
            }
            // Past the comparison above: it moves over the finished picture.
            uploaded.compass[2] = self.plugged.as_ref().map_or(0., |p| p.phase);
        }
        crate::render::gpu::write_buffer(&self.gpu.queue, &self.frame_buffer, 0, bytemuck::bytes_of(&uploaded));
        let span = trace::span("cull");
        for painter in &self.painters {
            painter.borrow_mut().cull(&uploaded);
        }
        drop(span);
        let encoding = trace::span("encode");
        let signals = if !parked && budget.shadow_map == 0 { self.prepare_body(&mut encoder, uniform.for_body(self.lift.grade.tilt())) } else { None };
        let cached = self.body.as_ref().zip(signals);
        let reuse = self.live.is_some() && budget.shadow_map > 0 && !self.painters().any(|p| p.borrow().casts_shadow());
        if budget.shadow_map > 0 && ShadowView::refresh(&mut self.shadow_at, uniform.shadow, compact, reuse) {
            self.draw_shadows(&mut encoder, budget.shadow_map, compact);
        }

        let targets = self.targets.as_mut().expect("targets created");
        if let (Some([body, _]), Some(studio)) = (self.parked, &mut targets.studio) {
            let charger = self.plugged.iter().flat_map(|p| &p.models);
            let solid: Vec<_> = std::iter::once(&body).chain(charger).map(|&id| &self.models[id]).collect();
            studio.reflection.capture(&mut encoder, &self.frame_group, uniform, |pass| {
                pass.set_pipeline(&self.pipelines.mirror);
                studio::draw_solid(pass, &solid, |p| !matches!(p.role, Role::Interior | Role::Ground));
            });
            if let (Some(cable), Some(plugged)) = (&mut studio.cable, &self.plugged) {
                cable.capture(&mut encoder, &self.frame_group, uniform, |pass| {
                    pass.set_pipeline(&self.pipelines.hides);
                    studio::draw_solid(pass, &solid, |_| true);
                    pass.set_pipeline(&self.pipelines.cable);
                    studio::draw_solid(pass, &[&self.models[plugged.cable]], |_| true);
                });
            }
        }
        let targets = self.targets.as_ref().expect("targets created");
        #[cfg(target_arch = "wasm32")]
        let output = self.post.as_ref().filter(|_| bloom).map_or(&view, post::Post::target);
        #[cfg(feature = "native")]
        let output = targets.scaled.as_ref().unwrap_or(&view);
        let mut blended = std::mem::take(&mut self.blended);
        if let Some(studio) = &targets.studio {
            if updated {
                self.draw_scene(&mut encoder, studio.target(&self.samples), None, false, &mut blended);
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
        let span = trace::span("submit");
        #[cfg(target_arch = "wasm32")]
        match &self.timer {
            Some(timer) => timer.submit(&self.gpu.queue, encoder),
            None => { self.gpu.queue.submit([encoder.finish()]); }
        }
        #[cfg(feature = "native")]
        self.gpu.queue.submit([encoder.finish()]);
        drop(span);
        if present {
            // On EGL this waits for the display and for a GPU that is behind.
            let _span = trace::span("present");
            self.gpu.present(frame);
        }
    }

    /// All but those the map stands in for.
    fn painters(&self) -> impl Iterator<Item = &super::PainterRef> {
        let mapped = self.mapped();
        self.painters.iter().filter(move |p| !(mapped && p.borrow().scenery()))
    }

    /// The map's own shadows, and what the scene must know of them.
    fn prepare_world(&mut self, encoder: &mut wgpu::CommandEncoder, uniform: &mut FrameUniform) {
        if self.mapped() != self.map_lamps { self.group(); }
        if !self.mapped() { return; }
        let _span = trace::span("map");
        let eye = self.camera.eye();
        let seen = crate::render::world::Seen {
            forward: self.camera.forward(),
            fov: self.camera.lens().fov_y(),
            size: [self.draw_size.0, self.draw_size.1],
            ground: self.lift.grade.at(glam::Vec2::new(eye.x, eye.z)),
            // The charging shot includes the post and cable behind the rear bumper.
            focus: self.camera.subject().map(|at| (at, if self.plugged.is_some() { 5.8 } else { 2.6 })),
            climb: self.world.as_ref().map_or(0., |w| self.lift.grade.at(glam::Vec2::new(w.path.x, w.path.y))),
        };
        let Some(world) = &mut self.world else { return };
        world.prepare(encoder, &seen, self.lift.grade.tilt(), uniform);
        let shadow = world.renderer.shadow_map();
        if *shadow != self.world_shadow { self.group(); }
        // Tiles bring their trims over some frames.
        self.dirty |= self.world.as_ref().is_some_and(|w| w.unfinished());
    }

    /// The camera, light and scenery every shader reads.
    fn frame_uniform(&self, budget: &Budget, compact: bool) -> FrameUniform {
        let parked = self.parked.is_some();
        let mut light = self.probe.map_or(self.lighting, |probe| probe.studio());
        if !self.garage && !self.sheltered() { self.weather.shade(&mut light); }
        let recorded = self.recorded.filter(|_| !parked);
        let mut uniform = if let Some(Recorded { mut day, lamps, time }) = recorded {
            if self.live.is_some() && budget.shadow_map == 0 {
                // Nothing casts a shadow: a key fixed to the car, like the
                // live look's, keeps its cached image.
                day.lighting.sun_position = Lighting::live(false).sun_position;
            }
            FrameUniform::recorded(&self.camera, &day, lamps, time, self.live.is_some(), budget, self.gpu.encode_srgb)
        } else if self.live.is_some() && !parked {
            FrameUniform::display(&self.camera, &self.live_light(), self.night, budget, self.gpu.encode_srgb)
        } else {
            FrameUniform::new(&self.camera, &light, budget, self.gpu.encode_srgb)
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
                let clear = glam::Vec3::new(0.64, 0.773, 0.875);
                let clouded = crate::render::weather::grey(clear) * 0.8;
                uniform.fog[..3].copy_from_slice(&clear.lerp(clouded, self.weather.overcast()).to_array());
            }
            let w = self.weather;
            uniform.weather = [w.cloud, w.wet, w.cover, w.mist];
            uniform.fall = [w.rain, w.snow, self.falling[0], self.falling[1]];
        }
        if recorded.is_some() {
            (uniform.street, uniform.city) = (self.street_light.placement, self.street_light.city);
        }
        if !parked {
            if self.garage {
                uniform.parking_light();
            } else {
                uniform.enclose(self.world.as_ref().filter(|_| self.mapped()).map_or(self.enclosed, |w| w.enclosed()));
            }
            uniform.hills = self.lift.placement;
            uniform.hollow = self.lift.hollow;
            uniform.grade = self.lift.grade.rows;
        }
        if self.live.is_some() && self.quality == Quality::Fast && self.gpu.encode_srgb {
            uniform.fog[3] = 2.;
        }
        if let Some([body, _]) = self.parked {
            if let Some(probe) = self.probe { probe.backdrop(&mut uniform); }
            // Cloud shadows are off in the studio. Pass the floor origin
            // and actual running/brake channels to the light pools.
            uniform.clouds[0] = self.camera.center_z();
            if let Some(car) = self.models[body].instances().first() {
                uniform.clouds[1] = f32::from(car.lamps[2]) / 255.;
                uniform.clouds[2] = f32::from(u8::from(car.lamps[3] & Instance::BRAKE != 0));
                uniform.clouds[3] = f32::from(car.lamps[3]);
            }
            uniform.to_sun[3] = 1.; // roll off softbox highlights on Fast too
            uniform.zenith[3] = 2.; // studio backdrop
        }
        uniform
    }

    /// What casts a shadow, as the sun sees it.
    fn draw_shadows(&self, encoder: &mut wgpu::CommandEncoder, size: u32, compact: bool) {
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("shadow"),
            color_attachments: &[],
            depth_stencil_attachment: depth_target(&self.shadow_view, wgpu::StoreOp::Store),
            ..Default::default()
        });
        // Use the centre of the resident 2048 map for 1024 shadows.
        // Switching this viewport requires no new textures or bindings.
        if compact {
            let side = size as f32 * 0.5;
            pass.set_viewport(side * 0.5, side * 0.5, side, side, 0., 1.);
        }
        pass.set_pipeline(&self.pipelines.shadow);
        pass.set_bind_group(0, &self.shadow_group, &[]);
        let mut bound = Bound::default();
        for m in self.models.iter().filter(|m| m.visible && !m.instances().is_empty()) {
            m.draw_shadow(&mut pass, &mut bound);
        }
        for painter in self.painters() {
            painter.borrow().shadow(&mut pass);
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
            depth_stencil_attachment: depth_target(&targets.depth, wgpu::StoreOp::Discard),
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
            if !m.visible || m.instances().is_empty() || self.parked.is_some_and(|ids| !ids.contains(&mi) && !self.plugged.as_ref().is_some_and(|p| p.shows(mi))) {
                continue;
            }
            let saved = cached.filter(|_| self.ego == Some(mi));
            if pipelines.ghost.is_some() {
                ghosts.extend(m.ghosts().map(|copy| (m.joint(copy, 0).position().distance_squared(eye), mi, copy)));
            }
            for (pi, part) in m.parts.iter().enumerate() {
                let p = &m.materials[part.material].params;
                if crate::render::wheels::fixed_panel(part.joint) && saved.is_some_and(|(b, _)| p.alpha == Alpha::Opaque || b.caches_glass(p)) {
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
        // The cars hide parts of it, and it leaves its own bind groups.
        let mapped = self.mapped();
        if let Some(world) = self.world.as_ref().filter(|_| mapped) {
            world.renderer.draw(&mut pass);
            pass.set_bind_group(0, &self.frame_group, &[]);
        }
        let painters: Vec<_> = self.painters().filter(|_| !parked).map(|p| p.borrow()).collect();
        for painter in &painters {
            painter.opaque(&mut pass);
        }
        // The sky after opaque geometry: depth rejects it under the scene.
        let mut drawn = false;
        // Covered parking uses the short-range gradient. It has no
        // landscape, so the fast road is also drawn in the opaque pass.
        if !self.garage {
            for painter in &painters {
                drawn |= painter.sky(&mut pass);
            }
            drawn |= mapped && !recorded;
        }
        if let Some(studio) = &targets.studio {
            pass.set_pipeline(&self.pipelines.studio);
            pass.set_bind_group(1, studio.backdrop.as_ref().map_or(&studio.reflection.group, |map| &map.group), &[]);
            pass.draw(0..2 * (128 + 1), 0..96);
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
        for painter in self.painters().filter(|_| !parked) {
            painter.borrow().overlay(&mut pass);
        }
    }

    // Draw at display resolution even when scaling. Keep the meter out
    // of the Park image so that each submission can show the current rate.
    fn draw_meter(&self, encoder: &mut wgpu::CommandEncoder, view: &wgpu::TextureView, rate: u32) {
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("meter"),
            color_attachments: &[Some(color_target(view, wgpu::LoadOp::Load))],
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
