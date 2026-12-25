//! Sky, lighting and explicitly selected scenery.
//! The sky never adds geometry or changes the camera. Covered-road
//! estimates only suppress optional outdoor geometry.
use super::env_gpu::Kit;
use super::env_light::{self, Conditions, Rig};
use super::env_sky::Sky;
use super::meadow::Meadow;
use super::town::{Town, TownInput};
use super::valley::{Valley, ValleyInput};
use crate::analysis::indoor::{indoor_at, Indoor};
use crate::analysis::pose::with_poses;
use crate::analysis::settlement::Settlement;
use crate::analysis::terrain::Timeline;
use crate::analysis::town::Section;
use crate::analysis::valley::Corridor;
use crate::render::camera::View;
use crate::render::frame::{Frame, SceneLayer, Toggle};
use crate::render::quality::Quality;
use crate::render::renderer::{Painter, Renderer};
use std::cell::RefCell;
use std::rc::Rc;

use super::road::EnvState;

/// The GPU half, called by the renderer inside its passes.
struct EnvPainter {
    kit: Kit,
    sky: Sky,
    town: Town,
    meadow: Meadow,
    valley: Valley,
    /// The recorded sky (heavens.rs) replaces the panorama.
    recorded: bool,
}

impl Painter for EnvPainter {
    fn casts_shadow(&self) -> bool {
        self.town.casts_shadow()
    }

    fn shadow(&self, pass: &mut wgpu::RenderPass<'_>) {
        self.town.shadow(pass);
    }

    fn opaque(&self, pass: &mut wgpu::RenderPass<'_>) {
        self.town.opaque(pass);
        self.meadow.opaque(pass);
        self.valley.opaque(pass);
    }

    fn sky(&self, pass: &mut wgpu::RenderPass<'_>) -> bool {
        !self.recorded && self.sky.draw(pass)
    }
}

/// Inputs that change what is drawn; an unchanged frame does nothing.
#[derive(Clone, Copy, PartialEq)]
struct Signature {
    time: f64,
    pose: Option<(f64, f64, f64)>,
    records: u64,
    layers: crate::render::frame::Layers,
    view: View,
    quality: Quality,
    eye: glam::Vec3,
    target: glam::Vec3,
}

#[derive(Default)]
pub struct Environment {
    painter: Option<Rc<RefCell<EnvPainter>>>,
    settlement: Settlement,
    indoor: Indoor,
    timeline: Timeline,
    corridor: Corridor,
    classified: Option<(f64, u64)>,
    last: Option<Signature>,
    /// A town plan or texture is still arriving: keep checking.
    pending: bool,
    state: EnvState,
    /// Shares `state` with the road (road.rs `EnvLink`).
    link: super::road::EnvLink,
    /// Where real buildings settled: no illustrative ones there.
    cover: super::buildings_fit::CoverLink,
}

impl Environment {
    pub fn with_cover(self, cover: super::buildings_fit::CoverLink) -> Self {
        Environment { cover, ..self }
    }

    pub fn state(&self) -> EnvState {
        self.state
    }

    /// `state` as the road reads it, updated every frame this layer runs.
    pub fn link(&self) -> super::road::EnvLink {
        self.link.clone()
    }

    /// Scenery images the browser could not decode (the Layers panel).
    pub fn missing(&self) -> Vec<&'static str> {
        self.painter.as_ref().map_or_else(Vec::new, |p| p.borrow().sky.missing.clone())
    }

    /// GPU bytes held by the environment's textures.
    pub fn texture_bytes(&self) -> u64 {
        self.painter.as_ref().map_or(0, |p| {
            let p = p.borrow();
            p.sky.texture_bytes() + p.town.texture_bytes() + p.valley.texture_bytes()
        })
    }
}

fn now_ms() -> f64 {
    web_sys::window().and_then(|w| w.performance()).map_or(0.0, |p| p.now())
}

impl SceneLayer for Environment {
    fn name(&self) -> &'static str {
        "environment"
    }

    fn status(&self, out: &mut crate::render::frame::Status) {
        out.scenery.extend(self.missing());
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        // Live shares the native pane's light rig and analytic sky. The
        // replay panoramas, town and terrain never appear in this view.
        if r.live.is_some() {
            // Replay can switch to car mode at any time: drop the scenery.
            if let Some(p) = self.painter.take() {
                r.remove_painter(&p);
                (self.last, self.pending, self.state) = (None, false, EnvState::default());
                self.link.set(None);
            }
            return;
        }
        let full = f.quality == Quality::Full;
        let painter = self
            .painter
            .get_or_insert_with(|| {
                let kit = Kit::new(r);
                let p = Rc::new(RefCell::new(EnvPainter {
                    sky: Sky::new(&kit, full),
                    town: Town::new(&kit, full),
                    meadow: Meadow::new(&kit),
                    valley: Valley::new(&kit, full),
                    recorded: false,
                    kit,
                }));
                r.add_painter(p.clone());
                p
            })
            .clone();
        painter.borrow_mut().recorded = r.recorded.is_some();
        let signature = Signature {
            time: f.time,
            pose: f.pose.map(|p| (p.east, p.north, p.heading)),
            records: f.records,
            layers: f.layers,
            view: f.view,
            quality: f.quality,
            eye: r.camera.eye(),
            target: r.camera.target(),
        };
        if self.last == Some(signature) && !self.pending {
            return;
        }
        self.last = Some(signature);
        let has = |t: Toggle| f.layers.has(t);
        let mut p = painter.borrow_mut();
        p.kit.target = r.target();
        let kit = p.kit.clone();
        let time = f.time;
        let raw = f.layers.raw_raster();
        let parking = has(Toggle::Parking);
        let scenery = has(Toggle::Scenery) && !raw && f.view != View::Overhead;
        let landscape = scenery && f.layers.landscape() && !parking;
        let grass = full && has(Toggle::Surroundings) && has(Toggle::Contours) && !raw && f.view != View::Overhead && !parking;
        let tick = (time * 4.).floor() / 4.;
        let classify = landscape || grass;
        if classify && self.classified != Some((tick, f.records)) {
            self.classified = Some((tick, f.records));
            self.settlement.update_at(f.log, tick);
            self.indoor.update_at(f.log, tick);
        }
        if classify {
            self.timeline.update_at(f.log, time);
        }
        let spans = self.indoor.spans();
        let inside = if classify { indoor_at(spans, tick) } else { 0.0 };
        let outdoors = 1.0 - inside;
        let urban = if classify { self.settlement.at_time(time) * outdoors } else { 0.0 };
        let pose = f.pose.filter(|p| p.heading.is_finite());
        let eye = r.camera.eye();

        let rig: Rig = env_light::rig(&Conditions {
            heading: pose.map_or(0.0, |p| p.heading as f32),
            height: eye.y.abs(),
            scenery,
            golden: has(Toggle::Golden),
            sunset: full && p.sky.evening_ready(),
            landscape,
            urban: urban as f32,
            full,
            east: pose.map_or(0.0, |p| p.east),
            north: pose.map_or(0.0, |p| p.north),
        });
        let fix = crate::analysis::route::route_index(&f.log.route, time).map(|i| &f.log.route[i]).filter(|g| scenery && time - g.time < 1.0);
        let mut pending = p.sky.update(&kit, &rig.sky, full, fix);

        // Town: planned per pose section, only fully outdoors.
        let section = if landscape {
            with_poses!(f.poses, route => self.corridor.update(route, time).map(|s| Section { time: s.time, end: s.end.min(time) }))
        } else {
            None
        };
        let settlement = &self.settlement;
        let urban_at = |t: f64| settlement.at_time(t);
        let sheltered = |t: f64| [-5.0, 0.0, 5.0].iter().any(|d| indoor_at(spans, t + d) > 0.0);
        let town_visible = landscape && inside == 0.0;
        let cover = self.cover.borrow();
        let (_, town_pending) = p.town.update(
            &kit,
            &TownInput {
                log: f.log,
                timeline: &self.timeline,
                section,
                pose,
                urban: &urban_at,
                sheltered: &sheltered,
                visible: town_visible,
                full,
                now_ms: now_ms(),
                cover: &cover,
            },
        );
        pending |= town_pending;
        let [field_l, field_r] = p.town.fields(time);

        // Grass blades on open verges (Full only).
        p.meadow.update(&kit, f.log, &self.timeline, pose.as_ref(), eye, r.camera.view_projection(), &r.lift.grade, urban, grass && urban < 1. && inside < 0.5);

        // Countryside beyond the scan (Full, outdoors).
        let valley_on = town_visible && full && pose.is_some();
        if let Some(sky) = p.sky.binding() {
            let sky = (sky.uniform.clone(), sky.view.clone(), sky.sampler.clone(), sky.generation);
            let EnvPainter { valley, .. } = &mut *p;
            valley.update(
                &kit,
                &ValleyInput {
                    poses: f.poses,
                    pose,
                    visible: valley_on,
                    // No farmhouses (or their baked shadows) past the middle of a town ramp.
                    farms: urban < 0.5,
                    sun: rig.sun,
                    view_proj: r.camera.view_projection(),
                    slope: r.lift.grade.reach(),
                    sky: (&sky.0, &sky.1, &sky.2, sky.3),
                    warmth: rig.sky.warmth,
                    urban: urban as f32,
                    cover: &cover,
                },
            );
        }
        let mut lighting = rig.lighting;
        lighting.valley = if valley_on { 1.0 } else { 0.0 };
        r.lighting = lighting;

        self.pending = pending;
        self.state = EnvState { urban, sides: [1.0 - field_l * outdoors, 1.0 - field_r * outdoors], landscape };
        self.link.set(Some(self.state));
        r.request_redraw();
    }
}
