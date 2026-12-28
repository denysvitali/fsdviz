//! Opens the map's world and keeps it around the car (render/world.rs). The
//! first layer: the others ask [`Renderer::mapped`] whether they are needed.
use crate::analysis::forecast::{current_forecast, samples};
use crate::render::camera::Lens;
use crate::render::frame::{Frame, SceneLayer, Status, Toggle};
use crate::render::quality::{Quality, SceneryDetail};
use crate::render::renderer::Renderer;
use crate::render::world::{Moment, Opening};
use glam::Vec2;

#[cfg(target_arch = "wasm32")]
thread_local! {
    /// While frames are traced (`mapStatus` in web.rs).
    pub static STATUS: std::cell::RefCell<String> = const { std::cell::RefCell::new(String::new()) };
}

/// What a recording gives up where frames stay slow even with fewer pixels. It
/// never takes it back: a world that comes and goes is worse.
#[derive(Default)]
struct Patience {
    /// 0 for everything, 1 for a leaner map, 2 for none.
    level: u8,
    since: Option<f64>,
}

impl Patience {
    /// Milliseconds of slow frames before the next step.
    const SLOW: f64 = 2500.;

    fn watch(&mut self, slow: bool, now: f64) {
        self.since = if slow { self.since.or(Some(now)) } else { None };
        if self.since.is_some_and(|s| now - s >= Self::SLOW) {
            (self.level, self.since) = ((self.level + 1).min(2), None);
        }
    }
}

/// The planned path 40 m on, or where it ends before, in the scene. A path too
/// short to be hidden doesn't count.
fn planned(f: &Frame) -> Option<Vec2> {
    let (_, plan) = current_forecast(f.log, f.time)?;
    let path = samples(plan);
    let p = path.iter().find(|p| p.meters >= 40.).or(path.last()).filter(|p| p.meters > 8.)?;
    Some(Vec2::new(p.x as f32, p.z as f32))
}

#[derive(Default)]
pub struct WorldLayer {
    opening: Opening,
    /// The map covers the car and isn't all there yet.
    coming: bool,
    /// And doesn't show yet.
    awaited: bool,
    without: Option<&'static str>,
    patience: Patience,
}

impl SceneLayer for WorldLayer {
    fn name(&self) -> &'static str {
        "map"
    }

    fn status(&self, out: &mut Status) {
        (out.loading_map, out.awaits_map, out.without_map) = (self.coming, self.awaited, self.without);
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        let now = crate::render::now_ms();
        self.patience.watch(f.seekable && f.playing && r.mapped() && r.constrained(), now);
        // Software draws the plain layers of Fast, or nothing would move. The
        // pane decides anew with every step of its budget: the map is the first
        // thing it gives up (`LiveBudget`).
        let able = f.quality == Quality::Full && if f.seekable { self.patience.level < 2 } else { r.scenery_detail() == SceneryDetail::Full };
        let on = able && r.display_mode.uses_map() && f.layers.has(Toggle::RealBuildings) && !f.layers.has(Toggle::SignalsOnly) && r.parked.is_none();
        if r.world.as_ref().is_some_and(|w| !w.fits(r)) { (r.world, self.opening) = Default::default(); }
        // The pane compiles everything before it shows, whatever it shows first.
        let geo = if on { r.scenery.geo(&f.log.route, f.poses, f.pose.as_ref(), f.time) } else { None };
        if r.world.is_none() && (on || cfg!(feature = "native")) {
            if let Some(world) = self.opening.poll(r, geo.as_ref().map(|g| g.car())) { r.set_world(world); }
        }
        self.coming = on && self.opening.pending();
        self.awaited = self.coming;
        self.without = if !r.display_mode.uses_map() || !Opening::possible() { None } else if f.quality != Quality::Full {
            Some("The detailed map needs a graphics card and Fast rendering off.")
        } else if self.patience.level > 1 {
            Some("The detailed map was too slow here. Reload the page to try again.")
        } else { None };
        let Some(mut world) = r.world.take() else { return };
        self.opening.dress(&mut world);
        world.lean(self.patience.level > 0);
        let astray = r.scenery.astray();
        let scene = geo.as_ref().map(|geo| Moment { geo, poses: f.poses, route: &f.log.route, pose: f.pose.filter(|p| p.heading.is_finite()), astray, lanes: &f.log.lanes, speed: f.log.speed.sample(f.time).map(|v| f64::from(*v) / 3.6), known: f.seekable && !cfg!(feature = "capture") });
        let mut changed = world.update(r, scene, now);
        // Paused, or where the map just came, nobody watches it move.
        if let Some(off) = world.off() { changed |= r.scenery.steer(off, !f.playing && f.seekable || !r.mapped_before); }
        r.mapped_before = world.shown();
        if let (Some(geo), Some(pose)) = (&geo, f.pose.as_ref().filter(|p| p.heading.is_finite())) {
            changed |= world.watch(r, geo, f.log, f.time, pose);
        }
        changed |= world.heads(planned(f), !f.playing);
        #[cfg(target_arch = "wasm32")]
        STATUS.with_borrow_mut(|s| if crate::render::trace::on() { *s = world.status(); });
        changed |= r.camera.see(if world.shown() { Lens::HILLS } else { Lens::FAR });
        if on && world.ends() { self.without = Some("The detailed map ends here."); }
        self.coming = on && world.busy();
        self.awaited = self.coming && !world.shown();
        r.world = Some(world);
        if changed { r.request_redraw(); }
    }
}

#[test]
fn only_lasting_slowness_costs_detail() {
    let mut p = Patience::default();
    for t in 0..100 { p.watch(t % 20 != 0, f64::from(t) * 100.); }
    assert_eq!(p.level, 0);
    for t in 100..130 { p.watch(true, f64::from(t) * 100.); }
    assert_eq!(p.level, 1);
    for t in 130..300 { p.watch(true, f64::from(t) * 100.); }
    p.watch(false, 40_000.);
    assert_eq!(p.level, 2);
}
