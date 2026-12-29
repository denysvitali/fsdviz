//! Opens the map's world and keeps it around the car (render/world.rs). The
//! first layer: the others ask [`Renderer::mapped`] whether they are needed.
use crate::analysis::forecast::{current_forecast, samples};
use crate::render::camera::Lens;
use crate::render::frame::{Frame, SceneLayer, Status, Toggle};
use crate::render::quality::{Quality, SceneryDetail};
use crate::render::renderer::Renderer;
use crate::render::world::{Moment, Opening};
use glam::Vec2;
use std::sync::Arc;

#[cfg(target_arch = "wasm32")]
thread_local! {
    /// While frames are traced (`mapStatus` in web.rs).
    pub static STATUS: std::cell::RefCell<String> = const { std::cell::RefCell::new(String::new()) };
}

/// What a recording gives up when frames stay slow even with fewer
/// pixels. Keep each reduction for the rest of the replay.
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq)]
enum Detail {
    #[default]
    Full,
    Balanced,
    Low,
    Off,
}

impl Detail {
    fn quality(self) -> map_render::Quality {
        use map_render::Quality as MapQuality;
        match self {
            Self::Full => MapQuality::HIGH,
            Self::Balanced => MapQuality::BALANCED,
            Self::Low | Self::Off => MapQuality::LOW,
        }
    }
}

#[derive(Default)]
struct Patience {
    level: Detail,
    since: Option<f64>,
}

impl Patience {
    /// First lower shadow resolution and omit the close-up passes.
    const LEAN: f64 = 2500.;
    /// Out of five seconds below about 15 fps, try the last 3.5 without
    /// shadows. Recovery at either step restarts the clock.
    const PLAIN: f64 = 1500.;
    const DROP: f64 = 5000.;
    const UNUSABLE_MS: f64 = 65.;

    fn watch(&mut self, constrained: bool, passed: f64, now: f64) {
        if !constrained || self.level != Detail::Full && passed <= Self::UNUSABLE_MS {
            self.since = None;
            return;
        }
        let duration = now - *self.since.get_or_insert(now);
        match self.level {
            Detail::Full if duration >= Self::LEAN => (self.level, self.since) = (Detail::Balanced, None),
            Detail::Balanced if duration >= Self::PLAIN => self.level = Detail::Low,
            Detail::Low if duration >= Self::DROP => self.level = Detail::Off,
            _ => {}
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
    mapped: bool,
    credits: Option<Arc<str>>,
    without: Option<&'static str>,
    patience: Patience,
}

impl SceneLayer for WorldLayer {
    fn name(&self) -> &'static str {
        "map"
    }

    fn status(&self, out: &mut Status) {
        (out.loading_map, out.awaits_map, out.without_map) = (self.coming, self.awaited, self.without);
        (out.mapped, out.map_credits) = (self.mapped, self.credits.clone());
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        let now = crate::render::now_ms();
        let passed = r.world.as_ref().map_or(0., |w| w.passed());
        self.patience.watch(f.seekable && f.playing && r.mapped() && r.constrained(), passed, now);
        // Software draws the plain layers of Fast, or nothing would move. The
        // pane decides anew with every step of its budget: the map is the first
        // thing it gives up (`LiveBudget`).
        let able = f.quality == Quality::Full && if f.seekable { self.patience.level != Detail::Off } else { r.scenery_detail() == SceneryDetail::Full };
        let on = able && r.display_mode.uses_map() && f.layers.has(Toggle::RealBuildings) && !f.layers.has(Toggle::SignalsOnly) && r.parked.is_none();
        if r.world.as_ref().is_some_and(|w| !w.fits(r)) {
            (r.world, self.opening) = Default::default();
            (self.mapped, self.credits) = (false, None);
        }
        // The pane compiles everything before it shows, whatever it shows first.
        let geo = if on { r.scenery.geo(&f.log.route, f.poses, f.pose.as_ref(), f.time) } else { None };
        if r.world.is_none() && (on || cfg!(feature = "native")) {
            if let Some(world) = self.opening.poll(r, geo.as_ref().map(|g| g.car())) { r.set_world(world); }
        }
        self.coming = on && self.opening.pending();
        self.awaited = self.coming;
        self.without = if !r.display_mode.uses_map() || !Opening::possible() { None } else if f.quality != Quality::Full {
            Some("The detailed map needs a graphics card and Fast rendering off.")
        } else if self.patience.level == Detail::Off {
            Some("The detailed map was too slow here. Reload the page to try again.")
        } else { None };
        let Some(mut world) = r.world.take() else {
            self.mapped = false;
            return;
        };
        self.opening.dress(&mut world);
        world.set_quality(self.patience.level.quality());
        let astray = r.scenery.astray();
        let scene = geo.as_ref().map(|geo| Moment { geo, poses: f.poses, route: &f.log.route, pose: f.pose.filter(|p| p.heading.is_finite()), astray, lanes: &f.log.lanes, speed: f.log.speed.sample(f.time).map(|v| f64::from(*v) / 3.6), known: f.seekable && !cfg!(feature = "capture") });
        let mut changed = world.update(r, scene, now);
        // Paused, or where the map just came, nobody watches it move.
        if let Some(off) = world.off() { changed |= r.scenery.steer(off, !f.playing && f.seekable || !r.mapped_before); }
        r.mapped_before = world.shown();
        self.mapped = world.shown();
        if self.credits.is_none() {
            self.credits = world.credits().map(Arc::from);
        }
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
    // End the intermittent pressure with a recovery at 10 s.
    for t in 0..=100 { p.watch(t % 20 != 0, 100., f64::from(t) * 100.); }
    assert_eq!(p.level, Detail::Full);
    // The first frame measured at Balanced starts a new clock at 2.6 s.
    for elapsed in (0..=8000).step_by(100) {
        p.watch(true, 100., 10_100. + f64::from(elapsed));
        let expected = match elapsed {
            ..2500 => Detail::Full,
            2500..4100 => Detail::Balanced,
            4100..7600 => Detail::Low,
            _ => Detail::Off,
        };
        assert_eq!(p.level, expected, "after {elapsed} ms of sustained pressure");
    }
    p.watch(false, 16., 40_000.);
    assert_eq!(p.level, Detail::Off);
}

#[test]
fn smooth_lean_playback_keeps_detailed_map() {
    let mut p = Patience::default();
    for t in 0..600 { p.watch(true, 33., f64::from(t) * 33.); }
    assert_eq!(p.level, Detail::Balanced);
    let base = 600. * 33.;
    for i in 0..60 { p.watch(true, 80., base + f64::from(i) * 80.); }
    assert_eq!(p.level, Detail::Low);
    for i in 60..70 { p.watch(true, 80., base + f64::from(i) * 80.); }
    assert_eq!(p.level, Detail::Off);
}

#[test]
fn recovering_after_dropping_shadows_keeps_the_map() {
    let mut p = Patience::default();
    for t in 0..50 { p.watch(true, 80., f64::from(t) * 100.); }
    assert_eq!(p.level, Detail::Low);
    p.watch(true, 32., 5000.);
    for t in 51..100 { p.watch(true, 80., f64::from(t) * 100.); }
    assert_eq!(p.level, Detail::Low);
}
