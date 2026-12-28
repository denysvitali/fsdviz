//! Opens the map's world and keeps it around the car (render/world.rs). The
//! first layer: the others ask [`Renderer::mapped`] whether they are needed.
use crate::render::camera::Lens;
use crate::render::frame::{Frame, SceneLayer, Toggle};
use crate::render::quality::SceneryDetail;
use crate::render::renderer::Renderer;
use crate::render::world::Opening;

#[cfg(target_arch = "wasm32")]
thread_local! {
    /// While frames are traced (`mapStatus` in web.rs).
    pub static STATUS: std::cell::RefCell<String> = const { std::cell::RefCell::new(String::new()) };
}

#[derive(Default)]
pub struct WorldLayer {
    opening: Opening,
}

impl SceneLayer for WorldLayer {
    fn name(&self) -> &'static str {
        "map"
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        let on = r.display_mode.uses_map() && f.layers.has(Toggle::RealBuildings) && !f.layers.has(Toggle::SignalsOnly) && r.parked.is_none();
        // The first thing a slow car gives up (`LiveBudget`): the layers it
        // stands in for cost less.
        let on = on && r.live.is_none_or(|d| d.replay || r.scenery_detail() == SceneryDetail::Full);
        if r.world.as_ref().is_some_and(|w| !w.fits(r)) { (r.world, self.opening) = Default::default(); }
        if r.world.is_none() && on {
            if let Some(world) = self.opening.poll(r) { r.set_world(world); }
        }
        let Some(mut world) = r.world.take() else { return };
        let geo = if on { r.scenery.geo(&f.log.route, f.poses, f.pose.as_ref(), f.time) } else { None };
        let mut changed = world.update(r, geo.as_ref(), crate::render::now_ms());
        if let (Some(geo), Some(pose)) = (&geo, f.pose.as_ref().filter(|p| p.heading.is_finite())) {
            changed |= world.watch(r, geo, f.log, f.time, pose);
        }
        #[cfg(target_arch = "wasm32")]
        STATUS.with_borrow_mut(|s| if crate::render::trace::on() { *s = world.status(); });
        changed |= r.camera.see(if world.shown() { Lens::HILLS } else { Lens::FAR });
        r.world = Some(world);
        if changed { r.request_redraw(); }
    }
}
