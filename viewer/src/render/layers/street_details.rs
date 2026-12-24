//! Keeps `scenery.details` current for the layers that draw trees, lamps,
//! crossings and classified roads on the browser's 3D map.
use crate::render::frame::{Frame, SceneLayer, Toggle};
use crate::render::quality::{Quality, SceneryDetail};
use crate::render::renderer::Renderer;
use crate::scenery::nearby::{Loader, Theme};
use crate::scenery::{Source, TileId, TileKind, TileState};

#[derive(Default)]
pub struct StreetDetails {
    loader: Loader,
}

impl SceneLayer for StreetDetails {
    fn name(&self) -> &'static str {
        "street details"
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        let on = crate::render::quality::BROWSER_DETAIL && f.quality == Quality::Full && f.layers.has(Toggle::RealBuildings) && f.layers.render_mode().uses_map()
            && r.scenery_detail() != SceneryDetail::Off && r.parked.is_none();
        r.scenery.details.coming = on;
        if !on {
            r.scenery.details.pending = false;
            // Keep the decoded tiles: slow frames can switch this briefly.
            if !r.scenery.details.tiles.is_empty() {
                r.scenery.details.tiles.clear();
                r.scenery.details.revision += 1;
            }
            return;
        }
        let pose = f.pose.filter(|p| p.heading.is_finite());
        let Some(geo) = r.scenery.geo(&f.log.route, f.poses, pose.as_ref(), f.time) else { return };
        let car = geo.car();
        // The streets come first.
        if r.scenery.tile(TileKind::Buildings, TileId::containing(car.0, car.1, 14)).1 == TileState::Pending {
            r.scenery.details.pending = true;
            return;
        }
        // Only a recording knows its road, and only the map lays it.
        let road = if r.display_mode.uses_map() && !f.live_edge { crate::scenery::course(&f.log.route, f.time) } else { vec![] };
        let mut details = std::mem::take(&mut r.scenery.details);
        let old = (details.revision, details.loaded, details.pending);
        // A paused phone can take hundreds of milliseconds per GPU
        // frame. Decode available layers together within a CPU budget.
        let until = crate::render::now_ms() + 8.;
        let busy = loop {
            let more = self.loader.update(car, &road, &mut details, |theme, id| {
                let source = match theme {
                    Theme::Roads => Source::OvertureRoads,
                    Theme::Base => Source::OvertureBase,
                };
                r.scenery.optional(source, id)
            });
            if !more || f.playing && !r.scenery.snap().acquiring() || crate::render::now_ms() >= until { break more; }
        };
        let changed = (details.revision, details.loaded, details.pending) != old;
        r.scenery.details = details;
        if busy || changed { r.request_redraw(); }
    }
}
