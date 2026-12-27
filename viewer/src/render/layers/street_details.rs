//! Keeps `scenery.details` current for the layers that draw trees, lamps,
//! crossings and classified roads on the dashboard and browser maps.
use crate::render::frame::{Frame, SceneLayer, Toggle};
use crate::render::quality::{Quality, SceneryDetail};
use crate::render::renderer::Renderer;
use crate::scenery::nearby::{Loader, Theme};
use crate::scenery::{regional, TileId, TileKind, TileState};
#[cfg(target_arch = "wasm32")]
use crate::scenery::Source;
use crate::ui::layers::DisplayMode;

#[derive(Default)]
pub struct StreetDetails {
    loader: Loader,
}

impl SceneLayer for StreetDetails {
    fn name(&self) -> &'static str {
        "street details"
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        let mode = f.layers.render_mode();
        let on = f.layers.has(Toggle::RealBuildings) && mode != DisplayMode::Signals
            && r.scenery_detail() != SceneryDetail::Off && r.parked.is_none();
        let general = on && crate::render::quality::BROWSER_DETAIL && f.quality == Quality::Full && mode.uses_map()
            && r.scenery.online();
        r.scenery.details.coming = general;
        if !on {
            r.scenery.details.pending = false;
            if !r.scenery.details.whole.is_empty() {
                r.scenery.details.whole.clear();
                r.scenery.details.loaded += 1;
            }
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
        self.loader.regions(!general);
        // Regional geometry is also a source of streets and buildings.
        // It works even when the network is unavailable.
        let tile = TileId::containing(car.0, car.1, 14);
        if general && regional::path(tile).is_none() && r.scenery.tile(TileKind::Buildings, tile).1 == TileState::Pending {
            r.scenery.details.pending = true;
            return;
        }
        // Only a recording knows its road, and only the map lays it.
        let road = if r.display_mode.uses_map() && !f.live_edge { crate::scenery::course(&f.log.route, f.time) } else { vec![] };
        let mut details = std::mem::take(&mut r.scenery.details);
        let old = (details.revision, details.loaded, details.pending);
        // A paused phone can take hundreds of milliseconds per GPU
        // frame. Decode available layers together while there is time.
        let busy = loop {
            let more = self.loader.update(car, &road, &mut details, |theme, id| {
                if theme == Theme::Region { return regional::tile(&mut r.scenery, id); }
                #[cfg(target_arch = "wasm32")]
                {
                    let source = match theme {
                        Theme::Roads => Source::OvertureRoads,
                        Theme::Base => Source::OvertureBase,
                        Theme::Surfaces => Source::Surfaces,
                        Theme::Region => unreachable!(),
                    };
                    r.scenery.optional(source, id)
                }
                #[cfg(not(target_arch = "wasm32"))]
                TileState::Missing
            });
            if !more || f.live_edge || !r.turn.more(crate::render::now_ms()) { break more; }
        };
        #[cfg(not(target_arch = "wasm32"))]
        let waiting = false;
        #[cfg(target_arch = "wasm32")]
        let waiting = general && details.canopy.update(car, &road, crate::render::now_ms(), |id| r.scenery.optional(Source::Canopy, id))
            || self.loader.loading();
        let changed = (details.revision, details.loaded, details.pending) != old;
        r.scenery.details = details;
        if changed { r.turn.take(); }
        if busy || changed || waiting { r.request_redraw(); }
    }
}
