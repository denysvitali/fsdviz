//! Native background when the controller offers no tile service. Keep
//! user settings intact and only substitute a map for this rendered frame.
use crate::render::quality::SceneryDetail;
use crate::scenery::{nearby::Theme, tile::mercator, Scenery, TileId};
use crate::ui::layers::{DisplayMode, Layer, Layers};

pub(super) fn layers(
    requested: Layers,
    detail: SceneryDetail,
    scenery: &mut Scenery,
    position: impl FnOnce(&mut Scenery) -> Option<(f64, f64)>,
) -> Layers {
    if scenery.online() || detail == SceneryDetail::Off || requested.mode() != DisplayMode::Satellite
        || !requested.has(Layer::RealBuildings) || scenery.details.whole.is_empty()
    {
        return requested;
    }
    let Some((lat, lon)) = position(scenery) else { return requested };
    let here = TileId::containing(lat, lon, 14);
    let (x, y) = mercator(lat, lon, 14);
    let uv = [(x - f64::from(here.x)) as f32, (y - f64::from(here.y)) as f32];
    // A nearby or indexed tile may be outside the actual survey. Use the
    // same successfully decoded tile as Plan::regional, in whole-tile units.
    let covered = scenery.details.whole.iter().any(|(theme, tile, data)| {
        if *theme != Theme::Region || *tile != here { return false; }
        let Some(region) = data.as_ref().and_then(|d| d.regional.as_ref()) else { return false };
        let [lo, hi] = region.bounds;
        region.buildings.is_some() && (0..2).all(|i| (lo[i]..hi[i]).contains(&uv[i]))
    });
    if covered { requested.show(DisplayMode::Map) } else { requested }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenery::{details::Details, region::Region, wire::Pipe, Google, Limits};
    use std::rc::Rc;

    const TILE: TileId = TileId { z: 14, x: 8580, y: 5736 };

    fn install(scenery: &mut Scenery) {
        let region = Region { bounds: [[0.25; 2], [0.75; 2]], buildings: Some(Default::default()), ..Default::default() };
        let data = Details { regional: Some(region), ..Default::default() };
        scenery.details.whole.push((Theme::Region, TILE, Some(Rc::new(data))));
    }

    #[test]
    fn uses_only_the_loaded_part_of_an_offline_tile() {
        let requested = Layers::default();
        let mut scenery = Scenery::offline();
        let at = |s: &mut Scenery, u, v| layers(requested, SceneryDetail::Near, s, |_| Some(TILE.lat_lon(u, v)));
        assert_eq!(at(&mut scenery, 0.5, 0.5), requested);
        install(&mut scenery);
        assert_eq!(at(&mut scenery, 0.25, 0.5), requested.show(DisplayMode::Map));
        assert_eq!(at(&mut scenery, 0.5, 0.75), requested);
        assert_eq!(at(&mut scenery, 1.5, 0.5), requested);
        assert_eq!(layers(requested, SceneryDetail::Full, &mut scenery, |_| None), requested);
        scenery.details.whole[0].2 = None;
        assert_eq!(at(&mut scenery, 0.5, 0.5), requested);
    }

    #[test]
    fn never_overrides_controller_modes_or_disabled_scenery() {
        let (pipe, _, _) = Pipe::new(Google::Off);
        let mut online = Scenery::new(Box::new(pipe), Limits::NATIVE);
        let mut offline = Scenery::offline();
        install(&mut online);
        install(&mut offline);
        let unchanged = |layers: Layers, level, scene: &mut Scenery| {
            assert_eq!(super::layers(layers, level, scene, |_| panic!("unnecessary registration")), layers);
        };
        let requested = Layers::default();
        unchanged(requested, SceneryDetail::Full, &mut online);
        unchanged(requested, SceneryDetail::Off, &mut offline);
        unchanged(requested.with(Layer::RealBuildings, false), SceneryDetail::Full, &mut offline);
        for mode in [DisplayMode::Signals, DisplayMode::Hybrid, DisplayMode::Map] {
            unchanged(requested.show(mode), SceneryDetail::Full, &mut offline);
        }
    }
}
