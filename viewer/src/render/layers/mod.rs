//! Scene content around the recording car, one module per layer, each a
//! [`SceneLayer`] (contract in `render/frame.rs`). Register a new layer
//! with a `mod` line and an entry in [`all`]; order is update order.
//! Pure parts (placement, meshes, light rigs) compile natively for tests;
//! the native AP view uses the live road, traffic, signals, signs and obstacles.
#[cfg(any(target_arch = "wasm32", feature = "native"))]
use super::frame::SceneLayer;

// Environment (sky, light, town, countryside): env.rs.
#[cfg(target_arch = "wasm32")]
pub mod env;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod env_gpu;
pub mod env_light;
pub mod env_mesh;
#[cfg(target_arch = "wasm32")]
pub mod env_sky;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod buildings;
pub mod buildings_fit;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod buildings_gpu;
pub mod buildings_mesh;
pub mod bridges;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod bridges_gpu;
pub mod glow;
pub mod hamlet;
#[cfg(target_arch = "wasm32")]
pub mod heavens;
pub mod hillside;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod hillside_gpu;
pub mod horizon;
pub mod lamps;
#[cfg(target_arch = "wasm32")]
mod lamps_gpu;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod horizon_gpu;
pub mod meadow;
pub mod town;
pub mod valley;
// The road: surface and Fast road view (road.rs), paint, path ribbon,
// the distant road mosaic for the countryside, aerial imagery beside it.
pub mod aerial;
#[cfg(test)]
mod registration_replay;
pub mod street_map;
mod underpass;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod street_paint;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod street_details;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod aerial_gpu;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod canopy;
pub mod greenery;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod orthophoto;
#[cfg(target_arch = "wasm32")]
pub mod distant_road;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod paint;
pub mod ribbon;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod road;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod road_gpu;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub(crate) mod laid;
#[cfg(all(test, feature = "native"))]
pub(crate) use laid::Laid;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod pavement;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod road_maps;
pub mod lane_road;
pub mod road_wear;
// Road users and roadside objects (traffic.rs and neighbours), debug
// annotations and parking scans.
pub mod annotations;
#[cfg(any(test, target_arch = "wasm32"))]
mod diagnostics;
pub mod barriers;
pub mod indicators;
pub mod lettering;
pub(crate) mod live_lanes;
pub mod markings;
pub mod clearance;
pub mod obstacles;
pub mod parking;
pub mod plates;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod precipitation;
pub mod riders;
pub mod signals;
pub mod signs;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod traffic;
pub mod traffic_mesh;
pub mod traffic_models;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub(crate) mod world;

/// Fresh layers for a newly opened drive.
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub fn all() -> Vec<Box<dyn SceneLayer>> {
    let photo = orthophoto::Link::default();
    let grove = greenery::Link::default();
    let buildings = buildings::RealBuildings::default().with_photo(photo.clone()).with_grove(grove.clone());
    #[cfg(target_arch = "wasm32")]
    let env = env::Environment::default().with_cover(buildings.cover());
    let parking = parking::Parking::default();
    #[cfg(feature = "native")]
    let road = road::Road::new(Default::default(), parking.paint.clone());
    #[cfg(target_arch = "wasm32")]
    let road = road::Road::new(env.link(), parking.paint.clone());
    let signs = signs::Signs::new(parking.paint.clone());
    let aerial = aerial_gpu::Aerial::new(photo, grove.clone(), parking.paint.clone());
    let street_paint = street_paint::StreetPaint::new(parking.paint.clone());
    vec![
        // Before every layer that draws from `scenery.details`.
        Box::new(street_details::StreetDetails::default()),
        #[cfg(target_arch = "wasm32")]
        Box::new(env),
        #[cfg(target_arch = "wasm32")]
        Box::new(heavens::Heavens::default()),
        Box::new(parking),
        // Tells the road which outlines are arrows.
        Box::new(signs),
        Box::new(road),
        Box::new(buildings),
        // From the map's roads, under everything that stands on it.
        Box::new(hillside_gpu::Ground::default()),
        Box::new(aerial),
        // On the map's ground, under the recorded paint.
        Box::new(street_paint),
        Box::new(greenery::Greenery::new(grove)),
        Box::new(ribbon::Ribbon::default()),
        Box::new(traffic::Traffic::default()),
        Box::new(signals::Signals::default()),
        Box::new(obstacles::Obstacles::default()),
        Box::new(clearance::Layer::default()),
        // After the buildings, which map the kerbs.
        #[cfg(target_arch = "wasm32")]
        Box::new(lamps_gpu::StreetLamps::default()),
        // After every layer that leaves lamps for it.
        #[cfg(target_arch = "wasm32")]
        Box::new(glow::Glow::default()),
        Box::new(precipitation::Precipitation::default()),
        #[cfg(target_arch = "wasm32")]
        Box::new(annotations::Trails::default()),
        #[cfg(target_arch = "wasm32")]
        Box::new(diagnostics::gpu::Diagnostics::default()),
    ]
}

/// Equivalent to `v.round() as u8` without a round call per channel on
/// WebAssembly. The float just below 0.5 would round up on adding 0.5.
fn rounded_byte(v: f32) -> u8 {
    if v < 0.5 { 0 } else { (v + 0.5) as u8 }
}

#[test]
fn byte_rounding_matches_every_halfway_transition() {
    for half in (0..=255).map(|i| i as f32 + 0.5) {
        for v in [half.next_down(), half, half.next_up()] {
            assert_eq!(rounded_byte(v), v.round() as u8, "{v}");
        }
    }
    for v in [-1., 0., 255., f32::INFINITY, f32::NAN] {
        assert_eq!(rounded_byte(v), v.round() as u8);
    }
}
