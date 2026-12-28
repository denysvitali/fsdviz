//! Walking, driving and flying through the map: "FSDViz — Explore Map" in a
//! browser, with the `inspector` feature the Map Inspector, and `map-shot`
//! without a window. Drawing is map-render's, loading map-runtime's.
pub mod camera;
pub mod ground;
#[cfg(feature = "inspector")]
pub mod inspect;
pub mod piece;
pub mod pictures;
pub mod place;
pub mod roads;
pub mod scene;
pub mod town;
#[cfg(target_arch = "wasm32")]
mod web;

/// What a store shows by default.
pub const CHANNEL: &str = "rolling";
