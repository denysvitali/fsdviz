//! wgpu renderer (browser WebGPU/WebGL2 or native EGL): docs/viewer.md.
//!
//! Pure, natively tested: `camera` (views, orbit input, lens), `quality`
//! (Fast/Full budgets), `light` (sun rig, shadow camera), `daylight`
//! (light for a time of day), `weather` (what clouds and snow do to it), `haze` (real scenery opens the distance
//! haze), `material` (restyle rules), `glb` (GLB → vertex streams), `uniforms` (GPU structs),
//! `touch` (pointer gestures, the ease-back after them), `sight` (what hides the car),
//! `trace` (time per stage),
//! `turn` (spreads heavy work).
//! The browser and native AP pane share the GPU scene, glTF assets,
//! materials, draw passes and the ease-back. The browser also has
//! pointer input (`input`: car touch controls or orbit) and a visitor's own car model (`garage`).
pub mod camera;
pub mod daylight;
pub mod glb;
pub mod haze;
pub mod light;
pub mod material;
pub mod quality;
pub mod sight;
pub mod touch;
pub mod trace;
pub mod turn;
pub mod uniforms;
pub mod weather;
pub mod wheels;

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod assets;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod frame;
#[cfg(target_arch = "wasm32")]
pub mod garage;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod gpu;
#[cfg(target_arch = "wasm32")]
pub mod input;
// Pure parts (placement, meshes) are tested natively; GPU parts are gated inside.
pub mod layers;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod model;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod noise;
#[cfg(all(test, feature = "native"))]
pub mod ledger;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod pages;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod renderer;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod world;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod shader;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod lift;
pub mod street_light;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod texture;
#[cfg(target_arch = "wasm32")]
mod timer;

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub use gpu::Gpu;

// Browser tasks yield while fetching assets. The native path loads them
// synchronously during warm-up, before the controller switches the pane.
#[cfg(target_arch = "wasm32")]
use wasm_bindgen_futures::spawn_local;
#[cfg(feature = "native")]
fn spawn_local(task: impl std::future::Future<Output = ()>) {
    pollster::block_on(task);
}

/// Wall clock, milliseconds (smoothing that must settle while paused).
#[cfg(target_arch = "wasm32")]
pub(crate) fn now_ms() -> f64 {
    web_sys::window().and_then(|w| w.performance()).map_or(0.0, |p| p.now())
}
#[cfg(feature = "native")]
pub(crate) fn now_ms() -> f64 {
    #[cfg(test)]
    if let Some(now) = ledger::tick() { return now; }
    static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    START.get_or_init(std::time::Instant::now).elapsed().as_secs_f64() * 1000.0
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
fn warn(message: String) {
    #[cfg(target_arch = "wasm32")]
    web_sys::console::warn_1(&message.into());
    #[cfg(feature = "native")]
    eprintln!("{message}");
}

#[cfg(feature = "native")]
pub mod x11;
