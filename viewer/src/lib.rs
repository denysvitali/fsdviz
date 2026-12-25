//! FSD replay viewer (docs/viewer.md).
//!
//! `log` and `analysis` are pure and tested natively (`cargo test`), as is
//! `render`'s math (cameras, lighting, GLB parsing) and `ui`'s view-model and
//! layout math. The native AP pane and browser share the GPU renderer.
//! Only the browser builds `web` and the Leptos components.
pub mod analysis;
pub mod log;
mod protobuf;
pub mod render;
pub mod scenery;
pub mod ui;
#[cfg(any(test, target_arch = "wasm32"))]
mod wasm_math;
#[cfg(target_arch = "wasm32")]
mod web;
