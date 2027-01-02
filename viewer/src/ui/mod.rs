//! Live AP pane and Leptos UI (docs/viewer.md).
//!
//! Pure and natively tested: `model` (the [`model::Drive`] view-model over
//! the streaming log and drive-level analysis), `layers`, `timeline`, `pacing` (frame rate and graphics),
//! `car` (camera picker, car mode state), `chrome` (car mode's auto-hiding overlays), `openings`, `lights`, `routemap`, `forecast`, `alignment`, `format` and `icons`. Browser only: `view`.
pub mod alignment;
#[cfg(any(test, target_arch = "wasm32"))]
mod car;
#[cfg(any(test, target_arch = "wasm32"))]
mod chrome;
pub mod events;
pub mod forecast;
pub mod format;
pub mod icons;
pub mod layers;
pub mod lights;
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
mod live;
pub mod model;
#[cfg(any(test, target_arch = "wasm32"))]
mod openings;
pub mod pacing;
pub mod routemap;
pub mod timeline;

#[cfg(target_arch = "wasm32")]
mod view;
#[cfg(target_arch = "wasm32")]
pub use view::{Api, App, Remote};

#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod scene;
#[cfg(feature = "native")]
pub mod native;

/// Only the standalone website opts into packet exploration.
#[cfg(target_arch = "wasm32")]
#[derive(Clone, Copy)]
pub(crate) struct Explorer(pub bool);

#[cfg(all(feature = "native", feature = "capture"))]
pub mod audit;
