//! Live AP pane and Leptos UI (docs/viewer.md).
//!
//! Pure and natively tested: `model` (the [`model::Drive`] view-model over
//! the streaming log and drive-level analysis), `layers`, `timeline`,
//! `car` (camera picker, car mode state), `chrome` (car mode's auto-hiding overlays), `openings`, `routemap`, `forecast`, `alignment`, `format` and `icons`. Browser only: `view`.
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
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
mod live;
pub mod model;
#[cfg(any(test, target_arch = "wasm32"))]
mod openings;
pub mod routemap;
pub mod timeline;

#[cfg(target_arch = "wasm32")]
mod view;
#[cfg(target_arch = "wasm32")]
pub use view::{Api, App, Remote};

#[cfg(feature = "native")]
#[path = "view/scene.rs"]
mod scene;
#[cfg(feature = "native")]
pub mod native;
