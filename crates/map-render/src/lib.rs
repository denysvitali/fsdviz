//! Draws map tiles (docs/maps.md). Knows nothing of files or windows: hand
//! [`MapRenderer`] a device, decoded [`Pictures`], tiles and a [`View`].
//!
//! Everything is placed relative to the eye in f64 before it becomes f32.
//! The axes at the eye are x east, y up, z south.
mod batch;
mod facade;
mod grass;
mod host;
mod lamps;
mod light;
mod models;
mod pack;
mod pipelines;
mod post;
mod renderer;
mod sectors;
mod shadow;
mod texture;
mod trim;
mod view;
mod water;
pub use map_format::wire;

#[cfg(feature = "inspector")]
pub use renderer::{Debug, Segment};
pub use host::{Depth, Host, HostViews, Stripe};
pub use lamps::{Kind, Light as Lamp};
pub use light::Light;
pub use pack::Packed;
pub use pipelines::DEPTH;
pub use post::Post;
pub use texture::{Picture, Pictures, Ready, PICTURES};
pub use renderer::{MapRenderer, Quality, Stats, Target};
pub use view::{Pose, View};

/// What the renderer needs of a device: no more than WebGL2 has. Only sizes
/// grow to what the adapter allows.
pub fn limits(adapter: wgpu::Limits) -> wgpu::Limits {
    wgpu::Limits::downlevel_webgl2_defaults().using_resolution(adapter)
}
