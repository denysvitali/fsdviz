//! Map tiles for viewers: which to draw, loading, checking and caching them
//! (docs/maps.md). Draws nothing itself.
//!
//! Each frame the renderer calls [`Map::update`], frees `evicted`, uploads
//! `ready` (at once or over some frames, telling [`Map::uploaded`]) and draws
//! `draw`. What a ready tile is, [`Build`] decides: whatever takes long belongs
//! there, on a thread or in a Web Worker.
mod decode;
#[cfg(any(test, feature = "fixture"))]
pub mod fixture;
mod eye;
mod load;
mod map;
mod node;
#[cfg(not(target_arch = "wasm32"))]
mod pool;
mod remote;
pub mod source;
#[cfg(test)]
mod tests;
mod tile;

pub use decode::{clock, Build, Decoder};
pub use map::{Budget, Map, Select, Selection, State, Stats, View};
#[cfg(not(target_arch = "wasm32"))]
pub use source::Folder;
#[cfg(target_arch = "wasm32")]
pub use source::Http;
pub use remote::{answer, Wire};
pub use source::{Fetched, MapSource, Memory, RequestId};
pub use tile::Tile;
