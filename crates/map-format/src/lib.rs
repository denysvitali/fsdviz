//! What the compiler writes and every viewer reads (docs/maps.md). Builds for
//! WebAssembly and the car: no GIS, no I/O.
pub mod geo;
pub mod object;
pub mod pack;
pub mod mesh;
pub mod wire;

/// Generated from proto/fsdviz/map/v1/map.proto.
#[allow(clippy::all)]
pub mod proto {
    include!(concat!(env!("OUT_DIR"), "/fsdviz.map.v1.rs"));
}

pub use geo::TileId;
pub use prost::Message;

/// The version this reader understands (`Snapshot.format`).
pub const FORMAT: u32 = 1;

/// Levels with render tiles, coarse to fine.
pub const LEVELS: [u8; 3] = [12, 14, 16];
/// The level of semantic and debug tiles, and the compiler's unit of work.
pub const UNIT: u8 = 14;
/// One `TileIndex` covers a tile of this level.
pub const SHARD: u8 = 10;
/// Units along the edge of a semantic tile.
pub const SEMANTIC_EXTENT: f64 = (1 << 18) as f64;
/// Units along the edge of a render tile.
pub const RENDER_EXTENT: f64 = (1 << 16) as f64;
