//! FSDLOG v2 reading: framing and checksums, LZ4 blocks, UISV FlatBuffers,
//! and message decoding into the compact [`Log`] (API: `model`).
pub mod ape;
pub mod archive;
pub mod block;
pub mod decode;
pub mod details;
pub mod fields;
pub mod frame;
pub mod health;
pub mod lz4;
pub mod map;
pub mod model;
pub mod table;

pub use decode::LogBuilder;
pub use details::{Details, Inspection, Value};
pub use map::{MapEdge, MapMatch, MapRoad};
pub use model::*;

#[cfg(test)]
pub(crate) mod parity;
