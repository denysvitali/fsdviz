//! What the compiler's stages hand to each other (docs/maps.md). Stages take
//! data and return data. Only map-ingest and map-builder touch files.
//!
//! ```text
//! map-ingest       providers  -> Inputs            tagged features, terrain, photo
//! map-roads        Inputs     -> Roads, Ground     topology, widths, decks, levels
//! map-markings     + photo    -> Vec<Paint>        measured, else local rules
//! map-environment  Inputs     -> Environment       buildings, trees, land, props
//! map-builder      all        -> tiles             draping, levels of detail, storage
//! ```
//!
//! A unit of work is one z14 tile. Inputs reach [`MARGIN`] beyond it, and no
//! stage may let anything farther away change its result inside. That is what
//! makes tiles independent of the region they were built with.
pub mod fixture;
pub mod frame;
pub mod geom;
pub mod ground;
pub mod inputs;
pub mod world;

pub use frame::{Frame, P};
pub use geom::{Polygon, Shape};
pub use ground::{Cut, Ground};
pub use inputs::{Country, Feature, Geometry, Inputs, Photo, Sheet, Tags, Terrain};
pub use map_format::proto::{Evidence, Front, Marking, Material, Model, Roof, Structure};
pub use world::*;

/// How far inputs reach beyond a unit, metres.
pub const MARGIN: f64 = 250.;
/// A sidewalk above the road, metres.
pub const RAISED: f64 = 0.12;
/// Clear height inside a tunnel, and what covers it at least.
pub const INSIDE: f64 = 5.2;
pub const COVER: f64 = 0.6;
