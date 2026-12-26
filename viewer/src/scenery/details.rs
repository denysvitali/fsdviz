//! Street-level OSM detail around the car: single trees, lamps, crossings,
//! hedges, land use and classified roads. Browser only: it comes from the
//! Overture `base` (z13) and `transportation` (z14) archives. The AP pane
//! and tiles still loading have none, so every consumer needs a fallback.
//! Coordinates are east/north metres from the tile's centre: place them
//! with `geo.enu_to_scene(tile.center())`, like the buildings.
use super::mvt::ground::Areas;
use super::nearby::Theme;
use super::TileId;
use std::rc::Rc;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tree {
    pub at: [f32; 2],
    /// Mapped height in metres, 0 when unknown.
    pub height: f32,
    pub conifer: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crossing {
    pub at: [f32; 2],
    /// Painted bars. Otherwise only the crossing point is known.
    pub zebra: bool,
    /// Swiss zebras are yellow.
    pub yellow: bool,
    pub signals: bool,
    /// With a refuge in the middle of the road.
    pub island: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Class {
    Footway, Cycleway, Track, Service,
    /// A residential street with restricted access. Don't infer a pair
    /// of public footways or standard street lighting from houses alone.
    Restricted,
    Living, Residential, Unclassified,
    Tertiary, Secondary, Primary, Trunk, Motorway,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Road {
    pub line: Vec<[f32; 2]>,
    pub class: Class,
    /// Mapped width in metres, 0 when unknown.
    pub width: f32,
    pub oneway: bool,
    /// Slip road or ramp.
    pub link: bool,
    /// Bridge or tunnel.
    pub structure: bool,
    /// Part of a closed one-way loop around an island.
    pub roundabout: bool,
    pub unpaved: bool,
    /// Below something, on the ground: no bridge, tunnel or lower level.
    pub covered: bool,
    pub tunnel: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fence {
    Hedge,
    Wall,
    Fence,
    GuardRail,
    /// A noise barrier.
    Screen,
    /// Between the carriageways of a motorway, inferred (mvt/medians.rs).
    Median,
}

impl Fence {
    pub fn is_rail(self) -> bool {
        matches!(self, Self::GuardRail | Self::Median)
    }
}

#[derive(Clone, Debug, Default)]
pub struct Details {
    pub trees: Vec<Tree>,
    pub lamps: Vec<[f32; 2]>,
    pub crossings: Vec<Crossing>,
    pub barriers: Vec<(Fence, Vec<[f32; 2]>)>,
    pub roads: Vec<Road>,
    /// Land use and water, in metres like everything here. Broad areas first.
    pub land: Areas,
}

impl Details {
    pub fn is_empty(&self) -> bool {
        self.trees.is_empty() && self.lamps.is_empty() && self.crossings.is_empty() && self.barriers.is_empty() && self.roads.is_empty() && self.land.patches.is_empty()
    }
}

/// Decoded tiles near the car, nearest first. `revision` changes with them.
#[derive(Default)]
pub struct Nearby {
    pub tiles: Vec<(TileId, Rc<Details>)>,
    /// Every loaded tile whole, in tile units, also far along the road. None
    /// where there is no data.
    pub whole: Vec<(Theme, TileId, Option<Rc<Details>>)>,
    /// Changes with `whole`.
    pub loaded: u64,
    /// Whether `whole` will hold what is still missing.
    pub coming: bool,
    pub revision: u64,
    /// Changes with what is loaded, but not when the same tiles are cut
    /// anew about the car.
    pub content: u64,
    /// The tiles at the car are still being fetched or decoded.
    pub pending: bool,
    pub canopy: super::canopy::Canopies,
}
