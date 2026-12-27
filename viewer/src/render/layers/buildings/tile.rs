//! A tile of buildings, from its bytes to its walls.
use crate::render::layers::buildings_fit::{Affine2, TileFit};
use crate::render::layers::buildings_mesh::Plan;
#[cfg(target_arch = "wasm32")]
use crate::render::quality::Quality;
use crate::scenery::{details::Details, TileId};
use std::rc::Rc;

/// A regional plan can already be visible while OpenFreeMap is pending.
#[derive(Clone, Copy, PartialEq)]
pub enum Base {
    Waiting,
    Decoding,
    Finished,
}

pub enum Data {
    Waiting,
    // Keep the displayed plan readable while the native worker fits a
    // newly arrived survey. The browser replaces it in a single frame.
    #[cfg(feature = "native")]
    Planned(std::sync::Arc<Plan>),
    #[cfg(not(feature = "native"))]
    Planned(Box<Plan>),
    /// Missing tile, or nothing decodable.
    Empty,
}

pub struct Tile {
    pub id: TileId,
    pub base: Base,
    /// Keep the whole survey when the moving details window leaves this tile.
    pub regional: Option<Rc<Details>>,
    pub data: Data,
    #[cfg(target_arch = "wasm32")]
    pub detail: Detail,
    pub fit: TileFit,
    pub raised: crate::render::layers::hillside::Raised,
    pub to_local: Option<Affine2>,
}

impl Tile {
    /// A failed refresh must not displace a good survey. The same whole
    /// tile can be cut hundreds of times while driving through it.
    pub fn remember(&mut self, incoming: &Rc<Details>) -> bool {
        let Some(region) = &incoming.regional else { return false };
        if region.buildings.is_none() || self.regional.as_ref().is_some_and(|held| Rc::ptr_eq(held, incoming)) {
            return false;
        }
        self.regional = Some(incoming.clone());
        #[cfg(target_arch = "wasm32")]
        if region.bounds == [[0., 0.], [1., 1.]] {
            self.detail = Detail::Settled;
        } else if matches!(self.detail, Detail::Awaited(_)) {
            // Don't wait on Overture before showing the corrected blocks.
            self.detail = Detail::Late(crate::render::now_ms());
        }
        true
    }

    #[cfg(not(feature = "native"))]
    pub fn take_plan(&mut self) -> Option<Plan> {
        match std::mem::replace(&mut self.data, Data::Waiting) {
            Data::Planned(plan) => Some(*plan),
            _ => None,
        }
    }

    /// Apply the same coverage rule to an arriving survey, an asynchronous
    /// basemap decode and a late browser detail upgrade.
    #[cfg(not(feature = "native"))]
    pub fn combine(&self, base: Option<Plan>) -> Option<Plan> {
        match &self.regional {
            Some(details) => Plan::regional(self.id, base, details),
            None => base,
        }
    }
}

/// Where a tile stands with its Overture buildings.
#[cfg(any(test, target_arch = "wasm32"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Detail {
    /// Not drawn yet, waiting for them since this time, ms.
    Awaited(Option<f64>),
    /// Drawn without them since this time, ms.
    Late(f64),
    Settled,
}

/// How long a tile waits for its Overture buildings before it is drawn
/// without them.
#[cfg(target_arch = "wasm32")]
pub const PATIENCE_MS: f64 = 3000.;
/// For this long a tile drawn without them still counts as loading. A slow
/// connection would otherwise keep houses of the wrong height and roof.
#[cfg(any(test, target_arch = "wasm32"))]
pub const LOADING_MS: f64 = 15_000.;

#[cfg(any(test, target_arch = "wasm32"))]
impl Detail {
    /// Whether the buildings are welcome now. A swap replaces every building
    /// of the tile and the trees between them, so a late one happens while
    /// the tile still loads, or at a `cut`: a pause or a seek.
    pub fn welcome(&mut self, now: f64, patience: f64, cut: bool) -> bool {
        if let Self::Awaited(since) = self {
            if now - *since.get_or_insert(now) > patience { *self = Self::Late(now); }
        }
        match *self {
            Self::Awaited(_) => true,
            Self::Late(since) => cut || now - since <= LOADING_MS,
            Self::Settled => false,
        }
    }
}

#[cfg(target_arch = "wasm32")]
impl Tile {
    /// Whether its buildings can be drawn.
    pub fn ready(&self, quality: Quality) -> bool {
        quality == Quality::Fast || !matches!(self.detail, Detail::Awaited(_))
    }

    /// Swap the footprint set as a unit. Keep the OpenFreeMap land,
    /// streets and bridges in the same frame as the new footprints.
    pub fn upgrade(&mut self, bytes: &[u8]) -> Option<Plan> {
        self.detail = Detail::Settled;
        let mut buildings = crate::scenery::mvt::overture::buildings(bytes).ok()?;
        let (mut land, mut shops) = Default::default();
        if let Data::Planned(old) = &mut self.data {
            buildings.fuel.clone_from(&old.fuel);
            (land, shops) = (std::mem::take(&mut old.land), std::mem::take(&mut old.shops));
        }
        let mut plan = Plan::around(self.id, &buildings, land, shops);
        let Data::Planned(old) = &mut self.data else { return (!plan.parts.is_empty()).then_some(plan) };
        if plan.parts.is_empty() {
            (old.land, old.shops) = (plan.land, plan.shops);
            return None;
        }
        plan.ground_key = old.ground_key;
        plan.streets = std::mem::take(&mut old.streets);
        plan.roads = std::mem::take(&mut old.roads);
        plan.bridges = std::mem::take(&mut old.bridges);
        plan.find_passages();
        Some(plan)
    }
}
