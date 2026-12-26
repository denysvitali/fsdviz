//! A tile of buildings, from its bytes to its walls.
use crate::render::layers::buildings_fit::{Affine2, TileFit};
use crate::render::layers::buildings_mesh::Plan;
#[cfg(target_arch = "wasm32")]
use crate::render::quality::Quality;
use crate::scenery::TileId;

pub enum Data {
    /// Not fetched yet (or failed: retried by the cache).
    Waiting,
    Decoding,
    Planned(Box<Plan>),
    /// OSM has no buildings here (missing tile, or nothing decodable).
    Empty,
}

pub struct Tile {
    pub id: TileId,
    pub data: Data,
    #[cfg(target_arch = "wasm32")]
    pub detail: Detail,
    pub fit: TileFit,
    pub raised: crate::render::layers::hillside::Raised,
    pub to_local: Option<Affine2>,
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
        plan.streets = std::mem::take(&mut old.streets);
        plan.roads = std::mem::take(&mut old.roads);
        plan.bridges = std::mem::take(&mut old.bridges);
        plan.find_passages();
        Some(plan)
    }
}
