//! Tree heights at about a metre, told from satellite photos by Meta and
//! the World Resources Institute (docs/scenery.md § Greenery). Browser only,
//! like the street details: elsewhere plants come from the map alone.
use super::tile::{around, TileId};
use super::{Bytes, TileState};
use crate::analysis::route::local_position;

/// Blocks of 512² pixels, 0.8 m each at 47° (canopy.js).
pub const ZOOM: u8 = 16;
pub const SIDE: usize = 512;
/// Loaded this far around the car, a little before anything is planted.
const REACH: f64 = 330.;
/// And this far to either side of a recording's road.
const BESIDE: f64 = 120.;
const TILES: usize = 16;
/// Leaves fetch slots for streets and buildings.
const PENDING: usize = 2;
/// What is wanted hardly changes over this many metres.
const STEP: f64 = 25.;
/// How long planting waits for a tile, milliseconds.
const PATIENCE: f64 = 4000.;

enum Data {
    Waiting { since: f64 },
    Ready(Bytes),
    Empty,
}

/// The blocks near the car.
#[derive(Default)]
pub struct Canopies {
    tiles: Vec<(TileId, Data)>,
    /// Changes when one settles.
    pub revision: u64,
    /// Where all that was wanted had come or failed for good.
    complete: Option<(f64, f64)>,
}

/// What is known about the trees of a place.
pub enum Leaves<'a> {
    /// The tile may still come.
    Awaited,
    Unknown,
    /// Metres above the ground, [`SIDE`]² pixels, rows from the north.
    Known(TileId, &'a [u8]),
}

impl Canopies {
    /// Follows the car at `(lat, lon)` and the `road` it will take. True
    /// while a tile is on its way.
    pub fn update(&mut self, (lat, lon): (f64, f64), road: &[(f64, f64)], now: f64, mut ask: impl FnMut(TileId) -> TileState) -> bool {
        let moved = |at| { let (east, north) = local_position(at, (lat, lon)); east.hypot(north) > STEP };
        if self.complete.is_some_and(|at| !moved(at)) { return false; }
        let wanted = |more: f64| {
            let mut all = around(lat, lon, REACH + more, ZOOM, TILES);
            for id in road.iter().flat_map(|&(lat, lon)| around(lat, lon, BESIDE + more, ZOOM, TILES)) {
                if !all.contains(&id) { all.push(id); }
            }
            all
        };
        let keep = wanted(100.);
        self.tiles.retain(|t| keep.contains(&t.0));
        let (mut pending, mut waiting) = (0, false);
        for id in wanted(0.) {
            let i = self.tiles.iter().position(|t| t.0 == id).unwrap_or_else(|| {
                self.tiles.push((id, Data::Waiting { since: now }));
                self.tiles.len() - 1
            });
            let slot = &mut self.tiles[i].1;
            if !matches!(slot, Data::Waiting { .. }) { continue; }
            waiting = true;
            if pending == PENDING { continue; }
            *slot = match ask(id) {
                TileState::Ready(bytes) if bytes.len() == SIDE * SIDE => Data::Ready(bytes),
                TileState::Ready(_) | TileState::Missing => Data::Empty,
                TileState::Pending => { pending += 1; continue; }
                TileState::Failed => continue,
            };
            self.revision += 1;
        }
        self.complete = (!waiting).then_some((lat, lon));
        pending > 0
    }

    /// At a place no larger than one of the tiles.
    pub fn at(&self, id: TileId, now: f64) -> Leaves<'_> {
        let tile = id.ancestor(ZOOM);
        match self.tiles.iter().find(|t| t.0 == tile).map(|t| &t.1) {
            Some(Data::Ready(bytes)) => Leaves::Known(tile, bytes),
            Some(Data::Waiting { since }) if now - since < PATIENCE => Leaves::Awaited,
            _ => Leaves::Unknown,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn planting_waits_for_a_tile_but_not_for_long() {
        let at = (47.378_f64.to_radians(), 8.54_f64.to_radians());
        let here = TileId::containing(at.0, at.1, 18);
        let mut c = Canopies::default();
        assert!(matches!(c.at(here, 0.), Leaves::Unknown));
        assert!(c.update(at, &[], 0., |_| TileState::Pending));
        assert!(matches!(c.at(here, 100.), Leaves::Awaited) && matches!(c.at(here, PATIENCE), Leaves::Unknown));
        let tile: Bytes = vec![9; SIDE * SIDE].into();
        assert!(!c.update(at, &[], 5000., |id| if id == here.ancestor(ZOOM) { TileState::Ready(tile.clone()) } else { TileState::Missing }));
        assert!(matches!(c.at(here, 5000.), Leaves::Known(id, bytes) if id == here.ancestor(ZOOM) && bytes[0] == 9));
        assert!(c.revision > 1);
        // Nothing left to ask for, until the car moves on.
        assert!(!c.update(at, &[], 5016., |_| TileState::Missing));
        assert!(!c.update(at, &[], 5032., |_| unreachable!()));
        let on = crate::analysis::route::geographic(at, 0., 400.);
        assert!(c.update(on, &[], 5048., |_| TileState::Pending));
    }
}
