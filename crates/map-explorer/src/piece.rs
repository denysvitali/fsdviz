//! What the explorer makes of a tile, away from the thread that draws.
use map_runtime::ground::Raster;
use crate::roads::drivable;
use map_format::proto::SemanticTile;
use map_format::TileId;
use map_render::Packed;
use map_runtime::{Build, Tile, Wire};

pub struct Piece {
    pub packed: Packed,
    pub ground: Raster,
}

impl Build for Piece {
    fn build(tile: Tile) -> Self {
        Self { ground: Raster::new(&tile), packed: Packed::new(tile.id, tile.base_cm, &tile.meshes, &tile.instances) }
    }

    fn id(&self) -> TileId {
        self.packed.id()
    }

    fn bytes(&self) -> u64 {
        self.packed.bytes() + self.ground.bytes()
    }
}

impl Wire for Piece {
    fn write(&self, out: &mut Vec<u8>) {
        self.ground.write(out);
        self.packed.write(out);
    }

    fn read(bytes: Vec<u8>) -> Option<Self> {
        let mut rest = &bytes[..];
        let ground = Raster::read(&mut rest)?;
        let at = bytes.len() - rest.len();
        Some(Self { ground, packed: Packed::read(bytes, at)? })
    }

    /// Only driving asks, and only for the way.
    fn trim(tile: &mut SemanticTile) {
        let mut roads = std::mem::take(&mut tile.roads);
        roads.retain(drivable);
        roads.iter_mut().for_each(|r| r.name.clear());
        *tile = SemanticTile { x: tile.x, y: tile.y, roads, ..Default::default() };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_format::mesh::Copy;
    use map_format::proto::{Material, Model};
    use map_runtime::ground::sample::{quad, TILE};

    #[test]
    fn a_tile_survives_the_way_from_the_worker() {
        let copies = vec![Copy { at: [500, 900, 0], yaw: 0, height: 0, width: 0 }; 60];
        for instances in [vec![], vec![(Model::Lamp, copies)]] {
            let meshes = vec![(Material::Grass, quad([0, 10_000, 10_000, 0], [0, 65536]))];
            let piece = Piece::build(Tile { id: TILE, base_cm: 27_000, meshes, instances });
            let mut bytes = vec![];
            piece.write(&mut bytes);
            let mut again = vec![];
            Piece::read(bytes.clone()).unwrap().write(&mut again);
            assert!(again == bytes);
            assert!(Piece::read(bytes[..bytes.len() - 1].to_vec()).is_none() && Piece::read(vec![]).is_none());
        }
    }
}
