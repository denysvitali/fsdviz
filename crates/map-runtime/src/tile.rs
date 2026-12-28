use map_format::mesh::{Copy, Triangles, Vertex};
use map_format::object::Error;
use map_format::proto::{Material, Model, RenderTile, Run};
use map_format::TileId;
use std::mem::size_of;

/// A render tile, checked: indices are in range and runs cover the vertices.
#[derive(Clone, Debug, PartialEq)]
pub struct Tile {
    pub id: TileId,
    /// What mesh and copy heights are relative to.
    pub base_cm: i32,
    pub meshes: Vec<(Material, Triangles)>,
    pub instances: Vec<(Model, Vec<Copy>)>,
}

impl Tile {
    pub fn new(id: TileId, tile: RenderTile) -> Result<Self, Error> {
        if (tile.z, tile.x, tile.y) != (u32::from(id.z), id.x, id.y) {
            return Err(Error::Content("tile address"));
        }
        let meshes = tile.meshes.into_iter().map(|m| Ok((m.kind(), m.decode()?))).collect::<Result<_, Error>>()?;
        // A newer model than this build knows can't be drawn.
        let instances = tile.instances.iter().filter(|i| i.model() != Model::Unspecified)
            .map(|i| Ok((i.model(), i.decode()?))).collect::<Result<_, Error>>()?;
        Ok(Self { id, base_cm: tile.base_cm, meshes, instances })
    }

    /// Memory held.
    pub fn bytes(&self) -> u64 {
        let meshes = self.meshes.iter().map(|(_, m)| {
            size_of::<(Material, Triangles)>() + m.vertices.len() * size_of::<Vertex>() + m.indices.len() * 4 + m.runs.len() * size_of::<Run>()
        });
        let copies = self.instances.iter().map(|(_, c)| size_of::<(Model, Vec<Copy>)>() + c.len() * size_of::<Copy>());
        (size_of::<Self>() + meshes.chain(copies).sum::<usize>()) as u64
    }
}
