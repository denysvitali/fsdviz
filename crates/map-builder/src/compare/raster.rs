//! Sample the finished road triangles, including the height of the paint.
use crate::store::{Result, Store};
use map_core::{Frame, P};
use map_format::proto::{Material, RenderTile, TileEntry};
use map_format::{TileId, LEVELS, RENDER_EXTENT};
use std::collections::BTreeMap;

pub(super) const ASPHALT: u8 = 1;
pub(super) const WHITE: u8 = 2;
pub(super) const YELLOW: u8 = 3;
pub(super) const OTHER: u8 = 4;
pub(super) const PAVING: u8 = 5;

struct Raster {
    side: usize,
    pixels: Vec<u8>,
    heights: Vec<f64>,
}

impl Raster {
    // Coordinates run east and south, in pixels from the first pixel centre.
    fn triangle(&mut self, [a, b, c]: [P; 3], [za, zb, zc]: [f64; 3], kind: u8) {
        let area = (b - a).perp_dot(c - a);
        if area >= 0. {
            return;
        } // Edge on or facing down.
        let lo = a.min(b).min(c).ceil().max(P::ZERO);
        let hi = a.max(b).max(c).floor().min(P::splat(self.side as f64 - 1.));
        if !lo.cmple(hi).all() {
            return;
        }
        for y in lo.y as usize..=hi.y as usize {
            for x in lo.x as usize..=hi.x as usize {
                let p = P::new(x as f64, y as f64) - a;
                let u = p.perp_dot(c - a) / area;
                let v = (b - a).perp_dot(p) / area;
                if u < -1e-9 || v < -1e-9 || u + v > 1. + 1e-9 {
                    continue;
                }
                let height = za + u * (zb - za) + v * (zc - za);
                let i = y * self.side + x;
                if height > self.heights[i] {
                    self.heights[i] = height;
                    self.pixels[i] = kind;
                }
            }
        }
    }

    fn tile(&mut self, tile: &RenderTile, origin: P, scale: f64) -> Result<()> {
        for mesh in &tile.meshes {
            let kind = match mesh.kind() {
                Material::Asphalt => ASPHALT,
                Material::PaintWhite => WHITE,
                Material::PaintYellow => YELLOW,
                Material::PaintRed => OTHER,
                Material::Paving | Material::Kerb => PAVING,
                // Terrain, roofs and other opaque surfaces still write depth.
                // A road under cover has no visible paint to compare.
                _ => 0,
            };
            let t = mesh.decode()?;
            // Blue toll markings use a tint on the white paint material.
            let vertices: Vec<_> = t
                .vertices
                .iter()
                .zip(t.runs.iter().flat_map(|r| std::iter::repeat_n(r.rgb, r.vertices as usize)))
                .map(|(v, rgb)| {
                    let [x, y, h] = v.at.map(f64::from);
                    let class = if kind == WHITE && rgb != 0 { OTHER } else { kind };
                    (origin + P::new(x, y) * scale, f64::from(tile.base_cm) * 10. + h, class)
                })
                .collect();
            for f in t.indices.chunks_exact(3) {
                let tri = [f[0], f[1], f[2]].map(|i| vertices[i as usize]);
                self.triangle(tri.map(|v| v.0), tri.map(|v| v.1), tri[0].2);
            }
        }
        Ok(())
    }
}

/// North up, ten pixels per metre. A crop can straddle two compiler units.
pub(super) fn render(store: &Store, tiles: &BTreeMap<TileId, TileEntry>, frame: &Frame, center: P, side: usize) -> Result<Vec<u8>> {
    let count = side.checked_mul(side).filter(|&n| n > 0).ok_or("invalid crop size")?;
    let mut out = Raster { side, pixels: vec![0; count], heights: vec![f64::NEG_INFINITY; count] };
    let z = LEVELS[2];
    let factor = f64::from(1 << (z - frame.tile.z));
    let size = frame.side * 10. / factor;
    let middle = (P::new(f64::from(frame.tile.x), f64::from(frame.tile.y)) + P::from(frame.fraction(center))) * factor;
    let radius = (side as f64 - 1.) / 2.;
    let start = middle - radius / size;
    let end = middle + radius / size;
    for y in start.y.floor() as u32..=end.y.floor() as u32 {
        for x in start.x.floor() as u32..=end.x.floor() as u32 {
            let id = TileId { z, x, y };
            let object = tiles.get(&id).and_then(|entry| entry.render.as_ref()).ok_or_else(|| format!("missing detail tile {id}"))?;
            let tile: RenderTile = store.get(object)?;
            if (tile.z, tile.x, tile.y) != (u32::from(z), x, y) {
                return Err(format!("wrong render tile for {id}").into());
            }
            let origin = (P::new(f64::from(x), f64::from(y)) - middle) * size + radius;
            out.tile(&tile, origin, size / RENDER_EXTENT)?;
        }
    }
    Ok(out.pixels)
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_format::mesh::{Triangles, Vertex};
    use map_format::proto::Run;

    #[test]
    fn north_up_across_tiles_and_only_the_highest_surface_shows() {
        let frame = Frame::new(TileId { z: 14, x: 8580, y: 5737 });
        let store = Store::new(std::env::temp_dir().join(format!("map-raster-{}", std::process::id())));
        let mut tiles = BTreeMap::new();
        let panel = |kind, h| {
            Triangles {
                vertices: [[0, 0], [0, 65536], [65536, 65536], [65536, 0]].map(|[x, y]| Vertex { at: [x, y, h], uv: [0; 2] }).to_vec(),
                indices: vec![0, 1, 2, 0, 2, 3],
                runs: vec![Run { vertices: 4, ..Default::default() }],
            }
            .encode(kind)
        };
        for (i, kind) in [Material::PaintWhite, Material::PaintYellow, Material::PaintRed, Material::Kerb].into_iter().enumerate() {
            let id = TileId { z: 16, x: frame.tile.x * 4 + 1 + i as u32 % 2, y: frame.tile.y * 4 + 1 + i as u32 / 2 };
            let meshes = vec![panel(kind, if i == 2 { -35 } else { 12 }), panel(Material::Asphalt, 0)];
            let tile = RenderTile { z: 16, x: id.x, y: id.y, meshes, ..Default::default() };
            tiles.insert(id, TileEntry { render: Some(store.put(&tile).unwrap()), ..Default::default() });
        }
        assert_eq!(render(&store, &tiles, &frame, P::ZERO, 2).unwrap(), [WHITE, YELLOW, ASPHALT, PAVING]);
        for (entry, (cover, height)) in tiles.values_mut().zip([
            (Material::Grass, 4000),
            (Material::Water, -4000),
            (Material::RoofTile, 6000),
            (Material::RoofFlat, 3000),
        ]) {
            let mut tile: RenderTile = store.get(entry.render.as_ref().unwrap()).unwrap();
            tile.meshes.push(panel(cover, height));
            entry.render = Some(store.put(&tile).unwrap());
        }
        // TileId orders x before y. Only the bridge above water is visible.
        assert_eq!(render(&store, &tiles, &frame, P::ZERO, 2).unwrap(), [0, 0, ASPHALT, 0]);
        tiles.pop_first();
        assert!(render(&store, &tiles, &frame, P::ZERO, 2).is_err());
        std::fs::remove_dir_all(store.root).unwrap();
    }
}
