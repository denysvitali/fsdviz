//! Lanes the car has seen, as a tile of distances to their outline for the
//! map (aerial.wgsl `observed_edge`, street_paint.wgsl). Both lane estimates
//! and live scans carry coverage. A replay with recorded relief lays its own.
use super::env_gpu::Kit;
use super::laid::{tile::Tiles, trunks::Trunk, Laid};
use super::street_map::seen::{Hull, Outline};
use crate::analysis::pose::{relative, PoseSample};
use crate::analysis::surface::Surface;
use crate::analysis::terrain::{COUNT, HEIGHT, WIDTH};
use std::rc::Rc;

pub struct Paved {
    tiles: Tiles,
    /// Front slot and its version. The two scan slots count independently.
    adopted: Option<(usize, u32)>,
    outline: Outline,
    pub pixels: Rc<Vec<u8>>,
    /// Vehicles beside a recording's road.
    pub stood: Rc<Vec<Hull>>,
    pub trunks: Rc<Vec<Trunk>>,
    texture: wgpu::Texture,
    pub view: wgpu::TextureView,
}

impl Paved {
    pub fn new(kit: &Kit) -> Self {
        let texture = kit.field_texture(WIDTH as u32, HEIGHT as u32, wgpu::TextureFormat::Rgba8Unorm, &vec![0; 4 * COUNT]);
        Self {
            tiles: Tiles::default(),
            adopted: None,
            outline: Outline::default(),
            pixels: Rc::new(vec![0; 4 * COUNT]),
            stood: Rc::default(),
            trunks: Rc::default(),
            view: texture.create_view(&Default::default()),
            texture,
        }
    }

    /// Follows a recording's laid road, working ahead in an `idle` frame.
    /// Returns the tile's placement around the car and whether more work is
    /// left.
    pub fn lay(&mut self, kit: &Kit, laid: &Laid, pose: &PoseSample, idle: bool, paused: bool) -> Option<([f32; 4], bool)> {
        if idle && paused {
            let until = crate::render::now_ms() + 6.;
            while self.tiles.follow(laid, pose, true)?.1 && crate::render::now_ms() < until {}
        }
        let (tile, left) = self.tiles.follow(laid, pose, idle)?;
        if self.adopted.take().is_some() || !Rc::ptr_eq(&self.pixels, &tile.pixels) {
            (self.pixels, self.stood, self.trunks) = (tile.pixels.clone(), tile.stood.clone(), tile.trunks.clone());
            kit.write_mask(&self.texture, &self.pixels);
        }
        let r = relative(Some(pose), Some(&tile.origin));
        Some(([r.c, r.s, r.dx, r.dz].map(|v| v as f32), left))
    }

    /// Use the same registered scan as the foreground paint. The outline
    /// stays in scan coordinates between uploads, even as the car turns.
    pub fn adopt(&mut self, kit: &Kit, surface: &Surface, path: impl FnOnce() -> Vec<[f32; 2]>) -> [f32; 4] {
        let slot = usize::from(surface.front > 0.5);
        let layer = &surface.layers[slot];
        let placement = layer.transform.map(|v| v as f32);
        let key = (slot, layer.version);
        if self.adopted != Some(key) {
            self.adopted = Some(key);
            let path = placed(placement, path());
            let pixels = Rc::make_mut(&mut self.pixels).as_mut_slice();
            self.outline.trace(layer.data.chunks_exact(4).map(|c| c[0]), &path, pixels, 0);
            pixels.chunks_exact_mut(4).for_each(|p| { (p[1], p[2], p[3]) = (p[0], 0, 0); });
            kit.write_mask(&self.texture, &self.pixels);
        }
        placement
    }
}

/// Scene points in the tile's own metres.
fn placed([c, s, dx, dz]: [f32; 4], path: Vec<[f32; 2]>) -> Vec<[f32; 2]> {
    path.into_iter().map(|[x, z]| [x * c + z * s + dx, z * c - x * s + dz]).collect()
}
