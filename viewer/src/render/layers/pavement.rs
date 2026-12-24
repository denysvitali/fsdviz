//! Lanes the car has seen, as a tile of distances to their outline for the
//! map (aerial.wgsl `observed_edge`, street_paint.wgsl). Both lane estimates
//! and live scans carry coverage. A replay lays its whole road (laid/course.rs).
use super::env_gpu::Kit;
use super::laid::{course::{self, Course}, Laid};
use super::street_map::seen::Outline;
use crate::analysis::pose::PoseSample;
use crate::analysis::surface::Surface;
use crate::analysis::terrain::{COUNT, HEIGHT, WIDTH};
use std::rc::Rc;

pub struct Paved {
    /// Front slot and its version. The two scan slots count independently.
    adopted: Option<(usize, u32)>,
    outline: Outline,
    pub pixels: Rc<Vec<u8>>,
    texture: wgpu::Texture,
    pub view: wgpu::TextureView,
    pub laid: Option<Road>,
}

/// A recording's road, made when the first one is laid.
pub struct Road {
    pub course: Rc<Course>,
    texture: wgpu::Texture,
    pub view: wgpu::TextureView,
}

impl Paved {
    pub fn new(kit: &Kit) -> Self {
        let texture = kit.field_texture(WIDTH as u32, HEIGHT as u32, wgpu::TextureFormat::Rgba8Unorm, &vec![0; 4 * COUNT]);
        Self {
            adopted: None,
            outline: Outline::default(),
            pixels: Rc::new(vec![0; 4 * COUNT]),
            view: texture.create_view(&Default::default()),
            texture,
            laid: None,
        }
    }

    /// Follows a recording's laid road, a band per `idle` frame. Returns the
    /// scene's place on it and whether more work is left.
    pub fn lay(&mut self, kit: &Kit, laid: &Laid, pose: &PoseSample, idle: bool, paused: bool) -> Option<([f32; 4], bool)> {
        let road = self.laid.get_or_insert_with(|| {
            let course = Rc::new(Course::default());
            let texture = kit.field_texture(course::SIZE as u32, course::SIZE as u32, wgpu::TextureFormat::Rgba8Unorm, &course.texels);
            Road { course, view: texture.create_view(&Default::default()), texture }
        });
        let course = Rc::make_mut(&mut road.course);
        let until = crate::render::now_ms() + 6.;
        let mut left = course.follow(laid, pose)?;
        while left && idle && paused && crate::render::now_ms() < until { left = course.follow(laid, pose)?; }
        for [x, y, width, height] in course.dirty.drain(..) {
            let mut dst = road.texture.as_image_copy();
            dst.origin = wgpu::Origin3d { x: x as u32, y: y as u32, z: 0 };
            let row = 4 * course::SIZE;
            kit.queue.write_texture(
                dst, &course.texels[y * row + 4 * x..],
                wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row as u32), rows_per_image: None },
                wgpu::Extent3d { width: width as u32, height: height as u32, depth_or_array_layers: 1 },
            );
        }
        Some((Course::placement(pose), left))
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
