//! The distant road mosaic on the GPU (port of distantRoad.ts's texture):
//! static channel 107 observations of the drive section stamped into a
//! one metre R8 map (`analysis::distant_road`, 512², 256 KB) that the
//! countryside's middle ground reads to pave the road beyond the scan.
//! The valley owns the cadence (it recentres in 64 m steps):
//!
//! ```ignore
//! map.update(&kit, log, &timeline, cx, cz, section.time, section.end);
//! // WGSL: cover = textureSampleLevel(map, linear_clamp,
//! //   (vec2f(east, north) * vec2f(1.0, -1.0) - origin + 256.5) / 512.0, 0.0).r;
//! // pavement = smoothstep(0.32, 0.66, cover) * (1 − smoothstep(160, 219, range))
//! ```
//! `origin` is [`DistantRoadMap::origin`] (scene-world x, z of the map
//! centre); east/north are the fragment's world ground coordinates
//! (surface.ts `coords`).
use super::env_gpu::Kit;
use crate::analysis::distant_road::{DistantRoad, MOSAIC};
use crate::analysis::terrain::Timeline;
use crate::log::model::Log;

pub struct DistantRoadMap {
    road: DistantRoad,
    texture: wgpu::Texture,
    pub view: wgpu::TextureView,
    /// Bumped by every upload.
    pub version: u32,
}

impl DistantRoadMap {
    pub fn new(kit: &Kit) -> DistantRoadMap {
        let road = DistantRoad::default();
        let texture = kit.mask_texture(MOSAIC as u32, MOSAIC as u32, road.asphalt());
        let view = texture.create_view(&Default::default());
        DistantRoadMap { road, texture, view, version: 0 }
    }

    /// Recentres on scene-world (`cx`, `cz`) and stamps the section
    /// `start..end` (capture times), then uploads the map.
    #[allow(clippy::too_many_arguments)]
    pub fn update(&mut self, kit: &Kit, log: &Log, tl: &Timeline, cx: f64, cz: f64, start: f64, end: f64) {
        self.road.update(log, tl, cx, cz, start, end);
        kit.write_mask(&self.texture, self.road.asphalt());
        self.version = self.version.wrapping_add(1);
    }

    /// The map centre for the shader (`origin`).
    pub fn origin(&self) -> [f32; 2] {
        let (x, z) = self.road.origin();
        [x as f32, z as f32]
    }

    pub fn bytes(&self) -> u64 {
        (MOSAIC * MOSAIC) as u64
    }
}
