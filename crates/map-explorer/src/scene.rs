//! The map as seen by one camera: loads, uploads, draws.
use crate::camera::{Camera, Input, Mode};
use crate::ground::Ground;
use crate::roads::{aim, Aim};
use map_format::proto::SemanticTile;
use map_format::{geo, TileId, UNIT};
use crate::piece::Piece;
use map_render::{MapRenderer, Target};
use map_runtime::{clock, Map, State};
use std::collections::VecDeque;
use std::sync::Arc;

pub struct Scene {
    pub map: Map<Piece>,
    pub renderer: MapRenderer,
    pub ground: Ground,
    pub camera: Camera,
    device: wgpu::Device,
    queue: wgpu::Queue,
    target: Option<Target>,
    waiting: VecDeque<Arc<Piece>>,
    draw: Vec<TileId>,
    /// Something changed since the last picture.
    dirty: bool,
}

/// No other part starts in this frame after so long.
const UPLOAD_MS: f64 = 1.5;

impl Scene {
    /// The renderer's device and queue.
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue, mut renderer: MapRenderer, map: Map<Piece>, camera: Camera) -> Self {
        renderer.warm();
        Self {
            map, renderer, ground: Ground::default(), camera,
            device: device.clone(), queue: queue.clone(), target: None, waiting: VecDeque::new(), draw: vec![], dirty: true,
        }
    }

    /// Moves and loads. `now` in milliseconds. [`Self::upload`] comes next.
    pub fn update(&mut self, now: f64, dt: f64, input: &Input) {
        let aim = self.road(input);
        if self.camera.update(dt, input, &self.ground, aim) { self.dirty = true; }
        let above = self.above();
        let mut view = map_runtime::View::new(self.camera.eye(), self.camera.direction());
        // The horizon from a hill, but not all of it from an airliner.
        view.far = (above * 14.).clamp(15_000., 60_000.);
        view.detail = f64::from(self.renderer.quality.models.max(0.7));
        // No planes: what is behind the viewer can throw a shadow into view.
        let selection = self.map.update(&view, now);
        for id in &selection.evicted {
            self.waiting.retain(|t| t.packed.id() != *id);
            self.renderer.free(*id);
            self.ground.remove(*id);
        }
        self.waiting.extend(selection.ready.iter().cloned());
        if self.draw != selection.draw {
            self.draw.clone_from(&selection.draw);
            self.dirty = true;
        }
    }

    /// Gives tiles to the GPU. Returns whether a new picture is due.
    pub fn upload(&mut self) -> bool {
        let start = clock();
        while let Some(tile) = self.waiting.front() {
            if let Some(size) = self.renderer.upload(&tile.packed) {
                let id = tile.packed.id();
                self.ground.add(id, tile.ground.clone());
                self.map.uploaded(id, size);
                self.waiting.pop_front();
            }
            // Else the parts would all go with the next picture.
            self.queue.submit([]);
            if clock() - start >= UPLOAD_MS { break; }
        }
        self.dirty
    }

    pub fn touch(&mut self) {
        self.dirty = true;
    }

    /// Metres from the eye to the ground, or a guess.
    pub fn above(&self) -> f64 {
        let c = &self.camera;
        self.ground.below(c.lat, c.lon, c.height + 0.7).map_or(50., |g| c.height - g)
    }

    pub fn loading(&self) -> bool {
        let s = self.map.stats();
        self.map.state() == State::Loading || s.waiting + s.indexing + s.requests > 0 || !self.waiting.is_empty()
    }

    pub fn semantic(&mut self) -> Vec<Arc<SemanticTile>> {
        let (lat, lon) = (self.camera.lat, self.camera.lon);
        around(lat, lon).into_iter().filter_map(|id| self.map.semantic(id)).collect()
    }

    fn road(&mut self, input: &Input) -> Option<Aim> {
        if self.camera.mode != Mode::Drive { return None; }
        let tiles = self.semantic();
        let c = &self.camera;
        let ahead = (c.speed(1.5, input.fast) * 0.7).clamp(7., 30.);
        aim(tiles.iter().map(|t| &**t), (c.lat, c.lon), c.heading, ahead, input.right * 0.9)
    }

    pub fn view(&self, size: [u32; 2]) -> map_render::View {
        let c = &self.camera;
        c.view(size, self.ground.below(c.lat, c.lon, c.height + 0.7))
    }

    /// Draws into a texture of `size`.
    pub fn draw(&mut self, canvas: &wgpu::TextureView, size: [u32; 2]) {
        if self.target.as_ref().is_none_or(|t| t.size() != size) { self.target = Some(self.renderer.target(size)); }
        let view = self.view(size);
        let mut encoder = self.device.create_command_encoder(&Default::default());
        self.renderer.render(&mut encoder, self.target.as_ref().unwrap(), canvas, &view, &self.draw);
        self.queue.submit([encoder.finish()]);
        self.dirty = !self.renderer.settled();
    }

    /// Makes at once what else comes over some pictures.
    pub fn settle(&mut self, size: [u32; 2]) {
        let view = self.view(size);
        loop {
            self.renderer.approach(&view, &self.draw);
            if self.renderer.settled() { break; }
        }
    }

    pub fn drawn(&self) -> &[TileId] {
        &self.draw
    }

    pub fn fixed_bytes(&self) -> u64 {
        self.target.as_ref().map_or(0, |t| self.renderer.fixed_bytes(t))
    }

    /// Where a point of the picture lies on the ground, from -1 to 1 right
    /// and up.
    pub fn hit(&self, size: [u32; 2], at: [f64; 2]) -> Option<(f64, f64, f64)> {
        let ray = self.camera.ray(&self.view(size), at);
        self.ground.hit(self.camera.eye(), ray, 30_000.)
    }

    /// Everything the camera's own ground needs has come.
    pub fn grounded(&self) -> bool {
        let c = &self.camera;
        self.ground.top(c.lat, c.lon).is_some()
    }

    /// The credits of every source, each once.
    pub fn credits(&self) -> Vec<(String, String)> {
        let mut out: Vec<(String, String)> = vec![];
        for s in self.map.snapshot().iter().flat_map(|s| &s.sources) {
            if !s.credit.is_empty() && out.iter().all(|c| c.0 != s.credit) { out.push((s.credit.clone(), s.url.clone())); }
        }
        out
    }
}

/// The units within half a unit of a place, its own first.
pub fn around(lat: f64, lon: f64) -> Vec<TileId> {
    let own = TileId::containing(lat, lon, UNIT);
    let [x, y] = geo::mercator(lat, lon, UNIT);
    let beside = |v: f64| if v.fract() < 0.5 { -1i64 } else { 1 };
    [(0, 0), (beside(x), 0), (0, beside(y)), (beside(x), beside(y))].into_iter()
        .filter_map(|(dx, dy)| TileId::new(UNIT, u32::try_from(i64::from(own.x) + dx).ok()?, u32::try_from(i64::from(own.y) + dy).ok()?)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn asks_for_the_nearest_units() {
        let own = TileId { z: 14, x: 8599, y: 5828 };
        let (lat, lon) = own.at(0.8, 0.2);
        let ids = around(lat, lon);
        assert_eq!(ids[0], own);
        assert!(ids.contains(&TileId { x: 8600, ..own }) && ids.contains(&TileId { y: 5827, ..own }) && ids.len() == 4);
    }
}
