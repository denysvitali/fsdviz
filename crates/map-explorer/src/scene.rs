//! The map as seen by one camera: loads, uploads, draws.
use crate::camera::{Camera, Input, World};
use map_runtime::ground::Ground;
use crate::roads::{aim, Aim};
use crate::town::Town;
#[cfg(feature = "inspector")]
use map_format::proto::SemanticTile;
use map_format::{geo, TileId, LEVELS, UNIT};
use crate::place::Place;
use crate::piece::Piece;
use map_render::{MapRenderer, Target};
use map_runtime::{clock, Map, State};
use std::collections::VecDeque;
use std::sync::Arc;

pub struct Scene {
    pub map: Map<Piece>,
    pub renderer: MapRenderer,
    pub ground: Ground,
    town: Town,
    pub camera: Camera,
    device: wgpu::Device,
    queue: wgpu::Queue,
    target: Option<Target>,
    waiting: VecDeque<Arc<Piece>>,
    draw: Vec<TileId>,
    /// Something changed since the last picture.
    dirty: bool,
    /// Milliseconds after which no other part of a tile starts in this frame.
    spare: f64,
    /// Whether the picture is worth a look: no bare plain before the first
    /// buildings.
    shown: bool,
}

impl Scene {
    /// The renderer's device and queue.
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue, mut renderer: MapRenderer, map: Map<Piece>, camera: Camera) -> Self {
        renderer.warm();
        Self {
            map, renderer, ground: Ground::default(), town: Town::default(), camera,
            device: device.clone(), queue: queue.clone(), target: None, waiting: VecDeque::new(), draw: vec![], dirty: true, spare: 1.5, shown: false,
        }
    }

    /// Moves and loads. `now` in milliseconds. [`Self::upload`] comes next.
    pub fn update(&mut self, now: f64, dt: f64, input: &Input) {
        // Where frames take long anyway, tiles would else come too slowly.
        self.spare = (dt * 80.).clamp(1.5, 25.);
        self.learn();
        let aim = self.road(input);
        if self.camera.update(dt, input, World { ground: &self.ground, town: &self.town }, aim) { self.dirty = true; }
        self.select(now);
    }

    /// Request tiles for a fixed camera, without applying walking clearance
    /// against temporary terrain. A coarse tile can cover a tunnel until
    /// the detailed road and its roof arrive.
    pub fn still(&mut self, now: f64) {
        self.learn();
        self.select(now);
    }

    fn select(&mut self, now: f64) {
        let above = self.above();
        let mut view = map_runtime::View::new(self.camera.eye(), self.camera.direction());
        // The horizon from a hill, but not all of it from an airliner.
        view.far = (above * 14.).clamp(15_000., 60_000.);
        view.detail = f64::from(self.renderer.quality.models.max(0.7));
        if self.camera.destination().is_some() { view.first = self.ahead(&[0., 90.]); }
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

    /// Where the camera is or will come down, and so many metres ahead.
    fn ahead(&self, metres: &[f64]) -> Vec<(f64, f64)> {
        let c = &self.camera;
        let (lat, lon) = c.destination().unwrap_or((c.lat, c.lon));
        let (s, k) = c.heading.sin_cos();
        metres.iter().map(|m| (lat + k * m / 6.37e6, lon + s * m / 6.37e6 / lat.cos())).collect()
    }

    /// Lifts the curtain, then lets the camera down to a street that is there.
    fn present(&mut self) {
        let owes = |z: &u8, scene: &Self| scene.ahead(&[0., 90.]).iter().any(|p| scene.map.awaits(p.0, p.1, *z));
        let done = !self.loading();
        if !self.shown { self.shown = !self.camera.waiting() && !LEVELS[..2].iter().any(|z| owes(z, self)) || done && self.map.state() == State::Ready; }
        if self.shown && self.camera.destination().is_some() && (done || !LEVELS.iter().any(|z| owes(z, self))) {
            self.act(|c, world| c.arrive(world));
        }
    }

    pub fn shown(&self) -> bool {
        self.shown
    }

    /// To a place, behind the curtain until something is there.
    pub fn go(&mut self, place: &Place, drop: bool) {
        self.camera.go(place, drop);
        (self.shown, self.dirty) = (false, true);
    }

    /// Gives tiles to the GPU. Returns whether a new picture is due.
    pub fn upload(&mut self) -> bool {
        let start = clock();
        while let Some(tile) = self.waiting.front() {
            if let Some(size) = self.renderer.upload(&tile.packed) {
                let id = tile.packed.id();
                self.ground.add(id, tile.ground.clone());
                if id.z == LEVELS[2] && id == TileId::containing(self.camera.lat, self.camera.lon, id.z) {
                    self.dirty |= self.camera.detailed(&self.ground);
                }
                self.map.uploaded(id, size);
                self.waiting.pop_front();
            }
            // Else the parts would all go with the next picture.
            self.queue.submit([]);
            if clock() - start >= self.spare { break; }
        }
        self.present();
        self.dirty
    }

    pub fn touch(&mut self) {
        self.dirty = true;
    }

    pub fn above(&self) -> f64 {
        self.camera.above(&self.ground)
    }

    pub fn loading(&self) -> bool {
        let s = self.map.stats();
        self.map.state() == State::Loading || s.waiting + s.indexing + s.requests > 0 || !self.waiting.is_empty()
    }

    #[cfg(feature = "inspector")]
    pub fn semantic(&mut self) -> Vec<Arc<SemanticTile>> {
        let (lat, lon) = (self.camera.lat, self.camera.lon);
        around(lat, lon).into_iter().filter_map(|id| self.map.semantic(id)).collect()
    }

    /// Loads what the streets are where the camera is, or will come down.
    fn learn(&mut self) {
        // The first picture needs all of the line.
        if !self.shown { return; }
        let c = &self.camera;
        let mut units = if self.above() < 1500. { around(c.lat, c.lon) } else { vec![] };
        for id in c.goal().into_iter().flat_map(|(lat, lon)| around(lat, lon)) {
            if !units.contains(&id) { units.push(id); }
        }
        let tiles: Vec<_> = units.iter().filter_map(|id| self.map.semantic(*id)).collect();
        units.retain(|id| self.map.expects(*id));
        self.town.follow(&tiles, units);
    }

    fn road(&self, input: &Input) -> Option<Aim> {
        let (lat, lon, heading, speed) = self.camera.course()?;
        aim(self.town.tiles(), (lat, lon), heading, (speed * 0.9).clamp(7., 30.), input.right * 0.9)
    }

    /// Lets the camera do something in its world. The picture changes.
    pub fn act<T>(&mut self, f: impl FnOnce(&mut Camera, World) -> T) -> T {
        self.dirty = true;
        f(&mut self.camera, World { ground: &self.ground, town: &self.town })
    }

    pub fn view(&self) -> map_render::View {
        self.camera.view(&self.ground)
    }

    /// Draws into a texture of the camera's size.
    pub fn draw(&mut self, canvas: &wgpu::TextureView) {
        let size = self.camera.size;
        if self.target.as_ref().is_none_or(|t| t.size() != size) { self.target = Some(self.renderer.target(size)); }
        let view = self.view();
        let mut encoder = self.device.create_command_encoder(&Default::default());
        self.renderer.render(&mut encoder, self.target.as_ref().unwrap(), canvas, &view, &self.draw);
        self.queue.submit([encoder.finish()]);
        self.dirty = !self.renderer.settled();
    }

    /// Makes at once what else comes over some pictures.
    pub fn settle(&mut self) {
        self.renderer.settle(&self.view(), &self.draw);
    }

    pub fn drawn(&self) -> &[TileId] {
        &self.draw
    }

    pub fn fixed_bytes(&self) -> u64 {
        self.target.as_ref().map_or(0, |t| self.renderer.fixed_bytes(t))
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
