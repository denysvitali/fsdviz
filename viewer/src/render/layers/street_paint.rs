//! Draws the mapped roads' paint and railway tracks (street_map/strokes.rs) on the
//! 3D map. One static instance buffer per tile, placed every frame. The
//! shader leaves out whatever lies on lanes the car has seen: there the
//! recorded paint is the evidence.
use crate::render::shader::Wgsl;
use super::env_gpu::{floats, Binding, Kit, Pipe};
use super::parking::ParkingPaint;
use super::street_map::{network::Network, strokes::Stroke, tiles};
use super::underpass::{Cuts, Decks};
use crate::render::frame::{Frame, SceneLayer, Toggle};
use crate::render::gpu::linear;
use crate::render::renderer::{Painter, Renderer};
use crate::scenery::TileId;
use bytemuck::{Pod, Zeroable};
use glam::{Mat2, Vec2};
use std::borrow::Cow;
use std::cell::RefCell;
use std::ops::Range;
use std::rc::Rc;

const ATTRIBUTES: [wgpu::VertexAttribute; 5] =
    wgpu::vertex_attr_array![0 => Float32x4, 1 => Float32x4, 2 => Float32x4, 3 => Float32x4, 4 => Float32x2];

/// `Streets` in street_paint.wgsl.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Pod, Zeroable)]
struct Uniform {
    /// Scene x, z of the tile's east and north axes.
    axes: [f32; 4],
    /// Scene x, z of its centre, opacity, metres per pixel at one metre.
    look: [f32; 4],
    /// `Pavement::placement`.
    lanes: [f32; 4],
    /// `Yielding`.
    memory: [f32; 4],
    seen: [f32; 4],
    /// Regional paint wins over generated strokes up to its exact border.
    region: [f32; 4],
}

/// Nearby, consecutive strokes. Keep blend order and the static instance
/// buffer, even in a tile with kilometres of railway.
struct Run {
    centre: Vec2,
    half: Vec2,
    instances: Range<u32>,
}

impl Run {
    fn collect(strokes: &[Stroke]) -> Vec<Self> {
        let mut runs = Vec::new();
        let mut start = 0;
        while let Some(stroke) = strokes.get(start) {
            let [a, b] = stroke.ends;
            let (mut lo, mut hi) = (a.min(b), a.max(b));
            let mut end = start + 1;
            while let Some(next) = strokes.get(end) {
                let [a, b] = next.ends;
                let (min, max) = (lo.min(a).min(b), hi.max(a).max(b));
                if (max - min).max_element() > 96. { break; }
                (lo, hi) = (min, max);
                end += 1;
            }
            runs.push(Self { centre: (lo + hi) * 0.5, half: (hi - lo) * 0.5, instances: start as u32..end as u32 });
            start = end;
        }
        runs
    }

    fn select(runs: &[Self], uniform: &Uniform, shown: &mut Vec<Range<u32>>) {
        shown.clear();
        let axes = Mat2::from_cols_array(&uniform.axes);
        let extent = axes.abs();
        let origin = Vec2::new(uniform.look[0], uniform.look[1]);
        // Skip only if every endpoint fails vs_street's 179 m test, with
        // a metre to spare. It checks the centreline before widening it.
        // Bridge small gaps to spare WebGL draws. Bound their number on
        // dense tiles too.
        let gap = runs.last().map_or(0, |r| r.instances.end / 16).max(128);
        for run in runs {
            let nearest = ((axes * run.centre + origin).abs() - extent * run.half).max(Vec2::ZERO);
            if nearest.length_squared() > 180. * 180. { continue; }
            if let Some(last) = shown.last_mut().filter(|r| run.instances.start - r.end <= gap) {
                last.end = run.instances.end;
            } else {
                shown.push(run.instances.clone());
            }
        }
    }
}

struct Tile {
    id: TileId,
    network: Rc<Network>,
    uniform: wgpu::Buffer,
    written: Uniform,
    group: wgpu::BindGroup,
    strokes: wgpu::Buffer,
    runs: Vec<Run>,
    shown: Vec<Range<u32>>,
    cuts: Cuts,
    decks: Decks,
}

impl Tile {
    fn shows(&self, want: &tiles::Tile) -> bool {
        self.id == want.id && Rc::ptr_eq(&self.network, &want.network) && self.cuts == want.cuts && self.decks == want.decks
    }
}

struct Paint {
    kit: Kit,
    layout: wgpu::BindGroupLayout,
    pipeline: wgpu::RenderPipeline,
    sampler: wgpu::Sampler,
    /// The seen lanes bound in every tile's group.
    lanes: wgpu::TextureView,
    /// Where surface scans have looked.
    scanned: wgpu::TextureView,
    tiles: Vec<Tile>,
    shown: bool,
}

impl Paint {
    fn new(kit: Kit, lanes: wgpu::TextureView, scanned: wgpu::TextureView) -> Self {
        let module = kit.module(Wgsl::StreetPaint);
        let layout = kit.layout("street paint", &[(8, Binding::Uniform), (9, Binding::Texture), (10, Binding::Sampler), (11, Binding::Texture)]);
        let pipeline = kit.pipeline_with_topology(&Pipe {
            label: "street paint", module: &module, vs: "vs_street", fs: "fs_street",
            buffers: &[Some(floats(18, wgpu::VertexStepMode::Instance, &ATTRIBUTES))],
            layout: &layout, blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING), cull: None, depth_write: false,
        }, wgpu::PrimitiveTopology::TriangleStrip);
        let sampler = kit.device.create_sampler(&wgpu::SamplerDescriptor {
            address_mode_u: wgpu::AddressMode::Repeat, address_mode_v: wgpu::AddressMode::Repeat, ..linear("street paint")
        });
        Paint { kit, layout, pipeline, sampler, lanes, scanned, tiles: vec![], shown: false }
    }

    fn group(&self, uniform: &wgpu::Buffer) -> wgpu::BindGroup {
        self.kit.group("street paint", &self.layout, &[
            (8, uniform.as_entire_binding()),
            (9, wgpu::BindingResource::TextureView(&self.lanes)),
            (10, wgpu::BindingResource::Sampler(&self.sampler)),
            (11, wgpu::BindingResource::TextureView(&self.scanned)),
        ])
    }

    /// Uploads new tiles. True when the set changed.
    fn hold(&mut self, r: &Renderer) -> bool {
        let wanted: Vec<_> = r.street_map.networks().filter(|t| !t.network.strokes.is_empty()).collect();
        if wanted.len() == self.tiles.len() && wanted.iter().zip(&self.tiles).all(|(w, t)| t.shows(w)) {
            return false;
        }
        let mut old = std::mem::take(&mut self.tiles);
        for want in wanted {
            let tile = match old.iter().position(|t| t.shows(want)) {
                Some(i) => old.swap_remove(i),
                None => {
                    let uniform = self.kit.uniform("street paint", &Uniform::default());
                    let mut strokes = Cow::from(&want.network.strokes);
                    if !want.cuts.is_empty() {
                        strokes.to_mut().retain(|s| !want.cuts.covers((s.ends[0] + s.ends[1]) * 0.5));
                    }
                    if want.decks != Decks::default() {
                        let mut kept = Vec::with_capacity(strokes.len());
                        for s in strokes.iter() {
                            if s.ink.below_deck() { want.decks.outside(s.ends, |part| kept.push(s.part(part))) } else { kept.push(*s) }
                        }
                        strokes = kept.into();
                    }
                    let runs = Run::collect(&strokes);
                    // A buffer can't be empty.
                    if strokes.is_empty() { strokes.to_mut().push(Stroke::zeroed()); }
                    Tile {
                        id: want.id, network: want.network.clone(), written: Uniform::default(), group: self.group(&uniform),
                        strokes: self.kit.vertices::<Stroke>("street paint", &strokes), uniform, runs, shown: vec![],
                        cuts: want.cuts.clone(), decks: want.decks.clone(),
                    }
                }
            };
            self.tiles.push(tile);
        }
        true
    }
}

impl Painter for Paint {
    fn scenery(&self) -> bool { true }

    #[cfg(feature = "native")]
    fn warm(&mut self, pass: &mut wgpu::RenderPass<'_>) {
        let group = self.group(&self.kit.uniform("street paint", &Uniform::default()));
        super::paint::warm_flat::<Stroke>(&self.kit, pass, &self.pipeline, &group);
    }

    fn ground(&self, pass: &mut wgpu::RenderPass<'_>) {
        if !self.shown || self.tiles.is_empty() {
            return;
        }
        pass.set_pipeline(&self.pipeline);
        for tile in self.tiles.iter().filter(|t| !t.shown.is_empty()) {
            pass.set_bind_group(1, &tile.group, &[]);
            pass.set_vertex_buffer(0, tile.strokes.slice(..));
            for range in &tile.shown { pass.draw(0..4, range.clone()); }
        }
    }
}

pub struct StreetPaint {
    painter: Option<Rc<RefCell<Paint>>>,
    parking: Rc<RefCell<ParkingPaint>>,
}

impl StreetPaint {
    pub fn new(parking: Rc<RefCell<ParkingPaint>>) -> Self {
        Self { painter: None, parking }
    }
}

impl SceneLayer for StreetPaint {
    fn name(&self) -> &'static str {
        "street paint"
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        // Compile with the ground before the first draw, even while waiting
        // for a map fix. The AP pane must also be ready if the map is off.
        let on = r.display_mode.uses_map() && !f.layers.has(Toggle::SignalsOnly);
        if self.painter.as_ref().is_some_and(|p| p.borrow().kit.target != r.target()) {
            r.remove_painter(&self.painter.take().expect("checked"));
        }
        if self.painter.is_none() && (cfg!(feature = "native") || on) {
            let kit = Kit::new(r);
            let lanes = r.pavement.as_ref().map_or_else(|| kit.solid([0; 4]), |p| p.lanes.clone());
            let scanned = self.parking.borrow_mut().seen_map(&kit);
            let p = Rc::new(RefCell::new(Paint::new(kit, lanes, scanned)));
            r.add_painter(p.clone());
            self.painter = Some(p);
        }
        let Some(painter) = &self.painter else { return };
        let on = on && !r.scenery.snap().preparing() && !r.mapped();
        let geo = f.pose.filter(|p| on && p.heading.is_finite()).and_then(|p| r.scenery.geo(&f.log.route, f.poses, Some(&p), f.time));
        let seen = r.pavement.as_ref().map(|p| (p.lanes.clone(), p.placement));
        let (Some(geo), Some((lanes, placement))) = (geo.filter(|g| g.presence > 0.), seen) else {
            if std::mem::take(&mut painter.borrow_mut().shown) { r.request_redraw(); }
            return;
        };
        let mut p = painter.borrow_mut();
        let mut changed = p.hold(r) || !p.shown;
        p.shown = true;
        if p.lanes != lanes {
            p.lanes = lanes;
            let groups: Vec<_> = p.tiles.iter().map(|t| p.group(&t.uniform)).collect();
            p.tiles.iter_mut().zip(groups).for_each(|(t, g)| t.group = g);
            changed = true;
        }
        let pixel = 2. * (r.camera.lens().fov_y() * 0.5).tan() / r.draw_size.1.max(1) as f32;
        let yielding = self.parking.borrow().yielding();
        let p = &mut *p;
        for tile in &mut p.tiles {
            let m = geo.enu_to_scene(tile.id.center());
            let uniform = Uniform {
                axes: [m.x_axis.x, m.x_axis.z, m.y_axis.x, m.y_axis.z],
                look: [m.w_axis.x, m.w_axis.z, geo.presence, pixel],
                lanes: placement,
                memory: yielding.memory,
                seen: yielding.seen,
                region: tile.network.region,
            };
            if uniform != tile.written {
                Run::select(&tile.runs, &uniform, &mut tile.shown);
                tile.written = uniform;
                p.kit.write(&tile.uniform, &uniform);
                changed = true;
            }
        }
        if changed {
            r.request_redraw();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(x: f32, y: f32) -> Stroke {
        Stroke { ends: [Vec2::new(x, y), Vec2::new(x + 12., y)], ..Stroke::zeroed() }
    }

    #[test]
    fn draw_ranges_keep_order_and_only_bridge_short_gaps() {
        let far = line(900., 12.);
        let near = line(-190., 0.); // Only one endpoint passes the shader's test.
        let mut strokes = vec![far, near, far, near];
        strokes.extend([far; 160]);
        strokes.extend([near, far]);
        let view = Uniform { axes: Mat2::IDENTITY.to_cols_array(), ..Default::default() };
        let runs = Run::collect(&strokes);
        let mut shown = vec![];
        Run::select(&runs, &view, &mut shown);
        assert_eq!(shown, [1..4, 164..165]);
        Run::select(&[], &view, &mut shown);
        assert!(shown.is_empty());
    }

    #[test]
    fn rotated_bounds_keep_every_stroke_with_an_endpoint_in_reach() {
        let strokes: Vec<_> = (-25..25).flat_map(|y| (-25..25).map(move |x| line(12. * x as f32, 12. * y as f32))).collect();
        let runs = Run::collect(&strokes);
        let mut shown = vec![];
        for angle in [0., 0.2, 0.8, 2.4] {
            let axes = Mat2::from_angle(angle) * Mat2::from_diagonal(Vec2::new(0.96, -1.01));
            let origin = Vec2::new(101., -88.);
            let view = Uniform { axes: axes.to_cols_array(), look: [origin.x, origin.y, 1., 0.], ..Default::default() };
            Run::select(&runs, &view, &mut shown);
            assert!(shown.iter().map(|r| r.len()).sum::<usize>() < strokes.len());
            for (i, s) in strokes.iter().enumerate() {
                if s.ends.iter().any(|&p| (axes * p + origin).length() <= 179.) {
                    assert!(shown.iter().any(|r| r.contains(&(i as u32))));
                }
            }
        }
    }
}
