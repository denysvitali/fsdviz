//! The parking layer, and the markings it keeps for the road.
use super::decoder::{Decoder, Done, Raw, ScanKey, Want};
use super::*;
use crate::analysis::parking::{feed::Feed, marks::Mark, memory::Place, surface_center, tracer::{Trace, SEEN, SEEN_STEP}, BAY_COLOR, CONTOUR_COLOR, SURFACE};
use crate::analysis::pose::relative;
use crate::analysis::signs::{is_arrow, Symbol};
use crate::log::model::Log;
use crate::render::frame::{Frame, SceneLayer, Toggle};
use crate::render::glb::Part;
use crate::render::layers::env_gpu::Kit;
use crate::render::layers::traffic_mesh::{set_instances, unit_box, unit_quad, unlit};
use crate::render::material::{Alpha, MaterialParams};
use crate::render::model::GpuModel;
use crate::render::renderer::{ModelId, Renderer};
use crate::render::texture;
use crate::render::uniforms::Instance;
use glam::Vec2;
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::Arc;

/// Scans to fold at once while catching up after a seek.
const BATCH: usize = 8;
/// While driving, folding can be a scan or two late.
const BEHIND: usize = 3;
/// The surface paint plane, 3.75 cm cells, rows from the far forward bound.
fn surface_model(r: &mut Renderer) -> (ModelId, wgpu::Texture) {
    let (w, h) = (SURFACE[0] as f32 * 0.0375, SURFACE[1] as f32 * 0.0375);
    let positions = [[-w / 2.0, 0.0, -h / 2.0], [w / 2.0, 0.0, -h / 2.0], [-w / 2.0, 0.0, h / 2.0], [w / 2.0, 0.0, h / 2.0]];
    let part = Part::from_arrays(&positions, &[[0.0, 1.0, 0.0]; 4], &[[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]], &[0, 2, 1, 1, 2, 3]);
    let texture = texture::pixel_texture(&r.gpu.device, SURFACE[0] as u32, SURFACE[1] as u32, wgpu::TextureFormat::Rgba8UnormSrgb);
    let view = texture.create_view(&Default::default());
    let params = MaterialParams {
        paint: true, alpha: Alpha::Blend, base_texture: Some(0), order: 2, ..unlit(true)
    };
    let model = GpuModel::from_parts(&r.uploader(), &[(part, params)], Some(&view));
    (r.add_model(model), texture)
}

struct Models {
    strips: ModelId,
    cubes: ModelId,
    surface: Option<(ModelId, wgpu::Texture)>,
}

/// An outline this close to a reported symbol is that symbol, metres.
const SYMBOL: f32 = 2.5;

/// The revision and centre that a field under the markings is for.
type Under = (u64, Vec2);

/// The markings around the car, for the layers that draw or respect them.
#[derive(Default)]
pub struct ParkingPaint {
    trace: Trace,
    /// The memory in the scene, while its paint is near.
    place: Option<Place>,
    field: Option<(Under, Rc<[u8]>)>,
    strokes: Option<(u64, paving::Placement)>,
    /// A raw scan's plane, drawn on the ground the road decides.
    raw: Option<(ModelId, Option<Instance>)>,
    /// Where the scans have looked, as last uploaded.
    seen: Option<(wgpu::Texture, Arc<[u8]>)>,
    /// Arrows reported around the car, in the memory.
    pub arrows: Vec<Vec2>,
}

/// What a shader needs to yield to remembered paint (`remembered` in
/// env_common.wgsl).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Yielding {
    pub memory: [f32; 4],
    pub seen: [f32; 4],
}

impl ParkingPaint {
    /// The paint to draw, and which of its marks to leave out.
    pub fn remembered(&self) -> Option<(&Trace, Vec<usize>)> {
        self.place.map(|_| (&self.trace, self.named()))
    }

    /// The map of observed ground. The texture stays the same one.
    pub fn seen_map(&mut self, kit: &Kit) -> wgpu::TextureView {
        let (texture, held) = self.seen.get_or_insert_with(|| {
            (kit.field_texture(SEEN as u32, SEEN as u32, wgpu::TextureFormat::R8Unorm, None), Arc::default())
        });
        if self.trace.seen.len() == SEEN * SEEN && !Arc::ptr_eq(held, &self.trace.seen) {
            *held = self.trace.seen.clone();
            kit.write_mask(texture, held);
        }
        texture.create_view(&Default::default())
    }

    pub fn yielding(&self) -> Yielding {
        self.place.map_or_else(Yielding::default, |p| Yielding {
            memory: [p.turn.x, p.turn.y, p.at.x, p.at.y],
            seen: [self.trace.corner.x, self.trace.corner.y, 1. / (SEEN as f32 * SEEN_STEP), 1.],
        })
    }

    /// Markings are evidence of paving. Between scans, lanes traced from
    /// the current points packet support a narrower margin.
    pub fn pavement(&mut self) -> Option<paving::Placement> {
        let Some(place) = self.place.filter(|_| !self.trace.marks.is_empty()) else {
            let (_, p) = self.strokes.as_ref()?;
            return Some(paving::Placement { rows: p.rows, field: p.field.clone() });
        };
        let centre = (place.inverse().at / 3.).round() * 3.;
        let key = (self.trace.revision, centre);
        if self.field.as_ref().is_none_or(|(k, _)| *k != key) {
            let lines: Vec<_> = self.trace.marks.iter().flat_map(Mark::spine).map(|l| l.map(|p| (p - centre).to_array())).collect();
            self.field = Some((key, paving::strokes(&lines).into()));
        }
        let at = place.point(centre);
        let rows = paving::rows([place.turn.x, place.turn.y, at.x, at.y], 1.);
        self.field.as_ref().map(|(_, field)| paving::Placement { rows, field: field.clone() })
    }

    /// Both ends of the nearest crossing in the scene.
    pub fn crossing(&self) -> Option<[Vec2; 2]> {
        let place = self.place?;
        self.trace.marks.iter()
            .filter_map(|m| if let Mark::Zebra(z) = m { Some(z.ends().map(|p| place.point(p))) } else { None })
            .min_by(|a, b| (a[0] + a[1]).length().total_cmp(&(b[0] + b[1]).length()))
    }

    /// Whether the scans already show a reported symbol. Not an arrow
    /// they only have the blurred outline of: that gives way.
    pub fn shows(&mut self, s: &Symbol) -> bool {
        let Some(place) = self.place else { return false };
        let at = s.position();
        let p = place.inverse().point(Vec2::new(at[0] as f32, at[2] as f32));
        let near = |m: &&Mark| m.symbol().is_some_and(|c| c.distance(p) < SYMBOL);
        if !is_arrow(s.kind) { return self.trace.marks.iter().any(|m| near(&m)); }
        self.arrows.push(p);
        self.trace.marks.iter().filter(near).any(|m| !matches!(m, Mark::Shape(_)))
    }

    /// The marks to leave out, because an arrow is drawn there.
    fn named(&self) -> Vec<usize> {
        let arrow = |m: &Mark| matches!(m, Mark::Shape(_)) && m.symbol().is_some_and(|c| self.arrows.iter().any(|p| c.distance(*p) < SYMBOL));
        (0..self.trace.marks.len()).filter(|&i| arrow(&self.trace.marks[i])).collect()
    }

    pub fn apply(&mut self, r: &mut Renderer, f: &Frame, asphalt: bool, slot: &crate::render::layers::paint::PaintSlot) {
        if self.place.is_none() && f.live_edge && !f.layers.raw_raster()
            && f.layers.render_mode().uses_map() && slot.measured() {
            let rows = paving::rows(slot.uniform_value.place, 1.);
            match &mut self.strokes {
                Some((key, p)) if *key == slot.revision => p.rows = rows,
                _ => {
                    let field = paving::strokes(&slot.lines).into();
                    self.strokes = Some((slot.revision, paving::Placement { rows, field }));
                }
            }
        } else {
            self.strokes = None;
        }
        if let Some((id, plane)) = self.raw {
            let plane = plane.map(|p| if asphalt { p } else { p.with_tint(crate::render::layers::paint::GRAPHITE) });
            set_instances(r, id, plane.as_slice());
        }
    }
}

/// Contour, bays and parking scans.
#[derive(Default)]
pub struct Parking {
    models: Option<Models>,
    decoder: Decoder,
    feed: Feed,
    /// The memory after the last scan folded. The one on display stays
    /// while a seek or a long run builds the next from the start.
    latest: Trace,
    waiting: bool,
    raw: Option<Raw>,
    /// Shared with the road, which draws the markings.
    pub paint: Rc<RefCell<ParkingPaint>>,
}

impl Parking {
    /// Folds the next scans, and shows the memory once it is up to date.
    /// Half of the scans would show half a marking after a seek.
    fn remember(&mut self, f: &Frame, want: bool) {
        let (restart, rest) = self.feed.rest(self.latest.done);
        self.waiting = want && !rest.is_empty();
        let mut paint = self.paint.borrow_mut();
        let ready = self.feed.owns(self.latest.done) && rest.len() < BEHIND;
        if ready && paint.trace.done != self.latest.done { paint.trace = self.latest.clone(); }
        let origin = self.feed.origin(f.log).filter(|_| want && self.feed.owns(paint.trace.done));
        paint.place = origin.filter(|_| f.pose.is_some())
            .map(|o| paint.trace.place.then(relative(Some(&o), f.pose.as_ref()).into()));
        if self.waiting && !self.decoder.busy {
            let batch = rest[..rest.len().min(BATCH)].to_vec();
            self.decoder.submit(f, Want::Fold(restart, batch));
        }
    }
}

impl SceneLayer for Parking {
    fn name(&self) -> &'static str {
        "parking"
    }

    fn observe(&mut self, log: &Log, time: f64, live: bool) {
        self.feed.follow(log, time, live);
    }

    fn status(&self, out: &mut crate::render::frame::Status) {
        out.loading_surface = self.decoder.busy || self.waiting;
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        let models = self.models.get_or_insert_with(|| {
            let up = r.uploader();
            Models {
                strips: r.add_model(GpuModel::from_part(&up, &unit_quad(), MaterialParams { paint: true, ..unlit(true) })),
                cubes: r.add_model(GpuModel::from_part(&up, &unit_box(), MaterialParams { paint: true, ..unlit(false) })),
                surface: None,
            }
        });
        let mut strips: Vec<Instance> = vec![];
        // Park assist redraws the contour tinted by clearance.
        if f.layers.has(Toggle::Proximity) && !crate::render::layers::clearance::active(f) {
            f.log.with_proximity_sample(f.time, |ring, _| {
                strips.extend(contour_strips(ring).into_iter().map(|m| Instance::new(m).with_tint(CONTOUR_COLOR)));
            });
        }
        if f.layers.has(Toggle::Autopark) {
            if let Some(i) = f.log.autopark.sample(f.time) {
                strips.extend(bay_strips(f.log.autopark.items(i)).into_iter().map(|m| Instance::new(m).with_tint(BAY_COLOR)));
            }
        }
        set_instances(r, models.strips, &strips);

        // Diagnostics show the latest scan, Road markings the memory.
        let (volume, lines) = (f.layers.has(Toggle::Parking), f.layers.has(Toggle::Lanes));
        let raw = volume || lines && (f.layers.has(Toggle::SignalsOnly) || f.layers.raw_raster());
        // A paused view catches up in its idle time, playback a step per
        // frame. A capture only ever waits for the result.
        let spare = if cfg!(feature = "capture") { f64::INFINITY } else if f.playing || !f.seekable { 0. } else { 24. };
        let until = crate::render::now_ms() + spare;
        while let Some(done) = self.decoder.step(until) {
            match done {
                Done::Raw(scan) => {
                    if let Some(mask) = &scan.mask {
                        let (_, texture) = models.surface.get_or_insert_with(|| surface_model(r));
                        texture::write_pixels(&r.gpu.queue, texture, mask);
                    }
                    self.raw = Some(scan);
                    r.request_redraw();
                }
                Done::Trace(trace) => {
                    self.latest = trace;
                    r.request_redraw();
                }
            }
        }
        self.observe(f.log, f.time, !f.seekable);
        self.remember(f, lines && !raw);

        let models = self.models.as_ref().expect("built above");
        let (mut cubes, mut plane) = (vec![], None);
        let key = ScanKey::at(f.log, f.time, volume).filter(|_| raw);
        if let Some(key) = key {
            if self.raw.as_ref().is_none_or(|s| s.key != key) && !self.decoder.busy {
                self.decoder.submit(f, Want::Raw(key));
            }
        }
        if let Some(scan) = self.raw.as_ref().filter(|s| raw && s.key.volume == volume) {
            if let Some((frame, place)) = scan.key.place(f) {
                let cell = Mat4::from_scale(Vec3::new(0.086, 0.051, 0.086));
                cubes = scan.voxels.iter()
                    .map(|&(p, c)| Instance { tint: [c[0], c[1], c[2], 1.0], ..Instance::new(place * Mat4::from_translation(p) * cell) })
                    .collect();
                if lines && scan.mask.is_some() {
                    let [x, y, z] = surface_center(&frame.surface);
                    plane = Some(Instance::new(place * Mat4::from_translation(Vec3::new(x as f32, y as f32, z as f32))));
                }
            }
        }
        self.paint.borrow_mut().raw = models.surface.as_ref().map(|m| (m.0, plane));
        set_instances(r, models.cubes, &cubes);
        // A paused replay still polls the decoder every frame. Only
        // its results above can change the picture while we wait.
        if self.waiting && (f.playing || !f.seekable) { r.request_redraw(); }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::{parking::marks::Shape, signs::road_symbols};
    use crate::log::Landmark;

    #[test]
    fn a_reported_arrow_replaces_its_blurred_outline_alone() {
        let marks = [Vec2::new(0., -10.), Vec2::new(3.4, -10.)].map(|c| Mark::Shape(Shape::at(c)));
        let mut paint = ParkingPaint { trace: Trace { marks: marks.into(), ..Default::default() }, place: Some(Place::default()), ..Default::default() };
        // In the lane ahead, `x` metres away.
        let mut report = |kind, x| {
            let item = Landmark { kind, x, y: 0., dimensions: [0.; 3], height: 0., yaw: 0., value: 0, id: 0 };
            paint.arrows.clear();
            let shown = paint.shows(&road_symbols(&[item])[0]);
            (shown, paint.remembered().unwrap().1)
        };
        assert_eq!(report(49, 11.), (false, vec![0]));
        assert_eq!(report(49, 20.), (false, vec![]));
        // What the car can't name stays as the scans saw it.
        assert_eq!(report(0, 11.), (true, vec![]));
    }
}
