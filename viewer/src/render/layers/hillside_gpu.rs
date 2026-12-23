//! Keeps [`Renderer::hillside`] and its texture current: asks for the terrain
//! tiles under the street map and shapes the ground again for a new map or
//! tile, and as the car learns more about the road's edges. Browser only.
use super::aerial::RoadMask;
use super::barriers::verge;
use super::hillside::{centre, Edge, Field, Level, Relief, Site, SIZE, SPAN, STEP};
use super::street_map::seen::Laid;
use crate::analysis::geo::GeoFrame;
use crate::analysis::pose::PoseSample;
use crate::analysis::terrain::smoothstep;
use crate::render::frame::{Frame, SceneLayer, Toggle};
use crate::render::quality::SceneryDetail;
use crate::render::renderer::{Pavement, Renderer};
use crate::render::turn::Job;
use crate::scenery::elevation::{grid, under, Heights};
use crate::scenery::{Source, TileId, TileState};
use glam::{Mat4, Vec2, Vec3, Vec3Swizzles};
use std::rc::Rc;

/// Rising less than this over a road doesn't show, metres.
const SEEN: f32 = 0.05;
/// Milliseconds between two shapes of the same land.
const PATIENCE: f64 = 1000.;
/// Half the width of the way we drive with its shoulder, metres.
const DRIVEN: f32 = 2.2;
/// Traffic is measured well this near, metres.
const NEAR: f32 = 35.;
/// The laid road's tile reaches this far, metres.
const LAID: f32 = 64.;

/// Something stood or drove here, in the pose plane.
struct Spot {
    at: [f64; 2],
    radius: f32,
    driven: bool,
}

#[derive(Default)]
pub struct Ground {
    /// None where the provider has nothing this fine.
    tiles: Vec<(TileId, Option<Heights>)>,
    spots: Vec<Spot>,
    relief: Option<Rc<Relief>>,
    /// The street map, the tiles and the way driven that `relief` shows.
    of: (u64, usize, usize),
    /// What the shape shown knew: the roadside, the spots and a recording's
    /// forecourts.
    knew: Option<verge::Mask>,
    spotted: usize,
    paved: Option<Rc<Vec<u8>>>,
    /// When `relief` was last shaped, None if not yet.
    shaped: Option<f64>,
    clock: f64,
}

/// Scene (x, z) to the pose plane, and back.
fn to_plane(pose: &PoseSample, [x, z]: [f32; 2]) -> [f64; 2] {
    let (s, c) = pose.heading.sin_cos();
    let (x, z) = (f64::from(x), f64::from(z));
    [pose.east + x * s - z * c, pose.north - x * c - z * s]
}

fn to_scene(pose: &PoseSample, [e, n]: [f64; 2]) -> Vec3 {
    let (s, c) = pose.heading.sin_cos();
    let (e, n) = (e - pose.east, n - pose.north);
    Vec3::new((e * s - n * c) as f32, 0., (-e * c - n * s) as f32)
}

impl Ground {
    /// Asks for the tiles under the map. True while one is on its way.
    fn load(&mut self, r: &mut Renderer, anchor: (f64, f64), playing: bool) -> bool {
        let wanted = under(anchor, f64::from(SPAN));
        self.tiles.retain(|t| wanted.contains(&t.0));
        let mut waiting = false;
        for id in wanted {
            if self.tiles.iter().any(|t| t.0 == id) { continue; }
            match r.scenery.optional(Source::Mapterhorn, id) {
                TileState::Ready(bytes) if r.turn.may(Job::Hills, playing) => self.tiles.push((id, Heights::decode(id, &bytes))),
                TileState::Missing => self.tiles.push((id, None)),
                TileState::Ready(_) | TileState::Pending => waiting = true,
                TileState::Failed => {}
            }
        }
        waiting
    }

    /// Notes the way we drive and other vehicles where the ground rises.
    fn look(&mut self, r: &Renderer, f: &Frame, pose: &PoseSample, inverse: Mat4) {
        let mut add = |at: [f32; 2], radius: f32, driven: bool| {
            if r.hillside.at(inverse.transform_point3(Vec3::new(at[0], 0., at[1])).xy().into()) <= SEEN { return; }
            let at = to_plane(pose, at);
            // The ground takes a second to follow.
            let known = |s: &Spot| s.driven == driven && s.radius > radius - 0.2 && (s.at[0] - at[0]).hypot(s.at[1] - at[1]) < 0.5;
            if !self.spots.iter().any(known) { self.spots.push(Spot { at, radius, driven }); }
        };
        // Live, the path ahead is a guess.
        let path = if f.live_edge { vec![] } else { RoadMask::route(f.log, f.poses, pose, f.time) };
        for w in path.windows(2) {
            let (a, b) = (Vec2::from(w[0]), Vec2::from(w[1]));
            let steps = (a.distance(b) / STEP).ceil().max(1.);
            for p in (0..steps as usize).map(|k| a.lerp(b, k as f32 / steps)).filter(|p| p.length() < SPAN / 4.) {
                add(p.into(), DRIVEN, true);
            }
        }
        for z in [0., -1.5, -3.] { add([0., z], DRIVEN, true); }
        for t in f.tracks.iter().chain(f.parked).filter(|t| super::lane_road::vehicle(t) && t.x.hypot(t.y) < NEAR) {
            let (s, c) = t.yaw.sin_cos();
            for along in [-0.33, 0., 0.33].map(|k| k * t.length) { add([-t.y + along * s, -t.x - along * c], 0.5 * t.width + 0.8, false); }
        }
    }

    /// The remembered edges on the field's cells, as the walls are drawn: a
    /// guard rail or the front of a house holds back no land.
    fn edges(map: &verge::Placement, place: Mat4) -> Vec<Edge> {
        let rows = map.rows();
        let middle = place.inverse().transform_point3(map.frame.w_axis.truncate()).xy();
        let mut out = vec![];
        for cell in 0..SIZE * SIZE {
            let at = centre(cell);
            if (at - middle).abs().max_element() > 46. { continue; }
            let p = place.transform_point3(at.extend(0.));
            let [u, v] = rows.map(|m| ((p.x * m[0] + p.z * m[1] + m[2]) * verge::SIZE as f32).floor());
            if [u, v].iter().any(|t| !(0. ..verge::SIZE as f32).contains(t)) { continue; }
            let [past, sure, height, _] = map.mask[v as usize * verge::SIZE + u as usize];
            // From half on returns support it (`verge::raster`).
            if sure < 180 { continue; }
            out.push(Edge { cell, past: (f32::from(past) - 128.) * (rows[1][3] / 127.), height: f32::from(height) / 127. });
        }
        out
    }

    /// Forecourts are as level as the road, up to the cells around them.
    fn courts<'a>(laid: &'a Laid<'a>, place: Mat4) -> impl Iterator<Item = Level> + 'a {
        let middle = place.inverse().transform_point3(Vec3::ZERO).xy();
        (0..SIZE * SIZE).map(centre).filter(move |at| (at - middle).abs().max_element() < LAID && laid.beside(place.transform_point3(at.extend(0.)).xz().into(), STEP))
            .map(|at| Level { at, radius: 0. })
    }

    fn follow(&mut self, r: &mut Renderer, f: &Frame, geo: &GeoFrame, on: bool, now: f64) {
        let pose = f.pose.filter(|p| p.heading.is_finite());
        let (Some(anchor), Some(pose), true) = (r.street_map.anchor(), pose, on) else {
            if !r.hillside.field.lift.is_empty() { r.hillside.replace(r.hillside.anchor, Field::default()); }
            (self.relief, self.of, self.knew, self.paved, self.shaped) = Default::default();
            return;
        };
        if !r.hillside.flat() { self.look(r, f, &pose, geo.enu_to_scene(r.hillside.anchor).inverse()); }
        if self.load(r, anchor, f.playing) { return r.request_redraw(); }

        let place = geo.enu_to_scene(anchor);
        let inverse = place.inverse();
        self.spots.retain(|s| (s.at[0] - pose.east).hypot(s.at[1] - pose.north) < f64::from(SPAN));
        let of = (r.street_map.revision, self.tiles.len(), self.spots.iter().filter(|s| s.driven).count());
        let another = (of.0, of.1) != (self.of.0, self.of.1);
        let waited = self.shaped.is_none_or(|at| (now - at).abs() >= PATIENCE);
        let levels = |spots: &[Spot], driven: bool| -> Vec<Level> {
            spots.iter().filter(|s| s.driven == driven).map(|s| Level { at: inverse.transform_point3(to_scene(&pose, s.at)).xy(), radius: s.radius }).collect()
        };
        if another || waited && of != self.of {
            if !r.turn.may(Job::Hills, f.playing) { return r.request_redraw(); }
            let heights: Vec<&Heights> = self.tiles.iter().filter_map(|t| t.1.as_ref()).collect();
            self.relief = if heights.is_empty() { None } else {
                Relief::new(Site::new(&r.street_map, anchor, grid(&heights, anchor, SIZE, f64::from(STEP)), &levels(&self.spots, true)))
            };
            (self.of, self.shaped) = (of, None);
            if self.relief.is_none() && !r.hillside.flat() { r.hillside.replace(anchor, Field::default()); }
        }
        let Some(relief) = &self.relief else { return };
        // The state on its way in, once most of it shows.
        let side = r.kerbs.iter().flatten().max_by(|a, b| a.opacity.total_cmp(&b.opacity)).cloned();
        let paved = r.pavement.as_ref().filter(|p| p.settled).and_then(|p| p.outline.clone());
        let news = side.as_ref().map(|s| Rc::as_ptr(&s.mask)) != self.knew.as_ref().map(Rc::as_ptr) || self.spotted != self.spots.len()
            || paved.as_ref().map(Rc::as_ptr) != self.paved.as_ref().map(Rc::as_ptr);
        if self.shaped.is_some() && !(news && waited) {
            // Paused, no other frame would come to show it.
            if news || of != self.of { r.request_redraw(); }
            return;
        }
        if !r.turn.may(Job::Hills, f.playing) { return r.request_redraw(); }
        let seen = side.as_ref().map_or(vec![], |s| Self::edges(s, place));
        let mut level = levels(&self.spots, false);
        if let Some(laid) = r.pavement.as_ref().and_then(Pavement::laid) { level.extend(Self::courts(&laid, place)); }
        let field = Field::new(relief, &seen, &level);
        (self.knew, self.spotted, self.paved, self.shaped) = (side.map(|s| s.mask), self.spots.len(), paved, Some(now));
        if anchor != r.hillside.anchor || field.differs(&r.hillside.field) {
            r.hillside.replace(anchor, field);
            r.request_redraw();
        }
    }
}

impl SceneLayer for Ground {
    fn name(&self) -> &'static str {
        "hillside"
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        let now = crate::render::now_ms();
        let passed = (now - std::mem::replace(&mut self.clock, now)).clamp(0., 100.) as f32 / 1000.;
        let on = f.layers.has(Toggle::Hills) && f.layers.has(Toggle::RealBuildings) && !f.layers.has(Toggle::SignalsOnly)
            && r.scenery_detail() != SceneryDetail::Off && r.parked.is_none();
        let old = r.lift.placement;
        r.lift.placement = [[0.; 4]; 2];
        let geo = if on || !r.hillside.flat() { r.scenery.geo(&f.log.route, f.poses, f.pose.as_ref(), f.time) } else { None };
        if let Some(geo) = geo {
            let fields = r.hillside.fields;
            self.follow(r, f, &geo, on, now);
            if r.hillside.fields != fields {
                r.lift.write(&r.gpu.queue, &r.hillside.before, &r.hillside.field.lift);
            } else if r.hillside.ease(Some(passed)) {
                r.request_redraw();
            }
            let trust = if r.display_mode.uses_map() { smoothstep(geo.presence.into(), 0.2, 0.4) } else { smoothstep(geo.quality.into(), 0.55, 0.75) };
            if !r.hillside.flat() { r.lift.placement = r.hillside.placement(&geo, trust as f32); }
        }
        if !on { (self.tiles, self.spots) = Default::default(); }
        if r.lift.placement != old { r.request_redraw(); }
    }
}
