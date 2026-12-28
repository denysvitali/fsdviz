//! Keeps [`Renderer::hillside`] and its texture current: asks for the terrain
//! tiles around the street map, finds how high the land and its roads lie for
//! a new map or tile, and shapes the ground again as the car learns more about
//! the road's edges.
use super::barriers::verge;
use super::hillside::roads::{Land, EVERY, REACH, WIDE};
use super::hillside::{centre, near, ways, Course, Draft, Edge, Field, Level, Relief, Site, DRIVEN, SPAN, STEP};
use super::laid::course::Seen;
use crate::analysis::geo::GeoFrame;
use crate::analysis::pose::PoseSample;
use crate::analysis::route::local_position;
use crate::analysis::terrain::smoothstep;
use crate::render::frame::{Frame, SceneLayer, Toggle};
use crate::render::quality::SceneryDetail;
use crate::render::renderer::{Pavement, Renderer};
use crate::render::turn::{Job, Turn};
use crate::scenery::elevation::{grid, under, Decoding, Heights};
use crate::scenery::{Source, TileId, TileState};
use glam::{Mat4, Vec2, Vec3, Vec3Swizzles};
use std::ops::ControlFlow;
use std::rc::Rc;

/// Rising less than this over a road doesn't show, metres.
const SEEN: f32 = 0.05;
/// Milliseconds between two shapes of the same land.
const PATIENCE: f64 = 1000.;
/// Live, the way ahead is a guess, and a course changes where positions stray.
/// The land is found again once it leads this far from the last one, within a
/// reach of the car. Metres.
const STRAYED: f32 = 6.;
const SOON: f32 = 120.;
/// While another field shows, the next takes a step after driving this far, or
/// at the latest after so long: it is ready well before the one after is due,
/// 48 m on, and no second gets all of its work. Metres and milliseconds.
const PACE: (f64, f64) = (2., 250.);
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

/// The relief in the making, a frame each.
enum Half {
    Heights(Vec<f32>),
    Places(Land),
    Surveyed(Land),
    Land(Rc<Land>),
    Site(Site),
    Draft(Draft),
}

#[derive(Default)]
pub struct Ground {
    /// None where the provider has nothing this fine.
    tiles: Vec<(TileId, Option<Heights>)>,
    /// Those that a worker decodes. None where the page has to.
    decoding: Vec<(TileId, Option<Decoding>)>,
    spots: Vec<Spot>,
    half: Option<Half>,
    relief: Option<Rc<Relief>>,
    /// The street map, the tiles, the route and the spots driven that these
    /// show.
    of: (u64, usize, u64, usize),
    /// The way it was found for, about its anchor, and the last course looked at.
    way: Vec<Vec2>,
    looked: Option<Rc<Course>>,
    /// What the shape shown knew: the roadside, the spots and a recording's
    /// forecourts.
    knew: Option<verge::Mask>,
    spotted: usize,
    paved: Option<u32>,
    /// When `relief` was last shaped, None if not yet.
    shaped: Option<f64>,
    /// Metres driven and the time at the last step of `half`.
    stepped: (f64, f64),
    clock: f64,
    /// Playhead and whether this replay uses only past data.
    replay: Option<(f64, bool)>,
}

/// Scene (x, z) to the pose plane, and back.
fn to_plane(pose: &PoseSample, [x, z]: [f32; 2]) -> [f64; 2] {
    let (s, c) = pose.heading.sin_cos();
    let (x, z) = (f64::from(x), f64::from(z));
    [pose.east + x * s - z * c, pose.north - x * c - z * s]
}

fn to_scene(pose: &PoseSample, at: [f64; 2]) -> Vec3 {
    let [x, z] = pose.to_scene(at);
    Vec3::new(x as f32, 0., z as f32)
}

impl Ground {
    /// A seek or a change to the look-ahead policy replaces the evidence
    /// about the road. Keep the survey tiles, never a strip flattened by
    /// traffic or by our own tyres later in the drive.
    fn resume(&mut self, time: f64, causal: bool) -> bool {
        let last = self.replay.replace((time, causal));
        if !last.is_some_and(|(t, was)| was != causal || !(0.0..=2.0).contains(&(time - t))) { return false; }
        *self = Self {
            tiles: std::mem::take(&mut self.tiles),
            decoding: std::mem::take(&mut self.decoding),
            clock: self.clock, replay: self.replay,
            ..Self::default()
        };
        true
    }

    /// The heights of a tile once they are decoded, None of them if it is broken.
    fn decoded(&mut self, turn: &mut Turn, id: TileId, webp: &[u8]) -> Option<Option<Heights>> {
        let at = self.decoding.iter().position(|d| d.0 == id).unwrap_or_else(|| {
            self.decoding.push((id, Decoding::begin(id, webp)));
            self.decoding.len() - 1
        });
        if let Some(job) = &self.decoding[at].1 {
            match job.done()? {
                Some(heights) => return Some(Some(heights)),
                None => self.decoding[at].1 = None,
            }
        }
        turn.may(Job::Hills).then(|| Heights::decode(id, webp))
    }

    /// Asks for the tiles under the map. True while one is on its way.
    fn load(&mut self, r: &mut Renderer, anchor: (f64, f64)) -> bool {
        let wanted = under(anchor, 2. * f64::from(REACH));
        self.tiles.retain(|t| wanted.contains(&t.0));
        let mut waiting = false;
        for &id in &wanted {
            if self.tiles.iter().any(|t| t.0 == id) { continue; }
            match r.scenery.optional(Source::Mapterhorn, id) {
                TileState::Ready(bytes) => match self.decoded(&mut r.turn, id, &bytes) {
                    Some(heights) => self.tiles.push((id, heights)),
                    None => { waiting = true; r.request_redraw(); }
                },
                TileState::Missing => self.tiles.push((id, None)),
                // Its arrival wakes a paused page. Until then nothing changes.
                TileState::Pending => waiting = true,
                TileState::Failed => {}
            }
        }
        self.decoding.retain(|d| wanted.contains(&d.0) && !self.tiles.iter().any(|t| t.0 == d.0));
        waiting
    }

    /// Notes other vehicles where the ground rises, and our own: a recording's
    /// route is level from the start, live nobody knows it. A vehicle on a
    /// road above ours is up there ([`Renderer::ground_at`]).
    fn look(&mut self, r: &Renderer, f: &Frame, pose: &PoseSample, inverse: Mat4) {
        let mut add = |at: [f32; 2], radius: f32, driven: bool| {
            let there = inverse.transform_point3(Vec3::new(at[0], 0., at[1])).xy();
            if r.hillside.at(there.into()) <= SEEN || !driven && r.hillside.field.carries(there) { return; }
            let at = to_plane(pose, at);
            // The ground takes a second to follow.
            let known = |s: &Spot| s.driven == driven && s.radius > radius - 0.2 && (s.at[0] - at[0]).hypot(s.at[1] - at[1]) < 0.5;
            if !self.spots.iter().any(known) { self.spots.push(Spot { at, radius, driven }); }
        };
        if f.live_edge { for z in [0., -1.5, -3.] { add([0., z], DRIVEN, true); } }
        // A box on a driveway has no measured elevation. Do not excavate
        // a level pad through an entire hillside on first detection.
        // Only a vehicle travelling on our road can confirm its surface.
        let speed = f.log.speed.sample(f.time).copied().map(f64::from);
        let turn = f.log.motion.sample(f.time).map(|m| f64::from(m.yaw_rate));
        for t in f.tracks.iter().filter(|t| super::lane_road::vehicle(t) && t.x.hypot(t.y) < NEAR) {
            if !crate::analysis::velocity::velocity(t, speed, turn).speed.is_some_and(|v| v > 6.) { continue; }
            let (s, c) = t.yaw.sin_cos();
            for along in [-0.33, 0., 0.33].map(|k| k * t.length) { add([-t.y + along * s, -t.x - along * c], 0.5 * t.width + 0.8, false); }
        }
    }

    /// The way we drive about the anchor. Live, on along the road we are on.
    /// A recording has a course only where its positions stray from the road.
    fn route(r: &Renderer, f: &Frame, anchor: (f64, f64)) -> Vec<Vec2> {
        let to = |(e, n): (f64, f64)| Vec2::new(e as f32, n as f32);
        let way: Vec<Vec2> = if f.live_edge || !r.hillside.way.line.is_empty() {
            let by = to(local_position(anchor, r.hillside.way.anchor));
            r.hillside.way.line.iter().map(|&p| p + by).collect()
        } else {
            r.driven.way(EVERY.into()).map(|at| to(local_position(anchor, at))).collect()
        };
        way.into_iter().filter(|p| p.abs().max_element() < REACH).collect()
    }

    /// Whether the way about the anchor leads off the one the land was found
    /// for, near the car.
    fn strayed(&self, way: &[Vec2], car: Vec2) -> bool {
        way.iter().filter(|p| p.distance(car) < SOON).any(|p| {
            !self.way.windows(2).any(|w| {
                let along = w[1] - w[0];
                p.distance(w[0] + along * ((*p - w[0]).dot(along) / along.length_squared().max(1e-6)).clamp(0., 1.)) < STRAYED
            })
        })
    }

    /// The remembered edges on the field's cells, as the walls are drawn: a
    /// guard rail or the front of a house holds back no land.
    fn edges(map: &verge::Placement, place: Mat4) -> Vec<Edge> {
        let rows = map.rows();
        let middle = place.inverse().transform_point3(map.frame.w_axis.truncate()).xy();
        let mut out = vec![];
        for cell in near(middle, 46.) {
            let p = place.transform_point3(centre(cell).extend(0.));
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
    fn courts<'a>(laid: &'a Seen<'a>, place: Mat4) -> impl Iterator<Item = Level> + 'a {
        let middle = place.inverse().transform_point3(Vec3::ZERO).xy();
        near(middle, LAID).map(centre).filter(move |at| laid.beside(place.transform_point3(at.extend(0.)).xz().into(), STEP))
            .map(|at| Level { at, radius: 0. })
    }

    /// Nothing says how high the land is.
    fn flatten(&mut self, r: &mut Renderer, anchor: (f64, f64)) {
        self.relief = None;
        if !r.hillside.flat() { r.hillside.replace(anchor, Field::default()); }
    }

    fn follow(&mut self, r: &mut Renderer, f: &Frame, geo: &GeoFrame, on: bool, now: f64) {
        let pose = f.pose.filter(|p| p.heading.is_finite());
        let (Some(anchor), Some(pose), true) = (r.street_map.anchor(), pose, on) else {
            if !r.hillside.field.lift.is_empty() { r.hillside.replace(r.hillside.anchor, Field::default()); }
            (self.half, self.relief, self.of, self.knew, self.paved, self.shaped) = Default::default();
            r.hillside.coming = None;
            return;
        };
        if self.relief.is_some() && !r.hillside.flat() { self.look(r, f, &pose, geo.enu_to_scene(r.hillside.anchor).inverse()); }
        if self.load(r, anchor) { return; }

        let place = geo.enu_to_scene(anchor);
        let inverse = place.inverse();
        self.spots.retain(|s| (s.at[0] - pose.east).hypot(s.at[1] - pose.north) < f64::from(SPAN));
        let of = (r.street_map.revision(), self.tiles.len(), if f.live_edge { 0 } else { r.driven.version }, self.spots.iter().filter(|s| s.driven).count());
        let waited = self.shaped.is_none_or(|at| (now - at).abs() >= PATIENCE);
        let mut another = (of.0, of.1, of.2) != (self.of.0, self.of.1, self.of.2);
        // What was just found shows first, or a way that keeps changing would
        // never let any.
        let shown = self.shaped.is_some() || self.relief.is_none();
        if !another && waited && shown && self.half.is_none() && !self.looked.as_ref().is_some_and(|w| Rc::ptr_eq(w, &r.hillside.way)) {
            self.looked = Some(r.hillside.way.clone());
            another = self.strayed(&Self::route(r, f, anchor), inverse.transform_point3(Vec3::ZERO).xy());
        }
        let levels = |spots: &[Spot], driven: bool| -> Vec<Level> {
            spots.iter().filter(|s| s.driven == driven).map(|s| Level { at: inverse.transform_point3(to_scene(&pose, s.at)).xy(), radius: s.radius }).collect()
        };
        // Don't starve the survey by restarting it for every new tyre
        // position. Incorporate the latest driven strip at the Site step.
        // A map lasts 48 m. Make progress even when all the frames in
        // the next two metres are busy. One step still takes one frame.
        // After a jump the one shown is of another place: don't take turns.
        let gone = !r.hillside.flat() && geo.to_scene(r.hillside.anchor.0, r.hillside.anchor.1).length() > SPAN / 4.;
        let due = gone || (pose.meters - self.stepped.0).abs() >= PACE.0 || (now - self.stepped.1).abs() >= PACE.1;
        if another || self.half.is_none() && waited && of != self.of {
            if !r.turn.may_or_due(Job::Hills, due) { return r.request_redraw(); }
            self.stepped = (pose.meters, now);
            let heights: Vec<&Heights> = self.tiles.iter().filter_map(|t| t.1.as_ref()).collect();
            self.half = (!heights.is_empty()).then(|| Half::Heights(grid(&heights, anchor, WIDE, f64::from(STEP))));
            (self.of, self.shaped, r.hillside.coming) = (of, None, None);
            self.way = Self::route(r, f, anchor);
            if self.half.is_none() { self.flatten(r, anchor); } else { return r.request_redraw(); }
        }
        let surveying = self.half.is_some();
        if surveying {
            if !due && f.playing && !r.hillside.flat() || !r.turn.may_or_due(Job::Hills, due) { return r.request_redraw(); }
            self.stepped = (pose.meters, now);
        }
        while let Some(half) = self.half.take() {
            self.half = Some(match half {
                Half::Heights(heights) => {
                    let car = [inverse.transform_point3(Vec3::ZERO).xy(), inverse.transform_vector3(Vec3::NEG_Z).xy()];
                    Half::Places(Land::new(heights, ways(&r.street_map, anchor), self.way.clone(), car))
                }
                Half::Places(land) => match land.surveyed() {
                    Some(land) => Half::Surveyed(land),
                    None => { self.flatten(r, anchor); break }
                },
                Half::Surveyed(land) => {
                    let land = Rc::new(land.raised());
                    r.hillside.coming = Some((anchor, land.clone()));
                    Half::Land(land)
                }
                Half::Land(land) => {
                    let driven = levels(&self.spots, true);
                    self.of.3 = driven.len();
                    Half::Site(Site::new(&r.street_map, land, &driven))
                }
                Half::Site(site) => Half::Draft(Draft::new(site)),
                Half::Draft(draft) => match draft.step() {
                    ControlFlow::Break(relief) => { self.relief = Some(relief); break }
                    ControlFlow::Continue(draft) => Half::Draft(draft),
                },
            });
            if !r.turn.more(crate::render::now_ms()) { return r.request_redraw(); }
        }
        let Some(relief) = &self.relief else { return };
        // The state on its way in, once most of it shows.
        let side = r.kerbs.iter().flatten().max_by(|a, b| a.opacity.total_cmp(&b.opacity)).cloned();
        let paved = r.pavement.as_ref().and_then(|p| Some(p.course.as_ref()?.version));
        let news = side.as_ref().map(|s| Rc::as_ptr(&s.mask)) != self.knew.as_ref().map(Rc::as_ptr) || self.spotted != self.spots.len()
            || paved != self.paved;
        if self.shaped.is_some() && !(news && waited) {
            // Paused, no other frame would come to show it.
            if news || of != self.of { r.request_redraw(); }
            return;
        }
        if !r.turn.may_or_due(Job::Hills, due && !surveying) { return r.request_redraw(); }
        self.stepped = (pose.meters, now);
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
        if f.seekable && self.resume(f.time, f.live_edge) { r.hillside.coming = None; }
        let now = crate::render::now_ms();
        let passed = (now - std::mem::replace(&mut self.clock, now)).clamp(0., 100.) as f32 / 1000.;
        let on = f.layers.has(Toggle::Hills) && f.layers.has(Toggle::RealBuildings) && !f.layers.has(Toggle::SignalsOnly)
            && r.scenery_detail() != SceneryDetail::Off && r.parked.is_none();
        let old = r.lift.placement;
        r.lift.placement = [[0.; 4]; 2];
        if r.mapped() {
            // The map's own ground bends the scene.
            let grade = &r.lift.grade;
            let cover = r.world.as_ref().map_or(0., |w| w.cover());
            if r.camera.climb(cover, |p| grade.at(p)) || old != r.lift.placement { r.request_redraw(); }
            return;
        }
        let draped = r.lift.grade.draped();
        r.lift.grade.level();
        let geo = if on || !r.hillside.flat() { r.scenery.geo(&f.log.route, f.poses, f.pose.as_ref(), f.time) } else { None };
        if let Some(geo) = geo {
            let fields = r.hillside.fields;
            self.follow(r, f, &geo, on, now);
            // Paused, show the result and not the way there.
            let passed = (f.playing || !f.seekable).then_some(passed);
            let another = r.hillside.fields != fields;
            if another || draped {
                r.lift.write(&r.gpu.queue, &r.hillside.before, &r.hillside.field.lift);
                r.lift.grade.write(&r.gpu.queue, &r.hillside);
            }
            if !(another && passed.is_some()) && r.hillside.ease(passed) { r.request_redraw(); }
            let trust = if r.display_mode.uses_map() { smoothstep(geo.presence.into(), 0.2, 0.4) } else { smoothstep(geo.quality.into(), 0.55, 0.75) };
            if !r.hillside.flat() {
                r.lift.placement = r.hillside.placement(&geo, trust as f32);
                r.lift.grade.place(&r.hillside, &geo, trust as f32);
            }
        }
        let grade = &r.lift.grade;
        if r.camera.climb(0., |p| grade.at(p)) { r.request_redraw(); }
        if !on { (self.tiles, self.decoding, self.spots) = Default::default(); }
        if r.lift.placement != old { r.request_redraw(); }
    }
}

#[test]
fn replay_seeks_keep_the_tiles_but_never_the_future_road() {
    let mut ground = Ground::default();
    let tile = TileId::containing(47.377_f64.to_radians(), 8.54_f64.to_radians(), 15);
    ground.tiles.push((tile, None));
    assert!(!ground.resume(7., true));
    for (t, causal) in [(3., true), (3., false), (3., true), (20., true)] {
        ground.spots.push(Spot { at: [4., 3.], radius: DRIVEN, driven: true });
        ground.half = Some(Half::Heights(vec![1.]));
        ground.way.push(Vec2::X);
        assert!(ground.resume(t, causal));
        assert_eq!(ground.tiles[0].0, tile);
        assert!(ground.spots.is_empty() && ground.half.is_none() && ground.way.is_empty());
        assert!(!ground.resume(t, causal));
        assert!(!ground.resume(t + 0.05, causal));
    }
}
