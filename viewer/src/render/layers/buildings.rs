//! Mapped buildings and overpasses around the car (docs/scenery.md § Buildings):
//! z14 OpenFreeMap and optional Overture tiles within `building_radius`, decoded off the
//! frame (a worker thread natively, one tile per frame in the browser),
//! planned once (buildings_mesh.rs), meshed chunk by chunk nearest first
//! under a per-frame and a total vertex budget, placed every frame by the
//! GPS registration and faded by its quality. Walls give way to the road
//! that was driven (buildings_fit.rs). Settled tiles push the
//! illustrative town and farmhouses out ([`Cover`]). Shadows in Full
//! on full-detail browser scenes and non-live views; nothing at `SceneryDetail::Off`, in the Park studio or
//! with the toggle off.
use super::{aerial, bridges::{Look, Overpasses}};
use super::buildings_fit::{self, cover::CoverLink, Affine2, TileFit};
use super::buildings_gpu::BuildingsPainter;
use super::buildings_mesh::{map, mesh_chunk, tile_bounds, ChunkMesh, CHUNKS};
use super::env_gpu::Kit;
use super::env_mesh::to_world;
use crate::analysis::geo::GeoFrame;
use crate::analysis::manoeuvre::{departure_weight, manoeuvring};
use crate::analysis::open_road::OpenRoad;
use crate::render::frame::{Frame, SceneLayer, Toggle};
use crate::render::haze::{nearness, Source};
use crate::render::quality::{Quality, SceneryDetail, BROWSER_DETAIL};
use crate::render::renderer::{Pavement, Renderer};
use crate::render::turn::Job;
use crate::scenery::{course, nearby::Theme, section::Section, snap::Nudge, street, tile as grid, TileId, TileKind, TileState};
use crate::ui::layers::DisplayMode;
use std::cell::{OnceCell, RefCell};
use std::collections::BTreeMap;
use std::rc::Rc;

mod decode;
mod residency;
mod tile;

use residency::{Residency, Slot};
use tile::{Base, Data, Tile};
#[cfg(target_arch = "wasm32")]
use tile::{Detail, PATIENCE_MS};

const ZOOM: u8 = 14;
/// Tiles kept decoded (Full radius needs up to 9).
const MAX_TILES: usize = 12;
/// Vertices meshed per frame (about a millisecond), at least one chunk.
const FRAME_VERTICES: usize = 32 * 1024;
/// The 3D map's chunks cost more. A dense one takes a frame of its own.
const MAP_FRAME_VERTICES: usize = 16 * 1024;
/// Farther chunks of the 3D map leave out details finer than a pixel or
/// two (map.rs) until they come this near, metres.
const FINE: f64 = 140.0;
/// Chunks stay until this far past the radius, metres.
const HYSTERESIS: f64 = 120.0;
/// Below this registration quality nothing is drawn.
const MIN_FADE: f32 = 0.02;
/// Stretches of new road held against the buildings in a frame, and more while
/// there is time.
const LOOKS: usize = 2;

/// The replay map can show the skyline beyond the ground tiles. Keep the
/// same nearest-first budget so a dense city sacrifices distant blocks first.
fn building_radius(detail: SceneryDetail, quality: Quality, mode: DisplayMode, recorded: bool) -> f64 {
    if recorded && mode.uses_map() && quality == Quality::Full && detail == SceneryDetail::Full {
        540.
    } else {
        detail.radius()
    }
}

/// Total vertices resident for a detail level (28 B each plus indices).
fn total_vertices(detail: SceneryDetail) -> usize {
    match detail {
        SceneryDetail::Off => 0,
        SceneryDetail::Near => 320 * 1024,
        SceneryDetail::Full => 640 * 1024,
    }
}

/// Inputs that change what is drawn; an unchanged frame does nothing.
#[derive(Clone, Copy, PartialEq)]
struct Signature {
    eye: glam::Vec3,
    time: f64,
    pose: Option<(f64, f64, f64)>,
    records: u64,
    on: bool,
    detail: SceneryDetail,
    radius: f64,
    quality: Quality,
    live: bool,
    behind_map: bool,
    generation: u64,
    /// `Nearby::revision` and `loaded`.
    details: [u64; 3],
    alignment: Nudge,
    aerial: bool,
    mode: DisplayMode,
    hybrid_mix: f32,
    preparing: bool,
    pending: bool,
    /// Paused, waiting for the snap to settle.
    acquiring: bool,
    /// `Hillside::steps`.
    hills: u64,
    /// What a recording has laid of its road.
    laid: Option<u32>,
}

#[derive(Default)]
pub struct RealBuildings {
    painter: Option<Rc<RefCell<BuildingsPainter>>>,
    /// The aerial layer's roof photo (orthophoto.rs).
    photo: super::orthophoto::Link,
    /// Planted from the same tiles.
    grove: super::greenery::Link,
    tiles: Vec<Tile>,
    decoder: decode::Decoder,
    /// The traffic packet last tested against the walls and its time.
    traffic: Option<(usize, f64)>,
    /// Replay time the walls eased to.
    eased: Option<f64>,
    /// Measured road under the outlines: live scans, or the stretches of a
    /// recording's road looked at, by index, and what they were then.
    open: OpenRoad,
    laid: BTreeMap<i64, u32>,
    /// `Driven::version` they were first looked at with.
    judged: u64,
    /// A recording's whole route on the map.
    overpasses: Overpasses,
    residency: Residency,
    /// The resident chunks are the 3D map's.
    mapped: bool,
    cover: CoverLink,
    earcut: earcut::Earcut<f32>,
    mesh: ChunkMesh,
    last: Option<Signature>,
    /// Decoding or meshing is unfinished: keep updating.
    busy: bool,
}

impl RealBuildings {
    /// Roofs show the aerial layer's photo linked here.
    pub fn with_photo(self, photo: super::orthophoto::Link) -> Self {
        RealBuildings { photo, ..self }
    }

    pub fn with_grove(self, grove: super::greenery::Link) -> Self {
        RealBuildings { grove, ..self }
    }

    /// Where real tiles settled, for the illustrative town (env.rs).
    pub fn cover(&self) -> CoverLink {
        self.cover.clone()
    }

    // Use the uncorrected frame, like the imagery matcher. The map also
    // matches divided roads and those outside towns: it has no photo to
    // hide a carriageway beside our lanes.
    fn street(&self, geo: GeoFrame, f: &Frame, held: f64, mapped: bool, path: &OnceCell<Vec<[f32; 2]>>) -> Option<street::Street> {
        if !mapped && !self.urban(geo, f) {
            return None;
        }
        if manoeuvring(f.log, f.time) > 0.5 { return None; }
        let half = aerial::street_widths(f.log, f.time)?;
        let section = Section::at(f.log, f.time)?;
        let single_lane = f.live_edge && section.single_lane() && half[0] + half[1] <= 7.5;
        let survey = self.survey(geo, f, mapped, single_lane);
        let vehicles = f.tracks.iter().filter(|t| super::lane_road::vehicle(t)).copied();
        let pose = f.pose?;
        let path = path.get_or_init(|| aerial::RoadMask::route(f.log, f.poses, &pose, f.time));
        survey.finish(section, street::with_traffic(half, vehicles), path, held as f32)
            .filter(|s| mapped || s.twoway || (s.estimate.right.abs() <= street::ONE_WAY_LIMIT && s.half == half))
    }

    /// Roadside buildings signal an urban street, where the kerb is meaningful.
    fn urban(&self, geo: GeoFrame, f: &Frame) -> bool {
        f.log.speed.sample(f.time).is_some_and(|&v| v < 75.) && self.tiles.iter().any(|t| {
            let Data::Planned(plan) = &t.data else { return false };
            let at = geo.corrected(0., 0., 0.).enu_to_scene(t.id.center()).inverse().transform_point3(glam::Vec3::ZERO);
            let mut near = false;
            plan.near([at.x, at.y], 30., |_| near = true);
            near
        })
    }

    fn departure(&self, geo: GeoFrame, f: &Frame) -> Option<crate::scenery::snap::Estimate> {
        if !f.live_edge || !f.engaged || !(10. ..18.).contains(f.log.speed.sample(f.time)?)
            || manoeuvring(f.log, f.time) == 0. || !self.urban(geo, f) {
            return None;
        }
        let lanes = &f.log.lanes;
        let [lane] = lanes.packets.items(lanes.packets.sample(f.time)?) else { return None };
        let vehicles = f.tracks.iter().filter(|t| super::lane_road::vehicle(t)).copied();
        let half = [crate::analysis::world::DRIVEN_HALF_WIDTH; 2];
        if !lane.ego || street::with_traffic(half, vehicles) != half { return None; }
        let (_, plan) = crate::analysis::forecast::current_forecast(f.log, f.time)?;
        self.survey(geo, f, false, true).departure(lanes.lines(lane), plan)
    }

    fn survey(&self, geo: GeoFrame, f: &Frame, mapped: bool, single_lane: bool) -> street::Survey {
        let raw = geo.corrected(0., 0., 0.);
        let mut survey = street::Survey::on(f.log.map_road(f.time), &raw);
        for t in &self.tiles {
            if let Data::Planned(plan) = &t.data {
                let lines = plan.streets.iter().filter(|l| mapped || l.in_town(single_lane));
                survey.add(lines, raw.enu_to_scene(t.id.center()));
            }
        }
        survey
    }

    fn hide(&mut self, r: &mut Renderer) {
        if !r.scenery.snap().preparing() || !r.display_mode.uses_map() {
            r.street_map.clear();
        }
        r.scenery_haze.report(Source::Buildings, 0.0);
        r.lift.hollow = Default::default();
        r.enclosed = 0.;
        if let Some(p) = &self.painter {
            let mut p = p.borrow_mut();
            if p.visible {
                p.visible = false;
                r.request_redraw();
            }
        }
        if !self.cover.borrow().is_empty() {
            self.cover.borrow_mut().set(Vec::new());
        }
    }

    fn painter(&mut self, r: &mut Renderer) -> Rc<RefCell<BuildingsPainter>> {
        let photo = &self.photo;
        let p = self
            .painter
            .get_or_insert_with(|| {
                let p = Rc::new(RefCell::new(BuildingsPainter::new(Kit::new(r), photo)));
                r.add_painter(p.clone());
                p
            })
            .clone();
        p.borrow_mut().retarget(r.target());
        p
    }

    /// Meshes what comes within reach of `car` and drops what leaves it.
    fn mesh_nearby(&mut self, p: &mut BuildingsPainter, scene: &Signature, car: [f64; 2]) {
        let mapped = scene.mode.uses_map();
        // The 3D map's buildings are other meshes than Satellite's.
        if self.mapped != mapped {
            self.mapped = mapped;
            for slot in self.residency.clear() {
                p.remove_chunk(slot.tile, slot.chunk);
            }
        }

        // Chunks within the radius, nearest first.
        let radius = scene.radius;
        let chunk_distance = |tiles: &[Tile], slot: &Slot| -> Option<f64> {
            let t = tiles.iter().find(|t| t.id == slot.tile)?;
            let Data::Planned(plan) = &t.data else { return None };
            Some(to_box(t.to_local?.apply(car), plan.chunk_bounds[slot.chunk]))
        };
        let mut want: Vec<Slot> = Vec::new();
        for t in &self.tiles {
            #[cfg(target_arch = "wasm32")]
            if !t.ready(scene.quality) { continue; }
            // Nothing is drawn before the walls were tested once.
            let (Data::Planned(plan), Some(to_local), true) = (&t.data, t.to_local, t.fit.settled()) else { continue };
            let at = to_local.apply(car);
            for chunk in 0..CHUNKS * CHUNKS {
                let distance = to_box(at, plan.chunk_bounds[chunk]);
                if distance <= radius && !plan.chunks[chunk].is_empty() {
                    want.push(Slot { tile: t.id, chunk, distance, fine: !mapped || distance <= FINE });
                }
            }
        }
        want.sort_by(|a, b| a.distance.total_cmp(&b.distance));
        let tiles = &self.tiles;
        let (earcut, mesh) = (&mut self.earcut, &mut self.mesh);
        let mut uploads = Vec::new();
        let mut drops = Vec::new();
        let changed = self.residency.step(
            &want,
            |s| chunk_distance(tiles, s),
            radius + HYSTERESIS,
            (total_vertices(scene.detail), if mapped { MAP_FRAME_VERTICES } else { FRAME_VERTICES }),
            |slot, cap| {
                let Some(Data::Planned(plan)) = tiles.iter().find(|t| t.id == slot.tile).map(|t| &t.data) else { return 0 };
                if mapped {
                    map::mesh_chunk(plan, slot.chunk, cap, slot.fine, earcut, mesh);
                } else {
                    mesh_chunk(plan, slot.chunk, cap, earcut, mesh);
                }
                uploads.push((slot, std::mem::take(mesh)));
                uploads.last().map_or(0, |u| u.1.vertices.len())
            },
            |slot| drops.push(slot),
        );
        for slot in drops {
            p.remove_chunk(slot.tile, slot.chunk);
        }
        for (slot, m) in &uploads {
            p.add_chunk(slot.tile, slot.chunk, m);
        }
        // More to mesh, unless the budget is spent.
        self.busy |= changed && want.iter().any(|w| !self.residency.holds(w));
    }
}

/// Distance from `p` to a box (0 inside).
fn to_box(p: [f64; 2], (lo, hi): ([f32; 2], [f32; 2])) -> f64 {
    let dx = (f64::from(lo[0]) - p[0]).max(p[0] - f64::from(hi[0])).max(0.0);
    let dy = (f64::from(lo[1]) - p[1]).max(p[1] - f64::from(hi[1])).max(0.0);
    dx.hypot(dy)
}

impl SceneLayer for RealBuildings {
    fn name(&self) -> &'static str {
        "buildings"
    }

    fn reset_history(&mut self) {
        // The ground stays: only indices and metres driven start over.
        self.tiles.iter_mut().for_each(|t| t.fit.renew());
        self.overpasses.renew();
        self.traffic = None;
        self.last = None;
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        // The AP pane builds its pipelines while hidden. They take over a
        // second on the car, and the first map tile arrives in Drive.
        #[cfg(feature = "native")]
        if self.painter(r).borrow_mut().upload_facade() {
            r.request_redraw();
        }
        // The mode decides how much slow frames may drop.
        let (mode, hybrid_mix) = (f.layers.render_mode(), f.layers.hybrid_mix());
        let detail = r.scenery_detail();
        let on = f.layers.has(Toggle::RealBuildings) && detail != SceneryDetail::Off && r.parked.is_none();
        // A paused frame can still acquire a snap or a manual correction.
        let mut alignment = crate::scenery::nudge();
        alignment.right += r.scenery.snap().right;
        alignment.forward += r.scenery.snap().forward;
        alignment.yaw += r.scenery.snap().yaw;
        let radius = building_radius(detail, f.quality, mode, r.recorded.is_some());
        let signature = Signature {
            radius,
            eye: r.camera.eye(),
            time: f.time,
            pose: f.pose.map(|p| (p.east, p.north, p.heading)),
            records: f.records,
            on,
            detail,
            quality: f.quality,
            live: r.live.is_some(),
            behind_map: !f.seekable && r.mapped(),
            generation: r.scenery.generation(),
            details: [r.scenery.details.revision, r.scenery.details.loaded, r.scenery.details.canopy.revision],
            alignment,
            aerial: f.layers.photos(),
            pending: r.scenery.details.pending,
            preparing: f.layers.render_mode().uses_map() && r.scenery.snap().preparing(),
            acquiring: f.layers.render_mode().uses_map() && r.scenery.snap().acquiring(),
            hills: r.hillside.steps,
            laid: r.pavement.as_ref().and_then(Pavement::laid).map(|road| road.course.version),
            hybrid_mix,
            mode,
        };
        // The cache drops what a frame doesn't ask for. A paused scene would
        // never get the buildings that came too late.
        #[cfg(target_arch = "wasm32")]
        for t in self.tiles.iter().filter(|t| matches!(t.detail, Detail::Late(_))) {
            r.scenery.optional(crate::scenery::Source::Overture, t.id);
        }
        if self.last == Some(signature) && !self.busy && !self.grove.borrow().news {
            return;
        }
        // After a seek nothing is on its way, and the road looks new.
        let dt = self.eased.map(|t| f.time - t).filter(|dt| (0.0..=2.0).contains(dt));
        let sought = dt.is_none() && self.eased.is_some();
        if sought {
            self.traffic = None;
            // What a laid road says of the houses holds at any time, unless
            // the map has moved since.
            if signature.laid.is_none() || self.judged != r.driven.version {
                self.tiles.iter_mut().for_each(|t| t.fit.restart());
                self.open.restart();
                self.laid.clear();
                self.judged = r.driven.version;
            }
        }
        self.eased = Some(f.time);
        self.last = Some(signature);
        (r.scenery.street, r.scenery.road, r.scenery.path) = (None, None, None);
        self.busy = false;
        let pose = f.pose.filter(|p| p.heading.is_finite());
        let (true, Some(pose)) = (on, pose) else { return self.hide(r) };
        let Some(geo) = r.scenery.geo(&f.log.route, f.poses, Some(&pose), f.time) else { return self.hide(r) };
        let painter = self.painter(r);
        let mut p = painter.borrow_mut();

        #[cfg(target_arch = "wasm32")]
        if f.quality == Quality::Full {
            self.busy = p.load_facades();
        }

        // Tiles: ask for every wanted one each frame, nearest first.
        let (lat, lon) = geo.car();
        // The land beside the road of a recording tells its sidewalks, long
        // before it is drawn.
        let road = if r.display_mode.uses_map() && !f.live_edge { course(&f.log.route, f.time) } else { vec![] };
        let along = |radius: f64, more: f64| {
            let mut all = grid::around(lat, lon, radius + more, ZOOM, MAX_TILES);
            for id in road.iter().flat_map(|p| grid::around(p.0, p.1, Theme::Base.beside() + more, ZOOM, MAX_TILES)) {
                if !all.contains(&id) { all.push(id); }
            }
            all
        };
        let wanted = along(radius, 0.);
        let keep = along(radius, HYSTERESIS);
        let residency = &mut self.residency;
        self.tiles.retain(|t| {
            let kept = keep.contains(&t.id);
            if !kept {
                p.remove_tile(t.id);
                residency.forget(t.id);
            }
            kept
        });
        let arriving = crate::render::trace::span("house tiles");
        let (mut decoded, mut ready) = (Vec::new(), Vec::new());
        self.decoder.poll(&keep, &mut decoded, &mut ready);
        for &id in &wanted {
            let state = r.scenery.tile(TileKind::Buildings, id).1;
            if !self.tiles.iter().any(|t| t.id == id) {
                self.tiles.push(Tile {
                    id,
                    base: Base::Waiting,
                    regional: None,
                    data: Data::Waiting,
                    #[cfg(target_arch = "wasm32")]
                    detail: if BROWSER_DETAIL { Detail::Awaited(None) } else { Detail::Settled },
                    fit: TileFit::default(),
                    raised: Default::default(),
                    to_local: None,
                });
            }
            let Some(t) = self.tiles.iter_mut().find(|t| t.id == id) else { continue };
            #[cfg(feature = "native")]
            {
                // Never start another job for a tile until its previous
                // plan has been installed. This also covers quick seeks
                // away and back while a job is on the worker.
                if self.decoder.pending(id) || ready.iter().any(|p| p.0 == id) {
                    self.busy = true;
                    continue;
                }
                if decoded.iter().any(|p| p.0 == id) { t.base = Base::Decoding; }
            }
            match (t.base, state) {
                (Base::Waiting, TileState::Ready(bytes)) if self.decoder.idle() => {
                    t.base = Base::Decoding;
                    self.decoder.submit(id, &bytes, &mut decoded);
                }
                (Base::Waiting, TileState::Ready(_)) => self.busy = true,
                (Base::Waiting, TileState::Missing) => {
                    t.base = Base::Finished;
                    if matches!(t.data, Data::Waiting) { t.data = Data::Empty; }
                }
                _ => {}
            }
            let region = r.scenery.details.whole.iter().find(|(theme, key, _)| *theme == Theme::Region && *key == id);
            if let Some((_, _, Some(details))) = region {
                if t.remember(details) && t.base != Base::Decoding {
                    decoded.push((id, None));
                    continue;
                }
            }
            // Full-quality browser scenes upgrade one tile per frame, after
            // base coverage. Range fetches share the normal tile cache limits.
            #[cfg(target_arch = "wasm32")]
            if f.quality == Quality::Full && t.base == Base::Finished {
                let patience = if signature.preparing { 900. } else { PATIENCE_MS };
                if t.detail.welcome(crate::render::now_ms(), patience, sought || !f.playing) {
                    self.busy |= !t.ready(f.quality);
                    match r.scenery.optional(crate::scenery::Source::Overture, id) {
                        TileState::Ready(bytes) if self.decoder.idle() => self.decoder.upgrade(t, &bytes, &mut decoded),
                        TileState::Ready(_) => self.busy = true,
                        TileState::Missing => t.detail = Detail::Settled,
                        _ => {}
                    }
                }
            }
        }
        for (id, plan) in decoded {
            let Some(t) = self.tiles.iter_mut().find(|t| t.id == id) else { continue };
            if t.base == Base::Decoding { t.base = Base::Finished; }
            self.decoder.finish(t, plan, &mut ready);
            self.busy = true;
        }
        if !ready.is_empty() {
            self.open.restart();
            self.tiles.iter_mut().for_each(|t| t.fit.recount());
        }
        for (id, plan) in ready {
            let Some(t) = self.tiles.iter_mut().find(|t| t.id == id) else { continue };
            t.data = match plan {
                Some(plan) => {
                    self.residency.forget(id);
                    self.grove.borrow_mut().forget(id);
                    (t.fit, t.raised) = Default::default();
                    self.busy = true;
                    p.add_tile(id, &super::hillside::feet(&plan));
                    Data::Planned(plan.into())
                }
                _ => Data::Empty,
            };
        }
        drop(arriving);
        self.busy |= self.tiles.iter().any(|t| t.base == Base::Decoding);

        let mapped = r.display_mode.uses_map();
        let held = if r.scenery.solved() { 0. } else { r.scenery.snap().right };
        let path = OnceCell::new();
        let street = self.street(geo, f, held, mapped, &path);
        r.scenery.path = path.into_inner();
        for t in &self.tiles {
            if let Data::Planned(plan) = &t.data {
                r.scenery.survey(t.id, &plan.streets, f.log, |time| Section::lanes(f.log, time, aerial::street_widths(f.log, time)?));
            }
        }
        let parking = if mapped && f.live_edge { departure_weight(f.log, f.time) } else { 0. };
        let estimate = street.map(|s| s.estimate).or_else(|| {
            if !mapped { return self.departure(geo, f); }
            if parking <= 0.5 { return None; }
            aerial::straight_exit(f.log, &pose, f.time, held, || self.survey(geo, f, true, true)).map(|s| s.estimate)
        }).map(|e| e.leaving(parking));
        r.scenery.settle(&f.log.route, &pose, f.time, estimate);
        // Only an undivided street owns the kerbs and parking on both sides.
        r.scenery.street = street.filter(|s| s.twoway && self.urban(geo, f));
        // A tunnel tile may arrive while paused. There is no playback time
        // to ease the correction over, even if the seek was several draws ago.
        let ease = dt.filter(|_| f.playing || !f.seekable);
        let bridges = crate::render::trace::span("overpasses");
        self.overpasses.update(&Look { geo: &geo, log: f.log, poses: f.poses, pose: &pose, live: f.live_edge, dt: ease, sink: r.display_mode == DisplayMode::Map, astray: r.scenery.astray() }, self.tiles.iter().filter_map(|t| match &t.data {
            Data::Planned(plan) => Some(&**plan),
            _ => None,
        }), &r.scenery.details);
        self.overpasses.carried(&r.built.carrying);
        drop(bridges);
        // This draw still uses the old geo frame. Place the meshes again
        // even if the other inputs to the paused scene stay unchanged.
        // The map knows its own roads (world.rs).
        if !r.mapped() { self.busy |= r.scenery.steer(self.overpasses.astray, ease.is_none()); }
        r.hillside.way = self.overpasses.way.clone();
        r.street_map.overhead = self.overpasses.overhead.clone();
        // Satellite draws its streets from the map as well, in the country too.
        if mapped || f.layers.has(Toggle::Hills) || r.scenery.street.is_some() || detail == SceneryDetail::Full {
            let path = &r.scenery.path;
            let route = |reach: f32| {
                let reach = f64::from(reach);
                path.clone().filter(|_| reach <= aerial::PATH).unwrap_or_else(|| aerial::RoadMask::route_within(reach.max(aerial::PATH), f.log, f.poses, &pose, f.time))
            };
            let _span = crate::render::trace::span("street map");
            loop {
                let pending = r.street_map.update(&geo, route, self.tiles.iter().filter_map(|t| match &t.data {
                    Data::Planned(plan) => Some((t.id, Some(&**plan))),
                    Data::Empty => Some((t.id, None)),
                    Data::Waiting => None,
                }), &r.scenery.details, || r.turn.may(Job::Map));
                if !pending || !r.turn.more(crate::render::now_ms()) {
                    self.busy |= pending;
                    break;
                }
            }
        } else {
            r.street_map.clear();
        }

        // Keep the live satellite view close and grounded in the image.
        if !signature.behind_map && (BROWSER_DETAIL || mapped || (signature.aerial && detail == SceneryDetail::Full)) {
            #[cfg(target_arch = "wasm32")]
            let ready = |t: &&Tile| t.ready(f.quality);
            #[cfg(not(target_arch = "wasm32"))]
            let ready = |_: &&Tile| true;
            let plan = |id| self.tiles.iter().find(|t| t.id == id).filter(ready).and_then(|t| match &t.data {
                Data::Planned(plan) => Some(&**plan),
                _ => None,
            });
            self.busy |= self.grove.borrow_mut().tend(geo.car(), plan, &r.scenery.details, !BROWSER_DETAIL && !mapped, crate::render::now_ms());
        }

        // Warm the street texture and nearby plantings while the map
        // registers. Keep the cached network on a short seek. Distant
        // tiles and sharper aerial imagery can finish independently.
        if signature.preparing {
            let nearby = grid::around(lat, lon, 75., ZOOM, MAX_TILES);
            let waiting = self.tiles.iter().filter(|t| nearby.contains(&t.id)).any(|t| {
                #[cfg(target_arch = "wasm32")]
                if !t.ready(f.quality) { return true; }
                #[cfg(feature = "native")]
                if matches!(t.data, Data::Empty) && self.decoder.pending(t.id) { return true; }
                matches!(t.data, Data::Waiting)
            });
            r.scenery.wait_for_map(waiting || signature.pending || r.street_map.redrawing());
            drop(p);
            return self.hide(r);
        }

        // Placement: tile metres → scene, and pose plane → tile metres.
        let fade = if r.display_mode.uses_map() { geo.presence } else { geo.quality };
        r.lift.sink(&r.gpu.queue, &self.overpasses, &geo, crate::analysis::terrain::smoothstep(fade.into(), 0.2, 0.4) as f32);
        let car = [pose.east, pose.north];
        // Even a solved route can differ from the active forecast.
        let ahead = if f.engaged {
            let pavement = r.pavement.as_ref().filter(|_| f.live_edge);
            buildings_fit::planned(f.log, f.poses, f.time, f.footprint, |at| {
                pavement.is_some_and(|p| p.outline.as_ref().is_some_and(|pixels|
                    super::pavement::stripe_at(pixels, p.placement, &pose, at)))
            })
        } else { Default::default() };
        let occupied = buildings_fit::occupied(&pose, f.standing.iter().copied(), |at| r.ground_at(at));
        let packet = f.log.tracks.index_at(f.time).filter(|&i| f.live_edge && self.traffic.is_none_or(|t| t.0 != i));
        let traffic = packet.map(|i| {
            let time = f.log.tracks.time(i);
            let since = self.traffic.map_or(0., |t| (time - t.1).clamp(0., 0.2));
            self.traffic = Some((i, time));
            (buildings_fit::traffic(f.log, &pose, f.tracks, f.time), time, since)
        });
        let route = &f.log.route;
        let rest = if f.live_edge { None } else { r.scenery.at_rest(route, &pose) };
        if !f.live_edge {
            let solution = rest.map(|_| (r.scenery.solutions(), crate::scenery::nudge()));
            let before = r.driven.version;
            r.driven.follow(f.log, solution, &geo, &pose, |p| r.scenery.at_rest(route, p));
            if r.driven.version != before && !f.playing {
                self.open.restart();
                self.laid.clear();
                self.judged = r.driven.version;
            }
        }
        let onto = |geo: &GeoFrame, id: TileId| {
            let model = geo.enu_to_scene(id.center());
            let scene = |e: f64, n: f64| {
                let s = model.transform_point3(glam::Vec3::new(e as f32, n as f32, 0.0));
                let (we, wn) = to_world(&pose, f64::from(s.x), f64::from(s.z));
                [we, wn]
            };
            Affine2::from_points(scene(0.0, 0.0), scene(1.0, 0.0), scene(0.0, 1.0)).inverse()
        };
        // Leave a margin before the next chunk needs to be resident.
        let window_range = if f.quality == Quality::Full { (radius as f32 - 20.).max(300.) } else { 0. };
        let drawn = fade >= MIN_FADE;
        let tubes = if drawn { self.overpasses.tubes() } else { vec![] };
        let mut cover = Vec::new();
        let walls = crate::render::trace::span("walls");
        for t in &mut self.tiles {
            let model = geo.enu_to_scene(t.id.center());
            let to_local = onto(&geo, t.id);
            t.to_local = to_local;
            let Some(to_local) = to_local else { continue };
            match &t.data {
                Data::Planned(plan) => {
                    cover.push((t.id, to_local, tile_bounds(t.id)));
                    if f.live_edge { t.fit.follow(plan, &to_local, f.poses, &pose); } else { t.fit.settle(plan, &r.driven, !f.playing); }
                    // A fresh tile must clear the tunnel before its first
                    // placement and upload, including on a paused seek.
                    if !tubes.is_empty() { t.fit.bury(plan, &to_local, self.overpasses.revision, &tubes); }
                    if let Some((vehicles, time, since)) = &traffic {
                        t.fit.traffic(plan, &to_local, vehicles, *time, *since);
                    }
                    t.fit.plan(plan, &to_local, &ahead);
                    t.fit.reveal(plan, &to_local, &occupied, f.time, ease);
                    p.place(t.id, model, fade, window_range, f.body_z, &t.fit.openings);
                }
                Data::Empty => cover.push((t.id, to_local, tile_bounds(t.id))),
                _ => {}
            }
        }
        drop(walls);
        let under = crate::render::trace::span("house scans");
        let at_once = dt.is_none() || self.tiles.iter().any(|t| matches!(t.data, Data::Planned(_)) && t.fit.fresh());
        let mut look = |place: [f64; 2], seen: bool, certain: bool, open: &dyn Fn([f64; 2]) -> Option<bool>| for t in self.tiles.iter_mut().filter(|t| !seen || t.fit.fresh()) {
            let to_local = rest.map_or(t.to_local, |rest| onto(&rest, t.id));
            if let (Data::Planned(plan), Some(to_local)) = (&t.data, &to_local) { t.fit.under(plan, to_local, place, certain, open); }
        };
        match r.pavement.as_ref().and_then(Pavement::laid) {
            // As it gets laid, in the haze: nobody sees what goes for it. New
            // tiles and a seek can't wait, or a house would stand in the road
            // for a moment.
            Some(road) => {
                let mut looks = 0;
                for s in road.course.stretches() {
                    let seen = self.laid.get(&s.index) == Some(&s.version);
                    if !seen {
                        if !at_once && looks >= LOOKS && !r.turn.more(crate::render::now_ms()) {
                            self.busy = true;
                            continue;
                        }
                        looks += 1;
                        self.laid.insert(s.index, s.version);
                    }
                    look(s.middle, seen, true, &|[e, n]| {
                        let (s, c) = pose.heading.sin_cos();
                        let (e, n) = (e - pose.east, n - pose.north);
                        let at = [e * s - n * c, -e * c - n * s].map(|v| v as f32);
                        road.beyond(at).map(|d| d < -0.5)
                    });
                }
            }
            None => self.open.each(f.log, f.time, |scan| look(car, false, false, &|p| scan.at(p))),
        }
        drop(under);
        for t in self.tiles.iter_mut().filter(|t| t.fit.settled()) {
            t.fit.ease(ease);
            let Data::Planned(plan) = &t.data else { continue };
            if t.raised.follow(&r.hillside, plan) | t.raised.sink(&self.overpasses, plan) | std::mem::take(&mut t.fit.changed) { p.stand(t.id, &t.fit, &t.raised); }
        }
        self.busy |= self.tiles.iter_mut().any(|t| matches!(&t.data, Data::Planned(plan) if t.raised.prepare(&r.hillside, plan)));
        self.cover.borrow_mut().set(if drawn { cover } else { Vec::new() });
        // For the walls the car measures (barriers.rs).
        let measured = crate::render::trace::span("facades");
        let mut facades = vec![];
        for t in self.tiles.iter().filter(|_| drawn) {
            let (Data::Planned(plan), Some(to_local)) = (&t.data, &t.to_local) else { continue };
            let Some(to_plane) = to_local.inverse() else { continue };
            let mut near = vec![];
            plan.near(to_local.apply(car).map(|v| v as f32), 40., |id| if !near.contains(&id) { near.push(id); });
            facades.extend(near.into_iter().filter_map(|id| t.fit.outline(plan, id)).map(|ring| ring.map(|p| to_plane.apply(p.map(f64::from))).collect::<Vec<_>>()));
        }
        drop(measured);
        r.built.set(facades, if drawn { self.overpasses.soffits(&pose) } else { vec![] });
        r.built.enclose(tubes);

        // The junction camera and measured walls still need the street
        // network and footprints above. Only build GPU meshes for a painter
        // the scene can use.
        if signature.behind_map {
            p.visible = false;
            return;
        }
        {
            let _span = crate::render::trace::span("house meshes");
            self.mesh_nearby(&mut p, &signature, car);
        }
        p.visible = drawn;
        let lanes = aerial::half_widths(f.log, f.time).unwrap_or([crate::analysis::world::DRIVEN_HALF_WIDTH; 2]);
        r.enclosed = self.overpasses.enclosed * fade;
        p.bridges(&self.overpasses, geo.enu_to_scene(self.overpasses.anchor), lanes, fade);
        let bridge = self.overpasses.nearest(&geo).map_or(0.0, |d| nearness(d.into()));
        let near = self.residency.nearest().map_or(bridge, |d| nearness(d).max(bridge));
        r.scenery_haze.report(Source::Buildings, if drawn { fade * near } else { 0.0 });
        p.shadows = f.quality == Quality::Full && fade > 0.5
            && (r.live.is_none() || (BROWSER_DETAIL && detail == SceneryDetail::Full));
        drop(p);
        r.request_redraw();
    }
}

#[cfg(test)]
mod tests;
