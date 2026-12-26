//! Mapped buildings and overpasses around the car (docs/scenery.md § Buildings):
//! z14 OpenFreeMap and optional Overture tiles within `SceneryDetail::radius`, decoded off the
//! frame (a worker thread natively, one tile per frame in the browser),
//! planned once (buildings_mesh.rs), meshed chunk by chunk nearest first
//! under a per-frame and a total vertex budget, placed every frame by the
//! GPS registration and faded by its quality. Walls give way to the road
//! that was driven (buildings_fit.rs). Settled tiles push the
//! illustrative town and farmhouses out ([`Cover`]). Shadows in Full
//! on full-detail browser scenes and non-live views; nothing at `SceneryDetail::Off`, in the Park studio or
//! with the toggle off.
use super::{aerial, bridges::{Look, Overpasses}};
use super::buildings_fit::{self, Affine2, CoverLink, TileFit};
use super::buildings_gpu::BuildingsPainter;
use super::buildings_mesh::{map, mesh_chunk, tile_bounds, ChunkMesh, Plan, CHUNKS, CHUNK_VERTICES};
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
use crate::scenery::{course, nearby::Theme, section::Section, snap::Nudge, street, tile, TileId, TileKind, TileState};
use crate::ui::layers::DisplayMode;
use std::cell::{OnceCell, RefCell};
use std::collections::BTreeMap;
use std::rc::Rc;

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
/// Chunks considered per frame, empty ones included.
const FRAME_CHUNKS: usize = 24;
/// Chunks stay until this far past the radius, metres.
const HYSTERESIS: f64 = 120.0;
/// Below this registration quality nothing is drawn.
const MIN_FADE: f32 = 0.02;
/// Stretches of new road held against the buildings in a frame, and more while
/// there is time.
const LOOKS: usize = 2;

/// Total vertices resident for a detail level (28 B each plus indices).
fn total_vertices(detail: SceneryDetail) -> usize {
    match detail {
        SceneryDetail::Off => 0,
        SceneryDetail::Near => 320 * 1024,
        SceneryDetail::Full => 640 * 1024,
    }
}

/// A chunk the layer wants or holds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slot {
    pub tile: TileId,
    pub chunk: usize,
    /// From the car, metres.
    pub distance: f64,
    /// With every detail. Kept when the chunk falls behind.
    pub fine: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Resident {
    slot: Slot,
    vertices: usize,
}

/// Which chunks are meshed: nearest first, bounded per frame and in total.
#[derive(Default)]
pub struct Residency {
    resident: Vec<Resident>,
}

impl Residency {
    pub fn vertices(&self) -> usize {
        self.resident.iter().map(|r| r.vertices).sum()
    }

    pub fn len(&self) -> usize {
        self.resident.len()
    }

    pub fn is_empty(&self) -> bool {
        self.resident.is_empty()
    }

    /// Metres to the nearest resident chunk.
    pub fn nearest(&self) -> Option<f64> {
        self.resident.iter().map(|r| r.slot.distance).min_by(f64::total_cmp)
    }

    /// Resident in at least the detail wanted.
    pub fn holds(&self, slot: &Slot) -> bool {
        self.resident.iter().any(|r| r.slot.tile == slot.tile && r.slot.chunk == slot.chunk && (r.slot.fine || !slot.fine))
    }

    /// Forgets a tile's chunks.
    pub fn forget(&mut self, tile: TileId) {
        self.resident.retain(|r| r.slot.tile != tile);
    }

    /// Forgets everything, for a different mesh of the same tiles.
    pub fn clear(&mut self) -> impl Iterator<Item = Slot> + '_ {
        self.resident.drain(..).map(|r| r.slot)
    }

    /// One frame: refreshes distances from `distance`, drops chunks past
    /// `keep` metres, then meshes wanted chunks (`wanted`, nearest first)
    /// with `mesh(slot, cap) -> vertices` until `frame` vertices were made,
    /// evicting farther residents to stay under `total`. True when anything changed.
    pub fn step(
        &mut self,
        wanted: &[Slot],
        distance: impl Fn(&Slot) -> Option<f64>,
        keep: f64,
        (total, frame): (usize, usize),
        mut mesh: impl FnMut(Slot, usize) -> usize,
        mut drop: impl FnMut(Slot),
    ) -> bool {
        let mut changed = false;
        self.resident.retain_mut(|r| match distance(&r.slot) {
            Some(d) if d <= keep => {
                r.slot.distance = d;
                true
            }
            _ => {
                drop(r.slot);
                changed = true;
                false
            }
        });
        let (mut made, mut tried) = (0, 0);
        for &slot in wanted {
            if made >= frame || tried >= FRAME_CHUNKS {
                break;
            }
            if self.holds(&slot) {
                continue;
            }
            // The finer mesh replaces the plain one.
            self.resident.retain(|r| r.slot.tile != slot.tile || r.slot.chunk != slot.chunk);
            // Make room from the farthest residents beyond this chunk.
            let mut room = total.saturating_sub(self.vertices());
            while room < CHUNK_VERTICES.min(total) / 4 {
                let far = self.resident.iter().enumerate().filter(|(_, r)| r.slot.distance > slot.distance).max_by(|a, b| a.1.slot.distance.total_cmp(&b.1.slot.distance));
                let Some((i, _)) = far else { break };
                let r = self.resident.swap_remove(i);
                drop(r.slot);
                room += r.vertices;
            }
            if room == 0 {
                break;
            }
            tried += 1;
            let vertices = mesh(slot, room.min(CHUNK_VERTICES));
            self.resident.push(Resident { slot, vertices });
            made += vertices.max(1024);
            changed = true;
        }
        changed
    }
}

enum Data {
    /// Not fetched yet (or failed: retried by the cache).
    Waiting,
    Decoding,
    Planned(Box<Plan>),
    /// OSM has no buildings here (missing tile, or nothing decodable).
    Empty,
}

struct Tile {
    id: TileId,
    data: Data,
    #[cfg(target_arch = "wasm32")]
    detail: Detail,
    fit: TileFit,
    raised: super::hillside::Raised,
    to_local: Option<Affine2>,
}

/// Where a tile stands with its Overture buildings.
#[cfg(any(test, target_arch = "wasm32"))]
#[derive(Clone, Copy, Debug, PartialEq)]
enum Detail {
    /// Not drawn yet, waiting for them since this time, ms.
    Awaited(Option<f64>),
    /// Drawn without them since this time, ms.
    Late(f64),
    Settled,
}

/// How long a tile waits for its Overture buildings before it is drawn
/// without them.
#[cfg(target_arch = "wasm32")]
const PATIENCE_MS: f64 = 3000.;
/// For this long a tile drawn without them still counts as loading. A slow
/// connection would otherwise keep houses of the wrong height and roof.
#[cfg(any(test, target_arch = "wasm32"))]
const LOADING_MS: f64 = 15_000.;

#[cfg(any(test, target_arch = "wasm32"))]
impl Detail {
    /// Whether the buildings are welcome now. A swap replaces every building
    /// of the tile and the trees between them, so a late one happens while
    /// the tile still loads, or at a `cut`: a pause or a seek.
    fn welcome(&mut self, now: f64, patience: f64, cut: bool) -> bool {
        if let Self::Awaited(since) = self {
            if now - *since.get_or_insert(now) > patience { *self = Self::Late(now); }
        }
        match *self {
            Self::Awaited(_) => true,
            Self::Late(since) => cut || now - since <= LOADING_MS,
            Self::Settled => false,
        }
    }
}

#[cfg(target_arch = "wasm32")]
impl Tile {
    /// Whether its buildings can be drawn.
    fn ready(&self, quality: Quality) -> bool {
        quality == Quality::Fast || !matches!(self.detail, Detail::Awaited(_))
    }

    /// Swap the footprint set as a unit. Keep the OpenFreeMap land,
    /// streets and bridges in the same frame as the new footprints.
    fn upgrade(&mut self, bytes: &[u8]) -> Option<Plan> {
        self.detail = Detail::Settled;
        let mut buildings = crate::scenery::mvt::overture::buildings(bytes).ok()?;
        let (mut land, mut shops) = Default::default();
        if let Data::Planned(old) = &mut self.data {
            buildings.fuel.clone_from(&old.fuel);
            (land, shops) = (std::mem::take(&mut old.land), std::mem::take(&mut old.shops));
        }
        let mut plan = Plan::around(self.id, &buildings, land, shops);
        let Data::Planned(old) = &mut self.data else { return (!plan.parts.is_empty()).then_some(plan) };
        if plan.parts.is_empty() {
            (old.land, old.shops) = (plan.land, plan.shops);
            return None;
        }
        plan.streets = std::mem::take(&mut old.streets);
        plan.roads = std::mem::take(&mut old.roads);
        plan.bridges = std::mem::take(&mut old.bridges);
        plan.find_passages();
        Some(plan)
    }
}

/// Decodes and plans tiles off the frame where the platform allows.
mod decode {
    use super::{Plan, TileId};

    /// A worker thread with at most two tiles in flight.
    #[cfg(feature = "native")]
    pub struct Decoder {
        jobs: Option<std::sync::mpsc::SyncSender<(TileId, Vec<u8>)>>,
        done: Option<std::sync::mpsc::Receiver<(TileId, Option<Plan>)>>,
        busy: usize,
    }

    #[cfg(feature = "native")]
    impl Default for Decoder {
        fn default() -> Self {
            let (jobs, rx) = std::sync::mpsc::sync_channel::<(TileId, Vec<u8>)>(2);
            let (tx, done) = std::sync::mpsc::sync_channel(4);
            let spawned = std::thread::Builder::new().name("buildings".into()).spawn(move || {
                while let Ok((id, bytes)) = rx.recv() {
                    if tx.send((id, Plan::decode(id, &bytes))).is_err() {
                        break;
                    }
                }
            });
            match spawned {
                Ok(_) => Decoder { jobs: Some(jobs), done: Some(done), busy: 0 },
                Err(_) => Decoder { jobs: None, done: None, busy: 0 },
            }
        }
    }

    #[cfg(feature = "native")]
    impl Decoder {
        pub fn idle(&self) -> bool {
            self.busy < 2
        }

        pub fn submit(&mut self, id: TileId, bytes: &[u8], out: &mut Vec<(TileId, Option<Plan>)>) {
            match &self.jobs {
                Some(jobs) if jobs.try_send((id, bytes.to_vec())).is_ok() => self.busy += 1,
                // No thread: decode here.
                _ => out.push((id, Plan::decode(id, bytes))),
            }
        }

        pub fn poll(&mut self, out: &mut Vec<(TileId, Option<Plan>)>) {
            if let Some(done) = &self.done {
                while let Ok(r) = done.try_recv() {
                    self.busy = self.busy.saturating_sub(1);
                    out.push(r);
                }
            }
        }
    }

    /// The browser has one thread: one tile per frame.
    #[cfg(not(feature = "native"))]
    #[derive(Default)]
    pub struct Decoder {
        decoded: bool,
    }

    #[cfg(not(feature = "native"))]
    impl Decoder {
        pub fn idle(&self) -> bool {
            !self.decoded
        }

        pub fn submit(&mut self, id: TileId, bytes: &[u8], out: &mut Vec<(TileId, Option<Plan>)>) {
            self.decoded = true;
            out.push((id, Plan::decode(id, bytes)));
        }

        #[cfg(target_arch = "wasm32")]
        pub fn upgrade(&mut self, tile: &mut super::Tile, bytes: &[u8], out: &mut Vec<(TileId, Option<Plan>)>) {
            self.decoded = true;
            if let Some(plan) = tile.upgrade(bytes) {
                out.push((tile.id, Some(plan)));
            }
        }

        pub fn poll(&mut self, _out: &mut Vec<(TileId, Option<Plan>)>) {
            self.decoded = false;
        }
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
    quality: Quality,
    live: bool,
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
        self.painter(r);
        // The mode decides how much slow frames may drop.
        let (mode, hybrid_mix) = (f.layers.render_mode(), f.layers.hybrid_mix());
        if r.display_mode != mode || r.hybrid_mix != hybrid_mix {
            (r.display_mode, r.hybrid_mix) = (mode, hybrid_mix);
            r.request_redraw();
        }
        let detail = r.scenery_detail();
        let on = f.layers.has(Toggle::RealBuildings) && detail != SceneryDetail::Off && r.parked.is_none();
        // A paused frame can still acquire a snap or a manual correction.
        let mut alignment = crate::scenery::nudge();
        alignment.right += r.scenery.snap().right;
        alignment.forward += r.scenery.snap().forward;
        alignment.yaw += r.scenery.snap().yaw;
        let signature = Signature {
            eye: r.camera.eye(),
            time: f.time,
            pose: f.pose.map(|p| (p.east, p.north, p.heading)),
            records: f.records,
            on,
            detail,
            quality: f.quality,
            live: r.live.is_some(),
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
            let mut all = tile::around(lat, lon, radius + more, ZOOM, MAX_TILES);
            for id in road.iter().flat_map(|p| tile::around(p.0, p.1, Theme::Base.beside() + more, ZOOM, MAX_TILES)) {
                if !all.contains(&id) { all.push(id); }
            }
            all
        };
        let wanted = along(detail.radius(), 0.);
        let keep = along(detail.radius(), HYSTERESIS);
        let residency = &mut self.residency;
        self.tiles.retain(|t| {
            let kept = keep.contains(&t.id);
            if !kept {
                p.remove_tile(t.id);
                residency.forget(t.id);
            }
            kept
        });
        let mut decoded = Vec::new();
        self.decoder.poll(&mut decoded);
        for &id in &wanted {
            let state = r.scenery.tile(TileKind::Buildings, id).1;
            if !self.tiles.iter().any(|t| t.id == id) {
                self.tiles.push(Tile {
                    id,
                    data: Data::Waiting,
                    #[cfg(target_arch = "wasm32")]
                    detail: if BROWSER_DETAIL { Detail::Awaited(None) } else { Detail::Settled },
                    fit: TileFit::default(),
                    raised: Default::default(),
                    to_local: None,
                });
            }
            let Some(t) = self.tiles.iter_mut().find(|t| t.id == id) else { continue };
            match (&t.data, state) {
                (Data::Waiting, TileState::Ready(bytes)) if self.decoder.idle() => {
                    t.data = Data::Decoding;
                    self.decoder.submit(id, &bytes, &mut decoded);
                }
                (Data::Waiting, TileState::Ready(_)) => self.busy = true,
                (Data::Waiting, TileState::Missing) => t.data = Data::Empty,
                _ => {}
            }
            // Full-quality browser scenes upgrade one tile per frame, after
            // base coverage. Range fetches share the normal tile cache limits.
            #[cfg(target_arch = "wasm32")]
            if f.quality == Quality::Full && matches!(t.data, Data::Planned(_) | Data::Empty) {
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
        if !decoded.is_empty() {
            self.open.restart();
            self.tiles.iter_mut().for_each(|t| t.fit.recount());
        }
        for (id, plan) in decoded {
            let Some(t) = self.tiles.iter_mut().find(|t| t.id == id) else { continue };
            t.data = match plan {
                Some(plan) => {
                    self.residency.forget(id);
                    self.grove.borrow_mut().forget(id);
                    (t.fit, t.raised) = Default::default();
                    self.busy = true;
                    p.add_tile(id, &super::hillside::feet(&plan));
                    Data::Planned(Box::new(plan))
                }
                _ => Data::Empty,
            };
        }
        self.busy |= self.tiles.iter().any(|t| matches!(t.data, Data::Decoding));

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
        self.overpasses.update(&Look { geo: &geo, log: f.log, poses: f.poses, pose: &pose, live: f.live_edge, dt, sink: r.display_mode == DisplayMode::Map }, self.tiles.iter().filter_map(|t| match &t.data {
            Data::Planned(plan) => Some(&**plan),
            _ => None,
        }), &r.scenery.details);
        self.overpasses.carried(&r.built.carrying);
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
                    Data::Waiting | Data::Decoding => None,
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
        if BROWSER_DETAIL || mapped || (signature.aerial && detail == SceneryDetail::Full) {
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
            let nearby = tile::around(lat, lon, 75., ZOOM, MAX_TILES);
            let waiting = self.tiles.iter().filter(|t| nearby.contains(&t.id)).any(|t| {
                #[cfg(target_arch = "wasm32")]
                if !t.ready(f.quality) { return true; }
                matches!(t.data, Data::Waiting | Data::Decoding)
            });
            r.scenery.wait_for_map(waiting || signature.pending || r.street_map.redrawing());
            drop(p);
            return self.hide(r);
        }

        // Placement: tile metres → scene, and pose plane → tile metres.
        let fade = if r.display_mode.uses_map() { geo.presence } else { geo.quality };
        r.lift.sink(&r.gpu.queue, &self.overpasses, &geo, crate::analysis::terrain::smoothstep(fade.into(), 0.2, 0.4) as f32);
        let car = [pose.east, pose.north];
        // Live, traffic and the plan of the moment count too. A recording
        // knows the route itself.
        let ahead = if f.live_edge && f.engaged { buildings_fit::planned(f.log, f.poses, f.time) } else { vec![] };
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
        let mut cover = Vec::new();
        for t in &mut self.tiles {
            let model = geo.enu_to_scene(t.id.center());
            let to_local = onto(&geo, t.id);
            t.to_local = to_local;
            let Some(to_local) = to_local else { continue };
            match &t.data {
                Data::Planned(plan) => {
                    cover.push((t.id, to_local, tile_bounds(t.id)));
                    if f.live_edge { t.fit.follow(plan, &to_local, f.poses, &pose); } else { t.fit.settle(plan, &r.driven, !f.playing); }
                    t.fit.plan(plan, &to_local, &ahead);
                    if let Some((vehicles, time, since)) = &traffic {
                        t.fit.traffic(plan, &to_local, vehicles, *time, *since);
                    }
                    t.fit.reveal(plan, &to_local, &occupied, f.time, dt.filter(|_| f.playing || !f.seekable));
                    p.place(t.id, model, fade, f.quality == Quality::Full, f.body_z, &t.fit.openings);
                }
                Data::Empty => cover.push((t.id, to_local, tile_bounds(t.id))),
                _ => {}
            }
        }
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
        // Paused, show the result and not the way there.
        let dt = dt.filter(|_| f.playing || !f.seekable);
        for t in self.tiles.iter_mut().filter(|t| t.fit.settled()) {
            t.fit.ease(dt);
            let Data::Planned(plan) = &t.data else { continue };
            if t.raised.follow(&r.hillside, plan) | t.raised.sink(&self.overpasses, plan) | std::mem::take(&mut t.fit.changed) { p.stand(t.id, &t.fit, &t.raised); }
        }
        self.busy |= self.tiles.iter_mut().any(|t| matches!(&t.data, Data::Planned(plan) if t.raised.prepare(&r.hillside, plan)));
        let drawn = fade >= MIN_FADE;
        self.cover.borrow_mut().set(if drawn { cover } else { Vec::new() });
        // For the walls the car measures (barriers.rs).
        let mut facades = vec![];
        for t in self.tiles.iter().filter(|_| drawn) {
            let (Data::Planned(plan), Some(to_local)) = (&t.data, &t.to_local) else { continue };
            let Some(to_plane) = to_local.inverse() else { continue };
            let mut near = vec![];
            plan.near(to_local.apply(car).map(|v| v as f32), 40., |id| if !near.contains(&id) { near.push(id); });
            facades.extend(near.into_iter().filter_map(|id| t.fit.outline(plan, id)).map(|ring| ring.map(|p| to_plane.apply(p.map(f64::from))).collect::<Vec<_>>()));
        }
        r.built.set(facades, if drawn { self.overpasses.soffits(&pose) } else { vec![] });
        let tubes = if drawn { self.overpasses.tubes() } else { vec![] };
        for t in self.tiles.iter_mut().filter(|_| !tubes.is_empty()) {
            if let (Data::Planned(plan), Some(to_local)) = (&t.data, &t.to_local) { t.fit.bury(plan, to_local, self.overpasses.revision, &tubes); }
        }
        r.built.enclose(tubes);

        // The 3D map's buildings are other meshes than Satellite's.
        let mapped = r.display_mode.uses_map();
        if self.mapped != mapped {
            self.mapped = mapped;
            for slot in self.residency.clear() {
                p.remove_chunk(slot.tile, slot.chunk);
            }
        }

        // Chunks within the radius, nearest first.
        let radius = detail.radius();
        let chunk_distance = |tiles: &[Tile], slot: &Slot| -> Option<f64> {
            let t = tiles.iter().find(|t| t.id == slot.tile)?;
            let Data::Planned(plan) = &t.data else { return None };
            Some(to_box(t.to_local?.apply(car), plan.chunk_bounds[slot.chunk]))
        };
        let mut want: Vec<Slot> = Vec::new();
        for t in &self.tiles {
            #[cfg(target_arch = "wasm32")]
            if !t.ready(f.quality) { continue; }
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
            (total_vertices(detail), if mapped { MAP_FRAME_VERTICES } else { FRAME_VERTICES }),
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
mod tests {
    use super::*;

    fn slot(chunk: usize, distance: f64) -> Slot {
        Slot { tile: TileId { z: 14, x: 1, y: 1 }, chunk, distance, fine: false }
    }

    #[test]
    fn late_buildings_replace_the_plain_ones_only_while_loading_or_at_a_cut() {
        let mut tile = Detail::Awaited(None);
        assert!(tile.welcome(500., 900., false) && tile.welcome(1400., 900., false));
        assert_eq!(tile, Detail::Awaited(Some(500.)));
        // Drawn without them from here on, and still welcome for a while.
        assert!(tile.welcome(1401., 900., false));
        assert_eq!(tile, Detail::Late(1401.));
        assert!(tile.welcome(1401. + LOADING_MS, 900., false));
        // Driving on, nothing changes in view. A pause or a seek hides it.
        assert!(!tile.welcome(1402. + LOADING_MS, 900., false));
        assert!(tile.welcome(1e6, 900., true) && !tile.welcome(1e6, 900., false));
        assert!(!Detail::Settled.welcome(0., 900., true));
    }

    #[test]
    fn residency_meshes_nearest_first_within_frame_and_total_budgets() {
        let mut res = Residency::default();
        let mut at: Vec<f64> = (0..8).map(|i| 10.0 + 50.0 * i as f64).collect();
        let wanted = |at: &[f64]| {
            let mut w: Vec<Slot> = at.iter().enumerate().map(|(i, &d)| slot(i, d)).collect();
            w.sort_by(|a, b| a.distance.total_cmp(&b.distance));
            w
        };
        let (total, frame) = (100_000, 48 * 1024);
        let mut built = Vec::new();
        let step = |res: &mut Residency, at: &[f64], built: &mut Vec<usize>| {
            let mut dropped = Vec::new();
            let wanted: Vec<Slot> = wanted(at).into_iter().filter(|s| s.distance <= 400.0).collect();
            res.step(&wanted, |s| Some(at[s.chunk]), 500.0, (total, frame), |s, cap| {
                built.push(s.chunk);
                cap.min(30_000)
            }, |s| dropped.push(s.chunk));
            assert!(res.vertices() <= total);
            dropped
        };
        // Two chunks fill the frame budget, nearest first.
        step(&mut res, &at, &mut built);
        assert_eq!(built, [0, 1]);
        // Then up to the total; a full store stops instead of thrashing.
        for _ in 0..4 {
            step(&mut res, &at, &mut built);
        }
        assert!(res.vertices() > 90_000 && built.len() < 8);
        // Driving on: the far chunks come near, the near ones fall behind.
        at.reverse();
        let before = built.len();
        let dropped = step(&mut res, &at, &mut built);
        assert_eq!(built[before], 7);
        assert!(dropped.contains(&0));
        // Past the keep distance everything goes.
        let gone = step(&mut res, &[900.0; 8], &mut built);
        assert!(res.is_empty() && !gone.is_empty());
    }

    #[test]
    fn a_nearer_chunk_is_meshed_again_with_its_details_once() {
        let mut res = Residency::default();
        let mut made = Vec::new();
        for (distance, fine) in [(200., false), (100., true), (100., true), (200., false)] {
            let wanted = [Slot { fine, ..slot(0, distance) }];
            res.step(&wanted, |_| Some(distance), 500., (100_000, 48 * 1024), |s, _| {
                made.push(s.fine);
                if s.fine { 9_000 } else { 4_000 }
            }, |_| {});
        }
        assert_eq!((made, res.len(), res.vertices()), (vec![false, true], 1, 9_000));
    }

    #[test]
    fn residency_skips_held_chunks_and_bounds_empty_ones() {
        let mut res = Residency::default();
        let wanted: Vec<Slot> = (0..64).map(|i| slot(i, i as f64)).collect();
        let mut calls = 0;
        res.step(&wanted, |s| Some(s.distance), 1e9, (1 << 20, 48 * 1024), |_, _| {
            calls += 1;
            0
        }, |_| {});
        // Empty chunks still count, so one frame tries a bounded number.
        assert_eq!(calls, FRAME_CHUNKS);
        res.step(&wanted, |s| Some(s.distance), 1e9, (1 << 20, 48 * 1024), |s, _| {
            assert!(s.chunk >= FRAME_CHUNKS);
            0
        }, |_| {});
        assert_eq!(res.len(), 2 * FRAME_CHUNKS);
    }

    /// Load and meshing time of dense cities. `FSDVIZ_TILES` holds Overture
    /// building tiles as `14-x-y.pbf`, `ofm/` the OpenFreeMap ones for roads.
    #[test]
    #[ignore = "needs FSDVIZ_TILES"]
    fn city_centres_fit_the_vertex_budget() {
        let dir = std::path::PathBuf::from(std::env::var("FSDVIZ_TILES").unwrap());
        for entry in std::fs::read_dir(&dir).unwrap().map(|e| e.unwrap().path()).filter(|p| p.is_file()) {
            let name = entry.file_stem().unwrap().to_str().unwrap().to_owned();
            let at: Vec<u32> = name.split('-').map(|n| n.parse().unwrap()).collect();
            let id = TileId { z: 14, x: at[1], y: at[2] };
            let bytes = std::fs::read(&entry).unwrap();
            let mut plan = Plan::new(id, &crate::scenery::mvt::overture::buildings(&bytes).unwrap());
            plan.roads = Plan::decode(id, &std::fs::read(dir.join("ofm").join(format!("{name}.pbf"))).unwrap()).unwrap().roads;
            let mut ec = earcut::Earcut::new();
            for mapped in [false, true] {
                let mut mesh = ChunkMesh::default();
                let [chunks, far] = [true, false].map(|fine| (0..CHUNKS * CHUNKS).map(|c| {
                    // The best of ten: other work disturbs the clock.
                    let time = (0..10).map(|_| {
                        let start = std::time::Instant::now();
                        if mapped { map::mesh_chunk(&plan, c, CHUNK_VERTICES, fine, &mut ec, &mut mesh); } else { mesh_chunk(&plan, c, CHUNK_VERTICES, &mut ec, &mut mesh); }
                        start.elapsed().as_secs_f64() * 1e3
                    }).fold(f64::MAX, f64::min);
                    (mesh.vertices.len(), time)
                }).collect::<Vec<_>>());
                let slowest = chunks.iter().map(|c| c.1).fold(0., f64::max);
                println!("{name} mapped {mapped}: {} parts, {} vertices, chunk ≤ {} vertices, ≤ {slowest:.2} ms, far ≤ {:.2} ms",
                    plan.parts.len(), chunks.iter().map(|c| c.0).sum::<usize>(), chunks.iter().map(|c| c.0).max().unwrap(), far.iter().map(|c| c.1).fold(0., f64::max));
                for detail in [SceneryDetail::Full, SceneryDetail::Near] {
                    let (total, radius) = (total_vertices(detail), detail.radius());
                    // (vertices wanted, resident, nearest chunk short of room, worst frame)
                    let mut worst = (0, 0, f64::MAX, 0f64);
                    for spot in 0..49 {
                        let car = [(spot % 7 - 3) as f64 * 75., (spot / 7 - 3) as f64 * 75.];
                        let mut wanted: Vec<Slot> = (0..CHUNKS * CHUNKS).filter(|&c| !plan.chunks[c].is_empty())
                            .map(|chunk| Slot { tile: id, chunk, distance: to_box(car, plan.chunk_bounds[chunk]), fine: true })
                            .map(|s| Slot { fine: !mapped || s.distance <= FINE, ..s })
                            .filter(|s| s.distance <= radius).collect();
                        wanted.sort_by(|a, b| a.distance.total_cmp(&b.distance));
                        let mut res = Residency::default();
                        loop {
                            let (mut frame, mut short) = (0., f64::MAX);
                            let changed = res.step(&wanted, |s| Some(to_box(car, plan.chunk_bounds[s.chunk])), radius + HYSTERESIS, (total, if mapped { MAP_FRAME_VERTICES } else { FRAME_VERTICES }), |s, cap| {
                                let (vertices, time) = if s.fine { chunks[s.chunk] } else { far[s.chunk] };
                                frame += time;
                                if vertices > cap { short = short.min(s.distance); }
                                vertices.min(cap)
                            }, |_| {});
                            worst.2 = worst.2.min(short);
                            worst.3 = worst.3.max(frame);
                            if !changed { break; }
                        }
                        if let Some(s) = wanted.iter().find(|s| !res.holds(s)) { worst.2 = worst.2.min(s.distance); }
                        worst.0 = worst.0.max(wanted.iter().map(|s| if s.fine { chunks[s.chunk].0 } else { far[s.chunk].0 }).sum());
                        worst.1 = worst.1.max(res.vertices());
                    }
                    println!("  {detail:?} {radius} m: wanted {} resident {} of {total}, short from {:.0} m, frame ≤ {:.2} ms", worst.0, worst.1, worst.2.min(9999.), worst.3);
                    // Whatever is dropped is already faint in the haze.
                    assert!(worst.2 > 150., "{name} {detail:?}: buildings missing from {:.0} m", worst.2);
                }
            }
        }
    }
}
