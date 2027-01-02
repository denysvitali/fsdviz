//! The map around the car, drawn by map-render (docs/map.md) in the scene's
//! own pass. Where it has the car's surroundings, it is the world: ground,
//! streets, houses, trees and what the sun does to them. The scene's painters
//! of the same things ([`Painter::scenery`]) then rest, and everything the car
//! saw stands on the map's ground, which [`Grade`] bends the flat scene to.
//!
//! [`Painter::scenery`]: super::renderer::Painter::scenery
use crate::analysis::geo::GeoFrame;
use crate::analysis::pose::{PoseSample, Poses};
use crate::analysis::route::{geographic, local_position, Fix};
use crate::analysis::weather::Weather;
use crate::log::{model::Lanes, Log};
use crate::render::camera;
use crate::render::lift::{Grade, FIELD};
use crate::render::light::Lighting;
use crate::render::renderer::Renderer;
use crate::render::uniforms::FrameUniform;
use crate::scenery::snap::Estimate;
use glam::{DVec2, DVec3, Mat4, Vec2, Vec3, Vec3Swizzles};
use map_format::proto::SemanticTile;
use map_format::{geo, TileId, UNIT};
use map_render::{Depth, Host, HostViews, Light, MapRenderer, Packed, Pose, Ready, View};
use map_runtime::ground::{Ground, Raster};
use map_runtime::{Budget, Build, Decoder, Map, Select, State, Tile, Wire};
use std::collections::VecDeque;
use std::sync::Arc;

#[cfg_attr(target_arch = "wasm32", path = "world/page.rs")]
#[cfg_attr(not(target_arch = "wasm32"), path = "world/native.rs")]
mod files;
pub mod live;
#[cfg(all(test, feature = "native"))]
pub mod survey;
mod town;
mod track;
#[cfg(target_arch = "wasm32")]
pub use files::{decode_map, decode_picture};
pub use files::Opening;
pub use town::Mark;

/// Fetches along the way before the map asks. Only downloads count.
type Ahead = map_runtime::Ahead<Tile>;

/// What every store publishes to.
const CHANNEL: &str = "rolling";

/// Metres between two heights of the field, and across all of it.
const SPACING: f32 = 1.5;
const SPAN: f32 = (FIELD - 1) as f32 * SPACING;
/// The field is laid anew this far from its middle, metres.
const LEASH: f32 = 36.;
/// The level with everything on it.
const FINEST: u8 = map_format::LEVELS[map_format::LEVELS.len() - 1];
/// Milliseconds a frame may spend on the field, and on uploading tiles: more
/// where frames take long anyway, or nothing would ever arrive.
const FIELD_MS: f64 = 0.8;
const UPLOAD_MS: f64 = 1.5;
const UPLOAD_SHARE: f64 = 0.1;
/// The map's ground gives way to what lies on it by this much, metres. Its
/// heights here are a grid's, a few centimetres off beside a kerb.
const BELOW: f32 = 0.12;

/// Places are looked up in Mercator coordinates of this level.
const LAID: u8 = 16;

/// How far leaves open that hide the planned path. The tree stays.
const PARTED: f32 = 0.8;

/// No road is steeper.
const STEEP: f32 = 0.3;

/// What a worker makes of a tile.
pub struct Piece {
    packed: Packed,
    ground: Raster,
}

impl Build for Piece {
    fn build(tile: Tile) -> Self {
        Self { ground: Raster::new(&tile), packed: Packed::new(tile.id, tile.base_cm, tile.meshes, &tile.instances) }
    }

    fn id(&self) -> TileId {
        self.packed.id()
    }

    fn bytes(&self) -> u64 {
        self.packed.bytes() + self.ground.bytes()
    }
}

impl Wire for Piece {
    fn write(&self, out: &mut Vec<u8>) {
        self.ground.write(out);
        self.packed.write(out);
    }

    fn read(bytes: Vec<u8>) -> Option<Self> {
        let mut rest = &bytes[..];
        let ground = Raster::read(&mut rest)?;
        let at = bytes.len() - rest.len();
        Some(Self { ground, packed: Packed::read(bytes, at)? })
    }

    fn trim(tile: &mut SemanticTile) {
        town::trim(tile);
    }
}

/// Heights around a place, on the storey that connects to the middle: a road
/// below a bridge stays below it. Laid from the middle outward.
struct Field {
    /// Latitude and longitude, radians, and metres above the ellipsoid.
    middle: (f64, f64),
    base: f64,
    heights: Vec<f32>,
    /// Where it is on its way up or down a wall.
    walls: Vec<bool>,
    /// Rings done.
    ring: usize,
}

impl Field {
    fn new(middle: (f64, f64), base: f64) -> Self {
        Self { middle, base, heights: vec![0.; FIELD * FIELD], walls: vec![false; FIELD * FIELD], ring: 0 }
    }

    /// Lays rings until `more` says no. True once all of them lie.
    fn lay(&mut self, ground: &Ground, mut more: impl FnMut() -> bool) -> bool {
        const MID: i32 = (FIELD / 2) as i32;
        let cell = |x: i32, y: i32| (y + MID) as usize * FIELD + (x + MID) as usize;
        // So near, Mercator is a plane.
        let at = |e: f64, n: f64| {
            let (lat, lon) = geographic(self.middle, e, n);
            glam::DVec2::from(geo::mercator(lat, lon, LAID))
        };
        let o = at(0., 0.);
        let (east, north) = ((at(100., 0.) - o) * (f64::from(SPACING) / 100.), (at(0., 100.) - o) * (f64::from(SPACING) / 100.));
        while self.ring as i32 <= MID {
            let r = self.ring as i32;
            let mut put = |x: i32, y: i32| {
                // The neighbour one step in.
                let inner = |v: i32| if v.abs() == r { v - v.signum() } else { v };
                let from = cell(inner(x), inner(y));
                let (near, climbing) = if r == 0 { (0., false) } else { (self.heights[from], self.walls[from]) };
                let p = o + east * f64::from(x) + north * f64::from(y);
                let h = ground.beside([p.x, p.y], LAID, self.base + f64::from(near)).map_or(near, |h| (h - self.base) as f32);
                // Level up to a wall, for who passes close by, and up it in steps.
                let most = STEEP * SPACING;
                let wall = (h - near).abs() > most;
                self.walls[cell(x, y)] = wall;
                self.heights[cell(x, y)] = if wall && !climbing { near } else { h.clamp(near - 3. * most, near + 3. * most) };
            };
            for x in -r..=r {
                put(x, -r);
                if r > 0 { put(x, r); }
            }
            for y in 1 - r..r {
                put(-r, y);
                put(r, y);
            }
            self.ring += 1;
            if !more() { break; }
        }
        self.ring as i32 > MID
    }
}

/// Where the scene is in the world, for one frame.
#[derive(Clone, Copy, PartialEq)]
struct Place {
    /// On the ground under the scene's origin.
    pose: Pose,
    /// From metres east, up and south of there to the scene.
    scene: Mat4,
}

impl Place {
    fn new(geo_frame: &GeoFrame, height: f64) -> Self {
        let (lat, lon) = geo_frame.car();
        let pose = Pose::new(lat, lon, height);
        let to = |d: DVec3| {
            let (lat, lon, _) = geo::geographic(pose.world(d));
            geo_frame.to_scene(lat, lon)
        };
        let o = to(DVec3::ZERO);
        let axis = |d: DVec3| ((to(d * 100.) - o) / 100.).extend(0.);
        Self { pose, scene: Mat4::from_cols(axis(DVec3::X), glam::Vec4::Y, axis(DVec3::Z), o.extend(1.)) }
    }

    /// As seen from a place in the scene.
    fn from(&self, eye: Vec3) -> (Pose, Mat4) {
        let local = self.scene.inverse().transform_point3(eye);
        let turn = Mat4::from_cols(self.scene.x_axis, self.scene.y_axis, self.scene.z_axis, eye.extend(1.));
        (Pose { origin: self.pose.world(local.as_dvec3()), ..self.pose }, turn)
    }
}

/// The car at the playhead, and how it came there.
pub struct Moment<'a> {
    pub geo: &'a GeoFrame,
    pub poses: Poses<'a>,
    pub route: &'a [Fix],
    pub pose: Option<PoseSample>,
    /// What moves the map now ([`World::off`]).
    pub astray: Vec2,
    /// Metres per second.
    pub speed: Option<f64>,
    pub lanes: &'a Lanes,
    /// `route` goes on: tiles may come early, though nothing else may tell.
    pub known: bool,
}

/// Where the car is on the map.
struct Matched {
    /// In the plane of the poses.
    at: [f64; 2],
    time: f64,
    /// What GPS lacks to be on the road, metres east and north.
    off: Option<DVec2>,
    /// Metres above the ellipsoid.
    level: Option<f64>,
    enclosed: f32,
    cover: f32,
    /// Nothing to drive on ([`track::lost`]).
    lost: bool,
}

/// How many lanes the car sees to its left and right.
fn beside(lanes: &Lanes, time: f64) -> [u8; 2] {
    let Some(i) = lanes.packets.index_at(time).filter(|i| time - lanes.packets.time(*i) < 1.) else { return [0; 2] };
    /// Metres ahead, where all of them are in sight.
    const AHEAD: f32 = 6.;
    let mut at: Vec<f32> = lanes.packets.items(i).iter().filter_map(|l| {
        let w = lanes.lines(l)[0].windows(2).find(|w| (w[0].x..=w[1].x).contains(&AHEAD))?;
        Some(-(w[0].y + (w[1].y - w[0].y) * (AHEAD - w[0].x) / (w[1].x - w[0].x).max(1e-3)))
    }).filter(|x| x.abs() > 2. && x.abs() < 12.).collect();
    at.sort_by(f32::total_cmp);
    // Reported twice where one splits.
    at.dedup_by(|b, a| *b - *a < 2. && (*b > 0.) == (*a > 0.));
    let right = at.iter().filter(|x| **x > 0.).count();
    [at.len() - right, right].map(|n| n.min(4) as u8)
}

/// Where the car was found, by the metres it had driven: in the plane of its
/// poses, and on the map. And whether it was below ground.
type Trail = VecDeque<(f64, [f64; 2], (f64, f64), bool)>;

/// How far the wheels had strayed at each place, against now.
fn bends(trail: &Trail, place: impl Fn(f64, f64) -> DVec2, middle: (f64, f64)) -> Vec<(f64, DVec2, bool)> {
    let off = |at: [f64; 2], found: (f64, f64)| DVec2::from(local_position(middle, found)) - place(at[0], at[1]);
    let Some(now) = trail.back().map(|t| off(t.1, t.2)) else { return vec![] };
    trail.iter().map(|t| (t.0, off(t.1, t.2) - now, t.3)).collect()
}

/// The way here, [`track::STEP`] apart, without what came before a gap. Without
/// GPS it is where the car was found then.
fn places(scene: &Moment, bends: &[(f64, DVec2, bool)], place: impl Fn(f64, f64) -> DVec2) -> Vec<track::Place> {
    /// Seconds after which a fix no longer counts, while driving.
    const LOST: f64 = 2.5;
    let mut out: Vec<track::Place> = vec![];
    let (Poses::Local(poses), Some(pose)) = (scene.poses, &scene.pose) else { return out };
    // A seekable replay can prefetch past the portal. The first fix outside
    // must not restore GPS while the car is still in the tunnel.
    let route = &scene.route[..scene.route.partition_point(|f| f.time <= pose.time)];
    let near = |t: f64| {
        let i = route.partition_point(|f| f.time <= t);
        [i.checked_sub(1), Some(i)].into_iter().flatten().filter_map(|i| route.get(i)).any(|f| (f.time - t).abs() < LOST)
    };
    let fix = near(pose.time) && !bends.last().is_some_and(|b| b.2);
    let bent = |metres: f64, seen: bool| match bends.get(bends.partition_point(|b| b.0 < metres)) {
        Some((_, by, under)) if !fix || !seen || *under => (*by, false),
        _ => (DVec2::ZERO, seen),
    };
    let end = poses.partition_point(|p| p.time <= pose.time);
    let mut metres = pose.meters;
    let mut last = place(pose.east, pose.north);
    let (s, c) = (pose.heading - scene.geo.map_rotation()).sin_cos();
    out.push(track::Place { at: last, along: DVec2::new(c, s), fix, seen: beside(scene.lanes, pose.time) });
    for p in poses[..end].iter().rev() {
        if pose.meters - p.meters > track::BACK { break; }
        if metres - p.meters >= track::STEP {
            let at = place(p.east, p.north);
            if (last - at).length() > 0.5 {
                let (by, fix) = bent(p.meters, near(p.time));
                out.push(track::Place { at: at + by, along: (last - at).normalize(), fix, seen: beside(scene.lanes, p.time) });
                (metres, last) = (p.meters, at);
            }
        }
        if p.gap { break; }
    }
    out.reverse();
    out
}

#[test]
fn a_fix_past_the_portal_cannot_end_an_outage_early() {
    use crate::analysis::{geo::Registration, route::{add_fix, add_pose}};
    let mut log = Log::default();
    for i in 0..=60 {
        let t = f64::from(i) / 10.;
        add_pose(&mut log.poses, t, 1, i as f32, 0., 0.);
        if i <= 20 || i == 60 {
            let (lat, lon) = geographic((0.826_878, 0.149_051), f64::from(i), 0.);
            add_fix(&mut log.route, t, lat, lon, 0.);
        }
    }
    let poses = Poses::Local(&log.poses);
    let pose = PoseSample::of(&log.poses[50]);
    let geo = Registration::default().at(&log.route, poses, Some(&pose), pose.time).unwrap();
    let scene = Moment { geo: &geo, poses, route: &log.route, pose: Some(pose), astray: Vec2::ZERO, speed: None, lanes: &log.lanes, known: true };
    let path = places(&scene, &[], DVec2::new);
    assert!(path.first().unwrap().fix);
    assert!(!path.last().unwrap().fix);
}

pub struct World {
    map: Map<Piece>,
    pub renderer: MapRenderer,
    ground: Ground,
    waiting: VecDeque<Arc<Piece>>,
    draw: Vec<TileId>,
    field: Option<Field>,
    laying: Option<Field>,
    /// The tiles changed since the field was begun.
    stale: bool,
    place: Option<Place>,
    pub watch: live::Watch,
    estimate: Option<Estimate>,
    /// Its picture, and where that lies now.
    seen: (wgpu::Texture, wgpu::TextureView),
    seen_at: [[f32; 4]; 2],
    stripes: usize,
    source: Option<files::Source>,
    ahead: Option<Ahead>,
    towns: town::Towns,
    matched: Option<Matched>,
    trail: Trail,
    /// Ground lies between the car and who looks at it, since when.
    hidden: bool,
    buried_since: Option<f64>,
    /// Only land from here.
    ends: bool,
    /// By the drive's time, when it last had to go, since when it could be back,
    /// and the last look.
    went: Option<f64>,
    fine_since: Option<f64>,
    looked: f64,
    shown: bool,
    /// Its pictures are there.
    pub dressed: bool,
    now: f64,
    /// Milliseconds since the frame before.
    passed: f64,
    /// Where the car plans to be, x and z of the scene, and how far the leaves
    /// above the way there have opened, 0 to 1.
    pub path: Vec3,
    /// The samples its pipelines were made for.
    samples: u32,
}

impl World {
    /// `source` has a store of the map platform.
    fn new(r: &Renderer, map: Map<Piece>) -> Self {
        let target = r.target();
        let mut renderer = MapRenderer::within(&r.gpu.device, &r.gpu.queue, target.format, target.samples, Depth::Usual, std::iter::empty());
        // Before any tile, so that no visible frame waits for the driver.
        renderer.warm();
        let seen = r.gpu.device.create_texture(&super::gpu::texture_2d(
            "seen road", [live::SIZE as u32; 2], wgpu::TextureFormat::Rg8Unorm, wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        ));
        Self {
            watch: Default::default(), estimate: None, seen: (seen.clone(), seen.create_view(&Default::default())), seen_at: [[0.; 4]; 2], stripes: 0,
            map, renderer, ground: Ground::default(), waiting: VecDeque::new(), draw: vec![], field: None, laying: None, stale: false,
            place: None, source: None, ahead: None, towns: Default::default(), matched: None, trail: Trail::new(), hidden: false, buried_since: None, ends: false, went: None, fine_since: None, looked: f64::NAN, shown: false, dressed: false, now: 0., passed: 0., path: Vec3::ZERO, samples: target.samples,
        }
    }

    /// Of a store in memory or elsewhere, without photographs. Decodes on so
    /// many threads, or within the frame.
    #[cfg(all(test, feature = "native"))]
    pub fn made_up(r: &Renderer, store: impl map_runtime::MapSource + 'static, threads: usize) -> Self {
        let decoder = if threads > 0 { Decoder::threads(threads) } else { Decoder::inline(1e3) };
        let map = Map::new(Box::new(store), Select::Channel("rolling".into()), Budget::default(), decoder);
        Self { dressed: true, ..Self::new(r, map) }
    }

    /// Where on the map the car stands: radians, and metres above the ellipsoid.
    #[cfg(all(test, feature = "native"))]
    pub fn standing(&self) -> Option<(f64, f64, f64)> {
        self.place.map(|p| geo::geographic(p.pose.origin))
    }

    /// The lowest and the highest ground at a place, both in the same units.
    #[cfg(all(test, feature = "native"))]
    pub fn surfaces(&self, (lat, lon): (f64, f64)) -> Option<[f64; 2]> {
        self.ground.both(geo::mercator(lat, lon, LAID), LAID)
    }

    /// The scene's pictures that the map looks things up in, whenever they are
    /// others.
    pub fn show(&mut self, cast: &wgpu::TextureView) {
        self.renderer.show(&HostViews { cast, seen: &self.seen.1 });
    }

    /// Without its pictures it loads, and waits for them to show.
    pub fn dress(&mut self, pictures: impl Iterator<Item = Ready>) {
        self.renderer.dress(pictures);
        self.dressed = true;
    }

    /// Whether it still draws into the scene's pass: a change of quality needs
    /// other pipelines.
    pub fn fits(&self, r: &Renderer) -> bool {
        self.samples == r.target().samples
    }

    pub fn set_quality(&mut self, quality: map_render::Quality) {
        self.renderer.quality = quality;
    }

    /// Loads along the way too.
    fn fetching(mut self, source: files::Source) -> Self {
        self.source = Some(source);
        self
    }

    /// Whether the map is the world now.
    pub fn shown(&self) -> bool {
        self.shown
    }

    /// Milliseconds since the frame before.
    pub fn passed(&self) -> f64 {
        self.passed
    }

    /// Deduplicated source credits for the active snapshot, in order.
    pub fn credits(&self) -> Option<String> {
        let mut seen: Vec<&str> = vec![];
        for s in self.map.snapshot().iter().flat_map(|s| &s.sources) {
            if !s.credit.is_empty() && !seen.contains(&s.credit.as_str()) {
                seen.push(&s.credit);
            }
        }
        (!seen.is_empty()).then(|| seen.join(" · "))
    }

    /// Whether it has no streets here.
    pub fn ends(&self) -> bool {
        self.ends
    }

    /// How far below something the car is, 0 to 1.
    pub fn enclosed(&self) -> f32 {
        self.matched.as_ref().filter(|_| self.shown).map_or(0., |m| m.enclosed)
    }

    /// Lower the following camera before the portal and until the eye is out.
    pub fn cover(&self) -> f32 {
        self.matched.as_ref().filter(|_| self.shown).map_or(0., |m| m.cover)
    }

    /// Loads around the car, and brings the scene's slope up to date. Returns
    /// whether that changes the picture.
    pub fn update(&mut self, r: &mut Renderer, scene: Option<Moment>, now: f64) -> bool {
        self.passed = (now - std::mem::replace(&mut self.now, now)).clamp(0., 400.);
        let was = (self.place, self.shown);
        let Some(scene) = scene.filter(|s| s.geo.presence > 0.) else {
            (self.place, self.shown, self.looked) = (None, false, f64::NAN);
            return was.1;
        };
        let geo_frame = scene.geo;
        let car = geo_frame.car();
        // What is known of the ground, however coarse: tiles load by distance.
        let height = self.height(car).or_else(|| self.ground.top(car.0, car.1));
        let mut changed = self.load(&Place::new(geo_frame, height.unwrap_or(0.)), r, now);
        if r.parked.is_none() { self.hurry(&scene, car, now); }
        let (known, came) = self.towns.follow(car, |id| self.map.semantic(id));
        if known { self.track(&scene, came); }
        // Before it shows, nothing has moved the car onto its road.
        let stands = match self.matched.as_ref().and_then(|m| m.off).filter(|_| !self.shown) {
            Some(off) => geo_frame.corrected(0., 0., 0.).moved(-off.x - f64::from(scene.astray.x), -off.y - f64::from(scene.astray.y)).car(),
            None => car,
        };
        self.follow(stands);
        // Better the older look than a car in the meadow above its road.
        let lost = self.matched.as_ref().is_some_and(|m| m.lost);
        let time = scene.pose.map_or(self.looked, |p| p.time);
        let along = scene.pose.map_or(DVec2::Y, |p| DVec2::from_angle(p.heading - geo_frame.map_rotation()));
        self.hidden = self.hides(time, along, stands);
        self.ends = !self.goes_on(stands, along);
        let fine = self.dressed && known && !lost && !self.hidden && !self.ends && self.height(stands).is_some() && self.covers(car);
        self.take_over(fine, time);
        if self.shown {
            let field = self.field.as_ref().expect("covered");
            r.lift.grade.drape(&r.gpu.queue, field.of(), &field.heights);
            r.lift.grade.lie(geo_frame.enu_to_scene(field.middle).inverse(), SPAN + SPACING);
            self.place = Some(Place::new(geo_frame, field.base + f64::from(r.lift.grade.under())));
        } else {
            self.place = None;
        }
        changed |= was != (self.place, self.shown);
        changed
    }

    /// Whether ground hides the car: whatever is wrong then, with the map or
    /// with where the car is, the older look is better.
    fn hides(&mut self, time: f64, along: DVec2, car: (f64, f64)) -> bool {
        /// Metres in the ground that a wall or a ridge may take, and for how
        /// many seconds more.
        const RIDGE: f64 = 4.;
        const PASSES: f64 = 0.4;
        let bad = self.height(car).is_some_and(|here| self.buried(car, along, here) > RIDGE);
        if !bad { self.buried_since = None; }
        bad && { let since = *self.buried_since.get_or_insert(time); !self.shown || time - since >= PASSES }
    }

    /// Whether the map goes on from here: beyond its streets it has only land.
    /// Looks ahead, farther to begin with than to go on.
    fn goes_on(&self, car: (f64, f64), along: DVec2) -> bool {
        let ahead = if self.shown { 50. } else { 200. };
        [0., ahead].into_iter().all(|far| {
            let (lat, lon) = geographic(car, along.x * far, along.y * far);
            self.map.detailed(TileId::containing(lat, lon, UNIT)) != Some(false)
        })
    }

    /// Takes over at once, but once it had to go it returns only for good: two
    /// looks in turn are worse than either. Paused nobody waits.
    fn take_over(&mut self, fine: bool, time: f64) {
        /// Seconds of the drive.
        const STEADY: f64 = 4.;
        let still = std::mem::replace(&mut self.looked, time) == time;
        if self.shown && !fine { self.went = Some(time); }
        if !fine || self.went.is_some_and(|t| time < t) { self.fine_since = None; }
        let since = if fine { *self.fine_since.get_or_insert(time) } else { time };
        self.shown = fine && (self.shown || still || self.went.is_none_or(|t| !(0. ..60.).contains(&(time - t))) || time - since >= STEADY);
    }

    /// Metres in the ground on the way from the usual camera, behind a car that
    /// stands at `here` and looks `along`, to the car.
    fn buried(&self, car: (f64, f64), along: DVec2, here: f64) -> f64 {
        const STEP: f64 = 0.5;
        let eye = camera::CameraRig::new(camera::View::Follow, 1.).eye().as_dvec3();
        let (from, to) = (here + eye.y, here + 1.);
        let eye = DVec2::new(along.y, -along.x) * eye.x - along * eye.z;
        let steps = (eye.length() / STEP) as i32;
        (0..steps).filter(|i| {
            let left = 1. - f64::from(*i) / f64::from(steps);
            let (lat, lon) = geographic(car, eye.x * left, eye.y * left);
            self.ground.both(geo::mercator(lat, lon, LAID), LAID).is_some_and(|[low, _]| to + (from - to) * left < low - 0.3)
        }).count() as f64 * STEP
    }

    /// Fetches what the car will need: along a recording's own way, else along
    /// the roads ahead.
    fn hurry(&mut self, scene: &Moment, car: (f64, f64), now: f64) {
        let (Some(source), Some(snapshot), Some(pose)) = (&self.source, self.map.snapshot(), &scene.pose) else { return };
        let ahead = self.ahead.get_or_insert_with(|| source.ahead(snapshot));
        source.refresh(car);
        let heading = std::f64::consts::FRAC_PI_2 - (pose.heading - scene.geo.map_rotation());
        let speed = scene.speed.unwrap_or(0.);
        let route: Option<Vec<(f64, f64)>> = scene.known.then(|| {
            let mut last = f64::NEG_INFINITY;
            scene.route.iter().filter(|f| f.time >= pose.time && f.time < pose.time + 400.).filter(|f| {
                let far = f.meters - last >= 40.;
                if far { last = f.meters; }
                far
            }).map(|f| (f.lat, f.lon)).collect()
        });
        let busy = self.map.stats().busy();
        ahead.update(&map_runtime::Trip { place: car, heading, speed, route: route.as_deref().filter(|r| r.len() > 1) }, busy, now);
    }

    /// Finds the road the car came along, and its storey: every two metres, and
    /// after a jump or new tiles.
    fn track(&mut self, scene: &Moment, came: bool) {
        let Some(pose) = &scene.pose else { return };
        let here = [pose.east, pose.north];
        let gone = |m: &Matched| (m.at[0] - here[0]).hypot(m.at[1] - here[1]);
        let jumped = self.matched.as_ref().is_none_or(|m| gone(m) > 25. || pose.time < m.time - 0.01 || pose.time > m.time + 20.);
        if !jumped && !came && !self.stale && self.matched.as_ref().is_some_and(|m| gone(m) < 2.) { return; }
        // By GPS alone: what moves the map now isn't evidence.
        let by_gps = scene.geo.corrected(0., 0., 0.).moved(-f64::from(scene.astray.x), -f64::from(scene.astray.y));
        let middle = by_gps.car();
        if jumped { self.trail.clear(); }
        let place = |e, n| DVec2::from(local_position(middle, by_gps.ground(e, n)));
        let places = places(scene, &bends(&self.trail, place, middle), place);
        let ways = self.towns.ways(middle, track::BACK);
        let roads = track::Roads::new(&ways, &places);
        let last = self.matched.as_ref().filter(|_| !jumped);
        let found = roads.astray(&places, last.and_then(|m| m.off));
        // Settles instead of following every fix.
        let off = match (last.and_then(|m| m.off), found) {
            // The lanes in sight say it better, and count from here.
            (Some(a), Some(b)) => Some(a.lerp(b, if self.watch.estimate.is_some_and(|e| e.confidence > 0.45 && e.right.abs() < 0.5) { 0.02 } else { 0.25 })),
            (_, b) => b,
        };
        let at16 = |p: DVec2| {
            let (lat, lon) = geographic(middle, p.x, p.y);
            geo::mercator(lat, lon, LAID)
        };
        let ground = &self.ground;
        let storey = roads.storey(&places, off.unwrap_or(DVec2::ZERO), |p| ground.both(at16(p), LAID));
        // The long fit can lag a bend. Honour the current bore's width
        // before testing whether the road below us has disappeared.
        let off = off.map(|by| by + storey.map_or(DVec2::ZERO, |s| s.inset));
        let level = storey.map(|s| s.height).or_else(|| last.and_then(|m| m.level));
        // Something above, before, here and behind.
        let along = places.last().map_or(DVec2::Y, |p| p.along);
        let mut cover = 0_f32;
        let mut covered = 0;
        if let Some(level) = level {
            for k in -18..=12 {
                let distance = f64::from(k) * 2.;
                let p = off.unwrap_or(DVec2::ZERO) + along * distance;
                // On the way down or up it is still our road.
                if ground.both(at16(p), LAID).is_some_and(|[low, high]| high - low > 2.4 && (low - level).abs() < 1. + 0.2 * distance.abs()) {
                    if k >= -12 && k % 3 == 0 { covered += 1; }
                    // The eye follows some ten metres behind the car.
                    let away = (distance + 6.).abs();
                    cover = cover.max(1. - crate::analysis::terrain::smoothstep(away, 10., 30.) as f32);
                }
            }
        }
        let lost = storey.is_some_and(|s| s.torn >= 4) || track::lost(&roads, &places, off.unwrap_or(DVec2::ZERO), |p| ground.both(at16(p), LAID), |p| ground.paved(at16(p), LAID));
        if let Some(off) = off {
            let found = place(here[0], here[1]) + off;
            let under = covered > 2 || storey.is_some_and(|s| s.tunnel || s.torn > 0 && self.trail.back().is_some_and(|t| t.3));
            self.trail.push_back((pose.meters, here, geographic(middle, found.x, found.y), under));
            while self.trail.front().is_some_and(|t| t.0 < pose.meters - track::BACK) { self.trail.pop_front(); }
        }
        self.matched = Some(Matched { lost, at: here, time: pose.time, off, level, cover, enclosed: covered as f32 / 9. });
        // The field continues one storey. If that was the wrong one, another
        // is due before anyone sees it.
        let stands = if self.shown { scene.geo.car() } else { off.map_or(middle, |o| geographic(middle, o.x, o.y)) };
        if let (Some(level), Some(held)) = (level, self.height(stands)) {
            // GPS alone may put the car beside the road, where no surface is as
            // high: compare with the one nearest to it.
            let (lat, lon) = stands;
            let there = self.ground.beside(geo::mercator(lat, lon, LAID), LAID, level);
            if there.is_some_and(|there| (held - there).abs().min((held - level).abs()) > 1.) { (self.field, self.laying) = (None, None); }
        }
    }

    /// Metres east and north that the map has to move for the car to be on its
    /// road. None while no road explains the way driven.
    pub fn off(&self) -> Option<Vec2> {
        self.matched.as_ref().filter(|_| self.shown)?.off.map(|o| -o.as_vec2())
    }

    /// Holds the map against the lines the car sees. Returns whether that
    /// changes the picture.
    pub fn watch(&mut self, r: &Renderer, geo_frame: &GeoFrame, log: &Log, time: f64, car: &PoseSample) -> bool {
        let Some(place) = &self.place else { return false };
        let towns = &self.towns;
        let to_scene = geo_frame.enu_to_scene(geo_frame.car());
        let busy: Vec<(Vec2, f32)> = towns.0.iter().flat_map(|t| {
            let by = DVec2::from(local_position(geo_frame.car(), t.middle())).as_vec2();
            t.busy.iter().map(move |b| (b.0 + by, b.1)).filter(|b| b.0.length() < 80.)
        }).map(|(p, reach)| (to_scene.transform_point3(p.extend(0.)).xz(), reach)).collect();
        let plain = |p: Vec2| busy.iter().all(|b| b.0.distance(p) > b.1);
        let new = self.watch.see(log, time, car, r.scenery.snap().right as f32, plain, || {
            /// Metres from the car, beyond which no line is seen well.
            const NEAR: f32 = 60.;
            towns.0.iter().flat_map(|t| {
                let to = geo_frame.enu_to_scene(t.middle());
                let car = to.inverse().transform_point3(Vec3::ZERO).truncate();
                t.near(car, NEAR).filter_map(move |o| live::Shape::new(o.ring.iter().map(|q| to.transform_point3(q.extend(0.)).xz()).collect()))
            }).collect()
        });
        self.seen_at = self.watch.placement(car);
        if !new { return false; }
        // By GPS alone, as every estimate counts. Never against one set by hand.
        let snap = r.scenery.snap();
        self.estimate = self.watch.estimate.filter(|e| e.confidence > 0.3 && crate::scenery::nudge() == Default::default())
            .map(|e| Estimate { right: e.right + snap.right, yaw: e.yaw + snap.yaw, ..e });
        super::texture::write_pixels(&r.gpu.queue, &self.seen.0, bytemuck::cast_slice(&self.watch.picture()));
        let back = place.scene.inverse();
        let ground = |p: Vec2| back.transform_point3(Vec3::new(p.x, r.lift.grade.at(p) + 0.01, p.y));
        let stripes: Vec<_> = self.watch.stripes(car).into_iter().map(|ends| map_render::Stripe { ends: ends.map(ground), width: 0.13 }).collect();
        if stripes.len() + self.stripes > 0 { self.renderer.stripe(place.pose, &stripes); }
        self.stripes = stripes.len();
        true
    }

    /// How the map should still move to lie on the car's lines.
    pub fn estimate(&self) -> Option<Estimate> {
        self.estimate.filter(|_| self.shown())
    }

    /// Whether there are streets: to take over the finest tiles around the car,
    /// then whatever has them, for as long as it is on the map.
    fn covers(&self, car: (f64, f64)) -> bool {
        const AROUND: f64 = 45.;
        let has = |e: f64, n: f64, z: u8| {
            let (lat, lon) = geographic(car, e, n);
            self.draw.contains(&TileId::containing(lat, lon, z))
        };
        if self.shown { return has(0., 0., FINEST) || has(0., 0., UNIT); }
        // Some may be too heavy for this device, and never come.
        let done = self.map.state() == State::Ready && !self.busy();
        [(0., 0.), (AROUND, 0.), (-AROUND, 0.), (0., AROUND), (0., -AROUND)].into_iter().all(|(e, n)| has(e, n, FINEST) || done && has(e, n, UNIT))
    }

    /// Whether the map has painted there what the car reports at a scene (x, z).
    pub fn painted(&self, at: Vec2, mark: Mark) -> bool {
        let Some(place) = self.place.as_ref().filter(|_| self.shown) else { return false };
        let p = place.scene.inverse().transform_point3(Vec3::new(at.x, 0., at.y));
        let (lat, lon, _) = geo::geographic(place.pose.origin);
        // A crossing is as long as the road is wide.
        let reach = if mark == Mark::Crossing { 3.5 } else { 2.5 };
        self.towns.0.iter().any(|t| {
            let p = Vec2::new(p.x, -p.z) + DVec2::from(local_position(t.middle(), (lat, lon))).as_vec2();
            t.marks.iter().any(|m| m.1 == mark && m.0.distance(p) < reach)
        })
    }

    /// Of the ground where the car stands, on its storey.
    fn height(&self, (lat, lon): (f64, f64)) -> Option<f64> {
        let field = self.field.as_ref()?;
        let (e, n) = local_position(field.middle, (lat, lon));
        // Within what was laid.
        if e.abs().max(n.abs()) > f64::from(SPAN) / 2. - 4. { return None; }
        Some(field.at(Vec2::new(e as f32, n as f32)))
    }

    fn load(&mut self, place: &Place, r: &Renderer, now: f64) -> bool {
        let (pose, turn) = place.from(r.camera.eye());
        let mut view = map_runtime::View::new(pose.origin, {
            let ahead = turn.inverse().transform_vector3(r.camera.forward());
            (pose.axes[0] * f64::from(ahead.x) + pose.axes[1] * f64::from(ahead.y) + pose.axes[2] * f64::from(ahead.z)).normalize()
        });
        if r.parked.is_some() {
            // A soft street-level backdrop only needs the immediate
            // neighbourhood. Keep detailed meshes around the car.
            view.detail = 0.4;
            view.far = 600.;
        } else {
            view.detail = f64::from(self.renderer.quality.models.max(0.7));
        }
        let selection = self.map.update(&view, now);
        for id in &selection.evicted {
            self.waiting.retain(|t| t.packed.id() != *id);
            self.renderer.free(*id);
            self.ground.remove(*id);
        }
        self.waiting.extend(selection.ready.iter().cloned());
        let changed = self.draw != selection.draw;
        self.draw.clone_from(&selection.draw);
        let start = super::now_ms();
        while let Some(tile) = self.waiting.front() {
            if let Some(size) = self.renderer.upload(&tile.packed) {
                let id = tile.packed.id();
                self.ground.add(id, tile.ground.clone());
                self.map.uploaded(id, size);
                self.waiting.pop_front();
                self.stale = true;
            }
            // Else the parts would all go with the next picture.
            r.gpu.queue.submit([]);
            if super::now_ms() - start >= UPLOAD_MS.max(self.passed * UPLOAD_SHARE) { break; }
        }
        changed
    }

    /// Keeps the field about the car.
    fn follow(&mut self, car: (f64, f64)) {
        let from = |f: &Field| {
            let (e, n) = local_position(f.middle, car);
            Vec2::new(e as f32, n as f32)
        };
        // A jump: another place, and maybe another storey.
        if self.laying.as_ref().is_some_and(|f| from(f).length() > SPAN / 3.) { self.laying = None; }
        if self.laying.is_none() {
            let held = self.field.as_ref().map(|f| (from(f).length(), f)).filter(|f| f.0 < SPAN / 3.);
            if held.is_none_or(|(d, _)| d > LEASH) || self.stale {
                let level = self.matched.as_ref().and_then(|m| m.level);
                // The road's own height, where the last field took a wall for level.
                let base = held.map(|(_, f)| f.at(from(f))).filter(|h| level.is_none_or(|l| (h - l).abs() < 0.7)).or(level).or_else(|| self.ground.top(car.0, car.1));
                self.stale = false;
                self.laying = base.map(|base| Field::new(car, base));
            }
        }
        let Some(laying) = &mut self.laying else { return };
        let start = super::now_ms();
        // The map waits for the first. On another storey it must not go.
        let time = if self.field.is_some() { FIELD_MS } else if self.shown { f64::INFINITY } else { 6. * FIELD_MS };
        if laying.lay(&self.ground, || super::now_ms() - start < time) { self.field = self.laying.take(); }
    }

    /// For scripts: whether it is the world, still loads, and what it draws.
    pub fn status(&self) -> String {
        let (s, d) = (self.map.stats(), self.renderer.stats());
        serde_json::json!({
            "shown": self.shown(), "state": format!("{:?}", self.map.state()), "busy": self.busy(),
            "waiting": s.waiting, "requests": s.requests, "indexing": s.indexing, "uploading": self.waiting.len(),
            "tiles": self.draw.iter().map(|t| format!("{}/{}/{}", t.z, t.x, t.y)).collect::<Vec<_>>(),
            "draws": d.draws, "triangles": d.triangles, "gpuMB": s.gpu_bytes >> 20, "cpuMB": s.cpu_bytes >> 20,
            "hidden": self.hidden, "ends": self.ends, "lost": self.matched.as_ref().is_some_and(|m| m.lost), "level": self.matched.as_ref().and_then(|m| m.level), "enclosed": self.enclosed(), "field": self.field.is_some(), "towns": self.towns.0.len(), "off": self.watch.estimate.map(|e| [e.right, e.yaw, e.confidence]), "gap": self.watch.gap, "stripes": self.stripes, "exposure": self.renderer.exposure(),
        }).to_string()
    }

    /// Where the car plans to be. Leaves open and close over some frames, or at
    /// once where nobody watches. True if that changed.
    pub fn heads(&mut self, to: Option<Vec2>, at_once: bool) -> bool {
        /// Milliseconds.
        const EASE: f64 = 400.;
        let step = if at_once { 1. } else { (self.passed / EASE) as f32 };
        let to = match to {
            Some(p) => p.extend((self.path.z + step).min(1.)),
            None => self.path.truncate().extend((self.path.z - step).max(0.)),
        };
        std::mem::replace(&mut self.path, to) != to
    }

    /// Whether this picture isn't finished.
    pub fn unfinished(&self) -> bool {
        self.shown() && !self.renderer.settled()
    }

    /// Whether more is on its way without anything moving.
    pub fn busy(&self) -> bool {
        let s = self.map.stats();
        !self.dressed || matches!(self.map.state(), State::Loading) || !self.waiting.is_empty() || self.laying.is_some() || self.stale
            || s.busy()
    }

    /// Shadows and the draw list. `uniform` is the scene's own, and learns
    /// about the map's shadows.
    pub fn prepare(&mut self, encoder: &mut wgpu::CommandEncoder, scene: &Seen, slope: [[f32; 4]; 3], uniform: &mut FrameUniform) {
        let Some(place) = &self.place else { return };
        let (eye, clip) = (Vec3::from_slice(&uniform.camera[..3]), Mat4::from_cols_array_2d(&uniform.view_proj));
        let (pose, turn) = place.from(eye);
        let back = turn.inverse();
        let toward = |v: Vec3| back.transform_vector3(v).normalize_or(Vec3::Y);
        self.renderer.light = light(uniform, toward(Vec3::from_slice(&uniform.to_sun[..3])));
        let shadows = uniform.camera[3] > 0.;
        self.renderer.host = Some(Host {
            clip: clip * turn,
            scene: turn,
            cast: shadows.then(|| {
                // The compact map uses the middle of the texture.
                let part = 0.5 * uniform.camera[3];
                let into = Mat4::from_cols_array_2d(&[[part, 0., 0., 0.], [0., -part, 0., 0.], [0., 0., 1., 0.], [0.5, 0.5, 0., 1.]]);
                // What throws them stands in the flat scene.
                (into * Mat4::from_cols_array_2d(&uniform.shadow) * Grade::tilted(slope).inverse(), uniform.sun[3])
            }),
            below: BELOW,
            beam: [uniform.beam[0], uniform.beam[1], uniform.glow[3], uniform.beam[3]],
            seen: self.seen_at,
            sight: scene.focus.map_or(glam::Vec4::ZERO, |(at, reach)| back.transform_vector3(at - eye).extend(reach)),
            // Opening the roof from inside exposes the underside of the city.
            cut: [if scene.focus.is_some() && eye.y - scene.ground > 3.6 { self.cover() } else { 0. }, 2.7, 30.],
            path: if scene.focus.is_some() { glam::vec4(self.path.x, scene.climb, self.path.y, self.path.z * PARTED) } else { glam::Vec4::ZERO },
            sky: uniform.solar[3] > 0.5,
        });
        let above = (eye.y - scene.ground).max(0.5);
        let view = View::toward(pose, toward(scene.forward), scene.fov, scene.size, above);
        // A still has no later frame to bring the rest.
        #[cfg(feature = "capture")]
        self.renderer.settle(&view, &self.draw);
        self.renderer.prepare(encoder, &view, &self.draw);
        uniform.world = [[0.; 4]; 9];
        if let Some((squares, texels)) = self.renderer.sunlight(&pose) {
            for (rows, m) in uniform.world.chunks_exact_mut(4).zip(squares) { rows.copy_from_slice(&(m * back).to_cols_array_2d()); }
            uniform.world[8] = [texels[0], texels[1], 0., self.renderer.exposure()];
        }
        // The cars stand in the light of the map's lamps, not of the guessed ones.
        let (power, bore) = self.renderer.lamplight_level(&place.from(Vec3::ZERO).0);
        uniform.world[8][2] = if bore { 2. } else { 1. };
        uniform.street = self.renderer.lamplight(&pose).map_or([[0.; 4]; 2], |rows| {
            let [u, v] = rows.map(|r| back.transpose() * r);
            [[u.x, u.z, u.w, power], [v.x, v.z, v.w, 1. / u.truncate().length()]]
        });
    }

    /// The map's lamps that shine nearby: where in the scene, and which way.
    pub fn lamps(&self, grade: &Grade) -> impl Iterator<Item = (Vec3, map_render::Lamp)> + '_ {
        let bend = grade.at(Vec2::ZERO);
        let at: Vec<_> = self.place.iter().filter(|_| self.shown).flat_map(|place| self.renderer.lit(&place.pose).map(|l| {
            let p = place.scene.transform_point3(l.at);
            (Vec3::new(p.x, p.y - grade.at(p.xz()) + bend, p.z), l)
        })).collect();
        at.into_iter()
    }
}

impl Field {
    /// Which it is.
    fn of(&self) -> (u64, u64) {
        (self.middle.0.to_bits() ^ self.base.to_bits().rotate_left(7), self.middle.1.to_bits())
    }

    /// Metres above the ellipsoid, east and north of its middle.
    fn at(&self, p: Vec2) -> f64 {
        self.base + f64::from(Grade::sample(&self.heights, p / SPACING + (FIELD / 2) as f32))
    }
}

/// What the camera looks at.
pub struct Seen {
    pub forward: Vec3,
    pub fov: f32,
    pub size: [u32; 2],
    /// The ground below the eye, metres above that at the car.
    pub ground: f32,
    /// What nothing may hide, and how wide a gap it needs.
    pub focus: Option<(Vec3, f32)>,
    /// The road at [`World::path`] lies so much higher than at the car.
    pub climb: f32,
}

/// The scene's light, as the map's materials take it. [`Light::DAY`] is what they
/// were made for and warm already, so the recorded sky only counts against the
/// scene's own noon, and its colours mostly in brightness: eyes adapt, and
/// asphalt stays grey until the sun is about to set.
fn light(u: &FrameUniform, toward: Vec3) -> Light {
    let v = |a: [f32; 4]| Vec3::from_slice(&a[..3]);
    let bright = |c: Vec3| c.dot(Vec3::new(0.2126, 0.7152, 0.0722)).max(1e-5);
    let recorded = u.solar[3] > 0.5;
    let noon = if recorded { crate::render::daylight::midday() } else { Lighting::live(false) };
    let clouded = Weather { cloud: u.weather[0], ..Weather::default() }.overcast();
    let night = if recorded { u.scenery[3] } else { u.zenith[3].max(0.) };
    let smooth = |a: f32, b: f32, x: f32| { let t = ((x - a) / (b - a)).clamp(0., 1.); t * t * (3. - 2. * t) };
    // `exposure` in scene.wgsl.
    let open = if recorded {
        let day = 1.95 + (1.65 - 1.95) * smooth(0.25, 0.65, u.to_sun[1]);
        day + (1. - day) * night
    } else { 1. };
    let full = if recorded { 1.65 } else { 1. };
    // By the height of the sun: from about 9 degrees down to 1.
    let dusk = if recorded { 1. - smooth(0.02, 0.16, u.solar[1]) } else { night };
    let part = |now: Vec3, noon: Vec3, hue: f32| {
        let (a, b) = (bright(now), bright(noon));
        let tone = (now.max(Vec3::splat(1e-5)) / a) / (noon / b);
        tone.powf(hue) * (a * open / (b * full))
    };
    // At night what the scene's own painters are lit by, so that no street is
    // darker on the map, in a calmer blue: `env_lit` and `sky_average` there.
    let calm = |c: Vec3| c.lerp(bright(c) * Vec3::new(0.92, 1., 1.16), 0.65) * 1.15;
    let mirrored = (v(u.sky) + v(u.ground)) * (0.5 * std::f32::consts::PI * 1.1 * 0.7 * u.sky[3]);
    let eased = |day: Vec3, dark: Vec3| if recorded { day.lerp(calm(dark), night) } else { day };
    let filled = noon.fill_intensity / std::f32::consts::PI;
    let sky = part(v(u.sky), noon.sky * filled, 0.25 + 0.6 * dusk);
    // The map has a larger direct component than the replay's fill rig.
    // Compress the extra irradiance on level roads under a high sun,
    // preserving the recorded hue and the light in open shade.
    let mut sun = Light::DAY.sun * part(v(u.sun), noon.sun_color * noon.sun_intensity, 0.25 + 0.5 * dusk);
    if recorded {
        let reference = bright(Light::DAY.sun) * Light::DAY.toward.y;
        sun /= 1. + 0.5 * (bright(sun) * u.to_sun[1] - reference).max(0.);
    }
    Light {
        toward,
        sun: eased(sun, v(u.sun) / std::f32::consts::PI),
        sky: eased(Light::DAY.sky * sky, v(u.sky) + mirrored),
        ground: eased(Light::DAY.ground * part(v(u.ground), noon.ground * filled, 0.25 + 0.6 * dusk), v(u.ground) + mirrored * 0.6),
        bounce: eased(Light::DAY.bounce * sky, (v(u.sky) + mirrored) * 0.8),
        haze: v(u.fog) * open,
        // Less than that in mist, but never clearer.
        sight: Light::DAY.sight.min(1. / u.weather[3].max(1e-6)),
        // A photograph of a blue sky: clouds take the blue out.
        dome: part(v(u.horizon) + v(u.zenith), noon.horizon + noon.zenith, 1.) * Vec3::ONE.lerp(Vec3::new(1.2, 0.97, 0.74), clouded),
        exposure: 1.,
        adapt: night < 0.5,
        lamps: night,
        // `film` and `neutral` in scene.wgsl.
        dark: if recorded { dusk } else { 0.78 * night },
    }
}

#[test]
fn asphalt_is_grey_in_any_daylight() {
    use crate::analysis::celestial::{Bearing, Sky};
    let rig = crate::render::camera::CameraRig::new(crate::render::camera::View::Follow, 1.);
    let sky = |altitude: f64| Sky { sun: Bearing { altitude: altitude.to_radians(), azimuth: 4. }, moon: Bearing { altitude: -0.5, azimuth: 2. }, phase: 0.5 };
    let on_road = |altitude: f64| {
        let day = crate::render::daylight::Daylight::new(&sky(altitude), 1.);
        let u = FrameUniform::recorded(&rig, &day, Default::default(), 0., true, &crate::render::quality::Quality::Full.budget(), true);
        let l = light(&u, Vec3::Y);
        (l.sky + l.sun * u.to_sun[1], l.sky)
    };
    let noon = on_road(35.).0;
    for altitude in [8., 12., 20., 35., 60.] {
        let (sunny, shade) = on_road(altitude);
        assert!(sunny.x / sunny.z < 1.25, "{altitude}: {sunny}");
        assert!(shade.x / shade.z < 1.02, "{altitude}: {shade}");
        // Bright enough to see, and not twice exposed.
        assert!((0.5..1.25).contains(&(sunny.y / noon.y)), "{altitude}: {sunny} at noon {noon}");
    }
    // It gets dark without a jump, and never too dark to see.
    let mut last = on_road(12.).0;
    for step in 1..=280 {
        let now = on_road(12. - f64::from(step) * 0.1).0;
        assert!((now.y / last.y - 1.).abs() < 0.08, "{step}: {last} {now}");
        last = now;
    }
    assert!((0.08..0.25 * noon.y).contains(&last.y), "{last}");
}


/// One of [`map_render::PICTURES`] from its file.
fn ready(index: usize, webp: &[u8]) -> Option<Ready> {
    let mut decoder = image_webp::WebPDecoder::new(std::io::Cursor::new(webp)).ok()?;
    let (width, height) = decoder.dimensions();
    let mut bytes = vec![0; decoder.output_buffer_size()?];
    decoder.read_image(&mut bytes).ok()?;
    let rgba = if decoder.has_alpha() { bytes } else { bytes.chunks_exact(3).flat_map(|c| [c[0], c[1], c[2], 255]).collect() };
    Some(Ready::new(index, &map_render::Picture { size: [width, height], rgba }))
}
