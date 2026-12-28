//! The map around the car, drawn by map-render (docs/maps.md) in the scene's
//! own pass. Where it has the car's surroundings, it is the world: ground,
//! streets, houses, trees and what the sun does to them. The scene's painters
//! of the same things ([`Painter::scenery`]) then rest, and everything the car
//! saw stands on the map's ground, which [`Grade`] bends the flat scene to.
//!
//! [`Painter::scenery`]: super::renderer::Painter::scenery
use crate::analysis::geo::GeoFrame;
use crate::analysis::pose::PoseSample;
use crate::log::Log;
use crate::render::lift::{Grade, FIELD};
use crate::render::light::Lighting;
use crate::render::renderer::Renderer;
use crate::render::uniforms::FrameUniform;
use crate::scenery::snap::Estimate;
use glam::{DVec3, Mat4, Vec2, Vec3, Vec3Swizzles};
use map_format::{geo, TileId};
use map_render::{Depth, Host, HostViews, Light, MapRenderer, Packed, Pictures, Pose, View};
use map_runtime::ground::{Ground, Raster};
use map_runtime::{Budget, Build, Decoder, Map, Select, State, Tile, Wire};
use std::collections::VecDeque;
use std::sync::Arc;

#[cfg_attr(target_arch = "wasm32", path = "world/page.rs")]
#[cfg_attr(not(target_arch = "wasm32"), path = "world/native.rs")]
mod files;
pub mod live;
#[cfg(target_arch = "wasm32")]
pub use files::{decode_map, decode_picture};
pub use files::Opening;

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

/// What a worker makes of a tile.
pub struct Piece {
    packed: Packed,
    ground: Raster,
}

impl Build for Piece {
    fn build(tile: Tile) -> Self {
        Self { ground: Raster::new(&tile), packed: Packed::new(tile.id, tile.base_cm, &tile.meshes, &tile.instances) }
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
}

/// Heights around a place, on the storey that connects to the middle: a road
/// below a bridge stays below it. Laid from the middle outward.
struct Field {
    /// Latitude and longitude, radians, and metres above the ellipsoid.
    middle: (f64, f64),
    base: f64,
    heights: Vec<f32>,
    /// Rings done.
    ring: usize,
}

impl Field {
    fn new(middle: (f64, f64), base: f64) -> Self {
        Self { middle, base, heights: vec![0.; FIELD * FIELD], ring: 0 }
    }

    /// Lays rings until `more` says no. True once all of them lie.
    fn lay(&mut self, ground: &Ground, mut more: impl FnMut() -> bool) -> bool {
        const MID: i32 = (FIELD / 2) as i32;
        const Z: u8 = 16;
        let cell = |x: i32, y: i32| (y + MID) as usize * FIELD + (x + MID) as usize;
        // So near, Mercator is a plane.
        let at = |e: f64, n: f64| {
            let (lat, lon) = crate::analysis::route::geographic(self.middle, e, n);
            glam::DVec2::from(geo::mercator(lat, lon, Z))
        };
        let o = at(0., 0.);
        let (east, north) = ((at(100., 0.) - o) * (f64::from(SPACING) / 100.), (at(0., 100.) - o) * (f64::from(SPACING) / 100.));
        while self.ring as i32 <= MID {
            let r = self.ring as i32;
            let mut put = |x: i32, y: i32| {
                // The neighbour one step in.
                let inner = |v: i32| if v.abs() == r { v - v.signum() } else { v };
                let near = if r == 0 { 0. } else { self.heights[cell(inner(x), inner(y))] };
                let p = o + east * f64::from(x) + north * f64::from(y);
                self.heights[cell(x, y)] = ground.beside([p.x, p.y], Z, self.base + f64::from(near)).map_or(near, |h| (h - self.base) as f32);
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
    /// Since when the map has all around the car, and how far it took over.
    since: Option<f64>,
    shown: f32,
    now: f64,
    /// Milliseconds since the frame before.
    passed: f64,
    /// The samples its pipelines were made for.
    samples: u32,
}

impl World {
    /// `source` has a store of the map platform.
    fn new(r: &Renderer, map: Map<Piece>, pictures: &Pictures) -> Self {
        let target = r.target();
        let mut renderer = MapRenderer::within(&r.gpu.device, &r.gpu.queue, target.format, target.samples, Depth::Usual, pictures);
        // Before any tile, so that no visible frame waits for the driver.
        renderer.warm();
        let seen = r.gpu.device.create_texture(&super::gpu::texture_2d(
            "seen road", [live::SIZE as u32; 2], wgpu::TextureFormat::Rg8Unorm, wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        ));
        Self {
            watch: Default::default(), estimate: None, seen: (seen.clone(), seen.create_view(&Default::default())), seen_at: [[0.; 4]; 2], stripes: 0,
            map, renderer, ground: Ground::default(), waiting: VecDeque::new(), draw: vec![], field: None, laying: None, stale: false,
            place: None, since: None, shown: 0., now: 0., passed: 0., samples: target.samples,
        }
    }

    /// Of a store in memory, without photographs.
    #[cfg(all(test, feature = "native"))]
    pub fn made_up(r: &Renderer, store: impl map_runtime::MapSource + 'static) -> Self {
        let map = Map::new(Box::new(store), Select::Channel("rolling".into()), Budget::default(), Decoder::inline(1e3));
        Self::new(r, map, &std::array::from_fn(|_| map_render::Picture { size: [4, 4], rgba: vec![99; 64] }))
    }

    /// The scene's pictures that the map looks things up in, whenever they are
    /// others.
    pub fn show(&mut self, cast: &wgpu::TextureView, lamps: &wgpu::TextureView) {
        self.renderer.show(&HostViews { cast, lamps, seen: &self.seen.1 });
    }

    /// Whether it still draws into the scene's pass: a change of quality needs
    /// other pipelines.
    pub fn fits(&self, r: &Renderer) -> bool {
        self.samples == r.target().samples
    }

    /// Fewer details, for slow devices.
    pub fn lean(&mut self, lean: bool) {
        use map_render::Quality;
        self.renderer.quality = if lean { Quality { shadows: 1024, ..Quality::LOW } } else { Quality::HIGH };
    }

    /// Whether the map is the world now.
    pub fn shown(&self) -> bool {
        self.shown >= 1.
    }

    /// Loads around the car, and brings the scene's slope up to date. Returns
    /// whether that changes the picture.
    pub fn update(&mut self, r: &mut Renderer, geo_frame: Option<&GeoFrame>, now: f64) -> bool {
        self.passed = (now - std::mem::replace(&mut self.now, now)).clamp(0., 400.);
        let was = (self.place, self.shown());
        let Some(geo_frame) = geo_frame.filter(|g| g.presence > 0.) else {
            (self.place, self.shown, self.since) = (None, 0., None);
            return was.1;
        };
        let (lat, lon) = geo_frame.car();
        let height = self.height(geo_frame);
        let mut changed = self.load(&Place::new(geo_frame, height.unwrap_or(0.)), r, now);
        self.follow((lat, lon));
        let covered = self.height(geo_frame).is_some() && self.covers((lat, lon));
        self.since = if covered { self.since.or(Some(now)) } else { None };
        self.shown = f32::from(u8::from(covered));
        if self.shown() {
            let field = self.field.as_ref().expect("covered");
            r.lift.grade.drape(&r.gpu.queue, field.of(), &field.heights);
            r.lift.grade.lie(geo_frame.enu_to_scene(field.middle).inverse(), SPAN + SPACING);
            self.place = Some(Place::new(geo_frame, field.base + f64::from(r.lift.grade.under())));
        } else {
            self.place = None;
        }
        changed |= was != (self.place, self.shown());
        changed
    }

    /// Holds the map against the lines the car sees. Returns whether that
    /// changes the picture.
    pub fn watch(&mut self, r: &Renderer, geo_frame: &GeoFrame, log: &Log, time: f64, car: &PoseSample) -> bool {
        let Some(place) = &self.place else { return false };
        let new = self.watch.see(log, time, car, || {
            /// Metres from the car, beyond which no line is seen well.
            const NEAR: f32 = 60.;
            r.scenery.details.tiles.iter().flat_map(|(id, d)| {
                let to = geo_frame.enu_to_scene(id.center());
                let car = to.inverse().transform_point3(Vec3::ZERO).truncate();
                d.regional.iter().flat_map(|r| &r.paint).filter(move |p| p.points.iter().any(|q| Vec2::from(*q).distance(car) < NEAR))
                    .filter_map(move |p| live::Shape::new(p.points.iter().map(|q| to.transform_point3(Vec2::from(*q).extend(0.)).xz()).collect()))
            }).collect()
        });
        self.seen_at = self.watch.placement(car);
        if !new { return false; }
        // By GPS alone, as every estimate counts. Never against one set by hand.
        let snap = r.scenery.snap();
        self.estimate = self.watch.estimate.filter(|e| e.confidence > 0.4 && crate::scenery::nudge() == Default::default())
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

    /// Whether the finest tiles, the only ones with streets, are there: to take
    /// over all around the car, and then for as long as it stands on one.
    fn covers(&self, car: (f64, f64)) -> bool {
        const AROUND: f64 = 110.;
        let fine = |e: f64, n: f64| {
            let (lat, lon) = crate::analysis::route::geographic(car, e, n);
            self.draw.contains(&TileId::containing(lat, lon, FINEST))
        };
        fine(0., 0.) && (self.shown() || [(AROUND, 0.), (-AROUND, 0.), (0., AROUND), (0., -AROUND)].into_iter().all(|(e, n)| fine(e, n)))
    }

    /// Of the ground under the car, on its storey.
    fn height(&self, geo_frame: &GeoFrame) -> Option<f64> {
        let (lat, lon) = geo_frame.car();
        let field = self.field.as_ref()?;
        let (e, n) = crate::analysis::route::local_position(field.middle, (lat, lon));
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
        view.detail = f64::from(self.renderer.quality.models.max(0.7));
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
            let (e, n) = crate::analysis::route::local_position(f.middle, car);
            Vec2::new(e as f32, n as f32)
        };
        // A jump: another place, and maybe another storey.
        if self.laying.as_ref().is_some_and(|f| from(f).length() > SPAN / 3.) { self.laying = None; }
        if self.laying.is_none() {
            let held = self.field.as_ref().map(|f| (from(f).length(), f)).filter(|f| f.0 < SPAN / 3.);
            if held.is_none_or(|(d, _)| d > LEASH) || self.stale {
                let base = match held {
                    Some((_, f)) => Some(f.at(from(f))),
                    None => self.ground.top(car.0, car.1),
                };
                self.stale = false;
                self.laying = base.map(|base| Field::new(car, base));
            }
        }
        let Some(laying) = &mut self.laying else { return };
        let start = super::now_ms();
        // The first shows at once.
        let first = self.field.is_none();
        if laying.lay(&self.ground, || first || super::now_ms() - start < FIELD_MS) { self.field = self.laying.take(); }
    }

    /// For scripts: whether it is the world, still loads, and what it draws.
    pub fn status(&self) -> String {
        let (s, d) = (self.map.stats(), self.renderer.stats());
        serde_json::json!({
            "shown": self.shown(), "state": format!("{:?}", self.map.state()), "busy": self.busy(),
            "waiting": s.waiting, "requests": s.requests, "indexing": s.indexing, "uploading": self.waiting.len(),
            "tiles": self.draw.iter().map(|t| format!("{}/{}/{}", t.z, t.x, t.y)).collect::<Vec<_>>(),
            "draws": d.draws, "triangles": d.triangles, "gpuMB": s.gpu_bytes >> 20, "cpuMB": s.cpu_bytes >> 20,
            "off": self.watch.estimate.map(|e| [e.right, e.yaw, e.confidence]), "gap": self.watch.gap, "stripes": self.stripes, "exposure": self.renderer.exposure(),
        }).to_string()
    }

    /// Whether this picture isn't finished.
    pub fn unfinished(&self) -> bool {
        self.shown() && !self.renderer.settled()
    }

    /// Whether another frame would bring more without anything moving.
    pub fn busy(&self) -> bool {
        let s = self.map.stats();
        matches!(self.map.state(), State::Loading) || !self.waiting.is_empty() || self.laying.is_some() || self.stale
            || s.waiting + s.indexing + s.requests > 0 || self.unfinished()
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
            lamps: uniform.street,
            seen: self.seen_at,
            sight: scene.focus.map_or(glam::Vec4::ZERO, |(at, reach)| back.transform_vector3(at - eye).extend(reach)),
            sky: uniform.solar[3] > 0.5,
        });
        let above = (eye.y - scene.ground).max(0.5);
        let view = View::toward(pose, toward(scene.forward), scene.fov, scene.size, above);
        self.renderer.prepare(encoder, &view, &self.draw);
        uniform.world = [[0.; 4]; 9];
        if let Some((squares, texels)) = self.renderer.sunlight(&pose) {
            for (rows, m) in uniform.world.chunks_exact_mut(4).zip(squares) { rows.copy_from_slice(&(m * back).to_cols_array_2d()); }
            uniform.world[8] = [texels[0], texels[1], 0., self.renderer.exposure()];
        }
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
}

/// The scene's light, as the map's materials take it: by day they were made for
/// [`Light::DAY`], which the scene's own noon stands for.
fn light(u: &FrameUniform, toward: Vec3) -> Light {
    let v = |a: [f32; 4]| Vec3::from_slice(&a[..3]);
    let recorded = u.solar[3] > 0.5;
    let noon = if recorded { crate::render::daylight::midday() } else { Lighting::live(false) };
    let night = if recorded { u.scenery[3] } else { u.zenith[3].max(0.) };
    // `exposure` in scene.wgsl.
    let open = if recorded {
        let t = ((u.to_sun[1] - 0.25) / 0.4).clamp(0., 1.);
        let day = 1.95 + (1.65 - 1.95) * t * t * (3. - 2. * t);
        day + (1. - day) * night
    } else { 1. };
    let full = if recorded { 1.65 } else { 1. };
    let part = |now: Vec3, noon: Vec3| now * open / (noon * full);
    let filled = noon.fill_intensity / std::f32::consts::PI;
    let sky = part(v(u.sky), noon.sky * filled);
    Light {
        toward,
        sun: Light::DAY.sun * part(v(u.sun), noon.sun_color * noon.sun_intensity),
        sky: Light::DAY.sky * sky,
        ground: Light::DAY.ground * part(v(u.ground), noon.ground * filled),
        bounce: Light::DAY.bounce * sky,
        haze: v(u.fog) * open,
        dome: part(v(u.horizon) + v(u.zenith), noon.horizon + noon.zenith),
        exposure: 1.,
        adapt: night < 0.5,
        lamps: night,
        ..Light::DAY
    }
}


/// Width, height, then four bytes a pixel.
fn decoded(webp: &[u8]) -> Option<Vec<u32>> {
    let mut decoder = image_webp::WebPDecoder::new(std::io::Cursor::new(webp)).ok()?;
    let (width, height) = decoder.dimensions();
    let mut bytes = vec![0; decoder.output_buffer_size()?];
    decoder.read_image(&mut bytes).ok()?;
    let size = if decoder.has_alpha() { 4 } else { 3 };
    let pixel = |c: &[u8]| u32::from_le_bytes([c[0], c[1], c[2], c.get(3).copied().unwrap_or(255)]);
    Some([width, height].into_iter().chain(bytes.chunks_exact(size).map(pixel)).collect())
}
