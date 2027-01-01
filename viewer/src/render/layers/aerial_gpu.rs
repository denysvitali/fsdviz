//! Aerial imagery layer (plan, mask and budget in aerial.rs): imagery
//! tiles from `Renderer.scenery`, decoded off the frame in the browser
//! (createImageBitmap) and with `image` on the AP pane (two per frame),
//! kept in a texture [`Pool`] and drawn as ground quads in the ground
//! pass, one instance per tile; composited into the roof photo
//! (orthophoto.rs) as tiles load. The AP pane draws Esri's credit itself.
mod ground;
mod painter;
mod photos;
mod segments;
#[cfg(all(test, feature = "native"))]
mod snap_replay;

use ground::{GroundTile, Mesh};
use painter::{AerialPainter, Leaf, Uniform};
use photos::{lane_edges, Photos};
use segments::segments;
use super::aerial::{
    credit_triangles, feather, grid::Grid, plan, texture_bytes, trust, uv_affine, uv_in, Ease, Pool, RoadMask, View, BASE_ZOOM, ESRI_CREDIT,
    FADE, FAST_ZOOM, MAX_LEAVES, MAX_ZOOM, POOL_BYTES, REACH, SURFACE_FADE,
};
use super::parking::paving;
use super::greenery;
use super::env_gpu::Kit;
use super::orthophoto;
use crate::analysis::manoeuvre::manoeuvring;
use crate::analysis::terrain::smoothstep;
use crate::render::frame::{Frame, SceneLayer, Toggle};
use crate::render::haze;
use crate::render::quality::{Quality, SceneryDetail, BROWSER_DETAIL};
use crate::render::renderer::{Pavement, Renderer};
use crate::render::turn::Job;
use crate::scenery::snap::{photo::{self, estimate, Luma}, Clock, Observation};
use crate::scenery::{Source, TileId, TileKey, TileKind, TileState};
use bytemuck::Zeroable;
use std::cell::RefCell;
use std::collections::HashSet;
use std::rc::Rc;

#[derive(Default)]
struct Mosaic {
    block: Option<TileId>,
    tiles: Vec<(TileId, TileKey)>,
    updated: f64,
}

struct RoofTile {
    leaf: TileId,
    source: TileKey,
    uv: [f32; 4],
    group: wgpu::BindGroup,
}

/// Decodes in flight: the browser decodes off the main thread; the AP
/// pane decodes synchronously, this many per frame.
const DECODING: usize = if BROWSER_DETAIL { 4 } else { 2 };
/// Tiles are 256² (some providers 512²); larger images are scaled down.
const MAX_EDGE: u32 = 512;
/// Undecodable tiles remembered (never retried while listed).
const MAX_FAILED: usize = 256;
/// Tiles at least this fine keep a luminance copy for the road snap.
const SNAP_ZOOM: u8 = 17;
/// The road snap looks at tiles this close and runs this often (wall
/// clock, ms): ~20 k bilinear samples a run.
const SNAP_REACH: f32 = 90.0;
const SNAP_EVERY: f64 = 250.0;
/// The roof photo is composited again at most this often (ms) while
/// tiles stream in; at once when the car moves to a new block.
const COMPOSE_EVERY: f64 = 200.0;
/// Metres of photo averaged into a wall's tint (a low mip around it).
const WALL_SPAN: f32 = 12.0;
/// Credit lettering height and inset, CSS pixels.
const CREDIT_PX: f32 = 8.0;
const CREDIT_INSET: f32 = 6.0;

type Decoded = Rc<RefCell<Vec<(TileKey, Result<(wgpu::Texture, Option<Luma>), String>)>>>;
type Entry = (wgpu::BindGroup, wgpu::Texture, Option<Rc<Luma>>);

struct Divider {
    offset: f32,
    metres: f64,
    runs: [[f32; 4]; 16],
}

/// The scene layer: plans, asks, decodes and places tiles every frame.
pub struct Aerial {
    painter: Option<Rc<RefCell<AerialPainter>>>,
    photo: orthophoto::Link,
    grove: greenery::Link,
    paint: Rc<RefCell<super::parking::ParkingPaint>>,
    /// Eased confidence for photo coverage and roof colour.
    road: Ease,
    roofs: Ease,
    asphalt: Ease,
    sampled: f64,
    divider: Option<Divider>,
    parking: super::aerial::frontage::ParkingGround,
    /// The roof photo levels' blocks, their tiles, and when (wall clock, ms).
    composed: [Mosaic; 2],
    roof_uniform: orthophoto::Uniform,
    pool: Pool<TileKey, Entry>,
    /// Wall clock of the last road snap estimate, ms.
    snapped: f64,
    decoding: HashSet<TileKey>,
    done: Decoded,
    failed: HashSet<TileKey>,
    /// What was last written, to redraw only on change.
    written: (Uniform, Vec<Leaf>, Vec<TileKey>),
    /// CSS height and aspect the credit was laid out for.
    credit_size: (f32, f32),
}

impl Aerial {
    pub fn new(photo: orthophoto::Link, grove: greenery::Link, paint: Rc<RefCell<super::parking::ParkingPaint>>) -> Self {
        Aerial {
            painter: None,
            photo,
            grove,
            paint,
            road: Ease::default(),
            roofs: Ease::default(),
            asphalt: Ease::default(),
            sampled: 0.,
            divider: None,
            parking: Default::default(),
            composed: Default::default(),
            roof_uniform: orthophoto::Uniform::default(),
            pool: Pool::new(POOL_BYTES - orthophoto::BYTES),
            snapped: f64::NEG_INFINITY,
            decoding: HashSet::new(),
            done: Rc::default(),
            failed: HashSet::new(),
            written: (Uniform::zeroed(), vec![], vec![]),
            credit_size: (0.0, 0.0),
        }
    }
}

fn mime(bytes: &[u8]) -> Option<&'static str> {
    if bytes.starts_with(&[0xff, 0xd8]) {
        Some("image/jpeg")
    } else if bytes.starts_with(b"\x89PNG\r\n\x1a\n") {
        Some("image/png")
    } else {
        None
    }
}

impl Aerial {
    /// GPU bytes held by imagery textures.
    pub fn texture_bytes(&self) -> usize {
        self.pool.bytes()
    }

    fn hide(&mut self, r: &mut Renderer, p: &mut AerialPainter) {
        r.scenery_haze.report(haze::Source::Imagery, 0.0);
        r.draped = false;
        // Imagery gone: our asphalt and the roofs' colours at once.
        (self.road, self.roofs, self.asphalt) = (Ease::default(), Ease::default(), Ease::default());
        self.sampled = 0.;
        self.divider = None;
        self.parking = Default::default();
        self.write_roofs(p, orthophoto::Uniform::default());
        self.grove.borrow_mut().presence = 0.;
        if !p.draws.is_empty() || p.show_credit {
            p.draws.clear();
            p.mesh = Mesh::default();
            p.show_credit = false;
            self.written.2.clear();
            r.request_redraw();
        }
    }

    fn write_roofs(&mut self, p: &AerialPainter, u: orthophoto::Uniform) {
        if u != self.roof_uniform {
            self.roof_uniform = u;
            p.kit.write(&p.photo.uniform, &u);
        }
    }

    /// Binds the road's textures again when they change.
    fn share_pavement(&mut self, r: &mut Renderer, p: &mut AerialPainter) {
        let Some(shared) = r.pavement.as_ref().filter(|s| s.asphalt != p.asphalt || s.lanes != p.lanes || s.turf != p.turf) else { return };
        (p.asphalt, p.lanes, p.turf) = (shared.asphalt.clone(), shared.lanes.clone(), shared.turf.clone());
        p.shared = AerialPainter::share(
            &p.kit, &p.layout, [&p.uniform, &p.leaves, &p.list], [&p.roads, &p.land, &p.kinds, &p.kerbs, &p.markings], [&p.asphalt, &p.lanes, &p.turf], &p.asphalt_sampler,
        );
        r.request_redraw();
    }

    /// Moves finished decodes into the pool.
    fn collect(&mut self, p: &AerialPainter) {
        for (key, result) in self.done.borrow_mut().drain(..) {
            self.decoding.remove(&key);
            match result {
                Ok((texture, luma)) => {
                    let bytes = texture_bytes(texture.width(), texture.height()) + luma.as_ref().map_or(0, |l| l.bytes());
                    let group = p.group(&texture.create_view(&Default::default()));
                    self.pool.insert(key, (group, texture, luma.map(Rc::new)), bytes);
                }
                Err(e) => {
                    crate::render::warn(format!("aerial tile {key:?}: {e}"));
                    if self.failed.len() >= MAX_FAILED {
                        self.failed.clear();
                    }
                    self.failed.insert(key);
                }
            }
        }
    }

    fn decode(&mut self, kit: &Kit, key: TileKey, bytes: crate::scenery::Bytes) {
        let Some(mime) = mime(&bytes) else {
            self.failed.insert(key);
            return;
        };
        self.decoding.insert(key);
        let (device, queue, mips, done) = (kit.device.clone(), kit.queue.clone(), kit.mips.clone(), self.done.clone());
        let keep = key.tile.z >= SNAP_ZOOM;
        crate::render::spawn_local(async move {
            let decoded = if keep {
                crate::render::texture::decode_luma(&device, &queue, &mips, &bytes, mime, MAX_EDGE).await.map(|(t, l)| (t, Some(l)))
            } else {
                crate::render::texture::decode(&device, &queue, &mips, &bytes, mime, true, MAX_EDGE).await.map(|t| (t, None))
            };
            done.borrow_mut().push((key, decoded));
        });
    }

    /// The finest loaded tile covering `leaf`, from the leaf up to the base.
    fn cover(&mut self, leaf: TileId) -> Option<(TileKey, TileId, wgpu::BindGroup, Option<Rc<Luma>>)> {
        (BASE_ZOOM.min(leaf.z)..=leaf.z).rev().find_map(|z| {
            let outer = leaf.ancestor(z);
            [Source::Google, Source::SwissImage, Source::Esri].into_iter().find_map(|source| {
                let key = TileKey { source, tile: outer };
                self.pool.get(&key).map(|(group, _, luma)| (key, outer, group.clone(), luma.clone()))
            })
        })
    }

    fn layout_credit(&mut self, r: &Renderer, p: &mut AerialPainter) {
        let size = (r.css_height(), r.camera.lens().aspect);
        if size == self.credit_size && p.credit.is_some() {
            return;
        }
        self.credit_size = size;
        let (h, w) = (size.0.max(1.0), (size.0 * size.1).max(1.0));
        let (tris, _) = credit_triangles(ESRI_CREDIT, CREDIT_PX);
        let mut vertices = Vec::with_capacity(tris.len() * 6);
        // Bottom-left corner, y up in clip space; the shadow first.
        for (offset, shade) in [(1.0, 0.0), (0.0, 1.0)] {
            for [x, y] in &tris {
                let px = CREDIT_INSET + x + offset;
                let py = h - CREDIT_INSET - CREDIT_PX + y + offset;
                vertices.extend([px / w * 2.0 - 1.0, 1.0 - py / h * 2.0, shade]);
            }
        }
        p.credit = Some((p.kit.vertices("aerial credit", &vertices), (vertices.len() / 3) as u32));
    }
}

impl Aerial {
    /// Composites the roof photo levels when their blocks or tiles
    /// changed and places them in the scene (every frame: the car and the
    /// snap move). `drawn`: each leaf, its uv and texture; `None` in Fast.
    #[allow(clippy::too_many_arguments)]
    fn roof_photo(
        &mut self,
        p: &AerialPainter,
        geo: &crate::analysis::geo::GeoFrame,
        drawn: Option<&mut [RoofTile]>,
        now: f64,
        r: &mut Renderer,
    ) {
        let Some(drawn) = drawn else { return self.write_roofs(p, orthophoto::Uniform::default()) };
        let (lat, lon) = geo.car();
        // Changes outside one level must not rebuild its entire mip
        // chain. A leaf and its source together determine both UV rects.
        // Ground leaves are nearest first. Their order changes as we
        // drive, but non-overlapping roof tiles still paint the same image.
        drawn.sort_unstable_by_key(|tile| tile.leaf);
        let mut refreshed = false;
        let older = usize::from(self.composed[1].updated < self.composed[0].updated);
        for i in [older, 1 - older] {
            let level = orthophoto::LEVELS[i].0;
            let block = level.block(lat, lon);
            let previous = &mut self.composed[i];
            let tiles = || drawn.iter().filter_map(|tile| {
                let rect = level.rect(block, tile.leaf);
                let [x0, y0, x1, y1] = rect;
                (x0 < 1. && x1 > -1. && y1 < 1. && y0 > -1.).then_some(((tile.leaf, tile.source), rect, tile))
            });
            if previous.block == Some(block) {
                if tiles().map(|t| t.0).eq(previous.tiles.iter().copied()) { continue; }
                // During streaming refresh at most one level per frame,
                // oldest first. A new block after driving or seeking is immediate.
                if refreshed || (0.0..COMPOSE_EVERY).contains(&(now - previous.updated)) {
                    r.request_redraw();
                    continue;
                }
            }
            let mut rects = vec![];
            let mut groups = vec![];
            previous.tiles.clear();
            for (id, rect, tile) in tiles() {
                previous.tiles.push(id);
                rects.extend(rect);
                rects.extend(tile.uv);
                groups.push(tile.group.clone());
            }
            p.compose(i, &rects, &groups);
            previous.block = Some(block);
            previous.updated = now;
            refreshed = true;
            r.request_redraw();
        }
        let scene = |(lat, lon): (f64, f64)| {
            let s = geo.to_scene(lat, lon);
            [f64::from(s.x), f64::from(s.z)]
        };
        let mut u = orthophoto::Uniform::default();
        for (i, (level, size)) in orthophoto::LEVELS.into_iter().enumerate() {
            let Some(block) = self.composed[i].block else { return self.write_roofs(p, orthophoto::Uniform::default()) };
            let [o, e, s] = level.corners(block).map(scene);
            let Some((origin, m, _)) = uv_affine(o, e, s, [0.0, 0.0, 1.0, 1.0]) else { return };
            u.levels[i] = orthophoto::Placement { m: m.map(|v| v as f32), origin: [origin[0] as f32, origin[1] as f32, 0.0, 0.0] };
            if i == 1 {
                let metres = (e[0] - o[0]).hypot(e[1] - o[1]) as f32 / size as f32;
                u.look[2] = (WALL_SPAN / metres.max(0.01)).log2().max(0.0);
            }
        }
        let roofs = self.roofs.value as f32;
        u.look[0] = roofs;
        u.look[1] = roofs;
        self.write_roofs(p, u);
    }
}

impl SceneLayer for Aerial {
    fn name(&self) -> &'static str {
        "aerial"
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        let painter = self
            .painter
            .get_or_insert_with(|| {
                #[cfg_attr(target_arch = "wasm32", allow(unused_mut))]
                let mut p = AerialPainter::new(Kit::new(r), &self.photo);
                // The AP pane builds these while hidden: our first bridge
                // over sunken land comes up mid-drive.
                #[cfg(feature = "native")]
                {
                    p.raise();
                    // Also its roof photo and the mips of every tile.
                    let blank = p.blank();
                    p.compose(0, &[0.; 8], &[blank]);
                }
                let p = Rc::new(RefCell::new(p));
                r.add_painter(p.clone());
                p
            })
            .clone();
        let mut p = painter.borrow_mut();
        if p.kit.target != r.target() {
            p.kit.target = r.target();
            p.flat = Default::default();
            p.credit_pipeline = AerialPainter::credit_pipeline(&p.kit, &p.module, &p.layout);
            if p.raised.take().is_some() { p.raise(); }
            r.request_redraw();
        }
        self.share_pavement(r, &mut p);
        self.collect(&p);
        let detail = r.scenery_detail();
        let pose = f.pose.filter(|q| q.heading.is_finite());
        let imagery = f.layers.photos();
        let on = (imagery || r.display_mode.uses_map() && f.layers.has(Toggle::RealBuildings)) && r.parked.is_none() && detail != SceneryDetail::Off;
        let geo = pose.filter(|_| on).and_then(|q| r.scenery.geo(&f.log.route, f.poses, Some(&q), f.time));
        let (Some(pose), Some(geo)) = (pose, geo.filter(|g| if r.display_mode.uses_map() { g.presence } else { g.quality } > 0.0)) else {
            return self.hide(r, &mut p);
        };
        let now = crate::render::now_ms();
        // A paused map seek has a short preparation window. Keep all
        // four agreement checks and let newly decoded tiles participate.
        let preparing = r.display_mode.uses_map() && r.scenery.snap().preparing();
        let interval = if preparing { 40. } else if r.display_mode.uses_map() && r.scenery.snap().acquiring() { 80. } else { SNAP_EVERY };
        let due = now - self.snapped >= interval || now < self.snapped;
        let measure = due && r.turn.may(Job::Snap);
        // Many-town owns the ground. Live still registers its lane lines at
        // the same cadence, without building an invisible second ground mesh
        // or fetching and decoding photos for it.
        if !f.seekable && r.mapped() {
            r.scenery.road = r.world.as_ref().and_then(|w| w.estimate());
            let observation = if measure {
                self.snapped = now;
                Observation::measured(None, r.scenery.road)
            } else { Observation::Between };
            if r.scenery.step_snap(f.time, now, geo.presence, observation, Clock::Replay) {
                r.request_redraw();
            }
            return self.hide(r, &mut p);
        }
        let (lat, lon) = geo.car();
        let max_zoom = if f.quality == Quality::Fast { FAST_ZOOM } else { MAX_ZOOM };
        let radius = detail.radius().min(REACH);
        let eye = r.camera.eye();
        let view = View {
            height: f64::from(eye.y),
            offset: f64::from(eye.x.hypot(eye.z)),
            per_metre: f64::from(2.0 * (r.camera.lens().fov_y() * 0.5).tan()) / f64::from(r.draw_size.1.max(1)),
        };
        let plan = plan(lat, lon, radius, max_zoom, r.scenery.google(), view, MAX_LEAVES);

        // Ask for every wanted tile, bases first, and decode what arrived.
        self.pool.next_frame();
        let mut arrived = vec![];
        for &tile in plan.bases.iter().chain(&plan.leaves).filter(|_| imagery) {
            let (source, state) = r.scenery.tile(TileKind::Imagery, tile);
            let key = TileKey { source, tile };
            if let TileState::Ready(bytes) = state {
                if !self.pool.contains(&key) && !self.decoding.contains(&key) && !self.failed.contains(&key) {
                    arrived.push((key, bytes));
                }
            }
        }

        // Place each leaf with the finest texture loaded for it.
        let route = r.scenery.path.clone().unwrap_or_else(|| RoadMask::route(f.log, f.poses, &pose, f.time));
        let mut mask = RoadMask::along(f.log, f.time, || route.clone());
        // Parking lane guesses can come and go for seconds as we turn.
        // Keep the driven path clear of photographed shadows and cars
        // in Satellite too, even between lane packets.
        let still = manoeuvring(f.log, f.time);
        mask.settle(still, || route.clone());
        let street = r.scenery.street;
        if let Some(road) = street {
            mask.follow_street(road);
            mask.follow_queue(f.tracks);
        }
        // On the map a recording's laid road is all the car saw. Bays around
        // tracked cars and the lane ahead would come and go beside it.
        let settled = r.display_mode.uses_map() && r.pavement.as_ref().is_some_and(|p| p.course.is_some());
        let ground = if settled { RoadMask::on_route(route) } else { mask.clone() };
        let frontage = if street.is_some() && !settled {
            let mut rows = ground.frontage(&[f.tracks, &f.parked.missing].concat());
            if f.live_edge && still == 0. && !f.layers.has(Toggle::SignalsOnly) && !f.layers.raw_raster() {
                if let Some(ends) = self.paint.borrow().crossing() {
                    ground.crossing(&mut rows, ends);
                }
            }
            rows
        } else {
            [[ground.half[0] as f32, ground.half[1] as f32, 0., 0.]; super::aerial::frontage::STATIONS]
        };
        let feather = feather(geo.error);
        // The map stays useful a few metres off, a photo does not.
        let trusted = if r.display_mode.uses_map() { geo.presence } else { geo.quality };
        let (mut leaves, mut keys, mut groups, mut esri) = (vec![], vec![], vec![], false);
        // Match against GPS alone so auto alignment never cancels a manual nudge.
        let raw = geo.corrected(0., 0., 0.);
        let mut photos = Photos::default();
        let mut aligned = Photos::default();
        // The roof photo: Full only (Fast stays cheap).
        let fast = f.quality == Quality::Fast;
        let roofs = !preparing && !fast && imagery && f.layers.has(Toggle::RealBuildings) && r.display_mode.photo_roofs();
        let mut drawn = vec![];
        // Fades with the registration, whatever the lanes do.
        let presence = match r.display_mode.uses_map() {
            _ if preparing || !f.layers.has(Toggle::RealBuildings) => 0.,
            true => smoothstep(trusted.into(), 0.2, 0.4),
            false if fast || detail != SceneryDetail::Full => 0.,
            false => smoothstep(trusted.into(), 0.55, 0.75),
        };
        let foliage = presence > 0.;
        // A raised edge doesn't say what grows behind it. Only the photo can.
        let banks = foliage && imagery && !fast && !settled && r.kerbs.iter().flatten().any(|s| !s.banks.is_empty());
        let link = self.grove.clone();
        let mut grove = link.borrow_mut();
        // The seen lanes' width where they run out, ahead and behind. A
        // recording's road doesn't within sight.
        let [handover, wake] = ground.split().map(|path| r.pavement.as_ref().filter(|_| r.display_mode.uses_map() && !settled)
            .and_then(|s| super::street_map::seen::handover(s.outline.as_ref()?, s.placement, &path)));
        let reach_past_kerb = if street.is_some() || settled { 30. } else { feather.max(4.) }.max([handover, wake].into_iter().flatten().fold(0., |w, [l, r, _]| w.max(f64::from(l.max(r)) + 4.)));
        let hills = (r.lift.placement[0][3] > 0.).then(|| geo.enu_to_scene(r.hillside.anchor).inverse());
        let slopes = r.lift.grade.shows();
        let mut grids = Vec::with_capacity(if slopes { plan.leaves.len() } else { 0 });
        p.mesh.follow(r, hills.is_some());
        for &leaf in &plan.leaves {
            // Map geometry remains visible while imagery streams or is disabled.
            let covered = imagery.then(|| self.cover(leaf)).flatten();
            let source = covered.as_ref().map(|c| c.0);
            let (outer, group, luma) = match covered {
                Some((key, outer, group, luma)) => {
                    esri |= key.source == Source::Esri;
                    keys.push(key);
                    (outer, group, luma)
                }
                None if r.display_mode.uses_map() => (leaf, p.blank(), None),
                None => continue,
            };
            let outline = leaf.corners();
            let project = |frame: &crate::analysis::geo::GeoFrame| outline.map(|(lat, lon)| {
                let s = frame.to_scene(lat, lon);
                [s.x, s.z]
            });
            let corners = project(&geo);
            let centre = glam::Vec2::from(corners[0]).lerp(glam::Vec2::from(corners[2]), 0.5);
            let reach = glam::Vec2::from(corners[0]).distance(glam::Vec2::from(corners[2])) / 2.0;
            // Tiles wholly past the fade skip the per-pixel path test.
            // The nearer edge can change sides as a tile crosses a bend.
            let slack = (ground.half[0] - ground.half[1]).abs();
            let masked = ground.beyond(centre.x, centre.y) - f64::from(reach) < reach_past_kerb + slack;
            let uv = uv_in(leaf, outer);
            if let Some(image) = luma.as_ref().filter(|_| foliage && centre.length() - reach < greenery::grove::REACH) {
                grove.photo(leaf, uv, image);
            }
            if let Some(luma) = luma.filter(|_| (measure || banks) && centre.length() - reach < SNAP_REACH) {
                aligned.add(&corners, uv, luma.clone());
                if measure { photos.add(&project(&raw), uv, luma); }
            }
            let (squares, patches) = p.mesh.of(r, hills.as_ref(), leaf, &corners);
            let steps = if slopes { GroundTile::steps(&corners) } else { 1 };
            if slopes { grids.push(Grid::new(leaf, steps)); }
            leaves.push(Leaf { corners, uv, masked: [f32::from(masked), squares as f32, steps as f32, 0.] });
            // A missing image has a grey stand-in for the vector ground.
            // Leave that part of the roof mosaic transparent.
            if let Some(source) = source.filter(|_| roofs) {
                drawn.push(RoofTile { leaf, source, uv, group: group.clone() });
            }
            // Measure the actual photo, but show only the recorded street
            // until all layers can use the same geographic frame.
            groups.push(GroundTile { group: if preparing { p.blank() } else { group }, corners, squares, steps, visible: true, patches, listed: 0..0 });
        }
        if slopes {
            Grid::join(&mut grids);
            for ((leaf, draw), grid) in leaves.iter_mut().zip(&mut groups).zip(grids) {
                let (steps, edges) = grid.layout();
                draw.steps = steps;
                leaf.masked[2] = steps as f32;
                leaf.masked[3] = edges;
            }
        }
        grove.presence = presence as f32;
        drop(grove);
        // Leaves are nearest first: the covered share opens the haze as tiles stream in.
        let covered = keys.len() as f32 / plan.leaves.len().max(1) as f32;
        r.scenery_haze.report(haze::Source::Imagery, if preparing { 0. } else { geo.quality * covered });
        // Uploading one takes a few milliseconds: not several at a time.
        let starts = if BROWSER_DETAIL && f.playing { 1 } else { DECODING };
        for (key, bytes) in arrived.into_iter().take(starts) {
            if self.decoding.len() >= DECODING || !self.pool.make_room(texture_bytes(256, 256)) {
                break;
            }
            let kit = p.kit.clone();
            self.decode(&kit, key, bytes);
        }

        // The road grid, guard rails and buildings share a registration.
        // Switching the photo on or a sharper tile arriving must not move
        // them. Only a standalone photograph has no vector reference.
        let vectors = f.layers.has(Toggle::RealBuildings) || r.display_mode.uses_map();
        // The lines the car sees say more than the middle of the street.
        if r.mapped() { r.scenery.road = r.world.as_ref().and_then(|w| w.estimate()); }
        let observation = if measure {
            self.snapped = now;
            self.sampled = mask.asphalt(&aligned).unwrap_or_default();
            let paint = if vectors || photos.0.is_empty() { None } else { estimate(&photos, &lane_edges(f.log, f.time)) };
            // Photo paint can style an observed divider, never place it.
            self.divider = street.filter(|_| !photos.0.is_empty()).and_then(|s| {
                let offset = super::aerial::shared_divider(f.log, f.time)?;
                let fit = photo::divider(&photos, &mask.points, offset, s.estimate)?;
                Some(Divider {
                    offset,
                    metres: pose.meters,
                    runs: photo::paint_runs(&photos, &mask.points, offset, fit),
                })
            });
            Observation::measured(paint, r.scenery.road)
        } else if vectors && r.scenery.solved() {
            Observation::measured(None, r.scenery.road)
        } else {
            Observation::Between
        };
        let clock = if vectors { Clock::Replay } else { Clock::Wall };
        if r.scenery.step_snap(f.time, now, trusted, observation, clock) {
            r.request_redraw();
        }

        // Confidence controls off-road coverage and the diagnostic overlay.
        let snap = r.scenery.snap();
        // Acquisition keeps checking for a fix while paused. A visible
        // correction above, or a new tile or fade below, requests a draw.
        if preparing {
            keys.clear();
            self.road = Ease::default();
            self.asphalt = Ease::default();
            self.divider = None;
        } else {
            let mut moving = self.road.step(trust(geo.quality, covered, snap.seen, snap.confidence), now);
            moving |= self.roofs.step(trust(geo.quality, covered, 0.0, 0.0), now);
            moving |= self.asphalt.step(self.sampled, now);
            if moving {
                r.request_redraw();
            }
        }
        let sure = self.road.value;
        self.roof_photo(&p, &geo, roofs.then_some(&mut drawn[..]), now, r);

        let mut uniform = Uniform::zeroed();
        if p.upload_maps(&r.street_map) { r.request_redraw(); }
        if !preparing {
            (uniform.map_uv, uniform.far_uv) = (r.street_map.placement(&geo), r.street_map.beyond(&geo));
        }
        if let Some(shared) = &r.pavement {
            // Sign selects the material detail. Keep the same observed
            // pavement and settled road at both quality settings.
            let surface = if settled { 2. } else { 1. };
            uniform.lanes = shared.placement;
            uniform.pavement[0] = if fast { -surface } else { surface };
            uniform.pavement[1..].copy_from_slice(&handover.unwrap_or_default());
            // Looking back swaps the sides.
            let [right, left, far] = wake.unwrap_or_default();
            uniform.wake = [0., left, right, far];
        }
        uniform.wake[0] = if settled { 0. } else { still };
        uniform.pose = pose.ground();
        uniform.mask = [ground.points.len() as f32, ground.half[0] as f32, ground.half[1] as f32, feather as f32];
        uniform.road = [SURFACE_FADE[0] as f32, SURFACE_FADE[1] as f32, sure as f32, pose.meters as f32];
        // Off our road the photo covers the stock ground fully once sure.
        let opacity = trusted + (1.0 - trusted) * sure as f32;
        uniform.look = [opacity, if r.night { 1.0 } else { 0.0 }, (radius * FADE[0]) as f32, (radius * FADE[1]) as f32];
        uniform.frontage = frontage;
        if !preparing { p.project_kerbs(r, &mut uniform); }
        if !settled && !preparing {
            if let Some(paving::Placement { rows, field }) = self.paint.borrow_mut().pavement() {
                uniform.markings = rows;
                if p.marked.as_ref().is_none_or(|prev| !Rc::ptr_eq(prev, &field)) {
                    p.kit.write_mask(&p.markings, &field);
                    p.marked = Some(field);
                    r.request_redraw();
                }
            }
        }
        if !settled && f.layers.has(Toggle::Tracks) && !f.layers.has(Toggle::SignalsOnly) && !f.layers.raw_raster() {
            uniform.patches = self.parking.update(f.time, &pose, f.standing);
            uniform.pull_in = super::aerial::frontage::pull_in(&[f.tracks, &f.parked.missing].concat(), f.log.speed.sample(f.time).copied().map(f64::from),
                f.log.motion.sample(f.time).map(|m| f64::from(m.yaw_rate)), super::aerial::frontage::earlier(f.log, f.time, f.pose.as_ref()));
        } else {
            self.parking = Default::default();
        }
        {
            let mut grove = self.grove.borrow_mut();
            grove.pull_in = uniform.pull_in;
            grove.banks.clear();
            if let Some(scan) = r.kerbs.iter().flatten().max_by(|a, b| a.opacity.total_cmp(&b.opacity)).filter(|s| banks && s.opacity > 0.25) {
                let laid = r.pavement.as_ref().and_then(Pavement::laid);
                scan.plant(&mut grove.banks, |centre, behind| {
                    !laid.is_some_and(|l| l.beside(centre.into(), 0.45)) && !super::aerial::frontage::over_parking(uniform.pull_in, centre, 0.45) && aligned.foliage(behind)
                });
            }
        }
        let paint = if preparing || fast || !imagery || f.layers.has(Toggle::SignalsOnly) { 0. } else { snap.confidence as f32 * (1. - still) };
        uniform.asphalt = [self.asphalt.value as f32, paint, 1000., 0.];
        if let Some(d) = &self.divider {
            uniform.asphalt[2] = d.offset;
            uniform.asphalt[3] = (pose.meters - d.metres) as f32;
            uniform.runs = d.runs;
        }
        if paint > 0.25 {
            uniform.paint = super::aerial::painted_offsets(f.log, f.time);
        }
        uniform.overlay[2] = ground.points.iter().map(|p| -p[1]).fold(0., f32::max);
        uniform.overlay[3] = f32::from(street.is_some());
        uniform.overlay[0] = if f.layers.has(Toggle::PerceivedRoad) { sure as f32 } else { 0.0 };
        // Without anisotropy grazing views blur: a slightly finer mip.
        uniform.overlay[1] = if r.gpu.anisotropic { 0.0 } else { -0.5 };
        for (i, point) in ground.points.iter().enumerate() {
            uniform.points[i / 2][(i % 2) * 2..(i % 2) * 2 + 2].copy_from_slice(point);
        }
        uniform.segments = segments(&ground.points);
        // The AP pane has no Layers panel to carry Esri's credit.
        let show_credit = !BROWSER_DETAIL && esri;
        if show_credit {
            self.layout_credit(r, &mut p);
        }
        // The first hill can come up mid-drive.
        if f.layers.has(Toggle::Hills) || groups.iter().any(|t| t.squares > 0) { p.raise(); }
        r.draped = !groups.is_empty();
        if p.draws.len() == groups.len() && show_credit == p.show_credit
            && (uniform, &leaves, &keys) == (self.written.0, &self.written.1, &self.written.2)
        {
            // The land can change under the same leaves.
            for (tile, new) in p.draws.iter_mut().zip(groups) { tile.patches = new.patches; }
            return;
        }
        p.road_photo = uniform.road[2] != 0.;
        p.kit.write(&p.uniform, &uniform);
        crate::render::gpu::write_buffer(&p.kit.queue, &p.leaves, 0, bytemuck::cast_slice(&leaves));
        p.draws = groups;
        p.show_credit = show_credit;
        self.written = (uniform, leaves, keys);
        r.request_redraw();
    }
}
