//! Road users: every track drawn as an instance of its class's model, in a
//! handful of draws for the whole scene. Vehicles are textured models whose
//! axles roll and whose lamps follow the track's turn signals; pedestrians
//! wear track-coloured jackets; two-wheelers and small boxes are
//! procedural. See docs/viewer.md.
use super::{glow, indicators};
use super::riders::{self, Rider};
use super::traffic_mesh::{self as tm, matte, set_instances, track_matrix, unlit};
use super::traffic_models;
use crate::analysis::traffic_body::{drop_doubles, following_gap, lamp_lit, model_box, shape, traffic_bodies, wheel_spin, Shape, Source};
use crate::analysis::parking_objects;
use crate::analysis::velocity::{velocity, WheelTravel};
use crate::log::model::{Indicator, Log, Track};
use crate::render::assets::{self, Asset};
use crate::render::camera::Frustum;
use crate::render::frame::{Frame, SceneLayer, Status, Toggle};
use crate::render::glb;
use crate::render::material::{Alpha, Lamp, MaterialParams};
use crate::render::model::{GpuModel, TrafficCopies, Uploader};
use crate::render::quality::BROWSER_DETAIL;
use crate::render::renderer::{ModelId, Renderer};
use crate::render::sight::{self, BUMPER};
use crate::render::uniforms::{Instance, Palette};
use glam::{Mat4, Vec2, Vec3};
use std::cell::RefCell;
use std::rc::Rc;

const VEHICLES: usize = Shape::VEHICLES.len();
const SERVICE: usize = Asset::SERVICE.len();
/// Cells along a side of the texture of their shades.
const SHADES: u32 = 4;
const _: () = assert!(VEHICLES + SERVICE <= (SHADES * SHADES) as usize);

/// GPU models produced off the frame loop.
struct VehicleModel {
    /// Its shade on the road ([`traffic_models::footprint`]).
    shade: ([f32; 2], Vec<u8>),
    model: GpuModel,
    axles: Vec<Vec3>,
    /// The middle of the model on the ground.
    centre: Vec3,
    size: Vec3,
    half: Vec3,
}

#[derive(Default)]
struct Loaded {
    vehicles: Vec<Option<VehicleModel>>,
    pedestrian: Option<(GpuModel, Vec3)>,
    /// Assets that failed to load.
    missing: Vec<&'static str>,
}

/// A model and the instances it gets this frame.
struct Slot {
    id: ModelId,
    instances: Vec<Instance>,
    /// Road users only. Each copy is a body followed by any moving axles.
    copies: Option<Copies>,
}

/// Camera and sun instances of one model. Keep the vectors across frames.
#[derive(Default)]
struct Copies {
    camera: [Vec<Instance>; 2],
    shadow: Vec<Instance>,
    separate: bool,
}

impl Copies {
    fn push(&mut self, instance: Instance, visible: bool, far: bool, casts: bool) {
        // Normally the sun just needs the camera's instances plus any
        // off-screen casters. Only start a separate list if the sun misses
        // a visible object. Order within the depth pass doesn't matter.
        if visible && !casts && !self.separate {
            self.separate = true;
            for group in &self.camera { self.shadow.extend_from_slice(group); }
        }
        if visible { self.camera[usize::from(far)].push(instance); }
        if casts && (!visible || self.separate) { self.shadow.push(instance); }
    }

    fn layout(&self) -> TrafficCopies {
        let [near, far] = self.camera.each_ref().map(|group| {
            group.first().map_or(0, |body| group.len() as u32 / (body.joints_after + 1))
        });
        let visible = near + far;
        TrafficCopies { near, visible, shadow_start: if self.separate { visible } else { 0 } }
    }

    fn drain_into(&mut self, instances: &mut Vec<Instance>) {
        for group in &mut self.camera { instances.append(group); }
        instances.append(&mut self.shadow);
        self.separate = false;
    }
}

struct VehiclePool {
    /// The cell of its shade, and how far that reaches.
    cell: u8,
    reach: [f32; 2],
    model: usize,
    axles: Vec<Vec3>,
    centre: Vec3,
    size: Vec3,
    half: Vec3,
}

impl VehiclePool {
    /// The shade under one placed with its Y axis as long as it is high.
    fn shade(&self, place: Mat4) -> Instance {
        let mut shade = Instance::new(place);
        shade.reach = self.reach;
        shade.lamps[..2].copy_from_slice(&[self.cell, SHADES as u8]);
        shade
    }
}

struct ProcPool {
    body: usize,
    wheel: Option<usize>,
    radius: f32,
    axles: [f32; 2],
    size: Vec3,
}

/// The pools once their models are on the GPU.
struct Pools {
    slots: Vec<Slot>,
    /// By shape, then those of `Asset::SERVICE` seen so far.
    vehicles: [Option<VehiclePool>; VEHICLES + SERVICE],
    pedestrian: Option<(usize, Vec3)>,
    /// In the order of `Rider::ALL`.
    riders: [ProcPool; Rider::ALL.len()],
    foreground_block: usize,
    parked: [usize; 2],
    shadow: usize,
    /// The shades of all vehicles are one draw: a quad and a texture with a
    /// cell for each model.
    shades: (usize, wgpu::Texture),
    turn_arrow: usize,
    hazard: usize,
    bracket: usize,
}

impl Pools {
    fn slot(slots: &mut Vec<Slot>, r: &mut Renderer, model: GpuModel) -> usize {
        let id = r.add_model(model);
        slots.push(Slot { id, instances: vec![], copies: None });
        slots.len() - 1
    }

    /// `nth` in [`Pools::vehicles`].
    fn vehicle(slots: &mut Vec<Slot>, r: &mut Renderer, shades: &wgpu::Texture, nth: usize, v: VehicleModel) -> VehiclePool {
        let VehicleModel { shade: (reach, texels), model, axles, centre, size, half } = v;
        let edge = traffic_models::SHADOW_EDGE as u32;
        let cell = nth as u32;
        tm::write_mips(&r.uploader(), shades, [cell % SHADES * edge, cell / SHADES * edge], edge, &texels);
        let model = Pools::slot(slots, r, model);
        VehiclePool { cell: cell as u8, reach, model, axles, centre, size, half }
    }

    fn push(&mut self, slot: usize, instance: Instance) {
        self.slots[slot].instances.push(instance);
    }
}

type Cell<T> = Rc<RefCell<Option<T>>>;

/// The traffic layer.
#[derive(Default)]
pub struct Traffic {
    pools: Option<Pools>,
    loaded: Cell<Loaded>,
    started: bool,
    /// Rare models on their way or here, and how many are on their way.
    service: [Option<Cell<Option<VehicleModel>>>; SERVICE],
    awaited: usize,
    /// Packets of a recording searched for those who need one.
    scouted: usize,
    /// Load state for the Layers panel.
    missing: Vec<&'static str>,
    travel: WheelTravel,
    /// Track positions drawn this frame (picking).
    /// With how high the slope of our road takes them.
    drawn: Vec<(Track, f32)>,
}

/// The shade on the road under a vehicle this wide and long, whose axles are
/// so far behind its middle.
pub fn underbody(up: &Uploader, size: Vec3, axles: &[f32]) -> GpuModel {
    let (reach, shadow) = traffic_models::footprint(size, axles);
    let texture = tm::mipped_texture(up, traffic_models::SHADOW_EDGE as u32, &shadow, wgpu::TextureFormat::Rgba8Unorm);
    footprint(up, reach, &texture)
}

fn footprint(up: &Uploader, reach: [f32; 2], texture: &wgpu::TextureView) -> GpuModel {
    let params = MaterialParams {
        alpha: Alpha::Batched, base_texture: Some(0), order: 18,
        lamp: Lamp { surface: Lamp::FOOTPRINT, ..Lamp::default() },
        ..unlit(true)
    };
    GpuModel::from_parts(up, &[(traffic_models::patch(reach), params)], Some(texture))
}

async fn vehicle(up: &Uploader, asset: Asset, request: assets::Request) -> Result<VehicleModel, String> {
    let bytes = request.bytes().await?;
    let v = traffic_models::vehicle(&bytes).map_err(|e| format!("{}: {e}", asset.name()))?;
    let shade = traffic_models::footprint(v.size, &v.axles.iter().map(|a| a.z).collect::<Vec<_>>());
    let centre = ((v.data.min + v.data.max) * 0.5).with_y(v.data.min.y);
    let model = GpuModel::upload(up, v.data, (v.axles.len() + 1, &v.joints)).await?;
    Ok(VehicleModel { shade, model, axles: v.axles, centre, size: v.size, half: v.half })
}

async fn pedestrian(up: &Uploader) -> Result<(GpuModel, Vec3), String> {
    let bytes = assets::load(Asset::Pedestrian).await?;
    let data = glb::parse(&bytes, false)?;
    let (mesh, size) = traffic_models::pedestrian(&data);
    Ok((mesh.upload(up, matte(0.91), matte(0.91)), size))
}

async fn load(up: Uploader) -> Loaded {
    let warn = crate::render::warn;
    let mut loaded = Loaded::default();
    for (asset, request) in Asset::VEHICLES.map(|asset| (asset, assets::request(asset))) {
        let v = vehicle(&up, asset, request).await.map_err(warn).ok();
        if v.is_none() {
            loaded.missing.push(asset.name());
        }
        loaded.vehicles.push(v);
    }
    loaded.pedestrian = pedestrian(&up).await.map_err(warn).ok();
    if loaded.pedestrian.is_none() {
        loaded.missing.push(Asset::Pedestrian.name());
    }
    loaded
}

impl Traffic {
    /// Adds whatever finished loading; true once the pools exist.
    fn poll(&mut self, r: &mut Renderer) -> bool {
        if !self.started {
            self.started = true;
            let cell = self.loaded.clone();
            let up = r.uploader();
            crate::render::spawn_local(async move {
                let loaded = load(up).await;
                *cell.borrow_mut() = Some(loaded);
            });
        }
        if self.pools.is_none() {
            let Some(loaded) = self.loaded.borrow_mut().take() else { return false };
            self.missing = loaded.missing.clone();
            self.pools = Some(build(r, loaded));
            r.request_redraw();
        }
        true
    }

    /// Fetches the model of a rare class when the first one turns up. A
    /// recording says who will, so theirs are here before they are.
    fn enlist(&mut self, r: &mut Renderer, f: &Frame, tracks: &[Track]) {
        const PACKETS: usize = 2000;
        let Some(pools) = &mut self.pools else { return };
        let mut seen = 0u64;
        let mut scout = |tracks: &[Track]| for t in tracks { seen |= 1 << t.kind.min(63) };
        scout(tracks);
        if !f.live_edge {
            let ahead = self.scouted.min(f.log.tracks.len())..f.log.tracks.len().min(self.scouted + PACKETS);
            self.scouted = ahead.end;
            ahead.for_each(|i| scout(f.log.tracks.items(i)));
        }
        for (i, (kind, asset)) in Asset::SERVICE.into_iter().enumerate() {
            let Some(cell) = &self.service[i] else {
                if seen & 1 << kind != 0 {
                    let cell = Cell::default();
                    self.service[i] = Some(cell.clone());
                    self.awaited += 1;
                    let up = r.uploader();
                    crate::render::spawn_local(async move {
                        let model = vehicle(&up, asset, assets::request(asset)).await.map_err(crate::render::warn).ok();
                        *cell.borrow_mut() = Some(model);
                    });
                }
                continue;
            };
            let Some(model) = cell.borrow_mut().take() else { continue };
            self.awaited -= 1;
            match model {
                Some(v) => pools.vehicles[VEHICLES + i] = Some(Pools::vehicle(&mut pools.slots, r, &pools.shades.1, VEHICLES + i, v)),
                None => self.missing.push(asset.name()),
            }
            r.request_redraw();
        }
    }
}

/// Uploads the procedural templates and registers every model.
fn build(r: &mut Renderer, loaded: Loaded) -> Pools {
    let up = r.uploader();
    let mut slots = vec![];
    // Down to four texels a cell: any smaller and neighbours would mix.
    let edge = traffic_models::SHADOW_EDGE as u32;
    let shades = tm::empty_texture(&up, SHADES * edge, edge.ilog2() - 1, wgpu::TextureFormat::Rgba8Unorm);
    let shade = Pools::slot(&mut slots, r, footprint(&up, [1.; 2], &shades.create_view(&Default::default())));
    let mut vehicles: [Option<VehiclePool>; VEHICLES + SERVICE] = Default::default();
    for (nth, (pool, v)) in vehicles.iter_mut().zip(loaded.vehicles).enumerate() {
        *pool = v.map(|v| Pools::vehicle(&mut slots, r, &shades, nth, v));
    }
    let pedestrian = loaded.pedestrian.map(|(m, size)| (Pools::slot(&mut slots, r, m), size));
    let riders = Rider::ALL.map(|kind| {
        let t = riders::template(kind);
        // Keep unclassified boxes visibly solid and grounded, even when
        // they span the road. Only a positive class earns a vehicle model.
        let body = Pools::slot(&mut slots, r, t.body.upload(&up, matte(0.91), matte(0.91)));
        let wheel = t.wheel.map(|w| Pools::slot(&mut slots, r, w.upload(&up, matte(0.7), matte(0.7))));
        ProcPool { body, wheel, radius: t.radius, axles: t.axles, size: t.size }
    });
    // Only boxes cutting through the live camera ray need a blend pass.
    // Keep all other objects in the ordinary depth and shadow passes.
    let mut translucent = matte(0.91);
    translucent.alpha = Alpha::Batched;
    translucent.casts_shadow = false;
    let foreground_block = Pools::slot(&mut slots, r,
        riders::template(Rider::Block).body.upload(&up, matte(0.91), translucent));
    let parked = riders::parked_two_wheelers().map(|mesh| {
        Pools::slot(&mut slots, r, mesh.upload(&up, matte(0.91), matte(0.91)))
    });
    let shadow = Pools::slot(&mut slots, r, tm::contact_shadow(&up, 1.0));
    let [turn_arrow, hazard, bracket] = indicators::symbols(&up).map(|m| Pools::slot(&mut slots, r, m));
    Pools { slots, vehicles, pedestrian, riders, foreground_block, parked, shadow, shades: (shade, shades), turn_arrow, hazard, bracket }
}

/// Whoever rides in the open shows a jacket, not bodywork.
fn palette(kind: Shape) -> Palette {
    match kind {
        Shape::Pedestrian | Shape::Bicycle => Palette::Clothing,
        Shape::Animal => Palette::Animal,
        _ => Palette::Vehicle,
    }
}

// Stock warning and minor-warning tints are both red. The independent
// closest-in-path gradient goes from clear through yellow to orange.
// Sample it at the body centre, retaining the normal finish at level zero.
fn traffic_finish(mut body: Instance, t: &Track, signaling: bool) -> Instance {
    if t.alert.state == 4 || (t.alert.state == 7 && signaling) {
        return body.with_tint(0xff1812);
    }
    if t.alert.headway != 0 {
        let level = f32::from(t.alert.headway) / 255.;
        let u = ((level - 0.15) / 0.7).clamp(0., 1.);
        let yellow = crate::render::light::linear(0xffe400);
        let orange = crate::render::light::linear(0xff6a00);
        let color = yellow.lerp(orange, ((u - 0.75) * 4.).max(0.));
        let base = Vec3::from_slice(&body.tint);
        body.tint = base.lerp(color, (u / 0.75).min(1.)).extend(1.).to_array();
    }
    body
}

/// Mark an explicit control target or a lead directly ahead. Ease in on
/// received reports alone, so seeking to a time and streaming up to it agree.
fn followed(log: &Log, time: f64) -> Option<(u16, f32)> {
    const EASE: f64 = 0.4;
    let now = log.tracks.sample(time)?;
    let target = |k| log.followed(k).filter(|t| t.alert.state == 1 || following_gap(t).is_some()).map(|t| t.id);
    let id = target(now)?;
    let mut start = log.tracks.time(now);
    for k in (0..now).rev() {
        if time - start >= EASE || start - log.tracks.time(k) >= 0.5 || target(k) != Some(id) { break; }
        start = log.tracks.time(k);
    }
    let shows = ((time - start) / EASE).clamp(0., 1.) as f32;
    Some((id, shows * shows * (3. - 2. * shows)))
}

impl SceneLayer for Traffic {
    fn name(&self) -> &'static str {
        "traffic"
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        if !self.poll(r) {
            return;
        }
        let signals_only = f.layers.has(Toggle::SignalsOnly);
        let lights = f.layers.has(Toggle::VehicleLights);
        let show = f.layers.has(Toggle::Tracks);
        let tracks = if show { f.tracks } else { &[] };
        let speed = f.log.speed.sample(f.time).map(|&s| f64::from(s));
        let signaling = f.log.signaling(f.time);
        let yaw_rate = f.log.motion.sample(f.time).map(|m| f64::from(m.yaw_rate));
        self.enlist(r, f, tracks);
        let wheels = self.travel.update(tracks, f.time, speed, yaw_rate);
        let pools = self.pools.as_mut().expect("polled");
        for s in &mut pools.slots {
            s.instances.clear();
        }
        // Live, the selected GLB already includes tyre contacts and a soft
        // underbody patch: borrow only the projected lobe while the sun pass
        // is off. A replay's car needs the patch as well. Scale it to the
        // actual car, including its height.
        let recorded = r.recorded.is_some();
        if let Some(size) = f.body_size.filter(|_| recorded || r.live.is_some_and(|d| d.unshadowed())) {
            if let Some(v) = pools.vehicles.first().and_then(Option::as_ref) {
                let s = Vec3::new(size.x / v.size.x, size.y, size.z / v.size.z);
                let centre = Mat4::from_translation(Vec3::new(0., 0.009, f.body_z));
                let mut shadow = v.shade(centre * Mat4::from_scale(s));
                shadow.lamps[3] = u8::from(!recorded); // cast only
                pools.push(pools.shades.0, shadow);
            }
        }
        // Keep one model per reported track in Signals only, even for split trucks.
        let inspect = signals_only || f.selection.is_some()
            || [Toggle::Boxes, Toggle::Labels, Toggle::Heading, Toggle::Speeds, Toggle::History].iter().any(|&l| f.layers.has(l));
        let mut bodies = traffic_bodies(tracks, inspect);
        if !inspect {
            if show && f.layers.has(Toggle::ParkAssist) {
                if let Some(pose) = f.pose.as_ref() {
                    parking_objects::reconstruct(f.log, f.time, pose, &mut bodies);
                }
            }
            if show { f.parked.keep(&mut bodies); }
            for body in &mut bodies {
                if f.seekable { f.parked.present(body); }
                body.track = model_box(&body.track);
            }
            // Live, better one road user too many than one too few.
            if !f.live_edge {
                drop_doubles(&mut bodies);
                if let (true, Some(c), Some(pose)) = (show, f.continuity, f.pose.as_ref()) {
                    c.complete(f.time, pose, &mut bodies);
                }
            }
        }
        let arrows = f.layers.has(Toggle::TurnArrows);
        // Part of the plan, on a page. The car's own panel stays like Tesla's.
        let leader = followed(f.log, f.time).filter(|_| r.recorded.is_some() && !signals_only && f.layers.has(Toggle::Route));
        let dusk = r.after_dark();
        let projection = r.camera.view_projection();
        let frustum = Frustum::new(projection);
        let sun = r.sun_frustum();
        // Use the display size so adaptive resolution cannot toggle the mesh.
        let focal = r.css_height() / (2. * (r.camera.lens().fov_y() * 0.5).tan());
        let eye = r.camera.eye();
        let centre_of = |t: &Track| Vec3::new(-t.y, t.height * 0.5, -t.x);
        for body in &bodies {
            let wheel = wheels.get(&body.track.id).filter(|_| !matches!(body.source, Source::Stationary | Source::Bridged));
            let yaw = wheel.filter(|_| !signals_only && shape(&body.track) == Shape::Pedestrian).map_or(body.track.yaw, |p| p.yaw as f32);
            let t = &Track { yaw, ..body.track };
            // On a road above ours, and as steep.
            let ground = on_ground(t, |p| r.ground_at(p));
            let stood = |size: Vec3| ground * track_matrix(t, size);
            let centre = ground.transform_point3(centre_of(t));
            let size = Vec3::new(t.width, t.height, t.length);
            if !frustum.visible(r.lift.grade.bend(centre), size.length() * 0.6 + t.height * 3.0) {
                continue;
            }
            let kind = shape(t);
            // The live display never obscures a newly reported object.
            let opacity = if !f.seekable || inspect { 1. } else { body.presence * clearance(t, eye) };
            if opacity < 0.02 { continue; }
            let special = Rider::special(t).is_some();
            let rare = Asset::SERVICE.iter().position(|s| s.0 == t.kind);
            let service = rare.map(|i| VEHICLES + i).filter(|&k| pools.vehicles[k].is_some());
            // A box truck that turns into a fire engine is worse than a
            // short wait for the fire engine.
            if service.is_none() && !f.live_edge && rare.is_some_and(|i| !self.missing.contains(&Asset::SERVICE[i].1.name())) {
                continue;
            }
            let vehicle = service.or(kind.vehicle().filter(|&k| !special && pools.vehicles[k].is_some()));
            let mut lit = [false; 2];
            if let Some(direction) = t.indicator {
                let elapsed = f.traffic_turns.elapsed(f.time, t.id, direction);
                let blink = indicators::blink_on(elapsed, f.playing);
                for (i, side) in [Indicator::Left, Indicator::Right].into_iter().enumerate() {
                    if !lamp_lit(Some(direction), side) {
                        continue;
                    }
                    lit[i] = blink;
                }
                if arrows && !matches!(kind, Shape::Pedestrian | Shape::Animal) {
                    let (slot, pose) = match direction {
                        Indicator::Both => (pools.hazard, indicators::hazard_pose(&r.camera, r.css_height(), t)),
                        Indicator::Left => (pools.turn_arrow, indicators::arrow_pose(&r.camera, r.css_height(), t, -1.)),
                        Indicator::Right => (pools.turn_arrow, indicators::arrow_pose(&r.camera, r.css_height(), t, 1.)),
                    };
                    if let Some(m) = pose {
                        let amber = if blink { 0xffbd15 } else { 0xdc7300 };
                        pools.push(slot, Instance::new(ground * m).with_tint(amber).faded(opacity));
                    }
                }
            }
            if let Some((_, shows)) = leader.filter(|l| l.0 == t.id && l.1 > 0.02) {
                pools.push(pools.bracket, Instance::new(ground * indicators::bracket_pose(t)).with_tint(super::ribbon::AZURE).faded(shows * opacity));
            }
            let distance = wheel.map_or(0.0, |p| p.distance);
            // The log has turn signals, but no traffic headlight state.
            // Fade illustrative spill with ground motion, so passing a
            // stationary row doesn't light up the shoulder.
            let spill = if lights && r.night && r.live.is_some() {
                wheel.map_or(0, |p| (((p.speed.abs() - 0.45) / 2.).clamp(0., 1.) * 255.) as u8)
            } else { 0 };
            // Illustrative and stable per ID. On the car's pane and among raw
            // signals, greys just keep overlapping silhouettes legible.
            const NEUTRALS: [u32; 6] = [0xbec3c8, 0x535c69, 0xe2e4e5, 0x9299a1, 0x343d4c, 0xb9b5ac];
            let finish = |i: Instance| {
                let base = if service.is_some() {
                    i.with_tint(0xffffff) // the livery has the colours
                } else if (BROWSER_DETAIL && !signals_only) || f.layers.landscape() {
                    i.with_track_finish(palette(kind), body.look)
                } else {
                    i.with_tint(NEUTRALS[usize::from(body.look) % NEUTRALS.len()])
                };
                traffic_finish(base, t, signaling).faded(opacity)
            };
            // Parked rows stay dark, also when tracking noise in a turn
            // seems to move them. A car that drove up keeps its lamps on
            // through a red light.
            let noise = 3. + 0.04 * f64::from(t.x.hypot(t.y));
            let driven = lights && match body.source {
                Source::Bridged => velocity(t, speed, yaw_rate).speed.is_some_and(|v| v / 3.6 > noise),
                _ => wheel.is_some_and(|p| p.speed.abs() > noise || p.distance.abs() > 4.),
            };
            if driven && dusk > 0. && !matches!(kind, Shape::Pedestrian | Shape::Animal | Shape::Bicycle) {
                let forward = Vec3::new(t.yaw.sin(), 0., -t.yaw.cos());
                glow::vehicle(centre, forward, size, kind == Shape::Motorcycle, opacity, &mut r.emitters);
            }
            if let Some(v) = vehicle.and_then(|k| pools.vehicles[k].as_ref()) {
                // The flat quad uses its Y axis to carry the actual track height.
                let mut shade = v.shade(stood(Vec3::new(v.size.x, 1., v.size.z)));
                shade.lamps[2] = spill;
                pools.push(pools.shades.0, shade.faded(opacity));
            }
            let distant = |template: Vec3, tolerance: f32| {
                let nearest = projection.row(3).dot(centre.extend(1.)) - 0.5 * size.length();
                let scale = (size / template.max(Vec3::splat(1e-3))).max_element();
                !inspect && focal > 0. && nearest > tolerance * focal * scale
            };
            if let Some(v) = vehicle.and_then(|k| pools.vehicles[k].as_ref()) {
                // The footprint, lights and arrows have their own reach.
                // A car behind us may still cast a shadow into the picture.
                let base = stood(v.size) * Mat4::from_translation(-v.centre);
                let middle = v.centre + Vec3::Y * (v.size.y * 0.5);
                let visible = frustum.intersects(base, middle, v.half);
                let casts = sun.as_ref().is_some_and(|view| view.intersects(base, middle, v.half));
                if !visible && !casts { continue; }
                // Lamps tell who drives from who is parked.
                let mut body = finish(Instance::new(base)).with_lamps(lit, driven, false);
                if r.live.is_some() && lights {
                    // A dim lens is still visible by reflected light.
                    body.lamps[2] = if r.night {
                        spill.max(32)
                    } else {
                        let dark = if driven { 255. } else { 18. };
                        (92. + (dark - 92.) * dusk) as u8
                    };
                }
                // meshoptimizer's absolute error budget in scripts/models.mjs.
                let far = distant(v.size, 0.024);
                body = body.of_joints(v.axles.len() + 1);
                let copies = pools.slots[v.model].copies.get_or_insert_default();
                copies.push(body, visible, far, casts);
                for &hub in &v.axles {
                    let spin = wheel_spin(distance, f64::from(hub.y), f64::from(t.height / v.size.y)) as f32;
                    let roll = Mat4::from_translation(hub) * Mat4::from_rotation_x(spin) * Mat4::from_translation(-hub);
                    copies.push(Instance { model: (base * roll).to_cols_array_2d(), ..body }, visible, far, casts);
                }
                continue;
            }
            // Footprints have their own reach. For the road user itself use
            // the actual mesh bounds, including any pose of a spinning wheel.
            let stand = |slot: &mut Slot, instance: Instance, far: bool| {
                let m = r.model(slot.id);
                let pose = Mat4::from_cols_array_2d(&instance.model);
                let (centre, half) = ((m.min + m.max) * 0.5, (m.max - m.min) * 0.5);
                let visible = frustum.intersects(pose, centre, half);
                let casts = sun.as_ref().is_some_and(|view| view.intersects(pose, centre, half));
                if !visible && !casts { return; }
                slot.copies.get_or_insert_default().push(instance, visible, far, casts);
            };
            match kind {
                Shape::Pedestrian if !special && pools.pedestrian.is_some() => {
                    let (slot, size) = pools.pedestrian.expect("checked");
                    let m = stood(size);
                    stand(&mut pools.slots[slot], finish(Instance::new(m)), distant(size, tm::COARSE));
                    let shade = Mat4::from_scale(Vec3::new(size.x * 1.55, 1., size.z * 1.75));
                    pools.push(pools.shadow, Instance::new(m * shade).faded(opacity));
                }
                _ => {
                    let p = &pools.riders[Rider::of(t) as usize];
                    let mut body_slot = match (body.source, kind) {
                        (Source::Stationary, Shape::Bicycle) => pools.parked[0],
                        (Source::Stationary, Shape::Motorcycle) => pools.parked[1],
                        _ => p.body,
                    };
                    let (wheel, radius, size) = (p.wheel, p.radius, p.size);
                    let axles = p.axles;
                    let m = stood(size);
                    let mut object = finish(Instance::new(m));
                    if f.live_edge && !inspect && kind == Shape::Block {
                        let opacity = block_opacity(t, eye);
                        if opacity < 1. {
                            object = object.faded(opacity);
                            body_slot = pools.foreground_block;
                        }
                    }
                    let far = distant(size, tm::COARSE);
                    stand(&mut pools.slots[body_slot], object, far);
                    if let Some(wheel) = wheel {
                        let spin = wheel_spin(distance, f64::from(radius), f64::from(t.height / size.y)) as f32;
                        for z in axles {
                            let hub = Mat4::from_translation(Vec3::new(0.0, radius, z));
                            stand(&mut pools.slots[wheel], Instance::new(m * hub * Mat4::from_rotation_x(spin)).faded(opacity), far);
                        }
                    }
                    let blob = Mat4::from_scale(Vec3::new(size.x * 0.9, 1.0, size.z * 1.05));
                    pools.push(pools.shadow, Instance::new(m * blob).faded(opacity));
                }
            }
        }
        for slot in &mut pools.slots {
            if let Some(copies) = &mut slot.copies {
                let layout = copies.layout();
                if r.model(slot.id).traffic != Some(layout) {
                    r.model_mut(slot.id).traffic = Some(layout);
                }
                copies.drain_into(&mut slot.instances);
            }
            set_instances(r, slot.id, &slot.instances);
        }
        self.drawn.clear();
        self.drawn.extend(tracks.iter().map(|t| (*t, r.lift.grade.at(Vec2::new(-t.y, -t.x)))));
    }

    fn status(&self, out: &mut Status) {
        out.loading_traffic = self.started && self.pools.is_none() || self.awaited > 0;
        out.missing.extend(&self.missing);
    }

    fn pick(&self, origin: Vec3, direction: Vec3) -> Option<(u32, f32)> {
        self.drawn
            .iter()
            .filter_map(|(t, up)| box_hit(t, origin - Vec3::Y * *up, direction).map(|d| (u32::from(t.id), d)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
    }
}

/// Lifts a road user onto the ground below it, tilted along its length.
/// Nothing on our own road, which is flat.
fn on_ground(t: &Track, height: impl Fn(Vec2) -> f32) -> Mat4 {
    let (at, ahead) = (Vec2::new(-t.y, -t.x), Vec2::new(t.yaw.sin(), -t.yaw.cos()));
    let axle = 0.3 * t.length.max(1.);
    let side = ahead.perp();
    let half = 0.39 * t.width.max(0.5);
    let corners = |z: f32| [-half, half].map(|x| height(at + ahead * z + side * x));
    let [[fl, fr], [bl, br]] = [axle, -axle].map(corners);
    if [fl, fr, bl, br].iter().all(|h| *h == 0.) { return Mat4::IDENTITY; }
    // Fit a single contact plane across both axles, including the camber.
    // Coarse terrain at one wheel should not tip a van onto its side.
    let rise = ((fl + fr - bl - br) / (4. * axle)).clamp(-0.25, 0.25);
    let bank = ((fr + br - fl - bl) / (4. * half)).clamp(-0.12, 0.12);
    let grade = ahead * rise + side * bank;
    let up = Vec3::new(-grade.x, 1., -grade.y).normalize();
    let tilt = glam::Quat::from_rotation_arc(Vec3::Y, up);
    let foot = Vec3::new(at.x, 0., at.y);
    let lift = (fl + fr + bl + br) * 0.25;
    let contact = Vec3::Y * (lift + 0.02 * lift.abs().min(1.));
    Mat4::from_translation(foot + contact) * Mat4::from_quat(tilt) * Mat4::from_translation(-foot)
}

/// How solid a replay draws a road user.
fn clearance(t: &Track, eye: Vec3) -> f32 {
    let centre = Vec3::new(-t.y, t.height / 2., -t.x);
    let (undo, half) = (Mat4::from_rotation_y(t.yaw), Vec3::new(t.width, t.height, t.length) / 2.);
    sight::clearance(eye, BUMPER, 0., |p| {
        let q = undo.transform_vector3(p - centre).abs() - half;
        q.max(Vec3::ZERO).length() + q.max_element().min(0.)
    })
}

/// An unclassified truck-sized box can fill the chase camera with a
/// translucent roof. Keep the track, easing just its opacity with the
/// length of the camera-to-bumper segment inside it. Alerts stay vivid.
fn block_opacity(t: &Track, eye: Vec3) -> f32 {
    if t.x >= 0. || t.alert.state != 0 || t.alert.headway != 0 || t.alert.lead {
        return 1.;
    }
    let ray = BUMPER - eye;
    let Some(entry) = box_hit(t, eye, ray).filter(|&d| d < 1.) else { return 1. };
    let exit = 1. - box_hit(t, BUMPER, -ray).unwrap_or(1.);
    let thickness = (exit - entry) * ray.length();
    1. - 0.82 * (thickness / 1.5).clamp(0., 1.)
}

/// Ray distance to a track's box (slab test in the box's frame).
pub fn box_hit(t: &Track, origin: Vec3, direction: Vec3) -> Option<f32> {
    let centre = Vec3::new(-t.y, t.height / 2.0, -t.x);
    // Undo the box's rotation (Y by −yaw).
    let undo = Mat4::from_rotation_y(t.yaw);
    let o = undo.transform_vector3(origin - centre);
    let d = undo.transform_vector3(direction);
    let half = Vec3::new(t.width, t.height, t.length) / 2.0;
    let (mut near, mut far) = (f32::MIN, f32::MAX);
    for a in 0..3 {
        if d[a].abs() < 1e-9 {
            if o[a].abs() > half[a] {
                return None;
            }
            continue;
        }
        let (t0, t1) = ((-half[a] - o[a]) / d[a], (half[a] - o[a]) / d[a]);
        near = near.max(t0.min(t1));
        far = far.min(t0.max(t1));
    }
    (near <= far && far >= 0.0).then_some(near.max(0.0))
}

#[test]
fn camera_and_sun_share_instances_without_dropping_or_adding_shadows() {
    let mut copies = Copies::default();
    let mut out = vec![];
    // Every ordering of four near, distant, unseen and shadow-only copies.
    for mask in 0..4096 {
        let (mut near, mut far, mut shadow) = (vec![], vec![], vec![]);
        for i in 0..4 {
            let flags = mask >> (3 * i);
            let instance = Instance::new(Mat4::from_translation(Vec3::X * i as f32)).of_joints(3);
            let (seen, distant, casts) = (flags & 1 != 0, flags & 2 != 0, flags & 4 != 0);
            for _ in 0..3 { copies.push(instance, seen, distant, casts); }
            if seen {
                if distant { far.push(i); } else { near.push(i); }
            }
            if casts { shadow.push(i); }
        }
        let layout = copies.layout();
        out.clear();
        copies.drain_into(&mut out);
        let ids: Vec<_> = out.chunks(3).map(|joints| {
            assert_eq!(joints.len(), 3);
            assert!(joints.iter().all(|j| j.position() == joints[0].position()));
            joints[0].position().x as i32
        }).collect();
        assert_eq!(ids[..layout.near as usize], near);
        assert_eq!(ids[layout.near as usize..layout.visible as usize], far);
        let mut drawn = ids[layout.shadow_start as usize..].to_vec();
        drawn.sort_unstable();
        assert_eq!(drawn, shadow);
        if near.iter().chain(&far).all(|i| shadow.contains(i)) {
            assert_eq!(ids.len(), shadow.len());
        }
    }
}

#[test]
fn only_what_comes_between_the_camera_and_the_car_turns_to_glass() {
    let car = |x, y| crate::analysis::velocity::test_track(1, 1, x, y, 0.);
    let chase = Vec3::new(0., 3.4, 9.);
    assert!((0.1..0.3).contains(&clearance(&car(-5.5, 0.), chase)));
    assert_eq!(clearance(&car(-5.5, 3.5), chase), 1., "in the next lane");
    assert_eq!(clearance(&car(8., 0.), chase), 1., "ahead");
    assert_eq!(clearance(&car(-16., 0.), chase), 1., "behind the camera");
    assert_eq!(clearance(&car(-5.5, 0.), Vec3::new(0., 60., 2.)), 1., "seen from above");
    assert!(clearance(&car(-9., 0.), Vec3::new(0., 1.2, 9.)) < 0.02, "the camera is inside");
    // Parked beside the road, with the camera swinging low behind it. No
    // step on the way is one the eye would catch.
    let parked = car(-3., -3.2);
    let swing = |k: f32| Vec3::new(4.2 * k, 3.7 - 2.6 * k, 8.);
    let shown: Vec<f32> = (0..=60u8).map(|i| clearance(&parked, swing(f32::from(i) / 60.))).collect();
    assert!(shown[0] == 1. && shown[60] < 0.3, "{shown:?}");
    assert!(shown.windows(2).all(|w| (w[0] - w[1]).abs() < 0.12), "{shown:?}");
}

#[test]
fn a_block_behind_the_camera_cannot_wash_out_the_car_or_mute_alerts() {
    let mut block = crate::analysis::velocity::test_track(1, 0, -8., 0., 0.);
    (block.length, block.width, block.height) = (10., 2.6, 3.2);
    let eye = Vec3::new(0., 4., 10.);
    assert!((0.15..0.25).contains(&block_opacity(&block, eye)));
    assert_eq!(block_opacity(&block, Vec3::new(0., 12., 1.)), 1.);
    block.y = 3.;
    assert_eq!(block_opacity(&block, eye), 1.);
    block.y = 0.;
    block.alert.state = 4;
    assert_eq!(block_opacity(&block, eye), 1.);
}

#[test]
fn road_users_keep_a_colour_from_the_palette_of_their_class() {
    let cases = [
        (Shape::Sedan, Palette::Vehicle), (Shape::Bus, Palette::Vehicle), (Shape::Motorcycle, Palette::Vehicle), (Shape::Block, Palette::Vehicle),
        (Shape::Pedestrian, Palette::Clothing), (Shape::Bicycle, Palette::Clothing), (Shape::Animal, Palette::Animal),
    ];
    for (kind, expected) in cases {
        assert_eq!(palette(kind), expected, "{kind:?}");
    }
    let plain = Instance::new(Mat4::IDENTITY);
    for own in [Palette::Vehicle, Palette::Clothing, Palette::Animal] {
        let colors = own.colors();
        for id in [0, 7, 14, u16::MAX] {
            let tint = plain.with_track_finish(own, id).tint;
            assert_eq!(tint, plain.with_track_finish(own, id).tint);
            assert!(colors.iter().any(|&c| plain.with_tint(c).tint == tint));
        }
        for other in [Palette::Vehicle, Palette::Clothing, Palette::Animal] {
            assert!(other == own || colors.iter().all(|c| !other.colors().contains(c)));
        }
    }
}

#[test]
fn a_packet_index_alone_does_not_mark_a_parked_car_as_followed() {
    let mut log = Log::default();
    let mut lead = crate::analysis::velocity::test_track(3, 1, 18., -5., 1.5);
    lead.alert.lead = true;
    let packet = |log: &mut Log, t, car| {
        log.tracks.stage(car).unwrap();
        log.tracks.commit(t, ());
    };
    packet(&mut log, 0., lead);
    assert_eq!(log.followed(0).unwrap().id, 3);
    assert_eq!(followed(&log, 0.2), None);
    lead.alert.state = 1;
    packet(&mut log, 0.3, lead);
    let before = followed(&log, 0.5);
    assert_eq!(before, Some((3, 0.5)));
    lead.alert.state = 0;
    packet(&mut log, 0.51, lead);
    assert_eq!(followed(&log, 0.5), before);
    assert_eq!(followed(&log, 0.51), None);
    packet(&mut log, 0.6, Track { y: 0., yaw: 0., ..lead });
    assert_eq!(followed(&log, 1.05), Some((3, 1.)));
}

#[test]
fn collision_overrides_headway_and_minor_requires_ego_indicator() {
    let mut track = crate::analysis::velocity::test_track(14, 8, 10., 0., 0.);
    let base = Instance::new(Mat4::IDENTITY).with_track_finish(Palette::Vehicle, 14);
    let red = base.with_tint(0xff1812).tint;
    for state in [0, 1, 3, 5, 6, 8, 255] {
        track.alert.state = state;
        assert_eq!(traffic_finish(base, &track, true).tint, base.tint);
    }
    track.alert.state = 7;
    assert_eq!(traffic_finish(base, &track, false).tint, base.tint);
    assert_eq!(traffic_finish(base, &track, true).tint, red);
    track.alert.headway = 170;
    let yellow = traffic_finish(base, &track, false).tint;
    assert!(yellow[0] > 0.9 && yellow[1] > 0.6 && yellow[2] < 0.05);
    track.alert.headway = 255;
    assert!(traffic_finish(base, &track, false).tint[1] < yellow[1]);
    track.alert.state = 4;
    assert_eq!(traffic_finish(base, &track, false).tint, red);
}

#[test]
fn a_car_on_a_road_above_ours_stands_on_it_and_tilts_with_it() {
    // 5 m up at the car, climbing by a tenth to the right.
    let height = |p: Vec2| 5. + 0.1 * (p.x - 12.);
    let mut track = crate::analysis::velocity::test_track(1, 2, 30., -12., 0.);
    track.yaw = std::f32::consts::FRAC_PI_2;
    let place = on_ground(&track, height) * track_matrix(&track, Vec3::ONE);
    for (z, x) in [(-0.4, 12. + 0.4 * track.length), (0.4, 12. - 0.4 * track.length)] {
        let wheel = place.transform_point3(Vec3::new(0., 0., z));
        assert!((wheel - Vec3::new(x, height(Vec2::new(x, 0.)), -30.)).length() < 0.1, "{wheel}");
    }
    assert_eq!(on_ground(&track, |_| 0.), Mat4::IDENTITY);
    let slope = |p: Vec2| height(p) + 0.08 * (p.y + 30.);
    let body = on_ground(&track, slope);
    for x in [-1.4, 1.4] {
        for z in [-0.8, 0.8] {
            let wheel = body.transform_point3(Vec3::new(12. + x, 0., -30. + z));
            assert!((wheel.y - slope(Vec2::new(wheel.x, wheel.z))).abs() < 0.03);
        }
    }
}
