//! Road users (scene.ts's traffic pools, trafficBody.ts, riders.ts): every
//! track drawn as an instance of its class's model, in a handful of draws
//! for the whole scene. Vehicles use the firmware GLB shells with mirrors,
//! spinning alloys and indicator lenses that flash with the track's
//! turn-signal flags; pedestrians wear track-coloured jackets; two-wheelers
//! and small boxes are procedural. Detailed traffic swaps the nearest
//! sedans and SUVs for Model 3 / Y exteriors. See docs/viewer.md.
use super::{glow, indicators};
use super::riders::{self, Rider};
use super::traffic_mesh::{self as tm, matte, set_instances, track_matrix, unlit};
use super::traffic_fascia;
use super::traffic_shell::{self, EXTERIOR_JOINTS};
use crate::render::wheels::Rig;
use crate::analysis::traffic_body::{lamp_lit, model_box, shape, traffic_bodies, wheel_spin, Shape, Source, PROFILES};
use crate::analysis::parking_objects;
use crate::analysis::velocity::WheelTravel;
use crate::log::model::{Indicator, Track};
use crate::render::assets::{self, Asset};
use crate::render::frame::{Detail, Frame, SceneLayer, Status, Toggle};
use crate::render::glb;
use crate::render::material::{Alpha, Lamp, MaterialParams};
use crate::render::model::{GpuModel, Uploader};
use crate::render::quality::Quality;
use crate::render::renderer::{ModelId, Renderer};
use crate::render::uniforms::Instance;
use glam::{Mat4, Vec3};
use std::cell::RefCell;
use std::rc::Rc;

/// Limit extra geometry by camera distance and measured playback load.
fn detail_budget(quality: Quality, constrained: bool) -> (f32, usize) {
    match (quality, constrained) {
        (Quality::Fast, true) => (0., 0),
        (Quality::Fast, false) => (16., 1),
        (Quality::Full, true) => (18., 2),
        (Quality::Full, false) => (27., 4),
    }
}

/// Edge of the baked shell textures (window surround), texels.
const SHELL_TEXTURE: usize = 512;

/// GPU models produced off the frame loop.
struct VehicleModels {
    ground: GpuModel,
    shell: GpuModel,
    trim: GpuModel,
    lenses: [GpuModel; 2],
    size: Vec3,
}

#[derive(Default)]
struct Loaded {
    vehicles: Vec<Option<VehicleModels>>,
    pedestrian: Option<(GpuModel, Vec3)>,
    /// Assets that failed to load.
    missing: Vec<&'static str>,
}

/// A model and the instances it gets this frame.
struct Slot {
    id: ModelId,
    instances: Vec<Instance>,
}

struct VehiclePool {
    ground: usize,
    shell: usize,
    trim: usize,
    lenses: [usize; 2],
    size: Vec3,
    profile: usize,
}

struct ProcPool {
    body: usize,
    wheel: Option<usize>,
    lenses: Option<[usize; 2]>,
    radius: f32,
    axles: [f32; 2],
    size: Vec3,
}

struct DetailPool {
    model: usize,
    rig: Rig,
    poses: Vec<[Instance; EXTERIOR_JOINTS]>,
    shift: Vec3,
    size: Vec3,
}

/// The pools once their models are on the GPU.
struct Pools {
    slots: Vec<Slot>,
    vehicles: [Option<VehiclePool>; 5],
    pedestrian: Option<(usize, Vec3)>,
    riders: [ProcPool; 6],
    parked: [usize; 2],
    /// Car and truck alloy faces.
    alloys: [usize; 2],
    shadow: usize,
    turn_arrow: usize,
    detail: [Option<DetailPool>; 2],
}

impl Pools {
    fn slot(slots: &mut Vec<Slot>, r: &mut Renderer, model: GpuModel) -> usize {
        let id = r.add_model(model);
        slots.push(Slot { id, instances: vec![] });
        slots.len() - 1
    }

    fn push(&mut self, slot: usize, instance: Instance) {
        self.slots[slot].instances.push(instance);
    }
}

type Cell<T> = Rc<RefCell<Option<T>>>;

/// A detailed exterior with the same wheel mounts and lamps as the ego car.
struct Exterior {
    model: GpuModel,
    rig: Rig,
    shift: Vec3,
    size: Vec3,
}

/// The traffic layer.
#[derive(Default)]
pub struct Traffic {
    pools: Option<Pools>,
    loaded: Cell<Loaded>,
    started: bool,
    detail: Cell<[Option<Exterior>; 2]>,
    detail_started: bool,
    /// Load state for the Layers panel.
    missing: Vec<&'static str>,
    detail_state: Detail,
    travel: WheelTravel,
    /// Track positions drawn this frame (picking).
    drawn: Vec<Track>,
}

async fn vehicle(up: &Uploader, asset: Asset, profile: usize, atlas: Option<&wgpu::TextureView>) -> Result<VehicleModels, String> {
    let bytes = assets::load(asset).await?;
    let data = glb::parse(&bytes, false).map_err(|e| format!("{}: {e}", asset.name()))?;
    let mut v = traffic_shell::vehicle(data, &PROFILES[profile]);
    let [left, right] = v.lenses;
    let trim = v.trim.upload(up, unlit(true), unlit(true));
    let lenses = [left.upload(up, unlit(true), unlit(true)), right.upload(up, unlit(true), unlit(true))];
    let size = v.size;
    let baked = traffic_shell::bake(&v.bake, SHELL_TEXTURE);
    let view = tm::mipped_texture(up, SHELL_TEXTURE as u32, &baked, wgpu::TextureFormat::Rgba8Unorm);
    // Shell paint uses the second texture slot for the fascia atlas.
    // Missing assets leave the original paint visible.
    if atlas.is_none() {
        v.shell[0].1.lamp = Lamp::default();
    }
    let shell = GpuModel::textured_parts(up, &v.shell, Some(&view), atlas);
    let (quad, shadow) = traffic_shell::footprint(size, &PROFILES[profile]);
    let texture = tm::mipped_texture(up, traffic_shell::SHADOW_EDGE as u32, &shadow, wgpu::TextureFormat::Rgba8Unorm);
    let params = MaterialParams {
        alpha: Alpha::Batched, base_texture: Some(0), order: 18,
        lamp: Lamp { surface: Lamp::FOOTPRINT, ..Lamp::default() },
        ..unlit(true)
    };
    let ground = GpuModel::from_parts(up, &[(quad, params)], Some(&texture));
    Ok(VehicleModels { ground, shell, trim, lenses, size })
}

async fn pedestrian(up: &Uploader) -> Result<(GpuModel, Vec3), String> {
    let bytes = assets::load(Asset::Pedestrian).await?;
    let data = glb::parse(&bytes, false)?;
    let (mesh, size) = traffic_shell::pedestrian(&data);
    Ok((mesh.upload(up, matte(0.91), matte(0.91)), size))
}

async fn load(up: Uploader) -> Loaded {
    let warn = crate::render::warn;
    let mut loaded = Loaded::default();
    let atlas = up.texture(traffic_fascia::ATLAS, "image/webp", true).await;
    for (i, asset) in [Asset::Sedan, Asset::Suv, Asset::Pickup, Asset::Van, Asset::Semi].into_iter().enumerate() {
        let v = vehicle(&up, asset, i, atlas.as_ref()).await.map_err(warn).ok();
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

/// A detailed exterior: GLB without cabin, its lenses and standing frame.
async fn detailed(up: &Uploader, asset: Asset) -> Result<Exterior, String> {
    let bytes = assets::load(asset).await?;
    let (data, rig) = traffic_shell::exterior(&bytes, asset.layout())?;
    let (shift, size) = traffic_shell::standing(&data);
    let mut model = GpuModel::upload(up, data).await?;
    model.bind_joints(EXTERIOR_JOINTS, &rig.parts);
    Ok(Exterior { model, rig, shift, size })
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
        if let Some(models) = self.detail.borrow_mut().take() {
            let pools = self.pools.as_mut().expect("pools built above");
            let wanted = assets::exteriors().iter().flatten().count();
            self.detail_state = if models.iter().flatten().count() == wanted { Detail::Ready } else { Detail::Missing };
            for (i, m) in models.into_iter().enumerate() {
                let Some(Exterior { model, rig, shift, size }) = m else { continue };
                let model = Pools::slot(&mut pools.slots, r, model);
                pools.detail[i] = Some(DetailPool { model, rig, poses: Vec::new(), shift, size });
            }
            r.request_redraw();
        }
        true
    }

    fn load_detail(&mut self, r: &Renderer) {
        if self.detail_started {
            return;
        }
        self.detail_started = true;
        self.detail_state = Detail::Loading;
        let cell = self.detail.clone();
        let up = r.uploader();
        crate::render::spawn_local(async move {
            let mut out = [None, None];
            for (i, asset) in assets::exteriors().into_iter().enumerate() {
                let Some(asset) = asset else { continue };
                out[i] = detailed(&up, asset).await.map_err(crate::render::warn).ok();
            }
            *cell.borrow_mut() = Some(out);
        });
    }
}

/// Uploads the procedural templates and registers every model.
fn build(r: &mut Renderer, loaded: Loaded) -> Pools {
    let up = r.uploader();
    let mut slots = vec![];
    let mut vehicles: [Option<VehiclePool>; 5] = Default::default();
    for (i, v) in loaded.vehicles.into_iter().enumerate() {
        let Some(v) = v else { continue };
        let [left, right] = v.lenses;
        vehicles[i] = Some(VehiclePool {
            ground: Pools::slot(&mut slots, r, v.ground),
            shell: Pools::slot(&mut slots, r, v.shell),
            trim: Pools::slot(&mut slots, r, v.trim),
            lenses: [Pools::slot(&mut slots, r, left), Pools::slot(&mut slots, r, right)],
            size: v.size,
            profile: i,
        });
    }
    let pedestrian = loaded.pedestrian.map(|(m, size)| (Pools::slot(&mut slots, r, m), size));
    let riders = [Rider::Bicycle, Rider::Motorcycle, Rider::Block, Rider::Minivan, Rider::Bus, Rider::Animal].map(|kind| {
        let t = riders::template(kind);
        let mut paint = matte(if kind == Rider::Minivan { 0.34 } else { 0.91 });
        if kind == Rider::Block {
            paint.alpha = Alpha::Batched;
            paint.base[3] = 0.55;
            paint.casts_shadow = false;
        }
        let body = Pools::slot(&mut slots, r, t.body.upload(&up, matte(0.91), paint));
        let wheel = t.wheel.map(|w| Pools::slot(&mut slots, r, w.upload(&up, matte(0.7), matte(0.7))));
        let lenses = matches!(kind, Rider::Minivan | Rider::Bus).then(|| {
            [-1., 1.].map(|side| Pools::slot(&mut slots, r, riders::turn_lens(t.size, side).upload(&up, unlit(true), unlit(true))))
        });
        ProcPool { body, wheel, lenses, radius: t.radius, axles: t.axles, size: t.size }
    });
    let parked = riders::parked_two_wheelers().map(|mesh| {
        Pools::slot(&mut slots, r, mesh.upload(&up, matte(0.91), matte(0.91)))
    });
    let alloys = [false, true].map(|truck| {
        let (disc, pixels) = traffic_shell::alloy(truck);
        let map = tm::mipped_texture(&up, traffic_shell::ALLOY_MAP, &pixels, wgpu::TextureFormat::Rgba8UnormSrgb);
        let metal = MaterialParams { base_texture: Some(0), ..unlit(true) };
        Pools::slot(&mut slots, r, GpuModel::from_parts(&up, &[(disc, metal)], Some(&map)))
    });
    let shadow = Pools::slot(&mut slots, r, tm::contact_shadow(&up, 1.0));
    let turn_arrow = Pools::slot(&mut slots, r, indicators::arrow(&up));
    Pools { slots, vehicles, pedestrian, riders, parked, alloys, shadow, turn_arrow, detail: [None, None] }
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
        let detail = show && f.layers.has(Toggle::Detail);
        if detail {
            self.load_detail(r);
        }
        let tracks = if show { f.tracks } else { &[] };
        let speed = f.log.speed.sample(f.time).map(|&s| f64::from(s));
        let signaling = f.log.signaling(f.time);
        let yaw_rate = f.log.motion.sample(f.time).map(|m| f64::from(m.yaw_rate));
        let wheels = self.travel.update(tracks, f.time, speed, yaw_rate);
        let pools = self.pools.as_mut().expect("polled");
        for s in &mut pools.slots {
            s.instances.clear();
        }
        // The selected GLB already includes tyre contacts and a soft
        // underbody patch. Borrow only the projected lobe when the sun
        // pass is off. Scale it to the actual car, including its height.
        if let Some(size) = f.body_size.filter(|_| r.live.is_some_and(|d| d.unshadowed())) {
            if let Some(v) = pools.vehicles.first().and_then(Option::as_ref) {
                let s = Vec3::new(size.x / v.size.x, size.y, size.z / v.size.z);
                let centre = Mat4::from_translation(Vec3::new(0., 0.009, f.body_z));
                let mut shadow = Instance::new(centre * Mat4::from_scale(s));
                shadow.lamps[3] = 1; // cast only
                pools.push(v.ground, shadow);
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
            for body in &mut bodies {
                body.track = model_box(&body.track);
            }
        }
        let arrows = f.layers.has(Toggle::TurnArrows);
        let dusk = r.after_dark();
        let frustum = crate::render::camera::Frustum::new(r.camera.view_projection());
        let eye = r.camera.eye();
        let centre_of = |t: &Track| Vec3::new(-t.y, t.height * 0.5, -t.x);
        // Rank only visible cars. The nearest to the camera can be behind
        // the recording car in Follow, or far from it in Roadside.
        let (reach, count) = detail_budget(f.quality, r.constrained());
        let mut near = vec![];
        if detail && count > 0 {
            for (index, b) in bodies.iter().enumerate() {
                let t = &b.track;
                let centre = centre_of(t);
                let distance = centre.distance_squared(eye);
                if distance < reach * reach && matches!(shape(t), Shape::Sedan | Shape::Suv)
                    && frustum.visible(centre, t.length * 0.55) {
                    near.push((distance, index));
                }
            }
            near.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
            near.truncate(count);
        }
        for (index, body) in bodies.iter().enumerate() {
            let t = &body.track;
            let centre = centre_of(t);
            let size = Vec3::new(t.width, t.height, t.length);
            if !frustum.visible(centre, size.length() * 0.6 + t.height * 3.0) {
                continue;
            }
            // Small wheel and trim instances contribute little at distance.
            // Preserve shells, contact shadows and blinkers at every LOD.
            let reach = if f.quality == Quality::Fast { 38.0 } else { 80.0 };
            let distance2 = centre.distance_squared(eye);
            let far = f.moving && distance2 > reach * reach;
            let kind = shape(t);
            let mut lit = [false; 2];
            if let Some(direction) = t.indicator {
                let elapsed = f.traffic_turns.elapsed(f.time, t.id, direction);
                let blink = indicators::blink_on(elapsed, f.playing);
                for (i, side) in [Indicator::Left, Indicator::Right].into_iter().enumerate() {
                    if !lamp_lit(Some(direction), side) {
                        continue;
                    }
                    lit[i] = blink;
                    if arrows && !matches!(kind, Shape::Pedestrian | Shape::Animal) {
                        let sign = if side == Indicator::Left { -1. } else { 1. };
                        if let Some(m) = indicators::arrow_pose(&r.camera, r.css_height(), t, sign) {
                            let amber = if blink { 0xffbd15 } else { 0xdc7300 };
                            pools.push(pools.turn_arrow, Instance::new(m).with_tint(amber));
                        }
                    }
                }
            }
            let wheel = wheels.get(&t.id).filter(|_| body.source != Source::Stationary);
            let distance = wheel.map_or(0.0, |p| p.distance);
            // The log has turn signals, but no traffic headlight state.
            // Fade illustrative spill with ground motion, so passing a
            // stationary row doesn't light up the shoulder.
            let spill = if lights && r.night && r.live.is_some() {
                wheel.map_or(0, |p| (((p.speed.abs() - 0.45) / 2.).clamp(0., 1.) * 255.) as u8)
            } else { 0 };
            // Subtle variation keeps overlapping silhouettes legible.
            // These neutral finishes are illustrative and stable per ID.
            const NEUTRALS: [u32; 6] = [0xbec3c8, 0x535c69, 0xe2e4e5, 0x9299a1, 0x343d4c, 0xb9b5ac];
            let finish = |i: Instance| {
                let base = if f.layers.landscape() {
                    i.with_track_finish(u32::from(t.id))
                } else {
                    i.with_tint(NEUTRALS[usize::from(t.id) % NEUTRALS.len()])
                };
                traffic_finish(base, t, signaling)
            };
            let k = kind as usize;
            // Parked rows stay dark, also when tracking noise in a turn
            // seems to move them. A car that drove up keeps its lamps on
            // through a red light.
            let noise = 3. + 0.04 * f64::from(t.x.hypot(t.y));
            let driven = lights && wheel.is_some_and(|p| p.speed.abs() > noise || p.distance.abs() > 4.);
            if driven && dusk > 0. && !matches!(kind, Shape::Pedestrian | Shape::Animal | Shape::Bicycle) {
                let forward = Vec3::new(t.yaw.sin(), 0., -t.yaw.cos());
                glow::vehicle(centre, forward, size, kind == Shape::Motorcycle, 1., &mut r.emitters);
            }
            // Share the footprint between the shell and the detailed exterior.
            if let Some(Some(v)) = pools.vehicles.get(k) {
                // The flat quad uses its Y axis to carry the actual track height.
                let ground = track_matrix(t, Vec3::new(v.size.x, 1., v.size.z));
                let mut footprint = Instance::new(ground);
                footprint.lamps[2] = spill;
                pools.push(v.ground, footprint);
                // Keep the wider footprint and any turn arrow. The body
                // only needs the extra shadow margin for a sun pass.
                if r.live.is_some_and(|d| d.unshadowed()) && !frustum.visible(centre, size.length() * 0.62) {
                    continue;
                }
            }
            // A tailgater's roof would fill the picture. Its footprint stays.
            if !f.live_edge && !inspect && hides_car(t, eye) {
                if pools.vehicles.get(k).is_none_or(Option::is_none) {
                    pools.push(pools.shadow, Instance::new(track_matrix(t, Vec3::ONE)));
                }
                continue;
            }
            if k < 2 && near.iter().any(|&(_, i)| i == index) {
                if let Some(d) = &mut pools.detail[k] {
                    let m = track_matrix(t, d.size);
                    let base = m * Mat4::from_translation(-d.shift);
                    let rolling = distance / f64::from((t.height / d.size.y).max(0.01));
                    let poses = d.rig.transforms([rolling; 4], 0.);
                    d.poses.push(std::array::from_fn(|j| {
                        finish(Instance::new(base * poses[j])).with_lamps(lit, lights, false)
                    }));
                    continue;
                }
            }
            match kind {
                Shape::Sedan | Shape::Suv | Shape::Pickup | Shape::SmallTruck | Shape::LargeTruck if pools.vehicles[k].is_some() => {
                    let v = pools.vehicles[k].as_ref().expect("checked");
                    let (shell, trim, lenses, size, profile) = (v.shell, v.trim, v.lenses, v.size, &PROFILES[v.profile]);
                    let m = track_matrix(t, size);
                    let mut body = finish(Instance::new(m)).with_lamps(lit, lights, false);
                    if r.live.is_some() && lights {
                        // A dim lens is still visible by reflected light.
                        body.lamps[2] = if r.night {
                            spill.max(32)
                        } else {
                            let dark = if driven { 255. } else { 18. };
                            (92. + (dark - 92.) * dusk) as u8
                        };
                    }
                    // One of three illustrative designs by track id or
                    // the tractor cab. Zero leaves far silhouettes plain.
                    if !far || (r.live.is_some() && distance2 <= 80. * 80.) {
                        body.lamps[3] = if kind == Shape::LargeTruck { 4 } else { (t.id % 3) as u8 + 1 };
                    }
                    pools.push(shell, body);
                    if !far { pools.push(trim, Instance::new(m)); }
                    for side in 0..2 {
                        if lit[side] {
                            pools.push(lenses[side], Instance::new(m));
                        }
                    }
                    if far { continue; }
                    let truck = kind == Shape::LargeTruck;
                    let (dx, dz) = traffic_shell::alloy_offset(truck);
                    let Some(x) = traffic_shell::visible_alloy_x(m, eye, size.x * 0.5 + dx) else { continue };
                    let r = profile.radius;
                    let spin = wheel_spin(distance, f64::from(r), f64::from(t.height / size.y)) as f32;
                    let alloy = pools.alloys[usize::from(truck)];
                    let wheel = Mat4::from_rotation_x(spin) * Mat4::from_scale(Vec3::splat(r));
                    for &axle in profile.axles {
                        let hub = Vec3::new(x, r, axle + dz);
                        pools.push(alloy, Instance::new(m * Mat4::from_translation(hub) * wheel));
                    }
                }
                Shape::Pedestrian if pools.pedestrian.is_some() => {
                    let (slot, size) = pools.pedestrian.expect("checked");
                    let m = track_matrix(t, size);
                    pools.push(slot, finish(Instance::new(m)));
                    let shade = Mat4::from_scale(Vec3::new(size.x * 1.55, 1., size.z * 1.75));
                    pools.push(pools.shadow, Instance::new(m * shade));
                }
                _ => {
                    let p = match kind {
                        Shape::Bicycle => &pools.riders[0],
                        Shape::Motorcycle => &pools.riders[1],
                        Shape::Minivan => &pools.riders[3],
                        Shape::Bus => &pools.riders[4],
                        Shape::Animal => &pools.riders[5],
                        _ => &pools.riders[2],
                    };
                    let body_slot = match (body.source, kind) {
                        (Source::Stationary, Shape::Bicycle) => pools.parked[0],
                        (Source::Stationary, Shape::Motorcycle) => pools.parked[1],
                        _ => p.body,
                    };
                    let (wheel, radius, size) = (p.wheel, p.radius, p.size);
                    let axles = p.axles;
                    let m = track_matrix(t, size);
                    if let Some(lenses) = p.lenses {
                        for (side, slot) in lenses.into_iter().enumerate() {
                            if lit[side] { pools.push(slot, Instance::new(m)); }
                        }
                    }
                    pools.push(body_slot, finish(Instance::new(m)));
                    if let Some(wheel) = wheel {
                        let spin = wheel_spin(distance, f64::from(radius), f64::from(t.height / size.y)) as f32;
                        for z in axles {
                            pools.push(wheel, Instance::new(m * Mat4::from_translation(Vec3::new(0.0, radius, z)) * Mat4::from_rotation_x(spin)));
                        }
                    }
                    if wheel.is_some() || kind == Shape::Animal {
                        let blob = Mat4::from_scale(Vec3::new(size.x * 0.9, 1.0, size.z * 1.05));
                        pools.push(pools.shadow, Instance::new(m * blob));
                    }
                }
            }
        }
        for d in pools.detail.iter_mut().flatten() {
            for joint in 0..EXTERIOR_JOINTS {
                pools.slots[d.model].instances.extend(d.poses.iter().map(|p| p[joint]));
            }
            d.poses.clear();
        }
        for s in &pools.slots {
            set_instances(r, s.id, &s.instances);
        }
        self.drawn.clear();
        self.drawn.extend_from_slice(tracks);
    }

    fn status(&self, out: &mut Status) {
        out.missing.extend(&self.missing);
        out.detail = self.detail_state;
    }

    fn pick(&self, origin: Vec3, direction: Vec3) -> Option<(u32, f32)> {
        self.drawn
            .iter()
            .filter_map(|t| box_hit(t, origin, direction).map(|d| (u32::from(t.id), d)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
    }
}

/// Whether a road user behind the car hides its rear bumper from the camera.
fn hides_car(t: &Track, eye: Vec3) -> bool {
    // The scene's origin is the rear axle.
    let bumper = Vec3::new(0., 0.3, 1.);
    t.x < 0. && box_hit(t, eye, bumper - eye).is_some_and(|d| d < 1.)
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
fn only_a_vehicle_between_camera_and_car_hides_it() {
    let car = |x, y| crate::analysis::velocity::test_track(1, 1, x, y, 0.);
    let chase = Vec3::new(0., 3.4, 9.);
    assert!(hides_car(&car(-5.5, 0.), chase));
    assert!(!hides_car(&car(-5.5, 3.5), chase), "in the next lane");
    assert!(!hides_car(&car(8., 0.), chase), "ahead");
    assert!(!hides_car(&car(-14., 0.), chase), "behind the camera");
    assert!(!hides_car(&car(-5.5, 0.), Vec3::new(0., 60., 2.)), "seen from above");
}

#[test]
fn collision_overrides_headway_and_minor_requires_ego_indicator() {
    let mut track = crate::analysis::velocity::test_track(14, 8, 10., 0., 0.);
    let base = Instance::new(Mat4::IDENTITY).with_track_finish(14);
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
