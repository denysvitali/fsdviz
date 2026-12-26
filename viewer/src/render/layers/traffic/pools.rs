//! The models of road users, loaded or built, and the instances each gets.
use super::{SERVICE, VEHICLES};
use crate::render::assets::{self, Asset};
use crate::render::glb;
use crate::render::layers::riders::{self, Rider};
use crate::render::layers::traffic_mesh::{self as tm, matte, unlit};
use crate::render::layers::{indicators, traffic_models};
use crate::render::material::{Alpha, Lamp, MaterialParams};
use crate::render::model::{GpuModel, TrafficCopies, Uploader};
use crate::render::renderer::{ModelId, Renderer};
use crate::render::uniforms::Instance;
use glam::{Mat4, Vec3};

/// Cells along a side of the texture of their shades.
const SHADES: u32 = 4;
const _: () = assert!(VEHICLES + SERVICE <= (SHADES * SHADES) as usize);

/// GPU models produced off the frame loop.
pub(super) struct VehicleModel {
    /// Its shade on the road ([`traffic_models::footprint`]).
    pub(super) shade: ([f32; 2], Vec<u8>),
    pub(super) model: GpuModel,
    pub(super) axles: Vec<Vec3>,
    /// The middle of the model on the ground.
    pub(super) centre: Vec3,
    pub(super) size: Vec3,
    pub(super) half: Vec3,
}

#[derive(Default)]
pub(super) struct Loaded {
    pub(super) vehicles: Vec<Option<VehicleModel>>,
    pub(super) pedestrian: Option<(GpuModel, Vec3)>,
    /// Assets that failed to load.
    pub(super) missing: Vec<&'static str>,
}

/// A model and the instances it gets this frame.
pub(super) struct Slot {
    pub(super) id: ModelId,
    pub(super) instances: Vec<Instance>,
    /// Road users only. Each copy is a body followed by any moving axles.
    pub(super) copies: Option<Copies>,
}

/// Camera and sun instances of one model. Keep the vectors across frames.
#[derive(Default)]
pub(super) struct Copies {
    pub(super) camera: [Vec<Instance>; 2],
    pub(super) shadow: Vec<Instance>,
    separate: bool,
}

impl Copies {
    pub(super) fn push(&mut self, instance: Instance, visible: bool, far: bool, casts: bool) {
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

    pub(super) fn layout(&self) -> TrafficCopies {
        let [near, far] = self.camera.each_ref().map(|group| {
            group.first().map_or(0, |body| group.len() as u32 / (body.joints_after + 1))
        });
        let visible = near + far;
        TrafficCopies { near, visible, shadow_start: if self.separate { visible } else { 0 } }
    }

    pub(super) fn drain_into(&mut self, instances: &mut Vec<Instance>) {
        for group in &mut self.camera { instances.append(group); }
        instances.append(&mut self.shadow);
        self.separate = false;
    }
}

pub(super) struct VehiclePool {
    /// The cell of its shade, and how far that reaches.
    pub(super) cell: u8,
    pub(super) reach: [f32; 2],
    pub(super) model: usize,
    pub(super) axles: Vec<Vec3>,
    pub(super) centre: Vec3,
    pub(super) size: Vec3,
    pub(super) half: Vec3,
}

impl VehiclePool {
    /// The shade under one placed with its Y axis as long as it is high.
    pub(super) fn shade(&self, place: Mat4) -> Instance {
        let mut shade = Instance::new(place);
        shade.reach = self.reach;
        shade.lamps[..2].copy_from_slice(&[self.cell, SHADES as u8]);
        shade
    }
}

pub(super) struct ProcPool {
    pub(super) body: usize,
    pub(super) wheel: Option<usize>,
    pub(super) radius: f32,
    pub(super) axles: [f32; 2],
    pub(super) size: Vec3,
}

/// The pools once their models are on the GPU.
pub(super) struct Pools {
    pub(super) slots: Vec<Slot>,
    /// By shape, then those of `Asset::SERVICE` seen so far.
    pub(super) vehicles: [Option<VehiclePool>; VEHICLES + SERVICE],
    pub(super) pedestrian: Option<(usize, Vec3)>,
    /// In the order of `Rider::ALL`.
    pub(super) riders: [ProcPool; Rider::ALL.len()],
    pub(super) foreground_block: usize,
    pub(super) parked: [usize; 2],
    pub(super) shadow: usize,
    /// The shades of all vehicles are one draw: a quad and a texture with a
    /// cell for each model.
    pub(super) shades: (usize, wgpu::Texture),
    pub(super) turn_arrow: usize,
    pub(super) hazard: usize,
    pub(super) bracket: usize,
}

impl Pools {
    pub(super) fn slot(slots: &mut Vec<Slot>, r: &mut Renderer, model: GpuModel) -> usize {
        let id = r.add_model(model);
        slots.push(Slot { id, instances: vec![], copies: None });
        slots.len() - 1
    }

    /// `nth` in [`Pools::vehicles`].
    pub(super) fn vehicle(slots: &mut Vec<Slot>, r: &mut Renderer, shades: &wgpu::Texture, nth: usize, v: VehicleModel) -> VehiclePool {
        let VehicleModel { shade: (reach, texels), model, axles, centre, size, half } = v;
        let edge = traffic_models::SHADOW_EDGE as u32;
        let cell = nth as u32;
        tm::write_mips(&r.uploader(), shades, [cell % SHADES * edge, cell / SHADES * edge], edge, &texels);
        let model = Pools::slot(slots, r, model);
        VehiclePool { cell: cell as u8, reach, model, axles, centre, size, half }
    }

    pub(super) fn push(&mut self, slot: usize, instance: Instance) {
        self.slots[slot].instances.push(instance);
    }
}

/// The shade on the road under a vehicle this wide and long, whose axles are
/// so far behind its middle.
pub fn underbody(up: &Uploader, size: Vec3, axles: &[f32]) -> GpuModel {
    let (reach, shadow) = traffic_models::footprint(size, axles);
    let texture = tm::mipped_texture(up, traffic_models::SHADOW_EDGE as u32, &shadow, wgpu::TextureFormat::Rgba8Unorm);
    footprint(up, reach, &texture)
}

pub(super) fn footprint(up: &Uploader, reach: [f32; 2], texture: &wgpu::TextureView) -> GpuModel {
    let params = MaterialParams {
        alpha: Alpha::Batched, base_texture: Some(0), order: 18,
        lamp: Lamp { surface: Lamp::FOOTPRINT, ..Lamp::default() },
        ..unlit(true)
    };
    GpuModel::from_parts(up, &[(traffic_models::patch(reach), params)], Some(texture))
}

pub(super) async fn vehicle(up: &Uploader, asset: Asset, request: assets::Request) -> Result<VehicleModel, String> {
    let bytes = request.bytes().await?;
    let v = traffic_models::vehicle(&bytes).map_err(|e| format!("{}: {e}", asset.name()))?;
    let shade = traffic_models::footprint(v.size, &v.axles.iter().map(|a| a.z).collect::<Vec<_>>());
    let centre = ((v.data.min + v.data.max) * 0.5).with_y(v.data.min.y);
    let model = GpuModel::upload(up, v.data, (v.axles.len() + 1, &v.joints)).await?;
    Ok(VehicleModel { shade, model, axles: v.axles, centre, size: v.size, half: v.half })
}

pub(super) async fn pedestrian(up: &Uploader) -> Result<(GpuModel, Vec3), String> {
    let bytes = assets::load(Asset::Pedestrian).await?;
    let data = glb::parse(&bytes, false)?;
    let (mesh, size) = traffic_models::pedestrian(&data);
    Ok((mesh.upload(up, matte(0.91), matte(0.91)), size))
}

pub(super) async fn load(up: Uploader) -> Loaded {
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

/// Uploads the procedural templates and registers every model.
pub(super) fn build(r: &mut Renderer, loaded: Loaded) -> Pools {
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
