//! The recording car: its model, and where and how it stands this frame.
use std::cell::RefCell;

use glam::{Mat4, Vec3};

use super::Moment;
use crate::analysis::clearance::Footprint;
use crate::analysis::ride::Ride;
use crate::log::ape::REVERSE;
use crate::render::assets::{self, Asset};
use crate::render::camera::View;
use crate::render::frame::Toggle;
use crate::render::glb;
use crate::render::layers::{indicators, traffic, traffic_mesh};
use crate::render::material::{Finish, Role};
use crate::render::model::GpuModel;
use crate::render::renderer::{ModelId, Renderer};
use crate::render::uniforms::Instance;
use crate::render::wheels::{Rig, Travel, HATCH, JOINTS};

pub(super) struct Ego {
    body: ModelId,
    /// What darkens the road under it: a patch per tyre if the model brings
    /// the shade of its body, else one for all of it, around this point.
    contacts: ModelId,
    middle: Option<Vec3>,
    pub rig: Rig,
    travel: Travel,
}

/// The model, its rig and its lamp layout.
async fn parse(asset: Asset, bytes: &[u8]) -> Result<(glb::ModelData<'_>, Rig, Option<(bool, bool)>), String> {
    #[cfg(target_arch = "wasm32")]
    if asset == Asset::Custom {
        let (data, rig) = glb::parse_custom(bytes, crate::render::garage::flipped().await)?;
        let lamps = indicators::detect(&data);
        return Ok((data, rig, lamps));
    }
    let mut rig = Rig::default();
    let data = glb::parse_with_rig(bytes, true, Some(&mut rig))?;
    Ok((data, rig, Some(asset.layout())))
}

/// Puts `asset` in `ego`, from a request already on its way if there is one.
/// `live` holds the finish and the rear plate of the car it runs in.
pub(super) async fn load(
    renderer: &RefCell<Renderer>, ego: &RefCell<Option<Ego>>, asset: Asset, early: Option<assets::Request>, live: Option<(Finish, Vec<u8>)>,
) -> Result<(), String> {
    let up = renderer.borrow().uploader();
    let bytes = match early {
        Some(request) => request.bytes().await?,
        None => assets::load(asset).await?,
    };
    let (mut data, mut rig, lamps) = parse(asset, &bytes).await.map_err(|e| format!("{}: {e}", asset.name()))?;
    if let Some((finish, plate)) = &live {
        finish.apply(&mut data.materials);
        if !plate.is_empty() {
            let (model_y, refresh) = asset.layout();
            data.rear_plate(plate, model_y, refresh);
            rig.parts.push(HATCH);
        }
    }
    if let Some(layout) = lamps {
        indicators::configure(&mut data, layout);
    }
    let shaded = data.materials.iter().any(|m| m.role == Role::Ground);
    let middle = (!shaded && rig.mounted()).then(|| Vec3::new(0., 0.016, (data.min.z + data.max.z) * 0.5));
    let ground = match middle {
        Some(middle) => {
            let (width, axles) = rig.stance();
            traffic::underbody(&up, Vec3::new(width, 0., data.max.z - data.min.z), &axles.map(|z| z - middle.z))
        }
        None => traffic_mesh::contact_shadow(&up, 0.86),
    };
    let model = GpuModel::upload(&up, data, (JOINTS, &rig.parts)).await?;
    drop(bytes);
    let mut r = renderer.borrow_mut();
    let mut ego = ego.borrow_mut();
    let (id, contacts) = match ego.as_ref() {
        Some(old) => {
            r.replace_model(old.body, model);
            r.replace_model(old.contacts, ground);
            (old.body, old.contacts)
        }
        None => (r.add_model(model), r.add_model(ground)),
    };
    let base = Instance::new(Mat4::from_translation(Vec3::new(0., 0.012, rig.body_z()))).of_joints(JOINTS);
    r.model_mut(id).set_instances(&[base; JOINTS]);
    r.cache_ego(id);
    *ego = Some(Ego { body: id, contacts, middle, rig, travel: Travel::default() });
    Ok(())
}

/// What the layers need to know of the car as drawn.
#[derive(Default)]
pub(super) struct Placed {
    pub size: Option<Vec3>,
    pub footprint: Option<Footprint>,
    pub port: Option<Vec3>,
    pub lamps: [u8; 4],
}

impl Ego {
    /// `state` holds the openings (`Scene.state`), `chasing` whether the
    /// camera follows somebody else.
    pub fn place(&mut self, r: &mut Renderer, m: &Moment, view: View, chasing: bool, state: u16, bumps: &[f32]) -> Placed {
        let Self { body, contacts, middle, rig, travel } = self;
        let (id, contacts) = (*body, *contacts);
        let (f, log, body_z) = (m.frame, m.log, rig.body_z());
        let mut placed = Placed::default();
        // The driver's seat sees the road, not the bonnet (scene.ts).
        let visible = view != View::Driver || chasing;
        for model in [id, contacts] {
            if r.model(model).visible != visible {
                r.model_mut(model).visible = visible;
            }
        }
        let (lo, hi) = (r.model(id).min, r.model(id).max);
        placed.footprint = Some(Footprint::from_bounds(
            f64::from(body_z + lo.z),
            f64::from(body_z + hi.z),
            f64::from(lo.x.abs().max(hi.x.abs())),
            f64::from(rig.wheelbase()),
        ));
        let motion = log.motion.sample(f.time);
        let placement = Mat4::from_translation(Vec3::Z * body_z);
        let base = placement * Mat4::from_translation(Vec3::Y * 0.012);
        let lit = indicators::sides(f.ego_lamps);
        let lights = crate::ui::lights::effective(
            f.lights_override,
            log.lights.sample(f.time).copied(),
            f.layers.has(Toggle::VehicleLights),
        );
        let braking = log.brakes.sample(f.time) == Some(&true);
        let reversing = log.gear_at(f.time) == REVERSE;
        let ego_lamps = Instance::new(Mat4::IDENTITY)
            .with_lamps(lit, false, braking)
            .with_lights(lights)
            .with_reverse(reversing)
            .lamps;
        placed.lamps = ego_lamps;
        if visible {
            placed.size = Some(r.model(id).max - r.model(id).min);
            let meters = travel.meters(rig, log, f.time, m.pose.as_ref());
            let steering = motion.map_or(0.0, |m| m.steering);
            let mut joints = rig.transforms(meters, steering);
            let patches = rig.contacts(&joints);
            placed.port = rig.charge_port().or_else(|| placed.footprint.map(|p| {
                Vec3::new(-p.half_width as f32, 0.81, p.rear as f32 - 0.4)
            }));
            rig.articulate(&mut joints, state, m.now);
            // On a page. The driver of the car feels it already.
            if cfg!(target_arch = "wasm32") && r.live.is_some_and(|_| view != View::Orbit) || r.live.is_none() {
                rig.ride(&mut joints, &Ride::at(log, f.time, rig.wheelbase(), bumps));
            }
            r.parked = (r.live.is_some() && view == View::Orbit && !r.camera.exploring()).then_some([id, contacts]);
            let patches: Vec<Instance> = match *middle {
                // Flat: the traffic layer throws its shadow where the sun pass doesn't.
                Some(at) => vec![Instance::new(placement * Mat4::from_translation(at) * Mat4::from_scale(Vec3::new(1., 0., 1.)))],
                None => patches.into_iter().flatten().map(|p| Instance::new(placement * p)).collect(),
            };
            traffic_mesh::set_instances(r, contacts, &patches);
            let body = joints.map(|m| {
                let mut i = Instance::new(base * m).of_joints(JOINTS);
                i.lamps = ego_lamps;
                i
            });
            traffic_mesh::set_instances(r, id, &body);
        }
        placed
    }
}
