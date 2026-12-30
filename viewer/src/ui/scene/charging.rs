//! Illustrative equipment relative to the rear-left port. The feed reports
//! connection type, not the surveyed position of a pedestal.
use crate::log::model::Charger;
use crate::render::layers::traffic_mesh::{hex, matte, set_instances, unlit, Ink, Mesh};
use crate::render::renderer::{ModelId, Renderer};
use crate::render::uniforms::Instance;
use glam::{Mat4, Vec2, Vec3};

#[derive(Default)]
pub(super) struct Charging {
    models: Option<(Charger, [ModelId; 3])>,
}

const SOCKET: Vec3 = Vec3::new(-1.23, 1.02, -0.85);
const HANDLE: Vec3 = Vec3::new(-0.29, 0.73, 0.);

fn cable(t: f32) -> Vec3 {
    let a = SOCKET.lerp(Vec3::new(-1.24, -0.04, -0.36), t);
    let b = Vec3::new(-0.76, -0.05, 0.38).lerp(HANDLE, t);
    let mid = Vec3::new(-1.24, -0.04, -0.36).lerp(Vec3::new(-0.76, -0.05, 0.38), t);
    a.lerp(mid, t).lerp(mid.lerp(b, t), t)
}

fn equipment(kind: Charger) -> (Mesh, Mesh) {
    let mut body = Mesh::new();
    let mut lights = Mesh::new();
    let shell = Ink::Gloss(0xe9eff4);
    let trim = hex(0x182333);
    let mint = hex(0x36ffc1);
    let post = Vec3::new(-1.48, 0., -1.05);
    let face = |y, z| Mat4::from_translation(post + Vec3::new(0., y, z)) * Mat4::from_rotation_y(-0.48);
    let (width, height, depth) = match kind {
        Charger::Supercharger => (0.69, 1.87, 0.34),
        Charger::Wall => (0.37, 1.42, 0.22),
        _ => (0.48, 1.56, 0.31),
    };
    body.box_at(face(0.06, 0.), Vec3::new(width + 0.12, 0.12, depth + 0.18), trim, 0.03);
    let bottom = if kind == Charger::Wall { 0.86 } else { 0.1 };
    body.box_at(face(bottom * 0.5, 0.), Vec3::new(0.14, bottom, 0.14), trim, 0.02);
    body.box_at(face((bottom + height) * 0.5, 0.), Vec3::new(width, height - bottom, depth), shell, 0.075);
    let panel = face(height - 0.28, 0.) * Mat4::from_translation(Vec3::Z * depth * 0.5);
    let accent = if kind == Charger::Supercharger { hex(0xe93142) } else { trim };
    body.box_at(panel, Vec3::new(width - 0.065, 0.46, 0.045), accent, 0.02);
    body.box_at(panel * Mat4::from_translation(Vec3::Z * 0.022), Vec3::new(width - 0.11, 0.405, 0.025), trim, 0.012);
    let bolt = [[0.052, 0.145], [-0.082, -0.015], [-0.012, -0.015], [-0.05, -0.14], [0.085, 0.025], [0.012, 0.025]];
    lights.polygon(panel * Mat4::from_translation(Vec3::Z * 0.036), &bolt.map(Vec2::from), mint);
    lights.box_at(panel * Mat4::from_translation(Vec3::new(0., -0.167, 0.036)), Vec3::new(width * 0.46, 0.014, 0.006), mint, 0.);
    body.limb(post + Vec3::Y * SOCKET.y, SOCKET, 0.053, trim);
    let curve: Vec<_> = (0..=40).map(|i| (cable(i as f32 / 40.), 0.028)).collect();
    body.tube(&curve, 10, trim);
    let elbow = Vec3::new(-0.19, 0.82, 0.);
    body.limb(HANDLE, elbow, 0.057, trim);
    body.limb(elbow, Vec3::new(0.13, elbow.y, 0.), 0.067, trim);
    lights.limb(elbow + Vec3::X * 0.045, elbow + Vec3::X * 0.055, 0.072, mint);
    (body, lights)
}

impl Charging {
    pub fn place(&mut self, r: &mut Renderer, connection: Option<Charger>, port: Option<Vec3>, seconds: f64) {
        let Some((kind, socket)) = connection.zip(port) else {
            if let Some((_, ids)) = self.models {
                for id in ids { set_instances(r, id, &[]); }
            }
            return;
        };
        let ids = match self.models {
            Some((old, ids)) if old == kind => ids,
            _ => {
                let up = r.uploader();
                let (body, lights) = equipment(kind);
                let mut pulse = Mesh::new();
                pulse.ball(Vec3::ZERO, 0.042, hex(0x38ffc1), 1.);
                let models = [
                    body.upload(&up, matte(0.47), matte(0.47)),
                    lights.upload(&up, unlit(true), unlit(true)),
                    pulse.upload(&up, unlit(true), unlit(true)),
                ];
                let ids = if let Some((_, ids)) = self.models {
                    for (id, model) in ids.into_iter().zip(models) { r.replace_model(id, model); }
                    ids
                } else {
                    models.map(|model| r.add_model(model))
                };
                self.models = Some((kind, ids));
                ids
            }
        };
        let port = Vec3::new(socket.x, 0., socket.z);
        let basis = Mat4::from_translation(port) * Mat4::from_scale(Vec3::new(1., socket.y / 0.82, 1.));
        let base = Instance::new(basis);
        set_instances(r, ids[0], &[base]);
        set_instances(r, ids[1], &[base]);
        let period = if kind == Charger::Supercharger { 1.25 } else { 2.25 };
        let phase = (seconds / period).rem_euclid(1.) as f32;
        // Three tapered streaks follow the same curve as the jacket.
        let pulses: [_; 24] = std::array::from_fn(|i| {
            let tail = (i % 8) as f32;
            let t = (phase + (i / 8) as f32 / 3. - tail * 0.012).rem_euclid(1.);
            let scale = (1.15 - tail * 0.062) * (t.min(1. - t) * 22.).clamp(0.01, 1.);
            Instance::new(Mat4::from_translation(basis.transform_point3(cable(t))) * Mat4::from_scale(Vec3::splat(scale)))
        });
        set_instances(r, ids[2], &pulses);
    }
}
