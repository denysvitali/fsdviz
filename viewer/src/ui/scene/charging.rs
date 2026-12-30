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

const SOCKET: Vec3 = Vec3::new(-1.43, 1.02, -1.28);
const HANDLE: Vec3 = Vec3::new(-0.29, 0.73, 0.);

const POST: Vec3 = Vec3::new(-1.68, 0., -1.48);

fn cable(kind: Charger, t: f32) -> Vec3 {
    let [start, down, slack] = if kind == Charger::Supercharger {
        [POST + Vec3::new(0.405, 1.84, -0.06), Vec3::new(-1.19, -0.22, -1.25), Vec3::new(-0.85, -0.16, 0.42)]
    } else {
        [SOCKET, Vec3::new(-1.42, -0.04, -0.64), Vec3::new(-0.76, -0.05, 0.38)]
    };
    let mid = down.lerp(slack, t);
    start.lerp(down, t).lerp(mid, t).lerp(mid.lerp(slack.lerp(HANDLE, t), t), t)
}

/// Two white shells wrap around a narrow black spine. The lower ends
/// curve back up on both sides, leaving the dark foot visible.
fn v4(body: &mut Mesh, lights: &mut Mesh) {
    let frame = Mat4::from_translation(POST) * Mat4::from_rotation_y(0.15);
    let black = hex(0x111317);
    body.box_at(frame * Mat4::from_translation(Vec3::Y * 1.01), Vec3::new(0.71, 2.02, 0.16), black, 0.022);
    for yaw in [0., std::f32::consts::PI] {
        let face = frame * Mat4::from_rotation_y(yaw);
        let mut rings = Vec::new();
        for i in 0..=12 {
            let (sin, cos) = (i as f32 * std::f32::consts::FRAC_PI_2 / 12.).sin_cos();
            rings.push([0.54 - 0.37 * cos, 0., 0.111, 0.37 * sin.max(0.01), 0.088 - 0.022 * cos]);
        }
        rings.extend([
            [0.59, 0., 0.111, 0.37, 0.088],
            [1.98, 0., 0.111, 0.37, 0.088],
            [2.008, 0., 0.111, 0.362, 0.08],
            [2.024, 0., 0.111, 0.332, 0.066],
            [2.032, 0., 0.111, 0.24, 0.044],
        ]);
        body.loft(face, &rings, 0.58, 40, Ink::Gloss(0xf9fafb));
        // Small spaced lettering, drawn from strokes in the panel plane.
        for (i, strokes) in [
            &[[0, 0, 4, 0], [2, 0, 2, 5]][..],
            &[[0, 0, 4, 0], [0, 2, 4, 2], [0, 5, 4, 5]],
            &[[4, 0, 0, 0], [0, 0, 0, 2], [0, 2, 4, 2], [4, 2, 4, 5], [4, 5, 0, 5]],
            &[[0, 0, 0, 5], [0, 5, 4, 5]],
            &[[0, 5, 2, 0], [2, 0, 4, 5], [1, 3, 3, 3]],
        ].iter().enumerate() {
            let point = |x, y| face.transform_point3(Vec3::new((i as f32 - 2.) * 0.093 + (x as f32 - 2.) * 0.013, 1.76 - y as f32 * 0.011, 0.201));
            for &[x, y, u, v] in *strokes {
                lights.limb(point(x, y), point(u, v), 0.006, hex(0xd82031));
            }
        }
    }
    let exit = cable(Charger::Supercharger, 0.);
    body.limb(exit - Vec3::X * 0.08, exit, 0.037, black);
    body.limb(exit, exit - Vec3::Y * 0.09, 0.034, black);
    let side = frame * Mat4::from_translation(Vec3::new(-0.359, 1.13, 0.));
    body.box_at(side, Vec3::new(0.018, 0.22, 0.121), Ink::Gloss(0x282d33), 0.008);
    lights.box_at(side * Mat4::from_translation(-Vec3::X * 0.01), Vec3::new(0.005, 0.1, 0.085), hex(0xcee4fc), 0.);
}

fn pedestal(kind: Charger, body: &mut Mesh, lights: &mut Mesh) {
    let shell = Ink::Gloss(0xe9eff4);
    let trim = hex(0x182333);
    let mint = hex(0x36ffc1);
    let face = |y, z| Mat4::from_translation(POST + Vec3::new(0., y, z)) * Mat4::from_rotation_y(-0.48);
    let (width, height, depth) = match kind {
        Charger::Wall => (0.37, 1.42, 0.22),
        _ => (0.48, 1.56, 0.31),
    };
    body.box_at(face(0.06, 0.), Vec3::new(width + 0.12, 0.12, depth + 0.18), trim, 0.03);
    let bottom = if kind == Charger::Wall { 0.86 } else { 0.1 };
    body.box_at(face(bottom * 0.5, 0.), Vec3::new(0.14, bottom, 0.14), trim, 0.02);
    body.box_at(face((bottom + height) * 0.5, 0.), Vec3::new(width, height - bottom, depth), shell, 0.075);
    let panel = face(height - 0.28, 0.) * Mat4::from_translation(Vec3::Z * depth * 0.5);
    body.box_at(panel, Vec3::new(width - 0.065, 0.46, 0.045), trim, 0.02);
    body.box_at(panel * Mat4::from_translation(Vec3::Z * 0.022), Vec3::new(width - 0.11, 0.405, 0.025), trim, 0.012);
    let bolt = [[0.052, 0.145], [-0.082, -0.015], [-0.012, -0.015], [-0.05, -0.14], [0.085, 0.025], [0.012, 0.025]];
    lights.polygon(panel * Mat4::from_translation(Vec3::Z * 0.036), &bolt.map(Vec2::from), mint);
    lights.box_at(panel * Mat4::from_translation(Vec3::new(0., -0.167, 0.036)), Vec3::new(width * 0.46, 0.014, 0.006), mint, 0.);
    body.limb(POST + Vec3::Y * SOCKET.y, SOCKET, 0.053, trim);
}

fn equipment(kind: Charger) -> (Mesh, Mesh) {
    let mut body = Mesh::new();
    let mut lights = Mesh::new();
    let trim = hex(0x13171d);
    let mint = hex(0x36ffc1);
    if kind == Charger::Supercharger {
        v4(&mut body, &mut lights);
    } else {
        pedestal(kind, &mut body, &mut lights);
    }
    let curve: Vec<_> = (0..=40).map(|i| (cable(kind, i as f32 / 40.), 0.028)).collect();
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
            Instance::new(Mat4::from_translation(basis.transform_point3(cable(kind, t))) * Mat4::from_scale(Vec3::splat(scale)))
        });
        set_instances(r, ids[2], &pulses);
    }
}
