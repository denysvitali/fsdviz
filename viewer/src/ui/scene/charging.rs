//! Illustrative equipment relative to the rear-left port. The feed reports
//! connection type, not the surveyed position of a pedestal.
mod bay;

use crate::log::model::Charger;
use crate::render::glb::Part;
use crate::render::layers::traffic_mesh::{contact_shadow, hex, matte, set_instances, unlit, Ink, Mesh};
use crate::render::model::{GpuModel, Uploader};
use crate::render::renderer::{ModelId, Plugged, Renderer};
use crate::render::uniforms::Instance;
use glam::{Mat4, Vec2, Vec3};

#[derive(Default)]
pub(super) struct Charging {
    models: Option<(Charger, [ModelId; 4])>,
    row: Option<Row>,
    /// What stands there, where the port is, and whether that is in the studio.
    layout: Option<(Charger, Vec3, bool)>,
}

struct Row {
    pavement: ModelId,
    kerb: ModelId,
    idle: ModelId,
    lettering: ModelId,
}

impl Row {
    fn new(r: &mut Renderer) -> Self {
        let up = r.uploader();
        let (mut post, mut letters) = (Mesh::new(), Mesh::new());
        v4(&mut post, &mut letters);
        let stowed = [
            (-0.39, 1.84), (-0.40, 1.44), (-0.42, 0.46), (-0.41, 0.36),
            (-0.37, 0.29), (-0.34, 0.33), (-0.34, 0.44), (-0.36, 0.83),
        ].map(|(x, y)| (stand().transform_point3(Vec3::new(x, y, -0.02)), 0.022));
        post.tube(&stowed, 10, hex(0x13171d));
        post.limb(stowed[7].0, stand().transform_point3(Vec3::new(-0.32, 0.94, 0.)), 0.044, hex(0x1e2024));
        Self {
            pavement: r.add_model(bay::surface(&up)),
            kerb: r.add_model(bay::edging(&up)),
            idle: r.add_model(post.upload(&up, matte(0.47), matte(0.47))),
            lettering: r.add_model(letters.upload(&up, unlit(true), unlit(true))),
        }
    }

    fn place(&self, r: &mut Renderer, bays: &[Instance], posts: &[Instance]) {
        set_instances(r, self.pavement, bays);
        set_instances(r, self.kerb, bays);
        set_instances(r, self.idle, posts);
        set_instances(r, self.lettering, posts);
    }
}

// Stand behind the rear bumper, clear of the adjacent lane and doors.
// Local X follows the face, Z points out from it towards the road.
const POST: Vec3 = Vec3::new(-0.24, 0., 1.43);
const HANDLE: Vec3 = Vec3::new(-0.24, 0.67, 0.);

fn stand() -> Mat4 {
    Mat4::from_translation(POST) * Mat4::from_rotation_y(-0.32)
}

fn cable(kind: Charger, t: f32) -> Vec3 {
    let start = stand().transform_point3(if kind == Charger::Supercharger {
        Vec3::new(-0.39, 1.84, 0.)
    } else {
        Vec3::new(-0.27, 1., 0.)
    });
    // Vertical strain relief at the stall, a low hanging loop and a
    // near-vertical tangent into the handle. Both halves meet smoothly.
    let low = Vec3::new(-0.59, 0.22, 0.47);
    let tangent = Vec3::new(0.05, 0., -0.29);
    let (a, b, c, d, u) = if t < 0.62 {
        (start, start - Vec3::new(0.12, start.y * 0.72, 0.), low - tangent, low, t / 0.62)
    } else {
        (low, low + tangent * (0.38 / 0.62), HANDLE - Vec3::new(0.1, 0.32, 0.), HANDLE, (t - 0.62) / 0.38)
    };
    let mid = b.lerp(c, u);
    a.lerp(b, u).lerp(mid, u).lerp(mid.lerp(c.lerp(d, u), u), u)
}

/// Two white shells wrap around a narrow black spine. The lower ends
/// curve back up on both sides, leaving the dark foot visible.
fn v4(body: &mut Mesh, lights: &mut Mesh) {
    let frame = stand();
    let black = hex(0x111317);
    body.box_at(frame * Mat4::from_translation(Vec3::Y * 1.035), Vec3::new(0.632, 1.97, 0.205), black, 0.022);
    for yaw in [0., std::f32::consts::PI] {
        let face = frame * Mat4::from_rotation_y(yaw);
        let mut rings = Vec::new();
        for i in 0..=12 {
            let (sin, cos) = (i as f32 * std::f32::consts::FRAC_PI_2 / 12.).sin_cos();
            rings.push([0.51 - 0.334 * cos, 0., 0.126, 0.334 * sin.max(0.01), 0.044 - 0.006 * cos]);
        }
        rings.extend([
            [0.56, 0., 0.126, 0.334, 0.044],
            [1.985, 0., 0.126, 0.334, 0.044],
            [2.002, 0., 0.126, 0.33, 0.044],
            [2.018, 0., 0.126, 0.265, 0.044],
            [2.03, 0., 0.126, 0.16, 0.044],
            [2.035, 0., 0.126, 0.04, 0.044],
        ]);
        // Inset the gasket on every edge so its cap never coincides with the cover.
        let gasket = Mat4::from_translation(Vec3::new(0., 0.009, -0.024))
            * Mat4::from_scale(Vec3::new(0.98, 0.991, 1.));
        body.loft(face * gasket, &rings, 0.44, 48, black);
        body.loft(face, &rings, 0.44, 48, hex(0xc6cdd3));
        // Small spaced lettering, drawn from strokes in the panel plane.
        for (i, strokes) in [
            &[[0, 0, 4, 0], [2, 0, 2, 5]][..],
            &[[0, 0, 4, 0], [0, 2, 4, 2], [0, 5, 4, 5]],
            &[[4, 0, 0, 0], [0, 0, 0, 2], [0, 2, 4, 2], [4, 2, 4, 5], [4, 5, 0, 5]],
            &[[0, 0, 0, 5], [0, 5, 4, 5]],
            &[[0, 5, 2, 0], [2, 0, 4, 5], [1, 3, 3, 3]],
        ].iter().enumerate() {
            let point = |x, y| face.transform_point3(Vec3::new((i as f32 - 2.) * 0.082 + (x as f32 - 2.) * 0.011, 1.705 - y as f32 * 0.011, 0.171));
            for &[x, y, u, v] in *strokes {
                lights.limb(point(x, y), point(u, v), 0.006, hex(0xbb202b));
            }
        }
    }
    let exit = cable(Charger::Supercharger, 0.);
    body.limb(frame.transform_point3(Vec3::new(-0.30, 1.84, 0.)), exit, 0.031, black);
    body.taper(exit + Vec3::Y * 0.036, exit - Vec3::Y * 0.104, [0.035, 0.025], black);
    let side = |x, y| frame * Mat4::from_translation(Vec3::new(x, y, 0.));
    // Payment terminal, inset glass and reader on the cable side.
    body.box_at(side(-0.321, 1.105), Vec3::new(0.028, 0.305, 0.146), hex(0x30343a), 0.012);
    body.box_at(side(-0.337, 1.16), Vec3::new(0.012, 0.142, 0.119), Ink::Gloss(0x101921), 0.005);
    body.box_at(side(-0.337, 1.01), Vec3::new(0.012, 0.085, 0.092), hex(0x111419), 0.005);
    lights.box_at(side(-0.344, 1.205), Vec3::new(0.002, 0.007, 0.07), hex(0xbed8e7), 0.);
    for sign in [-1., 1.] {
        for z in [-0.087, 0.087] {
            body.box_at(side(sign * 0.317, 1.04) * Mat4::from_translation(Vec3::Z * z),
                Vec3::new(0.013, 1.94, 0.022), Ink::Gloss(0x30343a), 0.006);
        }
    }
    // Bolted mounting plate sits on a chamfered precast pad.
    body.box_at(side(0., 0.025), Vec3::new(0.95, 0.1, 0.59), hex(0x979998), 0.021);
    body.box_at(side(0., 0.09), Vec3::new(0.746, 0.034, 0.325), black, 0.009);
    for x in [-0.346, 0.346] {
        for z in [-0.126, 0.126] {
            body.cylinder(side(x, 0.114) * Mat4::from_translation(Vec3::Z * z),
                [0.014; 2], 0.018, 6, Ink::Metal(0x92989e), true);
        }
    }
}

fn pedestal(kind: Charger, body: &mut Mesh, lights: &mut Mesh) {
    let shell = hex(0xd2d6db);
    let trim = hex(0x182333);
    let mint = hex(0x36ffc1);
    let face = |y, z| stand() * Mat4::from_translation(Vec3::new(0., y, z));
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
    body.limb(POST + Vec3::Y, cable(kind, 0.), 0.044, trim);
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
    let curve: Vec<_> = (0..=SAMPLES).map(|i| (cable(kind, i as f32 / SAMPLES as f32), 0.023)).collect();
    body.tube(&curve, 14, trim);
    let grip = Ink::Gloss(0x232932);
    body.tube(&[
        (HANDLE, 0.029), (Vec3::new(-0.211, 0.75, 0.), 0.042),
        (Vec3::new(-0.165, 0.802, 0.), 0.055), (Vec3::new(-0.11, 0.82, 0.), 0.059),
        (Vec3::new(-0.055, 0.82, 0.), 0.058),
    ], 16, grip);
    let collar = |x| Mat4::from_translation(Vec3::new(x, 0.82, 0.)) * Mat4::from_rotation_z(std::f32::consts::FRAC_PI_2);
    body.cylinder(collar(0.006), [0.062, 0.059], 0.14, 24, trim, true);
    lights.cylinder(collar(-0.075), [0.063; 2], 0.016, 24, mint, false);
    (body, lights)
}

const SAMPLES: usize = 80;

/// A skin just over the cable whose texture coordinate runs along it, 0 at the
/// post. The studio finds the current by it (`fs_cable`).
fn skin(up: &Uploader, kind: Charger) -> GpuModel {
    const SIDES: u32 = 14;
    let mut mesh = Mesh::new();
    let curve: Vec<_> = (0..=SAMPLES).map(|i| (cable(kind, i as f32 / SAMPLES as f32), 0.0255)).collect();
    mesh.tube(&curve, SIDES, Ink::Paint);
    let (positions, normals, indices) = mesh.painted();
    // The tube closes both ends with two smaller rings.
    let along = |i: usize| (i as f32 / SIDES as f32).floor() - 2.;
    let uvs: Vec<_> = (0..positions.len()).map(|i| [(along(i) / SAMPLES as f32).clamp(0., 1.), 0.]).collect();
    let mut model = GpuModel::from_parts(up, &[(Part::from_arrays(positions, normals, &uvs, indices), unlit(false))], None);
    model.visible = false;
    model
}

impl Charging {
    pub fn place(&mut self, r: &mut Renderer, connection: Option<Charger>, port: Option<Vec3>, seconds: f64) {
        let studio = r.parked.is_some();
        let layout = connection.zip(port).map(|(kind, port)| (kind, port, studio));
        let changed = self.layout != layout;
        self.layout = layout;
        let Some((reported, socket, _)) = layout else {
            if changed {
                r.charging_bays = None;
                r.plug(None);
                if let Some(row) = &self.row { row.place(r, &[], &[]); }
                if let Some((_, ids)) = self.models {
                    for id in ids { set_instances(r, id, &[]); }
                }
            }
            return;
        };
        let kind = match reported {
            Charger::SuperchargerRow { .. } => Charger::Supercharger,
            other => other,
        };
        let ids = match self.models {
            Some((old, ids)) if old == kind => ids,
            _ => {
                let up = r.uploader();
                let (body, lights) = equipment(kind);
                let models = [
                    body.upload(&up, matte(0.47), matte(0.47)),
                    lights.upload(&up, unlit(true), unlit(true)),
                    contact_shadow(&up, 0.57),
                    skin(&up, kind),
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
        let [body, lights, shade, skin] = ids;
        let port = Vec3::new(socket.x, 0., socket.z);
        let basis = Mat4::from_translation(port) * Mat4::from_scale(Vec3::new(1., socket.y / 0.82, 1.));
        if kind == Charger::Supercharger && self.row.is_none() { self.row = Some(Row::new(r)); }
        let row = self.row.as_ref().filter(|_| kind == Charger::Supercharger);
        let period = if kind == Charger::Supercharger { 1.1 } else { 2.2 };
        let reach = (0..=SAMPLES).map(|i| basis.transform_point3(cable(kind, i as f32 / SAMPLES as f32)))
            .fold([Vec3::INFINITY, Vec3::NEG_INFINITY], |[lo, hi], p| [lo.min(p), hi.max(p)]);
        r.plug(Some(Plugged {
            models: [body, lights, shade].into_iter().chain(row.into_iter().flat_map(|row| [row.idle, row.lettering])).collect(),
            cable: skin,
            reach,
            phase: (seconds / period).rem_euclid(1.) as f32,
        }));
        // The site stays still until the connection, vehicle or row changes.
        if !changed { return; }
        let base = Instance::new(basis);
        for id in [body, lights, skin] { set_instances(r, id, &[base]); }
        let dark = |at: Vec3, w, d| Instance::new(Mat4::from_translation(at) * Mat4::from_scale(Vec3::new(w, 1., d)));
        let foot = port + POST + Vec3::Y * 0.026;
        let mut shadows = vec![
            dark(foot, 1.19, 0.94), dark(foot, 1.6, 1.22),
            dark(foot + Vec3::Z * 0.22, 0.81, 1.25),
            dark(port + Vec3::new(-0.55, 0.026, 0.5), 0.28, 0.94),
        ];
        if let Some(row) = row {
            let (left, right) = match reported {
                Charger::SuperchargerRow { left, right } => (i32::from(left), i32::from(right)),
                // No site has a single stall. The studio makes no claim about
                // the place, elsewhere it would stand in real surroundings.
                _ if studio => (1, 2),
                _ => (0, 0),
            };
            // Keep the outside edge of the mounting pad on the end bay.
            let centre = (foot.x + bay::WIDTH * 0.5 - 0.57).min(0.);
            let bays: Vec<_> = (-left..=right).map(|i| i as f32 * bay::WIDTH).collect();
            let idle = bays.iter().filter(|x| **x != 0.).map(|&x| Vec3::X * x);
            let posts: Vec<_> = idle.clone().map(|by| Instance::new(Mat4::from_translation(by) * basis)).collect();
            shadows.extend(idle.map(|by| dark(foot + by, 1.4, 1.1)));
            // The studio has a floor of its own.
            let pavement: Vec<_> = bays.iter().filter(|_| !studio)
                .map(|x| Instance::new(Mat4::from_translation(Vec3::new(centre + x, 0., foot.z)))).collect();
            row.place(r, &pavement, &posts);
            r.charging_bays = (!studio).then(|| [
                Vec2::new(centre - (left as f32 + 0.5) * bay::WIDTH, foot.z + bay::FRONT),
                Vec2::new(centre + (right as f32 + 0.5) * bay::WIDTH, foot.z + bay::BACK),
            ]);
        } else {
            r.charging_bays = None;
            if let Some(row) = &self.row { row.place(r, &[], &[]); }
        }
        set_instances(r, shade, &shadows);
    }
}
