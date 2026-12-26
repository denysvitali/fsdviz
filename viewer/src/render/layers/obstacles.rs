//! Road obstacles from Objects field 1 (`analysis::obstacles`). Positions
//! and headings come from the log; the shapes are illustrative stand-ins,
//! one instanced procedural model per kind, standing on the road plane
//! and facing +Z at heading 0. Cones, bins and posts are reported without
//! a heading, so their shapes stay close to round. What only the edge
//! returns show (`analysis::loose`) is a plain grey marker or block of the
//! size measured.
use super::lettering::polyline;
use super::traffic_mesh::{hex, Ink::{Gloss, Metal}, Mesh};
use crate::analysis::loose::Thing;
use crate::analysis::obstacles::{hump, Obstacle, BUMP};
use glam::{Mat4, Vec2, Vec3};
use std::f32::consts::PI;

const WHITE: u32 = 0xeceee9;
const BLACK: u32 = 0x1d1f22;
/// Retroreflective sheeting: greyer than paint, and smooth.
const SHEET: u32 = 0xd9dcda;

fn v(x: f32, y: f32, z: f32) -> Vec3 {
    Vec3::new(x, y, z)
}

/// A 70 cm traffic cone: black square foot, orange body, two reflective
/// bands. Its lowest hand is scuffed.
fn cone(m: &mut Mesh) {
    let (foot, top, r0, r1) = (0.035, 0.7, 0.14, 0.028);
    let radius = |y: f32| r0 + (r1 - r0) * (y - foot) / (top - foot);
    let at = |y: f32, out: f32| Vec2::new(radius(y) + out, y);
    m.rounded_box(v(0.0, foot / 2.0, 0.0), v(0.38, foot, 0.38), hex(BLACK), 0.012);
    m.lathe(Mat4::IDENTITY, &[Vec2::new(r0 + 0.025, foot), Vec2::new(r0 + 0.012, foot + 0.018), at(foot + 0.03, 0.)], 24, hex(0xa8431f));
    m.lathe(Mat4::IDENTITY, &[at(foot + 0.03, 0.), at(0.13, 0.)], 24, hex(0xc94a1c));
    m.lathe(Mat4::IDENTITY, &[at(0.13, 0.), at(top - 0.012, 0.), Vec2::new(r1 - 0.01, top), Vec2::new(r1 - 0.014, top - 0.03), Vec2::new(0.0, top - 0.03)], 24, hex(0xe4531d));
    for (lo, hi) in [(0.3, 0.42), (0.5, 0.57)] {
        m.lathe(Mat4::IDENTITY, &[at(lo, 0.), at(lo, 0.003), at(lo, 0.003), at(hi, 0.003), at(hi, 0.003), at(hi, 0.)], 24, Gloss(SHEET));
    }
}

/// A water-filled plastic barrier block: a broad foot, a narrow top and a
/// white band. Its ends hook into the next one.
fn barrier(m: &mut Mesh) {
    let (red, white) = (hex(0xb5301f), hex(0xdadcd6));
    let ring = |y: f32, half: f32| [y, 0., 0., 0.49, half];
    let profile = |m: &mut Mesh, rings: &[[f32; 5]], ink| m.loft(Mat4::IDENTITY, rings, 0.09, 28, ink);
    profile(m, &[ring(0., 0.24), ring(0.03, 0.25), ring(0.14, 0.25), ring(0.3, 0.16), ring(0.52, 0.13)], red);
    profile(m, &[ring(0.52, 0.134), ring(0.68, 0.122)], white);
    profile(m, &[ring(0.68, 0.118), ring(0.77, 0.11), ring(0.8, 0.09)], red);
    for side in [-1.0f32, 1.0] {
        // Slots for a forklift, and a reflector on either face.
        for x in [-0.22, 0.22] { m.rounded_box(v(x, 0.075, side * 0.245), v(0.2, 0.07, 0.016), hex(0x33180f), 0.004); }
        m.rounded_box(v(0., 0.6, side * 0.126), v(0.2, 0.07, 0.016), Gloss(SHEET), 0.004);
    }
    m.cylinder(Mat4::from_translation(v(0.49, 0.38, 0.)), [0.035; 2], 0.6, 12, red, true);
    m.cylinder(Mat4::from_translation(v(0.25, 0.805, 0.)), [0.035; 2], 0.03, 12, hex(BLACK), true);
}

/// Lost loads, one of them per debris report: a parcel burst open, a wheel, a
/// broken pallet. All paler than the road, and each easy to tell from afar.
fn debris(m: &mut Mesh, which: usize) {
    let (card, inside, wood) = (hex(0xc39560), hex(0x8f6a40), hex(0xd8b983));
    match which {
        0 => {
            let at = Mat4::from_translation(v(-0.18, 0.2, -0.04));
            m.rounded_box(v(-0.18, 0.2, -0.04), v(0.6, 0.4, 0.46), card, 0.012);
            m.rounded_box(v(-0.18, 0.402, -0.04), v(0.5, 0.006, 0.36), inside, 0.002);
            for (side, open) in [(-1., 0.5), (1., 1.1)] {
                let flap = at * Mat4::from_translation(v(side * 0.3, 0.2, 0.)) * Mat4::from_rotation_z(-side * open);
                m.box_at(flap * Mat4::from_translation(v(side * 0.12, 0., 0.)), v(0.24, 0.01, 0.44), card, 0.);
            }
            m.rounded_box(v(0.36, 0.09, 0.2), v(0.3, 0.18, 0.26), hex(0xe5d3ad), 0.012);
        }
        1 => {
            let flat = Mat4::from_translation(v(0., 0.1, 0.)) * Mat4::from_rotation_x(PI / 2.);
            m.torus(flat, 0.25, 0.1, hex(0x2b2e32));
            m.cylinder(Mat4::from_translation(v(0., 0.12, 0.)), [0.17, 0.19], 0.12, 20, hex(0xb9bec4), true);
            m.cylinder(Mat4::from_translation(v(0., 0.183, 0.)), [0.05; 2], 0.012, 12, hex(BLACK), true);
        }
        _ => {
            for z in [-0.34, 0., 0.34] {
                m.box_at(Mat4::from_translation(v(0., 0.05, z)), v(1.05, 0.1, 0.09), hex(0xb08f5c), 0.);
            }
            for (i, x) in [-0.46, -0.23, 0., 0.27, 0.5].into_iter().enumerate() {
                let askew = [0., 0.03, -0.02, 0.22, -0.5][i];
                m.box_at(Mat4::from_translation(v(x, 0.112, 0.)) * Mat4::from_rotation_y(askew), v(0.14, 0.024, 0.8), wood, 0.);
            }
        }
    }
}

/// A wheelie bin: a body that widens upwards, a sloping lid with its
/// handle, two wheels at the back.
fn bin(m: &mut Mesh) {
    let (body, lid) = (hex(0x34423a), hex(0x2b3830));
    m.loft(Mat4::IDENTITY, &[[0.05, 0., -0.02, 0.21, 0.24], [0.08, 0., -0.02, 0.23, 0.26], [0.9, 0., 0., 0.28, 0.34], [0.9, 0., 0., 0.3, 0.36], [0.94, 0., 0., 0.3, 0.36]], 0.16, 28, body);
    let sloped = Mat4::from_translation(v(0., 0.955, 0.)) * Mat4::from_rotation_x(0.05);
    m.loft(sloped, &[[-0.01, 0., -0.01, 0.31, 0.375], [0.02, 0., -0.01, 0.31, 0.375], [0.045, 0., -0.01, 0.27, 0.33]], 0.2, 28, lid);
    m.limb(v(-0.24, 0.95, 0.4), v(0.24, 0.95, 0.4), 0.016, lid);
    for side in [-1.0f32, 1.0] {
        m.limb(v(side * 0.2, 0.93, 0.34), v(side * 0.2, 0.95, 0.4), 0.014, lid);
        m.cylinder(Mat4::from_translation(v(side * 0.27, 0.1, 0.3)) * Mat4::from_rotation_z(PI / 2.0), [0.1; 2], 0.05, 16, hex(BLACK), true);
    }
    m.limb(v(-0.25, 0.1, 0.3), v(0.25, 0.1, 0.3), 0.014, hex(BLACK));
    m.rounded_box(v(0., 0.62, -0.312), v(0.16, 0.12, 0.01), hex(0xb9bdb6), 0.003);
}

/// A water-filled crash barrel: yellow, ribbed, with a reflective band and
/// a black lid and foot.
fn drum(m: &mut Mesh) {
    let (yellow, black) = (hex(0xd9a514), hex(BLACK));
    let turn = |m: &mut Mesh, points: &[[f32; 2]], ink| m.lathe(Mat4::IDENTITY, &points.iter().map(|&p| Vec2::from(p)).collect::<Vec<_>>(), 28, ink);
    turn(m, &[[0.42, 0.0], [0.42, 0.06], [0.42, 0.06], [0.39, 0.075]], black);
    turn(m, &[[0.39, 0.075], [0.41, 0.25], [0.425, 0.28], [0.425, 0.31], [0.41, 0.34], [0.41, 0.6], [0.425, 0.63], [0.425, 0.66], [0.41, 0.69], [0.39, 0.86]], yellow);
    turn(m, &[[0.41, 0.4], [0.414, 0.4], [0.414, 0.4], [0.414, 0.54], [0.414, 0.54], [0.41, 0.54]], Gloss(SHEET));
    turn(m, &[[0.39, 0.86], [0.43, 0.86], [0.43, 0.86], [0.43, 0.905], [0.415, 0.92], [0.3, 0.935], [0.28, 0.95], [0.0, 0.95]], black);
}

/// A 1 m roadside delineator post: a slightly domed top, a black band and
/// the reflector in it.
fn pole(m: &mut Mesh) {
    let turn = |m: &mut Mesh, points: &[[f32; 2]], ink| m.lathe(Mat4::IDENTITY, &points.iter().map(|&p| Vec2::from(p)).collect::<Vec<_>>(), 14, ink);
    turn(m, &[[0.062, 0.], [0.06, 0.12]], hex(0xb3b3aa));
    turn(m, &[[0.06, 0.12], [0.055, 0.96], [0.045, 0.99], [0., 1.]], hex(WHITE));
    turn(m, &[[0.0585, 0.72], [0.0575, 0.9]], hex(BLACK));
    turn(m, &[[0.0605, 0.78], [0.06, 0.84]], Gloss(SHEET));
}

/// A red and white barrier boom across 3.2 m, its post on the left.
fn arm(m: &mut Mesh) {
    let grey = hex(0x7d858c);
    m.rounded_box(v(-1.75, 0.03, 0.0), v(0.34, 0.06, 0.34), hex(0x4a5056), 0.015);
    m.rounded_box(v(-1.75, 0.53, 0.0), v(0.25, 0.96, 0.25), grey, 0.025);
    m.rounded_box(v(-1.75, 1.03, 0.0), v(0.29, 0.05, 0.29), hex(0x4a5056), 0.02);
    m.rounded_box(v(-1.75, 0.62, 0.127), v(0.17, 0.5, 0.01), hex(0x6c747b), 0.004);
    m.rounded_box(v(-1.6, 0.95, 0.15), v(0.34, 0.14, 0.03), hex(0x4a5056), 0.01);
    for i in 0..8 {
        let ink = if i % 2 == 0 { Gloss(0xb3231f) } else { Gloss(SHEET) };
        m.rounded_box(v(-1.4 + 0.4 * i as f32, 0.95, 0.15), v(0.4, 0.09, 0.045), ink, 0.012);
    }
    m.rounded_box(v(1.61, 0.95, 0.15), v(0.02, 0.1, 0.055), hex(BLACK), 0.008);
}

/// A crash cushion marker: black chevrons on a yellow panel.
fn crush_marker(m: &mut Mesh) {
    for side in [-1.0, 1.0] {
        m.rounded_box(v(side * 0.25, 0.3, -0.02), v(0.05, 0.6, 0.05), Metal(0x8a9296), 0.01);
    }
    m.rounded_box(v(0.0, 0.75, 0.0), v(0.6, 0.9, 0.03), Gloss(0xdfae16), 0.01);
    let front = Mat4::from_translation(v(0.0, 0.0, 0.017));
    for y in [0.48, 0.75, 1.02] {
        polyline(m, front, &[Vec2::new(-0.22, y - 0.12), Vec2::new(0.0, y), Vec2::new(0.22, y - 0.12)], 0.07, hex(BLACK));
    }
}

/// A 3.6 m field gate of galvanised tube: two posts, five rails and a brace.
fn gate(m: &mut Mesh) {
    let metal = Metal(0x8a9296);
    for side in [-1.0, 1.0] {
        m.cylinder(Mat4::from_translation(v(side * 1.8, 0.6, 0.0)), [0.06; 2], 1.2, 14, hex(0x6b6357), true);
        m.limb(v(side * 1.68, 0.22, 0.), v(side * 1.68, 1.12, 0.), 0.024, metal);
        for y in [0.4, 0.95] { m.limb(v(side * 1.82, y, 0.), v(side * 1.66, y, 0.), 0.016, metal); }
    }
    for y in [0.24, 0.42, 0.62, 0.85, 1.1] { m.limb(v(-1.7, y, 0.), v(1.7, y, 0.), 0.021, metal); }
    m.limb(v(-1.66, 0.26, 0.), v(0., 1.09, 0.), 0.016, metal);
    m.limb(v(0., 0.24, 0.), v(0., 1.1, 0.), 0.018, metal);
}

/// A hump 3.6 m across the lane, in yellow and black. The stripes are one
/// surface, so that none shows through another.
fn bump(m: &mut Mesh) {
    const STRIPES: i32 = 8;
    const STEPS: i32 = 12;
    let (half, wide) = (BUMP[0], 3.6 / STRIPES as f32);
    let along: Vec<Vec2> = (0..=STEPS).map(|i| -half + 2. * half * i as f32 / STEPS as f32).map(|z| Vec2::new(z, hump(z))).collect();
    for k in 0..STRIPES {
        let ink = hex(if k % 2 == 0 { 0xf2c318 } else { BLACK });
        let (mut positions, mut normals, mut indices) = (vec![], vec![], vec![]);
        for (i, p) in along.iter().enumerate() {
            let slope = along[(i + 1).min(along.len() - 1)] - along[i.saturating_sub(1)];
            for x in [k, k + 1] {
                positions.push(v(-1.8 + wide * x as f32, p.y, p.x));
                normals.push(v(0., slope.x, -slope.y).normalize());
            }
        }
        for i in 0..STEPS as u32 {
            let a = 2 * i;
            indices.extend([a, a + 2, a + 1, a + 1, a + 2, a + 3]);
        }
        m.add(ink, Mat4::IDENTITY, &positions, &normals, &indices);
    }
    for side in [-1., 1.] {
        let end = Mat4::from_translation(v(side * 1.8, 0., 0.)) * Mat4::from_rotation_y(side * PI / 2.);
        let outline: Vec<Vec2> = along.iter().map(|p| Vec2::new(-side * p.x, p.y)).collect();
        m.polygon(end, &outline, hex(BLACK));
    }
}

/// Static.3 is optional. Accept only complete triples near the template
/// dimensions so malformed or differently ordered fields cannot stretch it.
/// Cones, bins and posts always claim a length of exactly 1 m, and a height
/// of 1.6 times their width: nothing there is measured.
pub fn scale(nominal: Vec3, dimensions: [f32; 3]) -> Vec3 {
    let ratio = Vec3::from_array(dimensions) / nominal;
    if dimensions[2] != 1. && ratio.is_finite() && ratio.min_element() >= 0.5 && ratio.max_element() <= 2. {
        ratio
    } else {
        Vec3::ONE
    }
}

/// Something narrow enough to be a cone, a post or a board, metres.
const MARKER: f32 = 1.3;

/// Stand-ins for what has no name, 1 m each way: a marker and a block. The
/// colour tells nothing, so they have none.
fn nameless(marker: bool) -> Mesh {
    let mut m = Mesh::new();
    let (grey, dark) = (hex(0x8a9197), hex(0x4a5056));
    if marker {
        m.loft(Mat4::IDENTITY, &[[0., 0., 0., 0.5, 0.5], [0.07, 0., 0., 0.48, 0.48]], 0.3, 28, dark);
        m.loft(Mat4::IDENTITY, &[[0.07, 0., 0., 0.32, 0.32], [0.97, 0., 0., 0.26, 0.26], [1., 0., 0., 0.22, 0.22]], 0.5, 28, grey);
        m.loft(Mat4::IDENTITY, &[[0.68, 0., 0., 0.292, 0.292], [0.84, 0., 0., 0.281, 0.281]], 0.5, 28, dark);
    } else {
        m.loft(Mat4::IDENTITY, &[[0., 0., 0., 0.49, 0.49], [0.1, 0., 0., 0.49, 0.49]], 0.15, 28, dark);
        m.loft(Mat4::IDENTITY, &[[0.1, 0., 0., 0.5, 0.5], [0.94, 0., 0., 0.5, 0.5], [1., 0., 0., 0.46, 0.46]], 0.15, 28, grey);
    }
    m
}

/// Where a nameless thing stands, and whether it's a marker.
fn stand_in(t: &Thing) -> (Mat4, bool) {
    let [length, width, height] = t.size;
    let marker = length < MARKER;
    // Returns scatter by half a metre, so how deep a narrow thing is remains
    // unknown: it gets the depth of a post or a board.
    let (length, width) = if marker { (0.4, 0.4) } else { (length, if width < 1. { 0.2 } else { width }) };
    let at = Vec3::new(-t.centre.y as f32, 0., -t.centre.x as f32);
    let turn = Mat4::from_rotation_y(t.axis.to_angle() as f32);
    (Mat4::from_translation(at) * turn * Mat4::from_scale(Vec3::new(width, height, length)), marker)
}

/// How many shapes a kind comes in.
pub fn variants(kind: Obstacle) -> usize {
    if kind == Obstacle::Debris { 3 } else { 1 }
}

/// The illustrative template for a kind: centred on X/Z, standing on Y 0.
pub fn template(kind: Obstacle, variant: usize) -> Mesh {
    let mut m = Mesh::new();
    match kind {
        Obstacle::Cone => cone(&mut m),
        Obstacle::Barrier => barrier(&mut m),
        Obstacle::Debris => debris(&mut m, variant),
        Obstacle::Arm => arm(&mut m),
        Obstacle::CrushMarker => crush_marker(&mut m),
        Obstacle::Gate => gate(&mut m),
        Obstacle::Bump => bump(&mut m),
        Obstacle::Bin => bin(&mut m),
        Obstacle::Drum => drum(&mut m),
        Obstacle::Pole => pole(&mut m),
    }
    m
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub use gpu::Obstacles;

#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod gpu {
    use super::*;
    use crate::analysis::landmark_hold::Held;
    use crate::analysis::loose::Loose;
    use crate::analysis::obstacles::{road_obstacles, MAX_OBSTACLES};
    use crate::log::Log;
    use crate::render::frame::{Frame, SceneLayer, Toggle};
    use crate::render::layers::traffic_mesh::{contact_shadow, matte, set_instances, v3};
    use crate::render::renderer::{ModelId, Renderer};
    use crate::render::uniforms::Instance;
    use glam::DVec2;

    struct Model {
        kind: Obstacle,
        variant: usize,
        id: ModelId,
        size: Vec3,
    }

    /// The obstacle layer.
    pub struct Obstacles {
        models: Option<(Vec<Model>, [ModelId; 2], ModelId)>,
        held: Held,
        loose: Loose,
    }

    impl Default for Obstacles {
        fn default() -> Self {
            Self { models: None, held: Held::new(|k| Obstacle::from_class(k).is_some()), loose: Loose::default() }
        }
    }

    /// Ground it darkens, in shares of its size. What stands on thin feet or
    /// lies flat has its own edges.
    fn shade(kind: Obstacle) -> Option<f32> {
        match kind {
            Obstacle::Arm | Obstacle::Gate | Obstacle::Bump | Obstacle::CrushMarker => None,
            Obstacle::Pole => Some(3.4),
            _ => Some(1.75),
        }
    }

    impl SceneLayer for Obstacles {
        fn name(&self) -> &'static str {
            "obstacles"
        }

        fn observe(&mut self, log: &Log, time: f64, _live: bool) {
            self.loose.at(log, time);
        }

        fn update(&mut self, r: &mut Renderer, f: &Frame) {
            let (models, nameless, shadow) = self.models.get_or_insert_with(|| {
                let up = r.uploader();
                let all = Obstacle::ALL.iter().flat_map(|&kind| (0..variants(kind)).map(move |variant| (kind, variant)));
                let models = all.map(|(kind, variant)| {
                    let mut mesh = template(kind, variant);
                    let size = mesh.stand();
                    Model { kind, variant, id: r.add_model(mesh.upload(&up, matte(0.7), matte(0.7))), size }
                }).collect();
                let nameless = [true, false].map(|marker| r.add_model(nameless(marker).upload(&up, matte(0.7), matte(0.7))));
                (models, nameless, r.add_model(contact_shadow(&up, 0.9)))
            });
            let mut placed: Vec<Vec<Instance>> = models.iter().map(|_| vec![]).collect();
            let (mut unnamed, mut shadows) = ([vec![], vec![]], vec![]);
            if f.layers.has(Toggle::Obstacles) {
                // Held on the ground after the last report, except in Signals only.
                let now = f.pose.as_ref().filter(|_| !f.layers.has(Toggle::SignalsOnly));
                self.held.hindsight = !f.live_edge;
                let mut listed = vec![];
                for (item, presence) in self.held.at(&f.log.landmarks, f.poses, f.time, now).into_iter().take(MAX_OBSTACLES) {
                    let Some(p) = road_obstacles(&[item]).pop() else { continue };
                    let variant = usize::from(p.id) % variants(p.kind);
                    let Some(i) = models.iter().position(|m| m.kind == p.kind && m.variant == variant) else { continue };
                    let presence = if f.live_edge { 1. } else { presence };
                    let at = Mat4::from_translation(v3(p.position())) * Mat4::from_rotation_y(p.yaw as f32)
                        * Mat4::from_scale(scale(models[i].size, p.dimensions));
                    placed[i].push(Instance::new(at).faded(presence));
                    if let Some(reach) = shade(p.kind) {
                        let ground = Mat4::from_scale(Vec3::new(models[i].size.x * reach, 1., models[i].size.z * reach));
                        shadows.push(Instance::new(at * ground).faded(presence));
                    }
                    listed.push(DVec2::new(p.x, p.y));
                }
                // What the car names itself is drawn as that, once.
                for t in now.map_or_else(Vec::new, |now| self.loose.around(f.log, f.time, now)) {
                    if listed.iter().any(|l| t.near(*l, 1.)) { continue; }
                    let (at, marker) = stand_in(&t);
                    unnamed[usize::from(!marker)].push(Instance::new(at));
                    shadows.push(Instance::new(at * Mat4::from_scale(Vec3::new(1.5, 1., 1.5))));
                }
            }
            for (id, instances) in nameless.iter().zip(&unnamed) {
                set_instances(r, *id, instances);
            }
            for (model, instances) in models.iter().zip(&placed) {
                set_instances(r, model.id, instances);
            }
            set_instances(r, *shadow, &shadows);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn incomplete_or_implausible_dimensions_use_template_size() {
        for dims in [[0.; 3], [0.38, 0., 0.38], [0.38, 100., 0.38], [0.38, f32::NAN, 0.38]] {
            assert_eq!(scale(v(0.38, 0.7, 0.38), dims), Vec3::ONE);
        }
        assert_eq!(scale(v(0.62, 1., 0.76), [0.42, 0.61, 1.]), Vec3::ONE);
        assert_eq!(scale(v(0.38, 0.7, 0.38), [0.38, 1.4, 0.38]), Vec3::new(1., 2., 1.));
    }

    #[test]
    fn a_nameless_thing_has_its_measured_size_and_place() {
        use glam::DVec2;
        let bounds = |t: &Thing| {
            let (at, marker) = stand_in(t);
            // The template is a metre each way.
            assert!(nameless(marker).stand().distance(Vec3::ONE) < 0.05);
            let ends = [v(-0.5, 0., -0.5), v(0.5, 1., 0.5)].map(|p| at.transform_point3(p));
            (ends[0].min(ends[1]), ends[0].max(ends[1]))
        };
        // 3 m along the road, 5 m ahead and 2 m to the right.
        let block = Thing { centre: DVec2::new(5., -2.), axis: DVec2::X, size: [3., 1.4, 1.2] };
        let (lo, hi) = bounds(&block);
        assert!(lo.distance(v(1.3, 0., -6.5)) < 0.05 && hi.distance(v(2.7, 1.2, -3.5)) < 0.05, "{lo} {hi}");
        let across = Thing { axis: DVec2::Y, ..block };
        let (lo, hi) = bounds(&across);
        assert!((hi.x - lo.x - 3.).abs() < 0.05 && (hi.z - lo.z - 1.4).abs() < 0.05);
        let (lo, hi) = bounds(&Thing { size: [0.8, 0.6, 1.1], ..block });
        assert!((hi - lo).distance(v(0.4, 1.1, 0.4)) < 0.05);
    }

    #[test]
    fn every_kind_has_a_plausible_size() {
        for (kind, variant) in Obstacle::ALL.into_iter().flat_map(|k| (0..variants(k)).map(move |i| (k, i))) {
            let mut m = template(kind, variant);
            assert!(m.triangles() > 20, "{kind:?}");
            let before = m.triangles();
            let size = m.stand();
            assert_eq!(m.triangles(), before);
            assert!(size.y > 0.05 && size.y < 1.25 && size.x < 3.8 && size.z <= 1., "{kind:?} {variant} {size}");
        }
    }
}
