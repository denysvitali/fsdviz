//! Road obstacles from Objects field 1 (`analysis::obstacles`). Positions
//! and headings come from the log; the shapes are illustrative stand-ins,
//! one instanced procedural model per kind, standing on the road plane
//! and facing +Z at heading 0. Cones, bins and posts are reported without
//! a heading, so their shapes stay close to round.
use super::lettering::polyline;
use super::traffic_mesh::{hex, Mesh};
use crate::analysis::obstacles::Obstacle;
use glam::{Mat4, Vec2, Vec3};
use std::f32::consts::PI;

const WHITE: u32 = 0xeceee9;
const BLACK: u32 = 0x1d1f22;

fn v(x: f32, y: f32, z: f32) -> Vec3 {
    Vec3::new(x, y, z)
}

/// A 70 cm traffic cone: black square foot, orange body, two white bands.
fn cone(m: &mut Mesh) {
    let (foot, top, r0, r1) = (0.035, 0.7, 0.14, 0.025);
    let radius = |y: f32| r0 + (r1 - r0) * (y - foot) / (top - foot);
    m.rounded_box(v(0.0, foot / 2.0, 0.0), v(0.38, foot, 0.38), hex(BLACK), 0.01);
    m.lathe(Mat4::IDENTITY, &[Vec2::new(r0, foot), Vec2::new(r1, top), Vec2::new(0.0, top)], 24, hex(0xf2581b));
    for (lo, hi) in [(0.3, 0.42), (0.5, 0.57)] {
        let at = Mat4::from_translation(Vec3::Y * (lo + hi) / 2.0);
        m.cylinder(at, [radius(hi) + 0.004, radius(lo) + 0.004], hi - lo, 24, hex(WHITE), false);
    }
}

/// A water-filled plastic barrier block with a white top stripe.
fn barrier(m: &mut Mesh) {
    m.rounded_box(v(0.0, 0.4, 0.0), v(1.0, 0.8, 0.5), hex(0xd8371f), 0.06);
    m.rounded_box(v(0.0, 0.62, 0.0), v(1.01, 0.14, 0.51), hex(WHITE), 0.03);
}

/// A lost load: a cardboard box, a tyre and two planks, all paler than the
/// road.
fn debris(m: &mut Mesh) {
    let (card, wood) = (hex(0xb98a55), hex(0xd8b983));
    m.rounded_box(v(-0.22, 0.16, -0.08), v(0.42, 0.32, 0.34), card, 0.015);
    m.rounded_box(v(-0.22, 0.322, -0.08), v(0.07, 0.006, 0.342), hex(0xe5d3ad), 0.002);
    m.torus(Mat4::from_translation(v(0.28, 0.08, -0.05)) * Mat4::from_rotation_x(PI / 2.0), 0.2, 0.075, hex(0x33363a));
    for (a, b) in [(v(-0.5, 0.03, 0.2), v(0.42, 0.03, 0.3)), (v(-0.3, 0.09, 0.32), v(0.5, 0.17, 0.02))] {
        m.limb(a, b, 0.03, wood);
    }
}

/// A wheelie bin: dark body, lid, two wheels at the back.
fn bin(m: &mut Mesh) {
    let body = hex(0x3b4a40);
    m.rounded_box(v(0.0, 0.5, 0.0), v(0.58, 0.9, 0.7), body, 0.04);
    m.rounded_box(v(0.0, 0.97, 0.0), v(0.62, 0.05, 0.76), body, 0.02);
    for side in [-1.0, 1.0] {
        m.cylinder(Mat4::from_translation(v(side * 0.27, 0.1, 0.3)) * Mat4::from_rotation_z(PI / 2.0), [0.1; 2], 0.06, 12, hex(BLACK), true);
    }
}

/// A water-filled crash barrel: yellow, with a black lid and foot.
fn drum(m: &mut Mesh) {
    let (yellow, black) = (hex(0xf0bd18), hex(BLACK));
    m.lathe(Mat4::IDENTITY, &[Vec2::new(0.42, 0.0), Vec2::new(0.42, 0.06), Vec2::new(0.4, 0.08)], 24, black);
    m.lathe(Mat4::IDENTITY, &[Vec2::new(0.39, 0.08), Vec2::new(0.43, 0.32), Vec2::new(0.39, 0.36), Vec2::new(0.43, 0.6), Vec2::new(0.39, 0.84)], 24, yellow);
    m.lathe(Mat4::IDENTITY, &[Vec2::new(0.43, 0.84), Vec2::new(0.43, 0.9), Vec2::new(0.3, 0.95), Vec2::new(0.0, 0.95)], 24, black);
    m.cylinder(Mat4::from_translation(Vec3::Y * 0.46), [0.418; 2], 0.12, 24, hex(WHITE), false);
}

/// A 1 m roadside delineator post with a black band.
fn pole(m: &mut Mesh) {
    m.cylinder(Mat4::from_translation(Vec3::Y * 0.5), [0.055, 0.06], 1.0, 12, hex(WHITE), true);
    m.cylinder(Mat4::from_translation(Vec3::Y * 0.82), [0.058; 2], 0.16, 12, hex(BLACK), false);
}

/// A red and white barrier boom across 3.2 m, its post on the left.
fn arm(m: &mut Mesh) {
    m.rounded_box(v(-1.75, 0.5, 0.0), v(0.25, 1.0, 0.25), hex(0x7d858c), 0.02);
    for i in 0..8 {
        let ink = hex(if i % 2 == 0 { 0xc81e24 } else { WHITE });
        let at = Mat4::from_translation(v(-1.4 + 0.4 * i as f32, 0.95, 0.0)) * Mat4::from_rotation_z(PI / 2.0);
        m.cylinder(at, [0.05; 2], 0.4, 10, ink, i == 7);
    }
}

/// A crash cushion marker: black chevrons on a yellow panel.
fn crush_marker(m: &mut Mesh) {
    for side in [-1.0, 1.0] {
        m.rounded_box(v(side * 0.25, 0.3, -0.02), v(0.05, 0.6, 0.05), hex(0x7d858c), 0.01);
    }
    m.rounded_box(v(0.0, 0.75, 0.0), v(0.6, 0.9, 0.03), hex(0xf2c318), 0.01);
    let front = Mat4::from_translation(v(0.0, 0.0, 0.017));
    for y in [0.48, 0.75, 1.02] {
        polyline(m, front, &[Vec2::new(-0.22, y - 0.12), Vec2::new(0.0, y), Vec2::new(0.22, y - 0.12)], 0.07, hex(BLACK));
    }
}

/// A 3.6 m field gate: two posts and three rails.
fn gate(m: &mut Mesh) {
    let metal = hex(0x6b7a72);
    for side in [-1.0, 1.0] {
        m.cylinder(Mat4::from_translation(v(side * 1.8, 0.6, 0.0)), [0.06; 2], 1.2, 12, metal, true);
    }
    for y in [0.4, 0.75, 1.1] {
        m.cylinder(Mat4::from_translation(v(0.0, y, 0.0)) * Mat4::from_rotation_z(PI / 2.0), [0.03; 2], 3.6, 8, metal, true);
    }
}

/// A 3.6 m hump across the lane with yellow stripes.
fn bump(m: &mut Mesh) {
    m.rounded_box(v(0.0, 0.035, 0.0), v(3.6, 0.07, 0.45), hex(BLACK), 0.03);
    for i in 0..6 {
        m.rounded_box(v(-1.5 + 0.6 * i as f32, 0.037, 0.0), v(0.3, 0.071, 0.452), hex(0xf2c318), 0.03);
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

/// The illustrative template for a kind: centred on X/Z, standing on Y 0.
pub fn template(kind: Obstacle) -> Mesh {
    let mut m = Mesh::new();
    match kind {
        Obstacle::Cone => cone(&mut m),
        Obstacle::Barrier => barrier(&mut m),
        Obstacle::Debris => debris(&mut m),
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
    use crate::analysis::obstacles::road_obstacles;
    use crate::render::frame::{Frame, SceneLayer, Toggle};
    use crate::render::layers::traffic_mesh::{matte, set_instances, v3};
    use crate::render::renderer::{ModelId, Renderer};
    use crate::render::uniforms::Instance;

    /// The obstacle layer.
    pub struct Obstacles {
        models: Option<Vec<(Obstacle, ModelId, Vec3)>>,
        held: Held,
    }

    impl Default for Obstacles {
        fn default() -> Self {
            Self { models: None, held: Held::new(|k| Obstacle::from_class(k).is_some()) }
        }
    }

    impl SceneLayer for Obstacles {
        fn name(&self) -> &'static str {
            "obstacles"
        }

        fn update(&mut self, r: &mut Renderer, f: &Frame) {
            let models = self.models.get_or_insert_with(|| {
                let up = r.uploader();
                Obstacle::ALL.iter().map(|&k| {
                    let mut mesh = template(k);
                    let size = mesh.stand();
                    (k, r.add_model(mesh.upload(&up, matte(0.7), matte(0.7))), size)
                }).collect()
            });
            let placed = if f.layers.has(Toggle::Obstacles) {
                // Held on the ground after the last report, except in Signals only.
                let now = f.pose.as_ref().filter(|_| !f.layers.has(Toggle::SignalsOnly));
                road_obstacles(&self.held.at(&f.log.landmarks, f.poses, f.time, now))
            } else {
                vec![]
            };
            for &(kind, id, size) in models.iter() {
                let mine: Vec<Instance> = placed.iter().filter(|p| p.kind == kind).map(|p| {
                    let pose = Mat4::from_translation(v3(p.position())) * Mat4::from_rotation_y(p.yaw as f32);
                    Instance::new(pose * Mat4::from_scale(scale(size, p.dimensions)))
                }).collect();
                set_instances(r, id, &mine);
            }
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
    fn every_kind_has_a_plausible_size() {
        for kind in Obstacle::ALL {
            let mut m = template(kind);
            assert!(m.triangles() > 20, "{kind:?}");
            let before = m.triangles();
            let size = m.stand();
            assert_eq!(m.triangles(), before);
            assert!(size.y > 0.05 && size.y < 1.25 && size.x < 3.8 && size.z < 0.9, "{kind:?} {size}");
        }
    }
}
