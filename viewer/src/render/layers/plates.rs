//! Procedural faces for the sign classes without a speed value
//! (`analysis::signs::is_plate`): stop, yield, pedestrian crossing,
//! generic sign, inactive stop, roundabout and the zone start/end plates.
//! Designs are generic illustrations, not any one country's. None is blank:
//! a plate shows what its class means, or that nobody read it. Each mesh is
//! centred on the face (facing +Z) with a grey back; the post is shared
//! with the speed signs.
use super::lettering::{polyline, text};
use super::markings::bicycle;
use super::traffic_mesh::{hex, Ink, Mesh};
use crate::analysis::signs::is_plate;
use glam::{Mat4, Vec2, Vec3};
use std::f32::consts::{FRAC_PI_2, PI, TAU};

const WHITE: u32 = 0xf1f2ee;
const BLACK: u32 = 0x16181b;
const RED: u32 = 0xb3121b;
const BLUE: u32 = 0x1f4fa0;
const BACK: u32 = 0x8d949b;

/// Every class with a plate mesh.
pub fn plate_classes() -> impl Iterator<Item = u8> {
    (0..=101).filter(|&k| is_plate(k))
}

/// `n` corners on radius `r`, the first at angle `start`.
fn regular(n: usize, r: f32, start: f32) -> Vec<Vec2> {
    (0..n).map(|i| Vec2::from_angle(start + TAU * i as f32 / n as f32) * r).collect()
}

fn rect(w: f32, h: f32) -> Vec<Vec2> {
    let (x, y) = (w / 2.0, h / 2.0);
    vec![Vec2::new(-x, -y), Vec2::new(x, -y), Vec2::new(x, y), Vec2::new(-x, y)]
}

/// Builds one face: layers stack 4 mm apart toward the viewer.
struct Face {
    m: Mesh,
    layer: f32,
}

impl Face {
    /// The outline as the first layer, with the grey back 1.5 cm behind.
    fn new(outline: &[Vec2], ink: Ink) -> Face {
        let mut m = Mesh::new();
        m.polygon(Mat4::from_translation(Vec3::Z * -0.015) * Mat4::from_rotation_y(PI), outline, hex(BACK));
        m.polygon(Mat4::IDENTITY, outline, ink);
        Face { m, layer: 0.0 }
    }
    fn next(&mut self) -> Mat4 {
        self.layer += 0.004;
        Mat4::from_translation(Vec3::Z * self.layer)
    }
    fn fill(&mut self, points: &[Vec2], ink: Ink) {
        let at = self.next();
        self.m.polygon(at, points, ink);
    }
}

/// An octagonal stop sign in `color`.
fn stop(color: u32) -> Mesh {
    let start = PI / 8.0;
    let mut f = Face::new(&regular(8, 0.4, start), hex(WHITE));
    f.fill(&regular(8, 0.37, start), hex(color));
    let at = f.next();
    text(&mut f.m, at, "STOP", Vec2::new(0.105, 0.2), 0.025, 0.035, hex(WHITE));
    f.m
}

/// Someone walking to the left, `height` metres tall, their feet at `foot`.
fn walker(m: &mut Mesh, at: Mat4, foot: Vec2, height: f32, ink: Ink) {
    let at = at * Mat4::from_translation(foot.extend(0.0)) * Mat4::from_scale(Vec3::new(height, height, 1.0));
    let mut limb = |points: &[[f32; 2]], width: f32| {
        polyline(m, at, &points.iter().map(|&p| p.into()).collect::<Vec<_>>(), width, ink);
    };
    limb(&[[0.0, 0.72], [0.02, 0.48]], 0.2);
    limb(&[[0.0, 0.46], [-0.13, 0.26], [-0.17, 0.05]], 0.11);
    limb(&[[0.04, 0.46], [0.1, 0.25], [0.24, 0.07]], 0.11);
    limb(&[[-0.03, 0.73], [-0.18, 0.56], [-0.26, 0.6]], 0.075);
    limb(&[[0.05, 0.73], [0.18, 0.58], [0.19, 0.44]], 0.075);
    m.disc(at * Mat4::from_translation(Vec3::new(-0.02, 0.92, 0.0)), 0.09, 16, ink);
}

/// What a zone is, on its plate of 65 × 45 cm.
fn pictogram(f: &mut Face, zone: u8, ink: Ink, plate: Ink) {
    let v = Vec2::new;
    let block = |[left, bottom, right, top]: [f32; 4]| [v(left, bottom), v(right, bottom), v(right, top), v(left, top)];
    let at = f.next();
    let m = &mut f.m;
    match zone {
        // City limit: its skyline.
        88 => {
            for tower in [[-0.27, 0.0, -0.2], [-0.19, 0.07, -0.11], [-0.02, 0.0, 0.07], [0.08, 0.09, 0.15], [0.16, -0.03, 0.27]] {
                m.polygon(at, &block([tower[0], -0.15, tower[2], tower[1]]), ink);
            }
            m.polygon(at, &[v(-0.1, -0.15), v(-0.03, -0.15), v(-0.03, 0.05), v(-0.065, 0.17), v(-0.1, 0.05)], ink);
        }
        // Expressway: a car from the front.
        90 => {
            m.polygon(at, &block([-0.17, -0.09, 0.17, 0.03]), ink);
            m.polygon(at, &[v(-0.15, 0.03), v(0.15, 0.03), v(0.1, 0.15), v(-0.1, 0.15)], ink);
            for x in [-0.125, 0.125] { m.polygon(at, &block([x - 0.035, -0.15, x + 0.035, -0.09]), ink); }
            let at = f.next();
            f.m.polygon(at, &[v(-0.11, 0.04), v(0.11, 0.04), v(0.078, 0.122), v(-0.078, 0.122)], plate);
            for x in [-0.115, 0.115] { f.m.disc(at * Mat4::from_translation(Vec3::new(x, -0.025, 0.0)), 0.024, 12, plate); }
        }
        // Motorway: two carriageways under a bridge.
        92 => {
            for side in [-1.0, 1.0] {
                m.polygon(at, &[[0.025, -0.17], [0.2, -0.17], [0.06, 0.17], [0.012, 0.17]].map(|[x, y]| v(x * side, y)), ink);
            }
            let at = f.next();
            f.m.polygon(at, &block([-0.2, 0.01, 0.2, 0.1]), plate);
            f.fill(&block([-0.2, 0.03, 0.2, 0.08]), ink);
        }
        // Living street: a home, someone walking and a child with a ball.
        94 => {
            m.polygon(at, &[v(-0.28, -0.15), v(-0.1, -0.15), v(-0.1, 0.03), v(-0.19, 0.15), v(-0.28, 0.03)], ink);
            walker(m, at, v(0.02, -0.15), 0.3, ink);
            walker(m, at, v(0.19, -0.15), 0.2, ink);
            m.disc(at * Mat4::from_translation(Vec3::new(0.27, -0.125, 0.0)), 0.026, 14, ink);
        }
        96 => bicycle(m, at * Mat4::from_translation(Vec3::Y * 0.04) * Mat4::from_scale(Vec3::new(0.27, 0.27, 1.0)), ink),
        // School zone: two children.
        98 => for (x, height) in [(-0.1, 0.31), (0.1, 0.26)] { walker(m, at, v(x, -0.15), height, ink); },
        // Pedestrian street: with a child by the hand.
        _ => for (x, height) in [(-0.05, 0.32), (0.09, 0.21)] { walker(m, at, v(x, -0.15), height, ink); },
    }
}

/// A zone plate: start (even class) or end (odd, struck through).
fn zone(kind: u8) -> Mesh {
    let (plate, ink) = match kind {
        88 | 89 => (0xf2c318, BLACK),
        90 | 91 => (0x1e7b45, WHITE),
        98 | 99 => (0xc9dd34, BLACK),
        _ => (BLUE, WHITE),
    };
    let mut f = Face::new(&rect(0.7, 0.5), hex(ink));
    f.fill(&rect(0.66, 0.46), hex(plate));
    pictogram(&mut f, kind & !1, hex(ink), hex(plate));
    if kind % 2 == 1 {
        let ends = [Vec2::new(-0.3, -0.2), Vec2::new(0.3, 0.2)];
        for (width, color) in [(0.075, plate), (0.045, RED)] {
            let at = f.next();
            polyline(&mut f.m, at, &ends, width, hex(color));
        }
    }
    f.m
}

/// The face for a plate class.
pub fn plate(kind: u8) -> Mesh {
    let v = Vec2::new;
    match kind {
        1 => stop(RED),
        44 => stop(0x7a7f86),
        // Yield: a red-bordered triangle pointing down.
        28 => {
            let mut f = Face::new(&regular(3, 0.5, -FRAC_PI_2), hex(RED));
            f.fill(&regular(3, 0.3, -FRAC_PI_2), hex(WHITE));
            f.m
        }
        // Pedestrian crossing: a walker in a white triangle on blue.
        33 => {
            let mut f = Face::new(&rect(0.6, 0.6), hex(BLUE));
            f.fill(&regular(3, 0.27, FRAC_PI_2), hex(WHITE));
            let at = f.next();
            walker(&mut f.m, at, v(0.0, -0.12), 0.25, hex(BLACK));
            f.m
        }
        // Roundabout: three arrows chasing round a ring on blue.
        69 => {
            let mut f = Face::new(&regular(32, 0.38, 0.0), hex(BLUE));
            let at = f.next();
            f.m.ring(at, 0.12, 0.17, 32, hex(WHITE));
            let at = f.next();
            for a in [FRAC_PI_2, FRAC_PI_2 + TAU / 3.0, FRAC_PI_2 + 2.0 * TAU / 3.0] {
                let (p, d) = (Vec2::from_angle(a) * 0.145, Vec2::from_angle(a + FRAC_PI_2));
                let side = Vec2::from_angle(a) * 0.07;
                f.m.polygon(at, &[p - side, p + d * 0.09, p + side], hex(WHITE));
            }
            f.m
        }
        88..=101 => zone(kind),
        // Generic sign (35): what it says isn't reported, only that it does.
        _ => {
            let mut f = Face::new(&rect(0.6, 0.45), hex(0x5a6068));
            f.fill(&rect(0.56, 0.41), hex(WHITE));
            let at = f.next();
            for (y, half) in [(0.1, 0.2), (0.0, 0.16), (-0.1, 0.19)] {
                polyline(&mut f.m, at, &[v(-half, y), v(half, y)], 0.035, hex(0x7d848c));
            }
            f.m
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_plate_is_a_thin_face_of_sign_size() {
        for kind in plate_classes() {
            let mut m = plate(kind);
            assert!(m.triangles() >= 3, "{kind}");
            let size = m.stand();
            assert!(size.x > 0.4 && size.x < 0.9 && size.y > 0.4 && size.y < 0.9 && size.z < 0.04, "{kind} {size}");
        }
    }
}
