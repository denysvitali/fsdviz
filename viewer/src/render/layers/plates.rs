//! Procedural faces for the sign classes without a speed value
//! (`analysis::signs::is_plate`): stop, yield, pedestrian crossing,
//! generic sign, inactive stop, roundabout and the zone start/end plates.
//! Designs are generic illustrations, not any one country's. Each mesh is
//! centred on the face (facing +Z) with a grey back; the post is shared
//! with the speed signs.
use super::lettering::{polyline, text};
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

/// A zone plate: start (even class) or end (odd, struck through).
fn zone(kind: u8) -> Mesh {
    let (plate, border) = match kind {
        88 | 89 => (0xf2c318, BLACK),
        90 | 91 => (0x1e7b45, WHITE),
        94 | 95 => (WHITE, BLACK),
        98 | 99 => (0xc9dd34, BLACK),
        _ => (BLUE, WHITE),
    };
    let mut f = Face::new(&rect(0.7, 0.45), hex(border));
    f.fill(&rect(0.65, 0.4), hex(plate));
    if kind % 2 == 1 {
        let at = f.next();
        polyline(&mut f.m, at, &[Vec2::new(-0.3, -0.17), Vec2::new(0.3, 0.17)], 0.05, hex(0x3a3d42));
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
            let ink = hex(BLACK);
            f.m.disc(at * Mat4::from_translation(Vec3::new(0.0, 0.07, 0.0)), 0.028, 12, ink);
            polyline(&mut f.m, at, &[v(0.0, 0.03), v(-0.01, -0.06)], 0.025, ink);
            polyline(&mut f.m, at, &[v(-0.06, -0.14), v(-0.01, -0.06), v(0.04, -0.14)], 0.022, ink);
            polyline(&mut f.m, at, &[v(-0.05, -0.03), v(0.0, 0.01), v(0.05, -0.02)], 0.02, ink);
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
        // Generic sign (35): a white plate with a grey border.
        _ => {
            let mut f = Face::new(&rect(0.6, 0.45), hex(0x5a6068));
            f.fill(&rect(0.56, 0.41), hex(WHITE));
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
