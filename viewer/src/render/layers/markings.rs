//! Road paint for the marking classes (`analysis::signs::is_marking`):
//! every arrow combination, crosswalk, keep clear, two-way left turn
//! lane, stop line, HOV diamond, railroad crossing, bicycle, merge arrows,
//! STOP and the wheelchair symbol. Shapes and sizes are illustrative.
//! Each mesh lies flat at Y 0 with "ahead" toward −Z (the instance adds
//! the reported heading).
use super::lettering::{polyline, stroke, text};
use super::traffic_mesh::{hex, Ink, Mesh};
use crate::analysis::signs::{is_marking, ARROW_SIZE, BICYCLE};
use glam::{Mat4, Vec2, Vec3};
use std::f32::consts::PI;

/// Every class with a paint mesh.
pub fn marking_classes() -> impl Iterator<Item = u8> {
    (0..=101).filter(|&k| is_marking(k))
}

/// The colour of road paint is up to the instance or the material.
pub const INK: u32 = 0xe5e3d9;

/// signs.ts's arrow paths in canvas pixels (256 × 512, the head toward
/// the top = ahead): the straight arrow and the bent right arm.
const STRAIGHT: [[f32; 2]; 7] = [[111.0, 493.0], [111.0, 186.0], [62.0, 186.0], [128.0, 16.0], [194.0, 186.0], [145.0, 186.0], [145.0, 493.0]];
const TURN: [[f32; 2]; 11] = [
    [111.0, 493.0],
    [111.0, 333.0],
    [154.0, 240.0],
    [175.0, 240.0],
    [175.0, 177.0],
    [253.0, 259.0],
    [175.0, 343.0],
    [175.0, 282.0],
    [168.0, 282.0],
    [145.0, 344.0],
    [145.0, 493.0],
];

/// The left U-turn arm in canvas pixels: up the shaft, over a half
/// circle and down to a head pointing back.
fn uturn() -> Vec<[f32; 2]> {
    let (cx, cy, outer, inner) = (88.0f32, 230.0f32, 57.0f32, 23.0f32);
    let arc = |r: f32, from: f32, to: f32| (0..=12).map(move |i| {
        let a = from + (to - from) * i as f32 / 12.0;
        [cx + r * a.cos(), cy - r * a.sin()]
    });
    let mut p = vec![[145.0, 493.0]];
    p.extend(arc(outer, 0.0, PI));
    p.extend([[31.0, 320.0], [12.0, 320.0], [48.0, 400.0], [84.0, 320.0], [65.0, 320.0]]);
    p.extend(arc(inner, PI, 0.0));
    p.push([111.0, 493.0]);
    p
}

/// Arrow components: forward, left, right, U-turn (to the left; to the
/// right only for 54).
fn arrow_parts(kind: u8) -> Option<[bool; 4]> {
    Some(match kind {
        46 => [false, true, false, false],
        47 => [false, false, true, false],
        48 => [false, true, true, false],
        49 => [true, false, false, false],
        50 => [true, true, false, false],
        51 => [true, false, true, false],
        52 => [true, true, true, false],
        53 | 54 => [false, kind == 53, kind == 54, true],
        55 => [false, true, true, true],
        56 => [true, false, false, true],
        57 => [true, true, false, true],
        58 => [true, false, true, true],
        59 => [true, true, true, true],
        60 => [false, false, false, true],
        _ => return None,
    })
}

/// An arrow class (46–60) on the 1.8 × 4.35 m plane, flat at Y 0.
pub fn arrow(kind: u8) -> Mesh {
    let mut m = Mesh::new();
    paint_arrow(&mut m, Mat4::IDENTITY, kind);
    m
}

/// Paints an arrow class into `m`, placed by `base` (applied to the flat
/// arrow).
fn paint_arrow(m: &mut Mesh, base: Mat4, kind: u8) {
    let Some([forward, left, right, u]) = arrow_parts(kind) else { return };
    let (w, l) = (ARROW_SIZE[0] as f32, ARROW_SIZE[1] as f32);
    let flat = base * Mat4::from_rotation_x(-PI / 2.0);
    let ink = Ink::Paint;
    // A lone turn arm is shifted onto the centre line.
    let alone = !forward && !u && (left != right);
    let shift = if alone { [-47.0, -80.0] } else { [0.0; 2] };
    let mut paint = |points: &[[f32; 2]], shift: [f32; 2], mirror: bool| {
        let plane: Vec<Vec2> = points
            .iter()
            .map(|p| {
                let x = p[0] + shift[0];
                let x = if mirror { 256.0 - x } else { x };
                Vec2::new((x / 256.0 - 0.5) * w, (0.5 - (p[1] + shift[1]) / 512.0) * l)
            })
            .collect();
        m.polygon(flat, &plane, ink);
    };
    if forward {
        paint(&STRAIGHT, [0.0; 2], false);
    }
    if right {
        paint(&TURN, shift, false);
    }
    if left {
        paint(&TURN, shift, true);
    }
    if u {
        paint(&uturn(), [0.0; 2], kind == 54);
    }
}

/// A closed outline through `points`.
fn outline(m: &mut Mesh, at: Mat4, points: &[Vec2], width: f32, ink: Ink) {
    let mut closed = points.to_vec();
    closed.push(points[0]);
    polyline(m, at, &closed, width, ink);
}

/// A rectangle centred at `c`, `size` across and along.
fn bar(m: &mut Mesh, at: Mat4, c: Vec2, size: Vec2, ink: Ink) {
    let h = size / 2.0;
    m.polygon(at, &[c - h, Vec2::new(c.x + h.x, c.y - h.y), c + h, Vec2::new(c.x - h.x, c.y + h.y)], ink);
}

/// A shaft through `points` ending in a head that points along its last
/// segment.
fn bent_arrow(m: &mut Mesh, at: Mat4, points: &[Vec2], width: f32, head: Vec2, ink: Ink) {
    polyline(m, at, points, width, ink);
    let (a, b) = (points[points.len() - 2], points[points.len() - 1]);
    let d = (b - a).normalize_or(Vec2::Y);
    let side = d.perp() * head.x / 2.0;
    m.polygon(at, &[b - side, b + d * head.y, b + side], ink);
}

/// A bicycle in side view, 1.7 m long and 1.2 m high around the origin.
pub fn bicycle(m: &mut Mesh, at: Mat4, ink: Ink) {
    let v = Vec2::new;
    for x in [-0.5f32, 0.5] {
        m.ring(at * Mat4::from_translation(Vec3::new(x, -0.4, 0.0)), 0.28, 0.34, 24, ink);
    }
    polyline(m, at, &[v(-0.5, -0.4), v(-0.1, 0.15), v(0.35, 0.15), v(0.5, -0.4)], 0.07, ink);
    polyline(m, at, &[v(-0.1, 0.15), v(0.05, -0.4), v(-0.5, -0.4)], 0.07, ink);
    polyline(m, at, &[v(-0.22, 0.3), v(0.0, 0.3)], 0.07, ink);
    polyline(m, at, &[v(0.3, 0.15), v(0.36, 0.42), v(0.48, 0.42)], 0.07, ink);
}

/// The paint for any marking class, flat at Y 0.
pub fn marking(kind: u8) -> Mesh {
    if arrow_parts(kind).is_some() {
        return arrow(kind);
    }
    let mut m = Mesh::new();
    // Draw in the XY plane (Y = ahead), then lay it flat.
    let at = Mat4::from_rotation_x(-PI / 2.0);
    let ink = Ink::Paint;
    let v = Vec2::new;
    match kind {
        // UNKNOWN: a thin outline where an unclassified marking was seen.
        0 => outline(&mut m, at, &[v(-0.3, -0.6), v(0.3, -0.6), v(0.3, 0.6), v(-0.3, 0.6)], 0.06, hex(0xb9b7ad)),
        // Zebra bars along the lane.
        29 => {
            for i in 0..5 {
                bar(&mut m, at, v(-1.8 + 0.9 * i as f32, 0.0), v(0.45, 3.0), ink);
            }
        }
        30 | 31 => {
            let size = v(0.55, 2.0);
            text(&mut m, at * Mat4::from_translation(Vec3::new(0.0, -1.4, 0.0)), "KEEP", size, 0.15, 0.12, ink);
            text(&mut m, at * Mat4::from_translation(Vec3::new(0.0, 1.4, 0.0)), "CLEAR", size, 0.15, 0.12, ink);
        }
        // Two-way left turn lane: opposing left arrows.
        32 => {
            let half = Mat4::from_scale(Vec3::splat(0.7));
            for (dz, turn) in [(2.2f32, 0.0f32), (-2.2, PI)] {
                paint_arrow(&mut m, Mat4::from_rotation_y(turn) * Mat4::from_translation(Vec3::new(0.0, 0.0, dz)) * half, 46);
            }
        }
        43 => bar(&mut m, at, v(0.0, 0.0), v(3.5, 0.4), ink),
        61 => outline(&mut m, at, &[v(0.0, -1.8), v(0.45, 0.0), v(0.0, 1.8), v(-0.45, 0.0)], 0.15, ink),
        // Railroad: X between two Rs.
        62 => {
            stroke(&mut m, at, v(-0.9, -2.4), v(0.9, 2.4), 0.25, ink);
            stroke(&mut m, at, v(0.9, -2.4), v(-0.9, 2.4), 0.25, ink);
            for x in [-1.5, 1.5] {
                text(&mut m, at * Mat4::from_translation(Vec3::new(x, 0.0, 0.0)), "R", v(0.6, 2.0), 0.0, 0.14, ink);
            }
        }
        // Stretched along the lane.
        BICYCLE => bicycle(&mut m, at * Mat4::from_scale(Vec3::new(1.0, 2.0, 1.0)), ink),
        // Lane-drop arrows bending toward the merge side.
        64 | 65 => {
            let s = if kind == 64 { 1.0 } else { -1.0 };
            bent_arrow(&mut m, at, &[v(0.35 * s, -2.0), v(0.35 * s, -0.6), v(-0.25 * s, 0.8)], 0.18, v(0.75, 0.9), ink);
        }
        66 => text(&mut m, at, "STOP", v(0.6, 2.4), 0.15, 0.12, ink),
        // Wheelchair symbol in a square.
        67 => {
            let at = at * Mat4::from_scale(Vec3::splat(1.5));
            outline(&mut m, at, &[v(-0.7, -0.7), v(0.7, -0.7), v(0.7, 0.7), v(-0.7, 0.7)], 0.05, ink);
            m.disc(at * Mat4::from_translation(Vec3::new(0.0, 0.48, 0.0)), 0.09, 16, ink);
            polyline(&mut m, at, &[v(-0.05, 0.32), v(-0.05, -0.05), v(0.3, -0.05), v(0.42, -0.45)], 0.07, ink);
            polyline(&mut m, at, &[v(-0.05, 0.2), v(0.22, 0.2)], 0.06, ink);
            m.ring(at * Mat4::from_translation(Vec3::new(-0.12, -0.22, 0.0)), 0.26, 0.31, 28, ink);
        }
        _ => {}
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_marking_class_has_flat_paint_on_the_road() {
        for kind in marking_classes() {
            let mut m = marking(kind);
            assert!(m.triangles() >= 2, "{kind}");
            let size = m.stand();
            assert!(size.y < 1e-3, "{kind} {size}");
            assert!(size.x > 0.4 && size.x < 4.5 && size.z > 0.3 && size.z < 9.0, "{kind} {size}");
        }
    }

    #[test]
    fn combines_arrow_parts() {
        let tris = |k| arrow(k).triangles();
        assert_eq!(tris(52), tris(50) + tris(51) - tris(49));
        assert!(tris(59) > tris(52) && tris(60) > 0);
    }
}
