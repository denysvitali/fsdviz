//! Procedural road users: two-wheelers, a neutral block, and the classes a
//! truck or a walker would misrepresent. The traffic pack has no scene for
//! them, so these stand-ins share the pedestrian palette: only the jacket
//! (or the bodywork) takes the track colour. Each type is a body (palette +
//! paint part). Two-wheelers have one wheel centred on its hub too, drawn
//! once per axle with the spin in the instance matrix. Metres, Z toward the
//! rear like the firmware templates.
use super::traffic_mesh::{hex, Ink, Mesh, PAINT};
use crate::analysis::traffic_body::{shape, Shape};
use crate::log::model::Track;
use glam::{Mat4, Vec3};
use std::f32::consts::{PI, TAU};

pub const SKIN: u32 = 0xb78668;
pub const TROUSERS: u32 = 0x34455a;
pub const SHOES: u32 = 0x202026;
const HELMET: u32 = 0x2a2f36;

/// Which procedural template.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rider {
    Bicycle,
    Motorcycle,
    /// Unclassified tracks and cuboids.
    Block,
    Animal,
    /// Golf carts.
    Cart,
    ThreeWheeler,
    Trailer,
    Tram,
    Train,
    Scooter,
    Skateboard,
    Wheelchair,
    Stroller,
}

impl Rider {
    pub const ALL: [Rider; 13] = [
        Rider::Bicycle, Rider::Motorcycle, Rider::Block, Rider::Animal, Rider::Cart, Rider::ThreeWheeler,
        Rider::Trailer, Rider::Tram, Rider::Train, Rider::Scooter, Rider::Skateboard, Rider::Wheelchair, Rider::Stroller,
    ];

    /// The classes (`ape::OBJECTS`) drawn from here although their
    /// [`Shape`], which decides how they behave, has a model of its own.
    pub fn special(t: &Track) -> Option<Rider> {
        Some(match t.kind {
            21 => Rider::Cart,
            22 => Rider::Trailer,
            23 => Rider::Train,
            26 => Rider::Tram,
            27 => Rider::ThreeWheeler,
            28 if shape(t) == Shape::Pedestrian => Rider::Scooter,
            29 => Rider::Skateboard,
            30 => Rider::Wheelchair,
            31 => Rider::Stroller,
            _ => return None,
        })
    }

    /// What stands in for a track without a model.
    pub fn of(t: &Track) -> Rider {
        Rider::special(t).unwrap_or(match shape(t) {
            Shape::Bicycle => Rider::Bicycle,
            Shape::Motorcycle => Rider::Motorcycle,
            Shape::Animal => Rider::Animal,
            _ => Rider::Block,
        })
    }
}

/// A built template.
pub struct Template {
    pub body: Mesh,
    /// One wheel about its hub at the origin (axle along X), if any.
    pub wheel: Option<Mesh>,
    pub radius: f32,
    /// Hub positions along Z in the standing frame.
    pub axles: [f32; 2],
    /// The nominal box: a typical APE box for the class, so a common
    /// track draws undistorted.
    pub size: Vec3,
}

fn v(x: f32, y: f32, z: f32) -> Vec3 {
    Vec3::new(x, y, z)
}

/// A seated rider: hips, shoulders and head, hands on the grips, feet on
/// the pedals or pegs. Left and right limbs mirror unless feet differ.
fn rider(b: &mut Mesh, hip: Vec3, shoulder: Vec3, hand: Vec3, feet: [Vec3; 2], knees: [Vec3; 2], head: f32) {
    b.limb(hip, shoulder, 0.15, PAINT);
    b.ball(shoulder + v(0.0, 0.05, -0.02), 0.17, PAINT, 0.7);
    b.ball(v(0.0, shoulder.y + 0.2, shoulder.z - 0.06), head, hex(HELMET), 1.05);
    b.ball(v(0.0, shoulder.y + 0.15, shoulder.z - 0.12), 0.075, hex(SKIN), 1.0);
    for side in [-1.0f32, 1.0] {
        let s = v(side * 0.19, shoulder.y, shoulder.z);
        let h = v(side * hand.x, hand.y, hand.z);
        let elbow = s.lerp(h, 0.5) + v(side * 0.05, -0.06, 0.05);
        b.limb(s, elbow, 0.055, PAINT);
        b.limb(elbow, h, 0.045, PAINT);
        b.ball(h, 0.045, hex(SKIN), 1.0);
        let i = usize::from(side > 0.0);
        let thigh = v(side * 0.1, hip.y, hip.z);
        let knee = v(side * knees[i].x, knees[i].y, knees[i].z);
        let foot = v(side * feet[i].x, feet[i].y, feet[i].z);
        b.limb(thigh, knee, 0.08, hex(TROUSERS));
        b.limb(knee, foot, 0.06, hex(TROUSERS));
        b.rounded_box(foot + v(0.0, -0.02, -0.05), v(0.09, 0.07, 0.24), hex(SHOES), 0.03);
    }
}

struct Wheel {
    r: f32,
    axles: [f32; 2],
    spokes: u32,
    spoke: f32,
    tube: f32,
    rim: f32,
}

fn bicycle(b: &mut Mesh, parked: bool) -> Wheel {
    let (r, front, rear) = (0.34, -0.52, 0.53);
    let frame = hex(0x2d3640);
    let (rr, ff) = (v(0.0, r, rear), v(0.0, r, front));
    let (bb, s, h, hb) = (v(0.0, 0.3, 0.1), v(0.0, 0.82, 0.22), v(0.0, 0.88, -0.36), v(0.0, 0.7, -0.4));
    for (a, c) in [(s, bb), (h, s), (hb, bb), (h, hb)] {
        b.limb(a, c, 0.02, frame);
    }
    for side in [-1.0f32, 1.0] {
        b.limb(bb, v(side * 0.05, rr.y, rr.z), 0.013, frame);
        b.limb(s, v(side * 0.05, rr.y, rr.z), 0.012, frame);
        b.limb(hb, v(side * 0.04, ff.y, ff.z), 0.014, frame);
    }
    let metal = hex(0x8c959e);
    b.limb(s, v(0.0, 0.95, 0.25), 0.013, metal);
    b.rounded_box(v(0.0, 0.96, 0.24), v(0.13, 0.05, 0.25), hex(SHOES), 0.02);
    b.limb(h, v(0.0, 1.0, -0.33), 0.016, metal);
    b.limb(v(-0.29, 1.0, -0.33), v(0.29, 1.0, -0.33), 0.014, metal);
    b.ball(bb, 0.06, hex(0x5b646d), 1.0);
    b.limb(v(-0.12, 0.13, 0.12), v(0.12, 0.47, 0.08), 0.015, hex(0x5b646d));
    if !parked {
        rider(
            b,
            v(0.0, 1.02, 0.22),
            v(0.0, 1.42, -0.1),
            v(0.27, 1.0, -0.33),
            [v(0.12, 0.13, 0.12), v(0.12, 0.47, 0.08)],
            [v(0.13, 0.68, -0.12), v(0.13, 0.86, -0.15)],
            0.12,
        );
    }
    Wheel { r, axles: [front, rear], spokes: 10, spoke: 0.004, tube: 0.028, rim: 0.03 }
}

fn motorcycle(b: &mut Mesh, parked: bool) -> Wheel {
    let (r, front, rear) = (0.31, -0.71, 0.7);
    let (dark, metal) = (hex(0x1b2128), hex(0x7d878f));
    b.rounded_box(v(0.0, 0.47, -0.08), v(0.32, 0.36, 0.5), hex(0x3c444c), 0.06);
    b.rounded_box(v(0.0, 0.84, -0.18), v(0.34, 0.22, 0.46), PAINT, 0.09);
    b.rounded_box(v(0.0, 0.82, 0.3), v(0.3, 0.09, 0.52), dark, 0.04);
    b.rounded_box(v(0.0, 0.82, 0.68), v(0.2, 0.1, 0.32), PAINT, 0.04);
    b.rounded_box(v(0.0, 0.98, -0.5), v(0.36, 0.26, 0.16), PAINT, 0.06);
    b.rounded_box(v(0.0, 0.94, -0.59), v(0.16, 0.1, 0.04), hex(0xe8eef2), 0.02);
    b.rounded_box(v(0.0, 0.8, 0.85), v(0.14, 0.05, 0.03), hex(0xd0202a), 0.01);
    b.rounded_box(v(0.0, r + 0.33, front - 0.02), v(0.14, 0.03, 0.42), dark, 0.015);
    for side in [-1.0f32, 1.0] {
        b.limb(v(side * 0.09, 1.02, -0.5), v(side * 0.09, r, front), 0.03, metal);
        b.limb(v(side * 0.12, 0.42, 0.05), v(side * 0.09, r, rear), 0.03, dark);
        b.limb(v(side * 0.36, 1.06, -0.43), v(side * 0.1, 1.04, -0.48), 0.018, dark);
    }
    b.limb(v(0.17, 0.32, -0.05), v(0.2, 0.42, 0.78), 0.05, metal);
    if parked {
        // Visible from above with the saddle empty.
        b.limb(v(-0.1, 0.38, 0.14), v(-0.32, 0.01, 0.27), 0.024, dark);
        b.ball(v(0., 0.94, -0.17), 0.052, metal, 0.35);
        for side in [-1., 1.] {
            let mirror = v(side * 0.38, 1.21, -0.55);
            b.limb(v(side * 0.26, 1.05, -0.46), mirror, 0.012, metal);
            b.rounded_box(mirror, v(0.14, 0.085, 0.06), dark, 0.028);
            b.rounded_box(v(side * 0.14, 0.76, 0.76), v(0.06, 0.045, 0.08), hex(0xffac33), 0.02);
        }
    } else {
        rider(
            b,
            v(0.0, 0.95, 0.28),
            v(0.0, 1.36, 0.02),
            v(0.33, 1.06, -0.42),
            [v(0.21, 0.42, 0.12), v(0.21, 0.42, 0.12)],
            [v(0.2, 0.9, -0.16), v(0.2, 0.9, -0.16)],
            0.15,
        );
    }
    Wheel { r, axles: [front, rear], spokes: 5, spoke: 0.018, tube: 0.06, rim: 0.035 }
}

/// Riderless bodies share their wheels and contact shadows with the
/// standard templates.
pub fn parked_two_wheelers() -> [Mesh; 2] {
    let mut cycle = Mesh::new();
    let mut motor = Mesh::new();
    bicycle(&mut cycle, true);
    motorcycle(&mut motor, true);
    [cycle, motor]
}

/// Tyre, rim, spokes and hub about the origin, axle along X.
fn wheel(w: &Wheel) -> Mesh {
    let mut m = Mesh::new();
    let ring = |m: &mut Mesh, radius: f32, thickness: f32, ink: Ink| {
        m.torus(Mat4::from_rotation_y(PI / 2.0), radius, thickness, ink);
    };
    ring(&mut m, w.r - w.tube, w.tube, hex(0x15171c));
    ring(&mut m, w.r - 2.0 * w.tube - w.rim / 2.0, w.rim / 2.0, hex(0x9aa3ab));
    for i in 0..w.spokes {
        let a = i as f32 * TAU / w.spokes as f32;
        let tip = v(0.0, (w.r - 2.0 * w.tube) * a.cos(), (w.r - 2.0 * w.tube) * a.sin());
        m.limb(Vec3::ZERO, tip, w.spoke, hex(0x8c959e));
    }
    m.cylinder(Mat4::from_rotation_z(PI / 2.0), [0.035; 2], 0.12, 10, hex(0x5b646d), true);
    m
}

/// The class supplies no species. Keep the figure a generic quadruped.
fn animal(body: &mut Mesh) -> Vec3 {
    body.rounded_box(v(0., 0.46, 0.05), v(0.32, 0.32, 0.70), PAINT, 0.15);
    body.limb(v(0., 0.46, -0.20), v(0., 0.68, -0.35), 0.11, PAINT);
    body.ball(v(0., 0.68, -0.37), 0.13, PAINT, 1.);
    body.rounded_box(v(0., 0.64, -0.48), v(0.14, 0.11, 0.18), PAINT, 0.04);
    for side in [-1., 1.] {
        body.limb(v(side * 0.07, 0.74, -0.37), v(side * 0.09, 0.84, -0.32), 0.035, PAINT);
        for z in [-0.18, 0.28] {
            body.limb(v(side * 0.09, 0.4, z), v(side * 0.1, 0.02, z + side * 0.05), 0.04, PAINT);
        }
    }
    body.limb(v(0., 0.5, 0.35), v(0., 0.65, 0.55), 0.033, PAINT);
    v(0.32, 0.88, 1.14)
}

/// A pair of wheels across the body, each `width` wide.
fn axle(b: &mut Mesh, z: f32, half_track: f32, r: f32, width: f32) {
    for side in [-1.0f32, 1.0] {
        let hub = Mat4::from_translation(v(side * half_track, r, z)) * Mat4::from_rotation_z(PI / 2.0);
        b.cylinder(hub, [r; 2], width, 20, hex(0x15171c), true);
        b.cylinder(hub, [r * 0.55; 2], width + 0.02, 14, hex(0x9aa3ab), true);
    }
}

/// An open cart with a roof and its driver.
fn cart(b: &mut Mesh) {
    let dark = hex(0x1b2128);
    b.rounded_box(v(0., 0.42, 0.05), v(1.15, 0.26, 2.1), PAINT, 0.1);
    b.rounded_box(v(0., 0.66, -0.8), v(1.1, 0.4, 0.42), PAINT, 0.12);
    b.rounded_box(v(0., 0.68, 0.4), v(1.0, 0.26, 0.5), dark, 0.06);
    b.rounded_box(v(0., 1.0, 0.68), v(1.0, 0.5, 0.12), dark, 0.05);
    b.rounded_box(v(0., 1.86, 0.05), v(1.2, 0.07, 1.75), hex(0xe6e8e6), 0.03);
    for side in [-1.0f32, 1.0] {
        b.limb(v(side * 0.52, 0.8, -0.72), v(side * 0.55, 1.84, -0.55), 0.022, dark);
        b.limb(v(side * 0.52, 0.6, 0.8), v(side * 0.55, 1.84, 0.7), 0.022, dark);
        b.rounded_box(v(side * 0.4, 0.68, -1.01), v(0.16, 0.12, 0.04), hex(0xe8eef2), 0.02);
    }
    rider(b, v(0., 0.86, 0.42), v(0., 1.3, 0.48), v(0.16, 1.08, -0.18), [v(0.12, 0.6, -0.42); 2], [v(0.13, 0.9, -0.08); 2], 0.12);
    axle(b, -0.78, 0.52, 0.24, 0.18);
    axle(b, 0.78, 0.52, 0.24, 0.18);
}

/// A box trailer with its drawbar, and no cab.
fn trailer(b: &mut Mesh) {
    let dark = hex(0x22272d);
    b.rounded_box(v(0., 2.1, 0.6), v(2.5, 2.5, 7.2), PAINT, 0.05);
    b.rounded_box(v(0., 0.78, 0.6), v(2.2, 0.2, 7.1), dark, 0.03);
    b.rounded_box(v(0., 0.95, 4.2), v(2.5, 0.16, 0.06), hex(0x7d858c), 0.02);
    for side in [-1.0f32, 1.0] {
        b.limb(v(side * 0.8, 0.72, -2.9), v(0., 0.62, -4.4), 0.06, dark);
        b.rounded_box(v(side * 1.05, 0.78, 4.22), v(0.3, 0.14, 0.05), hex(0xd0202a), 0.02);
        b.limb(v(side * 0.02, 0.9, 4.21), v(side * 0.02, 3.25, 4.21), 0.015, dark);
    }
    for z in [1.6, 2.7] { axle(b, z, 1.05, 0.48, 0.32); }
}

/// A covered three-wheeler, its driver behind the single front wheel.
fn three_wheeler(b: &mut Mesh) {
    let (dark, light) = (hex(0x1b2128), hex(0xe8eef2));
    b.rounded_box(v(0., 0.42, 0.35), v(1.3, 0.36, 1.8), PAINT, 0.08);
    b.rounded_box(v(0., 0.72, 1.12), v(1.3, 0.62, 0.28), PAINT, 0.08);
    b.rounded_box(v(0., 0.62, -0.86), v(0.72, 0.72, 0.3), PAINT, 0.12);
    b.rounded_box(v(0., 0.72, -1.03), v(0.2, 0.2, 0.06), light, 0.03);
    b.rounded_box(v(0., 1.7, 0.2), v(1.32, 0.1, 2.1), dark, 0.05);
    b.rounded_box(v(0., 1.32, 1.2), v(1.24, 0.66, 0.05), dark, 0.02);
    b.rounded_box(v(0., 0.72, 0.62), v(1.1, 0.22, 0.45), dark, 0.05);
    for side in [-1.0f32, 1.0] {
        b.limb(v(side * 0.36, 0.95, -0.86), v(side * 0.56, 1.68, -0.62), 0.024, dark);
        b.limb(v(side * 0.6, 0.6, 0.3), v(side * 0.6, 1.68, 0.3), 0.02, dark);
        b.rounded_box(v(side * 0.52, 0.62, 1.27), v(0.14, 0.12, 0.04), hex(0xd0202a), 0.02);
    }
    rider(b, v(0., 0.72, 0.0), v(0., 1.2, 0.04), v(0.24, 1.0, -0.56), [v(0.18, 0.5, -0.5); 2], [v(0.18, 0.78, -0.4); 2], 0.12);
    axle(b, 0.95, 0.56, 0.22, 0.13);
    axle(b, -0.98, 0., 0.22, 0.13);
}

/// A railway car: taller than a tram, on bogies. White, with red doors and
/// fronts, as in Switzerland.
fn train(b: &mut Mesh) {
    let (dark, light, red, steel) = (hex(0x1a2027), hex(0xe9ebea), hex(0xd01a1f), hex(0x9aa0a4));
    b.rounded_box(v(0., 2.0, 0.), v(2.8, 2.0, 20.), light, 0.12);
    b.rounded_box(v(0., 2.45, 0.), v(2.84, 0.85, 18.4), dark, 0.05);
    b.rounded_box(v(0., 1.2, 0.), v(2.84, 0.3, 19.6), hex(0x3c444c), 0.04);
    b.rounded_box(v(0., 3.2, 0.), v(2.7, 0.5, 19.9), steel, 0.2);
    for i in 0..10 { b.rounded_box(v(0., 2.45, -8.1 + 1.8 * i as f32), v(2.86, 0.86, 0.3), light, 0.02); }
    for z in [-6., 6.] { b.rounded_box(v(0., 2.05, z), v(2.88, 1.85, 1.3), red, 0.03); }
    for (end, lamp) in [(-1.0f32, 0xf4f6f0), (1.0, 0xd0202a)] {
        b.rounded_box(v(0., 1.55, end * 9.97), v(2.6, 0.9, 0.12), red, 0.04);
        b.rounded_box(v(0., 2.55, end * 9.97), v(2.3, 0.85, 0.12), dark, 0.05);
        b.rounded_box(v(0., 0.75, end * 9.6), v(2.4, 0.4, 0.7), dark, 0.05);
        for side in [-0.95, 0.95] { b.rounded_box(v(side, 1.5, end * 10.03), v(0.3, 0.2, 0.05), hex(lamp), 0.02); }
        for z in [5.6, 7.8] { axle(b, end * z, 0.75, 0.42, 0.12); }
        b.rounded_box(v(0., 0.62, end * 6.7), v(2.1, 0.35, 3.0), dark, 0.05);
    }
    // The pantograph, up.
    for side in [-0.5, 0.5] {
        b.limb(v(side, 3.45, -4.0), v(side, 3.8, -3.2), 0.03, dark);
        b.limb(v(side, 3.8, -3.2), v(side, 4.15, -3.9), 0.025, dark);
    }
    b.limb(v(-0.8, 4.15, -3.9), v(0.8, 4.15, -3.9), 0.03, dark);
}

/// A tram in Zurich's blue and white, the same at both ends but for its
/// lamps.
fn tram(b: &mut Mesh) {
    let (dark, light, blue) = (hex(0x1a2027), hex(0xe9ebea), hex(0x1259a8));
    b.rounded_box(v(0., 0.3, 0.), v(2.0, 0.4, 12.4), dark, 0.05);
    b.rounded_box(v(0., 1.05, 0.), v(2.3, 1.2, 14.), blue, 0.16);
    b.rounded_box(v(0., 2.1, 0.), v(2.24, 1.1, 13.86), dark, 0.16);
    b.rounded_box(v(0., 2.86, 0.), v(2.3, 0.5, 14.), light, 0.16);
    b.rounded_box(v(0., 3.2, 1.), v(1.5, 0.28, 5.), hex(0xa9aeb0), 0.06);
    for i in 0..7 {
        let z = -6. + 2. * i as f32;
        b.rounded_box(v(0., 2.1, z), v(2.3, 1.1, 0.16), light, 0.02);
    }
    // Doors reach down through the skirt.
    for z in [-4., 0., 4.] { b.rounded_box(v(0., 1.45, z + 1.), v(2.32, 1.9, 1.2), dark, 0.04); }
    for (z, lamp) in [(-7., 0xf4f6f0), (7., 0xd0202a)] {
        for side in [-0.8, 0.8] { b.rounded_box(v(side, 0.95, z), v(0.26, 0.16, 0.05), hex(lamp), 0.02); }
    }
    for z in [-4.6, -3., 3., 4.6] { axle(b, z, 0.72, 0.32, 0.12); }
}

/// Standing on a kick scooter, or on a board without the `bar`.
fn stander(b: &mut Mesh, bar: bool) {
    let dark = hex(0x22272d);
    let deck = if bar { 0.13 } else { 0.11 };
    b.rounded_box(v(0., deck, 0.02), v(0.18, 0.04, 0.8), dark, 0.018);
    let wheel = if bar { 0.1 } else { 0.04 };
    for z in [-0.46, 0.46] {
        let half = if bar { 0. } else { 0.07 };
        let z = if bar { z } else { z * 0.65 };
        for side in [-half, half] {
            b.cylinder(Mat4::from_translation(v(side, wheel, z)) * Mat4::from_rotation_z(PI / 2.0), [wheel; 2], 0.045, 14, hex(0x15171c), true);
        }
    }
    let hand = if bar { v(0.24, 1.06, -0.42) } else { v(0.44, 1.12, -0.04) };
    if bar {
        b.limb(v(0., 0.12, -0.46), v(0., 1.05, -0.42), 0.022, dark);
        b.limb(v(-0.27, 1.06, -0.42), v(0.27, 1.06, -0.42), 0.017, dark);
    }
    let feet = [v(0.04, deck + 0.07, 0.2), v(0.04, deck + 0.07, -0.16)];
    rider(b, v(0., 0.98, 0.04), v(0., 1.45, 0.), hand, feet, [v(0.09, 0.58, 0.06), v(0.09, 0.58, -0.1)], 0.12);
}

fn wheelchair(b: &mut Mesh) {
    let (dark, metal) = (hex(0x22272d), hex(0x8c959e));
    b.rounded_box(v(0., 0.48, 0.02), v(0.46, 0.07, 0.46), dark, 0.03);
    b.rounded_box(v(0., 0.76, 0.27), v(0.46, 0.5, 0.05), dark, 0.02);
    for side in [-1.0f32, 1.0] {
        let hub = Mat4::from_translation(v(side * 0.31, 0.31, 0.14)) * Mat4::from_rotation_y(PI / 2.0);
        b.torus(hub, 0.29, 0.02, hex(0x15171c));
        b.torus(hub, 0.25, 0.01, metal);
        for i in 0..4 {
            let a = i as f32 * PI / 4.;
            let tip = v(0., 0.27 * a.cos(), 0.27 * a.sin());
            let hub = v(side * 0.31, 0.31, 0.14);
            b.limb(hub - tip, hub + tip, 0.005, metal);
        }
        b.cylinder(Mat4::from_translation(v(side * 0.22, 0.07, -0.32)) * Mat4::from_rotation_z(PI / 2.0), [0.07; 2], 0.04, 12, dark, true);
        b.limb(v(side * 0.22, 0.1, -0.32), v(side * 0.22, 0.46, -0.2), 0.014, metal);
        b.limb(v(side * 0.22, 0.98, 0.28), v(side * 0.22, 0.99, 0.42), 0.017, dark);
        b.limb(v(side * 0.24, 0.68, 0.24), v(side * 0.24, 0.68, -0.14), 0.02, dark);
    }
    b.rounded_box(v(0., 0.12, -0.5), v(0.34, 0.03, 0.2), metal, 0.01);
    rider(b, v(0., 0.6, 0.12), v(0., 1.05, 0.16), v(0.26, 0.72, -0.08), [v(0.1, 0.19, -0.46); 2], [v(0.1, 0.62, -0.32); 2], 0.12);
}

/// Whoever pushes it has a track of their own.
fn stroller(b: &mut Mesh) {
    let (dark, metal) = (hex(0x22272d), hex(0x8c959e));
    b.rounded_box(v(0., 0.6, -0.04), v(0.42, 0.26, 0.72), PAINT, 0.1);
    b.rounded_box(v(0., 0.74, -0.2), v(0.36, 0.06, 0.38), hex(0xd9d4c8), 0.03);
    b.ball(v(0., 0.74, 0.14), 0.23, PAINT, 1.1);
    for side in [-1.0f32, 1.0] {
        b.limb(v(side * 0.23, 0.14, -0.36), v(side * 0.23, 1.02, 0.48), 0.015, metal);
        b.limb(v(side * 0.23, 0.14, 0.36), v(side * 0.23, 0.56, -0.1), 0.015, metal);
    }
    b.limb(v(-0.23, 1.02, 0.48), v(0.23, 1.02, 0.48), 0.02, dark);
    b.rounded_box(v(0., 0.27, 0.04), v(0.36, 0.12, 0.44), dark, 0.04);
    axle(b, -0.36, 0.25, 0.12, 0.05);
    axle(b, 0.36, 0.25, 0.14, 0.05);
}

/// Builds a template.
pub fn template(kind: Rider) -> Template {
    let mut body = Mesh::new();
    let build: fn(&mut Mesh) = match kind {
        Rider::Cart => cart,
        Rider::ThreeWheeler => three_wheeler,
        Rider::Trailer => trailer,
        Rider::Tram => tram,
        Rider::Train => train,
        Rider::Scooter => |b: &mut Mesh| stander(b, true),
        Rider::Skateboard => |b: &mut Mesh| stander(b, false),
        Rider::Wheelchair => wheelchair,
        Rider::Stroller => stroller,
        _ => |_: &mut Mesh| (),
    };
    build(&mut body);
    match kind {
        Rider::Animal => {
            let size = animal(&mut body);
            Template { body, wheel: None, radius: 0., axles: [0.; 2], size }
        }
        Rider::Block => {
            body.rounded_box(v(0.0, 0.5, 0.0), Vec3::ONE, PAINT, 0.18);
            Template { body, wheel: None, radius: 0.0, axles: [0.; 2], size: Vec3::ONE }
        }
        Rider::Bicycle | Rider::Motorcycle => {
            let (w, size) = if kind == Rider::Bicycle {
                (bicycle(&mut body, false), v(0.8, 1.72, 1.9))
            } else {
                (motorcycle(&mut body, false), v(0.85, 1.6, 2.1))
            };
            Template { body, wheel: Some(wheel(&w)), radius: w.r, axles: w.axles, size }
        }
        _ => {
            let size = body.stand();
            Template { body, wheel: None, radius: 0., axles: [0.; 2], size }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builds_two_wheelers_with_spinnable_wheels_and_a_block() {
        for kind in [Rider::Bicycle, Rider::Motorcycle] {
            let t = template(kind);
            assert_eq!(t.axles.len(), 2);
            assert!(t.body.triangles() > 500 && t.wheel.as_ref().is_some_and(|w| w.triangles() > 100));
            assert!(t.radius > 0.3 && t.size.z > 1.8);
        }
        let animal = template(Rider::Animal);
        assert!(animal.wheel.is_none() && !animal.body.is_empty());
        let block = template(Rider::Block);
        assert!(block.wheel.is_none() && block.size == Vec3::ONE);
    }

    #[test]
    fn special_classes_have_a_body_of_their_size() {
        let of = |kind, length| Rider::of(&Track {
            kind, length, width: 0.7, height: 1.7, x: 0., y: 0., yaw: 0., vx: 0., vy: 0., id: 1, alert: Default::default(), indicator: None,
        });
        for (kind, length, rider, size) in [
            (21, 2.4, Rider::Cart, v(1.3, 1.9, 2.3)),
            (27, 2.6, Rider::ThreeWheeler, v(1.3, 1.75, 2.5)),
            (22, 8., Rider::Trailer, v(2.5, 3.35, 8.7)),
            (23, 20., Rider::Train, v(2.88, 4.18, 20.)),
            (26, 14., Rider::Tram, v(2.3, 3.35, 14.)),
            (28, 1.1, Rider::Scooter, v(0.6, 1.8, 1.1)),
            (28, 1.8, Rider::Motorcycle, v(0.85, 1.6, 2.1)),
            (29, 0.8, Rider::Skateboard, v(1., 1.8, 0.8)),
            (30, 1., Rider::Wheelchair, v(0.7, 1.4, 1.1)),
            (31, 1., Rider::Stroller, v(0.6, 1.05, 1.)),
            (20, 1., Rider::Block, Vec3::ONE),
            (19, 1., Rider::Animal, v(0.32, 0.88, 1.14)),
        ] {
            assert_eq!(of(kind, length), rider, "{kind}");
            let t = template(rider);
            assert!(t.body.triangles() > 100, "{rider:?}");
            assert!((t.size / size - 1.).abs().max_element() < 0.15, "{rider:?} {}", t.size);
        }
    }
}
