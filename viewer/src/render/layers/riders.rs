//! Procedural road users: two-wheelers, a neutral block, and the classes a
//! truck or a walker would misrepresent. The traffic pack has no scene for
//! them, so these stand-ins share the pedestrian palette: only the jacket
//! (or the bodywork) takes the track colour. Each type is a body (palette +
//! paint part). Two-wheelers have one wheel centred on its hub too, drawn
//! once per axle with the spin in the instance matrix. Metres, Z toward the
//! rear like the firmware templates.
use super::traffic_mesh::{hex, Ink, Mesh, PAINT};
use Ink::{Gloss, Metal};
use crate::analysis::traffic_body::{shape, Shape};
use crate::log::model::Track;
use glam::{Mat4, Quat, Vec2, Vec3};
use std::f32::consts::{PI, TAU};

pub const SKIN: u32 = 0xb78668;
pub const TROUSERS: u32 = 0x34455a;
pub const SHOES: u32 = 0x202026;
pub const HAIR: u32 = 0x322e26;
const HELMET: u32 = 0x2a2f36;
const TYRE: u32 = 0x15171c;
/// Window glass, seen from outside by day.
const GLASS: Ink = Gloss(0x11161b);
const LAMP: Ink = Gloss(0xf4f6f0);
const TAIL: Ink = Gloss(0xb01820);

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

/// What a rider wears on the head.
#[derive(Clone, Copy, PartialEq)]
enum Head {
    Hair,
    Helmet,
    /// A motorcyclist's, with gloves to match.
    Closed,
}

/// A head whose chin is level with `at`, looking along −Z.
fn head(b: &mut Mesh, at: Vec3, wear: Head) {
    let m = Mat4::from_translation(at);
    if wear == Head::Closed {
        b.loft(m, &[[-0.03, 0., -0.01, 0.08, 0.1], [0.02, 0., -0.015, 0.112, 0.14], [0.1, 0., 0., 0.127, 0.15], [0.17, 0., 0.005, 0.12, 0.14], [0.225, 0., 0.01, 0.085, 0.1], [0.25, 0., 0.01, 0.03, 0.035]], 0.9, 14, Gloss(HELMET));
        b.loft(m, &[[0.07, 0., -0.053, 0.117, 0.098], [0.1, 0., -0.053, 0.122, 0.105], [0.155, 0., -0.05, 0.116, 0.096]], 0.9, 14, GLASS);
        return;
    }
    b.loft(m, &[[0., 0., -0.05, 0.03, 0.03], [0.025, 0., -0.028, 0.052, 0.066], [0.065, 0., -0.015, 0.066, 0.086], [0.115, 0., -0.008, 0.074, 0.095], [0.165, 0., -0.003, 0.074, 0.095], [0.205, 0., 0., 0.06, 0.08], [0.23, 0., 0., 0.025, 0.035]], 1., 12, hex(SKIN));
    b.taper(at + v(0., 0.115, -0.092), at + v(0., 0.08, -0.105), [0.009, 0.015], hex(SKIN));
    if wear == Head::Helmet {
        b.loft(m, &[[0.135, 0., 0., 0.092, 0.128], [0.16, 0., 0., 0.097, 0.135], [0.2, 0., 0.004, 0.088, 0.122], [0.235, 0., 0.01, 0.06, 0.085], [0.25, 0., 0.012, 0.025, 0.04]], 1., 14, Gloss(HELMET));
    } else {
        // Behind the hairline below, all round above.
        b.loft(m, &[[0.05, 0., 0.04, 0.05, 0.05], [0.09, 0., 0.024, 0.078, 0.08], [0.16, 0., 0.013, 0.08, 0.091], [0.195, 0., 0., 0.074, 0.097], [0.225, 0., 0.002, 0.052, 0.07], [0.242, 0., 0.004, 0.02, 0.03]], 1., 12, hex(HAIR));
    }
}

/// An arm or a leg, smooth through its bent joint.
fn bent(b: &mut Mesh, [a, joint, c]: [Vec3; 3], [ra, r, rc]: [f32; 3], ink: Ink) {
    let near = [a.lerp(joint, 0.82), joint, joint.lerp(c, 0.18)];
    b.tube(&[(a, ra), (near[0], r + 0.18 * (ra - r)), (near[1], r), (near[2], r + 0.18 * (rc - r)), (c, rc)], 10, ink);
}

/// A seated rider: hips, shoulders and head, hands on the grips, feet on
/// the pedals or pegs. Left and right limbs mirror unless feet differ.
fn rider(b: &mut Mesh, hip: Vec3, shoulder: Vec3, hand: Vec3, feet: [Vec3; 2], knees: [Vec3; 2], wear: Head) {
    let (spine, length) = (shoulder - hip, (shoulder - hip).length());
    let back = Mat4::from_rotation_translation(Quat::from_rotation_arc(Vec3::Y, spine / length), hip);
    b.loft(back, &[[-0.1, 0., 0., 0.11, 0.09], [-0.02, 0., 0., 0.155, 0.12], [0.1, 0., 0., 0.15, 0.11]], 0.8, 14, hex(TROUSERS));
    let torso = [[0.05, 0.16, 0.122], [0.35 * length, 0.155, 0.112], [0.7 * length, 0.182, 0.125], [0.92 * length, 0.19, 0.112], [length + 0.03, 0.145, 0.085], [length + 0.07, 0.07, 0.066], [length + 0.1, 0.058, 0.058]];
    b.loft(back, &torso.map(|[y, x, z]| [y, 0., 0., x, z]), 0.85, 16, PAINT);
    let chin = shoulder + v(0., 0.115, -0.045);
    b.taper(shoulder, chin + v(0., 0.06, 0.03), [0.055; 2], hex(SKIN));
    head(b, chin, wear);
    let gloves = hex(if wear == Head::Closed { SHOES } else { SKIN });
    for side in [-1.0f32, 1.0] {
        let s = v(side * 0.155, shoulder.y - 0.025, shoulder.z);
        let h = v(side * hand.x, hand.y, hand.z);
        let elbow = s.lerp(h, 0.5) + v(side * 0.05, -0.06, 0.05);
        let wrist = elbow.lerp(h, 0.8);
        bent(b, [s, elbow, wrist], [0.06, 0.048, 0.035], PAINT);
        b.tube(&[(wrist, 0.027), (h, 0.037)], 8, gloves);
        let i = usize::from(side > 0.0);
        let thigh = v(side * 0.09, hip.y, hip.z);
        let knee = v(side * knees[i].x, knees[i].y, knees[i].z);
        let foot = v(side * feet[i].x, feet[i].y, feet[i].z);
        bent(b, [thigh, knee, foot + v(0., 0.06, 0.03)], [0.085, 0.063, 0.047], hex(TROUSERS));
        b.rounded_box(foot + v(0.0, -0.015, -0.045), v(0.09, 0.085, 0.27), hex(SHOES), 0.038);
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
    let (frame, dark, metal) = (Gloss(0x2d3640), hex(SHOES), Metal(0xb4babf));
    let (rr, ff) = (v(0.0, r, rear), v(0.0, r, front));
    let (bb, s, h, hb) = (v(0.0, 0.3, 0.1), v(0.0, 0.82, 0.22), v(0.0, 0.88, -0.36), v(0.0, 0.7, -0.4));
    for (a, c, thick) in [(s, bb, 0.016), (h, s, 0.016), (hb, bb, 0.021), (h, hb, 0.02)] {
        b.limb(a, c, thick, frame);
    }
    for side in [-1.0f32, 1.0] {
        b.taper(bb, v(side * 0.06, rr.y, rr.z), [0.012, 0.009], frame);
        b.taper(s, v(side * 0.06, rr.y, rr.z), [0.009, 0.008], frame);
        b.taper(hb, v(side * 0.05, ff.y, ff.z), [0.016, 0.01], frame);
        b.limb(v(side * 0.19, 1.0, -0.33), v(side * 0.3, 1.0, -0.3), 0.017, dark);
    }
    b.limb(s, v(0.0, 0.95, 0.25), 0.013, metal);
    b.box_at(Mat4::from_translation(v(0.0, 0.965, 0.29)), v(0.15, 0.05, 0.14), dark, 0.024);
    b.taper(v(0.0, 0.968, 0.27), v(0.0, 0.968, 0.08), [0.032, 0.018], dark);
    b.limb(h, v(0.0, 1.0, -0.36), 0.016, metal);
    b.limb(v(-0.2, 1.0, -0.33), v(0.2, 1.0, -0.33), 0.013, metal);
    // Lamps, chainring, cranks and pedals.
    b.limb(v(0., 0.93, -0.42), v(0., 0.93, -0.36), 0.026, LAMP);
    b.limb(v(0., 0.8, 0.265), v(0., 0.8, 0.3), 0.02, TAIL);
    b.cylinder(Mat4::from_translation(v(0.045, 0.3, 0.1)) * Mat4::from_rotation_z(PI / 2.), [0.085; 2], 0.006, 18, metal, true);
    for y in [0.27, 0.33] { b.limb(v(0.045, y + 0.02, 0.1), v(0.045, y + 0.04, rear), 0.005, dark); }
    for (side, y, z) in [(-1.0f32, 0.13, 0.12), (1., 0.47, 0.08)] {
        b.limb(v(side * 0.07, 0.3, 0.1), v(side * 0.075, y, z), 0.01, metal);
        b.rounded_box(v(side * 0.12, y, z), v(0.09, 0.02, 0.08), dark, 0.008);
    }
    if !parked {
        rider(
            b,
            v(0.0, 1.02, 0.22),
            v(0.0, 1.42, -0.1),
            v(0.26, 1.02, -0.31),
            [v(0.12, 0.17, 0.12), v(0.12, 0.51, 0.08)],
            [v(0.13, 0.66, -0.1), v(0.13, 0.88, -0.17)],
            Head::Helmet,
        );
    }
    Wheel { r, axles: [front, rear], spokes: 14, spoke: 0.0035, tube: 0.02, rim: 0.022 }
}

fn motorcycle(b: &mut Mesh, parked: bool) -> Wheel {
    let (r, front, rear) = (0.31, -0.71, 0.7);
    let (dark, metal) = (hex(0x1b2128), Metal(0x9aa2a8));
    let at = Mat4::from_translation;
    // Engine, its cylinders and the frame above them.
    b.rounded_box(v(0.0, 0.42, -0.02), v(0.3, 0.26, 0.44), Metal(0x4c5257), 0.05);
    b.box_at(at(v(0.0, 0.59, -0.16)) * Mat4::from_rotation_x(-0.35), v(0.24, 0.2, 0.2), Metal(0x6a7177), 0.03);
    b.rounded_box(v(0.0, 0.68, 0.1), v(0.2, 0.14, 0.62), dark, 0.04);
    // Tank, saddle, tail and nose.
    b.loft(at(v(0., 0., -0.19)), &[[0.72, 0., 0.02, 0.1, 0.2], [0.78, 0., 0., 0.155, 0.255], [0.88, 0., -0.01, 0.17, 0.25], [0.95, 0., -0.03, 0.13, 0.19], [0.98, 0., -0.05, 0.06, 0.1]], 0.8, 18, PAINT);
    b.rounded_box(v(0.0, 0.81, 0.3), v(0.27, 0.1, 0.56), dark, 0.045);
    b.box_at(at(v(0.0, 0.84, 0.68)) * Mat4::from_rotation_x(-0.18), v(0.18, 0.1, 0.36), PAINT, 0.045);
    b.loft(at(v(0., 0., -0.5)), &[[0.82, 0., 0., 0.1, 0.07], [0.9, 0., -0.01, 0.17, 0.12], [1.02, 0., 0., 0.18, 0.11], [1.1, 0., 0.03, 0.13, 0.06]], 0.7, 16, PAINT);
    b.box_at(at(v(0., 1.16, -0.47)) * Mat4::from_rotation_x(0.6), v(0.26, 0.2, 0.012), GLASS, 0.005);
    b.box_at(at(v(0.0, 0.94, -0.62)) * Mat4::from_rotation_x(0.12), v(0.2, 0.1, 0.05), LAMP, 0.024);
    b.rounded_box(v(0.0, 0.83, 0.855), v(0.14, 0.045, 0.03), TAIL, 0.012);
    b.box_at(at(v(0.0, 0.66, 0.88)) * Mat4::from_rotation_x(0.25), v(0.18, 0.15, 0.012), hex(0xd5d8db), 0.004);
    b.limb(v(0., 0.8, 0.8), v(0., 0.7, 0.855), 0.018, dark);
    b.rounded_box(v(0.0, r + 0.33, front - 0.02), v(0.13, 0.03, 0.42), PAINT, 0.014);
    for side in [-1.0f32, 1.0] {
        b.limb(v(side * 0.09, 1.02, -0.5), v(side * 0.09, 0.62, -0.62), 0.027, Metal(0xc0c5c9));
        b.limb(v(side * 0.09, 0.66, -0.61), v(side * 0.09, r, front), 0.034, dark);
        b.limb(v(side * 0.12, 0.42, 0.05), v(side * 0.09, r, rear), 0.03, dark);
        b.limb(v(side * 0.1, 1.04, -0.48), v(side * 0.25, 1.06, -0.45), 0.013, metal);
        b.limb(v(side * 0.25, 1.06, -0.45), v(side * 0.38, 1.05, -0.41), 0.019, dark);
        let mirror = v(side * 0.36, 1.21, -0.52);
        b.limb(v(side * 0.24, 1.06, -0.46), mirror, 0.008, dark);
        b.rounded_box(mirror, v(0.13, 0.08, 0.04), dark, 0.018);
        b.limb(v(side * 0.1, 0.77, 0.78), v(side * 0.15, 0.77, 0.8), 0.018, Gloss(0xd98a24));
        b.cylinder(at(v(side * 0.075, r, front)) * Mat4::from_rotation_z(PI / 2.), [0.15; 2], 0.006, 20, metal, true);
    }
    // Header pipe and silencer.
    b.limb(v(0.09, 0.52, -0.26), v(0.15, 0.24, -0.1), 0.022, metal);
    b.limb(v(0.15, 0.24, -0.1), v(0.17, 0.27, 0.35), 0.022, metal);
    b.taper(v(0.17, 0.28, 0.3), v(0.2, 0.42, 0.78), [0.045, 0.055], metal);
    if parked {
        // Visible from above with the saddle empty.
        b.limb(v(-0.1, 0.38, 0.14), v(-0.32, 0.01, 0.27), 0.024, dark);
        b.ball(v(0., 0.98, -0.23), 0.045, metal, 0.35);
    } else {
        rider(
            b,
            v(0.0, 0.95, 0.28),
            v(0.0, 1.36, 0.02),
            v(0.32, 1.08, -0.41),
            [v(0.21, 0.42, 0.12), v(0.21, 0.42, 0.12)],
            [v(0.2, 0.86, -0.16), v(0.2, 0.86, -0.16)],
            Head::Closed,
        );
    }
    Wheel { r, axles: [front, rear], spokes: 10, spoke: 0.012, tube: 0.055, rim: 0.03 }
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
    ring(&mut m, w.r - w.tube, w.tube, hex(TYRE));
    ring(&mut m, w.r - 2.0 * w.tube - w.rim / 2.0, w.rim / 2.0, Metal(0xa9b0b6));
    let long = w.r - 2.0 * w.tube;
    for i in 0..w.spokes {
        // Three sides do for a wire. Alternate ones lean to either end of the hub.
        let lean = if i % 2 == 0 { 0.035 } else { -0.035 };
        let at = Mat4::from_rotation_x(i as f32 * TAU / w.spokes as f32) * Mat4::from_rotation_z(lean / long)
            * Mat4::from_translation(v(lean * 0.5, long * 0.5, 0.));
        m.cylinder(at, [w.spoke; 2], long, 3, Metal(0xb4babf), false);
    }
    m.cylinder(Mat4::from_rotation_z(PI / 2.0), [0.028; 2], 0.1, 10, Metal(0x5b646d), true);
    m
}

/// The class supplies no species. Keep the figure a generic dog.
fn animal(body: &mut Mesh) -> Vec3 {
    let along = Mat4::from_rotation_x(PI / 2.);
    // From the chest back. Here −Z of the ring is up.
    body.loft(along, &[[-0.3, 0., -0.52, 0.07, 0.08], [-0.24, 0., -0.5, 0.115, 0.135], [-0.1, 0., -0.48, 0.13, 0.155], [0.1, 0., -0.49, 0.12, 0.13], [0.28, 0., -0.51, 0.105, 0.11], [0.38, 0., -0.52, 0.06, 0.07]], 0.95, 14, PAINT);
    body.tube(&[(v(0., 0.5, -0.16), 0.11), (v(0., 0.6, -0.3), 0.088), (v(0., 0.7, -0.37), 0.07)], 12, PAINT);
    body.tube(&[(v(0., 0.735, -0.36), 0.078), (v(0., 0.735, -0.42), 0.074), (v(0., 0.722, -0.48), 0.045), (v(0., 0.71, -0.55), 0.033)], 12, PAINT);
    body.ball(v(0., 0.722, -0.578), 0.016, hex(0x17171a), 0.8);
    for side in [-1., 1.] {
        body.taper(v(side * 0.05, 0.8, -0.36), v(side * 0.075, 0.87, -0.34), [0.034, 0.012], PAINT);
        for (z, knee) in [(-0.2, -0.015), (0.3, 0.05)] {
            let step = z + side * 0.06;
            let bend = v(side * 0.085, 0.25, 0.5 * (z + step) + knee);
            bent(body, [v(side * 0.07, 0.44, z), bend, v(side * 0.085, 0.05, step)], [0.062, 0.034, 0.021], PAINT);
            body.tube(&[(v(side * 0.085, 0.026, step + 0.005), 0.024), (v(side * 0.085, 0.023, step - 0.035), 0.022)], 8, PAINT);
        }
    }
    body.taper(v(0., 0.56, 0.35), v(0., 0.68, 0.55), [0.032, 0.014], PAINT);
    v(0.32, 0.88, 1.14)
}

/// A pair of wheels across the body, each `width` wide: a tyre with round
/// shoulders on a dished rim.
fn axle(b: &mut Mesh, z: f32, half_track: f32, r: f32, width: f32) {
    let (w, rim) = (width / 2., r * 0.62);
    let tyre = [(rim, -w), (0.92 * r, -w), (r, -0.7 * w), (r, 0.7 * w), (0.92 * r, w), (rim, w)].map(|(x, y)| Vec2::new(x, y));
    let side = [(rim, 0.95 * w), (0.88 * rim, 0.6 * w), (0.4 * rim, 0.6 * w), (0.32 * rim, 0.9 * w), (0., 0.9 * w)].map(|(x, y)| Vec2::new(x, y));
    for right in [-1.0f32, 1.0] {
        let hub = Mat4::from_translation(v(right * half_track, r, z)) * Mat4::from_rotation_z(-right * PI / 2.0);
        // A single wheel sits in the middle and shows both faces.
        if half_track > 0. || right > 0. { b.lathe(hub, &tyre, 20, hex(TYRE)); }
        b.lathe(hub, &side, 14, Metal(0x9aa3ab));
        if half_track > 0. { b.disc(hub * Mat4::from_translation(v(0., -0.6 * w, 0.)) * Mat4::from_rotation_x(PI / 2.), rim, 14, hex(SHOES)); }
    }
}

/// A steering wheel facing the driver, `tilt` from upright.
fn steering(b: &mut Mesh, at: Vec3, tilt: f32) {
    b.torus(Mat4::from_translation(at) * Mat4::from_rotation_x(-tilt), 0.16, 0.013, hex(SHOES));
    b.limb(at, at + v(0., -0.28 * tilt.cos().max(0.6), -0.18), 0.018, hex(SHOES));
}

/// An open cart with a roof and its driver.
fn cart(b: &mut Mesh) {
    let (dark, seat, white) = (hex(0x1b2128), hex(0xc9bfa9), Gloss(0xe6e8e6));
    b.rounded_box(v(0., 0.34, 0.0), v(1.05, 0.1, 2.1), dark, 0.03);
    b.loft(Mat4::IDENTITY, &[[0.3, 0., 0.62, 0.52, 0.5], [0.4, 0., 0.62, 0.57, 0.53], [0.62, 0., 0.62, 0.56, 0.52], [0.68, 0., 0.6, 0.5, 0.46]], 0.25, 24, PAINT);
    // The nose rises to the dashboard.
    b.loft(Mat4::IDENTITY, &[[0.3, 0., -0.82, 0.52, 0.22], [0.42, 0., -0.82, 0.57, 0.25], [0.62, 0., -0.79, 0.56, 0.22], [0.82, 0., -0.69, 0.52, 0.12], [0.88, 0., -0.66, 0.48, 0.07]], 0.35, 24, PAINT);
    b.rounded_box(v(0., 0.73, 0.4), v(1.0, 0.13, 0.5), seat, 0.05);
    b.box_at(Mat4::from_translation(v(0., 1.02, 0.67)) * Mat4::from_rotation_x(0.12), v(1.0, 0.46, 0.1), seat, 0.045);
    b.rounded_box(v(0., 1.86, 0.05), v(1.2, 0.07, 1.75), white, 0.034);
    for side in [-1.0f32, 1.0] {
        b.limb(v(side * 0.52, 0.8, -0.72), v(side * 0.55, 1.84, -0.55), 0.02, dark);
        b.limb(v(side * 0.52, 0.6, 0.84), v(side * 0.55, 1.84, 0.7), 0.02, dark);
        b.box_at(Mat4::from_translation(v(side * 0.38, 0.6, -1.0)) * Mat4::from_rotation_x(0.12), v(0.17, 0.09, 0.05), LAMP, 0.022);
        b.rounded_box(v(side * 0.44, 0.52, 1.135), v(0.12, 0.08, 0.04), TAIL, 0.018);
    }
    b.limb(v(-0.54, 1.3, -0.64), v(0.54, 1.3, -0.64), 0.012, dark);
    steering(b, v(0., 1.05, -0.2), 0.7);
    rider(b, v(0., 0.86, 0.42), v(0., 1.33, 0.5), v(0.15, 1.08, -0.18), [v(0.12, 0.44, -0.42); 2], [v(0.13, 0.86, -0.08); 2], Head::Hair);
    axle(b, -0.78, 0.5, 0.24, 0.18);
    axle(b, 0.78, 0.5, 0.24, 0.18);
}

/// A box trailer with its drawbar, and no cab.
fn trailer(b: &mut Mesh) {
    let (dark, steel) = (hex(0x22272d), Metal(0x9aa0a5));
    b.rounded_box(v(0., 2.1, 0.6), v(2.46, 2.46, 7.16), PAINT, 0.03);
    // Metal edges all round the box.
    for side in [-1.0f32, 1.0] {
        for y in [0.9, 3.31] { b.rounded_box(v(side * 1.22, y, 0.6), v(0.07, 0.09, 7.2), steel, 0.015); }
        for z in [-2.97, 4.17] { b.rounded_box(v(side * 1.22, 2.1, z), v(0.07, 2.46, 0.07), steel, 0.015); }
        // Reflective tape, lamps, mudguards and the bar that keeps cyclists out.
        for i in 0..8 {
            let tape = if i % 2 == 0 { 0xd9d9d2 } else { 0xb3261f };
            b.rounded_box(v(side * 1.232, 1.0, -2.55 + 0.9 * i as f32), v(0.012, 0.05, 0.5), Gloss(tape), 0.);
        }
        for (x, ink) in [(1.08, TAIL), (0.86, Gloss(0xc9761a)), (0.7, LAMP)] {
            b.rounded_box(v(side * x, 0.72, 4.19), v(if x > 1. { 0.24 } else { 0.13 }, 0.11, 0.05), ink, 0.015);
        }
        b.rounded_box(v(side * 1.05, 0.99, 2.15), v(0.36, 0.03, 2.2), dark, 0.012);
        for y in [0.52, 0.74] { b.rounded_box(v(side * 1.18, y, -0.9), v(0.04, 0.12, 3.6), steel, 0.012); }
        b.limb(v(side * 0.8, 0.72, -2.9), v(0., 0.62, -4.4), 0.055, dark);
        b.limb(v(side * 0.55, 0.8, -2.5), v(side * 0.55, 0.12, -2.5), 0.05, steel);
        // Two doors, each with its locking bars.
        for x in [0.25, 0.95] {
            b.limb(v(side * x, 0.95, 4.21), v(side * x, 3.25, 4.21), 0.014, steel);
            b.rounded_box(v(side * x, 1.5, 4.21), v(0.2, 0.04, 0.04), steel, 0.012);
        }
    }
    b.rounded_box(v(0., 2.1, 4.18), v(0.02, 2.38, 0.02), dark, 0.);
    b.rounded_box(v(0., 0.78, 0.6), v(1.1, 0.2, 7.1), dark, 0.03);
    b.rounded_box(v(0., 0.72, 4.15), v(2.44, 0.16, 0.06), dark, 0.02);
    b.rounded_box(v(0., 0.72, 4.19), v(0.52, 0.11, 0.02), hex(0xd5d8db), 0.005);
    b.ball(v(0., 0.62, -4.42), 0.075, steel, 0.8);
    for z in [1.6, 2.7] { axle(b, z, 1.05, 0.48, 0.32); }
}

/// A covered three-wheeler, its driver behind the single front wheel.
fn three_wheeler(b: &mut Mesh) {
    let dark = hex(0x1b2128);
    b.rounded_box(v(0., 0.34, 0.2), v(1.16, 0.12, 2.1), dark, 0.04);
    b.loft(Mat4::IDENTITY, &[[0.28, 0., 0.86, 0.6, 0.38], [0.4, 0., 0.86, 0.64, 0.41], [0.9, 0., 0.86, 0.64, 0.41], [1.02, 0., 0.88, 0.6, 0.37]], 0.25, 24, PAINT);
    b.loft(Mat4::IDENTITY, &[[0.34, 0., -0.84, 0.3, 0.18], [0.5, 0., -0.84, 0.42, 0.24], [0.8, 0., -0.8, 0.46, 0.22], [0.96, 0., -0.74, 0.48, 0.14]], 0.6, 24, PAINT);
    b.limb(v(0., 0.72, -1.0), v(0., 0.72, -1.08), 0.075, LAMP);
    b.loft(Mat4::IDENTITY, &[[1.64, 0., 0.2, 0.66, 1.05], [1.7, 0., 0.2, 0.66, 1.05], [1.75, 0., 0.22, 0.6, 0.96]], 0.25, 24, hex(0x2a2f34));
    b.rounded_box(v(0., 1.32, 1.2), v(1.24, 0.66, 0.05), hex(0x2a2f34), 0.02);
    b.rounded_box(v(0., 1.36, 1.225), v(0.6, 0.32, 0.02), GLASS, 0.008);
    b.rounded_box(v(0., 0.6, 0.02), v(0.5, 0.16, 0.36), dark, 0.05);
    for side in [-1.0f32, 1.0] {
        b.limb(v(side * 0.44, 0.92, -0.78), v(side * 0.56, 1.68, -0.62), 0.024, dark);
        b.limb(v(side * 0.61, 0.4, 0.42), v(side * 0.61, 1.68, 0.42), 0.02, dark);
        b.rounded_box(v(side * 0.52, 0.72, 1.265), v(0.12, 0.16, 0.03), TAIL, 0.014);
    }
    b.limb(v(-0.56, 1.66, -0.63), v(0.56, 1.66, -0.63), 0.022, dark);
    b.limb(v(-0.26, 1.02, -0.54), v(0.26, 1.02, -0.54), 0.017, dark);
    rider(b, v(0., 0.74, 0.02), v(0., 1.22, 0.06), v(0.23, 1.03, -0.52), [v(0.18, 0.46, -0.44); 2], [v(0.18, 0.82, -0.36); 2], Head::Hair);
    axle(b, 0.95, 0.54, 0.22, 0.13);
    axle(b, -0.98, 0., 0.22, 0.13);
}

/// Bands of a rail car's body from the skirt up, each with its own ink:
/// [height, half width, half length]. Their ends round off in plan, and a
/// band that shortens upwards rakes the windscreen.
fn hull(b: &mut Mesh, power: f32, bands: &[(Ink, &[[f32; 3]])]) {
    for (ink, rings) in bands {
        let rings: Vec<_> = rings.iter().map(|&[y, x, z]| [y, 0., 0., x, z]).collect();
        b.loft(Mat4::IDENTITY, &rings, power, 36, *ink);
    }
}

/// A door through both sides at `z`: a frame with two glazed leaves.
fn door(b: &mut Mesh, z: f32, [low, high]: [f32; 2], half: f32, width: f32, ink: Ink) {
    let middle = (low + high) / 2.;
    b.rounded_box(v(0., middle, z), v(2. * half, high - low, width), ink, 0.012);
    for leaf in [-1.0f32, 1.0] {
        let pane = v(2. * half + 0.012, (high - low) * 0.8, width * 0.4);
        b.rounded_box(v(0., middle + 0.03, z + leaf * width * 0.235), pane, GLASS, 0.004);
    }
}

/// A pantograph on the roof, its bow at `top`.
fn pantograph(b: &mut Mesh, z: f32, [low, top]: [f32; 2]) {
    let (dark, steel) = (hex(0x1a2027), Metal(0x6b7278));
    let knee = v(0., (low + top) / 2., z + 0.75);
    b.rounded_box(v(0., low, z), v(1.1, 0.08, 0.7), dark, 0.02);
    for side in [-0.4, 0.4] {
        b.limb(v(side, low, z), v(side * 0.5, knee.y, knee.z), 0.028, steel);
        b.limb(v(side * 0.5, knee.y, knee.z), v(side * 0.8, top, z), 0.02, steel);
    }
    for along in [-0.12, 0.12] { b.limb(v(-0.8, top, z + along), v(0.8, top, z + along), 0.022, dark); }
}

/// A railway car: taller than a tram, on bogies. White, with red doors and
/// fronts, as in Switzerland.
fn train(b: &mut Mesh) {
    let (dark, light, red) = (hex(0x1a2027), Gloss(0xe4e6e5), Gloss(0xc4181e));
    hull(b, 0.17, &[
        (hex(0x3c444c), &[[0.85, 1.3, 9.75], [1.0, 1.4, 9.92], [1.32, 1.42, 9.97]]),
        (red, &[[1.32, 1.42, 9.97], [1.5, 1.42, 9.97]]),
        (light, &[[1.5, 1.42, 9.97], [2.02, 1.42, 9.95]]),
        (GLASS, &[[2.02, 1.41, 9.94], [2.9, 1.41, 9.66]]),
        (light, &[[2.9, 1.42, 9.67], [3.12, 1.41, 9.58]]),
        (Metal(0xa4aaae), &[[3.12, 1.41, 9.58], [3.34, 1.3, 9.45], [3.46, 1.0, 9.2], [3.5, 0.6, 8.8]]),
    ]);
    // Posts between the windows, and the doors.
    for i in 0..10 { b.rounded_box(v(0., 2.46, -8.1 + 1.8 * i as f32), v(2.85, 0.9, 0.3), light, 0.012); }
    for z in [-6., 6.] { door(b, z, [1.05, 3.05], 1.435, 1.4, red); }
    for z in [-3., 1.5, 4.] { b.rounded_box(v(0., 3.52, z), v(1.5, 0.24, 1.8), hex(0x8d9498), 0.05); }
    for (end, lamp) in [(-1.0f32, LAMP), (1.0, TAIL)] {
        for side in [-0.95, 0.95] { b.rounded_box(v(side, 1.62, end * 9.96), v(0.34, 0.14, 0.09), lamp, 0.035); }
        b.rounded_box(v(0., 3.02, end * 9.63), v(0.9, 0.16, 0.08), Gloss(0x201a12), 0.02);
        b.rounded_box(v(0., 0.72, end * 9.6), v(2.3, 0.42, 0.5), dark, 0.06);
        b.rounded_box(v(0., 1.05, end * 9.92), v(0.3, 0.24, 0.2), dark, 0.04);
        for z in [5.6, 7.8] { axle(b, end * z, 0.75, 0.42, 0.12); }
        b.rounded_box(v(0., 0.62, end * 6.7), v(2.1, 0.3, 3.0), dark, 0.05);
    }
    b.rounded_box(v(0., 0.66, 0.), v(2.3, 0.5, 6.4), dark, 0.05);
    pantograph(b, -4.6, [3.5, 4.16]);
}

/// A tram in Zurich's blue and white, the same at both ends but for its
/// lamps.
fn tram(b: &mut Mesh) {
    let (dark, light, blue) = (hex(0x1a2027), Gloss(0xe4e6e5), Gloss(0x1459a0));
    hull(b, 0.24, &[
        (dark, &[[0.14, 1.02, 6.7], [0.36, 1.08, 6.85]]),
        (blue, &[[0.36, 1.13, 6.92], [0.5, 1.15, 7.0], [1.3, 1.15, 7.0], [1.42, 1.145, 6.98]]),
        (GLASS, &[[1.42, 1.135, 6.97], [2.0, 1.135, 6.84], [2.58, 1.125, 6.6]]),
        (light, &[[2.58, 1.14, 6.62], [2.84, 1.13, 6.5], [2.98, 1.0, 6.3], [3.03, 0.75, 6.0]]),
    ]);
    for i in 0..6 { b.rounded_box(v(0., 2.0, -5.0 + 2. * i as f32), v(2.292, 1.17, 0.11), light, 0.012); }
    for z in [-3.95, 0., 3.95] { door(b, z, [0.32, 2.58], 1.158, 1.3, light); }
    // Bellows at the joints.
    for z in [-2.4, 2.4] {
        b.rounded_box(v(0., 1.66, z), v(2.31, 2.74, 0.42), hex(0x24282c), 0.03);
        for k in [-0.12, 0., 0.12] { b.rounded_box(v(0., 1.66, z + k), v(2.33, 2.76, 0.05), hex(0x33383d), 0.02); }
    }
    for (z, length) in [(-4.4, 1.7), (0., 2.6), (4.2, 2.2)] { b.rounded_box(v(0., 3.1, z), v(1.5, 0.26, length), hex(0xa9aeb0), 0.05); }
    for (end, lamp) in [(-1.0f32, LAMP), (1., TAIL)] {
        for side in [-0.78, 0.78] { b.rounded_box(v(side, 0.95, end * 6.95), v(0.3, 0.13, 0.1), lamp, 0.045); }
        b.box_at(Mat4::from_translation(v(0., 2.42, end * 6.67)) * Mat4::from_rotation_x(end * -0.38), v(1.3, 0.2, 0.05), Gloss(0x2a1f10), 0.02);
        b.rounded_box(v(0., 0.42, end * 6.88), v(1.7, 0.16, 0.24), dark, 0.06);
    }
    for z in [-4.9, -3.2, 3.2, 4.9] { axle(b, z, 0.8, 0.32, 0.12); }
    pantograph(b, -1.7, [3.1, 3.38]);
}

/// Standing on a kick scooter, or on a board without the `bar`.
fn stander(b: &mut Mesh, bar: bool) {
    let dark = hex(0x22272d);
    let deck = if bar { 0.13 } else { 0.11 };
    b.rounded_box(v(0., deck, 0.02), v(if bar { 0.16 } else { 0.2 }, 0.03, 0.8), dark, 0.014);
    if bar {
        for z in [-0.46, 0.46] { axle(b, z, 0., 0.1, 0.05); }
        b.limb(v(0., 0.12, -0.46), v(0., 1.05, -0.42), 0.022, dark);
        b.limb(v(-0.27, 1.06, -0.42), v(0.27, 1.06, -0.42), 0.015, dark);
        b.limb(v(0., 0.98, -0.45), v(0., 0.98, -0.475), 0.024, LAMP);
        b.rounded_box(v(0., 0.23, 0.44), v(0.07, 0.02, 0.2), dark, 0.008);
    } else {
        for z in [-0.28, 0.28] { axle(b, z, 0.075, 0.04, 0.04); }
    }
    let hand = if bar { v(0.24, 1.07, -0.41) } else { v(0.44, 1.12, -0.04) };
    let feet = [v(0.05, deck + 0.07, 0.2), v(0.05, deck + 0.07, -0.16)];
    let wear = if bar { Head::Helmet } else { Head::Hair };
    rider(b, v(0., 0.98, 0.04), v(0., 1.45, 0.), hand, feet, [v(0.09, 0.58, 0.06), v(0.09, 0.58, -0.1)], wear);
}

fn wheelchair(b: &mut Mesh) {
    let (dark, metal) = (hex(0x22272d), Metal(0xa4abb0));
    b.rounded_box(v(0., 0.48, 0.02), v(0.46, 0.07, 0.46), dark, 0.03);
    b.box_at(Mat4::from_translation(v(0., 0.76, 0.27)) * Mat4::from_rotation_x(0.08), v(0.46, 0.5, 0.05), dark, 0.02);
    for side in [-1.0f32, 1.0] {
        let hub = v(side * 0.31, 0.31, 0.14);
        let across = Mat4::from_rotation_y(PI / 2.0);
        b.torus(Mat4::from_translation(hub) * across, 0.29, 0.018, hex(TYRE));
        // The hand rim stands off the wheel.
        b.torus(Mat4::from_translation(hub + v(side * 0.035, 0., 0.)) * across, 0.255, 0.009, metal);
        for i in 0..8 {
            let at = Mat4::from_translation(hub) * Mat4::from_rotation_x(i as f32 * PI / 8.);
            b.cylinder(at, [0.0035; 2], 0.56, 3, metal, false);
        }
        b.limb(hub - Vec3::X * 0.03, hub + Vec3::X * 0.03, 0.025, dark);
        b.cylinder(Mat4::from_translation(v(side * 0.22, 0.07, -0.32)) * Mat4::from_rotation_z(PI / 2.0), [0.07; 2], 0.035, 14, hex(TYRE), true);
        for (a, c) in [
            (v(side * 0.22, 0.12, -0.32), v(side * 0.22, 0.46, -0.24)), (v(side * 0.24, 0.45, -0.24), v(side * 0.24, 0.45, 0.24)),
            (v(side * 0.24, 0.3, 0.2), v(side * 0.22, 1.0, 0.3)), (v(side * 0.22, 0.45, -0.24), v(side * 0.16, 0.13, -0.5)),
        ] { b.limb(a, c, 0.012, metal); }
        b.limb(v(side * 0.22, 0.99, 0.3), v(side * 0.22, 0.98, 0.42), 0.017, dark);
        b.rounded_box(v(side * 0.25, 0.69, 0.04), v(0.05, 0.035, 0.34), dark, 0.015);
    }
    b.rounded_box(v(0., 0.12, -0.5), v(0.34, 0.03, 0.2), metal, 0.01);
    rider(b, v(0., 0.6, 0.12), v(0., 1.05, 0.16), v(0.25, 0.75, -0.08), [v(0.1, 0.19, -0.46); 2], [v(0.1, 0.62, -0.32); 2], Head::Hair);
}

/// Whoever pushes it has a track of their own.
fn stroller(b: &mut Mesh) {
    let (dark, metal) = (hex(0x22272d), Metal(0x9aa2a8));
    b.loft(Mat4::IDENTITY, &[[0.46, 0., -0.02, 0.15, 0.28], [0.52, 0., -0.03, 0.19, 0.34], [0.68, 0., -0.04, 0.21, 0.36], [0.72, 0., -0.04, 0.2, 0.35]], 0.45, 20, PAINT);
    b.rounded_box(v(0., 0.73, -0.2), v(0.37, 0.06, 0.36), hex(0xd9d4c8), 0.028);
    // The hood, open to the front.
    b.loft(Mat4::IDENTITY, &[[0.68, 0., 0.13, 0.212, 0.2], [0.8, 0., 0.1, 0.212, 0.22], [0.92, 0., 0.09, 0.17, 0.19], [0.98, 0., 0.1, 0.08, 0.1]], 0.7, 18, PAINT);
    b.loft(Mat4::IDENTITY, &[[0.75, 0., -0.05, 0.17, 0.085], [0.88, 0., -0.05, 0.14, 0.075]], 0.7, 14, hex(0x1a1c20));
    for side in [-1.0f32, 1.0] {
        b.limb(v(side * 0.23, 0.14, -0.36), v(side * 0.23, 1.02, 0.48), 0.013, metal);
        b.limb(v(side * 0.23, 0.14, 0.36), v(side * 0.23, 0.56, -0.1), 0.013, metal);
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
            kind, length, width: 0.7, height: 1.7, x: 0., y: 0., yaw: 0., vx: 0., vy: 0., yaw_rate: 0., id: 1, alert: Default::default(), indicator: None,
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
