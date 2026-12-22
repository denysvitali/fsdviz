//! Procedural road users. Two-wheelers and a neutral block. The traffic pack has no bicycle or motorcycle
//! scene, so these stand-ins share the pedestrian palette: only the jacket
//! (and the motorcycle's tank and tail) takes the track colour. Each type
//! is a body (palette + paint part) and one wheel centred on its hub,
//! drawn once per axle with the spin in the instance matrix. Metres, Z
//! toward the rear like the firmware templates.
use super::traffic_mesh::{hex, Ink, Mesh, PAINT};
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
    Minivan,
    Bus,
    Animal,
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

// Raked windscreen, rails and a framed tailgate. Keep the rear lamp
// centres aligned with the separate recorded indicator lenses.
fn minivan_trim(body: &mut Mesh, size: Vec3, hood: f32) {
    let (w, h, rear) = (size.x, size.y, size.z * 0.5);
    let (black, chrome, glass) = (hex(0x242931), hex(0xb5b9bd), hex(0x273745));
    let top = hood - rear + 0.04;
    let bottom = top - 0.54;
    let corner = |side: f32, high: bool| {
        if high { v(side * 0.84, h - 0.09, top) } else { v(side * 0.92, 0.97, bottom) }
    };
    let (a, b, c, d) = (corner(-1., false), corner(1., false), corner(-1., true), corner(1., true));
    body.quad(b, a, d, c, glass);
    for side in [-1., 1.] {
        let (lo, hi) = (corner(side, false), corner(side, true));
        body.limb(lo, hi, 0.053, PAINT);
        let at = v(side * 0.94, 1., top + 0.1);
        let indices = if side > 0. { [0, 1, 2] } else { [0, 2, 1] };
        body.add(glass, Mat4::IDENTITY, &[lo, hi, at], &[Vec3::X * side; 3], &indices);
        body.rounded_box(v(side * 0.71, h, 0.5), v(0.048, 0.05, 3.34), black, 0.);
        body.rounded_box(v(side * 0.962, 0.44, 0.), v(0.038, 0.089, 4.74), black, 0.);
        for z in [-0.34, 0.19] {
            body.rounded_box(v(side * 0.97, 0.945, z), v(0.035, 0.053, 0.22), black, 0.);
        }
        body.rounded_box(v(side * 0.85, 1.01, rear), v(0.155, 0.74, 0.064), hex(0xab1718), 0.03);
        body.rounded_box(v(side * 0.85, 0.91, rear + 0.032), v(0.115, 0.094, 0.012), chrome, 0.);
        body.rounded_box(v(side * 0.71, 0.34, rear + 0.048), v(0.19, 0.045, 0.015), hex(0xbf2022), 0.);
    }
    body.rounded_box(v(0., 0.325, rear), v(w * 0.97, 0.20, 0.124), black, 0.054);
    body.rounded_box(v(0., 0.63, rear), v(0.64, 0.24, 0.044), black, 0.);
    body.rounded_box(v(0., 0.625, rear + 0.026), v(0.49, 0.125, 0.016), hex(0xd8d9d6), 0.);
    body.rounded_box(v(0., 0.84, rear), v(1.43, 0.05, 0.08), chrome, 0.);
    body.rounded_box(v(0., 1.04, rear), v(1.63, 0.12, 0.06), black, 0.);
    body.rounded_box(v(0., h - 0.085, rear - 0.036), v(1.68, 0.084, 0.24), PAINT, 0.035);
    body.rounded_box(v(0., h - 0.108, rear + 0.082), v(0.6, 0.052, 0.023), hex(0x992026), 0.);
}

/// One axle spins both wheels together about X.
fn passenger_vehicle(mut body: Mesh, bus: bool) -> Template {
    let (size, r, axles, windows) = if bus {
        (v(2.5, 3.1, 11.), 0.5, [-3.25, 3.2], 8)
    } else {
        (v(1.94, 1.84, 5.), 0.34, [-1.48, 1.48], 3)
    };
    let (w, h, l) = (size.x, size.y, size.z);
    let glass = hex(0x253445);
    let hood = if bus { 0. } else { 0.87 };
    let belt = h * 0.55;
    body.rounded_box(v(0., (belt + 0.2) / 2., 0.), v(w, belt - 0.2, l), PAINT, 0.12);
    body.rounded_box(v(0., (belt + h) / 2. - 0.05, hood / 2.), v(w * 0.98, h - belt + 0.1, l - hood), PAINT, 0.15);
    let pane = (l - hood - 0.28) / windows as f32;
    for i in 0..windows {
        let z = l / 2. - 0.14 - (i as f32 + 0.5) * pane;
        body.rounded_box(v(0., 0.76 * h, z), v(w * 0.99, h * 0.34, pane - 0.065), glass, 0.04);
    }
    for end in [-1., 1.] {
        let z = if end < 0. { -l / 2. + hood } else { l / 2. };
        body.rounded_box(v(0., 0.76 * h, z), v(w * 0.85, h * 0.32, 0.03), glass, 0.01);
        for side in [-1., 1.] {
            let lamp = if end < 0. { 0xe6e9ea } else { 0x8c2019 };
            body.rounded_box(v(side * w * 0.37, h * 0.39, end * l / 2.), v(w * 0.15, 0.13, 0.05), hex(lamp), 0.02);
        }
    }
    if !bus {
        let trim = hex(0x242931);
        let front = -l * 0.5;
        minivan_trim(&mut body, size, hood);
        // Give the oncoming van a distinct grille, lower intake and mirrors.
        body.rounded_box(v(0., 0.72, front), v(1.16, 0.23, 0.055), trim, 0.026);
        body.rounded_box(v(0., 0.36, front), v(1.56, 0.14, 0.052), trim, 0.025);
        body.rounded_box(v(0., 0.71, front - 0.03), v(1.14, 0.034, 0.012), hex(0x939798), 0.);
        body.rounded_box(v(0., 0.53, front - 0.01), v(0.48, 0.135, 0.04), hex(0xd2d2c6), 0.);
        for end in [-1., 1.] {
            body.rounded_box(v(end * w * 0.53, 1.11, front + hood + 0.13), v(0.22, 0.15, 0.17), trim, 0.06);
        }
    }
    let mut wheel = Mesh::new();
    for side in [-1., 1.] {
        let hub = |x| Mat4::from_translation(Vec3::X * side * x) * Mat4::from_rotation_z(PI / 2.);
        wheel.cylinder(hub(w / 2. - 0.08), [r; 2], 0.22, 20, hex(0x20252a), true);
        wheel.cylinder(hub(w / 2. + 0.035), [r * 0.58; 2], 0.02, 12, hex(0xa4adb5), true);
    }
    Template { body, wheel: Some(wheel), radius: r, axles, size }
}

pub fn turn_lens(size: Vec3, side: f32) -> Mesh {
    let mut lens = Mesh::new();
    for end in [-1., 1.] {
        let at = v(side * size.x * 0.37, size.y * 0.39, end * size.z / 2.);
        lens.rounded_box(at, v(size.x * 0.155, 0.14, 0.065), hex(0xffad14), 0.02);
    }
    lens
}

/// Builds a template.
pub fn template(kind: Rider) -> Template {
    let mut body = Mesh::new();
    match kind {
        Rider::Minivan | Rider::Bus => passenger_vehicle(body, kind == Rider::Bus),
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
        for kind in [Rider::Bus, Rider::Minivan] {
            let t = template(kind);
            assert_eq!(t.axles.len(), 2);
            assert!(t.wheel.is_some() && !t.body.is_empty());
            assert!(!turn_lens(t.size, -1.).is_empty());
        }
        let animal = template(Rider::Animal);
        assert!(animal.wheel.is_none() && !animal.body.is_empty());
        let block = template(Rider::Block);
        assert!(block.wheel.is_none() && block.size == Vec3::ONE);
    }
}
