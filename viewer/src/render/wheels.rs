//! The recording car's wheel mounts. The GLB vertices are already in car
//! coordinates (+X right, -Z forward), including mirrored right wheels.
use crate::analysis::pose::PoseSample;
use crate::analysis::route::route_index;
use crate::log::Log;
use glam::{Mat4, Vec3};

const COLUMN: usize = 7;
pub(super) const FIRST_PANEL: usize = COLUMN + 1;
pub const HATCH: usize = FIRST_PANEL + 5;
const PANELS: usize = 7;
pub const JOINTS: usize = FIRST_PANEL + PANELS;

/// The body or a door, neither a wheel nor what turns with the steering.
pub(super) fn fixed_panel(joint: u32) -> bool {
    joint == 0 || joint >= FIRST_PANEL as u32
}

struct Hinge {
    pivot: Vec3,
    end: Vec3,
    rotation: glam::Quat,
    fraction: f32,
}

#[derive(serde::Deserialize)]
struct Extras {
    open: OpenPose,
}

#[derive(serde::Deserialize)]
struct OpenPose {
    matrix: [f32; 16],
}

#[derive(Default)]
pub struct Rig {
    // Body, LF/RF/LR/RR, front brakes, cabin steering wheel.
    pub parts: Vec<usize>,
    hubs: [Vec3; 4],
    radii: [f32; 4],
    column: Option<Mat4>,
    panels: [Option<Hinge>; PANELS],
    /// Hub height and position of each axle of a road user, joints 1 and up.
    pub axles: Vec<Vec3>,
    last_ms: Option<f64>,
}

impl Rig {
    /// Position of the model origin in the driving frame. UISV local
    /// positions pivot about the rear axle, while GLB coordinates are
    /// centred on the body. Use the actual mounts of the selected car.
    pub fn body_z(&self) -> f32 {
        -(self.hubs[2].z + self.hubs[3].z) * 0.5
    }

    /// Front to rear axle, metres.
    pub fn wheelbase(&self) -> f32 {
        self.hubs[2].z - self.hubs[0].z
    }

    /// How wide it stands over its tyres, and its axles, front first.
    pub fn stance(&self) -> (f32, [f32; 2]) {
        const TYRE: f32 = 0.24;
        (self.hubs[1].x - self.hubs[0].x + TYRE, [self.hubs[0].z, self.hubs[2].z])
    }

    /// All four wheels have their own mounts, where ours are.
    pub fn mounted(&self) -> bool {
        let [lf, rf, lr, rr] = self.hubs;
        self.radii.iter().all(|r| (0.1..1.).contains(r)) && lf.x < 0. && rf.x > 0. && lr.x < 0. && rr.x > 0.
            && (1.5..4.5).contains(&(lr.z - lf.z)) && (1.5..4.5).contains(&(rr.z - rf.z))
    }

    /// A model without mounts: a typical car's axles, wheels that stay still.
    pub fn assume_axles(&mut self, min: Vec3, max: Vec3) {
        let (x, z) = (0.43 * (max.x - min.x), 0.305 * (max.z - min.z));
        self.hubs = [(-x, -z), (x, -z), (-x, z), (x, z)].map(|(x, z)| Vec3::new(x, 0.33, z));
        self.radii = [0.; 4];
        self.parts.fill(0);
    }

    // Meshes are baked in world coordinates. Convert the exported local
    // open pose into a rotation about the actual (possibly mirrored) mount.
    pub fn panel(&mut self, node: &gltf::Node, parent: Mat4, world: Mat4) -> Option<usize> {
        let index = match node.name()? {
            "Door_LF_Spatial" => 0,
            "Door_RF_Spatial" => 1,
            "Door_LR_Spatial" => 2,
            "Door_RR_Spatial" => 3,
            "Hood_Spatial" => 4,
            "Trunk_Spatial" => 5,
            "Charge_Cap_Spatial" | "Charge_Port_Spatial" => 6,
            _ => return None,
        };
        let extras: Extras = serde_json::from_str(node.extras().as_ref()?.get()).ok()?;
        let open = parent * Mat4::from_cols_array(&extras.open.matrix);
        let delta = open * world.inverse();
        if !delta.is_finite() || delta.determinant() <= 0. { return None; }
        self.panels[index] = Some(Hinge {
            pivot: world.w_axis.truncate(),
            end: open.w_axis.truncate(),
            rotation: delta.to_scale_rotation_translation().1.normalize(),
            fraction: 0.,
        });
        Some(FIRST_PANEL + index)
    }

    /// Centre of the socket just behind the flap hinge, in driving coordinates.
    pub fn charge_port(&self) -> Option<Vec3> {
        let hinge = self.panels[6].as_ref()?.pivot;
        (hinge.x < -0.5 && hinge.z > 1.).then(|| hinge + Vec3::new(0., 0.012, self.body_z() + 0.08))
    }

    pub fn articulate(&mut self, joints: &mut [Mat4; JOINTS], state: u16, now: f64) {
        let step = self.last_ms.replace(now).map_or(1., |t| ((now - t) / 360.).clamp(0., 1.) as f32);
        for (i, panel) in self.panels.iter_mut().enumerate() {
            let Some(h) = panel else { continue };
            let target = if i == 5 && state >> 8 != 0 {
                (state >> 8) as f32 / 255.
            } else {
                ((state >> i) & 1) as f32
            };
            h.fraction += (target - h.fraction).clamp(-step, step);
            let t = h.fraction;
            if t > 0. {
                joints[FIRST_PANEL + i] = Mat4::from_rotation_translation(
                    glam::Quat::IDENTITY.slerp(h.rotation, t), h.pivot.lerp(h.end, t),
                ) * Mat4::from_translation(-h.pivot);
            }
        }
    }

    pub fn mount(&mut self, name: &str, world: Mat4, parent: usize) -> usize {
        if name.starts_with("Axle_") {
            self.axles.push(world.w_axis.truncate());
            return self.axles.len();
        }
        let joint = match name {
            "Wheel_LF" => 1,
            "Wheel_RF" => 2,
            "Wheel_LR" | "Wheel_RL" => 3,
            "Wheel_RR" => 4,
            "Brakes_LF" => return 5,
            "Brakes_RF" => return 6,
            "Steering_Wheel_Spatial" => {
                self.column = Some(world);
                return COLUMN;
            }
            _ => return parent,
        };
        self.hubs[joint - 1] = world.transform_point3(Vec3::ZERO);
        joint
    }

    pub fn part(&mut self, joint: usize, min: Vec3, max: Vec3) {
        self.parts.push(joint);
        if (1..=4).contains(&joint) {
            let radius = &mut self.radii[joint - 1];
            *radius = radius.max((max.y - min.y) * 0.5);
        }
    }

    /// Road-wheel angle at the axle centre, from type 1 handwheel degrees.
    fn tangent(steering: f32) -> f32 {
        if !steering.is_finite() { return 0.; }
        (-steering.to_radians() / 12.).clamp(-0.7, 0.7).tan()
    }

    /// Signed arc travelled by each contact patch for a step measured
    /// along the car. A left turn shortens the left wheels' path. Both
    /// front wheels trace a longer arc than their rear counterparts.
    fn step(&self, meters: f64, steering: f32) -> [f64; 4] {
        let base = self.wheelbase();
        if meters == 0. || steering == 0. || base < 1. {
            return [meters; 4];
        }
        let curvature = Self::tangent(steering) / base;
        self.hubs.map(|hub| {
            let along = 1. + curvature * hub.x;
            let across = curvature * (self.hubs[2].z - hub.z);
            meters * f64::from(along.hypot(across))
        })
    }

    /// Ground contact follows the steering pivots, without the tyre spin.
    /// The body shadow baked into the model assumes straight wheels.
    pub fn contacts(&self, joints: &[Mat4; JOINTS]) -> Option<[Mat4; 4]> {
        if self.radii.iter().any(|&r| r < 0.1) {
            return None;
        }
        Some(std::array::from_fn(|i| {
            let hub = self.hubs[i];
            let steering = if i < 2 { joints[5 + i] } else { Mat4::IDENTITY };
            let r = self.radii[i];
            steering * Mat4::from_translation(Vec3::new(hub.x, 0.016, hub.z))
                * Mat4::from_scale(Vec3::new(1.75 * r, 1., 2.3 * r))
        }))
    }

    /// Leans the body on its springs and lifts the axles over a bump.
    pub fn ride(&self, joints: &mut [Mat4; JOINTS], ride: &crate::analysis::ride::Ride) {
        let middle = Vec3::new(0., self.hubs[0].y, (self.hubs[0].z + self.hubs[2].z) * 0.5);
        let body = ride.body(middle);
        for (i, joint) in joints.iter_mut().enumerate() {
            *joint = match i {
                1 | 2 | 5 | 6 => Mat4::from_translation(Vec3::Y * ride.axles[0]),
                3 | 4 => Mat4::from_translation(Vec3::Y * ride.axles[1]),
                _ => body,
            } * *joint;
        }
    }

    pub fn transforms(&self, meters: [f64; 4], steering: f32) -> [Mat4; JOINTS] {
        let mut result = [Mat4::IDENTITY; JOINTS];
        let tangent = Self::tangent(steering);
        let steering = if steering.is_finite() { steering.to_radians() } else { 0.0 };
        if let Some(column) = self.column {
            // The column's local +X points forward. Type 1 is positive right.
            result[COLUMN] = column * Mat4::from_rotation_x(steering) * column.inverse();
        }
        // Ackermann steering gives the inside tyre a tighter turn.
        let base = self.hubs[2].z - self.hubs[0].z;
        for (i, &hub) in self.hubs.iter().enumerate() {
            if self.radii[i] < 0.1 {
                continue;
            }
            let mut pivot = Mat4::from_translation(hub);
            let back = Mat4::from_translation(-hub);
            if i < 2 && base > 1.0 {
                pivot *= Mat4::from_rotation_y(tangent.atan2(1.0 + tangent * hub.x / base));
                result[5 + i] = pivot * back;
            }
            let spin = (-meters[i] / f64::from(self.radii[i])) % std::f64::consts::TAU;
            result[1 + i] = pivot * Mat4::from_rotation_x(spin as f32) * back;
        }
        result
    }
}

/// Prefix distances are tied to samples, not animation frames. A seek,
/// pause or playback-rate change must leave the same spoke at the top.
#[derive(Default)]
pub struct Travel {
    distances: Vec<(f64, [f64; 4])>,
    local: bool,
}

impl Travel {
    pub fn meters(&mut self, rig: &Rig, log: &Log, time: f64, display: Option<&PoseSample>) -> [f64; 4] {
        let pose = route_index(&log.poses, time);
        let Some(end) = pose.or_else(|| log.speed.index_at(time)) else { return [0.; 4] };
        if self.local != pose.is_some() {
            self.distances.clear();
            self.local = pose.is_some();
        }
        let at = |i: usize| if self.local { log.poses[i].time } else { log.speed.time(i) };
        let roll = |meters: &mut [f64; 4], step: f64, t: f64| {
            if step.is_finite() && step != 0. {
                let steering = log.motion.sample(t).map_or(0., |m| m.steering);
                for (s, ds) in meters.iter_mut().zip(rig.step(step, steering)) {
                    *s += ds;
                }
            }
        };
        if self.distances.first().is_some_and(|p| p.0 != at(0)) {
            // A live rollover seeds the next window with a shared sample.
            // Keep its rotation, never reuse distances at unrelated indices.
            let i = self.distances.partition_point(|p| p.0 <= at(0));
            let phase = self.distances[..i].last().filter(|p| p.0 == at(0)).copied();
            self.distances.clear();
            self.distances.extend(phase);
        }
        while self.distances.len() <= end {
            let i = self.distances.len();
            let step = if i == 0 {
                0.0
            } else if self.local {
                let (a, b) = (&log.poses[i - 1], &log.poses[i]);
                // Project onto the heading to preserve reverse travel.
                let (s, c) = f64::from(a.heading).sin_cos();
                if b.gap || log.speed.sample(b.time) == Some(&0.0) {
                    0.0
                } else {
                    (b.east - a.east) * c + (b.north - a.north) * s
                }
            } else {
                let v = &log.speed;
                let dt = v.time(i) - v.time(i - 1);
                if (0.0..0.5).contains(&dt) { dt * f64::from(*v.value(i - 1) + *v.value(i)) / 7.2 } else { 0.0 }
            };
            let mut distance = self.distances.last().map(|p| p.1).unwrap_or_default();
            roll(&mut distance, step, at(i));
            self.distances.push((at(i), distance));
        }
        // Add the display correction to a copy. It must never accumulate
        // in the prefix across repeated frames, seeks or window changes.
        let mut meters = self.distances[end].1;
        if let Some(p) = display.filter(|p| self.local && p.time == at(end)) {
            roll(&mut meters, p.meters - log.poses[end].meters, p.time);
        }
        meters
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::route::add_pose;

    #[test]
    fn display_travel_never_changes_the_cached_roll() {
        let mut log = Log::default();
        let rig = Rig::default();
        let mut travel = Travel::default();
        for (t, x) in [(0., 0.), (0.02, 0.25), (0.04, 0.25), (0.06, 0.5)] {
            add_pose(&mut log.poses, t, 1, x, 0., 0.);
        }
        let p = PoseSample { meters: 0.375, ..PoseSample::of(&log.poses[2]) };
        for _ in 0..2 {
            assert_eq!(travel.meters(&rig, &log, 0.04, Some(&p)), [0.375; 4]);
            assert_eq!(travel.meters(&rig, &log, 0.06, None), [0.5; 4]);
            assert_eq!(travel.meters(&rig, &log, 0.04, None), [0.25; 4]);
        }
    }

    #[test]
    fn rolling_live_history_preserves_phase_and_replaces_the_old_prefix() {
        let mut log = Log::default();
        let rig = Rig::default();
        let mut travel = Travel::default();
        for i in 0..5 {
            add_pose(&mut log.poses, i as f64 * 0.1, 0, i as f32, 0., 0.);
        }
        assert_eq!(travel.meters(&rig, &log, 0.45, None), [4.; 4]);
        log.poses.drain(..3);
        add_pose(&mut log.poses, 0.5, 0, 4.5, 0., 0.);
        assert_eq!(travel.meters(&rig, &log, 0.5, None), [4.5; 4]);
        assert_eq!(travel.meters(&rig, &log, 0.35, None), [3.; 4]);
    }

    #[test]
    fn rolls_only_over_observed_motion_including_reverse_and_seeks() {
        let mut log = Log::default();
        let mut travel = Travel::default();
        let rig = Rig::default();
        for (t, x) in [(0., 0.), (0.1, 1.), (0.2, 0.4), (2., 8.)] {
            add_pose(&mut log.poses, t, 0, x, 0., 0.);
        }
        assert!((travel.meters(&rig, &log, 2.0, None)[0] - 0.4).abs() < 1e-6);
        assert_eq!(travel.meters(&rig, &log, 0.15, None)[0], 1.0);
        assert_eq!(travel.meters(&rig, &log, 0.15, None)[0], 1.0);
        assert_eq!(travel.meters(&rig, &log, 0.0, None)[0], 0.0);
        assert!((travel.meters(&rig, &log, 0.2, None)[0] - 0.4).abs() < 1e-6);
    }

    #[test]
    fn speed_only_stops_integrating_at_gaps_and_at_the_last_sample() {
        let mut log = Log::default();
        let mut travel = Travel::default();
        let rig = Rig::default();
        for t in [0., 0.1, 1.] {
            log.speed.push(t, 36.0);
        }
        assert_eq!(travel.meters(&rig, &log, 0.05, None)[0], 0.0);
        assert_eq!(travel.meters(&rig, &log, 2.0, None)[0], 1.0);
    }

    #[test]
    fn per_wheel_travel_follows_the_current_steering_and_survives_seeks() {
        let rig = Rig {
            hubs: [(-0.8, -1.4), (0.8, -1.4), (-0.8, 1.4), (0.8, 1.4)].map(|(x, z)| Vec3::new(x, 0.34, z)),
            ..Rig::default()
        };
        let mut log = Log::default();
        let mut travel = Travel::default();
        for (t, x, steering) in [(0., 0., 0.), (0.1, 1., 0.), (0.2, 2., 300.), (0.3, 2., -300.), (0.4, 3., -300.)] {
            add_pose(&mut log.poses, t, 0, x, 0., 0.);
            log.motion.push(t, crate::log::Motion { steering, ..Default::default() });
        }
        let turn = travel.meters(&rig, &log, 0.2, None);
        assert!(turn[0] > turn[1] && turn[2] > turn[3]);
        assert_eq!(turn, travel.meters(&rig, &log, 0.3, None));
        let end = travel.meters(&rig, &log, 0.4, None);
        assert_eq!(end[0], end[1]);
        assert_eq!(end[2], end[3]);
        assert_eq!(travel.meters(&rig, &log, 0.19, None), [1.; 4]);
        assert_eq!(travel.meters(&rig, &log, 0.2, None), turn);
    }

    #[test]
    fn the_generic_car_rolls_about_its_hubs_and_steers_at_rest() {
        rolls("car", &crate::render::glb::models::generic("car"));
    }

    #[test]
    #[ignore = "needs FSDVIZ_FIRMWARE_MODELS"]
    fn firmware_models_roll_about_their_own_hubs_and_steer_at_rest() {
        for name in ["model3", "modely", "model3h", "modelyj"] {
            rolls(name, &crate::render::glb::models::firmware(name));
        }
    }

    fn rolls(name: &str, bytes: &[u8]) {
        {
            let mut rig = Rig::default();
            let data = super::super::glb::parse_with_rig(bytes, true, Some(&mut rig)).unwrap();
            assert!(rig.mounted());
            assert_eq!(rig.parts.len(), data.parts.len());
            let origin = rig.body_z();
            let rear = data.max.z + origin;
            let nose = -(data.min.z + origin);
            assert!((0.75..1.1).contains(&rear) && (3.55..4.0).contains(&nose), "{name} {rear} {nose}");
            // A following bumper and the contour agree at 2.46 m.
            // It must clear the tail, including on a stationary steering input.
            assert!((1.3..1.8).contains(&(2.46 - rear)));
            assert_eq!(rig.column.is_some(), name != "modelyj");
            let arcs = rig.step(1., 300.);
            assert!(arcs[0] > arcs[1] && arcs[2] > arcs[3]);
            assert!(arcs[0] > arcs[2] && arcs[1] > arcs[3]);
            assert!((arcs[2] + arcs[3] - 2.).abs() < 0.01);
            assert_eq!(rig.step(-1., 300.), arcs.map(|d| -d));
            assert_eq!(rig.step(0., 300.), [0.; 4]);
            let straight = rig.transforms([0.2; 4], 0.0);
            let right = rig.transforms([0.; 4], 240.0);
            let left = rig.transforms([0.; 4], -240.0);
            for (i, &hub) in rig.hubs.iter().enumerate() {
                assert!((0.28..0.42).contains(&rig.radii[i]), "{name} {:?}", rig.radii);
                let contact = rig.contacts(&right).unwrap()[i];
                let center = contact.transform_point3(Vec3::ZERO);
                assert!((center - Vec3::new(hub.x, 0.016, hub.z)).length() < 1e-5);
                if i >= 2 { assert!((center.z + origin).abs() < 0.001); }
                assert_eq!(contact.transform_vector3(Vec3::NEG_Z).x > 0.1, i < 2);
                assert_eq!(hub.x < 0., i % 2 == 0);
                assert_eq!(hub.z < 0., i < 2);
                let j = 1 + i;
                assert!(straight[j].transform_point3(hub).distance(hub) < 1e-5);
                assert!(straight[j].transform_vector3(Vec3::Y).z < -0.4);
                if i < 2 {
                    assert!(right[j].transform_vector3(Vec3::NEG_Z).x > 0.2);
                    assert!(left[j].transform_vector3(Vec3::NEG_Z).x < -0.2);
                    assert_eq!(right[j], right[5 + i]);
                    assert_eq!(straight[5 + i], Mat4::IDENTITY);
                } else {
                    assert_eq!(right[j], Mat4::IDENTITY);
                }
            }
        }
    }
}
