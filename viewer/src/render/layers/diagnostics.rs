//! Raw replay observations. Never connect planner points into an inferred path.
use super::barriers::packet_frame;
use crate::analysis::pose::{crosses_pose_gap, pose_at, relative, PoseSample};
use crate::analysis::route::{route_index, Pose};
use crate::log::{Lists, Log, ObsPoint, Series, VolumeHead};
use crate::render::uniforms::Instance;
use crate::ui::layers::{Layer, Layers};
use glam::{Mat4, Vec3};

const SOURCES: [Layer; 10] = [
    Layer::LinePoints, Layer::Lagu, Layer::Edges, Layer::Planner,
    Layer::Destination, Layer::Furniture, Layer::Objects, Layer::Centers, Layer::Volume, Layer::Grid,
];

struct Sample<'a, P> {
    now: f64,
    route: &'a [P],
    pose: Option<&'a PoseSample>,
}

impl<P: Pose> Sample<'_, P> {
    fn packet<H, T>(&self, stream: &Series<H, T>) -> Option<(usize, Mat4)> {
        let i = stream.sample(self.now)?;
        let t = stream.time(i);
        if crosses_pose_gap(self.route, route_index(self.route, t), route_index(self.route, self.now)) {
            return None;
        }
        let at = pose_at(self.route, t);
        if (at.is_none() || self.pose.is_none()) && self.now - t >= 0.1 {
            return None;
        }
        Some((i, packet_frame(&relative(at.as_ref(), self.pose))))
    }

    fn observations<T: Copy + Into<ObsPoint>>(&self, layers: Layers, layer: Layer, stream: &Lists<T>, out: &mut Vec<Instance>) {
        if !layers.has(layer) { return; }
        let Some((i, frame)) = self.packet(stream) else { return };
        for &point in stream.items(i) {
            let p = point.into();
            let (size, color) = match layer {
                Layer::Planner => (0.12, 0x18e6ff),
                Layer::Destination => (0.42, 0xff68ea),
                Layer::Furniture if p.color == 5 => (0.3, 0xffbb38),
                Layer::Furniture => (0.3, 0xab75ff),
                _ => (0.11, p.color),
            };
            dot(out, frame, Vec3::new(-p.y, p.z.max(0.07), -p.x), size, color);
        }
    }

    fn draw(&self, log: &Log, layers: Layers, out: &mut Vec<Instance>) {
        use Layer::*;
        if layers.has(Grid) {
            // Clear the aerial imagery plane (AERIAL_Y = 0.04 m).
            for n in -10..=10 {
                let offset = n as f32 * 5.;
                let color = if n == 0 { 0x52a4e4 } else { 0x8796a8 };
                for (at, size) in [
                    (Vec3::new(offset, 0.07, 0.), Vec3::new(0.065, 0.01, 100.)),
                    (Vec3::new(0., 0.07, offset), Vec3::new(100., 0.01, 0.065)),
                ] {
                    let m = Mat4::from_translation(at) * Mat4::from_scale(size);
                    out.push(Instance::new(m).with_tint(color));
                }
            }
        }
        self.observations(layers, LinePoints, &log.line_points, out);
        self.observations(layers, Lagu, &log.lagu, out);
        self.observations(layers, Edges, &log.edges, out);
        self.observations(layers, Planner, &log.planner, out);
        self.observations(layers, Destination, &log.destination, out);
        self.observations(layers, Furniture, &log.furniture, out);
        if layers.has(Objects) {
            if let Some((i, frame)) = self.packet(&log.objects) {
                for p in log.objects.items(i) {
                    // A hollow marker keeps the reported location visible.
                    let center = Vec3::new(-p.y, p.height, -p.x);
                    if center.length_squared() >= 300. * 300. || out.len() + 4 > 60_000 { continue; }
                    for edge in 0..4 {
                        let angle = (edge as f32 + 0.5) * std::f32::consts::FRAC_PI_2;
                        let m = frame * Mat4::from_translation(center) * Mat4::from_rotation_z(angle)
                            * Mat4::from_translation(Vec3::Y * 0.18)
                            * Mat4::from_scale(Vec3::new(0.4, 0.05, 0.05));
                        out.push(Instance::new(m).with_tint(0x1be7bf));
                    }
                }
            }
        }
        if layers.has(Centers) {
            let lanes = &log.lanes;
            if let Some((i, frame)) = self.packet(&lanes.packets) {
                for lane in lanes.packets.items(i) {
                    for p in lanes.lines(lane)[0] {
                        dot(out, frame, Vec3::new(-p.y, 0.08, -p.x), 0.15, if lane.ego { 0x00ddff } else { 0xffbc40 });
                    }
                }
            }
        }
        if layers.has(Volume) {
            let stream = &log.volumes;
            if let Some((i, frame)) = self.packet(stream) {
                cells(stream.head(i), stream.items(i), |point, size| {
                    if point.length_squared() < 300. * 300. && out.len() < 60_000 {
                        let m = frame * Mat4::from_translation(point) * Mat4::from_scale(size);
                        out.push(Instance::new(m).with_tint(if point.y > 1. { 0xffad35 } else { 0x49b6ff }));
                    }
                });
            }
        }
    }
}

fn dot(out: &mut Vec<Instance>, frame: Mat4, point: Vec3, size: f32, color: u32) {
    if point.length_squared() < 300. * 300. && out.len() < 60_000 {
        let m = frame * Mat4::from_translation(point) * Mat4::from_scale(Vec3::splat(size));
        out.push(Instance::new(m).with_tint(color));
    }
}

// Columns go right, rows back, layers up.
fn cells(head: &VolumeHead, runs: &[u16], mut emit: impl FnMut(Vec3, Vec3)) {
    let [rows, cols, depth] = head.grid.map(usize::from);
    if rows == 0 || cols == 0 || depth == 0 { return; }
    let step = Vec3::from_array(head.extent_cm.map(f32::from)) / Vec3::new(cols as f32, rows as f32, depth as f32);
    let size = Vec3::new(step.x, step.z, step.y) * 0.01;
    let origin = Vec3::from_array(head.origin_cm.map(f32::from));
    let mut at = 0usize;
    let mut remaining = 20_000;
    for run in runs.chunks_exact(2) {
        at += run[0] as usize;
        for _ in 0..run[1] {
            if remaining == 0 { return; }
            let cell = Vec3::new((at % cols) as f32, (at / cols % rows) as f32, (at / cols / rows) as f32);
            let p = ((cell + Vec3::splat(0.5)) * step - origin) * 0.01;
            emit(Vec3::new(p.x, p.z, p.y), size);
            remaining -= 1;
            at += 1;
        }
    }
}

#[cfg(target_arch = "wasm32")]
pub(super) mod gpu {
    use super::*;
    use crate::analysis::pose::with_poses;
    use crate::render::frame::{Frame, SceneLayer};
    use crate::render::layers::traffic_mesh::{set_instances, unit_box, unlit};
    use crate::render::material::MaterialParams;
    use crate::render::model::GpuModel;
    use crate::render::renderer::{ModelId, Renderer};

    #[derive(Default)]
    pub struct Diagnostics {
        id: Option<ModelId>,
        last: Option<(f64, u64, Layers)>,
        points: Vec<Instance>,
    }

    impl SceneLayer for Diagnostics {
        fn name(&self) -> &'static str { "diagnostics" }

        fn reset_history(&mut self) { self.last = None; }

        fn update(&mut self, r: &mut Renderer, f: &Frame) {
            let key = (f.time, f.records, f.layers);
            if self.last == Some(key) { return; }
            self.last = Some(key);
            self.points.clear();
            if SOURCES.iter().any(|&l| f.layers.has(l)) {
                with_poses!(f.poses, route => Sample { now: f.time, route, pose: f.pose.as_ref() }
                    .draw(f.log, f.layers, &mut self.points));
            }
            if self.points.is_empty() && self.id.is_none() { return; }
            let id = *self.id.get_or_insert_with(|| {
                let material = MaterialParams { paint: true, ..unlit(false) };
                r.add_model(GpuModel::from_part(&r.uploader(), &unit_box(), material))
            });
            set_instances(r, id, &self.points);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::log::PlanarPoint;

    #[test]
    fn diagnostics_are_opt_in_and_expire_on_seek() {
        let mut log = Log::default();
        log.planner.stage(PlanarPoint { x_cm: 200, y_cm: 100, color: 0 }).unwrap();
        log.planner.commit(1., ());
        let view = |now, layers| {
            let mut dots = vec![];
            Sample::<PoseSample> { now, route: &[], pose: None }.draw(&log, layers, &mut dots);
            dots
        };
        let off = Layers::default();
        assert!(SOURCES.iter().all(|&layer| !off.has(layer)));
        assert!(view(1., off).is_empty());
        let grid = view(1., off.toggle(Layer::Grid));
        assert_eq!(grid.len(), 42);
        assert_eq!(grid[2].position().x - grid[0].position().x, 5.);
        let on = off.toggle(Layer::Planner);
        assert_eq!(view(1., on)[0].position(), Vec3::new(-1., 0.07, -2.));
        assert!(view(0.9, on).is_empty());
        assert!(view(1.5, on).is_empty());
    }

    #[test]
    fn packed_volume_uses_cell_centres_and_skips() {
        let head = VolumeHead { grid: [2, 2, 2], extent_cm: [200; 3], origin_cm: [100; 3], occupied: 2 };
        let mut points = vec![];
        cells(&head, &[1, 1, 4, 1], |p, size| {
            assert_eq!(size, Vec3::ONE);
            points.push(p);
        });
        assert_eq!(points, [Vec3::new(0.5, -0.5, -0.5), Vec3::new(-0.5, 0.5, 0.5)]);
    }
}
