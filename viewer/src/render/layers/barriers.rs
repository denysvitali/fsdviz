//! Inferred guardrails: `analysis::barriers::barrier_parts` lays out posts, the
//! folded W-section, bolts and reflectors as unit boxes; this draws them
//! as instanced boxes. Live places the last two observed strips in the
//! current pose and blends their visibility. Never cross a pose gap.
use crate::analysis::barriers::BoxPart;
use crate::analysis::pose::Relative;
use glam::{EulerRot, Mat4, Vec3};

/// The scene transform of an edges packet seen from the playhead pose
/// (scene.ts: position (dx, 0, dz), rotation atan2(s, c)).
pub fn packet_frame(r: &Relative) -> Mat4 {
    Mat4::from_translation(Vec3::new(r.dx as f32, 0.0, r.dz as f32)) * Mat4::from_rotation_y(r.s.atan2(r.c) as f32)
}

/// One part's unit-box transform (Euler YXZ like three.js).
pub fn part_matrix(p: &BoxPart) -> Mat4 {
    let rotation = glam::Quat::from_euler(EulerRot::YXZ, p.yaw as f32, p.pitch as f32, p.roll as f32);
    let scale = Vec3::new(p.scale[0] as f32, p.scale[1] as f32, p.scale[2] as f32);
    let position = Vec3::new(p.position[0] as f32, p.position[1] as f32, p.position[2] as f32);
    Mat4::from_scale_rotation_translation(scale, rotation, position)
}

/// Register the two scans separately so a moving camera cannot drag an
/// old strip with it. Blending changes only visibility at measured points.
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
fn packets<P: crate::analysis::route::Pose>(
    stream: &crate::log::model::Lists<crate::log::ObsPoint>, poses: &[P], now: f64,
    pose: Option<&crate::analysis::pose::PoseSample>, live: bool,
) -> [Option<(usize, Mat4, f32)>; 2] {
    use crate::analysis::barriers::EDGE_LIFETIME;
    use crate::analysis::pose::{crosses_pose_gap, pose_at, relative};
    use crate::analysis::route::route_index;
    const FADE: f64 = 0.16;
    let Some(i) = stream.index_at(now) else { return [None; 2] };
    let frame = |j| {
        let stamp = stream.time(j);
        let age = now - stamp;
        if age >= EDGE_LIFETIME { return None; }
        match route_index(poses, stamp) {
            None if age >= 0.1 => return None,
            Some(k) if crosses_pose_gap(poses, Some(k), route_index(poses, now)) => return None,
            _ => {}
        }
        let source = pose_at(poses, stamp);
        let registered = source.is_some() && pose.is_some();
        if !registered && (j != i || (live && age >= 0.1)) { return None; }
        let m = packet_frame(&relative(source.as_ref(), pose));
        let opacity = if live { ((EDGE_LIFETIME - age) / FADE).min(1.) as f32 } else { 1. };
        Some((m, opacity, registered))
    };
    let Some((m, opacity, registered)) = frame(i) else { return [None; 2] };
    let current = [None, Some((i, m, opacity))];
    let age = now - stream.time(i);
    if !live || !registered || age >= FADE || i == 0 || stream.items(i).is_empty() {
        return current;
    }
    let interval = stream.time(i) - stream.time(i - 1);
    if !(FADE..EDGE_LIFETIME).contains(&interval) { return current; }
    let Some((old, alpha, _)) = frame(i - 1) else { return current };
    // Two linear alpha ramps expose 25% of the asphalt halfway through
    // a continuous strip. Cubic ramps keep the leak below 2%.
    let u = (age / FADE.min(EDGE_LIFETIME - interval)).min(1.) as f32;
    let t = u * u * (3. - 2. * u);
    [Some((i - 1, old, alpha * (1. - t.powi(3)))), Some((i, m, 1. - (1. - t).powi(3)))]
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub use gpu::Barriers;

#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod gpu {
    use super::*;
    use crate::analysis::barriers::{barrier_parts, observed_parts, off_tracks, rail_parts, raised_edges};
    use crate::analysis::guard_rail::{guard_rail, turn_over, POST};
    use crate::analysis::pose::{relative, with_poses};
    use crate::analysis::world::Section;
    use crate::render::frame::{Frame, Toggle};
    use crate::render::layers::traffic_mesh::{set_instances, unit_box, unit_strip};
    use crate::render::material::{Alpha, MaterialParams};
    use crate::render::model::GpuModel;
    use crate::render::quality::Quality;
    use crate::render::renderer::{ModelId, Renderer};
    use crate::render::uniforms::Instance;

    #[derive(Default)]
    struct Batch {
        model: Option<ModelId>,
        instances: Vec<Instance>,
    }

    impl Batch {
        fn submit(&mut self, r: &mut Renderer, alpha: Alpha) {
            // Native warms empty instance pools before the first frame.
            // Include both materials to avoid compiling on the first live strip.
            if !cfg!(feature = "native") && self.instances.is_empty() && self.model.is_none() { return; }
            let id = *self.model.get_or_insert_with(|| {
                let up = r.uploader();
                // Galvanised and dull, so it still reads at night.
                let (metallic, roughness) = if cfg!(target_arch = "wasm32") { (0.12, 0.5) } else { (0.35, 0.42) };
                let steel = MaterialParams {
                    paint: true, metallic, roughness, env: 1.0, alpha, ..Default::default()
                };
                let mesh = if alpha == Alpha::Batched { unit_strip() } else { unit_box() };
                r.add_model(GpuModel::from_part(&up, &mesh, steel))
            });
            set_instances(r, id, &self.instances);
            self.instances.clear();
        }
    }

    #[derive(Default)]
    struct Layout {
        key: Option<(usize, bool, Option<u64>, bool, bool)>,
        parts: Vec<(Mat4, u32)>,
    }

    #[derive(Default)]
    pub struct Barriers {
        scans: [Layout; 2],
        solid: Batch,
        fading: Batch,
    }

    impl Barriers {
        pub fn reset_history(&mut self) {
            for s in &mut self.scans { s.key = None; }
        }

        pub fn update(&mut self, r: &mut Renderer, f: &Frame, section: Option<&Section>) {
            let live = r.live.is_some();
            let layer = if live { Toggle::Contours } else { Toggle::Barriers };
            // Never infer a Live roadside from lane layout or past traffic.
            let section = section.filter(|_| !live);
            let stream = &f.log.edges;
            let visible = if !f.layers.has(layer) || f.layers.raw_raster() {
                [None; 2]
            } else if let Some(s) = section {
                [None, Some((0, packet_frame(&relative(Some(&s.origin), f.pose.as_ref())), 1.))]
            } else {
                with_poses!(f.poses, p => packets(stream, p, f.time, f.pose.as_ref(), live))
            };
            let fast = f.quality == Quality::Fast;
            // Finished rails for Replay's map, bare bands on the car's display.
            let mapped = cfg!(target_arch = "wasm32") && r.recorded.is_some();
            r.rails.clear();
            // Edge returns as of their packet, without those off road users.
            let returns = |i| {
                let tracks = f.log.tracks.sample(stream.time(i)).map_or(&[][..], |j| f.log.tracks.items(j));
                off_tracks(stream.items(i), tracks)
            };
            let mut visible = visible;
            if let (true, [Some((i, was, _)), Some((j, frame, u))]) = (mapped, visible) {
                // Two crossfading scans would show one rail twice.
                visible = [None; 2];
                let step = frame.inverse() * was;
                let mut old = raised_edges(&returns(i));
                for p in old.iter_mut().flatten() {
                    let q = step.transform_point3(Vec3::new(p.x as f32, 0., p.z as f32));
                    (p.x, p.z) = (q.x.into(), q.z.into());
                }
                for (runs, opacity) in turn_over(old, raised_edges(&returns(j)), u.into()) {
                    let parts: Vec<_> = guard_rail(runs).iter().map(|p| (part_matrix(p), p.color)).collect();
                    self.place(r, &parts, frame, opacity as f32, true);
                }
            }
            for (i, frame, opacity) in visible.into_iter().flatten() {
                if opacity <= 0. { continue; }
                let layout = &mut self.scans[i % 2];
                let key = (i, fast, section.map(|s| s.revision), live, mapped);
                if layout.key != Some(key) {
                    layout.key = Some(key);
                    let parts = match section {
                        _ if mapped => guard_rail(section.map_or_else(|| raised_edges(&returns(i)), crate::render::layers::lane_road::rails)),
                        Some(s) => rail_parts(crate::render::layers::lane_road::rails(s), fast),
                        None if live => observed_parts(&returns(i)),
                        None => barrier_parts(&returns(i), fast),
                    };
                    layout.parts = parts.iter().map(|p| (part_matrix(p), p.color)).collect();
                }
                let parts = std::mem::take(&mut layout.parts);
                self.place(r, &parts, frame, opacity, mapped);
                self.scans[i % 2].parts = parts;
            }
            self.solid.submit(r, Alpha::Opaque);
            self.fading.submit(r, Alpha::Batched);
        }

        /// Queues parts, and reports the posts of rails the map would repeat.
        fn place(&mut self, r: &mut Renderer, parts: &[(Mat4, u32)], frame: Mat4, opacity: f32, mapped: bool) {
            if opacity <= 0. { return; }
            if mapped {
                let posts = parts.iter().filter(|(_, color)| *color == POST);
                r.rails.extend(posts.map(|(m, _)| (frame * *m).w_axis).map(|p| glam::Vec2::new(p.x, p.z)));
            }
            let batch = if opacity < 1. { &mut self.fading } else { &mut self.solid };
            batch.instances.extend(parts.iter().map(|&(m, c)| {
                let mut instance = Instance::new(frame * m).with_tint(c);
                instance.tint[3] = opacity;
                instance
            }));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::pose::{pose_at, test_pose, PoseSample};
    use crate::log::{model::Lists, ObsPoint};

    fn scans() -> Lists<ObsPoint> {
        let mut edges = Lists::default();
        for t in [0., 1.] {
            edges.stage(ObsPoint { x: 12., y: 5., z: 0.8, color: 0 }).unwrap();
            edges.commit(t, ());
        }
        edges
    }

    fn route() -> Vec<PoseSample> {
        (0..=60).map(|i| test_pose(i as f64 * 0.05, i as f64 * 0.5, 0., 0., i == 0)).collect()
    }

    #[test]
    fn roadside_blends_only_live_and_keeps_both_scans_registered() {
        let edges = scans();
        let r = route();
        let get = |time, live| packets(&edges, &r, time, pose_at(&r, time).as_ref(), live);
        let [Some((0, old, a)), Some((1, new, b))] = get(1.08, true) else { panic!() };
        assert!((old.w_axis.z - new.w_axis.z - 10.).abs() < 1e-5);
        assert!((0.7..1.).contains(&a) && (0.7..1.).contains(&b));
        assert!(b + (1. - b) * a > 0.98);
        assert!(matches!(get(1.08, false), [None, Some((1, _, 1.))]));
        assert!(matches!(get(1.2, true), [None, Some((1, _, 1.))]));
        assert!(matches!(get(0.95, true), [None, Some((0, _, 1.))]));
        assert!(matches!(get(2.42, true), [None, Some((1, _, a))] if (0.4..0.6).contains(&a)));
        assert_eq!(get(2.5, true), [None; 2]);
    }

    #[test]
    fn a_late_update_finishes_before_expiry_and_a_burst_uses_the_latest_scan() {
        let mut edges = scans();
        let r = route();
        let p = edges.items(0)[0];
        for t in [2.45, 2.55] {
            edges.stage(p).unwrap();
            edges.commit(t, ());
        }
        let get = |t| packets(&edges, &r, t, pose_at(&r, t).as_ref(), true);
        assert!(matches!(get(2.475), [Some((1, _, a)), Some((2, _, b))] if a < 0.2 && b > 0.8));
        assert!(matches!(get(2.5), [None, Some((2, _, 1.))]));
        assert!(matches!(get(2.55), [None, Some((3, _, 1.))]));
    }

    #[test]
    fn pose_gap_and_empty_scan_clear_the_previous_roadside() {
        let mut edges = scans();
        edges.commit(2., ());
        let mut r = route();
        r[16].gap = true;
        let get = |edges, t| packets(edges, &r, t, pose_at(&r, t).as_ref(), true);
        assert_eq!(get(&edges, 0.9), [None; 2]);
        assert!(matches!(get(&edges, 1.), [None, Some((1, _, 1.))]));
        assert!(matches!(get(&edges, 2.), [None, Some((2, _, 1.))]));
    }
}
