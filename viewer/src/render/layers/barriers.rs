//! Inferred guardrails: `analysis::barriers::barrier_parts` lays out posts, the
//! folded W-section, bolts and reflectors as unit boxes; this draws them
//! as instanced boxes. Live places the last two observed strips in the
//! current pose and blends overlapping faces. Never cross a pose gap.
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
pub(crate) mod verge;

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
/// old strip with it. Blend in the newer packet’s frame.
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
fn packets<P: crate::analysis::route::Pose>(
    stream: &crate::log::model::Lists<crate::log::ObsPoint>, poses: &[P], now: f64,
    pose: Option<&crate::analysis::pose::PoseSample>, live: bool,
) -> [Option<(usize, Mat4, f32)>; 2] {
    use crate::analysis::barriers::edge_lifetime;
    use crate::analysis::pose::{crosses_pose_gap, pose_at, relative};
    use crate::analysis::route::route_index;
    const FADE: f64 = 0.16;
    let Some(i) = stream.index_at(now) else { return [None; 2] };
    // Slow dense scans can be nearly two seconds apart on turns. Only
    // hold them longer if both poses are known in the same segment.
    let life = |j| edge_lifetime(if live { stream.items(j).len() } else { 0 });
    let frame = |j| {
        let stamp = stream.time(j);
        let age = now - stamp;
        if age >= life(j) { return None; }
        match route_index(poses, stamp) {
            None if age >= 0.1 => return None,
            Some(k) if crosses_pose_gap(poses, Some(k), route_index(poses, now)) => return None,
            _ => {}
        }
        let source = pose_at(poses, stamp);
        let registered = source.is_some() && pose.is_some();
        if !registered && (j != i || (live && age >= 0.1)) { return None; }
        let m = packet_frame(&relative(source.as_ref(), pose));
        let opacity = if live { ((life(j) - age) / FADE).min(1.) as f32 } else { 1. };
        Some((m, opacity, registered))
    };
    let Some((m, opacity, registered)) = frame(i) else { return [None; 2] };
    let current = [None, Some((i, m, opacity))];
    let age = now - stream.time(i);
    if !live || !registered || age >= FADE || i == 0 || stream.items(i).is_empty() {
        return current;
    }
    let interval = stream.time(i) - stream.time(i - 1);
    let previous_life = life(i - 1);
    if !(FADE..previous_life).contains(&interval) { return current; }
    let Some((old, alpha, _)) = frame(i - 1) else { return current };
    // Two linear alpha ramps expose 25% of the asphalt halfway through
    // a continuous strip. Cubic ramps keep the leak below 2%.
    let u = (age / FADE.min(previous_life - interval)).min(1.) as f32;
    let t = u * u * (3. - 2. * u);
    [Some((i - 1, old, alpha * (1. - t.powi(3)))), Some((i, m, 1. - (1. - t).powi(3)))]
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub use gpu::Barriers;

#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod gpu {
    use super::*;
    use crate::analysis::barriers::{barrier_parts, observed_bands, observed_edges, off_tracks, rail_parts, raised_edges, street_edges, EdgePoint, CAP, WALL};
    use crate::analysis::guard_rail::{guard_rail, turn_over, POST};
    use crate::analysis::pose::{relative, with_poses};
    use crate::analysis::world::Section;
    use crate::render::frame::{Frame, Toggle};
    use crate::render::layers::traffic_mesh::{set_instances, unit_box, unit_strip};
    use crate::render::material::{Alpha, Lamp, MaterialParams};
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
                let (metallic, roughness) = if crate::render::quality::BROWSER_DETAIL { (0.12, 0.5) } else { (0.35, 0.42) };
                let steel = MaterialParams {
                    paint: true, metallic, roughness, env: 1.0, alpha,
                    lamp: Lamp { surface: Lamp::ROADSIDE, ..Default::default() }, ..Default::default()
                };
                let mesh = if alpha == Alpha::Batched { unit_strip() } else { unit_box() };
                r.add_model(GpuModel::from_part(&up, &mesh, steel))
            });
            set_instances(r, id, &self.instances);
            self.instances.clear();
        }
    }

    #[derive(Clone, Copy, PartialEq)]
    struct ScanKey {
        i: usize,
        fast: bool,
        revision: Option<u64>,
        live: bool,
        mapped: bool,
        ground: bool,
    }

    #[derive(Default)]
    struct Layout {
        key: Option<ScanKey>,
        kerb: Option<verge::Mask>,
        banks: std::rc::Rc<[verge::Bank]>,
        runs: Vec<Vec<EdgePoint>>,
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
            r.kerbs = [None, None];
            let ground = live && !mapped && !f.layers.has(Toggle::SignalsOnly)
                && (f.layers.has(Toggle::Aerial) || r.display_mode.uses_map() && f.layers.has(Toggle::RealBuildings))
                && r.scenery_detail() != crate::render::quality::SceneryDetail::Off
                && f.pose.is_some() && !f.log.route.is_empty();
            // Edge returns as of their packet, without those off road users.
            let returns = |i| {
                let tracks = f.log.tracks.sample(stream.time(i)).map_or(&[][..], |j| f.log.tracks.items(j));
                off_tracks(stream.items(i), tracks)
            };
            // Bin each scan only once, including during the transition.
            let build = |runs, measured| if mapped { guard_rail(runs) } else { observed_bands(runs, measured) };
            for (i, _, _) in visible.into_iter().flatten() {
                let layout = &mut self.scans[i % 2];
                let key = ScanKey { i, fast, revision: section.map(|s| s.revision), live, mapped, ground };
                if layout.key == Some(key) { continue; }
                layout.key = Some(key);
                layout.kerb = None;
                let parts = match section {
                    Some(s) if mapped => guard_rail(crate::render::layers::lane_road::rails(s)),
                    Some(s) => rail_parts(crate::render::layers::lane_road::rails(s), fast),
                    None if live || mapped => {
                        let points = returns(i);
                        layout.runs = if mapped {
                            raised_edges(&points)
                        } else {
                            let slow = f.log.speed.sample(stream.time(i)).is_some_and(|v| v.abs() < 54.);
                            let dense = if slow { street_edges(&points) } else { vec![] };
                            if dense.is_empty() {
                                observed_edges(&points)
                            } else {
                                if ground {
                                    layout.kerb = Some(verge::raster(&dense));
                                    layout.banks = verge::banks(&dense);
                                }
                                dense
                            }
                        };
                        build(layout.runs.clone(), layout.kerb.is_some())
                    }
                    None => barrier_parts(&returns(i), fast),
                };
                layout.parts = parts.iter().map(|p| (part_matrix(p), p.color)).collect();
            }
            for (i, frame, opacity) in visible.into_iter().flatten() {
                let layout = &self.scans[i % 2];
                if let Some(mask) = &layout.kerb {
                    r.kerbs[i % 2] = Some(verge::Placement { mask: mask.clone(), banks: layout.banks.clone(), frame, opacity });
                }
            }
            if let [Some((i, was, a)), Some((j, frame, b))] = visible {
                // Fading both scans would show the same lip twice. Put
                // them in one frame before matching their shared faces.
                let step = frame.inverse() * was;
                let mut old = self.scans[i % 2].runs.clone();
                for p in old.iter_mut().flatten() {
                    let q = step.transform_point3(Vec3::new(p.x as f32, 0., p.z as f32));
                    (p.x, p.z) = (q.x.into(), q.z.into());
                }
                let new = self.scans[j % 2].runs.clone();
                for (runs, opacity) in turn_over(old, new, (b / (a + b)).into(), mapped) {
                    if runs.is_empty() || opacity <= 0. { continue; }
                    let parts: Vec<_> = build(runs, r.kerbs.iter().any(Option::is_some)).iter().map(|p| (part_matrix(p), p.color)).collect();
                    self.place(r, &parts, frame, opacity as f32, mapped);
                }
            } else if let Some((i, frame, opacity)) = visible[1] {
                let parts = std::mem::take(&mut self.scans[i % 2].parts);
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
                if matches!(c, WALL | CAP) { instance.lamps[3] = 255; }
                if c == WALL { instance.lamps[0] = 255; }
                // The height picks the material (scene.wgsl).
                instance.lamps[2] = ((m.w_axis.y + 0.5 * m.y_axis.y) * 255. / 4.).round() as u8;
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
