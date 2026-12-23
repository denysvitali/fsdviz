//! What stands along the road, as instanced boxes. The car's view and
//! Replay's map share the remembered walls (`analysis::barriers::memory`).
//! The plain replay shows inferred guardrails: `barrier_parts` lays out
//! posts, the folded W-section, bolts and reflectors.
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
pub(crate) mod verge;

use crate::analysis::barriers::{BoxPart, EdgePoint};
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

/// The current edges packet and its place around the car.
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
fn packet<P: crate::analysis::route::Pose>(
    stream: &crate::log::model::Lists<crate::log::ObsPoint>, poses: &[P], now: f64, pose: Option<&crate::analysis::pose::PoseSample>,
) -> Option<(usize, Mat4)> {
    use crate::analysis::pose::{crosses_pose_gap, pose_at, relative};
    use crate::analysis::route::route_index;
    let i = stream.index_at(now)?;
    let stamp = stream.time(i);
    let age = now - stamp;
    let from = route_index(poses, stamp);
    if age >= 1.5 || from.is_none() && age >= 0.1 || from.is_some() && crosses_pose_gap(poses, from, route_index(poses, now)) { return None; }
    Some((i, packet_frame(&relative(pose_at(poses, stamp).as_ref(), pose))))
}

/// A remembered wall taking over from the one shown before: where that was,
/// or the same place at the foot of a new one.
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
struct Rising {
    from: Vec<EdgePoint>,
    to: Vec<EdgePoint>,
}

/// Joins the walls of two states of the roadside, both in the frame of the
/// new one. They differ by centimetres where both know a wall.
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
fn rising(old: &[Vec<EdgePoint>], new: &[Vec<EdgePoint>]) -> Vec<Rising> {
    let nearest = |runs: &[Vec<EdgePoint>], p: &EdgePoint| {
        runs.iter().flat_map(|r| r.windows(2)).filter_map(|w| {
            let (a, b) = (w[0], w[1]);
            let (x, z) = (b.x - a.x, b.z - a.z);
            let t = (((p.x - a.x) * x + (p.z - a.z) * z) / (x * x + z * z).max(1e-9)).clamp(0., 1.);
            let q = EdgePoint { x: a.x + t * x, z: a.z + t * z, h: a.h + t * (b.h - a.h) };
            let d = (p.x - q.x).hypot(p.z - q.z);
            (d < 0.8).then_some((d, q))
        }).min_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, q)| q)
    };
    let foot = |p: &EdgePoint| EdgePoint { h: 0., ..*p };
    let mut out: Vec<_> = new.iter().map(|run| Rising { from: run.iter().map(|p| nearest(old, p).unwrap_or(foot(p))).collect(), to: run.clone() }).collect();
    for run in old {
        for gone in run.chunk_by(|a, b| nearest(new, a).is_none() && nearest(new, b).is_none()).filter(|c| c.len() > 1) {
            out.push(Rising { from: gone.to_vec(), to: gone.iter().map(foot).collect() });
        }
    }
    out
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub use gpu::Barriers;

#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod gpu {
    use super::*;
    use crate::analysis::barriers::memory::Roadside;
    use crate::analysis::barriers::{barrier_parts, off_tracks, rail_parts, wall_parts, walls, CAP, WALL};
    use crate::analysis::guard_rail::{guard_rail, POST};
    use crate::analysis::pose::{relative, with_poses};
    use crate::analysis::world::Section;
    use crate::render::frame::{Frame, Toggle};
    use crate::render::layers::traffic_mesh::{set_instances, unit_box};
    use crate::render::material::{Lamp, MaterialParams};
    use crate::render::model::GpuModel;
    use crate::render::quality::{Quality, SceneryDetail};
    use crate::render::renderer::{ModelId, Renderer};
    use crate::render::uniforms::Instance;
    use std::rc::Rc;

    /// What the parts were last laid out for.
    #[derive(Clone, Copy, PartialEq)]
    enum Key {
        Section(u64),
        Packet(usize),
    }

    /// One state of the roadside as drawn.
    struct Side {
        of: Rc<Roadside>,
        mask: verge::Mask,
        banks: Rc<[verge::Bank]>,
    }

    #[derive(Default)]
    pub struct Barriers {
        model: Option<ModelId>,
        instances: Vec<Instance>,
        rails: Option<((Key, bool, bool), Vec<BoxPart>)>,
        sides: [Option<Side>; 2],
        /// The state `walls` lead to, and whether they include low kerbs.
        shown: Option<(Rc<Roadside>, bool)>,
        walls: Vec<Rising>,
    }

    impl Barriers {
        pub fn reset_history(&mut self) {
            self.rails = None;
        }

        pub fn update(&mut self, r: &mut Renderer, f: &Frame, section: Option<&Section>) {
            let live = r.live.is_some();
            // Finished rails for Replay's map, plain ones elsewhere.
            let mapped = cfg!(target_arch = "wasm32") && r.recorded.is_some();
            let shown = f.layers.has(if live { Toggle::Contours } else { Toggle::Barriers }) && !f.layers.raw_raster();
            r.rails.clear();
            r.kerbs = [None, None];
            // Never infer a Live roadside from lane layout.
            let known = shown && (live || mapped) && self.remembered(r, f, !mapped);
            if shown && !live && !known { self.packet(r, f, section, mapped); }
            // Native warms empty instance pools before the first frame.
            if cfg!(feature = "native") || !self.instances.is_empty() || self.model.is_some() {
                let id = *self.model.get_or_insert_with(|| {
                    // Galvanised and dull, so it still reads at night.
                    let (metallic, roughness) = if crate::render::quality::BROWSER_DETAIL { (0.12, 0.5) } else { (0.35, 0.42) };
                    let steel = MaterialParams {
                        paint: true, metallic, roughness, env: 1.0,
                        lamp: Lamp { surface: Lamp::ROADSIDE, ..Default::default() }, ..Default::default()
                    };
                    let up = r.uploader();
                    r.add_model(GpuModel::from_part(&up, &unit_box(), steel))
                });
                set_instances(r, id, &self.instances);
                self.instances.clear();
            }
        }

        /// The walls, kerbs and planting of everything driven past lately.
        /// The car's display can have a bare `floor`. False where the car has
        /// seen nothing yet.
        fn remembered(&mut self, r: &mut Renderer, f: &Frame, floor: bool) -> bool {
            let Some(pose) = f.pose else { return false };
            let ground = !f.layers.has(Toggle::SignalsOnly)
                && (f.layers.has(Toggle::Aerial) || r.display_mode.uses_map() && f.layers.has(Toggle::RealBuildings))
                && r.scenery_detail() != SceneryDetail::Off && !f.log.route.is_empty();
            let mut memory = f.roadside.borrow_mut();
            memory.follow(f.log, f.time);
            let (old, new, u) = match memory.at(f.time) {
                // Not yet on its way in: there is time to lay it out next frame.
                [Some((old, _)), Some((_, 0.))] => (None, old, 1.),
                [old, Some((new, u))] => (old, new, u),
                _ => { self.shown = None; return false }
            };
            let place = |of: &Roadside| packet_frame(&relative(Some(&of.origin), Some(&pose)));
            if ground {
                // A state keeps its slot, and with it its texture on the GPU.
                let slot = |sides: &[Option<Side>; 2], of: &Rc<Roadside>| sides.iter().position(|s| s.as_ref().is_some_and(|s| Rc::ptr_eq(&s.of, of)));
                let mut free = old.as_ref().and_then(|o| slot(&self.sides, &o.0)).map_or(0, |i| 1 - i);
                for (of, opacity) in old.iter().map(|o| (&o.0, o.1)).chain([(&new, u)]).filter(|s| s.1 > 0.) {
                    let i = slot(&self.sides, of).unwrap_or_else(|| {
                        self.sides[free] = Some(Side { of: of.clone(), mask: verge::raster(&of.outline), banks: verge::banks(of) });
                        free
                    });
                    free = 1 - i;
                    let side = self.sides[i].as_ref().unwrap();
                    r.kerbs[i] = Some(verge::Placement { mask: side.mask.clone(), banks: side.banks.clone(), frame: place(of), opacity });
                }
            }
            // Only a bare floor needs its kerbs drawn as well.
            let low = floor && !ground;
            if !self.shown.as_ref().is_some_and(|(of, on)| Rc::ptr_eq(of, &new) && *on == low) {
                let before = old.as_ref().map_or(vec![], |(old, _)| {
                    let step = packet_frame(&relative(Some(&old.origin), Some(&new.origin)));
                    let mut before = walls(&old.outline, low);
                    for p in before.iter_mut().flatten() {
                        let q = step.transform_point3(Vec3::new(p.x as f32, 0., p.z as f32));
                        (p.x, p.z) = (q.x.into(), q.z.into());
                    }
                    before
                });
                self.walls = rising(&before, &walls(&new.outline, low));
                self.shown = Some((new.clone(), low));
            }
            let u = f64::from(u);
            let now: Vec<Vec<_>> = self.walls.iter().map(|w| w.from.iter().zip(&w.to).map(|(a, b)| {
                EdgePoint { x: a.x + (b.x - a.x) * u, z: a.z + (b.z - a.z) * u, h: a.h + (b.h - a.h) * u }
            }).collect()).collect();
            let frame = place(&new);
            r.rails.extend(now.iter().flatten().map(|p| frame.transform_point3(Vec3::new(p.x as f32, 0., p.z as f32))).map(|p| glam::Vec2::new(p.x, p.z)));
            self.place(&wall_parts(now, f.quality == Quality::Fast), frame);
            // Without scans the car drives out of what it remembers.
            (new.origin.east - pose.east).hypot(new.origin.north - pose.north) < 20.
        }

        /// Illustrative guard rails of one packet, or of the lane estimate.
        fn packet(&mut self, r: &mut Renderer, f: &Frame, section: Option<&Section>, mapped: bool) {
            let stream = &f.log.edges;
            let at = if let Some(s) = section {
                Some((Key::Section(s.revision), packet_frame(&relative(Some(&s.origin), f.pose.as_ref()))))
            } else {
                with_poses!(f.poses, p => packet(stream, p, f.time, f.pose.as_ref())).map(|(i, m)| (Key::Packet(i), m))
            };
            let Some((key, frame)) = at else { return };
            let key = (key, f.quality == Quality::Fast, mapped);
            let parts = match self.rails.take().filter(|(k, _)| *k == key) {
                Some((_, parts)) => parts,
                None => match (section, key.0) {
                    (Some(s), _) if mapped => guard_rail(crate::render::layers::lane_road::rails(s)),
                    (Some(s), _) => rail_parts(crate::render::layers::lane_road::rails(s), key.1),
                    (None, Key::Packet(i)) => {
                        // As of the packet, without the returns off road users.
                        let tracks = f.log.tracks.sample(stream.time(i)).map_or(&[][..], |j| f.log.tracks.items(j));
                        barrier_parts(&off_tracks(stream.items(i), tracks), key.1)
                    }
                    _ => vec![],
                }
            };
            if mapped {
                r.rails.extend(parts.iter().filter(|p| p.color == POST).map(|p| (frame * part_matrix(p)).w_axis).map(|p| glam::Vec2::new(p.x, p.z)));
            }
            self.place(&parts, frame);
            self.rails = Some((key, parts));
        }

        fn place(&mut self, parts: &[BoxPart], frame: Mat4) {
            self.instances.extend(parts.iter().map(|p| {
                let m = part_matrix(p);
                let mut instance = Instance::new(frame * m).with_tint(p.color);
                if matches!(p.color, WALL | CAP) { instance.lamps[3] = 255; }
                if p.color == WALL { instance.lamps[0] = 255; }
                // The height picks the material (scene.wgsl).
                let top = m.w_axis.y + 0.5 * m.y_axis.y;
                [instance.lamps[1], instance.lamps[2]] = [p.tall as f32, top].map(|h| (h * 255. / 4.).round() as u8);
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

    #[test]
    fn a_packet_stays_on_the_road_until_it_is_stale_or_the_poses_break() {
        let mut edges = Lists::default();
        edges.stage(ObsPoint { x: 12., y: 5., z: 0.8, color: 0 }).unwrap();
        edges.commit(1., ());
        let mut route: Vec<PoseSample> = (0..=60).map(|i| test_pose(i as f64 * 0.05, i as f64 * 0.5, 0., 0., i == 0)).collect();
        let get = |r: &[PoseSample], t| packet(&edges, r, t, pose_at(r, t).as_ref());
        let (i, m) = get(&route, 1.5).unwrap();
        assert!(i == 0 && (m.w_axis.z - 5.).abs() < 1e-5);
        assert!(get(&route, 0.9).is_none() && get(&route, 2.5).is_none());
        route[25].gap = true;
        assert!(get(&route, 1.2).is_some() && get(&route, 1.5).is_none());
    }

    #[test]
    fn a_wall_moves_grows_and_sinks_without_a_second_face() {
        let wall = |from: i32, to: i32, x: f64| (from..to).map(|z| EdgePoint { x, z: z.into(), h: 1.4 }).collect::<Vec<_>>();
        let [both, gone] = &rising(&[wall(0, 20, 3.)], &[wall(-6, 11, 3.05)])[..] else { panic!() };
        // Known: slides over. Newly seen: rises out of the ground in place.
        assert!(both.from[6..].iter().all(|p| (p.x, p.h) == (3., 1.4)) && both.to.iter().all(|p| p.x == 3.05));
        assert!(both.from[..5].iter().all(|p| (p.x, p.h) == (3.05, 0.)));
        assert!(gone.from.iter().all(|p| p.z > 10. && p.h == 1.4) && gone.to.iter().all(|p| p.h == 0.));
        // One further off is another wall.
        assert_eq!(rising(&[wall(0, 9, 3.)], &[wall(0, 9, 4.)]).len(), 2);
    }
}
