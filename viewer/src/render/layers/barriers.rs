//! What stands along the road, as instanced boxes. The car's view and
//! Replay's map share the remembered walls (`analysis::barriers::memory`).
//! The plain replay shows inferred guardrails: `barrier_parts` lays out
//! posts, the folded W-section, bolts and reflectors.
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
pub(crate) mod verge;

use crate::analysis::barriers::{BoxPart, EdgePoint};
use crate::analysis::barriers::outline::{Lip, FACE};
use crate::analysis::pose::{PoseSample, Relative};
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

/// Outlines of the buildings near the car, east and north in the pose plane.
#[derive(Default)]
pub struct Facades {
    outlines: Vec<Vec<[f64; 2]>>,
    /// Bumps when one arrives, leaves or moves.
    version: u32,
}

/// The map and the poses mostly agree to within this, metres. A high face
/// closer to a mapped front, and along it, is that front. So is anything at
/// its foot. Two or three metres off stand real garden walls.
const FRONT: f64 = 1.6;
const FOOT: f64 = 0.7;
/// From this height a face can be a building's.
const FRONT_HEIGHT: f32 = 1.2;

impl Facades {
    pub fn set(&mut self, outlines: Vec<Vec<[f64; 2]>>) {
        let same = |a: &[[f64; 2]], b: &[[f64; 2]]| a.len() == b.len() && a.iter().zip(b).all(|(p, q)| (p[0] - q[0]).hypot(p[1] - q[1]) < 0.3);
        if self.outlines.len() == outlines.len() && self.outlines.iter().zip(&outlines).all(|(a, b)| same(a, b)) { return; }
        self.outlines = outlines;
        self.version += 1;
    }

    /// Whether a face of this height at `p` in direction `along` belongs to
    /// a building.
    fn claims(&self, p: [f64; 2], along: [f64; 2], height: f32) -> bool {
        self.outlines.iter().any(|ring| {
            let far = |k: usize| ring.iter().all(|q| q[k] < p[k] - FRONT) || ring.iter().all(|q| q[k] > p[k] + FRONT);
            if far(0) || far(1) { return false; }
            let mut inside = false;
            let mut near = false;
            for (i, &a) in ring.iter().enumerate() {
                let b = ring[(i + 1) % ring.len()];
                let (ab, ap) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
                if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + ab[0] * ap[1] / ab[1] { inside = !inside; }
                let length = ab[0].hypot(ab[1]).max(1e-6);
                let t = ((ap[0] * ab[0] + ap[1] * ab[1]) / (length * length)).clamp(0., 1.);
                let d = (ap[0] - ab[0] * t).hypot(ap[1] - ab[1] * t);
                let parallel = (ab[0] * along[0] + ab[1] * along[1]).abs() > 0.9 * length * along[0].hypot(along[1]);
                near |= d < FOOT || d < FRONT && parallel && height > FRONT_HEIGHT;
            }
            inside || near
        })
    }

    /// `lines` around `origin` without the faces that are a building's. The
    /// road still ends there, and a kerb runs along if it does on both sides.
    /// What is left of a wall between two fronts has to be as long as any
    /// other.
    fn tell(&self, lines: &[Vec<Lip>], origin: &PoseSample) -> Vec<Vec<Lip>> {
        lines.iter().map(|line| {
            let mut out = line.clone();
            let last = line.len() - 1;
            let mut taken = vec![false; line.len()];
            for (i, p) in out.iter_mut().enumerate().filter(|(_, p)| p.height > 0.25) {
                let along = line[(i + 3).min(last)].at - line[i.saturating_sub(3)].at;
                if self.claims([origin.east + f64::from(p.at.x), origin.north - f64::from(p.at.y)], [along.x, -along.y].map(f64::from), p.height) {
                    p.height = 0.;
                    taken[i] = true;
                }
            }
            for run in out.chunk_by_mut(|a, b| (a.height > 0.25) == (b.height > 0.25)) {
                let length: f32 = run.windows(2).map(|w| w[0].at.distance(w[1].at)).sum();
                if length < FACE { run.iter_mut().for_each(|p| p.height = p.height.min(0.15)); }
            }
            let mut i = 0;
            for run in taken.chunk_by(|a, b| a == b) {
                let (from, to) = (i, i + run.len());
                i = to;
                if !run[0] { continue; }
                // The kerb gives way a few metres before a high face.
                let beside = |r: std::ops::Range<usize>| line[r].iter().fold(0_f32, |k, p| k.max(p.kerb));
                let kerb = beside(from.saturating_sub(12)..from).min(beside(to..(to + 12).min(line.len())));
                for p in &mut out[from.saturating_sub(12)..(to + 12).min(line.len())] { p.kerb = p.kerb.max(kerb); }
            }
            out
        }).collect()
    }
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub use gpu::Barriers;

#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod gpu {
    use super::*;
    use crate::analysis::barriers::memory::{Roadside, CELL, SIZE};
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

    /// One state of the roadside as drawn, told from the buildings.
    struct Side {
        of: Rc<Roadside>,
        lines: Vec<Vec<Lip>>,
        faces: Vec<Vec<Lip>>,
        mask: verge::Mask,
        banks: Rc<[verge::Bank]>,
    }

    impl Side {
        fn new(of: &Rc<Roadside>, facades: &Facades) -> Self {
            let [lines, faces] = [&of.outline.lines, &of.outline.faces].map(|l| facades.tell(l, &of.origin));
            let (mask, banks) = (verge::raster(&lines, &of.outline.known), verge::banks(lines.iter().chain(&faces)));
            Self { of: of.clone(), lines, faces, mask, banks }
        }

        /// Follows the buildings as they load. Mostly nothing changes.
        fn retell(&mut self, facades: &Facades) {
            let [lines, faces] = [&self.of.outline.lines, &self.of.outline.faces].map(|l| facades.tell(l, &self.of.origin));
            if lines != self.lines || faces != self.faces { *self = Self::new(&self.of, facades); }
        }
    }

    #[derive(Default)]
    pub struct Barriers {
        model: Option<ModelId>,
        instances: Vec<Instance>,
        rails: Option<((Key, bool, bool), Vec<BoxPart>)>,
        sides: [Option<Side>; 2],
        /// The state `walls` lead to, whether they include low kerbs, and the
        /// buildings they were told from.
        shown: Option<(Rc<Roadside>, (bool, u32))>,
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
            // Only a bare floor needs its kerbs drawn as well.
            let key = (floor && !ground, r.facades.version);
            if self.shown.as_ref().is_some_and(|(_, k)| k.1 != key.1) {
                self.sides.iter_mut().flatten().for_each(|s| s.retell(&r.facades));
            }
            // A state keeps its slot, and with it its texture on the GPU.
            let slot = |sides: &[Option<Side>; 2], of: &Rc<Roadside>| sides.iter().position(|s| s.as_ref().is_some_and(|s| Rc::ptr_eq(&s.of, of)));
            let mut free = old.as_ref().and_then(|o| slot(&self.sides, &o.0)).map_or(0, |i| 1 - i);
            for (of, opacity) in old.iter().map(|o| (&o.0, o.1)).chain([(&new, u)]) {
                let i = slot(&self.sides, of).unwrap_or_else(|| {
                    self.sides[free] = Some(Side::new(of, &r.facades));
                    free
                });
                free = 1 - i;
                let side = self.sides[i].as_ref().unwrap();
                if ground && opacity > 0. {
                    r.kerbs[i] = Some(verge::Placement { mask: side.mask.clone(), banks: side.banks.clone(), frame: place(of), opacity });
                }
            }
            if !self.shown.as_ref().is_some_and(|(of, k)| Rc::ptr_eq(of, &new) && *k == key) {
                let walls = |of: &Rc<Roadside>| {
                    let side = self.sides[slot(&self.sides, of).unwrap()].as_ref().unwrap();
                    walls(side.lines.iter().chain(&side.faces), key.0)
                };
                let before = old.as_ref().map_or(vec![], |(old, _)| {
                    let step = packet_frame(&relative(Some(&old.origin), Some(&new.origin)));
                    let mut before = walls(old);
                    for p in before.iter_mut().flatten() {
                        let q = step.transform_point3(Vec3::new(p.x as f32, 0., p.z as f32));
                        (p.x, p.z) = (q.x.into(), q.z.into());
                    }
                    before
                });
                self.walls = rising(&before, &walls(&new));
                self.shown = Some((new.clone(), key));
            }
            let u = f64::from(u);
            let now: Vec<Vec<_>> = self.walls.iter().map(|w| w.from.iter().zip(&w.to).map(|(a, b)| {
                EdgePoint { x: a.x + (b.x - a.x) * u, z: a.z + (b.z - a.z) * u, h: a.h + (b.h - a.h) * u }
            }).collect()).collect();
            let frame = place(&new);
            r.rails.extend(now.iter().flatten().map(|p| frame.transform_point3(Vec3::new(p.x as f32, 0., p.z as f32))).map(|p| glam::Vec2::new(p.x, p.z)));
            let road = |x: f64, z: f64| {
                let [x, y] = [x, z].map(|v| v / f64::from(CELL) + SIZE as f64 / 2.);
                let on = |v: f64| (0. ..SIZE as f64).contains(&v);
                on(x) && on(y) && new.outline.known[y as usize * SIZE + x as usize] < -60
            };
            self.place(&wall_parts(now, f.quality == Quality::Fast, road), frame);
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
                let top = m.w_axis.y + 0.5 * m.y_axis.y;
                [instance.lamps[1], instance.lamps[2]] = [p.stone as f32, top / 4.].map(|v| (v * 255.).round() as u8);
                instance
            }));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::pose::{pose_at, test_pose};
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
    fn a_house_front_is_no_wall_wherever_the_map_puts_it_within_reason() {
        // A house 12 m long, its front 6 m east of the origin and facing it.
        let mut facades = Facades::default();
        facades.set(vec![vec![[6., -6.], [16., -6.], [16., 6.], [6., 6.]]]);
        let origin = test_pose(0., 0., 0., std::f64::consts::FRAC_PI_2, false);
        let wall = |x: f32, height: f32, from: i32, to: i32| (from * 2..=to * 2).map(|y| Lip { at: glam::Vec2::new(x, y as f32 * 0.5), height, kerb: 0., sure: 1. }).collect::<Vec<_>>();
        let left = |line: Vec<Lip>| facades.tell(&[line], &origin)[0].iter().filter(|p| p.height > 0.25).count();
        for x in [4.5, 5.5, 6.5, 8.] { assert_eq!(left(wall(x, 2., -6, 6)), 0, "{x}"); }
        // The kerb before and after the house runs on along it.
        let mut street = wall(5.5, 2., -6, 6);
        let end = |from, to| wall(5.5, 0.14, from, to).into_iter().map(|p| Lip { kerb: 1., ..p }).collect::<Vec<_>>();
        street.splice(0..0, end(-12, -7));
        assert!(facades.tell(&[street.clone()], &origin)[0][20..].iter().all(|p| p.kerb == 0. && p.sure == 1.));
        street.extend(end(7, 12));
        assert!(facades.tell(&[street], &origin)[0].iter().all(|p| p.kerb == 1.));
        // A low garden wall before it stays, and so does a high one further
        // off or past the corner of the house.
        assert_eq!(left(wall(5., 0.8, -6, 6)), 25);
        assert_eq!(left(wall(3.5, 2., -6, 6)), 25);
        assert_eq!(left(wall(5.5, 2., -3, 20)), 25);
        // One that runs up to the front ends at its foot.
        let across = (-20..=12).map(|x| Lip { at: glam::Vec2::new(x as f32 * 0.5, 0.), height: 2., kerb: 0., sure: 1. }).collect();
        assert_eq!(left(across), 31);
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
