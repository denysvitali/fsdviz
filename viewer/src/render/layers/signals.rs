//! Traffic lights. Only current heads emit light. Realism stabilizes
//! positions and adds supports. Each active round or directional lens
//! and its glow share a single depth-tested quad.
use super::traffic_mesh::{hex, v3, Mesh};
use crate::analysis::signals::{Bracket, Head, Lens};
use crate::render::uniforms::Instance;
use glam::{Mat4, Quat, Vec2, Vec3};
use std::f32::consts::PI;

/// How much of a head is modelled.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Look {
    Fast,
    #[default]
    Full,
    /// The browser's Full: as built, for its close views in daylight.
    Built,
}

/// Unlit lenses, top to bottom: dark glass that only hints at its colour.
const GLASS: [u32; 3] = [0x2b0b0d, 0x2e1d08, 0x08241a];

/// Three chambers with domed lenses and visors before a contrast board with
/// a white border.
fn built_housing() -> Mesh {
    let mut m = Mesh::new();
    let (shell, board, white) = (hex(0x1b1e20), hex(0x131516), hex(0xd9dad6));
    // Neighbouring heads stand at least 0.77 m apart (`heads`).
    let (w, h) = (0.70, 1.36);
    m.rounded_box(Vec3::new(0.0, 0.0, -0.125), Vec3::new(w, h, 0.014), board, 0.0);
    for side in [-1.0, 1.0] {
        m.rounded_box(Vec3::new(side * (w / 2.0 - 0.02), 0.0, -0.114), Vec3::new(0.024, h - 0.016, 0.008), white, 0.0);
        m.rounded_box(Vec3::new(0.0, side * (h / 2.0 - 0.02), -0.114), Vec3::new(w - 0.064, 0.024, 0.008), white, 0.0);
    }
    m.rounded_box(Vec3::new(0.0, 0.0, -0.01), Vec3::new(0.42, 1.12, 0.22), board, 0.0);
    let upright = Mat4::from_rotation_x(PI / 2.0);
    let dome = [[0.150, 0.0], [0.110, 0.006], [0.055, 0.0105], [0.0, 0.012]].map(|[r, y]| Vec2::new(r, y));
    for (y, glass) in [0.38, 0.0, -0.38].into_iter().zip(GLASS) {
        let at = |z: f32| Mat4::from_translation(Vec3::new(0.0, y, z));
        m.rounded_box(Vec3::new(0.0, y, 0.0), Vec3::new(0.46, 0.374, 0.27), shell, 0.035);
        m.cylinder(at(0.146) * upright, [0.176; 2], 0.028, 24, shell, false);
        m.ring(at(0.159), 0.146, 0.176, 24, hex(0x33373a));
        // Just behind the lit lens, which is a flat quad.
        m.lathe(at(0.153) * upright, &dome, 24, hex(glass));
        hood(&mut m, at(0.25));
    }
    m
}

/// Housing, lens sockets and hoods in one palette mesh. Fast: a plain box
/// and flat sockets.
pub fn housing(look: Look) -> Mesh {
    if look == Look::Built { return built_housing(); }
    let fast = look == Look::Fast;
    let mut m = Mesh::new();
    if fast {
        m.rounded_box(Vec3::ZERO, Vec3::new(0.49, 1.21, 0.27), hex(0x192330), 0.0);
    } else {
        m.rounded_box(Vec3::new(0.0, 0.0, -0.09), Vec3::new(0.54, 1.28, 0.05), hex(0x697077), 0.024);
        m.rounded_box(Vec3::ZERO, Vec3::new(0.49, 1.21, 0.27), hex(0x252a2d), 0.067);
    }
    for y in [0.38, 0.0, -0.38] {
        let at = |z: f32| Mat4::from_translation(Vec3::new(0.0, y, z));
        if !fast {
            m.ring(at(0.159), 0.146, 0.176, 24, hex(0x4a5056));
            hood(&mut m, at(0.25));
        }
        m.disc(at(0.155), 0.159, if fast { 10 } else { 24 }, hex(0x090f14));
    }
    m
}

/// An open visor over a lens (three.js open cylinder, 0.17 → 0.18 m,
/// 21 cm deep, spanning 198° over the top), axis along Z.
fn hood(m: &mut Mesh, at: Mat4) {
    let (segments, start, span) = (20, -PI * 0.55, PI * 1.1);
    let (mut positions, mut normals, mut indices) = (vec![], vec![], vec![]);
    for i in 0..=segments {
        let a = start + span * i as f32 / segments as f32;
        // three.js CylinderGeometry: x = r sin θ, z = r cos θ; rotated −π/2
        // about X, its axis turns to Z and its z to Y.
        let d = Vec3::new(a.sin(), a.cos(), 0.0);
        positions.push(d * 0.18 + Vec3::Z * -0.105);
        positions.push(d * 0.17 + Vec3::Z * 0.105);
        normals.extend([d, d]);
    }
    for i in 0..segments {
        let a = 2 * i;
        indices.extend_from_slice(&[a, a + 2, a + 1, a + 1, a + 2, a + 3]);
    }
    m.add(hex(0x15191d), at, &positions, &normals, &indices);
}

/// The tapered upright with pedestal, collars and cap (signals.ts
/// `mast`), unit height centred on the origin. Fast: a plain tube.
pub fn mast(fast: bool) -> Mesh {
    let mut m = Mesh::new();
    if fast {
        m.cylinder(Mat4::IDENTITY, [0.059; 2], 1.0, 6, hex(0x878e94), false);
        return m;
    }
    let profile: Vec<Vec2> = [
        [0.145, -0.5],
        [0.145, -0.484],
        [0.1, -0.479],
        [0.094, -0.398],
        [0.105, -0.397],
        [0.105, -0.389],
        [0.074, -0.385],
        [0.054, 0.474],
        [0.061, 0.474],
        [0.061, 0.493],
        [0.044, 0.5],
        [0.0, 0.5],
    ]
    .iter()
    .map(|&[x, y]| Vec2::new(x, y))
    .collect();
    m.lathe(Mat4::IDENTITY, &profile, 16, hex(0x878e94));
    m
}

/// A unit tube (arms, brackets, hangers).
pub fn tube(fast: bool) -> Mesh {
    let mut m = Mesh::new();
    m.cylinder(Mat4::IDENTITY, [0.059; 2], 1.0, if fast { 6 } else { 12 }, hex(0x878e94), true);
    m
}

/// One instance of each of the heads' parts.
#[derive(Default)]
pub struct HeadParts {
    pub look: Look,
    pub housing: Vec<Instance>,
    /// Those that are lit.
    pub lenses: Vec<Instance>,
    /// Unit tubes (brackets, hangers, arms).
    pub tubes: Vec<Instance>,
    pub masts: Vec<Instance>,
}

impl HeadParts {
    /// `shows`: how solid it all is.
    pub fn add(&mut self, h: &Head, shows: f32) {
        let part = |m: Mat4| Instance::new(m).faded(shows);
        let rig = Mat4::from_translation(v3(h.position)) * Mat4::from_rotation_y(h.yaw as f32);
        self.housing.push(part(rig));
        if let Some(l) = h.lamp {
            let at = rig * Mat4::from_translation(Vec3::new(0.0, l.y as f32, 0.169));
            let (at, lens) = match l.lens {
                Lens::Round => (at, 0),
                Lens::UTurn => (at, 128),
                Lens::Arrow(turn) => (at * Mat4::from_rotation_z(turn as f32), 255),
            };
            let mut lit = Instance::new(at).with_tint(l.color).faded(shows);
            lit.lamps[0] = lens;
            self.lenses.push(lit);
        }
        match h.bracket {
            // Clamped to the post above and below the middle.
            Some(Bracket::Rear) if self.look == Look::Built => self.tubes.extend([-0.36, 0.36].map(|y| part(
                rig * Mat4::from_translation(Vec3::new(0.0, y, -0.2))
                    * Mat4::from_rotation_x(PI / 2.0)
                    * Mat4::from_scale(Vec3::new(0.55, 0.16, 0.55)),
            ))),
            Some(Bracket::Rear) => self.tubes.push(part(
                rig * Mat4::from_translation(Vec3::new(0.0, 0.0, -0.18))
                    * Mat4::from_rotation_x(PI / 2.0)
                    * Mat4::from_scale(Vec3::new(1.0, 0.24, 1.0)),
            )),
            Some(Bracket::Hanger { drop }) => {
                let drop = drop as f32;
                self.tubes.push(part(rig * Mat4::from_translation(Vec3::new(0.0, 0.56 + drop / 2.0, 0.0)) * Mat4::from_scale(Vec3::new(0.82, drop, 0.82))));
            }
            None => {}
        }
        if let Some((mut center, mut height)) = h.post {
            // Up past the upper clamp.
            if self.look == Look::Built {
                height = height.max(h.position[1] + 0.48);
                center[1] = height / 2.0;
            }
            self.masts.push(part(Mat4::from_translation(v3(center)) * Mat4::from_scale(Vec3::new(1.4, height as f32, 1.4))));
        }
        if let Some((start, end)) = h.arm {
            let (a, b) = (v3(start), v3(end));
            let d = b - a;
            let rotation = Quat::from_rotation_arc(Vec3::Y, d.normalize_or(Vec3::Y));
            self.tubes.push(part(Mat4::from_scale_rotation_translation(Vec3::new(1.0, d.length().max(0.01), 1.0), rotation, (a + b) * 0.5)));
        }
    }
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub use gpu::Signals;

#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod gpu {
    use super::*;
    use crate::analysis::pose::with_poses;
    use crate::analysis::signal_map::SignalMap;
    use crate::analysis::signals::heads;
    use crate::render::frame::{Frame, SceneLayer, Toggle};
    use crate::render::layers::glow::{Emitter, Kind};
    use crate::render::layers::traffic_mesh::{matte, set_instances, unlit};
    use crate::render::glb::Part;
    use crate::render::material::{Alpha, Lamp, MaterialParams};
    use crate::render::model::{GpuModel, Uploader};
    use crate::render::quality::{Quality, BROWSER_DETAIL};
    use crate::render::renderer::{ModelId, Renderer};
    use crate::render::sight;

    struct Models {
        look: Look,
        housing: ModelId,
        lens: ModelId,
        tube: ModelId,
        mast: ModelId,
    }

    /// The traffic light layer.
    #[derive(Default)]
    pub struct Signals {
        /// Built once over the whole (growing) stream; looked up per frame.
        map: SignalMap,
        models: Option<Models>,
    }

    fn lens(up: &Uploader) -> GpuModel {
        let quad = Part::from_arrays(
            &[[-0.55, -0.55, 0.], [0.55, -0.55, 0.], [-0.55, 0.55, 0.], [0.55, 0.55, 0.]],
            &[[0., 0., 1.]; 4],
            &[[0., 0.], [1., 0.], [0., 1.], [1., 1.]],
            &[0, 1, 2, 2, 1, 3],
        );
        let params = MaterialParams {
            alpha: Alpha::Batched, order: 20,
            lamp: Lamp { surface: Lamp::SIGNAL, ..Lamp::default() },
            ..unlit(false)
        };
        GpuModel::from_parts(up, &[(quad, params)], None)
    }

    /// How solid a replay draws a head with its supports.
    fn clearance(h: &Head, eye: Vec3, body_z: f32) -> f32 {
        let along = |c: [f64; 3], half: f32| [v3(c) - Vec3::Y * half, v3(c) + Vec3::Y * half];
        let rods = [
            Some((along(h.position, 0.4), 0.25)),
            h.post.map(|(c, height)| (along(c, height as f32 / 2.), 0.1)),
            h.arm.map(|(a, b)| ([v3(a), v3(b)], 0.1)),
        ];
        rods.into_iter().flatten().map(|(ends, radius)| sight::rod(eye, body_z, ends, radius)).fold(1., f32::min)
    }

    fn steel() -> MaterialParams {
        MaterialParams { metallic: 0.59, roughness: 0.39, env: 1.0, ..Default::default() }
    }

    impl Signals {
        fn models(&mut self, r: &mut Renderer, look: Look) -> &Models {
            let fast = look == Look::Fast;
            let up = r.uploader();
            let graphite = || MaterialParams { double_sided: true, ..matte(0.46) };
            let models = self.models.get_or_insert_with(|| Models {
                look,
                housing: r.add_model(housing(look).upload(&up, graphite(), graphite())),
                tube: r.add_model(tube(fast).upload(&up, steel(), steel())),
                mast: r.add_model(mast(fast).upload(&up, steel(), steel())),
                lens: r.add_model(lens(&up)),
            });
            if models.look != look {
                // Reuse the slots when switching detail level.
                r.replace_model(models.housing, housing(look).upload(&up, graphite(), graphite()));
                r.replace_model(models.tube, tube(fast).upload(&up, steel(), steel()));
                r.replace_model(models.mast, mast(fast).upload(&up, steel(), steel()));
                models.look = look;
            }
            models
        }
    }

    impl SceneLayer for Signals {
        fn name(&self) -> &'static str {
            "signals"
        }

        fn reset_history(&mut self) {
            self.map.reset();
        }

        fn update(&mut self, r: &mut Renderer, f: &Frame) {
            let look = match f.quality {
                Quality::Fast => Look::Fast,
                _ if BROWSER_DETAIL => Look::Built,
                _ => Look::Full,
            };
            let mut parts = HeadParts { look, ..Default::default() };
            if f.layers.has(Toggle::Signals) {
                let signals_only = f.layers.has(Toggle::SignalsOnly);
                let lights = if signals_only {
                    SignalMap::observed(&f.log.signals, f.time)
                } else {
                    // Smooth positions in Realism, but never extend a light's
                    // state beyond the latest packet. Retained mounts follow it.
                    let mut placed = with_poses!(f.poses, p => self.map.place(&f.log.signals, p, f.time, f.pose.as_ref()));
                    placed.truncate(f.log.signals.sample(f.time).map_or(0, |i| f.log.signals.items(i).len()));
                    placed
                };
                let fixed = f.log.landmarks.sample(f.time).map_or(&[][..], |i| f.log.landmarks.items(i));
                for (mut h, l) in heads(&lights, fixed).into_iter().zip(&lights) {
                    if signals_only {
                        h.position = [-l.y, l.height, -l.x];
                        h.bracket = None;
                        h.post = None;
                        h.arm = None;
                    }
                    let mut shows = if signals_only { 1. } else { clearance(&h, r.camera.eye(), f.body_z) };
                    // The car's pane has no glass. Lights may float there, as
                    // Tesla's do.
                    if f.live_edge {
                        if shows < 0.5 && h.post.take().is_some() { h.bracket = None; }
                        shows = 1.;
                    }
                    parts.add(&h, shows);
                }
            }
            if r.after_dark() > 0. {
                r.emitters.extend(parts.lenses.iter().map(|lens| {
                    let [x, y, z, shows] = lens.tint;
                    Emitter {
                        position: lens.position(), facing: Vec3::from_slice(&lens.model[2][..3]),
                        color: Vec3::new(x, y, z) * shows, size: 0.85, kind: Kind::Signal,
                    }
                }));
            }
            let m = self.models(r, look);
            let (housing, lens, tube, mast) = (m.housing, m.lens, m.tube, m.mast);
            set_instances(r, housing, &parts.housing);
            set_instances(r, lens, &parts.lenses);
            set_instances(r, tube, &parts.tubes);
            set_instances(r, mast, &parts.masts);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::signal_map::MountedLight;
    use crate::analysis::signals::heads;

    #[test]
    fn lights_one_lens_per_head_and_supports_low_and_overhead_heads() {
        let lights = [
            MountedLight { x: 20.0, y: 5.0, height: 3.0, yaw: 0.0, state: 1, right_arrow: false },
            MountedLight { x: 20.0, y: 2.0, height: 6.0, yaw: 0.0, state: 3, right_arrow: false },
            MountedLight { x: 30.0, y: -5.0, height: 3.0, yaw: 0.0, state: 0, right_arrow: false },
        ];
        let mut parts = HeadParts::default();
        for h in heads(&lights, &[]) {
            parts.add(&h, 1.);
        }
        assert_eq!(parts.housing.len(), 3);
        assert_eq!(parts.lenses.len(), 2);
        assert!(parts.masts.len() >= 2 && !parts.tubes.is_empty());
        assert!(!housing(Look::Full).is_empty() && housing(Look::Fast).triangles() < housing(Look::Full).triangles());
        // All of a light turns to glass together.
        for look in [Look::Full, Look::Built] {
            let mut glass = HeadParts { look, ..Default::default() };
            heads(&lights, &[]).iter().for_each(|h| glass.add(h, 0.4));
            let all = [glass.housing, glass.lenses, glass.tubes, glass.masts].concat();
            assert!(all.len() > 8 && all.iter().all(Instance::fading));
        }
    }

    #[test]
    fn a_built_head_hangs_on_its_post_and_clears_its_neighbour() {
        let light = MountedLight { x: 20., y: 5., height: 2.6, yaw: 0., state: 1, right_arrow: false };
        let mut parts = HeadParts { look: Look::Built, ..Default::default() };
        parts.add(&heads(&[light], &[])[0], 1.);
        let ends = |i: &Instance| [-0.5, 0.5].map(|y| Mat4::from_cols_array_2d(&i.model).transform_point3(Vec3::Y * y));
        let [foot, top] = ends(&parts.masts[0]);
        assert!(foot.y.abs() < 1e-5);
        assert_eq!(parts.tubes.len(), 2);
        for tube in &parts.tubes {
            let [a, b] = ends(tube);
            assert!(a.y < top.y && a.y.max(b.y) < 2.6 + 0.6);
            // From behind the board into the post, 28 cm behind the lenses.
            let depth = [a, b].map(|p| -20. - p.z);
            assert!(depth[0].min(depth[1]) < 0.133 && depth[0].max(depth[1]) > 0.27, "{depth:?}");
        }
        let size = housing(Look::Built).stand();
        assert!(size.x < 0.77 && size.y < 1.4, "{size}");
    }
}
