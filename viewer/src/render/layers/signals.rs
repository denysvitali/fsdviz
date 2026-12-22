//! Traffic lights. Only current heads emit light. Realism stabilizes
//! positions and adds supports. Each active round or directional lens
//! and its glow share a single depth-tested quad.
use super::traffic_mesh::{hex, Mesh};
use crate::analysis::signals::{Bracket, Head, Lens};
use glam::{Mat4, Quat, Vec2, Vec3};
use std::f32::consts::PI;

/// Housing, lens sockets and hoods in one palette mesh. Fast: a plain box
/// and flat sockets.
pub fn housing(fast: bool) -> Mesh {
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

fn v(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0] as f32, p[1] as f32, p[2] as f32)
}

/// Instance transforms of one head's parts.
#[derive(Default)]
pub struct HeadParts {
    pub housing: Vec<Mat4>,
    /// Lit lens: transform, sRGB colour, lens type.
    pub lenses: Vec<(Mat4, u32, Lens)>,
    /// Unit tubes (brackets, hangers, arms).
    pub tubes: Vec<Mat4>,
    pub masts: Vec<Mat4>,
}

impl HeadParts {
    pub fn add(&mut self, h: &Head) {
        let rig = Mat4::from_translation(v(h.position)) * Mat4::from_rotation_y(h.yaw as f32);
        self.housing.push(rig);
        if let Some(l) = h.lamp {
            let at = rig * Mat4::from_translation(Vec3::new(0.0, l.y as f32, 0.169));
            let at = match l.lens {
                Lens::Arrow(turn) => at * Mat4::from_rotation_z(turn as f32),
                _ => at,
            };
            self.lenses.push((at, l.color, l.lens));
        }
        match h.bracket {
            Some(Bracket::Rear) => self.tubes.push(
                rig * Mat4::from_translation(Vec3::new(0.0, 0.0, -0.18))
                    * Mat4::from_rotation_x(PI / 2.0)
                    * Mat4::from_scale(Vec3::new(1.0, 0.24, 1.0)),
            ),
            Some(Bracket::Hanger { drop }) => {
                let drop = drop as f32;
                self.tubes.push(rig * Mat4::from_translation(Vec3::new(0.0, 0.56 + drop / 2.0, 0.0)) * Mat4::from_scale(Vec3::new(0.82, drop, 0.82)));
            }
            None => {}
        }
        if let Some((center, height)) = h.post {
            self.masts.push(Mat4::from_translation(v(center)) * Mat4::from_scale(Vec3::new(1.4, height as f32, 1.4)));
        }
        if let Some((start, end)) = h.arm {
            let (a, b) = (v(start), v(end));
            let d = b - a;
            let rotation = Quat::from_rotation_arc(Vec3::Y, d.normalize_or(Vec3::Y));
            self.tubes.push(Mat4::from_scale_rotation_translation(Vec3::new(1.0, d.length().max(0.01), 1.0), rotation, (a + b) * 0.5));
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
    use crate::render::quality::Quality;
    use crate::render::renderer::{ModelId, Renderer};
    use crate::render::uniforms::Instance;

    struct Models {
        fast: bool,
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

    fn steel() -> MaterialParams {
        MaterialParams { metallic: 0.59, roughness: 0.39, env: 1.0, ..Default::default() }
    }

    impl Signals {
        fn models(&mut self, r: &mut Renderer, fast: bool) -> &Models {
            let up = r.uploader();
            let graphite = || MaterialParams { double_sided: true, ..matte(0.46) };
            let models = self.models.get_or_insert_with(|| Models {
                fast,
                housing: r.add_model(housing(fast).upload(&up, graphite(), graphite())),
                tube: r.add_model(tube(fast).upload(&up, steel(), steel())),
                mast: r.add_model(mast(fast).upload(&up, steel(), steel())),
                lens: r.add_model(lens(&up)),
            });
            if models.fast != fast {
                // Reuse the slots when switching detail level.
                r.replace_model(models.housing, housing(fast).upload(&up, graphite(), graphite()));
                r.replace_model(models.tube, tube(fast).upload(&up, steel(), steel()));
                r.replace_model(models.mast, mast(fast).upload(&up, steel(), steel()));
                models.fast = fast;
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
            let fast = f.quality == Quality::Fast;
            let mut parts = HeadParts::default();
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
                    if let Some((post, height)) = h.post {
                        let eye = r.camera.eye();
                        let ray = Vec3::new(0., 1., f.body_z) - eye;
                        let t = ((post[0] as f32 - eye.x) * ray.x + (post[2] as f32 - eye.z) * ray.z)
                            / (ray.x * ray.x + ray.z * ray.z).max(0.01);
                        let p = eye + ray * t;
                        if (0.0..1.).contains(&t) && p.y < height as f32 + 0.6
                            && (p.x - post[0] as f32).hypot(p.z - post[2] as f32) < 0.25 + t * 1.1 {
                            h.post = None;
                            h.bracket = None;
                        }
                    }
                    parts.add(&h);
                }
            }
            if r.after_dark() > 0. {
                r.emitters.extend(parts.lenses.iter().map(|&(at, color, _)| Emitter {
                    position: at.w_axis.truncate(), facing: at.z_axis.truncate(),
                    color: crate::render::light::linear(color), size: 0.85, kind: Kind::Signal,
                }));
            }
            let m = self.models(r, fast);
            let plain = |v: &[Mat4]| v.iter().map(|&m| Instance::new(m)).collect::<Vec<_>>();
            let lit: Vec<_> = parts.lenses.iter().map(|&(at, color, lens)| {
                let mut instance = Instance::new(at).with_tint(color);
                instance.lamps[0] = match lens { Lens::Round => 0, Lens::UTurn => 128, Lens::Arrow(_) => 255 };
                instance
            }).collect();
            set_instances(r, m.housing, &plain(&parts.housing));
            set_instances(r, m.lens, &lit);
            set_instances(r, m.tube, &plain(&parts.tubes));
            set_instances(r, m.mast, &plain(&parts.masts));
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
            MountedLight { x: 20.0, y: 5.0, height: 3.0, yaw: 0.0, state: 1 },
            MountedLight { x: 20.0, y: 2.0, height: 6.0, yaw: 0.0, state: 3 },
            MountedLight { x: 30.0, y: -5.0, height: 3.0, yaw: 0.0, state: 0 },
        ];
        let mut parts = HeadParts::default();
        for h in heads(&lights, &[]) {
            parts.add(&h);
        }
        assert_eq!(parts.housing.len(), 3);
        assert_eq!(parts.lenses.len(), 2);
        assert!(parts.masts.len() >= 2 && !parts.tubes.is_empty());
        assert!(!housing(false).is_empty() && housing(true).triangles() < housing(false).triangles());
    }
}
