//! Lamps after dark (replay only): halos around lit lenses and the pools
//! they throw on the road, with a faint streak where worn asphalt mirrors them.
//! Traffic and signals leave their lamps in [`Renderer::emitters`] every
//! frame; one instanced draw blends them all. No light touches a surface
//! here. The recording car's own beam does (scene.wgsl `headlights`).
use glam::Vec3;

/// One lit lens or a close pair.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Emitter {
    pub position: Vec3,
    /// Horizontal beam direction, zero length for all around.
    pub facing: Vec3,
    /// Linear, about 1.
    pub color: Vec3,
    /// Halo radius nearby, metres. About a sixth of it is the lens.
    pub size: f32,
    pub kind: Kind,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Head,
    Tail,
    /// The recording car's tail lamps. scene.wgsl draws their pool.
    Own,
    Signal,
    /// A street lamp of the map, whose pool is the map's.
    Street,
}

pub const HEAD: Vec3 = Vec3::new(1.0, 0.97, 0.92);
/// `street_colour` in scene.wgsl.
pub const STREET: Vec3 = Vec3::new(1.0, 0.86, 0.69);
pub const TAIL: Vec3 = Vec3::new(1.0, 0.035, 0.022);

/// A quad: glow.wgsl `Lamp`.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Quad {
    /// Position, shape (0 halo, 1 tail pool, 2 low beam, 3 streak).
    at: [f32; 4],
    /// Colour × strength, halo radius or pool half width.
    light: [f32; 4],
    /// Facing x, z, pool length, how much facing matters.
    aim: [f32; 4],
}

/// Farther lamps are lost in the haze.
const REACH: f32 = 230.;
/// Nearest first, three quads each at most.
const MAX_EMITTERS: usize = 160;
/// Farther streaks are thinner than a pixel.
const MIRRORED: f32 = 90.;

/// The front and rear lamps of a vehicle box standing on the ground:
/// `forward` is its horizontal heading.
pub fn vehicle(centre: Vec3, forward: Vec3, size: Vec3, single: bool, strength: f32, out: &mut Vec<Emitter>) {
    let right = Vec3::new(-forward.z, 0., forward.x);
    let half = if single { 0. } else { size.x * 0.37 };
    let front = (size.y * 0.42).clamp(0.55, 0.98);
    let rear = (size.y * 0.52).clamp(0.62, 1.15);
    for side in if single { &[0.][..] } else { &[-1., 1.][..] } {
        let across = Vec3::new(centre.x, 0., centre.z) + right * (half * side);
        out.push(Emitter {
            position: across + forward * (size.z * 0.5) + Vec3::Y * front,
            facing: forward, color: HEAD * strength, size: 0.62, kind: Kind::Head,
        });
        out.push(Emitter {
            position: across - forward * (size.z * 0.5) + Vec3::Y * rear,
            facing: -forward, color: TAIL * strength, size: 0.34, kind: Kind::Tail,
        });
    }
}

/// Quads for the emitters around `eye`, scaled by `dark` 0..1.
pub fn quads(emitters: &[Emitter], eye: Vec3, dark: f32, out: &mut Vec<Quad>) {
    out.clear();
    let mut near: Vec<_> = emitters.iter()
        .map(|e| (e.position.distance_squared(eye), e))
        .filter(|(d, _)| *d < REACH * REACH)
        .collect();
    near.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    near.truncate(MAX_EMITTERS);
    for (away, e) in near {
        let quad = |shape: f32, strength: f32, size: f32, length: f32, aim: f32| Quad {
            at: e.position.extend(shape).to_array(),
            light: (e.color * (strength * dark)).extend(size).to_array(),
            aim: [e.facing.x, e.facing.z, length, aim],
        };
        let (halo, pool) = match e.kind {
            Kind::Head => (1.6, Some((2., 0.09, 7.5, 34.))),
            Kind::Tail => (1.5, Some((1., 0.09, 1.5, 3.4))),
            Kind::Own => (0.8, None),
            Kind::Signal => (0.9, None),
            Kind::Street => (1.1, None),
        };
        if away < MIRRORED * MIRRORED {
            let strength = match e.kind { Kind::Head => 0.16, Kind::Street | Kind::Own => 0.06, _ => 0.08 };
            out.push(quad(3., strength, 0.28, 0., 1.));
        }
        if let Some((shape, strength, width, length)) = pool {
            out.push(quad(shape, strength, width, length, 0.));
        }
        out.push(quad(0., halo, e.size, 0., 1.));
    }
}

/// Screen blending: crossing beams brighten without clipping.
#[cfg(target_arch = "wasm32")]
pub fn screen() -> wgpu::BlendState {
    use wgpu::{BlendComponent, BlendFactor, BlendOperation};
    let add = |src_factor, dst_factor| BlendComponent { src_factor, dst_factor, operation: BlendOperation::Add };
    wgpu::BlendState { color: add(BlendFactor::One, BlendFactor::OneMinusSrc), alpha: add(BlendFactor::Zero, BlendFactor::One) }
}

#[cfg(target_arch = "wasm32")]
pub use gpu::Glow;

#[cfg(target_arch = "wasm32")]
mod gpu {
    use super::*;
    use crate::render::frame::{Frame, SceneLayer, Toggle};
    use crate::render::layers::env_gpu::{floats, Kit, Pipe};
    use crate::render::renderer::{Painter, Renderer};
    use std::cell::RefCell;
    use std::rc::Rc;

    struct Lamps {
        kit: Kit,
        group: wgpu::BindGroup,
        pipeline: wgpu::RenderPipeline,
        buffer: wgpu::Buffer,
        drawn: Vec<Quad>,
    }

    impl Lamps {
        fn new(r: &Renderer) -> Self {
            let kit = Kit::new(r);
            let module = kit.module(crate::render::shader::Wgsl::Glow);
            let layout = kit.layout("glow", &[]);
            let attributes = wgpu::vertex_attr_array![0 => Float32x4, 1 => Float32x4, 2 => Float32x4];
            let pipeline = kit.pipeline(&Pipe {
                label: "glow", module: &module, vs: "vs_glow", fs: "fs_glow",
                buffers: &[Some(floats(12, wgpu::VertexStepMode::Instance, &attributes))],
                layout: &layout, blend: Some(screen()), cull: None, depth_write: false,
            });
            let buffer = kit.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("glow"),
                size: (MAX_EMITTERS * 3 * size_of::<Quad>()) as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            Self { group: kit.group("glow", &layout, &[]), pipeline, buffer, drawn: vec![], kit }
        }
    }

    impl Painter for Lamps {
        fn blend(&self, pass: &mut wgpu::RenderPass<'_>) {
            if !self.drawn.is_empty() {
                pass.set_pipeline(&self.pipeline);
                pass.set_bind_group(1, &self.group, &[]);
                pass.set_vertex_buffer(0, self.buffer.slice(..));
                pass.draw(0..6, 0..self.drawn.len() as u32);
            }
        }
    }

    #[derive(Default)]
    pub struct Glow {
        painter: Option<Rc<RefCell<Lamps>>>,
        quads: Vec<Quad>,
    }

    impl SceneLayer for Glow {
        fn name(&self) -> &'static str {
            "glow"
        }

        fn update(&mut self, r: &mut Renderer, f: &Frame) {
            if !crate::render::quality::BROWSER_DETAIL { return; }
            let dark = if f.layers.has(Toggle::SignalsOnly) { 0. } else { r.after_dark() };
            // The recording car's active lenses after dark (seen from behind or ahead).
            let [_, _, running, rear] = f.body_lamps;
            if let Some(size) = f.body_size.filter(|_| dark > 0.) {
                use crate::render::uniforms::Instance;
                use crate::ui::lights;
                let explicit = (rear & lights::MASK) != 0 || running == 0;
                let tail = if explicit { rear & lights::TAIL != 0 } else { running != 0 };
                let low = if explicit { rear & lights::LOW_BEAM != 0 } else { running != 0 };
                let high = rear & lights::HIGH_BEAM != 0;
                let front_fog = rear & lights::FRONT_FOG != 0;
                let rear_fog = rear & lights::REAR_FOG != 0;
                let reversing = rear & Instance::REVERSE != 0;
                let braking = rear & Instance::BRAKE != 0;
                let back_z = f.body_z + size.z * 0.5 - 0.16;
                let front_z = f.body_z - size.z * 0.5 + 0.16;
                if tail || braking {
                    let brake = if braking { 2.2 } else { 0.9 };
                    r.emitters.extend([-0.63, 0.63].map(|x| Emitter {
                        position: Vec3::new(x, 0.93, back_z),
                        facing: Vec3::Z, color: TAIL * brake, size: 0.30, kind: Kind::Own,
                    }));
                }
                if rear_fog {
                    r.emitters.extend([-0.46, 0.46].map(|x| Emitter {
                        position: Vec3::new(x, 0.50, back_z + 0.04),
                        facing: Vec3::Z, color: TAIL * 3.0, size: 0.40, kind: Kind::Own,
                    }));
                }
                if reversing {
                    r.emitters.extend([-0.55, 0.55].map(|x| Emitter {
                        position: Vec3::new(x, 0.50, back_z + 0.04),
                        facing: Vec3::Z, color: HEAD * 1.1, size: 0.28, kind: Kind::Own,
                    }));
                }
                if low || high {
                    let strength = if high { 2.4 } else { 1.15 };
                    let radius = if high { 0.64 } else { 0.46 };
                    r.emitters.extend([-0.65, 0.65].map(|x| Emitter {
                        position: Vec3::new(x, 0.68, front_z),
                        facing: Vec3::NEG_Z, color: HEAD * strength, size: radius, kind: Kind::Own,
                    }));
                }
                if front_fog {
                    r.emitters.extend([-0.64, 0.64].map(|x| Emitter {
                        position: Vec3::new(x, 0.40, front_z),
                        facing: Vec3::NEG_Z, color: Vec3::new(1.0, 0.95, 0.85) * 1.25, size: 0.38, kind: Kind::Own,
                    }));
                }
            }
            if let Some(world) = r.world.as_ref().filter(|_| dark > 0. && r.mapped()) {
                // An LED head shines down and to the street, a lantern all around.
                r.emitters.extend(world.lamps(&r.lift.grade).map(|(position, l)| Emitter {
                    position, facing: Vec3::ZERO, color: STREET * world.renderer.light.lamps, size: if l.kind == map_render::Kind::Lantern { 1. } else { 0.8 }, kind: Kind::Street,
                }));
            }
            if dark == 0. {
                self.quads.clear();
            } else {
                quads(&r.emitters, r.camera.eye(), dark, &mut self.quads);
            }
            if self.painter.is_none() && self.quads.is_empty() {
                return;
            }
            if self.painter.as_ref().is_some_and(|p| p.borrow().kit.target != r.target()) {
                r.remove_painter(&self.painter.take().expect("checked"));
            }
            let p = self.painter.get_or_insert_with(|| {
                let p = Rc::new(RefCell::new(Lamps::new(r)));
                r.add_painter(p.clone());
                p
            });
            let mut p = p.borrow_mut();
            // Queue writes wait for the next draw. A long pause must not
            // leave a copy of the same lights per refresh to upload then.
            if p.drawn != self.quads {
                std::mem::swap(&mut p.drawn, &mut self.quads);
                if !p.drawn.is_empty() {
                    crate::render::gpu::write_buffer(&p.kit.queue, &p.buffer, 0, bytemuck::cast_slice(&p.drawn));
                }
                r.request_redraw();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lamps_sit_on_the_box_and_face_outwards() {
        let mut out = vec![];
        // Facing the camera car from 20 m ahead.
        vehicle(Vec3::new(3., 0.7, -20.), Vec3::Z, Vec3::new(1.9, 1.5, 4.6), false, 1., &mut out);
        assert_eq!(out.len(), 4);
        for e in &out {
            let ahead = (e.position - Vec3::new(3., 0., -20.)).dot(e.facing);
            assert!((ahead - 2.3).abs() < 1e-5 && (0.5..1.2).contains(&e.position.y));
            assert!(((e.position.x - 3.).abs() - 0.703).abs() < 1e-3);
            assert_eq!(e.kind == Kind::Head, e.facing.z > 0.);
        }
        out.clear();
        vehicle(Vec3::ZERO, Vec3::NEG_Z, Vec3::new(0.8, 1.5, 2.1), true, 1., &mut out);
        assert_eq!(out.len(), 2);
    }

    #[test]
    fn keeps_the_nearest_lamps_within_the_buffer() {
        let lamp = |z: f32| Emitter { position: Vec3::new(0., 1., -z), facing: Vec3::Z, color: HEAD, size: 0.5, kind: Kind::Head };
        let row: Vec<_> = (0..400).rev().map(|i| lamp(i as f32)).collect();
        let mut out = vec![];
        quads(&row, Vec3::ZERO, 1., &mut out);
        assert_eq!(out.len(), 2 * MAX_EMITTERS + MIRRORED as usize);
        assert!(out.iter().all(|q| q.at[2] > -(MAX_EMITTERS as f32)));
        quads(&[lamp(400.)], Vec3::ZERO, 1., &mut out);
        assert!(out.is_empty());
    }
}
