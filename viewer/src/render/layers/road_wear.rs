//! Tyre wear on the asphalt (scene.ts `wear`): a soft multiplicative band
//! along each wheel path of the current lane estimates (type 4 centre
//! lines), darkest mid-lane and fading out from 24 m to 60 m. Multiplied
//! into the road (no fog, no tone mapping), drawn before the paint.
use crate::log::model::LanePoint;

/// scene.ts `curve`: the lane's cubic Béziers (UISV x forward, y left;
/// tangents dx, dy) in scene x, z, 16 steps each, joins not repeated
/// (three.js `CurvePath.getPoints(16)`).
pub fn curve(knots: &[LanePoint]) -> Vec<[f64; 2]> {
    let mut out: Vec<[f64; 2]> = vec![];
    for w in knots.windows(2) {
        let (a, b) = (w[0], w[1]);
        let f = |v: f32| f64::from(v);
        let p0 = [-f(a.y), -f(a.x)];
        let p1 = [-f(a.y) - f(a.dy) / 3.0, -f(a.x) - f(a.dx) / 3.0];
        let p2 = [-f(b.y) + f(b.dy) / 3.0, -f(b.x) + f(b.dx) / 3.0];
        let p3 = [-f(b.y), -f(b.x)];
        for d in 0..=16 {
            let t = f64::from(d) / 16.0;
            let k = 1.0 - t;
            let (c0, c1, c2, c3) = (k * k * k, 3.0 * k * k * t, 3.0 * k * t * t, t * t * t);
            let p = [0, 1].map(|i| c0 * p0[i] + c1 * p1[i] + c2 * p2[i] + c3 * p3[i]);
            if out.last() != Some(&p) {
                out.push(p);
            }
        }
    }
    out
}

/// Position and linear colour (multiplied into the road).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct WearVertex {
    pub position: [f32; 3],
    pub color: [f32; 3],
}

/// Two bands (0.84 m either side of the centre line, 0.47 m wide) per
/// lane, worn at the centre of each band and dry at its edges.
pub fn wear(centres: &[Vec<[f64; 2]>]) -> Vec<WearVertex> {
    let dry = [1.0f32; 3];
    let worn = crate::render::light::linear(0xebebec);
    let smooth = crate::analysis::terrain::smoothstep;
    let mut out = vec![];
    for mid in centres {
        let n = mid.len();
        for i in 1..n {
            let (p, q) = (mid[i - 1], mid[i]);
            let angle = (q[1] - p[1]).atan2(q[0] - p[0]);
            let (s, c) = angle.sin_cos();
            let weight = smooth(i.min(n - i) as f64, 0.0, 5.0) as f32;
            let tint = [0, 1, 2].map(|k| dry[k] + (worn[k] - dry[k]) * weight);
            for side in [-1.0, 1.0] {
                for band in [-1.0, 1.0] {
                    for k in [0, 1, 2, 2, 1, 3] {
                        let v = if k < 2 { p } else { q };
                        let width = side * 0.84 + (k % 2) as f64 * band * 0.47;
                        let color = if k % 2 == 1 { dry } else { tint };
                        out.push(WearVertex { position: [(v[0] - width * s) as f32, 0.001, (v[1] + width * c) as f32], color });
                    }
                }
            }
        }
    }
    out
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub use gpu::WearGpu;

#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod gpu {
    use super::*;
    use crate::analysis::pose::{relative, PoseSample};
    use crate::analysis::world::Section;
    use crate::log::model::Log;
    use crate::render::layers::env_gpu::{floats, Binding, Kit, Pipe};
    use crate::render::layers::paint::{Dynamic, FlatUniform};

    const ATTRIBUTES: [wgpu::VertexAttribute; 2] = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3];

    pub struct WearGpu {
        module: wgpu::ShaderModule,
        layout: wgpu::BindGroupLayout,
        group: wgpu::BindGroup,
        pipeline: wgpu::RenderPipeline,
        vertices: Dynamic,
        /// The lanes packet drawn.
        drawn: Option<(Option<usize>, Option<u64>)>,
        uniform: wgpu::Buffer,
        pub visible: bool,
    }

    impl WearGpu {
        pub fn new(kit: &Kit) -> WearGpu {
            let module = kit.module("wear", include_str!("../shaders/paint.wgsl"));
            let layout = kit.layout("wear", &[(8, Binding::Uniform)]);
            let uniform = kit.uniform("wear", &crate::render::layers::paint::FlatUniform::default());
            let group = kit.group("wear", &layout, &[(8, uniform.as_entire_binding())]);
            let pipeline = Self::build(kit, &module, &layout);
            // scene.ts `triangles(131070)`.
            WearGpu { module, layout, group, pipeline, uniform, vertices: Dynamic::new("wear", 131_070), drawn: None, visible: false }
        }

        fn build(kit: &Kit, module: &wgpu::ShaderModule, layout: &wgpu::BindGroupLayout) -> wgpu::RenderPipeline {
            let buffers = [Some(floats(6, wgpu::VertexStepMode::Vertex, &ATTRIBUTES))];
            let multiply =
                wgpu::BlendComponent { src_factor: wgpu::BlendFactor::Zero, dst_factor: wgpu::BlendFactor::Src, operation: wgpu::BlendOperation::Add };
            let keep =
                wgpu::BlendComponent { src_factor: wgpu::BlendFactor::Zero, dst_factor: wgpu::BlendFactor::One, operation: wgpu::BlendOperation::Add };
            kit.pipeline(&Pipe {
                label: "wear",
                module,
                vs: "vs_wear",
                fs: "fs_wear",
                buffers: &buffers,
                layout,
                blend: Some(wgpu::BlendState { color: multiply, alpha: keep }),
                cull: None,
                depth_write: false,
            })
        }

        pub fn retarget(&mut self, kit: &Kit) {
            self.pipeline = Self::build(kit, &self.module, &self.layout);
        }

        pub fn reset_history(&mut self) {
            self.drawn = None;
        }

        /// Rebuilds for the lanes packet at `time`; returns whether it changed.
        pub fn update(&mut self, kit: &Kit, log: &Log, time: f64, section: Option<&Section>, pose: Option<&PoseSample>) -> bool {
            let uniform = FlatUniform { place: FlatUniform::place(relative(section.map(|s| &s.origin), pose)), ..Default::default() };
            kit.write(&self.uniform, &uniform);
            let packet = if section.is_some() { None } else { log.lanes.packets.sample(time) };
            let key = (packet, section.map(|s| s.revision));
            if self.drawn == Some(key) {
                return false;
            }
            self.drawn = Some(key);
            let centres: Vec<_> = packet.map_or_else(
                || section.map_or_else(Vec::new, crate::render::layers::lane_road::centres),
                |i| log.lanes.packets.items(i).iter().map(|lane| curve(log.lanes.lines(lane)[0])).collect(),
            );
            self.vertices.write(kit, &wear(&centres));
            true
        }

        #[cfg(feature = "native")]
        pub fn warm(&self, kit: &Kit, pass: &mut wgpu::RenderPass<'_>) {
            crate::render::layers::paint::warm_flat::<WearVertex>(kit, pass, &self.pipeline, &self.group);
        }

        pub fn draw(&self, pass: &mut wgpu::RenderPass<'_>) {
            if self.visible && self.vertices.count > 0 {
                pass.set_pipeline(&self.pipeline);
                pass.set_bind_group(1, &self.group, &[]);
                self.vertices.draw(pass);
            }
        }

        pub fn bytes(&self) -> u64 {
            self.vertices.bytes()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn curves_pass_through_the_knots_without_repeating_joins() {
        let k = |x: f32, y: f32| LanePoint { x, dx: 10.0, y, dy: 0.0 };
        let c = curve(&[k(0.0, 1.0), k(10.0, 1.0), k(20.0, 1.0)]);
        assert_eq!(c.len(), 33);
        assert_eq!(c[0], [-1.0, 0.0]);
        assert_eq!(c[16], [-1.0, -10.0]);
        assert_eq!(c[32], [-1.0, -20.0]);
        let v = wear(&[c]);
        assert_eq!(v.len(), 32 * 2 * 2 * 6);
        // Faint at the fade-in, darkest mid-lane, dry at the band edges.
        assert!(v[0].color[0] > 0.97 && v[0].color[0] < 1.0);
        assert!(v[16 * 24].color[0] < v[0].color[0]);
        assert_eq!(v[1].color, [1.0; 3]);
    }
}
