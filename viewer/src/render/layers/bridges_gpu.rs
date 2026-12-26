//! One static mesh for every deck around the car, placed each frame.
use super::bridges::{mesh::Vertex, Overpasses, LIMIT};
use super::env_gpu::{Binding, Kit, Pipe};
use super::orthophoto::{self, Orthophoto};
use glam::Mat4;

const ATTRS: [wgpu::VertexAttribute; 5] =
    wgpu::vertex_attr_array![0 => Float32x3, 1 => Snorm8x4, 2 => Float32x2, 3 => Float32x2, 4 => Uint32];

/// `Works` in bridges.wgsl.
#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Uniform {
    model: [[f32; 4]; 4],
    /// Half widths of our carriageway left and right, opacity.
    lanes: [f32; 4],
    /// Per deck its mapped part and both ramps: presence, metres to lower it,
    /// 1 once it is on our level. Then the galleries, their shade and tunnels.
    slots: [[f32; 4]; 3 * LIMIT + 3],
    /// Per deck where our road is nearest, and its direction. The last: how far the tunnels are moved.
    roads: [[f32; 4]; LIMIT + 1],
}

pub struct Bridges {
    pipeline: wgpu::RenderPipeline,
    shadow: wgpu::RenderPipeline,
    /// Writes no depth, unlike the structure: a film over the road must not
    /// hide the path, paint or light pools drawn after it.
    shade: wgpu::RenderPipeline,
    group: wgpu::BindGroup,
    uniform: wgpu::Buffer,
    /// The plan on the GPU, its vertices, indices and where the shade, our
    /// own lanes and all of it end.
    mesh: Option<(u64, wgpu::Buffer, wgpu::Buffer, [u32; 3])>,
    shown: bool,
}

impl Bridges {
    pub fn new(kit: &Kit, photo: &Orthophoto) -> Self {
        let module = kit.module(
            "bridges",
            concat!(include_str!("../shaders/ortho_sample.wgsl"), include_str!("../shaders/bridges.wgsl")),
        );
        let mut bindings = vec![(8, Binding::Uniform)];
        bindings.extend(orthophoto::BINDINGS);
        let layout = kit.layout("bridges", &bindings);
        let uniform = kit.uniform("bridges", &<Uniform as bytemuck::Zeroable>::zeroed());
        let mut entries = vec![(8, uniform.as_entire_binding())];
        entries.extend(photo.entries());
        let group = kit.group("bridges", &layout, &entries);
        let buffers = [Some(wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<Vertex>() as u64,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &ATTRS,
        })];
        let pipe = Pipe {
            label: "bridges",
            module: &module,
            vs: "vs_bridge",
            fs: "fs_bridge",
            buffers: &buffers,
            layout: &layout,
            blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING),
            cull: Some(wgpu::Face::Back),
            depth_write: true,
        };
        Self {
            pipeline: kit.pipeline(&pipe),
            shadow: kit.shadow_pipeline(&Pipe { vs: "vs_bridge_shadow", fs: "fs_shadow", ..pipe }),
            shade: kit.pipeline(&Pipe { fs: "fs_shade", depth_write: false, ..pipe }),
            group,
            uniform,
            mesh: None,
            shown: false,
        }
    }

    pub fn update(&mut self, kit: &Kit, over: &Overpasses, model: Mat4, lanes: [f64; 2], fade: f32) {
        self.shown = fade > 0. && (over.stands.iter().any(|s| s.presence > 0.) || !over.works.galleries.is_empty() || over.works.tunnels().next().is_some());
        if !self.shown { return; }
        if self.mesh.as_ref().is_none_or(|m| m.0 != over.revision) {
            let mesh = over.works.mesh();
            self.mesh = Some((over.revision, kit.vertices("bridges", &mesh.vertices), kit.indices("bridges", &mesh.indices), [mesh.shade, mesh.laid, mesh.indices.len() as u32]));
        }
        let mut u: Uniform = bytemuck::Zeroable::zeroed();
        u.model = model.to_cols_array_2d();
        u.lanes = [lanes[0] as f32, lanes[1] as f32, fade, 0.];
        for (k, (s, deck)) in over.stands.iter().zip(&over.works.decks).enumerate().take(LIMIT) {
            for (part, share) in [1., s.ramps[0], s.ramps[1]].into_iter().enumerate() {
                u.slots[3 * k + part] = [s.presence * share, s.down(), f32::from(s.settled(deck)), 0.];
            }
            u.roads[k] = [s.road[0].x, s.road[0].y, s.road[1].x, s.road[1].y];
        }
        (u.slots[3 * LIMIT], u.slots[3 * LIMIT + 1]) = ([1., 0., 0., 0.], [0.35, 0., 0., 0.]);
        u.slots[3 * LIMIT + 2] = [1., 0., 0., 0.];
        u.roads[LIMIT] = [over.shifted.x, over.shifted.y, 0., 0.];
        kit.write(&self.uniform, &u);
    }

    #[cfg(feature = "native")]
    pub fn warm(&self, kit: &Kit, pass: &mut wgpu::RenderPass<'_>) {
        for pipeline in [&self.pipeline, &self.shade] {
            super::paint::warm_flat::<Vertex>(kit, pass, pipeline, &self.group);
        }
    }

    #[cfg(feature = "native")]
    pub fn warm_shadow(&self, kit: &Kit, pass: &mut wgpu::RenderPass<'_>) {
        super::paint::warm_flat::<Vertex>(kit, pass, &self.shadow, &self.group);
    }

    pub fn visible(&self) -> bool {
        self.shown && self.mesh.as_ref().is_some_and(|m| m.3[2] > 0)
    }

    fn bind(&self, pass: &mut wgpu::RenderPass<'_>) -> Option<[u32; 3]> {
        let (_, vertices, indices, ends) = self.mesh.as_ref().filter(|_| self.visible())?;
        pass.set_bind_group(1, &self.group, &[]);
        pass.set_vertex_buffer(0, vertices.slice(..));
        pass.set_index_buffer(indices.slice(..), wgpu::IndexFormat::Uint32);
        Some(*ends)
    }

    /// The lanes of our own bridge, in place of the road's floor.
    pub fn lanes(&self, pass: &mut wgpu::RenderPass<'_>) {
        let Some([shade, laid, _]) = self.bind(pass) else { return };
        pass.set_pipeline(&self.pipeline);
        pass.draw_indexed(shade..laid, 0, 0..1);
    }

    pub fn draw(&self, pass: &mut wgpu::RenderPass<'_>, shadow: bool) {
        let Some([shade, laid, all]) = self.bind(pass) else { return };
        if !shadow {
            pass.set_pipeline(&self.shade);
            pass.draw_indexed(0..shade, 0, 0..1);
        }
        pass.set_pipeline(if shadow { &self.shadow } else { &self.pipeline });
        pass.draw_indexed(if shadow { shade } else { laid }..all, 0, 0..1);
    }
}
