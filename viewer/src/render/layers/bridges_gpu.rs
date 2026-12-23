//! A single dynamic batch for the handful of spans crossing the drive.
use super::bridges::{Crossing, Vertex, MAX_VERTICES};
use super::env_gpu::{floats, Kit, Pipe};
use super::orthophoto::{self, Orthophoto};

const ATTRS: [wgpu::VertexAttribute; 5] = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x2, 3 => Float32x4, 4 => Float32x4];

pub struct Bridges {
    pipeline: wgpu::RenderPipeline,
    /// Writes no depth, unlike the structure.
    shade: wgpu::RenderPipeline,
    shadow: wgpu::RenderPipeline,
    group: wgpu::BindGroup,
    buffer: wgpu::Buffer,
    /// The shade of every span, then `ground` onwards their structure.
    mesh: Vec<Vertex>,
    ground: u32,
}

impl Bridges {
    pub fn new(kit: &Kit, photo: &Orthophoto) -> Self {
        let module = kit.module(
            "bridges",
            concat!(include_str!("../shaders/ortho_sample.wgsl"), include_str!("../shaders/bridges.wgsl")),
        );
        let layout = kit.layout("bridges", &orthophoto::BINDINGS);
        let group = kit.group("bridges", &layout, &photo.entries());
        let pipe = Pipe {
            label: "bridges",
            module: &module,
            vs: "vs_bridge",
            fs: "fs_bridge",
            buffers: &[Some(floats(16, wgpu::VertexStepMode::Vertex, &ATTRS))],
            layout: &layout,
            blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING),
            cull: Some(wgpu::Face::Back),
            depth_write: true,
        };
        let pipeline = kit.pipeline(&pipe);
        let shade = kit.pipeline(&Pipe { depth_write: false, ..pipe });
        let shadow = kit.shadow_pipeline(&Pipe {
            vs: "vs_bridge_shadow",
            fs: "fs_shadow",
            ..pipe
        });
        let buffer = kit.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("bridges"),
            size: (MAX_VERTICES * std::mem::size_of::<Vertex>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        Self {
            pipeline,
            shade,
            shadow,
            group,
            buffer,
            mesh: Vec::new(),
            ground: 0,
        }
    }

    pub fn update(&mut self, kit: &Kit, spans: &[Crossing], fade: f32) {
        self.mesh.clear();
        for s in spans {
            s.shade(fade, &mut self.mesh);
        }
        self.ground = self.mesh.len() as u32;
        for s in spans {
            s.mesh(fade, &mut self.mesh);
        }
        if !self.mesh.is_empty() {
            kit.queue.write_buffer(&self.buffer, 0, bytemuck::cast_slice(&self.mesh));
        }
    }

    pub fn visible(&self) -> bool {
        !self.mesh.is_empty()
    }

    pub fn draw(&self, pass: &mut wgpu::RenderPass<'_>, shadow: bool) {
        if self.mesh.is_empty() {
            return;
        }
        pass.set_bind_group(1, &self.group, &[]);
        pass.set_vertex_buffer(0, self.buffer.slice(..));
        if !shadow {
            pass.set_pipeline(&self.shade);
            pass.draw(0..self.ground, 0..1);
        }
        pass.set_pipeline(if shadow { &self.shadow } else { &self.pipeline });
        pass.draw(self.ground..self.mesh.len() as u32, 0..1);
    }
}
