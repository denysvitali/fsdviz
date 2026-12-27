//! Grass blades on open verges (meadow.ts's renderer half; placement in
//! analysis/meadow.rs), Full only. One patch of bent blades per clump on
//! a 0.49 m world lattice within 23 m of the camera, where the latest
//! scan's channel 107 supports a broad verge (`analysis::meadow::clearance`,
//! margin 2 as scene.ts's `turf`), faded out under town paving.
use crate::analysis::meadow::random;
use crate::render::light::linear;
use glam::{Mat4, Vec3, Vec4};

/// meadow.ts `grassPatch`: 24 tapered blades with root-to-tip colours and
/// a sunlit seed head on every sixth. Interleaved position, normal and
/// linear colour (9 floats per vertex).
pub fn grass_patch() -> Vec<f32> {
    let (root, tip) = (linear(0x34471b), linear(0xd4c067));
    let mut out = Vec::new();
    let mut vertex = |p: [f64; 3], n: [f64; 3], c: Vec3| {
        out.extend(p.iter().chain(n.iter()).map(|&v| v as f32));
        out.extend_from_slice(&c.to_array());
    };
    for i in 0..24 {
        let x = random(i, 71, 1) - 0.5;
        let z = random(i, 71, 2) - 0.5;
        let angle = random(i, 71, 3) * std::f64::consts::TAU;
        let (dz, dx) = angle.sin_cos();
        let w = 0.012 + random(i, 71, 4) * 0.018;
        let lean = 0.05 + random(i, 71, 5) * 0.1;
        let height = 0.096 + random(i, 71, 6) * 0.19;
        let n = [dx * 0.32, 0.95, dz * 0.32];
        let hue = tip.lerp(root, (random(i, 71, 7) * 0.55) as f32);
        vertex([x - dz * w, 0.0, z + dx * w], n, root);
        vertex([x + dz * w, 0.0, z - dx * w], n, root);
        vertex([x + dx * lean, height, z + dz * lean], n, hue);
        if i % 6 == 0 {
            // Sunlit seed heads; the middle of each stalk gets its own
            // ridge so the silhouette shows when looking down at it.
            let (tx, tz) = (x + dx * lean, z + dz * lean);
            let seed = Vec3::new(0.93, 0.68, 0.21);
            let n = [dx * 0.5, 0.86, dz * 0.5];
            for (a, h) in [(0.0, -0.012), (-0.012, 0.014), (0.01, 0.014), (0.01, 0.014), (-0.012, 0.014), (0.0, 0.067)] {
                vertex([tx - dz * a + dx * h * 0.4, height + h, tz + dx * a + dz * h * 0.4], n, seed);
            }
        }
    }
    out
}

/// Frustum planes of a view-projection (wgpu depth 0..1), normalised.
pub fn frustum(view_proj: Mat4) -> [Vec4; 6] {
    let r = [view_proj.row(0), view_proj.row(1), view_proj.row(2), view_proj.row(3)];
    [r[3] + r[0], r[3] - r[0], r[3] + r[1], r[3] - r[1], r[2], r[3] - r[2]].map(|p| p / p.truncate().length().max(1e-9))
}

/// Whether a sphere touches the frustum.
pub fn sphere_visible(planes: &[Vec4; 6], centre: Vec3, radius: f32) -> bool {
    planes.iter().all(|p| p.truncate().dot(centre) + p.w >= -radius)
}

#[cfg(target_arch = "wasm32")]
pub use gpu::Meadow;

#[cfg(target_arch = "wasm32")]
mod gpu {
    use super::*;
    use crate::analysis::meadow::{clearance, clumps, Clump, CAPACITY, RADIUS};
    use crate::analysis::pose::{relative, PoseSample};
    use crate::analysis::route::route_index;
    use crate::analysis::terrain::{unpack_channel, RasterError, ScanChannel, Timeline, COUNT};
    use crate::log::model::Log;
    use crate::render::layers::env_gpu::{floats, Binding, Kit, Pipe, Shader};

    const PATCH_ATTRS: [wgpu::VertexAttribute; 3] = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x3];
    const CLUMP_ATTRS: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![3 => Float32x4];

    pub struct Meadow {
        kit: Kit,
        layout: wgpu::BindGroupLayout,
        module: Shader,
        pipeline: wgpu::RenderPipeline,
        group: wgpu::BindGroup,
        patch: wgpu::Buffer,
        patch_count: u32,
        /// Allocated on first use (Full with grass on).
        clumps: Option<wgpu::Buffer>,
        count: u32,
        /// The latest anchor scan's channel 107 and its pose.
        area: Vec<u8>,
        scan: Option<(u32, PoseSample)>,
        placed: Vec<Clump>,
    }

    impl Meadow {
        pub fn new(kit: &Kit) -> Meadow {
            let layout = kit.layout("meadow", &[(8, Binding::Uniform)]);
            let module = kit.module(crate::render::shader::Wgsl::Meadow);
            let pipeline = pipeline(kit, &module, &layout);
            // The bind group only needs a placeholder uniform (emissive tint).
            let uniform = kit.uniform("meadow", &[linear(0x49512c).extend(0.0).to_array()]);
            let group = kit.group("meadow", &layout, &[(8, uniform.as_entire_binding())]);
            let patch = grass_patch();
            Meadow {
                patch: kit.vertices("grass patch", &patch),
                patch_count: (patch.len() / 9) as u32,
                kit: kit.clone(),
                layout,
                module,
                pipeline,
                group,
                clumps: None,
                count: 0,
                area: vec![],
                scan: None,
                placed: vec![],
            }
        }

        /// Places clumps around the camera `eye` (scene frame). Returns
        /// whether anything changed.
        #[allow(clippy::too_many_arguments)] // one frame's meadow inputs
        pub fn update(
            &mut self,
            kit: &Kit,
            log: &Log,
            timeline: &Timeline,
            pose: Option<&PoseSample>,
            eye: Vec3,
            view_proj: Mat4,
            grade: &crate::render::lift::Grade,
            paved: f64,
            visible: bool,
        ) -> bool {
            if kit.target != self.kit.target {
                self.pipeline = pipeline(kit, &self.module, &self.layout);
                self.kit = kit.clone();
            }
            let was = self.count;
            self.count = 0;
            let Some(pose) = pose.filter(|_| visible) else { return was != 0 };
            // The latest anchor scan at or before the pose.
            let key = route_index(&timeline.anchors, pose.time).map(|k| *timeline.scan(&timeline.anchors[k]));
            let Some(scan) = key.filter(|s| s.pose.is_some()) else { return was != 0 };
            if self.scan.map(|s| s.0) != Some(scan.raster) {
                self.area.resize(COUNT, 0);
                let ok = unpack_channel(log, scan.raster as usize, ScanChannel::Area, &mut self.area);
                if ok != Ok(true) {
                    self.area.fill(0);
                }
                self.scan = if ok == Err(RasterError::Pending) {
                    None
                } else {
                    scan.pose.map(|p| (scan.raster, p))
                };
            }
            let Some((_, scan_pose)) = self.scan else { return was != 0 };
            let to_scan = relative(Some(pose), Some(&scan_pose));
            let area = &self.area;
            let cover = |x: f64, z: f64| {
                let (sx, sz) = (x * to_scan.c + z * to_scan.s + to_scan.dx, z * to_scan.c - x * to_scan.s + to_scan.dz);
                clearance(area, sx, sz, 2) * (1.0 - paved)
            };
            let planes = frustum(view_proj);
            let visible = |x: f64, z: f64| sphere_visible(&planes, grade.bend(Vec3::new(x as f32, 0.22, z as f32)), 0.6);
            let camera = [f64::from(eye.x), f64::from(eye.y), f64::from(eye.z)];
            if camera[1] >= RADIUS {
                return was != 0;
            }
            clumps(pose, camera, cover, visible, &mut self.placed);
            let data: Vec<[f32; 4]> = self.placed.iter().map(|c| [c.x as f32, c.z as f32, c.rotation as f32, c.height as f32]).collect();
            self.count = data.len().min(CAPACITY) as u32;
            if self.count > 0 {
                let buffer = self.clumps.get_or_insert_with(|| {
                    kit.device.create_buffer(&wgpu::BufferDescriptor {
                        label: Some("grass clumps"),
                        size: (CAPACITY * 16) as u64,
                        usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                        mapped_at_creation: false,
                    })
                });
                crate::render::gpu::write_buffer(&kit.queue, buffer, 0, bytemuck::cast_slice(&data[..self.count as usize]));
            }
            true
        }

        pub fn opaque(&self, pass: &mut wgpu::RenderPass<'_>) {
            let Some(clumps) = self.clumps.as_ref().filter(|_| self.count > 0) else { return };
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(1, &self.group, &[]);
            pass.set_vertex_buffer(0, self.patch.slice(..));
            pass.set_vertex_buffer(1, clumps.slice(..));
            pass.draw(0..self.patch_count, 0..self.count);
        }
    }

    fn pipeline(kit: &Kit, module: &Shader, layout: &wgpu::BindGroupLayout) -> wgpu::RenderPipeline {
        kit.pipeline(&Pipe {
            label: "meadow",
            module,
            vs: "vs_grass",
            fs: "fs_grass",
            buffers: &[Some(floats(9, wgpu::VertexStepMode::Vertex, &PATCH_ATTRS)), Some(floats(4, wgpu::VertexStepMode::Instance, &CLUMP_ATTRS))],
            layout,
            blend: None,
            cull: None,
            depth_write: true,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn patch_has_blades_and_seed_heads() {
        let p = grass_patch();
        // 24 blades × 3 vertices plus 4 seed heads × 6.
        assert_eq!(p.len(), (24 * 3 + 4 * 6) * 9);
        assert!(p.chunks(9).all(|v| v[1] >= -0.02 && v[1] < 0.36 && v[4] > 0.8));
    }

    #[test]
    fn frustum_culls_behind_the_camera() {
        let view = glam::camera::rh::view::look_at_mat4(Vec3::new(0.0, 2.0, 5.0), Vec3::ZERO, Vec3::Y);
        let proj = glam::camera::rh::proj::directx::perspective(1.0, 1.5, 0.1, 500.0);
        let planes = frustum(proj * view);
        assert!(sphere_visible(&planes, Vec3::ZERO, 0.6));
        assert!(!sphere_visible(&planes, Vec3::new(0.0, 0.0, 20.0), 0.6));
        assert!(!sphere_visible(&planes, Vec3::new(400.0, 0.0, 0.0), 0.6));
    }
}
