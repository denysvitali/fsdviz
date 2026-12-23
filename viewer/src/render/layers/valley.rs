//! Countryside beyond the scan (valley.ts's renderer half; terrain in
//! analysis/valley.rs) with the farmhouses of hamlet.rs, Full only.
//!
//! A fixed east/−north lattice of 137² vertices (8 m pitch) is rebuilt
//! when its 64 m-snapped centre or the drive's corridor changes; each
//! frame only the 64 m patches inside the camera frustum are indexed.
//! Heights sit at −0.085 m inside 142 m of the drive, under the road
//! surface, and rise into rolling fields beyond. Shading (shaders/valley.wgsl)
//! samples the sky's panorama for the far fade, so the layer binds the
//! sky's uniform, photo and sampler (bindings 8–10) beside its own.
use crate::analysis::valley::{CELLS, PITCH, REACH, STRIDE};

/// Cells per culling patch side (64 m).
const PATCH: usize = 8;

/// Smooth vertex normals of the lattice (three.js computeVertexNormals on
/// the rotated PlaneGeometry: area-weighted face normals, normalised).
pub fn normals(heights: &[f32]) -> Vec<[f32; 3]> {
    let pitch = PITCH as f32;
    let mut acc = vec![glam::Vec3::ZERO; heights.len()];
    let pos = |k: usize| glam::Vec3::new((k % STRIDE) as f32 * pitch, heights[k], (k / STRIDE) as f32 * pitch);
    for j in 0..CELLS {
        for i in 0..CELLS {
            let a = j * STRIDE + i;
            let (b, c, d) = (a + STRIDE, a + STRIDE + 1, a + 1);
            for (x, y, z) in [(a, b, d), (b, c, d)] {
                // (z − y) × (x − y), as three.js does for (a, b, c).
                let n = (pos(z) - pos(y)).cross(pos(x) - pos(y));
                acc[x] += n;
                acc[y] += n;
                acc[z] += n;
            }
        }
    }
    acc.iter().map(|n| n.normalize_or(glam::Vec3::Y).to_array()).collect()
}

/// The full index list in PlaneGeometry order: per cell (a, b, d, b, c, d).
pub fn indices() -> Vec<u32> {
    let mut out = Vec::with_capacity(CELLS * CELLS * 6);
    for j in 0..CELLS {
        for i in 0..CELLS {
            let a = (j * STRIDE + i) as u32;
            let (b, c, d) = (a + STRIDE as u32, a + STRIDE as u32 + 1, a + 1);
            out.extend_from_slice(&[a, b, d, b, c, d]);
        }
    }
    out
}

/// Visible 64 m patches for a local-frame → clip matrix (conservative:
/// a patch is dropped only when all eight corners lie beyond one plane).
pub fn visible_patches(clip: glam::Mat4) -> Vec<(usize, usize)> {
    let mut out = vec![];
    for j in (0..CELLS).step_by(PATCH) {
        for i in (0..CELLS).step_by(PATCH) {
            let (x, z) = ((i as f64 * PITCH - REACH) as f32, (j as f64 * PITCH - REACH) as f32);
            let size = (PATCH as f64 * PITCH) as f32;
            let mut outside = [true; 6];
            for corner in 0..8 {
                let p = glam::Vec3::new(
                    x + if corner & 1 != 0 { size } else { 0.0 },
                    if corner & 2 != 0 { 21.0 } else { -2.0 },
                    z + if corner & 4 != 0 { size } else { 0.0 },
                );
                let c = clip * p.extend(1.0);
                let tests = [c.x < -c.w, c.x > c.w, c.y < -c.w, c.y > c.w, c.z < 0.0, c.z > c.w];
                for (o, t) in outside.iter_mut().zip(tests) {
                    *o &= t;
                }
            }
            if !outside.iter().any(|&o| o) {
                out.push((i, j));
            }
        }
    }
    out
}

/// The index subset for `patches` (valley.ts `cull`): eight rows of 48.
pub fn cull(full: &[u32], patches: &[(usize, usize)], out: &mut Vec<u32>) {
    out.clear();
    for &(i, j) in patches {
        for k in 0..PATCH {
            if j + k >= CELLS {
                break;
            }
            let start = ((j + k) * CELLS + i) * 6;
            let end = start + 6 * PATCH.min(CELLS - i);
            out.extend_from_slice(&full[start..end]);
        }
    }
}

#[cfg(target_arch = "wasm32")]
pub use gpu::{Valley, ValleyInput};

#[cfg(target_arch = "wasm32")]
mod gpu {
    use super::*;
    use crate::analysis::hamlet::{houses, House, CAPACITY};
    use crate::analysis::pose::{with_poses, PoseSample, Poses};
    use crate::analysis::terrain::js_round;
    use crate::analysis::valley::{Corridor, Countryside};
    use crate::render::layers::env_gpu::{floats, Binding, Kit, Pipe};
    use crate::render::layers::env_light::Sun;
    use crate::render::layers::env_mesh::anchor;
    use crate::render::layers::env_sky::{load, texture_bytes};
    use crate::render::layers::hamlet::{self, MASK};
    use bytemuck::{Pod, Zeroable};
    use std::cell::RefCell;
    use std::rc::Rc;

    const GRASS: &[u8] = include_bytes!("../../../../assets/landscape/grass.webp");
    const TURF: &[u8] = include_bytes!("../../../../assets/landscape/turf.webp");

    /// One frame's countryside inputs.
    pub struct ValleyInput<'a> {
        pub poses: Poses<'a>,
        pub pose: Option<PoseSample>,
        pub visible: bool,
        /// Farmhouses and their baked shadows.
        pub farms: bool,
        /// The key light's bearing offset and slope (baked shadows).
        pub sun: Sun,
        /// Scene view-projection, for culling 64 m patches.
        pub view_proj: glam::Mat4,
        /// The sky's bindings 8–10 (uniform, panorama, sampler) and its
        /// generation: the far terrain fades into the same panorama.
        pub sky: (&'a wgpu::Buffer, &'a wgpu::TextureView, &'a wgpu::Sampler, u64),
        /// Real buildings: no farmhouses where their tiles settled.
        pub cover: &'a crate::render::layers::buildings_fit::Cover,
        pub warmth: f32,
        pub urban: f32,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Pod, Zeroable)]
    struct Uniform {
        anchor: [[f32; 4]; 4],
        centre: [f32; 4],
        params: [f32; 4],
    }

    type Slot = Rc<RefCell<Option<Result<wgpu::TextureView, String>>>>;

    const GROUND_ATTRS: [wgpu::VertexAttribute; 3] =
        wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x3];
    const HOUSE_ATTRS: [wgpu::VertexAttribute; 3] =
        wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x2];
    const PLACE_ATTRS: [wgpu::VertexAttribute; 2] = wgpu::vertex_attr_array![3 => Float32x4, 4 => Float32x4];

    /// GPU state, created on the first visible frame (Full only).
    struct Gpu {
        layout: wgpu::BindGroupLayout,
        module: wgpu::ShaderModule,
        ground: wgpu::RenderPipeline,
        house: wgpu::RenderPipeline,
        uniform: wgpu::Buffer,
        sampler: wgpu::Sampler,
        grass: Slot,
        turf: Slot,
        placeholder: wgpu::TextureView,
        mask: wgpu::Texture,
        mask_view: wgpu::TextureView,
        atlas: wgpu::TextureView,
        vertices: wgpu::Buffer,
        index: wgpu::Buffer,
        house_mesh: wgpu::Buffer,
        house_vertices: u32,
        instances: wgpu::Buffer,
        group: Option<wgpu::BindGroup>,
        /// (sky generation, grass ready, turf ready) of `group`.
        bound: (u64, bool, bool),
    }

    pub struct Valley {
        kit: Kit,
        gpu: Option<Gpu>,
        corridor: Corridor,
        grid: Countryside,
        full_index: Vec<u32>,
        used: Vec<u32>,
        patches: Vec<(usize, usize)>,
        /// Centre, section start and path length of the built lattice.
        built: Option<(f64, f64, f64, usize)>,
        /// Sun angle and centre the farmhouses were placed for.
        populated: Option<(f32, f64, f64, u64)>,
        houses: Vec<House>,
        mask: Vec<u8>,
        house_count: u32,
        /// The last local → scene placement (the car moved).
        place: Option<glam::Mat4>,
        visible: bool,
        farms: bool,
    }

    impl Valley {
        pub fn new(kit: &Kit, _full: bool) -> Valley {
            Valley {
                kit: kit.clone(),
                gpu: None,
                corridor: Corridor::default(),
                grid: Countryside::default(),
                full_index: vec![],
                used: vec![],
                patches: vec![],
                built: None,
                populated: None,
                houses: vec![],
                mask: vec![],
                house_count: 0,
                place: None,
                visible: false,
                farms: false,
            }
        }

        /// Whether anything changed.
        pub fn update(&mut self, kit: &Kit, input: &ValleyInput) -> bool {
            let visible = input.visible && input.pose.is_some();
            let mut changed = visible != self.visible;
            self.visible = visible;
            let Some(pose) = input.pose.filter(|_| visible) else { return changed };
            if self.gpu.is_none() {
                self.gpu = Some(Gpu::new(kit));
                self.full_index = indices();
            }
            if kit.target != self.kit.target {
                self.kit = kit.clone();
                self.gpu.as_mut().expect("created above").pipelines(kit);
                changed = true;
            }
            let (cx, cz) = (64.0 * js_round(pose.east / 64.0), -64.0 * js_round(pose.north / 64.0));
            let time = pose.time;
            let corridor = &mut self.corridor;
            let section = with_poses!(input.poses, route => corridor.update(route, time).map(|s| (s.time, s.path.clone())));
            let Some((start, path)) = section else {
                self.visible = false;
                return true;
            };
            let gpu = self.gpu.as_mut().expect("created above");
            let key = (cx, cz, start, path.len());
            if self.built != Some(key) {
                self.built = Some(key);
                self.grid.build(cx, cz, &path);
                let normals = normals(&self.grid.heights);
                let mut data = Vec::with_capacity(STRIDE * STRIDE * 9);
                for (k, n) in normals.iter().enumerate() {
                    let (i, j) = (k % STRIDE, k / STRIDE);
                    data.extend_from_slice(&[(i as f64 * PITCH - REACH) as f32, self.grid.heights[k], (j as f64 * PITCH - REACH) as f32]);
                    data.extend_from_slice(n);
                    data.extend_from_slice(&self.grid.tints[k * 3..k * 3 + 3]);
                }
                kit.queue.write_buffer(&gpu.vertices, 0, bytemuck::cast_slice(&data));
                self.populated = None;
                self.patches.clear();
                changed = true;
            }
            self.farms = input.farms;
            if input.farms && self.populated != Some((input.sun.angle, cx, cz, input.cover.version)) {
                self.populated = Some((input.sun.angle, cx, cz, input.cover.version));
                let grid = &self.grid;
                houses(cx, cz, |x, z| grid.foundation(x, z), &mut self.houses);
                self.houses.retain(|h| !input.cover.covers(cx + h.x, -(cz + h.z)));
                self.houses.truncate(CAPACITY);
                self.mask.resize(MASK * MASK, 255);
                hamlet::bake_shadows(&self.houses, f64::from(input.sun.angle), f64::from(input.sun.slope), &mut self.mask);
                kit.write_mask(&gpu.mask, &self.mask);
                let data: Vec<[f32; 8]> = self.houses.iter().map(hamlet::instance).collect();
                kit.queue.write_buffer(&gpu.instances, 0, bytemuck::cast_slice(&data));
                self.house_count = data.len() as u32;
                changed = true;
            }
            let place = anchor(cx, -cz, &pose);
            let patches = visible_patches(input.view_proj * place);
            if patches != self.patches {
                cull(&self.full_index, &patches, &mut self.used);
                if !self.used.is_empty() {
                    kit.queue.write_buffer(&gpu.index, 0, bytemuck::cast_slice(&self.used));
                }
                self.patches = patches;
            }
            kit.write(
                &gpu.uniform,
                &Uniform {
                    anchor: place.to_cols_array_2d(),
                    centre: [cx as f32, -cz as f32, 0.0, 0.0],
                    params: [input.warmth, input.urban, if input.farms { 1.0 } else { 0.0 }, 0.0],
                },
            );
            changed |= gpu.bind(kit, input.sky);
            changed |= self.place != Some(place);
            self.place = Some(place);
            changed
        }

        pub fn opaque(&self, pass: &mut wgpu::RenderPass<'_>) {
            let Some(gpu) = self.gpu.as_ref().filter(|_| self.visible) else { return };
            let Some(group) = &gpu.group else { return };
            pass.set_bind_group(1, group, &[]);
            if !self.used.is_empty() {
                pass.set_pipeline(&gpu.ground);
                pass.set_vertex_buffer(0, gpu.vertices.slice(..));
                pass.set_index_buffer(gpu.index.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..self.used.len() as u32, 0, 0..1);
            }
            if self.farms && self.house_count > 0 {
                pass.set_pipeline(&gpu.house);
                pass.set_vertex_buffer(0, gpu.house_mesh.slice(..));
                pass.set_vertex_buffer(1, gpu.instances.slice(..));
                pass.draw(0..gpu.house_vertices, 0..self.house_count);
            }
        }

        /// Grass and turf (768² with mips), the farmhouse atlas (1024²
        /// with mips) and the shadow mask (512², one byte), once allocated.
        pub fn texture_bytes(&self) -> u64 {
            if self.gpu.is_none() {
                return 0;
            }
            2 * texture_bytes(768, 768) + texture_bytes(1024, 1024) + (MASK * MASK) as u64
        }
    }

    impl Gpu {
        fn new(kit: &Kit) -> Gpu {
            let layout = kit.layout(
                "valley",
                &[
                    (8, Binding::Uniform),
                    (9, Binding::Texture),
                    (10, Binding::Sampler),
                    (11, Binding::Uniform),
                    (12, Binding::Texture),
                    (13, Binding::Texture),
                    (14, Binding::Sampler),
                    (15, Binding::Texture),
                    (16, Binding::Texture),
                ],
            );
            let module =
                kit.module("valley", &format!("{}\n{}", include_str!("../shaders/env_sky.wgsl"), include_str!("../shaders/valley.wgsl")));
            let (ground, house) = pipelines(kit, &module, &layout);
            let mask = kit.mask_texture(MASK as u32, MASK as u32, &vec![255u8; MASK * MASK]);
            let farmhouse = hamlet::farmhouse();
            let vertex_bytes = (STRIDE * STRIDE * 9 * 4) as u64;
            let buffer = |label, size, usage| {
                kit.device.create_buffer(&wgpu::BufferDescriptor { label: Some(label), size, usage: usage | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false })
            };
            Gpu {
                uniform: kit.uniform("valley", &Uniform::zeroed()),
                sampler: kit.sampler(true),
                grass: load(kit, GRASS, 768),
                turf: load(kit, TURF, 768),
                placeholder: kit.solid([120, 120, 120, 255]),
                mask_view: mask.create_view(&Default::default()),
                mask,
                atlas: hamlet::elevations(kit),
                vertices: buffer("valley vertices", vertex_bytes, wgpu::BufferUsages::VERTEX),
                index: buffer("valley index", (CELLS * CELLS * 6 * 4) as u64, wgpu::BufferUsages::INDEX),
                house_vertices: (farmhouse.len() / 8) as u32,
                house_mesh: kit.vertices("farmhouse", &farmhouse),
                instances: buffer("farmhouses", (CAPACITY * 32) as u64, wgpu::BufferUsages::VERTEX),
                group: None,
                bound: (u64::MAX, false, false),
                layout,
                module,
                ground,
                house,
            }
        }

        fn pipelines(&mut self, kit: &Kit) {
            (self.ground, self.house) = pipelines(kit, &self.module, &self.layout);
        }

        /// Rebuilds the bind group when the sky's or a texture changed.
        fn bind(&mut self, kit: &Kit, sky: (&wgpu::Buffer, &wgpu::TextureView, &wgpu::Sampler, u64)) -> bool {
            let ready = |s: &Slot| matches!(&*s.borrow(), Some(Ok(_)));
            let key = (sky.3, ready(&self.grass), ready(&self.turf));
            if self.group.is_some() && key == self.bound {
                return false;
            }
            self.bound = key;
            let (grass, turf) = (self.grass.borrow(), self.turf.borrow());
            let view = |s: &Option<Result<wgpu::TextureView, String>>| match s {
                Some(Ok(v)) => v.clone(),
                _ => self.placeholder.clone(),
            };
            let (grass_view, turf_view) = (view(&grass), view(&turf));
            drop((grass, turf));
            self.group = Some(kit.group(
                "valley",
                &self.layout,
                &[
                    (8, sky.0.as_entire_binding()),
                    (9, wgpu::BindingResource::TextureView(sky.1)),
                    (10, wgpu::BindingResource::Sampler(sky.2)),
                    (11, self.uniform.as_entire_binding()),
                    (12, wgpu::BindingResource::TextureView(&grass_view)),
                    (13, wgpu::BindingResource::TextureView(&turf_view)),
                    (14, wgpu::BindingResource::Sampler(&self.sampler)),
                    (15, wgpu::BindingResource::TextureView(&self.mask_view)),
                    (16, wgpu::BindingResource::TextureView(&self.atlas)),
                ],
            ));
            true
        }
    }

    fn pipelines(kit: &Kit, module: &wgpu::ShaderModule, layout: &wgpu::BindGroupLayout) -> (wgpu::RenderPipeline, wgpu::RenderPipeline) {
        let ground = kit.pipeline(&Pipe {
            label: "valley",
            module,
            vs: "vs_ground",
            fs: "fs_ground",
            buffers: &[Some(floats(9, wgpu::VertexStepMode::Vertex, &GROUND_ATTRS))],
            layout,
            blend: None,
            cull: Some(wgpu::Face::Back),
            depth_write: true,
        });
        let house = kit.pipeline(&Pipe {
            label: "farmhouses",
            module,
            vs: "vs_house",
            fs: "fs_house",
            buffers: &[
                Some(floats(8, wgpu::VertexStepMode::Vertex, &HOUSE_ATTRS)),
                Some(floats(8, wgpu::VertexStepMode::Instance, &PLACE_ATTRS)),
            ],
            layout,
            blend: None,
            cull: None,
            depth_write: true,
        });
        (ground, house)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::valley::Countryside;

    #[test]
    fn flat_lattice_normals_point_up_and_indices_cover_every_cell() {
        let n = normals(&vec![0.0; STRIDE * STRIDE]);
        assert!(n.iter().all(|v| (v[1] - 1.0).abs() < 1e-6));
        let full = indices();
        assert_eq!(full.len(), CELLS * CELLS * 6);
        let all: Vec<_> = (0..CELLS).step_by(PATCH).flat_map(|j| (0..CELLS).step_by(PATCH).map(move |i| (i, j))).collect();
        let mut out = vec![];
        cull(&full, &all, &mut out);
        let mut sorted = out.clone();
        sorted.sort_unstable();
        let mut expect = full.clone();
        expect.sort_unstable();
        assert_eq!(sorted, expect);
        // Hills tilt their normals.
        let mut grid = Countryside::default();
        grid.build(0.0, 0.0, &[[0.0, 0.0]]);
        assert!(normals(&grid.heights).iter().any(|v| v[1] < 0.99));
    }

    #[test]
    fn culls_patches_behind_the_camera() {
        // Looking down −Z from 3 m: patches far behind (+Z) are dropped.
        let view = glam::camera::rh::view::look_at_mat4(glam::Vec3::new(0.0, 3.0, 0.0), glam::Vec3::new(0.0, 0.0, -10.0), glam::Vec3::Y);
        let proj = glam::camera::rh::proj::directx::perspective(0.9, 1.6, 0.1, 2000.0);
        let seen = visible_patches(proj * view);
        let total = CELLS.div_ceil(PATCH).pow(2);
        assert!(!seen.is_empty() && seen.len() < total / 2 + total / 8, "{} of {total}", seen.len());
        assert!(seen.iter().all(|&(_, j)| (j as f64 * PITCH - REACH) < 64.0));
    }
}
