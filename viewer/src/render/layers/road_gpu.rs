//! The road surface on the GPU (shaders/road.wgsl): the four registered
//! scan textures, the relief bank (a grid at raster spacing whose index
//! list `relief::ReliefMesh` refines per frame in Full, decimated ×3 and
//! static in Fast) and the 256 m floor around it, whose triangles over the
//! bank are drawn as an unlit seal while the camera is above the scan.
//!
//! GPU memory: layers 4 × 392 KB; Full bank 1 MB vertices (x, z) + 3 MB
//! indices, Fast 0.1 MB + 0.3 MB; floor 9 KB + 25 KB. Live's unshadowed
//! mesh uses 46 KB + 68 KB. Height and raise come per draw from a
//! two-entry instance buffer.
use super::env_gpu::{floats, Binding, Kit, Pipe, Shader};
use super::road_maps::{self, RoadMaps};
use crate::analysis::relief::{Frustum, BANK_ROWS};
use crate::analysis::surface::{within_scan, Layer, Surface};
use crate::analysis::terrain::{HEIGHT, ROW, SCALE, WIDTH};
use bytemuck::{Pod, Zeroable};
use std::ops::Range;

/// `Road` in road.wgsl.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, Pod, Zeroable)]
pub struct RoadUniform {
    pub transforms: [[f32; 4]; 4],
    pub blend: [f32; 4],
    pub pose: [f32; 4],
    pub look: [f32; 4],
    pub mode: [f32; 4],
    pub mounts: [f32; 4],
    pub lamps: [f32; 4],
}

/// three.js PlaneGeometry(w, h, nx, ny).rotateX(−π/2): vertices row by row
/// from −z to +z, x from −w/2; two triangles per cell (a b d, b c d).
fn plane(w: f64, h: f64, nx: usize, ny: usize, z0: f64) -> (Vec<[f32; 2]>, Vec<u32>) {
    let mut vertices = Vec::with_capacity((nx + 1) * (ny + 1));
    for iy in 0..=ny {
        for ix in 0..=nx {
            let x = -w / 2.0 + w * ix as f64 / nx as f64;
            let z = z0 + h * iy as f64 / ny as f64;
            vertices.push([x as f32, z as f32]);
        }
    }
    let row = nx as u32 + 1;
    let mut indices = Vec::with_capacity(nx * ny * 6);
    for iy in 0..ny as u32 {
        for ix in 0..nx as u32 {
            let (a, b, c, d) = (ix + row * iy, ix + row * (iy + 1), ix + 1 + row * (iy + 1), ix + 1 + row * iy);
            indices.extend_from_slice(&[a, b, d, b, c, d]);
        }
    }
    (vertices, indices)
}

/// The floor: covered triangles last, so a prefix draws the perimeter.
fn floor() -> (Vec<[f32; 2]>, Vec<u32>, u32) {
    let (vertices, indices) = plane(256.0, 256.0, 32, 32, -128.0);
    let (mut outside, mut inside) = (vec![], vec![]);
    for face in indices.chunks_exact(3) {
        let covered = face.iter().all(|&j| {
            let v = vertices[j as usize];
            within_scan(f64::from(v[0]), f64::from(v[1]))
        });
        (if covered { &mut inside } else { &mut outside }).extend_from_slice(face);
    }
    let perimeter = outside.len() as u32;
    outside.extend(inside);
    (vertices, outside, perimeter)
}

/// The relief bank: the scan plus 36 m beyond its far edge, at raster
/// spacing (Full: exactly the grid `ReliefMesh` indexes) or every third.
fn bank(stride: usize) -> (Vec<[f32; 2]>, Vec<u32>) {
    let (w, rows) = ((WIDTH - 1) as f64, BANK_ROWS as f64);
    let nx = (WIDTH - 1).div_ceil(stride);
    let ny = BANK_ROWS.div_ceil(stride);
    plane(w / SCALE, rows / SCALE, nx, ny, -ROW / SCALE)
}

const VERTEX: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![0 => Float32x2];
const LEVEL: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![1 => Float32x2];
/// Per draw (instance 0 floor, 1 bank): height, raise.
const LEVELS: [[f32; 2]; 2] = [[-0.014, 0.0], [0.0, 1.0]];

/// The view-projection and how far the slope of our road takes things down and
/// up (`Grade::reach`).
type View = (glam::Mat4, [f32; 2]);

// Keep the mesh much denser close to the camera, where the lane
// evidence, shoulders and lamp pools change over a few tens of cm.
struct Paving {
    x: [f32; 65],
    z: [f32; 89],
}

impl Paving {
    fn new() -> Self {
        fn axis<const N: usize>() -> [f32; N] {
            std::array::from_fn(|i| {
                let t = (-1. + 2. * i as f64 / (N - 1) as f64) as f32;
                10. * t + 118. * t.powi(7)
            })
        }
        Self { x: axis(), z: axis() }
    }

    fn vertices(&self) -> Vec<[f32; 2]> {
        self.z.iter().flat_map(|&z| self.x.iter().map(move |&x| [x, z])).collect()
    }

    // The live vertex shader shades every submitted corner, even behind
    // the camera. Cull whole cells against the surface in vs_paving, on any
    // slope there is, with 5 cm of slack for rounding. Keep both faces at the
    // boundary.
    fn indices(&self, view: Option<View>) -> Vec<u16> {
        let clip = view.map(|(m, slope)| (Frustum::from_view_projection(&m.to_cols_array()), slope.map(f64::from)));
        let height = f64::from(LEVELS[0][0]);
        let stride = self.x.len();
        let mut indices = Vec::with_capacity((stride - 1) * (self.z.len() - 1) * 6);
        for (row, z) in self.z.windows(2).enumerate() {
            for (column, x) in self.x.windows(2).enumerate() {
                if let Some((f, [low, high])) = &clip {
                    let lo = [f64::from(x[0]), height + low, f64::from(z[0])].map(|p| p - 0.05);
                    let hi = [f64::from(x[1]), height + high, f64::from(z[1])].map(|p| p + 0.05);
                    if !f.intersects_box(lo, hi) {
                        continue;
                    }
                }
                let a = (row * stride + column) as u16;
                let b = a + stride as u16;
                indices.extend_from_slice(&[a, b, a + 1, b, b + 1, a + 1]);
            }
        }
        indices
    }
}

#[test]
fn live_floor_preserves_extent_winding_and_near_field_density() {
    let grid = Paving::new();
    let points = grid.vertices();
    let indices = grid.indices(None);
    let (original, faces) = plane(2., 2., 64, 88, -1.);
    assert_eq!(points, original.iter().map(|p| p.map(|x| 10. * x + 118. * x.powi(7))).collect::<Vec<_>>());
    assert!(indices.iter().copied().map(u32::from).eq(faces));
    assert_eq!(points[0], [-128., -128.]);
    assert_eq!(points.last(), Some(&[128., 128.]));
    assert!(points.contains(&[0., 0.]));
    for tri in indices.chunks_exact(3) {
        let [a, b, c] = [tri[0], tri[1], tri[2]].map(|i| glam::Vec2::from(points[i as usize]));
        assert!((b - a).perp_dot(c - a) < 0.);
        if a.abs().max_element() <= 4. {
            assert!((b - a).abs().max((c - a).abs()).max_element() < 0.45);
        }
    }
}

#[test]
fn live_floor_culls_only_cells_wholly_outside_one_clip_plane() {
    use crate::render::camera::{CameraRig, View};
    let grid = Paving::new();
    let vertices = grid.vertices();
    let all = grid.indices(None);
    for aspect in [740. / 1100., 1920. / 1100.] {
        let mut rig = CameraRig::new(View::Follow, aspect);
        rig.frame_live(aspect);
        for yaw in [0., 0.8, -1.5, 3.1] {
            let view = rig.view_projection() * glam::Mat4::from_rotation_y(yaw);
            let kept = grid.indices(Some((view, [0.; 2])));
            assert!(!kept.is_empty() && kept.len() < all.len() * 3 / 4);
            let mut cells = kept.chunks_exact(6).peekable();
            for cell in all.chunks_exact(6) {
                if cells.next_if_eq(&cell).is_some() {
                    continue;
                }
                // Reproject each omitted quad independently. A cell that
                // straddles the screen can have all four corners outside.
                let codes = [0, 1, 2, 4].map(|i| {
                    let [x, z] = vertices[usize::from(cell[i])];
                    let p = view * glam::Vec4::new(x, LEVELS[0][0], z, 1.);
                    [p.w + p.x, p.w - p.x, p.w + p.y, p.w - p.y, p.z, p.w - p.z]
                });
                assert!((0..6).any(|plane| codes.iter().all(|p| p[plane] < 0.)));
            }
            assert_eq!(cells.next(), None);
        }
    }
}

struct LiveFloor {
    pipeline: wgpu::RenderPipeline,
    vertices: wgpu::Buffer,
    indices: wgpu::Buffer,
    count: u32,
    view: Option<View>,
}

pub struct SurfaceGpu {
    kit: Kit,
    layout: wgpu::BindGroupLayout,
    module: Shader,
    road: wgpu::RenderPipeline,
    seal: wgpu::RenderPipeline,
    live_floor: Option<LiveFloor>,
    use_live_floor: bool,
    uniform: wgpu::Buffer,
    layers: [wgpu::Texture; 4],
    lanes: wgpu::TextureView,
    versions: [u32; 4],
    layer_sampler: wgpu::Sampler,
    tile_sampler: wgpu::Sampler,
    group: Option<(u32, wgpu::BindGroup)>,
    levels: wgpu::Buffer,
    floor_vertices: wgpu::Buffer,
    floor_indices: wgpu::Buffer,
    floor_total: u32,
    floor_perimeter: u32,
    bank_vertices: wgpu::Buffer,
    bank_indices: wgpu::Buffer,
    bank_count: u32,
    fast: bool,
    /// What draws this frame.
    pub show_bank: bool,
    /// The floor over the bank is out of sight: a plain colour will do.
    pub covered: bool,
    pub hidden: bool,
}

fn layer_texture(kit: &Kit) -> wgpu::Texture {
    kit.device.create_texture(&wgpu::TextureDescriptor {
        label: Some("road layer"),
        size: wgpu::Extent3d { width: WIDTH as u32, height: HEIGHT as u32, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8Unorm,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
        texture_binding_view_dimension: None,
    })
}

impl SurfaceGpu {
    pub fn new(kit: &Kit, fast: bool) -> SurfaceGpu {
        let module = kit.module("road", include_str!("../shaders/road.wgsl"));
        let mut entries = vec![(8, Binding::Uniform)];
        entries.extend((9..13).map(|b| (b, Binding::Texture)));
        entries.push((13, Binding::Sampler));
        entries.extend((14..17).map(|b| (b, Binding::Texture)));
        entries.push((17, Binding::Sampler));
        let layout = kit.layout("road", &entries);
        let (road, seal) = Self::pipelines(kit, &module, &layout);
        let (fv, fi, perimeter) = floor();
        let (bv, bi) = bank(if fast { 3 } else { 1 });
        let bank_indices = if fast {
            kit.indices("road bank", &bi)
        } else {
            // Refined per frame: room for every cell.
            kit.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("road bank"),
                size: (bi.len() * 4) as u64,
                usage: wgpu::BufferUsages::INDEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            })
        };
        let layer_sampler = kit.device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("road layer"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let tile_sampler = road_maps::sampler(kit, if fast { 1 } else { 4 });
        let layers = std::array::from_fn(|_| layer_texture(kit));
        let mut surface = SurfaceGpu {
            lanes: layers[0].create_view(&Default::default()),
            road,
            seal,
            live_floor: None,
            use_live_floor: false,
            uniform: kit.uniform("road", &RoadUniform::default()),
            layers,
            versions: [u32::MAX; 4],
            layer_sampler,
            tile_sampler,
            group: None,
            levels: kit.vertices("road levels", &LEVELS),
            floor_vertices: kit.vertices("road floor", &fv),
            floor_indices: kit.indices("road floor", &fi),
            floor_total: fi.len() as u32,
            floor_perimeter: perimeter,
            bank_vertices: kit.vertices("road bank", &bv),
            bank_count: if fast { bi.len() as u32 } else { 0 },
            bank_indices,
            fast,
            show_bank: false,
            covered: false,
            hidden: false,
            module,
            layout,
            kit: kit.clone(),
        };
        surface.prepare_live();
        surface
    }

    fn pipelines(kit: &Kit, module: &Shader, layout: &wgpu::BindGroupLayout) -> (wgpu::RenderPipeline, wgpu::RenderPipeline) {
        let buffers = [Some(floats(2, wgpu::VertexStepMode::Vertex, &VERTEX)), Some(floats(2, wgpu::VertexStepMode::Instance, &LEVEL))];
        let pipe = |label, fs| {
            kit.pipeline(&Pipe {
                label,
                module,
                vs: "vs_road",
                fs,
                buffers: &buffers,
                layout,
                blend: None,
                cull: Some(wgpu::Face::Back),
                depth_write: true,
            })
        };
        let road = if kit.live { "fs_live_road" } else { "fs_road" };
        (pipe("road", road), pipe("road seal", "fs_seal"))
    }

    /// Rebuilds the pipelines for a new scene target (MSAA change).
    pub fn retarget(&mut self, kit: &Kit) {
        self.kit = kit.clone();
        self.live_floor = None;
        (self.road, self.seal) = Self::pipelines(kit, &self.module, &self.layout);
        self.prepare_live();
    }

    /// Slow frames switch the live look to the unshadowed road. Compiling
    /// it only then prolongs the stall.
    fn prepare_live(&mut self) {
        if self.kit.live {
            self.prepare_paving(None);
        }
    }

    /// Prime the unshadowed road even if the first visible scene uses
    /// sun shadows. EGL drivers can compile only at the first draw.
    #[cfg(feature = "native")]
    pub fn warm_paving(&mut self, pass: &mut wgpu::RenderPass<'_>) {
        let previous = self.use_live_floor;
        self.prepare_paving(None);
        self.use_live_floor = true;
        self.draw(pass);
        self.use_live_floor = previous;
    }

    fn prepare_paving(&mut self, view: Option<View>) {
        let floor = self.live_floor.get_or_insert_with(|| {
            let grid = Paving::new();
            let indices = grid.indices(None);
            let pipeline = self.kit.pipeline(&Pipe {
                label: "live paving",
                module: &self.module,
                vs: "vs_paving",
                fs: "fs_paving",
                buffers: &[Some(floats(2, wgpu::VertexStepMode::Vertex, &VERTEX))],
                layout: &self.layout,
                blend: None,
                cull: Some(wgpu::Face::Back),
                depth_write: true,
            });
            LiveFloor {
                pipeline,
                vertices: self.kit.vertices("live paving", &grid.vertices()),
                indices: self.kit.indices("live paving", &indices),
                count: indices.len() as u32,
                view: None,
            }
        });
        if view.is_some() && floor.view != view {
            let indices = Paving::new().indices(view);
            floor.view = view;
            floor.count = indices.len() as u32;
            if !indices.is_empty() {
                self.kit.queue.write_buffer(&floor.indices, 0, bytemuck::cast_slice(&indices));
            }
        }
    }

    /// Interpolate broad shading on the ground mesh. Keep the aggregate
    /// and road paint at pixel resolution. Only camera moves change the
    /// visible cells, even as new scans arrive and render scale changes.
    pub fn vertex_paving(&mut self, view: Option<View>) {
        self.use_live_floor = view.is_some();
        if self.use_live_floor {
            self.prepare_paving(view);
        }
    }

    pub fn fast(&self) -> bool {
        self.fast
    }

    /// Uploads changed slots; returns whether any did.
    pub fn upload(&mut self, surface: &Surface) -> bool {
        let mut changed = false;
        for (i, layer) in surface.layers.iter().enumerate() {
            if self.versions[i] == layer.version {
                continue;
            }
            self.versions[i] = layer.version;
            self.kit.queue.write_texture(
                self.layers[i].as_image_copy(),
                &layer.data,
                wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(4 * WIDTH as u32), rows_per_image: None },
                self.layers[i].size(),
            );
            changed = true;
        }
        changed
    }

    /// Uploads the columns and rows of a slot that its last version changed.
    /// Leaves it to [`Self::upload`] if the one before isn't resident.
    pub fn patch(&mut self, slot: usize, layer: &Layer, [columns, rows]: [Range<usize>; 2]) -> bool {
        if self.versions[slot].wrapping_add(1) != layer.version {
            return false;
        }
        self.versions[slot] = layer.version;
        let mut to = self.layers[slot].as_image_copy();
        to.origin = wgpu::Origin3d { x: columns.start as u32, y: rows.start as u32, z: 0 };
        self.kit.queue.write_texture(
            to,
            &layer.data,
            wgpu::TexelCopyBufferLayout {
                offset: 4 * (rows.start * WIDTH + columns.start) as u64,
                bytes_per_row: Some(4 * WIDTH as u32),
                rows_per_image: None,
            },
            wgpu::Extent3d { width: columns.len() as u32, height: rows.len() as u32, depth_or_array_layers: 1 },
        );
        true
    }

    pub fn lanes(&self) -> wgpu::TextureView {
        self.lanes.clone()
    }

    pub fn write(&self, u: &RoadUniform) {
        self.kit.write(&self.uniform, u);
    }

    /// Full: the refined bank triangles.
    pub fn set_bank(&mut self, indices: &[u32]) {
        if !indices.is_empty() {
            self.kit.queue.write_buffer(&self.bank_indices, 0, bytemuck::cast_slice(indices));
        }
        self.bank_count = indices.len() as u32;
    }

    /// Whether the camera stands over the bank (the floor there is covered).
    pub fn over_bank(eye: glam::Vec3) -> bool {
        within_scan(f64::from(eye.x), f64::from(eye.z))
    }

    /// (Re)binds after the tiles changed.
    pub fn bind(&mut self, maps: &RoadMaps) {
        if self.group.as_ref().is_some_and(|(v, _)| *v == maps.version) {
            return;
        }
        let views: Vec<wgpu::TextureView> = self.layers.iter().map(|t| t.create_view(&Default::default())).collect();
        fn res(v: &wgpu::TextureView) -> wgpu::BindingResource<'_> {
            wgpu::BindingResource::TextureView(v)
        }
        let mut entries = vec![(8, self.uniform.as_entire_binding())];
        entries.extend(views.iter().enumerate().map(|(i, v)| (9 + i as u32, res(v))));
        entries.push((13, wgpu::BindingResource::Sampler(&self.layer_sampler)));
        entries.push((14, res(&maps.asphalt)));
        entries.push((15, res(&maps.grass)));
        entries.push((16, res(&maps.turf)));
        entries.push((17, wgpu::BindingResource::Sampler(&self.tile_sampler)));
        let group = self.kit.group("road", &self.layout, &entries);
        self.group = Some((maps.version, group));
    }

    pub fn draw(&self, pass: &mut wgpu::RenderPass<'_>) {
        let Some((_, group)) = &self.group else { return };
        if self.hidden {
            return;
        }
        pass.set_bind_group(1, group, &[]);
        if let Some(e) = self.live_floor.as_ref().filter(|_| self.use_live_floor) {
            pass.set_pipeline(&e.pipeline);
            pass.set_vertex_buffer(0, e.vertices.slice(..));
            pass.set_index_buffer(e.indices.slice(..), wgpu::IndexFormat::Uint16);
            pass.draw_indexed(0..e.count, 0, 0..1);
            return;
        }
        pass.set_pipeline(&self.road);
        pass.set_vertex_buffer(1, self.levels.slice(..));
        if self.show_bank && self.bank_count > 0 {
            pass.set_vertex_buffer(0, self.bank_vertices.slice(..));
            pass.set_index_buffer(self.bank_indices.slice(..), wgpu::IndexFormat::Uint32);
            pass.draw_indexed(0..self.bank_count, 0, 1..2);
        }
        pass.set_vertex_buffer(0, self.floor_vertices.slice(..));
        pass.set_index_buffer(self.floor_indices.slice(..), wgpu::IndexFormat::Uint32);
        let sealed = self.covered;
        pass.draw_indexed(0..if sealed { self.floor_perimeter } else { self.floor_total }, 0, 0..1);
        if sealed {
            pass.set_pipeline(&self.seal);
            pass.draw_indexed(self.floor_perimeter..self.floor_total, 0, 0..1);
        }
    }

    /// GPU bytes held (textures and buffers).
    pub fn bytes(&self) -> u64 {
        let layers = 4 * (WIDTH * HEIGHT * 4) as u64;
        let estimate = self.live_floor.as_ref().map_or(0, |e| e.vertices.size() + e.indices.size());
        layers + estimate + self.floor_vertices.size() + self.floor_indices.size() + self.bank_vertices.size() + self.bank_indices.size() + 128
    }
}

