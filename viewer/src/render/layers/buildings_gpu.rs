//! GPU half of the real buildings (buildings.rs): per tile a placement
//! uniform and a visibility texture (two texels per part, 0 = cut), per
//! chunk a vertex and index buffer. Shader: shaders/buildings.wgsl.
use super::bridges_gpu::Bridges;
use super::buildings_mesh::{ChunkMesh, Vertex};
use super::env_gpu::{Binding, Kit, Pipe};
use super::orthophoto::{self, Orthophoto};
use crate::render::renderer::Painter;
use crate::scenery::TileId;
use glam::{Mat4, Vec3, Vec4};

const ATTRS: [wgpu::VertexAttribute; 5] =
    wgpu::vertex_attr_array![0 => Float32x3, 1 => Uint16x2, 2 => Snorm8x4, 3 => Unorm8x4, 4 => Uint32];
/// Visibility texture width (texels = part indices).
const ROW: u32 = 256;

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct TileUniform {
    model: [[f32; 4]; 4],
    params: [f32; 4],
    street: [f32; 4],
}

struct Chunk {
    index: usize,
    vertices: wgpu::Buffer,
    indices: wgpu::Buffer,
    count: u32,
    bounds: Bounds,
    visible: bool,
    casts: bool,
}

/// Actual mesh extents in tile coordinates. A roof or a long wall can
/// extend well outside the grid cell containing its building's centroid.
struct Bounds {
    centre: Vec3,
    half: Vec3,
}

impl Bounds {
    fn new(vertices: &[Vertex]) -> Self {
        let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        for v in vertices {
            let p = Vec3::from(v.position);
            lo = lo.min(p);
            hi = hi.max(p);
        }
        // building_world lowers the footings.
        lo.z -= 0.3;
        Self { centre: (lo + hi) * 0.5, half: (hi - lo) * 0.5 }
    }

    fn visible(&self, planes: &[Vec4; 6]) -> bool {
        planes.iter().all(|p| p.dot(self.centre.extend(1.)) + p.truncate().abs().dot(self.half) >= 0.)
    }
}

#[test]
fn mesh_can_miss_the_camera_and_still_cast_a_shadow() {
    let mesh = Bounds::new(&[
        Vertex { position: [2., 0., 0.], ..Default::default() },
        Vertex { position: [5., 2., 3.], ..Default::default() },
    ]);
    let sees = |offset| mesh.visible(&super::meadow::frustum(Mat4::from_translation(offset)));
    assert!(!sees(Vec3::ZERO));
    assert!(sees(Vec3::new(-3., 0., 0.)));
    // Just the far corner of the roof or the sunken footing.
    assert!(sees(Vec3::new(-5.9, -2.9, -2.9)));
    assert!(sees(Vec3::new(-3., 0., 1.2)));
    assert!(!sees(Vec3::new(-3., 0., 1.4)));
}

struct Tile {
    id: TileId,
    model: Mat4,
    shifted: bool,
    uniform: wgpu::Buffer,
    visibility: wgpu::Texture,
    group: wgpu::BindGroup,
    chunks: Vec<Chunk>,
}

const FACADES: &[u8] = include_bytes!("../../../../assets/landscape/facades.webp");

#[cfg(target_arch = "wasm32")]
enum Atlas {
    Idle,
    Loading(super::env_sky::Slot),
    Settled,
}

pub struct BuildingsPainter {
    #[cfg(target_arch = "wasm32")]
    atlas: Atlas,
    facades: wgpu::TextureView,
    kit: Kit,
    photo: std::rc::Rc<Orthophoto>,
    module: wgpu::ShaderModule,
    layout: wgpu::BindGroupLayout,
    pipeline: wgpu::RenderPipeline,
    shadow: wgpu::RenderPipeline,
    tiles: Vec<Tile>,
    /// Built with the rest: the first bridge comes up mid-drive.
    bridges: Bridges,
    pub visible: bool,
    pub shadows: bool,
}

fn pipelines(kit: &Kit, module: &wgpu::ShaderModule, layout: &wgpu::BindGroupLayout) -> (wgpu::RenderPipeline, wgpu::RenderPipeline) {
    let buffers = [Some(wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<Vertex>() as u64,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &ATTRS,
    })];
    let pipe = |label, vs, fs, blend| Pipe { label, module, vs, fs, buffers: &buffers, layout, blend, cull: Some(wgpu::Face::Back), depth_write: true };
    // Blended (with depth): they fade into the haze with distance and in
    // with registration quality, over the aerial imagery.
    (
        kit.pipeline(&pipe("buildings", "vs_buildings", "fs_buildings", Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING))),
        kit.shadow_pipeline(&pipe("buildings shadow", "vs_buildings_shadow", "fs_shadow", None)),
    )
}

impl BuildingsPainter {
    pub fn new(kit: Kit, photo: &orthophoto::Link) -> Self {
        let module = kit.module("buildings", concat!(include_str!("../shaders/ortho_sample.wgsl"), include_str!("../shaders/buildings.wgsl"), include_str!("../shaders/buildings_map.wgsl")));
        let mut bindings = vec![(8, Binding::Uniform), (9, Binding::Texture)];
        bindings.extend(orthophoto::BINDINGS);
        bindings.push((14, Binding::Texture));
        let layout = kit.layout("buildings", &bindings);
        let (pipeline, shadow) = pipelines(&kit, &module, &layout);
        let photo = Orthophoto::shared(photo, &kit);
        // A single shared atlas for the whole town (3 MiB with mips).
        // Native uploads it once with the rest of the warm-up textures.
        #[cfg(feature = "native")]
        let facades = pollster::block_on(crate::render::texture::decode(
            &kit.device, &kit.queue, &kit.mips, FACADES, "image/webp", true, 768,
        )).map_or_else(|_| kit.solid([255; 4]), |t| t.create_view(&Default::default()));
        #[cfg(target_arch = "wasm32")]
        let facades = kit.solid([255; 4]);
        BuildingsPainter {
            #[cfg(target_arch = "wasm32")]
            atlas: Atlas::Idle,
            facades,
            bridges: Bridges::new(&kit, &photo), kit, photo, module, layout, pipeline, shadow,
            tiles: Vec::new(), visible: false, shadows: false,
        }
    }

    /// Bind the atlas once for all resident tiles, including those that
    /// loaded before the image. A 1 px texture selects procedural windows.
    #[cfg(target_arch = "wasm32")]
    pub fn load_facades(&mut self) -> bool {
        let image = match &self.atlas {
            Atlas::Idle => {
                self.atlas = Atlas::Loading(super::env_sky::load(&self.kit, FACADES, 768));
                return true;
            }
            Atlas::Loading(slot) => slot.borrow_mut().take(),
            Atlas::Settled => return false,
        };
        let Some(result) = image else { return true };
        self.atlas = Atlas::Settled;
        if let Ok(view) = result {
            self.facades = view;
            for i in 0..self.tiles.len() {
                let t = &self.tiles[i];
                self.tiles[i].group = self.group(&t.uniform, &t.visibility);
            }
        }
        false
    }

    fn group(&self, uniform: &wgpu::Buffer, visibility: &wgpu::Texture) -> wgpu::BindGroup {
        let view = visibility.create_view(&Default::default());
        let mut entries = vec![(8, uniform.as_entire_binding()), (9, wgpu::BindingResource::TextureView(&view))];
        entries.extend(self.photo.entries());
        entries.push((14, wgpu::BindingResource::TextureView(&self.facades)));
        self.kit.group("buildings", &self.layout, &entries)
    }

    /// Rebuilds the pipelines when the scene target changed.
    pub fn retarget(&mut self, target: crate::render::renderer::Target) {
        if self.kit.target != target {
            self.kit.target = target;
            self.bridges = Bridges::new(&self.kit, &self.photo);
            (self.pipeline, self.shadow) = pipelines(&self.kit, &self.module, &self.layout);
        }
    }

    pub fn bridges(&mut self, spans: &[super::bridges::Crossing], fade: f32) {
        self.bridges.update(&self.kit, spans, fade);
    }

    fn tile(&mut self, id: TileId) -> Option<&mut Tile> {
        self.tiles.iter_mut().find(|t| t.id == id)
    }

    /// Starts a tile of `parts` parts, all visible.
    pub fn add_tile(&mut self, id: TileId, parts: usize) {
        self.remove_tile(id);
        let rows = (parts as u32).div_ceil(ROW).max(1);
        let visibility = self.kit.mask_texture(ROW * 2, rows, &[128, 0].repeat((ROW * rows) as usize));
        let uniform = self.kit.uniform("buildings tile", &TileUniform { model: glam::Mat4::IDENTITY.to_cols_array_2d(), params: [0.0; 4], street: [1., 0., 0., 0.] });
        let group = self.group(&uniform, &visibility);
        self.tiles.push(Tile { id, model: Mat4::IDENTITY, shifted: false, uniform, visibility, group, chunks: Vec::new() });
    }

    pub fn remove_tile(&mut self, id: TileId) {
        self.tiles.retain(|t| t.id != id);
    }

    /// A cut part is hidden unless it has a safe offset in decimetres.
    pub fn set_hidden(&mut self, id: TileId, hidden: &[bool], offsets: &[super::buildings_cut::Placement], blocked: &[usize]) {
        let Some(t) = self.tiles.iter_mut().find(|t| t.id == id) else { return };
        t.shifted = !offsets.is_empty();
        let size = t.visibility.size();
        let mut bytes = vec![0u8; (size.width * size.height) as usize];
        for (b, &h) in bytes.iter_mut().step_by(2).zip(hidden) {
            *b = if h { 0 } else { 128 };
        }
        for fit in offsets {
            bytes[2 * fit.id] = 128u8.saturating_add_signed(fit.dx);
            bytes[2 * fit.id + 1] = fit.dz.map_or(0, |z| 128u8.saturating_add_signed(z));
        }
        for &id in blocked { bytes[2 * id] = 0; }
        self.kit.write_mask(&t.visibility, &bytes);
    }

    pub fn place(&mut self, id: TileId, model: glam::Mat4, fade: f32, windows: bool, motion: Mat4) {
        let queue = self.kit.queue.clone();
        if let Some(t) = self.tile(id) {
            t.model = model;
            let street = [motion.x_axis.x, motion.z_axis.x, motion.w_axis.x, motion.w_axis.z];
            let u = TileUniform { model: model.to_cols_array_2d(), params: [fade, if windows { 1.0 } else { 0.0 }, 0.0, 0.0], street };
            queue.write_buffer(&t.uniform, 0, bytemuck::bytes_of(&u));
        }
    }

    pub fn add_chunk(&mut self, id: TileId, index: usize, mesh: &ChunkMesh) {
        if mesh.indices.is_empty() {
            return;
        }
        let vertices = self.kit.vertices("buildings", &mesh.vertices);
        let indices = self.kit.indices("buildings", &mesh.indices);
        if let Some(t) = self.tile(id) {
            t.chunks.retain(|c| c.index != index);
            t.chunks.push(Chunk { index, vertices, indices, count: mesh.indices.len() as u32,
                bounds: Bounds::new(&mesh.vertices), visible: true, casts: true });
        }
    }

    pub fn remove_chunk(&mut self, id: TileId, index: usize) {
        if let Some(t) = self.tile(id) {
            t.chunks.retain(|c| c.index != index);
        }
    }

    fn draw(&self, pass: &mut wgpu::RenderPass<'_>, shadow: bool) {
        pass.set_pipeline(if shadow { &self.shadow } else { &self.pipeline });
        for t in &self.tiles {
            let mut bound = false;
            for c in t.chunks.iter().filter(|c| if shadow { c.casts } else { c.visible }) {
                if !bound {
                    pass.set_bind_group(1, &t.group, &[]);
                    bound = true;
                }
                pass.set_vertex_buffer(0, c.vertices.slice(..));
                pass.set_index_buffer(c.indices.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..c.count, 0, 0..1);
            }
        }
    }
}

impl Painter for BuildingsPainter {
    fn cull(&mut self, frame: &crate::render::uniforms::FrameUniform) {
        if !self.visible { return; }
        for tile in self.tiles.iter_mut().filter(|t| !t.chunks.is_empty()) {
            // Satellite can move or compress individual walls in the
            // shader. Keep those tiles whole. An offscreen building
            // can still cast a shadow across the road.
            let planes = |m| super::meadow::frustum(Mat4::from_cols_array_2d(m) * tile.model);
            let eye = planes(&frame.view_proj);
            let sun = planes(&frame.shadow);
            for c in &mut tile.chunks {
                c.visible = tile.shifted || c.bounds.visible(&eye);
                c.casts = self.shadows && (tile.shifted || c.bounds.visible(&sun));
            }
        }
    }

    fn casts_shadow(&self) -> bool {
        self.visible && (self.shadows || self.bridges.visible())
    }

    fn shadow(&self, pass: &mut wgpu::RenderPass<'_>) {
        if self.casts_shadow() {
            if self.shadows {
                self.draw(pass, true);
            }
            self.bridges.draw(pass, true);
        }
    }

    fn blend(&self, pass: &mut wgpu::RenderPass<'_>) {
        if self.visible {
            self.draw(pass, false);
            self.bridges.draw(pass, false);
        }
    }
}

#[cfg(all(test, feature = "native"))]
#[test]
fn facade_atlas_has_four_rows_of_four_complete_bays() {
    let image = image::load_from_memory(FACADES).unwrap().into_rgb8();
    assert_eq!(image.dimensions(), (768, 768));
    for y in (0..768).step_by(192) {
        for x in (0..768).step_by(192) {
            let bay = image::imageops::crop_imm(&image, x, y, 192, 192).to_image();
            assert!(bay.pixels().any(|p| p[1] < 80));
            assert!(bay.pixels().any(|p| p[1] > 185));
        }
    }
}
