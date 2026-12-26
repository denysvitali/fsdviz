//! Draws the ground quads and composites the roof photo.
use super::ground::{GroundTile, Mesh, Patch, PATCH, PATCHES};
use crate::render::gpu::{color_target, linear, pipeline_layout, render_pipeline, triangles};
use crate::render::layers::aerial::{ANISOTROPY, MAX_LEAVES, MAX_POINTS};
use crate::render::layers::barriers::verge;
use crate::render::layers::env_gpu::{floats, Binding, Kit, Pipe, Shader};
use crate::render::layers::orthophoto::{self, Orthophoto};
use crate::render::layers::parking::paving;
use crate::render::layers::street_map::StreetMap;
use crate::render::renderer::{Painter, Renderer};
use bytemuck::{Pod, Zeroable};
use std::rc::Rc;

/// The samples fit in bytes, but the filtered distance must keep fractions
/// of a byte. Some GPUs round a filtered UNORM result to the nearest 3 cm.
/// At phone scale that leaves adjacent pixels with identical distances,
/// then a jump. The shader uses their gradient for the direction of the
/// sidewalk and the height of the kerb face. Expand only at upload.
fn distance_field<const N: usize>(pixels: impl ExactSizeIterator<Item = [u8; N]>) -> Vec<[u16; N]> {
    let linear: [u16; 256] = std::array::from_fn(|i| crate::render::lift::half(i as f32 / 255.));
    pixels.map(|p| p.map(|c| linear[c as usize])).collect()
}

/// `Leaf` in aerial.wgsl: north-west, north-east, south-east, south-west
/// (x, z), uv rectangle, masked flag and `GroundTile::squares` and `steps`. In
/// a uniform, found by instance: WebGL2 has no base instance, so every tile
/// would point the vertex attributes at its own again.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Pod, Zeroable)]
pub struct Leaf {
    pub corners: [[f32; 2]; 4],
    pub uv: [f32; 4],
    pub masked: [f32; 4],
}

/// The length of `leaves` in aerial.wgsl.
const SLOTS: usize = 112;
const _: () = assert!(MAX_LEAVES <= SLOTS);


const ROOF_ATTRS: [wgpu::VertexAttribute; 2] = wgpu::vertex_attr_array![0 => Float32x4, 1 => Float32x4];
const CREDIT_ATTRS: [wgpu::VertexAttribute; 2] = wgpu::vertex_attr_array![0 => Float32x2, 1 => Float32];
/// `Aerial` in aerial.wgsl.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Pod, Zeroable)]
pub struct Uniform {
    pub mask: [f32; 4],
    pub look: [f32; 4],
    pub road: [f32; 4],
    pub overlay: [f32; 4],
    pub asphalt: [f32; 4],
    pub paint: [[f32; 4]; 2],
    pub runs: [[f32; 4]; 16],
    pub frontage: crate::render::layers::aerial::frontage::Frontage,
    pub points: [[f32; 4]; MAX_POINTS / 2],
    pub map_uv: [[f32; 4]; 2],
    pub lanes: [f32; 4],
    pub pavement: [f32; 4],
    pub pose: [f32; 4],
    pub wake: [f32; 4],
    pub pull_in: crate::render::layers::aerial::frontage::PullIn,
    pub kerbs: [[f32; 4]; 4],
    pub carry: [f32; 4],
    pub markings: [[f32; 4]; 2],
    pub far_uv: [[f32; 4]; 2],
    pub segments: [[u32; 4]; 64],
    pub patches: crate::render::layers::aerial::frontage::Patches,
}

pub struct AerialPainter {
    pub kit: Kit,
    pub module: Shader,
    /// Group 1, the same for every tile, and group 2, the tile's photo.
    pub layout: wgpu::BindGroupLayout,
    photo_layout: wgpu::BindGroupLayout,
    pub shared: wgpu::BindGroup,
    /// With photos and for the plain map. The website shows one of them and
    /// builds the other if someone switches: the shader is 100 KB.
    pub flat: [std::cell::OnceCell<wgpu::RenderPipeline>; 2],
    pub map_only: bool,
    pub road_photo: bool,
    /// The mesh beside our road, not built without **Real ground height**.
    pub raised: Option<wgpu::RenderPipeline>,
    pub credit_pipeline: wgpu::RenderPipeline,
    pub uniform: wgpu::Buffer,
    sampler: wgpu::Sampler,
    /// The road layer's, placeholders until a replay shares them.
    pub asphalt: wgpu::TextureView,
    pub lanes: wgpu::TextureView,
    pub asphalt_sampler: wgpu::Sampler,
    pub roads: wgpu::Texture,
    pub land: wgpu::Texture,
    pub kinds: wgpu::Texture,
    pub kerbs: wgpu::Texture,
    pub markings: wgpu::Texture,
    pub marked: Option<Rc<[u8]>>,
    uploaded: [Option<verge::Mask>; 2],
    pub turf: wgpu::TextureView,
    /// Of the near map and the far one, the halves of each map texture.
    drawn: [u64; 2],
    blank: Option<wgpu::BindGroup>,
    pub leaves: wgpu::Buffer,
    pub mesh: Mesh,
    /// The patches on the GPU.
    listed: Vec<u32>,
    pub list: wgpu::Buffer,
    /// Each leaf's photo.
    pub draws: Vec<GroundTile>,
    pub credit: Option<(wgpu::Buffer, u32)>,
    pub show_credit: bool,
    pub photo: Rc<Orthophoto>,
    roof_pipeline: wgpu::RenderPipeline,
    roof_instances: wgpu::Buffer,
}

impl AerialPainter {
    pub fn new(kit: Kit, photo: &orthophoto::Link) -> Self {
        let module = kit.module("aerial", concat!(include_str!("../../shaders/aerial.wgsl"), include_str!("../../shaders/ground.wgsl")));
        let layout = kit.layout("aerial", &[(8, Binding::Uniform), (9, Binding::Uniform), (10, Binding::Texture), (11, Binding::Texture), (12, Binding::Texture),
            (13, Binding::Texture), (14, Binding::Sampler), (15, Binding::Texture), (16, Binding::Texture), (17, Binding::Texture), (18, Binding::Texture), (19, Binding::Uniform)]);
        let photo_layout = kit.layout("aerial photo", &[(0, Binding::Texture), (1, Binding::Sampler)]);
        let credit_pipeline = Self::credit_pipeline(&kit, &module, &layout);
        let roof_pipeline = Self::roof_pipeline(&kit, &photo_layout);
        let sampler = kit.device.create_sampler(&wgpu::SamplerDescriptor {
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            // Grazing views smear without it; backends clamp to what they have.
            anisotropy_clamp: kit.anisotropy(ANISOTROPY as u16),
            ..linear("aerial")
        });
        let asphalt = kit.solid([0; 4]);
        let asphalt_sampler = crate::render::layers::road_maps::sampler(&kit, ANISOTROPY as u16);
        let (size, land) = (crate::render::layers::street_map::SIZE, crate::render::layers::street_map::land::SIZE);
        let field = || kit.field_texture(land as u32, 2 * land as u32, wgpu::TextureFormat::Rgba8Unorm, None);
        let roads = kit.field_texture(size as u32, 2 * size as u32, wgpu::TextureFormat::Rg16Float, None);
        let (land, kinds) = (field(), field());
        // One sampler for the current and fading scans. Keep the halves
        // independent so turning does not force a new upload each frame.
        let n = verge::SIZE;
        let kerbs = kit.field_texture(n as u32, (2 * n) as u32, wgpu::TextureFormat::Rgba16Float, None);
        let side = paving::SIZE;
        let markings = kit.mask_texture(side as u32, side as u32, &vec![255; side * side]);
        let uniform = kit.uniform("aerial", &Uniform::zeroed());
        let leaves = kit.uniform("aerial tiles", &[Leaf::zeroed(); SLOTS]);
        let list = kit.uniform("raised patches", &[0_u32; PATCHES]);
        let shared = Self::share(&kit, &layout, [&uniform, &leaves, &list], [&roads, &land, &kinds, &kerbs, &markings], [&asphalt; 3], &asphalt_sampler);
        AerialPainter {
            roads,
            land,
            kinds,
            kerbs,
            markings,
            marked: None,
            uploaded: [None, None],
            turf: asphalt.clone(),
            drawn: [0; 2],
            blank: None,
            uniform,
            leaves,
            mesh: Mesh::default(),
            listed: vec![],
            list,
            shared,
            draws: vec![],
            credit: None,
            show_credit: false,
            photo: Orthophoto::shared(photo, &kit),
            roof_pipeline,
            roof_instances: kit.vertices("roof photo tiles", &[0.0_f32; MAX_LEAVES * 8]),
            kit,
            module,
            layout,
            photo_layout,
            flat: Default::default(),
            map_only: false,
            road_photo: false,
            raised: None,
            credit_pipeline,
            sampler,
            lanes: asphalt.clone(),
            asphalt,
            asphalt_sampler,
        }
    }

    fn flat(&self, map_only: bool) -> &wgpu::RenderPipeline {
        self.flat[usize::from(map_only)].get_or_init(|| {
            let (label, fs) = if map_only { ("map ground", "fs_map") } else { ("aerial", "fs_aerial") };
            self.kit.pipeline_with(&Self::pipe(label, &self.module, ["vs_aerial", fs], &[], &self.layout), &self.photo_layout)
        })
    }

    pub fn credit_pipeline(kit: &Kit, module: &Shader, layout: &wgpu::BindGroupLayout) -> wgpu::RenderPipeline {
        // Clip z 0 passes LessEqual everywhere: the credit is never hidden.
        let buffers = [Some(floats(3, wgpu::VertexStepMode::Vertex, &CREDIT_ATTRS))];
        kit.pipeline(&Pipe { depth_write: false, ..Self::pipe("aerial credit", module, ["vs_credit", "fs_credit"], &buffers, layout) })
    }

    fn pipe<'a>(label: &'static str, module: &'a Shader, [vs, fs]: [&'static str; 2], buffers: &'a [Option<wgpu::VertexBufferLayout<'a>>], layout: &'a wgpu::BindGroupLayout) -> Pipe<'a> {
        Pipe { label, module, vs, fs, buffers, layout, blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING), cull: None, depth_write: true }
    }

    pub fn raise(&mut self) {
        if self.raised.is_some() { return; }
        self.raised = Some(self.kit.pipeline_with(&Self::pipe("raised ground", &self.module, ["vs_raised", "fs_raised"], &[], &self.layout), &self.photo_layout));
    }

    /// Tiles into the roof photo: no depth, no blending, its own format.
    fn roof_pipeline(kit: &Kit, layout: &wgpu::BindGroupLayout) -> wgpu::RenderPipeline {
        let module = kit.device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("roof photo"),
            source: wgpu::ShaderSource::Wgsl(include_str!("../../shaders/orthophoto.wgsl").into()),
        });
        let layout = pipeline_layout(&kit.device, "roof photo", &[Some(layout)]);
        let buffers = [Some(floats(8, wgpu::VertexStepMode::Instance, &ROOF_ATTRS))];
        let targets = [Some(orthophoto::FORMAT.into())];
        render_pipeline(&kit.device, &triangles("roof photo", Some(&layout), &module, ["vs_roof_photo", "fs_roof_photo"], &buffers, &targets))
    }

    /// Draws `rects` (clip rect, uv rect per tile) with `groups` into
    /// roof photo `level` and rebuilds its mips.
    pub fn compose(&self, level: usize, rects: &[f32], groups: &[wgpu::BindGroup]) {
        let (device, queue) = (&self.kit.device, &self.kit.queue);
        let texture = &self.photo.textures[level];
        queue.write_buffer(&self.roof_instances, 0, bytemuck::cast_slice(rects));
        let target = texture.create_view(&wgpu::TextureViewDescriptor { mip_level_count: Some(1), ..Default::default() });
        let mut encoder = device.create_command_encoder(&Default::default());
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("roof photo"),
                color_attachments: &[Some(color_target(&target, wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT)))],
                ..Default::default()
            });
            pass.set_pipeline(&self.roof_pipeline);
            pass.set_vertex_buffer(0, self.roof_instances.slice(..));
            for (i, group) in groups.iter().enumerate() {
                pass.set_bind_group(0, group, &[]);
                pass.draw(0..6, i as u32..i as u32 + 1);
            }
        }
        queue.submit([encoder.finish()]);
        self.kit.mips.generate(device, queue, texture);
    }

    pub fn blank(&mut self) -> wgpu::BindGroup {
        if self.blank.is_none() {
            self.blank = Some(self.group(&self.kit.solid([128, 128, 128, 255])));
        }
        self.blank.as_ref().unwrap().clone()
    }

    /// A tile's photo.
    pub fn group(&self, view: &wgpu::TextureView) -> wgpu::BindGroup {
        self.kit.group("aerial tile", &self.photo_layout, &[
            (0, wgpu::BindingResource::TextureView(view)),
            (1, wgpu::BindingResource::Sampler(&self.sampler)),
        ])
    }

    /// True when the map changed.
    pub fn upload_maps(&mut self, map: &StreetMap) -> bool {
        let maps = [map.near.revision, map.far.revision];
        for (i, map) in [&map.near, &map.far].into_iter().enumerate() {
            if self.drawn[i] == maps[i] { continue; }
            let roads = distance_field(map.texture());
            self.kit.write_part(&self.roads, i as u32, bytemuck::cast_slice(&roads));
            self.kit.write_part(&self.land, i as u32, bytemuck::cast_slice(&map.land.cover));
            self.kit.write_part(&self.kinds, i as u32, bytemuck::cast_slice(&map.land.kinds));
        }
        std::mem::replace(&mut self.drawn, maps) != maps
    }

    pub fn project_kerbs(&mut self, r: &Renderer, uniform: &mut Uniform) {
        for (i, scan) in r.kerbs.iter().enumerate() {
            let Some(scan) = scan else { continue };
            uniform.kerbs[2 * i..2 * i + 2].copy_from_slice(&scan.rows());
            for (sum, v) in uniform.carry.iter_mut().zip(scan.carry.0.as_flattened()) { *sum += scan.opacity * v; }
            if self.uploaded[i].as_ref().is_some_and(|m| Rc::ptr_eq(m, &scan.mask)) { continue; }
            let pixels = distance_field(scan.mask.iter().copied());
            self.kit.write_part(&self.kerbs, i as u32, bytemuck::cast_slice(&pixels));
            self.uploaded[i] = Some(scan.mask.clone());
        }
    }

    pub fn share(
        kit: &Kit, layout: &wgpu::BindGroupLayout, [uniform, leaves, list]: [&wgpu::Buffer; 3], map: [&wgpu::Texture; 5],
        [asphalt, lanes, turf]: [&wgpu::TextureView; 3], asphalt_sampler: &wgpu::Sampler,
    ) -> wgpu::BindGroup {
        let [roads, land, kinds, kerbs, markings] = map.map(|t| t.create_view(&Default::default()));
        kit.group("aerial", layout, &[
            (8, uniform.as_entire_binding()),
            (9, leaves.as_entire_binding()),
            (10, wgpu::BindingResource::TextureView(&markings)),
            (11, wgpu::BindingResource::TextureView(&roads)),
            (12, wgpu::BindingResource::TextureView(&land)),
            (13, wgpu::BindingResource::TextureView(asphalt)),
            (14, wgpu::BindingResource::Sampler(asphalt_sampler)),
            (15, wgpu::BindingResource::TextureView(lanes)),
            (16, wgpu::BindingResource::TextureView(&kinds)),
            (17, wgpu::BindingResource::TextureView(turf)),
            (18, wgpu::BindingResource::TextureView(&kerbs)),
            (19, list.as_entire_binding()),
        ])
    }
}

impl Painter for AerialPainter {
    #[cfg(feature = "native")]
    fn warm(&mut self, pass: &mut wgpu::RenderPass<'_>) {
        let blank = self.blank();
        pass.set_bind_group(2, &blank, &[]);
        for pipeline in [false, true].map(|map_only| self.flat(map_only)).into_iter().chain(self.raised.as_ref()) {
            crate::render::layers::paint::warm_flat::<[f32; 3]>(&self.kit, pass, pipeline, &self.shared);
        }
        crate::render::layers::paint::warm_flat::<[f32; 3]>(&self.kit, pass, &self.credit_pipeline, &self.shared);
    }

    fn cull(&mut self, frame: &crate::render::uniforms::FrameUniform) {
        if self.draws.is_empty() { return; }
        // A road can retain some photographic paint while coverage fades.
        self.map_only = frame.scenery[1] > 0.5 && frame.scenery[2] == 0. && !self.road_photo;
        let planes = crate::render::layers::meadow::frustum(glam::Mat4::from_cols_array_2d(&frame.view_proj));
        for tile in &mut self.draws {
            let [_, low, high, _] = frame.grade[2];
            let reach = if tile.squares > 0 { [low - crate::render::layers::bridges::hollow::MOST, high + crate::render::layers::hillside::MOST] } else { [low, high] };
            tile.visible = GroundTile::in_view(&tile.corners, reach, &planes);
        }
        let mut listed = Vec::with_capacity(self.listed.len());
        for (leaf, tile) in self.draws.iter_mut().enumerate() {
            let first = listed.len() as u32;
            if tile.visible {
                let [_, low, high, _] = frame.grade[2];
                let reach = [low - crate::render::layers::bridges::hollow::MOST, high + crate::render::layers::hillside::MOST];
                let seen = |p: &&Patch| GroundTile::in_view(&p.corners(&tile.corners, tile.squares), reach, &planes);
                listed.extend(self.mesh.patches[tile.patches.clone()].iter().filter(seen).map(|p| p.packed(leaf)));
                listed.truncate(PATCHES);
            }
            tile.listed = first..listed.len() as u32;
        }
        if listed != self.listed {
            self.kit.queue.write_buffer(&self.list, 0, bytemuck::cast_slice(&listed));
            self.listed = listed;
        }
    }

    // Under the road paint, buildings and traffic: lane lines stay on top.
    fn ground(&self, pass: &mut wgpu::RenderPass<'_>) {
        if self.draws.is_empty() {
            return;
        }
        pass.set_bind_group(1, &self.shared, &[]);
        if let Some(mesh) = self.raised.as_ref().filter(|_| !self.listed.is_empty()) {
            pass.set_pipeline(mesh);
            // An instance is a patch.
            for run in self.draws.chunk_by(|a, b| a.group == b.group) {
                let seen = || run.iter().map(|t| &t.listed).filter(|p| !p.is_empty());
                if let (Some(first), Some(last)) = (seen().next(), seen().next_back()) {
                    pass.set_bind_group(2, &run[0].group, &[]);
                    pass.draw(0..6 * PATCH * PATCH, first.start..last.end);
                }
            }
        }
        pass.set_pipeline(self.flat(self.map_only));
        let mut first = 0;
        // An instance is a leaf. Neighbours without a photo of their own share
        // one. A single square isn't worth culling.
        let drawn = |t: &GroundTile| t.steps == 1 || t.visible;
        for run in self.draws.chunk_by(|a, b| a.group == b.group && (a.steps, drawn(a)) == (b.steps, drawn(b))) {
            let (t, end) = (&run[0], first + run.len() as u32);
            if run.iter().any(|t| t.visible) {
                pass.set_bind_group(2, &t.group, &[]);
                pass.draw(0..6 * t.steps * t.steps, first..end);
            }
            first = end;
        }
    }

    fn blend(&self, pass: &mut wgpu::RenderPass<'_>) {
        if let Some((buffer, count)) = self.credit.as_ref().filter(|_| self.show_credit) {
            pass.set_pipeline(&self.credit_pipeline);
            pass.set_bind_group(1, &self.shared, &[]);
            pass.set_vertex_buffer(0, buffer.slice(..));
            pass.draw(0..*count, 0..1);
        }
    }
}
