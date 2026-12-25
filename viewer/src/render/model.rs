//! GPU models: shared vertex/index buffers, a bind group per material and
//! an instance buffer, so one model draws any number of copies (traffic
//! pools) with one draw per material. Its wheels and doors move in the same
//! draw: every vertex names its joint. On WebGL every vertex buffer change costs
//! about four calls per attribute, so parts share buffers and [`Bound`]
//! skips what the previous draw left bound. Instances are a uniform array
//! indexed by the shader: moving on to other copies sets no attributes.
use crate::render::glb::{ModelData, Part};
use crate::render::material::{Alpha, MaterialParams, Role};
use crate::render::texture::{self, MipGen};
use crate::render::uniforms::Instance;
use crate::render::wheels::{fixed_panel, FIRST_PANEL, JOINTS};
use glam::Vec3;
use std::borrow::Cow;
use std::ops::Range;
use std::rc::Rc;
use crate::render::gpu::filled_buffer;

/// Layouts, samplers and fallbacks shared by every model.
pub struct Resources {
    queue: wgpu::Queue,
    pub frame_layout: wgpu::BindGroupLayout,
    /// The frame uniform alone: the shadow pass can't bind the map it writes.
    pub uniform_layout: wgpu::BindGroupLayout,
    pub material_layout: wgpu::BindGroupLayout,
    /// A [`WINDOW`] of a model's instances.
    pub instance_layout: wgpu::BindGroupLayout,
    pub glyphs: wgpu::TextureView,
    sampler: wgpu::Sampler,
    white_srgb: wgpu::TextureView,
    white_linear: wgpu::TextureView,
    /// Models and scenery use the same mip pipelines on this device.
    pub(super) mips: Rc<MipGen>,
    pub(super) paint: std::cell::OnceCell<super::layers::env_gpu::Shader>,
}

/// What uploading needs, cloned out of the renderer so async loads never
/// hold a borrow of it across an await.
#[derive(Clone)]
pub struct Uploader {
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    pub res: Rc<Resources>,
    /// Largest texture edge for the current quality.
    pub max_texture: u32,
}

impl Uploader {
    pub async fn texture(&self, bytes: &[u8], mime: &str, srgb: bool) -> Option<wgpu::TextureView> {
        texture::decode(&self.device, &self.queue, &self.res.mips, bytes, mime, srgb, self.max_texture)
            .await
            .map(|t| t.create_view(&Default::default()))
            .map_err(crate::render::warn)
            .ok()
    }
}

fn texture_entry(binding: u32) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility: wgpu::ShaderStages::FRAGMENT,
        ty: wgpu::BindingType::Texture {
            sample_type: wgpu::TextureSampleType::Float { filterable: true },
            view_dimension: wgpu::TextureViewDimension::D2,
            multisampled: false,
        },
        count: None,
    }
}

fn uniform_entry(binding: u32, visibility: wgpu::ShaderStages) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility,
        ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
        count: None,
    }
}

impl Resources {
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue) -> Resources {
        let lift = super::lift::Lift::layout();
        let noise = super::noise::Noise::layout();
        let frame_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("frame"),
            entries: &[
                uniform_entry(0, wgpu::ShaderStages::VERTEX_FRAGMENT),
                // Leaves ask for their shade per vertex.
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Comparison),
                    count: None,
                },
                // The street light field. Fast shades vehicles per vertex.
                wgpu::BindGroupLayoutEntry { visibility: wgpu::ShaderStages::VERTEX_FRAGMENT, ..texture_entry(5) },
                wgpu::BindGroupLayoutEntry {
                    binding: 6,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                lift[0],
                lift[1],
                lift[2],
                noise[0],
                noise[1],
            ],
        });
        let uniform_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("frame uniform"),
            entries: &[uniform_entry(0, wgpu::ShaderStages::VERTEX_FRAGMENT), lift[0], lift[1], lift[2], noise[0], noise[1]],
        });
        let material_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("material"),
            entries: &[
                uniform_entry(0, wgpu::ShaderStages::FRAGMENT),
                texture_entry(1),
                texture_entry(2),
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let instance_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("instances"),
            entries: &[wgpu::BindGroupLayoutEntry {
                ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: true, min_binding_size: None },
                ..uniform_entry(INSTANCES, wgpu::ShaderStages::VERTEX)
            }],
        });
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("material"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            ..Default::default()
        });
        Resources {
            queue: queue.clone(),
            frame_layout,
            uniform_layout,
            material_layout,
            instance_layout,
            glyphs: texture::pixels(device, queue, 13 * 16, 24, &super::layers::signs::glyph_atlas(), wgpu::TextureFormat::R8Unorm),
            sampler,
            white_srgb: texture::solid(device, queue, [255; 4], wgpu::TextureFormat::Rgba8UnormSrgb),
            white_linear: texture::solid(device, queue, [255; 4], wgpu::TextureFormat::Rgba8Unorm),
            mips: Rc::new(MipGen::new(device)),
            paint: Default::default(),
        }
    }
}

/// What one draw covers: the opaque parts of a material, or one of glass.
pub struct GpuPart {
    /// Whether it moves, and where its glass is. The first one, if several.
    pub(super) joint: u32,
    /// Into [`GpuModel::streams`], and the part's indices there.
    stream: usize,
    indices: Range<u32>,
    far: Option<Range<u32>>,
    pub material: usize,
}

/// Vertices and indices of neighbouring parts. WebGL2 has no base vertex:
/// indices count from the start of the stream.
struct Streams {
    positions: wgpu::Buffer,
    normals: wgpu::Buffer,
    /// Zeros for parts without texture coordinates.
    uvs: wgpu::Buffer,
    indices: wgpu::Buffer,
    index_format: wgpu::IndexFormat,
}

/// Instances a draw can reach: `array<Instance, 160>` in model.wgsl. Fits
/// WebGL2's 16 KiB uniform blocks and starts on its 256 byte alignment.
const WINDOW: u32 = 160;
const WINDOW_BYTES: u64 = WINDOW as u64 * Instance::SIZE;
const _: () = assert!(WINDOW_BYTES <= 16 << 10);

/// Their binding in group 2 (model.wgsl).
const INSTANCES: u32 = 2;

/// What a pass has bound for model draws. Start a new one after anything
/// else set buffers or groups 1 and 2.
#[derive(Default)]
pub struct Bound {
    stream: Option<(*const GpuModel, usize)>,
    /// The model and its [`WINDOW`].
    instances: Option<(*const GpuModel, u32)>,
    material: Option<(*const GpuModel, usize)>,
}

pub struct GpuMaterial {
    pub params: MaterialParams,
    bind_group: wgpu::BindGroup,
}

/// The camera takes a prefix of the copies (near first) and the sun takes
/// a suffix. When every visible copy casts a shadow, the ranges overlap.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) struct TrafficCopies {
    pub near: u32,
    pub visible: u32,
    pub shadow_start: u32,
}

fn copies(count: u32, traffic: Option<TrafficCopies>, shadow: bool) -> Range<u32> {
    match traffic {
        Some(t) if shadow => t.shadow_start.min(count)..count,
        Some(t) => 0..t.visible.min(count),
        None => 0..count,
    }
}

/// Copies in a [`WINDOW`]. The next one has to start on the alignment too.
fn window_copies(joints: u32) -> u32 {
    WINDOW / joints / 8 * 8
}

/// A model on the GPU and the copies of it to draw this frame.
pub struct GpuModel {
    pub parts: Vec<GpuPart>,
    pub materials: Vec<GpuMaterial>,
    /// Model-space bounds (without the contact shadow), for track scaling.
    pub min: Vec3,
    pub max: Vec3,
    pub visible: bool,
    streams: Vec<Streams>,
    /// A car's shell with its windows painted on (material.rs), all doors
    /// shut: nothing shows of the cabin.
    closed: bool,
    /// Some copies are on their way in or out ([`Instance::fading`]).
    fading: bool,
    /// Instances to a copy, one after the other.
    joints: u32,
    /// Stream and indices that cast a shadow, with and without the cabin.
    casters: [Vec<(usize, Range<u32>)>; 2],
    pub(super) traffic: Option<TrafficCopies>,
    instances: Vec<Instance>,
    instance_buffer: Option<(wgpu::Buffer, wgpu::BindGroup)>,
    uploaded: bool,
}

impl GpuModel {
    /// Uploads a parsed model; images are decoded one at a time by the
    /// browser to keep the peak small. `rig` tells how many joints it has
    /// and the one of each part.
    pub async fn upload(up: &Uploader, data: ModelData<'_>, rig: (usize, &[usize])) -> Result<GpuModel, String> {
        let res = &up.res;
        let mut views: Vec<Option<wgpu::TextureView>> = Vec::with_capacity(data.images.len());
        for (i, image) in data.images.iter().enumerate() {
            let used = data.materials.iter().any(|m| m.base_texture == Some(i) || m.orm_texture == Some(i));
            views.push(if used {
                up.texture(image.bytes, image.mime, image.srgb).await
            } else {
                None
            });
        }
        let materials = data
            .materials
            .into_iter()
            .map(|params| {
                let base = params.base_texture.and_then(|i| views.get(i)?.as_ref()).unwrap_or(&res.white_srgb);
                let orm = params.orm_texture.and_then(|i| views.get(i)?.as_ref()).unwrap_or(&res.white_linear);
                let mut params = params;
                if params.orm_texture.is_none_or(|i| views.get(i).is_none_or(Option::is_none)) {
                    params.occlusion = 0.0;
                    params.orm_pbr = false;
                }
                GpuMaterial { bind_group: up.res.material_group(&up.device, &params, base, orm), params }
            })
            .collect();
        let (joints, of) = rig;
        assert!(data.parts.len() == of.len() && window_copies(joints as u32) > 0 && of.iter().all(|&j| j < joints));
        let parts: Vec<_> = data.parts.iter().zip(of).map(|(part, &joint)| (part, part.material, joint as u32)).collect();
        Ok(GpuModel::new(up, &parts, joints as u32, materials, data.min, data.max))
    }

    /// A procedural mesh with one material (ground, later road layers).
    pub fn from_part(up: &Uploader, part: &Part, params: MaterialParams) -> GpuModel {
        let (min, max) = part.bounds();
        let material = GpuMaterial {
            bind_group: up.res.material_group(&up.device, &params, &up.res.white_srgb, &up.res.white_linear),
            params,
        };
        GpuModel::new(up, &[(part, 0, 0)], 1, vec![material], min, max)
    }

    /// A procedural model of several parts, each with its own material.
    /// Materials with a base texture index sample `texture` (a palette).
    pub fn from_parts(up: &Uploader, parts: &[(Part, MaterialParams)], texture: Option<&wgpu::TextureView>) -> GpuModel {
        Self::textured_parts(up, parts, texture, None)
    }

    /// Secondary texture shares the ORM binding. Procedural shells use
    /// it for lamps and grille details instead of a second mesh pass.
    pub fn textured_parts(up: &Uploader, parts: &[(Part, MaterialParams)], texture: Option<&wgpu::TextureView>, secondary: Option<&wgpu::TextureView>) -> GpuModel {
        let (mut min, mut max) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
        let mut materials = Vec::with_capacity(parts.len());
        for (part, params) in parts {
            let (lo, hi) = part.bounds();
            (min, max) = (min.min(lo), max.max(hi));
            let base = texture.filter(|_| params.base_texture.is_some()).unwrap_or(&up.res.white_srgb);
            let orm = secondary.filter(|_| params.orm_texture.is_some()).unwrap_or(&up.res.white_linear);
            materials.push(GpuMaterial { bind_group: up.res.material_group(&up.device, params, base, orm), params: params.clone() });
        }
        if min.x > max.x {
            (min, max) = (Vec3::ZERO, Vec3::ZERO);
        }
        let meshes: Vec<_> = parts.iter().enumerate().map(|(i, (part, _))| (part, i, 0)).collect();
        GpuModel::new(up, &meshes, 1, materials, min, max)
    }

    /// `meshes` with their material and joint.
    fn new(up: &Uploader, meshes: &[(&Part<'_>, usize, u32)], joints: u32, materials: Vec<GpuMaterial>, min: Vec3, max: Vec3) -> GpuModel {
        let traits: Vec<_> = meshes.iter().map(|&(part, material, joint)| {
            let p = &materials[material].params;
            Traits {
                material, joint, far: part.far.is_some(), casts: p.casts_shadow,
                merges: p.alpha == Alpha::Opaque,
                // The cached body leaves out what turns (renderer/body.rs).
                turns: joints == JOINTS as u32 && !fixed_panel(joint),
            }
        }).collect();
        let (streams, parts) = upload_parts(up, meshes, &traits);
        let casters = [false, true].map(|closed| {
            let mut runs: Vec<_> = parts.iter().filter(|p| {
                let m = &materials[p.material].params;
                m.casts_shadow && !(closed && m.role == Role::Interior)
            // The traffic silhouette is shared by all distances in the sun pass.
            }).map(|p| (p.stream, p.far.as_ref().unwrap_or(&p.indices).clone())).collect();
            runs.sort_by_key(|(stream, indices)| (*stream, indices.start));
            joined(runs)
        });
        GpuModel {
            parts,
            streams,
            materials,
            min,
            max,
            visible: true,
            closed: false,
            fading: false,
            joints,
            casters,
            traffic: None,
            instances: Vec::new(),
            instance_buffer: None,
            uploaded: false,
        }
    }

    /// Replaces this frame's copies (uploaded before the next draw), each
    /// with all its joints ([`Instance::of_joints`]).
    pub fn set_instances(&mut self, instances: &[Instance]) {
        debug_assert!(instances.len().is_multiple_of(self.joints as usize));
        if self.instances != instances {
            self.instances.clear();
            self.instances.extend_from_slice(instances);
            self.uploaded = false;
            self.fading = instances.iter().any(Instance::fading);
            let role = |role| self.materials.iter().any(|m| m.params.role == role);
            self.closed = self.joints == JOINTS as u32 && role(Role::Shell) && !role(Role::Glass)
                && instances.iter().skip(FIRST_PANEL).all(|panel| panel.model == instances[0].model);
        }
    }

    /// One complete copy for the car's discarded startup draw. A body
    /// alone would count as zero copies of a vehicle with moving wheels.
    #[cfg(feature = "native")]
    pub(super) fn warm_copy(&mut self) {
        let joints = self.joints as usize;
        let sample = Instance::new(glam::Mat4::IDENTITY).of_joints(joints);
        self.set_instances(&vec![sample; joints]);
    }

    fn hidden(&self, part: &GpuPart) -> bool {
        self.closed && self.materials[part.material].params.role == Role::Interior
    }

    pub fn instances(&self) -> &[Instance] {
        &self.instances
    }

    /// The visible copies.
    pub fn copies(&self) -> Range<u32> {
        copies(self.count(), self.traffic, false)
    }

    fn count(&self) -> u32 {
        self.instances.len() as u32 / self.joints
    }

    /// Where a copy has a joint.
    pub fn joint(&self, copy: u32, joint: u32) -> &Instance {
        &self.instances[(copy * self.joints + joint) as usize]
    }

    /// The visible copies that are not fading, in as few draws as possible.
    pub fn solid(&self) -> impl Iterator<Item = Range<u32>> + '_ {
        let mut rest = self.copies();
        std::iter::from_fn(move || {
            let mut end = rest.end;
            if self.fading {
                let fading = |i: u32| self.joint(i, 0).fading();
                rest.start = rest.clone().find(|&i| !fading(i))?;
                end = rest.clone().find(|&i| fading(i)).unwrap_or(end);
            }
            let run = std::mem::replace(&mut rest.start, end)..end;
            (!run.is_empty()).then_some(run)
        })
    }

    /// The visible copies that are fading.
    pub fn ghosts(&self) -> impl Iterator<Item = u32> + '_ {
        (if self.fading { self.copies() } else { 0..0 }).filter(|&i| self.joint(i, 0).fading())
    }

    /// Writes changed instances, growing the buffer by powers of two.
    pub fn sync(&mut self, device: &wgpu::Device, res: &Resources) {
        if self.uploaded || self.instances.is_empty() {
            return;
        }
        debug_assert!(self.instances.iter().all(|i| i.joints_after + 1 == self.joints));
        let bytes: &[u8] = bytemuck::cast_slice(&self.instances);
        // Whole windows: the last one is bound at full size too.
        let needed = u64::from(self.count().div_ceil(window_copies(self.joints)).next_power_of_two()) * WINDOW_BYTES;
        if self.instance_buffer.as_ref().is_none_or(|(b, _)| b.size() < needed) {
            let buffer = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("instances"),
                size: needed,
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            let window = wgpu::BufferBinding { buffer: &buffer, offset: 0, size: wgpu::BufferSize::new(WINDOW_BYTES) };
            let group = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("instances"),
                layout: &res.instance_layout,
                entries: &[wgpu::BindGroupEntry { binding: INSTANCES, resource: wgpu::BindingResource::Buffer(window) }],
            });
            self.instance_buffer = Some((buffer, group));
        }
        if let Some((buffer, _)) = &self.instance_buffer {
            res.queue.write_buffer(buffer, 0, bytes);
        }
        self.uploaded = true;
    }

    /// Draws copies `range` of a part.
    pub fn draw_part(&self, pass: &mut wgpu::RenderPass, bound: &mut Bound, part: &GpuPart, range: Range<u32>) {
        if self.hidden(part) { return; }
        let mut draw = |range: Range<u32>, indices: Range<u32>| {
            if range.is_empty() { return; }
            if bound.material.replace((self, part.material)) != Some((self, part.material)) {
                pass.set_bind_group(1, &self.materials[part.material].bind_group, &[]);
            }
            self.draw_windows(pass, bound, part.stream, range, indices, false);
        };
        if let Some(far) = &part.far {
            let near = self.traffic.map_or(u32::MAX, |copies| copies.near);
            let split = near.clamp(range.start, range.end);
            draw(range.start..split, part.indices.clone());
            draw(split..range.end, far.clone());
        } else {
            draw(range, part.indices.clone());
        }
    }

    /// Draws every shadow caster into the sun's depth map.
    pub fn draw_shadow(&self, pass: &mut wgpu::RenderPass, bound: &mut Bound) {
        for (stream, indices) in &self.casters[usize::from(self.closed)] {
            self.draw_windows(pass, bound, *stream, copies(self.count(), self.traffic, true), indices.clone(), true);
        }
    }

    fn draw_windows(&self, pass: &mut wgpu::RenderPass, bound: &mut Bound, stream: usize, range: Range<u32>, indices: Range<u32>, shadow: bool) {
        let Some((_, instances)) = self.instance_buffer.as_ref().filter(|_| !range.is_empty()) else { return };
        if bound.stream.replace((self, stream)) != Some((self, stream)) {
            let s = &self.streams[stream];
            pass.set_vertex_buffer(0, s.positions.slice(..));
            if !shadow {
                pass.set_vertex_buffer(1, s.normals.slice(..));
                pass.set_vertex_buffer(2, s.uvs.slice(..));
            }
            pass.set_index_buffer(s.indices.slice(..), s.index_format);
        }
        let each = window_copies(self.joints);
        for (window, copies) in windows(range, each) {
            if bound.instances.replace((self, window)) != Some((self, window)) {
                pass.set_bind_group(2, instances, &[window * each * self.joints * Instance::SIZE as u32]);
            }
            pass.draw_indexed(indices.clone(), 0, copies);
        }
    }
}

/// Splits copies into windows of `each`, with a range counted from there.
fn windows(range: Range<u32>, each: u32) -> impl Iterator<Item = (u32, Range<u32>)> {
    (range.start / each..range.end.div_ceil(each)).map(move |window| {
        let first = window * each;
        (window, range.start.max(first) - first..range.end.min(first + each) - first)
    })
}

/// Joins neighbours with the same key and adjoining ranges.
fn joined<K: PartialEq>(runs: Vec<(K, Range<u32>)>) -> Vec<(K, Range<u32>)> {
    let mut out: Vec<(K, Range<u32>)> = vec![];
    for (key, r) in runs {
        match out.last_mut() {
            Some((k, last)) if *k == key && last.end == r.start => last.end = r.end,
            _ => out.push((key, r)),
        }
    }
    out
}

/// What decides where a part goes in the index buffer, and with which others.
#[derive(Clone, Copy, PartialEq)]
struct Traits {
    material: usize,
    joint: u32,
    far: bool,
    casts: bool,
    merges: bool,
    turns: bool,
}

impl Traits {
    /// Each stream holds all full lists, then the simplified ones, in this
    /// order. What casts a shadow without one ends the first half: the sun
    /// goes on from there without a gap.
    fn place(&self) -> (bool, bool, usize, bool) {
        (!self.far, self.casts != self.far, self.material, self.turns)
    }

    fn joins(&self, next: &Traits) -> bool {
        self.merges && Traits { joint: self.joint, ..*next } == *self
    }
}

impl Resources {
    // The floor and Park resolve use the material pipeline's base texture and linear sampler.
    pub(super) fn studio_group(&self, device: &wgpu::Device, image: &wgpu::TextureView) -> wgpu::BindGroup {
        self.material_group(device, &MaterialParams::default(), image, &self.white_linear)
    }

    fn material_group(&self, device: &wgpu::Device, params: &MaterialParams, base: &wgpu::TextureView, orm: &wgpu::TextureView) -> wgpu::BindGroup {
        let uniform = filled_buffer(device, &self.queue, "material", bytemuck::bytes_of(&params.uniform()), wgpu::BufferUsages::UNIFORM);
        device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("material"),
            layout: &self.material_layout,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: uniform.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(base) },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::TextureView(orm) },
                wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::Sampler(&self.sampler) },
            ],
        })
    }
}

/// Which parts share a stream, and each one's first vertex in it. Streams
/// stay within 16-bit indices, except for a part too large on its own.
/// 65535 restarts a strip in WebGL2, so it is never an index.
fn share(vertices: &[u32]) -> Vec<(usize, u32)> {
    const MOST: u32 = 65535;
    let (mut stream, mut used) = (0, 0);
    vertices.iter().map(|&n| {
        if used > 0 && used + n > MOST {
            (stream, used) = (stream + 1, 0);
        }
        used += n;
        (stream, used - n)
    }).collect()
}

/// One vertex attribute of a part, None when it has none.
type Bytes = for<'a> fn(&'a Part<'_>, u32) -> Option<Cow<'a, [u8]>>;

/// Positions with the vertex's joint for a fourth coordinate (model.wgsl
/// `own`): the sun pass reads nothing else, and an attribute more costs five
/// WebGL calls per model.
fn jointed(part: &Part<'_>, joint: u32) -> Vec<u8> {
    let w = (joint as f32).to_le_bytes();
    let mut out = Vec::with_capacity(part.positions.len() / 3 * 4);
    for p in part.positions.as_chunks::<12>().0 {
        out.extend_from_slice(p);
        out.extend_from_slice(&w);
    }
    out
}

fn upload_parts(up: &Uploader, meshes: &[(&Part<'_>, usize, u32)], traits: &[Traits]) -> (Vec<Streams>, Vec<GpuPart>) {
    let mut order: Vec<usize> = (0..meshes.len()).collect();
    order.sort_by_key(|&i| traits[i].place());
    let places = share(&order.iter().map(|&i| meshes[i].0.vertex_count).collect::<Vec<_>>());
    // Drawn in the order given, as glass of one order depends on it.
    let mut parts: Vec<(usize, GpuPart)> = Vec::with_capacity(meshes.len());
    let mut streams = vec![];
    for stream in 0..places.last().map_or(0, |p| p.0 + 1) {
        let members = || order.iter().zip(&places).filter(move |(_, p)| p.0 == stream).map(|(&i, p)| (i, meshes[i].0, p.1));
        let vertices = members().map(|(_, m, _)| u64::from(m.vertex_count)).sum::<u64>();
        // New buffers are zero-initialised: parts without UVs need no write.
        let buffer = |label: &str, stride: u64, bytes: Bytes| {
            let buffer = up.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(label),
                size: vertices * stride,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            for (i, m, first) in members() {
                if let Some(bytes) = bytes(m, traits[i].joint) {
                    up.queue.write_buffer(&buffer, u64::from(first) * stride, &bytes);
                }
            }
            buffer
        };
        let mut indices: Vec<u32> = vec![];
        let full: Vec<_> = members().map(|(_, m, first)| {
            let start = indices.len() as u32;
            if m.index_u32 {
                indices.extend(m.indices.chunks_exact(4).map(|i| first + u32::from_le_bytes([i[0], i[1], i[2], i[3]])));
            } else {
                indices.extend(m.indices.chunks_exact(2).map(|i| first + u32::from(u16::from_le_bytes([i[0], i[1]]))));
            }
            indices.truncate((start + m.index_count) as usize);
            start..indices.len() as u32
        }).collect();
        let mut last: Option<usize> = None;
        for ((i, m, first), indices_of) in members().zip(full) {
            let far = m.far.as_ref().map(|bytes| {
                let start = indices.len() as u32;
                indices.extend(bytes.as_chunks::<2>().0.iter().map(|&i| first + u32::from(u16::from_le_bytes(i))));
                start..indices.len() as u32
            });
            if last.replace(i).is_some_and(|before| traits[before].joins(&traits[i])) {
                let (at, part) = parts.last_mut().expect("the one before");
                *at = (*at).min(i);
                part.joint = part.joint.min(traits[i].joint);
                part.indices.end = indices_of.end;
                if let (Some(whole), Some(far)) = (&mut part.far, far) { whole.end = far.end; }
            } else {
                parts.push((i, GpuPart { joint: traits[i].joint, stream, indices: indices_of, far, material: traits[i].material }));
            }
        }
        let index_format = if vertices > 65535 { wgpu::IndexFormat::Uint32 } else { wgpu::IndexFormat::Uint16 };
        let narrow: Vec<u16>;
        let contents: &[u8] = if index_format == wgpu::IndexFormat::Uint32 {
            bytemuck::cast_slice(&indices)
        } else {
            narrow = indices.iter().map(|&i| i as u16).collect();
            bytemuck::cast_slice(&narrow)
        };
        streams.push(Streams {
            positions: buffer("positions", 16, |p, joint| Some(Cow::Owned(jointed(p, joint)))),
            normals: buffer("normals", 4, |p, _| Some(Cow::Borrowed(&p.normals))),
            uvs: buffer("uvs", 8, |p, _| p.uvs.as_deref().map(Cow::Borrowed)),
            indices: filled_buffer(&up.device, &up.queue, "indices", contents, wgpu::BufferUsages::INDEX),
            index_format,
        });
    }
    parts.sort_by_key(|(at, _)| *at);
    (streams, parts.into_iter().map(|(_, part)| part).collect())
}

/// Vertex layouts (model.wgsl `VertexIn`): positions and joints, normals, UVs.
pub const POSITION_ATTRIBUTES: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![0 => Float32x4];
pub const NORMAL_ATTRIBUTES: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![1 => Snorm8x4];
pub const UV_ATTRIBUTES: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![2 => Float32x2];

pub fn vertex_layouts(shadow: bool) -> Vec<Option<wgpu::VertexBufferLayout<'static>>> {
    let layout = |stride: u64, attributes: &'static [wgpu::VertexAttribute]| {
        Some(wgpu::VertexBufferLayout { array_stride: stride, step_mode: wgpu::VertexStepMode::Vertex, attributes })
    };
    let mut layouts = vec![layout(16, &POSITION_ATTRIBUTES)];
    if !shadow {
        layouts.extend([layout(4, &NORMAL_ATTRIBUTES), layout(8, &UV_ATTRIBUTES)]);
    }
    layouts
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parts_share_streams_that_fit_16_bit_indices() {
        assert_eq!(share(&[10, 20, 30]), [(0, 0), (0, 10), (0, 30)]);
        assert_eq!(share(&[65_000, 535, 1]), [(0, 0), (0, 65_000), (1, 0)]);
        assert_eq!(share(&[5, 90_000, 5]), [(0, 0), (1, 0), (2, 0)]);
        assert!(share(&[]).is_empty());
    }

    #[test]
    fn windows_cover_every_copy_once() {
        let split = |range, each| windows(range, each).collect::<Vec<_>>();
        assert_eq!(split(3..9, 160), [(0, 3..9)]);
        assert_eq!(split(150..330, 160), [(0, 150..160), (1, 0..160), (2, 0..10)]);
        assert_eq!(split(160..320, 160), [(1, 0..160)]);
        assert_eq!(split(47..50, 48), [(0, 47..48), (1, 0..2)]);
        assert!(include_str!("shaders/model.wgsl").contains(&format!("array<Instance, {WINDOW}>")));
        for joints in 1..=JOINTS as u32 {
            let each = window_copies(joints);
            assert!(each > 0 && each * joints <= WINDOW && (u64::from(each * joints) * Instance::SIZE).is_multiple_of(256), "{joints}");
        }
    }

    #[test]
    fn camera_and_sun_draw_their_own_copies() {
        let split = Some(TrafficCopies { near: 1, visible: 3, shadow_start: 3 });
        assert_eq!((copies(5, split, false), copies(5, split, true)), (0..3, 3..5));
        assert!(copies(3, split, true).is_empty());
        assert!(copies(4, Some(TrafficCopies { near: 0, visible: 0, shadow_start: 0 }), false).is_empty());
        let shared = Some(TrafficCopies { near: 1, visible: 3, shadow_start: 0 });
        assert_eq!((copies(5, shared, false), copies(5, shared, true)), (0..3, 0..5));
        for sun in [false, true] { assert_eq!(copies(4, None, sun), 0..4); }
    }

    #[test]
    fn a_vehicle_takes_one_draw_per_material_and_one_for_its_shadow() {
        let part = |material, joint, far, casts, merges| Traits { material, joint, far, casts, merges, turns: false };
        // Glass and a cabin that cast nothing between a shell, its wheels and a rack.
        let traits = [part(0, 0, true, true, true), part(1, 0, false, false, false), part(2, 0, false, false, true),
            part(0, 1, true, true, true), part(3, 0, false, true, true), part(0, 2, true, true, true), part(2, 1, false, false, true)];
        let mut order: Vec<usize> = (0..traits.len()).collect();
        order.sort_by_key(|&i| traits[i].place());
        assert_eq!(order, [0, 3, 5, 1, 2, 6, 4]);
        let draws = 1 + order.windows(2).filter(|w| !traits[w[0]].joins(&traits[w[1]])).count();
        assert_eq!(draws, 4);
        // Every list is ten long. The simplified ones of 0, 3 and 5 follow.
        let runs = vec![((), 60..70), ((), 70..80), ((), 80..90), ((), 90..100)];
        assert_eq!(joined(runs), [((), 60..100)]);
        // What the cached body leaves out keeps a draw of its own, and so does glass.
        assert!(!traits[0].joins(&Traits { turns: true, ..traits[3] }) && !traits[1].joins(&traits[1]));
    }

    #[test]
    fn positions_carry_the_joint() {
        let part = Part::from_arrays(&[[1., 2., 3.], [4., 5., 6.]], &[[0., 1., 0.]; 2], &[], &[0, 1, 0]);
        let bytes = jointed(&part, 14);
        assert_eq!(bytes.as_chunks::<4>().0.iter().map(|&v| f32::from_le_bytes(v)).collect::<Vec<_>>(), [1., 2., 3., 14., 4., 5., 6., 14.]);
    }
}
