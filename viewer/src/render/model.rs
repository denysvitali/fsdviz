//! GPU models: shared vertex/index buffers, a bind group per material and
//! an instance buffer, so one model draws any number of copies (traffic
//! pools) with one draw per part. On WebGL every vertex buffer change costs
//! about four calls per attribute, so parts share buffers and [`Bound`]
//! skips what the previous draw left bound. Instances are a uniform array
//! indexed by the shader: moving on to other copies sets no attributes.
use crate::render::glb::{ModelData, Part};
use crate::render::material::{MaterialParams, Role};
use crate::render::texture::{self, MipGen};
use crate::render::uniforms::Instance;
use crate::render::wheels::{FIRST_PANEL, JOINTS};
use glam::Vec3;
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
            ],
        });
        let uniform_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("frame uniform"),
            entries: &[uniform_entry(0, wgpu::ShaderStages::VERTEX_FRAGMENT), lift[0], lift[1], lift[2]],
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

pub struct GpuPart {
    /// All instances of this joint are contiguous in the instance buffer.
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

/// Each joint of a traffic model holds the same three groups, in order.
/// Other models use the same instances in the camera and shadow passes.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) struct TrafficCopies {
    pub near: u32,
    pub visible: u32,
}

fn joint_range(joint: u32, count: u32, traffic: Option<TrafficCopies>, shadow: bool) -> Range<u32> {
    let start = joint * count;
    match traffic {
        Some(copies) if shadow => start + copies.visible.min(count)..start + count,
        Some(copies) => start..start + copies.visible.min(count),
        None => start..start + count,
    }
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
    joints: u32,
    pub(super) traffic: Option<TrafficCopies>,
    instances: Vec<Instance>,
    instance_buffer: Option<(wgpu::Buffer, wgpu::BindGroup)>,
    uploaded: bool,
}

impl GpuModel {
    /// Uploads a parsed model; images are decoded one at a time by the
    /// browser to keep the peak small.
    pub async fn upload(up: &Uploader, data: ModelData<'_>) -> Result<GpuModel, String> {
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
        let parts: Vec<_> = data.parts.iter().collect();
        Ok(GpuModel::new(up, &parts, materials, data.min, data.max))
    }

    /// A procedural mesh with one material (ground, later road layers).
    pub fn from_part(up: &Uploader, part: &Part, params: MaterialParams) -> GpuModel {
        let (min, max) = part.bounds();
        let material = GpuMaterial {
            bind_group: up.res.material_group(&up.device, &params, &up.res.white_srgb, &up.res.white_linear),
            params,
        };
        let mut model = GpuModel::new(up, &[part], vec![material], min, max);
        model.parts[0].material = 0;
        model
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
        let meshes: Vec<_> = parts.iter().map(|(part, _)| part).collect();
        let mut model = GpuModel::new(up, &meshes, materials, min, max);
        model.parts.iter_mut().enumerate().for_each(|(i, part)| part.material = i);
        model
    }

    fn new(up: &Uploader, meshes: &[&Part<'_>], materials: Vec<GpuMaterial>, min: Vec3, max: Vec3) -> GpuModel {
        let (streams, parts) = upload_parts(up, meshes);
        GpuModel {
            parts,
            streams,
            materials,
            min,
            max,
            visible: true,
            closed: false,
            fading: false,
            joints: 1,
            traffic: None,
            instances: Vec::new(),
            instance_buffer: None,
            uploaded: false,
        }
    }

    /// Replaces this frame's copies (uploaded before the next draw).
    pub fn set_instances(&mut self, instances: &[Instance]) {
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

    fn hidden(&self, part: &GpuPart) -> bool {
        self.closed && self.materials[part.material].params.role == Role::Interior
    }

    pub fn instances(&self) -> &[Instance] {
        &self.instances
    }

    /// Supply transforms in joint-major order. Every copy of a wheel
    /// or body part can then be drawn by a single instanced draw.
    pub fn bind_joints(&mut self, joints: usize, parts: &[usize]) {
        assert_eq!(self.parts.len(), parts.len());
        self.joints = joints as u32;
        for (part, &joint) in self.parts.iter_mut().zip(parts) {
            assert!(joint < joints);
            part.joint = joint as u32;
        }
    }

    pub fn part_range(&self, part: &GpuPart) -> Range<u32> {
        self.copies(part, false)
    }

    /// The visible copies of a part that are not fading, in as few draws
    /// as possible.
    pub fn solid(&self, part: &GpuPart) -> impl Iterator<Item = Range<u32>> + '_ {
        let mut rest = self.part_range(part);
        std::iter::from_fn(move || {
            let mut end = rest.end;
            if self.fading {
                let fading = |i: u32| self.instances[i as usize].fading();
                rest.start = rest.clone().find(|&i| !fading(i))?;
                end = rest.clone().find(|&i| fading(i)).unwrap_or(end);
            }
            let run = std::mem::replace(&mut rest.start, end)..end;
            (!run.is_empty()).then_some(run)
        })
    }

    /// The visible copies that are fading. Each joint has one at the same
    /// place in its range.
    pub fn ghosts(&self) -> impl Iterator<Item = u32> + '_ {
        let copies = self.parts.first().filter(|_| self.fading).map_or(0..0, |p| self.part_range(p));
        let first = copies.start;
        copies.filter(|&i| self.instances[i as usize].fading()).map(move |i| i - first)
    }

    fn copies(&self, part: &GpuPart, shadow: bool) -> Range<u32> {
        let count = self.instances.len() as u32 / self.joints;
        joint_range(part.joint, count, self.traffic, shadow)
    }

    /// Writes changed instances, growing the buffer by powers of two.
    pub fn sync(&mut self, device: &wgpu::Device, res: &Resources) {
        if self.uploaded || self.instances.is_empty() {
            return;
        }
        let bytes: &[u8] = bytemuck::cast_slice(&self.instances);
        let needed = bytes.len() as u64;
        if self.instance_buffer.as_ref().is_none_or(|(b, _)| b.size() < needed) {
            let buffer = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("instances"),
                // Whole windows: the last one is bound at full size too.
                size: needed.div_ceil(WINDOW_BYTES).next_power_of_two() * WINDOW_BYTES,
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

    /// Draws instances `range` of a part.
    pub fn draw_part(&self, pass: &mut wgpu::RenderPass, bound: &mut Bound, part: &GpuPart, range: Range<u32>) {
        if self.hidden(part) { return; }
        let mut draw = |range: Range<u32>, indices: Range<u32>| {
            if range.is_empty() { return; }
            if bound.material.replace((self, part.material)) != Some((self, part.material)) {
                pass.set_bind_group(1, &self.materials[part.material].bind_group, &[]);
            }
            self.draw_windows(pass, bound, part, range, indices, false);
        };
        if let Some(far) = &part.far {
            let near = self.traffic.map_or(u32::MAX, |copies| copies.near);
            let split = self.part_range(part).start.saturating_add(near).clamp(range.start, range.end);
            draw(range.start..split, part.indices.clone());
            draw(split..range.end, far.clone());
        } else {
            draw(range, part.indices.clone());
        }
    }

    /// Draws every shadow caster into the sun's depth map. Parts that move
    /// together and follow each other in the buffers take one draw.
    pub fn draw_shadow(&self, pass: &mut wgpu::RenderPass, bound: &mut Bound) {
        let casters = self.parts.iter().filter(|p| self.materials[p.material].params.casts_shadow && !self.hidden(p));
        // The traffic silhouette is shared by all distances in the sun pass.
        for (part, indices) in merge(casters, |p| (p.stream, p.joint), |p| p.far.as_ref().unwrap_or(&p.indices).clone()) {
            self.draw_windows(pass, bound, part, self.copies(part, true), indices, true);
        }
    }

    fn draw_windows(&self, pass: &mut wgpu::RenderPass, bound: &mut Bound, part: &GpuPart, range: Range<u32>, indices: Range<u32>, shadow: bool) {
        let Some((_, instances)) = self.instance_buffer.as_ref().filter(|_| !range.is_empty()) else { return };
        if bound.stream.replace((self, part.stream)) != Some((self, part.stream)) {
            let s = &self.streams[part.stream];
            pass.set_vertex_buffer(0, s.positions.slice(..));
            if !shadow {
                pass.set_vertex_buffer(1, s.normals.slice(..));
                pass.set_vertex_buffer(2, s.uvs.slice(..));
            }
            pass.set_index_buffer(s.indices.slice(..), s.index_format);
        }
        for (window, copies) in windows(range) {
            if bound.instances.replace((self, window)) != Some((self, window)) {
                pass.set_bind_group(2, instances, &[window * WINDOW_BYTES as u32]);
            }
            pass.draw_indexed(indices.clone(), 0, copies);
        }
    }
}

/// Splits instances into windows, each with its range counted from there.
fn windows(range: Range<u32>) -> impl Iterator<Item = (u32, Range<u32>)> {
    (range.start / WINDOW..range.end.div_ceil(WINDOW)).map(move |window| {
        let first = window * WINDOW;
        (window, range.start.max(first) - first..range.end.min(first + WINDOW) - first)
    })
}

/// Joins neighbours with the same key and adjoining ranges.
fn merge<'a, T, K: PartialEq>(
    items: impl Iterator<Item = &'a T>, key: impl Fn(&T) -> K, range: impl Fn(&T) -> Range<u32>,
) -> Vec<(&'a T, Range<u32>)> {
    let mut out: Vec<(&T, Range<u32>)> = vec![];
    for item in items {
        let r = range(item);
        match out.last_mut() {
            Some((first, joined)) if key(first) == key(item) && joined.end == r.start => joined.end = r.end,
            _ => out.push((item, r)),
        }
    }
    out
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
type Bytes = for<'a> fn(&'a Part<'_>) -> Option<&'a [u8]>;

fn upload_parts(up: &Uploader, meshes: &[&Part<'_>]) -> (Vec<Streams>, Vec<GpuPart>) {
    let places = share(&meshes.iter().map(|p| p.vertex_count).collect::<Vec<_>>());
    let mut parts = Vec::with_capacity(meshes.len());
    let mut streams = vec![];
    for stream in 0..places.last().map_or(0, |p| p.0 + 1) {
        let members = || meshes.iter().zip(&places).filter(move |(_, p)| p.0 == stream).map(|(m, p)| (*m, p.1));
        let vertices = members().map(|(m, _)| u64::from(m.vertex_count)).sum::<u64>();
        // New buffers are zero-initialised: parts without UVs need no write.
        let buffer = |label: &str, stride: u64, bytes: Bytes| {
            let buffer = up.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(label),
                size: vertices * stride,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            for (m, first) in members() {
                if let Some(bytes) = bytes(m) {
                    up.queue.write_buffer(&buffer, u64::from(first) * stride, bytes);
                }
            }
            buffer
        };
        let mut indices: Vec<u32> = vec![];
        for (m, first) in members() {
            let start = indices.len() as u32;
            if m.index_u32 {
                indices.extend(m.indices.chunks_exact(4).map(|i| first + u32::from_le_bytes([i[0], i[1], i[2], i[3]])));
            } else {
                indices.extend(m.indices.chunks_exact(2).map(|i| first + u32::from(u16::from_le_bytes([i[0], i[1]]))));
            }
            indices.truncate((start + m.index_count) as usize);
            let full = start..indices.len() as u32;
            let far = m.far.as_ref().map(|bytes| {
                let start = indices.len() as u32;
                indices.extend(bytes.as_chunks::<2>().0.iter().map(|&i| first + u32::from(u16::from_le_bytes(i))));
                start..indices.len() as u32
            });
            parts.push(GpuPart { joint: 0, stream, indices: full, far, material: m.material });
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
            positions: buffer("positions", 12, |p| Some(&p.positions)),
            normals: buffer("normals", 4, |p| Some(&p.normals)),
            uvs: buffer("uvs", 8, |p| p.uvs.as_deref()),
            indices: filled_buffer(&up.device, &up.queue, "indices", contents, wgpu::BufferUsages::INDEX),
            index_format,
        });
    }
    (streams, parts)
}

/// Vertex layouts (model.wgsl `VertexIn`): positions, normals, UVs.
pub const POSITION_ATTRIBUTES: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![0 => Float32x3];
pub const NORMAL_ATTRIBUTES: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![1 => Snorm8x4];
pub const UV_ATTRIBUTES: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![2 => Float32x2];

pub fn vertex_layouts(shadow: bool) -> Vec<Option<wgpu::VertexBufferLayout<'static>>> {
    let layout = |stride: u64, attributes: &'static [wgpu::VertexAttribute]| {
        Some(wgpu::VertexBufferLayout { array_stride: stride, step_mode: wgpu::VertexStepMode::Vertex, attributes })
    };
    let mut layouts = vec![layout(12, &POSITION_ATTRIBUTES)];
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
    fn windows_cover_every_instance_once() {
        assert_eq!(windows(3..9).collect::<Vec<_>>(), [(0, 3..9)]);
        assert_eq!(windows(150..330).collect::<Vec<_>>(), [(0, 150..160), (1, 0..160), (2, 0..10)]);
        assert_eq!(windows(160..320).collect::<Vec<_>>(), [(1, 0..160)]);
        assert!(include_str!("shaders/model.wgsl").contains(&format!("array<Instance, {WINDOW}>")));
        // WebGL2's guaranteed limits.
        assert!(WINDOW_BYTES <= 16 << 10 && WINDOW_BYTES.is_multiple_of(256));
    }

    #[test]
    fn each_axle_draws_its_own_camera_and_sun_copies() {
        let split = Some(TrafficCopies { near: 1, visible: 3 });
        assert_eq!(joint_range(0, 5, split, false), 0..3);
        assert_eq!(joint_range(1, 5, split, false), 5..8);
        assert_eq!(joint_range(1, 5, split, true), 8..10);
        assert!(joint_range(2, 3, split, true).is_empty());
        assert!(joint_range(2, 4, Some(TrafficCopies { near: 0, visible: 0 }), false).is_empty());
        for sun in [false, true] {
            assert_eq!(joint_range(2, 4, None, sun), 8..12);
        }
    }

    #[test]
    fn shadow_draws_join_only_adjoining_parts_of_one_joint() {
        let parts = [(0, 0..3), (0, 3..9), (1, 9..12), (1, 15..18), (0, 18..21)];
        let joined: Vec<_> = merge(parts.iter(), |p| p.0, |p| p.1.clone()).into_iter().map(|(p, r)| (p.0, r)).collect();
        assert_eq!(joined, [(0, 0..9), (1, 9..12), (1, 15..18), (0, 18..21)]);
    }
}
