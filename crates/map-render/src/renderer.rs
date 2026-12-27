use crate::batch::{Copies, Instance, Lists, Scale};
use crate::models::{Library, Part, LODS, MODELS};
use crate::pack::Packed;
use crate::pipelines::{Pipelines, DEPTH};
use crate::shadow::{Cascade, CASCADES};
use crate::texture;
use crate::view::{Frustum, Pose, View};
use glam::{DVec3, Mat4, Vec3};
use map_format::geo::{self, TileId};
use map_format::mesh::{self, Triangles};
use map_format::proto::{Material, Run};
use map_format::RENDER_EXTENT;
use std::collections::HashMap;
use std::ops::Range;
use wgpu::*;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quality {
    /// Texels along each square of shadows, 0 for none.
    pub shadows: u32,
    /// Finer models from farther away. 1 is the usual.
    pub models: f32,
}

impl Quality {
    pub const HIGH: Self = Self { shadows: 2048, models: 1. };
    pub const LOW: Self = Self { shadows: 0, models: 0.55 };
}

/// Of the last frame, but for the bytes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stats {
    pub draws: u32,
    pub triangles: u64,
    pub instances: u32,
    pub tiles: u32,
    /// Squares of shadows drawn anew.
    pub shadows: u32,
    pub gpu_bytes: u64,
}

/// What a frame is drawn into before it goes to a canvas or picture.
pub struct Target {
    /// Without multisampling the canvas itself takes the colour.
    colour: Option<TextureView>,
    depth: TextureView,
    size: [u32; 2],
    bytes: u64,
}

impl Target {
    pub fn size(&self) -> [u32; 2] {
        self.size
    }
}

#[cfg(feature = "inspector")]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Debug {
    #[default]
    Off,
    Levels,
    Materials,
    Normals,
}

/// A line drawn over the map.
#[cfg(feature = "inspector")]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Segment {
    /// Earth-centred, Earth-fixed.
    pub ends: [DVec3; 2],
    pub rgba: [u8; 4],
    /// Pixels.
    pub width: f32,
}

struct GpuTile {
    vertices: Buffer,
    indices: Buffer,
    /// Where the ground's indices start, and their end.
    ground: u32,
    end: u32,
    base: f64,
    /// The corners of its bounds, Earth-centred.
    hull: [DVec3; 8],
    copies: Option<Copies>,
    bytes: u64,
    #[cfg(feature = "inspector")]
    edges: (Buffer, u32),
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Frame {
    clip: Mat4,
    unclip: Mat4,
    shadow: [Mat4; CASCADES],
    ground: Mat4,
    sun: [f32; 4],
    facing: [f32; 4],
    texel: [f32; 4],
    look: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct TileUniform {
    corner: [[f32; 4]; 4],
    up: [[f32; 4]; 4],
    look: [f32; 4],
    base: [i32; 4],
}

struct Pass {
    uniform: Buffer,
    group: BindGroup,
}

/// Uniforms start at multiples of this on every device.
const SLOT: u64 = 256;
/// The way to the sun: a clear afternoon.
const SUN: Vec3 = Vec3::new(-0.52, 0.66, 0.542);
/// Bytes uploaded at once.
const PART: usize = 256 << 10;
/// Metres the viewer may go before the ground's textures get a new origin.
const LEASH: f64 = 7_000.;

pub struct MapRenderer {
    device: Device,
    queue: Queue,
    format: TextureFormat,
    samples: u32,
    pub quality: Quality,
    pipelines: Pipelines,
    tiles: HashMap<TileId, GpuTile>,
    /// Being uploaded: vertices, indices and the bytes written.
    coming: Option<(TileId, [Buffer; 2], usize)>,
    /// The view's, then one for each cascade.
    passes: [Pass; 1 + CASCADES],
    slots: Buffer,
    slot_group: BindGroup,
    models: (Buffer, Buffer, Vec<[Part; LODS]>),
    copies: Buffer,
    lists: Lists,
    shadow: (TextureView, BindGroup, u32),
    cascades: [Option<Cascade>; CASCADES],
    /// Tiles came or went since the shadows were drawn.
    stale: bool,
    anchor: Option<Pose>,
    stats: Stats,
    #[cfg(feature = "inspector")]
    pub debug: Debug,
    #[cfg(feature = "inspector")]
    pub wireframe: bool,
    #[cfg(feature = "inspector")]
    lines: (Vec<Segment>, Buffer),
}

/// Not `create_buffer_init`: on a lost device in the browser its mapped
/// buffer throws, which panics inside wgpu.
fn filled(device: &Device, queue: &Queue, label: &str, contents: &[u8], usage: BufferUsages) -> Buffer {
    let buffer = device.create_buffer(&BufferDescriptor {
        label: Some(label), size: (contents.len() as u64).next_multiple_of(4).max(4), usage: usage | BufferUsages::COPY_DST, mapped_at_creation: false,
    });
    if !contents.is_empty() { queue.write_buffer(&buffer, 0, contents); }
    buffer
}

fn slots(device: &Device, layout: &BindGroupLayout, count: u64) -> (Buffer, BindGroup) {
    let buffer = device.create_buffer(&BufferDescriptor {
        label: Some("tile slots"), size: count * SLOT, usage: BufferUsages::UNIFORM | BufferUsages::COPY_DST, mapped_at_creation: false,
    });
    let group = device.create_bind_group(&BindGroupDescriptor {
        label: Some("tile"), layout,
        entries: &[BindGroupEntry {
            binding: 0,
            resource: BindingResource::Buffer(BufferBinding { buffer: &buffer, offset: 0, size: BufferSize::new(size_of::<TileUniform>() as u64) }),
        }],
    });
    (buffer, group)
}

fn shadow_map(device: &Device, layout: &BindGroupLayout, side: u32) -> (TextureView, BindGroup, u32) {
    let side = side.min(device.limits().max_texture_dimension_2d / CASCADES as u32);
    let texture = device.create_texture(&TextureDescriptor {
        label: Some("shadows"),
        size: Extent3d { width: (side * CASCADES as u32).max(1), height: side.max(1), depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: TextureDimension::D2,
        format: DEPTH,
        usage: TextureUsages::RENDER_ATTACHMENT | TextureUsages::TEXTURE_BINDING,
        view_formats: &[],
        texture_binding_view_dimension: None,
    });
    let view = texture.create_view(&Default::default());
    let sampler = device.create_sampler(&SamplerDescriptor {
        label: Some("shadows"), mag_filter: FilterMode::Linear, min_filter: FilterMode::Linear, compare: Some(CompareFunction::LessEqual), ..Default::default()
    });
    let group = device.create_bind_group(&BindGroupDescriptor {
        label: Some("shadows"), layout,
        entries: &[
            BindGroupEntry { binding: 0, resource: BindingResource::TextureView(&view) },
            BindGroupEntry { binding: 1, resource: BindingResource::Sampler(&sampler) },
        ],
    });
    (view, group, side)
}

impl GpuTile {
    fn hull(id: TileId, base: f64, [lo, hi]: [[i32; 3]; 2]) -> [DVec3; 8] {
        let corners = id.corners();
        std::array::from_fn(|i| {
            let pick = |k: usize| f64::from(if i >> k & 1 == 0 { lo[k] } else { hi[k] });
            let (u, v, h) = (pick(0) / RENDER_EXTENT, pick(1) / RENDER_EXTENT, base + pick(2) * 1e-3);
            let c = corners.map(|(p, up)| p + up * h);
            c[0].lerp(c[1], u).lerp(c[2].lerp(c[3], u), v)
        })
    }

    /// `level` is the shared height in metres.
    fn uniform(&self, id: TileId, pose: &Pose, level: f64) -> TileUniform {
        let corners = id.corners().map(|(p, up)| (pose.relative(p + up * level), pose.direction(up)));
        TileUniform {
            corner: corners.map(|c| c.0.extend(1.).to_array()),
            up: corners.map(|c| c.1.extend(0.).to_array()),
            look: [f32::from(id.z), (id.x.wrapping_mul(7) ^ id.y.wrapping_mul(13)) as f32 % 8. / 8., 0., 0.],
            base: [((self.base - level) * 1000.).round() as i32, 0, 0, 0],
        }
    }
}

impl MapRenderer {
    /// `samples` is 1 or 4. The device needs [`crate::limits`].
    pub fn new(device: &Device, queue: &Queue, format: TextureFormat, samples: u32) -> Self {
        let pipelines = Pipelines::new(device, format, samples);
        let [noise, leaves] = texture::noise_and_leaves(device, queue);
        let tiled = device.create_sampler(&SamplerDescriptor {
            label: Some("tiled"),
            address_mode_u: AddressMode::Repeat, address_mode_v: AddressMode::Repeat,
            mag_filter: FilterMode::Linear, min_filter: FilterMode::Linear, mipmap_filter: MipmapFilterMode::Linear,
            ..Default::default()
        });
        let passes = ["view", "near shadows", "far shadows"].map(|label| {
            let uniform = device.create_buffer(&BufferDescriptor {
                label: Some(label), size: size_of::<Frame>() as u64, usage: BufferUsages::UNIFORM | BufferUsages::COPY_DST, mapped_at_creation: false,
            });
            let group = device.create_bind_group(&BindGroupDescriptor {
                label: Some(label), layout: &pipelines.frame,
                entries: &[
                    BindGroupEntry { binding: 0, resource: uniform.as_entire_binding() },
                    BindGroupEntry { binding: 1, resource: BindingResource::TextureView(&noise) },
                    BindGroupEntry { binding: 2, resource: BindingResource::TextureView(&leaves) },
                    BindGroupEntry { binding: 3, resource: BindingResource::Sampler(&tiled) },
                ],
            });
            Pass { uniform, group }
        });
        let library = Library::new();
        let (slots, slot_group) = slots(device, &pipelines.tile, 128);
        let quality = Quality::HIGH;
        Self {
            models: (
                filled(device, queue, "model vertices", bytemuck::cast_slice(&library.vertices), BufferUsages::VERTEX),
                filled(device, queue, "model indices", bytemuck::cast_slice(&library.indices), BufferUsages::INDEX),
                library.parts,
            ),
            copies: filled(device, queue, "copies", &[0; 20 * 256], BufferUsages::VERTEX),
            shadow: shadow_map(device, &pipelines.shadow, quality.shadows),
            #[cfg(feature = "inspector")]
            debug: Debug::Off,
            #[cfg(feature = "inspector")]
            wireframe: false,
            #[cfg(feature = "inspector")]
            lines: (vec![], filled(device, queue, "lines", &[0; 32], BufferUsages::VERTEX)),
            device: device.clone(), queue: queue.clone(), format, samples, quality, pipelines, tiles: HashMap::new(), coming: None, passes, slots, slot_group,
            lists: Lists::default(), cascades: [None; CASCADES], stale: true, anchor: None, stats: Stats::default(),
        }
    }

    pub fn target(&self, [width, height]: [u32; 2]) -> Target {
        let texture = |label, format| self.device.create_texture(&TextureDescriptor {
            label: Some(label),
            size: Extent3d { width, height, depth_or_array_layers: 1 },
            mip_level_count: 1, sample_count: self.samples, dimension: TextureDimension::D2, format,
            usage: TextureUsages::RENDER_ATTACHMENT, view_formats: &[], texture_binding_view_dimension: None,
        }).create_view(&Default::default());
        Target {
            colour: (self.samples > 1).then(|| texture("colour", self.format)),
            depth: texture("depth", DEPTH),
            size: [width, height],
            bytes: u64::from(width) * u64::from(height) * u64::from(self.samples) * if self.samples > 1 { 8 } else { 4 },
        }
    }

    /// Gives the GPU the next part of a tile, which takes well under a
    /// millisecond. Go on with the same one until this returns the bytes it
    /// takes there.
    pub fn upload(&mut self, tile: &Packed) -> Option<u64> {
        if self.coming.as_ref().is_none_or(|c| c.0 != tile.id) {
            let buffer = |label, bytes: &Range<usize>, usage| self.device.create_buffer(&BufferDescriptor {
                label: Some(label), size: (bytes.len() as u64).max(4), usage: usage | BufferUsages::COPY_DST, mapped_at_creation: false,
            });
            let buffers = [buffer("tile vertices", &tile.vertices, BufferUsages::VERTEX), buffer("tile indices", &tile.indices, BufferUsages::INDEX)];
            self.coming = Some((tile.id, buffers, 0));
        }
        let (_, buffers, done) = self.coming.as_mut()?;
        let part = *done..(*done + PART).min(tile.vertices.len() + tile.indices.len());
        *done = part.end;
        let middle = tile.vertices.len();
        for (buffer, from, column) in [(&buffers[0], 0, &tile.vertices), (&buffers[1], middle, &tile.indices)] {
            let (a, b) = (part.start.max(from), part.end.min(from + column.len()));
            if a < b { self.queue.write_buffer(buffer, (a - from) as u64, &tile.blob[column.start + a - from..column.start + b - from]); }
        }
        if part.end < middle + tile.indices.len() { return None; }
        let (_, [vertices, indices], _) = self.coming.take()?;
        #[cfg(feature = "inspector")]
        let edges = {
            let mut edges: Vec<[u32; 2]> = bytemuck::pod_collect_to_vec::<u8, u32>(&tile.blob[tile.indices.clone()]).chunks_exact(3).flat_map(|t| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])]).map(|(a, b)| [a.min(b), a.max(b)]).collect();
            edges.sort_unstable();
            edges.dedup();
            (filled(&self.device, &self.queue, "tile edges", bytemuck::cast_slice(&edges), BufferUsages::INDEX), edges.len() as u32 * 2)
        };
        let bytes = tile.bytes();
        let old = self.tiles.insert(tile.id, GpuTile {
            vertices, indices, ground: tile.ground, end: tile.indices.len() as u32 / 4, base: tile.base,
            hull: GpuTile::hull(tile.id, tile.base, if tile.vertices.is_empty() { [[0; 3]; 2] } else { tile.bounds }),
            copies: tile.copies.clone(), bytes,
            #[cfg(feature = "inspector")]
            edges,
        });
        self.stats.gpu_bytes = self.stats.gpu_bytes + bytes - old.map_or(0, |t| t.bytes);
        self.stale = true;
        Some(bytes)
    }

    /// Also one that is only half there.
    pub fn free(&mut self, id: TileId) {
        self.coming.take_if(|c| c.0 == id);
        if let Some(tile) = self.tiles.remove(&id) {
            self.stats.gpu_bytes -= tile.bytes;
            self.stale = true;
        }
    }

    /// Tiles only. Targets, models and shadows take a fixed amount on top.
    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// Bytes besides the tiles.
    pub fn fixed_bytes(&self, target: &Target) -> u64 {
        target.bytes + u64::from(self.shadow.2).pow(2) * 4 * CASCADES as u64 + self.models.0.size() + self.models.1.size() + self.copies.size() + self.slots.size() + 700_000
    }

    #[cfg(feature = "inspector")]
    pub fn set_lines(&mut self, lines: Vec<Segment>) {
        self.lines.0 = lines;
    }

    /// Draws every pipeline and model once, somewhere nobody looks. Drivers
    /// compile on the first draw, which would else stall a visible frame.
    pub fn warm(&mut self) {
        let id = TileId { z: 16, x: 34_000, y: 23_000 };
        let triangle = |i: i32| Triangles {
            vertices: [[0, 0], [0, 20_000], [20_000, 0]].map(|[x, y]| mesh::Vertex { at: [x, y, i * 100], uv: [x / 20, y / 20] }).to_vec(),
            indices: vec![0, 1, 2],
            runs: vec![Run { vertices: 3, rgb: 0, ..Default::default() }],
        };
        let meshes = [Material::Asphalt, Material::Facade].map(|m| (m, triangle(m as i32)));
        let copy = |i: i32| mesh::Copy { at: [i * 900, 9000, 0], yaw: 0, height: 0, width: 0 };
        let copies: Vec<_> = MODELS.iter().map(|m| (*m, (0..9).map(copy).collect())).collect();
        let tile = Packed::new(id, 0, &meshes, &copies);
        while self.upload(&tile).is_none() {}
        let (lat, lon) = id.at(0.07, 0.17);
        let view = View { pose: Pose::new(lat, lon, 4.), heading: 0., pitch: -0.2, fov: 1.2, size: [16, 16], above: 4. };
        let target = self.target(view.size);
        let canvas = self.device.create_texture(&TextureDescriptor {
            label: Some("warm"), size: Extent3d { width: 16, height: 16, depth_or_array_layers: 1 }, mip_level_count: 1, sample_count: 1,
            dimension: TextureDimension::D2, format: self.format, usage: TextureUsages::RENDER_ATTACHMENT, view_formats: &[], texture_binding_view_dimension: None,
        }).create_view(&Default::default());
        let mut encoder = self.device.create_command_encoder(&Default::default());
        self.render(&mut encoder, &target, &canvas, &view, &[id]);
        self.queue.submit([encoder.finish()]);
        self.free(id);
        self.cascades = [None; CASCADES];
        self.anchor = None;
    }

    /// Draws `tiles`, those of them that were uploaded, into `canvas`. Give
    /// all tiles around the viewer: what is behind can throw shadows.
    pub fn render(&mut self, encoder: &mut CommandEncoder, target: &Target, canvas: &TextureView, view: &View, tiles: &[TileId]) {
        self.stats = Stats { gpu_bytes: self.stats.gpu_bytes, ..Default::default() };
        let tiles: Vec<TileId> = tiles.iter().copied().filter(|t| self.tiles.contains_key(t)).collect();
        let anchor = match self.anchor {
            Some(a) if a.origin.distance(view.pose.origin) < LEASH => a,
            _ => {
                let (lat, lon, _) = geo::geographic(view.pose.origin);
                let (lat, lon) = TileId::containing(lat, lon, 12).at(0.5, 0.5);
                *self.anchor.insert(Pose::new(lat, lon, 0.))
            }
        };
        let sun = SUN.normalize();
        if self.shadow.2 != self.quality.shadows.min(self.device.limits().max_texture_dimension_2d / CASCADES as u32) {
            self.shadow = shadow_map(&self.device, &self.pipelines.shadow, self.quality.shadows);
            self.cascades = [None; CASCADES];
        }
        let side = self.shadow.2;
        let mut redraw = [false; CASCADES];
        for (i, redraw) in redraw.iter_mut().enumerate() {
            let want = if side > 0 { Cascade::new(view, i, &anchor, sun, side) } else { None };
            *redraw = want.is_some_and(|w| self.stale || !self.cascades[i].is_some_and(|c| c.serves(&w)));
            if *redraw || want.is_none() { self.cascades[i] = want; }
        }
        // Both squares share an atlas that is cleared as one.
        if redraw.contains(&true) { redraw = self.cascades.map(|c| c.is_some()); }
        self.stale &= !redraw.contains(&true);

        let clip = view.clip();
        let shadowed = self.cascades.iter().all(Option::is_some);
        let frame = Frame {
            clip,
            unclip: clip.inverse(),
            shadow: std::array::from_fn(|i| self.cascades[i].map_or(Mat4::ZERO, |c| c.atlas(i, sun, &view.pose))),
            ground: view.pose.to(&anchor),
            sun: sun.extend(if shadowed { 1. } else { 0. }).to_array(),
            facing: [0.; 4],
            texel: {
                let t = |i: usize| self.cascades[i].map_or(0., |c| 2. * c.radius / side as f32);
                [t(0), t(1), 1. / (side.max(1) * CASCADES as u32) as f32, self.cascades[1].map_or(1., |c| c.radius * 1.35).max(view.above * 1.6)]
            },
            look: [view.above, if self.format.has_srgb_suffix() { 0. } else { 1. }, 1. / view.focal(), self.debug_mode()],
        };
        self.queue.write_buffer(&self.passes[0].uniform, 0, bytemuck::bytes_of(&frame));

        // Everything each pass draws, then one write each for tiles and copies.
        let mut uniforms: Vec<u8> = vec![];
        let mut copies: Vec<Instance> = vec![];
        let mut plan = |this: &mut Self, pose: &Pose, clip: Mat4, scale: Scale| {
            let frustum = Frustum::new(clip);
            let level = geo::geographic(pose.origin).2.round();
            let mut shown = vec![];
            this.lists.clear();
            for id in &tiles {
                let tile = &this.tiles[id];
                if let Some(c) = &tile.copies { this.lists.add(c, pose, &frustum, scale); }
                if tile.end == 0 || !frustum.hull(&tile.hull.map(|p| pose.relative(p))) { continue; }
                shown.push((*id, uniforms.len() as u32));
                uniforms.extend_from_slice(bytemuck::bytes_of(&tile.uniform(*id, pose, level)));
                uniforms.resize(uniforms.len().next_multiple_of(SLOT as usize), 0);
            }
            let mut batches = vec![];
            for (model, lods) in this.lists.lists.iter().enumerate() {
                for (lod, list) in lods.iter().enumerate().filter(|l| !l.1.is_empty()) {
                    batches.push((this.models.2[model][lod], copies.len() as u32..(copies.len() + list.len()) as u32));
                    copies.extend_from_slice(list);
                }
            }
            (shown, batches)
        };
        let main = plan(self, &view.pose, clip, Scale::Eye(view.focal() * self.quality.models));
        let mut casts = vec![];
        for (i, c) in self.cascades.into_iter().enumerate() {
            let Some(c) = c.filter(|_| redraw[i]) else { continue };
            let light = c.light(sun);
            let mut frame = frame;
            (frame.clip, frame.ground, frame.facing) = (light, c.pose.to(&anchor), sun.extend(1.).to_array());
            self.queue.write_buffer(&self.passes[1 + i].uniform, 0, bytemuck::bytes_of(&frame));
            casts.push((i, plan(self, &c.pose, light, Scale::Flat(side as f32 / (2. * c.radius) * 0.6))));
        }
        if uniforms.len() as u64 > self.slots.size() {
            (self.slots, self.slot_group) = slots(&self.device, &self.pipelines.tile, (uniforms.len() as u64 / SLOT).next_power_of_two());
        }
        if !uniforms.is_empty() { self.queue.write_buffer(&self.slots, 0, &uniforms); }
        let bytes: &[u8] = bytemuck::cast_slice(&copies);
        if bytes.len() as u64 > self.copies.size() {
            self.copies = filled(&self.device, &self.queue, "copies", &vec![0; bytes.len() * 3 / 2 / 4 * 4], BufferUsages::VERTEX);
        }
        if !bytes.is_empty() { self.queue.write_buffer(&self.copies, 0, bytes); }

        let mut stats = self.stats;
        if !casts.is_empty() {
            let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
                label: Some("shadows"),
                depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                    view: &self.shadow.0, depth_ops: Some(Operations { load: LoadOp::Clear(1.), store: StoreOp::Store }), stencil_ops: None,
                }),
                ..Default::default()
            });
            for (i, (shown, batches)) in &casts {
                stats.shadows += 1;
                pass.set_viewport((*i as u32 * side) as f32, 0., side as f32, side as f32, 0., 1.);
                pass.set_scissor_rect(*i as u32 * side, 0, side, side);
                pass.set_bind_group(0, &self.passes[1 + i].group, &[]);
                pass.set_pipeline(&self.pipelines.tile_shadow);
                for (id, slot) in shown {
                    let tile = &self.tiles[id];
                    pass.set_bind_group(2, &self.slot_group, &[*slot]);
                    pass.set_vertex_buffer(0, tile.vertices.slice(..));
                    pass.set_index_buffer(tile.indices.slice(..), IndexFormat::Uint32);
                    stats.draw(&mut pass, 0..tile.end, 0..1);
                }
                self.batches(&mut pass, batches, &mut stats, [&self.pipelines.solid_shadow, &self.pipelines.holed_shadow]);
            }
        }

        let (shown, batches) = main;
        stats.tiles = shown.len() as u32;
        stats.instances = batches.iter().map(|b| b.1.len() as u32).sum();
        #[cfg(feature = "inspector")]
        self.write_lines(view);
        let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
            label: Some("map"),
            color_attachments: &[Some(RenderPassColorAttachment {
                view: target.colour.as_ref().unwrap_or(canvas),
                depth_slice: None,
                resolve_target: target.colour.as_ref().map(|_| canvas),
                // The sky covers whatever is left. Clearing is still the cheapest way to start.
                ops: Operations { load: LoadOp::Clear(Color { r: 0.7, g: 0.8, b: 0.9, a: 1. }), store: if target.colour.is_some() { StoreOp::Discard } else { StoreOp::Store } },
            })],
            depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                view: &target.depth, depth_ops: Some(Operations { load: LoadOp::Clear(0.), store: StoreOp::Discard }), stencil_ops: None,
            }),
            ..Default::default()
        });
        pass.set_bind_group(0, &self.passes[0].group, &[]);
        pass.set_bind_group(1, &self.shadow.1, &[]);
        // Nearest first, and what hides the most: buildings before the ground.
        for ground in [false, true] {
            pass.set_pipeline(self.surface(ground));
            for (id, slot) in &shown {
                let tile = &self.tiles[id];
                let range = if ground { tile.ground..tile.end } else { 0..tile.ground };
                if range.is_empty() { continue; }
                pass.set_bind_group(2, &self.slot_group, &[*slot]);
                pass.set_vertex_buffer(0, tile.vertices.slice(..));
                pass.set_index_buffer(tile.indices.slice(..), IndexFormat::Uint32);
                stats.draw(&mut pass, range, 0..1);
            }
            if !ground { self.batches(&mut pass, &batches, &mut stats, [&self.pipelines.solid, &self.pipelines.holed]); }
        }
        pass.set_pipeline(&self.pipelines.sky);
        pass.draw(0..3, 0..1);
        stats.draws += 1;
        #[cfg(feature = "inspector")]
        self.overlays(&mut pass, &shown);
        drop(pass);
        self.stats = stats;
    }

    fn batches(&self, pass: &mut RenderPass, batches: &[(Part, Range<u32>)], stats: &mut Stats, pipelines: [&RenderPipeline; 2]) {
        if batches.is_empty() { return; }
        pass.set_vertex_buffer(0, self.models.0.slice(..));
        pass.set_vertex_buffer(1, self.copies.slice(..));
        pass.set_index_buffer(self.models.1.slice(..), IndexFormat::Uint32);
        for (holed, pipeline) in pipelines.into_iter().enumerate() {
            pass.set_pipeline(pipeline);
            for (part, copies) in batches {
                let first = part.first + if holed == 1 { part.solid } else { 0 };
                let count = if holed == 1 { part.holed } else { part.solid };
                if count > 0 { stats.draw(pass, first..first + count, copies.clone()); }
            }
        }
    }

    #[cfg(not(feature = "inspector"))]
    fn surface(&self, ground: bool) -> &RenderPipeline {
        if ground { &self.pipelines.ground } else { &self.pipelines.built }
    }

    #[cfg(feature = "inspector")]
    fn surface(&self, ground: bool) -> &RenderPipeline {
        match (self.debug, ground) {
            (Debug::Off, true) => &self.pipelines.ground,
            (Debug::Off, false) => &self.pipelines.built,
            _ => &self.pipelines.debug,
        }
    }

    fn debug_mode(&self) -> f32 {
        #[cfg(feature = "inspector")]
        return self.debug as u32 as f32;
        #[cfg(not(feature = "inspector"))]
        0.
    }

    #[cfg(feature = "inspector")]
    fn write_lines(&mut self, view: &View) {
        #[repr(C)]
        #[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
        struct Line { a: [f32; 3], b: [f32; 3], width: f32, rgba: [u8; 4] }
        let lines: Vec<Line> = self.lines.0.iter().map(|s| {
            let [a, b] = s.ends.map(|p| view.pose.relative(p).to_array());
            Line { a, b, width: s.width, rgba: s.rgba }
        }).collect();
        let bytes: &[u8] = bytemuck::cast_slice(&lines);
        if bytes.len() as u64 > self.lines.1.size() {
            self.lines.1 = filled(&self.device, &self.queue, "lines", bytes, BufferUsages::VERTEX);
        } else if !bytes.is_empty() {
            self.queue.write_buffer(&self.lines.1, 0, bytes);
        }
    }

    #[cfg(feature = "inspector")]
    fn overlays(&self, pass: &mut RenderPass, shown: &[(TileId, u32)]) {
        if self.wireframe {
            pass.set_pipeline(&self.pipelines.wire);
            for (id, slot) in shown {
                let tile = &self.tiles[id];
                pass.set_bind_group(2, &self.slot_group, &[*slot]);
                pass.set_vertex_buffer(0, tile.vertices.slice(..));
                pass.set_index_buffer(tile.edges.0.slice(..), IndexFormat::Uint32);
                pass.draw_indexed(0..tile.edges.1, 0, 0..1);
            }
        }
        if !self.lines.0.is_empty() {
            pass.set_pipeline(&self.pipelines.line);
            pass.set_vertex_buffer(0, self.lines.1.slice(..));
            pass.draw(0..4, 0..self.lines.0.len() as u32);
        }
    }
}

impl Stats {
    fn draw(&mut self, pass: &mut RenderPass, indices: Range<u32>, copies: Range<u32>) {
        self.draws += 1;
        self.triangles += indices.len() as u64 / 3 * copies.len() as u64;
        pass.draw_indexed(indices, 0, copies);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Validates every shader, layout and call without a GPU.
    #[test]
    fn draws_on_a_device_of_webgl2s_limits() {
        let mut desc = InstanceDescriptor::new_without_display_handle();
        desc.backends = Backends::NOOP;
        desc.backend_options.noop.enable = true;
        let adapter = pollster::block_on(wgpu::Instance::new(desc).request_adapter(&Default::default())).unwrap();
        let (device, queue) = pollster::block_on(adapter.request_device(&DeviceDescriptor {
            required_limits: crate::limits(adapter.limits()), ..Default::default()
        })).unwrap();
        for samples in [1, 4] {
            let mut r = MapRenderer::new(&device, &queue, TextureFormat::Rgba8Unorm, samples);
            #[cfg(feature = "inspector")]
            {
                r.wireframe = true;
                r.set_lines(vec![Segment { ends: [DVec3::X * 6.4e6, DVec3::Y * 6.4e6], rgba: [255; 4], width: 3. }]);
            }
            r.warm();
            assert_eq!(r.stats().gpu_bytes, 0);
            assert!(r.stats().draws > 20 && r.stats().shadows == 2, "{:?}", r.stats());
            r.quality = Quality::LOW;
            r.warm();
            assert_eq!(r.stats().shadows, 0);
        }
    }
}
