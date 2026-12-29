use crate::batch::{Copies, Instance, Lists, Scale, Site};
use crate::grass::{self, Plot, Root};
use crate::host::{Depth, Host, HostViews, Stripe, Uniform};
use crate::lamps::{Lamps, Light as Lamp, Reach};
use crate::light::Light;
use crate::models::{Library, Part, LODS, MODELS};
use crate::pack::Packed;
use crate::pipelines::{Pipelines, DEPTH, REFLECTION};
use crate::Post;
use crate::shadow::{strength, Cascade, CASCADES, COVER};
use crate::texture::{Pictures, Ready, Textures};
use crate::trim::{Fronts, Slab, Slabs, ROW};
use crate::view::{Frustum, Pose, View};
use crate::sectors::{self, Sector};
use crate::water::{self, Patch, Reflection};
use glam::{DVec3, Mat4, Vec2, Vec3};
use map_format::geo::{self, TileId};
use map_format::mesh::{self, Triangles};
use map_format::proto::{Material, Run};
use map_format::{LEVELS, RENDER_EXTENT};
use std::cell::Cell;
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
    /// Smaller shadows and coarser models, as on slower dashboards.
    pub const BALANCED: Self = Self { shadows: 1024, ..Self::LOW };
    pub const LOW: Self = Self { shadows: 0, models: 0.55 };

    fn closeups(self) -> bool {
        self.shadows > 0 && self.models >= Self::HIGH.models
    }
}

/// Of the last frame, but for the bytes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stats {
    pub draws: u32,
    pub triangles: u64,
    pub instances: u32,
    pub tiles: u32,
    /// Squares of shadows, the sky's among them, drawn anew.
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

/// Boxes on the GPU.
struct Trim {
    buffer: Buffer,
    origin: Vec3,
    step: f32,
    /// Those with five sides, and all with the bars of railings.
    solid: u32,
    all: u32,
}

struct GpuFronts {
    walls: Fronts,
    pose: Pose,
    designs: BindGroup,
    crown: Option<Trim>,
    /// By block, of those the viewer is near: how close, and its boxes.
    near: Vec<Option<(bool, [Vec<Slab>; 2])>>,
    /// All of them.
    close: Option<Trim>,
}

struct GpuTile {
    vertices: Buffer,
    indices: Buffer,
    /// Facades, other solids, ground and translucent surfaces, in order.
    built: u32,
    ground: u32,
    opaque: u32,
    end: u32,
    base: f64,
    /// The corners of its bounds, Earth-centred.
    hull: [DVec3; 8],
    pose: Pose,
    sectors: Vec<Sector>,
    water: Vec<Patch>,
    grass: Vec<Plot>,
    copies: Option<Copies>,
    fronts: Option<GpuFronts>,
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
    cover: Mat4,
    mirror: Mat4,
    contact: Mat4,
    disk: [f32; 4],
    canopy: [f32; 4],
    light: [[f32; 4]; 6],
    lamps: [[f32; 4]; 4],
    host: Uniform,
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct TileUniform {
    corner: [[f32; 4]; 4],
    up: [[f32; 4]; 4],
    look: [f32; 4],
    base: [i32; 4],
}

/// Of boxes, in a slot like a tile's.
#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct TrimUniform {
    place: Mat4,
    step: [f32; 4],
}

/// Boxes to draw: which tile's, whether with those close to the viewer besides
/// its roofs', and where their uniform is.
type Shown = (TileId, bool, u32);

/// What a pass draws: tiles with the place of their uniform, models, boxes.
#[derive(Default)]
struct Draws {
    /// Tile, dynamic uniform offset and the sectors outside the pass.
    tiles: Vec<(TileId, u32, u64)>,
    batches: Vec<(Part, Range<u32>)>,
    trims: Vec<Shown>,
    lenses: u32,
    /// The place of the uniform of the host's.
    stripes: Option<u32>,
}

/// Which sixteenths of each tile finer ones are drawn in place of, a bit for each.
fn hidden(tiles: &[TileId]) -> HashMap<TileId, u16> {
    let mut out = HashMap::new();
    for id in tiles {
        for z in LEVELS.into_iter().filter(|z| *z < id.z) {
            *out.entry(id.ancestor(z)).or_default() |= id.ancestor(z + 2).slot();
        }
    }
    out
}

struct Pass {
    uniform: Buffer,
    group: BindGroup,
    foliage: BindGroup,
}

/// Uniforms start at multiples of this on every device.
const SLOT: u64 = 256;
/// Texels along the square of the sky: its softness is wanted.
const SKYWARD: u32 = 512;
/// Detail in the shade within a few metres of the road.
const CONTACT: u32 = 640;
const BOUNCE: u32 = SKYWARD / 8;
const MIRROR_PASS: usize = 2 + CASCADES;
const CONTACT_PASS: usize = MIRROR_PASS + 1;
/// Metres from which roofs have edges, walls their trims and railings bars,
/// for [`Quality::models`] 1.
const CROWNS: f32 = 320.;
const TRIMS: f32 = 75.;
const BARS: f32 = 45.;
/// Blocks of walls decorated in one frame.
const AT_ONCE: usize = 4;
/// Bytes uploaded at once.
const PART: usize = 256 << 10;
/// Metres the viewer may go before the ground's textures get a new origin.
const LEASH: f64 = 7_000.;

pub struct MapRenderer {
    device: Device,
    queue: Queue,
    format: TextureFormat,
    samples: u32,
    depth: Depth,
    /// Who draws into the same picture.
    pub host: Option<Host>,
    pub quality: Quality,
    /// Set it before a frame. The picture needs no pass after this one.
    pub light: Light,
    /// Where the light came from when shadows were drawn.
    lit: Vec3,
    pipelines: Pipelines,
    textures: Textures,
    samplers: [Sampler; 2],
    /// The host's shadows, and what its car saw.
    cast: TextureView,
    seen: TextureView,
    lamps: Lamps,
    lenses: Buffer,
    post: Option<Post>,
    lawn: Buffer,
    tufts: u32,
    planted: Option<DVec3>,
    tiles: HashMap<TileId, GpuTile>,
    /// Being uploaded: vertices, indices and the bytes written.
    coming: Option<(TileId, [Buffer; 2], usize)>,
    /// The view's, the cascades, the sky's square, the reflection and contact shadows.
    passes: [Pass; CONTACT_PASS + 1],
    slots: Buffer,
    slot_group: BindGroup,
    models: (Buffer, Buffer, Vec<[Part; LODS]>),
    copies: Buffer,
    lists: Lists,
    cube: [Buffer; 2],
    shadow: Shadow,
    cascades: [Option<Cascade>; CASCADES + 1],
    /// The host's, and where they lie.
    stripes: Option<(Pose, Trim)>,
    /// What the picture shows that is being made.
    main: Draws,
    /// Tiles came or went since the shadows were drawn.
    stale: bool,
    /// Those of the last picture.
    drawn: Vec<TileId>,
    anchor: Option<Pose>,
    stats: Cell<Stats>,
    /// Nothing more to make for this view.
    settled: bool,
    /// How much brighter the picture is than in the open, and where.
    exposure: (f32, Option<DVec3>),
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

/// WebGL has sixteen texture units for the *whole* pipeline, including
/// vertex lookups and unused bindings. Tile surfaces and instanced models
/// never need each other's materials. They share slots 3 and 4.
fn frame_groups(device: &Device, layout: &BindGroupLayout, uniform: &Buffer, textures: &Textures, [tiled, clamped]: &[Sampler; 2], [lamps, seen]: [&TextureView; 2]) -> (BindGroup, BindGroup) {
    let [noise, leaf, bark, grain, room, turf, sky, relief, shops] = textures.views.as_slice() else { unreachable!() };
    let bind = |label, a, b| {
        let mut entries = vec![
            BindGroupEntry { binding: 0, resource: uniform.as_entire_binding() },
            BindGroupEntry { binding: 1, resource: BindingResource::Sampler(tiled) },
            BindGroupEntry { binding: 8, resource: BindingResource::Sampler(clamped) },
        ];
        let views = [noise, a, b, turf, sky, relief].into_iter().zip(2..).chain([lamps, seen, shops].into_iter().zip(9..));
        entries.extend(views.map(|(v, binding)| BindGroupEntry { binding, resource: BindingResource::TextureView(v) }));
        device.create_bind_group(&BindGroupDescriptor { label: Some(label), layout, entries: &entries })
    };
    (bind("frame", grain, room), bind("foliage", leaf, bark))
}

struct Shadow {
    atlas: TextureView,
    /// Colour and depth as seen from above and in the water.
    cover: [TextureView; 2],
    water: [TextureView; 2],
    reflected: Option<Reflection>,
    light: Light,
    detail: TextureView,
    bounce: TextureView,
    contact: TextureView,
    sources: BindGroup,
    nearby: Option<View>,
    sun: BindGroup,
    group: BindGroup,
    side: u32,
    closeups: bool,
    bytes: u64,
}

impl Shadow {
    fn contacts(&mut self, view: &View, shadowed: bool) -> (bool, Mat4, [f32; 4]) {
        // The sun and sky look down. Neither sees under a sill, a ledge or
        // a balcony. Keep the depth of nearby solid surfaces seen from the
        // street, in a slightly wider field than the picture.
        let close = shadowed && self.closeups && view.above < 60.;
        let refresh = close && self.nearby.is_none_or(|v| !v.serves(view));
        if refresh { self.nearby = Some(*view); }
        if let Some(v) = self.nearby.filter(|_| close) {
            const FIT: f32 = 0.90;
            let clip = Mat4::from_scale(Vec3::new(FIT, FIT, 1.)) * v.depth_clip() * view.pose.to(&v.pose);
            let size = v.size.map(|d| FIT * v.focal() / d as f32);
            (refresh, clip, [size[0], size[1], v.near(), 1. / CONTACT as f32])
        } else { (false, Mat4::ZERO, [0.; 4]) }
    }

    fn new(device: &Device, pipelines: &Pipelines, quality: Quality, cast: &TextureView) -> Self {
        let closeups = quality.closeups();
        let side = quality.shadows.min(device.limits().max_texture_dimension_2d / CASCADES as u32);
        let mut bytes = 0;
        let mut picture = |label, size: [u32; 2], format| {
            let [width, height] = if side > 0 { size } else { [1; 2] };
            bytes += u64::from(width) * u64::from(height) * 4;
            device.create_texture(&TextureDescriptor {
                label: Some(label), size: Extent3d { width, height, depth_or_array_layers: 1 },
                mip_level_count: 1, sample_count: 1, dimension: TextureDimension::D2, format,
                usage: TextureUsages::RENDER_ATTACHMENT | TextureUsages::TEXTURE_BINDING, view_formats: &[], texture_binding_view_dimension: None,
            }).create_view(&Default::default())
        };
        let atlas = picture("shadows", [side * CASCADES as u32, side], DEPTH);
        let cover = [REFLECTION, DEPTH].map(|f| picture("overhead", [SKYWARD; 2], f));
        let full = |size| if closeups { size } else { [1; 2] };
        let water = [REFLECTION, DEPTH].map(|f| picture("reflection", full(water::SIZE), f));
        let detail = picture("contact", full([CONTACT; 2]), DEPTH);
        let bounce = picture("bounced light", [BOUNCE; 2], REFLECTION);
        let contact = picture("contact shade", full([CONTACT; 2]), TextureFormat::Rgba8Unorm);
        let sources = device.create_bind_group(&BindGroupDescriptor {
            label: Some("filter inputs"), layout: &pipelines.sources, entries: &[
                BindGroupEntry { binding: 0, resource: BindingResource::TextureView(&detail) },
                BindGroupEntry { binding: 1, resource: BindingResource::TextureView(&cover[0]) },
            ],
        });
        let sampler = device.create_sampler(&SamplerDescriptor {
            label: Some("shadows"), mag_filter: FilterMode::Linear, min_filter: FilterMode::Linear, compare: Some(CompareFunction::LessEqual), ..Default::default()
        });
        let entries = [
            BindGroupEntry { binding: 0, resource: BindingResource::TextureView(&atlas) },
            BindGroupEntry { binding: 1, resource: BindingResource::Sampler(&sampler) },
            BindGroupEntry { binding: 2, resource: BindingResource::TextureView(&cover[1]) },
            BindGroupEntry { binding: 3, resource: BindingResource::TextureView(cast) },
            BindGroupEntry { binding: 4, resource: BindingResource::TextureView(&water[0]) },
            BindGroupEntry { binding: 5, resource: BindingResource::TextureView(&bounce) },
            BindGroupEntry { binding: 6, resource: BindingResource::TextureView(&contact) },
        ];
        let sun = device.create_bind_group(&BindGroupDescriptor { label: Some("sun"), layout: &pipelines.sun, entries: &entries[..2] });
        let group = device.create_bind_group(&BindGroupDescriptor { label: Some("shadows"), layout: &pipelines.shadow, entries: &entries });
        Self { atlas, cover, water, reflected: None, light: Light::DAY, detail, bounce, contact, sources, nearby: None, sun, group, side, closeups, bytes }
    }
}

/// The five sides of a box that show, the two ends last.
fn cube() -> (Vec<[[i8; 4]; 2]>, Vec<u16>) {
    let faces = [([0, 0, 1], [1, 0, 0]), ([-1, 0, 0], [0, 0, 1]), ([1, 0, 0], [0, 0, -1]), ([0, 1, 0], [1, 0, 0]), ([0, -1, 0], [1, 0, 0])];
    let mut out = (vec![], vec![]);
    for (n, u) in faces.map(|(n, u)| (Vec3::from(n.map(|v: i8| f32::from(v))), Vec3::from(u.map(|v: i8| f32::from(v))))) {
        let v = n.cross(u);
        let first = out.0.len() as u16;
        out.0.extend([n - u - v, n + u - v, n + u + v, n - u + v].map(|p| [p, n].map(|p| (p * 127.).extend(0.).to_array().map(|v| v as i8))));
        out.1.extend([0, 1, 2, 0, 2, 3].map(|i| first + i));
    }
    out
}

impl Trim {
    /// About the place and in the steps of `like`.
    fn new(device: &Device, queue: &Queue, like: &Slabs, solid: &[Slab], bars: &[Slab]) -> Option<Self> {
        let bytes: Vec<u8> = [solid, bars].into_iter().flat_map(|s| bytemuck::cast_slice(s).iter().copied()).collect();
        (!bytes.is_empty()).then(|| Self {
            buffer: filled(device, queue, "trims", &bytes, BufferUsages::VERTEX), origin: like.origin, step: like.step, solid: solid.len() as u32, all: (solid.len() + bars.len()) as u32,
        })
    }

    fn uniform(&self, from: &Pose, to: &Pose) -> TrimUniform {
        TrimUniform { place: from.to(to) * Mat4::from_translation(self.origin), step: [self.step, 0., 0., 0.] }
    }
}

impl GpuFronts {
    fn new(device: &Device, queue: &Queue, layout: &BindGroupLayout, walls: &Fronts, pose: Pose, near: bool) -> Self {
        let size = Extent3d { width: ROW as u32, height: (walls.texels.len() / ROW) as u32, depth_or_array_layers: 1 };
        let texture = device.create_texture(&TextureDescriptor {
            label: Some("designs"), size, mip_level_count: 1, sample_count: 1, dimension: TextureDimension::D2, format: TextureFormat::Rgba32Float,
            usage: TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_DST, view_formats: &[], texture_binding_view_dimension: None,
        });
        queue.write_texture(texture.as_image_copy(), bytemuck::cast_slice(&walls.texels), TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(size.width * 16), rows_per_image: None }, size);
        let designs = device.create_bind_group(&BindGroupDescriptor {
            label: Some("designs"), layout, entries: &[BindGroupEntry { binding: 0, resource: BindingResource::TextureView(&texture.create_view(&Default::default())) }],
        });
        Self { pose, designs, crown: Trim::new(device, queue, &walls.crown, &walls.crown.all, &[]), near: vec![None; if near { walls.blocks.len() } else { 0 }], close: None, walls: walls.kept(near) }
    }

    /// Makes what the viewer comes near to, `count` blocks at most, and drops
    /// what lies well behind.
    fn follow(&mut self, device: &Device, queue: &Queue, eye: Vec3, [reach, bars]: [f32; 2], count: &mut usize) {
        if self.close.is_none() && self.walls.centre.distance(eye) - self.walls.radius > reach { return; }
        let mut changed = false;
        for (b, near) in self.walls.blocks.iter().zip(&mut self.near) {
            let away = b.centre.distance(eye) - b.radius;
            if away > reach * 1.3 { changed |= near.take().is_some(); }
            if away < reach && near.is_none() && *count > 0 {
                *near = Some((away < bars, self.walls.decorate(b)));
                *count -= 1;
                changed = true;
            }
            if let Some((close, _)) = near {
                let now = away < if *close { bars * 1.3 } else { bars };
                changed |= now != *close;
                *close = now;
            }
        }
        if !changed { return; }
        // One buffer for the tile, and so one draw.
        let solid: Vec<Slab> = self.near.iter().flatten().flat_map(|n| &n.1[0]).copied().collect();
        let bars: Vec<Slab> = self.near.iter().flatten().filter(|n| n.0).flat_map(|n| &n.1[1]).copied().collect();
        self.close = Trim::new(device, queue, &self.walls.crown, &solid, &bars);
    }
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

    fn nearby(&self, eye: &Pose) -> bool {
        let p = self.hull.map(|v| eye.relative(v));
        let lo = p.into_iter().reduce(Vec3::min).unwrap();
        let hi = p.into_iter().reduce(Vec3::max).unwrap();
        Vec3::ZERO.clamp(lo, hi).length() <= 65.
    }

    /// Without the `hidden` sixteenths. `level` is the shared height in metres.
    fn uniform(&self, id: TileId, hidden: u16, pose: &Pose, level: f64) -> TileUniform {
        let corners = id.corners().map(|(p, up)| (pose.relative(p + up * level), pose.direction(up)));
        TileUniform {
            corner: corners.map(|c| c.0.extend(1.).to_array()),
            up: corners.map(|c| c.1.extend(0.).to_array()),
            look: [f32::from(id.z), (id.x.wrapping_mul(7) ^ id.y.wrapping_mul(13)) as f32 % 8. / 8., 0., 0.],
            base: [((self.base - level) * 1000.).round() as i32, hidden.into(), 0, 0],
        }
    }
}

impl MapRenderer {
    /// `samples` is 1 or 4. The device needs [`crate::limits`].
    pub fn new(device: &Device, queue: &Queue, format: TextureFormat, samples: u32, pictures: &Pictures) -> Self {
        let mut renderer = Self::within(device, queue, format, samples, Depth::Reversed, pictures.iter().enumerate().map(|(i, p)| Ready::new(i, p)));
        // Hosts draw their own scene into the pass and finish it themselves.
        renderer.post = Some(Post::new(device, format));
        renderer
    }

    /// For [`Self::draw`] in a pass whose depth grows like this.
    pub fn within(device: &Device, queue: &Queue, format: TextureFormat, samples: u32, depth: Depth, pictures: impl Iterator<Item = Ready>) -> Self {
        let pipelines = Pipelines::new(device, format, samples, depth);
        let textures = Textures::new(device, queue, pictures);
        let tiled = device.create_sampler(&SamplerDescriptor {
            label: Some("tiled"),
            address_mode_u: AddressMode::Repeat, address_mode_v: AddressMode::Repeat,
            mag_filter: FilterMode::Linear, min_filter: FilterMode::Linear, mipmap_filter: MipmapFilterMode::Linear,
            // wgpu lowers it to what the device can.
            anisotropy_clamp: 8,
            ..Default::default()
        });
        let clamped = device.create_sampler(&SamplerDescriptor { label: Some("clamped"), mag_filter: FilterMode::Linear, min_filter: FilterMode::Linear, ..Default::default() });
        let samplers = [tiled, clamped];
        let nothing = |label, format| device.create_texture(&TextureDescriptor {
            label: Some(label), size: Extent3d { width: 1, height: 1, depth_or_array_layers: 1 }, mip_level_count: 1, sample_count: 1,
            dimension: TextureDimension::D2, format, usage: TextureUsages::TEXTURE_BINDING | TextureUsages::RENDER_ATTACHMENT, view_formats: &[], texture_binding_view_dimension: None,
        }).create_view(&Default::default());
        let (cast, seen) = (nothing("no shadows", DEPTH), nothing("nothing", TextureFormat::Rgba8Unorm));
        let lamps = Lamps::new(device);
        let passes = ["view", "near shadows", "far shadows", "sky", "reflection", "contact"].map(|label| {
            let uniform = device.create_buffer(&BufferDescriptor {
                label: Some(label), size: size_of::<Frame>() as u64, usage: BufferUsages::UNIFORM | BufferUsages::COPY_DST, mapped_at_creation: false,
            });
            let (group, foliage) = frame_groups(device, &pipelines.frame, &uniform, &textures, &samplers, [&lamps.view, &seen]);
            Pass { uniform, group, foliage }
        });
        let library = Library::new();
        let cube = cube();
        let (slots, slot_group) = slots(device, &pipelines.tile, 128);
        let quality = Quality::HIGH;
        Self {
            models: (
                filled(device, queue, "model vertices", bytemuck::cast_slice(&library.vertices), BufferUsages::VERTEX),
                filled(device, queue, "model indices", bytemuck::cast_slice(&library.indices), BufferUsages::INDEX),
                library.parts,
            ),
            lawn: device.create_buffer(&BufferDescriptor {
                label: Some("grass"), size: (size_of::<Root>() * grass::LIMIT) as u64,
                usage: BufferUsages::VERTEX | BufferUsages::COPY_DST, mapped_at_creation: false,
            }),
            tufts: 0, planted: None,
            lenses: filled(device, queue, "lamp lenses", &[0; 16 * crate::lamps::LENSES], BufferUsages::VERTEX),
            copies: filled(device, queue, "copies", &[0; 20 * 256], BufferUsages::VERTEX),
            cube: [
                filled(device, queue, "cube", bytemuck::cast_slice(&cube.0), BufferUsages::VERTEX), filled(device, queue, "cube sides", bytemuck::cast_slice(&cube.1), BufferUsages::INDEX),
            ],
            shadow: Shadow::new(device, &pipelines, quality, &cast),
            textures, samplers, cast, seen, lamps, post: None, stripes: None, main: Draws::default(),
            #[cfg(feature = "inspector")]
            debug: Debug::Off,
            #[cfg(feature = "inspector")]
            wireframe: false,
            #[cfg(feature = "inspector")]
            lines: (vec![], filled(device, queue, "lines", &[0; 32], BufferUsages::VERTEX)),
            device: device.clone(), queue: queue.clone(), format, samples, depth, host: None, quality, light: Light::DAY, lit: Vec3::ZERO, pipelines, tiles: HashMap::new(), coming: None, passes, slots, slot_group,
            lists: Lists::default(), cascades: [None; CASCADES + 1], stale: true, drawn: vec![], anchor: None, stats: Cell::default(), settled: false, exposure: (1., None),
        }
    }

    /// The pictures, where they come later than the rest.
    pub fn dress(&mut self, pictures: impl Iterator<Item = Ready>) {
        self.textures = Textures::new(&self.device, &self.queue, pictures);
        self.stale = true;
        self.group();
    }

    fn group(&mut self) {
        for pass in &mut self.passes {
            (pass.group, pass.foliage) = frame_groups(&self.device, &self.pipelines.frame, &pass.uniform, &self.textures, &self.samplers, [&self.lamps.view, &self.seen]);
        }
    }

    /// The host's pictures, whenever they are others.
    pub fn show(&mut self, views: &HostViews) {
        self.seen = views.seen.clone();
        self.group();
        self.cast = views.cast.clone();
        self.shadow = Shadow::new(&self.device, &self.pipelines, self.quality, &self.cast);
        self.cascades = [None; CASCADES + 1];
    }

    /// Paints these from now on, about `pose`.
    pub fn stripe(&mut self, pose: Pose, stripes: &[Stripe]) {
        let like = Slabs { origin: Vec3::ZERO, step: Stripe::STEP, all: vec![] };
        let slabs: Vec<Slab> = stripes.iter().flat_map(Stripe::slabs).collect();
        self.stripes = Trim::new(&self.device, &self.queue, &like, &slabs, &[]).map(|t| (pose, t));
    }

    /// The sun's shadows in the last picture ([`Self::shadow_map`]): two squares side by side,
    /// how to get there from places relative to `to`, and a texel of each in metres.
    pub fn sunlight(&self, to: &Pose) -> Option<([Mat4; CASCADES], [f32; CASCADES])> {
        let [Some(near), Some(far), _] = self.cascades else { return None };
        let c = [near, far];
        Some((std::array::from_fn(|i| c[i].atlas(i, self.lit, to)), c.map(|c| 2. * c.radius / self.shadow.side as f32)))
    }

    /// The texture of [`Self::sunlight`]. Another one after a change of quality.
    pub fn shadow_map(&self) -> &TextureView {
        &self.shadow.atlas
    }

    /// How much brighter the last picture is for the narrow street it shows.
    pub fn exposure(&self) -> f32 {
        self.exposure.0
    }

    /// The street lamps' light, for what the host draws: its picture and how to
    /// get there from places relative to `to` (u, v). Each half is a square.
    pub fn lamplight(&self, to: &Pose) -> Option<[glam::Vec4; 2]> {
        if self.lamps.power(self.light.lamps) == [0., 0.] { return None; }
        let [u, v, _] = self.lamps.placement(to)?;
        Some([u, v])
    }

    /// Lamp power and whether the host's car is under the lower set of lamps.
    pub fn lamplight_level(&self, ground: &Pose) -> (f32, bool) {
        let bore = self.lamps.in_bore(ground);
        (self.lamps.power(self.light.lamps)[usize::from(bore)], bore)
    }

    /// Its picture: strength, height, and the way to the light (x, z).
    /// Upper half for streets, lower half for tunnels.
    pub fn lamplight_map(&self) -> &TextureView {
        &self.lamps.view
    }

    /// The lamps that shine nearby, relative to `to`.
    pub fn lit(&self, to: &Pose) -> impl Iterator<Item = Lamp> + '_ {
        self.lamps.lit(to).filter(|l| l.kind == crate::Kind::Tunnel || self.light.lamps > 0.)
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
        let fronts = tile.fronts.as_ref().map(|f| GpuFronts::new(&self.device, &self.queue, &self.pipelines.designs, f, Site::new(tile.id, tile.base).pose, tile.id.z == map_format::LEVELS[map_format::LEVELS.len() - 1]));
        let bytes = tile.bytes();
        let old = self.tiles.insert(tile.id, GpuTile {
            vertices, indices, built: tile.built, ground: tile.ground, opaque: tile.opaque, end: tile.indices.len() as u32 / 4, base: tile.base,
            pose: crate::batch::Site::new(tile.id, tile.base).pose,
            sectors: tile.sectors.clone(),
            hull: GpuTile::hull(tile.id, tile.base, if tile.vertices.is_empty() { [[0; 3]; 2] } else { tile.bounds }),
            water: tile.water.clone(), grass: tile.grass.clone(), copies: tile.copies.clone(), fronts, bytes,
            #[cfg(feature = "inspector")]
            edges,
        });
        self.count(|s| s.gpu_bytes = s.gpu_bytes + bytes - old.map_or(0, |t| t.bytes));
        (self.stale, self.lamps.stale) = (true, true);
        Some(bytes)
    }

    /// Also one that is only half there.
    pub fn free(&mut self, id: TileId) {
        self.coming.take_if(|c| c.0 == id);
        if let Some(tile) = self.tiles.remove(&id) {
            self.count(|s| s.gpu_bytes -= tile.bytes);
            (self.stale, self.lamps.stale) = (true, true);
        }
    }

    /// Tiles only. Targets, pictures, models and shadows take a fixed amount
    /// on top, and so do the trims of walls nearby.
    pub fn stats(&self) -> Stats {
        self.stats.get()
    }

    fn count(&self, change: impl FnOnce(&mut Stats)) {
        let mut stats = self.stats.get();
        change(&mut stats);
        self.stats.set(stats);
    }

    /// Bytes besides the tiles.
    pub fn fixed_bytes(&self, target: &Target) -> u64 {
        let trims: u64 = self.tiles.values().filter_map(|t| t.fronts.as_ref()).filter_map(|f| f.close.as_ref()).map(|n| n.buffer.size()).sum();
        target.bytes + self.post.as_ref().map_or(0, Post::bytes) + self.shadow.bytes + self.textures.bytes + self.lamps.bytes() + trims
            + self.models.0.size() + self.models.1.size() + self.copies.size() + self.slots.size() + self.lenses.size() + self.lawn.size()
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
            vertices: [[0, 0], [0, 20_000], [20_000, 0]].map(|[x, y]| mesh::Vertex { at: [x, y, i * 100], uv: [x / 20, y / 10] }).to_vec(),
            indices: vec![0, 1, 2],
            runs: vec![Run { vertices: 3, rgb: 0, ..Default::default() }],
        };
        let meshes = [Material::Asphalt, Material::Wall, Material::Facade, Material::Water, Material::Translucent, Material::Grass].map(|m| (m, triangle(m as i32)));
        let copy = |i: i32| mesh::Copy { at: [i * 900, 9000, 0], yaw: 0, height: 0, width: 0, crown: 0 };
        let copies: Vec<_> = MODELS.iter().map(|m| (*m, (0..9).map(copy).collect())).collect();
        let tile = Packed::new(id, 0, meshes.to_vec(), &copies);
        while self.upload(&tile).is_none() {}
        let (lat, lon) = id.at(0.07, 0.17);
        let view = View { pose: Pose::new(lat, lon, 4.), heading: 0., pitch: -0.2, fov: 1.2, size: [16, 16], above: 4. };
        let target = self.target(view.size);
        let canvas = self.device.create_texture(&TextureDescriptor {
            label: Some("warm"), size: Extent3d { width: 16, height: 16, depth_or_array_layers: 1 }, mip_level_count: 1, sample_count: 1,
            dimension: TextureDimension::D2, format: self.format, usage: TextureUsages::RENDER_ATTACHMENT, view_formats: &[], texture_binding_view_dimension: None,
        }).create_view(&Default::default());
        let mut encoder = self.device.create_command_encoder(&Default::default());
        self.prepare(&mut encoder, &view, &[id]);
        self.main.lenses = 1;
        self.picture(&mut encoder, &target, &canvas);
        self.queue.submit([encoder.finish()]);
        self.free(id);
        self.cascades = [None; CASCADES + 1];
        self.shadow.reflected = None;
        self.shadow.nearby = None;
        self.anchor = None;
    }

    /// Draws `tiles`, those of them that were uploaded, into `canvas`. Where
    /// one lies in another, the finer one is drawn. Give
    /// all tiles around the viewer: what is behind can throw shadows.
    pub fn render(&mut self, encoder: &mut CommandEncoder, target: &Target, canvas: &TextureView, view: &View, tiles: &[TileId]) {
        self.prepare(encoder, view, tiles);
        self.picture(encoder, target, canvas);
    }

    // A street light can be outside the camera's view and still appear
    // in the water. Share the positions and the buffer with the main pass.
    fn lenses(&self, view: &View, reflection: bool) -> [u32; 2] {
        let mut lenses = vec![];
        let point = |lamp: Lamp| {
            if !reflection && lamp.at.dot(view.forward()) <= 0.35 { return None; }
            let beam = match lamp.kind {
                crate::Kind::Lantern => 1.,
                crate::Kind::Tunnel => -1.,
                _ => 0.,
            };
            Some(lamp.at.extend(beam).to_array())
        };
        if self.light.lamps > 0. && self.quality.shadows > 0 {
            lenses.extend(self.lamps.distant(&view.pose).filter_map(point));
        }
        // In replay the host draws its own nearby glare, cars included.
        // Both views need the distant lights. The mirror needs both sets.
        let far = lenses.len();
        if self.host.is_none() || reflection {
            lenses.extend(self.lit(&view.pose).filter_map(point));
        }
        if !lenses.is_empty() { self.queue.write_buffer(&self.lenses, 0, bytemuck::cast_slice(&lenses)); }
        let all = lenses.len() as u32;
        [if self.host.is_none() { all } else { far as u32 }, all]
    }

    fn picture(&mut self, encoder: &mut CommandEncoder, target: &Target, canvas: &TextureView) {
        let finish = self.quality.closeups() && self.debug_mode() == 0.;
        if let Some(post) = &mut self.post {
            if finish { post.prepare(&self.device, &self.queue, target.size.into(), self.light.dark); }
            else { post.release(); }
        }
        let post = self.post.as_ref().filter(|_| finish);
        self.scene(encoder, target, post.map_or(canvas, Post::target));
        if let Some(post) = post {
            post.draw(encoder, canvas);
            self.count(|s| {
                s.draws += 6;
                s.triangles += 6;
            });
        }
    }

    fn scene(&self, encoder: &mut CommandEncoder, target: &Target, canvas: &TextureView) {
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
                view: &target.depth, depth_ops: Some(Operations { load: LoadOp::Clear(self.depth.far()), store: StoreOp::Discard }), stencil_ops: None,
            }),
            ..Default::default()
        });
        self.draw(&mut pass);
    }

    /// The first half of [`Self::render`]: shadows, and what to draw.
    pub fn prepare(&mut self, encoder: &mut CommandEncoder, view: &View, tiles: &[TileId]) {
        self.count(|s| *s = Stats { gpu_bytes: s.gpu_bytes, ..Default::default() });
        let tiles = self.visible(tiles);
        let hidden = hidden(&tiles);
        let hides = |id: &TileId| hidden.get(id).copied().unwrap_or(0);
        let anchor = match self.anchor {
            Some(a) if a.origin.distance(view.pose.origin) < LEASH => a,
            _ => {
                let (lat, lon, _) = geo::geographic(view.pose.origin);
                let (lat, lon) = TileId::containing(lat, lon, 12).at(0.5, 0.5);
                self.planted = None;
                *self.anchor.insert(Pose::new(lat, lon, 0.))
            }
        };
        let sun = self.light.toward.normalize_or(Vec3::Y);
        // Shadows that lag by less than this don't show.
        if self.lit.dot(sun) < 0.99996 { (self.lit, self.stale) = (sun, true); }
        self.plant(view, anchor, &tiles);
        let (middle, place) = self.approach(view, &tiles, &hidden);
        let [street, bore] = self.lamps.power(self.light.lamps);
        self.adapt(view, &tiles, sun);
        let side = self.quality.shadows.min(self.device.limits().max_texture_dimension_2d / CASCADES as u32);
        if self.shadow.side != side || self.shadow.closeups != self.quality.closeups() {
            self.shadow = Shadow::new(&self.device, &self.pipelines, self.quality, &self.cast);
            self.cascades = [None; CASCADES + 1];
        }
        // The two colour views can change even when the direction of the
        // shadows holds still, e.g. when the host turns the lamps on.
        if !self.shadow.light.same_colours(self.light) {
            self.shadow.light = self.light;
            self.cascades[COVER] = None;
            self.shadow.reflected = None;
        }
        // Where each square is lit from, and its texels.
        let light = |i: usize| if i == COVER { (Vec3::Y, SKYWARD) } else { (sun, side) };
        let mut redraw = [false; CASCADES + 1];
        for (i, redraw) in redraw.iter_mut().enumerate() {
            let (from, texels) = light(i);
            let want = if side > 0 { Cascade::new(view, i, &anchor, from, texels) } else { None };
            *redraw = want.is_some_and(|w| self.stale || !self.cascades[i].is_some_and(|c| c.serves(&w)));
            if *redraw || want.is_none() { self.cascades[i] = want; }
        }
        // Both squares of the sun share an atlas that is cleared as one.
        if redraw[..CASCADES].contains(&true) { redraw[..CASCADES].copy_from_slice(&std::array::from_fn::<_, CASCADES, _>(|i| self.cascades[i].is_some())); }
        if self.stale { self.shadow.reflected = None; self.shadow.nearby = None; }
        self.stale &= !redraw.contains(&true);

        let clip = self.host.map_or_else(|| view.clip(), |h| h.clip);
        let shadowed = self.cascades.iter().all(Option::is_some);
        // Water at a different height uses the sky. Reuse the picture while
        // the viewer turns, even though the reflections themselves move.
        let frustum = Frustum::new(clip);
        let water = if shadowed && self.shadow.closeups && view.above < 480. {
            tiles.iter().flat_map(|id| self.tiles[id].water.iter().filter_map(|patch| patch.visible(view, &frustum, hides(id))))
                .filter(|(area, _)| *area > 0.006).max_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, above)| above)
        } else { None };
        let reflection = water.map(|above| Reflection::new(view, above)).filter(|want| !self.shadow.reflected.is_some_and(|c| c.serves(want)));
        if reflection.is_some() { self.shadow.reflected = reflection; }
        let (refresh, contact, disk) = self.shadow.contacts(view, shadowed);
        let exposure = self.exposure.0 * self.light.exposure;
        let frame = Frame {
            clip,
            unclip: clip.inverse(),
            shadow: std::array::from_fn(|i| self.cascades[i].map_or(Mat4::ZERO, |c| c.atlas(i, sun, &view.pose))),
            ground: view.pose.to(&anchor),
            sun: sun.extend(if shadowed { strength(view.above) } else { 0. }).to_array(),
            facing: [0.; 4],
            texel: {
                let t = |i: usize| self.cascades[i].map_or(0., |c| 2. * c.radius / side as f32);
                [t(0), t(1), 1. / (side.max(1) * CASCADES as u32) as f32, self.cascades[1].map_or(1., |c| c.radius * 1.35).max(view.above * 1.6)]
            },
            cover: self.cascades[COVER].map_or(Mat4::ZERO, |c| c.atlas(COVER, Vec3::Y, &view.pose)),
            mirror: self.shadow.reflected.map_or(Mat4::ZERO, |c| c.directions(view)),
            contact, disk,
            canopy: self.cascades[COVER].map_or([0., 0., exposure, 0.], |c| [c.depth(), c.radius, exposure, -water.unwrap_or(0.)]),
            light: self.light.uniform(view.above, self.lamps.town(&place), self.lamps.wide()),
            lamps: self.lamps.placement(&view.pose).map_or([[0.; 4]; 4], |[u, v, up]| [u.to_array(), v.to_array(), up.to_array(), [middle.x, middle.z, bore, street]]),
            host: Uniform::new(self.host.as_ref(), self.depth),
            look: [view.above, if self.format.has_srgb_suffix() { 0. } else { 1. }, 1. / view.focal(), self.debug_mode()],
        };
        self.queue.write_buffer(&self.passes[0].uniform, 0, bytemuck::bytes_of(&frame));

        // Everything each pass draws, then one write each for tiles and copies.
        let mut uniforms: Vec<u8> = vec![];
        let mut copies: Vec<Instance> = vec![];
        let fine = self.quality.models;
        let mut plan = |this: &mut Self, pose: &Pose, clip: Mat4, scale: Scale, reach: Option<[f32; 2]>| {
            let frustum = Frustum::new(clip);
            let level = geo::geographic(pose.origin).2.round();
            let mut shown = vec![];
            let mut trims: Vec<Shown> = vec![];
            this.lists.clear();
            let mut slot = |bytes: &[u8]| {
                let at = uniforms.len() as u32;
                uniforms.extend_from_slice(bytes);
                uniforms.resize(uniforms.len().next_multiple_of(SLOT as usize), 0);
                at
            };
            for id in &tiles {
                let tile = &this.tiles[id];
                if let Some(c) = &tile.copies { this.lists.add(c, pose, &frustum, scale, hides(id)); }
                if tile.end == 0 || !frustum.hull(&tile.hull.map(|p| pose.relative(p))) { continue; }
                let skip = if tile.sectors.is_empty() { 0 } else {
                    let local = Frustum::new(clip * tile.pose.to(pose));
                    sectors::culled(&tile.sectors, &local, hides(id))
                };
                shown.push((*id, slot(bytemuck::bytes_of(&tile.uniform(*id, hides(id), pose, level))), skip));
                let (Some(f), Some(reach)) = (&tile.fronts, reach) else { continue };
                // How far the viewer is, also where a square looks from.
                let eye = f.pose.relative(view.pose.origin);
                let to = f.pose.to(pose);
                let seen = |reach: f32| reach > 0. && f.walls.centre.distance(eye) - f.walls.radius < reach && frustum.sphere(to.transform_point3(f.walls.centre), f.walls.radius);
                if !seen(reach[0]) { continue; }
                if let Some(c) = f.crown.as_ref().or(f.close.as_ref()) { trims.push((*id, f.close.is_some() && seen(reach[1]), slot(bytemuck::bytes_of(&c.uniform(&f.pose, pose))))); }
            }
            let mut batches = vec![];
            for (model, lods) in this.lists.lists.iter().enumerate() {
                for (lod, list) in lods.iter().enumerate().filter(|l| !l.1.is_empty()) {
                    batches.push((this.models.2[model][lod], copies.len() as u32..(copies.len() + list.len()) as u32));
                    copies.extend_from_slice(list);
                }
            }
            Draws { tiles: shown, batches, trims, lenses: 0, stripes: None }
        };
        let mut main = plan(self, &view.pose, clip, Scale::Eye(view.focal() * fine), Some([CROWNS, TRIMS].map(|m| m * fine)));
        let reflect_lamps = reflection.is_some() && self.light.lamps > 0.;
        let [direct, lenses] = self.lenses(view, reflect_lamps);
        main.lenses = direct;
        let reflected = reflection.map(|camera| {
            let mut frame = frame;
            frame.clip = camera.clip();
            self.queue.write_buffer(&self.passes[MIRROR_PASS].uniform, 0, bytemuck::bytes_of(&frame));
            let mut draw = plan(self, &view.pose, frame.clip, Scale::Eye(96. * fine), None);
            if reflect_lamps { draw.lenses = lenses; }
            draw
        });
        let overhead = self.cascades[COVER].filter(|_| redraw[COVER]).map(|c| {
            let mut frame = frame;
            frame.clip = c.light(Vec3::Y) * view.pose.to(&c.pose);
            frame.facing = Vec3::Y.extend(1.).to_array();
            self.queue.write_buffer(&self.passes[1 + COVER].uniform, 0, bytemuck::bytes_of(&frame));
            plan(self, &view.pose, frame.clip, Scale::Flat(SKYWARD as f32 * 0.8 / c.radius), None)
        });
        let mut casts = vec![];
        for (i, c) in self.cascades.into_iter().take(CASCADES).enumerate() {
            let Some(c) = c.filter(|_| redraw[i]) else { continue };
            let light = c.light(sun);
            let mut frame = frame;
            (frame.clip, frame.ground, frame.facing) = (light, c.pose.to(&anchor), sun.extend(1.).to_array());
            frame.host.seen_from(&c.pose.to(&view.pose));
            self.queue.write_buffer(&self.passes[1 + i].uniform, 0, bytemuck::bytes_of(&frame));
            // Trims only throw shadows sharp enough to see.
            let reach = [[CROWNS, TRIMS * fine], [CROWNS, 0.]][i];
            casts.push((i, plan(self, &c.pose, light, Scale::Flat(side as f32 * 0.3 / c.radius), Some(reach))));
        }
        main.stripes = self.stripes.as_ref().map(|(pose, trim)| {
            let at = uniforms.len() as u32;
            uniforms.extend_from_slice(bytemuck::bytes_of(&trim.uniform(pose, &view.pose)));
            uniforms.resize(uniforms.len().next_multiple_of(SLOT as usize), 0);
            at
        });
        if uniforms.len() as u64 > self.slots.size() {
            (self.slots, self.slot_group) = slots(&self.device, &self.pipelines.tile, (uniforms.len() as u64 / SLOT).next_power_of_two());
        }
        if !uniforms.is_empty() { self.queue.write_buffer(&self.slots, 0, &uniforms); }
        let bytes: &[u8] = bytemuck::cast_slice(&copies);
        if bytes.len() as u64 > self.copies.size() {
            self.copies = filled(&self.device, &self.queue, "copies", &vec![0; bytes.len() * 3 / 2 / 4 * 4], BufferUsages::VERTEX);
        }
        if !bytes.is_empty() { self.queue.write_buffer(&self.copies, 0, bytes); }

        let mut stats = self.stats.get();
        if !casts.is_empty() {
            let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
                label: Some("shadows"),
                depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                    view: &self.shadow.atlas, depth_ops: Some(Operations { load: LoadOp::Clear(1.), store: StoreOp::Store }), stencil_ops: None,
                }),
                ..Default::default()
            });
            for (i, draws) in &casts {
                stats.shadows += 1;
                let left = *i as u32 * side;
                pass.set_viewport(left as f32, 0., side as f32, side as f32, 0., 1.);
                pass.set_scissor_rect(left, 0, side, side);
                pass.set_bind_group(0, &self.passes[1 + i].group, &[]);
                self.depth(&mut pass, draws, &mut stats, None);
                self.batches(&mut pass, &self.passes[1 + i], &draws.batches, &mut stats, [&self.pipelines.solid_shadow, &self.pipelines.holed_shadow]);
            }
        }

        if refresh {
            let packet = &self.passes[CONTACT_PASS];
            let mut frame = frame;
            frame.clip = frame.contact;
            self.queue.write_buffer(&packet.uniform, 0, bytemuck::bytes_of(&frame));
            let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
                label: Some("contact"),
                depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                    view: &self.shadow.detail, depth_ops: Some(Operations { load: LoadOp::Clear(1.), store: StoreOp::Store }), stencil_ops: None,
                }),
                ..Default::default()
            });
            pass.set_bind_group(0, &packet.group, &[]);
            self.depth(&mut pass, &main, &mut stats, Some(&view.pose));
        }
        self.indirect(encoder, &mut stats, overhead, reflected, refresh);
        stats.tiles = main.tiles.len() as u32;
        stats.instances = main.batches.iter().map(|b| b.1.len() as u32).sum();
        self.stats.set(stats);
        self.main = main;
        #[cfg(feature = "inspector")]
        self.write_lines(view);
    }

    /// From the sun for shadows, or the eye for ambient occlusion.
    /// Only the nearby solid geometry matters in the latter case.
    fn depth(&self, pass: &mut RenderPass, draws: &Draws, stats: &mut Stats, eye: Option<&Pose>) {
        let pipelines = &self.pipelines;
        pass.set_pipeline(if eye.is_some() { &pipelines.tile_depth } else { &pipelines.tile_shadow });
        for (id, slot, culled) in &draws.tiles {
            let tile = &self.tiles[id];
            if eye.is_some_and(|p| id.z < LEVELS[2] || !tile.nearby(p)) { continue; }
            pass.set_bind_group(2, &self.slot_group, &[*slot]);
            pass.set_vertex_buffer(0, tile.vertices.slice(..));
            pass.set_index_buffer(tile.indices.slice(..), IndexFormat::Uint32);
            sectors::ranges(&tile.sectors, *culled, 0..tile.opaque, |r| stats.draw(pass, r, 0..1));
        }
        let trims = draws.trims.iter().filter(|(_, close, _)| eye.is_none() || *close);
        self.trims(pass, trims, stats, if eye.is_some() { &pipelines.trim_depth } else { &pipelines.trim_shadow }, false);
    }

    fn indirect(&self, encoder: &mut CommandEncoder, stats: &mut Stats, overhead: Option<Draws>, reflected: Option<Draws>, refresh: bool) {
        // Shared coarse material passes, both lit by the atlas above.
        let bounce = overhead.is_some();
        if bounce { stats.shadows += 1; }
        for (name, index, target, draws, store) in [
            ("overhead", 1 + COVER, &self.shadow.cover, overhead, StoreOp::Store),
            ("water reflection", MIRROR_PASS, &self.shadow.water, reflected, StoreOp::Discard),
        ] {
            let Some(Draws { tiles: shown, batches, lenses, .. }) = draws else { continue };
            let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
                label: Some(name),
                color_attachments: &[Some(RenderPassColorAttachment {
                    view: &target[0], depth_slice: None, resolve_target: None,
                    ops: Operations { load: LoadOp::Clear(Color::TRANSPARENT), store: StoreOp::Store },
                })],
                depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                    view: &target[1], depth_ops: Some(Operations { load: LoadOp::Clear(1.), store }), stencil_ops: None,
                }),
                ..Default::default()
            });
            pass.set_bind_group(0, &self.passes[index].group, &[]);
            pass.set_bind_group(1, &self.shadow.sun, &[]);
            for (facades, pipeline) in [(true, &self.pipelines.reflected_facade), (false, &self.pipelines.reflected_tile)] {
                pass.set_pipeline(pipeline);
                for (id, slot, culled) in &shown {
                    let tile = &self.tiles[id];
                    let range = if facades { 0..tile.built } else { tile.built..tile.opaque };
                    if range.is_empty() { continue; }
                    if let (true, Some(f)) = (facades, &tile.fronts) { pass.set_bind_group(3, &f.designs, &[]); }
                    pass.set_bind_group(2, &self.slot_group, &[*slot]);
                    pass.set_vertex_buffer(0, tile.vertices.slice(..));
                    pass.set_index_buffer(tile.indices.slice(..), IndexFormat::Uint32);
                    sectors::ranges(&tile.sectors, *culled, range, |r| stats.draw(&mut pass, r, 0..1));
                }
            }
            self.batches(&mut pass, &self.passes[index], &batches, stats, [&self.pipelines.reflected_model; 2]);
            if lenses > 0 {
                pass.set_pipeline(&self.pipelines.reflected_lens);
                pass.set_vertex_buffer(0, self.lenses.slice(..));
                pass.draw(0..6, 0..lenses);
                stats.draws += 1;
                stats.triangles += u64::from(lenses) * 2;
            }
        }

        for (draw, target, pipeline) in [
            (bounce, &self.shadow.bounce, &self.pipelines.bounce),
            (refresh, &self.shadow.contact, &self.pipelines.contact),
        ] {
            if !draw { continue; }
            let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
                label: Some("filter indirect light"),
                color_attachments: &[Some(RenderPassColorAttachment {
                    view: target, depth_slice: None, resolve_target: None,
                    ops: Operations { load: LoadOp::Clear(Color::TRANSPARENT), store: StoreOp::Store },
                })], ..Default::default()
            });
            pass.set_pipeline(pipeline);
            pass.set_bind_group(0, &self.passes[0].group, &[]);
            pass.set_bind_group(2, &self.shadow.sources, &[]);
            pass.draw(0..3, 0..1);
            stats.draws += 1;
            stats.triangles += 1;
        }
    }

    /// The second half, in a pass with the colour and depth given to
    /// [`Self::within`]. Leaves its own bind groups behind.
    pub fn draw(&self, pass: &mut RenderPass) {
        let mut stats = self.stats.get();
        let Draws { tiles: shown, batches, trims, stripes, .. } = &self.main;
        pass.set_bind_group(0, &self.passes[0].group, &[]);
        pass.set_bind_group(1, &self.shadow.group, &[]);
        // Nearest first, and what hides the most: buildings before the ground.
        for layer in 0..4 {
            if layer == 3 {
                if self.tufts > 0 {
                    pass.set_pipeline(&self.pipelines.lawn);
                    pass.set_vertex_buffer(0, self.lawn.slice(..));
                    pass.draw(0..18, 0..self.tufts);
                    stats.draws += 1;
                    stats.triangles += u64::from(self.tufts) * 6;
                }
                // The sky shows between the wires. Draw those last, without
                // writing depth or turning a thin net into a solid shadow.
                pass.set_pipeline(&self.pipelines.sky);
                pass.draw(0..3, 0..1);
                stats.draws += 1;
            }
            pass.set_pipeline(self.surface(layer));
            for (id, slot, culled) in shown {
                let Some(tile) = self.tiles.get(id) else { continue };
                let range = [0..tile.built, tile.built..tile.ground, tile.ground..tile.opaque, tile.opaque..tile.end][layer].clone();
                if range.is_empty() { continue; }
                if let (0, Some(f)) = (layer, &tile.fronts) { pass.set_bind_group(3, &f.designs, &[]); }
                pass.set_bind_group(2, &self.slot_group, &[*slot]);
                pass.set_vertex_buffer(0, tile.vertices.slice(..));
                pass.set_index_buffer(tile.indices.slice(..), IndexFormat::Uint32);
                sectors::ranges(&tile.sectors, *culled, range, |r| stats.draw(pass, r, 0..1));
            }
            if layer == 1 {
                self.trims(pass, trims, &mut stats, &self.pipelines.trim, true);
                if let (Some((_, trim)), Some(slot)) = (&self.stripes, stripes) {
                    pass.set_pipeline(&self.pipelines.trim);
                    pass.set_vertex_buffer(0, self.cube[0].slice(..));
                    pass.set_index_buffer(self.cube[1].slice(..), IndexFormat::Uint16);
                    pass.set_bind_group(2, &self.slot_group, &[*slot]);
                    pass.set_vertex_buffer(1, trim.buffer.slice(..));
                    stats.draw(pass, 0..30, 0..trim.solid);
                }
                self.batches(pass, &self.passes[0], batches, &mut stats, [&self.pipelines.solid, &self.pipelines.holed]);
            }
        }
        if self.main.lenses > 0 {
            pass.set_pipeline(&self.pipelines.glow);
            pass.set_vertex_buffer(0, self.lenses.slice(..));
            pass.draw(0..6, 0..self.main.lenses);
            stats.draws += 1;
            stats.triangles += u64::from(self.main.lenses) * 2;
        }
        #[cfg(feature = "inspector")]
        self.overlays(pass, shown);
        self.stats.set(stats);
    }

    fn plant(&mut self, view: &View, anchor: Pose, tiles: &[TileId]) {
        if !self.quality.closeups() || view.above >= grass::RADIUS {
            self.tufts = 0;
            self.planted = None;
            return;
        }
        if !self.stale && self.planted.is_some_and(|at| at.distance(view.pose.origin) < grass::STRIDE) { return; }
        let mut roots = vec![];
        for &id in tiles {
            let t = &self.tiles[&id];
            if t.grass.is_empty() || !t.nearby(&view.pose) { continue; }
            grass::scatter(&t.grass, Site::new(id, t.base).pose, view.pose, anchor, &mut roots);
        }
        self.tufts = roots.len() as u32;
        self.planted = Some(view.pose.origin);
        if self.tufts > 0 { self.queue.write_buffer(&self.lawn, 0, bytemuck::cast_slice(&roots)); }
    }

    fn visible(&mut self, tiles: &[TileId]) -> Vec<TileId> {
        let tiles: Vec<TileId> = tiles.iter().copied().filter(|t| self.tiles.contains_key(t)).collect();
        // In any order: that by distance changes all the time.
        let mut all = tiles.clone();
        all.sort_unstable();
        if self.drawn != all { (self.stale, self.lamps.stale, self.drawn) = (true, true, all); }
        tiles
    }

    /// For a still, finish both jobs a moving view spreads over frames.
    pub fn settle(&mut self, view: &View, tiles: &[TileId]) {
        let tiles = self.visible(tiles);
        let hidden = hidden(&tiles);
        loop {
            self.approach(view, &tiles, &hidden);
            if self.settled() { break; }
        }
    }

    fn approach(&mut self, view: &View, tiles: &[TileId], hidden: &HashMap<TileId, u16>) -> (Vec3, Pose) {
        let mut left = AT_ONCE;
        for id in tiles {
            let Some(f) = self.tiles.get_mut(id).and_then(|t| t.fronts.as_mut()) else { continue };
            f.follow(&self.device, &self.queue, f.pose.relative(view.pose.origin), [TRIMS, BARS].map(|m| m * self.quality.models), &mut left);
        }
        // The last ones bring their shadows.
        if left > 0 && !self.settled { self.stale = true; }
        self.settled = left > 0;
        // About the host's car, or else the ground below the eye.
        let middle = self.host.map_or(Vec3::NEG_Y * view.above, |h| h.scene.inverse().transform_point3(Vec3::ZERO));
        let place = Pose { origin: view.pose.world(middle.as_dvec3()), ..view.pose };
        let reach = if self.light.lamps <= 0. { Reach::Tunnels }
            else if self.quality.shadows == 0 { Reach::Street } else { Reach::Horizon };
        let all = &self.tiles;
        let changed = self.lamps.follow(&self.queue, &place, reach, |at| {
            let mut out = vec![];
            for id in tiles {
                if let Some(c) = &all[id].copies { c.lamps(at, hidden.get(id).copied().unwrap_or(0), reach, &mut out); }
                if reach != Reach::Tunnels {
                    if let Some(f) = &all[id].fronts { f.walls.shops(&f.pose, at, &mut out); }
                }
            }
            out
        });
        if changed { self.shadow.reflected = None; }
        (middle, place)
    }

    /// Whether all nearby trim and lamplight have arrived.
    pub fn settled(&self) -> bool {
        self.settled && self.lamps.settled()
    }

    /// Opens up in narrow streets and courtyards, as eyes do.
    fn adapt(&mut self, view: &View, tiles: &[TileId], sun: Vec3) {
        const WAYS: usize = 16;
        if !self.light.adapt { return self.exposure = (1., None); }
        if self.exposure.1.is_some_and(|p| p.distance(view.pose.origin) < 0.5) && !self.stale { return; }
        let start = sun.z.atan2(sun.x);
        let ways: [Vec2; WAYS] = std::array::from_fn(|i| Vec2::from_angle(start + i as f32 / WAYS as f32 * std::f32::consts::TAU));
        let mut horizon = [0.; WAYS];
        for id in tiles {
            let Some(f) = &self.tiles[id].fronts else { continue };
            let eye = f.pose.relative(view.pose.origin);
            if f.walls.centre.distance(eye) - f.walls.radius < 60. { f.walls.hide(eye, &ways, &mut horizon); }
        }
        // Of the light that would fall on level ground.
        let open = horizon.iter().map(|t| 1. / (1. + t * t)).sum::<f32>() / WAYS as f32;
        let shaded = if horizon[0] > sun.y / sun.x.hypot(sun.z) { 0.2 } else { 0. };
        self.exposure = (1. + (0.45 + shaded) * ((0.8 - open) / 0.55).clamp(0., 1.), Some(view.pose.origin));
    }

    fn trims<'a>(&self, pass: &mut RenderPass, shown: impl IntoIterator<Item = &'a Shown>, stats: &mut Stats, pipeline: &RenderPipeline, bars: bool) {
        pass.set_pipeline(pipeline);
        pass.set_vertex_buffer(0, self.cube[0].slice(..));
        pass.set_index_buffer(self.cube[1].slice(..), IndexFormat::Uint16);
        for (id, close, slot) in shown {
            let Some(f) = self.tiles.get(id).and_then(|t| t.fronts.as_ref()) else { continue };
            pass.set_bind_group(2, &self.slot_group, &[*slot]);
            for t in [f.crown.as_ref(), f.close.as_ref().filter(|_| *close)].into_iter().flatten() {
                pass.set_vertex_buffer(1, t.buffer.slice(..));
                if t.solid > 0 { stats.draw(pass, 0..30, 0..t.solid); }
                // Bars are too thin to show their ends, or a shadow.
                if bars && t.all > t.solid { stats.draw(pass, 0..18, t.solid..t.all); }
            }
        }
    }

    fn batches(&self, pass: &mut RenderPass, frame: &Pass, batches: &[(Part, Range<u32>)], stats: &mut Stats, pipelines: [&RenderPipeline; 2]) {
        if batches.is_empty() { return; }
        pass.set_bind_group(0, &frame.foliage, &[]);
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
        pass.set_bind_group(0, &frame.group, &[]);
    }

    fn surface(&self, layer: usize) -> &RenderPipeline {
        #[cfg(feature = "inspector")]
        if self.debug != Debug::Off { return &self.pipelines.debug; }
        [&self.pipelines.facade, &self.pipelines.built, &self.pipelines.ground, &self.pipelines.translucent][layer]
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
    fn overlays(&self, pass: &mut RenderPass, shown: &[(TileId, u32, u64)]) {
        if self.wireframe {
            pass.set_pipeline(&self.pipelines.wire);
            for (id, slot, _) in shown {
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
            let mut r = MapRenderer::new(&device, &queue, TextureFormat::Rgba8Unorm, samples, &std::array::from_fn(|_| crate::Picture { size: [4, 4], rgba: vec![99; 64] }));
            #[cfg(feature = "inspector")]
            {
                r.wireframe = true;
                r.set_lines(vec![Segment { ends: [DVec3::X * 6.4e6, DVec3::Y * 6.4e6], rgba: [255; 4], width: 3. }]);
            }
            r.warm();
            assert_eq!(r.stats().gpu_bytes, 0);
            assert!(r.stats().draws > 20 && r.stats().shadows == 3, "{:?}", r.stats());
            let high = (r.shadow.bytes, r.stats().draws);
            r.quality = Quality::BALANCED;
            r.warm();
            assert_eq!(r.stats().shadows, 3);
            assert!(!r.shadow.closeups && r.shadow.bytes < high.0 / 2 && r.stats().draws < high.1);
            r.quality = Quality::LOW;
            r.warm();
            assert_eq!(r.stats().shadows, 0);
            assert!(r.shadow.bytes < 128);

            // A night capture can start while a previous view still has
            // many lamps to bake. Progress must not require a draw call.
            r.light = Light::NIGHT;
            let here = Pose::new(0.8, 0.15, 400.);
            let view = View::toward(here, -Vec3::Z, 1.2, [100, 100], 4.);
            r.lamps.follow(&queue, &here, Reach::Horizon, |_| vec![]);
            r.lamps.stale = true;
            let lamp = crate::lamps::Light { at: Vec3::Y * 6., high: 6., toward: glam::Vec2::Y, kind: crate::Kind::Street };
            r.lamps.follow(&queue, &here, Reach::Horizon, |_| vec![lamp; crate::lamps::LIMIT]);
            assert!(!r.settled());
            // A tile has also left since that collection.
            r.lamps.stale = true;
            r.settle(&view, &[]);
            assert!(r.settled() && r.lamps.lit(&here).next().is_none());
        }
    }

    /// A host's camera keeps its own depth: near is small, and ground lies deeper.
    #[test]
    fn draws_into_the_pass_of_a_host() {
        let mut desc = InstanceDescriptor::new_without_display_handle();
        desc.backends = Backends::NOOP;
        desc.backend_options.noop.enable = true;
        let adapter = pollster::block_on(wgpu::Instance::new(desc).request_adapter(&Default::default())).unwrap();
        let (device, queue) = pollster::block_on(adapter.request_device(&DeviceDescriptor {
            required_limits: crate::limits(adapter.limits()), ..Default::default()
        })).unwrap();
        let mut r = MapRenderer::within(&device, &queue, TextureFormat::Rgba8Unorm, 4, Depth::Usual, (0..crate::PICTURES.len()).map(|i| Ready::new(i, &crate::Picture { size: [4, 4], rgba: vec![99; 64] })));
        let zero = [[0.; 4]; 2];
        r.host = Some(Host { clip: Mat4::IDENTITY, scene: Mat4::IDENTITY, cast: None, below: 0.1, beam: [0.; 4], seen: zero, sight: glam::Vec4::ZERO, cut: [0.; 3], path: glam::Vec4::ZERO, sky: true });
        let (lat, lon) = TileId { z: 16, x: 34_000, y: 23_000 }.at(0.07, 0.17);
        r.stripe(Pose::new(lat, lon, 0.), &[Stripe { ends: [Vec3::ZERO, Vec3::new(3., 0.2, -4.)], width: 0.12 }]);
        assert_eq!(r.stripes.as_ref().unwrap().1.solid, 6);
        r.warm();
        assert!(r.stats().draws > 20 && r.sunlight(&Pose::new(0.8, 0.15, 4.)).is_none());
        assert_eq!((Depth::Usual.far(), Depth::Reversed.far()), (1., 0.));
    }
}
