//! Aerial imagery layer (plan, mask and budget in aerial.rs): imagery
//! tiles from `Renderer.scenery`, decoded off the frame in the browser
//! (createImageBitmap) and with `image` on the AP pane (two per frame),
//! kept in a texture [`Pool`] and drawn as ground quads in the ground
//! pass, one instance per tile; composited into the roof photo
//! (orthophoto.rs) as tiles load. The AP pane draws Esri's credit itself.
use super::aerial::{
    credit_triangles, feather, grid::Grid, plan, texture_bytes, trust, uv_affine, uv_in, Ease, Pool, RoadMask, View, ANISOTROPY, BASE_ZOOM, ESRI_CREDIT,
    FADE, FAST_ZOOM, MAX_LEAVES, MAX_POINTS, MAX_ZOOM, POOL_BYTES, REACH, SURFACE_FADE,
};
use super::barriers::verge;
use super::parking::paving;
use super::greenery;
use super::env_gpu::{floats, Binding, Kit, Pipe, Shader};
use super::orthophoto::{self, Orthophoto};
use crate::analysis::manoeuvre::manoeuvring;
use crate::analysis::terrain::smoothstep;
use crate::render::frame::{Frame, SceneLayer, Toggle};
use crate::render::haze;
use crate::render::quality::{Quality, SceneryDetail, BROWSER_DETAIL};
use crate::render::renderer::{Painter, Pavement, Renderer};
use crate::render::turn::Job;
use crate::scenery::snap::{estimate, Clock, Edge, Field, Luma, Observation};
use crate::scenery::{Source, TileId, TileKey, TileKind, TileState};
use bytemuck::{Pod, Zeroable};
use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::ops::Range;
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
struct Leaf {
    corners: [[f32; 2]; 4],
    uv: [f32; 4],
    masked: [f32; 4],
}

struct GroundTile {
    group: wgpu::BindGroup,
    corners: [[f32; 2]; 4],
    /// Squares along each side of its raised mesh, 0 where it is flat.
    squares: u32,
    /// The same for the rest of the ground, 1 where our road is level.
    steps: u32,
    visible: bool,
    /// Its patches, in `Mesh`, and those in view, in the painter's list.
    patches: Range<usize>,
    listed: Range<u32>,
}

/// `PATCH`² squares of a leaf's mesh that rise or sink somewhere.
#[derive(Clone, Copy)]
struct Patch([u32; 2]);

impl Patch {
    fn all(squares: u32) -> impl Iterator<Item = Self> {
        let side = squares / PATCH;
        (0..side * side).map(move |i| Self([i % side, i / side]))
    }

    /// Its corners in the scene, from its leaf's.
    fn corners(self, corners: &[[f32; 2]; 4], squares: u32) -> [[f32; 2]; 4] {
        let [origin, east, _, south] = corners.map(glam::Vec2::from);
        let one = PATCH as f32 / squares as f32;
        let [x, y] = self.0.map(|v| v as f32 * one);
        [[x, y], [x + one, y], [x + one, y + one], [x, y + one]].map(|[x, y]| (origin + (east - origin) * x + (south - origin) * y).into())
    }

    /// As vs_raised unpacks it.
    fn packed(self, leaf: usize) -> u32 {
        (leaf as u32) << 16 | self.0[1] << 8 | self.0[0]
    }
}

/// Where the leaves need a mesh. That lies on the map, wherever the car is, so
/// each leaf is only asked once about the same land.
#[derive(Default)]
struct Mesh {
    /// The field shown, and the land below our bridges.
    hills: Option<u64>,
    bed: Option<Rc<super::bridges::hollow::Hollow>>,
    /// Squares along each side, 0 where it is flat, and which `patches`.
    leaves: HashMap<TileId, (u32, Range<usize>)>,
    patches: Vec<Patch>,
}

impl Mesh {
    /// Before asking about any leaf.
    fn follow(&mut self, r: &Renderer, hills: bool) {
        let (field, bed) = (hills.then_some(r.hillside.fields), r.lift.bed());
        let full = self.leaves.len() > 8 * MAX_LEAVES;
        if !full && self.hills == field && self.bed.as_ref().map(Rc::as_ptr) == bed.map(Rc::as_ptr) { return; }
        *self = Self { hills: field, bed: bed.cloned(), ..Self::default() };
    }

    /// `hills` leads from the scene to the field's anchor.
    fn of(&mut self, r: &Renderer, hills: Option<&glam::Mat4>, leaf: TileId, corners: &[[f32; 2]; 4]) -> (u32, Range<usize>) {
        if let Some(known) = self.leaves.get(&leaf) { return known.clone(); }
        let rises = |corners: &_| hills.is_some_and(|inv| r.hillside.raises(inv, corners));
        let side = glam::Vec2::from(corners[0]).distance(glam::Vec2::from(corners[1]));
        let squares = |wide: f32| ((side / wide / PATCH as f32).round() as u32 * PATCH).clamp(PATCH, SQUARES);
        let sinks = r.lift.sinks(corners);
        let squares = if rises(corners) { squares(SQUARE[0]) } else if sinks { squares(SQUARE[1]) } else { 0 };
        let first = self.patches.len();
        self.patches.extend(Patch::all(squares).filter(|p| {
            let corners = p.corners(corners, squares);
            rises(&corners) || sinks && r.lift.sinks(&corners)
        }));
        let found = (squares, first..self.patches.len());
        self.leaves.insert(leaf, found.clone());
        found
    }
}

#[test]
fn patches_cover_their_leaf_and_fit_the_shaders_list() {
    let corners = [[10., 5.], [74., 5.], [74., 69.], [10., 69.]];
    let patches: Vec<_> = Patch::all(32).collect();
    assert_eq!(patches.len(), 16);
    assert_eq!(patches[0].corners(&corners, 32), [[10., 5.], [26., 5.], [26., 21.], [10., 21.]]);
    assert_eq!(patches[15].corners(&corners, 32)[2], [74., 69.]);
    assert_eq!(patches[6].packed(3), 3 << 16 | 1 << 8 | 2);
    // A hill all over the field, at the smallest patches `squares` allows.
    let least = PATCH as f32 * SQUARE[0] * 0.75;
    assert!((super::hillside::SPAN / least).powi(2) < PATCHES as f32);
}

impl GroundTile {
    /// Squares as fine as the slope of our road shows from the car: a chord of
    /// them is a few centimetres off on the sharpest crest (`GROUND_BELOW`).
    fn steps(corners: &[[f32; 2]; 4]) -> u32 {
        let [a, b, c, _] = corners.map(glam::Vec2::from);
        let side = a.distance(b);
        let near = (a.lerp(c, 0.5).length() - 0.75 * side).max(0.);
        ((side / (5. + 0.06 * near)).ceil() as u32).clamp(1, 48)
    }

    // Only reject when all corners lie outside the same plane. Leave
    // clearance for AERIAL_Y (4 cm) and floating-point roundoff.
    fn in_view(corners: &[[f32; 2]; 4], [low, high]: [f32; 2], planes: &[glam::Vec4; 6]) -> bool {
        planes.iter().all(|p| corners.iter().any(|[x, z]| p.x * x + (p.y * low).max(p.y * high) + p.z * z + p.w >= -0.05))
    }
}

#[test]
fn ground_culling_retains_tiles_crossing_the_view_and_its_margin() {
    let planes = super::meadow::frustum(glam::Mat4::IDENTITY);
    let visible = |x, z| GroundTile::in_view(&[[x, z], [x + 4., z], [x + 4., z + 4.], [x, z + 4.]], [0.; 2], &planes);
    assert!(visible(-2., -2.));
    assert!(visible(1.04, 0.));
    assert!(!visible(1.1, 0.));
    assert!(!visible(0., -5.));
}

#[derive(Default)]
struct Mosaic {
    block: Option<TileId>,
    tiles: Vec<(TileId, TileKey)>,
    updated: f64,
}

struct RoofTile {
    leaf: TileId,
    source: TileKey,
    uv: [f32; 4],
    group: wgpu::BindGroup,
}

/// Most squares along a leaf's own mesh (`vs_raised` in aerial.wgsl), and
/// about how wide one is, metres: the grain of the field, on a hill and where
/// the land is sunk below our bridge.
const SQUARES: u32 = 128;
const SQUARE: [f32; 2] = [1.6, 3.];
/// Squares along a patch of it, drawn only where the ground isn't flat, and
/// how many patches there may be: as `mesh` in aerial.wgsl.
const PATCH: u32 = 8;
const PATCHES: usize = 2048;
/// The length of `leaves` in aerial.wgsl.
const SLOTS: usize = 112;
const _: () = assert!(MAX_LEAVES <= SLOTS);

const ROOF_ATTRS: [wgpu::VertexAttribute; 2] = wgpu::vertex_attr_array![0 => Float32x4, 1 => Float32x4];
const CREDIT_ATTRS: [wgpu::VertexAttribute; 2] = wgpu::vertex_attr_array![0 => Float32x2, 1 => Float32];
/// Decodes in flight: the browser decodes off the main thread; the AP
/// pane decodes synchronously, this many per frame.
const DECODING: usize = if BROWSER_DETAIL { 4 } else { 2 };
/// Tiles are 256² (some providers 512²); larger images are scaled down.
const MAX_EDGE: u32 = 512;
/// Undecodable tiles remembered (never retried while listed).
const MAX_FAILED: usize = 256;
/// Tiles at least this fine keep a luminance copy for the road snap.
const SNAP_ZOOM: u8 = 17;
/// The road snap looks at tiles this close and runs this often (wall
/// clock, ms): ~20 k bilinear samples a run.
const SNAP_REACH: f32 = 90.0;
const SNAP_EVERY: f64 = 250.0;
/// The roof photo is composited again at most this often (ms) while
/// tiles stream in; at once when the car moves to a new block.
const COMPOSE_EVERY: f64 = 200.0;
/// Metres of photo averaged into a wall's tint (a low mip around it).
const WALL_SPAN: f32 = 12.0;
/// Credit lettering height and inset, CSS pixels.
const CREDIT_PX: f32 = 8.0;
const CREDIT_INSET: f32 = 6.0;

/// `Aerial` in aerial.wgsl.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Pod, Zeroable)]
struct Uniform {
    mask: [f32; 4],
    look: [f32; 4],
    road: [f32; 4],
    overlay: [f32; 4],
    asphalt: [f32; 4],
    paint: [[f32; 4]; 2],
    runs: [[f32; 4]; 16],
    frontage: super::aerial::frontage::Frontage,
    points: [[f32; 4]; MAX_POINTS / 2],
    map_uv: [[f32; 4]; 2],
    lanes: [f32; 4],
    pavement: [f32; 4],
    pose: [f32; 4],
    wake: [f32; 4],
    pull_in: super::aerial::frontage::PullIn,
    kerbs: [[f32; 4]; 4],
    carry: [f32; 4],
    markings: [[f32; 4]; 2],
    far_uv: [[f32; 4]; 2],
    segments: [[u32; 4]; 64],
    patches: super::aerial::frontage::Patches,
}

/// Bounds on the nearest path segment per 4 m square around the car.
/// See road_at in aerial.wgsl for the matching grid and byte packing.
fn segments(points: &[[f32; 2]]) -> [[u32; 4]; 64] {
    use glam::Vec4;
    let mut grid = [[0; 4]; 64];
    if points.len() <= 8 { return grid; }

    // Project four adjacent cells together.
    let mut offsets = [[Vec4::ZERO; 3]; MAX_POINTS - 1];
    let offsets = &mut offsets[..points.len() - 1];
    for (i, cells) in grid.iter_mut().enumerate() {
        let x = Vec4::new(-30., -26., -22., -18.) + (i % 4) as f32 * 16.;
        let z = (i / 4) as f32 * 4. - 42.;
        let mut best = [Vec4::splat(f32::INFINITY); 3];
        for (offset, pair) in offsets.iter_mut().zip(points.windows(2)) {
            let [ax, az] = pair[0];
            let (dx, dz) = (pair[1][0] - ax, pair[1][1] - az);
            let norm = (dx * dx + dz * dz).max(1e-6);
            let t = (((x - ax) * dx + (z - az) * dz) / norm).clamp(Vec4::ZERO, Vec4::ONE);
            let (u, v) = (x - ax - dx * t, (z - az) - dz * t);
            let d = u * u + v * v;
            *offset = [u, v, d];
            let nearer = d.cmplt(best[2]);
            best = std::array::from_fn(|j| Vec4::select(nearer, offset[j], best[j]));
        }
        // For a move h from the centre, squared distance to a segment
        // with offset a grows by at least 2 a·h (convexity), and to
        // the winner b by at most 2 b·h + |h|² (keep its old point).
        // Each component of h is at most 2 m. Allow 0.1 m² for roundoff.
        let [u, v, d] = best;
        let mut first = Vec4::splat(points.len() as f32);
        let mut last = Vec4::ZERO;
        for (k, &[a, b, r]) in offsets.iter().enumerate() {
            let candidate = r.cmple(d + 8.1 + 4. * ((a - u).abs() + (b - v).abs()));
            let index = Vec4::splat(k as f32);
            first = Vec4::select(candidate, first.min(index), first);
            last = Vec4::select(candidate, index, last);
        }
        // A malformed path with no finite distances falls back to the full scan.
        let span = first + (last + 2.) * 256.;
        *cells = Vec4::select(first.cmple(last), span, Vec4::splat((points.len() << 8) as f32)).to_array().map(|v| v as u32);
    }
    grid
}

#[test]
fn path_grid_keeps_ties_and_limits_the_search_even_far_from_a_straight() {
    let points: Vec<_> = (0..MAX_POINTS).map(|i| [0., i as f32 - 32.]).collect();
    let grid = segments(&points);
    // The same longitudinal span at the verge and 30 metres to the side.
    for &cell in &grid.as_flattened()[128..144] {
        let range = (cell & 255)..(cell >> 8);
        // The row spans z = -12..-8, including both segments at each end.
        assert!(range.contains(&19) && range.contains(&25));
        assert!(range.len() < 16);
    }
    let repeated = segments(&[[1., 2.]; MAX_POINTS]);
    assert!(repeated.iter().flatten().all(|&span| span == (MAX_POINTS as u32) << 8));
}

#[test]
fn path_grid_keeps_nearest_segments_at_corners_and_on_a_hairpin() {
    let points: Vec<_> = (0..MAX_POINTS).map(|i| {
        let angle = i as f32 * 0.17;
        [angle.sin() * 13., (angle * 2.).sin() * 27. - 12.]
    }).collect();
    let path = RoadMask { points, half: [2., 4.] };
    let grid = segments(&path.points);
    let mut saved = 0;
    for (i, &cell) in grid.iter().flatten().enumerate() {
        let range = (cell & 255) as usize..(cell >> 8) as usize;
        saved += MAX_POINTS - range.len();
        let local = RoadMask { points: path.points[range].to_vec(), half: path.half };
        for x in 0..=4 {
            for z in 0..=4 {
                let p = ((i % 16 * 4 + x) as f32 - 32., (i / 16 * 4 + z) as f32 - 44.);
                assert_eq!(local.beyond(p.0, p.1), path.beyond(p.0, p.1));
            }
        }
    }
    assert!(saved > MAX_POINTS * 64);
}

struct AerialPainter {
    kit: Kit,
    module: Shader,
    /// Group 1, the same for every tile, and group 2, the tile's photo.
    layout: wgpu::BindGroupLayout,
    photo_layout: wgpu::BindGroupLayout,
    shared: wgpu::BindGroup,
    /// With photos and for the plain map. The website shows one of them and
    /// builds the other if someone switches: the shader is 100 KB.
    flat: [std::cell::OnceCell<wgpu::RenderPipeline>; 2],
    map_only: bool,
    road_photo: bool,
    /// The mesh beside our road, not built without **Real ground height**.
    raised: Option<wgpu::RenderPipeline>,
    credit_pipeline: wgpu::RenderPipeline,
    uniform: wgpu::Buffer,
    sampler: wgpu::Sampler,
    /// The road layer's, placeholders until a replay shares them.
    asphalt: wgpu::TextureView,
    lanes: wgpu::TextureView,
    asphalt_sampler: wgpu::Sampler,
    roads: wgpu::Texture,
    land: wgpu::Texture,
    kinds: wgpu::Texture,
    kerbs: wgpu::Texture,
    markings: wgpu::Texture,
    marked: Option<Rc<[u8]>>,
    uploaded: [Option<verge::Mask>; 2],
    turf: wgpu::TextureView,
    /// Of the near map and the far one, the halves of each map texture.
    drawn: [u64; 2],
    blank: Option<wgpu::BindGroup>,
    leaves: wgpu::Buffer,
    mesh: Mesh,
    /// The patches on the GPU.
    listed: Vec<u32>,
    list: wgpu::Buffer,
    /// Each leaf's photo.
    draws: Vec<GroundTile>,
    credit: Option<(wgpu::Buffer, u32)>,
    show_credit: bool,
    photo: Rc<Orthophoto>,
    roof_pipeline: wgpu::RenderPipeline,
    roof_instances: wgpu::Buffer,
}

impl AerialPainter {
    fn new(kit: Kit, photo: &orthophoto::Link) -> Self {
        let module = kit.module("aerial", concat!(include_str!("../shaders/aerial.wgsl"), include_str!("../shaders/ground.wgsl")));
        let layout = kit.layout("aerial", &[(8, Binding::Uniform), (9, Binding::Uniform), (10, Binding::Texture), (11, Binding::Texture), (12, Binding::Texture),
            (13, Binding::Texture), (14, Binding::Sampler), (15, Binding::Texture), (16, Binding::Texture), (17, Binding::Texture), (18, Binding::Texture), (19, Binding::Uniform)]);
        let photo_layout = kit.layout("aerial photo", &[(0, Binding::Texture), (1, Binding::Sampler)]);
        let credit_pipeline = Self::credit_pipeline(&kit, &module, &layout);
        let roof_pipeline = Self::roof_pipeline(&kit, &photo_layout);
        let sampler = kit.device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("aerial"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            // Grazing views smear without it; backends clamp to what they have.
            anisotropy_clamp: kit.anisotropy(ANISOTROPY as u16),
            ..Default::default()
        });
        let asphalt = kit.solid([0; 4]);
        let asphalt_sampler = super::road_maps::sampler(&kit, ANISOTROPY as u16);
        let (size, land) = (super::street_map::SIZE, super::street_map::land::SIZE);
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

    fn credit_pipeline(kit: &Kit, module: &Shader, layout: &wgpu::BindGroupLayout) -> wgpu::RenderPipeline {
        // Clip z 0 passes LessEqual everywhere: the credit is never hidden.
        let buffers = [Some(floats(3, wgpu::VertexStepMode::Vertex, &CREDIT_ATTRS))];
        kit.pipeline(&Pipe { depth_write: false, ..Self::pipe("aerial credit", module, ["vs_credit", "fs_credit"], &buffers, layout) })
    }

    fn pipe<'a>(label: &'static str, module: &'a Shader, [vs, fs]: [&'static str; 2], buffers: &'a [Option<wgpu::VertexBufferLayout<'a>>], layout: &'a wgpu::BindGroupLayout) -> Pipe<'a> {
        Pipe { label, module, vs, fs, buffers, layout, blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING), cull: None, depth_write: true }
    }

    fn raise(&mut self) {
        if self.raised.is_some() { return; }
        self.raised = Some(self.kit.pipeline_with(&Self::pipe("raised ground", &self.module, ["vs_raised", "fs_raised"], &[], &self.layout), &self.photo_layout));
    }

    /// Tiles into the roof photo: no depth, no blending, its own format.
    fn roof_pipeline(kit: &Kit, layout: &wgpu::BindGroupLayout) -> wgpu::RenderPipeline {
        let module = kit.device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("roof photo"),
            source: wgpu::ShaderSource::Wgsl(include_str!("../shaders/orthophoto.wgsl").into()),
        });
        let pipeline_layout = kit.device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("roof photo"),
            bind_group_layouts: &[Some(layout)],
            immediate_size: 0,
        });
        crate::render::gpu::render_pipeline(&kit.device, &wgpu::RenderPipelineDescriptor {
            label: Some("roof photo"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some("vs_roof_photo"),
                compilation_options: Default::default(),
                buffers: &[Some(floats(8, wgpu::VertexStepMode::Instance, &ROOF_ATTRS))],
            },
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some("fs_roof_photo"),
                compilation_options: Default::default(),
                targets: &[Some(orthophoto::FORMAT.into())],
            }),
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview_mask: None,
            cache: None,
        })
    }

    /// Draws `rects` (clip rect, uv rect per tile) with `groups` into
    /// roof photo `level` and rebuilds its mips.
    fn compose(&self, level: usize, rects: &[f32], groups: &[wgpu::BindGroup]) {
        let (device, queue) = (&self.kit.device, &self.kit.queue);
        let texture = &self.photo.textures[level];
        queue.write_buffer(&self.roof_instances, 0, bytemuck::cast_slice(rects));
        let target = texture.create_view(&wgpu::TextureViewDescriptor { mip_level_count: Some(1), ..Default::default() });
        let mut encoder = device.create_command_encoder(&Default::default());
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("roof photo"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &target,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT), store: wgpu::StoreOp::Store },
                })],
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

    fn blank(&mut self) -> wgpu::BindGroup {
        if self.blank.is_none() {
            self.blank = Some(self.group(&self.kit.solid([128, 128, 128, 255])));
        }
        self.blank.as_ref().unwrap().clone()
    }

    /// A tile's photo.
    fn group(&self, view: &wgpu::TextureView) -> wgpu::BindGroup {
        self.kit.group("aerial tile", &self.photo_layout, &[
            (0, wgpu::BindingResource::TextureView(view)),
            (1, wgpu::BindingResource::Sampler(&self.sampler)),
        ])
    }

    fn project_kerbs(&mut self, r: &Renderer, uniform: &mut Uniform) {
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

    fn share(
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
            super::paint::warm_flat::<[f32; 3]>(&self.kit, pass, pipeline, &self.shared);
        }
        super::paint::warm_flat::<[f32; 3]>(&self.kit, pass, &self.credit_pipeline, &self.shared);
    }

    fn cull(&mut self, frame: &crate::render::uniforms::FrameUniform) {
        if self.draws.is_empty() { return; }
        // A road can retain some photographic paint while coverage fades.
        self.map_only = frame.scenery[1] > 0.5 && frame.scenery[2] == 0. && !self.road_photo;
        let planes = super::meadow::frustum(glam::Mat4::from_cols_array_2d(&frame.view_proj));
        for tile in &mut self.draws {
            let [_, low, high, _] = frame.grade[2];
            let reach = if tile.squares > 0 { [low - super::bridges::hollow::MOST, high + super::hillside::MOST] } else { [low, high] };
            tile.visible = GroundTile::in_view(&tile.corners, reach, &planes);
        }
        let mut listed = Vec::with_capacity(self.listed.len());
        for (leaf, tile) in self.draws.iter_mut().enumerate() {
            let first = listed.len() as u32;
            if tile.visible {
                let [_, low, high, _] = frame.grade[2];
                let reach = [low - super::bridges::hollow::MOST, high + super::hillside::MOST];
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

type Decoded = Rc<RefCell<Vec<(TileKey, Result<(wgpu::Texture, Option<Luma>), String>)>>>;
type Entry = (wgpu::BindGroup, wgpu::Texture, Option<Rc<Luma>>);

/// One drawn leaf's photo: scene (x, z) → its texture's uv.
struct Photo {
    origin: [f64; 2],
    /// (dx, dz) → (du, dv).
    m: [f64; 4],
    uv0: [f64; 2],
    luma: Rc<Luma>,
}

/// The drawn leaves near the car, for the road snap.
#[derive(Default)]
struct Photos(Vec<Photo>);

impl Photos {
    fn foliage(&self, at: glam::Vec2) -> bool {
        self.0.iter().any(|p| {
            let (dx, dz) = (f64::from(at.x) - p.origin[0], f64::from(at.y) - p.origin[1]);
            let u = p.uv0[0] + p.m[0] * dx + p.m[1] * dz;
            let v = p.uv0[1] + p.m[2] * dx + p.m[3] * dz;
            p.luma.foliage(u as f32, v as f32, 1.15 * p.m[0].hypot(p.m[1]) as f32)
        })
    }

    /// Corners NW, NE, SE, SW (scene x, z) and the uv rectangle they show.
    fn add(&mut self, corners: &[[f32; 2]; 4], uv: [f32; 4], luma: Rc<Luma>) {
        let p = |k: usize| [f64::from(corners[k][0]), f64::from(corners[k][1])];
        if let Some((origin, m, uv0)) = uv_affine(p(0), p(1), p(3), uv.map(f64::from)) {
            self.0.push(Photo { origin, m, uv0, luma });
        }
    }
}

impl Field for Photos {
    fn luma(&self, x: f64, z: f64) -> Option<f64> {
        self.0.iter().find_map(|p| {
            let (dx, dz) = (x - p.origin[0], z - p.origin[1]);
            let (u, v) = (p.uv0[0] + p.m[0] * dx + p.m[1] * dz, p.uv0[1] + p.m[2] * dx + p.m[3] * dz);
            p.luma.sample(u, v)
        })
    }
}

/// Our lane edges ahead of the car in the scene frame (x right, −z ahead).
fn lane_edges(log: &crate::log::model::Log, time: f64) -> Vec<Edge> {
    let Some(i) = log.lanes.packets.sample(time) else { return vec![] };
    log.lanes
        .packets
        .items(i)
        .iter()
        .flat_map(|lane| {
            let [_, left, right] = log.lanes.lines(lane);
            [left, right].into_iter().zip(lane.styles).map(|(l, style)| Edge {
                points: l.iter().map(|p| [-f64::from(p.y), -f64::from(p.x)]).collect(),
                painted: crate::log::Lane::paint(style).is_some(),
            })
        })
        .collect()
}

struct Divider {
    offset: f32,
    metres: f64,
    runs: [[f32; 4]; 16],
}

/// The scene layer: plans, asks, decodes and places tiles every frame.
pub struct Aerial {
    painter: Option<Rc<RefCell<AerialPainter>>>,
    photo: orthophoto::Link,
    grove: greenery::Link,
    paint: Rc<RefCell<super::parking::ParkingPaint>>,
    /// Eased confidence for photo coverage and roof colour.
    road: Ease,
    roofs: Ease,
    asphalt: Ease,
    sampled: f64,
    divider: Option<Divider>,
    parking: super::aerial::frontage::ParkingGround,
    /// The roof photo levels' blocks, their tiles, and when (wall clock, ms).
    composed: [Mosaic; 2],
    roof_uniform: orthophoto::Uniform,
    pool: Pool<TileKey, Entry>,
    /// Wall clock of the last road snap estimate, ms.
    snapped: f64,
    decoding: HashSet<TileKey>,
    done: Decoded,
    failed: HashSet<TileKey>,
    /// What was last written, to redraw only on change.
    written: (Uniform, Vec<Leaf>, Vec<TileKey>),
    /// CSS height and aspect the credit was laid out for.
    credit_size: (f32, f32),
}

impl Aerial {
    pub fn new(photo: orthophoto::Link, grove: greenery::Link, paint: Rc<RefCell<super::parking::ParkingPaint>>) -> Self {
        Aerial {
            painter: None,
            photo,
            grove,
            paint,
            road: Ease::default(),
            roofs: Ease::default(),
            asphalt: Ease::default(),
            sampled: 0.,
            divider: None,
            parking: Default::default(),
            composed: Default::default(),
            roof_uniform: orthophoto::Uniform::default(),
            pool: Pool::new(POOL_BYTES - orthophoto::BYTES),
            snapped: f64::NEG_INFINITY,
            decoding: HashSet::new(),
            done: Rc::default(),
            failed: HashSet::new(),
            written: (Uniform::zeroed(), vec![], vec![]),
            credit_size: (0.0, 0.0),
        }
    }
}

fn mime(bytes: &[u8]) -> Option<&'static str> {
    if bytes.starts_with(&[0xff, 0xd8]) {
        Some("image/jpeg")
    } else if bytes.starts_with(b"\x89PNG\r\n\x1a\n") {
        Some("image/png")
    } else {
        None
    }
}

impl Aerial {
    /// GPU bytes held by imagery textures.
    pub fn texture_bytes(&self) -> usize {
        self.pool.bytes()
    }

    fn hide(&mut self, r: &mut Renderer, p: &mut AerialPainter) {
        r.scenery_haze.report(haze::Source::Imagery, 0.0);
        r.draped = false;
        // Imagery gone: our asphalt and the roofs' colours at once.
        (self.road, self.roofs, self.asphalt) = (Ease::default(), Ease::default(), Ease::default());
        self.sampled = 0.;
        self.divider = None;
        self.parking = Default::default();
        self.write_roofs(p, orthophoto::Uniform::default());
        self.grove.borrow_mut().presence = 0.;
        if !p.draws.is_empty() || p.show_credit {
            p.draws.clear();
            p.mesh = Mesh::default();
            p.show_credit = false;
            self.written.2.clear();
            r.request_redraw();
        }
    }

    fn write_roofs(&mut self, p: &AerialPainter, u: orthophoto::Uniform) {
        if u != self.roof_uniform {
            self.roof_uniform = u;
            p.kit.write(&p.photo.uniform, &u);
        }
    }

    /// Binds the road's textures again when they change.
    fn share_pavement(&mut self, r: &mut Renderer, p: &mut AerialPainter) {
        let Some(shared) = r.pavement.as_ref().filter(|s| s.asphalt != p.asphalt || s.lanes != p.lanes || s.turf != p.turf) else { return };
        (p.asphalt, p.lanes, p.turf) = (shared.asphalt.clone(), shared.lanes.clone(), shared.turf.clone());
        p.shared = AerialPainter::share(
            &p.kit, &p.layout, [&p.uniform, &p.leaves, &p.list], [&p.roads, &p.land, &p.kinds, &p.kerbs, &p.markings], [&p.asphalt, &p.lanes, &p.turf], &p.asphalt_sampler,
        );
        r.request_redraw();
    }

    /// Moves finished decodes into the pool.
    fn collect(&mut self, p: &AerialPainter) {
        for (key, result) in self.done.borrow_mut().drain(..) {
            self.decoding.remove(&key);
            match result {
                Ok((texture, luma)) => {
                    let bytes = texture_bytes(texture.width(), texture.height()) + luma.as_ref().map_or(0, |l| l.bytes());
                    let group = p.group(&texture.create_view(&Default::default()));
                    self.pool.insert(key, (group, texture, luma.map(Rc::new)), bytes);
                }
                Err(e) => {
                    crate::render::warn(format!("aerial tile {key:?}: {e}"));
                    if self.failed.len() >= MAX_FAILED {
                        self.failed.clear();
                    }
                    self.failed.insert(key);
                }
            }
        }
    }

    fn decode(&mut self, kit: &Kit, key: TileKey, bytes: crate::scenery::Bytes) {
        let Some(mime) = mime(&bytes) else {
            self.failed.insert(key);
            return;
        };
        self.decoding.insert(key);
        let (device, queue, mips, done) = (kit.device.clone(), kit.queue.clone(), kit.mips.clone(), self.done.clone());
        let keep = key.tile.z >= SNAP_ZOOM;
        crate::render::spawn_local(async move {
            let decoded = if keep {
                crate::render::texture::decode_luma(&device, &queue, &mips, &bytes, mime, MAX_EDGE).await.map(|(t, l)| (t, Some(l)))
            } else {
                crate::render::texture::decode(&device, &queue, &mips, &bytes, mime, true, MAX_EDGE).await.map(|t| (t, None))
            };
            done.borrow_mut().push((key, decoded));
        });
    }

    /// The finest loaded tile covering `leaf`, from the leaf up to the base.
    fn cover(&mut self, leaf: TileId) -> Option<(TileKey, TileId, wgpu::BindGroup, Option<Rc<Luma>>)> {
        (BASE_ZOOM.min(leaf.z)..=leaf.z).rev().find_map(|z| {
            let outer = leaf.ancestor(z);
            [Source::Google, Source::SwissImage, Source::Esri].into_iter().find_map(|source| {
                let key = TileKey { source, tile: outer };
                self.pool.get(&key).map(|(group, _, luma)| (key, outer, group.clone(), luma.clone()))
            })
        })
    }

    fn layout_credit(&mut self, r: &Renderer, p: &mut AerialPainter) {
        let size = (r.css_height(), r.camera.lens().aspect);
        if size == self.credit_size && p.credit.is_some() {
            return;
        }
        self.credit_size = size;
        let (h, w) = (size.0.max(1.0), (size.0 * size.1).max(1.0));
        let (tris, _) = credit_triangles(ESRI_CREDIT, CREDIT_PX);
        let mut vertices = Vec::with_capacity(tris.len() * 6);
        // Bottom-left corner, y up in clip space; the shadow first.
        for (offset, shade) in [(1.0, 0.0), (0.0, 1.0)] {
            for [x, y] in &tris {
                let px = CREDIT_INSET + x + offset;
                let py = h - CREDIT_INSET - CREDIT_PX + y + offset;
                vertices.extend([px / w * 2.0 - 1.0, 1.0 - py / h * 2.0, shade]);
            }
        }
        p.credit = Some((p.kit.vertices("aerial credit", &vertices), (vertices.len() / 3) as u32));
    }
}

impl Aerial {
    /// Composites the roof photo levels when their blocks or tiles
    /// changed and places them in the scene (every frame: the car and the
    /// snap move). `drawn`: each leaf, its uv and texture; `None` in Fast.
    #[allow(clippy::too_many_arguments)]
    fn roof_photo(
        &mut self,
        p: &AerialPainter,
        geo: &crate::analysis::geo::GeoFrame,
        drawn: Option<&mut [RoofTile]>,
        now: f64,
        r: &mut Renderer,
    ) {
        let Some(drawn) = drawn else { return self.write_roofs(p, orthophoto::Uniform::default()) };
        let (lat, lon) = geo.car();
        // Changes outside one level must not rebuild its entire mip
        // chain. A leaf and its source together determine both UV rects.
        // Ground leaves are nearest first. Their order changes as we
        // drive, but non-overlapping roof tiles still paint the same image.
        drawn.sort_unstable_by_key(|tile| tile.leaf);
        let mut refreshed = false;
        let older = usize::from(self.composed[1].updated < self.composed[0].updated);
        for i in [older, 1 - older] {
            let level = orthophoto::LEVELS[i].0;
            let block = level.block(lat, lon);
            let previous = &mut self.composed[i];
            let tiles = || drawn.iter().filter_map(|tile| {
                let rect = level.rect(block, tile.leaf);
                let [x0, y0, x1, y1] = rect;
                (x0 < 1. && x1 > -1. && y1 < 1. && y0 > -1.).then_some(((tile.leaf, tile.source), rect, tile))
            });
            if previous.block == Some(block) {
                if tiles().map(|t| t.0).eq(previous.tiles.iter().copied()) { continue; }
                // During streaming refresh at most one level per frame,
                // oldest first. A new block after driving or seeking is immediate.
                if refreshed || (0.0..COMPOSE_EVERY).contains(&(now - previous.updated)) {
                    r.request_redraw();
                    continue;
                }
            }
            let mut rects = vec![];
            let mut groups = vec![];
            previous.tiles.clear();
            for (id, rect, tile) in tiles() {
                previous.tiles.push(id);
                rects.extend(rect);
                rects.extend(tile.uv);
                groups.push(tile.group.clone());
            }
            p.compose(i, &rects, &groups);
            previous.block = Some(block);
            previous.updated = now;
            refreshed = true;
            r.request_redraw();
        }
        let scene = |(lat, lon): (f64, f64)| {
            let s = geo.to_scene(lat, lon);
            [f64::from(s.x), f64::from(s.z)]
        };
        let mut u = orthophoto::Uniform::default();
        for (i, (level, size)) in orthophoto::LEVELS.into_iter().enumerate() {
            let Some(block) = self.composed[i].block else { return self.write_roofs(p, orthophoto::Uniform::default()) };
            let [o, e, s] = level.corners(block).map(scene);
            let Some((origin, m, _)) = uv_affine(o, e, s, [0.0, 0.0, 1.0, 1.0]) else { return };
            u.levels[i] = orthophoto::Placement { m: m.map(|v| v as f32), origin: [origin[0] as f32, origin[1] as f32, 0.0, 0.0] };
            if i == 1 {
                let metres = (e[0] - o[0]).hypot(e[1] - o[1]) as f32 / size as f32;
                u.look[2] = (WALL_SPAN / metres.max(0.01)).log2().max(0.0);
            }
        }
        let roofs = self.roofs.value as f32;
        u.look[0] = roofs;
        u.look[1] = roofs;
        self.write_roofs(p, u);
    }
}

impl SceneLayer for Aerial {
    fn name(&self) -> &'static str {
        "aerial"
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        let painter = self
            .painter
            .get_or_insert_with(|| {
                #[cfg_attr(target_arch = "wasm32", allow(unused_mut))]
                let mut p = AerialPainter::new(Kit::new(r), &self.photo);
                // The AP pane builds these while hidden: our first bridge
                // over sunken land comes up mid-drive.
                #[cfg(feature = "native")]
                {
                    p.raise();
                    // Also its roof photo and the mips of every tile.
                    let blank = p.blank();
                    p.compose(0, &[0.; 8], &[blank]);
                }
                let p = Rc::new(RefCell::new(p));
                r.add_painter(p.clone());
                p
            })
            .clone();
        let mut p = painter.borrow_mut();
        if p.kit.target != r.target() {
            p.kit.target = r.target();
            p.flat = Default::default();
            p.credit_pipeline = AerialPainter::credit_pipeline(&p.kit, &p.module, &p.layout);
            if p.raised.take().is_some() { p.raise(); }
            r.request_redraw();
        }
        self.share_pavement(r, &mut p);
        self.collect(&p);
        let detail = r.scenery_detail();
        let pose = f.pose.filter(|q| q.heading.is_finite());
        let imagery = f.layers.photos();
        let on = (imagery || r.display_mode.uses_map() && f.layers.has(Toggle::RealBuildings)) && r.parked.is_none() && detail != SceneryDetail::Off;
        let geo = pose.filter(|_| on).and_then(|q| r.scenery.geo(&f.log.route, f.poses, Some(&q), f.time));
        let (Some(pose), Some(geo)) = (pose, geo.filter(|g| if r.display_mode.uses_map() { g.presence } else { g.quality } > 0.0)) else {
            return self.hide(r, &mut p);
        };
        let (lat, lon) = geo.car();
        let max_zoom = if f.quality == Quality::Fast { FAST_ZOOM } else { MAX_ZOOM };
        let radius = detail.radius().min(REACH);
        let eye = r.camera.eye();
        let view = View {
            height: f64::from(eye.y),
            offset: f64::from(eye.x.hypot(eye.z)),
            per_metre: f64::from(2.0 * (r.camera.lens().fov_y() * 0.5).tan()) / f64::from(r.draw_size.1.max(1)),
        };
        let plan = plan(lat, lon, radius, max_zoom, r.scenery.google(), view, MAX_LEAVES);

        // Ask for every wanted tile, bases first, and decode what arrived.
        self.pool.next_frame();
        let mut arrived = vec![];
        for &tile in plan.bases.iter().chain(&plan.leaves).filter(|_| imagery) {
            let (source, state) = r.scenery.tile(TileKind::Imagery, tile);
            let key = TileKey { source, tile };
            if let TileState::Ready(bytes) = state {
                if !self.pool.contains(&key) && !self.decoding.contains(&key) && !self.failed.contains(&key) {
                    arrived.push((key, bytes));
                }
            }
        }

        // Place each leaf with the finest texture loaded for it.
        let route = r.scenery.path.clone().unwrap_or_else(|| RoadMask::route(f.log, f.poses, &pose, f.time));
        let mut mask = RoadMask::along(f.log, f.time, || route.clone());
        // Parking lane guesses can come and go for seconds as we turn.
        // Keep the driven path clear of photographed shadows and cars
        // in Satellite too, even between lane packets.
        let still = manoeuvring(f.log, f.time);
        mask.settle(still, || route.clone());
        let street = r.scenery.street;
        if let Some(road) = street {
            mask.follow_street(road);
            mask.follow_queue(f.tracks);
        }
        // On the map a recording's laid road is all the car saw. Bays around
        // tracked cars and the lane ahead would come and go beside it.
        let settled = r.display_mode.uses_map() && r.pavement.as_ref().is_some_and(|p| p.course.is_some());
        let ground = if settled { RoadMask::on_route(route) } else { mask.clone() };
        let frontage = if street.is_some() && !settled {
            let mut rows = ground.frontage(&[f.tracks, &f.parked.missing].concat());
            if f.live_edge && still == 0. && !f.layers.has(Toggle::SignalsOnly) && !f.layers.raw_raster() {
                if let Some(ends) = self.paint.borrow().crossing() {
                    ground.crossing(&mut rows, ends);
                }
            }
            rows
        } else {
            [[ground.half[0] as f32, ground.half[1] as f32, 0., 0.]; super::aerial::frontage::STATIONS]
        };
        let feather = feather(geo.error);
        // The map stays useful a few metres off, a photo does not.
        let trusted = if r.display_mode.uses_map() { geo.presence } else { geo.quality };
        let (mut leaves, mut keys, mut groups, mut esri) = (vec![], vec![], vec![], false);
        let now = crate::render::now_ms();
        // A paused map seek has a short preparation window. Keep all
        // four agreement checks and let newly decoded tiles participate.
        let preparing = r.display_mode.uses_map() && r.scenery.snap().preparing();
        let interval = if preparing { 40. } else if r.display_mode.uses_map() && r.scenery.snap().acquiring() { 80. } else { SNAP_EVERY };
        let due = now - self.snapped >= interval || now < self.snapped;
        let measure = due && r.turn.may(Job::Snap);
        // Match against GPS alone so auto alignment never cancels a manual nudge.
        let raw = geo.corrected(0., 0., 0.);
        let mut photos = Photos::default();
        let mut aligned = Photos::default();
        // The roof photo: Full only (Fast stays cheap).
        let fast = f.quality == Quality::Fast;
        let roofs = !preparing && !fast && imagery && f.layers.has(Toggle::RealBuildings) && r.display_mode.photo_roofs();
        let mut drawn = vec![];
        // Fades with the registration, whatever the lanes do.
        let presence = match r.display_mode.uses_map() {
            _ if preparing || !f.layers.has(Toggle::RealBuildings) => 0.,
            true => smoothstep(trusted.into(), 0.2, 0.4),
            false if fast || detail != SceneryDetail::Full => 0.,
            false => smoothstep(trusted.into(), 0.55, 0.75),
        };
        let foliage = presence > 0.;
        // A raised edge doesn't say what grows behind it. Only the photo can.
        let banks = foliage && imagery && !fast && !settled && r.kerbs.iter().flatten().any(|s| !s.banks.is_empty());
        let link = self.grove.clone();
        let mut grove = link.borrow_mut();
        // The seen lanes' width where they run out, ahead and behind. A
        // recording's road doesn't within sight.
        let [handover, wake] = ground.split().map(|path| r.pavement.as_ref().filter(|_| r.display_mode.uses_map() && !settled)
            .and_then(|s| super::street_map::seen::handover(s.outline.as_ref()?, s.placement, &path)));
        let reach_past_kerb = if street.is_some() || settled { 30. } else { feather.max(4.) }.max([handover, wake].into_iter().flatten().fold(0., |w, [l, r, _]| w.max(f64::from(l.max(r)) + 4.)));
        let hills = (r.lift.placement[0][3] > 0.).then(|| geo.enu_to_scene(r.hillside.anchor).inverse());
        let slopes = r.lift.grade.shows();
        let mut grids = Vec::with_capacity(if slopes { plan.leaves.len() } else { 0 });
        p.mesh.follow(r, hills.is_some());
        for &leaf in &plan.leaves {
            // Map geometry remains visible while imagery streams or is disabled.
            let covered = imagery.then(|| self.cover(leaf)).flatten();
            let source = covered.as_ref().map(|c| c.0);
            let (outer, group, luma) = match covered {
                Some((key, outer, group, luma)) => {
                    esri |= key.source == Source::Esri;
                    keys.push(key);
                    (outer, group, luma)
                }
                None if r.display_mode.uses_map() => (leaf, p.blank(), None),
                None => continue,
            };
            let outline = leaf.corners();
            let project = |frame: &crate::analysis::geo::GeoFrame| outline.map(|(lat, lon)| {
                let s = frame.to_scene(lat, lon);
                [s.x, s.z]
            });
            let corners = project(&geo);
            let centre = glam::Vec2::from(corners[0]).lerp(glam::Vec2::from(corners[2]), 0.5);
            let reach = glam::Vec2::from(corners[0]).distance(glam::Vec2::from(corners[2])) / 2.0;
            // Tiles wholly past the fade skip the per-pixel path test.
            // The nearer edge can change sides as a tile crosses a bend.
            let slack = (ground.half[0] - ground.half[1]).abs();
            let masked = ground.beyond(centre.x, centre.y) - f64::from(reach) < reach_past_kerb + slack;
            let uv = uv_in(leaf, outer);
            if let Some(image) = luma.as_ref().filter(|_| foliage && centre.length() - reach < greenery::grove::REACH) {
                grove.photo(leaf, uv, image);
            }
            if let Some(luma) = luma.filter(|_| (measure || banks) && centre.length() - reach < SNAP_REACH) {
                aligned.add(&corners, uv, luma.clone());
                if measure { photos.add(&project(&raw), uv, luma); }
            }
            let (squares, patches) = p.mesh.of(r, hills.as_ref(), leaf, &corners);
            let steps = if slopes { GroundTile::steps(&corners) } else { 1 };
            if slopes { grids.push(Grid::new(leaf, steps)); }
            leaves.push(Leaf { corners, uv, masked: [f32::from(masked), squares as f32, steps as f32, 0.] });
            // A missing image has a grey stand-in for the vector ground.
            // Leave that part of the roof mosaic transparent.
            if let Some(source) = source.filter(|_| roofs) {
                drawn.push(RoofTile { leaf, source, uv, group: group.clone() });
            }
            // Measure the actual photo, but show only the recorded street
            // until all layers can use the same geographic frame.
            groups.push(GroundTile { group: if preparing { p.blank() } else { group }, corners, squares, steps, visible: true, patches, listed: 0..0 });
        }
        if slopes {
            Grid::join(&mut grids);
            for ((leaf, draw), grid) in leaves.iter_mut().zip(&mut groups).zip(grids) {
                let (steps, edges) = grid.layout();
                draw.steps = steps;
                leaf.masked[2] = steps as f32;
                leaf.masked[3] = edges;
            }
        }
        grove.presence = presence as f32;
        drop(grove);
        // Leaves are nearest first: the covered share opens the haze as tiles stream in.
        let covered = keys.len() as f32 / plan.leaves.len().max(1) as f32;
        r.scenery_haze.report(haze::Source::Imagery, if preparing { 0. } else { geo.quality * covered });
        // Uploading one takes a few milliseconds: not several at a time.
        let starts = if BROWSER_DETAIL && f.playing { 1 } else { DECODING };
        for (key, bytes) in arrived.into_iter().take(starts) {
            if self.decoding.len() >= DECODING || !self.pool.make_room(texture_bytes(256, 256)) {
                break;
            }
            let kit = p.kit.clone();
            self.decode(&kit, key, bytes);
        }

        // The road grid, guard rails and buildings share a registration.
        // Switching the photo on or a sharper tile arriving must not move
        // them. Only a standalone photograph has no vector reference.
        let vectors = f.layers.has(Toggle::RealBuildings) || r.display_mode.uses_map();
        let observation = if measure {
            self.snapped = now;
            self.sampled = mask.asphalt(&aligned).unwrap_or_default();
            let paint = if vectors || photos.0.is_empty() { None } else { estimate(&photos, &lane_edges(f.log, f.time)) };
            // Photo paint can style an observed divider, never place it.
            self.divider = street.filter(|_| !photos.0.is_empty()).and_then(|s| {
                let offset = super::aerial::shared_divider(f.log, f.time)?;
                let fit = crate::scenery::snap::divider(&photos, &mask.points, offset, s.estimate)?;
                Some(Divider {
                    offset,
                    metres: pose.meters,
                    runs: crate::scenery::snap::paint_runs(&photos, &mask.points, offset, fit),
                })
            });
            Observation::measured(paint, r.scenery.road)
        } else if vectors && r.scenery.solved() {
            Observation::measured(None, r.scenery.road)
        } else {
            Observation::Between
        };
        let clock = if vectors { Clock::Replay } else { Clock::Wall };
        if r.scenery.step_snap(f.time, now, trusted, observation, clock) {
            r.request_redraw();
        }

        // Confidence controls off-road coverage and the diagnostic overlay.
        let snap = r.scenery.snap();
        // Acquisition keeps checking for a fix while paused. A visible
        // correction above, or a new tile or fade below, requests a draw.
        if preparing {
            keys.clear();
            self.road = Ease::default();
            self.asphalt = Ease::default();
            self.divider = None;
        } else {
            let mut moving = self.road.step(trust(geo.quality, covered, snap.seen, snap.confidence), now);
            moving |= self.roofs.step(trust(geo.quality, covered, 0.0, 0.0), now);
            moving |= self.asphalt.step(self.sampled, now);
            if moving {
                r.request_redraw();
            }
        }
        let sure = self.road.value;
        self.roof_photo(&p, &geo, roofs.then_some(&mut drawn[..]), now, r);

        let mut uniform = Uniform::zeroed();
        let maps = [r.street_map.near.revision, r.street_map.far.revision];
        for (i, map) in [&r.street_map.near, &r.street_map.far].into_iter().enumerate() {
            if p.drawn[i] == maps[i] { continue; }
            let roads = distance_field(map.texture());
            p.kit.write_part(&p.roads, i as u32, bytemuck::cast_slice(&roads));
            p.kit.write_part(&p.land, i as u32, bytemuck::cast_slice(&map.land.cover));
            p.kit.write_part(&p.kinds, i as u32, bytemuck::cast_slice(&map.land.kinds));
        }
        if p.drawn != maps {
            p.drawn = maps;
            r.request_redraw();
        }
        if !preparing {
            (uniform.map_uv, uniform.far_uv) = (r.street_map.placement(&geo), r.street_map.beyond(&geo));
        }
        if let Some(shared) = &r.pavement {
            (uniform.lanes, uniform.pavement[0]) = (shared.placement, if settled { 2. } else { 1. });
            uniform.pavement[1..].copy_from_slice(&handover.unwrap_or_default());
            // Looking back swaps the sides.
            let [right, left, far] = wake.unwrap_or_default();
            uniform.wake = [0., left, right, far];
        }
        uniform.wake[0] = if settled { 0. } else { still };
        uniform.pose = pose.ground();
        uniform.mask = [ground.points.len() as f32, ground.half[0] as f32, ground.half[1] as f32, feather as f32];
        uniform.road = [SURFACE_FADE[0] as f32, SURFACE_FADE[1] as f32, sure as f32, pose.meters as f32];
        // Off our road the photo covers the stock ground fully once sure.
        let opacity = trusted + (1.0 - trusted) * sure as f32;
        uniform.look = [opacity, if r.night { 1.0 } else { 0.0 }, (radius * FADE[0]) as f32, (radius * FADE[1]) as f32];
        uniform.frontage = frontage;
        if !preparing { p.project_kerbs(r, &mut uniform); }
        if !settled && !preparing {
            if let Some(paving::Placement { rows, field }) = self.paint.borrow_mut().pavement() {
                uniform.markings = rows;
                if p.marked.as_ref().is_none_or(|prev| !Rc::ptr_eq(prev, &field)) {
                    p.kit.write_mask(&p.markings, &field);
                    p.marked = Some(field);
                    r.request_redraw();
                }
            }
        }
        if !settled && f.layers.has(Toggle::Tracks) && !f.layers.has(Toggle::SignalsOnly) && !f.layers.raw_raster() {
            uniform.patches = self.parking.update(f.time, &pose, f.standing);
            uniform.pull_in = super::aerial::frontage::pull_in(&[f.tracks, &f.parked.missing].concat(), f.log.speed.sample(f.time).copied().map(f64::from),
                f.log.motion.sample(f.time).map(|m| f64::from(m.yaw_rate)), super::aerial::frontage::earlier(f.log, f.time, f.pose.as_ref()));
        } else {
            self.parking = Default::default();
        }
        {
            let mut grove = self.grove.borrow_mut();
            grove.pull_in = uniform.pull_in;
            grove.banks.clear();
            if let Some(scan) = r.kerbs.iter().flatten().max_by(|a, b| a.opacity.total_cmp(&b.opacity)).filter(|s| banks && s.opacity > 0.25) {
                let laid = r.pavement.as_ref().and_then(Pavement::laid);
                scan.plant(&mut grove.banks, |centre, behind| {
                    !laid.is_some_and(|l| l.beside(centre.into(), 0.45)) && !super::aerial::frontage::over_parking(uniform.pull_in, centre, 0.45) && aligned.foliage(behind)
                });
            }
        }
        let paint = if preparing || fast || !imagery || f.layers.has(Toggle::SignalsOnly) { 0. } else { snap.confidence as f32 * (1. - still) };
        uniform.asphalt = [self.asphalt.value as f32, paint, 1000., 0.];
        if let Some(d) = &self.divider {
            uniform.asphalt[2] = d.offset;
            uniform.asphalt[3] = (pose.meters - d.metres) as f32;
            uniform.runs = d.runs;
        }
        if paint > 0.25 {
            uniform.paint = super::aerial::painted_offsets(f.log, f.time);
        }
        uniform.overlay[2] = ground.points.iter().map(|p| -p[1]).fold(0., f32::max);
        uniform.overlay[3] = f32::from(street.is_some());
        uniform.overlay[0] = if f.layers.has(Toggle::PerceivedRoad) { sure as f32 } else { 0.0 };
        // Without anisotropy grazing views blur: a slightly finer mip.
        uniform.overlay[1] = if r.gpu.anisotropic { 0.0 } else { -0.5 };
        for (i, point) in ground.points.iter().enumerate() {
            uniform.points[i / 2][(i % 2) * 2..(i % 2) * 2 + 2].copy_from_slice(point);
        }
        uniform.segments = segments(&ground.points);
        // The AP pane has no Layers panel to carry Esri's credit.
        let show_credit = !BROWSER_DETAIL && esri;
        if show_credit {
            self.layout_credit(r, &mut p);
        }
        // The first hill can come up mid-drive.
        if f.layers.has(Toggle::Hills) || groups.iter().any(|t| t.squares > 0) { p.raise(); }
        r.draped = !groups.is_empty();
        if p.draws.len() == groups.len() && show_credit == p.show_credit
            && (uniform, &leaves, &keys) == (self.written.0, &self.written.1, &self.written.2)
        {
            // The land can change under the same leaves.
            for (tile, new) in p.draws.iter_mut().zip(groups) { tile.patches = new.patches; }
            return;
        }
        p.road_photo = uniform.road[2] != 0.;
        p.kit.write(&p.uniform, &uniform);
        p.kit.queue.write_buffer(&p.leaves, 0, bytemuck::cast_slice(&leaves));
        p.draws = groups;
        p.show_credit = show_credit;
        self.written = (uniform, leaves, keys);
        r.request_redraw();
    }
}

/// Replays the road snap on a recording against cached imagery:
/// `FSDVIZ_FSDLOG=drive.fsdv2 FSDVIZ_TILES=dir FSDVIZ_TIMES=59,62 cargo test --release --features native --lib snap_replay -- --ignored --nocapture`.
/// `FSDVIZ_TIMES=a..b` looks every 250 ms like the viewer; `FSDVIZ_PNG=1` writes
/// top-down views. Missing tiles go to `$FSDVIZ_TILES/need.txt` (`url path`
/// per line, z19); fetch them and run again. `FSDVIZ_GOOGLE_SESSION` (from
/// `createSession` with the built-in key) replays on Google imagery.
#[cfg(all(test, feature = "native"))]
mod snap_replay {
    use super::*;
    use crate::analysis::geo::Registration;
    use crate::analysis::pose::{display_pose, poses_at};
    use crate::scenery::tile::{around, google_tile_url, imagery_source};
    use crate::scenery::Google;

    fn recording() -> crate::log::model::Log {
        let bytes = std::fs::read(std::env::var("FSDVIZ_FSDLOG").unwrap()).unwrap();
        let mut builder = crate::log::LogBuilder::new();
        for chunk in bytes.chunks(1 << 20) {
            builder.push(chunk);
        }
        builder.finish().unwrap()
    }

    #[test]
    #[ignore = "needs FSDVIZ_FSDLOG and FSDVIZ_TILES"]
    fn snap_replay() {
        let log = recording();
        let dir = std::path::PathBuf::from(std::env::var("FSDVIZ_TILES").unwrap());
        let times: Vec<f64> = std::env::var("FSDVIZ_TIMES").unwrap().split(',').filter_map(|t| t.parse().ok()).collect();
        let mut registration = Registration::default();
        let mut need = String::new();
        let session = std::env::var("FSDVIZ_GOOGLE_SESSION").ok();
        let google = if session.is_some() { Google::On } else { Google::Off };
        let mut snap = crate::scenery::snap::Snap::default();
        // FSDVIZ_TIMES=a..b: every 250 ms through the lock, as the viewer looks.
        let times = match std::env::var("FSDVIZ_TIMES").unwrap().split_once("..") {
            Some((a, b)) => {
                let (a, b): (f64, f64) = (a.parse().unwrap(), b.parse().unwrap());
                (0..((b - a) * 4.) as usize).map(|i| a + i as f64 * 0.25).collect()
            }
            None => times,
        };
        for t in times {
            let poses = poses_at(&log.poses, &log.route, t);
            let Some(pose) = display_pose(&log, poses, t, false) else { eprintln!("{t}: no pose"); continue };
            let Some(geo) = registration.at(&log.route, poses, Some(&pose), t) else { eprintln!("{t}: no geo"); continue };
            let raw = geo.corrected(0., 0., 0.);
            let (lat, lon) = geo.car();
            let mut photos = Photos::default();
            for tile in around(lat, lon, 90., 19, 64) {
                let source = imagery_source(tile, google);
                let path = dir.join(format!("{source:?}-{}-{}-{}.jpg", tile.z, tile.x, tile.y));
                let Ok(bytes) = std::fs::read(&path) else {
                    let url = match &session {
                        Some(s) => google_tile_url(tile, s, &std::env::var("FSDVIZ_GOOGLE_TILES_KEY").unwrap()),
                        None => source.url(tile, None).unwrap(),
                    };
                    need += &format!("{url} {}\n", path.display());
                    continue;
                };
                let img = image::load_from_memory(&bytes).unwrap().to_rgba8();
                let luma = Rc::new(Luma::from_rgba(img.width(), img.height(), img.as_raw()));
                let corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].map(|(u, v)| {
                    let (lat, lon) = tile.lat_lon(u, v);
                    let s = raw.to_scene(lat, lon);
                    [s.x, s.z]
                });
                photos.add(&corners, [0., 0., 1., 1.], luma);
            }
            let edges = lane_edges(&log, t);
            let e = estimate(&photos, &edges);
            snap.step(t, t * 1000., geo.quality, Observation::Sample(e), Clock::Wall);
            let i = log.lanes.packets.sample(t).unwrap();
            let styles: Vec<_> = log.lanes.packets.items(i).iter().map(|l| (l.ego, l.styles)).collect();
            eprintln!("{t}: {lat:.6},{lon:.6} q={:.2} err={:.1} tiles={} styles={styles:?} → {e:?} snap={:.2}/{:.2}", geo.quality, geo.error, photos.0.len(), snap.right, snap.confidence);
            for edge in &edges {
                let near = edge.points.iter().min_by(|a, b| a[1].abs().total_cmp(&b[1].abs()));
                eprintln!("   edge painted={} x@car={:?} n={}", edge.painted, near.map(|p| p[0]), edge.points.len());
            }
            if std::env::var("FSDVIZ_PNG").is_err() { continue; }
            // Top-down view: x −15..15 m, z −70..20 m at 10 cm; edges red
            // where drawn uncorrected, green where the estimate puts the photo.
            let (w, h) = (300u32, 900u32);
            let mut out = image::RgbImage::new(w, h);
            for py in 0..h {
                for px in 0..w {
                    let (x, z) = (f64::from(px) * 0.1 - 15., f64::from(py) * 0.1 - 70.);
                    let l = photos.luma(x, z).unwrap_or(0.) as u8;
                    out.put_pixel(px, py, image::Rgb([l, l, l]));
                }
            }
            let mut mark = |x: f64, z: f64, c: [u8; 3]| {
                let (px, py) = (((x + 15.) * 10.) as i64, ((z + 70.) * 10.) as i64);
                if (0..i64::from(w)).contains(&px) && (0..i64::from(h)).contains(&py) {
                    out.put_pixel(px as u32, py as u32, image::Rgb(c));
                }
            };
            for edge in &edges {
                for w in edge.points.windows(2) {
                    for s in 0..200 {
                        let f = f64::from(s) / 200.;
                        let p = [w[0][0] + (w[1][0] - w[0][0]) * f, w[0][1] + (w[1][1] - w[0][1]) * f];
                        mark(p[0], p[1], if edge.painted { [255, 0, 0] } else { [255, 160, 0] });
                        if let Some(e) = e {
                            // In uncorrected photo coordinates, lanes sit at x − right.
                            mark(p[0] - e.right + e.yaw.tan() * -p[1], p[1], [0, 255, 0]);
                        }
                    }
                }
            }
            for dz in -10..10 { mark(0., f64::from(dz) * 0.1, [0, 128, 255]); }
            out.save(dir.join(format!("snap-{t}.png"))).unwrap();
        }
        std::fs::write(dir.join("need.txt"), need).unwrap();
    }
}
