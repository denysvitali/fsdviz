//! GPU half of the real buildings (buildings.rs): per tile a placement
//! uniform and a texel per part that says where it stands (buildings_fit.rs),
//! per chunk a vertex and index buffer. Shader: shaders/buildings.wgsl.
use super::bridges_gpu::Bridges;
use super::buildings_fit::{Opening, MOST, OPENINGS, STANDING};
use super::buildings_mesh::{map::SPILL, ChunkMesh, Vertex};
use super::env_gpu::{Binding, Kit, Pipe, Shader};
use super::orthophoto::{self, Orthophoto};
use crate::render::pages::{Page, Pages, Place};
use crate::render::renderer::Painter;
use crate::scenery::TileId;
use glam::{Mat4, Vec3, Vec4};
use std::cell::OnceCell;
use std::ops::Range;
use std::rc::Rc;

const ATTRS: [wgpu::VertexAttribute; 5] =
    wgpu::vertex_attr_array![0 => Float32x3, 1 => Uint16x2, 2 => Snorm8x4, 3 => Unorm8x4, 4 => Uint32];
/// Width of the texture of parts (a texel each).
const ROW: u32 = 256;

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct TileUniform {
    model: [[f32; 4]; 4],
    params: [f32; 4],
    bays: [[[f32; 4]; 3]; OPENINGS],
}

struct Chunk {
    index: usize,
    place: Rc<Place>,
    bounds: Bounds,
    parts: Vec<Part>,
    /// The walls in view that are solid, and those that are hazed.
    shown: [Vec<Range<u32>>; 2],
    casts: Vec<Range<u32>>,
    /// Light on the pavement, drawn over the ground.
    spills: Vec<Range<u32>>,
    /// Metres from the camera.
    distance: f32,
}

impl Chunk {
    /// Binds its page unless the last chunk was in the same.
    fn bind(&self, pass: &mut wgpu::RenderPass<'_>, bound: &mut Option<*const Page>) {
        let page = &self.place.page;
        if bound.replace(Rc::as_ptr(page)) != Some(Rc::as_ptr(page)) {
            pass.set_vertex_buffer(0, page.vertices[0].slice(..));
            pass.set_index_buffer(page.indices.slice(..), wgpu::IndexFormat::Uint32);
        }
    }
}

/// How a building is drawn.
#[derive(Clone, Copy, PartialEq)]
enum Look {
    /// It hides what is behind it.
    Solid,
    /// It fades into the haze, over the ground and the sky.
    Hazed,
    /// One can see through it.
    Open,
}

/// Walls that are fading, or between the camera and the car. Drawn after
/// everything solid, the furthest building first.
struct Open {
    away: f32,
    /// Tile, chunk and part.
    of: (usize, usize, u32),
    indices: Range<u32>,
}

/// Actual mesh extents in tile coordinates. A roof or a long wall can
/// extend well outside the grid cell containing its building's centroid.
struct Bounds {
    centre: Vec3,
    half: Vec3,
}

/// The length of the sun's box (render/light.rs), and how far beside itself
/// a surface may look for its shade: foliage does.
const SHADE: f32 = 125.;
const ASIDE: f32 = 8.;
/// Nearer than this nothing fades, and in recorded light's clearer air
/// (buildings.wgsl).
const FADE_NEAR: [f32; 2] = [150., 220.];

impl Bounds {
    fn new<'a>(vertices: impl IntoIterator<Item = &'a Vertex>) -> Self {
        let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        for v in vertices {
            let p = Vec3::from(v.position);
            lo = lo.min(p);
            hi = hi.max(p);
        }
        // building_world lowers the footings. Allow half a texel of
        // rounding on the raised ground (7.5 steps per metre).
        lo.z -= 0.3 + 0.07;
        hi.z += 0.07;
        Self { centre: (lo + hi) * 0.5, half: (hi - lo) * 0.5 }
    }

    /// `pad`: how far its walls may stand off the mesh, metres.
    /// `rise`: how much lower and higher they may stand.
    fn visible(&self, planes: &[Vec4; 6], pad: f32, rise: [f32; 2]) -> bool {
        self.swept(planes, pad, rise, Vec3::ZERO)
    }

    /// Whether any of it shows on its way along `sweep`.
    fn swept(&self, planes: &[Vec4; 6], pad: f32, rise: [f32; 2], sweep: Vec3) -> bool {
        let half = self.half + Vec3::new(pad, pad, 0.);
        planes.iter().all(|p| {
            p.dot(self.centre.extend(1.)) + p.truncate().abs().dot(half) + (p.z * rise[0]).max(p.z * rise[1]) + p.truncate().dot(sweep).max(0.) >= 0.
        })
    }

    /// Whether a–b passes within `reach` of the box.
    fn crossed(&self, a: Vec3, b: Vec3, reach: f32) -> bool {
        let (lo, hi) = (self.centre - self.half - reach, self.centre + self.half + reach);
        let (mut enter, mut leave) = (0_f32, 1_f32);
        for i in 0..3 {
            let d = b[i] - a[i];
            if d.abs() < 1e-6 {
                if a[i] < lo[i] || a[i] > hi[i] { return false; }
                continue;
            }
            let (s, t) = ((lo[i] - a[i]) / d, (hi[i] - a[i]) / d);
            enter = enter.max(s.min(t));
            leave = leave.min(s.max(t));
        }
        enter <= leave
    }
}

/// The buffers cover a whole block, often much bigger than the shadow
/// map. Preserve the mesher's order (walls blend), including later runs
/// of detail belonging to the same building. Light pools go last, so that
/// no run of walls reaches across one.
struct Part {
    id: u32,
    bounds: Bounds,
    indices: Range<u32>,
    spill: bool,
}

impl Part {
    fn runs(mesh: &ChunkMesh) -> (Vec<u32>, Vec<Self>) {
        let key = |triangle: &[u32; 3]| {
            let id = mesh.vertices[triangle[0] as usize].id;
            (id & 0xfffff, (id >> 20) & 15 == SPILL)
        };
        let (triangles, tail) = mesh.indices.as_chunks::<3>();
        debug_assert!(tail.is_empty());
        let (spills, mut order): (Vec<_>, Vec<_>) = triangles.iter().copied().partition(|t| key(t).1);
        order.extend(spills);
        let mut end = 0;
        let parts = order.chunk_by(|a, b| key(a) == key(b)).map(|run| {
            let start = end;
            end += 3 * run.len() as u32;
            let bounds = Bounds::new(run.iter().flatten().map(|&i| &mesh.vertices[i as usize]));
            let (id, spill) = key(&run[0]);
            Part { id, bounds, indices: start..end, spill }
        }).collect();
        (order.into_flattened(), parts)
    }
}

/// A few extra triangles are cheaper than another WebGL draw. Only
/// bridge short gaps, never extend the first or last surviving range.
/// Without `join` the last part before it is drawn in another way.
fn include(ranges: &mut Vec<Range<u32>>, part: &Part, join: bool) {
    if let Some(last) = ranges.last_mut().filter(|r| join && part.indices.start - r.end <= 768) {
        last.end = part.indices.end;
    } else {
        ranges.push(part.indices.clone());
    }
}

#[test]
fn part_runs_keep_detail_order_and_bridge_only_short_gaps() {
    let mesh = ChunkMesh {
        vertices: [1, 2, 1 | (5 << 20), 1 | (SPILL << 20)].map(|id| Vertex {
            position: [(id & 0xfffff) as f32 * 5., 0., 0.], id, ..Default::default()
        }).to_vec(),
        indices: [3, 0, 1, 2].into_iter().flat_map(|i| [i; 3]).collect(),
    };
    let (indices, parts) = Part::runs(&mesh);
    assert_eq!(indices, [0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 3]);
    assert_eq!(parts.len(), 4);
    assert!(parts[3].spill && !parts[2].spill);
    let mut ranges = vec![];
    let eye = super::meadow::frustum(Mat4::from_translation(Vec3::new(-5., 0., 0.)));
    for part in &parts {
        if !part.spill && part.bounds.visible(&eye, 0., [0.; 2]) {
            include(&mut ranges, part, true);
        }
    }
    let far = Part { indices: 1200..1203, ..parts.into_iter().next().unwrap() };
    include(&mut ranges, &far, true);
    assert_eq!(ranges, [0..9, 1200..1203]);
    include(&mut ranges, &Part { indices: 1206..1209, ..far }, false);
    assert_eq!(ranges[1..], [1200..1203, 1206..1209]);
}

#[test]
fn mesh_can_miss_the_camera_and_still_cast_a_shadow() {
    let mesh = Bounds::new(&[
        Vertex { position: [2., 0., 0.], ..Default::default() },
        Vertex { position: [5., 2., 3.], ..Default::default() },
    ]);
    let sees = |offset| mesh.visible(&super::meadow::frustum(Mat4::from_translation(offset)), 0., [0.; 2]);
    assert!(!sees(Vec3::ZERO));
    assert!(sees(Vec3::new(-3., 0., 0.)));
    // Just the far corner of the roof or the sunken footing.
    assert!(sees(Vec3::new(-5.9, -2.9, -2.9)));
    assert!(sees(Vec3::new(-3., 0., 1.2)));
    assert!(!sees(Vec3::new(-3., 0., 1.4)));
    // Out of view on the right: its shade falls into view, or away from it.
    let shades = |x| mesh.swept(&super::meadow::frustum(Mat4::IDENTITY), 0., [0.; 2], Vec3::new(x, 0., -1.));
    assert!(shades(-1.5) && !shades(-0.5) && !shades(3.));
    // The sight line from above passes over the roof, a low one doesn't.
    let line = |eye| mesh.crossed(eye, Vec3::new(-4., 1., 1.), 0.5);
    assert!(line(Vec3::new(9., 1., 3.)) && !line(Vec3::new(9., 1., 20.)) && !line(Vec3::new(-9., 1., 3.)));
}

struct Tile {
    id: TileId,
    model: Mat4,
    fade: f32,
    /// Some of its walls stand off the map.
    shifted: bool,
    /// Parts that are fading.
    fading: Vec<u32>,
    /// The highest a part stands above the road, metres.
    rise: [f32; 2],
    /// Centre of the car in the scene.
    car: Vec3,
    uniform: wgpu::Buffer,
    /// How each part stands (`stand`), and below that where (`hillside::feet`).
    parts: wgpu::Texture,
    group: wgpu::BindGroup,
    chunks: Vec<Chunk>,
}

#[cfg(any(test, feature = "native"))]
const FACADES: &[u8] = include_bytes!("../../../../assets/landscape/facades.webp");

#[cfg(feature = "native")]
#[derive(Debug, PartialEq)]
enum Atlas { Facades, Palazzo }

#[cfg(feature = "native")]
type Uploads = std::sync::mpsc::Receiver<(Atlas, image::RgbaImage)>;

/// Start during AP warm-up. A separate thread lets the building worker
/// plan incoming tiles while the WebP images decode.
#[cfg(feature = "native")]
fn decode_atlases(limit: u32) -> Option<Uploads> {
    const PALAZZO: &[u8] = include_bytes!("../../../../assets/landscape/palazzo.webp");
    let (tx, uploads) = std::sync::mpsc::sync_channel(2);
    std::thread::Builder::new().name("facades".into()).spawn(move || {
        for (kind, bytes, edge) in [(Atlas::Facades, FACADES, 768), (Atlas::Palazzo, PALAZZO, 1024)] {
            let Ok(image) = crate::render::texture::decode_rgba(bytes, "image/webp", edge.min(limit)) else { continue };
            if tx.send((kind, image)).is_err() { break; }
        }
    }).ok()?;
    Some(uploads)
}

#[cfg(target_arch = "wasm32")]
enum Atlas {
    Idle,
    Loading(super::env_sky::Slot),
    Settled,
}

pub struct BuildingsPainter {
    pages: Pages,
    #[cfg(feature = "native")]
    uploads: Option<Uploads>,
    #[cfg(target_arch = "wasm32")]
    atlas: Atlas,
    #[cfg(target_arch = "wasm32")]
    palazzo_atlas: Atlas,
    facades: wgpu::TextureView,
    palazzo: wgpu::TextureView,
    kit: Kit,
    photo: Rc<Orthophoto>,
    module: Shader,
    layout: wgpu::BindGroupLayout,
    pipelines: Pipelines,
    map_only: bool,
    tiles: Vec<Tile>,
    /// Tile and chunk of the solid ones, nearest first within a tile.
    order: Vec<(usize, usize)>,
    open: Vec<Open>,
    /// Built with the rest: the first bridge comes up mid-drive.
    bridges: Bridges,
    pub visible: bool,
    pub shadows: bool,
}

#[derive(Default)]
struct Pipelines {
    /// Over a photo and on the plain map. The website shows one of them and
    /// builds the other if someone switches: the shader is 100 KB.
    walls: [OnceCell<wgpu::RenderPipeline>; 2],
    shadow: OnceCell<wgpu::RenderPipeline>,
}

fn pipeline(kit: &Kit, module: &Shader, layout: &wgpu::BindGroupLayout, label: &'static str, vs: &'static str, fs: &'static str) -> wgpu::RenderPipeline {
    let buffers = [Some(wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<Vertex>() as u64,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &ATTRS,
    })];
    let pipe = |blend| Pipe { label, module, vs, fs, buffers: &buffers, layout, blend, cull: Some(wgpu::Face::Back), depth_write: true };
    // Blended (with depth): they fade into the haze with distance and in
    // with registration quality, over the aerial imagery, and open up where
    // they hide the car.
    if fs == "fs_shadow" { kit.shadow_pipeline(&pipe(None)) } else { kit.pipeline(&pipe(Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING))) }
}

impl BuildingsPainter {
    pub fn new(kit: Kit, photo: &orthophoto::Link) -> Self {
        let module = kit.module("buildings", concat!(include_str!("../shaders/ortho_sample.wgsl"), include_str!("../shaders/buildings.wgsl"), include_str!("../shaders/buildings_map.wgsl")));
        let mut bindings = vec![(8, Binding::Uniform), (9, Binding::Texture)];
        bindings.extend(orthophoto::BINDINGS);
        bindings.push((14, Binding::Texture));
        bindings.push((15, Binding::Texture));
        let layout = kit.layout("buildings", &bindings);
        let photo = Orthophoto::shared(photo, &kit);
        // The placeholder selects procedural windows until the atlases
        // arrive. Both stay resident across mode and target changes.
        let placeholder = kit.solid([255; 4]);
        BuildingsPainter {
            pages: Pages::new("buildings", &[size_of::<Vertex>()], [128 << 10, 192 << 10]),
            #[cfg(feature = "native")]
            uploads: decode_atlases(kit.device.limits().max_texture_dimension_2d),
            #[cfg(target_arch = "wasm32")]
            atlas: Atlas::Idle,
            #[cfg(target_arch = "wasm32")]
            palazzo_atlas: Atlas::Idle,
            facades: placeholder.clone(),
            palazzo: placeholder,
            bridges: Bridges::new(&kit, &photo), kit, photo, module, layout, pipelines: Default::default(), map_only: false,
            tiles: Vec::new(), order: Vec::new(), open: Vec::new(), visible: false, shadows: false,
        }
    }

    /// Poll even while hidden. Limit the GPU work to one atlas per tick.
    #[cfg(feature = "native")]
    pub fn upload_facade(&mut self) -> bool {
        let Some(rx) = &self.uploads else { return false };
        let (kind, image) = match rx.try_recv() {
            Ok(pair) => pair,
            Err(std::sync::mpsc::TryRecvError::Empty) => return false,
            Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                self.uploads = None;
                return false;
            }
        };
        let texture = self.kit.mips.upload_rgba(&self.kit.device, &self.kit.queue, &image, true);
        let view = texture.create_view(&Default::default());
        match kind {
            Atlas::Facades => self.facades = view,
            Atlas::Palazzo => self.palazzo = view,
        }
        self.rebind();
        true
    }

    /// Bind the facade atlases once for all resident tiles, including those
    /// that loaded before the images. A 1 px texture selects procedural windows.
    #[cfg(target_arch = "wasm32")]
    pub fn load_facades(&mut self) -> bool {
        fn step(kit: &Kit, atlas: &mut Atlas, view: &mut wgpu::TextureView, name: &str, edge: u32) -> (bool, bool) {
            let ready = match atlas {
                Atlas::Idle => {
                    *atlas = Atlas::Loading(super::env_sky::load(kit, name, edge));
                    return (true, false);
                }
                Atlas::Loading(slot) => slot.borrow_mut().take(),
                Atlas::Settled => return (false, false),
            };
            let Some(result) = ready else { return (true, false) };
            *atlas = Atlas::Settled;
            match result {
                Ok(tex) => {
                    *view = tex;
                    (false, true)
                }
                Err(_) => (false, false),
            }
        }
        let (p1, c1) = step(&self.kit, &mut self.atlas, &mut self.facades, "facades", 768);
        let (p2, c2) = step(&self.kit, &mut self.palazzo_atlas, &mut self.palazzo, "palazzo", 1024);
        if c1 || c2 { self.rebind(); }
        p1 || p2
    }

    fn rebind(&mut self) {
        for i in 0..self.tiles.len() {
            let t = &self.tiles[i];
            self.tiles[i].group = self.group(&t.uniform, &t.parts);
        }
    }

    fn group(&self, uniform: &wgpu::Buffer, parts: &wgpu::Texture) -> wgpu::BindGroup {
        let view = parts.create_view(&Default::default());
        let mut entries = vec![(8, uniform.as_entire_binding()), (9, wgpu::BindingResource::TextureView(&view))];
        entries.extend(self.photo.entries());
        entries.push((14, wgpu::BindingResource::TextureView(&self.facades)));
        entries.push((15, wgpu::BindingResource::TextureView(&self.palazzo)));
        self.kit.group("buildings", &self.layout, &entries)
    }

    /// A tile without buildings.
    #[cfg(feature = "native")]
    fn warm_group(&self) -> wgpu::BindGroup {
        let uniform = self.kit.uniform("buildings warm", &<TileUniform as bytemuck::Zeroable>::zeroed());
        self.group(&uniform, &self.kit.field_texture(1, 2, wgpu::TextureFormat::Rgba8Unorm, Some(&STANDING.repeat(2))))
    }

    /// Rebuilds the pipelines when the scene target changed.
    pub fn retarget(&mut self, target: crate::render::renderer::Target) {
        if self.kit.target != target {
            self.kit.target = target;
            self.bridges = Bridges::new(&self.kit, &self.photo);
            self.pipelines = Default::default();
        }
    }

    pub fn bridges(&mut self, over: &super::bridges::Overpasses, model: Mat4, lanes: [f64; 2], fade: f32) {
        self.bridges.update(&self.kit, over, model, lanes, fade);
    }

    fn tile(&mut self, id: TileId) -> Option<&mut Tile> {
        self.tiles.iter_mut().find(|t| t.id == id)
    }

    /// Starts a tile of `parts` parts, all as mapped.
    pub fn add_tile(&mut self, id: TileId, feet: &[[u8; 4]]) {
        self.remove_tile(id);
        let rows = (feet.len() as u32).div_ceil(ROW).max(1);
        let mut bytes = STANDING.repeat((ROW * rows) as usize);
        bytes.extend_from_slice(feet.as_flattened());
        bytes.resize((2 * 4 * ROW * rows) as usize, 0);
        let texture = self.kit.field_texture(ROW, 2 * rows, wgpu::TextureFormat::Rgba8Unorm, Some(&bytes));
        let uniform = self.kit.uniform("buildings tile", &TileUniform { model: glam::Mat4::IDENTITY.to_cols_array_2d(), params: [0.0; 4], bays: Default::default() });
        let group = self.group(&uniform, &texture);
        self.tiles.push(Tile { id, model: Mat4::IDENTITY, fade: 0., shifted: false, fading: vec![], rise: [0.; 2], car: Vec3::ZERO, uniform, parts: texture, group, chunks: Vec::new() });
    }

    pub fn remove_tile(&mut self, id: TileId) {
        self.tiles.retain(|t| t.id != id);
    }

    /// Where the parts stand now.
    pub fn stand(&mut self, id: TileId, fit: &super::buildings_fit::TileFit, raised: &super::hillside::Raised) {
        let Some(t) = self.tiles.iter_mut().find(|t| t.id == id) else { return };
        (t.shifted, t.fading) = (fit.shifted(), fit.fading().collect());
        let size = t.parts.size();
        let mut bytes = vec![0u8; (size.width * size.height / 2 * 4) as usize];
        fit.texels(&mut bytes);
        raised.texels(&mut bytes);
        t.rise = raised.reach();
        self.kit.write_mask(&t.parts, &bytes);
    }

    /// `car`: metres from the rear axle back to the middle of the car.
    pub fn place(&mut self, id: TileId, model: glam::Mat4, fade: f32, window_range: f32, car: f32, openings: &[Opening]) {
        let queue = self.kit.queue.clone();
        if let Some(t) = self.tile(id) {
            (t.model, t.fade, t.car) = (model, fade, Vec3::new(0., 0.9, car));
            let mut u = TileUniform {
                model: model.to_cols_array_2d(), params: [fade, window_range, car, openings.len() as f32],
                bays: Default::default(),
            };
            for (bay, o) in u.bays.iter_mut().zip(openings) {
                *bay = [
                    [o.centre.x, o.centre.y, o.ground, o.part as f32],
                    [o.along.x, o.along.y, o.weight, f32::from(o.canopy)],
                    o.size.extend(0.).to_array(),
                ];
            }
            queue.write_buffer(&t.uniform, 0, bytemuck::bytes_of(&u));
        }
    }

    pub fn add_chunk(&mut self, id: TileId, index: usize, mesh: &ChunkMesh) {
        if mesh.indices.is_empty() {
            return;
        }
        // The one it replaces makes room.
        self.remove_chunk(id, index);
        let (indices, mut parts) = Part::runs(mesh);
        let place = self.pages.add(&self.kit.device, &self.kit.queue, &[bytemuck::cast_slice(&mesh.vertices)], &indices);
        let first = place.indices().start;
        for p in &mut parts { p.indices = p.indices.start + first..p.indices.end + first; }
        if let Some(t) = self.tile(id) {
            t.chunks.push(Chunk { index, place, parts, bounds: Bounds::new(&mesh.vertices),
                shown: Default::default(), casts: Vec::new(), spills: Vec::new(), distance: 0. });
        }
    }

    pub fn remove_chunk(&mut self, id: TileId, index: usize) {
        if let Some(t) = self.tile(id) {
            t.chunks.retain(|c| c.index != index);
        }
    }

    fn walls(&self, map_only: bool) -> &wgpu::RenderPipeline {
        self.pipelines.walls[usize::from(map_only)].get_or_init(|| {
            let (label, fs) = if map_only { ("map buildings", "fs_map_buildings") } else { ("buildings", "fs_buildings") };
            pipeline(&self.kit, &self.module, &self.layout, label, "vs_buildings", fs)
        })
    }

    fn shadow_pipeline(&self) -> &wgpu::RenderPipeline {
        self.pipelines.shadow.get_or_init(|| pipeline(&self.kit, &self.module, &self.layout, "buildings shadow", "vs_buildings_shadow", "fs_shadow"))
    }

    fn chunks(&self) -> impl Iterator<Item = (&Tile, &Chunk)> {
        self.tiles.iter().flat_map(|t| t.chunks.iter().map(move |c| (t, c)))
    }

    fn draw<'a>(&self, pass: &mut wgpu::RenderPass<'_>, pipeline: &wgpu::RenderPipeline, chunks: impl Iterator<Item = (&'a Tile, &'a Chunk)>, ranges: impl Fn(&Chunk) -> &Vec<Range<u32>>) {
        let (mut bound, mut page) = (None, None);
        for (t, c) in chunks {
            let ranges = ranges(c);
            if ranges.is_empty() { continue; }
            if bound.is_none() {
                pass.set_pipeline(pipeline);
            }
            if bound != Some(t.id) {
                bound = Some(t.id);
                pass.set_bind_group(1, &t.group, &[]);
            }
            c.bind(pass, &mut page);
            for range in ranges {
                pass.draw_indexed(range.clone(), 0, 0..1);
            }
        }
    }
}

impl Painter for BuildingsPainter {
    #[cfg(feature = "native")]
    fn warm(&mut self, pass: &mut wgpu::RenderPass<'_>) {
        let group = self.warm_group();
        for map_only in [false, true] {
            super::paint::warm_flat::<Vertex>(&self.kit, pass, self.walls(map_only), &group);
        }
        self.bridges.warm(&self.kit, pass);
    }

    #[cfg(feature = "native")]
    fn warm_shadow(&mut self, pass: &mut wgpu::RenderPass<'_>) {
        super::paint::warm_flat::<Vertex>(&self.kit, pass, self.shadow_pipeline(), &self.warm_group());
        self.bridges.warm_shadow(&self.kit, pass);
    }

    fn cull(&mut self, frame: &crate::render::uniforms::FrameUniform) {
        if !self.visible { return; }
        let map = frame.scenery[1] > 0.5;
        self.map_only = map && frame.scenery[2] == 0.;
        self.open.clear();
        // Light pools follow the terrain directly, independent of their building.
        // Footings can extend to the bed below a bridge even when a
        // building itself stands on the bank.
        let sunk = -super::bridges::hollow::MOST * frame.hollow[0][3];
        let spill = [sunk, 1.02 * super::hillside::MOST * frame.hills[0][3]];
        // `night` and `map_spill` in buildings_map.wgsl.
        let dark = if frame.solar[3] > 0.5 { frame.scenery[3] } else { f32::from(frame.zenith[3] == 1.) };
        let lit = map && dark > 0.03;
        let fade_near = FADE_NEAR[usize::from(self.kit.target.recorded)];
        for (nth, tile) in self.tiles.iter_mut().enumerate().filter(|(_, t)| !t.chunks.is_empty()) {
            // An offscreen building can still cast a shadow across the road.
            let planes = |m| super::meadow::frustum(Mat4::from_cols_array_2d(m) * tile.model);
            let eye = planes(&frame.view_proj);
            let sun = planes(&frame.shadow);
            let pad = if tile.shifted { MOST } else { 0. };
            let inside = tile.model.inverse();
            let shade = inside.transform_vector3(Vec4::from(frame.to_sun).truncate() * -SHADE);
            let around = inside.transform_point3(Vec3::ZERO);
            let [from, to] = [Vec4::from(frame.camera).truncate(), tile.car].map(|p| inside.transform_point3(p));
            let rise = [tile.rise[0].min(sunk), tile.rise[1]];
            // The camera sees all of it on the slope of our road.
            let sloped = |[lo, hi]: [f32; 2]| [lo + frame.grade[2][1], hi + frame.grade[2][2]];
            let all = sloped([rise[0], if map { rise[1].max(spill[1]) } else { rise[1] }]);
            // Walls beside the line of sight stay whole.
            let reach = 2.5 + pad.max(tile.rise[1]).max(-tile.rise[0]);
            for (k, c) in tile.chunks.iter_mut().enumerate() {
                c.shown.iter_mut().for_each(Vec::clear);
                c.casts.clear();
                c.spills.clear();
                let visible = c.bounds.visible(&eye, pad, all);
                let shades = |b: &Bounds| b.visible(&sun, pad, rise) && b.swept(&eye, pad + ASIDE, rise, shade);
                let casts = self.shadows && shades(&c.bounds);
                if !visible && !casts { continue; }
                let hides = c.bounds.crossed(from, to, reach);
                let mut last = None;
                for part in &c.parts {
                    if visible && (!part.spill || lit) && part.bounds.visible(&eye, pad, sloped(if part.spill { spill } else { rise })) {
                        if part.spill {
                            include(&mut c.spills, part, true);
                            continue;
                        }
                        let b = &part.bounds;
                        let end = (b.centre - around).truncate().length() + b.half.truncate().length() + pad;
                        let look = if hides && b.crossed(from, to, reach) || tile.fading.contains(&part.id) {
                            Look::Open
                        } else if tile.fade < 1. || end >= fade_near {
                            Look::Hazed
                        } else {
                            Look::Solid
                        };
                        let join = last.replace(look) == Some(look);
                        if look == Look::Open {
                            // Its balconies go with the building they are on.
                            let of = (nth, k, part.id);
                            let away = self.open.iter().find(|o| o.of == of).map_or_else(|| b.centre.distance(from), |o| o.away);
                            self.open.push(Open { away, of, indices: part.indices.clone() });
                        } else {
                            include(&mut c.shown[look as usize], part, join);
                        }
                    }
                    if casts && !part.spill && shades(&part.bounds) {
                        include(&mut c.casts, part, true);
                    }
                }
                c.distance = (from - c.bounds.centre).abs().max(c.bounds.half).distance(c.bounds.half);
            }
        }
        self.open.sort_by(|a, b| b.away.total_cmp(&a.away));
        self.order.clear();
        for (i, tile) in self.tiles.iter().enumerate() {
            let start = self.order.len();
            self.order.extend((0..tile.chunks.len()).filter(|&c| !tile.chunks[c].shown[Look::Solid as usize].is_empty()).map(|c| (i, c)));
            self.order[start..].sort_by(|a, b| tile.chunks[a.1].distance.total_cmp(&tile.chunks[b.1].distance));
        }
    }

    fn casts_shadow(&self) -> bool {
        self.visible && (self.shadows || self.bridges.visible())
    }

    fn shadow(&self, pass: &mut wgpu::RenderPass<'_>) {
        if self.casts_shadow() {
            if self.shadows {
                self.draw(pass, self.shadow_pipeline(), self.chunks(), |c| &c.casts);
            }
            self.bridges.draw(pass, true);
        }
    }

    fn opaque(&self, pass: &mut wgpu::RenderPass<'_>) {
        if self.visible {
            // Ahead of the ground and the sky, which cost most and are
            // hidden behind them. What blends lets those through.
            let near = self.order.iter().map(|&(t, c)| (&self.tiles[t], &self.tiles[t].chunks[c]));
            self.draw(pass, self.walls(self.map_only), near, |c| &c.shown[Look::Solid as usize]);
            self.bridges.lanes(pass);
        }
    }

    fn blend(&self, pass: &mut wgpu::RenderPass<'_>) {
        if self.visible {
            self.draw(pass, self.walls(self.map_only), self.chunks(), |c| &c.shown[Look::Hazed as usize]);
            self.draw(pass, self.walls(self.map_only), self.chunks(), |c| &c.spills);
            if !self.open.is_empty() { pass.set_pipeline(self.walls(self.map_only)); }
            let mut page = None;
            for Open { of: (tile, chunk, _), indices, .. } in &self.open {
                let (t, c) = (&self.tiles[*tile], &self.tiles[*tile].chunks[*chunk]);
                pass.set_bind_group(1, &t.group, &[]);
                c.bind(pass, &mut page);
                pass.draw_indexed(indices.clone(), 0, 0..1);
            }
            self.bridges.draw(pass, false);
        }
    }
}

#[cfg(all(test, feature = "native"))]
#[test]
fn native_facade_worker_returns_each_atlas_once_at_the_browser_resolution() {
    let uploads = decode_atlases(2048).unwrap();
    let loaded = uploads.into_iter().map(|(kind, image)| (kind, image.dimensions())).collect::<Vec<_>>();
    assert_eq!(loaded, [(Atlas::Facades, (768, 768)), (Atlas::Palazzo, (1024, 1024))]);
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
