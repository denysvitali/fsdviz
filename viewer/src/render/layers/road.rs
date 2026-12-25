//! The road (port of scene.ts `staticRoad` and surface.ts): the relief
//! bank and floor shaded from four registered scans (road_gpu.rs), the
//! paint slots (paint.rs) and, in Fast rendering while playing, the CPU
//! road view drawn as the background (`analysis::road_view`). Fits under
//! the environment (env.rs): the road owns y ≥ −0.014 m within 128 m, the
//! town sidewalks follow `EnvState`.
//!
//! Per frame, as `staticRoad.update`: the scans bracketing the replay time
//! (`Timeline::brackets`) fill the front pair, `rear_window` the rear pair;
//! a slot is re-encoded only when its key changes (playback reuses the
//! future scan as the next interval's current one), then every slot is
//! registered to the current pose. Full also prepares the next anchor
//! (`read_ahead`, one channel per idle frame) and refines the relief mesh to the
//! view. With no recorded scans, one world section supplies a registered
//! mesh, its inferred markings, tyre wear and raised roadside edges.
use super::barriers::Barriers;
use super::env_gpu::{Binding, Kit, Shader};
use super::env_light::sky_alignment;
use super::horizon_gpu::Skyline;
use super::paint::{FlatUniform, PaintGpu, PaintSlot, PaintSource, Pooled};
use super::parking::ParkingPaint;
use super::road_gpu::{RoadUniform, SurfaceGpu};
use super::road_maps::{self, RoadMaps, SharedCpuMaps, SharedMaps};
use super::road_wear::WearGpu;
use crate::analysis::crossings::Crossings;
use crate::analysis::footprints::footprints;
use crate::analysis::manoeuvre::manoeuvring;
use crate::analysis::pose::{relative, PoseSample};
use crate::analysis::read_ahead::next_request;
use crate::analysis::relief::{Frustum, ReliefLayer, ReliefMesh};
use crate::analysis::road_paint::{paint_rules, PaintRules};
use crate::analysis::road_view::{RoadView, Scenery, View as RoadViewCamera};
use crate::analysis::scan_worker;
use crate::analysis::surface::Surface;
use crate::analysis::terrain::{Brackets, Key, ScanAverages, ScanChannel, Timeline, COUNT, HEIGHT, WIDTH};
use crate::analysis::world::{Section, World};
use crate::render::camera::View;
use crate::render::frame::{Frame, SceneLayer, Toggle};
use crate::render::quality::{Quality, SceneryDetail};
use super::{laid::{self, Laid}, live_lanes::LiveLanes, pavement::Paved};
use crate::{render::renderer::Pavement, ui::layers::Light};
use crate::render::renderer::{Painter, Renderer};
use std::cell::{Cell, RefCell};
use std::rc::Rc;

/// What the environment decided this frame, for other layers.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EnvState {
    /// Built-up share outdoors 0..1.
    pub urban: f64,
    /// Ground beside the road per side (left, right): 1 street, 0 open
    /// field that keeps its verge (town.rs fields).
    pub sides: [f64; 2],
    /// Optional illustrated landscape around the road.
    pub landscape: bool,
}

/// The environment's decisions (settlement and town fields), shared
/// by env.rs (None until it first runs: open country).
pub type EnvLink = Rc<Cell<Option<EnvState>>>;

/// Fast rendering's background while playing (paint.wgsl `fs_backdrop`).
struct Backdrop {
    layout: wgpu::BindGroupLayout,
    pipeline: wgpu::RenderPipeline,
    module: Shader,
    sampler: wgpu::Sampler,
    texture: Option<(wgpu::Texture, wgpu::BindGroup)>,
}

impl Backdrop {
    fn new(kit: &Kit) -> Backdrop {
        let module = kit.paint_module();
        let layout = kit.layout("road backdrop", &[(11, Binding::Texture), (12, Binding::Sampler)]);
        let pipeline = Self::build(kit, &module, &layout);
        let sampler = kit.device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("road backdrop"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        Backdrop { layout, pipeline, module, sampler, texture: None }
    }

    fn build(kit: &Kit, module: &Shader, layout: &wgpu::BindGroupLayout) -> wgpu::RenderPipeline {
        let layout = kit.device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("road backdrop"),
            bind_group_layouts: &[Some(&kit.res.frame_layout), Some(layout)],
            immediate_size: 0,
        });
        crate::render::gpu::render_pipeline(&kit.device, &wgpu::RenderPipelineDescriptor {
            label: Some("road backdrop"),
            layout: Some(&layout),
            vertex: wgpu::VertexState { module: module.module(kit.target), entry_point: Some("vs_backdrop"), compilation_options: Default::default(), buffers: &[] },
            fragment: Some(wgpu::FragmentState {
                module: module.module(kit.target),
                entry_point: Some("fs_backdrop"),
                compilation_options: Default::default(),
                targets: &[Some(kit.target.format.into())],
            }),
            primitive: Default::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: crate::render::gpu::DEPTH,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState { count: kit.target.samples, ..Default::default() },
            multiview_mask: None,
            cache: None,
        })
    }

    fn upload(&mut self, kit: &Kit, rgba: &[u8], w: u32, h: u32) {
        let size = wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 };
        if self.texture.as_ref().is_none_or(|(t, _)| t.size() != size) {
            let texture = kit.device.create_texture(&wgpu::TextureDescriptor {
                label: Some("road view"),
                size,
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Rgba8UnormSrgb,
                usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
                view_formats: &[],
                texture_binding_view_dimension: None,
            });
            let view = texture.create_view(&Default::default());
            let group = kit.group(
                "road backdrop",
                &self.layout,
                &[(11, wgpu::BindingResource::TextureView(&view)), (12, wgpu::BindingResource::Sampler(&self.sampler))],
            );
            self.texture = Some((texture, group));
        }
        if let Some((t, _)) = &self.texture {
            kit.queue.write_texture(
                t.as_image_copy(),
                rgba,
                wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(4 * w), rows_per_image: None },
                size,
            );
        }
    }

    fn bytes(&self) -> u64 {
        self.texture.as_ref().map_or(0, |(t, _)| u64::from(t.width()) * u64::from(t.height()) * 4)
    }
}

/// The GPU half, called by the renderer inside its passes.
struct RoadPainter {
    kit: Kit,
    surface: SurfaceGpu,
    paint_gpu: PaintGpu,
    paint: [PaintSlot; 2],
    /// Markings read from the surface scans.
    memory: PaintSlot,
    wear: WearGpu,
    backdrop: Backdrop,
    skyline: Option<Skyline>,
    /// Fast while playing: the CPU road view replaces floor and bank.
    projected: bool,
}

impl Painter for RoadPainter {
    #[cfg(feature = "native")]
    fn warm(&mut self, pass: &mut wgpu::RenderPass<'_>) {
        self.surface.warm_paving(pass);
        self.paint[0].warm(&self.paint_gpu, pass);
        self.wear.warm(&self.kit, pass);
        if let Some(skyline) = &self.skyline {
            skyline.warm(&self.kit, pass);
        }
    }

    fn opaque(&self, pass: &mut wgpu::RenderPass<'_>) {
        if !self.projected {
            self.surface.draw(pass);
        }
    }

    fn sky(&self, pass: &mut wgpu::RenderPass<'_>) -> bool {
        let Some((_, group)) = self.backdrop.texture.as_ref().filter(|_| self.projected) else { return false };
        pass.set_pipeline(&self.backdrop.pipeline);
        pass.set_bind_group(1, group, &[]);
        pass.draw(0..3, 0..1);
        true
    }

    fn blend(&self, pass: &mut wgpu::RenderPass<'_>) {
        if let Some(skyline) = &self.skyline {
            skyline.draw(pass);
        }
        self.wear.draw(pass);
        for slot in self.paint.iter().chain([&self.memory]) {
            slot.draw(&self.paint_gpu, pass);
        }
    }
}

/// Inputs of the surface and paint (scene.ts redraws the road on change).
#[derive(Clone, Copy, PartialEq)]
struct Inputs {
    time: f64,
    records: u64,
    layers: crate::render::frame::Layers,
    quality: Quality,
    landscape: bool,
    /// The map, its sidewalks, the houses, the registration and the hills.
    /// The walls and the laid road follow them, and they may arrive while
    /// paused.
    around: [u64; 5],
    /// The map covers what a scan does.
    covered: bool,
    hills: [[f32; 4]; 2],
}

/// Inputs of the camera-dependent work (relief refinement, road view).
#[derive(Clone, Copy, PartialEq)]
struct ViewKey {
    view_proj: glam::Mat4,
    size: (u32, u32),
    inputs: Inputs,
    env: EnvState,
    mounts: [f32; 4],
    lamps: [u8; 4],
    projected: bool,
    vertex_paving: bool,
    /// `Grade::reach`.
    slope: [f32; 2],
    maps: u32,
}

/// The average in a slot: the scan it is registered to and its version
/// ([`Key`]). A new scan also changes the averages of the ones before it.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Held {
    scan: u32,
    id: u32,
}

impl From<Key> for Held {
    fn from(k: Key) -> Self {
        Self { scan: k.first, id: k.id }
    }
}

/// The analysis half for one quality (Fast reads anchors directly).
struct Analysis {
    live: bool,
    averages: ScanAverages,
    surface: Surface,
    relief: Option<ReliefMesh>,
    slots: [Option<Held>; 4],
    /// A slot waits for its latest average.
    refining: bool,
    /// This frame averaged a scan.
    encoded: bool,
    estimate: Option<(u64, bool)>,
    /// The estimate the first slot holds.
    drawn: Option<(u64, bool)>,
    bank: Option<(u64, bool)>,
    pixels: Vec<u8>,
    area: Vec<u8>,
    scratch: Vec<u8>,
    crossings: Crossings,
}

impl Analysis {
    fn new(fast: bool, live: bool) -> Analysis {
        Analysis {
            live,
            averages: ScanAverages::new(fast),
            surface: Surface::for_scene(fast, live),
            relief: (!fast).then(ReliefMesh::default),
            slots: [None; 4],
            refining: false,
            encoded: false,
            estimate: None,
            drawn: None,
            bank: None,
            pixels: vec![0; COUNT],
            area: vec![0; COUNT],
            scratch: vec![0; COUNT],
            crossings: Crossings::default(),
        }
    }
}

#[cfg(target_arch = "wasm32")]
type ReadyBlock = (crate::log::block::Block, Option<Rc<Vec<u8>>>);

#[cfg(target_arch = "wasm32")]
#[derive(Default)]
struct RasterLoader {
    ready: Rc<RefCell<Vec<ReadyBlock>>>,
    in_flight: std::collections::HashSet<u64>,
    failed: std::collections::HashSet<u64>,
    had_miss: bool,
    scratch: Vec<u8>,
}

#[cfg(target_arch = "wasm32")]
impl RasterLoader {
    fn reset(&mut self) {
        self.ready.borrow_mut().clear();
        self.in_flight.clear();
        self.failed.clear();
        self.had_miss = false;
    }

    fn drain(&mut self, log: &crate::log::model::Log) -> (bool, bool) {
        let done: Vec<_> = self.ready.borrow_mut().drain(..).collect();
        let (mut rasters, mut contours) = (false, false);
        for (block, result) in done {
            self.in_flight.remove(&block.physical);
            match result {
                Some(data) => {
                    let (r, c) = extract_block_data(log, block, &data, &mut self.scratch);
                    rasters |= r;
                    contours |= c;
                }
                None => {
                    self.failed.insert(block.physical);
                }
            }
        }
        (rasters, contours)
    }

    fn fetch(&mut self, file: &crate::render::frame::RecordFile, log: &crate::log::model::Log, time: f64, playing: bool, signals_only: bool) {
        let mut targets = log.raster_cache.take_wanted();
        targets.extend(log.contour_cache.take_wanted());
        if !targets.is_empty() {
            self.had_miss = true;
        }
        // Prefetch a few seconds around the playhead so sequential playback stays hit-free.
        let back = if playing { 0.5 } else { 1.5 };
        let until = time + if playing { 6.0 } else { 2.5 };
        if !signals_only {
            if let Some(start) = log.raster.index_at((time - back).max(0.0)) {
                let mut i = start;
                while i < log.raster.len() && log.raster.time(i) <= until {
                    let scan = log.raster.value(i);
                    for blob in [Some(scan.value), scan.area].into_iter().flatten() {
                        if let Some((offset, _)) = blob.record() {
                            if !log.raster_cache.contains(offset) {
                                targets.push(offset);
                            }
                        }
                    }
                    i += 1;
                }
            }
        }
        if let Some(start) = log.proximity_records.index_at((time - back).max(0.0)) {
            let mut i = start;
            let mut skip_before = 0u64;
            while i < log.proximity_records.len() && log.proximity_records.time(i) <= until {
                if let Some((offset, _)) = log.proximity_records.value(i).record() {
                    if offset >= skip_before && !log.contour_cache.contains(offset) {
                        targets.push(offset);
                        if let Some(b) = crate::log::block::lookup(&log.blocks, offset) {
                            skip_before = b.logical + b.size as u64;
                        }
                    }
                }
                i += 1;
            }
        }
        // A seek waits for all that the roadside remembers (barriers/memory.rs).
        let most = if playing { 2 } else { 5 };
        for offset in targets {
            if self.in_flight.len() >= most {
                break;
            }
            let Some(block) = crate::log::block::lookup(&log.blocks, offset) else { continue };
            if self.in_flight.contains(&block.physical) || self.failed.contains(&block.physical) {
                continue;
            }
            self.in_flight.insert(block.physical);
            let (file, ready) = (file.clone(), self.ready.clone());
            wasm_bindgen_futures::spawn_local(async move {
                let res = file.read_block(offset).await.ok().map(|(_, data)| data);
                ready.borrow_mut().push((block, res));
            });
        }
    }
}

#[cfg(target_arch = "wasm32")]
fn extract_block_data(
    log: &crate::log::model::Log,
    block: crate::log::block::Block,
    data: &[u8],
    scratch: &mut Vec<u8>,
) -> (bool, bool) {
    let end = block.logical + block.size as u64;
    let n = log.raster.len();
    let mut lo = 0;
    let mut hi = n;
    while lo < hi {
        let mid = lo + (hi - lo) / 2;
        if log.raster.value(mid).value.record().map_or(0, |(o, _)| o) < block.logical {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    let mut rasters = false;
    for i in lo.saturating_sub(2)..n {
        let scan = log.raster.value(i);
        if scan.value.record().is_some_and(|(o, _)| o >= end) {
            break;
        }
        for blob in [Some(scan.value), scan.area].into_iter().flatten() {
            let crate::log::model::Blob::Record { offset, size, start, len } = blob else { continue };
            if offset < block.logical || offset + u64::from(size) > end {
                continue;
            }
            let Ok(record) = block.record(data, offset, size as usize) else { continue };
            let Ok(payload) = crate::log::decode::record_payload(record, scratch) else { continue };
            if let Some(bytes) = payload.get(start as usize..start as usize + len as usize) {
                log.raster_cache.insert(offset, bytes);
                rasters = true;
            }
        }
    }
    // Type 15 proximity contours live in the same 2-second blocks: extract them for free.
    let pn = log.proximity_records.len();
    let (mut lo, mut hi) = (0, pn);
    while lo < hi {
        let mid = lo + (hi - lo) / 2;
        if log.proximity_records.value(mid).record().map_or(0, |(o, _)| o) < block.logical {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    let mut contours = false;
    for i in lo..pn {
        let crate::log::model::Blob::Record { offset, size, start, len } = *log.proximity_records.value(i) else { continue };
        if offset >= end {
            break;
        }
        if offset < block.logical || offset + u64::from(size) > end {
            continue;
        }
        let Ok(record) = block.record(data, offset, size as usize) else { continue };
        let Ok(payload) = crate::log::decode::record_payload(record, scratch) else { continue };
        if let Some(bytes) = payload.get(start as usize..start as usize + len as usize) {
            if let Some(parsed) = crate::log::decode::parse_contour(bytes) {
                log.contour_cache.insert(offset, parsed);
                contours = true;
            }
        }
    }
    (rasters, contours)
}

pub struct Road {
    painter: Option<Rc<RefCell<RoadPainter>>>,
    maps: Option<SharedMaps>,
    cpu_maps: Option<SharedCpuMaps>,
    env: EnvLink,
    parking: Rc<RefCell<ParkingPaint>>,
    timeline: Timeline,
    world: World,
    #[cfg(target_arch = "wasm32")]
    rasters: RasterLoader,
    section: Option<Section>,
    paved: Option<Paved>,
    /// Coverage of the lanes shown, its placement in the scene, and whether
    /// it holds still on the ground.
    seen: Option<([f32; 4], bool)>,
    barriers: Barriers,
    rules: PaintRules,
    /// The recording's road, built in bands around the current pose.
    laid: Laid,
    lanes: LiveLanes,
    /// The last frame put off laying the road for a new section.
    waited: bool,
    analysis: Option<Analysis>,
    inputs: Option<Inputs>,
    view_key: Option<ViewKey>,
    /// Surface state the relief mesh was refined for.
    shown: bool,
    /// The map covers the scans and the floor below them.
    unseen: bool,
    pose: Option<PoseSample>,
    road_view: RoadView,
}

/// Two five-tap box passes per axis give a triangular kernel at 3 px/m.
/// Suppress small holes and ragged contours without thresholding
/// uncertain observations into hard curbs.
/// The two work buffers already belong to the scan decoder.
fn live_coverage(layer: &mut crate::analysis::surface::Layer, area: &[u8], work: &mut [u8], scratch: &mut [u8]) {
    const R: usize = 2;
    const SIDE: u16 = 2 * R as u16 + 1;
    // Five loads a pixel: unlike a running sum they fit in vectors.
    fn along(src: &[u8], dst: &mut [u8]) {
        let mut wide = [0u16; WIDTH + 2 * R];
        for (row, out) in src.as_chunks::<WIDTH>().0.iter().zip(dst.as_chunks_mut::<WIDTH>().0) {
            wide[..R].fill(row[0].into());
            wide[R..].iter_mut().zip(row).for_each(|(w, &v)| *w = v.into());
            wide[R + WIDTH..].fill(row[WIDTH - 1].into());
            for x in 0..WIDTH {
                out[x] = ((wide[x] + wide[x + 1] + wide[x + 2] + wide[x + 3] + wide[x + 4] + R as u16) / SIDE) as u8;
            }
        }
    }
    // Sums of whole rows, so this too reads and writes in memory order.
    fn across(src: &[u8], dst: &mut [u8]) {
        let row = |y: usize| &src[y * WIDTH..(y + 1) * WIDTH];
        let mut sums = [0u16; WIDTH];
        for y in 0..SIDE as usize {
            for (sum, &v) in sums.iter_mut().zip(row(y.saturating_sub(R))) { *sum += u16::from(v); }
        }
        for (y, out) in dst.chunks_exact_mut(WIDTH).enumerate() {
            let (enter, leave) = (row((y + R + 1).min(HEIGHT - 1)), row(y.saturating_sub(R)));
            for (((o, sum), &a), &b) in out.iter_mut().zip(&mut sums).zip(enter).zip(leave) {
                *o = ((*sum + R as u16) / SIDE) as u8;
                *sum = *sum + u16::from(a) - u16::from(b);
            }
        }
    }
    along(area, scratch);
    across(scratch, work);
    along(work, scratch);
    across(scratch, work);
    for (pixel, &inverse) in layer.data.as_chunks_mut::<4>().0.iter_mut().zip(work.iter()) {
        *pixel = u32::from(240u8.saturating_sub(inverse)).to_le_bytes();
    }
    layer.version = layer.version.wrapping_add(1);
}

/// Which slot of a pair shows `a`: the one that already holds its scan.
fn swap(p: Option<&Brackets>, slots: &[Option<Held>; 4], base: usize) -> usize {
    let holds = |slot: usize, k: &Key| slots[slot].is_some_and(|h| h.scan == k.first);
    match p {
        Some(p) if holds(base, &p.a) => 0,
        Some(p) if holds(base + 1, &p.a) || (holds(base, &p.b) && p.b.first != p.a.first) => 1,
        _ => 0,
    }
}

impl Road {
    pub fn new(env: EnvLink, parking: Rc<RefCell<ParkingPaint>>) -> Road {
        Road {
            painter: None,
            maps: None,
            cpu_maps: None,
            env,
            parking,
            timeline: Timeline::default(),
            world: World::default(),
            #[cfg(target_arch = "wasm32")]
            rasters: RasterLoader::default(),
            section: None,
            paved: None,
            seen: None,
            barriers: Barriers::default(),
            rules: paint_rules(None),
            laid: Default::default(),
            lanes: Default::default(),
            waited: false,
            analysis: None,
            inputs: None,
            view_key: None,
            shown: false,
            unseen: false,
            pose: None,
            road_view: RoadView::default(),
        }
    }

    /// The lines at the live edge, pooled from the scans so far. False where
    /// there are none to pool: then the packet's own are drawn.
    fn live_paint(&mut self, kit: &Kit, p: &mut RoadPainter, f: &Frame, pose: &PoseSample, newest: &Key, changed: &mut bool) -> bool {
        /// Metres of road behind that tell a cycle lane by its dashes.
        const KNOWN: f64 = 80.;
        let (Some(a), log, tl) = (self.analysis.as_mut(), f.log, &self.timeline) else { return false };
        let [front, rear] = &mut p.paint;
        let Some((fit, new)) = self.lanes.follow(log, tl, newest, pose, f.time, f.playing) else { return false };
        let fit = fit.clone();
        if new || !front.fitted {
            let explicit = f.layers.has(Toggle::Crossings);
            let confirm = !explicit && !f.layers.has(Toggle::Parking) && manoeuvring(log, f.time) == 0.;
            let crossing = fit.key.filter(|k| confirm || explicit && log.raster.value(tl.scan(k).raster as usize).feature.is_some());
            let run = crate::analysis::pose::through(&log.poses, f.time);
            let run = &run[run.iter().rposition(|p| p.gap).unwrap_or(0)..];
            let dashes = [laid::short_dashes(log, run, pose.meters - KNOWN..pose.meters)];
            let src = PaintSource {
                log, tl, averages: &mut a.averages, crossings: &mut a.crossings, confirm, rules: self.rules, scratch: &mut a.scratch, seam: None,
                fitted: Some(Pooled { fit: &fit, before: self.lanes.before(), dashes: &dashes }),
            };
            let points = fit.key.and_then(|k| tl.scan(&k).points).or(Some(0));
            front.update(kit, src, points, Some(fit.origin), None, crossing.as_ref());
            *changed = true;
        }
        front.uniform_value.place = FlatUniform::place(relative(Some(&fit.origin), Some(pose)));
        let left = 0.5 * self.lanes.left(f.time) as f32;
        *changed |= front.uniform_value.paint != [left, 0., 0., 0.];
        front.uniform_value.paint = [left, 0., 0., 0.];
        let visible = front.count() > 0;
        *changed |= front.visible != visible || rear.visible;
        (front.visible, rear.visible) = (visible, false);
        true
    }

    /// Drops the analysis and tiles a quality or look switch invalidates.
    fn forget_surface(&mut self) {
        self.analysis = None;
        self.paved = None;
        self.seen = None;
        self.maps = None;
        self.cpu_maps = None;
        self.inputs = None;
        self.view_key = None;
    }

    /// GPU bytes held by the road (surface, tiles, paint, road view).
    pub fn bytes(&self) -> u64 {
        let maps = self.maps.as_ref().map_or(0, |m| m.borrow().bytes);
        let outline = self.paved.as_ref().map_or(0, |p| p.pixels.len() as u64);
        maps + outline + self.painter.as_ref().map_or(0, |p| {
            let p = p.borrow();
            p.surface.bytes() + p.paint.iter().chain([&p.memory]).map(PaintSlot::bytes).sum::<u64>() + p.wear.bytes() + p.backdrop.bytes()
                + p.skyline.as_ref().map_or(0, Skyline::bytes)
        })
    }

    /// Scenery tiles the browser couldn't decode.
    pub fn missing(&self) -> Vec<&'static str> {
        self.maps.as_ref().map_or(vec![], |m| m.borrow().missing.clone())
    }

    fn env(&self) -> EnvState {
        self.env.get().unwrap_or_default()
    }

    /// scene.ts `staticRoad.update`'s surface half: fills and registers the
    /// four slots. Returns the front brackets when the surface shows.
    /// While playing, a slot keeps an outdated average of its scan until a
    /// frame has nothing else to average: two at once miss a frame. Leaves
    /// them all as they are where nothing shows them (`unseen`).
    fn surfaces(a: &mut Analysis, tl: &Timeline, f: &Frame, pose: Option<&PoseSample>, show: bool, unseen: bool) -> Option<Brackets> {
        let log = f.log;
        let pair = if !show {
            None
        } else if a.live {
            tl.live_brackets(log, f.time, pose)
        } else {
            tl.brackets(log, f.time, pose)
        };
        let rear = pair.and_then(|_| tl.rear_window(pose));
        let front_slot = swap(pair.as_ref(), &a.slots, 0);
        let rear_slot = swap(rear.as_ref(), &a.slots, 2);
        let (front_mix, back_mix) = (pair.map_or(0.0, |p| p.mix), rear.map_or(0.0, |p| p.mix));
        a.surface.blend(
            if front_slot == 1 { 1.0 - front_mix } else { front_mix },
            if rear_slot == 1 { 1.0 - back_mix } else { back_mix },
            if rear.is_some() { 1.0 } else { 0.0 },
        );
        let contours = f.layers.has(Toggle::Contours);
        a.refining = false;
        a.encoded = false;
        if unseen { return pair; }
        let mut outdated = vec![];
        for slot in 0..4 {
            let history = slot >= 2;
            let source = if history { rear } else { pair };
            let current = slot == if history { 2 + rear_slot } else { front_slot };
            let Some(s) = source else { continue };
            let key = if current { s.a } else { s.b };
            let alpha = if current { 1.0 - s.mix } else { s.mix };
            if !contours || alpha <= 0.0 {
                continue;
            }
            match a.slots[slot] {
                Some(held) if held == key.into() => {}
                Some(held) if f.playing && held.scan == key.first => outdated.push((slot, key)),
                _ => Self::encode(a, tl, log, slot, &key),
            }
            a.surface.align(slot, pose, tl.scan(&key).pose.as_ref());
        }
        if let Some((slot, key)) = outdated.first().filter(|_| !a.encoded) {
            Self::encode(a, tl, log, *slot, key);
            outdated.remove(0);
        }
        a.refining = !outdated.is_empty();
        pair
    }

    fn encode(a: &mut Analysis, tl: &Timeline, log: &crate::log::model::Log, slot: usize, key: &Key) {
        a.slots[slot] = Some((*key).into());
        a.encoded = true;
        let scan = tl.scan(key);
        let area_res = if log.raster.value(scan.raster as usize).area.is_some() {
            Some(a.averages.read(ScanChannel::Area, log, tl, key, &mut a.area))
        } else {
            None
        };
        let has_area = matches!(area_res, Some(Ok(())));
        if matches!(area_res, Some(Err(_))) && log.raster_cache.has_wanted() {
            a.slots[slot] = None;
        }
        if a.live && has_area {
            // A tracked object is not a new patch of asphalt. Leave the
            // original mask intact and let the contact shadow seat the tyres.
            live_coverage(&mut a.surface.layers[slot], &a.area, &mut a.pixels, &mut a.scratch);
            return;
        }
        if a.averages.read(ScanChannel::Pixels, log, tl, key, &mut a.pixels).is_err() {
            if log.raster_cache.has_wanted() {
                a.slots[slot] = None;
            }
            a.pixels.fill(0);
        }
        let t = key.time;
        let tracks = log.tracks.sample(t).map_or(&[][..], |i| log.tracks.items(i));
        if has_area {
            let bays = log.autopark.sample(t).map_or(&[][..], |i| log.autopark.items(i));
            let speed = log.speed.sample(t).map(|&v| f64::from(v));
            let yaw = log.motion.sample(t).map(|m| f64::from(m.yaw_rate));
            footprints(&mut a.area, tracks, bays, Some(&mut a.pixels), speed, yaw);
        }
        let points = scan.points.map(|p| (&log.points, p as usize));
        a.surface.update(slot, &a.pixels, tracks, points, has_area.then_some(&a.area[..]));
        if a.live {
            // Edge-only scans use the existing connected-road estimate.
            for (v, p) in a.area.iter_mut().zip(a.surface.layers[slot].data.chunks_exact(4)) {
                *v = p[1].saturating_mul(2).min(240);
            }
            live_coverage(&mut a.surface.layers[slot], &a.area, &mut a.pixels, &mut a.scratch);
        }
    }

    /// Fills the first slot from the lanes where there is no scan.
    fn estimated(a: &mut Analysis, gpu: &mut SurfaceGpu, f: &Frame, s: &Section) -> bool {
        let layer = &mut a.surface.layers[0];
        let landscape = a.estimate.is_some_and(|(_, landscape)| landscape);
        if a.drawn != a.estimate {
            if landscape {
                super::lane_road::estimate(&mut a.area, f.log, s);
                super::lane_road::encode(layer, &a.area, &mut a.pixels);
            } else {
                super::lane_road::flat(layer, f.log, s, &mut a.area, &mut a.pixels);
            }
            a.slots[0] = None;
            a.drawn = a.estimate;
        }
        a.surface.align(0, f.pose.as_ref(), Some(&s.origin));
        if landscape { return false; }
        let layer = &mut a.surface.layers[0];
        super::lane_road::aprons(layer, f.tracks, &mut a.area, &mut a.pixels).is_some_and(|part| gpu.patch(0, layer, part))
    }

    /// Paints the laid road with the front slot alone.
    fn lay(laid: &Laid, kit: &Kit, p: &mut RoadPainter, f: &Frame, pose: &PoseSample, rules: PaintRules, changed: &mut bool) -> bool {
        let shown = [Toggle::Lanes, Toggle::Crossings].map(|t| f.layers.has(t));
        let [front, rear] = &mut p.paint;
        let Some((origin, new)) = front.laid(kit, laid, pose, rules, shown) else { return false };
        front.uniform_value.place = FlatUniform::place(relative(Some(&origin), Some(pose)));
        front.uniform_value.paint = [0.; 4];
        let visible = front.count() > 0;
        *changed |= new || front.visible != visible || rear.visible;
        (front.visible, rear.visible) = (visible, false);
        true
    }

    /// scene.ts's paint half: per slot, the nearer scan's lines (or the
    /// live packet's) and its crossings.
    fn paint(&mut self, kit: &Kit, p: &mut RoadPainter, f: &Frame, pose: Option<&PoseSample>, pair: Option<Brackets>) -> bool {
        let log = f.log;
        if f.layers.has(Toggle::SignalsOnly) {
            // Use separate slots for live splines and unconnected samples.
            // No historical paint, inferred styles, gap filling or dash spacing.
            let lanes = f.layers.has(Toggle::Lanes) || f.layers.has(Toggle::Boundaries);
            let dots = f.layers.has(Toggle::Lanes) || f.layers.has(Toggle::Points);
            let packets = [
                log.lanes.packets.sample(f.time).filter(|_| lanes),
                log.points.packets.sample(f.time).filter(|_| dots),
            ];
            let mut changed = false;
            for (i, slot) in p.paint.iter_mut().enumerate() {
                if let Some(packet) = packets[i] {
                    changed |= if i == 0 {
                        slot.lanes(kit, log, packet, 0.0, true, None)
                    } else {
                        slot.points(kit, log, packet)
                    };
                }
                slot.uniform_value.place = [1., 0., 0., 0.];
                slot.uniform_value.paint = [0.; 4];
                let visible = packets[i].is_some() && slot.count() > 0;
                changed |= slot.visible != visible;
                slot.visible = visible;
            }
            return changed;
        }
        let lanes = f.layers.has(Toggle::Lanes);
        let mut changed = false;
        if let (Some(pose), Some(pair), true) = (pose, pair, f.live_edge && lanes && !f.layers.raw_raster() && !f.layers.has(Toggle::Boundaries)) {
            if self.live_paint(kit, p, f, pose, &pair.b, &mut changed) { return changed; }
        }
        let Some(a) = self.analysis.as_mut() else { return false };
        let tl = &self.timeline;
        let rear = pair.and_then(|_| tl.rear_window(pose));
        let points = log.points.packets.sample(f.time).map(|i| i as u32);
        // The scan the front slot draws: the rear slot joins its lines.
        let mut front = None;
        for i in 0..2 {
            let history = i == 1;
            let section = if history { rear } else { pair };
            let later = section.is_some_and(|s| s.mix > 0.5);
            let key = section.map(|s| if later { s.b } else { s.a });
            let neighbor = section.map(|s| if later { s.a } else { s.b });
            let scan = key.map(|k| *tl.scan(&k));
            let source = if lanes && points.is_some() { scan.and_then(|s| s.points) } else { None };
            let explicit = f.layers.has(Toggle::Crossings);
            let confirm = !explicit && f.live_edge && !history && !f.layers.raw_raster()
                && !f.layers.has(Toggle::Boundaries) && !f.layers.has(Toggle::Parking)
                && source.is_some_and(|i| !log.points.packets.items(i as usize).is_empty())
                && manoeuvring(log, f.time) == 0.;
            let crossing = key.filter(|_| confirm || (explicit && scan.is_some_and(|s| log.raster.value(s.raster as usize).feature.is_some())));
            // Never project live paint into an unrelated historical scan.
            let paint_points = source.or(if !history && lanes && crossing.is_none() { points } else { None });
            let slot = &mut p.paint[i];
            let all = f.layers.has(Toggle::Boundaries);
            let raw = f.layers.raw_raster();
            let fallback =
                !history && (all || (!raw && lanes && crossing.is_none() && paint_points.is_none_or(|g| log.points.packets.items(g as usize).is_empty())));
            let world = self.section.as_ref().filter(|_| !all && pair.is_none() && pose.is_some() && fallback);
            let packet = if world.is_some() { Some(0) } else { log.lanes.packets.sample(f.time).filter(|_| fallback) };
            if let Some(packet) = packet {
                changed |= slot.lanes(kit, log, packet, pose.map_or(0.0, |p| p.meters), all, world);
                slot.uniform_value.place = FlatUniform::place(relative(world.map(|s| &s.origin), pose));
                slot.uniform_value.paint = [0.0; 4];
                slot.visible = slot.count() > 0;
                continue;
            }
            let visible = crossing.is_some() || paint_points.is_some();
            if !visible {
                changed |= slot.visible;
                slot.visible = false;
                continue;
            }
            let origin = if source.is_some() || crossing.is_some() { scan.and_then(|s| s.pose) } else { None };
            let other = match (source, origin, key, neighbor) {
                (Some(_), Some(_), Some(k), Some(n)) if n.id != k.id && tl.scan(&n).pose.is_some() => Some(n),
                _ => None,
            };
            let weight = section.map_or(0.0, |s| s.mix.min(1.0 - s.mix));
            let seam = if history { front } else { None };
            let seam = seam.as_ref();
            let src = PaintSource {
                log, tl, averages: &mut a.averages, crossings: &mut a.crossings, confirm,
                rules: self.rules, scratch: &mut a.scratch, seam, fitted: None,
            };
            changed |= slot.update(kit, src, paint_points, origin.or(pose.copied()), other.as_ref(), crossing.as_ref());
            let place = FlatUniform::place(relative(origin.as_ref(), pose));
            slot.uniform_value.place = place;
            slot.uniform_value.paint[0] = weight as f32;
            slot.uniform_value.paint[1] = i as f32;
            let shown = slot.count() > 0;
            changed |= shown != slot.visible;
            slot.visible = shown;
            if !history && shown && source.is_some() && origin.is_some() {
                front = key;
            }
        }
        let rear_paint = if p.paint[1].visible { 1.0 } else { 0.0 };
        p.paint[0].uniform_value.paint[2] = rear_paint;
        p.paint[1].uniform_value.paint[2] = rear_paint;
        changed
    }
}

impl SceneLayer for Road {
    fn name(&self) -> &'static str {
        "road"
    }

    fn reset_history(&mut self) {
        self.inputs = None;
        self.view_key = None;
        self.section = None;
        self.world = World::default();
        self.timeline.reset_history();
        self.barriers.reset_history();
        self.laid = Default::default();
        self.lanes.reset_history();
        #[cfg(target_arch = "wasm32")]
        self.rasters.reset();
        if let Some(a) = self.analysis.as_mut() {
            // Key IDs start at one again in the successor window.
            a.averages = ScanAverages::new(a.surface.fast);
            a.slots = [None; 4];
            (a.estimate, a.drawn) = (None, None);
            a.bank = None;
            // Confirmed crossings hold poses, not packet indices, across windows.
        }
        if let Some(p) = &self.painter {
            let mut p = p.borrow_mut();
            p.wear.reset_history();
            for slot in &mut p.paint {
                slot.reset_history();
            }
        }
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        #[cfg(target_arch = "wasm32")]
        {
            let (rasters, contours) = self.rasters.drain(f.log);
            // Blocks can finish out of order. Revisit missing surface
            // slots and paint bands, keeping completed work resident.
            if rasters {
                self.inputs = None;
            }
            if rasters || (contours && self.rasters.had_miss) {
                self.rasters.had_miss = false;
                r.request_redraw();
            }
        }
        let fast = f.quality == Quality::Fast;
        // Replay switches between its look and car mode's live look.
        if let Some(p) = self.painter.take_if(|p| p.borrow().kit.live != r.live.is_some()) {
            r.remove_painter(&p);
            self.forget_surface();
        }
        let painter = self
            .painter
            .get_or_insert_with(|| {
                let kit = Kit::new(r);
                let p = Rc::new(RefCell::new(RoadPainter {
                    surface: SurfaceGpu::new(&kit, fast),
                    paint_gpu: PaintGpu::new(&kit, self.parking.borrow_mut().seen_map(&kit)),
                    paint: [PaintSlot::new(&kit), PaintSlot::new(&kit)],
                    memory: PaintSlot::new(&kit),
                    wear: WearGpu::new(&kit),
                    backdrop: Backdrop::new(&kit),
                    skyline: None,
                    projected: false,
                    kit,
                }));
                r.add_painter(p.clone());
                p
            })
            .clone();
        let mut p = painter.borrow_mut();
        // A quality switch changes the bank, the averaging and the tiles.
        if p.surface.fast() != fast {
            p.surface = SurfaceGpu::new(&p.kit, fast);
            // Crossings come from averaged (Full) or direct (Fast) masks.
            p.paint = [PaintSlot::new(&p.kit), PaintSlot::new(&p.kit)];
            p.memory = PaintSlot::new(&p.kit);
            self.forget_surface();
        }
        let maps = self.maps.get_or_insert_with(|| {
            #[cfg(target_arch = "wasm32")]
            if r.live.is_none() {
                return RoadMaps::load(&p.kit, !fast);
            }
            RoadMaps::live(&p.kit)
        }).clone();
        let replay = !f.layers.has(Toggle::SignalsOnly) && f.layers.light() != Light::Display;
        // The map draws its ground from the pavement, live too.
        let shares = replay || f.layers.render_mode().uses_map();
        // Satellite can use the same asphalt and turf at sensed kerbs.
        // It needs neither the extra lane raster nor its CPU outline.
        let textures = shares || f.live_edge && !fast && f.layers.photos();
        // The AP pane decodes on this thread: before it shows, not on a switch in Drive.
        if textures || cfg!(feature = "native") {
            RoadMaps::use_photos(&p.kit, &maps, replay);
        }
        if p.kit.target != r.target() {
            p.kit.target = r.target();
            let kit = p.kit.clone();
            p.surface.retarget(&kit);
            p.paint_gpu.retarget(&kit);
            p.wear.retarget(&kit);
            p.backdrop.pipeline = Backdrop::build(&kit, &p.backdrop.module, &p.backdrop.layout);
            p.skyline = None;
            self.view_key = None;
        }
        let kit = p.kit.clone();
        // The hills belong to the live look and to a recorded sky.
        let horizon = kit.live || r.recorded.is_some();
        if horizon != p.skyline.is_some() {
            p.skyline = horizon.then(|| Skyline::new(&kit));
        }
        if let Some(skyline) = &mut p.skyline {
            skyline.update(&kit, &f.log.route, f.time);
        }
        let env = self.env();
        let analysis = self.analysis.get_or_insert_with(|| Analysis::new(fast, r.live.is_some()));
        let signals_only = f.layers.has(Toggle::SignalsOnly);
        let mapped = !signals_only && r.recorded.is_some();
        if !signals_only {
            self.timeline.update_at(f.log, f.time);
        }
        self.rules = if signals_only {
            PaintRules::default()
        } else {
            crate::analysis::road_paint::at_time(&f.log.route, f.time)
        };
        self.pose = f.pose.filter(|p| p.heading.is_finite());
        let has = |t: Toggle| f.layers.has(t);
        let raw = f.layers.raw_raster();
        let image = f.log.raster.sample(f.time).is_some();
        // Its ground is opaque farther out than any scan reaches (aerial_gpu.rs).
        let covered = r.draped && r.display_mode.uses_map() && f.layers.render_mode().uses_map() && has(Toggle::RealBuildings)
            && r.parked.is_none() && r.scenery_detail() != SceneryDetail::Off
            && r.scenery.geo(&f.log.route, f.poses, self.pose.as_ref(), f.time).is_some_and(|g| g.presence >= 1.);
        let inputs = Inputs {
            time: f.time, records: f.records, layers: f.layers, quality: f.quality, landscape: env.landscape,
            around: [r.street_map.revision(), r.street_map.town.version, r.built.version.into(), r.scenery.solutions(), r.hillside.steps], covered, hills: r.lift.placement,
        };
        let mut changed = false;
        if self.inputs != Some(inputs) {
            let pose = f.pose;
            // The map draws the laid road, and nothing shows the scan itself.
            self.unseen = covered && self.seen.is_some_and(|(_, laid)| laid);
            let show = !signals_only && image && !raw;
            let pair = Self::surfaces(analysis, &self.timeline, f, pose.as_ref(), show, self.unseen);
            // Recorded scans take priority. A missing lane packet at a
            // junction must not erase the driven path or crossing traffic.
            let infer = pose.filter(|_| !signals_only && !raw && pair.is_none() && f.log.lanes.packets.index_at(f.time).is_some());
            let renewed = infer.is_some() && self.world.section(f.log, f.time, &mut self.section);
            // Fast playback renews the section every frame: wait only once.
            self.waited = renewed && f.playing && !self.waited;
            let busy = analysis.encoded || self.waited;
            let section = infer.and(self.section.as_ref());
            if analysis.encoded || renewed {
                r.turn.take();
            } else if f.playing && !f.live_edge {
                if let Some(shown) = section {
                    self.world.prepare(f.log, f.time, shown);
                }
            }
            self.barriers.update(r, f, section);
            let estimate = section.filter(|_| has(Toggle::Contours));
            analysis.estimate = estimate.map(|s| (s.revision, env.landscape));
            self.shown = (pair.is_some() || analysis.estimate.is_some()) && has(Toggle::Contours);
            let mut laying = false;
            let laid = pose.filter(|_| mapped && !f.live_edge && !raw && (pair.is_some() || analysis.estimate.is_some_and(|(_, landscape)| !landscape)) && !has(Toggle::Boundaries)).filter(|pose| {
                // At a paused seek, don't make the street wait for a GPU
                // frame between each pair of CPU steps. Distant widths
                // also affect the kerb beside the car through smoothing.
                let zebras = |pose: &PoseSample| r.scenery.placed(&f.log.route, pose).filter(|g| g.presence > 0.5).map_or(vec![], |g| r.street_map.zebras(&g));
                let streets = |pose: &PoseSample| r.scenery.at_rest(&f.log.route, pose).filter(|g| g.presence > 0.5).and_then(|g| r.street_map.around(&g));
                let sides = |pose: &PoseSample| r.scenery.placed(&f.log.route, pose).filter(|g| g.presence > 0.5).and_then(|g| r.street_map.town.driven(&g));
                let solved = r.scenery.solutions();
                let map = laid::Map {
                    version: r.street_map.known << 32 | solved, by_hand: crate::scenery::nudge(), zebras: &zebras, streets: &streets,
                    known: r.street_map.town.version << 32 | solved, sides: &sides, guess: !r.street_map.town.coming,
                };
                let mut state = self.laid.step(f.log, pose, self.rules, !busy || !f.playing, &map);
                while state == Some(true) && r.turn.more(crate::render::now_ms()) {
                    state = self.laid.step(f.log, pose, self.rules, true, &map);
                }
                laying = state == Some(true);
                state.is_some()
            });
            // Lanes guessed while manoeuvring would reshape the street.
            let guessed = r.display_mode.uses_map() && manoeuvring(f.log, f.time) >= 1.;
            // The laid road just ended.
            if self.unseen && (laid.is_none() || guessed || !replay) {
                Self::surfaces(analysis, &self.timeline, f, pose.as_ref(), show, false);
                self.unseen = false;
            }
            if !self.unseen {
                match estimate {
                    Some(s) => changed |= Self::estimated(analysis, &mut p.surface, f, s),
                    None => analysis.drawn = None,
                }
                changed |= p.surface.upload(&analysis.surface);
            }
            self.seen = None;
            // Release last frame's copy before the next scan writes the
            // outline, so the pixel buffer can be reused in place.
            r.pavement = None;
            if shares {
                let route = || pose.map(|p| super::aerial::RoadMask::route(f.log, f.poses, &p, f.time)).unwrap_or_default();
                // A live scan already holds the car's drivable area in red.
                // Without it the map paints through the observed lanes, and
                // the pavement stops where the short ego spline ends.
                let scan = analysis.live && pair.is_some() && self.shown && pose.is_some();
                if laid.is_none() && (scan || (analysis.estimate.is_some_and(|(_, landscape)| !landscape) && !guessed)) {
                    let paved = self.paved.get_or_insert_with(|| Paved::new(&kit));
                    self.seen = Some((paved.adopt(&kit, &analysis.surface, route), false));
                } else if let Some(pose) = laid.filter(|_| replay && r.display_mode.uses_map() && !guessed) {
                    let paved = self.paved.get_or_insert_with(|| Paved::new(&kit));
                    let idle = !laying && !busy;
                    let done = paved.lay(&kit, &self.laid, &pose, || idle && r.turn.more(crate::render::now_ms()));
                    laying |= done.is_some_and(|(_, left)| left);
                    self.seen = done.map(|(placement, _)| (placement, true));
                }
                if laying { r.turn.take(); }
            }
            // Cache only a finished road. A seek into a gap skips both
            // laying steps, so it must forget work at the old playhead.
            self.inputs = (!laying && !analysis.refining).then_some(inputs);
            // Keep the Live/Fast pass budget fixed. In Full, a faint
            // tyre texture follows observed lane centres only.
            p.wear.visible = (env.landscape || (!fast && analysis.estimate.is_some())) && !has(Toggle::Boundaries);
            changed |= p.wear.visible && p.wear.update(&kit, f.log, f.time, section, pose.as_ref());
            let drawn = laid.is_some_and(|pose| Self::lay(&self.laid, &kit, &mut p, f, &pose, self.rules, &mut changed));
            if !drawn {
                changed |= self.paint(&kit, &mut p, f, pose.as_ref(), pair);
            }
            // WebAssembly prepares an anchor on the main thread. Spread
            // the channels over frames and give the map its own turn.
            if pair.is_some() && has(Toggle::Contours) && !changed && !self.unseen {
                if let Some(a) = self.analysis.as_mut().filter(|a| !a.averages.direct() && !a.encoded) {
                    let crossings = !drawn && has(Toggle::Crossings);
                    if let Some(request) = next_request(f.log, &self.timeline, &a.averages, f.time, a.live, crossings) {
                        r.turn.take();
                        scan_worker::run(f.log, &self.timeline, &mut a.averages, &request, &mut a.scratch);
                    }
                }
            }
            changed = true;
        }
        let Some(analysis) = self.analysis.as_mut() else { return };
        let estimated = analysis.estimate.is_some();
        let scenery = env.landscape;
        let projected = scenery && fast && f.moving && f.view != View::Detail && !estimated;
        let m = maps.borrow();
        // Every frame: the photo may arrive while paused.
        {
            let seen = self.seen.filter(|_| shares).and_then(|(placement, laid)| Some((self.paved.as_ref()?, placement, laid)));
            let (mut outline, mut course) = (None, None);
            let (lanes, placement) = match seen {
                None => (p.surface.lanes(), [0.; 4]),
                Some((paved, placement, laid)) => (match paved.laid.as_ref().filter(|_| laid) {
                    Some(road) => {
                        course = Some(road.course.clone());
                        road.view.clone()
                    }
                    None => {
                        outline = Some(paved.pixels.clone());
                        paved.view.clone()
                    }
                }, placement),
            };
            r.pavement = textures.then(|| Pavement { asphalt: m.ground().clone(), turf: m.turf.clone(), lanes, outline, course, placement });
        }
        let car = f.body_size.unwrap_or_default();
        self.parking.borrow_mut().apply(r, f, self.shown || scenery, &p.paint[0]);
        let yielding = {
            let mut parking = self.parking.borrow_mut();
            parking.seen_map(&kit);
            let shown = parking.remembered();
            p.memory.visible = shown.is_some();
            if let Some((trace, named)) = shown { changed |= p.memory.remembered(&kit, trace, named, self.rules); }
            p.memory.visible &= p.memory.count() > 0;
            let yielding = parking.yielding();
            p.memory.uniform_value.place = yielding.memory;
            yielding
        };
        let view_key = ViewKey {
            view_proj: r.camera.view_projection(),
            size: r.draw_size,
            inputs,
            env,
            // Size the light pools to the configured body. Replay can
            // still illuminate the road in the first-person view.
            mounts: [0.32 * car.x, 0.29 * car.x, 0.44 * car.z, f.body_z],
            lamps: if !self.shown { [0; 4] } else if analysis.live {
                f.body_lamps
            } else {
                // Reverse alone: brake still shows only on the lenses.
                [0, 0, if has(Toggle::VehicleLights) { 255 } else { 0 }, f.body_lamps[3] & crate::render::uniforms::Instance::REVERSE]
            },
            projected,
            vertex_paving: self.shown && !self.unseen && !scenery && r.live.is_some_and(|d| d.unshadowed()),
            slope: r.lift.grade.reach(),
            maps: m.version,
        };
        // A newly folded scan can change the paint at a stopped frame.
        let prev = &p.paint[0].uniform_value;
        if changed || self.view_key != Some(view_key) || (prev.memory, prev.seen) != (yielding.memory, yielding.seen) {
            self.view_key = Some(view_key);
            changed = true;
            let s = &analysis.surface;
            let eye = r.camera.eye();
            // An inferred curb can occlude a reported lane at a merge.
            // Keep the estimate flat unless decorative scenery is requested.
            p.surface.vertex_paving(view_key.vertex_paving.then_some((view_key.view_proj, view_key.slope)));
            p.surface.show_bank = self.shown && !analysis.live && (!estimated || scenery) && !self.unseen;
            p.surface.covered = self.unseen || p.surface.show_bank && !estimated && SurfaceGpu::over_bank(eye);
            // Tessellate in the section frame once. The vertex shader
            // registers that mesh at each pose without new index uploads.
            if let (Some(relief), true) = (analysis.relief.as_mut(), p.surface.show_bank && (!estimated || analysis.bank != analysis.estimate)) {
                analysis.bank = analysis.estimate;
                let frustum = Frustum::from_view_projection(&view_key.view_proj.to_cols_array());
                let layers = std::array::from_fn(|i| ReliefLayer {
                    mask: s.layers[i].mask.as_ref().expect("full layers keep plateaus"),
                    transform: if estimated { [1., 0., 0., 0.] } else { s.layers[i].transform },
                });
                let indices = relief.refine(layers, s.front, s.rear_blend, s.rear_weight != 0.0, |a, b| estimated || {
                    let [low, high] = view_key.slope.map(f64::from);
                    frustum.intersects_box([a[0], a[1] + low, a[2]], [b[0], b[1] + high, b[2]])
                });
                p.surface.set_bank(indices);
            }
            let pose = self.pose;
            let warmth = has(Toggle::Golden) && scenery && !fast;
            let t = |i: usize| s.layers[i].transform.map(|v| v as f32);
            let u = RoadUniform {
                transforms: [t(0), t(1), t(2), t(3)],
                blend: [s.front as f32, s.rear_blend as f32, s.rear_weight as f32, if self.shown { 1.0 } else { 0.0 }],
                pose: pose.map_or([1.0, 0.0, 0.0, 0.0], |p| p.ground()),
                look: [if warmth { 1.0 } else { 0.0 }, env.urban as f32, env.sides[0] as f32, env.sides[1] as f32],
                mounts: view_key.mounts,
                lamps: view_key.lamps.map(|v| f32::from(v) / 255.),
                mode: [
                    if fast { 1.0 } else { 0.0 },
                    if m.packed { 1.0 } else { 0.0 },
                    if scenery { 1.0 } else { 0.0 },
                    if estimated { 1.0 } else if analysis.live { -1.0 } else { 0.0 },
                ],
            };
            p.surface.write(&u);
            p.surface.bind(&m);
            let RoadPainter { paint: [front, rear], memory: own, .. } = &mut *p;
            for (slot, seen) in [(front, yielding.seen), (rear, yielding.seen), (own, [0.; 4])] {
                slot.uniform_value.pose = u.pose;
                slot.uniform_value.paint[3] = u.look[0];
                (slot.uniform_value.memory, slot.uniform_value.seen) = (yielding.memory, seen);
                slot.uniform_value.mode = [
                    u.mode[0],
                    if scenery { 0. } else if self.shown { 2. } else { 1. },
                    2. / (r.camera.lens().projection().col(1).y * view_key.size.1.max(1) as f32),
                    if slot.is_laid() { 1. } else { 0. },
                ];
            }
            {
                let RoadPainter { paint, memory, paint_gpu, .. } = &mut *p;
                for slot in paint.iter_mut().chain([memory]) {
                    slot.bind(paint_gpu, &m.asphalt, m.version);
                    slot.write_uniform(&kit);
                }
            }
            // Fast while playing: project road and sky on the CPU.
            p.projected = false;
            if projected {
                let cpu = self.cpu_maps.get_or_insert_with(road_maps::load_cpu).clone();
                let cpu = cpu.borrow();
                if let Some(cpu) = cpu.as_ref() {
                    let world = r.camera.view_matrix().inverse().to_cols_array().map(f64::from);
                    let eye = r.camera.eye();
                    let heading = pose.map_or(0.0, |p| p.heading);
                    let (_, rotation, lift) = sky_alignment(heading as f32, eye.y.abs(), false);
                    let camera = RoadViewCamera {
                        world,
                        position: [f64::from(eye.x), f64::from(eye.y), f64::from(eye.z)],
                        focal: f64::from(r.camera.lens().projection().col(1).y),
                        width: view_key.size.0 as usize,
                        height: view_key.size.1 as usize,
                        pose,
                        scenery,
                        urban: env.urban,
                        sides: env.sides,
                        inside: 0.0,
                        sky_rotation: f64::from(rotation),
                        sky_lift: f64::from(lift),
                        active: self.shown,
                    };
                    let scenery = Scenery { sky: &cpu.sky, tar: &cpu.tar, lawn: &cpu.lawn };
                    let (rgba, w, h) = self.road_view.render(&scenery, s, &camera);
                    p.backdrop.upload(&kit, rgba, w as u32, h as u32);
                    p.projected = true;
                } else {
                    // Retry once the images are decoded.
                    self.view_key = None;
                }
            }
        }
        #[cfg(target_arch = "wasm32")]
        if f.seekable {
            self.rasters.fetch(f.file, f.log, f.time, f.playing, signals_only);
        }
        if changed {
            r.request_redraw();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::terrain::{tests::{push_raster, raster}, WIDTH};
    use crate::log::{Log, Track};

    #[test]
    fn live_coverage_softens_specks_and_preserves_a_divided_road() {
        let mut a = Analysis::new(true, true);
        let layer = &mut a.surface.layers[0];
        for row in a.area.chunks_exact_mut(WIDTH) {
            row[120..135].fill(240);
        }
        let i = 200 * WIDTH;
        a.area[i + 100] = 240;
        live_coverage(layer, &a.area, &mut a.pixels, &mut a.scratch);
        let at = |x: usize| layer.data[4 * (i + x)];
        assert!(at(100) > 220);
        assert_eq!((at(110), at(127), at(140)), (240, 0, 240));
        assert!((116..124).all(|x| at(x) > at(x + 1)));
    }

    #[test]
    fn live_coverage_blurs_up_to_the_borders() {
        let mut a = Analysis::new(true, true);
        for (i, v) in a.area.iter_mut().enumerate() { *v = (i * i % 251) as u8; }
        // Each pass at a time, the slow way.
        let mut plain: Vec<u32> = a.area.iter().map(|&v| u32::from(v)).collect();
        for down in [false, true, false, true] {
            plain = (0..COUNT).map(|i| {
                let (x, y) = ((i % WIDTH) as isize, (i / WIDTH) as isize);
                let at = |d: isize| {
                    let (x, y) = if down { (x, y + d) } else { (x + d, y) };
                    plain[y.clamp(0, HEIGHT as isize - 1) as usize * WIDTH + x.clamp(0, WIDTH as isize - 1) as usize]
                };
                ((-2..=2).map(at).sum::<u32>() + 2) / 5
            }).collect();
        }
        live_coverage(&mut a.surface.layers[0], &a.area, &mut a.pixels, &mut a.scratch);
        assert!(a.surface.layers[0].data.chunks_exact(4).zip(plain).all(|(p, v)| u32::from(p[0]) == 240u32.saturating_sub(v)));
    }

    #[test]
    fn a_scan_keeps_its_slot_when_a_new_one_changes_its_average() {
        let key = |first, id| Key { time: 0., end: 0., first, last: first, id };
        let pair = |a, b| Brackets { a, b, mix: 0.5 };
        let held = |a: Key, b: Key| [Some(a.into()), Some(b.into()), None, None];
        // Scan 2 arrives: scan 1 was `b`, is now `a`, and has a new average.
        assert_eq!(swap(Some(&pair(key(1, 12), key(2, 13))), &held(key(0, 10), key(1, 11)), 0), 1);
        assert_eq!(swap(Some(&pair(key(2, 15), key(3, 16))), &held(key(2, 13), key(1, 12)), 0), 0);
        // A seek starts over, and a lone scan stays where it is.
        assert_eq!(swap(Some(&pair(key(8, 30), key(9, 31))), &held(key(0, 10), key(1, 11)), 0), 0);
        assert_eq!(swap(Some(&pair(key(0, 10), key(0, 10))), &held(key(0, 10), key(1, 11)), 0), 0);
    }

    #[test]
    fn rolling_history_drops_averages_before_scan_ids_repeat() {
        let mut road = Road::new(Default::default(), Default::default());
        let mut log = Log::default();
        push_raster(&mut log, 0., &raster(0, None), Some(&raster(240, None)));
        let tl = Timeline::new(&log);
        let key = &tl.keys[0];
        let mut a = Analysis::new(false, true);
        Road::encode(&mut a, &tl, &log, 0, key);
        assert!(a.averages.has(ScanChannel::Area, key));
        road.analysis = Some(a);
        road.reset_history();
        assert!(!road.analysis.unwrap().averages.has(ScanChannel::Area, key));
    }

    #[test]
    fn live_vehicle_cannot_stamp_an_island_into_the_scan() {
        let mut log = Log::default();
        push_raster(&mut log, 0., &raster(0, None), Some(&raster(240, None)));
        let tl = Timeline::new(&log);
        let mut a = Analysis::new(true, true);
        Road::encode(&mut a, &tl, &log, 0, &tl.keys[0]);
        log.tracks.stage(Track {
            x: 13., y: -9., yaw: 0., length: 4.8, width: 1.9, height: 1.5,
            kind: 1, id: 5, vx: 0., vy: 0., alert: Default::default(), indicator: None,
        }).unwrap();
        log.tracks.commit(0., ());
        Road::encode(&mut a, &tl, &log, 1, &tl.keys[0]);
        assert!(a.surface.layers[0].data == a.surface.layers[1].data);
    }
}
