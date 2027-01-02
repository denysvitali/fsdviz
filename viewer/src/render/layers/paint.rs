//! Road paint (port of scene.ts `paintLayer`): one slot for the front pair
//! of scans and one for the rear pair. A slot draws the lines of the scan
//! nearer in the blend (or the live packet), dash-clipped by world
//! position, coloured by country (`road_paint`), Swiss cycle lanes inferred
//! from the scan's kerb raster, plus the inferred crossing stripes. Each
//! end shifts sideways toward the matching line of the other scan, scaled
//! by the blend weight, so blending never shows two ghosts. The front slot
//! hides behind 12 m once the rear slot shows (one set of stripes at the
//! handoff). The rear slot's ends shift onto the front slot's matching
//! lines at the seam, easing back to their own scan 12 m further back, so
//! a line stays continuous where two registrations disagree. Geometry
//! stays in the scan's frame; `place` registers it.
//!
//! At the live edge the front slot alone draws the lines of several scans,
//! pooled and smoothed ([`Pooled`]), each new fit easing over from the last.
//! A recording's laid road is made of such fits too.
use super::env_gpu::{Binding, Kit, Pipe, Shader};
use super::laid::{self, Laid};
use super::live_lanes::{same, Fit};
use crate::analysis::junction_paint::GiveWay;
use crate::analysis::lane_field::{Field, Seg};
use crate::analysis::lane_fit;
use crate::analysis::lane_strokes::{self, Setting};
use crate::analysis::crossings::{Crossings, Stripe, Zebra};
use crate::analysis::parking::{marks::Mark, tracer::Trace};
use crate::analysis::markings::{cycle_lanes, seams, strokes, trace_packet, Line, LineMatch, Paint, Stroke, SEAM_REACH};
use crate::analysis::line_class::{ShortDashes, Votes, SPAN};
use crate::analysis::pose::{interpolate, relative, PoseSample, Relative};
use crate::analysis::road_paint::PaintRules;
use crate::analysis::route::LocalPose;
use crate::analysis::terrain::average::ScanAverages;
use crate::analysis::terrain::{unpack_channel, Key, ScanChannel, Timeline, COUNT};
use crate::log::model::Log;
use crate::render::gpu;
use crate::render::light::linear;
use bytemuck::{Pod, Zeroable};
use glam::Vec2;
use std::rc::Rc;

/// `Flat` in paint.wgsl.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Pod, Zeroable)]
pub struct FlatUniform {
    pub place: [f32; 4],
    pub paint: [f32; 4],
    pub pose: [f32; 4],
    pub mode: [f32; 4],
    pub memory: [f32; 4],
    pub seen: [f32; 4],
}

impl FlatUniform {
    pub fn place(r: Relative) -> [f32; 4] {
        let n = r.c.hypot(r.s).max(1e-9);
        [(r.c / n) as f32, (r.s / n) as f32, r.dx as f32, r.dz as f32]
    }
}

/// A vertex buffer rewritten in place, grown in powers of two up to `cap`.
pub struct Dynamic {
    buffer: Option<wgpu::Buffer>,
    label: &'static str,
    cap: usize,
    pub count: u32,
}

impl Dynamic {
    pub fn new(label: &'static str, cap: usize) -> Dynamic {
        Dynamic { buffer: None, label, cap, count: 0 }
    }

    /// Replaces some of what was written, from element `first` on.
    pub fn patch<T: Pod>(&self, kit: &Kit, first: usize, data: &[T]) {
        let Some(buffer) = &self.buffer else { return };
        crate::render::gpu::write_buffer(&kit.queue, buffer, (first * size_of::<T>()) as u64, bytemuck::cast_slice(data));
    }

    /// Uploads `data` (truncated to the cap, as scene.ts's `triangles`).
    pub fn write<T: Pod>(&mut self, kit: &Kit, data: &[T]) {
        let n = data.len().min(self.cap);
        let n = n - n % 3;
        self.count = n as u32;
        if n == 0 {
            return;
        }
        let bytes = (n * size_of::<T>()) as u64;
        if self.buffer.as_ref().is_none_or(|b| b.size() < bytes) {
            let size = (bytes.next_power_of_two()).min((self.cap * size_of::<T>()) as u64).max(bytes);
            self.buffer = Some(kit.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(self.label),
                size,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            }));
        }
        if let Some(b) = &self.buffer {
            crate::render::gpu::write_buffer(&kit.queue, b, 0, bytemuck::cast_slice(&data[..n]));
        }
    }

    pub fn draw(&self, pass: &mut wgpu::RenderPass<'_>) {
        if let (Some(b), true) = (&self.buffer, self.count > 0) {
            pass.set_vertex_buffer(0, b.slice(..));
            pass.draw(0..self.count, 0..1);
        }
    }

    pub fn bytes(&self) -> u64 {
        self.buffer.as_ref().map_or(0, |b| b.size())
    }
}

/// Bind the real vertex layout and material before capture. A degenerate
/// triangle exercises the EGL driver without creating road observations.
#[cfg(feature = "native")]
pub(super) fn warm_flat<T: Pod>(kit: &Kit, pass: &mut wgpu::RenderPass<'_>, pipeline: &wgpu::RenderPipeline, group: &wgpu::BindGroup) {
    let vertices = kit.vertices("warm", &[T::zeroed(); 3]);
    pass.set_pipeline(pipeline);
    pass.set_bind_group(1, group, &[]);
    pass.set_vertex_buffer(0, vertices.slice(..));
    pass.draw(0..3, 0..1);
}

/// Blended, double sided, no depth writes (three.js transparent meshes).
pub fn flat_pipeline(
    kit: &Kit,
    module: &Shader,
    layout: &wgpu::BindGroupLayout,
    label: &'static str,
    stage: (&'static str, &'static str),
    buffers: &[Option<wgpu::VertexBufferLayout<'_>>],
) -> wgpu::RenderPipeline {
    kit.pipeline(&Pipe {
        label,
        module,
        vs: stage.0,
        fs: stage.1,
        buffers,
        layout,
        blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING),
        cull: None,
        depth_write: false,
    })
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
struct PaintVertex {
    position: [f32; 3],
    // Correction (XZ), then the opacity lost at the scan handoff. A negative
    // one is what goes: it shows that much of itself and then nothing.
    shift: [f32; 3],
    color: [f32; 3],
    // Offset from line centre and signed side. Zero for filled shapes.
    edge: [f32; 3],
    ink: [u8; 4],
    // Shift (XZ) onto the front slot's line at the seam, then 1 if matched.
    seam: [f32; 3],
}

const PAINT_ATTRIBUTES: [wgpu::VertexAttribute; 6] =
    wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x3, 3 => Float32x3, 4 => Unorm8x4, 5 => Float32x3];
/// scene.ts `triangles(180000, "paint")`.
const PAINT_CAP: usize = 180_000;
const QUAD: [usize; 6] = [0, 1, 2, 2, 1, 3];

pub(super) const GRAPHITE: u32 = 0x53637a;

/// Whether local motion is unknown somewhere between two times.
fn crosses_gap(poses: &[LocalPose], from: f64, to: f64) -> bool {
    let [a, b] = [from, to].map(|t| poses.partition_point(|p| p.time <= t));
    poses[a..b].iter().any(|p| p.gap)
}

fn graphite(alpha: u8) -> [u8; 4] {
    (GRAPHITE << 8 | u32::from(alpha)).to_be_bytes()
}

fn quad(out: &mut Vec<PaintVertex>, s: &Stroke, join: [Option<f64>; 2]) {
    let (color, ink) = colors(s.paint);
    for k in QUAD {
        let end = k / 2;
        let p = [s.a, s.b][end];
        let d = s.shift[end];
        let [nx, nz] = s.normals[end];
        let seam = join[end].map_or([0.; 3], |j| [(nx * j) as f32, (nz * j) as f32, 1.]);
        let cross = if k % 2 == 1 { -0.5 } else { 0.5 } * s.width;
        out.push(PaintVertex {
            position: [(p[0] + nx * cross) as f32, 0.013, (p[1] + nz * cross) as f32],
            shift: [(nx * d) as f32, (nz * d) as f32, s.fade[end] as f32],
            color,
            edge: [(nx * cross) as f32, (nz * cross) as f32, cross.signum() as f32],
            ink: [ink[0], ink[1], ink[2], (f64::from(ink[3]) * s.alpha[end]).round() as u8],
            seam,
        });
    }
}

fn teeth(out: &mut Vec<PaintVertex>, row: &GiveWay) {
    let (color, ink) = colors(Paint::White);
    for [x, z] in row.triangles().flatten() {
        out.push(PaintVertex { position: [x as f32, 0.013, z as f32], shift: [0.; 3], color, edge: [0.; 3], ink, seam: [0.; 3] });
    }
}

/// `shift` as in [`PaintVertex`].
fn bar(out: &mut Vec<PaintVertex>, stripe: &Stripe, shift: [f32; 3], rules: PaintRules) {
    let (color, ink) = colors(if rules.yellow_crossings { Paint::CrossingYellow } else { Paint::White });
    let c = stripe.corners();
    for k in QUAD {
        out.push(PaintVertex { position: [c[k][0] as f32, 0.018, c[k][1] as f32], shift, color, edge: [0.; 3], ink, seam: [0.; 3] });
    }
}

/// Drawn at least as wide as the traced lanes, so a line keeps its weight
/// where one takes over from the other.
const SLIM: f32 = 0.27;

fn marking(out: &mut Vec<PaintVertex>, mark: &Mark, rules: PaintRules) {
    let stroke = |a: Vec2, b: Vec2, normals: [Vec2; 2], width: f32, paint| {
        let [a, b, m, n] = [a, b, normals[0], normals[1]].map(|v| v.as_dvec2().to_array());
        Stroke { a, b, normals: [m, n], width: f64::from(width), paint, shift: [0.; 2], fade: [0.; 2], alpha: [1.; 2] }
    };
    let white = colors(Paint::White);
    let mut fill = |corners: [Vec2; 3]| {
        for p in corners {
            out.push(PaintVertex { position: [p.x, 0.013, p.y], shift: [0.; 3], color: white.0, edge: [0.; 3], ink: white.1, seam: [0.; 3] });
        }
    };
    match mark {
        Mark::Teeth(t) => t.triangles().for_each(fill),
        Mark::Yield(y) => {
            let [o, i] = y.outline();
            for k in 0..3 {
                let n = (k + 1) % 3;
                fill([o[k], o[n], i[k]]);
                fill([i[k], o[n], i[n]]);
            }
        }
        Mark::Shape(s) => {
            // The largest ring is the outline. The others are holes in it.
            let mut rings: Vec<_> = s.rings.iter().collect();
            rings.sort_by_key(|r| std::cmp::Reverse(r.len()));
            let flat: Vec<[f32; 2]> = rings.iter().flat_map(|r| r.iter().map(|p| p.to_array())).collect();
            let holes: Vec<u32> = rings.iter().scan(0, |n, r| { *n += r.len() as u32; Some(*n) }).take(rings.len().saturating_sub(1)).collect();
            let mut corners: Vec<u32> = vec![];
            earcut::Earcut::new().earcut_slice(&flat, &holes, &mut corners);
            for t in corners.as_chunks::<3>().0 { fill(t.map(|i| Vec2::from(flat[i as usize]))); }
        }
        Mark::Zebra(z) => {
            let paint = if rules.yellow_crossings { Paint::CrossingYellow } else { Paint::White };
            let side = z.half.normalize_or(Vec2::X).perp();
            for [a, b, c, d] in z.bars() {
                quad(out, &stroke((a + c) * 0.5, (b + d) * 0.5, [side; 2], z.width, paint), [None; 2]);
            }
        }
        Mark::Line(l, hue) => {
            let yellow = hue.reported && rules.yellow_lines || hue.cycle_lane && rules.yellow_cycle_lanes;
            let paint = if yellow { Paint::Yellow } else { Paint::White };
            let width = if l.double || l.width < SLIM { 0.16 } else { l.width };
            let apart = 0.5 * (l.width - width);
            let sides: &[f32] = if l.double { &[-apart, apart] } else { &[0.] };
            for &[from, to] in &l.ink {
                // Bends in a road stay within millimetres of 40 cm chords.
                let n = ((to - from) / 0.4).ceil().max(1.) as usize;
                let at = |i: usize| from + (to - from) * i as f32 / n as f32;
                for (i, side) in (0..n).flat_map(|i| sides.iter().map(move |s| (i, *s))) {
                    let s = [at(i), at(i + 1)];
                    let across = s.map(|s| l.dir(s).perp());
                    quad(out, &stroke(l.at(s[0]) + across[0] * side, l.at(s[1]) + across[1] * side, across, width, paint), [None; 2]);
                }
            }
        }
    }
}

fn colors(paint: Paint) -> ([f32; 3], [u8; 4]) {
    let ink = match paint {
        Paint::White => graphite(255),
        Paint::Yellow | Paint::CrossingYellow => [223, 144, 6, 255],
    };
    (linear(paint.hex()).to_array(), ink)
}

/// The shared pieces of both slots.
pub struct PaintGpu {
    kit: Kit,
    module: Shader,
    layout: wgpu::BindGroupLayout,
    pipeline: wgpu::RenderPipeline,
    pub sampler: wgpu::Sampler,
    clamp: wgpu::Sampler,
    /// Where remembered paint overrules traced lanes (`ParkingPaint::seen_map`).
    seen: wgpu::TextureView,
}

impl PaintGpu {
    pub fn new(kit: &Kit, seen: wgpu::TextureView) -> PaintGpu {
        let module = kit.paint_module();
        let layout = kit.layout("paint", &[
            (8, Binding::Uniform), (9, Binding::Texture), (10, Binding::Sampler), (12, Binding::Sampler), (13, Binding::Texture),
        ]);
        let pipeline = Self::build(kit, &module, &layout);
        let sampler = kit.device.create_sampler(&wgpu::SamplerDescriptor {
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            ..gpu::linear("paint tile")
        });
        let clamp = kit.device.create_sampler(&gpu::linear("seen paint"));
        PaintGpu { kit: kit.clone(), module, layout, pipeline, sampler, clamp, seen }
    }

    fn build(kit: &Kit, module: &Shader, layout: &wgpu::BindGroupLayout) -> wgpu::RenderPipeline {
        let buffers = [Some(wgpu::VertexBufferLayout {
            array_stride: size_of::<PaintVertex>() as u64,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &PAINT_ATTRIBUTES,
        })];
        flat_pipeline(kit, module, layout, "paint", ("vs_paint", "fs_paint"), &buffers)
    }

    pub fn retarget(&mut self, kit: &Kit) {
        self.kit = kit.clone();
        self.pipeline = Self::build(kit, &self.module, &self.layout);
    }
}

/// What a slot reads besides its own state.
pub struct PaintSource<'a> {
    pub log: &'a Log,
    pub tl: &'a Timeline,
    pub averages: &'a mut ScanAverages,
    pub crossings: &'a mut Crossings,
    /// Live default requires two matching reports. Replay's optional
    /// inferred-crossings layer can inspect every detection.
    pub confirm: bool,
    pub rules: PaintRules,
    /// Raster-sized scratch.
    pub scratch: &'a mut Vec<u8>,
    /// The scan the front slot draws, for the rear slot to join at the seam.
    pub seam: Option<&'a Key>,
    /// Lines pooled from several scans to draw instead of the packet's own.
    pub fitted: Option<Pooled<'a>>,
}

/// Lines from `live_lanes`, eased over from the fit before.
#[derive(Clone, Copy)]
pub struct Pooled<'a> {
    pub car: &'a PoseSample,
    pub zebras: &'a [Zebra],
    pub fit: &'a Fit,
    pub before: Option<&'a Fit>,
    /// The lines seen in short dashes lately.
    pub dashes: &'a [ShortDashes],
    /// Whether it still eases over.
    pub easing: bool,
}

/// What a slot drew from one fit, without what was on its way out.
struct Drawn {
    origin: PoseSample,
    strokes: Vec<Stroke>,
    bars: Vec<Stripe>,
}

impl Drawn {
    fn placed(mut self, origin: Option<&PoseSample>) -> Self {
        let to = relative(Some(&self.origin), origin);
        for s in &mut self.strokes {
            (s.a, s.b) = (lane_fit::moved(&to, s.a), lane_fit::moved(&to, s.b));
            s.normals = s.normals.map(|n| lane_fit::turned(&to, n));
        }
        for b in &mut self.bars { *b = b.placed(to); }
        self
    }
}

/// Where there is paint along the road, whatever line it belongs to: lines
/// also change their dashes, or give way to a crossing.
struct Ink(Field);

impl Ink {
    fn new(strokes: &[Stroke]) -> Self {
        Self(Field::new(strokes.iter().filter(|s| s.alpha[0].max(s.alpha[1]) > 0.3).map(|s| {
            let d = [s.b[0] - s.a[0], s.b[1] - s.a[1]];
            let length = d[0].hypot(d[1]).max(1e-9);
            Seg { a: s.a, dir: d.map(|v| v / length), length }
        }).collect()))
    }

    fn covers(&self, s: &Stroke) -> bool {
        let p = [0, 1].map(|k| 0.5 * (s.a[k] + s.b[k]));
        let [x, z] = s.normals[0];
        self.0.at(p, [-z, x], same(p)).is_some()
    }
}

/// Crossing bars with their [`PaintVertex::shift`]. A corrected row glides
/// over by less than a stripe, others fade. Without a `before` all stand.
fn eased(bars: &[Stripe], before: Option<&[Stripe]>) -> Vec<(Stripe, [f32; 3])> {
    /// From one bar to the same one. The next is a metre away.
    const SAME: f64 = 0.6;
    let Some(before) = before else { return bars.iter().map(|b| (*b, [0.; 3])).collect() };
    let mut left: Vec<Option<Stripe>> = before.iter().copied().map(Some).collect();
    let mut out: Vec<_> = bars.iter().map(|b| {
        let apart = |o: &Stripe| (o.x - b.x).hypot(o.z - b.z);
        let was = left.iter_mut().filter(|o| o.as_ref().is_some_and(|o| apart(o) < SAME && (o.c * b.c + o.s * b.s).abs() > 0.9))
            .min_by(|p, q| p.as_ref().map_or(SAME, apart).total_cmp(&q.as_ref().map_or(SAME, apart)))
            .and_then(Option::take);
        // The weight goes up to a half (vs_paint).
        (*b, was.map_or([0., 0., 1.], |o| [2. * (o.x - b.x) as f32, 2. * (o.z - b.z) as f32, 0.]))
    }).collect();
    out.extend(left.into_iter().flatten().map(|b| (b, [0., 0., -1.])));
    out
}

impl Pooled<'_> {
    fn strokes(&self, rules: PaintRules, motorway: bool, area: Option<&[u8]>, log: &Log, tl: &Timeline) -> Vec<Stroke> {
        let Fit { curves, origin, .. } = self.fit;
        let whole: Vec<_> = curves.curves.iter().collect();
        let set = Setting { rules, motorway, meters: origin.meters, area, dashes: self.dashes, bicycles: &[], whole: &whole };
        let scans = self.fit.key.map_or(&[][..], |k| &tl.scans[..=k.first as usize]);
        lane_strokes::live(&curves.curves, &set, log, scans, |s| {
            let Some(before) = self.before else { return };
            let ends = [(s.a, s.normals[0]), (s.b, s.normals[1])].map(|(p, n)| self.fit.shift(before, p, n));
            // The weight goes up to a half (vs_paint).
            s.shift = ends.map(|d| 2. * d.unwrap_or_default());
            s.fade = [f64::from(u8::from(ends == [None; 2])); 2];
        })
    }
}

/// A laid road among the vertices. Each band keeps a room there, so driving
/// on uploads the new ones only.
struct LaidPaint {
    /// Toggles of lanes and crossings, and the colours.
    of: ([bool; 2], PaintRules),
    /// The frame it is drawn in, somewhere within [`Self::REACH`].
    origin: PoseSample,
    /// Vertices to a room.
    room: usize,
    /// The band in each room, 0 for none.
    bands: [u32; laid::ROOMS],
}

impl LaidPaint {
    /// Metres from the origin at which numbers still tell tenths of a
    /// millimetre.
    const REACH: f64 = 1500.;
    const MOST: usize = PAINT_CAP / laid::ROOMS / 6 * 6;
}

/// One paint slot (front or rear pair).
pub struct PaintSlot {
    uniform: wgpu::Buffer,
    group: Option<(u32, wgpu::BindGroup)>,
    vertices: Dynamic,
    /// (live or scan packet, crossing, matched, and seam keys) last drawn.
    drawn: Option<[Option<u32>; 4]>,
    /// The version of the remembered paint drawn, and its colours.
    remembered: Option<(u64, Vec<usize>, PaintRules)>,
    /// It holds lines pooled from several scans ([`Pooled`]).
    pub fitted: bool,
    /// The last of those lines and the crossings, to ease over from.
    previous: Option<Drawn>,
    /// The version of the laid road drawn instead.
    laid: Option<LaidPaint>,
    /// Centre lines in the slot's coordinates for merging the parking scan.
    pub lines: Vec<[[f32; 2]; 2]>,
    pub revision: u64,
    lane_packet: Option<(usize, bool, Option<u64>)>,
    point_packet: Option<usize>,
    traced: Vec<(u32, Rc<Vec<Line>>)>,
    pub visible: bool,
    pub uniform_value: FlatUniform,
}

impl PaintSlot {
    pub fn new(kit: &Kit) -> PaintSlot {
        PaintSlot {
            uniform: kit.uniform("paint", &FlatUniform::default()),
            group: None,
            vertices: Dynamic::new("paint", PAINT_CAP),
            drawn: None,
            remembered: None,
            fitted: false,
            previous: None,
            laid: None,
            lines: vec![],
            revision: 0,
            lane_packet: None,
            point_packet: None,
            traced: vec![],
            visible: false,
            uniform_value: FlatUniform::default(),
        }
    }

    fn forget_laid(&mut self) {
        self.laid = None;
        self.fitted = false;
        self.lines.clear();
        self.revision += 1;
    }

    pub fn reset_history(&mut self) {
        // Pooled lines stay on the ground until there are new ones.
        let fitted = self.fitted;
        self.forget_laid();
        self.fitted = fitted;
        self.drawn = None;
        self.lane_packet = None;
        self.point_packet = None;
        self.traced.clear();
    }

    /// Lines of one points packet, kept for the bracketing scans only.
    fn trace(&mut self, log: &Log, packet: u32) -> Rc<Vec<Line>> {
        if let Some((_, lines)) = self.traced.iter().find(|(p, _)| *p == packet) {
            return lines.clone();
        }
        let lines = Rc::new(trace_packet(&log.points, packet as usize));
        self.traced.push((packet, lines.clone()));
        lines
    }

    /// The lines of a packet with the class most earlier packets gave them.
    /// Live, there is no later packet to fit them with.
    fn settled(&mut self, log: &Log, packet: u32) -> Rc<Vec<Line>> {
        let mut lines = self.trace(log, packet);
        let packets = &log.points.packets;
        let time = packets.time(packet as usize);
        let Some(pose) = interpolate(&log.poses, time) else { return lines };
        let mut votes = Votes::default();
        for i in (0..packet).rev() {
            let at = packets.time(i as usize);
            if time - at > SPAN { break; }
            let Some(from) = interpolate(&log.poses, at) else { break };
            if crosses_gap(&log.poses, at, time) { break; }
            votes.add(i, &self.trace(log, i), relative(Some(&from), Some(&pose)));
        }
        let own: &mut Vec<Line> = Rc::make_mut(&mut lines);
        votes.settle(own);
        lines
    }

    /// scene.ts `paintLayer.update`: `points` is the packet whose lines to
    /// draw (in the frame of `origin`), `other` the neighbouring scan to
    /// match, `key` the scan whose crossings to draw. Returns whether the
    /// geometry changed.
    pub fn update(
        &mut self,
        kit: &Kit,
        src: PaintSource<'_>,
        points: Option<u32>,
        origin: Option<PoseSample>,
        other: Option<&Key>,
        key: Option<&Key>,
    ) -> bool {
        let seam_key = src.seam.filter(|_| origin.is_some() && points.is_some());
        let signature = [points, key.map(|k| k.id), other.map(|k| k.id), seam_key.map(|k| k.id)];
        if self.drawn == Some(signature) && src.fitted.is_none() && !self.fitted {
            return false;
        }
        self.forget_laid();
        self.fitted = src.fitted.is_some();
        self.lane_packet = None;
        self.point_packet = None;
        self.drawn = Some(signature);
        let PaintSource { log, tl, averages, crossings, rules, scratch, confirm, fitted, .. } = src;
        let key_scan = key.map(|k| *tl.scan(k));
        let scan_of = fitted.and_then(|p| Some(*tl.scan(p.fit.key.as_ref()?)));
        // The lane toggle must not change the inferred crosswalk geometry.
        let boundaries = points.or(key_scan.and_then(|s| s.points));
        let other_points = other.and_then(|k| tl.scan(k).points);
        let seam_points = seam_key.and_then(|k| tl.scan(k).points);
        let recent = boundaries.filter(|_| kit.live).map(|p| log.points.packets.time(p as usize) - SPAN);
        self.traced.retain(|(p, _)| {
            Some(*p) == boundaries || Some(*p) == other_points || Some(*p) == seam_points
                || recent.is_some_and(|t| log.points.packets.time(*p as usize) >= t)
        });
        let lines = if let Some(p) = &fitted {
            Rc::new(p.fit.curves.curves.iter().flat_map(|c| lane_fit::lines(c).zip(c).filter(|(_, n)| n.alpha > 0.5).map(|(l, _)| l)).collect())
        } else { boundaries.map_or_else(|| Rc::new(vec![]), |p| if kit.live { self.settled(log, p) } else { self.trace(log, p) }) };
        scratch.resize(COUNT, 0);
        let mut out: Vec<PaintVertex> = vec![];
        let mut bars = vec![];
        // The lines can be the live packet's (car frame at `origin`);
        // register them into the scan whose kerb raster is sampled.
        let own = key_scan.is_some_and(|s| boundaries.is_some() && boundaries == s.points);
        let time = key.map(|k| k.time).or_else(|| origin.map(|p| p.time));
        let motorway = rules.yellow_cycle_lanes && time.and_then(|t| log.speed.sample(t)).is_some_and(|&v| v >= 70.0);
        let mut cycle = None;
        if let (true, Some(scan), Some(_)) = (fitted.is_none() && !confirm && rules.yellow_cycle_lanes && !motorway, key_scan, points) {
            let raster = log.raster.value(scan.raster as usize);
            let registered = own || (origin.is_some() && scan.pose.is_some());
            if raster.area.is_some() && registered && unpack_channel(log, scan.raster as usize, ScanChannel::Area, scratch) == Ok(true) {
                let to_raster = (!own).then(|| relative(origin.as_ref(), scan.pose.as_ref()));
                cycle = Some(cycle_lanes(&lines, scratch, to_raster));
            }
        }
        if let (Some(k), Some(scan)) = (key, key_scan) {
            if confirm {
                bars = crossings.live(log, tl, k, &lines, scratch);
            } else if log.raster.value(scan.raster as usize).feature.is_some() && averages.read(ScanChannel::Feature, log, tl, k, scratch).is_ok() {
                for stripe in crossings.stripes(scratch, &lines) {
                    bar(&mut out, &stripe, [0.; 3], rules);
                }
            }
        }
        // The fit and its kerb mask share a frame. Decode the mask once
        // for both mapped crossings and lane paint, after the feature mask.
        let area = scan_of.filter(|s| unpack_channel(log, s.raster as usize, ScanChannel::Area, scratch) == Ok(true))
            .map(|_| &scratch[..]);
        if let Some(p) = fitted.filter(|_| confirm && key.is_some()) {
            crossings.fill_mapped(p.zebras, p.car, &p.fit.origin, area, &mut bars);
        }
        // Lines stop at our own crossings only. Those over a side street end
        // where our lane's edge runs on.
        let ahead = bars.len();
        if let Some(pose) = key_scan.and_then(|s| s.pose).filter(|_| confirm) { crossings.add_beside(pose, &mut bars); }
        // Ease over from what this slot drew before, in the frame of the new fit.
        let before = self.previous.take().filter(|_| fitted.is_some_and(|p| p.easing))
            .map(|last| last.placed(fitted.map(|p| p.fit.origin).as_ref()));
        for (stripe, shift) in eased(&bars, before.as_ref().map(|b| &b.bars[..])) {
            bar(&mut out, &stripe, shift, rules);
        }
        let matcher = other.and_then(|o| {
            let p = tl.scan(o).points?;
            let lines = self.trace(log, p);
            Some(LineMatch::new(&lines, relative(tl.scan(o).pose.as_ref(), origin.as_ref())))
        });
        // The front slot's lines in this frame (single-colour paint
        // matches across APE's colour classes, which flip between scans).
        let joint = seam_key.and_then(|k| {
            let scan = tl.scan(k);
            let p = scan.points.filter(|&p| Some(p) != points)?;
            let lines = self.trace(log, p);
            Some(LineMatch::new(&lines, relative(scan.pose.as_ref(), origin.as_ref())).reach(SEAM_REACH).any_colour(!rules.yellow_lines))
        });
        if points.is_some() {
            let meters = origin.map_or(0.0, |o| o.meters);
            let mut strokes = if let Some(p) = fitted {
                p.strokes(rules, motorway, area, log, tl)
            } else {
                strokes(&lines, cycle.as_deref(), rules, motorway, meters, matcher.as_ref(), kit.live)
            };
            if own { strokes.retain(|s| !bars[..ahead].iter().any(|b| b.absorbs(s.a, s.b))); }
            if let Some(row) = fitted.and_then(|p| p.fit.key).or(key.copied())
                .and_then(|k| GiveWay::observed(&log.points, &tl.scans[..=k.first as usize])) {
                strokes.retain(|s| !row.overlaps(s));
                teeth(&mut out, &row);
            }
            if let Some(b) = &before {
                let then = Ink::new(&b.strokes);
                for s in &mut strokes { s.fade = [f64::from(u8::from(!then.covers(s))); 2]; }
            }
            let joins = joint.as_ref().map_or_else(|| vec![[None; 2]; strokes.len()], |j| seams(&strokes, j));
            for (s, join) in strokes.iter().zip(joins) {
                self.remember(s);
                quad(&mut out, s, join);
            }
            if let Some(p) = fitted {
                let now = Ink::new(&strokes);
                let gone = before.iter().flat_map(|b| &b.strokes).filter(|s| !now.covers(s));
                for s in gone { quad(&mut out, &Stroke { shift: [0.; 2], fade: [-1.; 2], ..*s }, [None; 2]); }
                self.previous = Some(Drawn { origin: p.fit.origin, strokes, bars });
            }
        }
        self.vertices.write(kit, &out);
        true
    }

    /// The recording's laid road around `pose`. Returns the frame it is
    /// drawn in and whether the geometry changed.
    pub fn laid(&mut self, kit: &Kit, laid: &Laid, pose: &PoseSample, rules: PaintRules, shown: [bool; 2]) -> Option<(PoseSample, bool)> {
        let bands = laid.painted(pose)?;
        let of = (shown, rules);
        let near = |o: &PoseSample| (o.east - pose.east).hypot(o.north - pose.north) < LaidPaint::REACH;
        let mut state = match self.laid.take().filter(|l| l.of == of && near(&l.origin)) {
            Some(state) if state.bands == bands => {
                let origin = state.origin;
                self.laid = Some(state);
                return Some((origin, false));
            }
            Some(state) => state,
            None => {
                self.reset_history();
                LaidPaint { of, origin: *pose, room: 0, bands: [0; laid::ROOMS] }
            }
        };
        let [lanes, crossings] = shown;
        let draw = |band: u32| {
            let mut out = vec![];
            let (strokes, [stripes, doubtful], row) = laid.ink(band, &state.origin);
            if let Some(row) = row.filter(|_| lanes) { teeth(&mut out, &row); }
            for stripe in stripes.iter().filter(|_| lanes).chain(doubtful.iter().filter(|_| crossings)) { bar(&mut out, stripe, [0.; 3], rules); }
            for stroke in strokes.iter().filter(|_| lanes) { quad(&mut out, stroke, [None; 2]); }
            out.truncate(LaidPaint::MOST);
            out
        };
        let new: Vec<_> = (0..laid::ROOMS).filter(|&i| bands[i] != state.bands[i]).map(|i| (i, draw(bands[i]))).collect();
        let most = new.iter().map(|(_, v)| v.len()).max().unwrap_or(0);
        if most > state.room {
            state.room = (most + most / 2).next_multiple_of(6).min(LaidPaint::MOST);
            let mut all = vec![PaintVertex::zeroed(); laid::ROOMS * state.room];
            for (room, &band) in all.chunks_exact_mut(state.room).zip(&bands).filter(|(_, b)| **b != 0) {
                let own = draw(band);
                room[..own.len()].copy_from_slice(&own);
            }
            self.vertices.write(kit, &all);
        } else {
            for (i, mut own) in new {
                own.resize(state.room, PaintVertex::zeroed());
                self.vertices.patch(kit, i * state.room, &own);
            }
        }
        state.bands = bands;
        let origin = state.origin;
        self.laid = Some(state);
        self.revision += 1;
        Some((origin, true))
    }

    pub fn is_laid(&self) -> bool {
        self.laid.is_some()
    }

    /// Unconnected BEV samples in their packet's car frame (forward/left cm).
    pub fn points(&mut self, kit: &Kit, log: &Log, packet: usize) -> bool {
        if self.point_packet == Some(packet) {
            return false;
        }
        self.forget_laid();
        self.drawn = None;
        self.lane_packet = None;
        self.point_packet = Some(packet);
        let mut out = vec![];
        for group in log.points.packets.items(packet) {
            // Diagnostics expose the reported class even where regional
            // rules override rendered lane paint. Cyan means unclassified.
            let (color, ink) = match group.color {
                1 => colors(Paint::White),
                2 => colors(Paint::Yellow),
                _ => (linear(0x69e1ed).to_array(), [0, 127, 159, 255]),
            };
            for p in log.points.points(group) {
                if out.len() + 6 > PAINT_CAP {
                    break;
                }
                let (x, z) = (-f32::from(p.y) * 0.01, -f32::from(p.x) * 0.01);
                for k in QUAD {
                    let dx = if k % 2 == 0 { -0.055 } else { 0.055 };
                    let dz = if k < 2 { -0.055 } else { 0.055 };
                    out.push(PaintVertex { position: [x + dx, 0.018, z + dz], shift: [0.; 3], color, edge: [0.; 3], ink, seam: [0.; 3] });
                }
            }
        }
        self.vertices.write(kit, &out);
        true
    }

    pub fn lanes(&mut self, kit: &Kit, log: &Log, packet: usize, meters: f64, all: bool, section: Option<&crate::analysis::world::Section>) -> bool {
        let key = (packet, all, section.map(|s| s.revision));
        if self.lane_packet == Some(key) {
            return false;
        }
        self.forget_laid();
        self.drawn = None;
        self.point_packet = None;
        self.lane_packet = Some(key);
        let mut out = vec![];
        let color = linear(0xe4e8ed).to_array();
        let mut emit = |a: [f64; 2], b: [f64; 2], confidence: f64| {
            let (x, z) = (b[0] - a[0], b[1] - a[1]);
            self.lines.push([a, b].map(|p| p.map(|v| v as f32)));
            let radius = 0.06 / x.hypot(z).max(0.001);
            for k in QUAD {
                let p = if k < 2 { a } else { b };
                let d = if k % 2 == 1 { radius } else { -radius };
                out.push(PaintVertex {
                    position: [(p[0] - z * d) as f32, 0.013, (p[1] + x * d) as f32],
                    shift: [0.0; 3],
                    color,
                    edge: [(-z * d) as f32, (x * d) as f32, d.signum() as f32],
                    ink: graphite((115. + 140. * confidence) as u8),
                    seam: [0.; 3],
                });
            }
        };
        if let Some(s) = section {
            super::lane_road::markings(s, emit);
        } else {
            super::lane_road::boundaries(log, packet, meters, all, |a, b| emit(a, b, 1.));
        }
        self.vertices.write(kit, &out);
        true
    }

    /// The markings read from the surface scans, in the memory's frame.
    pub fn remembered(&mut self, kit: &Kit, trace: &Trace, except: Vec<usize>, rules: PaintRules) -> bool {
        let key = (trace.revision, except, rules);
        if self.remembered.as_ref() == Some(&key) {
            return false;
        }
        let mut out = vec![];
        for (_, mark) in trace.marks.iter().enumerate().filter(|(i, _)| !key.1.contains(i)) {
            marking(&mut out, mark, rules);
        }
        self.remembered = Some(key);
        self.vertices.write(kit, &out);
        true
    }

    fn remember(&mut self, s: &Stroke) {
        if s.alpha[0].max(s.alpha[1]) > 0.4 {
            self.lines.push([s.a, s.b].map(|p| p.map(|v| v as f32)));
        }
    }

    pub fn write_uniform(&self, kit: &Kit) {
        kit.write(&self.uniform, &self.uniform_value);
    }

    /// Only lines traced from a recorded points packet can extend the
    /// pavement. A lane boundary inferred by the renderer is not evidence.
    pub fn measured(&self) -> bool {
        self.visible && !self.lines.is_empty() && self.drawn.is_some_and(|keys| keys[0].is_some())
    }

    pub fn bind(&mut self, gpu: &PaintGpu, asphalt: &wgpu::TextureView, version: u32) {
        if self.group.as_ref().is_some_and(|(v, _)| *v == version) {
            return;
        }
        let group = gpu.kit.group(
            "paint",
            &gpu.layout,
            &[(8, self.uniform.as_entire_binding()), (9, wgpu::BindingResource::TextureView(asphalt)), (10, wgpu::BindingResource::Sampler(&gpu.sampler)),
                (12, wgpu::BindingResource::Sampler(&gpu.clamp)), (13, wgpu::BindingResource::TextureView(&gpu.seen))],
        );
        self.group = Some((version, group));
    }

    pub fn count(&self) -> u32 {
        self.vertices.count
    }

    #[cfg(feature = "native")]
    pub fn warm(&self, gpu: &PaintGpu, pass: &mut wgpu::RenderPass<'_>) {
        if let Some((_, group)) = &self.group {
            warm_flat::<PaintVertex>(&gpu.kit, pass, &gpu.pipeline, group);
        }
    }

    pub fn draw(&self, gpu: &PaintGpu, pass: &mut wgpu::RenderPass<'_>) {
        let Some((_, group)) = &self.group else { return };
        if !self.visible || self.vertices.count == 0 {
            return;
        }
        pass.set_pipeline(&gpu.pipeline);
        pass.set_bind_group(1, group, &[]);
        self.vertices.draw(pass);
    }

    pub fn bytes(&self) -> u64 {
        self.vertices.bytes()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_line_that_turns_to_dashes_keeps_only_those() {
        let piece = |x: f64, i: i32| Stroke {
            a: [x, -f64::from(i)], b: [x, -f64::from(i) - 1.], normals: [[-1., 0.]; 2], width: 0.2, paint: Paint::White, shift: [0.; 2], fade: [0.; 2], alpha: [1.; 2],
        };
        let solid: Vec<_> = (0..30).map(|i| piece(1.8, i)).collect();
        let dashed: Vec<_> = (0..30).filter(|i| i % 9 < 3).map(|i| piece(1.9, i)).collect();
        assert!(dashed.iter().all(|s| Ink::new(&solid).covers(s)));
        assert_eq!(solid.iter().filter(|s| Ink::new(&dashed).covers(s)).count(), dashed.len());
        // Farther aside it is another line.
        assert!(!Ink::new(&solid).covers(&piece(2.6, 5)));
    }

    #[test]
    fn a_corrected_crossing_glides_or_fades_over_and_never_pops() {
        let row = |x: f64, z: f64| (0..6).map(|i| Stripe { x: x + f64::from(i), z, c: 1., s: 0., span: 3. }).collect::<Vec<_>>();
        let shifts = |now: &[Stripe], then: &[Stripe]| eased(now, Some(then)).into_iter().map(|(b, s)| (b.z, s)).collect::<Vec<_>>();
        // Half a metre closer: each stripe starts where it was.
        assert_eq!(shifts(&row(0., -20.), &row(0., -20.5)), vec![(-20., [0., -1., 0.]); 6]);
        // One more stripe comes in beside them.
        let wider = shifts(&row(-1., -20.), &row(0., -20.));
        assert_eq!(wider[0], (-20., [0., 0., 1.]));
        assert_eq!(wider[1..6], [(-20., [0.; 3]); 5]);
        // The sixth of the old ones goes.
        assert_eq!(wider[6..], [(-20., [0., 0., -1.])]);
        // Three metres off is another place: both show for a while.
        let far = shifts(&row(0., -17.), &row(0., -20.));
        assert_eq!(far[..6], [(-17., [0., 0., 1.]); 6]);
        assert_eq!(far[6..], [(-20., [0., 0., -1.]); 6]);
        // Paused or on a seek nothing is on its way.
        assert_eq!(eased(&row(0., -17.), None).len(), 6);
    }
}
