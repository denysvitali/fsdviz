//! Show the current APE forecast. A recorded route is never a substitute
//! for a missing plan. The comparison marker can use observed poses only.
use crate::analysis::forecast::{ForecastPoint, RecordedPoint};
use crate::analysis::obstacles::{hump, BUMP};
use glam::Vec3;

#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
mod overlap;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub(crate) use overlap::PlanCheck;

/// Position, straight linear colour, alpha and path coordinates.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct RibbonVertex {
    pub position: [f32; 3],
    pub color: [f32; 4],
    /// Signed lateral coordinate, arc length, total metres and style.
    /// Style is +1 engaged, −1 manual, 0 comparison, 2 lane support.
    pub guide: [f32; 4],
    /// How hard the plan brakes there, 0 to 1.
    pub brakes: f32,
}

/// Half the width of the path: a stripe in the car, on a page as wide as the
/// car that will take it.
pub const STRIPE: f64 = 0.71;
pub const CAR_WIDE: f64 = 0.92;
/// The path's blue on a page (paint.wgsl), for marks that belong to it.
pub const AZURE: u32 = 0x57b2ff;
/// Height over the road.
const LIFT: f32 = 0.049;
/// Metres between its vertices on a speed bump.
const FINE: f64 = 0.1;
/// Points of the plan to either side that smooth its braking.
const SMOOTH: usize = 2;

const QUAD: [usize; 6] = [0, 1, 2, 2, 1, 3];

fn lin(hex: u32) -> Vec3 {
    crate::render::light::linear(hex)
}

fn push(out: &mut Vec<RibbonVertex>, x: f64, y: f32, z: f64, c: Vec3, alpha: f32) {
    out.push(RibbonVertex { position: [x as f32, y, z as f32], color: [c.x, c.y, c.z, alpha], guide: [0.; 4], brakes: 0. });
}

/// Cross section in the model's frame. The live stripe and the comparison
/// plot follow the rear axle. On replay the active plan sweeps the leading
/// bumper, so even the last metre before a stop is visible beyond the car.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Section {
    half: f64,
    z: f64,
}

impl Section {
    const fn axle(half: f64) -> Self {
        Self { half, z: 0. }
    }

    #[cfg(any(target_arch = "wasm32", feature = "native"))]
    pub(super) fn sweep(f: &crate::render::frame::Frame, recorded: bool) -> Option<Self> {
        use crate::analysis::forecast::{current_forecast, leading, Bumper};
        use crate::render::frame::Toggle;
        if !recorded || !f.seekable || !f.engaged || f.cursor.is_some()
            || !f.layers.has(Toggle::Route) || f.layers.has(Toggle::Thread) || f.layers.has(Toggle::SignalsOnly)
        {
            return None;
        }
        let fp = f.footprint?;
        let (_, plan) = current_forecast(f.log, f.time)?;
        let z = match leading(plan, f.log.gear_at(f.time))? {
            Bumper::Front => fp.front,
            Bumper::Rear => fp.rear,
        };
        Some(Self { half: fp.half_width, z })
    }
}

/// One strip follows the plan's headings. Project the full cross section
/// at every sample, including through bends. Keep the plan's arc length
/// for braking and placement. Each join shares the previous two vertices.
fn ribbon(path: &[ForecastPoint], manual: bool, section: Section, bumps: &[f32]) -> Vec<RibbonVertex> {
    let Some(first) = path.first() else { return vec![] };
    let (fill, alpha, style) = if manual { (lin(0xaebecf), 0.37, -1.) } else { (lin(0x0458e8), 0.84, 1.) };
    let span = |w: &[ForecastPoint]| (w[1].x - w[0].x).hypot(w[1].z - w[0].z);
    let length = path.windows(2).map(span).sum::<f64>() as f32;
    // From easing off to a firm stop, over the third of a second around each
    // point: the plan's own steps would paint stripes.
    let brakes: Vec<f32> = (0..path.len()).map(|i| {
        let near = &path[i.saturating_sub(SMOOTH)..(i + SMOOTH + 1).min(path.len())];
        let mean = near.iter().map(|p| p.acceleration).sum::<f64>() / near.len() as f64;
        ((-mean - 0.35) / 1.15).clamp(0., 1.) as f32
    }).collect();
    let edge = |p: &ForecastPoint, brakes: f32, meters: f64| {
        let (s, c) = p.heading.sin_cos();
        // Extend either side for the pixel filter.
        [-1.25, 1.25].map(|side| {
            let x = p.x + section.z * s - section.half * side * c;
            let z = p.z + section.z * c + section.half * side * s;
            let climb = bumps.iter().map(|b| hump(z as f32 + b)).fold(0., f32::max);
            RibbonVertex {
                position: [x as f32, LIFT + climb, z as f32],
                color: [fill.x, fill.y, fill.z, alpha],
                guide: [side as f32, meters as f32, length, style],
                brakes,
            }
        })
    };
    let mut out = Vec::with_capacity((path.len() - 1) * QUAD.len());
    let mut last = edge(first, brakes[0], 0.);
    let mut meters = 0.;
    for (pair, brakes) in path.windows(2).zip(brakes.windows(2)) {
        let d = span(pair);
        if d < 0.001 { meters += d; continue; }
        let mut pieces = 1.;
        if !bumps.is_empty() {
            // Subdivide only the part that can actually touch the bump.
            let next = edge(&pair[1], brakes[1], meters + d);
            let z = [last[0], last[1], next[0], next[1]].map(|v| v.position[2]);
            let near = z.into_iter().fold(f32::INFINITY, f32::min) - BUMP[0]
                ..z.into_iter().fold(f32::NEG_INFINITY, f32::max) + BUMP[0];
            if bumps.iter().any(|b| near.contains(&-b)) { pieces = (d / FINE).ceil().max(1.); }
        }
        for i in 1..=pieces as u32 {
            let t = f64::from(i) / pieces;
            let next = edge(&between(pair, t), brakes[0] + (brakes[1] - brakes[0]) * t as f32, meters + d * t);
            out.extend([last[0], last[1], next[0], next[0], last[1], next[1]]);
            last = next;
        }
        meters += d;
    }
    out
}

/// The plan between two of its points.
fn between(pair: &[ForecastPoint], t: f64) -> ForecastPoint {
    let (a, b) = (pair[0], pair[1]);
    let mix = |a: f64, b: f64| a + (b - a) * t;
    let turn = (b.heading - a.heading + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
    ForecastPoint {
        x: mix(a.x, b.x), z: mix(a.z, b.z), meters: mix(a.meters, b.meters), speed: mix(a.speed, b.speed),
        seconds: mix(a.seconds, b.seconds), heading: a.heading + turn * t, acceleration: mix(a.acceleration, b.acceleration),
    }
}

/// The lane-support cue belongs to the flagged ego spline, even when
/// the normal paint comes from BEV or the route layer is hidden.
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
fn lane_support(log: &crate::log::Log, time: f64) -> Option<(f64, Vec<RibbonVertex>)> {
    let lanes = &log.lanes;
    let &[side, action] = lanes.support.sample(time)?;
    let color = match action {
        1 | 2 => lin(0x1381ff),
        3 | 4 => lin(0xed4e3b),
        _ => return None,
    };
    let packet = lanes.packets.sample(time)?;
    let mut flagged = lanes.packets.items(packet).iter().filter(|lane| lane.ego);
    let ego = flagged.next()?;
    if flagged.next().is_some() || !matches!(side, 1 | 2) {
        return None;
    }
    let edge = lanes.lines(ego)[side as usize];
    let points = super::road_wear::curve(edge);
    let mut out = Vec::with_capacity(points.len() * QUAD.len());
    // A bright central line with fading shoulders, pulsed on replay time.
    let pulse = 0.85 + 0.15 * (time * 10.).cos() as f32;
    for pair in points.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let (x, z) = (b[0] - a[0], b[1] - a[1]);
        let length = x.hypot(z);
        if !(0.001..=100.).contains(&length) {
            continue;
        }
        for k in QUAD {
            let p = if k < 2 { a } else { b };
            let d = if k % 2 == 0 { -0.29 } else { 0.29 };
            let alpha = pulse * ((38. + p[1]) / 18.).clamp(0., 1.) as f32
                * ((9. - p[1]) / 5.).clamp(0., 1.) as f32;
            out.push(RibbonVertex {
                position: [(p[0] - z * d / length) as f32, 0.055, (p[1] + x * d / length) as f32],
                color: color.extend(alpha).to_array(),
                guide: [d.signum() as f32, 0., 0., 2.],
                brakes: 0.,
            });
        }
    }
    Some((lanes.packets.time(packet), out))
}

/// ribbon.ts `drawComparison`: amber dashes along the recorded positions
/// at the forecast's timestamps, rings at the picked sample.
pub fn comparison(predicted: &[ForecastPoint], actual: &[RecordedPoint], cursor: usize) -> Vec<RibbonVertex> {
    let (gold, highlight) = (lin(0xffac22), lin(0x41baff));
    let mut out = vec![];
    for w in actual.windows(2) {
        let (a, b) = (w[0], w[1]);
        let (x, z) = (b.x - a.x, b.z - a.z);
        let len = x.hypot(z);
        let scale = 0.048 / if len == 0.0 { 1.0 } else { len };
        for k in QUAD {
            let w = if k % 2 == 1 { scale } else { -scale };
            let f = if k < 2 { 0.0 } else { 0.68 };
            push(&mut out, a.x + f * x + w * z, 0.084, a.z + f * z - w * x, gold, 1.0);
        }
    }
    let mut ring = |x: f64, z: f64, r: f64, color: Vec3| {
        for j in 0..40 {
            for k in QUAD {
                let theta = (j + usize::from(k >= 2)) as f64 * std::f64::consts::PI / 20.0;
                let radius = r - if k % 2 == 1 { 0.0 } else { 0.095 };
                push(&mut out, x + theta.cos() * radius, 0.09, z + theta.sin() * radius, color, 1.0);
            }
        }
    };
    if let Some(p) = predicted.get(cursor) {
        ring(p.x, p.z, 0.53, highlight);
    }
    if let Some(p) = actual.get(cursor) {
        ring(p.x, p.z, 0.33, gold);
    }
    out
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub use gpu::Ribbon;

#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod gpu {
    use super::*;
    use crate::analysis::forecast::{current_forecast, recorded_on, samples};
    use crate::analysis::pose::{pose_at, relative, with_poses, PoseSample};
    use crate::log::model::FORECAST_POINTS;
    use crate::render::frame::{Frame, SceneLayer, Toggle};
    use crate::render::layers::env_gpu::{floats, Binding, Kit, Shader};
    use crate::render::layers::paint::{flat_pipeline, Dynamic, FlatUniform};
    use crate::render::renderer::{Painter, Renderer};
    use std::cell::RefCell;
    use std::rc::Rc;

    const ATTRIBUTES: [wgpu::VertexAttribute; 4] = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x4, 2 => Float32x4, 3 => Float32];
    /// Quads: one per interval, more over a few bumps.
    const STRIP: usize = FORECAST_POINTS - 1 + 4 * 64;

    struct RibbonPainter {
        kit: Kit,
        module: Shader,
        layout: wgpu::BindGroupLayout,
        pipeline: wgpu::RenderPipeline,
        uniform: wgpu::Buffer,
        group: wgpu::BindGroup,
        ribbon: Dynamic,
        comparison: Dynamic,
        support: Dynamic,
        support_uniform: wgpu::Buffer,
        support_group: wgpu::BindGroup,
        show_ribbon: bool,
        show_comparison: bool,
    }

    impl RibbonPainter {
        fn new(kit: Kit) -> RibbonPainter {
            let module = kit.paint_module();
            let layout = kit.layout("ribbon", &[(8, Binding::Uniform)]);
            let pipeline = Self::build(&kit, &module, &layout);
            let uniform = kit.uniform("ribbon", &FlatUniform::default());
            let group = kit.group("ribbon", &layout, &[(8, uniform.as_entire_binding())]);
            let support_uniform = kit.uniform("lane support", &FlatUniform::default());
            let support_group = kit.group("lane support", &layout, &[(8, support_uniform.as_entire_binding())]);
            RibbonPainter {
                support: Dynamic::new("lane support", 63 * 16 * QUAD.len()),
                support_uniform,
                support_group,
                kit,
                module,
                layout,
                pipeline,
                uniform,
                group,
                ribbon: Dynamic::new("ribbon", STRIP * QUAD.len()),
                // One quad per interval, plus two rings.
                comparison: Dynamic::new("comparison", (FORECAST_POINTS - 1 + 2 * 40) * QUAD.len()),
                show_ribbon: false,
                show_comparison: false,
            }
        }

        fn build(kit: &Kit, module: &Shader, layout: &wgpu::BindGroupLayout) -> wgpu::RenderPipeline {
            let buffers = [Some(floats(12, wgpu::VertexStepMode::Vertex, &ATTRIBUTES))];
            flat_pipeline(kit, module, layout, "ribbon", ("vs_ribbon", "fs_ribbon"), &buffers)
        }
    }

    impl Painter for RibbonPainter {
        #[cfg(feature = "native")]
        fn warm(&mut self, pass: &mut wgpu::RenderPass<'_>) {
            crate::render::layers::paint::warm_flat::<RibbonVertex>(&self.kit, pass, &self.pipeline, &self.group);
        }

        fn blend(&self, pass: &mut wgpu::RenderPass<'_>) {
            if !self.show_ribbon && self.support.count == 0 {
                return;
            }
            pass.set_pipeline(&self.pipeline);
            if self.show_ribbon {
                pass.set_bind_group(1, &self.group, &[]);
                self.ribbon.draw(pass);
                if self.show_comparison {
                    self.comparison.draw(pass);
                }
            }
            if self.support.count > 0 {
                pass.set_bind_group(1, &self.support_group, &[]);
                self.support.draw(pass);
            }
        }
    }

    // Keep the geometry in the packet frame. The gradient and manual arrows
    // advance along it, so replacing the plan doesn't snap them forward.
    // Route metres accumulate in both Drive and Reverse.
    fn placement(origin: Option<&PoseSample>, now: Option<&PoseSample>) -> ([f32; 4], f32) {
        let advance = origin.zip(now).map_or(0., |(a, b)| (b.meters - a.meters) as f32);
        (FlatUniform::place(relative(origin, now)), advance)
    }

    /// The ribbon layer (registered after the road, so it draws over paint).
    #[derive(Default)]
    pub struct Ribbon {
        painter: Option<Rc<RefCell<RibbonPainter>>>,
        drawn: Option<(f64, bool, Section)>,
        compared: Option<(f64, usize, usize)>,
        place: Option<FlatUniform>,
        sweep: Vec<overlap::Crossing>,
        support_at: Option<(f64, u64, Option<PoseSample>)>,
    }

    impl Ribbon {
        /// GPU bytes held by the vertex buffers.
        pub fn bytes(&self) -> u64 {
            self.painter.as_ref().map_or(0, |p| {
                let p = p.borrow();
                p.ribbon.bytes() + p.comparison.bytes() + p.support.bytes() + 2 * size_of::<FlatUniform>() as u64
            })
        }
    }

    impl SceneLayer for Ribbon {
        fn name(&self) -> &'static str {
            "ribbon"
        }

        fn reset_history(&mut self) {
            self.drawn = None;
            self.compared = None;
            self.support_at = None;
        }

        fn update(&mut self, r: &mut Renderer, f: &Frame) {
            r.plan_check.overlap = None;
            let painter = self
                .painter
                .get_or_insert_with(|| {
                    let p = Rc::new(RefCell::new(RibbonPainter::new(Kit::new(r))));
                    r.add_painter(p.clone());
                    p
                })
                .clone();
            let mut p = painter.borrow_mut();
            if p.kit.target != r.target() {
                p.kit.target = r.target();
                p.pipeline = RibbonPainter::build(&p.kit, &p.module, &p.layout);
                r.request_redraw();
            }
            // The cue pulses on replay time. While paused, new packets
            // or a change of displayed pose can still move it.
            let cue = (f.time, f.log.records, f.pose);
            if self.support_at != Some(cue) {
                self.support_at = Some(cue);
                if let Some((time, vertices)) = lane_support(f.log, f.time) {
                    let origin = with_poses!(f.poses, route => pose_at(route, time));
                    let place = FlatUniform::place(relative(origin.as_ref(), f.pose.as_ref()));
                    let kit = p.kit.clone();
                    p.support.write(&kit, &vertices);
                    kit.write(&p.support_uniform, &FlatUniform { place, ..Default::default() });
                    r.request_redraw();
                } else if p.support.count > 0 {
                    p.support.count = 0;
                    r.request_redraw();
                }
            }
            #[cfg(feature = "capture")]
            if let Some(path) = &r.driven_path {
                let kit = p.kit.clone();
                p.ribbon.write(&kit, &ribbon(path, true, Section::axle(STRIPE), &[]));
                p.show_ribbon = p.ribbon.count > 0;
                p.show_comparison = false;
                kit.write(&p.uniform, &FlatUniform {
                    place: [1., 0., 0., 0.], paint: [0., 0., 1., 0.], ..Default::default()
                });
                r.request_redraw();
                return;
            }
            let plan = f.layers.has(Toggle::Route).then(|| current_forecast(f.log, f.time)).flatten();
            let Some((time, forecast)) = plan else {
                if p.show_ribbon {
                    p.show_ribbon = false;
                    r.request_redraw();
                }
                return;
            };
            // Poses arrive more frequently than forecasts. They can move
            // the entire strip or add a comparison point without changing
            // the plan's own vertices.
            let thread = f.layers.has(Toggle::Thread);
            let page = r.recorded.is_some() && !thread;
            let section = Section::sweep(f, page).unwrap_or_else(|| Section::axle(if page { CAR_WIDE } else { STRIPE }));
            let key = (time, f.engaged, section);
            let cursor = f.cursor.map(|c| (time, c, with_poses!(f.poses, route => route.len())));
            let origin = with_poses!(f.poses, route => pose_at(route, time));
            let (place, advance) = placement(origin.as_ref(), f.pose.as_ref());
            if self.drawn != Some(key) || self.compared != cursor {
                let kit = p.kit.clone();
                let predicted = samples(forecast);
                if self.drawn != Some(key) {
                    let bumps: Vec<f32> = f.bumps.iter().map(|b| b + advance).collect();
                    let strip = ribbon(&predicted, !f.engaged, section, &bumps);
                    self.sweep.clear();
                    if section.z != 0. { overlap::sections(&strip, &mut self.sweep); }
                    p.ribbon.write(&kit, &strip);
                    self.drawn = Some(key);
                }
                if let Some((_, c, _)) = cursor.filter(|&k| self.compared != Some(k)) {
                    let actual = with_poses!(f.poses, route => recorded_on(route, f.log, time, &predicted));
                    p.comparison.write(&kit, &comparison(&predicted, &actual, c));
                }
                self.compared = cursor;
                r.request_redraw();
            }
            let show = p.ribbon.count > 0;
            if p.show_ribbon != show {
                p.show_ribbon = show;
                r.request_redraw();
            }
            p.show_comparison = cursor.is_some();
            let paint = [advance, if thread { 1. } else { 0. }, 0., section.half as f32];
            let [from, to] = r.plan_check.compare(&self.sweep, place, advance).unwrap_or_default();
            let uniform = FlatUniform { place, paint, mode: [from, to, 0., 0.], ..Default::default() };
            if self.place != Some(uniform) {
                self.place = Some(uniform);
                p.kit.write(&p.uniform, &uniform);
                r.request_redraw();
            }
        }
    }

    #[test]
    fn chevrons_stay_with_the_car_when_a_forecast_is_replaced() {
        let packet = PoseSample { meters: 230_000., ..Default::default() };
        for direction in [-1., 1.] {
            let car = PoseSample { meters: packet.meters + 0.45, east: 0.45 * direction, ..packet };
            let tip = |origin| {
                let (place, advance) = placement(Some(origin), Some(&car));
                place[3] - direction as f32 * (6. + advance)
            };
            assert!((tip(&packet) - tip(&car)).abs() < 1e-5);
        }
        assert_eq!(placement(None, Some(&packet)), ([1., 0., 0., 0.], 0.));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn point(x: f64, z: f64) -> ForecastPoint {
        ForecastPoint { x, z, ..Default::default() }
    }

    #[test]
    fn a_short_plan_projects_the_leading_corners_in_the_planned_heading() {
        for (z, dir) in [(-3.7, -1.), (1., 1.)] {
            let end = ForecastPoint { heading: -0.32, ..point(0.11, dir * 0.85) };
            let edge = Section { half: 0.91, z };
            let v = ribbon(&[point(0., 0.), end], false, edge, &[]);
            assert_eq!(v.len(), 6);
            for i in [0, 1] { assert_eq!(v[i].position[2], z as f32); }
            let (s, c) = end.heading.sin_cos();
            for i in [2, 5] {
                let [x, _, along] = v[i].position;
                let (dx, dz) = (f64::from(x) - end.x, f64::from(along) - end.z);
                assert!((dx * c - dz * s + edge.half * f64::from(v[i].guide[0])).abs() < 1e-6);
                assert!((dx * s + dz * c - z).abs() < 1e-6);
                assert_eq!(v[i].guide[1], v[i].guide[2]);
            }
        }
    }

    #[test]
    fn guide_tracks_arc_length_and_shares_the_join_in_a_bend() {
        let path = [point(0., 0.), point(0., -3.), point(4., -6.)];
        let v = ribbon(&path, false, Section::axle(STRIPE), &[]);
        assert_eq!(v.len(), 12);
        assert_eq!(v[0].guide, [-1.25, 0., 8., 1.]);
        assert_eq!(v[2], v[6]);
        assert_eq!(v[5], v[7]);
        assert_eq!(v[5].guide, [1.25, 3., 8., 1.]);
        assert_eq!(v[11].guide, [1.25, 8., 8., 1.]);
        assert!(ribbon(&[path[0], path[0]], false, Section::axle(STRIPE), &[]).is_empty());
    }

    #[test]
    fn unused_plans_turn_grey() {
        let blue = ribbon(&[point(0., 0.), point(0., -5.)], false, Section::axle(STRIPE), &[]);
        let grey = ribbon(&[point(0., 0.), point(0., -5.)], true, Section::axle(STRIPE), &[]);
        let c = |v: &RibbonVertex| v.color;
        let b = c(&blue[0]);
        let g = c(&grey[0]);
        assert!(b[2] > 2.0 * b[0]);
        assert!(g[0] > b[0] && g[2] < 1.5 * g[0]);
        assert!(g[3] < b[3] * 0.5);
    }

    /// 36 km/h straight on for 3 s, braking after the first.
    fn plan() -> Vec<ForecastPoint> {
        (0..40).map(|i| f64::from(i) * 3. / 39.).map(|t| ForecastPoint {
            z: -10. * t, meters: 10. * t, speed: 36., seconds: t, acceleration: if t > 1. { -2. } else { 0. }, ..Default::default()
        }).collect()
    }

    #[test]
    fn it_climbs_over_a_bump_and_joins_up_again() {
        let flat = ribbon(&plan(), false, Section::axle(CAR_WIDE), &[]);
        let v = ribbon(&plan(), false, Section::axle(CAR_WIDE), &[12.3]);
        assert!(v.len() > flat.len() && v.len() < flat.len() + 24 * QUAD.len());
        assert!(v.chunks(6).collect::<Vec<_>>().windows(2).all(|w| w[0][2] == w[1][0] && w[0][5] == w[1][1]));
        for p in &v {
            let over = p.position[1] - LIFT - hump(p.position[2] + 12.3);
            assert!(over.abs() < 1e-6 && (p.position[1] > LIFT) == ((p.position[2] + 12.3).abs() < 0.4999), "{p:?}");
        }
        assert_eq!(v.last().unwrap().guide, flat.last().unwrap().guide);
    }

    #[test]
    fn it_tells_where_the_car_brakes() {
        let v = ribbon(&plan(), false, Section::axle(CAR_WIDE), &[]);
        // Easing in around the first second, 10 m on.
        assert!(v.iter().all(|p| p.guide[1] > 8. || p.brakes == 0.) && v.iter().all(|p| p.guide[1] < 12. || p.brakes == 1.));
        // Not from one point to the next.
        assert!(v.chunks(6).all(|q| (q[2].brakes - q[0].brakes).abs() < 0.4));
    }

    #[test]
    fn comparison_draws_dashes_and_two_rings() {
        let predicted = [point(0., 0.), point(0., -5.)];
        let actual = [RecordedPoint { x: 0.0, z: 0.0, seconds: 0.0, speed: None }, RecordedPoint { x: 0.2, z: -5.0, seconds: 0.5, speed: None }];
        let v = comparison(&predicted, &actual, 1);
        assert_eq!(v.len(), 6 + 2 * 40 * 6);
        assert!(v.iter().all(|p| p.guide[3] == 0.));
    }
}

#[test]
fn support_uses_only_the_indicated_ego_edge_and_fresh_packets() {
    use crate::log::{Lane, LanePoint, Log};
    let mut log = Log::default();
    let lanes = &mut log.lanes;
    for y in [2., -2.] {
        for x in [-5., 20.] {
            lanes.points.push(LanePoint { x, y, dx: 25., dy: 0. });
        }
    }
    let lane = Lane { ego: true, start: 0, len: [0, 2, 2], styles: [0; 2] };
    lanes.packets.stage(Lane { ego: false, ..lane }).unwrap();
    lanes.packets.commit(0., ());
    lanes.packets.stage(lane).unwrap();
    lanes.packets.commit(0.1, ());
    lanes.support.push(0., [1, 3]);
    lanes.support.push(0.2, [2, 4]);
    lanes.support.push(0.3, [2, 1]);
    lanes.support.push(0.4, [1, 5]);
    lanes.support.push(0.5, [1, 3]);
    lanes.packets.stage(lane).unwrap();
    lanes.packets.commit(0.9, ());
    assert!(lane_support(&log, 0.05).is_none());
    for (t, sign, channel) in [(0.15, -1., 0), (0.25, 1., 0), (0.35, 1., 2)] {
        let (time, v) = lane_support(&log, t).unwrap();
        assert_eq!(time, 0.1);
        assert!(!v.is_empty());
        assert!(v.iter().all(|p| p.position[0] * sign > 0. && p.color[channel] > 0.8));
    }
    for t in [0.45, 0.7, 1.1] {
        assert!(lane_support(&log, t).is_none());
    }
}
