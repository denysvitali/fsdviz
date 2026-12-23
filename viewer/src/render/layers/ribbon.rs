//! Show the current APE forecast. A recorded route is never a substitute
//! for a missing plan. The comparison marker can use observed poses only.
use crate::analysis::forecast::{ForecastPoint, RecordedPoint};
use glam::Vec3;

/// Position, straight linear colour, alpha and path coordinates.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct RibbonVertex {
    pub position: [f32; 3],
    pub color: [f32; 4],
    /// Signed lateral coordinate, arc length, total metres and style.
    /// Style is +1 engaged, −1 manual, 0 comparison, 2 lane support.
    pub guide: [f32; 4],
}

const QUAD: [usize; 6] = [0, 1, 2, 2, 1, 3];

fn lin(hex: u32) -> Vec3 {
    crate::render::light::linear(hex)
}

fn push(out: &mut Vec<RibbonVertex>, x: f64, y: f32, z: f64, c: Vec3, alpha: f32) {
    out.push(RibbonVertex { position: [x as f32, y, z as f32], color: [c.x, c.y, c.z, alpha], guide: [0.; 4] });
}

/// One strip follows the plan's headings, with a little room for the
/// pixel filter. Use unsigned arc length so marks also work in reverse.
/// Each join shares the exact two vertices of the previous segment.
pub fn ribbon(path: &[ForecastPoint], manual: bool) -> Vec<RibbonVertex> {
    let Some(first) = path.first() else { return vec![] };
    let (fill, alpha, style) = if manual { (lin(0xaebecf), 0.37, -1.) } else { (lin(0x0458e8), 0.84, 1.) };
    let span = |w: &[ForecastPoint]| (w[1].x - w[0].x).hypot(w[1].z - w[0].z);
    let length = path.windows(2).map(span).sum::<f64>() as f32;
    let edge = |p: &ForecastPoint, meters: f64| {
        let (s, c) = p.heading.sin_cos();
        [-1.25, 1.25].map(|side| RibbonVertex {
            position: [(p.x - 0.71 * side * c) as f32, 0.049, (p.z + 0.71 * side * s) as f32],
            color: [fill.x, fill.y, fill.z, alpha],
            guide: [side as f32, meters as f32, length, style],
        })
    };
    let mut out = Vec::with_capacity((path.len() - 1) * QUAD.len());
    let mut last = edge(first, 0.);
    let mut meters = 0.;
    for pair in path.windows(2) {
        let d = span(pair);
        meters += d;
        if d < 0.001 { continue; }
        let next = edge(&pair[1], meters);
        out.extend([last[0], last[1], next[0], next[0], last[1], next[1]]);
        last = next;
    }
    out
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
    use crate::render::layers::env_gpu::{floats, Binding, Kit};
    use crate::render::layers::paint::{flat_pipeline, Dynamic, FlatUniform};
    use crate::render::renderer::{Painter, Renderer, Target};
    use std::cell::RefCell;
    use std::rc::Rc;

    const ATTRIBUTES: [wgpu::VertexAttribute; 3] = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x4, 2 => Float32x4];

    struct RibbonPainter {
        kit: Kit,
        module: wgpu::ShaderModule,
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
            let module = kit.module("ribbon", include_str!("../shaders/paint.wgsl"));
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
                // One quad per interval, plus two rings for the comparison.
                ribbon: Dynamic::new("ribbon", (FORECAST_POINTS - 1) * QUAD.len()),
                comparison: Dynamic::new("comparison", (FORECAST_POINTS - 1 + 2 * 40) * QUAD.len()),
                show_ribbon: false,
                show_comparison: false,
            }
        }

        fn build(kit: &Kit, module: &wgpu::ShaderModule, layout: &wgpu::BindGroupLayout) -> wgpu::RenderPipeline {
            let buffers = [Some(floats(11, wgpu::VertexStepMode::Vertex, &ATTRIBUTES))];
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
        target: Option<Target>,
        drawn: Option<(f64, bool)>,
        compared: Option<(f64, usize, usize)>,
        place: Option<([f32; 4], f32, bool)>,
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
        }

        fn update(&mut self, r: &mut Renderer, f: &Frame) {
            let painter = self
                .painter
                .get_or_insert_with(|| {
                    let p = Rc::new(RefCell::new(RibbonPainter::new(Kit::new(r))));
                    r.add_painter(p.clone());
                    p
                })
                .clone();
            let mut p = painter.borrow_mut();
            if self.target != Some(r.target()) {
                self.target = Some(r.target());
                p.kit.target = r.target();
                p.pipeline = RibbonPainter::build(&p.kit, &p.module, &p.layout);
                r.request_redraw();
            }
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
            #[cfg(feature = "capture")]
            if let Some(path) = &r.driven_path {
                let kit = p.kit.clone();
                p.ribbon.write(&kit, &ribbon(path, true));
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
            let key = (time, f.engaged);
            let cursor = f.cursor.map(|c| (time, c, with_poses!(f.poses, route => route.len())));
            if self.drawn != Some(key) || self.compared != cursor {
                let kit = p.kit.clone();
                let predicted = samples(forecast);
                if self.drawn != Some(key) {
                    p.ribbon.write(&kit, &ribbon(&predicted, !f.engaged));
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
            let origin = with_poses!(f.poses, route => pose_at(route, time));
            let (place, advance) = placement(origin.as_ref(), f.pose.as_ref());
            let thread = f.layers.has(Toggle::Thread);
            if self.place != Some((place, advance, thread)) {
                self.place = Some((place, advance, thread));
                let paint = [advance, if thread { 1. } else { 0. }, 0., 0.];
                p.kit.write(&p.uniform, &FlatUniform { place, paint, ..Default::default() });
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
    fn guide_tracks_arc_length_and_shares_the_join_in_a_bend() {
        let path = [point(0., 0.), point(0., -3.), point(4., -6.)];
        let v = ribbon(&path, false);
        assert_eq!(v.len(), 12);
        assert_eq!(v[0].guide, [-1.25, 0., 8., 1.]);
        assert_eq!(v[2], v[6]);
        assert_eq!(v[5], v[7]);
        assert_eq!(v[5].guide, [1.25, 3., 8., 1.]);
        assert_eq!(v[11].guide, [1.25, 8., 8., 1.]);
        assert!(ribbon(&[path[0], path[0]], false).is_empty());
    }

    #[test]
    fn unused_plans_turn_grey() {
        let blue = ribbon(&[point(0., 0.), point(0., -5.)], false);
        let grey = ribbon(&[point(0., 0.), point(0., -5.)], true);
        let c = |v: &RibbonVertex| v.color;
        let b = c(&blue[0]);
        let g = c(&grey[0]);
        assert!(b[2] > 2.0 * b[0]);
        assert!(g[0] > b[0] && g[2] < 1.5 * g[0]);
        assert!(g[3] < b[3] * 0.5);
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
