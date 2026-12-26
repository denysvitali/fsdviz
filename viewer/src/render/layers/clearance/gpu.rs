//! Draws the [`Overlay`].
use super::*;
use crate::analysis::clearance::presence;
use crate::render::frame::{Frame, SceneLayer, Toggle};
use crate::render::layers::env_gpu::{floats, Binding, Kit, Shader};
use crate::render::layers::paint::{flat_pipeline, Dynamic};
use crate::render::renderer::{Painter, Renderer};
use std::cell::RefCell;
use std::rc::Rc;

const ATTRIBUTES: [wgpu::VertexAttribute; 4] = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x4, 2 => Float32x4, 3 => Float32x2];
/// Contour, rings and corridor stay well under this; chips too.
const CAP: usize = 60_000;
const CHIPS: usize = 6_000;

#[repr(C)]
#[derive(Clone, Copy, Default, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
struct ParkUniform {
    /// Replay seconds, presence, then 2 / the CSS viewport size.
    clock: [f32; 4],
}

struct ParkPainter {
    kit: Kit,
    module: Shader,
    layout: wgpu::BindGroupLayout,
    pipeline: wgpu::RenderPipeline,
    uniform: wgpu::Buffer,
    group: wgpu::BindGroup,
    overlay: Dynamic,
    screen: Dynamic,
}

impl ParkPainter {
    fn new(kit: Kit) -> ParkPainter {
        let module = kit.module("park", include_str!("../../shaders/park.wgsl"));
        let layout = kit.layout("park", &[(8, Binding::Uniform)]);
        let pipeline = Self::build(&kit, &module, &layout);
        let uniform = kit.uniform("park", &ParkUniform::default());
        let group = kit.group("park", &layout, &[(8, uniform.as_entire_binding())]);
        ParkPainter { kit, module, layout, pipeline, uniform, group, overlay: Dynamic::new("park", CAP), screen: Dynamic::new("park chips", CHIPS) }
    }

    fn build(kit: &Kit, module: &Shader, layout: &wgpu::BindGroupLayout) -> wgpu::RenderPipeline {
        let buffers = [Some(floats(13, wgpu::VertexStepMode::Vertex, &ATTRIBUTES))];
        flat_pipeline(kit, module, layout, "park", ("vs_park", "fs_park"), &buffers)
    }
}

impl Painter for ParkPainter {
    #[cfg(feature = "native")]
    fn warm(&mut self, pass: &mut wgpu::RenderPass<'_>) {
        crate::render::layers::paint::warm_flat::<ParkVertex>(&self.kit, pass, &self.pipeline, &self.group);
    }

    fn blend(&self, pass: &mut wgpu::RenderPass<'_>) {
        if self.overlay.count == 0 {
            return;
        }
        pass.set_pipeline(&self.pipeline);
        pass.set_bind_group(1, &self.group, &[]);
        self.overlay.draw(pass);
    }

    fn overlay(&self, pass: &mut wgpu::RenderPass<'_>) {
        if self.screen.count == 0 {
            return;
        }
        pass.set_pipeline(&self.pipeline);
        pass.set_bind_group(1, &self.group, &[]);
        self.screen.draw(pass);
    }
}

/// Whether park assist is shown at `f.time` (independent of contour arrival).
pub fn active(f: &Frame) -> bool {
    f.layers.has(Toggle::ParkAssist)
        && f.footprint.is_some()
        && presence(f.log.gear_at(f.time), f.log.speed.sample(f.time).copied()) > 0.0
}

type DrawnKey = (f64, u64, Option<(u32, bool, bool, bool)>);

/// The park assist layer.
#[derive(Default)]
pub struct Clearance {
    painter: Option<Rc<RefCell<ParkPainter>>>,
    drawn: Option<DrawnKey>,
    uniform: ParkUniform,
}

impl SceneLayer for Clearance {
    fn name(&self) -> &'static str {
        "clearance"
    }

    fn reset_history(&mut self) {
        self.drawn = None;
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        let painter = self
            .painter
            .get_or_insert_with(|| {
                let p = Rc::new(RefCell::new(ParkPainter::new(Kit::new(r))));
                r.add_painter(p.clone());
                p
            })
            .clone();
        let mut p = painter.borrow_mut();
        if p.kit.target != r.target() {
            p.kit.target = r.target();
            p.pipeline = ParkPainter::build(&p.kit, &p.module, &p.layout);
            r.request_redraw();
        }
        let active = f.layers.has(Toggle::ParkAssist).then(|| {
            let fp = f.footprint?;
            let gear = f.log.gear_at(f.time);
            let pres = presence(gear, f.log.speed.sample(f.time).copied());
            (pres > 0.0).then_some((fp, gear, pres))
        }).flatten();
        // Chips keep their CSS size: 2 / viewport, from the drawing
        // buffer's aspect and the CSS height.
        let (w, h) = (r.draw_size.0.max(1) as f32, r.draw_size.1.max(1) as f32);
        let css = r.css_height().max(1.0);
        let uniform = ParkUniform { clock: [f.time as f32, active.map_or(0.0, |(_, _, pres)| pres), 2.0 * h / (css * w), 2.0 / css] };
        if uniform != self.uniform {
            self.uniform = uniform;
            p.kit.write(&p.uniform, &uniform);
            r.request_redraw();
        }
        let overlay = match active {
            Some((fp, gear, pres)) => Moment::at(f.log, f.time, fp, gear, pres, |mut moment| {
                moment.follow = r.live.is_some() && f.view == crate::render::camera::View::Follow;
                moment.planned = crate::render::layers::ribbon::Section::sweep(f, r.recorded.is_some()).is_some();
                let key = (f.time, f.records, Some((pres.to_bits(), moment.contour.is_some(), moment.follow, moment.planned)));
                if self.drawn == Some(key) {
                    return None;
                }
                self.drawn = Some(key);
                Some(Overlay::build(&moment))
            }),
            None => {
                let key = (f.time, f.records, None);
                if self.drawn == Some(key) {
                    return;
                }
                self.drawn = Some(key);
                Some(Overlay::default())
            }
        };
        let Some(overlay) = overlay else { return };
        let kit = p.kit.clone();
        p.overlay.write(&kit, &overlay.vertices);
        p.screen.write(&kit, &overlay.screen);
        r.request_redraw();
    }
}
