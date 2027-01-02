//! Rain and snow in the air, and the rings where drops land. The shader
//! places everything, so this only says how much.
use super::env_gpu::{Kit, Pipe};
use crate::render::frame::{Frame, SceneLayer};
use crate::render::quality::Quality;
use crate::render::renderer::{Painter, Renderer, Target};
use crate::render::shader::Wgsl;
use std::cell::RefCell;
use std::rc::Rc;

/// Drops of a cloudburst.
const MOST: f32 = 5200.;

struct Air {
    target: Target,
    group: wgpu::BindGroup,
    pipeline: wgpu::RenderPipeline,
    count: u32,
}

impl Air {
    fn new(kit: &Kit) -> Self {
        let module = kit.module(Wgsl::Precipitation);
        let layout = kit.layout("precipitation", &[]);
        let pipeline = kit.pipeline(&Pipe {
            label: "precipitation", module: &module, vs: "vs_fall", fs: "fs_fall", buffers: &[],
            layout: &layout, blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING), cull: None, depth_write: false,
        });
        Self { target: kit.target, group: kit.group("precipitation", &layout, &[]), pipeline, count: 0 }
    }

    fn draw(&self, pass: &mut wgpu::RenderPass<'_>, count: u32) {
        pass.set_pipeline(&self.pipeline);
        pass.set_bind_group(1, &self.group, &[]);
        pass.draw(0..6, 0..count);
    }
}

impl Painter for Air {
    #[cfg(feature = "native")]
    fn warm(&mut self, pass: &mut wgpu::RenderPass<'_>) {
        self.draw(pass, 1);
    }

    /// Over the cars' glass.
    fn overlay(&self, pass: &mut wgpu::RenderPass<'_>) {
        if self.count > 0 { self.draw(pass, self.count); }
    }
}

#[derive(Default)]
pub struct Precipitation(Option<Rc<RefCell<Air>>>);

impl SceneLayer for Precipitation {
    fn name(&self) -> &'static str {
        "precipitation"
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        let w = r.weather();
        let outdoors = !r.garage && w.falling();
        // The pane must not compile anything once it is visible. A page
        // waits for the first rain.
        if self.0.is_none() && !outdoors && !cfg!(feature = "native") { return; }
        if self.0.as_ref().is_none_or(|p| p.borrow().target != r.target()) {
            let air = Air::new(&Kit::new(r));
            match &self.0 {
                Some(p) => *p.borrow_mut() = air,
                None => {
                    let p = Rc::new(RefCell::new(air));
                    r.add_painter(p.clone());
                    self.0 = Some(p);
                }
            }
        }
        let share = if f.quality == Quality::Fast { 0.2 } else if r.constrained() || r.budget().shadow_map == 0 { 0.5 } else { 1. };
        if let Some(p) = &self.0 {
            p.borrow_mut().count = if outdoors { (MOST * share * w.rain.max(w.snow)) as u32 } else { 0 };
        }
    }
}
