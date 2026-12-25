//! The recorded sky (render/daylight.rs): cumulus under thin cirrus, stars,
//! all turned with the compass, the sun and the moon in its phase. One screen triangle
//! behind the scene, replay only. Fast keeps the renderer's gradient.
use super::env_gpu::{Kit, Pipe};
use crate::render::frame::{Frame, SceneLayer};
use crate::render::quality::Quality;
use crate::render::renderer::{Painter, Renderer, Target};
use std::cell::RefCell;
use std::rc::Rc;

struct Sky {
    target: Target,
    group: wgpu::BindGroup,
    pipeline: wgpu::RenderPipeline,
    visible: bool,
}

impl Sky {
    fn new(kit: &Kit) -> Self {
        let module = kit.module("heavens", include_str!("../shaders/heavens.wgsl"));
        let layout = kit.layout("heavens", &[]);
        let pipeline = kit.pipeline(&Pipe {
            label: "heavens", module: &module, vs: "vs_sky", fs: "fs_heavens", buffers: &[],
            layout: &layout, blend: None, cull: None, depth_write: false,
        });
        Self { target: kit.target, group: kit.group("heavens", &layout, &[]), pipeline, visible: false }
    }
}

impl Painter for Sky {
    fn sky(&self, pass: &mut wgpu::RenderPass<'_>) -> bool {
        if self.visible {
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(1, &self.group, &[]);
            pass.draw(0..3, 0..1);
        }
        self.visible
    }
}

#[derive(Default)]
pub struct Heavens {
    painter: Option<Rc<RefCell<Sky>>>,
}

impl SceneLayer for Heavens {
    fn name(&self) -> &'static str {
        "heavens"
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        let visible = r.recorded.is_some() && f.quality == Quality::Full;
        if visible && self.painter.as_ref().is_none_or(|p| p.borrow().target != r.target()) {
            let kit = Kit::new(r);
            match &self.painter {
                Some(p) => *p.borrow_mut() = Sky::new(&kit),
                None => {
                    let p = Rc::new(RefCell::new(Sky::new(&kit)));
                    r.add_painter(p.clone());
                    self.painter = Some(p);
                }
            }
        }
        if let Some(p) = &self.painter {
            p.borrow_mut().visible = visible;
        }
    }
}
