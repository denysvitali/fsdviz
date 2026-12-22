//! The annotation canvas over the scene (annotations.ts): 3D bounds,
//! heading arrows and labels as screen-space strokes, so they keep their
//! width at every camera angle. Geometry comes from
//! `render::layers::annotations::frame_overlay`.
use glam::Mat4;
use wasm_bindgen::JsCast;
use web_sys::{CanvasRenderingContext2d, HtmlCanvasElement};

use crate::analysis::annotations::Labels;
use crate::render::layers::annotations::{project, Overlay, LABEL_FILL, LABEL_FONT, LABEL_TEXT, LEADER_COLOR};

pub struct Annotations {
    canvas: HtmlCanvasElement,
    ctx: CanvasRenderingContext2d,
    labels: Labels,
    /// Something is on the canvas (clear it when the overlay empties).
    dirty: bool,
}

impl Annotations {
    pub fn new(canvas: HtmlCanvasElement) -> Option<Annotations> {
        let ctx = canvas.get_context("2d").ok()??.dyn_into().ok()?;
        Some(Annotations { canvas, ctx, labels: Labels::default(), dirty: true })
    }

    pub fn canvas(&self) -> &HtmlCanvasElement {
        &self.canvas
    }

    /// Redraws `overlay` seen through `view_proj`.
    pub fn draw(&mut self, overlay: &Overlay, view_proj: Mat4) {
        let empty = overlay.strokes.is_empty() && overlay.labels.is_empty();
        if empty && !self.dirty {
            return;
        }
        let ratio = web_sys::window().map_or(1.0, |w| w.device_pixel_ratio()).min(2.0);
        let (w, h) = (f64::from(self.canvas.client_width()), f64::from(self.canvas.client_height()));
        let (pw, ph) = ((w * ratio).round() as u32, (h * ratio).round() as u32);
        if self.canvas.width() != pw || self.canvas.height() != ph {
            self.canvas.set_width(pw);
            self.canvas.set_height(ph);
        }
        let ctx = &self.ctx;
        let _ = ctx.set_transform(ratio, 0.0, 0.0, ratio, 0.0, 0.0);
        ctx.clear_rect(0.0, 0.0, w, h);
        self.dirty = !empty;
        if empty {
            return;
        }
        let size = [w, h];
        // A polyline with the pen lifted over points behind the camera.
        let line = |points: &mut dyn Iterator<Item = Option<[f64; 2]>>| {
            ctx.begin_path();
            let mut pen = false;
            for p in points {
                if let Some([x, y]) = p {
                    if pen {
                        ctx.line_to(x, y);
                    } else {
                        ctx.move_to(x, y);
                    }
                }
                pen = p.is_some();
            }
            ctx.stroke();
        };
        for s in &overlay.strokes {
            ctx.set_stroke_style_str(s.color);
            ctx.set_line_width(f64::from(s.width));
            line(&mut s.points.iter().map(|&p| project(view_proj, p, size)));
        }
        self.labels.clear();
        ctx.set_font(LABEL_FONT);
        ctx.set_text_align("center");
        for l in &overlay.labels {
            let Some([x, y]) = project(view_proj, l.anchor, size) else { continue };
            let width = ctx.measure_text(&l.text).map_or(0.0, |m| m.width()) + 16.0;
            // Crowded labels stagger upward, attached by a leader line.
            let Some(p) = self.labels.place(x, y, width, size) else { continue };
            if p != y {
                ctx.set_stroke_style_str(LEADER_COLOR);
                ctx.set_line_width(1.0);
                line(&mut [Some([x, p]), Some([x, y])].into_iter());
            }
            ctx.set_fill_style_str(LABEL_FILL);
            ctx.begin_path();
            let _ = ctx.round_rect_with_f64(x - width / 2.0, p - 21.0, width, 21.0, 5.0);
            ctx.fill();
            ctx.set_fill_style_str(LABEL_TEXT);
            let _ = ctx.fill_text(&l.text, x, p - 7.0);
        }
    }
}
