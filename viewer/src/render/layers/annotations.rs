//! Debug annotations.
//! 3D bounds, heading arrows and labels stay legible as screen-space
//! strokes: [`overlay`] returns them as 3D polylines and label anchors,
//! and the UI's overlay canvas projects them with [`project`] each frame,
//! measures the text and staggers labels with
//! `analysis::annotations::Labels`. Motion trails are scene geometry
//! ([`Trails`]): tapered strips on the road, coloured by age.
use crate::analysis::annotations::{heading_arrow, label_anchor, label_text, track_box, ARROW_COLOR, BOX_COLORS};
use crate::analysis::trails::Trail;
use crate::analysis::velocity::velocity;
use crate::log::model::Track;
use crate::render::light::linear;
use crate::ui::layers::{Layer, Layers};
use glam::{Mat4, Vec3, Vec4};

/// A polyline to stroke (CSS colour, line width in CSS pixels).
#[derive(Clone, Debug, PartialEq)]
pub struct Stroke {
    pub color: &'static str,
    pub width: f32,
    pub points: Vec<[f64; 3]>,
}

/// A label's text and where it attaches (40 cm above the roof).
#[derive(Clone, Debug, PartialEq)]
pub struct Label {
    pub anchor: [f64; 3],
    pub text: String,
}

/// Everything the overlay canvas draws for one frame, in scene metres.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Overlay {
    pub strokes: Vec<Stroke>,
    pub labels: Vec<Label>,
}

impl Overlay {
    /// Everything goes up or down by `height` at its scene (x, z).
    pub fn bend(&mut self, height: impl Fn(glam::Vec2) -> f32) {
        let points = self.strokes.iter_mut().flat_map(|s| &mut s.points).chain(self.labels.iter_mut().map(|l| &mut l.anchor));
        for p in points { p[1] += f64::from(height(glam::Vec2::new(p[0] as f32, p[2] as f32))); }
    }
}

/// Leader line from a staggered label back to its anchor.
pub const LEADER_COLOR: &str = "#a1c5ed99";
/// Label pill and text colours, font.
pub const LABEL_FILL: &str = "#081426ed";
pub const LABEL_TEXT: &str = "#acfff4";
pub const LABEL_FONT: &str = "600 11px system-ui";

/// The overlay for `tracks` (the interpolated tracks the traffic layer
/// draws). `speed` (km/h) and `yaw_rate` (rad/s) feed the speed labels.
pub fn overlay(tracks: &[Track], layers: Layers, selection: Option<u32>, speed: Option<f64>, yaw_rate: Option<f64>) -> Overlay {
    let mut out = Overlay::default();
    let any = [Layer::Labels, Layer::Speeds, Layer::Heading, Layer::Boxes].iter().any(|&l| layers.has(l));
    if !any && selection.is_none() {
        return out;
    }
    for o in tracks {
        let selected = selection == Some(u32::from(o.id));
        if layers.has(Layer::Boxes) || selected {
            let (color, width) = if selected { (BOX_COLORS[0], 2.0) } else { (BOX_COLORS[1], 1.0) };
            let (bottom, top, edges) = track_box(o);
            out.strokes.push(Stroke { color, width, points: bottom.to_vec() });
            out.strokes.push(Stroke { color, width, points: top.to_vec() });
            for e in edges {
                out.strokes.push(Stroke { color, width, points: e.to_vec() });
            }
        }
        if layers.has(Layer::Heading) || selected {
            let (shaft, head) = heading_arrow(o);
            out.strokes.push(Stroke { color: ARROW_COLOR, width: 2.5, points: shaft.to_vec() });
            out.strokes.push(Stroke { color: ARROW_COLOR, width: 2.5, points: head.to_vec() });
        }
        if layers.has(Layer::Labels) || layers.has(Layer::Speeds) || selected {
            let estimate = if layers.has(Layer::Speeds) { velocity(o, speed, yaw_rate).speed } else { None };
            if let Some(text) = label_text(o, layers.has(Layer::Labels) || selected, estimate) {
                out.labels.push(Label { anchor: label_anchor(o), text });
            }
        }
    }
    out
}

/// A scene point in CSS pixels of a `size` canvas, or None behind the
/// camera or outside the depth range (wgpu clip space, depth 0..1).
pub fn project(view_proj: Mat4, p: [f64; 3], size: [f64; 2]) -> Option<[f64; 2]> {
    let c = view_proj * Vec4::new(p[0] as f32, p[1] as f32, p[2] as f32, 1.0);
    if c.w <= 1e-6 {
        return None;
    }
    let (x, y, z) = (c.x / c.w, c.y / c.w, c.z / c.w);
    if !(0.0..=1.0).contains(&z) || !(x + y).is_finite() {
        return None;
    }
    Some([(1.0 + f64::from(x)) * size[0] / 2.0, (1.0 - f64::from(y)) * size[1] / 2.0])
}

/// Trail strips: unit-quad transforms with linear colours. Width tapers
/// from 21 cm to nothing over 3 s; the selected track's head is gold,
/// others cyan, fading to slate (scene.ts `history`).
pub fn trail_strips(trails: &[Trail], selection: Option<u32>) -> Vec<(Mat4, [f32; 3])> {
    let tail = linear(0x536480);
    let mut out = vec![];
    for t in trails {
        let head = linear(if selection == Some(u32::from(t.id)) { 0xffac22 } else { 0x00dfdd });
        for w in t.points.windows(2) {
            let (a, b) = (w[0], w[1]);
            let (dx, dz) = (b.x - a.x, b.z - a.z);
            let len = dx.hypot(dz);
            if len < 0.02 {
                continue;
            }
            let half = |age: f64| 0.105 * (1.0 - age / 3.0).max(0.0);
            let width = (half(a.age) + half(b.age)) as f32;
            let side = Vec3::new(-dz as f32, 0.0, dx as f32) / len as f32;
            let pa = Vec3::new(a.x as f32, 0.075, a.z as f32);
            let along = Vec3::new(dx as f32, 0.0, dz as f32);
            let m = super::traffic_mesh::affine(pa - side * width / 2.0, along, side * width);
            let k = (a.age / 3.0).clamp(0.0, 1.0) as f32;
            out.push((m, head.lerp(tail, k).to_array()));
        }
    }
    out
}

#[cfg(target_arch = "wasm32")]
pub use gpu::{frame_overlay, Trails};

#[cfg(target_arch = "wasm32")]
mod gpu {
    use super::*;
    use crate::analysis::pose::with_poses;
    use crate::analysis::trails::trails;
    use crate::render::frame::{Frame, SceneLayer, Toggle};
    use crate::render::layers::traffic_mesh::{set_instances, unit_quad, unlit};
    use crate::render::material::MaterialParams;
    use crate::render::model::GpuModel;
    use crate::render::renderer::{ModelId, Renderer};
    use crate::render::uniforms::Instance;

    /// [`overlay`] for a frame: the same interpolated tracks as the
    /// traffic layer.
    pub fn frame_overlay(f: &Frame) -> Overlay {
        if !f.layers.has(Toggle::Tracks) {
            return Overlay::default();
        }
        let speed = f.log.speed.sample(f.time).map(|&s| f64::from(s));
        let yaw_rate = f.log.motion.sample(f.time).map(|m| f64::from(m.yaw_rate));
        overlay(f.tracks, f.layers, f.selection, speed, yaw_rate)
    }

    /// Motion trails (Layers → Motion trails, or the selected track's).
    #[derive(Default)]
    pub struct Trails {
        model: Option<ModelId>,
        last: Option<(f64, Option<u32>, bool, u64)>,
    }

    impl SceneLayer for Trails {
        fn name(&self) -> &'static str {
            "trails"
        }

        fn update(&mut self, r: &mut Renderer, f: &Frame) {
            let id = *self.model.get_or_insert_with(|| {
                let up = r.uploader();
                r.add_model(GpuModel::from_part(&up, &unit_quad(), MaterialParams { paint: true, ..unlit(true) }))
            });
            let all = f.layers.has(Toggle::History);
            let key = (f.time, f.selection, all && f.layers.has(Toggle::Tracks), f.records);
            if self.last == Some(key) {
                return;
            }
            self.last = Some(key);
            let mut instances = vec![];
            if f.layers.has(Toggle::Tracks) && (all || f.selection.is_some()) {
                let only = if all { None } else { f.selection.and_then(|s| u16::try_from(s).ok()) };
                let found = with_poses!(f.poses, p => trails(&f.log.tracks, p, f.time, only));
                for (m, c) in trail_strips(&found, f.selection) {
                    instances.push(Instance { tint: [c[0], c[1], c[2], 1.0], ..Instance::new(m) });
                }
            }
            set_instances(r, id, &instances);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::trails::TrailPoint;

    fn track(id: u16) -> Track {
        Track { x: 10.0, y: 0.0, yaw: 0.0, width: 2.0, height: 1.5, length: 4.0, vx: f32::NAN, vy: f32::NAN, yaw_rate: 0., id, kind: 1, alert: Default::default(), indicator: None }
    }

    #[test]
    fn overlay_follows_the_layers_and_the_selection() {
        let none = Layers::default().with(Layer::Boxes, false).with(Layer::Labels, false);
        assert_eq!(overlay(&[track(3)], none, None, None, None), Overlay::default());
        let selected = overlay(&[track(3), track(4)], none, Some(4), None, None);
        // Box (2 rings + 4 edges) and arrow (2) for the selected track only.
        assert_eq!(selected.strokes.len(), 8);
        assert_eq!(selected.strokes[0].color, BOX_COLORS[0]);
        assert_eq!(selected.labels.len(), 1);
        assert!(selected.labels[0].text.starts_with("#4"));
        let boxes = overlay(&[track(3), track(4)], none.with(Layer::Boxes, true), None, None, None);
        assert_eq!(boxes.strokes.len(), 12);
        assert!(boxes.labels.is_empty());
    }

    #[test]
    fn projects_ahead_and_rejects_behind() {
        use crate::render::camera::{CameraRig, View};
        let rig = CameraRig::new(View::Wide, 1.6);
        let vp = rig.view_projection();
        let p = project(vp, [0.0, 0.0, -20.0], [1280.0, 800.0]).unwrap();
        assert!((0.0..1280.0).contains(&p[0]) && (0.0..800.0).contains(&p[1]));
        let eye = rig.eye();
        let behind = eye + (eye - Vec3::new(0.0, 0.0, -20.0)).normalize() * 10.0;
        assert!(project(vp, [behind.x as f64, behind.y as f64, behind.z as f64], [1280.0, 800.0]).is_none());
    }

    #[test]
    fn trails_taper_and_fade() {
        let points = vec![TrailPoint { x: 0.0, z: -10.0, age: 0.0 }, TrailPoint { x: 0.0, z: -9.0, age: 1.5 }];
        let strips = trail_strips(&[Trail { id: 1, points }], Some(1));
        assert_eq!(strips.len(), 1);
        let (m, c) = strips[0];
        assert_eq!(c, linear(0xffac22).to_array());
        // Width: 0.105 + 0.0525 across X, 1 m along Z.
        assert!((m.x_axis.truncate().length() - 1.0).abs() < 1e-5);
        assert!((m.z_axis.truncate().length() - 0.1575).abs() < 1e-5);
    }
}
