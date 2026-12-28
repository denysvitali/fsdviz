//! Draws the street lamps of [`super::lamps`] and hands their pools to
//! every lit surface ([`crate::render::street_light`]). Replay's 3D map
//! only. One instance buffer, rebuilt when the car has moved on or a tile
//! arrived; each frame just places it.
use crate::render::shader::Wgsl;
use super::aerial::RoadMask;
use super::env_gpu::{floats, Binding, Kit, Pipe};
use super::env_mesh::to_world;
use super::lamps::{bake, plan, town, Lamp, Place, LIMIT, SPAN};
use crate::analysis::geo::GeoFrame;
use crate::render::frame::{Frame, SceneLayer, Toggle};
use crate::render::quality::SceneryDetail;
use crate::render::renderer::{Painter, Pavement, Renderer};
use crate::render::turn::Job;
use bytemuck::{Pod, Zeroable};
use glam::{Vec2, Vec3, Vec3Swizzles};
use std::cell::RefCell;
use std::rc::Rc;

/// The field covers the car's surroundings until it has moved this far.
const REBUILD: f32 = 45.;
const EASE_MS: f64 = 700.;
/// From the road to where a made up mast leaves the sidewalk free, metres.
const ON_FOOT: f32 = 1.6;

#[repr(C)]
#[derive(Clone, Copy, PartialEq, Pod, Zeroable)]
struct Uniform {
    place: [[f32; 4]; 4],
    /// Presence, light.
    look: [f32; 4],
    /// Scene to the observed lanes (renderer.rs `Pavement`), or zero.
    lanes: [f32; 4],
}

struct Masts {
    kit: Kit,
    group: wgpu::BindGroup,
    layout: wgpu::BindGroupLayout,
    sampler: wgpu::Sampler,
    /// The lanes the car has seen, which clear masts off them.
    lanes: Option<wgpu::TextureView>,
    uniform: wgpu::Buffer,
    written: Uniform,
    lamps: wgpu::Buffer,
    mast: wgpu::RenderPipeline,
    shadow: wgpu::RenderPipeline,
    halo: wgpu::RenderPipeline,
    count: u32,
    shown: bool,
    lit: bool,
}

fn group(kit: &Kit, layout: &wgpu::BindGroupLayout, uniform: &wgpu::Buffer, lanes: &wgpu::TextureView, sampler: &wgpu::Sampler) -> wgpu::BindGroup {
    kit.group("lamps", layout, &[
        (8, uniform.as_entire_binding()),
        (9, wgpu::BindingResource::TextureView(lanes)),
        (10, wgpu::BindingResource::Sampler(sampler)),
    ])
}

/// Three boxes: pole, arm and lantern.
const MAST_VERTICES: u32 = 108;

impl Masts {
    fn new(r: &Renderer) -> Self {
        let kit = Kit::new(r);
        let module = kit.module(Wgsl::Lamps);
        let layout = kit.layout("lamps", &[(8, Binding::Uniform), (9, Binding::Texture), (10, Binding::Sampler)]);
        let sampler = kit.sampler(false);
        let uniform = kit.uniform("lamps", &Uniform::zeroed());
        let attributes = wgpu::vertex_attr_array![0 => Float32x4, 1 => Float32x4];
        let buffers = [Some(floats(8, wgpu::VertexStepMode::Instance, &attributes))];
        let pipe = |vs, fs, blend: Option<wgpu::BlendState>| Pipe {
            label: "lamps", module: &module, vs, fs, buffers: &buffers, layout: &layout, depth_write: blend.is_none(), blend, cull: None,
        };
        Self {
            mast: kit.pipeline(&pipe("vs_mast", "fs_mast", None)),
            shadow: kit.shadow_pipeline(&pipe("vs_mast_shadow", "fs_shadow", None)),
            halo: kit.pipeline(&pipe("vs_halo", "fs_halo", Some(super::glow::screen()))),
            group: group(&kit, &layout, &uniform, &kit.solid([0; 4]), &sampler),
            lamps: kit.vertices("lamps", &[[0f32; 8]; LIMIT]),
            layout, sampler, lanes: None, uniform, written: Uniform::zeroed(), kit, count: 0, shown: false, lit: false,
        }
    }

    fn follow(&mut self, lanes: Option<&wgpu::TextureView>) {
        if let Some(view) = lanes.filter(|v| self.lanes.as_ref() != Some(*v)) {
            self.group = group(&self.kit, &self.layout, &self.uniform, view, &self.sampler);
            self.lanes = Some(view.clone());
        }
    }

    fn draw(&self, pass: &mut wgpu::RenderPass<'_>, pipeline: &wgpu::RenderPipeline, vertices: u32) {
        pass.set_pipeline(pipeline);
        pass.set_bind_group(1, &self.group, &[]);
        pass.set_vertex_buffer(0, self.lamps.slice(..));
        pass.draw(0..vertices, 0..self.count);
    }
}

impl Painter for Masts {
    fn scenery(&self) -> bool { true }

    fn casts_shadow(&self) -> bool {
        self.shown
    }

    fn shadow(&self, pass: &mut wgpu::RenderPass<'_>) {
        if self.shown {
            self.draw(pass, &self.shadow, MAST_VERTICES);
        }
    }

    fn opaque(&self, pass: &mut wgpu::RenderPass<'_>) {
        if self.shown {
            self.draw(pass, &self.mast, MAST_VERTICES);
        }
    }

    fn blend(&self, pass: &mut wgpu::RenderPass<'_>) {
        if self.shown && self.lit {
            self.draw(pass, &self.halo, 6);
        }
    }
}

#[derive(Default)]
pub struct StreetLamps {
    painter: Option<Rc<RefCell<Masts>>>,
    anchor: Option<(f64, f64)>,
    /// Details and street map the plan was made from.
    revision: (u64, u64),
    texels: Vec<[u8; 4]>,
    lamps: Vec<Lamp>,
    /// How many of them are the map's. They come first.
    mapped: usize,
    /// Replay time the masts were last checked against the road seen.
    checked: Option<f64>,
    /// Town direction (east, north about the anchor) and size.
    town: (Vec2, f32),
    /// Eased town and presence, at a wall time.
    shown: ([f32; 3], f32),
    at: f64,
}

impl StreetLamps {
    fn hide(&mut self, r: &mut Renderer) {
        r.street_light.placement = [[0.; 4]; 2];
        r.street_light.city = [0.; 4];
        if let Some(p) = &self.painter {
            p.borrow_mut().shown = false;
        }
        self.anchor = None;
        self.shown = Default::default();
    }

    /// Hides masts on the road as perceived now, which can be wider than
    /// mapped. They stay hidden until the next plan, so none flickers.
    /// True when one went.
    fn clear_road(&mut self, r: &Renderer, geo: &GeoFrame, f: &Frame) -> bool {
        let (Some(anchor), Some(pose)) = (self.anchor, f.pose) else { return false };
        if self.checked.is_some_and(|t| (f.time - t).abs() < 0.25) {
            return false;
        }
        self.checked = Some(f.time);
        let mut mask = RoadMask::at(f.log, f.poses, &pose, f.time);
        if let Some(street) = r.scenery.street {
            mask.follow_street(street);
        }
        let laid = r.pavement.as_ref().and_then(Pavement::laid);
        let place = geo.enu_to_scene(anchor);
        let mut changed = false;
        for (i, lamp) in self.lamps.iter_mut().enumerate().filter(|(_, l)| l.power > 0.) {
            // A real one may stand at the kerb. A made up one not even in
            // the middle of the sidewalk.
            let gap = if i < self.mapped { 0.5 } else { ON_FOOT };
            let p = place.transform_point3(Vec2::from(lamp.at).extend(0.));
            let on_road = match laid {
                Some(laid) => laid.takes([p.x, p.z], gap),
                None => p.length_squared() < 80. * 80. && mask.beyond(p.x, p.z) < f64::from(gap),
            };
            // Nor on top of the tunnel we drive through, which has its own.
            if on_road || r.built.enclosed(to_world(&pose, p.x.into(), p.z.into()).into(), 1.) {
                lamp.power = 0.;
                changed = true;
            }
        }
        changed
    }

    /// Plans about the car.
    fn rebuild(&mut self, r: &Renderer, geo: &GeoFrame, f: &Frame) {
        let anchor = geo.car();
        self.anchor = Some(anchor);
        self.revision = (r.scenery.details.revision, r.street_map.revision());
        let to_anchor = geo.enu_to_scene(anchor).inverse();
        let tiles: Vec<_> = r.scenery.details.tiles.iter().map(|(id, d)| {
            let m = to_anchor * geo.enu_to_scene(id.center());
            (Place { x: m.x_axis.truncate().xy(), y: m.y_axis.truncate().xy(), origin: m.w_axis.truncate().xy() }, d.as_ref())
        }).collect();
        let route: Vec<Vec2> = f.pose.map(|p| RoadMask::route(f.log, f.poses, &p, f.time)).unwrap_or_default()
            .into_iter().map(|[x, z]| to_anchor.transform_point3(Vec3::new(x, 0., z)).xy()).collect();
        let map = to_anchor.inverse();
        let rows = r.street_map.placement(geo);
        let laid = r.pavement.as_ref().and_then(Pavement::laid);
        let (lamps, mapped) = plan(&tiles, &route, crate::analysis::road_paint::left_hand(anchor), |p| {
            let s = map.transform_point3(p.extend(0.));
            if r.street_map.wet(rows, [s.x, s.z]) { return Some(0.); }
            let seen = laid.and_then(|l| if l.beside([s.x, s.z], ON_FOOT) { Some(0.) } else { l.beyond([s.x, s.z]) });
            r.street_map.beyond_kerb(rows, [s.x, s.z]).into_iter().chain(seen).min_by(f32::total_cmp)
        });
        self.town = town(&tiles);
        (self.lamps, self.mapped, self.checked) = (lamps, mapped, None);
    }
}

impl SceneLayer for StreetLamps {
    fn name(&self) -> &'static str {
        "street lamps"
    }

    fn reset_history(&mut self) {
        self.anchor = None;
    }

    fn update(&mut self, r: &mut Renderer, f: &Frame) {
        let wanted = r.recorded.is_some() && r.display_mode.uses_map() && f.layers.has(Toggle::RealBuildings)
            && !f.layers.has(Toggle::SignalsOnly) && r.scenery_detail() != SceneryDetail::Off;
        if !wanted { return self.hide(r); }

        if self.painter.as_ref().is_some_and(|p| p.borrow().kit.target != r.target()) {
            r.remove_painter(&self.painter.take().expect("checked"));
            self.anchor = None;
        }
        let painter = self.painter.get_or_insert_with(|| {
            let p = Rc::new(RefCell::new(Masts::new(r)));
            r.add_painter(p.clone());
            p
        }).clone();
        // Compile before the first draw, while the map is still aligning.
        if r.scenery.snap().preparing() { return self.hide(r); }
        let geo = r.scenery.geo(&f.log.route, f.poses, f.pose.as_ref(), f.time);
        let Some(geo) = geo.filter(|g| g.presence > 0.) else { return self.hide(r) };
        if r.scenery.details.tiles.is_empty() { return self.hide(r); }
        let mut p = painter.borrow_mut();
        let mut changed = false;
        let current = (r.scenery.details.revision, r.street_map.revision());
        let due = self.revision != current || self.anchor.is_none_or(|a| geo.to_scene(a.0, a.1).length() > REBUILD);
        if due && self.anchor.is_some() && !r.turn.may(Job::Lamps) {
            r.request_redraw();
        } else if due {
            self.rebuild(r, &geo, f);
            changed = true;
        }
        changed |= self.clear_road(r, &geo, f);
        if changed {
            bake(&self.lamps, &mut self.texels);
            r.street_light.write(&p.kit.queue, &self.texels);
            p.count = self.lamps.len() as u32;
            crate::render::gpu::write_buffer(&p.kit.queue, &p.lamps, 0, bytemuck::cast_slice(&self.lamps));
            r.request_redraw();
        }
        let Some(anchor) = self.anchor else { return };

        let now = crate::render::now_ms();
        let goal = ([self.town.0.x, self.town.0.y, self.town.1], geo.presence);
        let step = (1. - (-((now - self.at).clamp(0., 250.)) / EASE_MS * 3.).exp()) as f32;
        self.at = now;
        let mut moving = false;
        let mut ease = |v: &mut f32, to: f32| {
            moving |= (to - *v).abs() > 0.004;
            *v += (to - *v) * if (to - *v).abs() > 0.004 { step } else { 1. };
        };
        self.shown.0.iter_mut().zip(goal.0).for_each(|(v, to)| ease(v, to));
        ease(&mut self.shown.1, goal.1);
        if moving {
            r.request_redraw();
        }

        let place = geo.enu_to_scene(anchor);
        let inv = place.inverse();
        let night = r.recorded.map_or(0., |d| d.day.night);
        // Dusk sensors switch well before full darkness.
        let light = crate::analysis::terrain::smoothstep(f64::from(night), 0.12, 0.45) as f32 * self.shown.1;
        r.street_light.placement = [
            [inv.x_axis.x / SPAN, inv.z_axis.x / SPAN, inv.w_axis.x / SPAN + 0.5, light],
            [inv.x_axis.y / SPAN, inv.z_axis.y / SPAN, inv.w_axis.y / SPAN + 0.5, SPAN],
        ];
        let [east, north, size] = self.shown.0;
        let toward = place.transform_vector3(Vec3::new(east, north, 0.));
        r.street_light.city = [toward.x, toward.z, size, 0.];
        p.shown = p.count > 0;
        p.lit = light > 0.;
        let pavement = r.pavement.as_ref();
        p.follow(pavement.map(|p| &p.lanes));
        let lanes = pavement.map_or([0.; 4], |p| p.placement);
        let uniform = Uniform { place: place.to_cols_array_2d(), look: [self.shown.1, light, 0., 0.], lanes };
        if p.written != uniform {
            p.written = uniform;
            p.kit.write(&p.uniform, &uniform);
            r.request_redraw();
        }
    }
}
