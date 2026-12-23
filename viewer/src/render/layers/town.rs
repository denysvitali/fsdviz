//! Illustrative town blocks (town.ts's renderer half; planning in
//! analysis/town.rs): instanced flat- and pitched-roof blocks around a
//! snapped centre, facades from an atlas drawn on a canvas (four styles,
//! upper storey and shop front), roofs tinted per lot. Shaders:
//! shaders/town.wgsl. Atlas: Full 1024², Fast 512², sRGB with mips.
use crate::analysis::town::{Lot, ROOFS};
use crate::render::light::linear;

/// One lot's instance data relative to the snapped centre: place (x, z,
/// cos, sin of the local x axis), size (width, height, depth, style),
/// roof linear rgb (+ pad).
pub fn instance(x: f64, z: f64, lot: &Lot) -> [f32; 12] {
    let roof = linear(ROOFS[lot.style as usize % ROOFS.len()]) * lot.roof_tint() as f32;
    let (s, c) = lot.angle.sin_cos();
    [
        x as f32,
        z as f32,
        c as f32,
        s as f32,
        lot.width as f32,
        lot.height as f32,
        lot.depth as f32,
        f32::from(lot.style),
        roof.x,
        roof.y,
        roof.z,
        0.0,
    ]
}

#[cfg(target_arch = "wasm32")]
pub use gpu::{Town, TownInput};

#[cfg(target_arch = "wasm32")]
mod gpu {
    use super::instance;
    use crate::analysis::pose::PoseSample;
    use crate::analysis::terrain::Timeline;
    use crate::analysis::town::{centre, radius, Section, TownPlan, CAPACITY};
    use crate::log::model::Log;
    use crate::render::layers::env_gpu::{canvas, fill, floats, Binding, Kit, Pipe};
    use crate::render::layers::env_mesh::{anchor, Mesh};
    use crate::render::layers::env_sky::texture_bytes;

    /// One frame's town inputs (scene.ts `houses.update`).
    pub struct TownInput<'a> {
        pub log: &'a Log,
        pub timeline: &'a Timeline,
        /// The pose section the plan covers (valley.rs corridor).
        pub section: Option<Section>,
        pub pose: Option<PoseSample>,
        pub urban: &'a dyn Fn(f64) -> f64,
        pub sheltered: &'a dyn Fn(f64) -> bool,
        pub visible: bool,
        pub full: bool,
        pub now_ms: f64,
        /// Real buildings: no lots where their tiles settled.
        pub cover: &'a crate::render::layers::buildings_fit::Cover,
    }

    const MESH_ATTRS: [wgpu::VertexAttribute; 2] = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3];
    const LOT_ATTRS: [wgpu::VertexAttribute; 3] = wgpu::vertex_attr_array![2 => Float32x4, 3 => Float32x4, 4 => Float32x4];
    const LOT_BYTES: u64 = 48;

    /// One roof kind: its mesh and instances.
    struct Kind {
        mesh: wgpu::Buffer,
        vertices: u32,
        lots: wgpu::Buffer,
        count: u32,
    }

    pub struct Town {
        kit: Kit,
        plan: TownPlan,
        layout: wgpu::BindGroupLayout,
        module: wgpu::ShaderModule,
        pipeline: wgpu::RenderPipeline,
        shadow: wgpu::RenderPipeline,
        uniform: wgpu::Buffer,
        sampler: wgpu::Sampler,
        group: wgpu::BindGroup,
        kinds: [Kind; 2],
        /// Atlas edge (1024 Full, 512 Fast).
        edge: u32,
        /// Recheck clearance as soon as ego moves or traffic changes.
        placed: Option<(u32, bool, PoseSample, Option<usize>, u64)>,
        visible: bool,
        full: bool,
    }

    impl Town {
        pub fn new(kit: &Kit, full: bool) -> Town {
            let layout = kit.layout("town", &[(8, Binding::Uniform), (9, Binding::Texture), (10, Binding::Sampler)]);
            let module = kit.module("town", include_str!("../shaders/town.wgsl"));
            let (pipeline, shadow) = pipelines(kit, &module, &layout);
            let uniform = kit.uniform("town", &glam::Mat4::IDENTITY.to_cols_array_2d());
            let sampler = kit.device.create_sampler(&wgpu::SamplerDescriptor {
                label: Some("facades"),
                mag_filter: wgpu::FilterMode::Linear,
                min_filter: wgpu::FilterMode::Linear,
                mipmap_filter: wgpu::MipmapFilterMode::Linear,
                anisotropy_clamp: 4,
                ..Default::default()
            });
            let edge = if full { 1024 } else { 512 };
            let atlas = facades(kit, edge);
            let group = bind(kit, &layout, &uniform, &atlas, &sampler);
            let kind = |pitched: bool| {
                let mesh = Mesh::block(pitched);
                Kind {
                    mesh: kit.vertices("town block", &mesh.data),
                    vertices: mesh.vertices(),
                    lots: kit.device.create_buffer(&wgpu::BufferDescriptor {
                        label: Some("town lots"),
                        size: CAPACITY as u64 * LOT_BYTES,
                        usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                        mapped_at_creation: false,
                    }),
                    count: 0,
                }
            };
            Town {
                kit: kit.clone(),
                plan: TownPlan::default(),
                kinds: [kind(false), kind(true)],
                layout,
                module,
                pipeline,
                shadow,
                uniform,
                sampler,
                group,
                edge,
                placed: None,
                visible: false,
                full,
            }
        }

        /// (changed, plan pending: ask for another frame).
        pub fn update(&mut self, kit: &Kit, input: &TownInput) -> (bool, bool) {
            if kit.target != self.kit.target {
                (self.pipeline, self.shadow) = pipelines(kit, &self.module, &self.layout);
                self.kit = kit.clone();
            }
            self.full = input.full;
            let edge = if input.full { 1024 } else { 512 };
            if edge != self.edge {
                self.edge = edge;
                let atlas = facades(kit, edge);
                self.group = bind(kit, &self.layout, &self.uniform, &atlas, &self.sampler);
                self.placed = None;
            }
            let was = self.visible;
            let (Some(pose), Some(section), true) = (input.pose, input.section, input.visible) else {
                self.visible = false;
                return (was, false);
            };
            self.visible = true;
            let pending = self.plan.update(input.log, input.timeline, section, input.urban, input.sheltered, input.now_ms);
            let fast = !input.full;
            let (cx, cz) = centre(&pose, fast);
            let packet = input.log.tracks.sample(section.end);
            let key = (self.plan.version(), fast, pose, packet, input.cover.version);
            if self.placed != Some(key) {
                self.placed = Some(key);
                let mut data: [Vec<[f32; 12]>; 2] = [vec![], vec![]];
                let tracks = packet.map_or(&[][..], |i| input.log.tracks.items(i));
                for (x, z, lot) in self.plan.placed(cx, cz, radius(fast)) {
                    if !lot.clear_of_traffic(&pose, tracks) || input.cover.covers(lot.east, lot.north) {
                        continue;
                    }
                    let list = &mut data[usize::from(lot.pitched)];
                    if list.len() < CAPACITY {
                        list.push(instance(x, z, lot));
                    }
                }
                for (kind, list) in self.kinds.iter_mut().zip(&data) {
                    kind.count = list.len() as u32;
                    if !list.is_empty() {
                        kit.queue.write_buffer(&kind.lots, 0, bytemuck::cast_slice(list));
                    }
                }
            }
            kit.write(&self.uniform, &anchor(cx, -cz, &pose).to_cols_array_2d());
            (true, pending)
        }

        /// Open-field share left and right of travel (analysis TownPlan::fields).
        pub fn fields(&self, time: f64) -> [f64; 2] {
            if self.visible { self.plan.fields(time) } else { [0.0; 2] }
        }

        fn draw(&self, pass: &mut wgpu::RenderPass<'_>, pipeline: &wgpu::RenderPipeline) {
            pass.set_pipeline(pipeline);
            pass.set_bind_group(1, &self.group, &[]);
            for kind in &self.kinds {
                if kind.count == 0 {
                    continue;
                }
                pass.set_vertex_buffer(0, kind.mesh.slice(..));
                pass.set_vertex_buffer(1, kind.lots.slice(..));
                pass.draw(0..kind.vertices, 0..kind.count);
            }
        }

        pub fn casts_shadow(&self) -> bool {
            self.visible && self.full
        }

        pub fn shadow(&self, pass: &mut wgpu::RenderPass<'_>) {
            if self.casts_shadow() {
                self.draw(pass, &self.shadow);
            }
        }

        pub fn opaque(&self, pass: &mut wgpu::RenderPass<'_>) {
            if self.visible {
                self.draw(pass, &self.pipeline);
            }
        }

        pub fn texture_bytes(&self) -> u64 {
            texture_bytes(self.edge, self.edge)
        }
    }

    fn bind(
        kit: &Kit,
        layout: &wgpu::BindGroupLayout,
        uniform: &wgpu::Buffer,
        atlas: &wgpu::TextureView,
        sampler: &wgpu::Sampler,
    ) -> wgpu::BindGroup {
        kit.group(
            "town",
            layout,
            &[
                (8, uniform.as_entire_binding()),
                (9, wgpu::BindingResource::TextureView(atlas)),
                (10, wgpu::BindingResource::Sampler(sampler)),
            ],
        )
    }

    fn pipelines(kit: &Kit, module: &wgpu::ShaderModule, layout: &wgpu::BindGroupLayout) -> (wgpu::RenderPipeline, wgpu::RenderPipeline) {
        let buffers =
            [Some(floats(6, wgpu::VertexStepMode::Vertex, &MESH_ATTRS)), Some(floats(12, wgpu::VertexStepMode::Instance, &LOT_ATTRS))];
        let pipe = |label, vs, fs| Pipe {
            label,
            module,
            vs,
            fs,
            buffers: &buffers,
            layout,
            blend: None,
            cull: Some(wgpu::Face::Back),
            depth_write: true,
        };
        (kit.pipeline(&pipe("town", "vs_town", "fs_town")), kit.shadow_pipeline(&pipe("town shadow", "vs_town_shadow", "fs_shadow")))
    }

    struct Style {
        wall: &'static str,
        frame: &'static str,
        sill: &'static str,
        shutter: Option<&'static str>,
        band: Option<&'static str>,
        shop: &'static str,
        fascia: &'static str,
    }

    /// town.ts `facades`: four 256 px columns (upper storey above, ground
    /// floor below), drawn in 1024 px coordinates and scaled to `edge`.
    /// Glass keeps alpha 0.8 as a gloss mask.
    fn facades(kit: &Kit, edge: u32) -> wgpu::TextureView {
        let Some((canvas, ctx)) = canvas(edge, edge) else { return kit.solid([220, 214, 200, 255]) };
        let k = f64::from(edge) / 1024.0;
        ctx.scale(k, k).ok();
        let glass = |x: f64, y: f64, w: f64, h: f64, tint: &str| {
            ctx.set_global_composite_operation("copy").ok();
            let g = ctx.create_linear_gradient(0.0, y, 0.0, y + h);
            g.add_color_stop(0.0, tint).ok();
            g.add_color_stop(1.0, "rgba(32,40,50,0.8)").ok();
            ctx.save();
            ctx.begin_path();
            ctx.rect(x, y, w, h);
            ctx.clip();
            ctx.set_fill_style_canvas_gradient(&g);
            ctx.fill_rect(x, y, w, h);
            ctx.restore();
            ctx.set_global_composite_operation("source-over").ok();
        };
        let styles = [
            // Rendered white block, dark frames, balconies with glass railings.
            Style { wall: "#e9e6de", frame: "#3c3f43", sill: "#c9c5bb", shutter: None, band: None, shop: "#2f3a44", fascia: "#8c2f2a" },
            // Cream render with green shutters and a pitched roof.
            Style {
                wall: "#e7d8b4",
                frame: "#f1ede4",
                sill: "#bfae8a",
                shutter: Some("#55684f"),
                band: None,
                shop: "#5a4334",
                fascia: "#304b5c",
            },
            // Grey 1970s concrete with horizontal bands.
            Style {
                wall: "#b9b7b0",
                frame: "#5b5852",
                sill: "#9d9a92",
                shutter: None,
                band: Some("#a3a19a"),
                shop: "#3b4148",
                fascia: "#d6d2c8",
            },
            // Pale salmon with white frames.
            Style {
                wall: "#e3bfa6",
                frame: "#f4f0ea",
                sill: "#c49d84",
                shutter: Some("#8a8e93"),
                band: None,
                shop: "#2b3036",
                fascia: "#e0d9c9",
            },
        ];
        for (i, s) in styles.iter().enumerate() {
            let kf = i as f64;
            let x0 = kf * 256.0;
            // Upper storey.
            fill(&ctx, s.wall, x0, 0.0, 256.0, 512.0);
            let mut y = 0.0;
            while y < 512.0 {
                fill(&ctx, &format!("rgba(0,0,0,{})", 0.012 + 0.012 * (y * 0.7 + kf).sin()), x0, y, 256.0, 2.0);
                y += 4.0;
            }
            if let Some(band) = s.band {
                fill(&ctx, band, x0, 440.0, 256.0, 72.0);
            }
            let (wx, ww, wy, wh) = (x0 + 68.0, 120.0, 140.0, 270.0);
            if let Some(shutter) = s.shutter {
                fill(&ctx, shutter, wx - 40.0, wy, 36.0, wh);
                fill(&ctx, shutter, wx + ww + 4.0, wy, 36.0, wh);
                let mut y = wy + 6.0;
                while y < wy + wh {
                    fill(&ctx, "rgba(0,0,0,0.18)", wx - 40.0, y, 36.0, 3.0);
                    fill(&ctx, "rgba(0,0,0,0.18)", wx + ww + 4.0, y, 36.0, 3.0);
                    y += 12.0;
                }
            }
            fill(&ctx, s.frame, wx - 8.0, wy - 8.0, ww + 16.0, wh + 16.0);
            glass(wx, wy, ww, wh, if i % 2 == 1 { "rgba(150,170,190,0.8)" } else { "rgba(120,150,180,0.8)" });
            fill(&ctx, s.frame, wx + ww / 2.0 - 4.0, wy, 8.0, wh);
            fill(&ctx, s.frame, wx, wy + 90.0, ww, 7.0);
            fill(&ctx, s.sill, wx - 14.0, wy + wh + 8.0, ww + 28.0, 12.0);
            fill(&ctx, "rgba(0,0,0,0.25)", wx - 14.0, wy + wh + 20.0, ww + 28.0, 5.0);
            if i == 0 {
                // Balcony slab and glass railing in front of the window.
                fill(&ctx, "#d9d6cf", x0 + 20.0, 430.0, 216.0, 22.0);
                fill(&ctx, "rgba(0,0,0,0.25)", x0 + 20.0, 452.0, 216.0, 8.0);
                fill(&ctx, "rgba(170,190,200,0.55)", x0 + 26.0, 330.0, 204.0, 100.0);
                fill(&ctx, "#55595e", x0 + 24.0, 326.0, 208.0, 6.0);
            }
            // Ground floor: shop front or entrance below a fascia.
            let g0 = 512.0;
            fill(&ctx, s.wall, x0, g0, 256.0, 512.0);
            fill(&ctx, s.fascia, x0, g0 + 90.0, 256.0, 46.0);
            fill(&ctx, "rgba(255,255,255,0.12)", x0, g0 + 90.0, 256.0, 4.0);
            fill(&ctx, s.shop, x0 + 14.0, g0 + 150.0, 228.0, 340.0);
            glass(x0 + 22.0, g0 + 158.0, 212.0, 324.0, "rgba(110,130,145,0.8)");
            fill(&ctx, s.shop, x0 + 124.0, g0 + 158.0, 8.0, 324.0);
            fill(&ctx, "rgba(255,214,150,0.35)", x0 + 30.0, g0 + 380.0, 196.0, 100.0);
            fill(&ctx, "#6d6a64", x0, g0 + 488.0, 256.0, 24.0);
        }
        kit.canvas_texture(&canvas, true, true).create_view(&Default::default())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn packs_a_lot_with_its_tinted_roof() {
        let lot = Lot { east: 10.0, north: -4.0, angle: 0.5, width: 12.0, depth: 9.0, height: 7.5, style: 1, pitched: true };
        let i = instance(3.0, -2.0, &lot);
        assert_eq!(&i[..2], &[3.0, -2.0]);
        assert!((i[2] - 0.5f32.cos()).abs() < 1e-6 && (i[3] - 0.5f32.sin()).abs() < 1e-6);
        assert_eq!(&i[4..8], &[12.0, 7.5, 9.0, 1.0]);
        let roof = linear(ROOFS[1]) * lot.roof_tint() as f32;
        assert_eq!(&i[8..11], &roof.to_array());
        assert!((0.9..=1.1).contains(&lot.roof_tint()));
    }
}
