//! Surveyed Live skyline. Only the heading changes when the car turns.
//! The sky is drawn first, then one strip at the far plane. Nothing in
//! the local scene can be occluded by a distant elevation sample.
use super::env_gpu::{Binding, Kit, Pipe};
use super::horizon::Survey;
use crate::analysis::{pose::interpolate, route::{route_index, Fix}};
use crate::render::texture;
use std::f64::consts::TAU;

const BEARINGS: usize = 1024; // horizon.wgsl
const SAMPLES: usize = 128;

/// Bake hillshade inputs front to back, one bearing per texture row.
/// Pack the surface normal and range, leaving lighting to the shader.
/// Keep a separate skyline so even distant crests have subpixel precision.
fn relief(survey: Survey, rgba: &mut [[u8; 4]]) -> [f32; BEARINGS] {
    let mut peaks = [0.; BEARINGS];
    for (i, row) in rgba.chunks_exact_mut(SAMPLES).enumerate() {
        let angle = i as f64 * TAU / BEARINGS as f64;
        let mut start = 0;
        let mut prev = glam::Vec4::ZERO;
        let mut last = 0.;
        let pack = |v: glam::Vec4| v.to_array().map(|v| v as u8);
        peaks[i] = survey.trace(angle, |slope, range, normal| {
            let n = glam::Vec3::from(normal.map(|v| v as f32)).normalize();
            let current = (n * 127. + glam::Vec3::splat(128.)).extend((range * (255. / 40000.)) as f32);
            let end = (slope * 256.).round().min(SAMPLES as f64) as usize;
            if range - last > 400. {
                // A new ridge appeared beyond the previous crest.
                row[start..end].fill(pack(current));
            } else {
                for (j, pixel) in row[start..end].iter_mut().enumerate() {
                    *pixel = pack(prev.lerp(current, (j as f32 + 0.5) / (end - start) as f32));
                }
            }
            prev = current;
            start = end;
            last = range;
        }) as f32;
        row[start..].fill(pack(prev));
    }
    peaks
}

fn location(route: &[Fix], time: f64) -> Option<(Survey, f32)> {
    let i = route_index(route, time)?;
    let fix = &route[i];
    if !(0.0..1.0).contains(&(time - fix.time)) || fix.heading.abs() > std::f32::consts::TAU {
        return None;
    }
    // Turn with the same short, gap-aware interpolation as the car.
    // Keep the last surveyed origin until there is a new position.
    let heading = if route.get(i + 1).is_some_and(|p| p.heading.abs() <= std::f32::consts::TAU) {
        interpolate(&route[i..=i + 1], time).map_or(fix.heading, |p| p.heading as f32)
    } else {
        fix.heading
    };
    Some((Survey::at(fix)?, heading))
}

pub struct Skyline {
    pipeline: wgpu::RenderPipeline,
    group: wgpu::BindGroup,
    uniform: wgpu::Buffer,
    relief: wgpu::Texture,
    survey: Option<Survey>,
    heading: Option<f32>,
}

impl Skyline {
    pub fn bytes(&self) -> u64 {
        self.uniform.size() + (BEARINGS * SAMPLES * 4) as u64
    }

    pub fn new(kit: &Kit) -> Self {
        let module = kit.module("horizon", include_str!("../shaders/horizon.wgsl"));
        let layout = kit.layout("horizon", &[(8, Binding::Uniform), (9, Binding::Texture), (10, Binding::Sampler)]);
        let pipeline = kit.pipeline_with_topology(&Pipe {
            label: "Surveyed horizon",
            module: &module,
            vs: "vs_horizon",
            fs: "fs_horizon",
            buffers: &[],
            layout: &layout,
            blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING),
            cull: None,
            depth_write: false,
        }, wgpu::PrimitiveTopology::TriangleStrip);
        let uniform = kit.uniform("horizon", &[[0.0_f32; 4]; BEARINGS / 4 + 1]);
        let relief = kit.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("DHM relief"),
            size: wgpu::Extent3d { width: SAMPLES as u32, height: BEARINGS as u32, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8Unorm,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let view = relief.create_view(&Default::default());
        let sampler = kit.sampler(true);
        let group = kit.group("horizon", &layout, &[
            (8, uniform.as_entire_binding()),
            (9, wgpu::BindingResource::TextureView(&view)),
            (10, wgpu::BindingResource::Sampler(&sampler)),
        ]);
        Self { pipeline, uniform, relief, group, survey: None, heading: None }
    }

    pub fn update(&mut self, kit: &Kit, route: &[Fix], time: f64) {
        let Some((survey, heading)) = location(route, time) else {
            self.heading = None;
            return;
        };
        if self.survey != Some(survey) {
            let mut pixels = vec![[0; 4]; BEARINGS * SAMPLES];
            let peaks = relief(survey, &mut pixels);
            texture::write_pixels(&kit.queue, &self.relief, bytemuck::cast_slice(&pixels));
            kit.queue.write_buffer(&self.uniform, 16, bytemuck::cast_slice(&peaks));
            self.survey = Some(survey);
        }
        if self.heading != Some(heading) {
            kit.queue.write_buffer(&self.uniform, 0, bytemuck::bytes_of(&heading));
            self.heading = Some(heading);
        }
    }

    #[cfg(feature = "native")]
    pub fn warm(&self, kit: &Kit, pass: &mut wgpu::RenderPass<'_>) {
        super::paint::warm_flat::<[f32; 4]>(kit, pass, &self.pipeline, &self.group);
    }

    pub fn draw(&self, pass: &mut wgpu::RenderPass<'_>) {
        if self.heading.is_some() {
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(1, &self.group, &[]);
            // Repeat the first bearing at the far end of the texture.
            pass.draw(0..2 * (BEARINGS as u32 + 1), 0..1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shaded_terrain_preserves_the_surveyed_silhouette() {
        let fix = Fix { lat: 46.69_f64.to_radians(), lon: 7.86_f64.to_radians(), ..Fix::default() };
        let mut horizon = super::super::horizon::Horizon::default();
        horizon.update(&fix).unwrap();
        let mut rgba = vec![[0; 4]; BEARINGS * SAMPLES];
        let peaks = relief(Survey::at(&fix).unwrap(), &mut rgba);
        for (i, &ridge) in horizon.ridge.iter().flatten().enumerate() {
            let bearing = i * BEARINGS / 256;
            let y = peaks[bearing];
            assert!((0.5 + y.atan() / std::f32::consts::PI - ridge).abs() < 1e-6);
            if y > 0.0 {
                // No holes in the normal and range texture below a crest.
                assert!(rgba[bearing * SAMPLES..][..SAMPLES].iter().all(|p| p[2] >= 128 && p[3] > 0));
            }
        }
    }

    #[test]
    fn skyline_requires_current_position_and_heading() {
        let fix = Fix { time: 4., lat: 46.69_f64.to_radians(), lon: 7.86_f64.to_radians(), heading: -1., ..Fix::default() };
        let next = Fix { time: 4.5, heading: f32::NAN, ..fix };
        assert!(location(&[], 4.).is_none());
        assert!(location(&[fix], 3.999).is_none());
        assert_eq!(location(&[fix, next], 4.49).unwrap().1, -1.);
        assert!(location(&[fix, next], 4.5).is_none());
        assert!(location(&[fix], 5.).is_none());
        assert!(location(&[Fix { lon: 0., ..fix }], 4.).is_none());
    }

    #[test]
    fn turns_through_the_angle_wrap_but_never_bridges_a_dropout() {
        let fix = Fix { time: 4., lat: 46.69_f64.to_radians(), lon: 7.86_f64.to_radians(), heading: 3.1, ..Fix::default() };
        let next = Fix { time: 4.2, heading: -3.1, ..fix };
        let heading = |b| location(&[fix, b], 4.1).unwrap().1;
        assert!((heading(next) - std::f32::consts::PI).abs() < 1e-5);
        assert_eq!(heading(Fix { gap: true, ..next }), fix.heading);
        assert_eq!(heading(Fix { heading: 8., ..next }), fix.heading);
    }
}
