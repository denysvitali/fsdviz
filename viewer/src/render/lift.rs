//! Where the ground doesn't lie as high as our road, in two small textures of
//! the frame's bind group. Every vertex shader can ask for it (scene.wgsl
//! `lift_at`). The hills have their lift before and after the last change.
//! They are filled by layers/hillside_gpu.rs, 1 × 1 and off natively. The
//! other is the depth of the land below our own bridges (bridges/hollow.rs).
use crate::analysis::geo::GeoFrame;
use crate::render::layers::bridges::{hollow::{self, Hollow}, Overpasses};
use crate::render::layers::hillside::SIZE;
use glam::Vec2;
use std::rc::Rc;

pub struct Lift {
    texture: wgpu::Texture,
    pub(super) view: wgpu::TextureView,
    pub(super) sampler: wgpu::Sampler,
    /// `FrameUniform::hills`: all zero is flat.
    pub placement: [[f32; 4]; 2],
    bed: wgpu::Texture,
    pub(super) bed_view: wgpu::TextureView,
    /// `FrameUniform::hollow`, as above: its strength and `Overpasses::turned`.
    pub hollow: [[f32; 4]; 2],
    /// What `bed` shows.
    sunk: Option<Rc<Hollow>>,
}

/// Half floats filter everywhere, full ones don't. Metres from 0 to `hillside::MOST`.
fn half(v: f32) -> u16 {
    // Minus zero too: its sign bit would read as two metres.
    if v.is_nan() || v <= 0. { return 0; }
    let bits = v.to_bits();
    // Below the smallest normal half nothing shows.
    ((bits >> 13) as i32 - (112 << 10)).max(0) as u16
}

impl Lift {
    pub fn new(device: &wgpu::Device) -> Self {
        let side = if cfg!(target_arch = "wasm32") { SIZE } else { 1 };
        let field = |label, side: usize| device.create_texture(&wgpu::TextureDescriptor {
            label: Some(label),
            size: wgpu::Extent3d { width: side as u32, height: side as u32, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rg16Float,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let texture = field("raised ground", side);
        let bed = field("sunken ground", hollow::SIZE);
        Self {
            bed_view: bed.create_view(&Default::default()),
            bed,
            hollow: [[0.; 4]; 2],
            sunk: None,
            view: texture.create_view(&Default::default()),
            sampler: device.create_sampler(&wgpu::SamplerDescriptor {
                label: Some("raised ground"), mag_filter: wgpu::FilterMode::Linear, min_filter: wgpu::FilterMode::Linear, ..Default::default()
            }),
            texture,
            placement: [[0.; 4]; 2],
        }
    }

    /// Both fields, `SIZE`² metres each. Empty is flat.
    pub fn write(&self, queue: &wgpu::Queue, before: &[f32], after: &[f32]) {
        let at = |field: &[f32], i: usize| half(field.get(i).copied().unwrap_or(0.));
        let texels: Vec<[u16; 2]> = (0..SIZE * SIZE).map(|i| [at(before, i), at(after, i)]).collect();
        crate::render::texture::write_pixels(queue, &self.texture, bytemuck::cast_slice(&texels));
    }

    /// Sinks the ground below our own bridges, as far as the map shows.
    pub fn sink(&mut self, queue: &wgpu::Queue, over: &Overpasses, geo: &GeoFrame, strength: f32) {
        self.hollow = [[0.; 4]; 2];
        let Some(hollow) = over.works.hollow.as_ref().filter(|_| strength > 0.) else { return };
        if !self.sunk.as_ref().is_some_and(|s| Rc::ptr_eq(s, hollow)) {
            let [before, after] = hollow.depths();
            let texels: Vec<[u16; 2]> = before.iter().zip(after).map(|d| [half(*d.0), half(*d.1)]).collect();
            crate::render::texture::write_pixels(queue, &self.bed, bytemuck::cast_slice(&texels));
            self.sunk = Some(hollow.clone());
        }
        let inv = geo.enu_to_scene(over.anchor).inverse();
        self.hollow = [(0, strength), (1, over.turned)].map(|(i, w)| [inv.x_axis[i] / hollow::SPAN, inv.z_axis[i] / hollow::SPAN, (inv.w_axis[i] - hollow.middle()[i]) / hollow::SPAN + 0.5, w]);
    }

    /// The land sunk below our bridges, while it shows.
    pub fn bed(&self) -> Option<&Rc<Hollow>> {
        self.sunk.as_ref().filter(|_| self.hollow[0][3] > 0.)
    }

    /// The land sunk below our bridges and a scene (x, z) in its metres.
    fn below(&self, p: Vec2) -> Option<(&Hollow, Vec2)> {
        let [u, v] = self.hollow;
        let hollow = self.sunk.as_ref().filter(|_| u[3] > 0.)?;
        Some((hollow, Vec2::from([u, v].map(|m| (m[0] * p.x + m[1] * p.y + m[2] - 0.5) * hollow::SPAN)) + hollow.middle()))
    }

    /// How far below our road the ground lies at a scene (x, z).
    pub fn depth(&self, p: Vec2) -> f32 {
        self.below(p).map_or(0., |(hollow, at)| hollow.at(at, self.hollow[1][3]) * self.hollow[0][3])
    }

    /// Whether one of our bridges carries what is there, or within a reach.
    pub fn bridged(&self, p: Vec2, reach: f32) -> bool {
        self.below(p).is_some_and(|(hollow, at)| hollow.carries(at, reach, self.hollow[1][3]))
    }

    /// The same, now or elsewhere on our way.
    pub fn spanned(&self, p: Vec2, reach: f32) -> bool {
        self.below(p).is_some_and(|(hollow, at)| hollow.carries(at, reach, 1.))
    }

    /// Whether the ground is sunk anywhere in a quad of the scene.
    pub fn sinks(&self, corners: &[[f32; 2]; 4]) -> bool {
        let Some((hollow, _)) = self.below(Vec2::ZERO) else { return false };
        let at = corners.map(|p| self.below(p.into()).map_or(Vec2::ZERO, |b| b.1));
        hollow.sinks(at.into_iter().reduce(Vec2::min).unwrap(), at.into_iter().reduce(Vec2::max).unwrap())
    }

    pub(super) fn entries(&self) -> [wgpu::BindGroupEntry<'_>; 3] {
        [
            wgpu::BindGroupEntry { binding: 7, resource: wgpu::BindingResource::TextureView(&self.view) },
            wgpu::BindGroupEntry { binding: 8, resource: wgpu::BindingResource::Sampler(&self.sampler) },
            wgpu::BindGroupEntry { binding: 9, resource: wgpu::BindingResource::TextureView(&self.bed_view) },
        ]
    }

    /// For the frame and the shadow pass. The flat ground ends where it sinks,
    /// pixel by pixel.
    pub(super) fn layout() -> [wgpu::BindGroupLayoutEntry; 3] {
        let entry = |binding, visibility, ty| wgpu::BindGroupLayoutEntry { binding, visibility, ty, count: None };
        let field = wgpu::BindingType::Texture {
            sample_type: wgpu::TextureSampleType::Float { filterable: true },
            view_dimension: wgpu::TextureViewDimension::D2,
            multisampled: false,
        };
        [
            entry(7, wgpu::ShaderStages::VERTEX, field),
            entry(8, wgpu::ShaderStages::VERTEX_FRAGMENT, wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering)),
            entry(9, wgpu::ShaderStages::VERTEX_FRAGMENT, field),
        ]
    }
}

#[test]
fn halves_keep_centimetres() {
    let back = |h: u16| if h == 0 { 0. } else { f32::from_bits((u32::from(h) + (112 << 10)) << 13) };
    for v in [0., 0.05, 0.4, 1., 3.3, 6.52, 19.99] {
        assert!((back(half(v)) - v).abs() < 0.02, "{v}");
    }
    assert_eq!([1., -3., -0., f32::NAN].map(half), [0x3c00, 0, 0, 0]);
}
