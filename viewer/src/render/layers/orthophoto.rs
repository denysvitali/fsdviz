//! The photo on the buildings' roofs (docs/scenery.md § Buildings):
//! the aerial layer composites its drawn tiles into two textures around
//! the car, [`LEVELS`] (near: about the ground's resolution; far: out to
//! where buildings fade), and places them in the scene every frame with
//! the registration (road snap and nudge included). buildings.wgsl samples
//! the near one where it covers, else the far one, for roofs and, at a low
//! mip, the walls' tint. Transparent where no tile is loaded yet.
use super::aerial::{texture_bytes, RoofLevel};
use super::env_gpu::{Binding, Kit};
use bytemuck::{Pod, Zeroable};
use std::cell::RefCell;
use std::rc::Rc;

/// (level, texture edge): near ≈ 0.15 m per pixel at 47° N in the browser
/// (z19, 3×3 over ≈ 160 m), 0.3 m on the AP pane (oblique views); far ≈
/// 0.6 / 1.2 m over ≈ 625 m.
#[cfg(target_arch = "wasm32")]
pub const LEVELS: [(RoofLevel, u32); 2] = [(RoofLevel { zoom: 19, tiles: 3 }, 1024), (RoofLevel { zoom: 17, tiles: 3 }, 1024)];
#[cfg(not(target_arch = "wasm32"))]
pub const LEVELS: [(RoofLevel, u32); 2] = [(RoofLevel { zoom: 19, tiles: 3 }, 512), (RoofLevel { zoom: 17, tiles: 3 }, 512)];
/// GPU bytes, taken from the aerial texture budget.
pub const BYTES: usize = texture_bytes(LEVELS[0].1, LEVELS[0].1) + texture_bytes(LEVELS[1].1, LEVELS[1].1);
pub const FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;

/// One level's placement: scene (dx, dz) → (du, dv) as [du/dx, du/dz,
/// dv/dx, dv/dz], and the scene (x, z) of uv (0, 0).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Pod, Zeroable)]
pub struct Placement {
    pub m: [f32; 4],
    pub origin: [f32; 4],
}

/// `Ortho` in buildings.wgsl.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Pod, Zeroable)]
pub struct Uniform {
    /// Near, far.
    pub levels: [Placement; 2],
    /// Roof photo opacity, wall tint strength, wall mip level (far), -.
    pub look: [f32; 4],
}

pub struct Orthophoto {
    pub textures: [wgpu::Texture; 2],
    views: [wgpu::TextureView; 2],
    sampler: wgpu::Sampler,
    pub uniform: wgpu::Buffer,
}

/// Shared by the aerial layer (writes) and the buildings (samples).
pub type Link = Rc<RefCell<Option<Rc<Orthophoto>>>>;

/// The bindings buildings.wgsl declares for it, after the tile's own.
pub const BINDINGS: [(u32, Binding); 4] = [(10, Binding::Uniform), (11, Binding::Texture), (12, Binding::Texture), (13, Binding::Sampler)];

impl Orthophoto {
    /// The linked photo, created on first use by either side.
    pub fn shared(link: &Link, kit: &Kit) -> Rc<Orthophoto> {
        link.borrow_mut()
            .get_or_insert_with(|| {
                let texture = |size: u32| {
                    kit.device.create_texture(&wgpu::TextureDescriptor {
                        label: Some("roof photo"),
                        size: wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 1 },
                        mip_level_count: size.ilog2() + 1,
                        sample_count: 1,
                        dimension: wgpu::TextureDimension::D2,
                        format: FORMAT,
                        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::RENDER_ATTACHMENT,
                        view_formats: &[],
                        texture_binding_view_dimension: None,
                    })
                };
                let textures = LEVELS.map(|(_, size)| texture(size));
                let sampler = kit.device.create_sampler(&wgpu::SamplerDescriptor {
                    label: Some("roof photo"),
                    mag_filter: wgpu::FilterMode::Linear,
                    min_filter: wgpu::FilterMode::Linear,
                    mipmap_filter: wgpu::MipmapFilterMode::Linear,
                    ..Default::default()
                });
                Rc::new(Orthophoto {
                    views: [0, 1].map(|i| textures[i].create_view(&Default::default())),
                    textures,
                    sampler,
                    uniform: kit.uniform("roof photo", &Uniform::default()),
                })
            })
            .clone()
    }

    pub fn entries(&self) -> [(u32, wgpu::BindingResource<'_>); 4] {
        [
            (10, self.uniform.as_entire_binding()),
            (11, wgpu::BindingResource::TextureView(&self.views[0])),
            (12, wgpu::BindingResource::TextureView(&self.views[1])),
            (13, wgpu::BindingResource::Sampler(&self.sampler)),
        ]
    }
}
