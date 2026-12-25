//! The panorama sky (shaders/env_sky.wgsl): Poly Haven photos decoded by
//! the browser (CC0, credits in docs/viewer.md),
//! and a gradient while an image
//! is missing. Texture budget: Fast 1024 × 512 day photo only, Full
//! 2048 × 1024 day and evening photos, both with mips (the skyline reads
//! a coarse level).
use super::env_gpu::{Binding, Kit, Pipe};
use super::env_light::{Panorama, SkyState};
use super::horizon::Horizon;
use crate::analysis::route::Fix;
use crate::render::assets::photo;
use crate::render::texture;
use bytemuck::{Pod, Zeroable};
use std::cell::RefCell;
use std::rc::Rc;

// Car mode never shows them, so the page serves them on demand
// (`assets::photo`): together they are as large as all other images.
pub const HILLS: &str = "hills";
const SUNSET: &str = "sunset";

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct SkyUniform {
    a: [f32; 4],
    b: [f32; 4],
    terrain: [f32; 4],
    ridge: [[f32; 4]; 64],
}

/// A texture slot filled by an async decode: None while pending,
/// Some(Err) when the browser refused the image.
pub(super) type Slot = Rc<RefCell<Option<Result<wgpu::TextureView, String>>>>;

/// Decodes `bytes` (WebP) in the browser into an sRGB texture with mips.
pub fn load(kit: &Kit, bytes: &'static [u8], max_edge: u32) -> Slot {
    fill(kit, async move { Ok(bytes) }, max_edge)
}

fn fill<B: AsRef<[u8]>>(kit: &Kit, bytes: impl std::future::Future<Output = Result<B, String>> + 'static, max_edge: u32) -> Slot {
    let slot: Slot = Rc::new(RefCell::new(None));
    let (kit, out) = (kit.clone(), slot.clone());
    wasm_bindgen_futures::spawn_local(async move {
        let t = match bytes.await {
            Ok(bytes) => texture::decode(&kit.device, &kit.queue, &kit.mips, bytes.as_ref(), "image/webp", true, max_edge).await,
            Err(e) => Err(e),
        };
        *out.borrow_mut() = Some(t.map(|t| t.create_view(&Default::default())));
    });
    slot
}

/// Bytes on the GPU for a `w` × `h` RGBA8 texture with a full mip chain.
pub fn texture_bytes(w: u32, h: u32) -> u64 {
    u64::from(w) * u64::from(h) * 4 * 4 / 3
}

/// The sky's uniform, panorama and sampler (env_sky.wgsl bindings 8–10).
#[derive(Clone, Copy)]
pub struct SkyBinding<'a> {
    pub uniform: &'a wgpu::Buffer,
    pub view: &'a wgpu::TextureView,
    pub sampler: &'a wgpu::Sampler,
    pub generation: u64,
}

pub struct Sky {
    horizon: Horizon,
    kit: Kit,
    layout: wgpu::BindGroupLayout,
    pipeline: wgpu::RenderPipeline,
    uniform: wgpu::Buffer,
    sampler: wgpu::Sampler,
    day: Slot,
    evening: Option<Slot>,
    placeholder: wgpu::TextureView,
    /// (panorama, photo available) the bind group was built for.
    bound: Option<(Panorama, bool, wgpu::BindGroup, wgpu::TextureView)>,
    /// Counts bind group changes (layers sampling the sky rebuild theirs).
    generation: u64,
    full: bool,
    /// Edge of the day photo for this quality (to reload on a switch).
    edge: u32,
    pub missing: Vec<&'static str>,
}

impl Sky {
    pub fn new(kit: &Kit, full: bool) -> Sky {
        let layout = kit.layout("sky", &[(8, Binding::Uniform), (9, Binding::Texture), (10, Binding::Sampler)]);
        let module = kit.module("env sky", include_str!("../shaders/env_sky.wgsl"));
        let pipeline = sky_pipeline(kit, &module, &layout);
        let edge = if full { 2048 } else { 1024 };
        Sky {
            uniform: kit.uniform("sky", &SkyUniform::zeroed()),
            sampler: kit.sampler(false),
            day: fill(kit, photo(HILLS), edge),
            evening: full.then(|| fill(kit, photo(SUNSET), edge)),
            placeholder: kit.solid([128, 128, 128, 255]),
            horizon: Horizon::default(),
            bound: None,
            generation: 0,
            full,
            edge,
            missing: vec![],
            kit: kit.clone(),
            layout,
            pipeline,
        }
    }

    /// True when a texture arrived since the last call (redraw).
    pub fn update(&mut self, kit: &Kit, state: &SkyState, full: bool, fix: Option<&Fix>) -> bool {
        if kit.target != self.kit.target {
            let module = kit.module("env sky", include_str!("../shaders/env_sky.wgsl"));
            self.pipeline = sky_pipeline(kit, &module, &self.layout);
            self.kit = kit.clone();
        }
        let edge = if full { 2048 } else { 1024 };
        if edge != self.edge {
            self.edge = edge;
            self.day = fill(kit, photo(HILLS), edge);
            self.bound = None;
        }
        if full && self.evening.is_none() {
            self.evening = Some(fill(kit, photo(SUNSET), edge));
        }
        // Fast never shows the evening photo: free it.
        if !full && self.evening.is_some() {
            self.evening = None;
            self.bound = None;
        }
        self.full = full;
        let ready = |slot: &Slot| matches!(&*slot.borrow(), Some(Ok(_)));
        let mut missing = vec![];
        if matches!(&*self.day.borrow(), Some(Err(_))) {
            missing.push("horizon");
        }
        if self.evening.as_ref().is_some_and(|s| matches!(&*s.borrow(), Some(Err(_)))) {
            missing.push("sunset");
        }
        self.missing = missing;
        // The evening photo stands in for daylight until it arrives (and
        // vice versa), so golden hour never flashes the gradient.
        let panorama = match state.panorama {
            Panorama::Evening if !self.evening.as_ref().is_some_and(ready) => Panorama::Day,
            p => p,
        };
        let photo = match panorama {
            Panorama::Evening => true,
            Panorama::Day => ready(&self.day),
        };
        let east = fix.and_then(|f| self.horizon.update(f));
        let uniform = SkyUniform {
            terrain: [east.unwrap_or(0.0), if east.is_some() { 1.0 } else { 0.0 }, if state.landscape { 1.0 } else { 0.0 }, 0.0],
            ridge: self.horizon.ridge,
            a: [state.rotation, state.lift, if panorama == Panorama::Evening { state.warmth } else { 0.0 }, state.scenery],
            b: [state.urban, 0., if full { 0.0 } else { 1.0 }, if photo { 1.0 } else { 0.0 }],
        };
        kit.write(&self.uniform, &uniform);
        let changed = self.bound.as_ref().is_none_or(|(p, ph, _, _)| (*p, *ph) != (panorama, photo));
        if changed {
            let day = self.day.borrow();
            let evening = self.evening.as_ref().map(|s| s.borrow());
            let view = match panorama {
                Panorama::Evening => match evening.as_deref() {
                    Some(Some(Ok(v))) => v,
                    _ => &self.placeholder,
                },
                Panorama::Day => match &*day {
                    Some(Ok(v)) => v,
                    _ => &self.placeholder,
                },
            }
            .clone();
            let group = kit.group(
                "sky",
                &self.layout,
                &[
                    (8, self.uniform.as_entire_binding()),
                    (9, wgpu::BindingResource::TextureView(&view)),
                    (10, wgpu::BindingResource::Sampler(&self.sampler)),
                ],
            );
            drop((day, evening));
            self.bound = Some((panorama, photo, group, view));
            self.generation += 1;
        }
        changed
    }

    /// Whether the evening photo can be shown (golden hour waits for it).
    pub fn evening_ready(&self) -> bool {
        self.evening.as_ref().is_some_and(|s| matches!(&*s.borrow(), Some(Ok(_))))
    }

    /// The sky's bindings 8–10 for layers that fade into it (the valley).
    pub fn binding(&self) -> Option<SkyBinding<'_>> {
        let (_, _, _, view) = self.bound.as_ref()?;
        Some(SkyBinding { uniform: &self.uniform, view, sampler: &self.sampler, generation: self.generation })
    }

    pub fn draw(&self, pass: &mut wgpu::RenderPass<'_>) -> bool {
        let Some((_, _, group, _)) = &self.bound else { return false };
        pass.set_pipeline(&self.pipeline);
        pass.set_bind_group(1, group, &[]);
        pass.draw(0..3, 0..1);
        true
    }

    /// GPU bytes held by the panoramas.
    pub fn texture_bytes(&self) -> u64 {
        let photo = texture_bytes(self.edge, self.edge / 2);
        let evening = if self.evening.is_some() { photo } else { 0 };
        photo + evening
    }
}

fn sky_pipeline(kit: &Kit, module: &wgpu::ShaderModule, layout: &wgpu::BindGroupLayout) -> wgpu::RenderPipeline {
    kit.pipeline(&Pipe {
        label: "env sky",
        module,
        vs: "vs_sky",
        fs: "fs_env_sky",
        buffers: &[],
        layout,
        blend: None,
        cull: None,
        depth_write: false,
    })
}
