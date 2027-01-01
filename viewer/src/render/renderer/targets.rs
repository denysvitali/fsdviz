//! The textures a frame draws into besides the canvas.
use super::{pipelines::SHADOW_FORMAT, studio, Renderer, DEPTH};
use crate::render::gpu::texture_2d;

pub(super) struct Targets {
    pub studio: Option<studio::Studio>,
    /// Multisampled colour (None when drawing straight to the canvas).
    pub msaa: Option<wgpu::TextureView>,
    #[cfg(feature = "native")]
    pub scaled: Option<wgpu::TextureView>,
    pub depth: wgpu::TextureView,
    pub size: (u32, u32),
}

impl Renderer {
    pub(super) fn targets(&mut self) {
        let size = self.draw_size;
        let device = &self.gpu.device;
        let texture = |size: (u32, u32), label, format, sample_count, usage| device
            .create_texture(&wgpu::TextureDescriptor { sample_count, ..texture_2d(label, size.into(), format, usage) })
            .create_view(&Default::default());
        let target = wgpu::TextureUsages::RENDER_ATTACHMENT;
        if self.targets.as_ref().is_none_or(|t| t.size != size) {
            let samples = self.budget.msaa;
            self.targets = Some(Targets {
                studio: None,
                msaa: (samples > 1).then(|| texture(size, "msaa", self.gpu.view_format, samples, target)),
                #[cfg(feature = "native")]
                scaled: (size != (self.canvas.width, self.canvas.height))
                    .then(|| texture(size, "scaled", self.gpu.view_format, 1, target | wgpu::TextureUsages::TEXTURE_BINDING)),
                depth: texture(size, "depth", DEPTH, samples, target),
                size,
            });
        }
        // Shifting gear should not reallocate the full-size scene targets.
        let targets = self.targets.as_mut().expect("targets allocated above");
        if self.parked.is_none() {
            targets.studio = None;
        } else if targets.studio.is_none() {
            // Stretch reflected highlights vertically on the satin floor.
            let extent = (size.0.div_ceil(5), size.1.div_ceil(9));
            let color = texture(extent, "reflection", wgpu::TextureFormat::Rgba8Unorm, 1, target | wgpu::TextureUsages::TEXTURE_BINDING);
            let depth = texture(extent, "reflection depth", DEPTH, 1, target);
            let group = self.res.studio_group(device, &color, None);
            let image = |label| {
                let view = texture(size, label, self.gpu.view_format, 1, target | wgpu::TextureUsages::TEXTURE_BINDING);
                let group = self.res.studio_group(device, &view, None);
                studio::Image { view, group }
            };
            self.samples.restart();
            targets.studio = Some(studio::Studio {
                backdrop: None,
                cable: None,
                reflection: studio::Sketch { color, depth, group, stamp: None },
                current: image("park sample"), average: image("park average"),
            });
        }
        let Some(studio) = &mut targets.studio else { return };
        if self.plugged.is_none() {
            studio.cable = None;
        } else if studio.cable.is_none() {
            // The glow is soft: half the size will do.
            let extent = (size.0.div_ceil(2), size.1.div_ceil(2));
            let color = texture(extent, "cable", wgpu::TextureFormat::Rgba8Unorm, 1, target | wgpu::TextureUsages::TEXTURE_BINDING);
            let group = self.res.studio_group(device, &color, None);
            studio.cable = Some(studio::Sketch { depth: texture(extent, "cable depth", DEPTH, 1, target), color, group, stamp: None });
        }
        if !self.world.as_ref().is_some_and(|w| w.shown()) {
            studio.backdrop = None;
        } else if studio.backdrop.is_none() {
            let scale = (640. / size.0.max(size.1) as f32).min(0.5);
            let [w, h] = [size.0, size.1].map(|n| ((n as f32 * scale).round() as u32).max(1));
            let samples = self.budget.msaa;
            let color = texture((w, h), "park map", self.gpu.view_format, 1, target | wgpu::TextureUsages::TEXTURE_BINDING);
            let group = self.res.studio_group(device, &studio.reflection.color, Some(&color));
            studio.backdrop = Some(studio::Backdrop {
                color, group, stamp: None, size: [w, h],
                depth: texture((w, h), "park map depth", DEPTH, samples, target),
                msaa: (samples > 1).then(|| texture((w, h), "park map msaa", self.gpu.view_format, samples, target)),
            });
        }
    }
}

/// The sun's depth map; 1×1 when shadows are off (the binding must exist).
pub(super) fn shadow_map(device: &wgpu::Device, size: u32) -> wgpu::TextureView {
    let usage = wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING;
    device.create_texture(&texture_2d("shadow", [size.max(1); 2], SHADOW_FORMAT, usage)).create_view(&Default::default())
}
