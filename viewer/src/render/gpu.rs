//! Device and surface selection for the browser and native EGL viewer.
#[cfg(target_arch = "wasm32")]
use web_sys::HtmlCanvasElement;

pub struct Gpu {
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    pub surface: wgpu::Surface<'static>,
    pub config: wgpu::SurfaceConfiguration,
    /// "WebGPU" or "WebGL2", shown in the UI like the TypeScript viewer.
    pub backend: &'static str,
    /// Adapter name and driver, for software-renderer detection.
    pub adapter: String,
    /// The canvas format the scene renders to.
    pub view_format: wgpu::TextureFormat,
    /// The format stores raw values: shaders encode sRGB themselves.
    pub encode_srgb: bool,
    /// Whether the view format and depth can be 4× multisampled.
    pub msaa4: bool,
    /// Blend two glass colours while storing an unblended depth.
    pub independent_blend: bool,
    /// Samplers honour anisotropy (else aerial imagery biases its mips).
    pub anisotropic: bool,
}

/// The footprint of Depth24Plus on most GPUs, with guaranteed precision.
pub const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;

impl Gpu {
    #[cfg(target_arch = "wasm32")]
    pub async fn new(canvas: &HtmlCanvasElement) -> Result<Gpu, String> {
        let (width, height) = (canvas.width().max(1), canvas.height().max(1));
        // A canvas can only take one context type. Probe WebGPU before
        // binding it. On SwiftShader, WebGL2 starts faster and keeps up
        // with more incoming observations.
        let web = Self::instance(wgpu::Backends::BROWSER_WEBGPU);
        let adapter = web
            .request_adapter(&wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::HighPerformance,
                ..Default::default()
            })
            .await
            .ok();
        if adapter.as_ref().is_none_or(|a| {
            let info = a.get_info();
            info.device_type == wgpu::DeviceType::Cpu || super::quality::software_renderer(&info.name)
        }) {
            // If the browser disables WebGL2, software WebGPU can still work.
            if let Ok((gl, surface)) = Self::gl_surface(canvas) {
                return Self::open(gl, surface, width, height).await;
            }
        }
        let adapter = adapter.ok_or("WebGPU and WebGL2 are unavailable in this browser")?;
        let surface = web.create_surface(wgpu::SurfaceTarget::Canvas(canvas.clone())).map_err(|e| e.to_string())?;
        Self::configure(adapter, surface, width, height).await
    }

    #[cfg(target_arch = "wasm32")]
    fn instance(backends: wgpu::Backends) -> wgpu::Instance {
        let mut desc = wgpu::InstanceDescriptor::new_without_display_handle();
        desc.backends = backends;
        wgpu::Instance::new(desc)
    }

    #[cfg(target_arch = "wasm32")]
    fn gl_surface(canvas: &HtmlCanvasElement) -> Result<(wgpu::Instance, wgpu::Surface<'static>), String> {
        let gl = Self::instance(wgpu::Backends::GL);
        let surface = gl.create_surface(wgpu::SurfaceTarget::Canvas(canvas.clone())).map_err(|e| e.to_string())?;
        Ok((gl, surface))
    }

    #[cfg(target_arch = "wasm32")]
    pub async fn webgl(canvas: &HtmlCanvasElement) -> Result<Gpu, String> {
        let (instance, surface) = Self::gl_surface(canvas)?;
        Self::open(instance, surface, canvas.width().max(1), canvas.height().max(1)).await
    }

    #[cfg(feature = "native")]
    pub async fn new(window: &super::x11::Window) -> Result<Gpu, String> {
        let mut desc = wgpu::InstanceDescriptor::new_with_display_handle(Box::new(*window));
        desc.backends = wgpu::Backends::GL;
        let instance = wgpu::Instance::new(desc);
        let surface = instance.create_surface(*window).map_err(|e| e.to_string())?;
        Self::open(instance, surface, window.width, window.height).await
    }

    async fn open(instance: wgpu::Instance, surface: wgpu::Surface<'static>, width: u32, height: u32) -> Result<Gpu, String> {
        let adapter = instance
            .request_adapter(&wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::HighPerformance,
                compatible_surface: Some(&surface),
                ..Default::default()
            })
            .await
            .map_err(|e| e.to_string())?;
        Self::configure(adapter, surface, width, height).await
    }

    async fn configure(adapter: wgpu::Adapter, surface: wgpu::Surface<'static>, width: u32, height: u32) -> Result<Gpu, String> {
        let info = adapter.get_info();
        #[cfg(feature = "native")]
        let backend = "EGL";
        #[cfg(target_arch = "wasm32")]
        let backend = if info.backend == wgpu::Backend::BrowserWebGpu { "WebGPU" } else { "WebGL2" };
        let (device, queue) = adapter
            .request_device(&wgpu::DeviceDescriptor {
                #[cfg(target_arch = "wasm32")]
                required_features: adapter.features() & wgpu::Features::TIMESTAMP_QUERY,
                // WebGL2 parity everywhere; only sizes grow to what the adapter allows.
                required_limits: wgpu::Limits::downlevel_webgl2_defaults().using_resolution(adapter.limits()),
                ..Default::default()
            })
            .await
            .map_err(|e| e.to_string())?;
        let mut config = surface.get_default_config(&adapter, width, height).ok_or("surface unsupported")?;
        // Shaders encode sRGB into a plain unorm canvas, as three.js does on
        // WebGL: an sRGB view of the canvas texture as an MSAA resolve target
        // came out unencoded (Dawn/SwiftShader), and WebGL2 canvases don't
        // offer sRGB everywhere. Blending and resolves happen in sRGB space.
        let caps = surface.get_capabilities(&adapter);
        if let Some(&plain) = caps.formats.iter().find(|f| !f.has_srgb_suffix()) {
            config.format = plain;
        }
        config.view_formats.clear();
        let view_format = config.format;
        surface.configure(&device, &config);
        let msaa4 = [view_format, DEPTH]
            .iter()
            .all(|f| adapter.get_texture_format_features(*f).flags.sample_count_supported(4));
        Ok(Gpu {
            device,
            queue,
            surface,
            config,
            backend,
            adapter: {
                let driver = format!("{} {} {}", info.name, info.driver, info.driver_info);
                if info.device_type == wgpu::DeviceType::Cpu {
                    format!("software rasterizer {}", driver.trim()).trim_end().into()
                } else {
                    driver.trim().into()
                }
            },
            view_format,
            encode_srgb: !view_format.has_srgb_suffix(),
            msaa4,
            independent_blend: adapter.get_downlevel_capabilities().flags.contains(wgpu::DownlevelFlags::INDEPENDENT_BLEND),
            anisotropic: adapter.get_downlevel_capabilities().flags.contains(wgpu::DownlevelFlags::ANISOTROPIC_FILTERING),
        })
    }

    /// Resizes the drawing buffer (device pixels).
    pub fn resize(&mut self, width: u32, height: u32) {
        let max = self.device.limits().max_texture_dimension_2d;
        let (width, height) = (width.clamp(1, max), height.clamp(1, max));
        if (width, height) != (self.config.width, self.config.height) {
            self.config.width = width;
            self.config.height = height;
            self.surface.configure(&self.device, &self.config);
        }
    }

    /// The next canvas texture, reconfiguring once if the surface went stale.
    pub fn frame(&self) -> Option<wgpu::SurfaceTexture> {
        for _ in 0..2 {
            match self.surface.get_current_texture() {
                wgpu::CurrentSurfaceTexture::Success(f) | wgpu::CurrentSurfaceTexture::Suboptimal(f) => return Some(f),
                wgpu::CurrentSurfaceTexture::Timeout | wgpu::CurrentSurfaceTexture::Occluded => return None,
                _ => self.surface.configure(&self.device, &self.config),
            }
        }
        None
    }

    /// Placeholder frame for the UI shell: the sky colour.
    pub fn clear(&self) {
        let Some(frame) = self.frame() else { return };
        let view = frame.texture.create_view(&wgpu::TextureViewDescriptor {
            format: Some(self.view_format),
            ..Default::default()
        });
        let mut encoder = self.device.create_command_encoder(&Default::default());
        encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("clear"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &view,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color { r: 0.55, g: 0.68, b: 0.82, a: 1.0 }),
                    store: wgpu::StoreOp::Store,
                },
            })],
            ..Default::default()
        });
        self.queue.submit([encoder.finish()]);
        self.queue.present(frame);
    }
}
