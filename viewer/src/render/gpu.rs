//! Device and surface selection for the browser and native EGL viewer.
#[cfg(target_arch = "wasm32")]
use std::sync::{atomic::{AtomicBool, Ordering}, Arc};
#[cfg(target_arch = "wasm32")]
use wasm_bindgen::prelude::*;
#[cfg(target_arch = "wasm32")]
use web_sys::HtmlCanvasElement;

pub struct Gpu {
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    /// None in tests.
    surface: Option<wgpu::Surface<'static>>,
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
    /// Anisotropic filtering is usable (else aerial imagery biases its mips).
    pub anisotropic: bool,
    /// The browser took the WebGPU device away (`Gpu::lost`).
    #[cfg(target_arch = "wasm32")]
    device_lost: Arc<AtomicBool>,
    #[cfg(target_arch = "wasm32")]
    gl: Option<web_sys::WebGl2RenderingContext>,
}

/// The canvas for one frame. [`Gpu::present`] shows it.
pub struct Shown {
    pub texture: wgpu::Texture,
    /// None in tests, which have no window.
    surface: Option<wgpu::SurfaceTexture>,
}

/// The footprint of Depth24Plus on most GPUs, with guaranteed precision.
pub const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;

/// Every pipeline comes from here, so that tests know of it.
#[allow(clippy::disallowed_methods)] // the one place
pub fn render_pipeline(device: &wgpu::Device, desc: &wgpu::RenderPipelineDescriptor) -> wgpu::RenderPipeline {
    #[cfg(all(test, feature = "native"))]
    super::ledger::compiled(desc.label);
    device.create_render_pipeline(desc)
}

/// Triangles without depth or multisampling.
pub fn triangles<'a>(
    label: &'a str, layout: Option<&'a wgpu::PipelineLayout>, module: &'a wgpu::ShaderModule, [vs, fs]: [&'a str; 2],
    buffers: &'a [Option<wgpu::VertexBufferLayout<'a>>], targets: &'a [Option<wgpu::ColorTargetState>],
) -> wgpu::RenderPipelineDescriptor<'a> {
    wgpu::RenderPipelineDescriptor {
        label: Some(label),
        layout,
        vertex: wgpu::VertexState { module, entry_point: Some(vs), compilation_options: Default::default(), buffers },
        fragment: Some(wgpu::FragmentState { module, entry_point: Some(fs), compilation_options: Default::default(), targets }),
        primitive: Default::default(),
        depth_stencil: None,
        multisample: Default::default(),
        multiview_mask: None,
        cache: None,
    }
}

/// Draws what is as near as the depth so far, or nearer.
pub fn depth_test(format: wgpu::TextureFormat, write: bool) -> wgpu::DepthStencilState {
    wgpu::DepthStencilState {
        format,
        depth_write_enabled: Some(write),
        depth_compare: Some(wgpu::CompareFunction::LessEqual),
        stencil: Default::default(),
        bias: Default::default(),
    }
}

pub fn pipeline_layout(device: &wgpu::Device, label: &str, groups: &[Option<&wgpu::BindGroupLayout>]) -> wgpu::PipelineLayout {
    device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: Some(label), bind_group_layouts: groups, immediate_size: 0 })
}

pub const UNIFORM: wgpu::BindingType =
    wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None };
pub const TEXTURE: wgpu::BindingType = wgpu::BindingType::Texture {
    sample_type: wgpu::TextureSampleType::Float { filterable: true },
    view_dimension: wgpu::TextureViewDimension::D2,
    multisampled: false,
};
pub const SAMPLER: wgpu::BindingType = wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering);

pub fn layout_entry(binding: u32, visibility: wgpu::ShaderStages, ty: wgpu::BindingType) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry { binding, visibility, ty, count: None }
}

/// A 2D texture of one level and one sample.
pub fn texture_2d(label: &str, [width, height]: [u32; 2], format: wgpu::TextureFormat, usage: wgpu::TextureUsages) -> wgpu::TextureDescriptor<'_> {
    wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage,
        view_formats: &[],
        texture_binding_view_dimension: None,
    }
}

/// Clamps at the edges and picks the nearest mip.
pub fn linear(label: &str) -> wgpu::SamplerDescriptor<'_> {
    wgpu::SamplerDescriptor { label: Some(label), mag_filter: wgpu::FilterMode::Linear, min_filter: wgpu::FilterMode::Linear, ..Default::default() }
}

/// What a pass draws into and keeps.
pub fn color_target(view: &wgpu::TextureView, load: wgpu::LoadOp<wgpu::Color>) -> wgpu::RenderPassColorAttachment<'_> {
    wgpu::RenderPassColorAttachment { view, depth_slice: None, resolve_target: None, ops: wgpu::Operations { load, store: wgpu::StoreOp::Store } }
}

/// Starts at the far plane.
pub fn depth_target(view: &wgpu::TextureView, store: wgpu::StoreOp) -> Option<wgpu::RenderPassDepthStencilAttachment<'_>> {
    let depth_ops = Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.), store });
    Some(wgpu::RenderPassDepthStencilAttachment { view, depth_ops, stencil_ops: None })
}

/// A pipeline only some looks or models need. Compiling a big shader blocks
/// the page for up to a tenth of a second, so in the browser it waits until
/// something is about to use it. The AP pane builds all of them at once: it
/// may not compile any after it reports ready.
pub struct OnDemand<T> {
    made: std::cell::OnceCell<T>,
    make: Box<dyn Fn() -> T>,
}

impl<T> OnDemand<T> {
    pub fn new(make: impl Fn() -> T + 'static) -> Self {
        let made = std::cell::OnceCell::new();
        #[cfg(feature = "native")]
        let _ = made.set(make());
        Self { made, make: Box::new(make) }
    }
}

impl<T> std::ops::Deref for OnDemand<T> {
    type Target = T;
    fn deref(&self) -> &T {
        self.made.get_or_init(&self.make)
    }
}

/// Every upload comes from here, so that tests can tell what is on the GPU.
#[allow(clippy::disallowed_methods)] // the one place
#[track_caller]
pub fn write_buffer(queue: &wgpu::Queue, buffer: &wgpu::Buffer, offset: u64, data: &[u8]) {
    #[cfg(all(test, feature = "native"))]
    super::ledger::wrote((0, offset as u32), data);
    queue.write_buffer(buffer, offset, data);
}

#[allow(clippy::disallowed_methods)] // the one place
#[track_caller]
pub fn write_texture(queue: &wgpu::Queue, to: wgpu::TexelCopyTextureInfo<'_>, data: &[u8], layout: wgpu::TexelCopyBufferLayout, size: wgpu::Extent3d) {
    #[cfg(all(test, feature = "native"))]
    super::ledger::wrote((to.origin.x, to.origin.y), data);
    queue.write_texture(to, data, layout, size);
}

/// A buffer holding `contents`. In the browser, not `create_buffer_init`:
/// on a lost device its mapped buffer throws, which panics inside wgpu.
pub fn filled_buffer(device: &wgpu::Device, queue: &wgpu::Queue, label: &str, contents: &[u8], usage: wgpu::BufferUsages) -> wgpu::Buffer {
    #[cfg(feature = "native")]
    {
        use wgpu::util::DeviceExt;
        let _ = queue;
        device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some(label), contents, usage })
    }
    #[cfg(target_arch = "wasm32")]
    {
        // Sizes and writes come in whole words.
        const WORD: usize = wgpu::COPY_BUFFER_ALIGNMENT as usize;
        let buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some(label),
            size: contents.len().next_multiple_of(WORD) as u64,
            usage: usage | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let (words, rest) = contents.split_at(contents.len() / WORD * WORD);
        if !words.is_empty() {
            write_buffer(queue, &buffer, 0, words);
        }
        if !rest.is_empty() {
            let mut last = [0; WORD];
            last[..rest.len()].copy_from_slice(rest);
            write_buffer(queue, &buffer, words.len() as u64, &last);
        }
        buffer
    }
}

#[cfg(target_arch = "wasm32")]
#[wasm_bindgen]
extern "C" {
    type ImageQueue;
    #[wasm_bindgen(method, catch, js_name = copyExternalImageToTexture)]
    fn copy(this: &ImageQueue, source: &js_sys::Object, to: &js_sys::Object, size: &[u32]) -> Result<(), JsValue>;
}

/// Copies a browser image into `texture`'s first level. wgpu's own call
/// panics when the browser refuses, as it does once the GPU is lost.
#[cfg(target_arch = "wasm32")]
pub fn copy_image(queue: &wgpu::Queue, source: wgpu::ExternalImageSource, texture: &wgpu::Texture) -> Result<(), String> {
    let size = texture.size();
    if let (Some(queue), Some(texture)) = (queue.as_webgpu(), texture.as_webgpu()) {
        let image: &JsValue = match &source {
            wgpu::ExternalImageSource::ImageBitmap(i) => i.as_ref(),
            wgpu::ExternalImageSource::HTMLCanvasElement(c) => c.as_ref(),
            _ => return Err("Unsupported image source".into()),
        };
        let object = |key: &str, value: &JsValue| js_sys::Object::from_entries(&js_sys::Array::of1(&js_sys::Array::of2(&key.into(), value)));
        return object("source", image)
            .and_then(|from| queue.unchecked_ref::<ImageQueue>().copy(&from, &object("texture", texture.as_ref())?, &[size.width, size.height]))
            .map_err(|e| format!("{e:?}"));
    }
    queue.copy_external_image_to_texture(
        &wgpu::CopyExternalImageSourceInfo { source, origin: wgpu::Origin2d::ZERO, flip_y: false },
        wgpu::CopyExternalImageDestInfo {
            texture,
            mip_level: 0,
            origin: wgpu::Origin3d::ZERO,
            aspect: wgpu::TextureAspect::All,
            color_space: wgpu::PredefinedColorSpace::Srgb,
            premultiplied_alpha: false,
        },
        size,
    );
    Ok(())
}

impl Gpu {
    #[cfg(target_arch = "wasm32")]
    pub async fn new(canvas: &HtmlCanvasElement) -> Result<Gpu, String> {
        let (width, height) = (canvas.width().max(1), canvas.height().max(1));
        // A canvas can only take one context type. Probe WebGPU before
        // binding it. On SwiftShader, WebGL2 starts faster and keeps up
        // with more incoming observations.
        let web = wgpu::Instance::new(Self::browser_descriptor(wgpu::Backend::BrowserWebGpu));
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
                return Self::open_gl(gl, surface, canvas).await;
            }
        }
        let adapter = adapter.ok_or("WebGPU and WebGL2 are unavailable in this browser")?;
        let surface = web.create_surface(wgpu::SurfaceTarget::Canvas(canvas.clone())).map_err(|e| e.to_string())?;
        Self::configure(adapter, surface, width, height).await
    }

    /// Whether the GPU process crashed, the driver reset or the browser
    /// reclaimed its memory. Nothing drawn since then shows. Only a new
    /// `Gpu` on a new canvas recovers.
    #[cfg(target_arch = "wasm32")]
    pub fn lost(&self) -> bool {
        self.device_lost.load(Ordering::Relaxed) || self.gl.as_ref().is_some_and(|gl| gl.is_context_lost())
    }

    #[cfg(any(test, target_arch = "wasm32"))]
    fn browser_descriptor(backend: wgpu::Backend) -> wgpu::InstanceDescriptor {
        let mut desc = wgpu::InstanceDescriptor::new_without_display_handle();
        desc.backends = backend.into();
        if backend == wgpu::Backend::Gl {
            // WebGL has copied the bytes when submit returns. A sync can't
            // signal until we yield to the browser, so keeping staging buffers
            // until then stacks every mesh part and mip in the Wasm heap.
            // Only WebGPU uses completion callbacks or mapped readbacks here.
            desc.backend_options.gl.fence_behavior = wgpu::GlFenceBehavior::AutoFinish;
        }
        desc
    }

    #[cfg(any(test, target_arch = "wasm32"))]
    fn browser_features(backend: wgpu::Backend, available: wgpu::Features) -> wgpu::Features {
        // Timer uses a WebGL query directly and checks its actual availability.
        if backend == wgpu::Backend::BrowserWebGpu { available & wgpu::Features::TIMESTAMP_QUERY } else { wgpu::Features::empty() }
    }

    #[cfg(target_arch = "wasm32")]
    fn gl_surface(canvas: &HtmlCanvasElement) -> Result<(wgpu::Instance, wgpu::Surface<'static>), String> {
        let gl = wgpu::Instance::new(Self::browser_descriptor(wgpu::Backend::Gl));
        let surface = gl.create_surface(wgpu::SurfaceTarget::Canvas(canvas.clone())).map_err(|e| e.to_string())?;
        Ok((gl, surface))
    }

    #[cfg(target_arch = "wasm32")]
    pub async fn webgl(canvas: &HtmlCanvasElement) -> Result<Gpu, String> {
        let (instance, surface) = Self::gl_surface(canvas)?;
        Self::open_gl(instance, surface, canvas).await
    }

    #[cfg(target_arch = "wasm32")]
    async fn open_gl(instance: wgpu::Instance, surface: wgpu::Surface<'static>, canvas: &HtmlCanvasElement) -> Result<Gpu, String> {
        let mut gpu = Self::open(instance, surface, canvas.width().max(1), canvas.height().max(1)).await?;
        // By default wgpu panics here, unlike on WebGPU. Losing the context
        // while pipelines are created is such an error.
        gpu.device.on_uncaptured_error(Arc::new(|e: wgpu::Error| super::warn(format!("wgpu error: {e}"))));
        // wgpu doesn't report a lost WebGL context.
        gpu.gl = canvas.get_context("webgl2").ok().flatten().and_then(|c| c.dyn_into().ok());
        Ok(gpu)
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
                required_features: Self::browser_features(info.backend, adapter.features()),
                // WebGL2 parity everywhere; only sizes grow to what the adapter allows.
                required_limits: wgpu::Limits::downlevel_webgl2_defaults().using_resolution(adapter.limits()),
                ..Default::default()
            })
            .await
            .map_err(|e| e.to_string())?;
        #[cfg(target_arch = "wasm32")]
        let device_lost = {
            let lost = Arc::new(AtomicBool::new(false));
            let flag = lost.clone();
            device.set_device_lost_callback(move |_, _| flag.store(true, Ordering::Relaxed));
            lost
        };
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
            surface: Some(surface),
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
            // llvmpipe advertises anisotropy but can stall indefinitely
            // sampling ground textures at grazing angles, even at 4×.
            anisotropic: adapter.get_downlevel_capabilities().flags.contains(wgpu::DownlevelFlags::ANISOTROPIC_FILTERING)
                && !info.name.to_ascii_lowercase().contains("llvmpipe"),
            #[cfg(target_arch = "wasm32")]
            device_lost,
            #[cfg(target_arch = "wasm32")]
            gl: None,
        })
    }

    /// Resizes the drawing buffer (device pixels).
    pub fn resize(&mut self, width: u32, height: u32) {
        let max = self.device.limits().max_texture_dimension_2d;
        let (width, height) = (width.clamp(1, max), height.clamp(1, max));
        if (width, height) != (self.config.width, self.config.height) {
            self.config.width = width;
            self.config.height = height;
            if let Some(surface) = &self.surface { surface.configure(&self.device, &self.config); }
        }
    }

    /// The next canvas texture, reconfiguring once if the surface went stale.
    pub fn frame(&self) -> Option<Shown> {
        let Some(surface) = &self.surface else {
            let size = [self.config.width, self.config.height];
            let texture = self.device.create_texture(&texture_2d("canvas", size, self.config.format, wgpu::TextureUsages::RENDER_ATTACHMENT));
            return Some(Shown { texture, surface: None });
        };
        for _ in 0..2 {
            match surface.get_current_texture() {
                wgpu::CurrentSurfaceTexture::Success(f) | wgpu::CurrentSurfaceTexture::Suboptimal(f) =>
                    return Some(Shown { texture: f.texture.clone(), surface: Some(f) }),
                wgpu::CurrentSurfaceTexture::Timeout | wgpu::CurrentSurfaceTexture::Occluded => return None,
                _ => surface.configure(&self.device, &self.config),
            }
        }
        None
    }

    pub fn present(&self, frame: Shown) {
        if let Some(surface) = frame.surface { self.queue.present(surface); }
    }

    /// wgpu's backend that checks every call and draws nothing.
    #[cfg(all(test, feature = "native"))]
    pub fn dummy(width: u32, height: u32) -> Gpu {
        let mut desc = wgpu::InstanceDescriptor::new_without_display_handle();
        desc.backends = wgpu::Backends::NOOP;
        desc.backend_options.noop.enable = true;
        let adapter = pollster::block_on(wgpu::Instance::new(desc).request_adapter(&Default::default())).expect("noop");
        let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
            required_limits: wgpu::Limits::downlevel_webgl2_defaults().using_resolution(adapter.limits()),
            ..Default::default()
        })).expect("noop");
        let format = wgpu::TextureFormat::Rgba8Unorm;
        Gpu {
            device, queue, surface: None, backend: "none", adapter: "none".into(),
            config: wgpu::SurfaceConfiguration {
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT, format, width, height, present_mode: wgpu::PresentMode::Fifo,
                desired_maximum_frame_latency: 2, alpha_mode: wgpu::CompositeAlphaMode::Auto, view_formats: vec![],
                color_space: Default::default(),
            },
            view_format: format, encode_srgb: true, msaa4: true, independent_blend: true, anisotropic: true,
        }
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
            color_attachments: &[Some(color_target(&view, wgpu::LoadOp::Clear(wgpu::Color { r: 0.55, g: 0.68, b: 0.82, a: 1.0 })))],
            ..Default::default()
        });
        self.queue.submit([encoder.finish()]);
        self.present(frame);
    }
}

#[test]
fn webgl_reuses_staging_without_mapped_timestamp_readback() {
    use wgpu::{Backend, Features};
    let timestamps = Features::TIMESTAMP_QUERY;
    let gl = Gpu::browser_descriptor(Backend::Gl);
    assert_eq!(gl.backends, wgpu::Backends::GL);
    assert!(gl.backend_options.gl.fence_behavior.is_auto_finish());
    assert!(Gpu::browser_features(Backend::Gl, timestamps).is_empty());

    let web = Gpu::browser_descriptor(Backend::BrowserWebGpu);
    assert_eq!(web.backends, wgpu::Backends::BROWSER_WEBGPU);
    assert!(web.backend_options.gl.fence_behavior.is_normal());
    assert_eq!(Gpu::browser_features(Backend::BrowserWebGpu, timestamps), timestamps);
    assert!(Gpu::browser_features(Backend::BrowserWebGpu, Features::empty()).is_empty());
}
