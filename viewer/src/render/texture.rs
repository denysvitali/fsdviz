//! Model textures. Use createImageBitmap in the browser and image on native
//! EGL. Generate mip levels on the GPU after upload.
#[cfg(target_arch = "wasm32")]
use wasm_bindgen::JsCast;
#[cfg(target_arch = "wasm32")]
use wasm_bindgen_futures::JsFuture;

/// Renders mip chains for the two colour formats textures use.
pub struct MipGen {
    shader: wgpu::ShaderModule,
    layout: wgpu::BindGroupLayout,
    sampler: wgpu::Sampler,
    pipelines: std::cell::RefCell<Vec<(wgpu::TextureFormat, wgpu::RenderPipeline)>>,
}

impl MipGen {
    pub fn new(device: &wgpu::Device) -> MipGen {
        let shader = device.create_shader_module(wgpu::include_wgsl!("shaders/mip.wgsl"));
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("mip"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("mip"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        MipGen { shader, layout, sampler, pipelines: Default::default() }
    }

    fn pipeline(&self, device: &wgpu::Device, format: wgpu::TextureFormat) -> wgpu::RenderPipeline {
        if let Some((_, p)) = self.pipelines.borrow().iter().find(|(f, _)| *f == format) {
            return p.clone();
        }
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("mip"),
            bind_group_layouts: &[Some(&self.layout)],
            immediate_size: 0,
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("mip"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &self.shader,
                entry_point: Some("vs_main"),
                compilation_options: Default::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: &self.shader,
                entry_point: Some("fs_main"),
                compilation_options: Default::default(),
                targets: &[Some(format.into())],
            }),
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview_mask: None,
            cache: None,
        });
        self.pipelines.borrow_mut().push((format, pipeline.clone()));
        pipeline
    }

    pub fn generate(&self, device: &wgpu::Device, queue: &wgpu::Queue, texture: &wgpu::Texture) {
        let pipeline = self.pipeline(device, texture.format());
        let mut encoder = device.create_command_encoder(&Default::default());
        let level = |mip: u32| {
            texture.create_view(&wgpu::TextureViewDescriptor {
                base_mip_level: mip,
                mip_level_count: Some(1),
                ..Default::default()
            })
        };
        for mip in 1..texture.mip_level_count() {
            let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("mip"),
                layout: &self.layout,
                entries: &[
                    wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&level(mip - 1)) },
                    wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::Sampler(&self.sampler) },
                ],
            });
            let target = level(mip);
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("mip"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &target,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::BLACK), store: wgpu::StoreOp::Store },
                })],
                ..Default::default()
            });
            pass.set_pipeline(&pipeline);
            pass.set_bind_group(0, &bind, &[]);
            pass.draw(0..3, 0..1);
        }
        queue.submit([encoder.finish()]);
    }
}

/// A 1×1 texture of one colour (fallback for untextured materials).
pub fn solid(device: &wgpu::Device, queue: &wgpu::Queue, rgba: [u8; 4], format: wgpu::TextureFormat) -> wgpu::TextureView {
    pixels(device, queue, 1, 1, &rgba, format)
}

/// A `width` × `height` texture from RGBA bytes, without mips (palettes,
/// masks and other small procedural images).
pub fn pixels(device: &wgpu::Device, queue: &wgpu::Queue, width: u32, height: u32, rgba: &[u8], format: wgpu::TextureFormat) -> wgpu::TextureView {
    let texture = pixel_texture(device, width, height, format);
    write_pixels(queue, &texture, rgba);
    texture.create_view(&Default::default())
}

/// Allocate a single-level texture that can be populated later with `write_pixels`.
pub fn pixel_texture(device: &wgpu::Device, width: u32, height: u32, format: wgpu::TextureFormat) -> wgpu::Texture {
    let size = wgpu::Extent3d { width, height, depth_or_array_layers: 1 };
    device.create_texture(&wgpu::TextureDescriptor {
        label: Some("pixels"),
        size,
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
        texture_binding_view_dimension: None,
    })
}

/// Update an uncompressed image, keeping its view and bindings resident.
pub fn write_pixels(queue: &wgpu::Queue, texture: &wgpu::Texture, rgba: &[u8]) {
    let size = texture.size();
    queue.write_texture(
        texture.as_image_copy(),
        rgba,
        wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(texture.format().block_copy_size(None).unwrap() * size.width), rows_per_image: None },
        size,
    );
}

#[cfg(target_arch = "wasm32")]
pub(crate) async fn bitmap(source: &wasm_bindgen::JsValue, resize: Option<(u32, u32)>) -> Result<web_sys::ImageBitmap, String> {
    let window = web_sys::window().ok_or("no window")?;
    let options = web_sys::ImageBitmapOptions::new();
    options.set_premultiply_alpha(web_sys::PremultiplyAlpha::None);
    options.set_color_space_conversion(web_sys::ColorSpaceConversion::None);
    if let Some((w, h)) = resize {
        options.set_resize_width(w);
        options.set_resize_height(h);
    }
    let promise = if let Some(blob) = source.dyn_ref::<web_sys::Blob>() {
        window.create_image_bitmap_with_blob_and_image_bitmap_options(blob, &options)
    } else {
        window.create_image_bitmap_with_image_bitmap_and_image_bitmap_options(source.unchecked_ref(), &options)
    }
    .map_err(|e| format!("{e:?}"))?;
    JsFuture::from(promise).await.map(|b| b.unchecked_into()).map_err(|e| format!("image decode: {e:?}"))
}

/// Read a browser bitmap back at 8 bits per component.
#[cfg(target_arch = "wasm32")]
pub(crate) fn rgba8(image: &web_sys::ImageBitmap, w: u32, h: u32) -> Result<Vec<u8>, String> {
    use wasm_bindgen::JsValue;
    let canvas: web_sys::HtmlCanvasElement = web_sys::window()
        .and_then(|w| w.document())
        .and_then(|d| d.create_element("canvas").ok())
        .and_then(|c| c.dyn_into().ok())
        .ok_or("no canvas")?;
    canvas.set_width(w);
    canvas.set_height(h);
    let ctx: web_sys::CanvasRenderingContext2d = canvas
        .get_context_with_context_options("2d", &js_sys::JSON::parse("{\"willReadFrequently\":true}").unwrap_or(JsValue::NULL))
        .ok()
        .flatten()
        .and_then(|c| c.dyn_into().ok())
        .ok_or("no 2d context")?;
    ctx.draw_image_with_image_bitmap_and_dw_and_dh(image, 0.0, 0.0, f64::from(w), f64::from(h))
        .map_err(|e| format!("{e:?}"))?;
    let data = ctx.get_image_data(0.0, 0.0, f64::from(w), f64::from(h)).map_err(|e| format!("{e:?}"))?;
    Ok(data.data().0)
}

/// Decodes an encoded image (PNG/JPEG/WebP) and uploads it
/// with a full mip chain, scaled down to at most `max_edge`.
pub async fn decode(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    mips: &MipGen,
    bytes: &[u8],
    mime: &str,
    srgb: bool,
    max_edge: u32,
) -> Result<wgpu::Texture, String> {
    decode_with(device, queue, mips, bytes, mime, srgb, max_edge, false).await.map(|(t, _)| t)
}

/// [`decode`], also keeping an 8-bit luminance copy (the imagery road
/// snap reads it). The browser then uploads from the read-back pixels.
pub async fn decode_luma(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    mips: &MipGen,
    bytes: &[u8],
    mime: &str,
    max_edge: u32,
) -> Result<(wgpu::Texture, crate::scenery::snap::Luma), String> {
    let (texture, luma) = decode_with(device, queue, mips, bytes, mime, true, max_edge, true).await?;
    Ok((texture, luma.ok_or("no pixels")?))
}

#[allow(clippy::too_many_arguments)]
async fn decode_with(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    mips: &MipGen,
    bytes: &[u8],
    mime: &str,
    srgb: bool,
    max_edge: u32,
    keep: bool,
) -> Result<(wgpu::Texture, Option<crate::scenery::snap::Luma>), String> {
    #[cfg(target_arch = "wasm32")]
    let image = {
        let array = js_sys::Uint8Array::from(bytes);
        let bag = web_sys::BlobPropertyBag::new();
        bag.set_type(mime);
        let blob = web_sys::Blob::new_with_u8_array_sequence_and_options(&js_sys::Array::of1(&array), &bag)
            .map_err(|e| format!("{e:?}"))?;
        drop(array);
        let mut image = bitmap(&blob, None).await?;
        let (w, h) = (image.width(), image.height());
        let max_edge = max_edge.min(device.limits().max_texture_dimension_2d);
        if w.max(h) > max_edge {
            let k = f64::from(max_edge) / f64::from(w.max(h));
            let size = ((f64::from(w) * k).round().max(1.0) as u32, (f64::from(h) * k).round().max(1.0) as u32);
            let smaller = bitmap(&image, Some(size)).await?;
            image.close();
            image = smaller;
        }
        image
    };
    #[cfg(feature = "native")]
    let image = {
        let format = image::ImageFormat::from_mime_type(mime).ok_or("Unknown model texture type")?;
        let img = image::load_from_memory_with_format(bytes, format).map_err(|e| e.to_string())?;
        let max = max_edge.min(device.limits().max_texture_dimension_2d);
        if img.width().max(img.height()) > max { img.thumbnail(max, max) } else { img }.into_rgba8()
    };
    let size = wgpu::Extent3d { width: image.width(), height: image.height(), depth_or_array_layers: 1 };
    let texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("image"),
        size,
        mip_level_count: size.max_mips(wgpu::TextureDimension::D2),
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: if srgb { wgpu::TextureFormat::Rgba8UnormSrgb } else { wgpu::TextureFormat::Rgba8Unorm },
        usage: wgpu::TextureUsages::TEXTURE_BINDING
            | wgpu::TextureUsages::COPY_DST
            | wgpu::TextureUsages::RENDER_ATTACHMENT,
        view_formats: &[],
        texture_binding_view_dimension: None,
    });
    #[cfg(feature = "native")]
    let luma = keep.then(|| crate::scenery::snap::Luma::from_rgba(size.width, size.height, &image));
    #[cfg(feature = "native")]
    queue.write_texture(
        texture.as_image_copy(),
        &image,
        wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(4 * size.width), rows_per_image: None },
        size,
    );
    #[cfg(target_arch = "wasm32")]
    let mut luma = None;
    #[cfg(target_arch = "wasm32")]
    // Chromium can decode a 16-bit PNG (e.g. an exported plate) but
    // rejects the bitmap at copyExternalImageToTexture, which panics
    // inside wgpu. Read back only those images. All others stay on GPU.
    if keep || (bytes.starts_with(b"\x89PNG\r\n\x1a\n") && bytes.get(24) == Some(&16)) {
        let rgba = rgba8(&image, size.width, size.height).inspect_err(|_| image.close())?;
        write_pixels(queue, &texture, &rgba);
        if keep {
            luma = Some(crate::scenery::snap::Luma::from_rgba(size.width, size.height, &rgba));
        }
    } else {
        queue.copy_external_image_to_texture(
            &wgpu::CopyExternalImageSourceInfo {
                source: wgpu::ExternalImageSource::ImageBitmap(image.clone()),
                origin: wgpu::Origin2d::ZERO,
                flip_y: false,
            },
            wgpu::CopyExternalImageDestInfo {
                texture: &texture,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
                color_space: wgpu::PredefinedColorSpace::Srgb,
                premultiplied_alpha: false,
            },
            size,
        );
    }
    // WebGL2 performs the copy at the next submit: close the bitmap after.
    mips.generate(device, queue, &texture);
    #[cfg(target_arch = "wasm32")]
    image.close();
    Ok((texture, luma))
}
