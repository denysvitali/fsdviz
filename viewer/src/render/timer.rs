//! Sample at most one frame at a time. Never wait for GPU work on the UI thread.
use std::{cell::Cell, rc::Rc};
use wasm_bindgen::JsCast;
use web_sys::{ExtDisjointTimerQuery as Ext, HtmlCanvasElement, WebGl2RenderingContext as Gl, WebGlQuery};

enum Backend {
    WebGpu { device: wgpu::Device, stamps: wgpu::QuerySet, resolve: wgpu::Buffer, read: wgpu::Buffer },
    WebGl { gl: Gl, query: WebGlQuery },
}

#[derive(Clone, Copy)]
enum Sample {
    Ready(Option<f64>),
    Recording,
    Pending,
}

pub struct Timer {
    backend: Backend,
    sample: Rc<Cell<Sample>>,
    next: f64,
}

impl Timer {
    pub fn new(gpu: &super::Gpu, canvas: &HtmlCanvasElement) -> Option<Self> {
        let device = &gpu.device;
        let backend = if device.features().contains(wgpu::Features::TIMESTAMP_QUERY) {
            let stamps = device.create_query_set(&wgpu::QuerySetDescriptor {
                label: Some("frame times"), ty: wgpu::QueryType::Timestamp, count: 2,
            });
            let buffer = |usage| device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("frame times"), size: 16, usage, mapped_at_creation: false,
            });
            use wgpu::BufferUsages as Usage;
            Backend::WebGpu {
                device: device.clone(),
                stamps,
                resolve: buffer(Usage::QUERY_RESOLVE | Usage::COPY_SRC),
                read: buffer(Usage::COPY_DST | Usage::MAP_READ),
            }
        } else if gpu.backend == "WebGL2" {
            // wgpu doesn't expose elapsed queries on the WebGL backend.
            let gl: Gl = canvas.get_context("webgl2").ok()??.dyn_into().ok()?;
            gl.get_extension("EXT_disjoint_timer_query_webgl2").ok()??;
            let query = gl.create_query()?;
            Backend::WebGl { gl, query }
        } else {
            return None;
        };
        Some(Self { backend, sample: Rc::new(Cell::new(Sample::Ready(None))), next: 0. })
    }

    pub fn request(&mut self, now: f64) -> Option<f64> {
        if now < self.next {
            return None;
        }
        self.next = now + 250.;
        let ms = match (&self.backend, self.sample.get()) {
            (_, Sample::Ready(ms)) => ms,
            (Backend::WebGl { gl, query }, Sample::Pending) => {
                if !gl.get_query_parameter(query, Gl::QUERY_RESULT_AVAILABLE).is_truthy() {
                    return None;
                }
                if gl.get_parameter(Ext::GPU_DISJOINT_EXT).ok()?.is_truthy() {
                    None
                } else {
                    gl.get_query_parameter(query, Gl::QUERY_RESULT).as_f64().map(|ns| ns / 1e6)
                }
            }
            _ => return None,
        };
        self.sample.set(Sample::Recording);
        ms
    }

    pub fn submit(&self, queue: &wgpu::Queue, encoder: wgpu::CommandEncoder) {
        if !matches!(self.sample.get(), Sample::Recording) {
            queue.submit([encoder.finish()]);
            return;
        }
        self.sample.set(Sample::Pending);
        match &self.backend {
            Backend::WebGpu { device, stamps, resolve, read } => {
                // Empty passes around the frame's own time all of them.
                let stamp = |begin, end| {
                    let mut encoder = device.create_command_encoder(&Default::default());
                    encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                        label: Some("frame times"),
                        timestamp_writes: Some(wgpu::ComputePassTimestampWrites {
                            query_set: stamps, beginning_of_pass_write_index: begin, end_of_pass_write_index: end,
                        }),
                    });
                    encoder
                };
                let mut last = stamp(None, Some(1));
                last.resolve_query_set(stamps, 0..2, resolve, 0);
                last.copy_buffer_to_buffer(resolve, 0, read, 0, 16);
                queue.submit([stamp(Some(0), None), encoder, last].map(wgpu::CommandEncoder::finish));
                let buffer = read.clone();
                let sample = self.sample.clone();
                read.map_async(wgpu::MapMode::Read, .., move |result| {
                    let ms = result.ok().and_then(|()| {
                        let elapsed = buffer.get_mapped_range(..).ok().and_then(|bytes| {
                            let [start, end] = bytemuck::pod_read_unaligned::<[u64; 2]>(&bytes);
                            end.checked_sub(start).map(|ns| ns as f64 / 1e6)
                        });
                        buffer.unmap();
                        elapsed
                    });
                    sample.set(Sample::Ready(ms));
                });
            }
            Backend::WebGl { gl, query } => {
                gl.begin_query(Ext::TIME_ELAPSED_EXT, query);
                queue.submit([encoder.finish()]);
                gl.end_query(Ext::TIME_ELAPSED_EXT);
            }
        }
    }
}
