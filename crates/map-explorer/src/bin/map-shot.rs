//! Pictures and timings of a map store without a window.
#[cfg(target_arch = "wasm32")]
fn main() {}

#[cfg(not(target_arch = "wasm32"))]
fn main() {
    if let Err(e) = native::run() {
        eprintln!("{e}");
        std::process::exit(1);
    }
}

#[cfg(not(target_arch = "wasm32"))]
mod native {
    use map_explorer::camera::{Camera, Input};
    use map_explorer::place::Place;
    use map_explorer::scene::Scene;
    use map_render::Quality;
    use map_runtime::{Budget, Folder, State};
    use std::path::PathBuf;
    use std::time::{Duration, Instant};

    const USAGE: &str = "\
map-shot --maps DIR --at LAT,LON,HEIGHT[,HEADING,PITCH] [--at ...] --out PICTURE.png
  --above-ground   HEIGHT is above the ground, not above sea level
  --size WxH       default 960x540
  --low            without shadows, and coarser models
  --bench [N]      fly N frames (300) ahead from the first --at and report
                   the time each takes
Several --at write PICTURE-0.png and so on. Prints JSON.";
    const FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;
    const PATIENCE: Duration = Duration::from_secs(120);

    type Result<T = ()> = std::result::Result<T, Box<dyn std::error::Error>>;

    struct Options {
        maps: PathBuf,
        at: Vec<Place>,
        above: bool,
        size: [u32; 2],
        out: Option<PathBuf>,
        low: bool,
        bench: Option<usize>,
    }

    fn options() -> Result<Options> {
        let mut o = Options { maps: PathBuf::new(), at: vec![], above: false, size: [960, 540], out: None, low: false, bench: None };
        let mut args = std::env::args().skip(1).peekable();
        while let Some(arg) = args.next() {
            let mut value = || args.next().ok_or(format!("{arg} needs a value"));
            match arg.as_str() {
                "--maps" => o.maps = value()?.into(),
                "--at" => o.at.push(Place::parse(&value()?).filter(|p| !p.1).ok_or("--at LAT,LON,HEIGHT[,HEADING,PITCH]")?.0),
                "--above-ground" => o.above = true,
                "--size" => {
                    let text = value()?;
                    let (w, h) = text.split_once('x').ok_or("--size WxH")?;
                    o.size = [w.parse()?, h.parse()?];
                    if o.size.iter().any(|s| !(1..=8192).contains(s)) { return Err("--size from 1x1 to 8192x8192".into()); }
                }
                "--out" => o.out = Some(value()?.into()),
                "--low" => o.low = true,
                "--bench" => o.bench = Some(args.next_if(|a| !a.starts_with('-')).map_or(Ok(300), |n| n.parse())?),
                _ => return Err(USAGE.into()),
            }
        }
        if o.maps.as_os_str().is_empty() || o.at.is_empty() || o.out.is_none() && o.bench.is_none() { return Err(USAGE.into()); }
        Ok(o)
    }

    struct Gpu {
        device: wgpu::Device,
        queue: wgpu::Queue,
        name: String,
    }

    fn gpu() -> Result<Gpu> {
        let mut desc = wgpu::InstanceDescriptor::new_without_display_handle();
        desc.backends = wgpu::Backends::VULKAN;
        let adapter = pollster::block_on(wgpu::Instance::new(desc).request_adapter(&Default::default()))?;
        let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
            required_limits: map_render::limits(adapter.limits()), ..Default::default()
        }))?;
        Ok(Gpu { device, queue, name: adapter.get_info().name })
    }

    fn picture(gpu: &Gpu, [width, height]: [u32; 2]) -> wgpu::Texture {
        gpu.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("picture"),
            size: wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
            mip_level_count: 1, sample_count: 1, dimension: wgpu::TextureDimension::D2, format: FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC, view_formats: &[], texture_binding_view_dimension: None,
        })
    }

    fn save(gpu: &Gpu, texture: &wgpu::Texture, path: &std::path::Path) -> Result {
        let (size, row) = (texture.size(), (texture.width() * 4).next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT));
        let buffer = gpu.device.create_buffer(&wgpu::BufferDescriptor {
            label: None, size: u64::from(row) * u64::from(size.height), usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ, mapped_at_creation: false,
        });
        let mut encoder = gpu.device.create_command_encoder(&Default::default());
        encoder.copy_texture_to_buffer(
            texture.as_image_copy(),
            wgpu::TexelCopyBufferInfo { buffer: &buffer, layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: None } },
            size,
        );
        gpu.queue.submit([encoder.finish()]);
        buffer.slice(..).map_async(wgpu::MapMode::Read, |r| r.expect("reading the picture"));
        gpu.device.poll(wgpu::PollType::wait_indefinitely())?;
        let mapped = buffer.slice(..).get_mapped_range()?;
        let pixels: Vec<u8> = mapped.chunks(row as usize).flat_map(|r| &r[..size.width as usize * 4]).copied().collect();
        let mut encoder = png::Encoder::new(std::io::BufWriter::new(std::fs::File::create(path)?), size.width, size.height);
        encoder.set_color(png::ColorType::Rgba);
        encoder.write_header()?.write_image_data(&pixels)?;
        Ok(())
    }

    /// Until everything this place needs is loaded and uploaded.
    fn load(scene: &mut Scene, start: Instant, above: Option<f64>) -> Result {
        let begun = Instant::now();
        let mut settled = above.is_none();
        let mut quiet = 0;
        while quiet < 3 {
            if begun.elapsed() > PATIENCE { return Err(format!("still loading: {:?}", scene.map.stats()).into()); }
            match scene.map.state() {
                State::Incompatible => return Err("this store needs a newer map-shot".into()),
                State::Unavailable if begun.elapsed() > Duration::from_secs(5) => return Err("no map there".into()),
                _ => {}
            }
            scene.update(start.elapsed().as_secs_f64() * 1e3, 0., &Input::default());
            if let (false, true, Some(above)) = (settled, scene.grounded() && !scene.loading(), above) {
                let c = &mut scene.camera;
                c.height = scene.ground.top(c.lat, c.lon).unwrap() + above;
                settled = true;
            }
            quiet = if settled && !scene.loading() { quiet + 1 } else { 0 };
            // Nothing there at all.
            if !settled && !scene.loading() && begun.elapsed() > Duration::from_secs(3) { return Err("no ground at that place".into()); }
            std::thread::sleep(Duration::from_millis(2));
        }
        Ok(())
    }

    pub fn run() -> Result {
        let o = options()?;
        let gpu = gpu()?;
        let start = Instant::now();
        let ms = |t: Instant| t.elapsed().as_secs_f64() * 1e3;
        let camera = |p: &Place| {
            let mut c = Camera::new(p, false);
            c.settle(100.);
            c
        };
        let budget = Budget { cpu: 256 << 20, ..Default::default() };
        let mut scene = Scene::new(&gpu.device, &gpu.queue, FORMAT, 4, Box::new(Folder::new(&o.maps)), budget, camera(&o.at[0]));
        if o.low { scene.renderer.quality = Quality::LOW; }
        gpu.device.poll(wgpu::PollType::wait_indefinitely())?;
        let warm = ms(start);
        let texture = picture(&gpu, o.size);
        let canvas = texture.create_view(&Default::default());
        for (i, place) in o.at.iter().enumerate() {
            let begun = Instant::now();
            scene.camera = camera(place);
            load(&mut scene, start, o.above.then_some(place.height))?;
            let loaded = ms(begun);
            let begun = Instant::now();
            scene.draw(&canvas, o.size);
            let cpu = ms(begun);
            gpu.device.poll(wgpu::PollType::wait_indefinitely())?;
            let drawn = ms(begun);
            let (s, m) = (scene.renderer.stats(), scene.map.stats());
            println!(
                "{{\"at\":\"{}\",\"adapter\":\"{}\",\"warm_ms\":{warm:.0},\"load_ms\":{loaded:.0},\"cpu_ms\":{cpu:.2},\"frame_ms\":{drawn:.0},\"tiles\":{},\"draws\":{},\"triangles\":{},\"instances\":{},\"tile_mb\":{:.1},\"fixed_mb\":{:.1},\"downloaded_mb\":{:.2},\"failed\":{},\"corrupt\":{}}}",
                scene.camera.place().link(), gpu.name, s.tiles, s.draws, s.triangles, s.instances, s.gpu_bytes as f64 / 1e6,
                scene.fixed_bytes() as f64 / 1e6, m.downloaded_bytes as f64 / 1e6, m.failed, m.corrupt,
            );
            if let Some(out) = &o.out {
                let stem = out.file_stem().unwrap_or_default().to_string_lossy();
                let path = if o.at.len() > 1 { out.with_file_name(format!("{stem}-{i}.png")) } else { out.clone() };
                save(&gpu, &texture, &path)?;
            }
        }
        if let Some(frames) = o.bench { bench(&gpu, &mut scene, &canvas, &o, frames.max(20), start)?; }
        Ok(())
    }

    /// Flies ahead at 60 frames a second of map time. The time of a frame is
    /// what the program spends, without waiting for the GPU.
    fn bench(gpu: &Gpu, scene: &mut Scene, canvas: &wgpu::TextureView, o: &Options, frames: usize, start: Instant) -> Result {
        let input = Input { ahead: 1., ..Default::default() };
        scene.camera = Camera::new(&o.at[0], false);
        load(scene, start, o.above.then_some(o.at[0].height))?;
        let above = scene.above();
        scene.camera.settle(above);
        let (mut update, mut draw, mut all) = (vec![], vec![], vec![]);
        for _ in 0..frames {
            let begun = Instant::now();
            scene.update(start.elapsed().as_secs_f64() * 1e3, 1. / 60., &input);
            let moved = begun.elapsed();
            scene.draw(canvas, o.size);
            let done = begun.elapsed();
            update.push(moved);
            draw.push(done - moved);
            all.push(done);
            // Queued frames would fill the memory.
            gpu.device.poll(wgpu::PollType::wait_indefinitely())?;
        }
        let summary = |mut times: Vec<Duration>| {
            times.sort_unstable();
            let at = |p: usize| times[(times.len() * p / 100).min(times.len() - 1)].as_secs_f64() * 1e3;
            format!("{{\"p50\":{:.2},\"p95\":{:.2},\"p99\":{:.2},\"max\":{:.2}}}", at(50), at(95), at(99), at(100))
        };
        println!("{{\"frames\":{frames},\"cpu_ms\":{},\"update_ms\":{},\"draw_ms\":{}}}", summary(all), summary(update), summary(draw));
        Ok(())
    }
}
