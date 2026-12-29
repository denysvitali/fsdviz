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
    use map_render::{Light, MapRenderer, Quality};
    use map_runtime::{Budget, Decoder, Folder, Map, Select, State};
    use std::path::PathBuf;
    use std::time::{Duration, Instant};

    const USAGE: &str = "\
map-shot --maps DIR --at LAT,LON,HEIGHT[,HEADING,PITCH] [--at ...] --out PICTURE.png
  --above-ground   HEIGHT is above the top surface instead of sea level
  --above-lowest   HEIGHT is above the lowest surface, e.g. a tunnel floor
  --size WxH       default 960x540
  --zoom M[,M...]  from the first --at to these heights above the ground, as
                   a pinch goes there. With --bench up to the first and back
  --low            without shadows, and coarser models
  --sunset         low evening sun
  --night          under a moon, with lamps lit
  --bench [N]      fly N frames (900) ahead from the first --at, 60 a second
                   and at first with nothing loaded. Reports the processor
                   time of each step, without a GPU, its driver or drawing
Several --at write PICTURE-0.png and so on. Prints JSON.";
    const FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;
    const PATIENCE: Duration = Duration::from_secs(120);

    type Result<T = ()> = std::result::Result<T, Box<dyn std::error::Error>>;

    #[derive(Clone, Copy)]
    enum Surface { Top, Lowest }

    struct Options {
        maps: PathBuf,
        at: Vec<Place>,
        above: Option<Surface>,
        size: [u32; 2],
        out: Option<PathBuf>,
        low: bool,
        light: Light,
        bench: Option<usize>,
        zoom: Vec<f64>,
    }

    fn options() -> Result<Options> {
        let mut o = Options { maps: PathBuf::new(), at: vec![], above: None, size: [960, 540], out: None, low: false, light: Light::DAY, bench: None, zoom: vec![] };
        let mut args = std::env::args().skip(1).peekable();
        while let Some(arg) = args.next() {
            let mut value = || args.next().ok_or(format!("{arg} needs a value"));
            match arg.as_str() {
                "--maps" => o.maps = value()?.into(),
                "--at" => o.at.push(Place::parse(&value()?).filter(|p| !p.1).ok_or("--at LAT,LON,HEIGHT[,HEADING,PITCH]")?.0),
                "--above-ground" | "--above-lowest" => {
                    let surface = if arg == "--above-ground" { Surface::Top } else { Surface::Lowest };
                    if o.above.replace(surface).is_some() { return Err("choose one reference surface".into()); }
                }
                "--size" => {
                    let text = value()?;
                    let (w, h) = text.split_once('x').ok_or("--size WxH")?;
                    o.size = [w.parse()?, h.parse()?];
                    if o.size.iter().any(|s| !(1..=8192).contains(s)) { return Err("--size from 1x1 to 8192x8192".into()); }
                }
                "--out" => o.out = Some(value()?.into()),
                "--zoom" => o.zoom = value()?.split(',').map(str::parse).collect::<std::result::Result<_, _>>()?,
                "--low" => o.low = true,
                "--sunset" => o.light = Light::SUNSET,
                "--night" => o.light = Light::NIGHT,
                "--bench" => o.bench = Some(args.next_if(|a| !a.starts_with('-')).map_or(Ok(900), |n| n.parse())?),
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

    /// Without `drawing` one that checks every call and does nothing.
    fn gpu(drawing: bool) -> Result<Gpu> {
        let mut desc = wgpu::InstanceDescriptor::new_without_display_handle();
        desc.backends = if drawing { wgpu::Backends::VULKAN } else { wgpu::Backends::NOOP };
        desc.backend_options.noop.enable = !drawing;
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
    fn load(scene: &mut Scene, start: Instant, above: Option<Surface>) -> Result {
        let begun = Instant::now();
        let offset = scene.camera.height;
        let mut quiet = 0;
        while quiet < 3 {
            if begun.elapsed() > PATIENCE { return Err(format!("still loading: {:?}", scene.map.stats()).into()); }
            match scene.map.state() {
                State::Incompatible => return Err("this store needs a newer map-shot".into()),
                State::Absent => return Err("no map in that store".into()),
                State::Unavailable if begun.elapsed() > Duration::from_secs(5) => return Err("no map there".into()),
                _ => {}
            }
            scene.still(start.elapsed().as_secs_f64() * 1e3);
            scene.upload();
            let settled = if scene.loading() {
                false
            } else if let Some(surface) = above {
                let c = &mut scene.camera;
                let ground = match surface {
                    Surface::Top => scene.ground.top(c.lat, c.lon),
                    Surface::Lowest => {
                        let at = map_format::geo::mercator(c.lat, c.lon, map_format::UNIT);
                        scene.ground.both(at, map_format::UNIT).map(|[low, _]| low)
                    }
                };
                if let Some(ground) = ground {
                    let height = ground + offset;
                    // Changing altitude can request finer tiles. Settle on
                    // their surface too before counting the quiet frames.
                    let unchanged = c.height == height;
                    c.height = height;
                    unchanged
                } else {
                    if begun.elapsed() > Duration::from_secs(3) { return Err("no ground at that place".into()); }
                    false
                }
            } else { true };
            quiet = if settled { quiet + 1 } else { 0 };
            std::thread::sleep(Duration::from_millis(2));
        }
        Ok(())
    }

    pub fn run() -> Result {
        let o = options()?;
        let gpu = gpu(o.bench.is_none())?;
        let start = Instant::now();
        let ms = |t: Instant| t.elapsed().as_secs_f64() * 1e3;
        let camera = |p: &Place| {
            let mut c = Camera::new(p, false);
            c.size = o.size;
            c
        };
        let budget = Budget { cpu: 256 << 20, ..Default::default() };
        let pictures = map_explorer::pictures::local()?;
        let new_scene = |camera| {
            let map = Map::new(Box::new(Folder::new(&o.maps)), Select::Channel(map_explorer::CHANNEL.into()), budget, Decoder::threads(2));
            let mut scene = Scene::new(&gpu.device, &gpu.queue, MapRenderer::new(&gpu.device, &gpu.queue, FORMAT, 4, &pictures), map, camera);
            if o.low { scene.renderer.quality = Quality::LOW; }
            scene.renderer.light = o.light;
            scene
        };
        let mut scene = new_scene(camera(&o.at[0]));
        gpu.device.poll(wgpu::PollType::wait_indefinitely())?;
        let warm = ms(start);
        let texture = picture(&gpu, o.size);
        let canvas = texture.create_view(&Default::default());
        if let Some(frames) = o.bench {
            // Where the ground is only the loaded map knows.
            load(&mut scene, start, o.above)?;
            return bench(&mut new_scene(scene.camera), &canvas, frames.max(20), o.zoom.first().copied(), start);
        }
        for i in 0..o.at.len().max(o.zoom.len()) {
            let begun = Instant::now();
            if i == 0 || o.zoom.is_empty() {
                scene.camera = camera(&o.at[i]);
                load(&mut scene, start, o.above)?;
            }
            if let Some(&height) = o.zoom.get(i) {
                scene.act(|c, world| c.reach(height, world));
                while scene.camera.moving() {
                    if begun.elapsed() > PATIENCE { return Err("the camera doesn't arrive".into()); }
                    scene.update(start.elapsed().as_secs_f64() * 1e3, 1. / 60., &Input::default());
                    scene.upload();
                    std::thread::sleep(Duration::from_millis(1));
                }
                load(&mut scene, start, None)?;
            }
            scene.settle();
            let loaded = ms(begun);
            let begun = Instant::now();
            scene.draw(&canvas);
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
                let path = if o.at.len().max(o.zoom.len()) > 1 { out.with_file_name(format!("{stem}-{i}.png")) } else { out.clone() };
                save(&gpu, &texture, &path)?;
            }
        }
        Ok(())
    }

    /// Flies ahead through the finest level, as fast as with Shift held, or
    /// zooms up to a height and back down.
    fn bench(scene: &mut Scene, canvas: &wgpu::TextureView, frames: usize, zoom: Option<f64>, start: Instant) -> Result {
        let input = if zoom.is_some() { Input::default() } else { Input { ahead: 1., fast: true, ..Default::default() } };
        let from = scene.camera.eye();
        let mut steps: [Vec<f64>; 4] = Default::default();
        let (mut draws, mut triangles, mut gpu) = (vec![], vec![], vec![]);
        for i in 0..frames {
            let frame = Instant::now();
            if let Some(height) = zoom {
                if i == 0 { scene.act(|c, world| c.reach(height, world)); }
                if i == frames / 2 { scene.act(|c, world| c.reach(map_explorer::camera::EYE, world)); }
            }
            scene.update(start.elapsed().as_secs_f64() * 1e3, 1. / 60., &input);
            let updated = frame.elapsed();
            scene.upload();
            let uploaded = frame.elapsed();
            scene.draw(canvas);
            let done = frame.elapsed();
            for (step, time) in steps.iter_mut().zip([updated, uploaded - updated, done - uploaded, done]) { step.push(time.as_secs_f64() * 1e3); }
            let s = scene.renderer.stats();
            draws.push(f64::from(s.draws));
            triangles.push(s.triangles as f64);
            gpu.push(s.gpu_bytes as f64 / 1e6);
            // Tiles must have the time to arrive that they have in life.
            std::thread::sleep(Duration::from_micros(16_667).saturating_sub(frame.elapsed()));
        }
        let decoded = scene.map.stats().decoded;
        let [update, upload, encode, all] = steps.map(|s| summary(s, 3));
        println!(
            "{{\"frames\":{frames},\"metres\":{:.0},\"decoded\":{decoded},\"update_ms\":{update},\"upload_ms\":{upload},\"encode_ms\":{encode},\"cpu_ms\":{all},\"draws\":{},\"triangles\":{},\"tile_mb\":{},\"fixed_mb\":{:.1}}}",
            scene.camera.eye().distance(from), summary(draws, 0), summary(triangles, 0), summary(gpu, 1), scene.fixed_bytes() as f64 / 1e6,
        );
        Ok(())
    }

    fn summary(mut values: Vec<f64>, digits: usize) -> String {
        values.sort_unstable_by(f64::total_cmp);
        let at = |p: usize| values[(values.len() * p / 100).min(values.len() - 1)];
        format!("{{\"p50\":{:.digits$},\"p95\":{:.digits$},\"p99\":{:.digits$},\"max\":{:.digits$}}}", at(50), at(95), at(99), at(100))
    }
}
