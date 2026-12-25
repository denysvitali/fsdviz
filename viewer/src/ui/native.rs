//! Live EGL view. Go owns the AP window, capture, watchdog and fallback.
//! Stdin carries optional plate artwork, seven models and bounded FSD batches.
//! Stdout acknowledges GPU submissions with the time of the displayed data,
//! plus a counters record every five seconds (native/health.rs).
//! With `--scenery`, stdout also asks for map tiles and stdin answers
//! between batches (scenery/wire.rs, docs/scenery.md).
use super::live::{Clock, Window};
use super::layers::{DisplayMode, Layer, Layers};
use super::scene::{Frame, Scene};
use crate::analysis::ride::driving;
use crate::log::model::Log;
use crate::render::{camera::View, quality::{LiveBudget, LiveLighting}, touch::Settle, x11};
use crate::scenery::{wire, Fetched, Google, TileKey};
use std::{
    io::{self, Read, Write},
    sync::mpsc::{self, RecvTimeoutError},
    time::{Duration, Instant},
};

mod benchmark;
mod health;
mod recording;
pub use benchmark::benchmark;

struct Batch {
    width: u16,
    height: u16,
    night: bool,
    state: u16,
    preflight: bool,
    parked: bool,
    held: bool,
    drag: (f32, f32),
    zoom: f32,
    reset: bool,
    /// QtCar's AP pane is collapsed (`GUI_clusterTargetState` Normal).
    collapsed: bool,
    /// What the last background record asked for.
    background: DisplayMode,
    records: Vec<u8>,
}

/// Follows QtCar's pane animation (about half a second) instead of
/// jumping when the pane collapses or expands.
#[derive(Default)]
struct Collapse {
    value: f32,
    at: Option<f64>,
}

impl Collapse {
    const MS: f64 = 450.;

    /// Eased amount (0 full width, 1 collapsed) at `now` ms.
    fn step(&mut self, collapsed: bool, now: f64) -> f32 {
        let dt = self.at.map_or(Self::MS, |at| now - at).max(0.);
        self.at = Some(now);
        let delta = (dt / Self::MS) as f32;
        self.value = if collapsed { (self.value + delta).min(1.) } else { (self.value - delta).max(0.) };
        self.value * self.value * (3. - 2. * self.value)
    }
}

/// One stdin record after the startup assets.
enum Input {
    Batch(Batch),
    Tile(TileKey, Fetched),
    Background(DisplayMode),
}

/// Header flags of a background record. No batch or tile answer has them.
const BACKGROUND_FLAG: u8 = 0x80;

/// A width-0 header with only [`BACKGROUND_FLAG`] and byte 9 set, and no payload.
fn background(header: &[u8; 15]) -> Option<DisplayMode> {
    let quiet = header[..8].iter().chain(&header[10..]).all(|&b| b == 0);
    if !quiet || header[8] != BACKGROUND_FLAG {
        return None;
    }
    match header[9] {
        0 => Some(DisplayMode::Satellite),
        1 => Some(DisplayMode::Map),
        2 => Some(DisplayMode::Hybrid),
        _ => None,
    }
}

impl Input {
    fn read(input: &mut impl Read) -> io::Result<Self> {
        let mut header = [0; 15];
        input.read_exact(&mut header)?;
        // Other records use width 0, which no batch has.
        if header[..4] == [0; 4] {
            if let Some(mode) = background(&header) {
                return Ok(Input::Background(mode));
            }
            let len = wire::response_len(&header).ok_or(io::ErrorKind::InvalidData)?;
            let mut payload = vec![0; len];
            input.read_exact(&mut payload)?;
            let (key, fetched) = wire::decode_response(payload).ok_or(io::ErrorKind::InvalidData)?;
            return Ok(Input::Tile(key, fetched));
        }
        Batch::parse(input, header).map(Input::Batch)
    }
}

impl Batch {
    #[cfg(test)]
    fn read(input: &mut impl Read) -> io::Result<Self> {
        let mut header = [0; 15];
        input.read_exact(&mut header)?;
        Self::parse(input, header)
    }

    fn parse(input: &mut impl Read, header: [u8; 15]) -> io::Result<Self> {
        let width = u16::from_le_bytes([header[0], header[1]]);
        let height = u16::from_le_bytes([header[2], header[3]]);
        let len = u32::from_le_bytes(header[4..8].try_into().unwrap());
        let flags = header[8];
        let preflight = flags & 2 != 0;
        let parked = flags & 4 != 0;
        let held = flags & 8 != 0;
        let pinch = flags & 16 != 0;
        let reset = flags & 32 != 0;
        if flags & !127 != 0 || (preflight && (held || reset)) || (pinch && !held) || (reset && held) {
            return Err(io::ErrorKind::InvalidData.into());
        }
        if !(200..=4096).contains(&width) || !(200..=4096).contains(&height) || !(1..=256 * 1024).contains(&len) {
            return Err(io::ErrorKind::InvalidData.into());
        }
        let mut records = vec![0; len as usize];
        input.read_exact(&mut records)?;
        let dx = i16::from_le_bytes([header[9], header[10]]);
        let dy = i16::from_le_bytes([header[11], header[12]]);
        let (drag, zoom) = if pinch {
            if !(4096..=16384).contains(&dx) || dy != 0 {
                return Err(io::ErrorKind::InvalidData.into());
            }
            ((0., 0.), f32::from(dx) / 8192.)
        } else if held {
            ((f32::from(dx), f32::from(dy)), 1.)
        } else {
            ((0., 0.), 1.)
        };
        let state = u16::from_le_bytes([header[13], header[14]]);
        Ok(Self { width, height, state, drag, zoom, reset, night: flags & 1 != 0, preflight, parked, held, collapsed: flags & 64 != 0, background: DisplayMode::Satellite, records })
    }
}

// Only scene observations can keep the pane alive. A stream of speed
// readings or interpolated frames must not refresh an old observation.
fn observed_ms(log: &Log, at: f64) -> Option<i64> {
    let lane = &log.lanes.packets;
    let newest = [
        log.tracks.index_at(at).map(|i| log.tracks.time(i)),
        lane.index_at(at).map(|i| lane.time(i)),
        log.raster.index_at(at).map(|i| log.raster.time(i)),
        log.forecasts.index_at(at).map(|i| log.forecasts.time(i)),
    ]
    .into_iter()
    .flatten()
    .reduce(f64::max)?;
    (at - newest < 0.5).then(|| log.start_ms + (newest * 1000.) as i64)
}

// Capture flushes up to every 4 ms. Let the reader stay ahead through a
// missed refresh without depending on thread wakeups between each packet.
// Never drop a batch: a single record can straddle two of them.
const QUEUE: usize = 16;
const DRAIN_BYTES: usize = 1 << 20;

/// Tile answers go to `tiles`, never ahead of or instead of a batch.
/// A full tile queue drops the answer: the cache times it out and asks
/// again. Without scenery, answers are validated and dropped.
fn batches(tiles: Option<mpsc::SyncSender<(TileKey, Fetched)>>) -> mpsc::Receiver<Batch> {
    let (tx, rx) = mpsc::sync_channel(QUEUE);
    std::thread::spawn(move || {
        let mut input = io::stdin().lock();
        let mut background = DisplayMode::Satellite;
        loop {
            match Input::read(&mut input) {
                Ok(Input::Background(mode)) => background = mode,
                Ok(Input::Batch(batch)) => {
                    let batch = Batch { background, ..batch };
                    if tx.send(batch).is_err() {
                        break;
                    }
                }
                Ok(Input::Tile(key, fetched)) => {
                    if let Some(tiles) = &tiles {
                        let _ = tiles.try_send((key, fetched));
                    }
                }
                Err(_) => break,
            }
        }
    });
    rx
}

// Both windows are redrawing during the handoff. Keep the temporary
// load out of the visible frame budget. A cold start that hasn't managed
// three fresh submissions within a second still needs to adapt.
fn measure_draw(preflight: bool, ms: f64, since: &mut Option<f64>) -> bool {
    if preflight {
        ms - *since.get_or_insert(ms) >= 1000.
    } else {
        *since = None;
        true
    }
}

fn prepare(mut scene: Scene, model: &str, finish: &str) -> Result<(Scene, Clock), String> {
    scene.set_view(View::Follow);
    let clock = Clock::new(scene.quality());
    scene.set_live_detail(clock.budget.detail());
    pollster::block_on(scene.set_live_model(model, finish, crate::render::assets::plate()?))?;
    let live = Window::default();
    // Exercise the scaler while the window is still hidden. Some EGL
    // drivers only compile its shader on the first reduced-size draw.
    let mut warm = clock.budget.detail();
    warm.scale = 0.875;
    if !warm.unshadowed() {
        warm.lighting = LiveLighting::Unshadowed;
    }
    scene.set_live_detail(warm);
    scene.draw(&Frame::live(&live.drive, 0.), &live.drive, 0.);
    scene.warm_materials();
    scene.set_live_detail(clock.budget.detail());
    if warm.lighting == LiveLighting::Unshadowed {
        scene.draw(&Frame::live(&live.drive, 0.), &live.drive, 0.);
    }
    let status = scene.status();
    if !status.missing.is_empty() {
        return Err(format!("Missing traffic models: {:?}", status.missing));
    }
    Ok((scene, clock))
}

/// Compile the studio and articulated body before starting capture. The first
/// batch selects the actual Park or Drive camera.
fn rehearse_park(scene: &mut Scene, live: &Window) {
    scene.live_camera(true, (0., 0.), 1., true);
    scene.draw(&Frame::live(&live.drive, 0.), &live.drive, 0.);
}

/// The tiles that the controller fetches besides the free map and photos.
pub struct Served {
    /// Google's routing: the controller holds the key.
    pub google: Google,
    pub terrain: bool,
}

/// `scenery`: the controller answers tile requests. None: no scenery.
pub fn run(window: x11::Window, model: &str, finish: &str, scenery: Option<Served>) -> Result<(), String> {
    let (mut scene, mut clock) = prepare(pollster::block_on(Scene::native(window))?, model, finish)?;
    let (tiles, outbox) = if let Some(served) = &scenery {
        let (pipe, tiles, outbox) = wire::Pipe::new(served.google);
        scene.set_scenery(Box::new(pipe));
        (Some(tiles), Some(outbox))
    } else {
        (None, None)
    };
    let online = scenery.is_some();
    let mut layers = Layers::default().with(Layer::Hills, scenery.is_some_and(|s| s.terrain));
    let mut live = Window::default();
    rehearse_park(&mut scene, &live);
    let mut out = io::stdout().lock();
    out.write_all(b"R").and_then(|_| out.flush()).map_err(|e| e.to_string())?;

    let rx = batches(tiles);
    let start = Instant::now();
    let now_ms = || start.elapsed().as_secs_f64() * 1000.;
    let mut preflight = false;
    let mut settle = Settle::default();
    let (mut collapse, mut collapsed) = (Collapse::default(), false);
    let mut preflight_since = None;
    let mut startup = true;
    let mut health = health::Health::new();
    loop {
        let wait = if clock.pending() { Duration::from_secs_f64(clock.wait_ms(now_ms()) / 1000.) } else { Duration::from_secs(1) };
        // Consume input even when the GPU takes longer than a display
        // interval. Otherwise every slow frame delays reads and
        // eventually shows stale data.
        // Bound work per tick so a busy socket cannot starve drawing.
        let mut bytes = 0;
        let mut decode = Duration::ZERO;
        for i in 0..2 * QUEUE {
            let batch = match rx.recv_timeout(if i == 0 { wait } else { Duration::ZERO }) {
                Ok(batch) => batch,
                Err(RecvTimeoutError::Disconnected) => return Err("Live input closed".into()),
                Err(RecvTimeoutError::Timeout) => break,
            };
            scene.resize(batch.width.into(), batch.height.into());
            scene.set_night(batch.night);
            collapsed = batch.collapsed;
            // The map is made of tiles.
            layers = layers.show(if online { batch.background } else { DisplayMode::Satellite });
            let parked = batch.parked;
            clock.set_parked(parked);
            if batch.held {
                settle.hold();
            } else if batch.reset || batch.preflight {
                settle.cancel();
            } else {
                settle.release(now_ms());
            }
            scene.state = batch.state;
            scene.live_camera(parked, batch.drag, batch.zoom, batch.reset || (batch.preflight && !preflight));
            bytes += batch.records.len();
            let decoding = Instant::now();
            let pushed = live.push(&batch.records)?;
            decode += decoding.elapsed();
            if pushed {
                if preflight != batch.preflight {
                    scene.fps_meter = None;
                }
                preflight = batch.preflight;
                clock.receive(live.drive.log().duration, now_ms());
            }
            if bytes >= DRAIN_BYTES {
                break;
            }
        }
        let rolled = live.take_rollover();
        if rolled {
            scene.reset_history();
        }
        health.tick(bytes, decode.as_secs_f64() * 1000., rolled);
        if let Some(record) = health.take(&scene, &live) {
            out.write_all(&record).and_then(|_| out.flush()).map_err(|e| e.to_string())?;
        }
        // Whole 11-byte requests from the previous draw.
        let requests = outbox.as_ref().map(|o| std::mem::take(&mut *o.borrow_mut())).unwrap_or_default();
        if !requests.is_empty() {
            out.write_all(&requests).and_then(|_| out.flush()).map_err(|e| e.to_string())?;
        }
        let ms = now_ms();
        let Some(time) = clock.tick(ms) else { continue };
        let Some(timestamp) = observed_ms(&live.drive.log(), time) else { continue };
        if startup && preflight && clock.parked {
            // Collect one scan interval to prepare measured geometry
            // and any surveyed terrain the material pass couldn't load.
            // Stock is still bound. Never acknowledge this draw, so the
            // controller must see three subsequent fresh Park frames.
            if time < 0.12 {
                continue;
            }
            startup = false;
            scene.live_camera(false, (0., 0.), 1., true);
            scene.draw(&Frame { layers, ..Frame::live(&live.drive, time) }, &live.drive, ms);
            scene.live_camera(true, (0., 0.), 1., true);
            scene.fps_meter = None;
            clock.spent(ms, now_ms() - ms);
            continue;
        }
        startup = false;
        let detail = clock.budget.detail();
        scene.set_live_detail(detail);
        scene.set_collapse(collapse.step(collapsed, ms));
        scene.settle(&mut settle, ms, driving(&live.drive.log(), time));
        let frame = Frame { layers, ..Frame::live(&live.drive, time) };
        if scene.draw(&frame, &live.drive, ms) {
            // Measure through EGL presentation, excluding packet cadence,
            // deliberate frame pacing, and time blocked on the controller.
            let (w, h) = scene.draw_size();
            let draw_ms = now_ms() - ms;
            let mut reply = [0; 16];
            reply[0] = LiveBudget::TARGET_HZ;
            reply[1..3].copy_from_slice(&(w as u16).to_le_bytes());
            reply[3..5].copy_from_slice(&(h as u16).to_le_bytes());
            reply[5..13].copy_from_slice(&timestamp.to_le_bytes());
            // Tag the actual submission. Gear may have changed by the time
            // the controller reads it. Hidden draws have neither view bit.
            let view = if preflight { 0 } else if clock.parked { 0x40 } else { 0x80 };
            reply[13] = view | detail.lighting as u8;
            reply[14..].copy_from_slice(&((draw_ms * 10.).round() as u16).to_le_bytes());
            clock.native_draw((w, h), ms, draw_ms, measure_draw(preflight, ms, &mut preflight_since));
            out.write_all(&reply).and_then(|_| out.flush()).map_err(|e| e.to_string())?;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::render::{ledger, quality::LiveDetail, renderer::Renderer, Gpu};

    /// A controller with a town for its map and a hillside for its terrain.
    struct Hillside(Vec<(TileKey, Fetched)>);

    impl crate::scenery::TileSource for Hillside {
        fn fetch(&mut self, key: TileKey) {
            use crate::scenery::Source;
            let answer = match key.source {
                Source::OpenFreeMap => Fetched::Ok(include_bytes!("../scenery/testdata/14-8549-5810.pbf").to_vec()),
                Source::Mapterhorn => Fetched::Ok(crate::scenery::elevation::tests::encoded(|x, y| 500. + 0.1 * (x + 512 * (key.tile.x as usize % 8)) as f32 + 6. * (y as f32 / 40.).sin())),
                _ => Fetched::Missing,
            };
            self.0.push((key, answer));
        }
        fn poll(&mut self, done: &mut Vec<(TileKey, Fetched)>) { done.append(&mut self.0); }
    }

    /// The controller hands back to stock after a second without a frame. A
    /// driver may compile a shader only as something is first drawn with it.
    #[test]
    fn the_pane_draws_every_model_before_it_is_ready_and_compiles_nothing_after() {
        let window = x11::Window { xid: 0, width: 740, height: 1100 };
        let scene = Scene::on(Renderer::with_gpu(window, Gpu::dummy(window.width, window.height), None));
        let finish = r#"{"color":0,"metallic":0,"roughness":0.5,"trim":"black"}"#;
        let (mut scene, _) = prepare(scene, "Model3", finish).unwrap();
        rehearse_park(&mut scene, &Window::default());
        let ready = ledger::take();
        assert!(ready.compiled.len() > 40, "{:?}", ready.compiled);
        assert_eq!(scene.renderer().never_drawn(&ready), [""; 0]);
        scene.set_scenery(Box::new(Hillside(vec![])));

        // Half a minute of the demo, in every look the controller can ask for,
        // then up a hill on the map: switching looks starts it over.
        let mut live = Window::default();
        let looks = [LiveLighting::Full, LiveLighting::Compact, LiveLighting::Unshadowed, LiveLighting::Fast].into_iter()
            .flat_map(|lighting| [DisplayMode::Satellite, DisplayMode::Hybrid, DisplayMode::Map].map(|mode| (lighting, mode))).cycle();
        let mut looks = looks.enumerate();
        let (mut next, mut climbed) = (0., false);
        let demo = &include_bytes!("../../../public/examples/zurich.fsdv2")[..];
        let _ = recording::pump(demo, 0, |batch| {
            live.push(&batch.frames).unwrap();
            if live.take_rollover() { scene.reset_history(); }
            let time = live.drive.log().duration;
            if time < next { return true; }
            let steady = time >= 30.;
            next = time + if steady { 0.2 } else { 1.2 };
            let (i, (lighting, mode)) = if steady { (0, (LiveLighting::Full, DisplayMode::Map)) } else { looks.next().unwrap() };
            scene.set_night(i / 12 % 2 == 1);
            scene.set_live_detail(LiveDetail { lighting, scale: 1., replay: false });
            scene.live_camera(i % 7 == 6, (0., 0.), 1., true);
            scene.state = if i % 5 == 4 { 127 } else { 0 };
            let layers = Layers::default().with(Layer::Hills, true).show(mode);
            scene.draw(&Frame { layers, ..Frame::live(&live.drive, time) }, &live.drive, 1000. * time);
            climbed = scene.renderer().lift.grade.reach()[1] > 5.;
            time < 30. || !climbed
        });
        assert!(next > 30. && climbed);
        assert_eq!(ledger::take().compiled, [""; 0]);
    }

    #[test]
    fn overlapping_draws_do_not_lower_live_quality() {
        let mut since = None;
        assert!(!measure_draw(true, 100., &mut since));
        assert!(!measure_draw(true, 1099., &mut since));
        assert!(measure_draw(true, 1100., &mut since)); // slow cold start
        assert!(measure_draw(false, 1200., &mut since));
        for start in [5000., 10000.] {
            assert!(!measure_draw(true, start, &mut since));
            assert!(!measure_draw(true, start + 999., &mut since));
            assert!(measure_draw(false, start + 1000., &mut since));
        }
    }

    #[test]
    fn speed_and_interpolation_cannot_extend_scene_lifetime() {
        let mut log = Log { start_ms: 50_000, ..Log::default() };
        log.speed.push(1.0, 50.0);
        assert_eq!(observed_ms(&log, 1.0), None);
        log.tracks.commit(1.0, ());
        assert_eq!(observed_ms(&log, 0.9), None);
        assert_eq!(observed_ms(&log, 1.2), Some(51_000));
        log.speed.push(1.5, 60.0);
        assert_eq!(observed_ms(&log, 1.5), None);
        log.tracks.commit(1.5, ());
        assert_eq!(observed_ms(&log, 1.5), Some(51_500));
    }

    #[test]
    fn collapse_starts_settled_then_follows_the_pane_animation() {
        let mut c = Collapse::default();
        assert_eq!(c.step(true, 0.), 1.);
        assert_eq!(c.step(true, 16.), 1.);
        let half = c.step(false, 16. + Collapse::MS / 2.);
        assert!((0.4..0.6).contains(&half));
        assert_eq!(c.step(false, 16. + Collapse::MS), 0.);
        assert_eq!(c.step(false, 0.), 0., "a clock step back holds still");
    }

    #[test]
    fn batches_are_bounded_and_complete() {
        let packet = |w: u16, h: u16, n: u32| {
            let mut bytes = Vec::from(w.to_le_bytes());
            bytes.extend(h.to_le_bytes());
            bytes.extend(n.to_le_bytes());
            bytes.push(9);
            bytes.extend((-15_i16).to_le_bytes());
            bytes.extend(20_i16.to_le_bytes());
            bytes.extend(0x8021_u16.to_le_bytes());
            bytes.extend(b"abc");
            bytes
        };
        let batch = Batch::read(&mut packet(740, 1100, 3).as_slice()).unwrap();
        assert_eq!((batch.width, batch.height), (740, 1100));
        assert_eq!(batch.records, b"abc");
        assert_eq!(batch.drag, (-15., 20.));
        assert_eq!(batch.state, 0x8021);
        assert!(batch.night && !batch.preflight);
        let mut warm = packet(740, 1100, 3);
        for flags in [2, 3, 6, 7] {
            warm[8] = flags;
            let batch = Batch::read(&mut warm.as_slice()).unwrap();
            assert!(batch.preflight);
            assert_eq!(batch.night, flags & 1 != 0);
            assert_eq!(batch.parked, flags & 4 != 0);
        }
        let mut invalid = packet(740, 1100, 3);
        invalid[8] = 12;
        let held = Batch::read(&mut invalid.as_slice()).unwrap();
        assert!(held.parked && held.held);
        invalid[8] = 8;
        assert!(Batch::read(&mut invalid.as_slice()).unwrap().held);
        invalid[8] = 24;
        assert!(Batch::read(&mut invalid.as_slice()).is_err());
        invalid[9..13].copy_from_slice(&4096_u32.to_le_bytes());
        let pinch = Batch::read(&mut invalid.as_slice()).unwrap();
        assert_eq!((pinch.zoom, pinch.drag), (0.5, (0., 0.)));
        invalid[8] = 32;
        assert!(Batch::read(&mut invalid.as_slice()).unwrap().reset);
        invalid[8] = 64 | 4;
        let folded = Batch::read(&mut invalid.as_slice()).unwrap();
        assert!(folded.collapsed && folded.parked);
        for flags in [10, 16, 26, 34, 40, 128] {
            invalid[8] = flags;
            assert!(Batch::read(&mut invalid.as_slice()).is_err());
        }
        for (w, h, n) in [(0, 800, 3), (800, 4097, 3), (800, 500, 0), (800, 500, 4), (800, 500, 262145)] {
            assert!(Batch::read(&mut packet(w, h, n).as_slice()).is_err());
        }
    }

    #[test]
    fn tile_answers_interleave_with_batches_and_are_strictly_checked() {
        use crate::scenery::{Source, TileId};
        let key = TileKey { source: Source::OpenFreeMap, tile: TileId { z: 14, x: 8580, y: 5737 } };
        let mut stream = wire::encode_response(key, &Fetched::Ok(vec![1, 2]));
        let mut batch = Vec::from(740_u16.to_le_bytes());
        batch.extend(1100_u16.to_le_bytes());
        batch.extend(1_u32.to_le_bytes());
        batch.extend([0; 7]);
        batch.push(b'x');
        stream.extend(&batch);
        stream.extend(wire::encode_response(key, &Fetched::Missing));
        let mut input = stream.as_slice();
        assert!(matches!(Input::read(&mut input), Ok(Input::Tile(k, Fetched::Ok(b))) if k == key && b == [1, 2]));
        assert!(matches!(Input::read(&mut input), Ok(Input::Batch(b)) if b.records == b"x"));
        assert!(matches!(Input::read(&mut input), Ok(Input::Tile(_, Fetched::Missing))));
        assert!(Input::read(&mut input).is_err());
        // Backgrounds: byte 9, and nothing else but the flag.
        let mut record = [0; 15];
        record[8] = BACKGROUND_FLAG;
        for (byte, mode) in [(0, DisplayMode::Satellite), (1, DisplayMode::Map), (2, DisplayMode::Hybrid)] {
            record[9] = byte;
            assert!(matches!(Input::read(&mut record.as_slice()), Ok(Input::Background(m)) if m == mode));
        }
        for (at, byte) in [(9, 3), (8, BACKGROUND_FLAG | 1), (4, 1), (10, 1), (14, 1)] {
            let mut bad = record;
            bad[at] = byte;
            assert!(Input::read(&mut bad.as_slice()).is_err());
        }
        // A width-0 header that isn't a valid tile answer stops the stream.
        let mut bad = wire::encode_response(key, &Fetched::Failed);
        bad[13] = 1;
        assert!(Input::read(&mut bad.as_slice()).is_err());
    }
}
