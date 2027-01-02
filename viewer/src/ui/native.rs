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
use crate::render::{camera::View, quality::{LiveBudget, LiveLighting}, touch::Settle, trace, x11};
use crate::scenery::{wire, Google};
use input::{batches, QUEUE};
use std::{
    io::{self, Write},
    sync::mpsc::RecvTimeoutError,
    time::{Duration, Instant},
};

mod benchmark;
mod health;
mod heat;
mod input;
pub(super) mod recording;
mod stall;
pub use benchmark::benchmark;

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

// Bound work per tick so a busy socket cannot starve drawing.
const DRAIN_BYTES: usize = 1 << 20;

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
    let clock = Clock::native(scene.quality());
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
    // Warm the charger before the pane is visible: its bays as seen from
    // afar, then the studio with the current in the cable.
    let mut log = Log::default();
    log.charger.push(0., crate::log::Charger::SuperchargerRow { left: 0, right: 1 });
    let plugged = super::model::Drive::from_log(log);
    for zoom in [2., 1.] {
        scene.live_camera(true, (0., 0.), 1., true);
        scene.live_camera(true, (0., 0.), zoom, false);
        scene.draw(&Frame::live(&plugged, 0.), &plugged, 0.);
    }
    scene.draw(&Frame::live(&live.drive, 0.), &live.drive, 360.);
}

/// The tiles that the controller fetches besides the free map and photos.
pub struct Served {
    /// Google's routing: the controller holds the key.
    pub google: Google,
    pub terrain: bool,
}

/// `scenery`: the controller answers tile requests. Without it only
/// preinstalled street regions can supply a map.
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
    let mut heat = heat::Heat::watch();
    let pulse = stall::Pulse::watch();
    loop {
        let wait = if clock.pending() { Duration::from_secs_f64(clock.wait_ms(now_ms()) / 1000.) } else { Duration::from_secs(1) };
        // Consume input even when the GPU takes longer than a display
        // interval. Otherwise every slow frame delays reads and
        // eventually shows stale data.
        pulse.beat(false);
        let mut bytes = 0;
        let mut decode = Duration::ZERO;
        for i in 0..2 * QUEUE {
            let batch = match rx.recv_timeout(if i == 0 { wait } else { Duration::ZERO }) {
                Ok(batch) => batch,
                Err(RecvTimeoutError::Disconnected) => return Err("Live input closed".into()),
                Err(RecvTimeoutError::Timeout) => break,
            };
            if i == 0 { pulse.beat(true); }
            scene.resize(batch.width.into(), batch.height.into());
            scene.set_night(batch.night);
            collapsed = batch.collapsed;
            // Without a controller tile service the scene selects the map
            // only inside successfully decoded local coverage.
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
            let span = trace::span("decode");
            let pushed = live.push(&batch.records)?;
            drop(span);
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
        // Waiting can end without input as well, and then it draws.
        if bytes == 0 { pulse.beat(true); }
        let rolled = live.take_rollover();
        if rolled {
            let _span = trace::span("rollover");
            scene.reset_history();
        }
        health.tick(bytes, decode.as_secs_f64() * 1000., rolled);
        if let Some(record) = health.take(&scene, &live, heat.celsius()) {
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
        let still = scene.rests(ms);
        if !clock.parked { clock.budget.hold(heat.steps(ms)); }
        let detail = clock.detail(still);
        scene.set_live_detail(detail);
        scene.set_collapse(collapse.step(collapsed, ms));
        scene.settle(&mut settle, ms, driving(&live.drive.log(), time));
        let frame = Frame { layers, ..Frame::live(&live.drive, time) };
        if scene.draw(&frame, &live.drive, ms) {
            // Measure through EGL presentation, excluding packet cadence,
            // deliberate frame pacing, and time blocked on the controller.
            let (w, h) = scene.draw_size();
            let draw_ms = now_ms() - ms;
            if !preflight { health.submitted(&scene, draw_ms, detail); }
            trace::end_frame();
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
            let measured = measure_draw(preflight, ms, &mut preflight_since) && !still && scene.telling();
            clock.native_draw((w, h), ms, draw_ms, measured);
            out.write_all(&reply).and_then(|_| out.flush()).map_err(|e| e.to_string())?;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::render::{ledger, quality::LiveDetail, renderer::Renderer, Gpu};
    use crate::ui::scene::rehearsal::Town;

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
        assert!(scene.renderer().body_drawn(), "the cached body compiles mid-drive");
        scene.set_scenery(Box::new(Town::default()));

        // The charger joins the car in the studio, where only the current
        // moves. Pinching out puts both in the bays of the site.
        let mut log = Log::default();
        log.charger.push(0., crate::log::Charger::SuperchargerRow { left: 1, right: 5 });
        log.charger.push(0.5, crate::log::Charger::Supercharger);
        log.charger.push(1., crate::log::Charger::Wall);
        log.charger.push(2., crate::log::Charger::Disconnected);
        log.lights.push(0., crate::ui::lights::DEFAULT | crate::ui::lights::FRONT_FOG | crate::ui::lights::REAR_FOG);
        log.lights.push(1., crate::ui::lights::HIGH_BEAM);
        log.lights.push(2., 0);
        let drive = super::super::model::Drive::from_log(log);
        let draw = |scene: &mut Scene, time, now| {
            scene.draw(&Frame::live(&drive, time), &drive, now);
            let r = scene.renderer();
            assert_eq!(r.parked.is_none(), r.camera.exploring());
            assert_eq!(r.plugged().is_some(), time < 2.);
            assert_eq!(r.charging_bays.is_some(), r.camera.exploring() && time < 1.);
            let shown: Vec<_> = r.shown().map(<[_]>::to_vec).collect();
            (shown, r.plugged().map_or(0., |p| p.phase), r.charging_bays.map_or(0., |[lo, hi]| hi.x - lo.x))
        };
        draw(&mut scene, 0., 400.);
        // The flap has opened by then.
        let [first, second] = [800., 900.].map(|now| draw(&mut scene, 0., now));
        assert!(first.0 == second.0 && first.1 != second.1);
        for (time, now) in [(0.5, 950.), (1., 1000.), (2., 1400.)] { draw(&mut scene, time, now); }
        scene.live_camera(true, (0., 0.), 2., false);
        let [row, single] = [0., 0.5].map(|time| draw(&mut scene, time, 1500.).2);
        assert!(single > 2. && (row - 7. * single).abs() < 0.001);
        for time in [1., 2.] { draw(&mut scene, time, 1600.); }
        scene.live_camera(true, (0., 0.), 1., true);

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
}
