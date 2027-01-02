//! The player's 3D scene: the wgpu [`Renderer`] on the "Recorded driving
//! scene" canvas, orbit input, the camera (presets, Director, Roadside,
//! track chase), the recording car, and the content layers
//! (`render/layers`, contract in `render/frame.rs`), driven once per
//! animation frame by the player's loop.
use std::cell::RefCell;
use std::rc::Rc;
#[cfg(target_arch = "wasm32")]
use std::sync::{Arc, Mutex};

#[cfg(target_arch = "wasm32")]
use glam::Vec4Swizzles;
#[cfg(target_arch = "wasm32")]
use web_sys::HtmlCanvasElement;

use super::layers::Layers;
use super::model::Drive;
use super::pacing::FpsMeter;
#[cfg(target_arch = "wasm32")]
use super::{live::Clock, pacing::InFlight, view::overlay::Annotations};
use crate::analysis::obstacles::Bumps;
use crate::analysis::weather::{self, Weather};
use crate::analysis::pose::{with_poses, PoseSample, Poses, Sampling};
use crate::log::model::{Indicator, Log};
#[cfg(target_arch = "wasm32")]
use crate::render::assets;
use crate::render::assets::Asset;
use crate::render::camera::View;
use crate::render::frame::{self, RecordFile, SceneLayer, Status};
#[cfg(target_arch = "wasm32")]
use crate::render::input::{self, CarInput, OrbitInput};
#[cfg(target_arch = "wasm32")]
use crate::render::layers::annotations::frame_overlay;
use crate::render::layers::indicators;
use crate::render::material::Finish;
use crate::render::quality::{LiveDetail, Quality};
use crate::render::renderer::Renderer;
#[cfg(feature = "native")]
use crate::render::touch::Settle;
use crate::render::trace;

#[cfg(all(target_arch = "wasm32", feature = "capture"))]
mod capture;
mod camera;
mod charging;
mod ego;
#[cfg(feature = "native")]
mod offline;
#[cfg(any(test, target_arch = "wasm32"))]
mod rest;
#[cfg(all(test, feature = "native"))]
pub(super) mod rehearsal;

/// The flap over the charge port in `Scene.state`. A cable holds it open.
const PORT: u16 = 1 << 6;

/// What the player asks the scene to draw this animation frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    pub time: f64,
    /// Record count for the layer caches at this playhead.
    pub records: u64,
    pub ego_lamps: Option<Indicator>,
    /// Exterior lights mask chosen in the replay Car panel (`ui/lights.rs`);
    /// None follows `;lights=` or the illustrative default.
    pub lights_override: Option<u8>,
    pub layers: Layers,
    /// Highlighted track (none while controls are hidden).
    pub selection: Option<u32>,
    /// Track the camera follows.
    pub follow: Option<u32>,
    /// Forecast sample to mark on the path (expanded forecast panel).
    pub cursor: Option<usize>,
    /// Playback or streaming moves the scene: Fast mode lowers quality.
    pub moving: bool,
    pub playing: bool,
    pub reduced_motion: bool,
    /// `time` is the newest observation of a rolling live window (the
    /// live views), not a playhead that can seek. Independent of the look:
    /// replay's car mode draws the live look over seekable time.
    pub live_edge: bool,
}

impl Frame {
    pub fn live(drive: &Drive, time: f64) -> Self {
        Self {
            time,
            records: drive.records(),
            ego_lamps: indicators::active_lamps(drive.turn_signal(time), true),
            lights_override: None,
            layers: Default::default(),
            selection: None,
            follow: None,
            cursor: None,
            moving: true,
            playing: true,
            reduced_motion: false,
            live_edge: true,
        }
    }
}

/// The car at the playhead, for the camera and the car's own model.
#[derive(Clone, Copy)]
struct Moment<'a> {
    frame: &'a Frame,
    log: &'a Log,
    poses: Poses<'a>,
    pose: Option<PoseSample>,
    sampling: Sampling,
    raw: bool,
    /// Display clock, ms.
    now: f64,
}

pub struct Scene {
    pub state: u16,
    charging: charging::Charging,
    pub(super) fps_meter: Option<FpsMeter>,
    renderer: Rc<RefCell<Renderer>>,
    #[cfg(target_arch = "wasm32")]
    canvas: HtmlCanvasElement,
    #[cfg(target_arch = "wasm32")]
    in_flight: Arc<Mutex<InFlight>>,
    #[cfg(target_arch = "wasm32")]
    input: Input,
    ego: Rc<RefCell<Option<ego::Ego>>>,
    world: crate::render::layers::world::WorldLayer,
    layers: Vec<Box<dyn SceneLayer>>,
    file: RecordFile,
    /// Eases the light between the Layers panel's choices.
    #[cfg(target_arch = "wasm32")]
    dial: crate::render::daylight::Dial,
    #[cfg(target_arch = "wasm32")]
    opening: Opening,
    #[cfg(target_arch = "wasm32")]
    rest: rest::Rest,
    /// The track the camera chased last frame (re-aims on change).
    chased: Option<u32>,
    junctions: camera::Junctions,
    bumps: Bumps,
    weather: weather::Turn,
    #[cfg(target_arch = "wasm32")]
    forecast: crate::scenery::forecast::Forecast,
    #[cfg(target_arch = "wasm32")]
    annotations: Option<Annotations>,
    /// Layers and selection the annotations were drawn for.
    #[cfg(target_arch = "wasm32")]
    annotated: Option<(Layers, Option<u32>)>,
}

/// Replay presets use orbit input; the car camera uses the car's gestures.
#[cfg(target_arch = "wasm32")]
enum Input {
    Orbit { _input: OrbitInput },
    Car(CarInput),
}

/// The glide into the first view of the road (docs/replay.md § Camera).
#[cfg(target_arch = "wasm32")]
#[derive(Clone, Copy, PartialEq)]
enum Opening {
    /// Until the car has loaded and left the Park studio.
    Waiting,
    /// Since this time, ms.
    Gliding(f64),
    Done,
}
impl Scene {
    /// Takes over `canvas`; `overlay` gets the annotations.
    #[cfg(target_arch = "wasm32")]
    pub async fn new(canvas: HtmlCanvasElement, overlay: HtmlCanvasElement, file: RecordFile) -> Result<Scene, String> {
        let renderer = Renderer::new(canvas.clone(), None).await?;
        Ok(Self::with_renderer(canvas, overlay, file, renderer))
    }

    #[cfg(target_arch = "wasm32")]
    pub async fn webgl(canvas: HtmlCanvasElement, overlay: HtmlCanvasElement, file: RecordFile) -> Result<Scene, String> {
        let gpu = crate::render::Gpu::webgl(&canvas).await?;
        let renderer = Renderer::with_gpu(canvas.clone(), gpu, None);
        Ok(Self::with_renderer(canvas, overlay, file, renderer))
    }

    #[cfg(target_arch = "wasm32")]
    fn with_renderer(canvas: HtmlCanvasElement, overlay: HtmlCanvasElement, file: RecordFile, renderer: Renderer) -> Scene {
        let renderer = Rc::new(RefCell::new(renderer));
        let input = Input::Orbit { _input: input::attach(&canvas, renderer.clone()) };
        Scene {
            renderer,
            canvas,
            in_flight: Default::default(),
            input,
            state: 0,
            charging: Default::default(),
            fps_meter: None,
            ego: Rc::default(),
            world: Default::default(),
            layers: crate::render::layers::all(),
            file,
            dial: Default::default(),
            opening: Opening::Done,
            rest: Default::default(),
            chased: None,
            junctions: Default::default(),
            bumps: Bumps::default(),
            weather: Default::default(),
            forecast: Default::default(),
            annotations: Annotations::new(overlay),
            annotated: None,
        }
    }

    /// Opens the drive with a glide from above. Any camera input ends it.
    #[cfg(target_arch = "wasm32")]
    pub fn glide_in(&mut self) {
        self.opening = Opening::Waiting;
    }

    #[cfg(target_arch = "wasm32")]
    fn step_opening(opening: &mut Opening, r: &mut Renderer, ready: bool, now: f64) {
        const GLIDE_MS: f64 = 2800.;
        let start = match *opening {
            Opening::Waiting if ready => now,
            Opening::Gliding(start) if ready && (r.camera.gliding() || start == now) => start,
            Opening::Gliding(_) => {
                r.camera.glide(1.);
                *opening = Opening::Done;
                return;
            }
            _ => return,
        };
        *opening = Opening::Gliding(start);
        if r.camera.glide(((now - start) / GLIDE_MS) as f32) {
            r.request_redraw();
        }
    }

    /// Let the layers keep what they need before the live window moves on.
    #[cfg(all(target_arch = "wasm32", feature = "capture"))]
    pub fn observe(&mut self, log: &crate::log::Log) {
        for layer in &mut self.layers {
            layer.observe(log, log.duration, true);
        }
    }

    pub fn reset_history(&mut self) {
        for layer in &mut self.layers {
            layer.reset_history();
        }
        self.renderer.borrow_mut().scenery.reset_history();
    }

    #[cfg(feature = "native")]
    pub async fn native(window: crate::render::x11::Window) -> Result<Self, String> {
        let renderer = Renderer::new(window, None).await?;
        eprintln!("{} adapter: {}", renderer.gpu.backend, renderer.gpu.adapter);
        Ok(Self::on(renderer))
    }

    #[cfg(feature = "native")]
    pub(crate) fn on(renderer: Renderer) -> Self {
        Self {
            renderer: Rc::new(RefCell::new(renderer)),
            state: 0,
            charging: Default::default(),
            fps_meter: None,
            ego: Rc::default(),
            world: Default::default(),
            layers: crate::render::layers::all(),
            file: RecordFile::none(),
            chased: None,
            junctions: Default::default(),
            bumps: Bumps::default(),
            weather: Default::default(),
        }
    }

    #[cfg(feature = "native")]
    pub fn renderer(&self) -> std::cell::Ref<'_, Renderer> {
        self.renderer.borrow()
    }

    #[cfg(target_arch = "wasm32")]
    pub fn plan_overlaps_wall(&self) -> bool {
        self.renderer.borrow().plan_check.overlap.is_some()
    }

    /// Fetch scenery tiles through `source` (the controller's pipe).
    #[cfg(feature = "native")]
    pub fn set_scenery(&self, source: Box<dyn crate::scenery::TileSource>) {
        let mut scenery = crate::scenery::Scenery::new(source, crate::scenery::Limits::NATIVE);
        if let Some(path) = std::env::var_os("FSDVIZ_CROSSINGS") {
            let result = std::fs::read(path).map_err(|_| "Cannot read crossing file")
                .and_then(|data| scenery.details.load_marked(&data));
            if let Err(error) = result { eprintln!("FSDVIZ_CROSSINGS: {error}"); }
        }
        self.renderer.borrow_mut().scenery = scenery;
    }

    #[cfg(feature = "native")]
    pub fn warm_materials(&self) {
        self.renderer.borrow_mut().warm_materials();
    }

    pub fn live_camera(&self, parked: bool, drag: (f32, f32), zoom: f32, reset: bool) {
        let mut r = self.renderer.borrow_mut();
        let view = if parked { View::Orbit } else { View::Follow };
        if reset || r.camera.view() != view {
            r.set_view(view);
            let aspect = r.camera.lens().aspect;
            r.camera.frame_live(aspect);
        }
        if zoom != 1. {
            r.orbit(|orbit, _, _| orbit.dolly(zoom));
        } else if drag != (0., 0.) {
            r.orbit(|orbit, _, height| orbit.swing(drag.0, drag.1, height));
        }
    }

    /// The car camera for `state` (`Scene.state`: Park bit 7 picks the
    /// studio Orbit, else Follow). Park and Drive keep separate budgets.
    #[cfg(target_arch = "wasm32")]
    pub fn set_car_state(&mut self, state: u16, clock: &mut Clock) {
        self.state = state;
        let parked = state & 128 != 0;
        clock.set_parked(parked);
        self.live_camera(parked, (0., 0.), 1., false);
    }

    /// Draws in the live look at the clock's detail and, unless the picture
    /// stands `still`, feeds back what it learns. Returns whether it drew.
    #[cfg(target_arch = "wasm32")]
    pub fn draw_live(&mut self, f: &Frame, drive: &Drive, now: f64, clock: &mut Clock, still: bool) -> bool {
        self.set_live_detail(clock.detail(still));
        let drew = self.draw(f, drive, now);
        if drew && !still {
            clock.budget.drawn(self.draw_size());
        }
        if !self.renderer.borrow().telling() {
            clock.skip();
        }
        drew
    }

    /// Whether Park only repeats its picture ([`Renderer::rests`]).
    pub fn rests(&self, now: f64) -> bool {
        self.renderer.borrow().rests(now)
    }

    #[cfg(feature = "native")]
    pub fn telling(&self) -> bool {
        self.renderer.borrow().telling()
    }

    /// Replay's car mode: the live look, car input and the car camera
    /// framed for the current state.
    #[cfg(target_arch = "wasm32")]
    pub fn enter_car(&mut self, clock: &Clock) {
        self.set_live_detail(clock.budget.detail());
        self.set_car_input(true);
        self.live_camera(self.state & 128 != 0, (0., 0.), 1., true);
    }

    /// Back to the replay look with orbit input on preset `view`.
    #[cfg(target_arch = "wasm32")]
    pub fn leave_car(&mut self, view: View) {
        self.set_car_input(false);
        let mut r = self.renderer.borrow_mut();
        r.leave_live();
        r.set_view(view);
    }

    /// Advances the way back after a drag.
    #[cfg(feature = "native")]
    pub fn settle(&self, settle: &mut Settle, now: f64, driving: bool) {
        self.renderer.borrow_mut().settle(settle, now, driving);
    }

    /// Switches the canvas between the car's touch controls (live camera)
    /// and orbit input (replay presets).
    #[cfg(target_arch = "wasm32")]
    pub fn set_car_input(&mut self, car: bool) {
        if car != matches!(self.input, Input::Car(_)) {
            let renderer = self.renderer.clone();
            self.input = if car {
                Input::Car(input::attach_car(&self.canvas, renderer))
            } else {
                Input::Orbit { _input: input::attach(&self.canvas, renderer) }
            };
        }
    }

    /// Per animation frame with car input: advances the way back after a
    /// drag. Returns whether this frame needs drawing (held or on its way).
    #[cfg(target_arch = "wasm32")]
    pub fn step_input(&self, now: f64, driving: bool) -> bool {
        match &self.input {
            Input::Car(car) => car.step(now, driving),
            Input::Orbit { .. } => false,
        }
    }

    pub fn draw_size(&self) -> (u32, u32) {
        self.renderer.borrow().draw_size
    }

    #[cfg(feature = "native")]
    pub fn resize(&self, width: u32, height: u32) {
        self.renderer.borrow_mut().resize(width, height);
    }

    #[cfg(feature = "native")]
    pub fn set_collapse(&self, collapse: f32) {
        self.renderer.borrow_mut().set_collapse(collapse);
    }

    pub fn set_night(&self, night: bool) {
        self.renderer.borrow_mut().night = night;
    }

    pub fn quality(&self) -> Quality {
        self.renderer.borrow().quality()
    }

    pub fn set_live_detail(&self, detail: LiveDetail) {
        self.renderer.borrow_mut().set_live_detail(detail);
    }

    #[cfg(target_arch = "wasm32")]
    pub fn fast(&self) -> bool {
        self.quality() == Quality::Fast
    }

    /// "WebGPU" or "WebGL2" for the Layers panel.
    #[cfg(target_arch = "wasm32")]
    pub fn backend(&self) -> &'static str {
        self.renderer.borrow().gpu.backend
    }

    /// A camera preset, as clicking its button does.
    pub fn set_view(&self, view: View) {
        self.renderer.borrow_mut().set_view(view);
    }

    #[cfg(target_arch = "wasm32")]
    pub fn set_fast(&mut self, fast: bool) {
        let mut r = self.renderer.borrow_mut();
        r.set_quality(if fast { Quality::Fast } else { Quality::Full });
        let view = r.camera.view();
        r.set_view(view);
    }

    /// The scene canvas (clip recording).
    #[cfg(target_arch = "wasm32")]
    pub fn canvas(&self) -> &HtmlCanvasElement {
        &self.canvas
    }

    /// The annotation canvas (clip recording).
    #[cfg(target_arch = "wasm32")]
    pub fn overlay(&self) -> Option<&HtmlCanvasElement> {
        self.annotations.as_ref().map(Annotations::canvas)
    }

    /// Failed assets and detailed-traffic loading across the layers.
    pub fn status(&self) -> Status {
        let mut out = Status::default();
        self.world.status(&mut out);
        for l in &self.layers {
            l.status(&mut out);
        }
        out
    }

    /// Loads the recording car, from a request already on its way if there
    /// is one; resolves once it shows.
    #[cfg(target_arch = "wasm32")]
    pub fn set_model(&self, asset: Asset, early: Option<assets::Request>) -> impl std::future::Future<Output = Result<(), String>> + 'static {
        let (renderer, ego) = (self.renderer.clone(), self.ego.clone());
        async move { ego::load(&renderer, &ego, asset, early, None).await }
    }

    pub async fn set_live_model(&self, model: &str, finish: &str, plate: Vec<u8>) -> Result<(), String> {
        let live = (Finish::parse(finish)?, plate);
        ego::load(&self.renderer, &self.ego, Asset::firmware(model).ok_or("Unknown model")?, None, Some(live)).await
    }

    /// Updates camera, car and layers for `f`, then draws if anything
    /// changed; returns whether it drew.
    pub fn draw(&mut self, f: &Frame, drive: &Drive, now: f64) -> bool {
        self.update(f, drive, now, true)
    }

    /// Run replay pre-roll only for the first model. A change of model
    /// keeps the previous car visible and interactive until its replacement.
    #[cfg(target_arch = "wasm32")]
    pub fn prepare_opening(&mut self, f: &Frame, drive: &Drive, now: f64) -> bool {
        if self.ego.borrow().is_some() { return false; }
        self.update(f, drive, now, false)
    }

    fn update(&mut self, f: &Frame, drive: &Drive, now: f64, present: bool) -> bool {
        let Ok(mut r) = self.renderer.try_borrow_mut() else { return false };
        let _span = trace::span("scene");
        r.set_moving(f.moving);
        // Settle tile fetches and start those the layers asked for last frame.
        let _arrived = r.scenery.pump(now);
        #[cfg(target_arch = "wasm32")]
        if f.playing || f.live_edge || !present || _arrived || r.parked.is_some()
            || f.records != drive.records() || self.ego.borrow().is_none()
            || (f.layers.render_mode().uses_map() && r.scenery.snap().acquiring())
        {
            self.rest.image = None;
        } else if self.rest.wait(now, *f, self.state, crate::scenery::nudge()) && r.idle(now) {
            return false;
        }
        let log = drive.log();
        // What the car showed, unless the viewer asks for later reports.
        let sampling = if f.live_edge {
            Sampling::Live
        } else if f.layers.has(frame::Toggle::Hindsight) {
            Sampling::Hindsight
        } else {
            Sampling::Replay
        };
        let live = sampling != Sampling::Hindsight;
        let raw = f.layers.has(frame::Toggle::SignalsOnly) || f.layers.raw_raster();
        let (poses, pose) = sampling.frame(&log, f.time, raw);
        if live { r.scenery.forget_drive() } else { r.scenery.look_ahead(&log, f.time) }
        if !f.live_edge && f.layers.render_mode().uses_map() {
            let align = !f.playing && (f.layers.has(frame::Toggle::RealBuildings)
                || (f.layers.photos() && log.lanes.packets.sample(f.time).is_some()));
            r.scenery.begin_replay(f.time, now, align);
        }

        // Live Park is chosen by the host. Replay presets use recorded gear.
        let in_park = if f.live_edge { r.camera.view() == View::Orbit } else { log.gear_at(f.time) == crate::log::ape::PARK };
        let connection = log.charger.sample(f.time).copied()
            .filter(|kind| in_park && *kind != crate::log::model::Charger::Disconnected);
        // The Park portrait keeps the local map but leaves traffic to the full view.
        let studio = f.live_edge && r.live.is_some() && r.camera.view() == View::Orbit && !r.camera.exploring()
            && f.follow.is_none() && self.ego.borrow().is_some();
        let tracks = if studio {
            std::borrow::Cow::Borrowed(&[][..])
        } else {
            // Only a resampled local pose gives traffic a playback time.
            // A sparse GPS fix can be much older than the current packet.
            let buffered = pose.as_ref().filter(|_| !raw && matches!(poses, Poses::Local(_)));
            with_poses!(poses, route => crate::analysis::track_motion::display_tracks(
                &log.tracks, route, f.time, buffered, sampling, f.layers.has(frame::Toggle::SignalsOnly)
            ))
        };
        #[cfg(target_arch = "wasm32")]
        {
            let ready = self.ego.borrow().is_some() && r.live.is_some() && f.follow.is_none() && r.camera.view() == View::Follow;
            Self::step_opening(&mut self.opening, &mut r, ready, now);
        }
        // Camera: a chased track, else Director/Roadside per replay time.
        let continuity = (!live).then(|| drive.continuity());
        let target = f.follow.and_then(|id| {
            let bridged = || continuity.as_ref()?.bridged(u16::try_from(id).ok()?, f.time, pose.as_ref()?);
            tracks.iter().find(|o| u32::from(o.id) == id).copied().or_else(bridged)
        });
        let body_z = self.ego.borrow().as_ref().map_or(0., |car| car.rig.body_z());
        let moment = Moment { frame: f, log: &log, poses, pose, sampling, raw, now };
        let view = camera::aim(&mut r, &moment, target.as_ref(), &mut self.chased, &mut self.junctions, body_z);

        let bumps = self.bumps.at(&log.landmarks, poses, f.time, pose.as_ref());
        let placed = self.ego.borrow_mut().as_mut()
            .map(|car| car.place(&mut r, &moment, view, target.is_some(), self.state | if connection.is_some() { PORT } else { 0 }, &bumps)).unwrap_or_default();
        let seconds = if f.reduced_motion { 0. } else if f.live_edge { now * 0.001 } else { f.time };
        self.charging.place(&mut r, connection, placed.port, seconds);

        // What the host told goes before what a service says.
        let told = log.weather.sample(f.time).map(|w| w.weather(0.));
        #[cfg(target_arch = "wasm32")]
        let told = told.or_else(|| {
            let fix = log.route.get(crate::analysis::route::route_index(&log.route, f.time).unwrap_or(0))?;
            (!f.live_edge && f.layers.asks_weather() && log.start_ms > crate::analysis::celestial::CLOCK_SET)
                .then(|| self.forecast.at((fix.lat, fix.lon), log.start_ms as f64 + f.time * 1000., now, crate::scenery::forecast::Forecast::fetch))?
        });
        // Raw signals and the illustrative skies keep their own light.
        let plain = raw || !f.live_edge && f.layers.render_light() == super::layers::Light::Display && f.layers.light() != super::layers::Light::Display;
        let weather = self.weather.toward(if plain { Weather::default() } else { f.layers.outside().posed().or(told).unwrap_or_default() }, now);
        let speed = log.speed.sample(f.time).map_or(0., |kmh| kmh / 3.6) * if log.gear_at(f.time) == crate::log::ape::REVERSE { -1. } else { 1. };
        // Rain that hangs in the air is worse than none.
        let shown = if f.reduced_motion { Weather { rain: 0., snow: 0., ..weather } } else { weather };
        r.set_weather(shown, speed, if f.live_edge { now * 0.001 } else { f.time });
        #[cfg(target_arch = "wasm32")]
        let recorded = {
            use crate::analysis::celestial;
            use crate::render::daylight::Daylight;
            let own = celestial::over(&log.route, log.start_ms, f.time);
            // An unfinished ease draws the next frame by changing the sky.
            self.dial.turn(f.layers.render_light(), own, now).map(|sky| crate::render::renderer::Recorded {
                day: {
                    let mut day = Daylight::new(&sky, celestial::heading(&log.route, f.time).unwrap_or(0.));
                    r.weather().shade_day(&mut day);
                    day
                },
                lamps: {
                    let lights = crate::ui::lights::effective(
                        f.lights_override,
                        log.lights.sample(f.time).copied(),
                        f.layers.has(frame::Toggle::VehicleLights),
                    );
                    let brake = if log.brakes.sample(f.time) == Some(&true) { crate::render::uniforms::Instance::BRAKE } else { 0 };
                    let reverse = if log.gear_at(f.time) == crate::log::ape::REVERSE { crate::render::uniforms::Instance::REVERSE } else { 0 };
                    crate::render::uniforms::Headlamps {
                        front: placed.footprint.map_or(0., |p| p.front as f32),
                        rear: placed.footprint.map_or(0., |p| p.rear as f32),
                        // Also from the driver's seat, where the body is hidden.
                        mask: lights | brake | reverse,
                    }
                },
                time: f.time,
            })
        };
        #[cfg(feature = "native")]
        let recorded = None;
        r.set_recorded(recorded);
        let span = trace::span("garage");
        let garage = !raw && !f.layers.has(frame::Toggle::SignalsOnly) && drive.in_garage(f.time);
        r.scenery.emerge(drive.left_garage(f.time));
        drop(span);
        r.light_park(&log, f.time, garage);

        let parked = pose.as_ref().filter(|_| live && !studio)
            .map_or_else(Default::default, |p| crate::analysis::parking_objects::parked(&log, f.time, p, &tracks, !f.live_edge && !raw));
        let standing = pose.as_ref().filter(|p| !p.gap && f.layers.has(frame::Toggle::Tracks) && !raw && !studio)
            .map(|p| parked.standing(&log, f.time, p, &tracks).collect::<Vec<_>>()).unwrap_or_default();
        let layers = if connection.is_some() { f.layers.with(super::layers::Layer::ParkAssist, false) } else { f.layers };
        #[cfg(feature = "native")]
        let layers = if f.live_edge && !studio && !raw {
            // Decide once before the road allocates its scan mask. Every
            // subsequent layer must agree about which ground is visible.
            offline::layers(layers, r.scenery_detail(), &mut r.scenery, |scenery| {
                let pose = pose.as_ref().filter(|p| !p.gap && p.heading.is_finite())?;
                let geo = scenery.geo(&log.route, poses, Some(pose), f.time)?;
                (geo.presence > 0.).then(|| geo.car())
            })
        } else { layers };
        // Street-level buildings and aerial imagery can cut through a
        // garage below them. Keep the car's own scans and parking paint.
        if r.garage != garage {
            r.garage = garage;
            r.request_redraw();
        }
        let layers = if garage {
            use super::layers::Layer::*;
            layers.with(RealBuildings, false).with(Buildings, false).with(Aerial, false).with(Hills, false)
                .with(Scenery, false).with(Surroundings, false)
        } else { layers };
        let frame = frame::Frame {
            time: f.time,
            log: &log,
            tracks: &tracks,
            poses,
            pose,
            body_z,
            body_size: placed.size,
            footprint: placed.footprint,
            body_lamps: placed.lamps,
            records: f.records,
            layers,
            quality: r.quality(),
            view,
            moving: f.moving,
            playing: f.playing,
            live_edge: live,
            seekable: !f.live_edge,
            parked: &parked,
            standing: &standing,
            traffic_turns: &drive.traffic_turns(),
            bumps: &bumps,
            roadside: &drive.roadside,
            continuity: continuity.as_deref(),
            engaged: log.engaged.index_at(f.time).is_some_and(|i| *log.engaged.value(i) == 1),
            selection: f.selection,
            cursor: f.cursor,
            file: &self.file,
        };
        // The map goes first in both views. Park keeps a soft image of
        // it behind the car without updating traffic or road overlays.
        if r.parked.is_none() {
            r.anchor = pose.map_or([0.; 3], |p| [p.east, p.north, p.heading].map(|v| v as f32));
            r.turn.next_frame(crate::render::now_ms(), (!f.playing && !f.live_edge).then_some(f.time));
            #[cfg(all(test, feature = "native"))]
            r.note_change("camera, car or light");
        }
        {
            let _span = trace::span(self.world.name());
            self.world.update(&mut r, &frame);
            #[cfg(all(test, feature = "native"))]
            r.note_change(self.world.name());
        }
        if r.parked.is_some() {
            // A live host needs every acknowledgement. A paused replay
            // needs only refinements and changes to the car or camera.
            if f.live_edge || f.playing { r.request_redraw(); }
        } else {
            for layer in &mut self.layers {
                let _span = trace::span(layer.name());
                layer.update(&mut r, &frame);
                #[cfg(all(test, feature = "native"))]
                r.note_change(layer.name());
            }
        }
        if self.fps_meter.is_none() {
            r.fps = None;
        }
        // The capture driver will retry this timestamp after the assets
        // arrive. Don't submit a second full frame just to discard it.
        #[cfg(feature = "capture")]
        let present = present && {
            let status = self.status();
            !status.loading_surface && !status.loading_traffic
        };
        if !present {
            // Pre-roll needs the layer history and texture uploads,
            // but no pixels. Flush queued writes to bound staging memory.
            r.prepare(now);
            r.gpu.queue.submit([]);
            return true;
        }
        // Native cadence and the watchdog count real submissions. The
        // first benchmark ticks can share a timestamp, as can parked frames.
        #[cfg(feature = "native")]
        r.submit_unchanged(now);
        let drew = r.tick(now);
        #[cfg(target_arch = "wasm32")]
        if self.rest.image.is_some() {
            // Neither rendering a refinement nor waiting for the next
            // batch of parking scans counts as a quiet frame.
            let pending = || {
                let status = self.status();
                status.loading_surface || status.loading_traffic
            };
            if drew || pending() { self.rest.image = None; }
        }
        // WebGL2 can't tell: wgpu only asks at the next submission.
        #[cfg(target_arch = "wasm32")]
        if drew && !f.live_edge && r.gpu.backend == "WebGPU" {
            let frames = self.in_flight.clone();
            frames.lock().unwrap().submit(crate::render::now_ms());
            r.gpu.queue.on_submitted_work_done(move || frames.lock().unwrap().finish(crate::render::now_ms()));
        }
        if f.live_edge {
            if let Some(meter) = &mut self.fps_meter {
                if let Some(rate) = meter.frame(now, drew) {
                    r.fps = Some(rate.round().min(99.) as u32);
                }
            } else {
                self.fps_meter = Some(FpsMeter::start(now));
            }
        }
        // Annotations follow the drawn frame, or a toggle or selection change.
        #[cfg(target_arch = "wasm32")]
        let key = Some((f.layers, f.selection));
        #[cfg(target_arch = "wasm32")]
        if let Some(a) = self.annotations.as_mut().filter(|_| drew || self.annotated != key) {
            self.annotated = key;
            let _span = trace::span("overlay");
            let mut overlay = if r.parked.is_some() { Default::default() } else { frame_overlay(&frame) };
            overlay.bend(|p| r.lift.grade.at(p));
            a.draw(&overlay, r.camera.view_projection());
        }
        drew
    }

    /// The browser took the GPU away: this scene can't draw again.
    #[cfg(target_arch = "wasm32")]
    pub fn lost(&self) -> bool {
        self.renderer.try_borrow().is_ok_and(|r| r.gpu.lost())
    }

    /// WebGPU frames on their way. Always empty on WebGL2.
    #[cfg(target_arch = "wasm32")]
    pub fn in_flight(&self) -> std::sync::MutexGuard<'_, InFlight> {
        self.in_flight.lock().unwrap()
    }

    /// Whether the GPU held up this frame, as far as the backend can tell.
    #[cfg(target_arch = "wasm32")]
    pub fn behind(&self) -> bool {
        self.backend() != "WebGPU" || self.in_flight().take_behind()
    }

    #[cfg(target_arch = "wasm32")]
    pub fn sample_gpu(&self, now: f64) -> Option<f64> {
        self.renderer.try_borrow_mut().ok()?.timer.as_mut()?.request(now)
    }

    /// Track id under a client position.
    #[cfg(target_arch = "wasm32")]
    pub fn pick(&self, x: f64, y: f64) -> Option<u32> {
        let rect = self.canvas.get_bounding_client_rect();
        if rect.width() <= 0.0 || rect.height() <= 0.0 {
            return None;
        }
        let ndc_x = ((x - rect.left()) / rect.width() * 2.0 - 1.0) as f32;
        let ndc_y = (1.0 - (y - rect.top()) / rect.height() * 2.0) as f32;
        let inverse = self.renderer.borrow().camera.view_projection().inverse();
        let point = |z: f32| {
            let p = inverse * glam::Vec4::new(ndc_x, ndc_y, z, 1.0);
            p.xyz() / p.w
        };
        let (near, far) = (point(0.0), point(1.0));
        let direction = (far - near).normalize_or_zero();
        self.layers
            .iter()
            .filter_map(|l| l.pick(near, direction))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(id, _)| id)
    }
}
