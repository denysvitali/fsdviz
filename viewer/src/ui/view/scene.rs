//! The player's 3D scene: the wgpu [`Renderer`] on the "Recorded driving
//! scene" canvas, orbit input, the camera (presets, Director, Roadside,
//! track chase), the recording car, and the content layers
//! (`render/layers`, contract in `render/frame.rs`), driven once per
//! animation frame by the player's loop.
use std::cell::RefCell;
use std::rc::Rc;
#[cfg(target_arch = "wasm32")]
use std::sync::{Arc, Mutex};

use glam::{Mat4, Vec3};
#[cfg(target_arch = "wasm32")]
use glam::Vec4Swizzles;
#[cfg(target_arch = "wasm32")]
use web_sys::HtmlCanvasElement;

use crate::analysis::obstacles::Bumps;
use crate::analysis::pose::{with_poses, Poses, Sampling};
use crate::analysis::ride::{self, Ride};
use crate::analysis::route::{route_index, Pose};
use crate::log::model::{Indicator, Log};
use crate::render::assets::{self, Asset};
use crate::render::camera::{self, GroundPose, Relative, TrackBox, View};
use crate::render::frame::{self, RecordFile, SceneLayer, Status};
use crate::render::layers::{indicators, traffic, traffic_mesh};
#[cfg(target_arch = "wasm32")]
use crate::render::layers::annotations::frame_overlay;
use crate::render::glb;
#[cfg(target_arch = "wasm32")]
use crate::render::input::{self, CarInput, OrbitInput};
use crate::render::material::{Finish, Role};
use crate::render::model::GpuModel;
use crate::render::quality::{LiveDetail, Quality};
#[cfg(feature = "native")]
use crate::render::touch::Settle;
use crate::render::renderer::{ModelId, Renderer};
use crate::render::trace;
use crate::render::uniforms::Instance;
use crate::render::wheels::{Rig, Travel, JOINTS};
use crate::ui::layers::Layers;
#[cfg(target_arch = "wasm32")]
use crate::ui::live::Clock;

#[cfg(target_arch = "wasm32")]
use super::{overlay::Annotations, player};
#[cfg(target_arch = "wasm32")]
use crate::ui::timeline::InFlight;
use crate::ui::model::Drive;

#[cfg(all(target_arch = "wasm32", feature = "capture"))]
mod capture;

/// What the player asks the scene to draw this animation frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    pub time: f64,
    /// Record count for the layer caches at this playhead.
    pub records: u64,
    pub ego_lamps: Option<Indicator>,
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

/// Once the layers stop drawing, recheck them periodically for late
/// assets. Every input to the paused picture still wakes it immediately.
#[cfg(any(test, target_arch = "wasm32"))]
#[derive(Default)]
struct Rest {
    image: Option<(Frame, u16, crate::scenery::snap::Nudge)>,
    since: f64,
    checked: f64,
}

#[cfg(any(test, target_arch = "wasm32"))]
impl Rest {
    fn wait(&mut self, now: f64, frame: Frame, state: u16, nudge: crate::scenery::snap::Nudge) -> bool {
        let image = Some((frame, state, nudge));
        if self.image != image || now < self.checked {
            self.image = image;
            self.since = now;
        } else if now - self.since >= 250. && now - self.checked < 100. {
            return true;
        }
        self.checked = now;
        false
    }
}

#[test]
fn a_resting_replay_checks_for_assets_and_wakes_on_input() {
    let frame = Frame { playing: false, live_edge: false, ..Frame::live(&Drive::new(), 4.) };
    let nudge = crate::scenery::snap::Nudge::default();
    let mut rest = Rest::default();
    for t in (0..250).step_by(10) {
        assert!(!rest.wait(f64::from(t), frame, 0, nudge));
    }
    assert!(rest.wait(250., frame, 0, nudge));
    assert!(rest.wait(330., frame, 0, nudge));
    assert!(!rest.wait(340., frame, 0, nudge));
    assert!(!rest.wait(350., frame, 1, nudge));
    for next in [
        Frame { time: 4.1, ..frame },
        Frame { records: 2, ..frame },
        Frame { selection: Some(4), ..frame },
        Frame { follow: Some(4), ..frame },
        Frame { cursor: Some(1), ..frame },
        Frame { layers: frame.layers.next_light(), ..frame },
    ] {
        rest.wait(0., frame, 0, nudge);
        rest.wait(300., frame, 0, nudge);
        assert!(rest.wait(310., frame, 0, nudge));
        assert!(!rest.wait(320., next, 0, nudge));
    }
    rest.wait(0., frame, 0, nudge);
    rest.wait(300., frame, 0, nudge);
    assert!(!rest.wait(310., frame, 0, crate::scenery::snap::Nudge { right: 1., ..nudge }));
}

/// camera.rs's view of the log for the Director (director.ts).
struct Director<'a> {
    log: &'a Log,
    poses: Poses<'a>,
}

fn heading_from<P: Pose>(route: &[P], from: f64, t: f64) -> Option<f64> {
    let start = route_index(route, from)?;
    let mut cursor = start;
    let next = route_index(route, t)?;
    while cursor < next && !route[cursor + 1].gap() {
        cursor += 1;
    }
    let fix = &route[cursor];
    (cursor == next && t - fix.time() < 0.5 && fix.heading().is_finite()).then(|| fix.heading())
}

impl camera::Drive for Director<'_> {
    fn duration(&self) -> f64 {
        self.log.duration
    }
    fn speed(&self, t: f64) -> Option<f64> {
        self.log.speed.sample(t).map(|&v| f64::from(v))
    }
    fn heading(&self, from: f64, t: f64) -> Option<f64> {
        with_poses!(self.poses, p => heading_from(p, from, t))
    }
}

fn ground(p: &impl Pose) -> GroundPose {
    GroundPose { east: p.east(), north: p.north(), heading: p.heading() }
}

/// The Roadside camera's anchor pose for `pose` at index `index`.
fn roadside_anchor<P: Pose>(route: &[P], index: usize) -> GroundPose {
    let i = camera::roadside_anchor(|i| route[i].meters(), |i| route[i].gap(), index);
    ground(&route[i])
}

pub struct Scene {
    pub state: u16,
    pub(super) fps_meter: Option<crate::ui::timeline::FpsMeter>,
    renderer: Rc<RefCell<Renderer>>,
    #[cfg(target_arch = "wasm32")]
    canvas: HtmlCanvasElement,
    #[cfg(target_arch = "wasm32")]
    in_flight: Arc<Mutex<InFlight>>,
    #[cfg(target_arch = "wasm32")]
    input: Input,
    ego: Rc<RefCell<Option<Ego>>>,
    layers: Vec<Box<dyn SceneLayer>>,
    file: RecordFile,
    /// Eases the light between the Layers panel's choices.
    #[cfg(target_arch = "wasm32")]
    dial: crate::render::daylight::Dial,
    #[cfg(target_arch = "wasm32")]
    opening: Opening,
    #[cfg(target_arch = "wasm32")]
    rest: Rest,
    /// The track the camera chased last frame (re-aims on change).
    chased: Option<u32>,
    bumps: Bumps,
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

struct Ego {
    body: ModelId,
    /// What darkens the road under it: a patch per tyre if the model brings
    /// the shade of its body, else one for all of it, around this point.
    contacts: ModelId,
    middle: Option<Vec3>,
    rig: Rig,
    travel: Travel,
}

/// The model, its rig and its lamp layout.
async fn parse(asset: Asset, bytes: &[u8]) -> Result<(glb::ModelData<'_>, Rig, Option<(bool, bool)>), String> {
    #[cfg(target_arch = "wasm32")]
    if asset == Asset::Custom {
        let (data, rig) = glb::parse_custom(bytes, crate::render::garage::flipped().await)?;
        let lamps = indicators::detect(&data);
        return Ok((data, rig, lamps));
    }
    let mut rig = Rig::default();
    let data = glb::parse_with_rig(bytes, true, Some(&mut rig))?;
    Ok((data, rig, Some(asset.layout())))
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
        let renderer = Renderer::with_gpu(canvas.clone(), gpu, Some(Quality::Fast));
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
            fps_meter: None,
            ego: Rc::default(),
            layers: crate::render::layers::all(),
            file,
            dial: Default::default(),
            opening: Opening::Done,
            rest: Rest::default(),
            chased: None,
            bumps: Bumps::default(),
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
    #[cfg(feature = "capture")]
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
            fps_meter: None,
            ego: Rc::default(),
            layers: crate::render::layers::all(),
            file: RecordFile::none(),
            chased: None,
            bumps: Bumps::default(),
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
        self.renderer.borrow_mut().scenery = crate::scenery::Scenery::new(source, crate::scenery::Limits::NATIVE);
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

    /// Draws in the live look at the clock's detail and feeds back the
    /// drawn size. Returns whether it drew.
    #[cfg(target_arch = "wasm32")]
    pub fn draw_live(&mut self, f: &Frame, drive: &Drive, now: f64, clock: &mut Clock) -> bool {
        self.set_live_detail(clock.budget.detail());
        let drew = self.draw(f, drive, now);
        if drew {
            clock.budget.drawn(self.draw_size());
        }
        drew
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
        for l in &self.layers {
            l.status(&mut out);
        }
        out
    }

    /// Loads the recording car, from a request already on its way if there
    /// is one; resolves once it shows.
    #[cfg(target_arch = "wasm32")]
    pub fn set_model(&self, asset: Asset, early: Option<assets::Request>) -> impl std::future::Future<Output = Result<(), String>> + 'static {
        self.load_model(Some(asset), early, None)
    }

    pub async fn set_live_model(&self, model: &str, finish: &str, plate: Vec<u8>) -> Result<(), String> {
        self.load_model(Asset::firmware(model), None, Some((Finish::parse(finish)?, plate))).await
    }

    fn load_model(&self, asset: Option<Asset>, early: Option<assets::Request>, live: Option<(Finish, Vec<u8>)>) -> impl std::future::Future<Output = Result<(), String>> + 'static {
        let (renderer, ego) = (self.renderer.clone(), self.ego.clone());
        async move {
            let asset = asset.ok_or("Unknown model")?;
            let up = renderer.borrow().uploader();
            let bytes = match early {
                Some(request) => request.bytes().await?,
                None => assets::load(asset).await?,
            };
            let (mut data, mut rig, lamps) = parse(asset, &bytes).await.map_err(|e| format!("{}: {e}", asset.name()))?;
            if let Some((finish, plate)) = &live {
                finish.apply(&mut data.materials);
                if !plate.is_empty() {
                    let (model_y, refresh) = asset.layout();
                    data.rear_plate(plate, model_y, refresh);
                    rig.parts.push(crate::render::wheels::HATCH);
                }
            }
            if let Some(layout) = lamps {
                indicators::configure(&mut data, layout);
            }
            let shaded = data.materials.iter().any(|m| m.role == Role::Ground);
            let middle = (!shaded && rig.mounted()).then(|| Vec3::new(0., 0.016, (data.min.z + data.max.z) * 0.5));
            let ground = match middle {
                Some(middle) => {
                    let (width, axles) = rig.stance();
                    traffic::underbody(&up, Vec3::new(width, 0., data.max.z - data.min.z), &axles.map(|z| z - middle.z))
                }
                None => traffic_mesh::contact_shadow(&up, 0.86),
            };
            let model = GpuModel::upload(&up, data, (JOINTS, &rig.parts)).await?;
            drop(bytes);
            let mut r = renderer.borrow_mut();
            let mut ego = ego.borrow_mut();
            let (id, contacts) = match ego.as_ref() {
                Some(old) => {
                    r.replace_model(old.body, model);
                    r.replace_model(old.contacts, ground);
                    (old.body, old.contacts)
                }
                None => (r.add_model(model), r.add_model(ground)),
            };
            let base = Instance::new(Mat4::from_translation(Vec3::new(0., 0.012, rig.body_z()))).of_joints(JOINTS);
            r.model_mut(id).set_instances(&[base; JOINTS]);
            r.cache_ego(id);
            *ego = Some(Ego { body: id, contacts, middle, rig, travel: Travel::default() });
            Ok(())
        }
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
        // Native cadence and the watchdog count real submissions. The
        // first benchmark ticks can share a timestamp, as can parked frames.
        #[cfg(feature = "native")]
        r.request_redraw();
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
        let index = with_poses!(poses, p => route_index(p, f.time));

        // The Park studio draws only the ego model and contact patches.
        let studio = f.live_edge && r.live.is_some() && r.camera.view() == View::Orbit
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
        if self.chased.is_some() && target.is_none() {
            let view = r.camera.view();
            if r.live.is_some() {
                r.reset_live();
            } else {
                r.set_view(view);
            }
        }
        let view = r.camera.view();
        let body_z = self.ego.borrow().as_ref().map_or(0., |car| car.rig.body_z());
        r.camera.set_center_z(if target.is_some() { 0. } else { body_z });
        let moved = match target {
            Some(o) => {
                let changed = self.chased != Some(u32::from(o.id));
                let shot = camera::chase(&TrackBox { x: o.x, y: o.y, yaw: o.yaw, length: o.length, height: o.height });
                if changed {
                    r.camera.aim(f64::NAN, |_| Some(shot));
                }
                r.camera.aim(f.time, |_| Some(shot))
            }
            None if view == View::Director => {
                r.camera.aim(f.time, |lens| Some(camera::director(&Director { log: &log, poses }, f.time, lens.aspect)))
            }
            None if view == View::Roadside => r.camera.aim(f.time, |lens| {
                let (pose, index) = (pose?, index?);
                let anchor = with_poses!(poses, p => roadside_anchor(p, index));
                anchor.heading.is_finite().then(|| {
                    let mut rel = Relative::between(ground(&pose), anchor);
                    // Pan towards the body without moving the roadside site.
                    rel.dz -= body_z;
                    camera::roadside(rel, lens.aspect)
                })
            }),
            None => false,
        };
        let park = if r.live.is_some() && target.is_none() && f.layers.has(frame::Toggle::ParkAssist) {
            crate::analysis::clearance::park_view(&log, f.time)
        } else {
            Default::default()
        };
        let moved = r.camera.frame_park(park) || moved;
        let lean = if view == View::Follow && target.is_none() {
            let ahead = if f.reduced_motion { 0. } else { ride::lean(&log, f.time) * (1. - park.lift) };
            match (poses, pose) {
                (Poses::Local(route), Some(p)) if !raw => ahead + ride::damping(route, p, sampling, f.time),
                _ => ahead,
            }
        } else { 0. };
        let moved = r.camera.lean(lean) || moved;
        let moved = r.camera.catch_up(now) || moved;
        let heading = pose.filter(|p| !f.live_edge && !p.gap && target.is_none()
            && matches!(view, View::Follow | View::Wide | View::Overhead | View::Orbit)).map(|p| p.heading);
        let map_rotation = if heading.is_some() && f.layers.render_mode().uses_map() {
            r.scenery.geo(&log.route, poses, pose.as_ref(), f.time)
                .filter(|geo| geo.quality > 0.5).map(|geo| geo.map_rotation())
        } else { None };
        let moved = r.camera.overview(f.time, heading, map_rotation) || moved;
        self.chased = target.map(|o| u32::from(o.id));
        if moved {
            r.request_redraw();
        }

        let bumps = self.bumps.at(&log.landmarks, poses, f.time, pose.as_ref());
        // The driver's seat sees the road, not the bonnet (scene.ts).
        let mut body_size = None;
        let mut footprint = None;
        let mut body_lamps = [0; 4];
        if let Some(Ego { body, contacts, middle, rig, travel }) = self.ego.borrow_mut().as_mut() {
            let (id, contacts) = (*body, *contacts);
            let visible = view != View::Driver || target.is_some();
            for model in [id, contacts] {
                if r.model(model).visible != visible {
                    r.model_mut(model).visible = visible;
                }
            }
            let (lo, hi) = (r.model(id).min, r.model(id).max);
            footprint = Some(crate::analysis::clearance::Footprint::from_bounds(
                f64::from(body_z + lo.z),
                f64::from(body_z + hi.z),
                f64::from(lo.x.abs().max(hi.x.abs())),
                f64::from(rig.wheelbase()),
            ));
            let motion = log.motion.sample(f.time);
            let placement = Mat4::from_translation(Vec3::Z * body_z);
            let base = placement * Mat4::from_translation(Vec3::Y * 0.012);
            if visible {
                body_size = Some(r.model(id).max - r.model(id).min);
                let lit = indicators::sides(f.ego_lamps);
                let lights = f.layers.has(frame::Toggle::VehicleLights);
                let meters = travel.meters(rig, &log, f.time, pose.as_ref());
                let steering = motion.map_or(0.0, |m| m.steering);
                let mut joints = rig.transforms(meters, steering);
                let patches = rig.contacts(&joints);
                rig.articulate(&mut joints, self.state, now);
                // On a page. The driver of the car feels it already.
                if cfg!(target_arch = "wasm32") && r.live.is_some_and(|_| view != View::Orbit) || r.live.is_none() {
                    rig.ride(&mut joints, &Ride::at(&log, f.time, rig.wheelbase(), &bumps));
                }
                r.parked = (r.live.is_some() && view == View::Orbit).then_some([id, contacts]);
                let patches: Vec<Instance> = match *middle {
                    // Flat: the traffic layer throws its shadow where the sun pass doesn't.
                    Some(at) => vec![Instance::new(placement * Mat4::from_translation(at) * Mat4::from_scale(Vec3::new(1., 0., 1.)))],
                    None => patches.into_iter().flatten().map(|p| Instance::new(placement * p)).collect(),
                };
                traffic_mesh::set_instances(&mut r, contacts, &patches);
                let braking = log.brakes.sample(f.time) == Some(&true);
                let reversing = log.gear_at(f.time) == crate::log::ape::REVERSE;
                let body = joints.map(|m| Instance::new(base * m).of_joints(JOINTS).with_lamps(lit, lights, braking).with_reverse(reversing));
                body_lamps = body[0].lamps;
                traffic_mesh::set_instances(&mut r, id, &body);
            }
        }

        #[cfg(target_arch = "wasm32")]
        let recorded = {
            use crate::analysis::celestial;
            use crate::render::daylight::Daylight;
            let own = celestial::over(&log.route, log.start_ms, f.time);
            // An unfinished ease draws the next frame by changing the sky.
            self.dial.turn(f.layers.render_light(), own, now).map(|sky| crate::render::renderer::Recorded {
                day: Daylight::new(&sky, celestial::heading(&log.route, f.time).unwrap_or(0.)),
                lamps: crate::render::uniforms::Headlamps {
                    front: footprint.map_or(0., |p| p.front as f32),
                    rear: footprint.map_or(0., |p| p.rear as f32),
                    // Also from the driver's seat, where the body is hidden.
                    running: f.layers.has(frame::Toggle::VehicleLights),
                    braking: log.brakes.sample(f.time) == Some(&true),
                },
                time: f.time,
            })
        };
        #[cfg(feature = "native")]
        let recorded = None;
        r.set_recorded(recorded);

        let parked = pose.as_ref().filter(|_| live && !studio)
            .map_or_else(Default::default, |p| crate::analysis::parking_objects::parked(&log, f.time, p, &tracks, !f.live_edge && !raw));
        let standing = pose.as_ref().filter(|p| !p.gap && f.layers.has(frame::Toggle::Tracks) && !raw && !studio)
            .map(|p| parked.standing(&log, f.time, p, &tracks).collect::<Vec<_>>()).unwrap_or_default();
        let frame = frame::Frame {
            time: f.time,
            log: &log,
            tracks: &tracks,
            poses,
            pose,
            body_z,
            body_size,
            footprint,
            body_lamps,
            records: f.records,
            layers: f.layers,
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
        if r.parked.is_some() {
            // A live host needs every acknowledgement. A paused replay
            // needs only refinements and changes to the car or camera.
            if f.live_edge || f.playing { r.request_redraw(); }
        } else {
            r.anchor = pose.map_or([0.; 3], |p| [p.east, p.north, p.heading].map(|v| v as f32));
            r.turn.next_frame(crate::render::now_ms(), (!f.playing && !f.live_edge).then_some(f.time));
            for layer in &mut self.layers {
                let _span = trace::span(layer.name());
                layer.update(&mut r, &frame);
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
            frames.lock().unwrap().submit(player::now());
            r.gpu.queue.on_submitted_work_done(move || frames.lock().unwrap().finish(player::now()));
        }
        if f.live_edge {
            if let Some(meter) = &mut self.fps_meter {
                if let Some(rate) = meter.frame(now, drew) {
                    r.fps = Some(rate.round().min(99.) as u32);
                }
            } else {
                self.fps_meter = Some(crate::ui::timeline::FpsMeter::start(now));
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
