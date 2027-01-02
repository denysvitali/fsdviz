//! The frame: sun shadow pass (Full), opaque models, sky, then blended
//! materials back to front, into a multisampled (Full) or direct (Fast)
//! sRGB target. Draws only when something changed (`request_redraw`).
use crate::analysis::weather::Weather;
use crate::render::camera::{CameraRig, Frustum, Lens, Orbit, View};
use crate::render::gpu::{linear, Gpu, OnDemand, DEPTH};
use crate::render::light::Lighting;
use crate::render::material::Alpha;
use crate::render::model::{Bound, GpuModel, Resources, Uploader};
use crate::render::quality::{Budget, FrameBudget, LiveDetail, Quality, SceneryDetail, BROWSER_DETAIL};
use crate::render::touch::Settle;
use crate::render::turn::Turn;
use crate::render::daylight::Daylight;
use crate::render::layers::glow::Emitter;
use crate::render::layers::buildings_fit::Driven;
use crate::render::layers::hillside::Hillside;
use crate::render::layers::laid::course::{Course, Seen};
use crate::render::lift::Lift;
use crate::render::noise::Noise;
use crate::render::shader;
use crate::render::street_light::StreetLight;
use crate::render::uniforms::{FrameUniform, Headlamps};
use crate::ui::layers::DisplayMode;
use std::cell::RefCell;
use std::rc::Rc;
#[cfg(target_arch = "wasm32")]
use web_sys::HtmlCanvasElement as Canvas;
#[cfg(feature = "native")]
use super::x11::Window as Canvas;

mod body;
mod draw;
mod parking;
mod pipelines;
#[cfg(target_arch = "wasm32")]
mod post;
mod studio;
mod targets;

pub use pipelines::shadow_depth;
use draw::{BlendDraw, ShadowView};
use pipelines::{Kind, Pipelines};
use targets::{shadow_map, Targets};

/// Index of a model in the renderer (stable until replaced).
pub type ModelId = usize;

/// Custom drawing with its own pipelines, for scene layers that are more
/// than instanced models (render/layers/env*: sky, terrain, buildings).
/// The renderer calls it inside its passes with group 0 bound: the frame uniform,
/// shadow map and sampler (`Resources::frame_layout`), or in the shadow
/// pass the uniform alone (`Resources::uniform_layout`). Layers set their
/// pipeline and group 1 and up themselves. They must leave group 0 alone:
/// nothing restores it, as binding it again costs 16 WebGL calls.
pub trait Painter {
    /// Select geometry against the final camera and sun for this frame.
    fn cull(&mut self, _frame: &FrameUniform) {}
    /// Exercise pipelines that need an observation before they draw.
    /// Called only inside the discarded native material pass.
    #[cfg(feature = "native")]
    fn warm(&mut self, _pass: &mut wgpu::RenderPass<'_>) {}
    /// The same for the pipelines of `shadow`, in a sun pass.
    #[cfg(feature = "native")]
    fn warm_shadow(&mut self, _pass: &mut wgpu::RenderPass<'_>) {}
    /// Geometry outside the model list needs its own shadow draw.
    fn casts_shadow(&self) -> bool { false }
    /// It draws what the map has as well: ground, streets, houses, trees. It
    /// rests while that is the world (render/world.rs).
    fn scenery(&self) -> bool { false }
    /// Depth from the sun (Full only).
    fn shadow(&self, _pass: &mut wgpu::RenderPass<'_>) {}
    /// Opaque geometry, after the models'.
    fn opaque(&self, _pass: &mut wgpu::RenderPass<'_>) {}
    /// The background at the far plane, after opaque geometry; true
    /// replaces the built-in gradient sky.
    fn sky(&self, _pass: &mut wgpu::RenderPass<'_>) -> bool {
        false
    }
    /// Ground decals without depth (aerial imagery), after the sky and
    /// before every painter's `blend`.
    fn ground(&self, _pass: &mut wgpu::RenderPass<'_>) {}
    /// Blended geometry after the sky, before the models' glass.
    fn blend(&self, _pass: &mut wgpu::RenderPass<'_>) {}
    /// Interface over the finished scene, after the models' glass.
    fn overlay(&self, _pass: &mut wgpu::RenderPass<'_>) {}
}

/// Painters are shared: the scene layer that updates one keeps a handle.
pub type PainterRef = Rc<RefCell<dyn Painter>>;

/// What a painter's pipelines must match.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Target {
    pub format: wgpu::TextureFormat,
    pub samples: u32,
    /// Compiled for recorded light, or without it (scene.wgsl).
    pub recorded: bool,
}

/// The light of a replayed moment (ui/scene.rs sets it every frame).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Recorded {
    pub day: Daylight,
    pub lamps: Headlamps,
    pub time: f64,
}

/// What the road layer shares in replay.
pub struct Pavement {
    pub asphalt: wgpu::TextureView,
    pub turf: wgpu::TextureView,
    /// Distance to the outline of the lanes the car has seen
    /// (street_map/seen.rs) and its texels, or a recording's whole road.
    pub lanes: wgpu::TextureView,
    pub outline: Option<Rc<Vec<u8>>>,
    pub course: Option<Rc<Course>>,
    /// Scene to that texture, zero while it holds something else.
    pub placement: [f32; 4],
}

impl Pavement {
    /// The road a recording laid. It holds still on the ground.
    pub fn laid(&self) -> Option<Seen<'_>> {
        Some(Seen { course: self.course.as_ref()?, placement: self.placement })
    }
}

/// The charger at the parked car's port. The studio draws it once, with the
/// car, and only the current in its cable in every frame.
pub struct Plugged {
    pub models: Vec<ModelId>,
    /// Never drawn itself. The current glows wherever it would show.
    pub cable: ModelId,
    /// The corners of a box around the cable.
    pub reach: [glam::Vec3; 2],
    /// How far the current has run, 0..1.
    pub phase: f32,
}

impl Plugged {
    fn shows(&self, id: ModelId) -> bool {
        self.cable == id || self.models.contains(&id)
    }
}

pub struct Renderer {
    pub gpu: Gpu,
    canvas: Canvas,
    pub(crate) fps: Option<u32>,
    #[cfg(target_arch = "wasm32")]
    pub(crate) timer: Option<super::timer::Timer>,
    /// How far QtCar's pane has collapsed (0 full width … 1 collapsed).
    collapse: f32,
    // On X11 the surface stays at the size QtCar owns. Render only the
    // budgeted pixels and upscale on the GPU when the two sizes differ.
    pub(crate) draw_size: (u32, u32),
    #[cfg(feature = "native")]
    scaler: wgpu::util::TextureBlitter,
    body: Option<body::Body>,
    /// The recording car, cached as `body` while the live look is on.
    ego: Option<ModelId>,
    res: Rc<Resources>,
    shader: wgpu::ShaderModule,
    quality: Quality,
    budget: Budget,
    pipelines: Pipelines,
    frame_buffer: wgpu::Buffer,
    frame_group: wgpu::BindGroup,
    /// Group 0 for the shadow pass (uniform only).
    shadow_group: wgpu::BindGroup,
    shadow_view: wgpu::TextureView,
    noise: Noise,
    shadow_at: Option<ShadowView>,
    targets: Option<Targets>,
    pub camera: CameraRig,
    pub lighting: Lighting,
    models: Vec<GpuModel>,
    blended: Vec<BlendDraw>,
    painters: Vec<PainterRef>,
    dirty: bool,
    /// Last canvas CSS size and device pixel ratio.
    css: (f64, f64, f64),
    /// Fast playback lowers resolution further, and again on slow frames.
    moving: bool,
    slow_frames: FrameBudget,
    pub live: Option<LiveDetail>,
    pub night: bool,
    /// None keeps the display light of the live views.
    pub recorded: Option<Recorded>,
    weather: Weather,
    /// Of [`FrameUniform::fall`]: how fast we drive into it, and seconds.
    falling: [f32; 2],
    /// Lamps lit this frame, gathered by the layers (layers/glow.rs).
    pub emitters: Vec<Emitter>,
    /// Set each frame by the lamp layer, dark without it.
    pub street_light: StreetLight,
    /// Where a recording's car passes. The buildings keep it current.
    pub driven: Driven,
    /// The ground beside the road, and its texture. Flat without its layer.
    pub hillside: Hillside,
    pub lift: Lift,
    /// Points along the measured walls and rails (scene x, z). Mapped
    /// barriers give way to them.
    pub rails: Vec<glam::Vec2>,
    /// On replay compare the rendered plan with the estimated wall panels.
    pub(crate) plan_check: crate::render::layers::ribbon::PlanCheck,
    /// Pavement occupied by the charging row in the local XZ plane.
    pub charging_bays: Option<[glam::Vec2; 2]>,
    /// The measured guard rails, for the greenery layer to draw, and what may
    /// be a hedge.
    pub roadside: crate::render::layers::greenery::hedges::Strips,
    pub planting: Vec<crate::render::layers::greenery::planting::Piece>,
    /// Only an explicitly marked replay overview can supply a driven path.
    #[cfg(feature = "capture")]
    pub driven_path: Option<Vec<crate::analysis::forecast::ForecastPoint>>,
    /// The remembered roadside for the live ground: the last state and the
    /// one taking over.
    pub kerbs: [Option<crate::render::layers::barriers::verge::Placement>; 2],
    /// From the buildings layer: what stands around the car.
    pub built: crate::render::layers::barriers::Built,
    /// From the road layer, for the map's streets.
    pub pavement: Option<Pavement>,
    #[cfg(target_arch = "wasm32")]
    post: Option<post::Post>,
    pub parked: Option<[ModelId; 2]>,
    plugged: Option<Plugged>,
    samples: studio::Samples,
    probe: Option<parking::Probe>,
    /// Which layer does heavy work this frame.
    pub turn: Turn,
    /// Real scenery tiles and geographic registration, shared by layers.
    pub scenery: crate::scenery::Scenery,
    pub display_mode: DisplayMode,
    pub hybrid_mix: f32,
    /// The aerial layer drapes the ground this frame: road relief stays
    /// under it (road.wgsl), or raised verges would hide the photo.
    pub draped: bool,
    pub street_map: crate::render::layers::street_map::StreetMap,
    /// Real scenery drawn near the car opens the haze; layers report.
    pub scenery_haze: crate::render::haze::SceneryHaze,
    /// The map, once there is one.
    pub world: Option<crate::render::world::World>,
    /// The map's shadows, as `frame_group` has them.
    world_shadow: wgpu::TextureView,
    /// Whether `frame_group` has the light of the map's lamps, not of our own.
    map_lamps: bool,
    /// Whether it was the world a frame ago.
    pub mapped_before: bool,
    /// How far inside a mapped tunnel the car is, 0 to 1.
    pub enclosed: f32,
    /// Measured parking enclosure, independent of the surface map.
    pub garage: bool,
    /// The pose's east, north and heading: pins procedural materials.
    pub anchor: [f32; 3],
}

impl Renderer {
    /// Takes over `canvas`. `quality` None picks Fast on software renderers.
    pub async fn new(canvas: Canvas, quality: Option<Quality>) -> Result<Renderer, String> {
        let gpu = Gpu::new(&canvas).await?;
        Ok(Self::with_gpu(canvas, gpu, quality))
    }

    pub(crate) fn with_gpu(canvas: Canvas, gpu: Gpu, quality: Option<Quality>) -> Self {
        let quality = quality.unwrap_or_else(|| Quality::for_adapter(&gpu.adapter));
        let res = Rc::new(Resources::new(&gpu.device, &gpu.queue));
        let shader = shader::compile(&gpu.device, shader::Source::Model);
        let budget = effective(&gpu, quality);
        let pipelines = Pipelines::new(&gpu, &res, &shader, budget);
        let frame_buffer = gpu.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("frame"),
            size: std::mem::size_of::<FrameUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let shadow_view = shadow_map(&gpu.device, budget.shadow_map);
        let street_light = StreetLight::new(&gpu.device);
        let lift = Lift::new(&gpu.device);
        let noise = Noise::new(&gpu.device, &gpu.queue);
        let world_shadow = shadow_map(&gpu.device, 1);
        let frame_group = frame_group(&gpu.device, &res, &frame_buffer, [&shadow_view, &world_shadow, &street_light.view], &street_light.sampler, &lift, &noise);
        let [hills, sampler, bed, climb] = lift.entries();
        let [grain, grain_sampler] = noise.entries();
        let shadow_group = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("shadow frame"),
            layout: &res.uniform_layout,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: frame_buffer.as_entire_binding() }, hills, sampler, bed, climb, grain, grain_sampler],
        });
        #[cfg(target_arch = "wasm32")]
        let aspect = (canvas.client_width().max(1) as f32) / (canvas.client_height().max(1) as f32);
        #[cfg(feature = "native")]
        let aspect = canvas.width as f32 / canvas.height as f32;
        Renderer {
            fps: None,
            #[cfg(target_arch = "wasm32")]
            timer: super::timer::Timer::new(&gpu, &canvas),
            collapse: 0.,
            draw_size: (gpu.config.width, gpu.config.height),
            body: None,
            ego: None,
            #[cfg(feature = "native")]
            scaler: wgpu::util::TextureBlitterBuilder::new(&gpu.device, gpu.view_format)
                .sample_type(wgpu::FilterMode::Linear).build(),
            gpu,
            canvas,
            res,
            shader,
            quality,
            budget,
            pipelines,
            frame_buffer,
            frame_group,
            shadow_group,
            shadow_view,
            shadow_at: None,
            noise,
            targets: None,
            camera: if cfg!(target_arch = "wasm32") { CameraRig::new(View::Wide, aspect).on_page() } else { CameraRig::new(View::Wide, aspect) },
            lighting: Lighting::daylight(0.0, false),
            models: Vec::new(),
            blended: Vec::new(),
            painters: Vec::new(),
            dirty: true,
            css: (0.0, 0.0, 0.0),
            moving: false,
            slow_frames: FrameBudget::default(),
            live: None,
            night: false,
            recorded: None,
            weather: Weather::default(),
            falling: [0.; 2],
            emitters: Vec::new(),
            rails: Vec::new(),
            plan_check: Default::default(),
            charging_bays: None,
            roadside: Default::default(),
            planting: Vec::new(),
            #[cfg(feature = "capture")]
            driven_path: None,
            kerbs: [None, None],
            built: Default::default(),
            street_light,
            driven: Driven::default(),
            hillside: Hillside::default(),
            lift,
            pavement: None,
            #[cfg(target_arch = "wasm32")]
            post: None,
            parked: None,
            plugged: None,
            samples: Default::default(),
            probe: None,
            turn: Turn::default(),
            // The AP pane fetches through the controller (ui/native.rs).
            #[cfg(target_arch = "wasm32")]
            scenery: crate::scenery::Scenery::new(Box::new(crate::scenery::web::WebSource::new(true)), crate::scenery::Limits::BROWSER),
            #[cfg(feature = "native")]
            scenery: crate::scenery::Scenery::offline(),
            display_mode: DisplayMode::Satellite,
            hybrid_mix: 0.,
            draped: false,
            street_map: Default::default(),
            scenery_haze: Default::default(),
            world: None,
            world_shadow,
            map_lamps: false,
            mapped_before: false,
            enclosed: 0.,
            garage: false,
            anchor: [0.; 3],
        }
    }

    pub fn css_height(&self) -> f32 {
        self.css.1 as f32
    }

    pub fn quality(&self) -> Quality {
        self.quality
    }

    /// Samples per pixel actually used (1 where 4× isn't supported).
    pub fn msaa(&self) -> u32 {
        self.budget.msaa
    }

    #[cfg(target_arch = "wasm32")]
    pub fn set_quality(&mut self, quality: Quality) {
        if quality == self.quality {
            return;
        }
        let old = self.budget;
        self.slow_frames = FrameBudget::default();
        self.quality = quality;
        self.budget = effective(&self.gpu, quality);
        if old.msaa != self.budget.msaa {
            self.pipelines = Pipelines::new(&self.gpu, &self.res, &self.shader, self.budget);
            self.targets = None;
            // The cached body's resolve pipeline matches the sample count.
            self.body_pipelines();
        }
        if old.shadow_map != self.budget.shadow_map {
            self.shadow_at = None;
            self.shadow_view = shadow_map(&self.gpu.device, self.budget.shadow_map);
            self.group();
        }
        self.refit();
        self.dirty = true;
    }

    pub fn cache_ego(&mut self, model: ModelId) {
        self.ego = Some(model);
        if let Some(body) = self.body.as_mut() {
            // A replacement can reuse both the id and the exact same pose.
            body.invalidate();
        }
    }

    /// Compile with the rest of the live look, even if the car is still
    /// downloading. Changing its model only invalidates the saved images.
    /// A recording at Full never gives up the shadows that rule them out.
    fn body_pipelines(&mut self) {
        if self.live.is_some_and(|d| !d.replay || d.unshadowed()) {
            let pipeline = Pipelines::model(&self.gpu, &self.res, &self.shader, 1, true);
            let capture = [false, true].map(|double| pipeline(Kind::Opaque { double }));
            let glass = self.gpu.independent_blend.then(|| pipeline(Kind::Blend { double: false }));
            self.body = Some(body::Body::new(&self.gpu, capture, glass, self.budget.msaa));
        }
    }

    /// The live look (the car's AP pane) at `detail`. Layers whose GPU
    /// state depends on the look rebuild it when it switches.
    pub fn set_live_detail(&mut self, detail: LiveDetail) {
        self.set_moving(true);
        if self.live.is_none_or(|old| old.scale != detail.scale) {
            self.refit();
        }
        self.dirty |= self.live != Some(detail);
        let entering = self.live.is_none();
        self.live = Some(detail);
        if entering {
            self.shadow_at = None;
        }
        if entering || self.body.is_none() && detail.unshadowed() {
            self.body_pipelines();
        }
    }

    /// Back to the replay look (replay camera presets).
    pub fn leave_live(&mut self) {
        if self.live.take().is_none() {
            return;
        }
        self.body = None;
        self.parked = None;
        self.probe = None;
        self.targets = None;
        self.shadow_at = None;
        self.slow_frames = FrameBudget::default();
        self.refit();
        self.dirty = true;
    }

    /// Sets the light for the next frame and forgets the last one's lamps.
    pub fn set_recorded(&mut self, recorded: Option<Recorded>) {
        self.emitters.clear();
        self.dirty |= self.recorded != recorded;
        self.recorded = recorded;
    }

    /// Sets the weather for the next frame: `speed` in metres a second and the
    /// clock what falls goes by. Recorded light has taken the clouds in
    /// already ([`Weather::shade_day`]).
    pub fn set_weather(&mut self, weather: Weather, speed: f32, seconds: f64) {
        // As for the sun: invisible steps, so the cached car survives.
        let step = |v: f32| (v * 200.).round() / 200.;
        let weather = Weather { cloud: step(weather.cloud), wet: step(weather.wet), cover: step(weather.cover), ..weather };
        // The Park studio has a roof.
        let falling = if weather.falling() && self.parked.is_none() { [speed, (seconds % 4096.) as f32] } else { [0.; 2] };
        self.dirty |= (self.weather, self.falling) != (weather, falling);
        (self.weather, self.falling) = (weather, falling);
    }

    pub fn weather(&self) -> Weather {
        self.weather
    }

    /// How far vehicle lamps outshine a recorded daylight, 0..1.
    pub fn after_dark(&self) -> f32 {
        self.recorded.map_or(0., |r| r.day.lamps)
    }

    pub fn constrained(&self) -> bool {
        self.moving && self.live.map_or_else(|| self.slow_frames.constrained(), |d| d.scale < 0.75)
    }

    /// How high a road user at a scene (x, z) stands: on the ground as
    /// `lift_at` in scene.wgsl draws it, or on one of our own bridges.
    pub fn ground_at(&self, p: glam::Vec2) -> f32 {
        self.hill_at(p) - if self.lift.bridged(p, 2.) { 0. } else { self.lift.depth(p) }
    }

    fn hill_at(&self, p: glam::Vec2) -> f32 {
        let [u, v] = self.lift.placement;
        if u[3] <= 0. { return 0.; }
        let [e, n] = [u, v].map(|m| (m[0] * p.x + m[1] * p.y + m[2] - 0.5) * crate::render::layers::hillside::SPAN);
        // Same guard around the body as scene.wgsl, independent of the eye.
        let outside = ((p - glam::Vec2::new(0., -1.35)).abs() - glam::Vec2::new(1.2, 2.6)).max(glam::Vec2::ZERO);
        let clear = 1.25 * outside.length();
        (self.hillside.at([e, n]) * u[3]).min(clear)
    }

    /// Real scenery this frame may draw: live, the first casualty of slow
    /// frames.
    pub fn scenery_detail(&self) -> SceneryDetail {
        let map = self.display_mode.uses_map();
        match self.live {
            Some(detail) => detail.scenery(map),
            None => self.quality.scenery(),
        }
    }

    /// Reset the playback budget on pause, restoring full inspection detail.
    pub fn set_moving(&mut self, moving: bool) {
        if moving != self.moving {
            self.moving = moving;
            self.slow_frames = FrameBudget::default();
            self.refit();
        }
    }

    /// Handles for async model uploads (no renderer borrow across awaits).
    pub fn uploader(&self) -> Uploader {
        Uploader {
            device: self.gpu.device.clone(),
            queue: self.gpu.queue.clone(),
            res: self.res.clone(),
            max_texture: self.budget.max_texture,
        }
    }

    pub fn add_model(&mut self, model: GpuModel) -> ModelId {
        self.shadow_at = None;
        self.prepare_pipelines(&model);
        self.models.push(model);
        self.dirty = true;
        self.models.len() - 1
    }

    /// Compiles what a model needs as it arrives, not when it first shows.
    fn prepare_pipelines(&self, model: &GpuModel) {
        let fast = self.live.is_some() && self.quality == Quality::Fast;
        self.pipelines.prepare(model.materials.iter().map(|m| &m.params), fast, self.recorded_light());
    }

    // Match recorded_light() in scene.wgsl. Park uses the studio even
    // when the drive has a time of day.
    fn recorded_light(&self) -> bool {
        BROWSER_DETAIL && self.recorded.is_some() && self.parked.is_none()
    }

    pub fn replace_model(&mut self, id: ModelId, mut model: GpuModel) {
        self.shadow_at = None;
        self.prepare_pipelines(&model);
        model.set_instances(self.models[id].instances());
        *self.model_mut(id) = model;
    }

    /// Mutable access marks the frame dirty.
    pub fn model_mut(&mut self, id: ModelId) -> &mut GpuModel {
        self.dirty = true;
        // Instance updates include hinge motion, wheels and lamp channels.
        if self.parked.is_some_and(|ids| ids.contains(&id)) || self.plugged.as_ref().is_some_and(|p| p.shows(id)) {
            self.invalidate_studio();
        }
        let m = &mut self.models[id];
        if self.shadow_at.is_some() && m.materials.iter().any(|m| m.params.casts_shadow) {
            self.shadow_at = None;
        }
        m
    }

    pub fn plugged(&self) -> Option<&Plugged> {
        self.plugged.as_ref()
    }

    /// Only another charger changes the studio's picture, not its current.
    pub fn plug(&mut self, next: Option<Plugged>) {
        let stands = |p: &Option<Plugged>| p.as_ref().map(|p| (p.cable, p.models.clone()));
        if stands(&self.plugged) != stands(&next) {
            self.dirty = true;
            self.invalidate_studio();
        }
        self.plugged = next;
    }

    fn invalidate_studio(&mut self) {
        self.samples.invalidate();
        if let Some(studio) = self.targets.as_mut().and_then(|t| t.studio.as_mut()) { studio.invalidate(); }
    }

    /// Whether Park only repeats a picture that stands still. Even a slow GPU
    /// does that at full size.
    pub fn rests(&self, now: f64) -> bool {
        self.parked.is_some() && !self.samples.moving(now)
    }

    /// Whether the last draw tells what motion costs. The samples that refine
    /// a still picture don't, nor does repeating it.
    pub fn telling(&self) -> bool {
        self.parked.is_none() || self.samples.fresh
    }

    pub fn model(&self, id: ModelId) -> &GpuModel {
        &self.models[id]
    }

    /// Calls `painter` in every frame from now on, in insertion order.
    pub fn add_painter(&mut self, painter: PainterRef) {
        self.painters.push(painter);
        self.dirty = true;
    }

    /// Stops calling `painter` (a layer dropping look-specific GPU state).
    pub fn remove_painter<P: Painter + 'static>(&mut self, painter: &Rc<RefCell<P>>) {
        let target = Rc::as_ptr(painter).cast::<()>();
        self.painters.retain(|p| Rc::as_ptr(p).cast::<()>() != target);
        self.dirty = true;
    }

    /// Whether the map is the world this frame.
    pub fn mapped(&self) -> bool {
        self.parked.is_none() && self.world.as_ref().is_some_and(|w| w.shown())
    }

    /// Shows the map's world from now on.
    pub fn set_world(&mut self, world: crate::render::world::World) {
        self.world = Some(world);
        self.group();
        self.dirty = true;
    }

    /// Group 0, whenever a shadow map or the picture of the street light is
    /// another one.
    fn group(&mut self) {
        self.map_lamps = self.mapped();
        if let Some(world) = &mut self.world {
            world.show(&self.shadow_view);
            self.world_shadow = world.renderer.shadow_map().clone();
        }
        let lamps = self.world.as_ref().filter(|_| self.map_lamps).map_or(&self.street_light.view, |w| w.renderer.lamplight_map());
        self.frame_group = frame_group(&self.gpu.device, &self.res, &self.frame_buffer, [&self.shadow_view, &self.world_shadow, lamps], &self.street_light.sampler, &self.lift, &self.noise);
    }

    /// Layouts and samplers shared with the models.
    pub fn resources(&self) -> &Rc<Resources> {
        &self.res
    }

    /// Colour format and sample count of the scene pass (rebuild painter
    /// pipelines when it changes, e.g. on a quality switch).
    pub fn target(&self) -> Target {
        Target { format: self.gpu.view_format, samples: self.budget.msaa, recorded: self.recorded.is_some() }
    }

    /// The current quality's limits (texture sizes, shadows).
    pub fn budget(&self) -> Budget {
        self.budget
    }

    fn draw_budget(&self) -> Budget {
        let mut budget = self.budget;
        if self.parked.is_some() || self.live.is_some_and(LiveDetail::unshadowed) {
            budget.shadow_map = 0;
        }
        budget
    }

    /// Keep offscreen casters in the same light volume used by the depth
    /// pass. A compact shadow map changes its viewport, not the projection.
    pub(super) fn sun_frustum(&self) -> Option<Frustum> {
        if self.draw_budget().shadow_map == 0 { return None; }
        let light = match self.recorded {
            Some(Recorded { day, .. }) => day.lighting,
            None if self.live.is_some() => self.live_light(),
            None => self.lighting,
        };
        Some(Frustum::new(light.shadow_matrix()))
    }

    /// Of the live look. Among houses its sun stands still over the town, or
    /// their shadows would swing around with the car.
    fn live_light(&self) -> Lighting {
        let mut light = Lighting::live(self.night);
        self.weather.shade(&mut light);
        if self.mapped() { light.sun_position = crate::render::daylight::over_town(self.anchor[2].into()) * light.sun_position.length(); }
        light
    }

    pub fn request_redraw(&mut self) {
        self.dirty = true;
    }

    pub fn set_view(&mut self, view: View) {
        self.camera.set_view(view);
        self.dirty = true;
    }

    /// Restores the live framing of the car's camera (Follow or Park's Orbit).
    pub fn reset_live(&mut self) {
        self.camera.reset_live();
        self.dirty = true;
    }

    /// QtCar's collapsed pane shows the centred 740 × 1100 of the full
    /// width AP surface. Frame live views for what stays visible.
    pub fn set_collapse(&mut self, collapse: f32) {
        self.collapse = collapse.clamp(0., 1.);
        if self.css.0 >= 1. && self.camera.set_crop(self.crop()) {
            self.dirty = true;
        }
    }

    /// Visible share of the surface width.
    fn crop(&self) -> f32 {
        const COLLAPSED: f64 = 740. / 1100.;
        let narrow = (COLLAPSED * self.css.1 / self.css.0).min(1.) as f32;
        1. + (narrow - 1.) * self.collapse
    }

    /// Advances the way back after a drag. Returns whether that needs frames.
    pub fn settle(&mut self, settle: &mut Settle, now: f64, driving: bool) -> bool {
        // Keep scheduling through the pause after release, but the
        // canvas only needs updating once the return advances.
        let before = *settle;
        let active = settle.step(now, &mut self.camera, driving);
        self.dirty |= active && *settle != before;
        active
    }

    /// Applies pointer input to the orbit (ignored in Driver view).
    pub fn orbit(&mut self, input: impl FnOnce(&mut Orbit, &Lens, f32)) {
        self.dirty |= self.camera.glide(1.);
        let lens = self.camera.lens();
        let height = self.css.1 as f32;
        self.dirty |= self.camera.gesture(|orbit| input(orbit, &lens, height));
    }

    #[cfg(feature = "native")]
    pub fn resize(&mut self, width: u32, height: u32) {
        self.canvas.width = width;
        self.canvas.height = height;
    }

    // Invalidate just the pixel ratio. Layers choose detail from the
    // display height before tick() resizes the drawing buffer.
    fn refit(&mut self) {
        self.css.2 = 0.;
    }

    /// Matches the drawing buffer to the canvas's CSS size × pixel ratio.
    fn fit(&mut self) {
        #[cfg(target_arch = "wasm32")]
        let dpr = web_sys::window().map_or(1.0, |w| w.device_pixel_ratio());
        #[cfg(target_arch = "wasm32")]
        let css = (f64::from(self.canvas.client_width()), f64::from(self.canvas.client_height()), dpr);
        #[cfg(feature = "native")]
        let (css, dpr) = ((f64::from(self.canvas.width), f64::from(self.canvas.height), 1.0), 1.0);
        if css == self.css || css.0 < 1.0 || css.1 < 1.0 {
            return;
        }
        self.css = css;
        let ratio = match self.live {
            Some(detail) => detail.ratio(css.0, css.1, dpr),
            None => self.slow_frames.ratio(css.0, css.1, dpr, self.quality, self.moving),
        };
        let (w, h) = ((css.0 * ratio).round().max(1.0) as u32, (css.1 * ratio).round().max(1.0) as u32);
        self.draw_size = (w, h);
        #[cfg(target_arch = "wasm32")]
        {
            // Assigning even the same size resets the canvas and can
            // synchronously drain outstanding graphics work in Chromium.
            if self.canvas.width() != w {
                self.canvas.set_width(w);
            }
            if self.canvas.height() != h {
                self.canvas.set_height(h);
            }
            self.gpu.resize(w, h);
        }
        #[cfg(feature = "native")]
        {
            self.gpu.resize(self.canvas.width, self.canvas.height);
            let scale = self.draw_size != (self.canvas.width, self.canvas.height);
            if self.targets.as_ref().is_some_and(|t| t.scaled.is_some() != scale) {
                self.targets = None;
            }
        }
        let aspect = (css.0 / css.1) as f32;
        self.camera.set_crop(self.crop());
        if self.live.is_some() && matches!(self.camera.view(), View::Follow | View::Orbit) {
            self.camera.frame_live(aspect);
        } else {
            self.camera.set_aspect(aspect);
        }
        self.dirty = true;
    }

    /// Also advance work spread over several frames during capture pre-roll.
    pub(crate) fn prepare(&mut self, now: f64) {
        self.fit();
        self.dirty |= self.scenery_haze.step(now);
    }

    /// A resting replay still responds to camera input, model changes
    /// and a resize on the very next display callback.
    #[cfg(target_arch = "wasm32")]
    pub(crate) fn idle(&mut self, now: f64) -> bool {
        if self.dirty || self.camera.trailing() || self.camera.gliding() { return false; }
        self.prepare(now);
        // Keep the gesture clock current so a drag after a pause gets
        // the same easing as one during playback.
        self.camera.catch_up(now);
        !self.dirty
    }

    /// Has the next [`Self::tick`] draw a picture that nothing changed, too.
    #[cfg(feature = "native")]
    pub(crate) fn submit_unchanged(&mut self, now: f64) {
        self.prepare(now);
        #[cfg(test)]
        self.note_change("renderer");
        self.dirty = true;
    }

    #[cfg(all(test, feature = "native"))]
    pub(crate) fn note_change(&self, by: &'static str) {
        if self.dirty { super::ledger::changed(by); }
    }

    /// Per animation frame: resize, then draw if anything changed.
    /// `now` is performance.now() in ms. Returns whether it drew.
    pub fn tick(&mut self, now: f64) -> bool {
        self.prepare(now);
        if !self.dirty && self.parked.is_some() {
            self.dirty = self.targets.as_ref().is_none_or(|t| t.studio.is_none()) || self.samples.due(now);
        }
        if !self.dirty {
            return false;
        }
        if self.moving && self.live.is_none() && self.slow_frames.adapt(now, self.quality) {
            self.refit();
            self.fit();
        }
        self.dirty = false;
        self.render(Some(now));
        !self.dirty
    }

    /// The copies of every model on show.
    #[cfg(all(test, feature = "native"))]
    pub fn shown(&self) -> impl Iterator<Item = &[super::uniforms::Instance]> {
        self.models.iter().map(|m| if m.visible { m.instances() } else { &[] })
    }

    /// Whether the cached body was captured and drawn since it last changed.
    #[cfg(all(test, feature = "native"))]
    pub fn body_drawn(&self) -> bool {
        self.body.as_ref().is_some_and(|b| b.captured())
    }

    /// Models with a material that no draw in `ledger` covered.
    #[cfg(all(test, feature = "native"))]
    pub fn never_drawn(&self, ledger: &super::ledger::Ledger) -> Vec<String> {
        self.models.iter().enumerate().flat_map(|(id, m)| m.meshes().filter(|mesh| !ledger.drawn.contains(mesh))
            .map(move |(_, material)| format!("model {id}: {:?}", m.materials[material].params))).collect()
    }
}

/// The quality budget this device can honour.
fn effective(gpu: &Gpu, quality: Quality) -> Budget {
    let mut budget = quality.budget();
    if !gpu.msaa4 {
        budget.msaa = 1;
    }
    budget.max_texture = budget.max_texture.min(gpu.device.limits().max_texture_dimension_2d);
    budget
}

fn frame_group(device: &wgpu::Device, res: &Resources, buffer: &wgpu::Buffer, [shadow, world, lamps]: [&wgpu::TextureView; 3], lamp_sampler: &wgpu::Sampler, lift: &Lift, noise: &Noise) -> wgpu::BindGroup {
    let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
        compare: Some(wgpu::CompareFunction::LessEqual),
        ..linear("shadow")
    });
    let [hills, field_sampler, bed, climb] = lift.entries();
    let [grain, grain_sampler] = noise.entries();
    device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("frame"),
        layout: &res.frame_layout,
        entries: &[
            wgpu::BindGroupEntry { binding: 0, resource: buffer.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(shadow) },
            wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(&sampler) },
            wgpu::BindGroupEntry { binding: 13, resource: wgpu::BindingResource::TextureView(world) },
            wgpu::BindGroupEntry { binding: 5, resource: wgpu::BindingResource::TextureView(lamps) },
            wgpu::BindGroupEntry { binding: 6, resource: wgpu::BindingResource::Sampler(lamp_sampler) },
            hills,
            field_sampler,
            bed,
            climb,
            grain,
            grain_sampler,
        ],
    })
}
