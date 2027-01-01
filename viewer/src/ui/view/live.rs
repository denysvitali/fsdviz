//! A rolling drive for the car's dashboard. Warm the next window before dropping
//! the previous one so sparse lanes and pose history survive the transition.
use super::RecordFile;
use crate::{
    analysis::ride::driving,
    render::camera::View,
    ui::{layers::{DisplayMode, Layer, Layers}, live::{preview::Preview, Clock, Window}, scene::{Frame, Scene}},
};
use wasm_bindgen::prelude::*;
use web_sys::HtmlCanvasElement;

enum Source {
    Live(Box<Window>),
    Preview(Box<Preview>),
}

#[wasm_bindgen]
pub struct LiveScene {
    scene: Scene,
    source: Source,
    clock: Clock,
    layers: Layers,
}

#[wasm_bindgen]
impl LiveScene {
    pub async fn create(
        canvas: HtmlCanvasElement,
        overlay: HtmlCanvasElement,
        model: &str,
        finish: &str,
        night: bool,
        plate: Vec<u8>,
    ) -> Result<LiveScene, JsValue> {
        console_error_panic_hook::set_once();
        crate::render::assets::set_firmware(true);
        let mut scene = Scene::new(canvas, overlay, RecordFile::none()).await?;
        scene.set_car_input(true);
        let clock = Clock::new(scene.quality());
        scene.set_live_detail(clock.budget.detail());
        scene.set_night(night);
        scene.set_view(View::Follow);
        scene.set_live_model(model, finish, plate).await?;
        Ok(Self {
            scene,
            source: Source::Live(Box::default()),
            clock,
            layers: Layers::default(),
        })
    }

    pub fn set_state(&mut self, state: u16) {
        if matches!(self.source, Source::Live(_)) {
            self.scene.set_car_state(state, &mut self.clock);
        }
    }

    /// Switch the dashboard alone to a synthetic frame. Returning to live
    /// starts a fresh stream, so an interrupted record cannot cross over.
    pub fn set_preview(&mut self, name: &str) -> Result<(), JsValue> {
        let (state, zoom) = if name == "live" {
            self.source = Source::Live(Box::default());
            self.clock = Clock::new(self.scene.quality());
            (0, 1.)
        } else {
            let p = Preview::new(name)?;
            let view = (p.state, if p.explore { 2. } else { 1. });
            self.clock = Clock::for_replay(self.scene.quality());
            self.clock.receive(p.time, 0.);
            self.source = Source::Preview(Box::new(p));
            view
        };
        self.scene.reset_history();
        self.scene.set_car_state(state, &mut self.clock);
        self.scene.live_camera(self.clock.parked, (0., 0.), zoom, true);
        Ok(())
    }

    /// Switches between the day and night look, which shows on the next draw.
    pub fn set_night(&mut self, night: bool) {
        self.scene.set_night(night);
        self.clock.redraw();
    }

    /// Shows the `map`, `hybrid` or `satellite` background from the next draw.
    /// Other names change nothing.
    pub fn set_background(&mut self, name: &str) {
        if let Some(mode) = DisplayMode::background(name) {
            self.layers = self.layers.show(mode);
            self.clock.redraw();
        }
    }

    /// Shows the hills and the slope of the road. Asks Mapterhorn for terrain.
    pub fn set_terrain(&mut self, on: bool) {
        self.layers = self.layers.with(Layer::Hills, on);
        self.clock.redraw();
    }

    pub fn reset_camera(&mut self) {
        self.scene.live_camera(self.scene.state & 128 != 0, (0., 0.), 1., true);
        self.clock.redraw();
    }

    pub fn push(&mut self, bytes: &[u8], now: f64) -> Result<bool, JsValue> {
        let Source::Live(live) = &mut self.source else { return Ok(false) };
        let updated = live.push(bytes)?;
        if updated {
            self.clock.receive(live.drive.log().duration, now);
        }
        Ok(updated)
    }

    /// Late tiles and attribution for hosts that pause on still frames.
    pub fn loading_map(&self) -> bool {
        self.scene.status().loading_map
    }

    pub fn map_credits(&self) -> Option<String> {
        let status = self.scene.status();
        status.map_credits.filter(|_| status.mapped).map(|s| s.to_string())
    }

    /// Request another animation callback only while a fresh observation
    /// is pending or the car camera is held or easing back.
    pub fn draw(&mut self, now: f64) -> bool {
        let (drive, moving) = match &mut self.source {
            Source::Live(live) => {
                if live.take_rollover() {
                    self.scene.reset_history();
                }
                let log = live.drive.log();
                (&live.drive, driving(&log, log.duration))
            }
            Source::Preview(p) => {
                // Fixed samples have no live feed rate to show.
                self.scene.fps_meter = None;
                // The host also wakes us at low frequency for late map tiles.
                self.clock.redraw();
                (&p.drive, false)
            }
        };
        let camera = self.scene.step_input(now, moving);
        if camera {
            self.clock.redraw();
        }
        let still = self.scene.rests(now);
        let Some(time) = (if still { self.clock.still(now) } else { self.clock.callback(now) }) else {
            return true;
        };
        self.scene.draw_live(&Frame { layers: self.layers, ..Frame::live(drive, time) }, drive, now, &mut self.clock, still);
        self.clock.pending() || camera
    }
}
