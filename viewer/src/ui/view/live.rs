//! A rolling drive for the car's dashboard. Warm the next window before dropping
//! the previous one so sparse lanes and pose history survive the transition.
use super::{
    scene::{Frame, Scene},
    RecordFile,
};
use crate::{
    analysis::ride::driving,
    render::camera::View,
    ui::{layers::{DisplayMode, Layer, Layers}, live::{Clock, Window}},
};
use wasm_bindgen::prelude::*;
use web_sys::HtmlCanvasElement;

#[wasm_bindgen]
pub struct LiveScene {
    scene: Scene,
    live: Window,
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
            live: Window::default(),
            clock,
            layers: Layers::default(),
        })
    }

    pub fn set_state(&mut self, state: u16) {
        self.scene.set_car_state(state, &mut self.clock);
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
        let updated = self.live.push(bytes)?;
        if updated {
            self.clock.receive(self.live.drive.log().duration, now);
        }
        Ok(updated)
    }

    /// Request another animation callback only while a fresh observation
    /// is pending or the car camera is held or easing back.
    pub fn draw(&mut self, now: f64) -> bool {
        let moving = { let log = self.live.drive.log(); driving(&log, log.duration) };
        let camera = self.scene.step_input(now, moving);
        if camera {
            self.clock.redraw();
        }
        let Some(time) = self.clock.callback(now) else {
            return true;
        };
        if self.live.take_rollover() {
            self.scene.reset_history();
        }
        self.scene.draw_live(&Frame { layers: self.layers, ..Frame::live(&self.live.drive, time) }, &self.live.drive, now, &mut self.clock);
        self.clock.pending() || camera
    }
}
