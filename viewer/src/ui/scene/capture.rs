//! The CLI drives the live window at recorded timestamps. No player,
//! presentation deadlines, future observations or dependence on GPU speed.
mod trace;

use super::{Asset, Frame, HtmlCanvasElement, Layers, RecordFile, Scene, View};
use crate::{
    analysis::{celestial, forecast, pose::{display_pose, Poses}},
    log::{block::{Block, HEADER, MAGIC}, frame::parse_in_block, Log, LogBuilder},
    render::{camera::Shot, quality::{LiveBudget, LiveLighting}},
    scenery::{web::WebSource, Limits, Scenery},
    ui::{car, layers::{DisplayMode, Layer, Outside}, live::Window},
};
use wasm_bindgen::prelude::*;
use glam::Vec3;

#[wasm_bindgen]
pub struct Capture {
    scene: Scene,
    live: Window,
    layers: Layers,
    file: RecordFile,
    blocks: std::vec::IntoIter<Block>,
    data: Vec<u8>,
    cursor: usize,
    start: i64,
    previous: i64,
    duration: f64,
    night: Option<bool>,
    initial_night: bool,
    overview: Option<(f64, Vec3)>,
    trace: Option<trace::Trace>,
    /// Since when the map keeps us waiting, ms, and whether we gave up.
    waiting: Option<f64>,
    without: bool,
}

/// A steep, heading-up view for inspecting the layout of a junction. Leave
/// room for the displayed curve. Ease the aim in metres, independent
/// of the export frame rate. Only an explicit replay uses later poses.
fn overview_shot(
    log: &Log, time: f64, aim: &mut (f64, Vec3), aspect: f32, driven: Option<&[forecast::ForecastPoint]>,
) -> Shot {
    let mut goal = Vec3::new(0., 0., -4.);
    if let Some(path) = driven {
        // Centre the bend, not the faraway end of the road. Leave room
        // behind us when the exit runs back alongside the entry.
        let mut left = Vec3::ZERO;
        let mut right = Vec3::ZERO;
        for p in path.iter().take_while(|p| p.meters <= 30.) {
            let q = Vec3::new(p.x as f32, 0., p.z as f32);
            left = left.min(q);
            right = right.max(q);
        }
        goal.x = ((left.x + right.x) * 0.48).clamp(-5., 5.);
        goal.z = ((left.z + right.z) * 0.38).clamp(-5.5, 2.5);
    } else if let Some((_, plan)) = forecast::current_forecast(log, time) {
        let path = forecast::samples(plan);
        if let Some(p) = path.iter().take_while(|p| p.meters.abs() <= 23.).last() {
            goal.x = (p.x as f32 * 0.37).clamp(-4.5, 4.5);
            goal.z = (p.z as f32 * 0.35).clamp(-5., 3.);
        }
    }
    let dt = time - aim.0;
    let target = if (0. ..=0.5).contains(&dt) { aim.1.lerp(goal, 1. - (-dt as f32 * 3.).exp()) } else { goal };
    *aim = (time, target);
    Shot {
        eye: target + Vec3::new(0., 28., 16.),
        focus: Vec3::Y * 0.8,
        target,
        zoom: (aspect * 1.5).clamp(0.55, 1.05) * if driven.is_some() { 1.16 } else { 1. },
    }
}

fn record(data: &[u8]) -> Result<crate::log::frame::Record<'_>, &'static str> {
    parse_in_block(data, 0).ok_or("Incomplete record in block")?.map_err(|_| "Invalid record in block")
}

fn night_at(log: &Log, time: f64) -> Option<bool> {
    celestial::over(&log.route, log.start_ms, time).map(|sky| sky.sun.altitude.to_degrees() < -3.)
}

// Only the host knows the display theme. Estimate its startup value from
// the first block so night clips don't flash white before the first fix.
// This separate reader never feeds any observations to the scene.
fn opening_theme(mut data: &[u8]) -> Option<bool> {
    let mut hints = LogBuilder::new();
    while !data.is_empty() {
        let r = record(data).ok()?;
        data = &data[r.size()..];
        if hints.live_record(r).is_ok() && !hints.log().route.is_empty() {
            return night_at(hints.log(), 0.);
        }
    }
    None
}

#[wasm_bindgen]
impl Capture {
    /// Optional local index supplied at startup, before any tiles load.
    pub fn crossings(&self, data: &[u8]) -> Result<(), JsValue> {
        self.scene.renderer.borrow_mut().scenery.details.load_marked(data).map_err(JsValue::from_str)
    }

    /// Scan just the headers and the end blocks for the recording length.
    pub async fn open(
        blob: web_sys::Blob, canvas: HtmlCanvasElement, overlay: HtmlCanvasElement,
        background: &str, detail: &str, night: Option<bool>, offline: bool,
    ) -> Result<Capture, JsValue> {
        console_error_panic_hook::set_once();
        let size = blob.size() as u64;
        let file = RecordFile::new(blob);
        if size < MAGIC.len() as u64 || file.physical(0, MAGIC.len()).await? != MAGIC {
            return Err("Expected an FSDLOG v2 recording".into());
        }
        let mut blocks = Vec::new();
        let mut offset = MAGIC.len() as u64;
        while offset < size {
            if size - offset < HEADER as u64 { return Err("Truncated recording header".into()); }
            let header = file.physical(offset, HEADER).await?;
            offset += HEADER as u64;
            let block = Block::parse(&header, offset, 0)?;
            offset += block.stored as u64;
            if offset > size { return Err("Truncated recording block".into()); }
            blocks.push(block);
        }
        let mut blocks = blocks.into_iter();
        let data = file.expand_block(blocks.next().ok_or("Empty recording")?).await?;
        let start = record(&data)?.time_ns;
        let initial_night = night.or_else(|| opening_theme(&data)).unwrap_or(false);
        let tail;
        let mut last = if let Some(&block) = blocks.as_slice().last() {
            tail = file.expand_block(block).await?;
            &tail[..]
        } else { &data[..] };
        let mut end = start;
        while !last.is_empty() {
            let r = record(last)?;
            end = r.time_ns;
            last = &last[r.size()..];
        }
        let duration = end.checked_sub(start).filter(|&n| n >= 0).ok_or("Invalid recording duration")? as f64 * 1e-9;

        // Pin a real AP lighting level at native resolution. Measuring
        // the speed of the capture machine would change the picture.
        let lighting = match detail {
            "full" => LiveLighting::Full,
            "compact" => LiveLighting::Compact,
            "unshadowed" => LiveLighting::Unshadowed,
            "fast" => LiveLighting::Fast,
            _ => return Err("Unknown detail level".into()),
        };
        let mut scene = Scene::new(canvas, overlay, RecordFile::none()).await?;
        scene.renderer.borrow_mut().scenery = if offline {
            Scenery::offline()
        } else {
            Scenery::new(Box::new(WebSource::new(false)), Limits::NATIVE)
        };
        scene.set_fast(lighting == LiveLighting::Fast);
        let mut detail = LiveBudget::new(scene.quality()).detail();
        detail.lighting = lighting;
        scene.set_live_detail(detail);
        scene.set_view(View::Follow);
        scene.set_model(Asset::Generic, None).await?;
        // `osm` is the map with its requests limited to OpenFreeMap (capture.mjs).
        let background = if background == "osm" { "map" } else { background };
        let layers = Layers::default().show(DisplayMode::background(background).ok_or("Unknown background")?);
        Ok(Self { scene, live: Window::default(), layers, file, blocks, data, cursor: 0, start, previous: start, duration, night, initial_night, overview: None, trace: None, waiting: None, without: false })
    }

    /// The hills and the slope of the road. Asks for terrain.
    pub fn hills(&mut self) {
        self.layers = self.layers.with(Layer::Hills, true);
    }

    pub fn weather(&mut self, kind: &str) -> Result<(), JsValue> {
        let outside = Outside::CHOICES.into_iter().find(|o| o.label().eq_ignore_ascii_case(kind)).ok_or("Unknown weather")?;
        self.layers = self.layers.with_outside(outside);
        Ok(())
    }

    pub fn overview(&mut self, driven: bool) {
        self.trace = driven.then(trace::Trace::default);
        self.scene.set_view(View::Overhead);
        self.overview = Some((f64::NEG_INFINITY, Vec3::ZERO));
    }

    #[wasm_bindgen(js_name = hasPath)]
    pub fn has_path(&self) -> bool {
        self.scene.renderer.borrow().driven_path.as_ref().is_some_and(|p| p.len() >= 2)
    }

    /// The exact origin for pairing local front-camera snapshots.
    #[wasm_bindgen(js_name = startNs)]
    pub fn start_ns(&self) -> i64 {
        self.start
    }

    pub fn duration(&self) -> f64 {
        self.duration
    }

    /// Deliver complete checksummed records up to and including this instant.
    pub async fn advance(&mut self, seconds: f64) -> Result<(), JsValue> {
        let until = self.start.checked_add((seconds * 1e9).round() as i64).ok_or("Invalid time")?;
        if !seconds.is_finite() || until < self.previous || seconds > self.duration + 1e-9 {
            return Err("Capture times must move forward within the recording".into());
        }
        loop {
            let begin = self.cursor;
            while self.cursor < self.data.len() {
                let r = record(&self.data[self.cursor..])?;
                if r.time_ns < self.previous { return Err("Recording timestamps moved backwards".into()); }
                if r.time_ns > until { break; }
                self.previous = r.time_ns;
                self.cursor += r.size();
            }
            if begin < self.cursor {
                self.live.push(&self.data[begin..self.cursor])?;
                self.scene.observe(&self.live.drive.log());
            }
            if self.cursor < self.data.len() { break; }
            let Some(block) = self.blocks.next() else { break };
            self.data = self.file.expand_block(block).await?;
            self.cursor = 0;
        }
        if self.live.take_rollover() { self.scene.reset_history(); }
        self.prepare_path().await
    }

    /// Synchronous so the caller can copy the WebGL buffer before presentation.
    /// Retry at the same time while traffic models or the latest surface
    /// scan are loading. A slower JPEG worker must not skip a crossing.
    pub fn draw(&mut self, now_ms: f64, present: bool) -> Result<bool, JsValue> {
        let drive = &self.live.drive;
        let time = drive.duration();
        self.scene.set_night(self.night.or_else(|| night_at(&drive.log(), time)).unwrap_or(self.initial_night));
        self.scene.state = car::state(&drive.log(), time, None);
        if let Some(aim) = &mut self.overview {
            let renderer = &mut *self.scene.renderer.borrow_mut();
            let path = renderer.driven_path.as_deref();
            renderer.camera.aim(time, |lens| Some(overview_shot(&drive.log(), time, aim, lens.aspect, path)));
        } else {
            self.scene.live_camera(self.scene.state & car::PARK != 0, (0., 0.), 1., false);
        }
        self.scene.fps_meter = None;
        self.scene.renderer.borrow_mut().request_redraw();
        let frame = Frame { layers: self.layers, ..Frame::live(drive, time) };
        // Only load while the map is coming: a picture of the rest is no use.
        let shows = present && (self.waiting.is_none() || self.without);
        if self.scene.lost() || !self.scene.update(&frame, drive, now_ms, shows) {
            return Err("Could not render the live scene".into());
        }
        let status = self.scene.status();
        if !status.missing.is_empty() {
            return Err("Could not load traffic models".into());
        }
        // The page's own clock stands still.
        const PATIENCE: f64 = 60_000.;
        let coming = status.loading_map && {
            let now = js_sys::Date::now();
            let since = *self.waiting.get_or_insert(now);
            self.without = now - since > PATIENCE;
            !self.without
        };
        if !status.loading_map { (self.waiting, self.without) = (None, false); }
        Ok(!status.loading_traffic && !status.loading_surface && !coming && shows == present)
    }

    /// What the last picture shows of the map: "shown", "late" when it took too
    /// long, or "none".
    #[wasm_bindgen(js_name = mapState)]
    pub fn map_state(&self) -> String {
        if self.scene.renderer.borrow().mapped() { "shown" } else if self.without { "late" } else { "none" }.into()
    }

    /// Opt-in reference links only. Never point at a stale fix after a gap.
    pub fn location(&self, at: f64) -> Vec<f64> {
        let log = self.live.drive.log();
        let Some(fix) = log.route.last().filter(|f| at - f.time <= 1.) else { return vec![] };
        let mut point = vec![fix.lat.to_degrees(), fix.lon.to_degrees()];
        // GPS course lags a tight bend. Aim both references along the
        // registered local heading when the frame has a reliable fit.
        let poses = Poses::Local(&log.poses);
        let heading = display_pose(&log, poses, log.duration, false)
            .filter(|pose| !pose.gap && at - pose.time <= 0.2)
            .and_then(|pose| self.scene.renderer.borrow_mut().scenery.geo(&log.route, poses, Some(&pose), log.duration)
                .filter(|geo| geo.quality > 0.5).map(|geo| pose.heading - geo.map_rotation()))
            .or_else(|| celestial::heading(&log.route, at));
        if let Some(angle) = heading {
            point.push((90. - angle.to_degrees()).rem_euclid(360.));
        }
        point
    }
}
