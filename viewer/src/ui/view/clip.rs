//! Clip recording. Copy the scene, annotations and optional instruments
//! into a capture canvas. Never copy the page, filename, GPS or timestamps.
use std::cell::RefCell;
use std::rc::Rc;

use crate::ui::scene::Frame;
use crate::ui::forecast::{readout, shown_speed};
use crate::ui::layers::Layer;
use crate::ui::model::Drive;
use wasm_bindgen::prelude::*;
use wasm_bindgen::JsCast;
use web_sys::{CanvasRenderingContext2d, HtmlCanvasElement, MediaRecorder, MediaStream, RecordingState};

/// Longest clip.
const MAX_MS: i32 = 60_000;

/// Whether this browser can record the canvas.
pub fn supported() -> bool {
    let global = js_sys::global();
    let has = |o: &JsValue, k: &str| js_sys::Reflect::get(o, &k.into()).is_ok_and(|v| !v.is_undefined());
    let canvas = js_sys::Reflect::get(&global, &"HTMLCanvasElement".into())
        .and_then(|c| js_sys::Reflect::get(&c, &"prototype".into()))
        .unwrap_or(JsValue::UNDEFINED);
    has(&global, "MediaRecorder") && has(&canvas, "captureStream")
}

type Done = Box<dyn Fn(Option<String>)>;

struct State {
    frame: HtmlCanvasElement,
    ctx: CanvasRenderingContext2d,
    stream: MediaStream,
    recorder: MediaRecorder,
    next_frame: f64,
    chunks: js_sys::Array,
    started: bool,
    canceled: bool,
    ending: bool,
    timer: Option<i32>,
    finish_timer: Option<i32>,
}

/// A recording in progress; `stop` ends it (downloading unless discarded).
#[derive(Clone)]
pub struct Clip {
    state: Rc<RefCell<State>>,
    sources: [HtmlCanvasElement; 2],
}

fn window() -> web_sys::Window {
    web_sys::window().expect("window")
}

fn timeout(f: impl FnOnce() + 'static, ms: i32) -> Option<i32> {
    window()
        .set_timeout_with_callback_and_timeout_and_arguments_0(Closure::once_into_js(f).unchecked_ref(), ms)
        .ok()
}

fn clear(id: Option<i32>) {
    if let Some(id) = id {
        window().clear_timeout_with_handle(id);
    }
}

impl State {
    fn close(&mut self) {
        clear(self.timer.take());
        clear(self.finish_timer.take());
        for t in self.stream.get_tracks() {
            if let Ok(t) = t.dyn_into::<web_sys::MediaStreamTrack>() {
                t.stop();
            }
        }
    }
}

fn finish(state: &Rc<RefCell<State>>) {
    let mut s = state.borrow_mut();
    if s.recorder.state() != RecordingState::Inactive {
        let _ = s.recorder.stop();
    }
    s.close();
}

/// The video's file: `replay-<start>s.webm` (or .mp4), downloaded.
fn download(chunks: &js_sys::Array, mime: &str, start: f64) -> Result<(), JsValue> {
    let first: web_sys::Blob = chunks.get(0).unchecked_into();
    let kind = if first.type_().is_empty() { mime.to_string() } else { first.type_() };
    let options = web_sys::BlobPropertyBag::new();
    options.set_type(&kind);
    let blob = web_sys::Blob::new_with_blob_sequence_and_options(chunks, &options)?;
    let url = web_sys::Url::create_object_url_with_blob(&blob)?;
    let a: web_sys::HtmlAnchorElement = window().document().ok_or("no document")?.create_element("a")?.unchecked_into();
    a.set_href(&url);
    a.set_download(&format!("replay-{start:.1}s.{}", if kind.contains("mp4") { "mp4" } else { "webm" }));
    a.click();
    timeout(move || drop(web_sys::Url::revoke_object_url(&url)), 60_000);
    Ok(())
}

impl Clip {
    /// Starts recording `source` (the scene) and `overlay` (annotations).
    /// `done` gets an error message, or None after a download.
    pub fn start(source: &HtmlCanvasElement, overlay: &HtmlCanvasElement, start: f64, done: impl Fn(Option<String>) + 'static) -> Result<Clip, String> {
        let js = |e: JsValue| format!("{e:?}");
        let done: Rc<Done> = Rc::new(Box::new(done));
        let frame: HtmlCanvasElement = window().document().ok_or("no document")?.create_element("canvas").map_err(js)?.unchecked_into();
        let (sw, sh) = (f64::from(source.width().max(1)), f64::from(source.height().max(1)));
        let scale = (1920.0 / sw).min(1080.0 / sh).min(1.0);
        frame.set_width(((sw * scale / 2.0).floor() * 2.0).max(2.0) as u32);
        frame.set_height(((sh * scale / 2.0).floor() * 2.0).max(2.0) as u32);
        // A CPU-backed capture surface, so encoders can read WebGPU frames
        // even on software graphics.
        let attributes = web_sys::ContextAttributes2d::new();
        attributes.set_alpha(false);
        attributes.set_will_read_frequently(true);
        let ctx: CanvasRenderingContext2d = frame
            .get_context_with_context_options("2d", &attributes)
            .map_err(js)?
            .ok_or("Video canvas unavailable")?
            .unchecked_into();
        // Capture on canvas changes. A timer and a manual request on
        // every draw would give the encoder two clocks.
        let stream = frame.capture_stream().map_err(js)?;
        let mime = ["video/webm;codecs=vp8", "video/webm", "video/mp4"].into_iter().find(|t| MediaRecorder::is_type_supported(t));
        let options = web_sys::MediaRecorderOptions::new();
        if let Some(m) = mime {
            options.set_mime_type(m);
        }
        options.set_video_bits_per_second(8_000_000);
        let recorder = match MediaRecorder::new_with_media_stream_and_media_recorder_options(&stream, &options) {
            Ok(r) => r,
            Err(e) => {
                stream.get_tracks().for_each(&mut |t, _, _| t.unchecked_into::<web_sys::MediaStreamTrack>().stop());
                return Err(js(e));
            }
        };
        let state = Rc::new(RefCell::new(State {
            frame,
            ctx,
            stream,
            recorder: recorder.clone(),
            next_frame: 0.,
            chunks: js_sys::Array::new(),
            started: false,
            canceled: false,
            ending: false,
            timer: None,
            finish_timer: None,
        }));
        let s = state.clone();
        recorder.set_onstart(Some(Closure::<dyn Fn()>::new(move || s.borrow_mut().started = true).into_js_value().unchecked_ref()));
        let s = state.clone();
        recorder.set_ondataavailable(Some(
            Closure::<dyn Fn(web_sys::BlobEvent)>::new(move |e: web_sys::BlobEvent| {
                if let Some(d) = e.data().filter(|d| d.size() > 0.0) {
                    s.borrow().chunks.push(&d);
                }
            })
            .into_js_value()
            .unchecked_ref(),
        ));
        let clip = Clip { state: state.clone(), sources: [source.clone(), overlay.clone()] };
        let (c, d) = (clip.clone(), done.clone());
        recorder.set_onerror(Some(
            Closure::<dyn Fn()>::new(move || {
                if !c.state.borrow().canceled {
                    d(Some("Recording failed".into()));
                }
                c.stop(true);
            })
            .into_js_value()
            .unchecked_ref(),
        ));
        let s = state.clone();
        recorder.set_onstop(Some(
            Closure::<dyn Fn()>::new(move || {
                let mut st = s.borrow_mut();
                st.close();
                if st.canceled {
                    return;
                }
                if st.chunks.length() == 0 {
                    drop(st);
                    return done(Some("No frames captured".into()));
                }
                let result = download(&st.chunks, &st.recorder.mime_type(), start);
                drop(st);
                done(result.err().map(|e| format!("Could not save clip · {e:?}")));
            })
            .into_js_value()
            .unchecked_ref(),
        ));
        if let Err(e) = recorder.start_with_time_slice(1000) {
            state.borrow_mut().close();
            return Err(js(e));
        }
        let c = clip.clone();
        let timer = timeout(move || c.stop(false), MAX_MS);
        state.borrow_mut().timer = timer;
        Ok(clip)
    }

    /// Ends the clip: downloads it (after the last frame arrives), or
    /// throws it away with `discard`.
    pub fn stop(&self, discard: bool) {
        let mut s = self.state.borrow_mut();
        s.canceled |= discard;
        if s.ending && !discard {
            return;
        }
        s.ending = true;
        clear(s.timer.take());
        if discard {
            drop(s);
            return finish(&self.state);
        }
        clear(s.finish_timer.take());
        let st = self.state.clone();
        if s.started {
            s.finish_timer = timeout(move || finish(&st), 200);
        } else {
            // On software GPUs the encoder can start after playback ended:
            // give the last sample time to arrive, bounded if startup fails.
            let late = self.state.clone();
            s.recorder.set_onstart(Some(
                Closure::<dyn Fn()>::new(move || {
                    let st = late.clone();
                    let mut l = late.borrow_mut();
                    l.started = true;
                    clear(l.finish_timer.take());
                    l.finish_timer = timeout(move || finish(&st), 200);
                })
                .into_js_value()
                .unchecked_ref(),
            ));
            s.finish_timer = timeout(move || finish(&st), 4000);
        }
    }

    /// Copies the frame just drawn (call right after the scene draws).
    pub fn draw(&self, now: f64, drive: &Drive, frame: &Frame, wall_overlap: bool) {
        let mut s = self.state.borrow_mut();
        let [source, overlay] = &self.sources;
        if now < s.next_frame || s.ending || s.recorder.state() != RecordingState::Recording || source.width() == 0 || source.height() == 0 {
            return;
        }
        // Copy at most once per ~60 Hz refresh, allowing for rounded
        // animation timestamps. Never catch up with a burst of copies.
        s.next_frame = now + 16.;
        let (fw, fh) = (f64::from(s.frame.width()), f64::from(s.frame.height()));
        let (sw, sh) = (f64::from(source.width()), f64::from(source.height()));
        let ratio = (fw / sw).min(fh / sh);
        let (w, h) = (ratio * sw, ratio * sh);
        s.ctx.set_fill_style_str("#0f192a");
        s.ctx.fill_rect(0.0, 0.0, fw, fh);
        for c in [source, overlay] {
            let _ = s.ctx.draw_image_with_html_canvas_element_and_dw_and_dh(c, (fw - w) / 2.0, (fh - h) / 2.0, w, h);
        }
        if frame.layers.has(Layer::Instruments) {
            s.ctx.save();
            let _ = s.ctx.translate((fw - w) / 2., (fh - h) / 2.);
            instruments(&s.ctx, drive, frame, wall_overlap, w, h);
            s.ctx.restore();
        }
    }
}

/// Use the timestamp of the frame being copied. The page's DOM readings
/// refresh independently and can still belong to the previous frame.
fn instruments(ctx: &CanvasRenderingContext2d, drive: &Drive, f: &Frame, wall_overlap: bool, w: f64, h: f64) {
    const WHITE: &str = "#f8fbff";
    const SOFT: &str = "#c1cfdf";
    const BLUE: &str = "#76cbff";
    let scale = (w / 390.).min(h / 390.).min(2.);
    let _ = ctx.scale(scale, scale);
    let (w, h) = (w / scale, h / scale);
    let panel = |x, y, width, height| {
        ctx.set_fill_style_str("rgba(8, 19, 32, 0.84)");
        ctx.begin_path();
        if ctx.round_rect_with_f64(x, y, width, height, 11.).is_ok() { ctx.fill(); }
        else { ctx.fill_rect(x, y, width, height); }
    };
    let text = |s: &str, x, y, width, size: i32, color: &str| {
        ctx.set_fill_style_str(color);
        ctx.set_font(&format!("600 {size}px system-ui, sans-serif"));
        let _ = ctx.fill_text_with_max_width(s, x, y, width);
    };
    let t = f.time;
    let log = drive.log();
    let fsd = log.engaged.index_at(t).map(|i| *log.engaged.value(i) == 1);
    let brakes = log.brakes.sample(t) == Some(&true);
    let speed = shown_speed(&log, t, true).map_or_else(|| "—".to_owned(), |v| format!("{:.1}", v.abs()));
    let gear = drive.gear_at(t).unwrap_or("—");
    panel(12., 12., 160., 56.);
    ctx.set_text_align("center");
    text(&speed, 55., 42., 73., if speed.len() > 4 { 23 } else { 26 }, WHITE);
    text("km/h", 55., 58., 55., 11, SOFT);
    ctx.set_text_align("left");
    ctx.set_fill_style_str("#ffffff38");
    ctx.fill_rect(96., 22., 1., 36.);
    text(gear, 107., 35., 15., 15, WHITE);
    if brakes { text("Brake", 126., 35., 38., 10, "#ffad89"); }
    if let Some(on) = fsd {
        text(if on { "FSD" } else { "Manual" }, 107., 55., 55., 12, if on { BLUE } else { WHITE });
    }

    if f.layers.has(Layer::Route) {
        if let Some(p) = readout(&log, t, true) {
            let when = p.horizon.map_or_else(|| p.label.to_owned(), |h| format!("{} · {h}", p.label));
            panel(w - 144., 12., 132., 56.);
            text(&when, w - 131., 34., 108., 13, if fsd == Some(true) { BLUE } else { SOFT });
            text(&p.distance, w - 131., 55., 108., 16, WHITE);
        } else if log.forecasts.index_at(t).is_some() {
            panel(w - 144., 12., 132., 34.);
            text("No forecast", w - 131., 34., 108., 13, SOFT);
        }
    }
    let warning = drive.traffic_warning(t);
    let unknown = f.layers.has(Layer::ParkAssist) && drive.clearance_unknown(t);
    let signal = f.layers.has(Layer::SignalsOnly);
    let mismatch = wall_overlap && warning.is_none() && !signal;
    let scene = if signal { "Signals only" } else if mismatch { "Plan crosses estimated wall" } else { "Estimated scene" };
    // System fonts differ on phones and desktops. Size the strip to
    // the actual glyphs so an alert can never touch the scene label.
    let status = warning.or(unknown.then_some("Clearance unknown"));
    ctx.set_font("600 12px system-ui, sans-serif");
    let width = |s| ctx.measure_text(s).map_or(150., |m| m.width().ceil());
    let right = status.map_or(0., |s| width(s).min(150.) + 22.);
    let left = width(scene).min(w - 46. - right);
    panel(12., h - 43., left + right + 22., 31.);
    text(scene, 23., h - 23., left, 12, if mismatch { "#ffdf9b" } else { SOFT });
    if let Some(detail) = status {
        ctx.set_fill_style_str("#ffffff38");
        ctx.fill_rect(34. + left, h - 35., 1., 15.);
        text(detail, 45. + left, h - 23., right - 22., 12, if warning.is_some() { "#ffad89" } else { WHITE });
    }
}
