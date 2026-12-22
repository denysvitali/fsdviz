//! Clip recording (clip.ts): mirrors only the rendered scene and its
//! annotations into a capture canvas and records it with MediaRecorder,
//! until playback pauses or 60 s pass, then downloads the video. The file
//! name, GPS route, controls and dashboard stay out of the clip.
use std::cell::RefCell;
use std::rc::Rc;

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
        let stream = frame.capture_stream_with_frame_request_rate(30.0).map_err(js)?;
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
    pub fn draw(&self) {
        let s = self.state.borrow();
        let [source, overlay] = &self.sources;
        if s.ending || s.recorder.state() != RecordingState::Recording || source.width() == 0 || source.height() == 0 {
            return;
        }
        let (fw, fh) = (f64::from(s.frame.width()), f64::from(s.frame.height()));
        let (sw, sh) = (f64::from(source.width()), f64::from(source.height()));
        let ratio = (fw / sw).min(fh / sh);
        let (w, h) = (ratio * sw, ratio * sh);
        s.ctx.set_fill_style_str("#0f192a");
        s.ctx.fill_rect(0.0, 0.0, fw, fh);
        for c in [source, overlay] {
            let _ = s.ctx.draw_image_with_html_canvas_element_and_dw_and_dh(c, (fw - w) / 2.0, (fh - h) / 2.0, w, h);
        }
        if let Ok(track) = s.stream.get_video_tracks().get(0).dyn_into::<web_sys::CanvasCaptureMediaStreamTrack>() {
            track.request_frame();
        }
    }
}
