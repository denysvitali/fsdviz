//! JavaScript entry points (wasm-bindgen).
use wasm_bindgen::prelude::*;
use crate::render::trace;

/// Mounts the viewer UI into `element` (the website's #root, or a container
/// in the car's dashboard). Safe to call once per element. `options` (all
/// optional) opens a remote recording on mount, like Replay's props:
/// `{ name, follow }` for a file of the car's FSD recorder (`follow` keeps
/// reading while it is written), or `{ url }` for any URL; `apiBase` and
/// `token` reach the car's API. `example` is a recording the start page
/// offers to open. `firmware: true` says that
/// `__FSDVIZ_MODEL__` serves the car's own models (render/assets.rs).
#[wasm_bindgen]
pub fn mount(element: web_sys::HtmlElement, options: Option<js_sys::Object>) {
    console_error_panic_hook::set_once();
    let text = |k: &str| {
        let o = options.as_ref()?;
        js_sys::Reflect::get(o, &k.into()).ok()?.as_string().filter(|s| !s.is_empty())
    };
    let flag = |k: &str| {
        options.as_ref().and_then(|o| js_sys::Reflect::get(o, &k.into()).ok()).is_some_and(|v| v.is_truthy())
    };
    let explorer = flag("explorer");
    let follow = flag("follow");
    crate::render::assets::set_firmware(flag("firmware"));
    let remote = match (text("name"), text("url")) {
        (Some(name), _) => Some(crate::ui::Remote::Recorder { name, follow }),
        (None, Some(url)) => Some(crate::ui::Remote::Url(url)),
        (None, None) => None,
    };
    let api = crate::ui::Api { base: text("apiBase").unwrap_or_default(), token: text("token").unwrap_or_default() };
    let example = text("example");
    leptos::mount::mount_to(element, move || {
        use leptos::prelude::*;
        provide_context(crate::ui::Explorer(explorer));
        view! { <crate::ui::App remote=remote.clone() api=api.clone() example=example.clone() /> }
    })
    .forget();
}

/// Bytes of WebAssembly memory (it only grows), for memory checks.
#[wasm_bindgen(js_name = wasmMemory)]
pub fn wasm_memory() -> f64 {
    use wasm_bindgen::JsCast;
    let memory: js_sys::WebAssembly::Memory = wasm_bindgen::memory().unchecked_into();
    memory.buffer().unchecked_into::<js_sys::ArrayBuffer>().byte_length() as f64
}

/// Starts or stops timing the stages of a frame (render/trace.rs), by
/// `clock` if given, and showing them in the profiler.
#[wasm_bindgen(js_name = traceFrames)]
pub fn trace_frames(on: bool, clock: Option<js_sys::Function>) {
    trace::set_clock(clock);
    trace::enable(trace::Reader::Page, on);
    trace::take();
}

/// `{ frames, stages: [{ name, ms, worst }] }` since the last call.
#[wasm_bindgen(js_name = takeTrace)]
pub fn take_trace() -> String {
    let r = trace::take();
    let stages: Vec<_> = r.stages.iter().map(|s| serde_json::json!({ "name": s.name, "ms": s.ms, "worst": s.worst })).collect();
    serde_json::json!({ "frames": r.frames, "stages": stages }).to_string()
}

/// What the map does (render/world.rs `status`), empty without one. Only while
/// frames are traced.
#[wasm_bindgen(js_name = mapStatus)]
pub fn map_status() -> String {
    crate::render::layers::world::STATUS.with_borrow(Clone::clone)
}

/// Worker entry point for a single FSDLOG block including its header.
#[wasm_bindgen(js_name = expandBlock)]
pub fn expand_block(data: &[u8]) -> Result<Vec<u8>, JsValue> {
    use crate::log::block::{Block, HEADER};
    let header = data.get(..HEADER).ok_or("Missing block header")?;
    let block = Block::parse(header, HEADER as u64, 0)?;
    if data.len() != HEADER + block.stored {
        return Err("Invalid block length".into());
    }
    thread_local! {
        static DECODER: std::cell::RefCell<crate::log::block::Decoder> = Default::default();
    }
    Ok(DECODER.with_borrow_mut(|state| block.expand_with(&data[HEADER..], state))?)
}
