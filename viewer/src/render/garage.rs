//! The visitor's own car model, kept in their browser (garage.js).
use js_sys::{Reflect, Uint8Array};
use wasm_bindgen::prelude::*;

#[wasm_bindgen(module = "/src/render/garage.js")]
extern "C" {
    #[wasm_bindgen(catch, js_name = putModel)]
    async fn put_model(name: &str, bytes: Uint8Array, flip: bool) -> Result<JsValue, JsValue>;
    #[wasm_bindgen(catch, js_name = getModel)]
    async fn get_model() -> Result<JsValue, JsValue>;
    #[wasm_bindgen(catch, js_name = deleteModel)]
    async fn delete_model() -> Result<JsValue, JsValue>;
}

/// The largest file accepted.
pub const MAX_BYTES: f64 = 64. * 1024. * 1024.;

fn failed(_: JsValue) -> String {
    "This browser could not access its storage".into()
}

struct Saved {
    name: String,
    bytes: Uint8Array,
    flip: bool,
}

async fn saved() -> Result<Option<Saved>, String> {
    let v = get_model().await.map_err(failed)?;
    let get = |k: &str| Reflect::get(&v, &k.into()).ok();
    if v.is_undefined() {
        return Ok(None);
    }
    Ok((|| Some(Saved {
        name: get("name")?.as_string()?,
        bytes: get("bytes")?.dyn_into().ok()?,
        flip: get("flip")?.is_truthy(),
    }))())
}

/// The saved file's name.
pub async fn name() -> Option<String> {
    saved().await.ok()?.map(|s| s.name)
}

pub async fn load() -> Result<Vec<u8>, String> {
    Ok(saved().await?.ok_or("No saved model")?.bytes.to_vec())
}

/// Whether the visitor turned the model around.
pub async fn flipped() -> bool {
    saved().await.ok().flatten().is_some_and(|s| s.flip)
}

/// Saves a file that parses. The previous model stays otherwise.
pub async fn save(file: &web_sys::File) -> Result<(), String> {
    if file.size() > MAX_BYTES {
        return Err("The model is larger than 64 MB".into());
    }
    let buffer = wasm_bindgen_futures::JsFuture::from(file.array_buffer()).await.map_err(|_| "Could not read the file")?;
    let bytes = Uint8Array::new(&buffer);
    super::glb::parse_custom(&bytes.to_vec(), false)?;
    put_model(&file.name(), bytes, false).await.map_err(failed)?;
    Ok(())
}

pub async fn turn() -> Result<(), String> {
    let s = saved().await?.ok_or("No saved model")?;
    put_model(&s.name, s.bytes, !s.flip).await.map_err(failed)?;
    Ok(())
}

pub async fn remove() -> Result<(), String> {
    delete_model().await.map(drop).map_err(failed)
}
