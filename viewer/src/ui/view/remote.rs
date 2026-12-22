//! Remote recordings (recording.ts): a file of the car's FSD recorder by
//! name, followed with HTTP range polling while it is being written, or
//! any URL. Records are re-read by range for the inspector and scans.
use std::rc::Rc;

use leptos::prelude::window;
use wasm_bindgen::{JsCast, JsValue};
use wasm_bindgen_futures::JsFuture;

use super::load::{js, sleep, Chunks, Fed, Loader};
use crate::render::frame::RecordFile;

/// What the page opens on mount (Replay's `name`/`follow` props).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Remote {
    /// A recording in the car's FSD recorder; `follow` keeps reading
    /// while the recorder writes it.
    Recorder { name: String, follow: bool },
    /// Any URL serving the file.
    Url(String),
}

impl Remote {
    /// The header's file name.
    pub fn label(&self) -> String {
        match self {
            Remote::Recorder { name, .. } => name.clone(),
            Remote::Url(url) => url.rsplit('/').find(|s| !s.is_empty()).unwrap_or(url).to_string(),
        }
    }
}

/// The car's API: base URL ("" when the page and API share an origin) and
/// the session token sent as `X-TC-Token` (src/api/client.ts).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Api {
    pub base: String,
    pub token: String,
}

fn get(v: &JsValue, k: &str) -> JsValue {
    js_sys::Reflect::get(v, &k.into()).unwrap_or(JsValue::UNDEFINED)
}

/// GET `url` uncached; `range` asks for bytes from `.0` up to `.1` inclusive.
async fn fetch(url: &str, range: Option<(u64, Option<u64>)>, token: Option<&str>) -> Result<web_sys::Response, String> {
    let init = web_sys::RequestInit::new();
    init.set_cache(web_sys::RequestCache::NoStore);
    let headers = js_sys::Object::new();
    if let Some((start, end)) = range {
        let value = format!("bytes={start}-{}", end.map_or(String::new(), |e| e.to_string()));
        let _ = js_sys::Reflect::set(&headers, &"Range".into(), &value.into());
    }
    if let Some(t) = token {
        let _ = js_sys::Reflect::set(&headers, &"X-TC-Token".into(), &t.into());
    }
    init.set_headers(&headers);
    let response = crate::render::frame::race_timeout(
        window().fetch_with_str_and_init(url, &init),
        30_000,
        "Network request timed out",
    )
    .await?;
    Ok(response.unchecked_into())
}

/// An API reply's JSON (client.ts `readReply`).
async fn api_json(api: &Api, path: &str) -> Result<JsValue, String> {
    let r = fetch(&format!("{}{path}", api.base), None, Some(&api.token)).await?;
    if r.status() == 401 {
        return Err("This link has expired: open the new one `server` printed.".into());
    }
    let body = JsFuture::from(r.text().map_err(js)?).await.map_err(js)?.as_string().unwrap_or_default();
    let Ok(data) = js_sys::JSON::parse(&body) else {
        return Err(if body.trim().is_empty() { format!("HTTP {}", r.status()) } else { body.trim().to_string() });
    };
    if !r.ok() {
        return Err(get(&data, "error").as_string().unwrap_or_else(|| format!("HTTP {}", r.status())));
    }
    Ok(data)
}

/// The recording's signed URL and current size from the file listing.
async fn entry(api: &Api, name: &str) -> Result<(String, u64, Option<String>), String> {
    let list = api_json(api, "/api/files/fsdlog").await?;
    let files: js_sys::Array = get(&list, "files").dyn_into().map_err(|_| "Unexpected file listing")?;
    let e = files
        .iter()
        .find(|f| get(f, "name").as_string().as_deref() == Some(name))
        .ok_or("Recording no longer available")?;
    let url = get(&e, "url").as_string().ok_or("Unexpected file listing")?;
    Ok((format!("{}{url}", api.base), get(&e, "bytes").as_f64().unwrap_or(0.0) as u64, get(&e, "modified").as_string()))
}

fn body(r: &web_sys::Response) -> Result<Chunks, String> {
    if !r.ok() {
        return Err(format!("Cannot read recording (HTTP {})", r.status()));
    }
    Ok(Chunks::new(&r.body().ok_or("Empty response")?))
}

fn content_length(r: &web_sys::Response) -> u64 {
    r.headers().get("Content-Length").ok().flatten().and_then(|v| v.parse().ok()).unwrap_or(0)
}

/// Streams `remote` into the loader. A recorder file being written is
/// re-read about once a second from where the last read ended, with a
/// fresh signed URL each time, and read one final time after it closes.
pub async fn read<C: Fn() -> bool>(remote: &Remote, api: &Api, loader: &mut Loader<C>) -> Result<Fed, String> {
    let (name, mut follow) = match remote {
        Remote::Url(url) => {
            let r = fetch(url, None, None).await?;
            let total = content_length(&r) as f64;
            return loader.feed(&mut body(&r)?, total, false).await;
        }
        Remote::Recorder { name, follow } => (name, *follow),
    };
    let closed = !follow;
    loop {
        if follow {
            let status = api_json(api, "/api/x/fsd-record").await?;
            follow = get(&status, "active").as_string().as_deref() == Some(name.as_str());
        }
        if !loader.current() {
            return Ok(Fed::Stopped);
        }
        let (url, bytes, modified) = entry(api, name).await?;
        if let Some(modified) = modified.filter(|_| closed) {
            let identity = format!("recorder:{}:{modified}:{name}", api.base);
            let read = async |offset, size| read_range(&url, offset, size).await.ok();
            if loader.cached(&identity, bytes, read).await {
                return Ok(Fed::End);
            }
            if !loader.current() {
                return Ok(Fed::Stopped);
            }
        }
        let received = loader.drive.received();
        if bytes < received {
            return Err("Recording shrank while streaming".into());
        }
        if bytes != received {
            let r = fetch(&url, (received > 0).then_some((received, None)), None).await?;
            let range = r.headers().get("Content-Range").ok().flatten();
            if received > 0 && (r.status() != 206 || range.is_some_and(|v| !v.starts_with(&format!("bytes {received}-")))) {
                if let Some(b) = r.body() {
                    let _ = b.cancel();
                }
                return Err("Recorder returned an unexpected byte range".into());
            }
            let total = (received + content_length(&r)).max(bytes) as f64;
            if loader.feed(&mut body(&r)?, total, follow).await? == Fed::Stopped {
                return Ok(Fed::Stopped);
            }
            if loader.drive.received() < bytes {
                return Err("Download ended early".into());
            }
        }
        if !follow {
            return Ok(Fed::End);
        }
        sleep(1000).await;
    }
}

/// Re-reads records by HTTP range (a fresh signed URL per read).
pub fn record_file(remote: &Remote, api: &Api) -> RecordFile {
    let (remote, api) = (remote.clone(), api.clone());
    RecordFile::remote(Rc::new(move |offset, size| {
        let (remote, api) = (remote.clone(), api.clone());
        Box::pin(async move {
            let url = match &remote {
                Remote::Url(url) => url.clone(),
                Remote::Recorder { name, .. } => entry(&api, name).await?.0,
            };
            read_range(&url, offset, size).await
        })
    }))
}

async fn read_range(url: &str, offset: u64, size: usize) -> Result<Vec<u8>, String> {
    let last = offset + (size as u64).max(1) - 1;
    let r = fetch(url, Some((offset, Some(last))), None).await?;
    let range = r.headers().get("Content-Range").ok().flatten();
    if r.status() != 206 || range.is_some_and(|s| !s.starts_with(&format!("bytes {offset}-{last}/"))) {
        if let Some(body) = r.body() {
            let _ = body.cancel();
        }
        return Err(format!("Range request failed (HTTP {})", r.status()));
    }
    let buffer = JsFuture::from(r.array_buffer().map_err(js)?).await.map_err(js)?;
    Ok(js_sys::Uint8Array::new(&buffer).to_vec())
}
