use super::packs::{parse_url, Packs};
use super::{Fetched, MapSource, RequestId};
use js_sys::{Promise, Reflect, Uint8Array};
use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::ops::Range;
use std::rc::{Rc, Weak};
use wasm_bindgen::prelude::*;
use wasm_bindgen_futures::{spawn_local, JsFuture};
use web_sys::{
    AbortController, Headers, ReadableStreamDefaultReader, ReferrerPolicy, RequestCache,
    RequestCredentials, RequestInit, Response,
};

#[wasm_bindgen]
extern "C" {
    // Global in a page and in a worker alike.
    #[wasm_bindgen(js_name = fetch)]
    fn fetch(url: &str, init: &RequestInit) -> Promise;
}

/// Share observed pack indices across [`Http`] instances on the same thread
/// (e.g. a [`crate::Map`] and its [`crate::Ahead`] look-ahead).
fn shared_packs(base: &str, channel: &str) -> Rc<Packs> {
    thread_local! {
        static SHARED: RefCell<HashMap<(String, String), Weak<Packs>>> = RefCell::default();
    }
    SHARED.with(|map| {
        let mut map = map.borrow_mut();
        map.retain(|_, weak| weak.strong_count() > 0);
        let key = (base.to_owned(), channel.to_owned());
        if let Some(packs) = map.get(&key).and_then(Weak::upgrade) {
            return packs;
        }
        let packs = Rc::new(Packs::new(channel));
        map.insert(key, Rc::downgrade(&packs));
        packs
    })
}

/// A store on a web server, either loose files or a seekable `.fsdmap` release.
pub struct Http {
    base: String,
    packs: Option<Rc<Packs>>,
    running: HashMap<RequestId, AbortController>,
    damaged: HashSet<String>,
    done: Rc<RefCell<Vec<(RequestId, Fetched)>>>,
}

impl Http {
    /// `base` may be relative to the page, or point to `<channel>.fsdmap`.
    pub fn new(base: &str) -> Self {
        let (base, channel) = parse_url(base);
        let packs = channel.map(|ch| shared_packs(&base, ch));
        Self {
            base,
            packs,
            running: HashMap::new(),
            damaged: HashSet::new(),
            done: Rc::default(),
        }
    }
}

fn content_range_ok(response: &Response, expected: &Range<u32>) -> bool {
    let Ok(Some(value)) = response.headers().get("content-range") else {
        // Cross-origin servers may not expose Content-Range via CORS.
        return true;
    };
    value
        .strip_prefix(&format!("bytes {}-{}/", expected.start, expected.end - 1))
        .is_some()
}

/// All of it, or only one byte of what the browser is to `keep`.
async fn read(
    url: String,
    init: RequestInit,
    max: u32,
    keep: bool,
    range: Option<Range<u32>>,
) -> Result<Fetched, JsValue> {
    let response: Response = JsFuture::from(fetch(&url, &init)).await?.dyn_into()?;
    if matches!(response.status(), 403 | 404 | 410) {
        return Ok(Fetched::Missing);
    }
    let ok = match &range {
        Some(expected) => response.status() == 206 && content_range_ok(&response, expected),
        None => response.ok(),
    };
    let Some(body) = response.body().filter(|_| ok) else {
        return Ok(Fetched::Failed);
    };
    let expected = range.as_ref().map(|r| r.len());
    let limit = expected.map_or(max as usize, |len| len.min(max as usize));
    let reader: ReadableStreamDefaultReader = body.get_reader().dyn_into()?;
    let mut bytes = Vec::new();
    let mut end = 0;
    loop {
        let chunk = JsFuture::from(reader.read()).await?;
        if Reflect::get(&chunk, &"done".into())?.is_truthy() {
            if expected.is_some_and(|want| end != want) {
                return Ok(Fetched::Failed);
            }
            return Ok(Fetched::Bytes(bytes));
        }
        let chunk: Uint8Array = Reflect::get(&chunk, &"value".into())?.dyn_into()?;
        let at = end;
        end += chunk.length() as usize;
        if end > limit {
            // The caller aborts the rest.
            return Ok(Fetched::Failed);
        }
        if keep {
            bytes.resize(1, 0);
        } else {
            bytes.resize(end, 0);
            chunk.copy_to(&mut bytes[at..]);
        }
        // Else megabytes wait for the garbage collector, where there is a
        // transfer().
        let _ = chunk.buffer().transfer_with_length(0);
    }
}

impl Http {
    fn ask(&mut self, request: RequestId, path: &str, max: u32, keep: bool) {
        let (url, range) = if let Some(packs) = &self.packs {
            if let Some(file) = packs.metadata(path) {
                (format!("{}{file}", self.base), None)
            } else {
                let Some(span) = packs.span(path) else {
                    self.done.borrow_mut().push((request, Fetched::Missing));
                    return;
                };
                if span.bytes.is_empty() || span.bytes.len() > max as usize {
                    self.done.borrow_mut().push((request, Fetched::Failed));
                    return;
                }
                (format!("{}{}", self.base, span.asset), Some(span.bytes))
            }
        } else {
            (format!("{}{path}", self.base), None)
        };

        let init = RequestInit::new();
        // The address of the page is none of the host's business.
        init.set_credentials(RequestCredentials::Omit);
        init.set_referrer_policy(ReferrerPolicy::NoReferrer);
        let _ = Reflect::set(&init, &"priority".into(), &if keep { "low" } else { "auto" }.into());
        // Everything but a channel is named by its hash and never changes.
        init.set_cache(if self.damaged.remove(path) {
            RequestCache::Reload
        } else if path.starts_with("channels/") {
            RequestCache::NoCache
        } else {
            RequestCache::ForceCache
        });
        if let Some(r) = &range {
            let Ok(headers) = Headers::new() else {
                self.done.borrow_mut().push((request, Fetched::Failed));
                return;
            };
            if headers.set("Range", &format!("bytes={}-{}", r.start, r.end - 1)).is_err() {
                self.done.borrow_mut().push((request, Fetched::Failed));
                return;
            }
            init.set_headers(&headers);
        }
        let abort = AbortController::new().ok();
        init.set_signal(abort.as_ref().map(|a| a.signal()).as_ref());
        let done = self.done.clone();
        let packs = self.packs.clone();
        let observe_path = (!keep && packs.is_some()).then(|| path.to_owned());
        let stop = abort.clone();
        spawn_local(async move {
            let fetched = read(url, init, max, keep, range).await.unwrap_or(Fetched::Failed);
            if fetched == Fetched::Failed {
                if let Some(a) = stop {
                    a.abort();
                }
            }
            if let (Some(packs), Some(path), Fetched::Bytes(bytes)) = (&packs, &observe_path, &fetched) {
                if !bytes.is_empty() {
                    packs.observe(path, bytes);
                }
            }
            done.borrow_mut().push((request, fetched));
        });
        self.running.extend(abort.map(|a| (request, a)));
    }
}

impl MapSource for Http {
    fn start(&mut self, request: RequestId, path: &str, max: u32) {
        self.ask(request, path, max, false);
    }

    /// Reading it to the end is what puts it into the browser's cache.
    fn warm(&mut self, request: RequestId, path: &str, max: u32) {
        self.ask(request, path, max, true);
    }

    fn cancel(&mut self, request: RequestId) {
        if let Some(abort) = self.running.remove(&request) {
            abort.abort();
        }
    }

    fn poll(&mut self, done: &mut Vec<(RequestId, Fetched)>) {
        for result in self.done.borrow_mut().drain(..) {
            self.running.remove(&result.0);
            done.push(result);
        }
    }

    fn distrust(&mut self, path: &str) {
        self.damaged.insert(path.to_owned());
    }
}

impl Drop for Http {
    fn drop(&mut self) {
        self.running.values().for_each(AbortController::abort);
    }
}
