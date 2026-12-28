use super::{Fetched, MapSource, RequestId};
use js_sys::{Promise, Reflect, Uint8Array};
use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::rc::Rc;
use wasm_bindgen::prelude::*;
use wasm_bindgen_futures::{spawn_local, JsFuture};
use web_sys::{AbortController, ReadableStreamDefaultReader, ReferrerPolicy, RequestCache, RequestCredentials, RequestInit, Response};

#[wasm_bindgen]
extern "C" {
    // Global in a page and in a worker alike.
    #[wasm_bindgen(js_name = fetch)]
    fn fetch(url: &str, init: &RequestInit) -> Promise;
}

/// A store on a web server.
pub struct Http {
    base: String,
    running: HashMap<RequestId, AbortController>,
    damaged: HashSet<String>,
    done: Rc<RefCell<Vec<(RequestId, Fetched)>>>,
}

impl Http {
    /// `base` may be relative to the page.
    pub fn new(base: &str) -> Self {
        Self { base: format!("{}/", base.trim_end_matches('/')), running: HashMap::new(), damaged: HashSet::new(), done: Rc::default() }
    }
}

/// All of it, or only one byte of what the browser is to `keep`.
async fn read(url: String, init: RequestInit, max: u32, keep: bool) -> Result<Fetched, JsValue> {
    let response: Response = JsFuture::from(fetch(&url, &init)).await?.dyn_into()?;
    if matches!(response.status(), 403 | 404 | 410) {
        return Ok(Fetched::Missing);
    }
    let Some(body) = response.body().filter(|_| response.ok()) else { return Ok(Fetched::Failed) };
    let reader: ReadableStreamDefaultReader = body.get_reader().dyn_into()?;
    let mut bytes = Vec::new();
    let mut end = 0;
    loop {
        let chunk = JsFuture::from(reader.read()).await?;
        if Reflect::get(&chunk, &"done".into())?.is_truthy() {
            return Ok(Fetched::Bytes(bytes));
        }
        let chunk: Uint8Array = Reflect::get(&chunk, &"value".into())?.dyn_into()?;
        let at = end;
        end += chunk.length() as usize;
        if end > max as usize {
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
        let abort = AbortController::new().ok();
        init.set_signal(abort.as_ref().map(|a| a.signal()).as_ref());
        let (url, done) = (format!("{}{path}", self.base), self.done.clone());
        let stop = abort.clone();
        spawn_local(async move {
            let fetched = read(url, init, max, keep).await.unwrap_or(Fetched::Failed);
            if fetched == Fetched::Failed {
                if let Some(a) = stop {
                    a.abort();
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
