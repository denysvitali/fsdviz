//! Paints a roadside off the drawing thread: in the browser only the next
//! recorded one, on a spare decoder, natively on a thread of its own. The
//! result belongs to that exact state, so a seek or map change discards it too.
#[cfg(any(test, target_arch = "wasm32"))]
use super::verge::SIZE;
use super::verge::{Mask, Raster};
use crate::analysis::barriers::outline::Lip;
#[cfg(target_arch = "wasm32")]
use std::{cell::Cell, rc::Rc};
#[cfg(not(target_arch = "wasm32"))]
use std::sync::{mpsc, OnceLock};

type Lines = Vec<Vec<Lip>>;
#[cfg(target_arch = "wasm32")]
type Reply = Rc<Cell<Option<Mask>>>;
#[cfg(not(target_arch = "wasm32"))]
type Reply = mpsc::Receiver<Vec<[u8; 4]>>;

pub(super) struct Pending {
    pub edges: Lines,
    pub onward: Lines,
    pub ready: Reply,
}

impl Pending {
    /// The mask once it is painted.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn poll(&self) -> Option<Mask> {
        self.ready.try_recv().ok().map(Into::into)
    }

    /// In the browser playback never waits for a slow or failed worker. The
    /// native thread has a head start on painting it here.
    pub fn finish(self, known: &[i8]) -> Mask {
        #[cfg(target_arch = "wasm32")]
        let ready = self.ready.take();
        #[cfg(not(target_arch = "wasm32"))]
        let ready = self.ready.recv().ok().map(Mask::from);
        ready.unwrap_or_else(|| Raster::new(&self.edges, &self.onward).finish(known))
    }
}

#[cfg(any(test, target_arch = "wasm32"))]
fn encode(edges: &[Vec<Lip>], onward: &[Vec<Lip>], known: &[i8]) -> Option<Vec<u8>> {
    if known.len() != SIZE * SIZE { return None; }
    let mut bytes = bincode::serde::encode_to_vec((edges, onward), bincode::config::standard()).ok()?;
    bytes.extend_from_slice(bytemuck::cast_slice(known));
    Some(bytes)
}

#[cfg(any(test, target_arch = "wasm32"))]
fn paint(bytes: &[u8]) -> Option<Mask> {
    let (lines, cells) = bytes.split_at(bytes.len().checked_sub(SIZE * SIZE)?);
    let config = bincode::config::standard().with_limit::<{ 4 << 20 }>();
    let ((edges, onward), used) = bincode::serde::decode_from_slice::<(Lines, Lines), _>(lines, config).ok()?;
    if used != lines.len() { return None; }
    Some(Raster::new(&edges, &onward).finish(bytemuck::cast_slice(cells)))
}

#[cfg(target_arch = "wasm32")]
#[wasm_bindgen::prelude::wasm_bindgen(js_name = paintVerge)]
pub fn paint_verge(bytes: &[u8]) -> Result<Vec<u8>, wasm_bindgen::JsValue> {
    Ok(paint(bytes).ok_or("Invalid roadside data")?.as_flattened().to_vec())
}

#[cfg(target_arch = "wasm32")]
pub(super) fn submit(edges: &[Vec<Lip>], onward: &[Vec<Lip>], known: &[i8]) -> Option<Reply> {
    use js_sys::{Function, Promise, Uint8Array};
    use wasm_bindgen::{JsCast, JsValue};
    use wasm_bindgen_futures::{spawn_local, JsFuture};

    let hook = js_sys::Reflect::get(&js_sys::global(), &"__FSDVIZ_VERGE__".into()).ok()?.dyn_into::<Function>().ok()?;
    let request = Uint8Array::from(encode(edges, onward, known)?.as_slice());
    let promise = hook.call2(&JsValue::NULL, &wasm_bindgen::module(), &request).ok()?.dyn_into::<Promise>().ok()?;
    let reply = Reply::default();
    let weak = Rc::downgrade(&reply);
    spawn_local(async move {
        let Ok(data) = JsFuture::from(promise).await.and_then(|v| v.dyn_into::<Uint8Array>()) else { return };
        let Some(ready) = weak.upgrade() else { return };
        if data.length() as usize != SIZE * SIZE * 4 { return; }
        let mut mask: Mask = std::iter::repeat_n([0; 4], SIZE * SIZE).collect();
        data.copy_to(Rc::get_mut(&mut mask).unwrap().as_flattened_mut());
        ready.set(Some(mask));
    });
    Some(reply)
}

#[cfg(not(target_arch = "wasm32"))]
pub(super) fn submit(edges: &[Vec<Lip>], onward: &[Vec<Lip>], known: &[i8]) -> Option<Reply> {
    type Job = (Lines, Lines, Vec<i8>, mpsc::SyncSender<Vec<[u8; 4]>>);
    static JOBS: OnceLock<Option<mpsc::Sender<Job>>> = OnceLock::new();
    let jobs = JOBS.get_or_init(|| {
        let (jobs, rx) = mpsc::channel::<Job>();
        std::thread::Builder::new().name("roadside".into()).spawn(move || {
            for (edges, onward, known, reply) in rx {
                // Nobody waits for one that was discarded.
                let _ = reply.send(Raster::new(&edges, &onward).cells(&known));
            }
        }).ok().map(|_| jobs)
    });
    let (reply, ready) = mpsc::sync_channel(1);
    jobs.as_ref()?.send((edges.to_vec(), onward.to_vec(), known.to_vec(), reply)).ok()?;
    Some(ready)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::barriers::outline::Face;
    use glam::Vec2;

    #[test]
    fn worker_and_deadline_fallback_paint_the_same_mask() {
        let lip = |z| Lip { at: Vec2::new(0.125, z), height: 0.18, sure: 0.6, kerb: 0.8, face: Face::Edge, ..Lip::default() };
        let edges = vec![vec![lip(-12.), lip(0.)]];
        let onward = vec![vec![lip(0.), lip(3.), lip(6.)]];
        let known: Vec<_> = (0..SIZE * SIZE).map(|i| (i % 255) as i8).collect();
        let request = encode(&edges, &onward, &known).unwrap();
        let reference = Raster::new(&edges, &onward).finish(&known);
        let answer = paint(&request).unwrap();
        assert!(answer == reference);
        let job = |ready| Pending { edges: edges.clone(), onward: onward.clone(), ready };
        assert!(job(submit(&edges, &onward, &known).unwrap()).finish(&known) == reference);
        // The thread died.
        let (reply, dead) = mpsc::channel();
        drop(reply);
        assert!(job(dead).finish(&known) == reference);
        assert!(encode(&edges, &onward, &known[1..]).is_none());
        assert!(paint(&request[..request.len() - 1]).is_none());
        assert!(paint(&[]).is_none());
    }
}
