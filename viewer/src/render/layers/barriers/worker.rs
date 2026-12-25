//! Only the next recorded roadside can go to a spare decoder. The result
//! belongs to that exact state, so a seek or map change discards it too.
use super::verge::{Mask, Raster, SIZE};
use crate::analysis::barriers::outline::Lip;
use std::cell::Cell;
use std::rc::Rc;

type Lines = Vec<Vec<Lip>>;
type Reply = Rc<Cell<Option<Mask>>>;

pub(super) struct Pending {
    pub edges: Lines,
    pub onward: Lines,
    pub ready: Reply,
}

impl Pending {
    /// Playback never waits for a slow or failed worker.
    pub fn finish(self, known: &[i8]) -> Mask {
        self.ready.take().unwrap_or_else(|| Raster::new(&self.edges, &self.onward).finish(known))
    }
}

fn encode(edges: &[Vec<Lip>], onward: &[Vec<Lip>], known: &[i8]) -> Option<Vec<u8>> {
    if known.len() != SIZE * SIZE { return None; }
    let mut bytes = bincode::serde::encode_to_vec((edges, onward), bincode::config::standard()).ok()?;
    bytes.extend_from_slice(bytemuck::cast_slice(known));
    Some(bytes)
}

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
        let job = |answer| Pending { edges: edges.clone(), onward: onward.clone(), ready: Rc::new(Cell::new(answer)) };
        let done = job(Some(answer.clone())).finish(&known);
        assert!(Rc::ptr_eq(&done, &answer));
        assert!(job(None).finish(&known) == reference);
        assert!(encode(&edges, &onward, &known[1..]).is_none());
        assert!(paint(&request[..request.len() - 1]).is_none());
        assert!(paint(&[]).is_none());
    }
}
