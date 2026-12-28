//! Decoding in a Web Worker. It has a memory of its own, so jobs and answers
//! cross as bytes: a render tile as its [`Wire`] says, anything else as the
//! checked Protocol Buffers message.
use crate::decode::render;
#[cfg(any(test, target_arch = "wasm32"))]
use crate::decode::{parse, Done, Job};
#[cfg(any(test, target_arch = "wasm32"))]
use crate::map::What;
use crate::Build;
#[cfg(any(test, target_arch = "wasm32"))]
use map_format::object::Error;
use map_format::proto::{Object, SemanticTile};
use map_format::{Message, TileId};

/// Crosses from the worker in a form that is quick to read.
pub trait Wire: Build {
    fn write(&self, out: &mut Vec<u8>);
    fn read(bytes: Vec<u8>) -> Option<Self>;
    /// Drops what the host never asks a semantic tile for. A whole one takes
    /// longer to read than a frame lasts.
    fn trim(_tile: &mut SemanticTile) {}
}

/// Size, raw size and tile, then the hash.
const HEAD: usize = 5 * 4 + 32;
/// In place of a level: a message to hand on, or a semantic tile to trim.
const OTHER: u32 = u32::MAX;
const TRIM: u32 = OTHER - 1;

#[cfg(any(test, target_arch = "wasm32"))]
pub fn request(job: &Job, trim: bool) -> Vec<u8> {
    let [z, x, y] = match job.what {
        What::Render(id) => [id.z.into(), id.x, id.y],
        What::Semantic(_) if trim => [TRIM, 0, 0],
        _ => [OTHER, 0, 0],
    };
    let mut out = Vec::with_capacity(HEAD + job.bytes.len());
    for v in [job.object.size, job.object.raw, z, x, y] {
        out.extend(v.to_le_bytes());
    }
    out.extend(&job.object.sha256);
    out.extend(&job.bytes);
    out
}

/// What the worker makes of a message. Empty if it is damaged.
pub fn answer<T: Wire>(request: &[u8]) -> Vec<u8> {
    let Some((head, bytes)) = request.split_at_checked(HEAD) else { return vec![] };
    let word = |i: usize| u32::from_le_bytes(head[i * 4..][..4].try_into().unwrap());
    let object = Object { sha256: head[20..].to_vec(), size: word(0), raw: word(1) };
    if word(2) == OTHER {
        return object.unpack(bytes).unwrap_or_default();
    }
    if word(2) == TRIM {
        return object.open::<SemanticTile>(bytes).map(|mut tile| {
            T::trim(&mut tile);
            tile.encode_to_vec()
        }).unwrap_or_default();
    }
    let tile = u8::try_from(word(2)).ok().and_then(|z| TileId::new(z, word(3), word(4))).and_then(|id| render::<T>(id, &object, bytes).ok());
    let mut out = vec![];
    if let Some(tile) = tile {
        tile.write(&mut out);
    }
    out
}

#[cfg(any(test, target_arch = "wasm32"))]
pub fn read<T: Wire>(what: What, answer: Vec<u8>) -> Result<Done<T>, Error> {
    match what {
        _ if answer.is_empty() => Err(Error::Content("object")),
        What::Render(_) => T::read(answer).map(Done::Render).ok_or(Error::Content("answer")),
        _ => parse(what, &answer),
    }
}

#[cfg(target_arch = "wasm32")]
pub use page::Remote;

#[cfg(target_arch = "wasm32")]
mod page {
    use super::*;
    use js_sys::{Array, Uint8Array};
    use std::cell::RefCell;
    use std::collections::VecDeque;
    use std::rc::Rc;
    use wasm_bindgen::prelude::*;
    use web_sys::{MessageEvent, Worker};

    #[derive(Default)]
    struct Inbox {
        answers: VecDeque<Uint8Array>,
        broken: bool,
    }

    /// Bytes to copy at once.
    const PART: usize = 256 << 10;

    /// The page's end.
    pub struct Remote {
        worker: Worker,
        trim: bool,
        /// Asked and not answered, in order. Kept in case the worker breaks.
        jobs: VecDeque<Job>,
        inbox: Rc<RefCell<Inbox>>,
        /// The part of the first answer that is here.
        part: Vec<u8>,
        _heard: [Closure<dyn FnMut(MessageEvent)>; 2],
    }

    impl Remote {
        pub fn new(worker: Worker, trim: bool) -> Self {
            let inbox = Rc::<RefCell<Inbox>>::default();
            let (a, b) = (inbox.clone(), inbox.clone());
            let heard = [
                // Itself: `Uint8Array::new` would copy it.
                Closure::<dyn FnMut(MessageEvent)>::new(move |e: MessageEvent| a.borrow_mut().answers.push_back(e.data().dyn_into().unwrap_or_default())),
                Closure::<dyn FnMut(MessageEvent)>::new(move |_| b.borrow_mut().broken = true),
            ];
            worker.set_onmessage(Some(heard[0].as_ref().unchecked_ref()));
            worker.set_onerror(Some(heard[1].as_ref().unchecked_ref()));
            Self { worker, trim, jobs: VecDeque::new(), inbox, part: vec![], _heard: heard }
        }

        pub fn push(&mut self, job: Job) {
            let message = Uint8Array::from(&request(&job, self.trim)[..]);
            if self.worker.post_message_with_transfer(&message, &Array::of1(&message.buffer())).is_err() {
                self.inbox.borrow_mut().broken = true;
            }
            self.jobs.push_back(job);
        }

        /// Copies answers over while there is `time`. Large ones take some
        /// milliseconds and several calls.
        pub fn next(&mut self, time: impl Fn() -> bool) -> Option<(What, Vec<u8>)> {
            let mut inbox = self.inbox.borrow_mut();
            let answer = inbox.answers.front()?;
            let length = answer.length() as usize;
            self.part.reserve_exact(length - self.part.len());
            while self.part.len() < length {
                if !time() {
                    return None;
                }
                let (from, to) = (self.part.len(), (self.part.len() + PART).min(length));
                self.part.resize(to, 0);
                answer.subarray(from as u32, to as u32).copy_to(&mut self.part[from..]);
            }
            if let Some(answer) = inbox.answers.pop_front() {
                // Else tens of megabytes wait for the garbage collector. Older
                // browsers without transfer() leave them to it.
                let _ = answer.buffer().transfer_with_length(0);
            }
            Some((self.jobs.pop_front()?.what, std::mem::take(&mut self.part)))
        }

        /// The jobs left over, if the worker is no use.
        pub fn broken(&mut self) -> Option<VecDeque<Job>> {
            let inbox = self.inbox.borrow();
            (inbox.broken && inbox.answers.is_empty()).then(|| std::mem::take(&mut self.jobs))
        }
    }

    impl Drop for Remote {
        fn drop(&mut self) {
            self.worker.terminate();
            self.worker.set_onmessage(None);
            self.worker.set_onerror(None);
        }
    }
}
