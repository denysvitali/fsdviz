//! Checks and decodes objects: on threads, in a Web Worker or a few
//! milliseconds per frame.
use crate::map::What;
use crate::Tile;
use map_format::object::Error;
use map_format::proto::{DebugTile, Object, RenderTile, SemanticTile, TileEntry, TileIndex};
use map_format::{Message, TileId};
use std::collections::VecDeque;
use std::panic::{catch_unwind, AssertUnwindSafe};

/// What a renderer makes of a tile before the frame that uploads it.
pub trait Build: Send + Sized + 'static {
    fn build(tile: Tile) -> Self;
    fn id(&self) -> TileId;
    /// Memory held.
    fn bytes(&self) -> u64;
}

impl Build for Tile {
    fn build(tile: Tile) -> Self {
        tile
    }

    fn id(&self) -> TileId {
        self.id
    }

    fn bytes(&self) -> u64 {
        self.bytes()
    }
}

pub struct Job {
    pub what: What,
    pub object: Object,
    pub bytes: Vec<u8>,
}

pub enum Done<T> {
    Index(Vec<TileEntry>),
    Render(T),
    Semantic(SemanticTile),
    Debug(DebugTile),
}

type Outcome<T> = (What, Result<Done<T>, Error>);

pub fn render<T: Build>(id: TileId, object: &Object, bytes: &[u8]) -> Result<T, Error> {
    // One form at a time: a heavy tile takes tens of megabytes in each.
    let tile = Tile::new(id, object.open::<RenderTile>(bytes)?)?;
    Ok(T::build(tile))
}

fn decode<T: Build>(Job { what, object, bytes }: &Job) -> Result<Done<T>, Error> {
    match *what {
        What::Render(id) => Ok(Done::Render(render(id, object, bytes)?)),
        _ => parse(*what, &object.unpack(bytes)?),
    }
}

/// Decodes all but a render tile.
pub fn parse<T>(what: What, raw: &[u8]) -> Result<Done<T>, Error> {
    fn message<M: Message + Default>(raw: &[u8]) -> Result<M, Error> {
        M::decode(raw).map_err(|_| Error::Protobuf)
    }
    let same = |ok| if ok { Ok(()) } else { Err(Error::Content("tile address")) };
    Ok(match what {
        What::Channel | What::Snapshot | What::Render(_) => return Err(Error::Content("object")),
        What::Index(_) => Done::Index(message::<TileIndex>(raw)?.tiles),
        What::Semantic(id) => {
            let tile: SemanticTile = message(raw)?;
            same((tile.x, tile.y) == (id.x, id.y))?;
            Done::Semantic(tile)
        }
        What::Debug(id) => {
            let tile: DebugTile = message(raw)?;
            same((tile.x, tile.y) == (id.x, id.y))?;
            Done::Debug(tile)
        }
    })
}

fn run<T: Build>(job: Job) -> Outcome<T> {
    // A lost thread would leave its tile waiting forever.
    let done = catch_unwind(AssertUnwindSafe(|| decode(&job))).unwrap_or(Err(Error::Content("object")));
    (job.what, done)
}

/// Where a [`crate::Map`] decodes.
pub struct Decoder<T>(Kind<T>);

enum Kind<T> {
    Inline(VecDeque<Job>, f64),
    #[cfg(not(target_arch = "wasm32"))]
    Threads(crate::pool::Pool<Job, Outcome<T>>),
    #[cfg(target_arch = "wasm32")]
    Worker(crate::remote::Remote, fn(What, Vec<u8>) -> Result<Done<T>, Error>),
}

/// Start nothing more in this frame after so long.
#[cfg(target_arch = "wasm32")]
const LIMIT_MS: f64 = 2.;

impl<T: Build> Decoder<T> {
    /// In `update`, where one tile can take far longer than a frame.
    pub fn inline(limit_ms: f64) -> Self {
        Self(Kind::Inline(VecDeque::new(), limit_ms))
    }

    #[cfg(not(target_arch = "wasm32"))]
    pub fn threads(count: usize) -> Self {
        Self(Kind::Threads(crate::pool::Pool::new(count.max(1), run)))
    }

    /// In a Web Worker that answers each message with [`crate::answer`], in
    /// order. Without it, should it break, inline. With `trim` semantic tiles
    /// hold no more than [`crate::Wire::trim`] leaves.
    #[cfg(target_arch = "wasm32")]
    pub fn worker(worker: web_sys::Worker, trim: bool) -> Self
    where
        T: crate::Wire,
    {
        Self(Kind::Worker(crate::remote::Remote::new(worker, trim), crate::remote::read))
    }

    pub(crate) fn push(&mut self, job: Job) {
        match &mut self.0 {
            Kind::Inline(jobs, _) => jobs.push_back(job),
            #[cfg(not(target_arch = "wasm32"))]
            Kind::Threads(pool) => pool.push(0, job),
            #[cfg(target_arch = "wasm32")]
            Kind::Worker(remote, _) => remote.push(job),
        }
    }

    pub(crate) fn poll(&mut self, mut done: impl FnMut(Outcome<T>)) {
        #[cfg(target_arch = "wasm32")]
        if let Kind::Worker(remote, _) = &mut self.0 {
            if let Some(jobs) = remote.broken() {
                self.0 = Kind::Inline(jobs, LIMIT_MS);
            }
        }
        let start = clock();
        match &mut self.0 {
            Kind::Inline(jobs, limit) => {
                while let Some(job) = jobs.pop_front() {
                    done(run(job));
                    if clock() - start >= *limit {
                        break;
                    }
                }
            }
            #[cfg(not(target_arch = "wasm32"))]
            Kind::Threads(pool) => pool.poll().for_each(|(_, outcome)| done(outcome)),
            #[cfg(target_arch = "wasm32")]
            Kind::Worker(remote, read) => {
                while let Some((what, answer)) = remote.next(|| clock() - start < LIMIT_MS) {
                    done((what, read(what, answer)));
                }
            }
        }
    }
}

/// Milliseconds since some moment.
#[cfg(not(target_arch = "wasm32"))]
pub fn clock() -> f64 {
    static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    START.get_or_init(std::time::Instant::now).elapsed().as_secs_f64() * 1000.
}

#[cfg(target_arch = "wasm32")]
pub fn clock() -> f64 {
    use wasm_bindgen::prelude::*;
    #[wasm_bindgen]
    extern "C" {
        // Global in a page and in a worker alike.
        #[wasm_bindgen(js_namespace = performance)]
        fn now() -> f64;
    }
    now()
}
