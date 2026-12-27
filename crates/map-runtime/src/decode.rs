//! Checks and decodes objects, on threads or a few milliseconds per frame.
use crate::map::What;
use crate::Tile;
use map_format::object::Error;
use map_format::proto::{DebugTile, Object, RenderTile, SemanticTile, TileEntry, TileIndex};
use std::collections::VecDeque;
use std::panic::{catch_unwind, AssertUnwindSafe};

pub struct Job {
    pub what: What,
    pub object: Object,
    pub bytes: Vec<u8>,
}

pub enum Done {
    Index(Vec<TileEntry>),
    Render(Tile),
    Semantic(SemanticTile),
    Debug(DebugTile),
}

type Outcome = (What, Result<Done, Error>);

fn decode(Job { what, object, bytes }: &Job) -> Result<Done, Error> {
    let same = |ok| if ok { Ok(()) } else { Err(Error::Content("tile address")) };
    Ok(match *what {
        What::Channel | What::Snapshot => return Err(Error::Content("object")),
        What::Index(_) => Done::Index(object.open::<TileIndex>(bytes)?.tiles),
        What::Render(id) => Done::Render(Tile::new(id, &object.open::<RenderTile>(bytes)?)?),
        What::Semantic(id) => {
            let tile: SemanticTile = object.open(bytes)?;
            same((tile.x, tile.y) == (id.x, id.y))?;
            Done::Semantic(tile)
        }
        What::Debug(id) => {
            let tile: DebugTile = object.open(bytes)?;
            same((tile.x, tile.y) == (id.x, id.y))?;
            Done::Debug(tile)
        }
    })
}

fn run(job: Job) -> Outcome {
    // A lost thread would leave its tile waiting forever.
    let done = catch_unwind(AssertUnwindSafe(|| decode(&job))).unwrap_or(Err(Error::Content("object")));
    (job.what, done)
}

pub enum Decoder {
    Inline(VecDeque<Job>, f64),
    #[cfg(not(target_arch = "wasm32"))]
    Threads(crate::pool::Pool<Job, Outcome>),
}

impl Decoder {
    pub fn new(threads: usize, limit_ms: f64) -> Self {
        #[cfg(not(target_arch = "wasm32"))]
        if threads > 0 {
            return Self::Threads(crate::pool::Pool::new(threads, run));
        }
        let _ = threads;
        Self::Inline(VecDeque::new(), limit_ms)
    }

    pub fn push(&mut self, job: Job) {
        match self {
            Self::Inline(jobs, _) => jobs.push_back(job),
            #[cfg(not(target_arch = "wasm32"))]
            Self::Threads(pool) => pool.push(0, job),
        }
    }

    pub fn poll(&mut self, mut done: impl FnMut(Outcome)) {
        match self {
            Self::Inline(jobs, limit) => {
                let start = clock();
                while let Some(job) = jobs.pop_front() {
                    done(run(job));
                    if clock() - start >= *limit {
                        break;
                    }
                }
            }
            #[cfg(not(target_arch = "wasm32"))]
            Self::Threads(pool) => pool.poll().for_each(|(_, outcome)| done(outcome)),
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn clock() -> f64 {
    static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    START.get_or_init(std::time::Instant::now).elapsed().as_secs_f64() * 1000.
}

#[cfg(target_arch = "wasm32")]
fn clock() -> f64 {
    use wasm_bindgen::prelude::*;
    #[wasm_bindgen]
    extern "C" {
        // Global in a page and in a worker alike.
        #[wasm_bindgen(js_namespace = performance)]
        fn now() -> f64;
    }
    now()
}
