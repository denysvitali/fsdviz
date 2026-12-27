use crate::eye::{corners, Corners};
use crate::load::Load;
use map_format::proto::{Object, TileEntry};
use map_format::{TileId, LEVELS, SHARD};
use std::cell::OnceCell;
use std::collections::HashMap;
use std::sync::Arc;

#[derive(Default)]
pub enum Phase<T> {
    /// Also while its request runs.
    #[default]
    Unloaded,
    Fetched(Vec<u8>),
    Decoding,
    Ready(Arc<T>),
    /// With the renderer. Memory held.
    Uploading(u64),
    Uploaded,
}

/// A tile known from an index.
pub struct Node<T> {
    /// None for one that only has finer ones below.
    pub object: Option<Object>,
    /// Which of the next level's tiles exist, row by row.
    pub kids: u16,
    /// Lowest and highest metres.
    pub range: [f32; 2],
    corners: OnceCell<Box<Corners>>,
    pub load: Load,
    pub phase: Phase<T>,
    /// Bytes on the GPU once known.
    pub gpu: Option<u64>,
    /// The last frames it was planned and drawn in.
    pub wanted: u64,
    pub used: u64,
    pub refined: bool,
}

impl<T> Node<T> {
    fn new(range: [f32; 2]) -> Self {
        Self {
            object: None, kids: 0, range, corners: OnceCell::new(), load: Load::default(), phase: Phase::Unloaded, gpu: None, wanted: 0, used: 0, refined: false,
        }
    }

    /// Nothing to draw at this level, ever.
    pub fn dead(&self) -> bool {
        self.object.is_none() || self.load.dead
    }

    pub fn uploaded(&self) -> bool {
        matches!(self.phase, Phase::Uploaded)
    }

    pub fn idle(&self) -> bool {
        matches!(self.phase, Phase::Unloaded) && self.load.request.is_none()
    }

    /// Expected bytes on the GPU.
    pub fn cost(&self, per_raw: f64) -> u64 {
        match &self.object {
            Some(o) if !self.load.dead => self.gpu.unwrap_or((f64::from(o.raw) * per_raw) as u64),
            _ => 0,
        }
    }

    pub fn corners(&self, id: TileId) -> &Corners {
        self.corners.get_or_init(|| Box::new(corners(id, self.range)))
    }
}

fn finer(z: u8) -> Option<u8> {
    LEVELS.iter().copied().find(|l| *l > z)
}

pub fn parent(id: TileId) -> Option<TileId> {
    LEVELS.iter().rev().find(|l| **l < id.z).map(|l| id.ancestor(*l))
}

pub fn kids(id: TileId, mask: u16) -> impl Iterator<Item = TileId> + Clone {
    let at = finer(id.z).map(|z| (z, z - id.z));
    (0..16u32).filter(move |i| mask >> i & 1 != 0).filter_map(move |i| {
        let (z, d) = at?;
        Some(TileId { z, x: (id.x << d) + (i & ((1 << d) - 1)), y: (id.y << d) + (i >> d) })
    })
}

/// Adds a shard's tiles that are where they claim to be.
pub fn insert<T>(nodes: &mut HashMap<TileId, Node<T>>, shard: TileId, entries: Vec<TileEntry>, fits: impl Fn(&Object) -> bool) {
    let mut all: Vec<_> = entries.into_iter().filter_map(|e| {
        let id = TileId::new(u8::try_from(e.z).ok()?, e.x, e.y)?;
        let object = e.render.filter(|o| o.valid() && fits(o))?;
        let (low, high) = (e.min_cm.min(e.max_cm), e.min_cm.max(e.max_cm));
        (LEVELS.contains(&id.z) && id.ancestor(SHARD) == shard).then_some((id, object, [low as f32 / 100., high as f32 / 100.]))
    }).collect();
    all.sort_by_key(|t| t.0);
    all.dedup_by_key(|t| t.0);
    // Fine to coarse, so parents that aren't listed gather their children's heights.
    for (mut id, object, range) in all.into_iter().rev() {
        let node = nodes.entry(id).or_insert_with(|| Node::new(range));
        node.range = join(node.range, range);
        node.object = Some(object);
        while let Some(up) = parent(id) {
            let d = id.z - up.z;
            let bit = 1 << ((id.y & ((1 << d) - 1)) << d | id.x & ((1 << d) - 1));
            let node = nodes.entry(up).or_insert_with(|| Node::new(range));
            node.range = join(node.range, range);
            node.kids |= bit;
            id = up;
        }
    }
}

fn join(a: [f32; 2], b: [f32; 2]) -> [f32; 2] {
    [a[0].min(b[0]), a[1].max(b[1])]
}
