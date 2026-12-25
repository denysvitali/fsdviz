//! Single trees from the heights of the canopy (scenery/canopy.rs) on one
//! chunk: where they stand, how tall and how wide. A wood has no single
//! crowns at a metre's resolution, so there it is about one a cell.
use super::plant::{CELLS, CHUNK_ZOOM};
use crate::scenery::canopy::{SIDE, ZOOM};
use crate::scenery::TileId;

/// Pixels along a chunk and a cell.
const SPAN: usize = SIDE >> (CHUNK_ZOOM - ZOOM);
const CELL: usize = SPAN / CELLS;
/// Lower growth is grass and noise, metres.
const LOW: u8 = 2;
/// Pixels of a cell that make a plant, and those around it that tell how
/// densely it grows.
const FEW: usize = 7;
const WINDOW: i32 = 8;
/// Two peaks closer than this are one tree, metres.
const APART: f32 = 3.;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crown {
    /// Across the chunk, 0..1 east and south.
    pub at: [f32; 2],
    pub height: f32,
    pub radius: f32,
    /// Share of the ground around it that is covered.
    pub dense: f32,
    /// Trees on all sides: it hardly shows from outside.
    pub inner: bool,
}

#[derive(Clone, Copy)]
pub struct Canopy<'a> {
    metres: &'a [u8],
    corner: [usize; 2],
    /// Metres a pixel.
    pixel: f32,
}

impl<'a> Canopy<'a> {
    pub fn new(chunk: TileId, tile: TileId, metres: &'a [u8]) -> Self {
        let corner = [chunk.x - (tile.x << (CHUNK_ZOOM - ZOOM)), chunk.y - (tile.y << (CHUNK_ZOOM - ZOOM))].map(|k| k as usize * SPAN);
        Self { metres, corner, pixel: chunk.width_m() as f32 / SPAN as f32 }
    }

    /// At a pixel of the chunk. The rim of the tile repeats.
    fn at(&self, x: i32, y: i32) -> u8 {
        let within = |v: i32, corner: usize| (v + corner as i32).clamp(0, SIDE as i32 - 1) as usize;
        self.metres[within(y, self.corner[1]) * SIDE + within(x, self.corner[0])]
    }

    pub fn is_bare(&self) -> bool {
        (0..SPAN as i32).all(|y| (0..SPAN as i32).all(|x| self.at(x, y) < LOW))
    }

    /// The highest leaves within two metres of a place, and how wide they
    /// spread there.
    pub fn top(&self, [u, v]: [f32; 2]) -> Option<(f32, f32)> {
        let [x, y] = [u, v].map(|k| (k * SPAN as f32) as i32);
        let reach = (2. / self.pixel).ceil() as i32;
        let near = || (-reach..=reach).flat_map(|dy| (-reach..=reach).map(move |dx| (x + dx, y + dy)));
        let (x, y) = near().max_by_key(|&(x, y)| self.at(x, y))?;
        let height = f32::from(self.at(x, y));
        (height > 2.).then(|| (height, self.open(x, y)))
    }

    /// Metres to the nearest open ground, as far as the window reaches.
    fn open(&self, x: i32, y: i32) -> f32 {
        let mut best = (WINDOW + 1) * (WINDOW + 1);
        for dy in -WINDOW..=WINDOW {
            for dx in -WINDOW..=WINDOW {
                let d = dx * dx + dy * dy;
                if d < best && self.at(x + dx, y + dy) < LOW { best = d; }
            }
        }
        (best as f32).sqrt() * self.pixel
    }

    fn crown(&self, i: usize, j: usize) -> Option<Crown> {
        let (mut top, mut covered) = (0, 0);
        let (mut sum, mut n) = ([0; 2], 0);
        for y in j * CELL..(j + 1) * CELL {
            for x in i * CELL..(i + 1) * CELL {
                let h = self.at(x as i32, y as i32);
                covered += usize::from(h >= LOW);
                if h > top { (top, sum, n) = (h, [0; 2], 0); }
                if h == top { (sum, n) = ([sum[0] + x, sum[1] + y], n + 1); }
            }
        }
        if top < LOW || covered < FEW { return None; }
        let [x, y] = sum.map(|s| s as f32 / n as f32);
        let (px, py) = (x as i32, y as i32);
        let around = (-WINDOW..=WINDOW).flat_map(|dy| (-WINDOW..=WINDOW).map(move |dx| (dx, dy)));
        let dense = around.filter(|&(dx, dy)| self.at(px + dx, py + dy) >= LOW).count() as f32 / ((2 * WINDOW + 1) * (2 * WINDOW + 1)) as f32;
        let ring = [(-1, -1), (0, -1), (1, -1), (-1, 0), (1, 0), (-1, 1), (0, 1), (1, 1)];
        let inner = ring.iter().all(|&(dx, dy)| self.at(px + dx * 9, py + dy * 9) >= 4);
        let height = f32::from(top);
        // A narrow row is as wide as it is. Elsewhere a crown fills its cell.
        let filled = (covered as f32 / std::f32::consts::PI).sqrt() * self.pixel * 1.1;
        let radius = self.open(px, py).max(filled).min(0.6 + 0.36 * height).min(5.5);
        Some(Crown { at: [(x + 0.5) / SPAN as f32, (y + 0.5) / SPAN as f32], height, radius, dense, inner })
    }

    pub fn crowns(&self) -> Vec<Crown> {
        let mut all: Vec<Crown> = (0..CELLS * CELLS).filter_map(|k| self.crown(k % CELLS, k / CELLS)).collect();
        // A crown across several cells counts at its peak.
        all.sort_by(|a, b| b.height.total_cmp(&a.height).then(b.radius.total_cmp(&a.radius)));
        let mut out: Vec<Crown> = Vec::with_capacity(all.len());
        for c in all {
            let same = |o: &Crown| {
                let d = [c.at[0] - o.at[0], c.at[1] - o.at[1]].map(|d| d * SPAN as f32 * self.pixel);
                d[0].hypot(d[1]) < if o.dense > 0.6 { APART } else { APART.max(0.75 * o.radius) }
            };
            if !out.iter().any(same) { out.push(c); }
        }
        out
    }
}

#[cfg(test)]
pub mod tests {
    use super::super::plant::tests::CHUNK;
    use super::*;

    /// A tile with `metres` by metres east and south of the chunk's corner.
    pub fn tile(metres: impl Fn(f32, f32) -> f32) -> Vec<u8> {
        let pixel = CHUNK.width_m() as f32 / SPAN as f32;
        let corner = [CHUNK.x % 4, CHUNK.y % 4].map(|k| k as f32 * SPAN as f32);
        (0..SIDE * SIDE).map(|i| metres(((i % SIDE) as f32 + 0.5 - corner[0]) * pixel, ((i / SIDE) as f32 + 0.5 - corner[1]) * pixel) as u8).collect()
    }

    fn crowns(metres: impl Fn(f32, f32) -> f32) -> Vec<Crown> {
        Canopy::new(CHUNK, CHUNK.ancestor(ZOOM), &tile(metres)).crowns()
    }

    #[test]
    fn a_single_tree_stands_at_its_peak() {
        // Astride four cells.
        let corner = CHUNK.width_m() as f32 / CELLS as f32 * 6.;
        let found = crowns(|x, y| 14. - 3. * (x - corner).hypot(y - corner));
        assert_eq!(found.len(), 1, "{found:?}");
        let (c, width) = (found[0], CHUNK.width_m() as f32);
        assert!((c.at[0] * width - corner).hypot(c.at[1] * width - corner) < 1.5);
        assert!((3. ..4.8).contains(&c.radius) && (11. ..=14.).contains(&c.height) && !c.inner && c.dense < 0.4);
    }

    #[test]
    fn a_wood_is_dense_with_an_edge_and_a_hedgerow_closes() {
        let wood = crowns(|x, _| if x < 50. { 16. } else { 0. });
        assert!((90..160).contains(&wood.len()), "{}", wood.len());
        assert!(wood.iter().all(|c| c.dense > 0.4) && wood.iter().any(|c| c.inner) && wood.iter().any(|c| !c.inner));
        let row = crowns(|_, y| if (38. ..42.).contains(&y) { 6. } else { 0. });
        assert!(row.len() >= 13 && row.iter().all(|c| c.radius > 1.9 && c.radius < 3. && c.dense < 0.4), "{row:?}");
        assert!(crowns(|_, _| 1.).is_empty());
    }
}
