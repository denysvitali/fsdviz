//! Adjoining ground tiles must sample the grade at the same places.
//! Six chords up a hill and five back down it leave a slit between them.
//! Keep the interior grid. The vertex shader coalesces only rim vertices.
use super::{TileId, MAX_ZOOM, BASE_ZOOM};

const LIMIT: u32 = 48;
const _: () = assert!(1 << (MAX_ZOOM - BASE_ZOOM) <= LIMIT && LIMIT < 64);

#[derive(Clone, Copy)]
pub struct Grid {
    tile: TileId,
    steps: u32,
    // West, east, north, south. A coarse tile can face several smaller
    // ones. The finest of them must end on one of its vertices.
    sides: [u32; 4],
    parts: [u32; 4],
}

impl Grid {
    pub fn new(tile: TileId, steps: u32) -> Self {
        debug_assert!((1..=LIMIT).contains(&steps));
        Self { tile, steps, sides: [steps; 4], parts: [1; 4] }
    }

    /// Return the edge of the larger tile abutting the smaller one.
    /// Tile indices count east and south. A corner by itself doesn't join.
    fn side(&self, other: &Self, ratio: u32) -> Option<usize> {
        let (x, y) = (self.tile.x * ratio, self.tile.y * ratio);
        let (u, v) = (other.tile.x, other.tile.y);
        if (y..y + ratio).contains(&v) {
            if u + 1 == x { return Some(0); }
            if u == x + ratio { return Some(1); }
        }
        if (x..x + ratio).contains(&u) {
            if v + 1 == y { return Some(2); }
            if v == y + ratio { return Some(3); }
        }
        None
    }

    pub fn join(tiles: &mut [Self]) {
        let mut links = Vec::with_capacity(2 * tiles.len());
        for i in 0..tiles.len() {
            for j in 0..i {
                let (a, b) = if tiles[i].tile.z <= tiles[j].tile.z { (i, j) } else { (j, i) };
                let ratio = 1 << (tiles[b].tile.z - tiles[a].tile.z);
                let Some(side) = tiles[a].side(&tiles[b], ratio) else { continue };
                tiles[a].parts[side] = tiles[a].parts[side].max(ratio);
                tiles[a].sides[side] = tiles[a].sides[side].min(tiles[b].steps * ratio);
                links.push((a, side, b, ratio));
            }
        }
        for (a, side, b, ratio) in links {
            let parts = tiles[a].parts[side];
            let shared = (tiles[a].sides[side] / parts).max(1) * parts;
            tiles[a].sides[side] = shared;
            tiles[b].sides[side ^ 1] = shared / ratio;
        }
    }

    /// All four counts fit exactly in a float, six bits each. Zero
    /// selects the regular grid, including on an entirely level road.
    pub fn layout(self) -> (u32, f32) {
        let steps = self.sides.into_iter().fold(self.steps, u32::max);
        if self.sides == [steps; 4] { return (steps, 0.); }
        let bits = self.sides.into_iter().rev().fold(0, |packed, n| (packed << 6) | n);
        (steps, bits as f32)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn edge(grid: Grid, side: usize) -> Vec<u32> {
        let (n, packed) = grid.layout();
        let parts = if packed == 0. { n } else { (packed as u32 >> (side * 6)) & 63 };
        let mut points: Vec<_> = (0..=n).map(|i| (i as f32 / n as f32 * parts as f32).round() as u32).collect();
        points.dedup();
        assert_eq!(points, (0..=parts).collect::<Vec<_>>());
        points
    }

    #[test]
    fn a_lod_boundary_uses_one_set_of_heights_even_at_a_split() {
        let tile = |z, x, y, n| Grid::new(TileId { z, x, y }, n);
        let mut row = [tile(19, 0, 0, 6), tile(19, 1, 0, 5), tile(20, 0, 2, 6), tile(20, 1, 2, 2)];
        Grid::join(&mut row);
        assert_eq!(edge(row[0], 1), edge(row[1], 0));
        assert_eq!(edge(row[0], 1).len(), 6);
        assert_eq!(edge(row[0], 3).len(), 5);
        assert_eq!(edge(row[2], 2), edge(row[3], 2));
        assert_eq!(edge(row[2], 2).len(), 3);
        assert_eq!(row[0].layout().0, 6);
        assert_eq!(row[1].layout(), (5, 0.));
    }

    #[test]
    fn mixed_zoom_neighbours_meet_even_when_their_draw_order_changes() {
        // One tile faces a half, a quarter, an eighth and two sixteenths.
        // Moving the camera can reorder the list and change any step count.
        for steps in 1..=LIMIT {
            let tile = |z, x, y, n| Grid::new(TileId { z, x, y }, n);
            let row = [tile(16, 1, 1, steps), tile(17, 4, 2, 24), tile(18, 8, 6, 12),
                tile(19, 16, 14, 6), tile(20, 32, 30, 3), tile(20, 32, 31, 3)];
            let mut forward = row;
            let mut reverse = row;
            reverse.reverse();
            Grid::join(&mut forward);
            Grid::join(&mut reverse);
            for (a, b) in forward.iter().zip(reverse.iter().rev()) { assert_eq!(a.layout(), b.layout()); }
            let whole = edge(forward[0], 1).len() - 1;
            for (i, ratio) in [2, 4, 8, 16, 16].into_iter().enumerate() {
                assert_eq!((edge(forward[i + 1], 0).len() - 1) * ratio, whole);
            }
        }
    }
}
