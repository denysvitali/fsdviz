//! Which ground the mapped buildings answer for.
use super::Affine2;
use crate::scenery::TileId;

/// Where real building tiles settled (drawn, or OSM has none there),
/// in the pose plane: the illustrative town and farmhouses stay out.
#[derive(Clone, Debug, Default)]
pub struct Cover {
    tiles: Vec<Covered>,
    /// Bumps when tiles join or leave, or one moved by more than [`COVER_SLACK`].
    pub version: u64,
}

/// A settled tile: pose plane → tile metres, and its bounds in those metres.
pub type Covered = (TileId, Affine2, ([f32; 2], [f32; 2]));

/// Registration shift that re-filters the illustrative buildings, metres.
const COVER_SLACK: f64 = 2.0;

pub type CoverLink = std::rc::Rc<std::cell::RefCell<Cover>>;

impl Cover {
    pub fn is_empty(&self) -> bool {
        self.tiles.is_empty()
    }

    pub fn covers(&self, east: f64, north: f64) -> bool {
        self.tiles.iter().any(|(_, a, (lo, hi))| {
            let p = a.apply([east, north]);
            (f64::from(lo[0])..f64::from(hi[0])).contains(&p[0]) && (f64::from(lo[1])..f64::from(hi[1])).contains(&p[1])
        })
    }

    pub fn set(&mut self, tiles: Vec<Covered>) {
        let moved = tiles.len() != self.tiles.len()
            || tiles.iter().zip(&self.tiles).any(|(a, b)| {
                let (p, q) = (a.1.inverse().map(|i| i.apply([0.0, 0.0])), b.1.inverse().map(|i| i.apply([0.0, 0.0])));
                a.0 != b.0 || p.zip(q).is_none_or(|(p, q)| (p[0] - q[0]).hypot(p[1] - q[1]) > COVER_SLACK)
            });
        if moved {
            self.tiles = tiles;
            self.version += 1;
        }
    }
}
