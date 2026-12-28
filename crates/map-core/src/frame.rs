//! A flat metric plane for one unit of work.
use glam::DVec2;
use map_format::{TileId, UNIT};

/// Metres in a unit's [`Frame`]: x east, y north, from the tile's middle.
pub type P = DVec2;

/// Web Mercator about a z14 tile, scaled to ground metres at its middle. True
/// from east to west. From north to south up to 0.7 % off, as Mercator takes
/// the Earth for a sphere: 2 cm across a road.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    pub tile: TileId,
    /// Metres along the tile's edge.
    pub side: f64,
}

impl Frame {
    pub fn new(tile: TileId) -> Self {
        assert_eq!(tile.z, UNIT);
        Self { tile, side: tile.metres() }
    }

    /// From degrees, as in the sources.
    pub fn project(&self, latitude: f64, longitude: f64) -> P {
        let [u, v] = self.tile.fraction(latitude.to_radians(), longitude.to_radians());
        P::new(u - 0.5, 0.5 - v) * self.side
    }

    /// To degrees, latitude first.
    pub fn unproject(&self, p: P) -> (f64, f64) {
        let [u, v] = self.fraction(p);
        let (lat, lon) = self.tile.at(u, v);
        (lat.to_degrees(), lon.to_degrees())
    }

    /// True metres per metre of the frame at `p`. Lengths that units north and
    /// south of an edge must agree on are divided by it.
    pub fn scale(&self, p: P) -> f64 {
        self.unproject(p).0.to_radians().cos() / self.unproject(P::ZERO).0.to_radians().cos()
    }

    /// A true metre there in those of the frame. Units north and south of an
    /// edge differ by 0.02 %. That is little, but where a length decides, as
    /// on how many samples a road has or whether a wall begins, they must
    /// decide the same: multiply it by this.
    pub fn metre(&self, p: P) -> f64 {
        1. / self.scale(p)
    }

    /// The fraction of the unit's tile, x east and y south.
    pub fn fraction(&self, p: P) -> [f64; 2] {
        [p.x / self.side + 0.5, 0.5 - p.y / self.side]
    }

    /// South-west and north-east corners of the unit's tile, or of a tile
    /// within it.
    pub fn bounds(&self, tile: TileId) -> [P; 2] {
        assert_eq!(tile.ancestor(self.tile.z), self.tile);
        let n = f64::from(1u32 << (tile.z - self.tile.z));
        let side = self.side / n;
        let col = f64::from(tile.x - (self.tile.x << (tile.z - self.tile.z)));
        let row = f64::from(tile.y - (self.tile.y << (tile.z - self.tile.z)));
        let west = -self.side / 2. + col * side;
        let north = self.side / 2. - row * side;
        [P::new(west, north - side), P::new(west + side, north)]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_format::geo;

    #[test]
    fn is_metric_and_round_trips() {
        let frame = Frame::new(TileId::containing(46_f64.to_radians(), 8.95_f64.to_radians(), 14));
        let (lat, lon) = frame.unproject(P::new(300., -500.));
        assert!(frame.project(lat, lon).distance(P::new(300., -500.)) < 1e-6);
        let (a, b) = (frame.unproject(P::ZERO), frame.unproject(P::new(600., 800.)));
        let at = |(lat, lon): (f64, f64)| geo::ecef(lat.to_radians(), lon.to_radians(), 0.);
        assert!((at(a).distance(at(b)) - 1000.).abs() < 2.5);
        let [lo, hi] = frame.bounds(TileId { z: 16, x: frame.tile.x * 4 + 3, y: frame.tile.y * 4 });
        assert!((hi - P::splat(frame.side / 2.)).length() < 1e-9 && (hi.x - lo.x - frame.side / 4.).abs() < 1e-9);
    }
}
