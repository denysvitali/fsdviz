//! Tiles and the shape of the Earth. Angles are radians, lengths metres.
//!
//! A tile's geometry is placed by its four corners on the WGS84 ellipsoid and
//! interpolated between them. Neighbours share corners, so they meet exactly
//! anywhere on Earth, whatever the distance to the camera's origin, and one
//! matrix-free formula serves the CPU and the shader.
use glam::DVec3;
use std::f64::consts::{PI, TAU};

const A: f64 = 6_378_137.;
const E2: f64 = 6.694_379_990_141_316_5e-3;
/// Where Web Mercator ends.
const MAX_LAT: f64 = 1.484_422_229_745_332;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct TileId {
    pub z: u8,
    pub x: u32,
    pub y: u32,
}

/// Position in tiles of zoom `z`, x east and y south.
pub fn mercator(lat: f64, lon: f64, z: u8) -> [f64; 2] {
    let n = f64::from(1u32 << z);
    let lat = lat.clamp(-MAX_LAT, MAX_LAT);
    [(lon + PI) / TAU * n, (1. - lat.tan().asinh() / PI) / 2. * n]
}

/// Latitude and longitude of a position in tiles of zoom `z`.
pub fn unmercator([x, y]: [f64; 2], z: u8) -> (f64, f64) {
    let n = f64::from(1u32 << z);
    ((PI * (1. - 2. * y / n)).sinh().atan(), x / n * TAU - PI)
}

/// Earth-centred, Earth-fixed.
pub fn ecef(lat: f64, lon: f64, height: f64) -> DVec3 {
    let (sin, cos) = lat.sin_cos();
    let n = A / (1. - E2 * sin * sin).sqrt();
    DVec3::new((n + height) * cos * lon.cos(), (n + height) * cos * lon.sin(), (n * (1. - E2) + height) * sin)
}

/// The inverse of [`ecef`], to well below a millimetre near the surface.
pub fn geographic(p: DVec3) -> (f64, f64, f64) {
    let r = p.x.hypot(p.y);
    let mut lat = p.z.atan2(r * (1. - E2));
    let mut height = 0.;
    for _ in 0..5 {
        let (sin, cos) = lat.sin_cos();
        let n = A / (1. - E2 * sin * sin).sqrt();
        height = r * cos + p.z * sin - A * A / n;
        lat = p.z.atan2(r * (1. - E2 * n / (n + height)));
    }
    (lat, p.y.atan2(p.x), height)
}

/// Unit vectors east, up and south at a place: the renderer's x, y and z.
pub fn axes(lat: f64, lon: f64) -> [DVec3; 3] {
    let ((slat, clat), (slon, clon)) = (lat.sin_cos(), lon.sin_cos());
    [DVec3::new(-slon, clon, 0.), DVec3::new(clat * clon, clat * slon, slat), DVec3::new(slat * clon, slat * slon, -clat)]
}

impl TileId {
    pub fn new(z: u8, x: u32, y: u32) -> Option<Self> {
        (z <= 24 && x >> z == 0 && y >> z == 0).then_some(Self { z, x, y })
    }

    pub fn containing(lat: f64, lon: f64, z: u8) -> Self {
        let max = (1 << z) - 1;
        let [x, y] = mercator(lat, lon, z).map(|v| (v.max(0.) as u32).min(max));
        Self { z, x, y }
    }

    /// The tile of a coarser level around this one.
    pub fn ancestor(self, z: u8) -> Self {
        let d = self.z - z;
        Self { z, x: self.x >> d, y: self.y >> d }
    }

    /// Its bit among the 16 of the tile two levels up, row by row.
    pub fn slot(self) -> u16 {
        1 << ((self.y & 3) << 2 | self.x & 3)
    }

    /// The tiles of a finer level within this one, row by row.
    pub fn descendants(self, z: u8) -> impl Iterator<Item = Self> {
        let d = z - self.z;
        let n = 1 << d;
        (0..n).flat_map(move |y| (0..n).map(move |x| Self { z, x: (self.x << d) + x, y: (self.y << d) + y }))
    }

    /// Latitude and longitude at a fraction of the tile, x east and y south.
    pub fn at(self, u: f64, v: f64) -> (f64, f64) {
        unmercator([f64::from(self.x) + u, f64::from(self.y) + v], self.z)
    }

    /// The fraction of the tile at a place. Outside it beyond 0 to 1.
    pub fn fraction(self, lat: f64, lon: f64) -> [f64; 2] {
        let [x, y] = mercator(lat, lon, self.z);
        [x - f64::from(self.x), y - f64::from(self.y)]
    }

    /// Ground metres along an edge, at the tile's middle.
    pub fn metres(self) -> f64 {
        let lat = self.at(0.5, 0.5).0;
        let (sin, cos) = lat.sin_cos();
        A / (1. - E2 * sin * sin).sqrt() * cos * TAU / f64::from(1u32 << self.z)
    }

    /// The corners at sea level and the way up at each: north-west,
    /// north-east, south-west, south-east.
    pub fn corners(self) -> [(DVec3, DVec3); 4] {
        [[0., 0.], [1., 0.], [0., 1.], [1., 1.]].map(|[u, v]| {
            let (lat, lon) = self.at(u, v);
            (ecef(lat, lon, 0.), axes(lat, lon)[1])
        })
    }

    /// Where the renderer puts a point of the tile. The shader does the same.
    pub fn place(self, u: f64, v: f64, height: f64) -> DVec3 {
        let c = self.corners().map(|(p, up)| p + up * height);
        c[0].lerp(c[1], u).lerp(c[2].lerp(c[3], u), v)
    }
}

impl std::fmt::Display for TileId {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        write!(f, "{}/{}/{}", self.z, self.x, self.y)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LUGANO: (f64, f64) = (0.8028, 0.1562);

    #[test]
    fn round_trips() {
        for (lat, lon) in [LUGANO, (-0.6, 2.6), (1.2, -3.1), (0., 0.)] {
            let [x, y] = mercator(lat, lon, 16);
            let (a, b) = unmercator([x, y], 16);
            assert!((a - lat).abs() < 1e-12 && (b - lon).abs() < 1e-12);
            let (a, b, h) = geographic(ecef(lat, lon, 812.));
            assert!((a - lat).abs() < 1e-11 && (b - lon).abs() < 1e-12 && (h - 812.).abs() < 1e-5, "{h}");
        }
    }

    #[test]
    fn interpolated_corners_follow_the_ground() {
        // How far a tile's flat patch strays from the ellipsoid in its middle.
        for (z, limit) in [(16, 0.012), (14, 0.15), (12, 2.4)] {
            let t = TileId::containing(LUGANO.0, LUGANO.1, z);
            let (lat, lon) = t.at(0.5, 0.5);
            let off = t.place(0.5, 0.5, 300.).distance(ecef(lat, lon, 300.));
            assert!(off < limit, "z{z}: {off}");
        }
    }

    #[test]
    fn neighbours_meet_exactly() {
        let a = TileId::containing(LUGANO.0, LUGANO.1, 16);
        let b = TileId { x: a.x + 1, ..a };
        for v in [0., 0.3, 1.] {
            assert!(a.place(1., v, 281.25).distance(b.place(0., v, 281.25)) < 1e-6);
        }
    }

    #[test]
    fn tiles_nest() {
        let unit = TileId::containing(LUGANO.0, LUGANO.1, 14);
        let kids: Vec<_> = unit.descendants(16).collect();
        assert_eq!(kids.len(), 16);
        assert!(kids.iter().all(|k| k.ancestor(14) == unit));
        assert!((unit.metres() - 1_700.).abs() < 20.);
    }
}
