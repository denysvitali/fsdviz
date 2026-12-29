//! Sources in one shape, whoever published them.
use crate::frame::{Frame, P};
use crate::geom::Polygon;
use crate::world::Id;
use map_format::proto::{Evidence, Structure};
use std::collections::BTreeMap;
use std::sync::Arc;

/// Ordered, so that whatever loops over them is reproducible.
pub type Tags = BTreeMap<String, String>;

/// ISO 3166-1 alpha-2, upper case. Decides conventions, never coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Country(pub [u8; 2]);

impl Country {
    pub const CH: Self = Self(*b"CH");
    pub const DE: Self = Self(*b"DE");
    pub const IT: Self = Self(*b"IT");
    pub const AT: Self = Self(*b"AT");
    pub const SI: Self = Self(*b"SI");
    pub const FR: Self = Self(*b"FR");
}

#[derive(Clone, Debug, PartialEq)]
pub enum Geometry {
    Point(P),
    /// With the id of each node: roads that share one are connected.
    Line(Vec<(u64, P)>),
    Area(Polygon),
}

/// One tagged thing. Tags follow OpenStreetMap whatever the source, so a
/// survey's road polygon reads `area:highway=…`. Geometry is whole, also where
/// it leaves the unit.
#[derive(Clone, Debug, PartialEq)]
pub struct Feature {
    pub id: Id,
    /// Index into [`Inputs::sources`].
    pub source: u32,
    pub evidence: Evidence,
    pub tags: Tags,
    pub geometry: Geometry,
}

impl Feature {
    pub fn tag(&self, key: &str) -> Option<&str> {
        self.tags.get(key).map(String::as_str)
    }

    pub fn is(&self, key: &str, value: &str) -> bool {
        self.tag(key) == Some(value)
    }

    /// An outdoor payment point for motor traffic. A parking entrance
    /// can deny general access but explicitly admit motor vehicles.
    pub fn toll_stop(&self) -> bool {
        if !self.is("barrier", "toll_booth") || self.is("location", "underground") || self.is("indoor", "yes") {
            return false;
        }
        let vehicles = self.tag("motor_vehicle").or_else(|| self.tag("vehicle")).or_else(|| self.tag("access"));
        vehicles != Some("no") || ["motorcar", "hgv", "bus", "psv"].iter().any(|mode| {
            matches!(self.tag(mode), Some("yes" | "permissive" | "customers" | "designated" | "destination" | "private"))
        })
    }
}

/// Everything known about one unit and [`MARGIN`](crate::MARGIN) around it.
#[derive(Clone, Debug)]
pub struct Inputs {
    pub frame: Frame,
    /// At the unit's middle. A unit on a border still has one set of rules
    /// per road: see `borders`.
    pub country: Country,
    /// Where other countries' rules hold.
    pub borders: Vec<(Country, Polygon)>,
    /// Sorted by id, each id once.
    pub features: Vec<Feature>,
    pub terrain: Terrain,
    /// Road elevations along long motorway bridges and tunnels. The
    /// nearest portal or abutment may be kilometres outside this unit.
    pub deck_heights: BTreeMap<(Structure, u64), f64>,
    pub photo: Option<Photo>,
    /// Ids of the snapshot's sources, in the order features refer to them.
    pub sources: Vec<String>,
}

impl Inputs {
    pub fn country_at(&self, p: P) -> Country {
        self.borders.iter().find(|b| b.1.contains(p)).map_or(self.country, |b| b.0)
    }
}

/// Bare ground heights in metres above sea level, on a regular grid.
#[derive(Clone, Debug, Default)]
pub struct Terrain {
    /// The south-west sample.
    pub origin: P,
    pub step: f64,
    pub columns: usize,
    /// Row by row from the south. NaN where unknown.
    pub heights: Vec<f32>,
}

impl Terrain {
    /// Between the four nearest samples, those at the rim beyond it. None
    /// where any is unknown.
    pub fn at(&self, p: P) -> Option<f64> {
        let rows = self.heights.len().checked_div(self.columns)?;
        if self.columns < 2 || rows < 2 { return None; }
        let q = ((p - self.origin) / self.step).clamp(P::ZERO, P::new((self.columns - 1) as f64, (rows - 1) as f64));
        let (x, y) = ((q.x as usize).min(self.columns - 2), (q.y as usize).min(rows - 2));
        let (fx, fy) = (q.x - x as f64, q.y - y as f64);
        let h = |x: usize, y: usize| f64::from(self.heights[y * self.columns + x]);
        let row = |y| h(x, y) + (h(x + 1, y) - h(x, y)) * fx;
        Some(row(y) + (row(y + 1) - row(y)) * fy).filter(|h| h.is_finite())
    }
}

/// Aerial photos as published, on their own grids: resampling them would blur
/// the paint. Only what lies beside roads for vehicles is loaded, and less of
/// the margin than of everything else: an image is large.
#[derive(Clone, Debug)]
pub struct Photo {
    /// The first with an image at a place wins. More than one at a border.
    pub sheets: Vec<Sheet>,
    /// Metres per pixel of the finest sheet.
    pub resolution: f64,
    /// Index into [`Inputs::sources`], of the first sheet.
    pub source: u32,
}

/// One raster in blocks of [`BLOCK`](Self::BLOCK)² pixels, sparse.
#[derive(Clone, Debug)]
pub struct Sheet {
    /// Blocks per row.
    pub columns: usize,
    /// Row by row from the top, as are the pixels in each. [0, 0, 0] where
    /// there is no image.
    pub blocks: Vec<Option<Arc<[[u8; 3]]>>>,
    /// Pixel = origin + matrix · (x, y) + bend · (x², xy, y²), in pixels from
    /// the raster's corner. True to a centimetre over a unit and its margin.
    pub origin: P,
    pub matrix: glam::DMat2,
    pub bend: [P; 3],
}

impl Photo {
    /// A whole image, row by row from the top, placed by an affine map.
    pub fn new(width: usize, rgb: &[[u8; 3]], origin: P, matrix: glam::DMat2, resolution: f64, source: u32) -> Self {
        let side = Sheet::BLOCK;
        let (columns, rows) = (width.div_ceil(side), rgb.len().div_ceil(width.max(1)).div_ceil(side));
        let mut blocks = vec![vec![[0; 3]; side * side]; columns * rows];
        for (i, &c) in rgb.iter().enumerate() {
            let (x, y) = (i % width, i / width);
            blocks[y / side * columns + x / side][y % side * side + x % side] = c;
        }
        let blocks = blocks.into_iter().map(|b| Some(b.into())).collect();
        Self { sheets: vec![Sheet { columns, blocks, origin, matrix, bend: [P::ZERO; 3] }], resolution, source }
    }

    /// Between the four nearest pixels. None outside or next to a gap.
    pub fn at(&self, p: P) -> Option<[f32; 3]> {
        self.sheets.iter().find_map(|s| s.at(p))
    }
}

impl Sheet {
    pub const BLOCK: usize = 64;

    pub fn pixel(&self, p: P) -> P {
        self.origin + self.matrix * p + self.bend[0] * (p.x * p.x) + self.bend[1] * (p.x * p.y) + self.bend[2] * (p.y * p.y)
    }

    pub fn at(&self, p: P) -> Option<[f32; 3]> {
        const N: usize = Sheet::BLOCK;
        let q = self.pixel(p) - 0.5;
        if !(q.x >= 0. && q.y >= 0.) { return None; }
        let (x, y) = (q.x as usize, q.y as usize);
        let px = |x: usize, y: usize| {
            if x / N >= self.columns { return None; }
            let block = self.blocks.get(y / N * self.columns + x / N)?.as_ref()?;
            Some(block[y % N * N + x % N]).filter(|c| *c != [0; 3])
        };
        let [a, b, c, d] = [px(x, y)?, px(x + 1, y)?, px(x, y + 1)?, px(x + 1, y + 1)?].map(|c| c.map(f32::from));
        let (fx, fy) = ((q.x - x as f64) as f32, (q.y - y as f64) as f32);
        Some(std::array::from_fn(|i| {
            let (top, bottom) = (a[i] + (b[i] - a[i]) * fx, c[i] + (d[i] - c[i]) * fx);
            top + (bottom - top) * fy
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn samples_between_grid_points() {
        let t = Terrain { origin: P::ZERO, step: 2., columns: 2, heights: vec![0., 2., 4., 6.] };
        assert_eq!(t.at(P::new(1., 1.)), Some(3.));
        assert_eq!(t.at(P::new(-9., 0.)), Some(0.));
        assert_eq!(Terrain { heights: vec![0., 2., 4., f32::NAN], ..t }.at(P::new(1., 1.)), None);
        // North up, 0.5 m pixels, two rows of two.
        let photo = Photo::new(2, &[[10; 3], [20; 3], [30; 3], [40; 3]], P::new(0., 2.), glam::DMat2::from_diagonal(P::new(2., -2.)), 0.5, 0);
        assert_eq!(photo.at(P::new(0.5, 0.5)), Some([25.; 3]));
        assert_eq!(photo.at(P::new(5., 0.5)), None);
        // Across two blocks.
        let ramp: Vec<_> = (0..600).map(|i| [(i % 300 / 2 + 1) as u8; 3]).collect();
        let photo = Photo::new(300, &ramp, P::ZERO, glam::DMat2::IDENTITY, 1., 0);
        assert_eq!(photo.at(P::new(256.5, 1.)), Some([129.; 3]));
        assert_eq!(photo.at(P::new(256., 1.)), Some([128.5; 3]));
        assert_eq!(photo.at(P::new(299.8, 1.)), None);
    }
}
