//! Where paint may go. Whatever is put down first keeps its place, so no two
//! polygons overlap.
use map_core::{geom, Evidence, Marking, Material, Paint, Polygon, Roads, Shape, P};
use std::collections::HashMap;

/// Edge of the squares a surface is cut into, and how far each reaches into
/// its neighbours. No piece of paint is longer than that.
const CELL: f64 = 48.;
const REACH: f64 = 16.;
/// The longest piece of a solid line.
pub const PIECE: f64 = 24.;
/// Edge of the squares that find paint nearby.
const BUCKET: f64 = 8.;

#[derive(Clone, Copy, Debug)]
pub struct Ink {
    pub material: Material,
    pub kind: Marking,
    pub evidence: Evidence,
    pub confidence: f64,
    pub deck: Option<usize>,
}

/// A surface in small squares: cutting a dash out of a whole town's asphalt
/// takes milliseconds.
struct Cells(HashMap<[i32; 2], Shape>);

fn cell(p: P, side: f64) -> [i32; 2] {
    [(p.x / side).floor() as i32, (p.y / side).floor() as i32]
}

impl Cells {
    fn new(shape: &Shape, within: [P; 2]) -> Self {
        let mut out = HashMap::new();
        let [lo, hi] = shape.bounds();
        if !shape.is_empty() {
            let (a, b) = (cell(lo.max(within[0]), CELL), cell(hi.min(within[1]), CELL));
            Self::split(shape, a, b, &mut out);
        }
        Self(out)
    }

    fn split(shape: &Shape, a: [i32; 2], b: [i32; 2], out: &mut HashMap<[i32; 2], Shape>) {
        if a[0] > b[0] || a[1] > b[1] || shape.is_empty() { return; }
        let corner = |c: [i32; 2], by: f64| P::new(f64::from(c[0]), f64::from(c[1])) * CELL + by;
        let part = shape.and(&Polygon::rectangle([corner(a, -REACH), corner(b, CELL + REACH)]).into());
        if a == b {
            out.insert(a, part);
            return;
        }
        let axis = usize::from(b[1] - a[1] > b[0] - a[0]);
        let middle = (a[axis] + b[axis]).div_euclid(2);
        let (mut end, mut start) = (b, a);
        (end[axis], start[axis]) = (middle, middle + 1);
        Self::split(&part, a, end, out);
        Self::split(&part, start, b, out);
    }

    fn near(&self, p: P) -> Option<&Shape> {
        self.0.get(&cell(p, CELL))
    }
}

struct Taken {
    polygon: Polygon,
    bounds: [P; 2],
}

pub struct Canvas {
    /// The ground, then each deck.
    surfaces: Vec<Cells>,
    taken: Vec<Taken>,
    index: HashMap<(Option<usize>, [i32; 2]), Vec<usize>>,
    pub paint: Vec<Paint>,
}

impl Canvas {
    /// Paint outside `within` is of no use to the unit.
    pub fn new(roads: &Roads, within: [P; 2]) -> Self {
        let surfaces = std::iter::once(&roads.asphalt).chain(roads.decks.iter().map(|d| &d.asphalt)).map(|s| Cells::new(s, within)).collect();
        Self { surfaces, taken: vec![], index: HashMap::new(), paint: vec![] }
    }

    fn surface(&self, deck: Option<usize>, p: P) -> Option<&Shape> {
        self.surfaces[deck.map_or(0, |d| d + 1)].near(p)
    }

    pub fn paved(&self, deck: Option<usize>, p: P) -> bool {
        self.surface(deck, p).is_some_and(|s| s.contains(p))
    }

    fn occupy(&mut self, deck: Option<usize>, polygon: Polygon) {
        let bounds = polygon.bounds();
        let [a, b] = bounds.map(|p| cell(p, BUCKET));
        for x in a[0]..=b[0] {
            for y in a[1]..=b[1] { self.index.entry((deck, [x, y])).or_default().push(self.taken.len()); }
        }
        self.taken.push(Taken { polygon, bounds });
    }

    /// Nothing more gets painted there.
    pub fn block(&mut self, deck: Option<usize>, shape: Shape) {
        for p in shape.0 { self.occupy(deck, p); }
    }

    /// What is left of a polygon on the asphalt beside earlier paint.
    fn free(&self, deck: Option<usize>, polygon: &Polygon) -> Shape {
        let bounds = polygon.bounds();
        let Some(surface) = self.surface(deck, (bounds[0] + bounds[1]) / 2.) else { return Shape::default() };
        let mut shape = Shape::from(polygon.clone());
        if !inside(surface, polygon) { shape = shape.and(surface); }
        let [a, b] = bounds.map(|p| cell(p, BUCKET));
        let mut near: Vec<usize> = (a[0]..=b[0]).flat_map(|x| (a[1]..=b[1]).map(move |y| [x, y]))
            .filter_map(|c| self.index.get(&(deck, c))).flatten().copied()
            .filter(|&i| geom::overlaps(bounds, self.taken[i].bounds)).collect();
        near.sort_unstable();
        near.dedup();
        if !near.is_empty() && !shape.is_empty() {
            shape = shape.minus(&Shape::union(near.into_iter().map(|i| self.taken[i].polygon.clone())));
        }
        shape
    }

    /// A word or pictogram is only useful if every stroke fits.
    pub fn legend(&mut self, ink: Ink, shape: Shape) -> bool {
        if shape.is_empty() || shape.0.iter().any(|p| self.free(ink.deck, p).area() < 0.99 * p.area()) { return false; }
        for p in shape.0 { self.put(ink, p, 0.); }
        true
    }

    /// Paints what fits, unless less than `least` of the polygon does. Says
    /// whether it did.
    pub fn put(&mut self, ink: Ink, polygon: Polygon, least: f64) -> bool {
        self.tinted(ink, polygon, least, 0)
    }

    /// The partition between flush tunnel decks can cut a stripe in
    /// two. Transfer only the portion missing from this deck. Occupied
    /// paint on either surface still takes precedence.
    pub fn across_decks(&mut self, ink: Ink, polygon: Polygon, other: usize) {
        let [a, b] = polygon.bounds();
        let mut extra = Shape::from(polygon.clone());
        if let Some(surface) = self.surface(ink.deck, (a + b) * 0.5) {
            extra = extra.minus(surface);
        }
        self.put(ink, polygon, 0.);
        for p in extra.0 { self.put(Ink { deck: Some(other), ..ink }, p, 0.); }
    }

    pub fn tinted(&mut self, ink: Ink, polygon: Polygon, least: f64, rgb: u32) -> bool {
        let shape = self.free(ink.deck, &polygon);
        if shape.is_empty() || shape.area() < least * polygon.area() { return false; }
        let mut any = false;
        for polygon in shape.0 {
            // Corners cut off by a kerb.
            if polygon.area() < 0.01 { continue; }
            self.occupy(ink.deck, polygon.clone());
            let Ink { material, kind, evidence, confidence, deck } = ink;
            self.paint.push(Paint { material, rgb, kind, polygon, evidence, confidence, deck });
            any = true;
        }
        any
    }
}

/// Certainly within one polygon: all corners are, and no edge comes near.
fn inside(shape: &Shape, polygon: &Polygon) -> bool {
    let [lo, hi] = polygon.bounds();
    let near = |a: P, b: P| {
        let (l, h) = (a.min(b), a.max(b));
        l.x <= hi.x && h.x >= lo.x && l.y <= hi.y && h.y >= lo.y
    };
    shape.contains(lo) && !shape.0.iter().flat_map(|p| &p.rings).any(|r| (0..r.len()).any(|i| near(r[i], r[(i + 1) % r.len()])))
}

#[cfg(test)]
mod tests {
    use super::*;

    const INK: Ink = Ink { material: Material::PaintWhite, kind: Marking::Lane, evidence: Evidence::Inferred, confidence: 0., deck: None };

    #[test]
    fn stays_on_the_asphalt_and_beside_earlier_paint() {
        let road = Polygon::rectangle([P::new(-300., -3.), P::new(300., 3.)]);
        let roads = Roads { asphalt: road.into(), ..Default::default() };
        let mut canvas = Canvas::new(&roads, [P::splat(-200.), P::splat(200.)]);
        let bar = |x: f64, y: f64| Polygon::rectangle([P::new(x, y), P::new(x + 2., y + 2.)]);
        assert!(canvas.put(INK, bar(95., 0.), 0.5));
        assert!(canvas.put(INK, bar(96., 1.5), 0.2) && !canvas.put(INK, bar(95.5, 0.), 0.5));
        assert!(!canvas.put(INK, bar(20., 2.5), 0.5) && !canvas.put(INK, bar(290., 0.), 0.));
        canvas.block(None, bar(0., 0.).into());
        assert!(!canvas.put(INK, bar(0.1, 0.1), 0.5));
        let total: f64 = canvas.paint.iter().map(|p| p.polygon.area()).sum();
        // The second loses 0.5 m at the kerb and a corner to the first.
        assert!((total - 4. - (2. * 1.5 - 0.5)).abs() < 0.01, "{total}");
    }
}
