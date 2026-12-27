//! The map as the sidewalk rule asks for it (walks.rs): every loaded tile
//! whole, indexed once as it arrives. Nothing here knows about the car or a
//! map grid, so an answer follows from the place alone. One that depends on a
//! tile still on its way is None.
use super::network::{self, Way};
use super::walks::Side;
use super::{GroundKey, Plan, Vec2};
use crate::analysis::geo::GeoFrame;
use crate::analysis::route::local_position;
use crate::render::layers::buildings_mesh::winds;
use crate::scenery::details::{Class, Details, Nearby, Road};
use crate::scenery::mvt::ground::{Areas, Surface};
use crate::scenery::nearby::Theme;
use crate::scenery::TileId;
use std::ops::Range;
use std::rc::Rc;

/// This far from what people on foot use, or all the way between two such
/// places up to so far apart, metres.
const WALKED: f32 = 60.;
pub const BETWEEN: f32 = 300.;
/// The first metre of land beside the road, and a lot along it.
const VERGE: f32 = 2.;
const LOT: f32 = 5.;
/// Less land between two carriageways carries no sidewalk.
const ISLAND: f32 = 4.;
/// Houses about a street in town, and how far off. A block counts as one more
/// for every so many metres.
const HOUSES: usize = 3;
const HOME: f32 = 50.;
const BLOCK: f32 = 25.;
/// The map can be off by a lane or two. The next street over is not.
const OFF: f32 = 15.;
/// All else that has a say in a place is this near.
pub const ABOUT: f32 = 60.;

/// Things of one kind in a tile, by the cells of ground they meet.
struct Field<T> {
    items: Vec<T>,
    /// Metres to a side.
    cell: f32,
    low: Vec2,
    across: usize,
    /// Where each cell's items start in `held`.
    starts: Vec<u32>,
    held: Vec<u32>,
}

/// About the size of a block, metres.
const CELL: f32 = 40.;
/// Past the corners of any tile from its middle. Broken tiles hold coordinates
/// from anywhere: those are never found.
const FAR: f32 = 8000.;

impl<T> Field<T> {

    fn new(cell: f32, items: Vec<T>, bounds: impl Fn(&T) -> [Vec2; 2]) -> Self {
        let sane = |b: &[Vec2; 2]| b.iter().all(|p| p.abs().max_element() < FAR);
        let bounds: Vec<_> = items.iter().map(bounds).enumerate().filter(|(_, b)| sane(b)).collect();
        let (low, high) = bounds.iter().fold((Vec2::INFINITY, Vec2::NEG_INFINITY), |(lo, hi), (_, b)| (lo.min(b[0]), hi.max(b[1])));
        // All fields share one lattice.
        let low = (low / cell).floor() * cell;
        let across = if bounds.is_empty() { 0 } else { ((high - low).max_element() / cell) as usize + 1 };
        let mut field = Self { items, cell, low, across, starts: vec![0; across * across + 1], held: vec![] };
        for fill in [false, true] {
            for (i, b) in &bounds {
                for cell in field.cells(b[0], b[1]).flat_map(|(row, cells)| cells.map(move |x| row + x)) {
                    if fill {
                        // Backwards, so that a start ends up where it belongs.
                        field.starts[cell] -= 1;
                        field.held[field.starts[cell] as usize] = *i as u32;
                    } else {
                        field.starts[cell] += 1;
                    }
                }
            }
            if !fill {
                let mut sum = 0;
                for start in &mut field.starts {
                    sum += *start;
                    *start = sum;
                }
                field.held = vec![0; sum as usize];
            }
        }
        field
    }

    /// The first cell of each row between two corners, and the columns.
    fn cells(&self, low: Vec2, high: Vec2) -> impl Iterator<Item = (usize, Range<usize>)> + use<T> {
        let (across, last) = (self.across, self.across as f32 - 1.);
        let off = across == 0 || high.cmplt(self.low).any() || low.cmpgt(self.low + self.across as f32 * self.cell).any();
        let [a, b] = [low, high].map(|p| ((p - self.low) / self.cell).clamp(Vec2::ZERO, Vec2::splat(last.max(0.))).to_array().map(|v| v as usize));
        (if off { 0..0 } else { a[1]..b[1] + 1 }).map(move |y| (y * across, a[0]..b[0] + 1))
    }

    /// Whatever may lie within `reach` of `p` east, west, north or south,
    /// some of it more than once.
    fn around(&self, p: Vec2, reach: f32) -> impl Iterator<Item = &T> {
        self.cells(p - reach, p + reach)
            .flat_map(|(row, cells)| self.starts[row + cells.start]..self.starts[row + cells.end])
            .map(|i| &self.items[self.held[i as usize] as usize])
    }
}

/// Areas of one kind. Those of a lake or a suburb have outlines of a thousand
/// points, which few cells meet: the others lie wholly within or outside.
struct Land {
    /// The rings of each area.
    areas: Vec<Vec<Vec<[f32; 2]>>>,
    cells: Field<Cell>,
}

struct Cell {
    middle: Vec2,
    area: usize,
    whole: bool,
}

impl Land {
    fn new(areas: Vec<Vec<Vec<[f32; 2]>>>) -> Self {
        let cells = areas.iter().enumerate().flat_map(|(area, rings)| Self::meet(rings).into_iter().map(move |(middle, whole)| Cell { middle, area, whole }));
        Self { cells: Field::new(CELL, cells.collect(), |c| [c.middle; 2]), areas }
    }

    /// The middles of the cells that an area meets, and whether it fills them.
    fn meet(rings: &[Vec<[f32; 2]>]) -> Vec<(Vec2, bool)> {
        let points = rings.iter().flatten().map(|&p| Vec2::from(p));
        let (low, high) = points.fold((Vec2::INFINITY, Vec2::NEG_INFINITY), |(lo, hi), p| (lo.min(p), hi.max(p)));
        if low.abs().max(high.abs()).max_element() > FAR { return vec![]; }
        let cell = |p: Vec2| ((p / CELL).floor() - (low / CELL).floor()).to_array().map(|v| v as usize);
        let [w, h] = cell(high).map(|v| v + 1);
        let mut edge = vec![false; w * h];
        for ring in rings {
            let mut a = Vec2::from(ring[ring.len() - 1]);
            for b in ring.iter().map(|&p| Vec2::from(p)) {
                let ([x0, y0], [x1, y1]) = (cell(a.min(b)), cell(a.max(b)));
                for y in y0..=y1 { edge[y * w + x0..=y * w + x1].fill(true); }
                a = b;
            }
        }
        let mut out = vec![];
        for y in 0..h {
            // The same until the next edge.
            let mut inside = None;
            for x in 0..w {
                let middle = ((low / CELL).floor() + Vec2::new(x as f32, y as f32) + 0.5) * CELL;
                if edge[y * w + x] {
                    out.push((middle, false));
                    inside = None;
                } else if *inside.get_or_insert_with(|| within(rings, middle)) {
                    out.push((middle, true));
                }
            }
        }
        out
    }

    fn holds(&self, p: Vec2) -> bool {
        self.cells.around(p, 0.).any(|c| c.whole || within(&self.areas[c.area], p))
    }
}

/// Courtyards and islands are not.
fn within(rings: &[Vec<[f32; 2]>], p: Vec2) -> bool {
    rings.iter().filter(|r| winds(r, p.to_array())).count() % 2 == 1
}

/// A piece of a carriageway.
#[derive(Clone, Copy)]
pub struct Lane {
    a: Vec2,
    b: Vec2,
    half: f32,
    class: Class,
    oneway: bool,
    structure: bool,
}

impl Lane {
    pub fn of(way: &Way) -> Self {
        Self { a: way.line[0], b: way.line[1], half: way.half, class: way.class, oneway: way.oneway, structure: way.structure }
    }

    fn along<P: Fn([f32; 2]) -> Vec2>(road: &Road, place: P) -> impl Iterator<Item = Self> + use<'_, P> {
        let lane = Self { a: Vec2::ZERO, b: Vec2::ZERO, half: network::half(road), class: road.class, oneway: road.oneway || road.roundabout, structure: road.structure };
        road.line.windows(2).map(move |w| Self { a: place(w[0]), b: place(w[1]), ..lane })
    }
}

/// What a tile was read from: to tell when it changes.
enum Source {
    /// House footprint count in points and which layers supply its ground.
    Plan(Option<(usize, GroundKey)>),
    Details(Theme, Option<Rc<Details>>),
}

impl Source {
    fn plan(plan: Option<&Plan>) -> Self {
        Self::Plan(plan.map(|p| (p.points.len(), p.ground_key)))
    }

    /// None for a tile's plan.
    fn theme(&self) -> Option<Theme> {
        match self {
            Self::Plan(_) => None,
            Self::Details(theme, _) => Some(*theme),
        }
    }

    fn same(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Plan(a), Self::Plan(b)) => a == b,
            (Self::Details(s, a), Self::Details(t, b)) => s == t && a.as_ref().map(Rc::as_ptr) == b.as_ref().map(Rc::as_ptr),
            _ => false,
        }
    }
}

/// One loaded tile, in metres from its centre.
struct Quarter {
    id: TileId,
    source: Source,
    side: f32,
    /// Where its streets supersede the coarser sources for this tile.
    region: Option<[Vec2; 2]>,
    lots: Land,
    bars: Land,
    lanes: Field<Lane>,
    /// The boxes around its houses.
    houses: Field<[Vec2; 2]>,
    /// What people on foot use.
    places: Field<Vec2>,
}

impl Quarter {
    fn of_plan(id: TileId, plan: Option<&Plan>) -> Self {
        let mut new = Self::new(id, Source::plan(plan));
        let Some(plan) = plan else { return new };
        new.settle(&plan.land, Vec2::from);
        let lanes = plan.roads.iter().filter(|r| r.class >= Class::Service && !r.unpaved).flat_map(|r| Lane::along(r, Vec2::from));
        new.lanes = Self::paved(lanes.collect());
        new.houses = Field::new(CELL, plan.parts.iter().filter(|p| p.min_height < 3.).map(|p| [p.min.into(), p.max.into()]).collect(), |&b| b);
        new
    }

    fn of_details(theme: Theme, id: TileId, all: Option<&Rc<Details>>) -> Self {
        let mut new = Self::new(id, Source::Details(theme, all.cloned()));
        let Some(all) = all else { return new };
        let place = |p: [f32; 2]| {
            let (east, north) = id.local(f64::from(p[0]), f64::from(p[1]));
            Vec2::new(east as f32, north as f32)
        };
        new.region = all.regional.as_ref().map(|r| {
            let [a, b] = r.bounds.map(place);
            [a.min(b), a.max(b)]
        });
        new.settle(&all.land, place);
        let lanes = all.roads.iter().filter(|r| r.class >= Class::Service && !r.unpaved).flat_map(|r| Lane::along(r, place));
        new.lanes = Self::paved(lanes.collect());
        let paths = all.roads.iter().filter(|r| r.class == Class::Footway).flat_map(|r| r.line.windows(2)).map(|w| [place(w[0]), place(w[1])]);
        new.places = Field::new(BETWEEN / 3., places(all.crossings.iter().map(|c| place(c.at)), paths), |&p| [p; 2]);
        new
    }

    fn new(id: TileId, source: Source) -> Self {
        Self { id, source, side: id.width_m() as f32, region: None, lots: Land::new(vec![]), bars: Land::new(vec![]), lanes: Self::paved(vec![]), houses: Field::new(CELL, vec![], |&b| b), places: Field::new(CELL, vec![], |&p| [p; 2]) }
    }

    fn paved(all: Vec<Lane>) -> Field<Lane> {
        Field::new(CELL, all, |l| [l.a.min(l.b), l.a.max(l.b)])
    }

    fn settle(&mut self, land: &Areas, place: impl Fn([f32; 2]) -> Vec2) {
        let (mut lots, mut bars) = (vec![], vec![]);
        for patch in &land.patches {
            let bar = matches!(patch.surface, Surface::Railway | Surface::Ballast | Surface::Water);
            if !bar && patch.surface.zone().is_none() { continue; }
            let rings: Vec<Vec<[f32; 2]>> = land.rings[patch.rings.clone()].iter().filter(|r| !r.is_empty()).map(|r| land.points[r.clone()].iter().map(|&p| place(p).to_array()).collect()).collect();
            if bar { &mut bars } else { &mut lots }.push(rings);
        }
        [self.lots, self.bars] = [lots, bars].map(Land::new);
    }

    fn of(&self, theme: Option<Theme>) -> bool {
        self.source.theme() == theme
    }
}

/// All loaded tiles.
#[derive(Default)]
pub struct Town {
    quarters: Vec<Quarter>,
    /// Street details that are missing will still come.
    pub coming: bool,
    /// Changes with what is known.
    pub version: u64,
}

impl Town {
    /// Takes in the tiles that have loaded, None where the map has nothing,
    /// and forgets those that are gone. Asks `turn` before each new one. One
    /// that has to wait stays as it was, or still on its way. True once all
    /// are in.
    pub fn learn<'a>(&mut self, plans: impl Iterator<Item = (TileId, Option<&'a Plan>)>, details: &Nearby, mut turn: impl FnMut() -> bool) -> bool {
        let mut old = std::mem::take(&mut self.quarters);
        let before = (old.len(), self.coming);
        let (mut kept, mut ready) = (0, true);
        let plans = plans.map(|(id, plan)| (id, plan, Source::plan(plan)));
        let details_of = details.whole.iter().map(|(theme, id, all)| (*id, None, Source::Details(*theme, all.clone())));
        for (id, plan, source) in plans.chain(details_of) {
            let same = old.iter().position(|q| q.id == id && q.source.same(&source));
            ready &= same.is_some() || ready && turn();
            let stale = || old.iter().position(|q| !ready && q.id == id && q.of(source.theme()));
            if let Some(i) = same.or_else(stale) {
                kept += 1;
                self.quarters.push(old.swap_remove(i));
            } else if ready {
                self.quarters.push(match &source {
                    Source::Plan(_) => Quarter::of_plan(id, plan),
                    Source::Details(theme, all) => Quarter::of_details(*theme, id, all.as_ref()),
                });
            }
        }
        self.coming = details.coming || !ready;
        self.version += u64::from((kept, self.coming) != before || kept != self.quarters.len());
        ready
    }

    /// The town in metres east and north of an origin.
    pub fn about(&self, origin: (f64, f64)) -> About<'_> {
        let streets = |id| self.quarters.iter().any(|q| q.id == id && q.of(Some(Theme::Roads)) && !q.lanes.items.is_empty());
        let quarters = self.quarters.iter().map(|quarter| {
            let (e, n) = local_position(origin, quarter.id.center());
            Near { by: Vec2::new(e as f32, n as f32), quarter, streets: !quarter.of(None) || !streets(quarter.id) }
        });
        About { quarters: quarters.collect(), coming: self.coming }
    }

    /// Left and right of the street a car at `geo` drives along.
    pub fn driven(&self, geo: &GeoFrame) -> Option<[Side; 2]> {
        let car = geo.car();
        // One metre ahead is up the scene's z axis.
        let to_map = geo.enu_to_scene(car).inverse();
        let ahead = to_map.transform_vector3(glam::Vec3::NEG_Z);
        self.about(car).driven(Vec2::ZERO, Vec2::new(ahead.x, ahead.y).normalize_or_zero())
    }
}

struct Near<'a> {
    by: Vec2,
    quarter: &'a Quarter,
    /// The street details know the roads of a tile better than its plan.
    streets: bool,
}

/// See [`Town::about`].
pub struct About<'a> {
    quarters: Vec<Near<'a>>,
    coming: bool,
}

impl About<'_> {
    /// The tiles that can hold something within `reach` of `p`, and `p` in
    /// each.
    fn at(&self, p: Vec2, reach: f32) -> impl Iterator<Item = (&Near<'_>, Vec2)> {
        self.quarters.iter().map(move |near| (near, p - near.by)).filter(move |(near, p)| {
            // Areas and lines go on a little past their tile.
            p.abs().cmple(Vec2::splat(0.55 * near.quarter.side + reach)).all()
        })
    }

    /// Whether everything of a theme within `reach` of `p` has loaded.
    fn covered(&self, theme: Option<Theme>, p: Vec2, reach: f32) -> bool {
        let inside = |near: &Near| {
            // Neighbours measure their sides a little differently.
            let half = 0.5 * near.quarter.side + 1.;
            let sides = (near.by + half).min(p + reach) - (near.by - half).max(p - reach);
            sides.max(Vec2::ZERO).element_product()
        };
        self.quarters.iter().filter(|n| n.quarter.of(theme)).map(inside).sum::<f32>() > 3.99 * reach * reach
    }

    /// Left and right of `lane` at `at`, seen along it.
    pub fn beside(&self, at: Vec2, along: Vec2, lane: &Lane) -> Option<[Side; 2]> {
        let &Lane { half, class, oneway, structure, .. } = lane;
        if !(Class::Restricted..Class::Trunk).contains(&class) { return Some([Side::Never; 2]); }
        // There is no verge up there: what is behind the kerb is for walking.
        if structure { return Some([Side::Kerbed; 2]); }
        let loaded = |theme| self.covered(theme, at, ABOUT) || theme.is_some() && !self.coming;
        if !loaded(None) || !loaded(Some(Theme::Base)) { return None; }
        let left = along.perp();
        let holds = |land: fn(&Quarter) -> &Land, p: Vec2| self.at(p, 0.).any(|(n, p)| land(n.quarter).holds(p));
        let lots = [left, -left].map(|out| holds(|q| &q.lots, at + out * (half + LOT)));
        if !lots.contains(&true) && !self.settled(at) { return Some([Side::Never; 2]); }
        let barred = [left, -left].map(|out| holds(|q| &q.bars, at + out * (half + VERGE)));
        // A main road past lots has one, whoever walks there.
        let main = class > Class::Tertiary;
        let walked = class <= Class::Residential || lots.iter().any(|&l| !l || !main) && self.walked(at)?;
        Some([0, 1].map(|side| {
            // On both sides the road only crosses it.
            if barred[side] && !barred[1 - side] { return Side::Never; }
            let out = if side == 0 { left } else { -left };
            if oneway && self.divided(at, along, out, half) { return Side::Never; }
            // Homes open directly onto a shared drive. Require a measured
            // kerb even when there are pedestrians in the neighbourhood.
            if class == Class::Restricted { return Side::Kerbed; }
            match lots[side] {
                _ if walked => Side::Town,
                true if main => Side::Town,
                true => Side::Kerbed,
                false => Side::Never,
            }
        }))
    }

    /// Whether houses stand about `at`.
    fn settled(&self, at: Vec2) -> bool {
        let mut found: Vec<&[Vec2; 2]> = vec![];
        let mut count = 0;
        for (near, p) in self.at(at, HOME) {
            for house in near.quarter.houses.around(p, HOME).filter(|h| h[0].cmple(p + HOME).all() && h[1].cmpge(p - HOME).all()) {
                if found.iter().any(|f| std::ptr::eq(*f, house)) { continue; }
                found.push(house);
                count += 1 + ((house[1] - house[0]).max_element() / BLOCK) as usize;
                if count >= HOUSES { return true; }
            }
        }
        false
    }

    fn lanes(&self, at: Vec2, reach: f32) -> impl Iterator<Item = (Vec2, Lane)> + use<'_> {
        // Another map's version of the same road is not a parallel lane.
        // A survey can cover just one corner of a tile.
        let surveyed = self.quarters.iter().find_map(|n| {
            let [lo, hi] = n.quarter.region?;
            let p = at - n.by;
            (p.cmpge(lo).all() && p.cmple(hi).all()).then_some(n.quarter.id)
        });
        self.at(at, reach).filter(move |(n, _)| n.streets && (Some(n.quarter.id) != surveyed || n.quarter.region.is_some()))
            .flat_map(move |(n, p)| n.quarter.lanes.around(p, reach).map(|l| (n.by, *l)))
    }

    /// Whether another carriageway of the same road lies right beside this one,
    /// on the side of `out`.
    fn divided(&self, at: Vec2, along: Vec2, out: Vec2, half: f32) -> bool {
        self.lanes(at, half + ISLAND + 15.).filter(|(_, l)| l.oneway && l.class != Class::Service).any(|(by, l)| {
            let (a, b) = (l.a + by - at, l.b + by - at);
            let (from, to) = (a.dot(along), b.dot(along));
            if from.max(to) < 0. || from.min(to) > 0. || (b - a).normalize_or_zero().dot(along).abs() < 0.9 { return false; }
            let gap = a.lerp(b, from / (from - to)).dot(out) - half - l.half;
            (-half..ISLAND).contains(&gap)
        })
    }

    /// Whether people walk at `p`: near a place they use, or on the way from
    /// one to another, bends included.
    fn walked(&self, p: Vec2) -> Option<bool> {
        let places = |reach: f32| self.at(p, reach).flat_map(move |(n, p)| n.quarter.places.around(p, reach).map(move |q| *q - p));
        // Settles most streets in town, without an angle for every place.
        if places(WALKED).any(|d| d.length_squared() < WALKED * WALKED) { return Some(true); }
        let mut around = [f32::INFINITY; 12];
        for d in places(BETWEEN) {
            let far = d.length_squared();
            if far < BETWEEN * BETWEEN {
                let k = hour(d);
                around[k] = around[k].min(far.sqrt());
            }
        }
        if (0..12).any(|k| (4..9).any(|across| around[k] + around[(k + across) % 12] < BETWEEN)) { return Some(true); }
        if self.covered(Some(Theme::Roads), p, BETWEEN) { return Some(false); }
        // Without street details nobody can tell.
        (!self.coming).then_some(true)
    }

    /// Left and right of the street the car took through `at`, going `along`.
    fn driven(&self, at: Vec2, along: Vec2) -> Option<[Side; 2]> {
        if self.coming && !self.covered(Some(Theme::Roads), at, OFF) { return None; }
        let lane = self.lanes(at, OFF).filter_map(|(by, l)| {
            let ab = l.b - l.a;
            let foot = by + l.a + ab * ((at - by - l.a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0., 1.);
            let off = foot.distance(at);
            let run = ab.normalize_or_zero();
            (off < OFF && run.dot(along).abs() > 0.8).then(|| (off + 12. * run.perp_dot(along).abs(), foot, run * run.dot(along).signum(), l))
        }).min_by(|a, b| a.0.total_cmp(&b.0));
        match lane {
            Some((_, foot, run, l)) => self.beside(foot, run, &l),
            // No street of the map.
            None => self.covered(None, at, OFF).then_some([Side::Never; 2]),
        }
    }
}

/// Which twelfth of a turn a direction lies in, counterclockwise from east.
fn hour(d: Vec2) -> usize {
    const TAN: [f32; 2] = [0.577_350_26, 1.732_050_8];
    let (quarter, along, up) = match d {
        _ if d.x > 0. && d.y >= 0. => (0, d.x, d.y),
        _ if d.x <= 0. && d.y > 0. => (1, d.y, -d.x),
        _ if d.x < 0. => (2, -d.x, -d.y),
        _ => (3, -d.y, d.x),
    };
    3 * quarter + TAN.iter().filter(|t| up >= along * **t).count()
}

/// What people on foot use in a tile: crossings and footways. One of several
/// within a few metres is enough.
fn places(crossings: impl Iterator<Item = Vec2>, paths: impl Iterator<Item = [Vec2; 2]>) -> Vec<Vec2> {
    const SPOT: f32 = 9.;
    let paths = paths.flat_map(|[a, b]| {
        let steps = (a.distance(b) / 12.).ceil().clamp(1., 200.);
        (0..=steps as usize).map(move |k| a.lerp(b, k as f32 / steps))
    });
    // Tens of thousands in a city: sort plain numbers.
    let spot = |p: Vec2| (p / SPOT).to_array().map(|v| (v.floor() as i32).clamp(-0x8000, 0x7fff) + 0x8000);
    let mut places: Vec<(u32, Vec2)> = crossings.chain(paths).map(|p| { let [x, y] = spot(p); ((x << 16 | y) as u32, p) }).collect();
    places.sort_unstable_by_key(|p| p.0);
    // The same one whatever the order they came in.
    places.chunk_by(|a, b| a.0 == b.0).filter_map(|same| same.iter().map(|p| p.1).min_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)))).collect()
}

#[cfg(test)]
mod tests {
    use super::super::network::tests::road;
    use super::*;
    use crate::scenery::details::Crossing;
    use crate::scenery::mvt::{ground::Patch, Buildings, Footprint};

    const TILE: TileId = TileId { z: 14, x: 8580, y: 5738 };

    /// Houses at these places, and land by its corners.
    fn plan(houses: &[[f32; 2]], land: &[(Surface, [f32; 4])]) -> Plan {
        let size = TILE.width_m() as f32;
        let mut b = Buildings::default();
        for &[x, y] in houses {
            let start = b.points.len();
            b.points.extend([[x, y + 10.], [x + 10., y + 10.], [x + 10., y], [x, y]].map(|[x, y]| [0.5 + x / size, 0.5 - y / size]));
            b.rings.push(start..start + 4);
            b.footprints.push(Footprint { rings: b.rings.len() - 1..b.rings.len(), height: 8., min_height: 0., colour: None, design: Default::default() });
        }
        let mut plan = Plan::new(TILE, &b);
        for &(surface, [w, s, e, n]) in land {
            let start = plan.land.points.len();
            plan.land.points.extend([[w, s], [e, s], [e, n], [w, n]]);
            plan.land.rings.push(start..start + 4);
            plan.land.patches.push(Patch::new(plan.land.rings.len() - 1..plan.land.rings.len(), surface));
        }
        plan
    }

    fn units([x, y]: [f32; 2]) -> [f32; 2] {
        let size = TILE.width_m() as f32;
        [0.5 + x / size, 0.5 - y / size]
    }

    fn crossings(at: &[[f32; 2]]) -> Details {
        Details { crossings: at.iter().map(|&at| Crossing { at: units(at), zebra: true, yellow: true, signals: false, island: false }).collect(), ..Default::default() }
    }

    #[test]
    fn a_regional_lane_is_not_another_carriageway_of_the_base_road() {
        let mut plan = plan(&[], &[]);
        plan.roads.push(road(Class::Primary, true, &[[-200., 0.], [200., 0.]]));
        let regional = crate::scenery::region::Region { bounds: [units([-50., 50.]), units([50., -50.])], ..Default::default() };
        let roads = vec![road(Class::Secondary, true, &[units([-50., 2.]), units([50., 2.])])];
        let d = Details { roads, regional: Some(regional), ..Default::default() };
        let details = Nearby { whole: vec![(Theme::Region, TILE, Some(Rc::new(d)))], ..Default::default() };
        let mut town = Town::default();
        town.learn(std::iter::once((TILE, Some(&plan))), &details, || true);
        let here = town.about(TILE.center());
        for (x, expected) in [(0., Class::Secondary), (140., Class::Primary)] {
            // A segment can be returned by more than one spatial cell.
            let mut lanes = here.lanes(Vec2::new(x, 0.), 10.);
            assert_eq!(lanes.next().map(|(_, l)| l.class), Some(expected));
            assert!(lanes.all(|(_, l)| l.class == expected));
        }
    }

    /// Left and right of each road's middle, heading east.
    fn told(plan: &mut Plan, roads: &[Road], zebras: &[[f32; 2]]) -> Vec<[Side; 2]> {
        plan.roads = roads.to_vec();
        let details = Nearby { whole: vec![(Theme::Roads, TILE, Some(Rc::new(crossings(zebras))))], ..Default::default() };
        let mut town = Town::default();
        town.learn(std::iter::once((TILE, Some(&*plan))), &details, || true);
        let town = town.about(TILE.center());
        roads.iter().map(|r| town.driven((Vec2::from(r.line[0]) + Vec2::from(r.line[1])) * 0.5, Vec2::X).unwrap()).collect()
    }

    #[test]
    fn each_side_of_a_street_is_told_by_the_land_along_it() {
        use Side::*;
        let street = |class, y: f32| road(class, false, &[[-300., y], [300., y]]);
        let mut rails = plan(&[], &[(Surface::Railway, [-400., 5., 400., 60.]), (Surface::Industrial, [-400., -60., 400., -5.])]);
        let main = [street(Class::Secondary, 0.)];
        assert_eq!(told(&mut rails, &main, &[]), [[Never, Town]]);
        let lesser = [street(Class::Tertiary, 0.)];
        assert_eq!(told(&mut rails, &lesser, &[]), [[Never, Kerbed]]);
        assert_eq!(told(&mut rails, &lesser, &[[40., 0.]]), [[Never, Town]]);
        assert_eq!(told(&mut rails, &[street(Class::Restricted, 1.)], &[]), [[Never, Kerbed]]);
        // The road crosses the tracks: they say nothing about its sides.
        let mut across = plan(&[[-20., 20.], [20., 20.], [0., 40.]], &[(Surface::Railway, [-40., -60., 40., 60.])]);
        assert_eq!(told(&mut across, &main, &[[40., 0.]]), [[Town, Town]]);
        let mut homes = plan(&[[-20., 20.], [20., 20.], [0., 40.]], &[]);
        assert_eq!(told(&mut homes, &[street(Class::Restricted, 0.)], &[]), [[Kerbed; 2]]);
        let both = [street(Class::Residential, 0.), street(Class::Residential, 400.), street(Class::Tertiary, -30.), street(Class::Service, -10.)];
        assert_eq!(told(&mut homes, &both, &[]), [[Town; 2], [Never; 2], [Never; 2], [Never; 2]]);
        // Two carriageways, and nobody walks between them.
        let divided = [road(Class::Primary, true, &[[300., 0.], [-300., 0.]]), road(Class::Primary, true, &[[-300., -10.], [300., -10.]])];
        assert_eq!(told(&mut homes, &divided, &[[40., 0.]]), [[Town, Never], [Never, Town]]);
    }

    #[test]
    fn a_tile_that_waits_for_its_turn_counts_as_on_its_way() {
        let small = plan(&[[0., 0.]], &[]);
        let large = plan(&[[0., 0.], [30., 0.]], &[]);
        let next = TileId { x: TILE.x + 1, ..TILE };
        let mut town = Town::default();
        let mut turns = |plans: [(TileId, Option<&Plan>); 2], turns: usize| {
            let mut left = turns;
            let done = town.learn(plans.into_iter(), &Nearby::default(), || { left = left.wrapping_sub(1); left < turns });
            (done, town.coming, town.quarters.iter().map(|q| q.houses.items.len()).collect::<Vec<_>>())
        };
        assert_eq!(turns([(TILE, Some(&small)), (next, Some(&large))], 1), (false, true, vec![1]));
        assert_eq!(turns([(TILE, Some(&small)), (next, Some(&large))], 1), (true, false, vec![1, 2]));
        // Until then it stays as it was.
        assert_eq!(turns([(TILE, Some(&large)), (next, Some(&large))], 0), (false, true, vec![1, 2]));
        assert_eq!(turns([(TILE, Some(&large)), (next, Some(&large))], 1), (true, false, vec![2, 2]));
    }

    #[test]
    fn nothing_is_told_before_all_that_matters_has_loaded() {
        let side = TILE.width_m() as f32;
        let mut land = plan(&[], &[(Surface::Residential, [-0.5 * side, -60., 0.5 * side, 60.])]);
        land.roads = vec![road(Class::Tertiary, false, &[[-0.5 * side, 0.], [0.5 * side, 0.]])];
        let next = TileId { x: TILE.x + 1, ..TILE };
        let mut town = Town::default();
        let mut ask = |plans: &[(TileId, Option<&Plan>)], details: &Nearby| {
            assert!(town.learn(plans.iter().copied(), details, || true));
            let version = town.version;
            assert!(town.learn(plans.iter().copied(), details, || panic!("nothing new")));
            assert_eq!(town.version, version, "nothing new");
            let town = town.about(TILE.center());
            [0., 0.5 * side - 30.].map(|x| town.driven(Vec2::new(x, 2.), Vec2::X))
        };
        let own = (TILE, Some(&land));
        let mut details = Nearby::default();
        let [town, kerbed] = [Side::Town, Side::Kerbed].map(|side| Some([side; 2]));
        assert_eq!(ask(&[], &details), [None; 2]);
        assert_eq!(ask(&[own], &details), [town, None]);
        // Nothing there is an answer too.
        assert_eq!(ask(&[own, (next, None)], &details), [town; 2]);
        // Street details are on their way.
        details.coming = true;
        assert_eq!(ask(&[own, (next, None)], &details), [None; 2]);
        details.whole = vec![(Theme::Base, TILE.ancestor(13), None), (Theme::Roads, TILE, None)];
        assert_eq!(ask(&[own, (next, None)], &details), [kerbed, None], "people may walk past the border");
        details.whole.push((Theme::Roads, next, Some(Rc::new(crossings(&[[-0.5 * side + 9., 0.]])))));
        assert_eq!(ask(&[own, (next, None)], &details), [kerbed, town]);
    }

    #[test]
    fn directions_are_told_by_the_hour() {
        let told: Vec<_> = (0..36).map(|i| hour(Vec2::from_angle((i as f32 + 0.5) * std::f32::consts::TAU / 36.) * 70.)).collect();
        assert_eq!(told, (0..36).map(|i| i / 3).collect::<Vec<_>>());
        assert_eq!([Vec2::X, Vec2::Y, Vec2::NEG_X, Vec2::NEG_Y].map(hour), [0, 3, 6, 9]);
    }

    #[test]
    fn people_walk_between_two_crossings_but_not_far_past_the_last() {
        let details = Nearby { whole: vec![(Theme::Roads, TILE, Some(Rc::new(crossings(&[[0., 0.], [240., 0.]]))))], ..Default::default() };
        let mut town = Town::default();
        town.learn(std::iter::empty(), &details, || true);
        let town = town.about(TILE.center());
        assert_eq!([-90., -50., 100., 140., 290., 310.].map(|x| town.walked(Vec2::new(x, 0.)).unwrap()), [false, true, true, true, true, false]);
    }

    #[test]
    fn an_area_told_by_cells_is_the_same_as_its_outline() {
        // A lake with an island, all about the seams of the cells.
        let ring = |middle: Vec2, r: f32, n: usize| (0..n).map(|i| (middle + Vec2::from_angle(i as f32 / n as f32 * std::f32::consts::TAU) * r * (1. + 0.3 * (i % 5) as f32)).to_array()).collect::<Vec<_>>();
        let lake = vec![ring(Vec2::new(-90., 40.), 260., 60), ring(Vec2::new(-60., 0.), 70., 12)];
        let land = Land::new(vec![lake.clone(), vec![ring(Vec2::splat(700.), 9., 4)], vec![vec![[f32::NAN, 0.], [9., 9.], [f32::INFINITY, 3.]]]]);
        let told = |p: Vec2| land.holds(p);
        for p in (0..4000).map(|i| Vec2::new((i * 53 % 1100) as f32 - 550., (i * 29 % 1100) as f32 - 550.)) {
            assert_eq!(told(p), within(&lake, p), "{p}");
        }
        assert!(told(Vec2::splat(700.)) && land.cells.items.iter().filter(|c| c.whole).count() > 50);
    }

    #[test]
    fn a_field_finds_all_that_is_near_whatever_its_size() {
        let boxes: Vec<[Vec2; 2]> = (0..200).map(|i| {
            let low = Vec2::new((i * 37 % 1600) as f32 - 800., (i * 91 % 1600) as f32 - 800.);
            [low, low + Vec2::new((i % 7) as f32 * 90., (i % 5) as f32 * 30.)]
        }).chain([[Vec2::splat(-9e9), Vec2::splat(f32::NAN)]]).collect();
        let field = Field::new(CELL, boxes.clone(), |b| *b);
        for p in (0..400).map(|i| Vec2::new((i * 53 % 2000) as f32 - 1000., (i * 29 % 2000) as f32 - 1000.)) {
            for reach in [0., 45.] {
                let near = |b: &&[Vec2; 2]| b[0].cmple(p + reach).all() && b[1].cmpge(p - reach).all();
                let count = |all: &mut dyn Iterator<Item = &[Vec2; 2]>| all.filter(near).map(|b| b.map(|v| v.to_array().map(f32::to_bits))).collect::<std::collections::BTreeSet<_>>();
                assert_eq!(count(&mut field.around(p, reach)), count(&mut boxes[..200].iter()));
            }
        }
    }
}
