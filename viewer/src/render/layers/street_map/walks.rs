//! Which sides of a street have a sidewalk. That is a matter of the place: it
//! follows from the map around it and, on our road, from the kerbs measured
//! along it. It never asks where the car is or where a map grid begins.
use super::network::Way;
use super::raster::Segment;
use super::{Grid, Plan, Vec2};
use crate::analysis::route::local_position;
use crate::render::layers::buildings_mesh::winds;
use crate::scenery::details::{Class, Nearby, Road};
use crate::scenery::mvt::ground::{Areas, Patch, Surface};
use crate::scenery::TileId;
use std::ops::Range;

/// Metres along a street that have a say in whether a place has a sidewalk.
pub const REACH: f32 = KERBS + GAP + LEAST + RETURN;
/// The least pitch of stations that follows the map.
pub const PITCH: f32 = 4.;
/// Kerbs are judged by those this far to either side.
const KERBS: f32 = 30.;
/// Up to this long a break is a driveway or doubt, but for a wall or rails.
const GAP: f32 = 80.;
/// Nobody builds a shorter sidewalk.
const LEAST: f32 = 40.;
/// One narrows away over the length of a kerb return.
const RETURN: f32 = 4.;

/// This far from what people on foot use, or all the way between two such
/// places up to so far apart, metres.
const WALKED: f32 = 60.;
const BETWEEN: f32 = 300.;
/// The first metre of land beside the road, and a lot along it.
const VERGE: f32 = 2.;
const LOT: f32 = 5.;
/// Less land between two carriageways carries no sidewalk.
const ISLAND: f32 = 4.;
/// Houses about a street in town, and how far off.
const HOUSES: usize = 3;
const HOME: f32 = 50.;

/// What the map says about one side of a street.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Side {
    /// Rails, water or another carriageway leave no room, or it is out of
    /// town.
    #[default]
    Never,
    /// A lesser road past lots, and nothing shows that people walk there. A
    /// measured kerb does.
    Kerbed,
    /// A sidewalk, unless there is a wall.
    Town,
}

/// One side of a street at a place along it.
#[derive(Clone, Copy, Debug)]
pub struct Station {
    /// Metres along the street, rising.
    pub at: f32,
    pub side: Side,
    /// What is at the kerb: 1 a raised one, 0 a wall, a half neither or
    /// unknown.
    pub lined: f32,
}

/// How much of a sidewalk's width each station has, 0 to 1, evenly in
/// between. Only stations within [`REACH`] of one count, so any stretch can be
/// asked for with that much around it: the next goes on where it ends. The
/// first and last stand for what lies beyond.
pub fn sidewalk(stations: &[Station]) -> Vec<f32> {
    let n = stations.len();
    let at = |i: usize| stations[i].at;
    let (mut from, mut to) = (0, 0);
    let kerbs: Vec<f32> = (0..n).map(|i| {
        while at(i) - at(from) > KERBS { from += 1; }
        while to < n && at(to) - at(i) <= KERBS { to += 1; }
        stations[from..to].iter().map(|s| s.lined).sum::<f32>() / (to - from) as f32
    }).collect();
    let mut walk: Vec<bool> = stations.iter().zip(&kerbs).map(|(s, &kerb)| match s.side {
        Side::Never => false,
        Side::Kerbed => kerb > 0.55,
        Side::Town => kerb > 0.2,
    }).collect();
    let mut turn = |value: bool, least: f32, keep: &dyn Fn(usize) -> bool| {
        let mut from = 0;
        while from < n {
            let to = (from..n).find(|&k| walk[k] != walk[from]).unwrap_or(n);
            // One that reaches the end goes on.
            if walk[from] == value && from > 0 && to < n && at(to) - at(from) < least && (from..to).all(keep) {
                walk[from..to].fill(!value);
            }
            from = to;
        }
    };
    turn(false, GAP, &|k| stations[k].side != Side::Never && kerbs[k] > 0.3);
    turn(true, LEAST, &|_| true);
    // The width by the nearest station without, on either side.
    let mut width = vec![1_f32; n];
    let (mut before, mut after) = (f32::NEG_INFINITY, f32::INFINITY);
    for i in 0..n {
        if !walk[i] { before = at(i); }
        width[i] = width[i].min((at(i) - before) / RETURN);
    }
    for i in (0..n).rev() {
        if !walk[i] { after = at(i); }
        width[i] = width[i].min((after - at(i)) / RETURN);
    }
    width
}

struct Shape<'a> {
    low: Vec2,
    high: Vec2,
    /// From its tile's centre to the origin.
    by: Vec2,
    land: &'a Areas,
    patch: &'a Patch,
}

impl Shape<'_> {
    fn holds(&self, p: Vec2) -> bool {
        p.cmpge(self.low).all() && p.cmple(self.high).all() && {
            let p = (p - self.by).to_array();
            let ring = |r: &Range<usize>| winds(&self.land.points[r.clone()], p);
            self.land.rings[self.patch.rings.clone()].iter().filter(|r| ring(r)).count() % 2 == 1
        }
    }
}

/// A piece of a carriageway.
#[derive(Clone, Copy)]
struct Lane {
    a: Vec2,
    b: Vec2,
    half: f32,
    class: Class,
    oneway: bool,
    structure: bool,
}

impl Lane {
    fn of(way: &Way, a: Vec2, b: Vec2) -> Self {
        Self { a, b, half: way.half, class: way.class, oneway: way.oneway, structure: way.structure }
    }
}

/// What people on foot use about an origin. Reading it off a whole tile takes
/// longer than the rest of a [`Town`]: keep it. None before the details load.
#[derive(Default)]
pub struct Footways(Option<Vec<Vec2>>);

impl Footways {
    /// For a [`Town`] with the same origin and reach.
    pub fn new(origin: (f64, f64), reach: f32, details: &Nearby) -> Self {
        let reach = Vec2::splat(reach + BETWEEN);
        Self(details.tiles.iter().any(|(_, d)| !d.roads.is_empty()).then(|| details.tiles.iter().flat_map(|(id, d)| {
            let (e, n) = local_position(origin, id.center());
            let by = Vec2::new(e as f32, n as f32);
            places(d.crossings.iter().map(|c| c.at.into()), &d.roads).into_iter().map(move |p| p + by)
        }).filter(|p| p.abs().cmple(reach).all()).collect()))
    }
}

/// The map about a place, in metres east and north of an origin.
pub struct Town<'a> {
    /// Lots, and what leaves no room for a sidewalk.
    lots: Vec<Shape<'a>>,
    bars: Vec<Shape<'a>>,
    plans: Vec<(Vec2, &'a Plan)>,
    footways: &'a Footways,
    lanes: Vec<Lane>,
}

impl<'a> Town<'a> {
    /// Holds what matters to streets up to `reach` east, west, north or south
    /// of the origin.
    pub fn new<'p: 'a>(origin: (f64, f64), reach: f32, plans: impl Iterator<Item = &'p Plan>, details: &'a Nearby, footways: &'a Footways, networks: impl Iterator<Item = (TileId, &'a [Way])>) -> Self {
        let by = |tile: TileId| {
            let (e, n) = local_position(origin, tile.center());
            Vec2::new(e as f32, n as f32)
        };
        let near = |low: Vec2, high: Vec2, more: f32| low.cmple(Vec2::splat(reach + more)).all() && high.cmpge(Vec2::splat(-reach - more)).all();
        let plans: Vec<(Vec2, &'a Plan)> = plans.map(|p| (by(p.tile), p)).collect();
        let mut town = Self { lots: vec![], bars: vec![], plans, footways, lanes: vec![] };
        let lands = town.plans.iter().map(|(by, p)| (*by, &p.land)).chain(details.tiles.iter().map(|(id, d)| (by(*id), &d.land)));
        for (by, land) in lands.collect::<Vec<_>>() {
            for patch in &land.patches {
                let bars = matches!(patch.surface, Surface::Railway | Surface::Ballast | Surface::Water);
                if !bars && patch.surface.zone().is_none() { continue; }
                let points = land.rings[patch.rings.clone()].iter().flat_map(|r| &land.points[r.clone()]);
                let (low, high) = points.fold((Vec2::INFINITY, Vec2::NEG_INFINITY), |(lo, hi), &p| (lo.min(p.into()), hi.max(p.into())));
                let shape = Shape { low: low + by, high: high + by, by, land, patch };
                if !near(shape.low, shape.high, 2. * LOT) { continue; }
                if bars { town.bars.push(shape) } else { town.lots.push(shape) }
            }
        }
        for (id, ways) in networks {
            let by = by(id);
            for way in ways.iter().filter(|w| w.class >= Class::Service) {
                town.lanes.extend(way.line.windows(2).map(|w| Lane::of(way, w[0] + by, w[1] + by)).filter(|l| near(l.a.min(l.b), l.a.max(l.b), 30.)));
            }
        }
        town
    }

    /// The one-way carriageways that can lie beside a place between `low`
    /// and `high`. Picked once for a whole street: there are thousands.
    fn carriageways(&self, low: Vec2, high: Vec2) -> Vec<Lane> {
        const OFF: f32 = 40.;
        self.lanes.iter().filter(|l| {
            l.oneway && l.class != Class::Service && l.a.min(l.b).cmple(high + OFF).all() && l.a.max(l.b).cmpge(low - OFF).all()
        }).copied().collect()
    }

    /// Left and right of `lane` at `at`, seen along it, with the
    /// [`Self::carriageways`] there.
    fn beside(&self, at: Vec2, along: Vec2, lane: &Lane, others: &[Lane]) -> [Side; 2] {
        let &Lane { half, class, oneway, structure, .. } = lane;
        if !(Class::Living..Class::Trunk).contains(&class) { return [Side::Never; 2]; }
        // There is no verge up there: what is behind the kerb is for walking.
        if structure { return [Side::Kerbed; 2]; }
        let left = along.perp();
        let lots = [left, -left].map(|out| self.lots.iter().any(|s| s.holds(at + out * (half + LOT))));
        let settled = || {
            let mut houses = 0;
            for (by, plan) in &self.plans {
                plan.near((at - *by).to_array(), HOME, |i| houses += usize::from(plan.parts[i as usize].min_height < 3.));
            }
            houses >= HOUSES
        };
        if !lots.contains(&true) && !settled() { return [Side::Never; 2]; }
        let barred = [left, -left].map(|out| self.bars.iter().any(|s| s.holds(at + out * (half + VERGE))));
        let walked = class <= Class::Residential || self.footways.0.as_ref().is_none_or(|places| walked(at, places));
        [0, 1].map(|side| {
            // On both sides the road only crosses it.
            if barred[side] && !barred[1 - side] { return Side::Never; }
            let out = if side == 0 { left } else { -left };
            let divided = |l: &Lane| {
                let (a, b) = (l.a - at, l.b - at);
                let (from, to) = (a.dot(along), b.dot(along));
                if from.max(to) < 0. || from.min(to) > 0. || (b - a).normalize_or_zero().dot(along).abs() < 0.9 { return false; }
                let gap = a.lerp(b, from / (from - to)).dot(out) - half - l.half;
                (-half..ISLAND).contains(&gap)
            };
            if oneway && others.iter().any(divided) { return Side::Never; }
            match lots[side] {
                _ if walked => Side::Town,
                true if class > Class::Tertiary => Side::Town,
                true => Side::Kerbed,
                false => Side::Never,
            }
        })
    }

    /// The sidewalks along a stretch of our road, left and right, in metres
    /// driven: how much of the full width there is every [`PITCH`], evenly in
    /// between. `place` is where the path is and heads after so many metres,
    /// `lined` what was measured at its kerbs ([`Station`]). Both are asked
    /// up to [`REACH`] past the stretch, and so is the map.
    pub fn along(&self, stretch: Range<f32>, place: impl Fn(f32) -> (Vec2, Vec2), lined: impl Fn(f32) -> [f32; 2]) -> Vec<(f32, [f32; 2])> {
        let [from, to] = [((stretch.start - REACH) / PITCH).floor(), ((stretch.end + REACH) / PITCH).ceil()].map(|k| k as i32);
        let told: Vec<_> = (from..=to).map(|k| k as f32 * PITCH).map(|at| {
            let (p, along) = place(at);
            (at, self.driven(p, along), lined(at))
        }).collect();
        let [left, right] = [0, 1].map(|s| sidewalk(&told.iter().map(|&(at, side, lined)| Station { at, side: side[s], lined: lined[s] }).collect::<Vec<_>>()));
        told.iter().zip(left.into_iter().zip(right)).filter(|(t, _)| t.0 >= stretch.start - PITCH && t.0 <= stretch.end + PITCH).map(|(t, (l, r))| (t.0, [l, r])).collect()
    }

    /// Left and right of the street the car took through `at`, going `along`.
    fn driven(&self, at: Vec2, along: Vec2) -> [Side; 2] {
        // The map can be off by a lane or two. The next street over is not.
        const OFF: f32 = 15.;
        let lane = self.lanes.iter().filter_map(|l| {
            let ab = l.b - l.a;
            let foot = l.a + ab * ((at - l.a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0., 1.);
            let off = foot.distance(at);
            let run = ab.normalize_or_zero();
            (off < OFF && run.dot(along).abs() > 0.8).then(|| (off + 12. * run.perp_dot(along).abs(), foot, run * run.dot(along).signum(), l))
        }).min_by(|a, b| a.0.total_cmp(&b.0));
        lane.map_or([Side::Never; 2], |(_, foot, run, l)| self.beside(foot, run, l, &self.carriageways(foot, foot)))
    }
}

/// A straight piece of street with its sidewalks, left and right.
#[derive(Clone, Copy, Debug)]
pub struct Piece {
    pub road: Segment,
    pub sides: [Beside; 2],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Beside {
    /// How wide the sidewalk is at either end of the piece, 0 to 1.
    pub width: [f32; 2],
    /// Not even a measured kerb would have one.
    pub never: bool,
}

impl Town<'_> {
    /// The pieces of `way` that meet the grid about the origin, by the map
    /// alone. `place` moves the way there. Returns the places looked up.
    pub fn pieces(&self, grid: Grid, way: &Way, place: impl Fn(Vec2) -> Vec2, out: &mut Vec<Piece>) -> usize {
        let line: Vec<Vec2> = way.line.iter().map(|&p| place(p)).collect();
        let mut long = vec![0_f32];
        for w in line.windows(2) { long.push(long[long.len() - 1] + w[0].distance(w[1])); }
        let segment = |a: Vec2, b: Vec2| Segment { a, b, half: way.half, ends: [false; 2], structure: way.structure, class: way.class };
        let drawn = |i: usize| segment(line[i], line[i + 1]).on_grid(grid);
        let Some(first) = (0..line.len().saturating_sub(1)).find(|&i| drawn(i)) else { return 0 };
        let last = (first..line.len() - 1).rfind(|&i| drawn(i)).unwrap_or(first);
        let (from, to) = (long[first] - REACH, long[last + 1] + REACH);
        // What a place is told may not depend on where the way was cut.
        let mut places = vec![];
        for i in (0..line.len() - 1).filter(|&i| long[i + 1] >= from && long[i] <= to) {
            let (a, b) = (line[i], line[i + 1]);
            let steps = ((long[i + 1] - long[i]) / grid.pitch).ceil().max(1.) as usize;
            let along = (b - a).normalize_or_zero();
            let end = usize::from(i + 2 == line.len() || long[i + 1] > to);
            places.extend((0..steps + end).map(|k| {
                let t = k as f32 / steps as f32;
                (long[i] + (long[i + 1] - long[i]) * t, a.lerp(b, t), along)
            }));
        }
        if places.len() < 2 { return 0; }
        let lane = Lane::of(way, line[first], line[first + 1]);
        let (low, high) = places.iter().fold((Vec2::INFINITY, Vec2::NEG_INFINITY), |(lo, hi), p| (lo.min(p.1), hi.max(p.1)));
        let others = if way.oneway { self.carriageways(low, high) } else { vec![] };
        let told: Vec<[Side; 2]> = places.iter().map(|&(_, p, along)| self.beside(p, along, &lane, &others)).collect();
        let widths = [0, 1].map(|side| sidewalk(&places.iter().zip(&told).map(|(p, t)| Station { at: p.0, side: t[side], lined: 0.5 }).collect::<Vec<_>>()));
        let first = out.len();
        for i in 1..places.len() {
            let road = segment(places[i - 1].1, places[i].1);
            let sides = [0, 1].map(|s| Beside { width: [widths[s][i - 1], widths[s][i]], never: told[i - 1][s] == Side::Never && told[i][s] == Side::Never });
            if !road.on_grid(grid) { continue; }
            // An even stretch of a straight line is one piece.
            let even = sides.iter().all(|s| s.width[0] == s.width[1]);
            match out[first..].last_mut() {
                Some(last) if even && last.sides == sides && last.road.b == road.a && places[i - 1].2 == places[i.saturating_sub(2)].2 => last.road.b = road.b,
                _ => out.push(Piece { road, sides }),
            }
        }
        places.len()
    }
}

/// What people on foot use in a tile: crossings and footways, by its own
/// metres. One of several within a few metres is enough.
fn places(crossings: impl Iterator<Item = Vec2>, roads: &[Road]) -> Vec<Vec2> {
    const SPOT: f32 = 9.;
    let paths = roads.iter().filter(|r| r.class == Class::Footway).flat_map(|r| r.line.windows(2)).flat_map(|w| {
        let (a, b) = (Vec2::from(w[0]), Vec2::from(w[1]));
        let steps = (a.distance(b) / 12.).ceil().clamp(1., 200.);
        (0..=steps as usize).map(move |k| a.lerp(b, k as f32 / steps))
    });
    let spot = |p: &Vec2| (*p / SPOT).to_array().map(|v| v.floor() as i32);
    let mut places: Vec<Vec2> = crossings.chain(paths).collect();
    places.sort_unstable_by(|a, b| spot(a).cmp(&spot(b)).then(a.x.total_cmp(&b.x)).then(a.y.total_cmp(&b.y)));
    places.dedup_by_key(|p| spot(p));
    places
}

/// Whether people walk at `p`: near one of `places`, or on the way from one
/// to another, bends included.
fn walked(p: Vec2, places: &[Vec2]) -> bool {
    // Settles most streets in town, without an angle for every place.
    if places.iter().any(|q| q.distance_squared(p) < WALKED * WALKED) { return true; }
    let mut around = [f32::INFINITY; 12];
    for d in places.iter().map(|q| *q - p) {
        let far = d.length_squared();
        if far < BETWEEN * BETWEEN {
            let k = (d.to_angle().rem_euclid(std::f32::consts::TAU) * (12. / std::f32::consts::TAU)) as usize % 12;
            around[k] = around[k].min(far.sqrt());
        }
    }
    (0..12).any(|k| (4..9).any(|across| around[k] + around[(k + across) % 12] < BETWEEN))
}

#[cfg(test)]
mod tests {
    use super::super::network::tests::{build, road};
    use super::*;
    use crate::scenery::details::{Crossing, Details};
    use crate::scenery::mvt::{Buildings, Footprint};
    use std::rc::Rc;

    fn walk(tell: impl Fn(f32) -> (Side, f32), long: f32) -> impl Fn(f32) -> f32 {
        let stations: Vec<_> = (0..=(long / PITCH) as usize).map(|i| i as f32 * PITCH).map(|at| Station { at, side: tell(at).0, lined: tell(at).1 }).collect();
        let widths = sidewalk(&stations);
        move |at| widths[(at / PITCH) as usize]
    }

    #[test]
    fn any_stretch_asked_for_alone_goes_on_where_the_last_ended() {
        let mut dice = 7_u32;
        let mut roll = |n: u32| { dice = dice.wrapping_mul(1_664_525).wrapping_add(1_013_904_223); (dice >> 16) % n };
        let mut stations = vec![];
        let mut at = 0.;
        while stations.len() < 3000 {
            let (side, lined) = ([Side::Never, Side::Kerbed, Side::Town, Side::Town][roll(4) as usize], roll(5) as f32 * 0.25);
            for _ in 0..roll(20) {
                at += 1. + 0.5 * roll(7) as f32;
                stations.push(Station { at, side, lined });
            }
        }
        let whole = sidewalk(&stations);
        assert!([0., 1.].iter().all(|v| whole.iter().filter(|w| *w == v).count() > 300));
        for first in (0..stations.len() - 400).step_by(37) {
            let part = &stations[first..first + 400];
            let sure = |s: &Station| s.at - part[0].at > REACH && part[399].at - s.at > REACH;
            for (i, _) in part.iter().enumerate().filter(|(_, s)| sure(s)) {
                assert_eq!(sidewalk(part)[i], whole[first + i]);
            }
        }
    }

    #[test]
    fn a_sidewalk_goes_on_past_doubt_and_ends_at_a_wall_or_rails() {
        let kerb = |at: f32| if (100. ..160.).contains(&at) || at > 230. { (Side::Kerbed, 1.) } else { (Side::Kerbed, 0.5) };
        let over = walk(kerb, 400.);
        assert_eq!([20., 130., 190., 220., 300.].map(over), [0., 1., 1., 1., 1.]);
        let wall = walk(|at| (Side::Town, if (100. ..180.).contains(&at) { 0. } else { 0.5 }), 400.);
        assert_eq!([60., 140., 240.].map(wall), [1., 0., 1.]);
        let rails = walk(|at| (if (100. ..112.).contains(&at) { Side::Never } else { Side::Town }, 1.), 400.);
        assert_eq!([92., 96., 100., 108., 112.].map(rails), [1., 1., 0., 0., 1.]);
        // No scraps, however sure the kerb.
        let scrap = walk(|at| (if (100. ..130.).contains(&at) { Side::Town } else { Side::Never }, 1.), 400.);
        assert!((0..400).all(|at| scrap(at as f32) == 0.));
    }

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
            plan.land.patches.push(Patch { rings: plan.land.rings.len() - 1..plan.land.rings.len(), surface });
        }
        plan
    }

    /// Left and right of each road's middle, heading east.
    fn told(plan: &Plan, roads: &[Road], crossings: &[[f32; 2]]) -> Vec<[Side; 2]> {
        let details = Details { roads: roads.to_vec(), crossings: crossings.iter().map(|&at| Crossing { at, zebra: true, yellow: true, signals: false }).collect(), ..Default::default() };
        let nearby = Nearby { tiles: vec![(TILE, Rc::new(details))], ..Default::default() };
        let network = build(roads, &[]);
        let footways = Footways::new(TILE.center(), 600., &nearby);
        let town = Town::new(TILE.center(), 600., std::iter::once(plan), &nearby, &footways, std::iter::once((TILE, &network.ways[..])));
        roads.iter().map(|r| town.driven((Vec2::from(r.line[0]) + Vec2::from(r.line[1])) * 0.5, Vec2::X)).collect()
    }

    #[test]
    fn each_side_of_a_street_is_told_by_the_land_along_it() {
        use Side::*;
        let street = |class, y: f32| road(class, false, &[[-300., y], [300., y]]);
        let rails = plan(&[], &[(Surface::Railway, [-400., 5., 400., 60.]), (Surface::Industrial, [-400., -60., 400., -5.])]);
        let main = [street(Class::Secondary, 0.)];
        assert_eq!(told(&rails, &main, &[]), [[Never, Town]]);
        let lesser = [street(Class::Tertiary, 0.)];
        assert_eq!(told(&rails, &lesser, &[]), [[Never, Kerbed]]);
        assert_eq!(told(&rails, &lesser, &[[40., 0.]]), [[Never, Town]]);
        // The road crosses the tracks: they say nothing about its sides.
        let across = plan(&[[-20., 20.], [20., 20.], [0., 40.]], &[(Surface::Railway, [-40., -60., 40., 60.])]);
        assert_eq!(told(&across, &main, &[[40., 0.]]), [[Town, Town]]);
        let homes = plan(&[[-20., 20.], [20., 20.], [0., 40.]], &[]);
        let both = [street(Class::Residential, 0.), street(Class::Residential, 400.), street(Class::Tertiary, -30.), street(Class::Service, -10.)];
        assert_eq!(told(&homes, &both, &[]), [[Town; 2], [Never; 2], [Never; 2], [Never; 2]]);
        // Two carriageways, and nobody walks between them.
        let divided = [road(Class::Primary, true, &[[300., 0.], [-300., 0.]]), road(Class::Primary, true, &[[-300., -10.], [300., -10.]])];
        assert_eq!(told(&homes, &divided, &[[40., 0.]]), [[Town, Never], [Never, Town]]);
    }

    #[test]
    fn the_stretches_of_our_road_meet() {
        let land = plan(&[], &[(Surface::Residential, [-150., -60., 130., 60.]), (Surface::Railway, [-60., 5., 0., 60.])]);
        let details = Nearby::default();
        let network = build(&[road(Class::Secondary, false, &[[-900., 0.], [900., 0.]])], &[]);
        let town = Town::new(TILE.center(), 600., std::iter::once(&land), &details, &Footways(None), std::iter::once((TILE, &network.ways[..])));
        // Three metres beside the mapped line, and a wall on the right.
        let ask = |stretch| town.along(stretch, |at| (Vec2::new(at, 3.), Vec2::X), |at| [0.5, if (20. ..70.).contains(&at) { 0. } else { 0.5 }]);
        let whole = ask(-300. ..300.);
        for at in (-300..300).step_by(12).map(|v| v as f32) {
            for told in ask(at..at + 12.) { assert!(whole.contains(&told) || told.0.abs() > 300., "{told:?}"); }
        }
        let width = |x: f32| whole.iter().find(|w| w.0 == x).unwrap().1;
        assert_eq!([-200., -100., -32., 44., 128., 140.].map(width), [[0., 0.], [1., 1.], [0., 1.], [1., 0.], [1., 1.], [0., 0.]]);
    }

    #[test]
    fn people_walk_between_two_crossings_but_not_far_past_the_last() {
        let places = [Vec2::ZERO, Vec2::new(240., 0.)];
        assert_eq!([-90., -50., 100., 140., 290., 310.].map(|x| walked(Vec2::new(x, 0.), &places)), [false, true, true, true, true, false]);
    }
}
