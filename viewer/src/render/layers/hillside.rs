//! The ground around the road at its real height (docs/scenery.md §
//! Hillsides). The scene is flat along the road we drive, whatever its grade:
//! that only comes in on the way to the screen (`render::lift::Grade`).
//! So what counts is the height above that road: the terrain along it stands
//! in for the road, and the rest is raised by the difference, with the
//! terraces, houses and other roads on it. The provider's datum and our own
//! climb cancel out.
//!
//! Every road is level across, at the height [`roads`] finds. From its kerb
//! the ground rises or falls no steeper than [`SLOPE`]: the tiles can be a
//! metre or two off. It steps only behind a wall the car measured
//! (`analysis::barriers::memory`), by as much as its solid base supports,
//! and between two roads too close for a bank. Whatever was driven or seen as
//! road stays at zero. Land below our road isn't lowered.
//! Pure and tested natively.
mod raised;
pub mod roads;

use super::street_map::{self, network::Way, StreetMap, RIM};
use crate::analysis::geo::GeoFrame;
use crate::analysis::geometry::smoothstep;
use crate::analysis::route::local_position;
use glam::{Mat4, Vec2, Vec3Swizzles};
pub use raised::{feet, Raised};
use roads::{Land, FINE, NOISE, SPACING};
use std::f32::consts::SQRT_2;
use std::ops::ControlFlow;
use std::rc::Rc;

/// Cells of the field, its rows from the south, and metres across one.
pub const SIZE: usize = 256;
pub const STEP: f32 = 1.5;
pub const SPAN: f32 = SIZE as f32 * STEP;
/// Metres up per metre away from the footway, and past [`Site::RIM`]: near a
/// kerb the tiles can be a metre or two off, farther out they know terraces.
const SLOPE: f32 = 1. / 1.5;
const STEEP: f32 = 1.25;
pub const MOST: f32 = 20.;
/// Half the width of the way we drive with its shoulder, metres, and with a
/// cell more: between two the ground starts to rise.
pub const DRIVEN: f32 = 3.5;
/// Level ground beside the kerb, metres: a footway in town, a verge elsewhere,
/// and what the ground takes to rise between two cells. On a footway that is
/// all but level the shade and the paint would sink in here and there.
const WALK: f32 = 3.4;
const VERGE: f32 = 2.;
/// A retaining wall stands so far before the ground behind it rises.
const BEFORE: f32 = 1.3;
/// How far behind a retaining wall the field starts. Closer, interpolation
/// between two cells would put the land in front of it. Metres.
const FOOT: f32 = 0.9;
/// What the map and the tiles say about each cell.
pub struct Site {
    pub land: Rc<Land>,
    /// Metres past the kerb that sets the bank, infinite off the road grid.
    pub beyond: Vec<f32>,
    /// On a road, how high that lies above ours. NaN elsewhere.
    pub road: Vec<f32>,
    /// Metres of level footway or verge beside the kerb.
    pub walk: Vec<f32>,
    /// The cells of the way we drive.
    ours: Vec<usize>,
}

/// Level ground the map doesn't know, (east, north) of the anchor.
#[derive(Clone, Copy, Debug)]
pub struct Level {
    pub at: Vec2,
    pub radius: f32,
}

/// The remembered edge of the road by a cell: metres past it (land) and the
/// height of the face there.
#[derive(Clone, Copy, Debug)]
pub struct Edge {
    pub cell: usize,
    pub past: f32,
    pub height: f32,
}

const MAP: usize = street_map::SIZE / SIZE;
const _: () = assert!(street_map::SPAN == SPAN && street_map::land::SIZE == street_map::SIZE);

impl Site {
    const RIM: f32 = 3.9;

    /// Below what the map drew, about its anchor. `driven` stays level.
    pub fn new(map: &StreetMap, land: Rc<Land>, driven: &[Level]) -> Self {
        let cells = SIZE * SIZE;
        let mut site = Self { land, beyond: vec![RIM; cells], road: vec![f32::NAN; cells], walk: vec![0.; cells], ours: vec![] };
        let pixels = map.pixels();
        for cell in 0..cells {
            let first = (cell / SIZE * street_map::SIZE + cell % SIZE) * MAP;
            let most = (0..MAP).flat_map(|y| &pixels[first + y * street_map::SIZE..][..MAP]).max().copied().unwrap_or(0);
            let d = RIM * (1. - f32::from(most) * (2. / 255.));
            site.beyond[cell] = if d < Self::RIM { d } else { f32::INFINITY };
            site.walk[cell] = VERGE + (WALK - VERGE) * f32::from(map.near.land.cover[first][3]) / 255.;
        }
        // Each cell takes after the road whose middle is nearest for its width.
        let mut off = vec![f32::MAX; cells];
        site.land.roads(|at, radius, lift, shared| {
            around(&Level { at, radius }, |i| {
                let d = centre(i).distance_squared(at) / (radius * radius);
                if d < off[i] { (off[i], site.road[i]) = (d, lift); }
            });
            if shared {
                // A narrow drive still has level yards. Its bank can start
                // beyond the distance texture. Continue from the centreline
                // for another cell so the slope starts in a straight line.
                let verge = WALK + (street_map::network::RESIDENTIAL - radius).max(0.);
                around(&Level { at, radius: radius + verge + 2. * STEP }, |i| {
                    let delta = (centre(i) - at).abs() - STEP / 4.;
                    let d = delta.max(Vec2::ZERO).length() - radius;
                    if d < verge + STEP && d - verge < site.beyond[i] - site.walk[i] {
                        (site.beyond[i], site.walk[i]) = (d, verge);
                    }
                });
            }
        });
        let mut ours = vec![false; cells];
        let mut level = |l: &Level| around(l, |i| ours[i] = true);
        site.land.clone().driven(|at| level(&Level { at, radius: DRIVEN }));
        site.land.clone().carried(|at, radius| level(&Level { at, radius }));
        driven.iter().for_each(level);
        site.ours = (0..cells).filter(|&i| ours[i]).collect();
        for &i in &site.ours { (site.beyond[i], site.road[i]) = (-RIM, 0.); }
        site
    }
}

/// Every mapped road under the street map, for [`Land::new`].
pub fn ways(map: &StreetMap, anchor: (f64, f64)) -> impl Iterator<Item = (Vec2, &Way)> {
    map.networks().flat_map(move |tile| {
        let (e, n) = local_position(anchor, tile.id.center());
        tile.network.ways.iter().map(move |w| (Vec2::new(e as f32, n as f32), w))
    })
}

/// The cell under (east, north) of the anchor, and a cell's centre.
fn cell(p: Vec2) -> Option<usize> {
    let at = (p / STEP + SIZE as f32 / 2.).floor();
    (at.cmpge(Vec2::ZERO).all() && at.cmplt(Vec2::splat(SIZE as f32)).all()).then_some(at.y as usize * SIZE + at.x as usize)
}

/// The cells of a square about `middle`, reaching this far.
pub fn near(middle: Vec2, reach: f32) -> impl Iterator<Item = usize> {
    let [from, to] = [-reach, reach].map(|by| ((middle + by) / STEP + SIZE as f32 / 2.).round().to_array().map(|v| v.clamp(0., SIZE as f32) as usize));
    Window { from, to }.cells()
}

pub fn centre(cell: usize) -> Vec2 {
    (Vec2::new((cell % SIZE) as f32, (cell / SIZE) as f32) + 0.5 - SIZE as f32 / 2.) * STEP
}

fn around(level: &Level, mut each: impl FnMut(usize)) {
    if level.at.abs().max_element() > SPAN / 2. + level.radius { return; }
    let [x, y] = (level.at / STEP + SIZE as f32 / 2.).floor().to_array().map(|v| v as i32);
    let reach = (level.radius / STEP).ceil() as i32;
    let most = (level.radius / STEP).powi(2);
    let inside = 0..SIZE as i32;
    for dy in (-reach..=reach).filter(|dy| inside.contains(&(y + dy))) {
        for dx in (-reach..=reach).filter(|dx| inside.contains(&(x + dx))) {
            if (dx * dx + dy * dy) as f32 <= most { each(((y + dy) * SIZE as i32 + x + dx) as usize); }
        }
    }
}

/// The land above our road, before anything holds it back.
pub struct Relief {
    land: Rc<Land>,
    /// How high the nearest road lies above ours.
    road: Vec<f32>,
    /// `Site::walk`.
    walk: Vec<f32>,
    /// Lift by the tiles alone.
    rise: Vec<f32>,
    /// The most a bank from the mapped kerb allows, and the least that
    /// carries the roads above ours. Empty without any.
    bank: Vec<f32>,
    support: Vec<f32>,
    ours: Vec<usize>,
    /// The banks where the car saw nothing, and the ground with them.
    banked: Vec<f32>,
    lift: Vec<f32>,
    /// The same cut for every scan in this tile.
    walls: Vec<Wall>,
}

impl Relief {
    /// The walls beside roads that lie right below higher ground. They run
    /// along the road, whatever steps the field makes behind them.
    fn held(&self) -> Vec<Wall> {
        let (mut walls, mut strong) = (vec![], vec![]);
        self.land.sides(|at, out, half| {
            let verge = cell(at[1] + out[1] * (half + 0.5)).map_or(WALK, |i| self.walk[i]);
            let foot = [0, 1].map(|k| at[k] + out[k] * (half + verge - BEFORE));
            let behind = [0, 1].map(|k| foot[k] + out[k] * BEHIND);
            let high = [0, 1].map(|k| between(&self.lift, behind[k].into()) - between(&self.lift, at[k].into()));
            let least = high[0].min(high[1]);
            if least < HELD - GOES_ON { return; }
            // Not across a road that leads up there.
            if [0, 1].iter().any(|&k| cell(foot[k] + out[k] * (BEFORE + 1.6)).is_none_or(|i| self.bank[i] <= self.road[i] && self.road[i] < 1.)) { return; }
            walls.push(Wall { foot, behind });
            strong.push(least >= HELD);
        });
        // Those that touch are one wall.
        let mut kept = vec![];
        let mut left: Vec<usize> = (0..walls.len()).collect();
        while let Some(first) = left.pop() {
            let mut run = vec![first];
            let mut next = 0;
            while next < run.len() {
                let of: Wall = walls[run[next]];
                next += 1;
                left.retain(|&i| {
                    let meets = walls[i].foot.iter().any(|p| of.foot.iter().any(|q| p.distance_squared(*q) < 0.8 * 0.8));
                    if meets { run.push(i); }
                    !meets
                });
            }
            let long: f32 = run.iter().map(|&i| walls[i].foot[0].distance(walls[i].foot[1])).sum();
            if long >= RUN && run.iter().any(|&i| strong[i]) { kept.extend(run.into_iter().map(|i| walls[i])); }
        }
        kept
    }

    /// On a road above ours, or beside it on its footway.
    fn carries(&self, cell: usize) -> bool {
        self.road[cell] > 0.05 && self.bank[cell] <= self.road[cell]
    }

    /// The ground where banks let it rise `up`. Between two roads too close
    /// for one the tiles say where it steps up, but never at the foot of the
    /// lower one.
    fn carried(&self, cell: usize, up: f32) -> f32 {
        let down = self.support.get(cell).map_or(0., |&v| v);
        let foot = self.bank[cell] - self.road[cell];
        let upper = self.road[cell] > down - 0.3;
        if down > up && (upper || foot <= 0. || foot > from_foot(1.)) { self.wanted(cell).clamp(up, down) } else { up }
    }

    /// The height the tiles or the road there ask for.
    fn wanted(&self, cell: usize) -> f32 {
        if self.bank[cell] <= self.road[cell] { self.road[cell] } else { self.rise[cell] }
    }
}

/// Cells from the first row and column up to the last.
#[derive(Clone, Copy)]
struct Window {
    from: [usize; 2],
    to: [usize; 2],
}

impl Window {
    const ALL: Self = Self { from: [0; 2], to: [SIZE; 2] };
    const NONE: Self = Self { from: [SIZE; 2], to: [0; 2] };

    fn add(&mut self, cell: usize) {
        for (k, at) in [cell % SIZE, cell / SIZE].into_iter().enumerate() {
            (self.from[k], self.to[k]) = (self.from[k].min(at), self.to[k].max(at + 1));
        }
    }

    fn grow(self, by: usize) -> Self {
        Self { from: self.from.map(|v| v.saturating_sub(by)), to: self.to.map(|v| (v + by).min(SIZE)) }
    }

    fn cells(self) -> impl DoubleEndedIterator<Item = usize> {
        (self.from[1]..self.to[1]).flat_map(move |y| y * SIZE + self.from[0]..y * SIZE + self.to[0])
    }
}

/// A stretch of a retaining wall, about the anchor.
#[derive(Clone, Copy, Debug)]
pub struct Wall {
    pub foot: [Vec2; 2],
    /// Where the land behind it is as high as it is.
    pub behind: [Vec2; 2],
}

/// This far behind the foot of a wall the land is as high as it is. A bank gets
/// less than so high there: whatever does by more needs the wall. Metres.
const BEHIND: f32 = 3.8;
const HELD: f32 = (BEHIND - BEFORE) * SLOPE + 0.8;
/// Once it stands it goes on along ground this much lower, and for so long at
/// least: a single slab holds nothing. Metres.
const GOES_ON: f32 = 0.7;
const RUN: f32 = 12.;

#[derive(Clone, Default)]
pub struct Field {
    pub lift: Vec<f32>,
    /// None is flat.
    relief: Option<Rc<Relief>>,
}

/// `field` at (east, north) metres from its middle.
fn between(field: &[f32], p: [f32; 2]) -> f32 {
    let [x, y] = p.map(|v| v / STEP + SIZE as f32 / 2. - 0.5);
    if field.is_empty() || [x, y].iter().any(|v| !(0. ..(SIZE - 1) as f32).contains(v)) { return 0.; }
    bilinear(field, SIZE, Vec2::new(x, y))
}

/// `field`, in rows of `width`, between the four cells around `at`.
fn bilinear(field: &[f32], width: usize, at: Vec2) -> f32 {
    let (i, f) = (at.y as usize * width + at.x as usize, at.fract());
    let row = |i: usize| field[i] + (field[i + 1] - field[i]) * f.x;
    row(i) + (row(i + width) - row(i)) * f.y
}

/// Small differences don't count.
fn felt(raw: f32, noise: [f32; 2]) -> f32 {
    (raw * smoothstep(raw, noise[0], noise[1])).clamp(0., MOST)
}

/// `road` at the nearest cell that has one, the lower of two as near. Looks
/// around in ever wider squares.
fn nearest(road: &[f32], cell: usize) -> f32 {
    if !road[cell].is_nan() { return road[cell]; }
    let (x, y) = ((cell % SIZE) as i32, (cell / SIZE) as i32);
    let mut best = (i32::MAX, 0.);
    for ring in 1..SIZE as i32 {
        // A corner is farther than the next square's sides.
        if best.0 < ring * ring { break; }
        for k in -ring..=ring {
            for (dx, dy) in [(k, -ring), (k, ring), (-ring, k), (ring, k)] {
                let (x, y, d) = (x + dx, y + dy, dx * dx + dy * dy);
                if d > best.0 || !(0..SIZE as i32).contains(&x) || !(0..SIZE as i32).contains(&y) { continue; }
                let lift = road[y as usize * SIZE + x as usize];
                if !lift.is_nan() && (d < best.0 || lift < best.1) { best = (d, lift); }
            }
        }
    }
    best.1
}

/// The most anything rises at (east, north) of the anchor: beyond the field
/// the ground is flat.
fn border(p: Vec2) -> f32 {
    (((SPAN - STEP) / 2. - p.abs().max_element()) * SLOPE).max(0.)
}

/// How high a bank gets `past` metres from its foot.
/// Exact near a kerb, so that the foot runs as straight as the kerb does and
/// not in steps from cell to cell.
fn from_foot(past: f32) -> f32 {
    past.max(0.) * SLOPE
}

/// Visits each cell there and back with the neighbours visited before it, and
/// the metres up a bank gets from one to the other. At the border the cell
/// stands in for those that are missing.
fn sweep(window: Window, mut each: impl FnMut(usize, [(usize, f32); 4])) {
    let (near, far) = (SLOPE * STEP, SLOPE * STEP * SQRT_2);
    let mut scan = |i: usize, there: bool| {
        let (x, y) = (i % SIZE, i / SIZE);
        let (left, right) = (x > 0, x < SIZE - 1);
        let or = |is: bool, j: usize| if is { j } else { i };
        each(i, if there {
            let below = y > 0;
            [(or(left, i.wrapping_sub(1)), near), (or(below && right, (i + 1).wrapping_sub(SIZE)), far),
                (or(below, i.wrapping_sub(SIZE)), near), (or(below && left, i.wrapping_sub(SIZE + 1)), far)]
        } else {
            let above = y < SIZE - 1;
            [(or(right, i + 1), near), (or(above && left, i + SIZE - 1), far), (or(above, i + SIZE), near), (or(above && right, i + SIZE + 1), far)]
        });
    };
    for i in window.cells() { scan(i, true); }
    for i in window.cells().rev() { scan(i, false); }
}

/// The highest ground under `want` that rises no steeper than [`SLOPE`], or
/// [`STEEP`] where `most` sets no bound, and by a further `step` behind a wall.
fn bank(want: &mut [f32], most: &[f32], step: &[f32], window: Window) {
    // A way around the end of a wall can turn back.
    let walls = step.iter().any(|&s| s > 0.);
    for _ in 0..if walls { 2 } else { 1 } {
        sweep(window, |i, before| {
            let mut least = want[i];
            if least <= 0. { return; }
            let steeper = if most[i] < MOST { 1. } else { STEEP / SLOPE };
            for (j, rise) in before {
                // Half a million of these: in wasm `f32::min` is a call.
                let behind = if walls && step[i] > step[j] { step[i] - step[j] } else { 0. };
                let up = want[j] + rise * steeper + behind;
                if up < least { least = up; }
            }
            want[i] = least;
        });
    }
}

/// A relief in the making. All at once it would take a frame too long.
pub struct Draft {
    relief: Relief,
    beyond: Vec<f32>,
    /// `Site::road`, and whether there is any.
    roads: Option<Vec<f32>>,
    step: usize,
}

impl Draft {
    /// The rows are worked out in so many steps.
    const PARTS: usize = 4;

    pub fn new(site: Site) -> Self {
        let Site { land, beyond, road, walk, ours } = site;
        let cells = SIZE * SIZE;
        let relief = Relief { land, road: vec![0.; cells], walk, rise: vec![0.; cells], bank: vec![MOST; cells], support: vec![], ours, banked: vec![], lift: vec![], walls: vec![] };
        Self { relief, beyond, roads: Some(road).filter(|r| r.iter().any(|v| !v.is_nan())), step: 0 }
    }

    /// Takes the next step. Breaks with the relief once it is finished.
    pub fn step(mut self) -> ControlFlow<Rc<Relief>, Self> {
        let r = &mut self.relief;
        let cells = SIZE * SIZE;
        match self.step {
            k if k < Self::PARTS => for i in k * cells / Self::PARTS..(k + 1) * cells / Self::PARTS {
                let edge = border(centre(i));
                let past = self.beyond[i] - r.walk[i];
                if self.beyond[i].is_finite() {
                    if let Some(roads) = &self.roads { r.road[i] = nearest(roads, i).min(edge); }
                    r.bank[i] = r.road[i] + from_foot(past);
                }
                let above = r.land.above(i);
                if above.is_finite() { r.rise[i] = felt(above, NOISE).min(edge); }
            },
            Self::PARTS => {
                if r.road.iter().any(|&v| v > 0.05) {
                    r.support = (0..cells).map(|i| if r.bank[i] <= r.road[i] { r.road[i] } else { 0. }).collect();
                    let support = &mut r.support;
                    sweep(Window::ALL, |i, before| for (j, fall) in before {
                        if support[j] - fall > support[i] { support[i] = support[j] - fall; }
                    });
                }
                if r.rise.iter().all(|&v| v < 0.05) { r.rise.fill(0.); }
            }
            _ => {
                r.banked = (0..cells).map(|i| r.wanted(i).min(r.bank[i])).collect();
                self::bank(&mut r.banked, &r.bank, &vec![0.; cells], Window::ALL);
                r.lift = (0..cells).map(|i| r.carried(i, r.banked[i])).collect();
                r.walls = r.held();
                return ControlFlow::Break(Rc::new(self.relief));
            }
        }
        self.step += 1;
        ControlFlow::Continue(self)
    }
}

impl Field {
    /// `seen` is what the car remembers of the road's edges, `level` other
    /// ground that something stood on.
    pub fn new(relief: &Rc<Relief>, seen: &[Edge], level: &[Level]) -> Self {
        let (mut lift, mut seat) = (relief.lift.clone(), Window::NONE);
        // On flat land nothing of it matters.
        let mut sit = |i: usize| if relief.rise[i].max(relief.road[i]).max(relief.lift[i]) > 0. { seat.add(i); };
        for e in seen { sit(e.cell); }
        for l in level { around(l, &mut sit); }
        // What was seen counts no farther than the highest bank reaches.
        let window = seat.grow((MOST / SLOPE / STEP) as usize + 1);
        let mut want = relief.banked.clone();
        for i in window.cells() { want[i] = relief.wanted(i).min(relief.bank[i]); }
        let mut step = vec![0.; want.len()];
        let mut flat = vec![];
        for e in seen {
            if e.past < 0. { flat.push(e.cell); }
            // A scan can widen the flat pavement. It cannot tell whether
            // the land rises behind a face (a parked truck looks tall too).
            // Only steepen a bank where the survey already shows one.
            // The signed distance saturates a few metres beyond the
            // kerb. Hand back to the survey over the last grid interval.
            // Otherwise moving the kerb one texel could cut metres off
            // a terrace at the edge of the mask.
            let weight = 1. - smoothstep(e.past, Site::RIM - STEP, Site::RIM);
            if weight <= 0. { continue; }
            let wall = crate::analysis::barriers::outline::retention(e.height);
            let start = WALK + (FOOT - WALK) * wall;
            let i = e.cell;
            if wall > 0. && e.past >= FOOT && relief.banked[i] > relief.road[i] {
                let slope = smoothstep(relief.banked[i] - relief.road[i], 0., STEP * SLOPE);
                let behind = smoothstep(e.past, FOOT, FOOT + STEP);
                step[i] = weight * (e.height * wall * slope * behind).min(relief.rise[i]);
            }
            let cut = (relief.banked[i] - from_foot(e.past - start)).max(0.);
            want[i] = relief.rise[i].min(relief.banked[i] - weight * cut + step[i]);
        }
        for l in level { around(l, |i| { want[i] = 0.; flat.push(i); }); }
        // Whatever was seen there, we drove on it.
        for &i in &relief.ours { want[i] = 0.; }
        bank(&mut want, &relief.bank, &step, window);
        for i in window.cells() { lift[i] = relief.carried(i, want[i]); }
        for i in flat.into_iter().filter(|&i| !relief.carries(i)) { lift[i] = 0.; }
        Self { lift, relief: Some(relief.clone()) }
    }

    fn cuts(&self) -> &[Wall] {
        self.relief.as_ref().map_or(&[], |r| &r.walls)
    }

    /// Whether it looks different anywhere.
    pub fn differs(&self, other: &Self) -> bool {
        land(self).map(Rc::as_ptr) != land(other).map(Rc::as_ptr) || self.lift.len() != other.lift.len() || self.lift.iter().zip(&other.lift).any(|(a, b)| (a - b).abs() > 0.15)
    }

    /// The lift at (east, north) metres from the anchor.
    pub fn at(&self, p: [f32; 2]) -> f32 {
        between(&self.lift, p)
    }

    /// Whether a road above ours lies there.
    pub fn carries(&self, p: Vec2) -> bool {
        self.relief.as_ref().zip(cell(p)).is_some_and(|(r, i)| r.carries(i))
    }
}

/// Where we drive, in metres about an anchor.
#[derive(Default)]
pub struct Course {
    pub anchor: (f64, f64),
    pub line: Vec<Vec2>,
}

fn land(field: &Field) -> Option<&Rc<Land>> {
    field.relief.as_ref().map(|r| &r.land)
}

/// The field shown, easing over from the one before.
pub struct Hillside {
    pub anchor: (f64, f64),
    pub field: Field,
    /// The lift shown when `field` arrived, on its grid.
    pub before: Vec<f32>,
    /// How high our road climbs around the anchor (`Land::climb`), before and
    /// after. Empty is level.
    pub climb: [Rc<Vec<f32>>; 2],
    /// How far over, 0 to 1.
    pub eased: f32,
    /// The land was flat before `field`.
    rising: bool,
    /// Changes with the field, and with every step of the easing.
    pub fields: u64,
    pub steps: u64,
    /// The land of the next field and its anchor, once that is known: time to
    /// find how high the houses stand on it.
    pub coming: Option<((f64, f64), Rc<Land>)>,
    /// Live, the way driven and expected.
    pub way: Rc<Course>,
    /// Squares of the field with any rise, before or after.
    blocks: [bool; BLOCKS * BLOCKS],
}

const BLOCKS: usize = 64;

impl Default for Hillside {
    fn default() -> Self {
        Self { anchor: (0., 0.), field: Field::default(), before: vec![], climb: Default::default(), eased: 1., rising: false, fields: 0, steps: 0, coming: None, way: Default::default(), blocks: [false; BLOCKS * BLOCKS] }
    }
}

impl Hillside {
    /// Shows `field` from now on.
    pub fn replace(&mut self, anchor: (f64, f64), field: Field) {
        let (e, n) = local_position(self.anchor, anchor);
        let by = Vec2::new(e as f32, n as f32);
        self.rising = self.flat();
        self.before = match by == Vec2::ZERO && self.eased >= 1. && !self.field.lift.is_empty() {
            true => std::mem::take(&mut self.field.lift),
            false => (0..SIZE * SIZE).map(|i| self.at((centre(i) + by).into())).collect(),
        };
        self.climb = {
            let (land, was) = (land(&field), land(&self.field));
            let same = by == Vec2::ZERO && self.eased >= 1.;
            let after = match land {
                Some(land) if same && was.is_some_and(|w| Rc::ptr_eq(w, land)) => self.climb[1].clone(),
                Some(land) => Rc::new(land.climb()),
                None => Default::default(),
            };
            let level = self.climb.iter().all(|c| c.is_empty());
            let before = if same || level { self.climb[1].clone() } else {
                Rc::new((0..FINE * FINE).map(|i| self.climbed((Vec2::new((i % FINE) as f32, (i / FINE) as f32) - (FINE / 2) as f32) * SPACING + by)).collect())
            };
            [before, after]
        };
        self.blocks = [false; BLOCKS * BLOCKS];
        for (i, _) in self.before.iter().zip(field.lift.iter().chain(std::iter::repeat(&0.))).enumerate().filter(|(_, (a, b))| a.max(**b) > 0.02) {
            self.blocks[i / SIZE * BLOCKS / SIZE * BLOCKS + i % SIZE * BLOCKS / SIZE] = true;
        }
        (self.anchor, self.field, self.eased, self.coming) = (anchor, field, 0., None);
        self.fields += 1;
        self.steps += 1;
    }

    /// How high our road is shown at (east, north) metres from the anchor.
    fn climbed(&self, p: Vec2) -> f32 {
        let at = (p / SPACING + (FINE / 2) as f32).clamp(Vec2::ZERO, Vec2::splat((FINE - 1) as f32 - 1e-3));
        let [before, after] = self.climb.each_ref().map(|c| if c.is_empty() { 0. } else { bilinear(c, FINE, at) });
        before + (after - before) * self.eased
    }

    /// The lift shown at (east, north) metres from the anchor.
    pub fn at(&self, p: [f32; 2]) -> f32 {
        let after = self.field.at(p);
        if self.eased >= 1. || self.before.is_empty() { return after; }
        // Both endpoints use the same bilinear footprint as the GPU. A
        // nearest-cell lookup here made wheels jump during each field change.
        let before = between(&self.before, p);
        before + (after - before) * self.eased
    }

    /// A high return behind a kerb may be the ground itself. The raw
    /// profile is independent of the proposed hedge or measured wall.
    pub fn bank(&self, at: Vec2, normal: Vec2) -> bool {
        let Some(relief) = &self.field.relief else { return false };
        let sample = |step: f32| between(&relief.rise, (at + normal * step).into());
        let [near, middle, far] = [-1.8, 0., 1.8].map(sample);
        middle.max(far) - near > 0.55 || middle > 0.65
    }

    /// The land there by the tiles alone, before anything keeps it down.
    pub fn land(&self, p: [f32; 2]) -> f32 {
        let land = self.field.relief.as_ref().map_or(0., |r| between(&r.rise, p));
        if self.rising { land * self.eased } else { land }
    }

    /// Retaining walls, their scene positions and heights. The original
    /// feet stay fixed as the car moves and the field is rebuilt.
    pub fn walls<'a>(&'a self, geo: &GeoFrame) -> impl Iterator<Item = (&'a Wall, [Vec2; 2], f32)> + 'a {
        let place = geo.enu_to_scene(self.anchor);
        self.field.cuts().iter().filter_map(move |w| {
            let high = |k: usize| self.at(w.behind[k].into()) - self.at(w.foot[k].into());
            let height = high(0).max(high(1));
            (height > 0.3).then(|| (w, w.foot.map(|p| place.transform_point3(p.extend(0.)).xz()), height))
        })
    }

    /// Two affine rows from scene (x, z, 1) to the field's uv.
    pub fn placement(&self, geo: &GeoFrame, strength: f32) -> [[f32; 4]; 2] {
        let inv = geo.enu_to_scene(self.anchor).inverse();
        [(0, strength), (1, self.eased)].map(|(i, w)| [inv.x_axis[i] / SPAN, inv.z_axis[i] / SPAN, inv.w_axis[i] / SPAN + 0.5, w])
    }

    /// Whether anything rises within a quad of the scene. `inv` leads from
    /// there to the anchor.
    pub fn raises(&self, inv: &Mat4, corners: &[[f32; 2]; 4]) -> bool {
        let corners = corners.map(|[x, z]| inv.transform_point3(glam::Vec3::new(x, 0., z)).xy());
        let block = |p: Vec2| ((p / SPAN + 0.5) * BLOCKS as f32).floor().to_array().map(|v| v as i32);
        let ([west, south], [east, north]) = (block(corners.into_iter().reduce(Vec2::min).unwrap()), block(corners.into_iter().reduce(Vec2::max).unwrap()));
        let within = |lo: i32, hi: i32| lo.max(0) as usize..(hi + 1).clamp(0, BLOCKS as i32) as usize;
        within(south, north).any(|y| within(west, east).any(|x| self.blocks[y * BLOCKS + x]))
    }

    pub fn ease(&mut self, seconds: Option<f32>) -> bool {
        if self.eased >= 1. { return false; }
        self.eased = seconds.map_or(1., |s| (self.eased + s / 0.8).min(1.));
        self.steps += 1;
        self.eased < 1.
    }

    pub fn flat(&self) -> bool {
        self.fields == 0 || self.field.lift.is_empty() && self.eased >= 1.
    }
}

#[cfg(test)]
mod tests;
