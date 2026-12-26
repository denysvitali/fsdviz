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
pub mod roads;

use super::bridges::{hollow::Hollow, Overpasses};
use super::buildings_mesh::Plan;
use super::street_map::{self, network::Way, StreetMap, RIM};
use crate::analysis::geo::GeoFrame;
use crate::analysis::route::local_position;
use glam::{Mat4, Vec2, Vec3Swizzles};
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

fn smoothstep(from: f32, to: f32, x: f32) -> f32 {
    let t = ((x - from) / (to - from)).clamp(0., 1.);
    t * t * (3. - 2. * t)
}

/// `field` at (east, north) metres from its middle.
fn between(field: &[f32], p: [f32; 2]) -> f32 {
    let [x, y] = p.map(|v| v / STEP + SIZE as f32 / 2. - 0.5);
    if field.is_empty() || [x, y].iter().any(|v| !(0. ..(SIZE - 1) as f32).contains(v)) { return 0.; }
    let (i, fx, fy) = (y as usize * SIZE + x as usize, x.fract(), y.fract());
    let row = |i: usize| field[i] + (field[i + 1] - field[i]) * fx;
    row(i) + (row(i + SIZE) - row(i)) * fy
}

/// Small differences don't count.
fn felt(raw: f32, noise: [f32; 2]) -> f32 {
    (raw * smoothstep(noise[0], noise[1], raw)).clamp(0., MOST)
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
                // Beyond the field the ground is flat.
                let edge = [i % SIZE, i / SIZE].iter().map(|&k| k.min(SIZE - 1 - k)).min().unwrap_or(0) as f32 * STEP * SLOPE;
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
            let weight = 1. - smoothstep(Site::RIM - STEP, Site::RIM, e.past);
            if weight <= 0. { continue; }
            let wall = crate::analysis::barriers::outline::retention(e.height);
            let start = WALK + (FOOT - WALK) * wall;
            let i = e.cell;
            if wall > 0. && e.past >= FOOT && relief.banked[i] > relief.road[i] {
                let slope = smoothstep(0., STEP * SLOPE, relief.banked[i] - relief.road[i]);
                let behind = smoothstep(FOOT, FOOT + STEP, e.past);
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
        let (i, f) = (at.y as usize * FINE + at.x as usize, at.fract());
        let [before, after] = self.climb.each_ref().map(|c| {
            if c.is_empty() { return 0.; }
            let row = |i: usize| c[i] + (c[i + 1] - c[i]) * f.x;
            row(i) + (row(i + FINE) - row(i)) * f.y
        });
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

/// Metres from the anchor from where a house keeps its height, unless that
/// changes by more.
const FAR: f32 = 110.;
const LITTLE: f32 = 1.2;

/// How high the parts of one building tile stand, a byte each: on a hill, or
/// on the land sunk below a bridge of ours.
#[derive(Clone, Default)]
pub struct Raised {
    fields: u64,
    steps: u64,
    /// What `parts` were measured on.
    land: Option<Rc<Land>>,
    /// Metres before and after the field changed.
    parts: Vec<[f32; 2]>,
    /// The heights on the land that is coming, as far as they are known.
    next: Option<(Rc<Land>, Vec<f32>)>,
    eased: f32,
    hollow: Option<Rc<Hollow>>,
    turned: f32,
    sunk: Vec<f32>,
}

impl Raised {
    /// Down with the land. True when a height changed.
    pub fn sink(&mut self, over: &Overpasses, plan: &Plan) -> bool {
        // A few centimetres a step.
        let (hollow, turned) = (over.works.hollow.as_ref(), (over.turned * 100.).round() / 100.);
        if self.hollow.as_ref().map(Rc::as_ptr) == hollow.map(Rc::as_ptr) && (hollow.is_none() || self.sunk.len() == plan.parts.len() && self.turned == turned) { return false; }
        self.turned = turned;
        let (e, n) = local_position(over.anchor, plan.tile.center());
        let by = Vec2::new(e as f32, n as f32);
        let sunk = hollow.map_or(vec![], |h| carried(plan, |id| -h.stand(plan.points[plan.rings[plan.parts[id as usize].rings.start].clone()].iter().map(|&p| Vec2::from(p) + by), turned)));
        self.hollow = hollow.cloned();
        let changed = sunk != self.sunk;
        self.sunk = sunk;
        changed
    }

    /// Finds how high more of the houses stand on the land that is coming.
    /// True while there are more.
    pub fn prepare(&mut self, hills: &Hillside, plan: &Plan) -> bool {
        /// Of those that count, a frame.
        const HOUSES: usize = 100;
        let Some((anchor, land)) = &hills.coming else { self.next = None; return false };
        if self.next.as_ref().is_none_or(|n| !Rc::ptr_eq(&n.0, land)) { self.next = Some((land.clone(), vec![])); }
        let known = &mut self.next.as_mut().expect("just set").1;
        if known.len() == plan.parts.len() { return false; }
        let (e, n) = local_position(*anchor, plan.tile.center());
        let (by, mut left) = (Vec2::new(e as f32, n as f32), HOUSES);
        while left > 0 && known.len() < plan.parts.len() {
            let id = known.len();
            let counts = on_ground(&plan.parts[id]) && Land::reaches(plan, id as u32, by);
            left -= usize::from(counts);
            known.push(if counts { land.stand(plan, id as u32, by) } else { 0. });
        }
        if known.len() < plan.parts.len() { return true; }
        ride(plan, known);
        false
    }

    /// Follows the field. True when a height drawn changed.
    pub fn follow(&mut self, hills: &Hillside, plan: &Plan) -> bool {
        if self.steps == hills.steps && (self.parts.len() == plan.parts.len() || hills.fields == 0) { return false; }
        let first = self.parts.len() != plan.parts.len();
        if self.fields != hills.fields || first {
            let land = hills.field.relief.as_ref().map(|r| &r.land);
            // The same land under another roadside: every house stays.
            let same = !first && self.land.as_ref().map(Rc::as_ptr) == land.map(Rc::as_ptr);
            let ready = self.next.take().filter(|(l, known)| land.is_some_and(|land| Rc::ptr_eq(l, land)) && known.len() == plan.parts.len());
            let after = if same { self.parts.iter().map(|p| p[1]).collect() } else if let Some((_, known)) = ready { known } else {
                let (e, n) = local_position(hills.anchor, plan.tile.center());
                land.map_or_else(|| vec![0.; plan.parts.len()], |land| carried(plan, |id| land.stand(plan, id, Vec2::new(e as f32, n as f32))))
            };
            // How high our road lies far to the side is a matter of opinion. A
            // house over there doesn't move for a little.
            let (e, n) = local_position(hills.anchor, plan.tile.center());
            let far = |i: usize| (Vec2::from(plan.parts[i].min) + Vec2::new(e as f32, n as f32)).length() > FAR;
            let after = after.into_iter().enumerate().map(|(i, to)| self.parts.get(i).map(|p| p[1]).filter(|was| far(i) && (to - was).abs() < LITTLE).unwrap_or(to)).collect::<Vec<_>>();
            // A tile that loads later stands where it belongs at once.
            let late = self.parts.is_empty() && !hills.rising;
            self.parts = after.into_iter().enumerate().map(|(i, to)| [if late { to } else { self.shown(i) }, to]).collect();
            (self.fields, self.land) = (hills.fields, land.cloned());
        }
        (self.steps, self.eased) = (hills.steps, hills.eased);
        first || self.parts.iter().any(|[from, to]| from != to)
    }

    fn shown(&self, part: usize) -> f32 {
        self.parts.get(part).map_or(0., |&[from, to]| if self.eased < 1. { from + (to - from) * self.eased } else { to })
    }

    /// The lowest and the highest.
    pub fn reach(&self) -> [f32; 2] {
        [self.sunk.iter().copied().fold(0., f32::min), self.parts.iter().map(|p| p[0].max(p[1])).fold(0., f32::max)]
    }

    /// The last of each part's four bytes for buildings.wgsl: 14 m below our
    /// road to `MOST` above it.
    pub fn texels(&self, out: &mut [u8]) {
        for (i, t) in out.chunks_exact_mut(4).enumerate() {
            t[3] = (105. + 7.5 * (self.shown(i) + self.sunk.get(i).copied().unwrap_or(0.))).round() as u8;
        }
    }
}

/// Every part's height, by `stand` for those on the ground.
fn carried(plan: &Plan, stand: impl Fn(u32) -> f32) -> Vec<f32> {
    let mut lifts: Vec<f32> = plan.parts.iter().enumerate().map(|(id, p)| if on_ground(p) { stand(id as u32) } else { 0. }).collect();
    ride(plan, &mut lifts);
    lifts
}

/// Where each part of a building tile stands, for buildings.wgsl: the slope of
/// our road counts there for all of it. Two bytes east and two north of the
/// tile's centre, in sixteenths of a metre, the high ones first.
pub fn feet(plan: &Plan) -> Vec<[u8; 4]> {
    let middle = |id: usize| [0, 1].map(|k| (plan.parts[id].min[k] + plan.parts[id].max[k]) / 2.);
    (0..plan.parts.len()).map(|id| {
        let at = if on_ground(&plan.parts[id]) { middle(id) } else { carrier(plan, id).map_or(middle(id), |other| middle(other as usize)) };
        let [[a, b], [c, d]] = at.map(|v| ((v * 16. + 32768.).round().clamp(0., 65535.) as u16).to_be_bytes());
        [a, b, c, d]
    }).collect()
}

/// What an upper part rides on.
fn carrier(plan: &Plan, id: usize) -> Option<u32> {
    let part = &plan.parts[id];
    let middle = [0, 1].map(|k| (part.min[k] + part.max[k]) / 2.);
    let mut below: Option<(f32, u32)> = None;
    plan.near(middle, 2., |other| {
        if !on_ground(&plan.parts[other as usize]) { return; }
        let gap = plan.distance(other, middle);
        if gap < 2. && below.is_none_or(|(best, _)| gap < best) { below = Some((gap, other)); }
    });
    below.map(|b| b.1)
}

fn on_ground(p: &super::buildings_mesh::Part) -> bool {
    p.min_height < 0.5 || p.canopy()
}

/// Upper parts ride on whatever carries them.
fn ride(plan: &Plan, lifts: &mut [f32]) {
    for (id, _) in plan.parts.iter().enumerate().filter(|(_, p)| !on_ground(p)) {
        if let Some(other) = carrier(plan, id) { lifts[id] = lifts[other as usize]; }
    }
}

#[cfg(test)]
mod tests {
    use super::roads::WIDE;
    use super::*;
    use crate::analysis::geo::Registration;
    use crate::analysis::pose::{pose_at, Poses};
    use crate::analysis::route::{add_fix, geographic};
    use crate::scenery::details::{Class, Nearby};
    use crate::scenery::mvt::{Buildings, Footprint};
    use crate::scenery::TileId;

    /// Central Zurich.
    fn place() -> TileId {
        TileId::containing(47.3769_f64.to_radians(), 8.5417_f64.to_radians(), 14)
    }

    /// Going north at 10 m/s, now at the middle of the tile.
    fn frame() -> GeoFrame {
        frame_at(30.)
    }

    fn frame_at(time: f64) -> GeoFrame {
        let mut route = vec![];
        for i in 0..=300 {
            let (lat, lon) = geographic(place().center(), 0., f64::from(i) - 300.);
            add_fix(&mut route, f64::from(i) / 10., lat, lon, std::f32::consts::FRAC_PI_2);
        }
        Registration::default().at(&route, Poses::Gps(&route), pose_at(&route, time).as_ref(), time).unwrap()
    }

    fn relief(site: Site) -> Rc<Relief> {
        let mut draft = Draft::new(site);
        loop { match draft.step() { ControlFlow::Break(done) => return done, ControlFlow::Continue(more) => draft = more } }
    }

    /// Houses as boxes (min, max, height above ground of their underside).
    fn plan(houses: &[([f32; 2], [f32; 2], f32)]) -> Plan {
        let side = place().width_m() as f32;
        let mut b = Buildings::default();
        for &(lo, hi, base) in houses {
            let uv = |e: f32, n: f32| [0.5 + e / side, 0.5 - n / side];
            let at = b.points.len();
            b.points.extend([uv(lo[0], hi[1]), uv(hi[0], hi[1]), uv(hi[0], lo[1]), uv(lo[0], lo[1])]);
            b.rings.push(at..at + 4);
            b.footprints.push(Footprint { rings: b.rings.len() - 1..b.rings.len(), height: base + 8., min_height: base, colour: None, design: Default::default() });
        }
        Plan::new(place(), &b)
    }

    /// A street along north through the anchor, on land `height` metres high
    /// (east, north).
    fn site(height: impl Fn(f32, f32) -> f32) -> (Site, (f64, f64)) {
        let mut plan = plan(&[]);
        plan.roads = vec![road(&[[0., -300.], [0., 300.]])];
        built(&frame(), &plan, height, north)
    }

    fn road(line: &[[f32; 2]]) -> crate::scenery::details::Road {
        super::street_map::network::tests::road(Class::Residential, false, line)
    }

    /// The map as drawn from `frame`, on the same land.
    fn built(frame: &GeoFrame, plan: &Plan, height: impl Fn(f32, f32) -> f32, route: impl Fn((f64, f64)) -> Vec<Vec2>) -> (Site, (f64, f64)) {
        let mut map = StreetMap::default();
        map.update(frame, |_| vec![], street_map::loaded([plan]), &Nearby::default(), || true);
        let anchor = map.anchor().unwrap();
        let (e, n) = local_position(place().center(), anchor);
        let height = (0..WIDE * WIDE).map(|i| {
            let p = (Vec2::new((i % WIDE) as f32, (i / WIDE) as f32) + 0.5 - WIDE as f32 / 2.) * STEP;
            height(p.x + e as f32, p.y + n as f32)
        }).collect();
        let land = Land::new(height, ways(&map, anchor), route(anchor)).surveyed().unwrap().raised();
        (Site::new(&map, Rc::new(land), &[]), anchor)
    }

    /// The highest ground there.
    fn risen(height: impl Fn(f32, f32) -> f32) -> f32 {
        Field::new(&relief(site(height).0), &[], &[]).lift.into_iter().fold(0., f32::max)
    }

    /// The way we drive, as the car comes along the street: past the anchor
    /// to the north.
    fn north(anchor: (f64, f64)) -> Vec<Vec2> {
        let (e, n) = local_position(anchor, place().center());
        (-60..60).map(|k| Vec2::new(e as f32, n as f32 + 4. * k as f32)).collect()
    }

    fn lift(field: &Field, e: f32) -> f32 {
        field.at([e, 10.])
    }

    #[test]
    fn a_street_that_climbs_raises_nothing() {
        // Eight percent, as the land beside it, on any datum.
        for datum in [0., 480.] {
            assert!(risen(|_, n| datum + 0.08 * n + 0.2 * (n * 0.9).sin()) < 0.05);
        }
        // Lower land stays level, and so does land of unknown height.
        assert!(risen(|e, _| 400. - 0.3 * e.abs()) < 0.05);
        assert!(risen(|e, _| if e.abs() < 8. { 400. } else { f32::NAN }) < 0.05);
    }

    #[test]
    fn our_road_climbs_as_the_land_along_it_whatever_lies_beside() {
        // Eight percent, with a cutting on one side and its noise.
        let (site, _) = site(|e, n| 480. + 0.08 * n + 0.2 * (n * 0.9).sin() + if e > 12. { 5. } else { 0. });
        let mut hills = Hillside::default();
        hills.replace(place().center(), Field::new(&relief(site), &[], &[]));
        assert!(hills.climbed(Vec2::new(0., 50.)).abs() < 0.01);
        hills.ease(None);
        for n in [-90., -20., 0., 35., 100.] {
            assert!((hills.climbed(Vec2::new(0., n)) - 0.08 * n).abs() < 0.25, "{n}: {}", hills.climbed(Vec2::new(0., n)));
        }
        // The next field starts from there, also about another anchor.
        hills.replace(crate::analysis::route::geographic(place().center(), 0., 48.), Field::default());
        assert!((hills.climbed(Vec2::new(0., 12.)) - 0.08 * 60.).abs() < 0.3);
        hills.ease(None);
        assert_eq!(hills.climbed(Vec2::new(0., 12.)), 0.);
    }

    #[test]
    fn a_terrace_rises_behind_the_footway_no_steeper_than_a_bank() {
        let terrace = |e: f32, n: f32| 400. + 0.05 * n + if e > 9. { 6. } else { 0. };
        let relief = relief(site(terrace).0);
        let field = Field::new(&relief, &[], &[]);
        // The road, its kerbs and the other side.
        for e in -40..=5 { assert_eq!(lift(&field, e as f32), 0., "{e}"); }
        let along: Vec<f32> = (0..60).map(|e| lift(&field, e as f32)).collect();
        // Gently near the kerb, where the tiles can be off.
        assert!(along.windows(2).enumerate().all(|(e, w)| w[1] >= w[0] - 1e-3 && w[1] - w[0] < if e < 6 { SLOPE } else { STEEP } + 0.05), "{along:?}");
        assert!((along[30] - 6.).abs() < 0.2 && along[10] < 4.);
        // A parked car on the bank stands on level ground.
        let parked = Field::new(&relief, &[], &[Level { at: Vec2::new(16., 10.), radius: 2. }]);
        assert!(lift(&field, 16.) > 4. && lift(&parked, 16.) < 0.4 && lift(&parked, 30.) > 5.5);
    }

    /// The pavement ends at the foot of the bank. Cells there are as wide as
    /// the pavement, so their steps would show.
    #[test]
    fn a_bank_begins_in_a_line_along_a_street_that_runs_askew() {
        let across = Vec2::new(0.8, -0.6);
        for class in [Class::Residential, Class::Restricted] {
            let mut streets = plan(&[]);
            let mut lane = road(&[[-180., -240.], [180., 240.]]);
            lane.class = class;
            streets.roads.push(lane);
            // About the tile's centre, where the anchor is.
            let height = |e: f32, n: f32| if Vec2::new(e, n).dot(across) > 4. { 405. } else { 400. };
            let (site, _) = built(&frame(), &streets, height, |_| (-50..50).map(|k| across.perp() * 4. * k as f32).collect());
            let field = Field::new(&relief(site), &[], &[]);
            let foot: Vec<f32> = (-120..120).map(|k| {
                let on = -across.perp() * k as f32 * 0.5;
                (0..400).map(|d| d as f32 * 0.05).find(|&d| field.at((on + across * d).into()) > 0.3).unwrap()
            }).collect();
            let (lo, hi) = foot.iter().fold((f32::MAX, 0_f32), |(a, b), &d| (a.min(d), b.max(d)));
            assert!(hi - lo < 0.45, "{class:?} {lo}..{hi}");
        }
    }

    #[test]
    fn a_bank_is_high_before_there_are_any_wall_returns() {
        let base = relief(site(|e, _| if e > 6. { 404. } else { 400. }).0);
        let mut hills = Hillside::default();
        hills.replace((0., 0.), Field::new(&base, &[], &[]));
        assert!(hills.bank(Vec2::new(6., 0.), Vec2::X));
        assert!(!hills.bank(Vec2::ZERO, Vec2::X));
        hills.ease(None);
        let p = [9.15, 0.54];
        let here = hills.at(p);
        hills.replace((0., 0.), Field::new(&base, &[], &[]));
        assert!((hills.at(p) - here).abs() < 1e-5);
        for _ in 0..50 {
            hills.ease(Some(1. / 60.));
            assert!((hills.at(p) - here).abs() < 1e-5);
        }
    }

    #[test]
    fn changing_a_wall_never_raises_the_same_pavement_into_a_bank() {
        let relief = relief(site(|e, _| if e > 2. { 408. } else { 400. }).0);
        let edges = |height: f32| -> Vec<Edge> {
            (0..SIZE * SIZE).filter(|&i| centre(i).length() < 30.)
                .map(|cell| Edge { cell, past: (centre(cell).x - 1.).clamp(-4., 4.), height }).collect()
        };
        let ground = Field::new(&relief, &[], &[]);
        let pavement = cell(Vec2::new(4., 0.)).unwrap();
        assert_eq!(ground.lift[pavement], 0.);
        assert!(relief.rise[pavement] > 5.);
        for height in [0.1, 1.6, 0.7, 2., 1.5, 0.] {
            let field = Field::new(&relief, &edges(height), &[]);
            assert_eq!(field.lift[pavement], 0.);
        }
    }

    #[test]
    fn a_shared_drive_keeps_its_yards_level_without_inventing_a_footway() {
        let mut streets = plan(&[]);
        let mut lane = road(&[[0., -300.], [0., 300.]]);
        lane.class = Class::Restricted;
        streets.roads.push(lane);
        let (site, _) = built(&frame(), &streets, |e, _| if e > 2. { 406. } else { 400. }, north);
        let yard = cell(Vec2::new(5., 0.)).unwrap();
        assert!(site.beyond[yard] > 0. && site.beyond[yard] < Site::RIM);
        let survey = relief(site);
        let before = Field::new(&survey, &[], &[]);
        assert_eq!(before.lift[yard], 0.);
        assert!(lift(&before, 15.) > 3.);
        for height in [0., 0.7, 2., 1.5, 0.1] {
            let after = Field::new(&survey, &[Edge { cell: yard, past: 2.6, height }], &[]);
            assert_eq!(after.lift[yard], before.lift[yard]);
        }
    }

    #[test]
    fn a_kerb_crossing_the_edge_of_the_mask_leaves_the_terrace_in_place() {
        let relief = relief(site(|e, _| if e > 6. { 405. } else { 400. }).0);
        let cell = cell(Vec2::new(11., 0.)).unwrap();
        let high = relief.lift[cell];
        assert!(high > 2.);
        for past in [4., 3.93, 3.87, 3.8, 3.93, 4.] {
            for height in [0., 0.1, 1.5, 1.9] {
                let field = Field::new(&relief, &[Edge { cell, past, height }], &[]);
                assert!((field.lift[cell] - high).abs() < 0.08, "{past} {height}");
            }
        }
    }

    #[test]
    fn the_ground_steps_up_behind_a_measured_wall_only() {
        let relief = relief(site(|e, _| if e > 6. { 404. } else { 400. }).0);
        let edges = |height: f32| -> Vec<Edge> {
            (0..SIZE * SIZE).filter(|&i| centre(i).length() < 30.).map(|cell| Edge { cell, past: (centre(cell).x - 6.).clamp(-4., 4.), height }).collect()
        };
        let [bare, low, wall] = [0.1, 0.7, 1.9].map(|h| Field::new(&relief, &edges(h), &[]));
        // The 1.5 m sensor ceiling rounds up in the 8-bit verge mask.
        // Alternating between open railings and a kerb must never lift
        // the same bank, even away from the protected roadway.
        let rail = Field::new(&relief, &edges(191. / 127.), &[]);
        assert_eq!(rail.lift, bare.lift);
        for e in [0., 3., 5., 6.] { assert_eq!((lift(&wall, e), lift(&bare, e)), (0., 0.), "{e}"); }
        assert!(lift(&wall, 9.) > 3. && lift(&bare, 9.) < 1., "{} {}", lift(&wall, 9.), lift(&bare, 9.));
        assert!(lift(&low, 9.) < 1., "{}", lift(&low, 9.));
        assert!((lift(&wall, 14.) - 4.).abs() < 0.2);
        let mut hills = Hillside::default();
        hills.replace((0., 0.), wall);
        hills.ease(None);
        assert!((hills.land([8., 0.]) - 4.).abs() < 0.1 && hills.land([3., 0.]) == 0.);
    }

    /// The land with more roads (east, north) beside our street.
    fn beside(roads: &[&[[f32; 2]]], height: impl Fn(f32, f32) -> f32) -> (Site, (f64, f64)) {
        let mut plan = plan(&[]);
        plan.roads = std::iter::once(&[[0., -300.], [0., 300.]][..]).chain(roads.iter().copied()).map(road).collect();
        built(&frame(), &plan, height, north)
    }

    #[test]
    fn a_road_on_the_terrace_above_ours_is_level_and_carried() {
        // It climbs away from ours, on land that also leans to the west.
        let (site, _) = beside(&[&[[24., -300.], [24., 300.]]], |e, n| 400. + smoothstep(8., 20., e) * (5. + 0.02 * n + 0.1 * (e - 24.)));
        let field = Field::new(&relief(site), &[], &[]);
        for n in [-60., 0., 60.] {
            let across: Vec<f32> = (0..=40).map(|e| field.at([e as f32, n])).collect();
            assert!(across[..=4].iter().all(|&h| h == 0.), "{across:?}");
            let up = 5. + 0.02 * n;
            assert!(across[21..=27].iter().all(|h| (h - up).abs() < 0.25), "{n}: {across:?}");
            assert!(across.windows(2).all(|w| (w[1] - w[0]).abs() < 1.), "{across:?}");
        }
        assert!(field.carries(Vec2::new(24., 0.)) && !field.carries(Vec2::ZERO) && !field.carries(Vec2::new(14., 0.)));
        // Whatever drives up there doesn't press the road down.
        let relief = field.relief.unwrap();
        let spot = Field::new(&relief, &[], &[Level { at: Vec2::new(24., 0.), radius: 2. }]);
        assert!((spot.at([24., 0.]) - 5.).abs() < 0.25);
    }

    /// A cutting too steep for a bank gets a wall along the footway, in a line.
    #[test]
    fn a_wall_holds_what_a_bank_cannot() {
        let walls = |rise: f32| {
            let (site, _) = site(move |e, _| if e > 4. { 400. + rise } else { 400. });
            Field::new(&relief(site), &[], &[]).cuts().to_vec()
        };
        // Banks do for what the tiles know: they are a metre or two off.
        assert!(walls(1.5).is_empty());
        // A road right above ours does need one.
        let (site, _) = beside(&[&[[11.5, -300.], [11.5, 300.]]], |e, _| if e > 6. { 406. } else { 400. });
        let terrain = relief(site);
        let before = Field::new(&terrain, &[], &[]);
        let held = before.cuts();
        // A later observation flattens the local field. The inferred cut
        // still belongs to the same road, in the same place.
        let after = Field::new(&terrain, &[], &[Level { at: Vec2::new(6., 0.), radius: 4. }]);
        assert!(std::ptr::eq(held, after.cuts()));
        let ours: Vec<_> = held.iter().filter(|w| w.foot[0].x.abs() < 8.).collect();
        assert!(ours.len() > 60, "{}", ours.len());
        let (lo, hi) = ours.iter().flat_map(|w| w.foot).fold((f32::MAX, 0_f32), |(a, b), p| (a.min(p.x), b.max(p.x)));
        assert!(lo > 3.5 && hi - lo < 1.3, "{lo}..{hi}");
    }

    /// No room for a bank, and no wall seen yet.
    #[test]
    fn a_road_right_above_ours_keeps_its_height_and_ours_stays_down() {
        let (site, _) = beside(&[&[[9.5, -300.], [9.5, 300.]]], |e, _| if e > 5.5 { 405.5 } else { 400. });
        let field = Field::new(&relief(site), &[], &[]);
        for e in -35..=35 { assert_eq!(lift(&field, e as f32 * 0.1), 0., "{e}"); }
        for e in [8., 9.5, 11.] { assert!((lift(&field, e) - 5.5).abs() < 0.3, "{e}: {}", lift(&field, e)); }
    }

    /// The map may pave more than there is room for: up to a wall and past it.
    #[test]
    fn a_wall_on_the_mapped_road_knows_the_hill_behind_it_and_our_way_stays_down() {
        let (site, _) = site(|e, _| if e > 2. { 406. } else { 400. });
        let wall: Vec<Edge> = (-20..=20).flat_map(|n| (0..5).map(move |k| (2.2 + k as f32 * STEP, n as f32 * STEP)))
            .map(|(e, n)| Edge { cell: cell(Vec2::new(e, n)).unwrap(), past: e - 1.2, height: 2. }).collect();
        let relief = relief(site);
        let field = Field::new(&relief, &wall, &[]);
        for e in -30..=30 { assert_eq!(lift(&field, e as f32 * 0.1), 0., "{e}"); }
        // The wall is drawn as high as the land behind it.
        assert!(between(&relief.rise, [4., 0.]) > 5.);
    }

    /// Only the ground about what was seen is shaped again.
    #[test]
    fn what_was_seen_changes_nothing_farther_off() {
        let (site, _) = site(|e, n| 400. + if (6. ..100.).contains(&e) { 12. + 0.02 * n } else { 0. });
        let relief = relief(site);
        let wall: Vec<Edge> = (-10..=10).map(|n| Edge { cell: cell(Vec2::new(6.8, n as f32 * STEP)).unwrap(), past: 2.5, height: 3. }).collect();
        // Nothing rises there anyway, but now all of the field is.
        let far = [[-185., -185.], [185., 185.]].map(|at| Level { at: at.into(), radius: 1. });
        let (near, all) = (Field::new(&relief, &wall, &[]), Field::new(&relief, &wall, &far));
        assert!(near.differs(&Field::new(&relief, &[], &[])));
        for (i, (a, b)) in near.lift.iter().zip(&all.lift).enumerate() { assert!((a - b).abs() < 0.01, "{}: {a} {b}", centre(i)); }
    }

    #[test]
    fn between_two_roads_as_near_the_lower_one_counts() {
        let mut road = vec![f32::NAN; SIZE * SIZE];
        let at = |x: usize, y: usize| y * SIZE + x;
        (road[at(97, 100)], road[at(103, 100)], road[at(100, 104)]) = (6., 2., 0.);
        assert_eq!([at(100, 100), at(97, 100), at(98, 100), at(100, 103)].map(|i| nearest(&road, i)), [2., 6., 6., 0.]);
    }

    #[test]
    fn a_side_street_climbs_from_where_it_leaves_ours() {
        let (site, _) = beside(&[&[[0., 10.], [120., 10.]]], |e, _| 400. + 0.1 * e.max(0.));
        let field = Field::new(&relief(site), &[], &[]);
        let up: Vec<f32> = (0..=100).map(|e| lift(&field, e as f32)).collect();
        assert!(up[..4].iter().all(|&h| h == 0.) && (up[60] - 6.).abs() < 0.3, "{up:?}");
        assert!(up.windows(2).all(|w| w[1] >= w[0] - 0.02 && w[1] - w[0] < 0.3), "{up:?}");
    }

    /// The terrain under a bridge is the valley's. The town on either side
    /// lies as high as the bridge, not on a mountain.
    #[test]
    fn a_bridge_we_drive_over_does_not_lower_our_road() {
        let valley = |_: f32, n: f32| if (-40. ..60.).contains(&n) { 385. } else { 400. };
        let mut plan = plan(&[]);
        plan.roads = [[-300., -40.], [-40., 60.], [60., 300.]].map(|[a, b]| road(&[[0., a], [0., b]])).into();
        plan.roads.push(road(&[[30., -300.], [30., 300.]]));
        plan.roads[1].structure = true;
        let (site, _) = built(&frame(), &plan, valley, north);
        let field = Field::new(&relief(site), &[], &[]);
        let most = field.lift.iter().fold(0_f32, |a, &b| a.max(b));
        assert!(most < 0.05, "{most}");
    }

    /// A hill above us, with a street on it that crosses.
    #[test]
    fn nothing_comes_down_into_a_tunnel() {
        let hill = |_: f32, n: f32| if (-90. ..90.).contains(&n) { 415. } else { 400. };
        let mut plan = plan(&[]);
        plan.roads = [[-300., -100.], [-100., 100.], [100., 300.]].map(|[a, b]| road(&[[0., a], [0., b]])).into();
        plan.roads.push(road(&[[-150., 0.], [150., 0.]]));
        (plan.roads[1].structure, plan.roads[1].tunnel) = (true, true);
        let (site, anchor) = built(&frame(), &plan, hill, north);
        let field = Field::new(&relief(site), &[], &[]);
        let (e, n) = local_position(anchor, place().center());
        let at = |x: f32, y: f32| field.at([x + e as f32, y + n as f32]);
        // From wall to wall, and the hill beyond them.
        for y in -80..=80 { for x in -11..=11 { assert_eq!(at(0.5 * x as f32, y as f32), 0., "{x} {y}"); } }
        assert!(at(40., 0.) > 10.);
    }

    #[test]
    fn houses_stand_level_on_their_terrace_and_the_street_front_stays_down() {
        let hill = |e: f32, _: f32| 400. + (e - 8.).clamp(0., 40.) * 0.5;
        let (site, anchor) = site(hill);
        let land = site.land.clone();
        let field = Field::new(&relief(site), &[], &[]);
        let plan = plan(&[
            ([20., 0.], [32., 12.], 0.),
            ([22., 2.], [28., 8.], 6.),  // a tower on it
            ([3.6, -30.], [16., -18.], 0.), // at the kerb
            ([-30., 0.], [-14., 12.], 0.),
        ]);
        let mut hills = Hillside::default();
        // Known ahead of time, they are the same.
        let mut ahead = Raised::default();
        hills.coming = Some((anchor, land));
        while ahead.prepare(&hills, &plan) {}
        let known = ahead.next.as_ref().unwrap().1.clone();
        hills.replace(anchor, field);
        let mut raised = Raised::default();
        assert!(raised.follow(&hills, &plan) && !raised.follow(&hills, &plan));
        assert_eq!(raised.parts.iter().map(|p| p[1]).collect::<Vec<_>>(), known);
        let heights = |raised: &Raised| {
            let mut bytes = [0; 16];
            raised.texels(&mut bytes);
            [3, 7, 11, 15].map(|i| (f32::from(bytes[i]) - 105.) / 7.5)
        };
        // They rise with the ground.
        assert_eq!(heights(&raised), [0.; 4]);
        hills.ease(None);
        raised.follow(&hills, &plan);
        let [house, tower, front, across] = heights(&raised);
        assert!((house - 8.1).abs() < 0.6 && tower == house, "{house} {tower}");
        assert_eq!((front, across), (0., 0.));
        assert!((raised.reach()[1] - house).abs() < 0.1);
    }

    /// A house on a slope halfway between a low and a high street: which one
    /// is nearer is a matter of centimetres.
    #[test]
    fn a_house_stands_as_high_wherever_the_map_was_drawn_from() {
        let house = plan(&[([30., -46.], [42., -34.], 0.)]);
        let mut streets = plan(&[]);
        streets.roads = [-60., -20.].map(|n| road(&[[-300., n], [300., n]])).into();
        let stood: Vec<f32> = (0..12).map(|k| {
            let (site, anchor) = built(&frame_at(18. + f64::from(k) * 0.37), &streets, |_, n| 400. + 0.3 * (n + 60.).clamp(0., 40.), north);
            let (e, n) = local_position(anchor, place().center());
            carried(&house, |id| site.land.stand(&house, id, Vec2::new(e as f32, n as f32)))[0]
        }).collect();
        assert!(stood.iter().all(|h| (h - stood[0]).abs() < 0.05), "{stood:?}");
    }

    /// What each step costs that has a frame to itself, in a dense town on a
    /// slope. WebAssembly takes about twice as long. Run in release:
    /// `cargo test --release --features native --lib relief_cost -- --ignored --nocapture`.
    #[test]
    #[ignore = "measures"]
    fn relief_cost() {
        let hill = |e: f32, n: f32| 400. + 0.12 * e + 4. * (e * 0.02).sin() * (n * 0.015).cos();
        let houses: Vec<_> = (-15..15).flat_map(|i| (-15..15).map(move |j| {
            let at = [i as f32 * 25. + 6., j as f32 * 25. + 6.];
            (at, at.map(|v| v + 13.), 0.)
        })).collect();
        let mut town = plan(&houses);
        town.roads = (-7..=7).flat_map(|k| [[[k as f32 * 50., -360.], [k as f32 * 50., 360.]], [[-360., k as f32 * 50.], [360., k as f32 * 50.]]]).map(|l| road(&l)).collect();
        let mut map = StreetMap::default();
        map.update(&frame(), |_| vec![], street_map::loaded([&town]), &Nearby::default(), || true);
        let anchor = map.anchor().unwrap();
        let height: Vec<f32> = (0..WIDE * WIDE).map(|i| hill((i % WIDE) as f32 * STEP, (i / WIDE) as f32 * STEP)).collect();
        let seen: Vec<Edge> = near(Vec2::ZERO, 46.).map(|cell| Edge { cell, past: centre(cell).x - 5., height: 1.4 }).collect();
        let mut best = ["places", "survey", "roads", "site", "rows", "", "", "", "support", "banks", "field", "houses"].map(|name| (name, f64::MAX));
        for _ in 0..5 {
            let mut spent = vec![];
            let mut clock = std::time::Instant::now();
            let mut lap = || { spent.push(clock.elapsed().as_secs_f64() * 1000.); clock = std::time::Instant::now(); };
            let land = Land::new(height.clone(), ways(&map, anchor), north(anchor));
            lap();
            let land = land.surveyed().unwrap();
            lap();
            let land = Rc::new(land.raised());
            lap();
            let site = Site::new(&map, land.clone(), &[]);
            lap();
            let mut draft = Draft::new(site);
            let relief = loop {
                let done = draft.step();
                lap();
                match done { ControlFlow::Break(done) => break done, ControlFlow::Continue(more) => draft = more }
            };
            let field = Field::new(&relief, &seen, &[]);
            lap();
            let mut hills = Hillside::default();
            hills.replace(anchor, field);
            Raised::default().follow(&hills, &town);
            lap();
            for (b, s) in best.iter_mut().zip(spent) { b.1 = b.1.min(s); }
        }
        for (name, ms) in best { println!("{name:>7} {ms:6.2} ms"); }
    }

    #[test]
    fn a_new_field_takes_over_where_the_old_one_stood() {
        let geo = frame();
        let (site, anchor) = site(|e, _| 400. + if e > 12. { 5. } else { 0. });
        let field = Field::new(&relief(site), &[], &[]);
        let mut hills = Hillside::default();
        assert!(hills.flat());
        hills.replace(anchor, field.clone());
        assert!(!hills.flat() && hills.at([40., 0.]) == 0.);
        while hills.ease(Some(0.1)) {}
        let shown = hills.at([40., 0.]);
        assert!((shown - 5.).abs() < 0.1);
        // The same land about another anchor, 30 m to the north.
        let next = geographic(anchor, 0., 30.);
        hills.replace(next, field);
        assert!((hills.at([40., -30.]) - shown).abs() < 0.1);
        // Scene to texture: 40 m to the right of the car, which drives north.
        let rows = hills.placement(&geo, 1.);
        let p = geo.enu_to_scene(next).transform_point3(glam::Vec3::new(40., 0., 0.));
        let [u, v] = rows.map(|m| m[0] * p.x + m[1] * p.z + m[2]);
        assert!((u - 0.5 - 40. / SPAN).abs() < 1e-4 && (v - 0.5).abs() < 1e-4 && rows[0][3] == 1. && rows[1][3] == 0.);
        let quad = |x: f32| [[x, -20.], [x + 9., -20.], [x + 9., -11.], [x, -11.]];
        let inv = geo.enu_to_scene(hills.anchor).inverse();
        assert!(hills.raises(&inv, &quad(40.)) && !hills.raises(&inv, &quad(-90.)));
        // Off again, it sinks and is gone.
        hills.replace(next, Field::default());
        assert!(!hills.flat() && hills.at([40., 0.]) > 4.9);
        while hills.ease(Some(0.1)) {}
        assert!(hills.flat() && hills.at([40., 0.]) == 0.);
    }
}
