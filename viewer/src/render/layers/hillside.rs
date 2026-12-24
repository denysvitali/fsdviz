//! The ground beside the road at its real height (docs/scenery.md §
//! Hillsides). The scene is flat: every road lies at zero, whatever its
//! grade. So what counts is the height above the nearest road. A smooth
//! average of the terrain along that road stands in for the road, and the
//! rest is raised by the difference: garden terraces, banks and the houses
//! on them. The provider's datum and the road's own climb cancel out.
//!
//! Roads, footways and whatever was driven or seen as road stay at zero, and
//! from there the ground rises no steeper than [`SLOPE`]: the tiles can be a
//! metre or two off the kerb. It steps up only behind a wall the car measured
//! (`analysis::barriers::memory`), which is drawn as high as the ground there. Land below the road isn't lowered.
//! Pure and tested natively.
use super::buildings_mesh::Plan;
use super::street_map::{self, StreetMap, RIM};
use crate::analysis::geo::GeoFrame;
use crate::analysis::route::local_position;
use glam::{Vec2, Vec3Swizzles};
use std::f32::consts::SQRT_2;
use std::rc::Rc;

/// Cells of the field, its rows from the south, and metres across one.
pub const SIZE: usize = 256;
pub const STEP: f32 = 1.5;
pub const SPAN: f32 = SIZE as f32 * STEP;
/// Metres up per metre away from the footway.
const SLOPE: f32 = 1. / 1.5;
/// Less than this is noise or a kerb, metres. The full height counts from the second.
const NOISE: [f32; 2] = [0.4, 1.4];
/// The same for a house. A survey only guesses the ground below one.
const PLINTH: [f32; 2] = [0.8, 2.];
pub const MOST: f32 = 20.;
/// Level ground beside the kerb: a footway in town, a verge elsewhere, metres.
const WALK: f32 = 2.4;
const VERGE: f32 = 1.2;
/// The lowest measured face that holds back earth, and how far behind it the
/// field starts: between two cells it would show in front. Metres.
const WALL: f32 = 0.6;
const FOOT: f32 = 0.9;
/// A house needs no bank. It stands on its own cellar, whose wall may face
/// the footway. Metres past the kerb where that begins, and metres up per
/// metre from there.
const CELLAR: [f32; 2] = [1.5, 2.];
/// Share of the ground under a house that lies lower than its door.
const DOOR: f32 = 0.35;

/// What the map and the tiles say about each cell.
pub struct Site {
    /// Height above the sea, NaN where unknown.
    pub height: Vec<f32>,
    /// Metres past the nearest kerb, exact up to [`Site::RIM`] only.
    pub beyond: Vec<f32>,
    /// Half the road's width along its middle, 0 elsewhere.
    pub road: Vec<f32>,
    /// Metres of level footway or verge beside the kerb.
    pub walk: Vec<f32>,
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

    /// Below what the map drew. `height` lies on this grid about its anchor.
    /// The way we drove is a road like any other, on the map or not.
    pub fn new(map: &StreetMap, anchor: (f64, f64), height: Vec<f32>, driven: &[Level]) -> Self {
        let cells = SIZE * SIZE;
        let mut site = Self { height, beyond: vec![RIM; cells], road: vec![0.; cells], walk: vec![0.; cells] };
        for (i, &p) in map.pixels().iter().enumerate() {
            let cell = i / street_map::SIZE / MAP * SIZE + i % street_map::SIZE / MAP;
            site.beyond[cell] = site.beyond[cell].min(RIM * (1. - f32::from(p) * (2. / 255.)));
            site.walk[cell] = VERGE + (WALK - VERGE) * f32::from(map.near.land.cover[i][3]) / 255.;
        }
        for tile in map.networks() {
            let (e, n) = local_position(anchor, tile.id.center());
            let by = Vec2::new(e as f32, n as f32);
            for way in tile.network.ways.iter().filter(|w| !w.structure) {
                for s in way.line.windows(2) {
                    let (a, b) = (s[0] + by, s[1] + by);
                    if a.min(b).max_element() > SPAN / 2. || a.max(b).min_element() < -SPAN / 2. { continue; }
                    let steps = (a.distance(b) / STEP * 2.).ceil().max(1.) as usize;
                    for k in 0..=steps {
                        let Some(i) = cell(a.lerp(b, k as f32 / steps as f32)) else { continue };
                        site.road[i] = site.road[i].max(way.half);
                    }
                }
            }
        }
        for l in driven {
            if let Some(i) = cell(l.at) { site.road[i] = site.road[i].max(l.radius); }
            around(l, |i| site.beyond[i] = -RIM);
        }
        site
    }
}

/// The cell under (east, north) of the anchor, and a cell's centre.
fn cell(p: Vec2) -> Option<usize> {
    let at = (p / STEP + SIZE as f32 / 2.).floor();
    (at.cmpge(Vec2::ZERO).all() && at.cmplt(Vec2::splat(SIZE as f32)).all()).then_some(at.y as usize * SIZE + at.x as usize)
}

pub fn centre(cell: usize) -> Vec2 {
    (Vec2::new((cell % SIZE) as f32, (cell / SIZE) as f32) + 0.5 - SIZE as f32 / 2.) * STEP
}

fn around(level: &Level, mut each: impl FnMut(usize)) {
    let reach = (level.radius / STEP).ceil() as i32;
    for (dx, dy) in (-reach..=reach).flat_map(|x| (-reach..=reach).map(move |y| (x, y))) {
        let by = Vec2::new(dx as f32, dy as f32) * STEP;
        if by.length() > level.radius { continue; }
        if let Some(i) = cell(level.at + by) { each(i); }
    }
}

/// The land above the nearest road, before anything holds it back.
pub struct Relief {
    height: Vec<f32>,
    /// Height of the nearest road there, and metres past its kerb.
    road: Vec<f32>,
    gap: Vec<f32>,
    /// Lift by the tiles alone, and the most a bank from the mapped kerb allows.
    rise: Vec<f32>,
    bank: Vec<f32>,
}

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

/// Mean over `2 * reach + 1` cells both ways, three times: about a Gaussian.
fn blur(field: &mut Vec<f32>, reach: usize) {
    let mut out = vec![0.; field.len()];
    // Each pass goes along the rows and transposes.
    for _ in 0..6 {
        for (y, row) in field.chunks_exact(SIZE).enumerate() {
            let at = |x: isize| row[x.clamp(0, SIZE as isize - 1) as usize];
            let mut sum: f32 = (0..=2 * reach).map(|k| at(k as isize - reach as isize)).sum();
            for x in 0..SIZE {
                out[x * SIZE + y] = sum / (2 * reach + 1) as f32;
                sum += at((x + reach + 1) as isize) - at(x as isize - reach as isize);
            }
        }
        std::mem::swap(field, &mut out);
    }
}

/// Each cell's nearest seed (8-neighbour vector propagation), `u32::MAX`
/// without any.
fn nearest(seeds: impl Fn(usize) -> bool) -> Vec<u32> {
    let mut from: Vec<u32> = (0..SIZE * SIZE).map(|i| if seeds(i) { i as u32 } else { u32::MAX }).collect();
    let away = |i: usize, s: u32| {
        if s == u32::MAX { return i32::MAX; }
        let s = s as usize;
        let (dx, dy) = ((i % SIZE) as i32 - (s % SIZE) as i32, (i / SIZE) as i32 - (s / SIZE) as i32);
        dx * dx + dy * dy
    };
    let mut scan = |rows: &mut dyn Iterator<Item = usize>, side: isize| {
        for y in rows {
            let mut take = |i: usize, dx: isize, dy: isize| {
                let (x, y) = ((i % SIZE) as isize + dx, (i / SIZE) as isize + dy);
                if !(0..SIZE as isize).contains(&x) || !(0..SIZE as isize).contains(&y) { return; }
                let s = from[y as usize * SIZE + x as usize];
                if away(i, s) < away(i, from[i]) { from[i] = s; }
            };
            for x in 0..SIZE {
                for (dx, dy) in [(-1, 0), (-1, side), (0, side), (1, side)] { take(y * SIZE + x, dx, dy); }
            }
            for x in (0..SIZE).rev() { take(y * SIZE + x, 1, 0); }
        }
    };
    scan(&mut (0..SIZE), -1);
    scan(&mut (0..SIZE).rev(), 1);
    from
}

/// How high a bank gets `past` metres from its foot.
/// Exact near a kerb, so that the foot runs as straight as the kerb does and
/// not in steps from cell to cell.
fn from_foot(past: f32) -> f32 {
    past.max(0.) * SLOPE
}

/// The highest ground under `want` that rises no steeper than [`SLOPE`], and
/// by a further `step` behind a wall.
fn bank(want: &mut [f32], step: &[f32]) {
    let (near, far) = (SLOPE * STEP, SLOPE * STEP * SQRT_2);
    let mut scan = |cells: &mut dyn Iterator<Item = usize>, side: isize| {
        for i in cells {
            if want[i] <= 0. { continue; }
            let (x, y) = ((i % SIZE) as isize, (i / SIZE) as isize);
            for (dx, dy, rise) in [(side, 0, near), (-side, side, far), (0, side, near), (side, side, far)] {
                let (x, y) = (x + dx, y + dy);
                if (0..SIZE as isize).contains(&x) && (0..SIZE as isize).contains(&y) {
                    let j = y as usize * SIZE + x as usize;
                    want[i] = want[i].min(want[j] + rise + (step[i] - step[j]).max(0.));
                }
            }
        }
    };
    // A way around the end of a wall can turn back.
    let walls = step.iter().any(|&s| s > 0.);
    for _ in 0..if walls { 2 } else { 1 } {
        scan(&mut (0..SIZE * SIZE), -1);
        scan(&mut (0..SIZE * SIZE).rev(), 1);
    }
}

impl Relief {
    /// None without a road to measure from, or where nothing rises.
    pub fn new(site: Site) -> Option<Rc<Self>> {
        let Site { height, beyond, road: middle, walk } = site;
        let known = |i: usize| middle[i] > 0. && height[i].is_finite();
        let from = nearest(known);
        if from[0] == u32::MAX { return None; }
        // The road's height, without the noise and the odd car on it.
        let mut along: Vec<f32> = (0..height.len()).map(|i| if known(i) { height[i] } else { 0. }).collect();
        let mut weight: Vec<f32> = (0..height.len()).map(|i| f32::from(u8::from(known(i)))).collect();
        blur(&mut along, 2);
        blur(&mut weight, 2);
        let road: Vec<f32> = from.iter().map(|&s| along[s as usize] / weight[s as usize]).collect();
        // Halfway between two roads the reference changes. Soften that seam.
        let mut soft = road.clone();
        blur(&mut soft, 4);
        let mut gap = vec![0.; height.len()];
        let mut rise = vec![0.; height.len()];
        for i in 0..height.len() {
            let s = from[i] as usize;
            let away = centre(i).distance(centre(s));
            gap[i] = if beyond[i] < Site::RIM { beyond[i] } else { (away - middle[s]).max(Site::RIM) };
            let edge = [i % SIZE, i / SIZE].iter().any(|&k| k == 0 || k == SIZE - 1);
            if edge || height[i].is_nan() { continue; }
            rise[i] = felt(height[i] - road[i] - (soft[i] - road[i]) * smoothstep(4., 16., away), NOISE);
        }
        let bank = (0..height.len()).map(|i| if beyond[i] < Site::RIM { from_foot(beyond[i] - walk[i]) } else { MOST }).collect();
        rise.iter().any(|&v| v > 0.05).then(|| Rc::new(Self { height, road, gap, rise, bank }))
    }
}

impl Field {
    /// `seen` is what the car remembers of the road's edges, `level` other
    /// ground that something stood on.
    pub fn new(relief: &Rc<Relief>, seen: &[Edge], level: &[Level]) -> Self {
        let mut lift: Vec<f32> = relief.rise.iter().zip(&relief.bank).map(|(&v, &b)| v.min(b)).collect();
        let mut step = vec![0.; lift.len()];
        for e in seen {
            // The mapped kerb can be metres off. The measured one holds, and
            // the map draws a footway behind a low one.
            let wall = e.height > WALL;
            let start = if wall { FOOT } else { WALK };
            if e.past < start { lift[e.cell] = 0.; } else if e.past < Site::RIM {
                lift[e.cell] = relief.rise[e.cell].min(if wall { MOST } else { from_foot(e.past - start) });
            }
            // The scans stop at 1.5 m, so the wall takes its height from here.
            if wall && e.past >= start { step[e.cell] = relief.rise[e.cell].min(2.5 * e.past); }
        }
        for l in level { around(l, |i| lift[i] = 0.); }
        bank(&mut lift, &step);
        Self { lift, relief: Some(relief.clone()) }
    }

    /// Whether it looks different anywhere.
    pub fn differs(&self, other: &Self) -> bool {
        self.lift.len() != other.lift.len() || self.lift.iter().zip(&other.lift).any(|(a, b)| (a - b).abs() > 0.15)
    }

    /// The lift at (east, north) metres from the anchor.
    pub fn at(&self, p: [f32; 2]) -> f32 {
        between(&self.lift, p)
    }

    /// How high a house stands with this ground (east, north) under it. One
    /// road counts for all of it, and one height: no house leans.
    pub fn stand(&self, under: impl Iterator<Item = [f32; 2]>) -> f32 {
        let Some(relief) = &self.relief else { return 0. };
        let cells: Vec<usize> = under.filter_map(|p| cell(p.into())).filter(|&i| relief.height[i].is_finite()).collect();
        let Some(&front) = cells.iter().min_by(|a, b| relief.gap[**a].total_cmp(&relief.gap[**b])) else { return 0. };
        let mut heights: Vec<f32> = cells.iter().map(|&i| relief.height[i]).collect();
        let door = (heights.len() as f32 * DOOR) as usize;
        let door = *heights.select_nth_unstable_by(door, f32::total_cmp).1;
        let wall = (relief.gap[front] - CELLAR[0]).max(0.) * CELLAR[1];
        felt((door - relief.road[front]).min(wall), PLINTH)
    }
}

/// The field shown, easing over from the one before.
pub struct Hillside {
    pub anchor: (f64, f64),
    pub field: Field,
    /// The lift shown when `field` arrived, on its grid.
    pub before: Vec<f32>,
    /// How far over, 0 to 1.
    pub eased: f32,
    /// The land was flat before `field`.
    rising: bool,
    /// Changes with the field, and with every step of the easing.
    pub fields: u64,
    pub steps: u64,
    /// Squares of the field with any rise, before or after.
    blocks: [bool; BLOCKS * BLOCKS],
}

const BLOCKS: usize = 16;

impl Default for Hillside {
    fn default() -> Self {
        Self { anchor: (0., 0.), field: Field::default(), before: vec![], eased: 1., rising: false, fields: 0, steps: 0, blocks: [false; BLOCKS * BLOCKS] }
    }
}

impl Hillside {
    /// Shows `field` from now on.
    pub fn replace(&mut self, anchor: (f64, f64), field: Field) {
        let (e, n) = local_position(self.anchor, anchor);
        let by = Vec2::new(e as f32, n as f32);
        self.before = (0..SIZE * SIZE).map(|i| self.at((centre(i) + by).into())).collect();
        self.blocks = [false; BLOCKS * BLOCKS];
        for (i, _) in self.before.iter().zip(field.lift.iter().chain(std::iter::repeat(&0.))).enumerate().filter(|(_, (a, b))| a.max(**b) > 0.02) {
            self.blocks[i / SIZE * BLOCKS / SIZE * BLOCKS + i % SIZE * BLOCKS / SIZE] = true;
        }
        (self.rising, self.anchor, self.field, self.eased) = (self.flat(), anchor, field, 0.);
        self.fields += 1;
        self.steps += 1;
    }

    /// The lift shown at (east, north) metres from the anchor.
    pub fn at(&self, p: [f32; 2]) -> f32 {
        let after = self.field.at(p);
        if self.eased >= 1. || self.before.is_empty() { return after; }
        let Some(before) = cell(p.into()).map(|i| self.before[i]) else { return after };
        before + (after - before) * self.eased
    }

    /// The land there by the tiles alone, before anything keeps it down.
    pub fn land(&self, p: [f32; 2]) -> f32 {
        let land = self.field.relief.as_ref().map_or(0., |r| between(&r.rise, p));
        if self.rising { land * self.eased } else { land }
    }

    /// Two affine rows from scene (x, z, 1) to the field's uv.
    pub fn placement(&self, geo: &GeoFrame, strength: f32) -> [[f32; 4]; 2] {
        let inv = geo.enu_to_scene(self.anchor).inverse();
        [(0, strength), (1, self.eased)].map(|(i, w)| [inv.x_axis[i] / SPAN, inv.z_axis[i] / SPAN, inv.w_axis[i] / SPAN + 0.5, w])
    }

    /// Whether anything rises within a quad of the scene.
    pub fn raises(&self, geo: &GeoFrame, corners: &[[f32; 2]; 4]) -> bool {
        let inv = geo.enu_to_scene(self.anchor).inverse();
        let corners = corners.map(|[x, z]| inv.transform_point3(glam::Vec3::new(x, 0., z)).xy());
        let block = |p: Vec2| ((p / SPAN + 0.5) * BLOCKS as f32).floor();
        let (lo, hi) = (block(corners.into_iter().reduce(Vec2::min).unwrap()), block(corners.into_iter().reduce(Vec2::max).unwrap()));
        (0..BLOCKS * BLOCKS).any(|i| {
            let at = Vec2::new((i % BLOCKS) as f32, (i / BLOCKS) as f32);
            self.blocks[i] && at.cmpge(lo).all() && at.cmple(hi).all()
        })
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

/// How high the parts of one building tile stand, a byte each.
#[derive(Clone, Debug, Default)]
pub struct Raised {
    fields: u64,
    steps: u64,
    /// Metres before and after the field changed.
    parts: Vec<[f32; 2]>,
    eased: f32,
}

impl Raised {
    /// Follows the field. True when what is drawn changed.
    pub fn follow(&mut self, hills: &Hillside, plan: &Plan) -> bool {
        if self.steps == hills.steps && (self.parts.len() == plan.parts.len() || hills.fields == 0) { return false; }
        if self.fields != hills.fields || self.parts.len() != plan.parts.len() {
            let (e, n) = local_position(hills.anchor, plan.tile.center());
            let after = stands(&hills.field, plan, [e as f32, n as f32]);
            // A tile that loads later stands where it belongs at once.
            let late = self.parts.is_empty() && !hills.rising;
            self.parts = after.into_iter().enumerate().map(|(i, to)| [if late { to } else { self.shown(i) }, to]).collect();
            self.fields = hills.fields;
        }
        (self.steps, self.eased) = (hills.steps, hills.eased);
        true
    }

    fn shown(&self, part: usize) -> f32 {
        self.parts.get(part).map_or(0., |[from, to]| from + (to - from) * self.eased)
    }

    pub fn most(&self) -> f32 {
        self.parts.iter().map(|p| p[0].max(p[1])).fold(0., f32::max)
    }

    /// The last of each part's four bytes for buildings.wgsl.
    pub fn texels(&self, out: &mut [u8]) {
        for (i, t) in out.chunks_exact_mut(4).enumerate().take(self.parts.len()) {
            t[3] = (self.shown(i) / MOST * 255.).round() as u8;
        }
    }
}

/// Every part's lift, with the tile's centre at `tile` metres from the anchor.
fn stands(field: &Field, plan: &Plan, tile: [f32; 2]) -> Vec<f32> {
    let mut lifts = vec![0.; plan.parts.len()];
    if field.lift.is_empty() { return lifts; }
    let reach = SPAN / 2.;
    let ground = |p: &super::buildings_mesh::Part| p.min_height < 0.5 || p.canopy();
    for (id, part) in plan.parts.iter().enumerate().filter(|(_, p)| ground(p)) {
        let (lo, hi) = ([0, 1].map(|k| part.min[k] + tile[k]), [0, 1].map(|k| part.max[k] + tile[k]));
        if lo.iter().any(|&v| v > reach) || hi.iter().any(|&v| v < -reach) { continue; }
        // About a hundred points, and at least one.
        let step = ((hi[0] - lo[0]) * (hi[1] - lo[1]) / 100.).sqrt().max(1.);
        let mut under = vec![];
        for i in 0..((hi[0] - lo[0]) / step).ceil() as usize {
            for j in 0..((hi[1] - lo[1]) / step).ceil() as usize {
                let p = [part.min[0] + (i as f32 + 0.5) * step, part.min[1] + (j as f32 + 0.5) * step];
                if plan.distance(id as u32, p) <= 0. { under.push([p[0] + tile[0], p[1] + tile[1]]); }
            }
        }
        lifts[id] = field.stand(under.into_iter());
    }
    // Upper parts ride on whatever carries them.
    for (id, part) in plan.parts.iter().enumerate().filter(|(_, p)| !ground(p)) {
        let middle = [0, 1].map(|k| (part.min[k] + part.max[k]) / 2.);
        let mut below: Option<(f32, u32)> = None;
        plan.near(middle, 2., |other| {
            if !ground(&plan.parts[other as usize]) { return; }
            let gap = plan.distance(other, middle);
            if gap < 2. && below.is_none_or(|(best, _)| gap < best) { below = Some((gap, other)); }
        });
        if let Some((_, other)) = below { lifts[id] = lifts[other as usize]; }
    }
    lifts
}

#[cfg(test)]
mod tests {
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
        plan.roads = vec![super::street_map::network::tests::road(Class::Residential, false, &[[0., -300.], [0., 300.]])];
        let mut map = StreetMap::default();
        map.update(&frame(), |_| vec![], std::iter::once(&plan), &Nearby::default(), || true);
        let anchor = map.anchor().unwrap();
        let (e, n) = local_position(place().center(), anchor);
        let height = (0..SIZE * SIZE).map(|i| { let p = centre(i); height(p.x + e as f32, p.y + n as f32) }).collect();
        (Site::new(&map, anchor, height, &[]), anchor)
    }

    fn lift(field: &Field, e: f32) -> f32 {
        field.at([e, 10.])
    }

    #[test]
    fn a_street_that_climbs_raises_nothing() {
        // Eight percent, as the land beside it, on any datum.
        for datum in [0., 480.] {
            assert!(Relief::new(site(|_, n| datum + 0.08 * n + 0.2 * (n * 0.9).sin()).0).is_none());
        }
        // Lower land stays level, and so does land of unknown height.
        assert!(Relief::new(site(|e, _| 400. - 0.3 * e.abs()).0).is_none());
        assert!(Relief::new(site(|e, _| if e.abs() < 8. { 400. } else { f32::NAN }).0).is_none());
    }

    #[test]
    fn a_terrace_rises_behind_the_footway_no_steeper_than_a_bank() {
        let terrace = |e: f32, n: f32| 400. + 0.05 * n + if e > 9. { 6. } else { 0. };
        let relief = Relief::new(site(terrace).0).unwrap();
        let field = Field::new(&relief, &[], &[]);
        // The road, its kerbs and the other side.
        for e in -40..=5 { assert_eq!(lift(&field, e as f32), 0., "{e}"); }
        let along: Vec<f32> = (0..60).map(|e| lift(&field, e as f32)).collect();
        assert!(along.windows(2).all(|w| w[1] >= w[0] - 1e-3 && w[1] - w[0] < SLOPE + 0.05), "{along:?}");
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
        let mut streets = plan(&[]);
        streets.roads = vec![super::street_map::network::tests::road(Class::Residential, false, &[[-180., -240.], [180., 240.]])];
        let mut map = StreetMap::default();
        map.update(&frame(), |_| vec![], std::iter::once(&streets), &Nearby::default(), || true);
        let height = |i| if centre(i).dot(across) > 4. { 405. } else { 400. };
        let site = Site::new(&map, map.anchor().unwrap(), (0..SIZE * SIZE).map(height).collect(), &[]);
        let field = Field::new(&Relief::new(site).unwrap(), &[], &[]);
        let foot: Vec<f32> = (-120..120).map(|k| {
            let on = -across.perp() * k as f32 * 0.5;
            (0..400).map(|d| d as f32 * 0.05).find(|&d| field.at((on + across * d).into()) > 0.3).unwrap()
        }).collect();
        let (lo, hi) = foot.iter().fold((f32::MAX, 0_f32), |(a, b), &d| (a.min(d), b.max(d)));
        assert!(hi - lo < 0.45, "{lo}..{hi}");
    }

    #[test]
    fn the_ground_steps_up_behind_a_measured_wall_only() {
        let relief = Relief::new(site(|e, _| if e > 6. { 404. } else { 400. }).0).unwrap();
        let edges = |height: f32| -> Vec<Edge> {
            (0..SIZE * SIZE).filter(|&i| centre(i).length() < 30.).map(|cell| Edge { cell, past: (centre(cell).x - 6.).clamp(-4., 4.), height }).collect()
        };
        let [bare, wall] = [0.1, 1.9].map(|h| Field::new(&relief, &edges(h), &[]));
        for e in [0., 3., 5., 6.] { assert_eq!((lift(&wall, e), lift(&bare, e)), (0., 0.), "{e}"); }
        assert!(lift(&wall, 9.) > 3. && lift(&bare, 9.) < 1., "{} {}", lift(&wall, 9.), lift(&bare, 9.));
        assert!((lift(&wall, 14.) - 4.).abs() < 0.2);
        let mut hills = Hillside::default();
        hills.replace((0., 0.), wall);
        hills.ease(None);
        assert!((hills.land([8., 0.]) - 4.).abs() < 0.1 && hills.land([3., 0.]) == 0.);
    }

    #[test]
    fn houses_stand_level_on_their_terrace_and_the_street_front_stays_down() {
        let hill = |e: f32, _: f32| 400. + (e - 8.).clamp(0., 40.) * 0.5;
        let (site, anchor) = site(hill);
        let field = Field::new(&Relief::new(site).unwrap(), &[], &[]);
        let plan = plan(&[
            ([20., 0.], [32., 12.], 0.),
            ([22., 2.], [28., 8.], 6.),  // a tower on it
            ([3.6, -30.], [16., -18.], 0.), // at the kerb
            ([-30., 0.], [-14., 12.], 0.),
        ]);
        let mut hills = Hillside::default();
        hills.replace(anchor, field);
        let mut raised = Raised::default();
        assert!(raised.follow(&hills, &plan) && !raised.follow(&hills, &plan));
        let heights = |raised: &Raised| {
            let mut bytes = [0; 16];
            raised.texels(&mut bytes);
            [3, 7, 11, 15].map(|i| f32::from(bytes[i]) / 255. * MOST)
        };
        // They rise with the ground.
        assert_eq!(heights(&raised), [0.; 4]);
        hills.ease(None);
        raised.follow(&hills, &plan);
        let [house, tower, front, across] = heights(&raised);
        assert!((house - 8.1).abs() < 0.6 && tower == house, "{house} {tower}");
        assert_eq!((front, across), (0., 0.));
        assert!((raised.most() - house).abs() < 0.1);
    }

    /// A house on a slope halfway between a low and a high street: which one
    /// is nearer is a matter of centimetres.
    #[test]
    fn a_house_stands_as_high_wherever_the_map_was_drawn_from() {
        let house = plan(&[([30., -46.], [42., -34.], 0.)]);
        let mut streets = plan(&[]);
        streets.roads = [-60., -20.].map(|n| super::street_map::network::tests::road(Class::Residential, false, &[[-300., n], [300., n]])).into();
        let mut stood = vec![];
        for k in 0..12 {
            let mut map = StreetMap::default();
            map.update(&frame_at(18. + f64::from(k) * 0.37), |_| vec![], std::iter::once(&streets), &Nearby::default(), || true);
            let anchor = map.anchor().unwrap();
            let (e, n) = local_position(place().center(), anchor);
            let height = (0..SIZE * SIZE).map(|i| { let p = centre(i) + Vec2::new(e as f32, n as f32); 400. + 0.3 * (p.y + 60.).clamp(0., 40.) }).collect();
            let field = Field::new(&Relief::new(Site::new(&map, anchor, height, &[])).unwrap(), &[], &[]);
            stood.push(stands(&field, &house, [-e as f32, -n as f32])[0]);
        }
        assert!(stood.iter().all(|h| (h - stood[0]).abs() < 0.05), "{stood:?}");
    }

    #[test]
    fn a_new_field_takes_over_where_the_old_one_stood() {
        let geo = frame();
        let (site, anchor) = site(|e, _| 400. + if e > 12. { 5. } else { 0. });
        let field = Field::new(&Relief::new(site).unwrap(), &[], &[]);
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
        assert!(hills.raises(&geo, &quad(40.)) && !hills.raises(&geo, &quad(-90.)));
        // Off again, it sinks and is gone.
        hills.replace(next, Field::default());
        assert!(!hills.flat() && hills.at([40., 0.]) > 4.9);
        while hills.ease(Some(0.1)) {}
        assert!(hills.flat() && hills.at([40., 0.]) == 0.);
    }
}
