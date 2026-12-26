//! What grows in one chunk (a z18 tile, about 100 m) of a building tile.
//! Depends on the map and photo alone, never on the car, so a tree stays
//! where it is. Positions are east/north metres from the z14 tile's centre.
use super::crowns::Canopy;
use super::needles::{self, grows, stand};
use crate::analysis::route::local_position;
use crate::render::layers::buildings_mesh::Plan;
use crate::scenery::details::{Class, Details, Fence};
use crate::scenery::mvt::ground::{Areas, Patch, Surface};
use crate::scenery::TileId;
use glam::Vec2;
use std::rc::Rc;

/// Cells along a chunk: the z22 Mercator grid, 6.5 m at 47° north.
pub const CELLS: usize = 16;
pub const CHUNK_ZOOM: u8 = 18;
const PLANTS: usize = 512;
/// The share of garden cells with a plant.
const GARDEN: f32 = 0.5;
/// The same with a shrub, where the trees are known.
const SHRUBS: f32 = 0.3;
/// The same on land the map says nothing about.
const WILD: f32 = 0.18;
/// Unmapped land this close to a small house is its garden, metres.
const HOME: f32 = 18.;
const PIECES: usize = 768;
/// Longest straight piece of a hedge or fence: a driveway drops only one.
const PIECE: f32 = 6.;
/// A mapped barrier this near stands instead of an inferred median, metres.
const MEDIAN: f32 = 5.;
/// Bushes below this height fit under a deck, metres.
const CLEARANCE: f32 = 4.;
/// Nothing invented grows this near a mapped road, metres. Kerbs, driveways
/// and junction mouths are not on the map: on recorded drives one in seven
/// of the trees put closer stood on asphalt, and one in fifty beyond.
const VERGE: f32 = 3.4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Species {
    Broadleaf, Cypress, Conifer, Ornamental, Bush,
    /// At the edge of a wood or in a hedgerow: leaves down to the ground.
    Thicket,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plant {
    pub at: Vec2,
    pub height: f32,
    /// Of the crown, metres.
    pub radius: f32,
    pub species: Species,
    pub seed: f32,
    /// Woodland thins out with distance, highest first. 0 always stays.
    pub rank: f32,
    /// Seen, on the map or the photo, not filled in from land use.
    pub seen: bool,
    /// Behind other trees: a few leaves do.
    pub hidden: bool,
    /// Its trunk stands right here, however far the crown reaches over the
    /// road. Any other place is a guess and keeps clear of it.
    pub placed: bool,
    pub root: Root,
}

/// What became of something planted (grove.rs). It never comes back from
/// the road, and never changes at once.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Root {
    pub fate: Fate,
    /// Scans that saw open road here, less those that did not.
    pub votes: u8,
    /// Drawn now, 0..1, on the way to its fate.
    pub shown: f32,
}

impl Root {
    pub fn grow(&mut self, step: f32) {
        let to = if self.fate == Fate::Stands { step } else { -step };
        self.shown = (self.shown + to).clamp(0., 1.);
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Fate {
    #[default]
    Stands,
    /// It stood on the road.
    Cleared,
    /// A better map or the first photo has none here.
    Dropped,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Piece {
    pub a: Vec2,
    pub b: Vec2,
    pub kind: Fence,
    /// Metres from the start of the line, so posts keep their spacing.
    pub along: f32,
    pub root: Root,
}

/// Greenery in the aerial photo, one bit per cell. The first photo wins.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Photo {
    pub known: [u16; CELLS],
    pub green: [u16; CELLS],
    /// The quarter of each green cell the leaves are in, two bits each.
    pub quarter: [u32; CELLS],
}

pub struct Site<'a> {
    pub plan: &'a Plan,
    pub details: &'a [(TileId, Rc<Details>)],
    /// Heights of what really grows there, where they are known.
    pub canopy: Option<Canopy<'a>>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Cover { Unknown, Garden, Yard, Wood, Scrub, Grass, Paved, Bare }

fn cover(surface: Surface) -> Cover {
    match surface {
        Surface::Residential => Cover::Garden,
        Surface::Campus | Surface::Commercial | Surface::Industrial => Cover::Yard,
        Surface::Wood => Cover::Wood,
        Surface::Scrub | Surface::Railway => Cover::Scrub,
        Surface::Grass | Surface::Cemetery => Cover::Grass,
        Surface::Paving | Surface::Playground => Cover::Paved,
        _ => Cover::Bare,
    }
}

/// Four stable random numbers for a cell of the z22 grid.
pub(super) fn random(x: u32, y: u32) -> [f32; 4] {
    let mut h = x.wrapping_mul(0x9e37_79b1) ^ y.wrapping_mul(0x85eb_ca6b);
    [0; 4].map(|_: u8| {
        h = (h ^ (h >> 15)).wrapping_mul(0x7feb_352d);
        h ^= h >> 13;
        (h & 0xffff) as f32 / 65535.
    })
}

/// Position of a cell's tree across its chunk, 0..1 east and south.
pub fn jitter(chunk: TileId, i: usize, j: usize) -> [f32; 2] {
    let r = random((chunk.x << 4) + i as u32, (chunk.y << 4) + j as u32);
    [(i as f32 + 0.14 + 0.72 * r[0]) / CELLS as f32, (j as f32 + 0.14 + 0.72 * r[1]) / CELLS as f32]
}

/// Position in one quarter of a cell. Small crowns hide between cells'
/// single points, so the photo is asked four times.
pub fn spot(chunk: TileId, i: usize, j: usize, quarter: u32) -> [f32; 2] {
    let r = random(((chunk.x << 4) + i as u32) * 4 + quarter, (chunk.y << 4) + j as u32);
    let at = |cell: usize, half: u32, r: f32| (cell as f32 + 0.5 * half as f32 + 0.07 + 0.36 * r) / CELLS as f32;
    [at(i, quarter & 1, r[0]), at(j, quarter >> 1, r[1])]
}

struct Ground {
    /// North-west corner and size, metres (south is −y).
    corner: Vec2,
    size: Vec2,
}

impl Ground {
    fn new(chunk: TileId) -> Self {
        let tile = chunk.ancestor(14);
        let at = |u, v| {
            let (e, n) = local_position(tile.center(), chunk.lat_lon(u, v));
            Vec2::new(e as f32, n as f32)
        };
        let corner = at(0., 0.);
        Self { corner, size: (at(1., 1.) - corner).abs() }
    }

    fn at(&self, [u, v]: [f32; 2]) -> Vec2 {
        self.corner + Vec2::new(u, -v) * self.size
    }

    fn share(&self, p: Vec2) -> [f32; 2] {
        ((p - self.corner) * Vec2::new(1., -1.) / self.size).to_array()
    }

    fn holds(&self, p: Vec2) -> bool {
        let d = (p - self.corner) * Vec2::new(1., -1.);
        d.x >= 0. && d.y >= 0. && d.x < self.size.x && d.y < self.size.y
    }

    fn near(&self, low: Vec2, high: Vec2, reach: f32) -> bool {
        high.x > self.corner.x - reach && low.x < self.corner.x + self.size.x + reach
            && low.y < self.corner.y + reach && high.y > self.corner.y - self.size.y - reach
    }

    /// Even-odd fill at the cell centres, zones or what covers them.
    /// Later patches win. `what` skips those it has nothing for.
    fn paint<T: Copy>(&self, areas: &Areas, zones: bool, metres: impl Fn([f32; 2]) -> Vec2, what: impl Fn(&Patch) -> Option<T>, out: &mut [[T; CELLS]; CELLS]) {
        let step = self.size / CELLS as f32;
        let mut rows: [Vec<f32>; CELLS] = Default::default();
        for patch in areas.patches.iter().filter(|p| p.surface.zone().is_some() == zones) {
            let Some(own) = what(patch) else { continue };
            for ring in &areas.rings[patch.rings.clone()] {
                let points = &areas.points[ring.clone()];
                let Some(&last) = points.last() else { continue };
                let mut a = metres(last);
                for &p in points {
                    let b = metres(p);
                    // Most of the tile lies north or south of the chunk.
                    if a.y.min(b.y) >= self.corner.y || a.y.max(b.y) <= self.corner.y - self.size.y {
                        a = b;
                        continue;
                    }
                    let row = |y: f32| ((self.corner.y - y) / step.y + 0.5).floor().clamp(0., CELLS as f32) as usize;
                    for (j, cuts) in rows.iter_mut().enumerate().take(row(a.y.min(b.y))).skip(row(a.y.max(b.y))) {
                        let y = self.corner.y - (j as f32 + 0.5) * step.y;
                        cuts.push(a.x + (b.x - a.x) * (y - a.y) / (b.y - a.y));
                    }
                    a = b;
                }
            }
            for (cuts, cells) in rows.iter_mut().zip(out.iter_mut()) {
                cuts.sort_unstable_by(f32::total_cmp);
                for span in cuts.chunks_exact(2) {
                    let column = |x: f32| ((x - self.corner.x) / step.x + 0.5).floor().clamp(0., CELLS as f32) as usize;
                    cells[column(span[0])..column(span[1])].fill(own);
                }
                cuts.clear();
            }
        }
    }
}

/// Half the carriageway where the map gives no width.
fn half_width(class: Class) -> f32 {
    match class {
        Class::Footway => 1.0,
        Class::Cycleway => 1.3,
        Class::Track | Class::Service => 1.8,
        Class::Restricted => 2.5,
        Class::Living | Class::Residential | Class::Unclassified => 2.8,
        Class::Tertiary | Class::Secondary | Class::Primary => 3.8,
        Class::Trunk | Class::Motorway => 5.,
    }
}

struct Road { a: Vec2, b: Vec2, half: f32, sidewalk: f32, bridge: bool }

impl Road {
    fn nearest(&self, p: Vec2) -> Vec2 {
        let ab = self.b - self.a;
        self.a + ab * ((p - self.a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0., 1.)
    }

    fn beyond(&self, p: Vec2) -> f32 {
        p.distance(self.nearest(p)) - self.half
    }
}

/// So many buildings within so many metres of a chunk are a town.
const TOWN: (f32, usize) = (100., 8);

/// Trees this near a road are the edge of their wood, metres.
const EDGE: f32 = 14.;

/// The slimmest conifer, radius to height, and how far past its radius the
/// lowest boughs reach (canopy.wgsl).
const SLIM: f32 = 0.12;
const BOUGHS: f32 = 1.4;
/// Cells from inside a wood to the trees at its edge, 20 m.
const FRINGE: usize = 3;

/// Metres between the shrubs at the foot of a wood along a road, and how far
/// past the edge of the road the first and the last stand.
const SHRUB: f32 = 2.2;
const FOOT: [f32; 2] = [1.5, 3.2];

/// How far a trunk is moved off the road below its crown, metres. Photo and
/// map don't agree to the metre either.
const ASIDE: f32 = 3.;

/// The trunk of a crown seen at `at`, clear of the roads if there is room.
fn beside(roads: &[Road], at: Vec2) -> Option<Vec2> {
    let short = |r: &Road, p: Vec2| 0.5 + 0.6 * r.sidewalk - r.beyond(p);
    let Some(road) = roads.iter().max_by(|a, b| short(a, at).total_cmp(&short(b, at))) else { return Some(at) };
    let gap = short(road, at);
    if gap <= 0. { return Some(at); }
    let moved = at + (at - road.nearest(at)).normalize_or_zero() * (gap + 0.05);
    (gap < ASIDE && roads.iter().all(|r| short(r, moved) <= 0.)).then_some(moved)
}

/// The young growth where a wood comes down to a road. Light gets in there,
/// and from space the trees hide it.
fn undergrowth(ground: &Ground, roads: &[Road], leaves: &Canopy, open: impl Fn([f32; 2]) -> bool, plants: &mut Vec<Plant>) {
    let tall = |p: Vec2| leaves.top(ground.share(p)).is_some_and(|(height, _)| height > 5.);
    let first = plants.len();
    for road in roads.iter().filter(|r| r.sidewalk > 1. && !r.bridge) {
        let (long, along) = (road.a.distance(road.b), (road.b - road.a).normalize_or_zero());
        for i in 0..(2. * long / SHRUB) as u32 {
            if plants.len() == PLANTS { return; }
            let r = random((road.a.x * 4.) as i32 as u32 ^ i << 20, (road.a.y * 4.) as i32 as u32);
            // By turns on either side.
            let out = along.perp() * if i % 2 == 0 { 1. } else { -1. };
            let foot = road.a + along * ((i / 2) as f32 + r[0]) * SHRUB;
            let at = foot + out * (road.half + FOOT[0] + (FOOT[1] - FOOT[0]) * r[1]);
            // Trees here and behind: a row of them is no wood.
            if r[2] < 0.2 || !ground.holds(at) || open(ground.share(at)) || !tall(at + out * 2.) || !tall(at + out * 8.) { continue; }
            let (height, radius) = (0.9 + 1.5 * r[3], 0.8 + 0.5 * r[2]);
            // Two maps can both have the road.
            if roads.iter().any(|s| s.beyond(at) < 0.4 + 0.6 * radius) || plants[first..].iter().any(|p| p.at.distance(at) < 0.8) { continue; }
            plants.push(Plant { at, height, radius, species: Species::Bush, seed: r[0], rank: 0.1 + 0.5 * r[1], seen: true, hidden: false, placed: false, root: Root::default() });
        }
    }
}

fn roads(site: &Site, ground: &Ground) -> Vec<Road> {
    let near = |a: Vec2, b: Vec2, half: f32| ground.near(a.min(b), a.max(b), half + 8.);
    let mut out = vec![];
    let sources = site.details.iter().map(|(tile, d)| (*tile, &d.roads)).chain([(site.plan.tile, &site.plan.roads)]);
    for (tile, roads) in sources {
        let place = local(site.plan.tile, tile);
        let shift = place([0.; 2]);
        for road in roads {
            let half = if road.width > 0. { road.width * 0.5 } else { half_width(road.class) };
            let sidewalk = if matches!(road.class, Class::Footway | Class::Cycleway | Class::Track) { 0.3 } else { 1.8 };
            for w in road.line.windows(2) {
                if near(Vec2::from(w[0]) + shift, Vec2::from(w[1]) + shift, half) {
                    let [a, b] = [w[0], w[1]].map(place);
                    out.push(Road { a, b, half, sidewalk, bridge: road.structure });
                }
            }
        }
    }
    // Trains need as much room as cars.
    let tracks = site.plan.land.tracks().filter(|&(a, b, half)| near(a, b, half));
    out.extend(tracks.map(|(a, b, half)| Road { a, b, half, sidewalk: 1.8, bridge: false }));
    out
}

/// The radius of the widest conifer that keeps its low boughs off the roads,
/// also where one is drawn wider than its map says.
fn spread(roads: &[Road], at: Vec2) -> f32 {
    roads.iter().filter(|r| r.half > 1.4).map(|r| (r.beyond(at) + r.half.min(3.5) - 3.2) / BOUGHS).fold(f32::MAX, f32::min)
}

/// Whether a crown would grow into a deck, on the bridge or from below.
/// Drawn decks are up to a metre wider than the road on them.
fn under_deck(roads: &[Road], at: Vec2, height: f32, radius: f32) -> bool {
    height > CLEARANCE && roads.iter().any(|r| r.bridge && r.beyond(at) < radius + 1.5)
}

/// Metres from `from`'s centre to metres from `tile`'s.
fn local(tile: TileId, from: TileId) -> impl Fn([f32; 2]) -> Vec2 + Copy {
    let (to, from) = (tile.center(), from.center());
    let (east, north) = local_position(to, from);
    let scale = to.0.cos() / from.0.cos();
    move |p| Vec2::new((east + f64::from(p[0]) * scale) as f32, (north + f64::from(p[1])) as f32)
}

/// Kind and size. `wood` stands closer and taller than a garden.
fn shape(species: Species, r: f32, wood: bool) -> (f32, f32) {
    let (low, high, slim) = match species {
        Species::Broadleaf if wood => (8.5, 14., 0.29),
        Species::Broadleaf => (7., 14., 0.33),
        Species::Cypress => (8., 13.5, 0.095),
        Species::Conifer => (9.5, 17., 0.2),
        Species::Ornamental => (3.6, 5.4, 0.33),
        Species::Bush => (1.1, 2.3, 0.62),
        Species::Thicket => (6., 14., 0.33),
    };
    let height = low + (high - low) * r;
    (height, height * slim * (0.88 + 0.24 * (r * 7.).fract()))
}

/// How far traffic lets a crown reach over the kerb, metres, and the least
/// one that is left.
const OVER: f32 = 1.2;
const LEAST: f32 = 1.5;
const BRUSH: f32 = 0.2;
/// Kerbs are known this far.
const KERB: f32 = 3.5;

impl Plant {
    /// Prunes a tree that stands `past` metres behind the kerb.
    pub fn prune(&mut self, past: f32) {
        // Leaves down to the ground leave the lane free at any height.
        let over = if self.species == Species::Thicket { BRUSH } else { OVER };
        if past < KERB + OVER - over && self.height > CLEARANCE { self.radius = self.radius.min((past + over).max(LEAST)); }
        // A narrow wall of leaves is young growth, not a column.
        if self.species == Species::Thicket { self.height = self.height.min(6. * self.radius + 1.); }
    }
}

/// A street tree with its trunk measured `apart` metres from the next. They
/// are cut alike, and clear of each other.
pub fn street_tree([east, north]: [f64; 2], apart: f64) -> Plant {
    let r = random((east * 2.) as i32 as u32, (north * 2.) as i32 as u32);
    let height = 8. + 1.5 * r[0];
    let radius = (height * 0.3).min(0.46 * apart as f32);
    // One kind for the whole row: planes have the lowest seeds (canopy.wgsl).
    Plant { at: Vec2::ZERO, height, radius, species: Species::Broadleaf, seed: r[1] * 0.3, rank: 0., seen: true, hidden: false, placed: true, root: Root::default() }
}

pub fn plant(chunk: TileId, site: &Site, photo: &Photo) -> (Vec<Plant>, Vec<Piece>) {
    let ground = Ground::new(chunk);
    let roads = roads(site, &ground);
    // Cypresses line gardens south of the Alps.
    let south = chunk.center().0 < 46.55_f64.to_radians();
    let walls = |p: Vec2, reach: f32| site.plan.clearance(p.to_array(), reach);
    // Most gardens are not mapped as anything.
    let home = |p: Vec2| {
        let mut near = false;
        site.plan.near(p.to_array(), HOME, |id| {
            if near { return; }
            let part = &site.plan.parts[id as usize];
            let size = (Vec2::from(part.max) - Vec2::from(part.min)).element_product();
            near = (60. ..450.).contains(&size) && site.plan.distance(id, p.to_array()) < HOME;
        });
        near
    };
    let mut plants: Vec<Plant> = vec![];
    // Mapped trees keep their position, often on the pavement itself.
    for (tile, details) in site.details {
        let place = local(site.plan.tile, *tile);
        let shift = place([0.; 2]);
        for tree in &details.trees {
            let p = Vec2::from(tree.at) + shift;
            if plants.len() == PLANTS || !ground.near(p, p, 3.) { continue; }
            let at = place(tree.at);
            if !ground.holds(at) || walls(at, 0.7) < 0.7 || roads.iter().any(|r| r.sidewalk > 1. && r.beyond(at) < 0.4) { continue; }
            let r = random((tree.at[0] * 10.) as i32 as u32, (tree.at[1] * 10.) as i32 as u32);
            let species = if tree.conifer {
                if south && r[0] < 0.5 { Species::Cypress } else { Species::Conifer }
            } else if r[0] < 0.22 && tree.height == 0. { Species::Ornamental } else { Species::Broadleaf };
            let (mut height, mut radius) = shape(species, r[1], false);
            if tree.height > 1. {
                radius *= (tree.height / height).clamp(0.4, 1.8);
                height = tree.height.min(32.);
            } else if let Some((top, open)) = site.canopy.and_then(|c| c.top(ground.share(at))) {
                height = top.max(3.5);
                radius = open.clamp(0.16 * height, 0.36 * height + 0.6);
            }
            // Street trees are pruned clear of the facade.
            radius = radius.min(walls(at, 6.).max(1.2) * 0.9);
            if under_deck(&roads, at, height, radius) { continue; }
            plants.push(Plant { at, height, radius, species, seed: r[2], rank: 0., seen: true, hidden: false, placed: true, root: Root::default() });
        }
    }
    let mapped = plants.len();

    let mut land = [[Cover::Unknown; CELLS]; CELLS];
    let region = needles::share(chunk.center());
    let mut bounds = [[[0., 1.]; CELLS]; CELLS];
    let kind = |p: &Patch| Some(cover(p.surface));
    for zones in [true, false] {
        ground.paint(&site.plan.land, zones, Vec2::from, kind, &mut land);
        for (tile, details) in site.details {
            let shift = local(site.plan.tile, *tile)([0.; 2]);
            ground.paint(&details.land, zones, |p| shift + Vec2::from(p), kind, &mut land);
            ground.paint(&details.land, zones, |p| shift + Vec2::from(p), |p| p.needles, &mut bounds);
        }
    }

    let share = bounds.map(|row| row.map(|[least, most]| region.clamp(least, most)));

    // Nothing at all where the map has a wood is a gap in the data.
    let canopy = site.canopy.filter(|c| !(land.iter().flatten().any(|c| *c == Cover::Wood) && c.is_bare()));
    // In town a row is an avenue and no hedgerow.
    let town = canopy.is_some() && {
        let mut near = vec![];
        site.plan.near(ground.at([0.5; 2]).to_array(), TOWN.0, |id| if !near.contains(&id) { near.push(id); });
        near.len() >= TOWN.1
    };
    let crowns = canopy.as_ref().map(Canopy::crowns).unwrap_or_default();
    let cell = |at: [f32; 2]| at.map(|v| ((v * CELLS as f32) as usize).min(CELLS - 1));
    // Many a wood is mapped without the trees along its road, or not at all.
    let mut woods = [[false; CELLS]; CELLS];
    for crown in crowns.iter().filter(|c| c.inner) {
        let [i, j] = cell(crown.at);
        woods[j][i] = true;
    }
    let by_wood = |i: usize, j: usize| woods[j.saturating_sub(FRINGE)..(j + FRINGE + 1).min(CELLS)].iter()
        .any(|row| row[i.saturating_sub(FRINGE)..(i + FRINGE + 1).min(CELLS)].contains(&true));
    for crown in crowns {
        if plants.len() == PLANTS { break; }
        let [i, j] = cell(crown.at);
        let Some(at) = beside(&roads, ground.at(crown.at)) else { continue };
        let house = walls(at, 32.);
        let radius = crown.radius.min(house * 0.95);
        if radius < 0.8 || under_deck(&roads, at, crown.height, radius) || plants[..mapped].iter().any(|p| p.at.distance(at) < 0.6 * (p.radius + radius)) { continue; }
        let r = random((chunk.x << 4) + i as u32 + 0x5bd1, (chunk.y << 4) + j as u32);
        let stand = stand([(chunk.x << 4) + i as u32, (chunk.y << 4) + j as u32]);
        // From the road the wood's edge shows, though crowns meet above it.
        let inner = crown.inner && roads.iter().all(|r| r.sidewalk < 1. || r.beyond(at) > EDGE);
        let tended = town && land[j][i] != Cover::Wood || crown.dense < 0.6 && house < HOME || matches!(land[j][i], Cover::Garden | Cover::Yard | Cover::Paved | Cover::Grass);
        let clear = spread(&roads, at);
        // Hedgerows and young growth have leaves.
        let woodland = !tended && crown.height > 6. && by_wood(i, j);
        let species = if crown.height < 3.5 { Species::Bush }
            else if crown.dense < 0.15 && crown.height > 5. * crown.radius { if south { Species::Cypress } else { Species::Conifer } }
            else if woodland && clear > SLIM * crown.height && grows(share[j][i], stand, r[1]) { Species::Conifer }
            else if !tended && !inner && crown.dense > 0.25 { Species::Thicket }
            else if tended && stand + r[1] * 0.4 > 1.05 { Species::Conifer }
            else if crown.height < 5.5 { Species::Ornamental }
            else { Species::Broadleaf };
        // From above, slender ones look as wide as their gaps.
        let radius = if species == Species::Conifer { radius.min(2. * SLIM * crown.height).min(clear.max(SLIM * crown.height)) } else { radius };
        // Whole metres would stand in steps.
        let height = crown.height + 1.2 * (r[2] - 0.4);
        // Woodland shows its edge. What stands behind goes first.
        let rank = if inner { 0.35 + 0.65 * r[3] } else if crown.dense > 0.4 { 0.01 + 0.38 * r[3] } else { 0. };
        // Limes and maples in a wood, neither planes nor birches (canopy.wgsl).
        let seed = if crown.dense > 0.6 { 0.32 + 0.54 * r[3] } else { stand * 0.4 + r[3] * 0.6 };
        plants.push(Plant { at, height, radius, species, seed, rank, seen: true, hidden: inner, placed: true, root: Root::default() });
    }
    if let Some(leaves) = canopy.as_ref().filter(|_| !town) {
        let open = |at: [f32; 2]| {
            let [i, j] = cell(at);
            matches!(land[j][i], Cover::Garden | Cover::Yard | Cover::Paved | Cover::Bare)
        };
        undergrowth(&ground, &roads, leaves, open, &mut plants);
    }
    // Too low for the photo from space.
    let low = canopy.is_some();
    for j in 0..CELLS {
        for i in 0..CELLS {
            if plants.len() == PLANTS { break; }
            let green = !low && photo.green[j] & (1 << i) != 0;
            let r = random((chunk.x << 4) + i as u32 + 0x5bd1, (chunk.y << 4) + j as u32);
            let (wood, often) = match land[j][i] {
                Cover::Wood if low => continue,
                Cover::Wood => (true, 0.94),
                Cover::Bare => continue,
                Cover::Garden if low => (false, SHRUBS),
                Cover::Scrub if low => (false, SHRUBS),
                Cover::Unknown if low && r[0] < SHRUBS && home(ground.at(jitter(chunk, i, j))) => (false, SHRUBS),
                _ if low => continue,
                _ if green => (false, 0.95),
                Cover::Paved => continue,
                Cover::Scrub => (false, 0.45),
                Cover::Grass => (false, 0.08),
                Cover::Garden => (false, GARDEN),
                Cover::Unknown if (WILD..GARDEN).contains(&r[0]) && home(ground.at(jitter(chunk, i, j))) => (false, GARDEN),
                Cover::Yard => (false, 0.07),
                Cover::Unknown => (false, WILD),
            };
            if r[0] > often { continue; }
            let at = ground.at(if green && !wood { spot(chunk, i, j, photo.quarter[j] >> (2 * i) & 3) } else { jitter(chunk, i, j) });
            let house = walls(at, 32.);
            // Open country between villages stays open.
            if !wood && !green && land[j][i] == Cover::Unknown && house >= 32. { continue; }
            let inside = |di: isize, dj: isize| {
                let (x, y) = (i.wrapping_add_signed(di), j.wrapping_add_signed(dj));
                land.get(y).and_then(|l| l.get(x)).is_none_or(|&c| c == Cover::Wood)
            };
            let edge = wood && !(inside(-1, 0) && inside(1, 0) && inside(0, -1) && inside(0, 1));
            let stand = stand([(chunk.x << 4) + i as u32, (chunk.y << 4) + j as u32]);
            let k = r[1];
            let mut species = if low { Species::Bush } else if wood {
                if edge && k < 0.3 { Species::Bush } else if grows(share[j][i], stand, r[1]) { Species::Conifer } else { Species::Broadleaf }
            } else if k < 0.2 || land[j][i] == Cover::Scrub && k < 0.9 { Species::Bush }
                else if k < 0.52 { Species::Ornamental }
                else if south && k < 0.66 { Species::Cypress }
                else if k > 0.93 { Species::Conifer }
                else { Species::Broadleaf };
            let (mut height, mut radius) = shape(species, r[2], wood);
            if wood && species == Species::Conifer {
                let clear = spread(&roads, at);
                if clear < SLIM * height { species = Species::Broadleaf; (height, radius) = shape(species, r[2], wood); }
                else { radius = radius.min(clear); }
            }
            if house < radius * 0.75 + 0.9 || under_deck(&roads, at, height, radius)
                // A tree in the photo may well stand on the sidewalk.
                || roads.iter().any(|s| {
                    let verge = if green { s.sidewalk * 0.6 } else if wood || s.sidewalk < 1. { s.sidewalk } else { VERGE };
                    s.beyond(at) < verge + radius * 0.4
                })
                || plants[..mapped].iter().any(|p| p.at.distance(at) < p.radius + radius) { continue; }
            let rank = if wood { r[3].max(0.01) } else { 0. };
            plants.push(Plant { at, height, radius, species, seed: stand * 0.4 + r[3] * 0.6, rank, seen: green, hidden: false, placed: false, root: Root::default() });
        }
    }
    let pieces = pieces(site, &ground, &roads, &mut plants);
    (plants, pieces)
}

fn pieces(site: &Site, ground: &Ground, roads: &[Road], plants: &mut Vec<Plant>) -> Vec<Piece> {
    let mut out = vec![];
    // What the map has there is no guess.
    let mapped = |p: Vec2| site.details.iter().any(|(tile, details)| {
        let place = local(site.plan.tile, *tile);
        details.barriers.iter().filter(|b| b.0 != Fence::Median).flat_map(|b| b.1.windows(2))
            .any(|w| Road { a: place(w[0]), b: place(w[1]), half: MEDIAN, sidewalk: 0., bridge: false }.beyond(p) < 0.)
    });
    for (tile, details) in site.details {
        let place = local(site.plan.tile, *tile);
        let shift = place([0.; 2]);
        for (kind, line) in &details.barriers {
            let mut start = 0.;
            for w in line.windows(2) {
                let length = Vec2::from(w[0]).distance(Vec2::from(w[1]));
                let along = start;
                start += length;
                let [low, high] = [Vec2::from(w[0]) + shift, Vec2::from(w[1]) + shift];
                if !(0.2..2000.).contains(&length) || !ground.near(low.min(high), low.max(high), 3.) { continue; }
                let [a, b] = [w[0], w[1]].map(place);
                let n = (length / PIECE).ceil();
                for i in 0..n as usize {
                    let [a, b] = [i as f32, i as f32 + 1.].map(|k| a.lerp(b, k / n));
                    let mid = (a + b) * 0.5;
                    // A rail stands at the edge of an approximate width.
                    let gap = match kind { Fence::Median => -2., Fence::GuardRail => -1.5, _ => 0.3 };
                    if !ground.holds(mid) || roads.iter().any(|r| r.beyond(mid) < gap) { continue; }
                    if *kind == Fence::Median && mapped(mid) { continue; }
                    if out.len() == PIECES { return out; }
                    out.push(Piece { a, b, kind: *kind, along: along + length * i as f32 / n, root: Root::default() });
                    let r = random((mid.x * 8.) as i32 as u32, (mid.y * 8.) as i32 as u32);
                    if *kind == Fence::Hedge && r[0] < 0.4 && plants.len() < PLANTS {
                        let (at, height) = (a.lerp(b, r[1]), 1.5 + 0.5 * r[2]);
                        plants.push(Plant { at, height, radius: 0.75 + 0.25 * r[3], species: Species::Bush, seed: r[3], rank: 0., seen: true, hidden: false, placed: false, root: Root::default() });
                    }
                }
            }
        }
    }
    out
}

#[cfg(test)]
pub mod tests {
    use super::*;

    #[test]
    fn traffic_prunes_a_crown_near_the_kerb() {
        let pruned = |past| { let mut tree = street_tree([10., 20.], 8.); tree.prune(past); tree.radius };
        let free = street_tree([10., 20.], 8.).radius;
        assert!((pruned(0.6) - 1.8).abs() < 1e-5 && pruned(-1.) == LEAST && pruned(3.) == free);
        let mut thicket = Plant { species: Species::Thicket, radius: 5., ..street_tree([10., 20.], 8.) };
        thicket.prune(4.);
        assert!((thicket.radius - 4.2).abs() < 1e-5);
        thicket.height = 25.;
        thicket.prune(0.5);
        assert!(thicket.radius == LEAST && thicket.height == 10.);
        // Neighbours don't touch.
        assert!(street_tree([10., 20.], 5.).radius < 2.5);
    }

    use crate::render::layers::street_map::network::tests::road;
    use crate::scenery::details::Tree;
    use crate::scenery::mvt::{Buildings, Footprint};

    pub const TILE: TileId = TileId { z: 14, x: 8533, y: 5761 };
    /// The chunk whose north-west corner is the tile's centre.
    pub const CHUNK: TileId = TileId { z: 18, x: 8533 * 16 + 8, y: 5761 * 16 + 8 };

    /// Woodland west of x = 60 with a road through it, bare to the east.
    pub fn wood() -> Plan {
        let mut plan = Plan::new(TILE, &Buildings::default());
        plan.land = Areas {
            points: vec![[-300., -300.], [60., -300.], [60., 300.], [-300., 300.]],
            rings: std::iter::once(0..4).collect(),
            patches: vec![Patch::new(0..1, Surface::Wood)],
            ..Default::default()
        };
        plan.roads = vec![road(Class::Residential, false, &[[-200., -50.], [200., -50.]])];
        plan
    }

    #[test]
    fn woodland_is_dense_stable_and_off_the_road() {
        let plan = wood();
        let site = Site { plan: &plan, details: &[], canopy: None };
        let (plants, _) = plant(CHUNK, &site, &Photo::default());
        assert_eq!(plants, plant(CHUNK, &site, &Photo::default()).0);
        assert!((90..160).contains(&plants.len()), "{}", plants.len());
        assert!(plants.iter().all(|p| p.at.x < 64. && (p.at.y + 50.).abs() > 4.8 && p.at.x >= 0.));
        // The photo adds trees beyond the mapped wood without moving any.
        let photo = Photo { known: [u16::MAX; CELLS], green: [u16::MAX; CELLS], ..Default::default() };
        let (more, _) = plant(CHUNK, &site, &photo);
        assert!(more.len() > plants.len() + 20);
        assert!(plants.iter().all(|p| more.iter().any(|q| q.at == p.at)));
    }

    #[test]
    fn invented_garden_trees_keep_off_the_verge() {
        let mut plan = wood();
        plan.land.patches[0].surface = Surface::Residential;
        plan.roads = vec![road(Class::Residential, false, &[[-200., -50.], [200., -50.]]), road(Class::Footway, false, &[[30., -200.], [30., 200.]])];
        let photo = Photo { known: [u16::MAX; CELLS], green: [u16::MAX; CELLS], quarter: [u32::MAX; CELLS] };
        let edge = |photo: &Photo| plant(CHUNK, &Site { plan: &plan, details: &[], canopy: None }, photo).0.iter().map(|p| (p.at.y + 50.).abs() - 2.8).fold(f32::MAX, f32::min);
        assert!((VERGE..8.).contains(&edge(&Photo::default())));
        // One in the photo is really there.
        assert!(edge(&photo) < VERGE);
    }

    #[test]
    fn bushes_grow_on_railway_land_clear_of_the_trains() {
        let mut plan = wood();
        plan.roads.clear();
        plan.land.patches[0].surface = Surface::Railway;
        plan.land.track(vec![[-300., -50.], [300., -50.]], 1.435, true, 1.);
        let (plants, _) = plant(CHUNK, &Site { plan: &plan, details: &[], canopy: None }, &Photo::default());
        assert!((20..80).contains(&plants.len()), "{}", plants.len());
        assert!(plants.iter().filter(|p| p.species == Species::Bush).count() * 5 > plants.len() * 4);
        assert!(plants.iter().all(|p| (p.at.y + 50.).abs() - 0.4 * p.radius > 5.));
    }

    /// Trees over 3 m stand in 22–47% of real garden cells
    /// (docs/scenery.md). Stay below that: ours can hide the road.
    #[test]
    fn gardens_are_leafy_but_not_a_wood() {
        let mut plan = wood();
        plan.land.patches[0].surface = Surface::Residential;
        plan.land.points = vec![[-300., -300.], [300., -300.], [300., 300.], [-300., 300.]];
        let (plants, _) = plant(CHUNK, &Site { plan: &plan, details: &[], canopy: None }, &Photo::default());
        let crowns: f32 = plants.iter().filter(|p| p.height > 3.).map(|p| std::f32::consts::PI * p.radius * p.radius).sum();
        let share = f64::from(crowns) / CHUNK.width_m().powi(2);
        assert!((0.12..0.3).contains(&share), "{share}");
    }

    #[test]
    fn unmapped_land_around_a_house_is_its_garden() {
        // Plants per square metre within 12 m of a building `size` metres wide.
        let trees = |size: f32| {
            let s = size * 0.5;
            let at = |e: f32, n: f32| [0.5 + e / TILE.width_m() as f32, 0.5 - n / TILE.width_m() as f32];
            let plan = Plan::new(TILE, &Buildings {
                points: vec![at(50. - s, -50. + s), at(50. + s, -50. + s), at(50. + s, -50. - s), at(50. - s, -50. - s)],
                rings: std::iter::once(0..4).collect(),
                footprints: vec![Footprint { rings: 0..1, height: 8., min_height: 0., colour: None, design: Default::default() }],
                ..Default::default()
            });
            let (plants, _) = plant(CHUNK, &Site { plan: &plan, details: &[], canopy: None }, &Photo::default());
            plants.iter().filter(|p| (s + 1.5..s + 12.).contains(&(p.at - Vec2::new(50., -50.)).abs().max_element())).count() as f32 / ((size + 24.).powi(2) - (size + 3.).powi(2))
        };
        assert!(trees(11.) > 1.6 * trees(40.), "{} {}", trees(11.), trees(40.));
    }

    #[test]
    fn no_crown_grows_into_a_deck_but_bushes_fit_below() {
        let mut plan = wood();
        let deck = |structure| crate::scenery::details::Road { structure, ..road(Class::Motorway, true, &[[-200., -30.], [200., -60.]]) };
        plan.roads = vec![deck(true)];
        let tree = |x, y| Tree { at: [x, y], height: 12., conifer: false };
        let details = [(TILE, Rc::new(Details { trees: vec![tree(20., -38.), tree(20., -80.)], ..Default::default() }))];
        let (plants, _) = plant(CHUNK, &Site { plan: &plan, details: &details, canopy: None }, &Photo::default());
        let gap = |p: &Plant| (p.at - Vec2::new(0., -45.)).perp_dot(Vec2::new(400., -30.).normalize()).abs() - 5.;
        assert!(plants.iter().filter(|p| p.height > CLEARANCE).all(|p| gap(p) > p.radius + 1.));
        assert_eq!(plants.iter().filter(|p| p.height == 12.).count(), 1);
        assert!(plants.len() > 40);
    }

    #[test]
    fn mapped_trees_and_hedges_stand_where_they_are() {
        let mut plan = wood();
        plan.land = Areas::default();
        let tree = |x, y| Tree { at: [x, y], height: 12., conifer: false };
        let details = Details {
            trees: vec![tree(20., -20.), tree(30., -50.), tree(-20., -20.)],
            barriers: vec![(Fence::Hedge, vec![[10., -30.], [10., -80.]])],
            ..Default::default()
        };
        let details = [(TILE, Rc::new(details))];
        let (plants, pieces) = plant(CHUNK, &Site { plan: &plan, details: &details, canopy: None }, &Photo::default());
        // One is on the road and one in the next chunk.
        let trees: Vec<_> = plants.iter().filter(|p| p.species != Species::Bush).collect();
        assert_eq!(trees.len(), 1);
        assert!(trees[0].at.distance(Vec2::new(20., -20.)) < 0.01 && trees[0].height == 12.);
        assert!((6..9).contains(&pieces.len()), "the road cuts the hedge");
        assert!(pieces.iter().all(|p| ((p.a.y + p.b.y) * 0.5 + 50.).abs() > 3.));
    }

    #[test]
    fn known_trees_replace_invented_ones_and_keep_off_the_road() {
        use super::super::crowns::tests::tile;
        let plan = wood();
        // The map has a wood in the west with a road 50 m south of the
        // corner. In truth a hedgerow lines the road and one tree stands in
        // the open east of the wood.
        let metres = tile(|x, y| if (45. ..51.).contains(&y) { 9. } else { (20. - 4. * (x - 80.).hypot(y - 20.)).max(0.) });
        let canopy = |metres: &[u8]| plant(CHUNK, &Site { plan: &plan, details: &[], canopy: Some(Canopy::new(CHUNK, CHUNK.ancestor(16), metres)) }, &Photo::default()).0;
        let plants = canopy(&metres);
        assert!(plants.iter().any(|p| p.at.distance(Vec2::new(80., -20.)) < 2. && p.height > 15.), "{plants:?}");
        let row: Vec<_> = plants.iter().filter(|p| p.at.y < -40.).collect();
        assert_eq!(row.len() + 1, plants.len());
        assert!(row.len() > 10 && row.iter().all(|p| p.species == Species::Thicket && (p.at.y + 50.).abs() > 2.8 + 1.5));
        // No heights at all: the map's wood stays.
        assert!(canopy(&vec![0; 512 * 512]).len() > 90);
    }

    #[test]
    fn the_map_tells_firs_from_beeches_and_no_bough_hangs_over_the_road() {
        use super::super::crowns::tests::tile;
        let plan = wood();
        let conifers = |needles: f32, canopy: Option<Canopy>| {
            let mut land = wood().land;
            land.patches[0].needles = Some([needles; 2]);
            let details = [(TILE, Rc::new(Details { land, ..Default::default() }))];
            let mut plants = plant(CHUNK, &Site { plan: &plan, details: &details, canopy }, &Photo::default()).0;
            // The wood ends 60 m to the east.
            plants.retain(|p| p.at.x < 55.);
            let all = plants.iter().filter(|p| p.species != Species::Bush).count();
            (plants.into_iter().filter(|p| p.species == Species::Conifer).collect::<Vec<_>>(), all)
        };
        let metres = tile(|_, y| if (45. ..55.).contains(&y) { 0. } else { 22. });
        for heights in [None, Some(&metres)] {
            let canopy = || heights.map(|m| Canopy::new(CHUNK, CHUNK.ancestor(16), m));
            let (firs, all) = conifers(0.95, canopy());
            assert!(firs.len() * 10 > all * 6, "{} of {all}", firs.len());
            assert!(conifers(0., canopy()).0.is_empty());
            assert!(firs.iter().all(|p| (p.at.y + 50.).abs() - BOUGHS * p.radius > 3.1), "{firs:?}");
        }
    }
}
