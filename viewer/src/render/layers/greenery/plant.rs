//! What grows in one chunk (a z18 tile, about 100 m) of a building tile.
//! Depends on the map and photo alone, never on the car, so a tree stays
//! where it is. Positions are east/north metres from the z14 tile's centre.
use super::crowns::Canopy;
use super::needles::{self, grows, stand};
use crate::analysis::geometry::foot;
use crate::analysis::open_road::{agreed, ENOUGH};
use crate::analysis::route::local_position;
use crate::render::layers::buildings_mesh::{winds, Plan};
use crate::scenery::details::{Class, Details, Fence};
use crate::scenery::mvt::ground::{Areas, Patch, Surface};
use crate::scenery::region::Item;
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

/// What became of something planted (grove.rs). Once cleared it never
/// comes back. While the scans are still voting it can recover.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Root {
    pub fate: Fate,
    /// Scans that saw open road here, less those that did not.
    pub votes: u8,
    /// Run of scans with clear ground well beyond the trunk, held while
    /// a narrower view still agrees the trunk itself is on open ground.
    pub(super) preview: u8,
    /// Drawn now, 0..1, on the way to its fate.
    pub shown: f32,
}

impl Root {
    // A wide patch can start the fade while the usual votes arrive.
    // Distant scans alone never change the tree. A narrower view on the
    // approach holds an ongoing fade until a scan contradicts it.
    pub(super) fn observe(&mut self, near: Option<bool>, interior: bool) {
        if near.is_some_and(|open| agreed(&mut self.votes, open)) {
            self.fate = Fate::Cleared;
        }
        if interior {
            let cap = if near.is_some() { ENOUGH } else { ENOUGH / 2 };
            self.preview = (self.preview + 1).min(cap);
        } else if near != Some(true) || self.preview <= ENOUGH / 2 {
            self.preview = 0;
        }
    }

    pub fn grow(&mut self, step: f32) {
        let to = if self.fate == Fate::Stands {
            (f32::from(ENOUGH - self.preview) / f32::from(ENOUGH / 2)).min(1.)
        } else { 0. };
        self.shown += (to - self.shown).clamp(-step, step);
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
pub enum PieceKind { Border(Fence), Furniture(Item) }

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Piece {
    pub a: Vec2,
    pub b: Vec2,
    pub kind: PieceKind,
    /// Metres from the start of the line, so posts keep their spacing.
    pub along: f32,
    pub root: Root,
}

/// Distance from the fixture axis to a kerb, including the projecting
/// seat or stand and a margin for the road raster.
pub fn fixture_gap(kind: Item) -> f32 {
    match kind {
        Item::Bench => 0.48,
        Item::Rack => 0.64,
        _ => 0.24,
    }
}

/// The water mask includes a one-cell fringe on the bank. A railing
/// stands in that fringe (26 cm from the quay in Lugano). Check for a
/// dry bank on either side, outside the mask's 3x3 cells at 0.75 m.
pub fn on_water(kind: Item, [a, b]: [Vec2; 2], wet: impl Fn(Vec2) -> bool) -> bool {
    if kind == Item::Rack && (wet(a) || wet(b)) { return true; }
    let mid = (a + b) * 0.5;
    if !wet(mid) { return false; }
    if kind != Item::Railing { return true; }
    let side = (b - a).normalize_or_zero().perp() * 1.6;
    wet(mid + side) && wet(mid - side)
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
        foot(p, self.a, self.b)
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
    let survey = site.details.iter().filter(|(tile, _)| *tile == site.plan.tile)
        .find_map(|(_, d)| Some((d.regional.as_ref()?.bounds.map(Vec2::from), &d.land)));
    let covered = |at: Vec2| survey.is_some_and(|([lo, hi], _)| at.cmpge(lo).all() && at.cmple(hi).all());
    // At a junction a trunk can clear both centrelines and still stand
    // on asphalt. Test the measured pavement, including holes for islands.
    let paved = |at: Vec2| survey.is_some_and(|(_, land)| {
        land.patches.iter().filter(|p| p.surface == Surface::Carriageway).any(|p| {
            land.rings[p.rings.clone()].iter().fold(false, |inside, ring| inside ^ winds(&land.points[ring.clone()], at.to_array()))
        })
    });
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
            if covered(at) && (details.regional.is_none() || paved(at)) { continue; }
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
    // The survey already includes both street trees and woodland. Avoid
    // running canopy detection or filling its gaps with imaginary gardens.
    if covered(ground.corner) && covered(ground.at([1.; 2])) {
        let pieces = pieces(site, &ground, &roads, &mut plants);
        return (plants, pieces);
    }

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
        if covered(at) { continue; }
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
            covered(ground.at(at)) || matches!(land[j][i], Cover::Garden | Cover::Yard | Cover::Paved | Cover::Bare)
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
            if covered(at) { continue; }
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
                    out.push(Piece { a, b, kind: PieceKind::Border(*kind), along: along + length * i as f32 / n, root: Root::default() });
                    let r = random((mid.x * 8.) as i32 as u32, (mid.y * 8.) as i32 as u32);
                    if *kind == Fence::Hedge && r[0] < 0.4 && plants.len() < PLANTS {
                        let (at, height) = (a.lerp(b, r[1]), 1.5 + 0.5 * r[2]);
                        plants.push(Plant { at, height, radius: 0.75 + 0.25 * r[3], species: Species::Bush, seed: r[3], rank: 0., seen: true, hidden: false, placed: false, root: Root::default() });
                    }
                }
            }
        }
    }
    // A survey already cleared these against the measured road. Check
    // the active map too, including tracks and both ends of each panel.
    for (tile, details) in site.details {
        let Some(region) = details.regional.as_ref().filter(|_| *tile == site.plan.tile) else { continue };
        for fixture in &region.furniture {
            let mid = Vec2::from(fixture.at);
            if !ground.holds(mid) { continue; }
            let half = Vec2::from(fixture.half);
            let (a, b) = (mid - half, mid + half);
            let margin = fixture_gap(fixture.kind) - 0.08;
            let blocked = |p: Vec2| roads.iter().any(|r| r.sidewalk > 1. && r.beyond(p) < margin)
                || site.plan.clearance(p.to_array(), margin) < margin;
            if blocked(mid) || fixture.kind != Item::Bollard && (blocked(a) || blocked(b)) { continue; }
            if out.len() == PIECES { return out; }
            out.push(Piece { a, b, kind: PieceKind::Furniture(fixture.kind), along: 0., root: Root::default() });
        }
    }
    out
}

#[cfg(test)]
pub mod tests;
