//! The chunks of vegetation around the car: planted a few per frame,
//! nearest first, then placed in the scene by the map's registration.
use super::crowns::Canopy;
use super::plant::{plant, spot, street_tree, Fate, Photo, Piece, PieceKind, Plant, Root, Site, CELLS, CHUNK_ZOOM};
use crate::analysis::geo::GeoFrame;
use crate::analysis::open_road::{OpenRoad, TRUSTED};
use crate::analysis::pose::PoseSample;
use crate::analysis::route::local_position;
use crate::log::Log;
use crate::render::layers::aerial::{distance, frontage::{over_parking, PullIn}};
use crate::render::layers::env_mesh::to_world;
use crate::render::layers::barriers::Built;
use crate::render::layers::buildings_mesh::Plan;
use crate::render::layers::{laid::{course::Seen, trunks::Trunk}, street_map::StreetMap};
use crate::scenery::{canopy::Leaves, details::{Details, Fence, Nearby}, snap::photo::Luma, tile, TileId};
use crate::scenery::region::Item;
use glam::{Mat4, Vec2, Vec3};
use std::rc::Rc;

pub const REACH: f32 = 250.;
/// Close vegetation over the satellite photo in the full-detail AP pane.
pub const PHOTO_REACH: f32 = 95.;
const CHUNKS: usize = 64;
/// While playing, a chunk is checked against the road every so many frames.
const SHARES: usize = 4;
/// Planting takes about half a millisecond a chunk.
const PER_FRAME: usize = 2;
/// A mapped barrier this near the edge of our own bridge is its railing.
const RAILING: f32 = 3.;
/// A recorded rail replaces mapped barriers this near. The map often puts
/// one rail a few metres off.
const SAME: [f32; 2] = [2.5, 5.];
/// A median often stands on the paving of two carriageways that touch. This far
/// inside it is on a lane that the car saw or drove, metres.
const PAVED: f32 = -2.6;
/// Metres within which a recorded rail counts.
const RAILS: f32 = 150.;
/// Half the width the car itself sweeps, and its ends about the rear axle.
const SWEPT: f32 = 1.2;
const LENGTH: [f32; 2] = [-3.9, 1.2];
/// Half a trunk, and the room between it and the kerb.
const TRUNK: f32 = 0.3;
/// Mapped trees this near a measured one are the same.
const TWICE: f32 = 3.5;
/// Seconds to grow in or go.
const EASE: f64 = 0.7;
/// Sample a wider margin of clear ground just outside the trusted range.
/// At 10 m/s this gives the fade another half second.
const APPROACH: f32 = TRUSTED + 5.;

struct Chunk {
    id: TileId,
    /// Its middle (lat, lon).
    centre: (f64, f64),
    plants: Vec<Plant>,
    pieces: Vec<Piece>,
    photo: Photo,
    /// Planted from the heights of real trees.
    known: bool,
    stale: bool,
    /// Checked against the road at least once.
    checked: bool,
}

/// What the grove is checked against.
pub struct Look<'a> {
    pub log: &'a Log,
    pub pose: &'a PoseSample,
    pub time: f64,
    /// Time stands still: show the result, not the way there.
    pub paused: bool,
    /// Only while the map draws them.
    pub streets: Option<&'a StreetMap>,
    /// A recording's own pavement. It holds still and reaches far ahead,
    /// so what it covers goes while it is small.
    pub laid: Option<Seen<'a>>,
    /// Rows of trees the car measured along it, and the buildings there.
    pub trunks: &'a [Trunk],
    pub built: &'a Built,
    pub rails: &'a [Vec2],
    /// Whether one of our own bridges lies within a reach. They have railings,
    /// and nothing grows through them.
    pub spanned: &'a dyn Fn(Vec2, f32) -> bool,
    /// Metres past the lanes the car has seen, which the ground layer paves
    /// even where the map has no road. They err, and for a moment reach over
    /// a verge, so they vote like scans and only against what was made up.
    pub lanes: &'a dyn Fn(Vec2) -> Option<f32>,
}

#[derive(Default)]
pub struct Grove {
    chunks: Vec<Chunk>,
    /// Trees the car measured, east and north in the pose plane. They stay
    /// once the road there is no longer laid.
    measured: Vec<([f64; 2], Plant)>,
    /// The details the chunks were planted from.
    details: Vec<(TileId, Rc<Details>)>,
    /// The [`Nearby::loaded`] of these.
    loaded: u64,
    photo_only: bool,
    /// A photo changed a chunk since the last [`Self::tend`]. It can arrive
    /// long after the map, while the replay is paused.
    pub news: bool,
    /// How much of the vegetation shows, 0..1, by the map's registration.
    pub presence: f32,
    pub pull_in: PullIn,
    open: OpenRoad,
    /// Something new near the car missed the last scans.
    recount: bool,
    #[cfg(any(target_arch = "wasm32", feature = "native"))]
    pub banks: Vec<crate::render::layers::barriers::verge::Bank>,
    time: f64,
    /// The share of the chunks checked in this frame.
    share: usize,
}

fn from_world(pose: &PoseSample, at: [f64; 2]) -> Vec2 {
    pose.to_scene(at).map(|v| v as f32).into()
}

/// Where the building tiles of the chunks lie in the scene.
struct Models(Vec<(TileId, Mat4)>);

impl Models {
    fn of(chunks: &[Chunk], geo: &GeoFrame) -> Self {
        let mut models: Vec<(TileId, Mat4)> = vec![];
        for tile in chunks.iter().map(|c| c.id.ancestor(14)) {
            if !models.iter().any(|m| m.0 == tile) { models.push((tile, geo.enu_to_scene(tile.center()))); }
        }
        Self(models)
    }

    fn at(&self, chunk: TileId) -> Mat4 {
        self.0.iter().find(|m| m.0 == chunk.ancestor(14)).map_or(Mat4::IDENTITY, |m| m.1)
    }
}

fn place(model: &Mat4, p: Vec2) -> Vec2 {
    let s = model.transform_point3(p.extend(0.));
    Vec2::new(s.x, s.z)
}

impl Grove {
    /// A tile's map changed: plant its chunks again.
    pub fn forget(&mut self, tile: TileId) {
        for c in self.chunks.iter_mut().filter(|c| c.id.ancestor(tile.z) == tile) {
            c.stale = true;
        }
    }

    /// Plants again where the map got better or worse. A new cut of the same
    /// tiles about the car changes nothing: it always holds whole chunks.
    fn learn(&mut self, details: &Nearby) {
        // Slow frames can go without for a while.
        let withdrawn = details.tiles.is_empty();
        if self.loaded == details.loaded && withdrawn == self.details.is_empty() { return; }
        let now: Vec<_> = details.whole.iter().filter(|_| !withdrawn).filter_map(|(_, id, all)| Some((*id, all.clone()?))).collect();
        fn new<'a>(of: &'a [(TileId, Rc<Details>)], to: &'a [(TileId, Rc<Details>)]) -> impl Iterator<Item = TileId> + 'a {
            of.iter().filter(move |a| !to.iter().any(|b| a.0 == b.0 && Rc::ptr_eq(&a.1, &b.1))).map(|t| t.0)
        }
        let changed: Vec<_> = new(&now, &self.details).chain(new(&self.details, &now)).collect();
        for c in &mut self.chunks { c.stale |= changed.iter().any(|&tile| c.beside(tile)); }
        (self.details, self.loaded) = (now, details.loaded);
    }

    /// Follows the car. True while chunks are left to plant.
    pub fn tend<'a>(&mut self, (lat, lon): (f64, f64), plan: impl Fn(TileId) -> Option<&'a Plan>, details: &Nearby, photo_only: bool, now: f64) -> bool {
        self.news = false;
        if self.photo_only != photo_only {
            self.photo_only = photo_only;
            self.chunks.iter_mut().for_each(|c| c.stale = true);
        }
        self.learn(details);
        let reach = f64::from(if photo_only { PHOTO_REACH + 20. } else { REACH });
        let wanted = tile::around(lat, lon, reach, CHUNK_ZOOM, CHUNKS);
        let keep = tile::around(lat, lon, reach + 100., CHUNK_ZOOM, 2 * CHUNKS);
        self.chunks.retain(|c| keep.contains(&c.id));
        let budget = if photo_only { 1 } else { PER_FRAME };
        let (mut planted, mut waiting) = (0, false);
        for id in wanted {
            let old = self.chunks.iter().position(|c| c.id == id);
            let leaves = details.canopy.at(id, now);
            let known = matches!(leaves, Leaves::Known(..));
            if old.is_some_and(|i| !self.chunks[i].stale && self.chunks[i].known == known) { continue; }
            let Some(plan) = plan(id.ancestor(14)) else { continue };
            // A regional tile carries its own street trees, including
            // heights. The car can plant them without a photo or a web
            // canopy tile. At a survey edge those still fill in later.
            let surveyed = details.tiles.iter().any(|(tile, d)| *tile == plan.tile && d.regional.is_some());
            if old.is_none() && !surveyed && matches!(leaves, Leaves::Awaited) {
                waiting = true;
                continue;
            }
            let canopy = if let Leaves::Known(tile, metres) = leaves { Some(Canopy::new(id, tile, metres)) } else { None };
            let photo = old.map(|i| self.chunks[i].photo).unwrap_or_default();
            // A photo can arrive after planting. Leave room for its mask
            // without walking the entire map or generating unseen woodland.
            let (mut plants, mut pieces) = if photo_only && !surveyed && photo.green == [0; CELLS] {
                (vec![], vec![])
            } else {
                if planted == budget { return true; }
                planted += 1;
                let (mut plants, pieces) = plant(id, &Site { plan, details: &details.tiles, canopy }, &photo);
                if photo_only { plants.retain(|p| p.seen); }
                (plants, pieces)
            };
            self.recount |= distance(lat, lon, id) < f64::from(TRUSTED);
            match old {
                Some(i) => {
                    let c = &mut self.chunks[i];
                    renew(&c.plants, &mut plants, |a, b| a.at == b.at, |p| &mut p.root);
                    renew(&c.pieces, &mut pieces, |a, b| a.kind == b.kind && a.a == b.a && a.b == b.b, |p| &mut p.root);
                    (c.plants, c.pieces, c.known, c.stale) = (plants, pieces, known, false);
                }
                None => self.chunks.push(Chunk { id, centre: id.center(), plants, pieces, photo, known, stale: false, checked: false }),
            }
        }
        waiting
    }

    /// Looks for greenery in a decoded aerial tile, once per cell, so a
    /// sharper photo never moves the trees.
    pub fn photo(&mut self, leaf: TileId, uv: [f32; 4], luma: &Luma) {
        if !(17..=20).contains(&leaf.z) { return; }
        for c in &mut self.chunks {
            let zoom = leaf.z.min(CHUNK_ZOOM);
            if c.id.ancestor(zoom) != leaf.ancestor(zoom) { continue; }
            // Chunk → leaf: scale and offset, in units of the leaf.
            let scale = 2_f32.powi(i32::from(leaf.z) - i32::from(CHUNK_ZOOM));
            let origin = |leaf: u32, chunk: u32| (f64::from(chunk) * f64::from(scale) - f64::from(leaf)) as f32;
            let [x, y] = [origin(leaf.x, c.id.x), origin(leaf.y, c.id.y)];
            let radius = 1.25 / c.id.width_m() as f32 * scale * (uv[2] - uv[0]);
            let before = c.photo.green;
            for j in 0..CELLS {
                for i in 0..CELLS {
                    let bit = 1 << i;
                    if c.photo.known[j] & bit != 0 { continue; }
                    let within = |[u, v]: [f32; 2]| [x + u * scale, y + v * scale];
                    let middle = within([i, j].map(|k| (k as f32 + 0.5) / CELLS as f32));
                    if !middle.iter().all(|v| (0.0..1.).contains(v)) { continue; }
                    c.photo.known[j] |= bit;
                    let leaves = |&quarter: &u32| {
                        let [u, v] = within(spot(c.id, i, j, quarter));
                        luma.foliage(uv[0] + u * (uv[2] - uv[0]), uv[1] + v * (uv[3] - uv[1]), radius)
                    };
                    if let Some(quarter) = (0..4).find(leaves) {
                        c.photo.green[j] |= bit;
                        c.photo.quarter[j] |= quarter << (2 * i);
                    }
                }
            }
            let changed = before != c.photo.green;
            c.stale |= changed;
            self.news |= changed;
        }
    }

    /// Clears what stands on the road, for good. The map and a recording's
    /// pavement hold still. Live scans don't, so they have to agree.
    fn clear(&mut self, geo: &GeoFrame, look: &Look) {
        let dt = look.time - self.time;
        let jumped = !(0.0..=2.).contains(&dt);
        self.time = look.time;
        self.share = (self.share + 1) % SHARES;
        if std::mem::take(&mut self.recount) || jumped {
            self.open.restart();
            for root in self.chunks.iter_mut().flat_map(Chunk::roots) {
                if jumped { *root = Root::default(); }
                else { root.votes = 0; root.preview = 0; }
            }
        }
        let rows = look.streets.map(|s| (s, s.placement(geo)));
        let models = Models::of(&self.chunks, geo);
        // Metres past the nearest kerb.
        let past = |p: Vec2| {
            let laid = look.laid.and_then(|laid| laid.beyond(p.to_array()));
            laid.into_iter().chain(rows.and_then(|(s, rows)| s.beyond_kerb(rows, p.to_array()))).min_by(f32::total_cmp)
        };
        let covers = |past: Option<f32>, p: Vec2, gap: f32| {
            past.is_some_and(|d| d < gap) || look.laid.is_some_and(|laid| laid.beside(p.to_array(), gap))
                || p.x.abs() < SWEPT && (LENGTH[0]..LENGTH[1]).contains(&p.y)
        };
        let covered = |p: Vec2, gap: f32| covers(past(p), p, gap);
        let inside = |p: Vec2, reach: f32| look.built.enclosed(to_world(look.pose, p.x.into(), p.y.into()).into(), reach.into());
        let gap = |p: &Plant| if p.placed { TRUNK } else { (p.radius * 0.6 + 0.5).min(1.6) };
        if look.laid.is_none() {
            let (chunks, pull_in) = (&mut self.chunks, self.pull_in);
            self.open.each(look.log, look.time, |scan| {
                let vote = |root: &mut Root, p: Vec2, gap: f32, plant: bool, made_up: bool| {
                    if root.fate != Fate::Stands { return; }
                    let distance = p.length();
                    let near = distance <= TRUSTED;
                    let ahead = plant && p.y < LENGTH[0] && distance <= APPROACH;
                    if made_up && (look.lanes)(p).is_some_and(|d| d < 0.) {
                        root.observe(Some(true), false);
                        return;
                    }
                    if !near && !ahead {
                        root.preview = 0;
                        // Only lanes vote out here.
                        root.votes = root.votes.saturating_sub(1);
                        return;
                    }
                    if near && over_parking(pull_in, p, gap) {
                        root.observe(Some(true), false);
                        return;
                    }
                    let point = to_world(look.pose, p.x.into(), p.y.into()).into();
                    if let Some(open) = scan.at(point) {
                        root.observe(near.then_some(open), ahead && open && scan.interior(point));
                    }
                };
                for c in chunks.iter_mut() {
                    let model = models.at(c.id);
                    if place(&model, c.middle()).length() > APPROACH + c.id.width_m() as f32 { continue; }
                    for p in &mut c.plants { let gap = gap(p); vote(&mut p.root, place(&model, p.at), gap, true, !p.placed); }
                    for p in &mut c.pieces { vote(&mut p.root, place(&model, (p.a + p.b) * 0.5), 0.3, false, false); }
                }
            });
        }
        let step = if jumped || look.paused { 1. } else { (dt / EASE) as f32 };
        for c in &mut self.chunks {
            // By place: the order changes as the car moves.
            let due = (c.id.x + c.id.y) as usize % SHARES == self.share;
            let first = !std::mem::replace(&mut c.checked, true);
            if due || first || jumped || look.paused {
                let model = models.at(c.id);
                for p in c.plants.iter_mut().filter(|p| p.root.fate == Fate::Stands) {
                    let at = place(&model, p.at);
                    let past = past(at);
                    if covers(past, at, gap(p)) || (look.spanned)(at, 0.6 * p.radius) || inside(at, p.radius) { p.root.fate = Fate::Cleared; }
                    else if let Some(d) = past.filter(|_| p.placed) { p.prune(d); }
                }
                for p in c.pieces.iter_mut().filter(|p| p.root.fate == Fate::Stands) {
                    let at = place(&model, (p.a + p.b) * 0.5);
                    let blocked = match p.kind {
                        PieceKind::Border(kind) => {
                            let gap = match kind { Fence::Median => PAVED, Fence::GuardRail => -0.4, _ => 0.3 };
                            covered(at, gap) || recorded(at, kind, look.rails)
                        }
                        PieceKind::Furniture(kind) => {
                            let gap = super::plant::fixture_gap(kind);
                            covered(at, gap) || recorded(at, Fence::Fence, look.rails)
                                || kind != Item::Bollard && [p.a, p.b].iter().any(|q| covered(place(&model, *q), gap))
                        }
                    };
                    if blocked || (look.spanned)(at, RAILING) || inside(at, 0.5) { p.root.fate = Fate::Cleared; }
                }
            }
            // A new chunk is far away, where nothing has grown yet.
            let step = if first { 1. } else { step };
            for root in c.roots() {
                if look.laid.is_some() { root.preview = 0; }
                root.grow(step);
            }
        }
        self.measure(&models, look, jumped, past, |p| covered(p, TRUNK));
        for (_, p) in &mut self.measured { p.root.grow(step); }
    }

    /// Adds the trees the car measured where the map has none. What stands
    /// at a building is one of its pillars.
    fn measure(&mut self, models: &Models, look: &Look, jumped: bool, past: impl Fn(Vec2) -> Option<f32>, covered: impl Fn(Vec2) -> bool) {
        let scene = |p: [f64; 2]| from_world(look.pose, p);
        if jumped || look.laid.is_none() { self.measured.clear(); }
        // Trunks inferred from a line of roadside detections can predate
        // the measured kerb or a newly arrived street tile. Recheck them
        // against the same road mask as planted trees on every update.
        self.measured.retain(|(at, _)| {
            let p = scene(*at);
            p.length() < REACH + 50. && !covered(p)
        });
        let new: Vec<_> = look.trunks.iter().filter(|t| !self.measured.iter().any(|(at, _)| (at[0] - t.at[0]).hypot(at[1] - t.at[1]) < 1.5)).collect();
        if new.is_empty() { return; }
        let mapped: Vec<Vec2> = self.chunks.iter().flat_map(|c| {
            let model = models.at(c.id);
            c.plants.iter().filter(|p| p.placed && p.root.fate == Fate::Stands).map(move |p| place(&model, p.at))
        }).collect();
        for t in new {
            let at = scene(t.at);
            if covered(at) || mapped.iter().any(|p| p.distance(at) < TWICE) || look.built.claims(t.at, t.along) { continue; }
            let mut tree = street_tree(t.at, t.apart);
            tree.prune(past(at).unwrap_or(0.));
            self.measured.push((t.at, tree));
        }
    }

    /// Visits what shows of the plants and pieces in the scene, chunks
    /// nearest first, with how much of each.
    pub fn visit(&mut self, geo: &GeoFrame, look: &Look, mut plants: impl FnMut(Vec2, &Plant, f32), mut pieces: impl FnMut(Vec2, Vec2, &Piece, f32)) {
        self.clear(geo, look);
        self.chunks.sort_by_cached_key(|c| {
            geo.to_scene(c.centre.0, c.centre.1).length() as u32
        });
        let models = Models::of(&self.chunks, geo);
        let shown = |root: &Root| self.presence * crate::analysis::terrain::smoothstep(root.shown.into(), 0., 1.) as f32;
        for (at, p) in &self.measured { plants(from_world(look.pose, *at), p, shown(&p.root)); }
        for c in &self.chunks {
            let model = models.at(c.id);
            c.plants.iter().filter(|p| p.root.shown > 0.).for_each(|p| plants(place(&model, p.at), p, shown(&p.root)));
            c.pieces.iter().filter(|p| p.root.shown > 0.).for_each(|p| pieces(place(&model, p.a), place(&model, p.b), p, shown(&p.root)));
        }
    }
}

impl Chunk {
    fn roots(&mut self) -> impl Iterator<Item = &mut Root> {
        self.plants.iter_mut().map(|p| &mut p.root).chain(self.pieces.iter_mut().map(|p| &mut p.root))
    }

    fn middle(&self) -> Vec2 {
        let (e, n) = local_position(self.id.ancestor(14).center(), self.centre);
        Vec2::new(e as f32, n as f32)
    }

    /// Whether something in `tile` can matter here. Lines go on a little past
    /// their tile.
    fn beside(&self, tile: TileId) -> bool {
        (-1..=1).any(|dx| (-1..=1).any(|dy| TileId { x: self.id.x.wrapping_add_signed(dx), y: self.id.y.wrapping_add_signed(dy), ..self.id }.ancestor(tile.z) == tile))
    }
}

/// Carries over what `next` keeps of `old`. New ones grow in, and the rest
/// stay until they have gone.
fn renew<T: Copy>(old: &[T], next: &mut Vec<T>, same: impl Fn(&T, &T) -> bool, root: impl Fn(&mut T) -> &mut Root) {
    for p in next.iter_mut() {
        let Some(mut q) = old.iter().copied().find(|q| same(q, p)) else { continue };
        let mut kept = *root(&mut q);
        if kept.fate == Fate::Dropped { kept.fate = Fate::Stands; }
        *root(p) = kept;
    }
    let left: Vec<T> = old.iter().copied().filter(|q| !next.iter().any(|p| same(q, p))).collect();
    next.extend(left.into_iter().filter_map(|mut q| {
        let r = root(&mut q);
        if r.shown <= 0. { return None; }
        r.fate = Fate::Dropped;
        Some(q)
    }));
}

/// Whether the car measured a rail where the map has a barrier. One in front
/// of a noise barrier is another.
fn recorded(at: Vec2, kind: Fence, rails: &[Vec2]) -> bool {
    if kind == Fence::Screen { return false; }
    let reach = SAME[usize::from(kind.is_rail())];
    at.length() < RAILS && rails.iter().any(|p| p.distance_squared(at) < reach * reach)
}

/// How much of a plant shows at `distance` from the car, 0..1. Woodland
/// thins out towards the haze and every tree grows in, never pops.
pub fn growth(rank: f32, distance: f32, reach: f32) -> f32 {
    let smooth = |a: f32, b: f32| crate::analysis::terrain::smoothstep(f64::from(distance), f64::from(a), f64::from(b)) as f32;
    let share = 1. - 0.6 * smooth(80., 220.);
    let thin = if rank > 0. { ((share * 1.1 - rank) * 10.).clamp(0., 1.) } else { 1. };
    thin * (1. - smooth(reach * 0.86, reach))
}

/// Width of a plant `grown` this far, as a share of its own. Saplings are
/// wide for their height, but start from a point: a crown without height is a
/// green disc on the street.
pub fn spread(grown: f32) -> f32 {
    (0.4 + 0.6 * grown).min(1.6 * grown)
}

/// Leaf cards for a plant seen from `eye`, by its size on the screen.
pub fn cards(at: Vec2, height: f32, radius: f32, eye: Vec3) -> f32 {
    let size = (height * 0.5 + radius) / eye.distance(Vec3::new(at.x, height * 0.5, at.y)).max(1.);
    5. + 39. * ((size * 5. - 0.12) / 0.88).clamp(0., 1.)
}

#[cfg(test)]
mod tests {
    use super::super::plant::tests::{wood, CHUNK, TILE};
    use super::*;

    #[test]
    fn a_sprouting_crown_is_never_flat() {
        assert_eq!((spread(0.), spread(1.)), (0., 1.));
        let steps: Vec<f32> = (1..=100).map(|i| i as f32 / 100.).collect();
        assert!(steps.iter().all(|&g| spread(g) <= 1.61 * g && spread(g) > spread(g - 0.01)));
        assert!((spread(0.5) - 0.7).abs() < 1e-6);
    }

    #[test]
    fn chunks_follow_the_car_within_the_frame_budget() {
        let plan = wood();
        let mut grove = Grove::default();
        let nearby = Nearby::default();
        let at = CHUNK.center();
        let mut frames = 0;
        while grove.tend(at, |t| (t == TILE).then_some(&plan), &nearby, false, 0.) {
            frames += 1;
            assert!(frames < CHUNKS);
        }
        assert!((20..=CHUNKS).contains(&grove.chunks.len()));
        assert!(!grove.tend(at, |_| None, &nearby, false, 0.));
        // A new map plants again in place, a far seek drops everything.
        grove.forget(TILE);
        assert!(grove.chunks.iter().all(|c| c.stale));
        assert!(!grove.tend(TileId { x: 9000, ..TILE }.center(), |_| None, &nearby, false, 0.));
        assert!(grove.chunks.is_empty());
    }

    #[test]
    fn only_a_tile_that_changed_is_planted_again() {
        use crate::scenery::nearby::Theme;
        let plan = wood();
        let mut grove = Grove::default();
        // At the border of the next tile to the east.
        let next = TileId { x: TILE.x + 1, ..TILE };
        let at = TileId { x: next.x * 16 - 2, ..CHUNK }.center();
        let cut = || Rc::new(Details { lamps: vec![[0.; 2]], ..Details::default() });
        let mut nearby = Nearby { tiles: vec![(TILE, cut())], whole: vec![(Theme::Roads, TILE, Some(cut()))], loaded: 1, revision: 1, ..Nearby::default() };
        while grove.tend(at, |_| Some(&plan), &nearby, false, 0.) {}
        (nearby.tiles[0].1, nearby.revision) = (cut(), 2);
        let stale = |grove: &Grove| grove.chunks.iter().filter(|c| c.stale).count();
        grove.learn(&nearby);
        assert_eq!(stale(&grove), 0, "these are the same tiles");
        nearby.whole.push((Theme::Roads, next, Some(cut())));
        nearby.loaded = 2;
        grove.learn(&nearby);
        assert!(grove.chunks.iter().all(|c| c.stale == c.beside(next)) && (5..grove.chunks.len() - 5).contains(&stale(&grove)));
        while grove.tend(at, |_| Some(&plan), &nearby, false, 0.) {}
        assert_eq!(stale(&grove), 0);
        // Withdrawn under load.
        nearby.tiles.clear();
        grove.learn(&nearby);
        assert_eq!(stale(&grove), grove.chunks.len());
    }

    #[test]
    fn the_first_photo_decides_each_cell_once() {
        let mut rgba = Vec::new();
        for i in 0..256 * 256 {
            rgba.extend(if i % 2 == 0 { [40, 65, 30, 255] } else { [70, 130, 55, 255] });
        }
        let green = Luma::from_rgba(256, 256, &rgba);
        let grey = Luma::from_rgba(256, 256, &[90; 4 * 256 * 256]);
        let plan = wood();
        let mut grove = Grove::default();
        while grove.tend(CHUNK.center(), |_| Some(&plan), &Nearby::default(), false, 0.) {}
        let uv = [0., 0., 1., 1.];
        // A quarter of the chunk, then its parent for the rest.
        grove.photo(TileId { z: 19, x: CHUNK.x * 2 + 1, y: CHUNK.y * 2 }, uv, &green);
        grove.photo(CHUNK.ancestor(17), uv, &grey);
        let c = grove.chunks.iter().find(|c| c.id == CHUNK).unwrap();
        assert!(grove.news && c.stale && c.photo.known == [u16::MAX; CELLS]);
        assert!(c.photo.green[2] & 0xff == 0 && c.photo.green[2] >> 8 != 0 && c.photo.green[12] == 0);
    }

    #[test]
    fn a_regional_avenue_needs_neither_a_photo_nor_a_canopy_download() {
        use crate::scenery::{details::Tree, nearby::Theme, region::Region, TileState};
        let plan = wood();
        let mut grove = Grove::default();
        let cut = Rc::new(Details {
            regional: Some(Region { bounds: [[-500.; 2], [500.; 2]], ..Default::default() }),
            trees: vec![Tree { at: [10., -40.], height: 9., conifer: false }, Tree { at: [10., -50.], height: 9., conifer: false }],
            ..Default::default()
        });
        let mut details = Nearby {
            whole: vec![(Theme::Region, TILE, Some(cut.clone()))], tiles: vec![(TILE, cut)], loaded: 1, ..Default::default()
        };
        for photo_only in [true, false] {
            if !photo_only { details.canopy.update(CHUNK.center(), &[], 0., |_| TileState::Pending); }
            let mut frames = 0;
            while grove.tend(CHUNK.center(), |t| (t == TILE).then_some(&plan), &details, photo_only, 0.) {
                frames += 1;
                assert!(frames < CHUNKS);
            }
            let plants: Vec<_> = grove.chunks.iter().flat_map(|c| &c.plants).collect();
            assert_eq!(plants.len(), 1, "the road must stay clear");
            assert_eq!((plants[0].at, plants[0].height), (Vec2::new(10., -40.), 9.));
        }
    }

    #[test]
    fn live_satellite_uses_only_photographed_trees_and_switches_back_to_map() {
        let plan = wood();
        let mut grove = Grove::default();
        let details = Nearby::default();
        let at = CHUNK.center();
        assert!(!grove.tend(at, |_| Some(&plan), &details, true, 0.));
        assert!(grove.chunks.iter().all(|c| c.plants.is_empty()));
        let chunk = grove.chunks.iter_mut().find(|c| c.id == CHUNK).unwrap();
        chunk.photo.green = [0xff; CELLS];
        chunk.stale = true;
        assert!(!grove.tend(at, |_| Some(&plan), &details, true, 0.));
        let plants = &grove.chunks.iter().find(|c| c.id == CHUNK).unwrap().plants;
        assert!(!plants.is_empty() && plants.iter().all(|p| p.seen));
        while grove.tend(at, |_| Some(&plan), &details, false, 0.) {}
        assert!(grove.chunks.iter().any(|c| c.plants.iter().any(|p| !p.seen)));
    }

    /// A grove around the car of `log` at `time`, planted and checked.
    fn look(grove: &mut Grove, log: &Log, time: f64, paused: bool) -> Vec<(Vec2, f32)> {
        use crate::analysis::{geo::Registration, pose::{pose_at, poses_at}};
        let pose = pose_at(&log.poses, time).unwrap();
        let geo = Registration::default().at(&log.route, poses_at(&log.poses, &log.route, time), Some(&pose), time).unwrap();
        let look = Look { log, pose: &pose, time, paused, streets: None, laid: None, trunks: &[], built: &Built::default(), rails: &[], spanned: &|_, _| false, lanes: &|_| None };
        let mut seen = vec![];
        grove.presence = 1.;
        grove.visit(&geo, &look, |_, p, shown| seen.push((p.at, shown)), |_, _, _, _| {});
        seen
    }

    #[test]
    fn trees_on_the_road_go_once_many_scans_agree_and_none_without_lanes() {
        use crate::analysis::{open_road::tests::scans, route::{add_fix, geographic}};
        let plan = wood();
        let drive = |open: fn(f64, f64) -> bool| {
            let mut log = scans(12., open);
            for i in 0..=120 {
                let (lat, lon) = geographic(CHUNK.center(), f64::from(i) - 60., 0.);
                add_fix(&mut log.route, f64::from(i) * 0.1, lat, lon, 0.);
            }
            let mut grove = Grove::default();
            while grove.tend(CHUNK.center(), |t| (t == TILE).then_some(&plan), &Nearby::default(), false, 0.) {}
            (log, grove)
        };
        // Nothing but the trees in the car's own way goes without a road.
        let (log, mut grove) = drive(|_, _| false);
        let all = look(&mut grove, &log, 4., false).len();
        assert!(all > 400);
        assert_eq!(look(&mut grove, &log, 6., false).len(), all);
        // One scan changes nothing. Then they fade, none pops, none returns.
        let (log, mut grove) = drive(|right, ahead| (0.0..30.).contains(&right) && ahead > -5.);
        let mut last: Vec<(Vec2, f32)> = vec![];
        let mut gone = 0;
        for i in 0..=80 {
            // Seven scans so far: one too few.
            let time = 1.5 + f64::from(i) * 0.1;
            let now = look(&mut grove, &log, time, false);
            for &(at, shown) in &last {
                if let Some(&(_, next)) = now.iter().find(|p| p.0 == at) {
                    assert!((next - shown).abs() < 0.3 && next <= shown, "{time}");
                    gone += usize::from(next < 0.1 && shown >= 0.1);
                }
            }
            last = now;
        }
        assert!(gone > 5, "{gone}");
        // Seeking there shows the same trees.
        let playing: Vec<_> = last.iter().filter(|p| p.1 == 1.).map(|p| p.0).collect();
        assert!(playing.len() + gone == all);
        let (_, mut fresh) = drive(|_, _| false);
        let sought: Vec<_> = look(&mut fresh, &log, 9.5, true).iter().map(|p| p.0).collect();
        let differ = playing.iter().filter(|p| !sought.contains(p)).count() + sought.iter().filter(|p| !playing.contains(p)).count();
        assert!(differ * 10 <= playing.len(), "{differ} of {}", playing.len());
    }

    #[test]
    fn distant_scans_can_only_prepare_a_reversible_fade() {
        let mut trunk = Root { shown: 1., ..Root::default() };
        for _ in 0..20 {
            trunk.observe(None, true);
            trunk.grow(1.);
        }
        assert_eq!((trunk.votes, trunk.shown), (0, 1.));
        for _ in 0..4 { trunk.observe(Some(true), true); }
        trunk.grow(1.);
        assert_eq!((trunk.fate, trunk.votes, trunk.shown), (Fate::Stands, 4, 0.));
        trunk.observe(Some(true), false);
        trunk.grow(0.25);
        assert_eq!(trunk.shown, 0.);
        trunk.observe(Some(false), false);
        trunk.grow(0.25);
        assert_eq!(trunk.shown, 0.25);
    }

    #[test]
    fn a_trunk_on_wide_open_ground_starts_fading_before_the_last_vote() {
        let mut trunk = Root { shown: 1., ..Root::default() };
        let mut edge = trunk;
        for i in 1..=8 {
            trunk.observe(Some(true), true);
            edge.observe(Some(true), false);
            if i == 5 {
                let mut doubt = trunk;
                doubt.grow(0.2);
                assert!(doubt.shown < 1.);
                doubt.observe(Some(false), false);
                doubt.grow(0.2);
                assert_eq!((doubt.fate, doubt.shown), (Fate::Stands, 1.));
            }
            for _ in 0..4 {
                trunk.grow(0.05 / EASE as f32);
                edge.grow(0.05 / EASE as f32);
            }
            if i < 8 {
                assert_eq!((trunk.fate, edge.fate), (Fate::Stands, Fate::Stands));
                assert!(trunk.shown > 0.);
                assert_eq!(edge.shown, 1.);
            }
        }
        assert_eq!((trunk.fate, edge.fate), (Fate::Cleared, Fate::Cleared));
        assert_eq!(trunk.shown, 0.);
        assert!(edge.shown > 0.);
    }

    #[test]
    fn what_was_made_up_yields_to_a_lane_seen_for_a_while() {
        use crate::analysis::{geo::Registration, open_road::tests::scans, pose::{pose_at, poses_at}, route::{add_fix, geographic}};
        let plan = wood();
        // The scans never call the lane open.
        let mut log = scans(12., |_, _| false);
        for i in 0..=120 {
            let (lat, lon) = geographic(CHUNK.center(), f64::from(i) - 60., 0.);
            add_fix(&mut log.route, f64::from(i) * 0.1, lat, lon, 0.);
        }
        let grown = |time: f64, placed: bool, lanes: &dyn Fn(Vec2) -> Option<f32>| {
            let pose = pose_at(&log.poses, time).unwrap();
            let geo = Registration::default().at(&log.route, poses_at(&log.poses, &log.route, time), Some(&pose), time).unwrap();
            let mut grove = Grove { presence: 1., ..Grove::default() };
            while grove.tend(CHUNK.center(), |t| (t == TILE).then_some(&plan), &Nearby::default(), false, 0.) {}
            grove.chunks.iter_mut().flat_map(|c| &mut c.plants).for_each(|p| p.placed = placed);
            let look = Look { lanes, log: &log, pose: &pose, time, paused: true, streets: None, laid: None, trunks: &[], built: &Built::default(), rails: &[], spanned: &|_, _| false };
            let mut seen = vec![];
            grove.visit(&geo, &look, |at, _, shown| if shown > 0. { seen.push(at) }, |_, _, _, _| {});
            seen
        };
        let before = grown(6., false, &|_| None);
        // Farther than scans are trusted. The wood ends just ahead.
        let goal = Vec2::new(15., 45.);
        let middle = *before.iter().min_by(|a, b| a.distance(goal).total_cmp(&b.distance(goal))).unwrap();
        assert!(middle.length() > TRUSTED);
        let lane = |p: Vec2| Some(p.distance(middle) - 8.);
        let after: Vec<Vec2> = before.iter().copied().filter(|p| p.distance(middle) >= 8.).collect();
        assert!(after.len() < before.len());
        assert_eq!(grown(6., false, &lane), after);
        // A surveyed tree outweighs an estimated lane.
        assert_eq!(grown(6., true, &lane), grown(6., true, &|_| None));
        // One seen for five scans may be wrong.
        let paved = |_| Some(-1.);
        assert_eq!(grown(1.2, false, &paved), grown(1.2, false, &|_| None));
        assert!(grown(2.4, false, &paved).len() < grown(2.4, false, &|_| None).len());
    }

    #[test]
    fn replanting_keeps_what_stays_and_eases_the_rest() {
        let plan = wood();
        let mut plants = plant(CHUNK, &Site { plan: &plan, details: &[], canopy: None }, &Photo::default()).0;
        plants.iter_mut().for_each(|p| p.root.shown = 1.);
        plants[0].root.fate = Fate::Cleared;
        let mut next: Vec<_> = plants[..plants.len() - 1].to_vec();
        next.iter_mut().for_each(|p| p.root = Root::default());
        next.push(Plant { at: Vec2::splat(-5.), root: Root::default(), ..plants[0] });
        let same = |a: &Plant, b: &Plant| a.at == b.at;
        renew(&plants, &mut next, same, |p| &mut p.root);
        assert_eq!(next.len(), plants.len() + 1);
        assert_eq!((next[0].root.fate, next[1].root.shown, next[plants.len() - 1].root.shown), (Fate::Cleared, 1., 0.));
        assert_eq!(next.last().unwrap().root, Root { fate: Fate::Dropped, shown: 1., ..Root::default() });
        // It comes back with the next map, and a cleared one doesn't.
        let mut again = plants.clone();
        renew(&next, &mut again, same, |p| &mut p.root);
        assert!(again[1..plants.len()].iter().all(|p| p.root.fate == Fate::Stands) && again[0].root.fate == Fate::Cleared);
    }

    #[test]
    fn nothing_grows_on_a_forecourt_or_through_a_parked_vehicle() {
        use crate::render::layers::laid::course::Course;
        use crate::analysis::{geo::Registration, open_road::tests::scans, pose::{pose_at, poses_at}, route::{add_fix, geographic}};
        let plan = wood();
        let mut log = scans(12., |_, _| false);
        for i in 0..=120 {
            let (lat, lon) = geographic(CHUNK.center(), f64::from(i) - 60., 0.);
            add_fix(&mut log.route, f64::from(i) * 0.1, lat, lon, 0.);
        }
        let grown = |laid: Option<Seen>| {
            let mut grove = Grove::default();
            while grove.tend(CHUNK.center(), |t| (t == TILE).then_some(&plan), &Nearby::default(), false, 0.) {}
            let pose = pose_at(&log.poses, 6.).unwrap();
            let geo = Registration::default().at(&log.route, poses_at(&log.poses, &log.route, 6.), Some(&pose), 6.).unwrap();
            let look = Look { log: &log, pose: &pose, time: 6., paused: true, streets: None, laid, trunks: &[], built: &Built::default(), rails: &[], spanned: &|_, _| false, lanes: &|_| None };
            let mut seen = vec![];
            grove.presence = 1.;
            grove.visit(&geo, &look, |at, _, shown| if shown > 0. { seen.push(at) }, |_, _, _, _| {});
            seen
        };
        let before = grown(None);
        let nearest = |to: Vec2| *before.iter().min_by(|a, b| a.distance(to).total_cmp(&b.distance(to))).unwrap();
        let (yard, van) = (nearest(Vec2::new(15., -25.)), nearest(Vec2::new(-20., -25.)));
        let hull = |p: Vec2| ((p.x - van.x - 1.5).abs() - 2.3).max((p.y - van.y).abs() - 0.9);
        let course = Course::of(|p| [4., hull(p).min(p.distance(yard) - 6.)]);
        let after = grown(Some(Seen { course: &course, placement: [1., 0., 0., 0.] }));
        assert!(after.iter().all(|p| p.distance(yard) > 6. && *p != van));
        // Beside them they stay.
        assert!(before.iter().filter(|p| p.distance(yard) > 8. && p.distance(van) > 6.).all(|p| after.contains(p)));
    }

    #[test]
    fn measured_trees_stand_where_the_map_has_neither_tree_nor_house() {
        use crate::analysis::{geo::Registration, open_road::tests::scans, pose::{pose_at, poses_at}, route::{add_fix, geographic}};
        let mut log = scans(12., |_, _| false);
        for i in 0..=120 {
            let (lat, lon) = geographic(CHUNK.center(), f64::from(i) - 60., 0.);
            add_fix(&mut log.route, f64::from(i) * 0.1, lat, lon, 0.);
        }
        let pose = pose_at(&log.poses, 6.).unwrap();
        let geo = Registration::default().at(&log.route, poses_at(&log.poses, &log.route, 6.), Some(&pose), 6.).unwrap();
        let world = |x: f64, z: f64| <[f64; 2]>::from(to_world(&pose, x, z));
        let trunks: Vec<Trunk> = (0..5).map(|i| Trunk { at: world(5., -20. - 8. * f64::from(i)), along: [1., 0.], apart: 8. }).collect();
        // A house at the second.
        let mut built = Built::default();
        built.set(vec![[(4., -26.), (9., -26.), (9., -30.), (4., -30.)].map(|(x, z)| world(x, z)).to_vec()], vec![]);
        let course = crate::render::layers::laid::course::Course::of(|p| [p.x.abs() - 3., 9.]);
        let mut grove = Grove { presence: 1., ..Grove::default() };
        let mut seen = |time, trunks: &[Trunk], laid: bool| {
            let laid = laid.then_some(Seen { course: &course, placement: [1., 0., 0., 0.] });
            let look = Look { log: &log, pose: &pose, time, paused: false, streets: None, laid, trunks, built: &built, rails: &[], spanned: &|_, _| false, lanes: &|_| None };
            let mut seen = vec![];
            grove.visit(&geo, &look, |at, p, shown| if shown > 0. { seen.push((at, p.radius)) }, |_, _, _, _| {});
            seen
        };
        let on_road = [Trunk { at: world(1., -6.), along: [1., 0.], apart: 8. }];
        assert!(seen(5.9, &on_road, true).is_empty());
        let first = seen(6., &trunks, true);
        assert_eq!(first.iter().map(|(at, _)| at.y.round() as i32).collect::<Vec<_>>(), [-20, -36, -44, -52]);
        assert!(first.iter().all(|(at, r)| (at.x - 5.).abs() < 0.01 && (2. ..3.7).contains(r)));
        // They stay when the road moves on, but not after a seek or live.
        assert_eq!(seen(6.1, &[], true).len(), 4);
        assert_eq!(seen(6.2, &trunks[..1], true).len(), 4);
        assert_eq!(seen(60., &trunks[..1], true).len(), 1);
        assert!(seen(60.1, &[], false).is_empty());
    }

    #[test]
    fn a_recorded_rail_replaces_the_mapped_one_beside_it() {
        let rails: Vec<Vec2> = (0..20).map(|i| Vec2::new(5., -2. * i as f32)).collect();
        assert!(recorded(Vec2::new(8.5, -11.), Fence::GuardRail, &rails) && !recorded(Vec2::new(8.5, -11.), Fence::Hedge, &rails));
        assert!(recorded(Vec2::new(6.5, -11.), Fence::Hedge, &rails));
        // The other side of the road and beyond its end keep theirs.
        assert!(!recorded(Vec2::new(-6., -11.), Fence::GuardRail, &rails) && !recorded(Vec2::new(5., -60.), Fence::GuardRail, &rails));
        assert!(!recorded(Vec2::ZERO, Fence::GuardRail, &[]));
        assert!(!recorded(rails[0], Fence::Screen, &rails));
    }

    #[test]
    fn detail_and_density_fall_smoothly() {
        assert_eq!(growth(0., 100., REACH), 1.);
        assert_eq!(growth(0.9, 40., REACH), 1.);
        assert_eq!(growth(0.9, 240., REACH), 0.);
        assert_eq!(growth(0., REACH, REACH), 0.);
        let n = |d: f32| cards(Vec2::new(0., -d), 9., 3., Vec3::new(0., 4., 0.));
        assert!(n(15.) == 44. && n(400.) == 5.);
        assert!((20..300).all(|d| (n(d as f32) - n(d as f32 + 1.)).abs() < 2.5));
    }
}
