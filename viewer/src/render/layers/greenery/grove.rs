//! The chunks of vegetation around the car: planted a few per frame,
//! nearest first, then placed in the scene by the map's registration.
use super::plant::{plant, spot, Photo, Piece, Plant, Site, CELLS, CHUNK_ZOOM};
use crate::analysis::geo::GeoFrame;
use crate::render::layers::aerial::{frontage::{over_parking, Frontage, PullIn}, RoadMask};
use crate::render::layers::buildings_mesh::Plan;
use crate::render::layers::street_map::{seen::beyond, StreetMap};
use crate::scenery::{details::{Fence, Nearby}, snap::Luma, tile, TileId};
use glam::{Mat4, Vec2, Vec3};

pub const REACH: f32 = 250.;
/// Close vegetation over the satellite photo in the full-detail AP pane.
pub const PHOTO_REACH: f32 = 95.;
const CHUNKS: usize = 64;
/// While playing, a chunk is checked against the road every so many frames.
const SHARES: usize = 4;
/// Planting takes about half a millisecond a chunk.
const PER_FRAME: usize = 2;
/// A recorded rail replaces mapped barriers this near. The map often puts
/// one rail a few metres off.
const SAME: [f32; 2] = [2.5, 5.];
/// The recorded road is only known this close.
const RECORDED: f32 = 75.;

/// A tile of distances (street_map/seen.rs) and its placement.
pub type Laid<'a> = (&'a [u8], [f32; 4]);

struct Chunk {
    id: TileId,
    plants: Vec<Plant>,
    pieces: Vec<Piece>,
    photo: Photo,
    stale: bool,
    /// Checked against the road at least once.
    checked: bool,
}

#[derive(Default)]
pub struct Grove {
    chunks: Vec<Chunk>,
    details: u64,
    photo_only: bool,
    /// A photo changed a chunk since the last [`Self::tend`]. It can arrive
    /// long after the map, while the replay is paused.
    pub news: bool,
    /// The recorded street, its kerbs and any blended shoulder, in metres.
    /// None hides everything.
    pub road: Option<(RoadMask, Frontage, f32)>,
    pub pull_in: PullIn,
    #[cfg(any(target_arch = "wasm32", feature = "native"))]
    pub banks: Vec<crate::render::layers::barriers::verge::Bank>,
    time: f64,
    /// The share of the chunks checked in this frame.
    share: usize,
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

    /// Follows the car. True while chunks are left to plant.
    pub fn tend<'a>(&mut self, (lat, lon): (f64, f64), plan: impl Fn(TileId) -> Option<&'a Plan>, details: &Nearby, photo_only: bool) -> bool {
        self.news = false;
        if self.details != details.revision || self.photo_only != photo_only {
            self.details = details.revision;
            self.photo_only = photo_only;
            self.chunks.iter_mut().for_each(|c| c.stale = true);
        }
        let reach = f64::from(if photo_only { PHOTO_REACH + 20. } else { REACH });
        let wanted = tile::around(lat, lon, reach, CHUNK_ZOOM, CHUNKS);
        let keep = tile::around(lat, lon, reach + 100., CHUNK_ZOOM, 2 * CHUNKS);
        self.chunks.retain(|c| keep.contains(&c.id));
        let budget = if photo_only { 1 } else { PER_FRAME };
        let mut planted = 0;
        for id in wanted {
            let old = self.chunks.iter().position(|c| c.id == id);
            if old.is_some_and(|i| !self.chunks[i].stale) { continue; }
            let Some(plan) = plan(id.ancestor(14)) else { continue };
            let photo = old.map(|i| self.chunks[i].photo).unwrap_or_default();
            // A photo can arrive after planting. Leave room for its mask
            // without walking the entire map or generating unseen woodland.
            let (mut plants, pieces) = if photo_only && photo.green == [0; CELLS] {
                (vec![], vec![])
            } else {
                if planted == budget { return true; }
                planted += 1;
                let (mut plants, pieces) = plant(id, &Site { plan, details: &details.tiles }, &photo);
                if photo_only { plants.retain(|p| p.seen); }
                (plants, pieces)
            };
            let fresh = |plants, pieces| Chunk { id, plants, pieces, photo, stale: false, checked: false };
            match old {
                Some(i) => {
                    for p in &mut plants {
                        p.gone = self.chunks[i].plants.iter().any(|q| q.gone && q.at == p.at);
                    }
                    self.chunks[i] = fresh(plants, pieces);
                }
                None => self.chunks.push(fresh(plants, pieces)),
            }
        }
        false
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

    /// Hides what stands on the recorded or the drawn road. It stays
    /// hidden until a seek: the kerb estimate moves with the traffic.
    /// `laid` is the recording's own pavement and its placement. It holds
    /// still and reaches far ahead, so what it covers goes while it is small.
    fn clear(&mut self, geo: &GeoFrame, (streets, laid): (Option<&StreetMap>, Option<Laid>), rails: &[Vec2], time: f64) {
        let jumped = !(0.0..=2.).contains(&(time - self.time));
        let playing = !jumped && time != self.time;
        self.time = time;
        self.share = (self.share + 1) % SHARES;
        if jumped {
            for c in &mut self.chunks {
                c.plants.iter_mut().for_each(|p| p.gone = false);
                c.pieces.iter_mut().for_each(|p| p.gone = false);
            }
        }
        let Some((mask, frontage, shoulder)) = &self.road else { return };
        let rows = streets.map(|s| (s, s.placement(geo)));
        let clear = |p: Vec2, gap: f32| {
            let recorded = match laid {
                Some((pixels, placement)) => beyond(pixels, placement, p.to_array()).is_some_and(|d| d < gap),
                None => p.length() < RECORDED && mask.points.len() > 1 && mask.past_kerb(p.x, p.y, frontage) < f64::from(gap),
            };
            recorded || over_parking(self.pull_in, p, gap) || rows.and_then(|(s, rows)| s.beyond_kerb(rows, p.to_array())).is_some_and(|d| d < gap)
        };
        for c in &mut self.chunks {
            // By place: the order changes as the car moves.
            let due = (c.id.x + c.id.y) as usize % SHARES == self.share;
            if playing && !due && std::mem::replace(&mut c.checked, true) { continue; }
            c.checked = true;
            let model = geo.enu_to_scene(c.id.ancestor(14).center());
            for p in c.plants.iter_mut().filter(|p| !p.gone) {
                let gap = (p.radius * 0.6 + 0.5).min(1.6).max(*shoulder);
                p.gone = clear(place(&model, p.at), gap);
            }
            for p in c.pieces.iter_mut().filter(|p| !p.gone) {
                let (at, rail) = (place(&model, (p.a + p.b) * 0.5), p.kind == Fence::GuardRail);
                p.gone = clear(at, if rail { -0.4 } else { 0.3 }) || recorded(at, rail, rails);
            }
        }
    }

    /// Visits the standing plants and pieces in the scene, chunks nearest
    /// first. `streets` only while the map draws them.
    pub fn visit(
        &mut self, geo: &GeoFrame, (streets, laid): (Option<&StreetMap>, Option<Laid>), rails: &[Vec2], time: f64,
        mut plants: impl FnMut(Vec2, &Plant), mut pieces: impl FnMut(Vec2, Vec2, &Piece),
    ) {
        self.clear(geo, (streets, laid), rails, time);
        self.chunks.sort_by_cached_key(|c| {
            let (lat, lon) = c.id.center();
            geo.to_scene(lat, lon).length() as u32
        });
        for c in &self.chunks {
            let model = geo.enu_to_scene(c.id.ancestor(14).center());
            c.plants.iter().filter(|p| !p.gone).for_each(|p| plants(place(&model, p.at), p));
            c.pieces.iter().filter(|p| !p.gone).for_each(|p| pieces(place(&model, p.a), place(&model, p.b), p));
        }
    }
}

/// Whether the car measured a rail where the map has a barrier.
fn recorded(at: Vec2, rail: bool, rails: &[Vec2]) -> bool {
    let reach = SAME[usize::from(rail)];
    at.length() < 2. * RECORDED && rails.iter().any(|p| p.distance_squared(at) < reach * reach)
}

/// How much of a plant shows at `distance` from the car, 0..1. Woodland
/// thins out towards the haze and every tree grows in, never pops.
pub fn growth(rank: f32, distance: f32, reach: f32) -> f32 {
    let smooth = |a: f32, b: f32| crate::analysis::terrain::smoothstep(f64::from(distance), f64::from(a), f64::from(b)) as f32;
    let share = 1. - 0.6 * smooth(80., 220.);
    let thin = if rank > 0. { ((share * 1.1 - rank) * 10.).clamp(0., 1.) } else { 1. };
    thin * (1. - smooth(reach * 0.86, reach))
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
    fn chunks_follow_the_car_within_the_frame_budget() {
        let plan = wood();
        let mut grove = Grove::default();
        let nearby = Nearby::default();
        let at = CHUNK.center();
        let mut frames = 0;
        while grove.tend(at, |t| (t == TILE).then_some(&plan), &nearby, false) {
            frames += 1;
            assert!(frames < CHUNKS);
        }
        assert!((20..=CHUNKS).contains(&grove.chunks.len()));
        assert!(!grove.tend(at, |_| None, &nearby, false));
        // A new map plants again in place, a far seek drops everything.
        grove.forget(TILE);
        assert!(grove.chunks.iter().all(|c| c.stale));
        assert!(!grove.tend(TileId { x: 9000, ..TILE }.center(), |_| None, &nearby, false));
        assert!(grove.chunks.is_empty());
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
        while grove.tend(CHUNK.center(), |_| Some(&plan), &Nearby::default(), false) {}
        let uv = [0., 0., 1., 1.];
        // A quarter of the chunk, then its parent for the rest.
        grove.photo(TileId { z: 19, x: CHUNK.x * 2 + 1, y: CHUNK.y * 2 }, uv, &green);
        grove.photo(CHUNK.ancestor(17), uv, &grey);
        let c = grove.chunks.iter().find(|c| c.id == CHUNK).unwrap();
        assert!(grove.news && c.stale && c.photo.known == [u16::MAX; CELLS]);
        assert!(c.photo.green[2] & 0xff == 0 && c.photo.green[2] >> 8 != 0 && c.photo.green[12] == 0);
    }

    #[test]
    fn live_satellite_uses_only_photographed_trees_and_switches_back_to_map() {
        let plan = wood();
        let mut grove = Grove::default();
        let details = Nearby::default();
        let at = CHUNK.center();
        assert!(!grove.tend(at, |_| Some(&plan), &details, true));
        assert!(grove.chunks.iter().all(|c| c.plants.is_empty()));
        let chunk = grove.chunks.iter_mut().find(|c| c.id == CHUNK).unwrap();
        chunk.photo.green = [0xff; CELLS];
        chunk.stale = true;
        assert!(!grove.tend(at, |_| Some(&plan), &details, true));
        let plants = &grove.chunks.iter().find(|c| c.id == CHUNK).unwrap().plants;
        assert!(!plants.is_empty() && plants.iter().all(|p| p.seen));
        while grove.tend(at, |_| Some(&plan), &details, false) {}
        assert!(grove.chunks.iter().any(|c| c.plants.iter().any(|p| !p.seen)));
    }

    #[test]
    fn a_recorded_rail_replaces_the_mapped_one_beside_it() {
        let rails: Vec<Vec2> = (0..20).map(|i| Vec2::new(5., -2. * i as f32)).collect();
        assert!(recorded(Vec2::new(8.5, -11.), true, &rails) && !recorded(Vec2::new(8.5, -11.), false, &rails));
        assert!(recorded(Vec2::new(6.5, -11.), false, &rails));
        // The other side of the road and beyond its end keep theirs.
        assert!(!recorded(Vec2::new(-6., -11.), true, &rails) && !recorded(Vec2::new(5., -60.), true, &rails));
        assert!(!recorded(Vec2::ZERO, true, &[]));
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
