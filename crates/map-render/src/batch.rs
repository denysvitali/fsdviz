//! Copies of models: which level of detail each needs, in one list per form of
//! a model and level for the whole view.
use crate::models::{form, grows, usual, COUNT, LODS, MODELS, PIXELS, UMBRELLA};
use crate::lamps::{Kind, Light, Reach, REACH, VISIBLE};
use crate::view::{Frustum, Pose};
use map_format::wire::{put, take};
use glam::{DVec3, Vec2, Vec3, Vec3Swizzles, Vec4};
use map_format::geo::{self, TileId};
use map_format::mesh::Copy;
use map_format::proto::Model;
use map_format::{LEVELS, RENDER_EXTENT};
use std::ops::Range;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Instance {
    pub foot: [f32; 3],
    /// Yaw in 1/65536 of a turn, then the height in millimetres.
    /// Plants use the low byte for shelter towards +x, +z, -x, -z.
    pub turn: u32,
    /// The width in millimetres, then a random number.
    pub width: u32,
}

const CHUNK: usize = 48;

/// Neighbours, culled together.
#[derive(Clone)]
struct Chunk {
    /// The tile's sixteenth they stand in.
    part: u32,
    centre: Vec3,
    radius: f32,
    copies: Range<usize>,
}

/// A tile's own place, and where its units lie about it.
#[derive(Clone, Copy)]
pub struct Site {
    pub pose: Pose,
    corners: [(DVec3, DVec3); 4],
    /// Finer tiles can take the place of its sixteenths.
    pub coarse: bool,
}

impl Site {
    /// `base` in metres above sea level.
    pub fn new(id: TileId, base: f64) -> Self {
        let (lat, lon) = id.at(0.5, 0.5);
        Self { pose: Pose { origin: geo::ecef(lat, lon, base), axes: geo::axes(lat, lon) }, corners: id.corners().map(|(p, up)| (p + up * base, up)), coarse: id.z < LEVELS[2] }
    }

    /// The sixteenth a place is in, row by row, or the nearest.
    pub fn part(&self, at: [i32; 2]) -> u32 {
        let [x, y] = at.map(|v| (v >> 14).clamp(0, 3) as u32);
        if self.coarse { y << 2 | x } else { 0 }
    }

    pub fn relative(&self, at: [i32; 3]) -> Vec3 {
        let [u, v] = [at[0], at[1]].map(|v| f64::from(v) / RENDER_EXTENT);
        let c = self.corners.map(|(p, up)| p + up * (f64::from(at[2]) * 1e-3));
        self.pose.relative(c[0].lerp(c[1], u).lerp(c[2].lerp(c[3], u), v))
    }
}

/// The copies of one tile, relative to its middle.
#[derive(Clone)]
pub struct Copies {
    pose: Pose,
    centre: Vec3,
    radius: f32,
    chunks: Vec<(usize, Chunk)>,
    all: Vec<Instance>,
}

impl Copies {
    pub fn new(site: &Site, groups: &[(Model, Vec<Copy>)]) -> Option<Self> {
        let mut out = Self { pose: site.pose, centre: Vec3::ZERO, radius: 0., chunks: vec![], all: vec![] };
        for (model, copies) in groups {
            let Some(index) = MODELS.iter().position(|m| m == model) else { continue };
            let plant = grows(*model);
            // Along a Z-order curve neighbours stay together.
            let mut order: Vec<&Copy> = copies.iter().collect();
            let home = |c: &Copy| (*model == Model::TreeConifer && c.crown > 0, site.part([c.at[0], c.at[1]]));
            order.sort_by_cached_key(|c| (home(c), interleave(c.at[0]) | interleave(c.at[1]) << 1));
            let [height, width] = usual(*model).map(|m| (m * 1000.) as i32);
            for part in order.chunk_by(|a, b| home(a) == home(b)).flat_map(|p| p.chunks(CHUNK)) {
                let first = out.all.len();
                out.all.extend(part.iter().map(|c| {
                    let mm = |v: i32, usual: i32| (if v > 0 { v } else { usual }).min(0xffff) as u32;
                    let seed = (c.at[0] as u32).wrapping_mul(0x9e37_79b1) ^ (c.at[1] as u32).wrapping_mul(0xc2b2_ae3d);
                    // A plant's own heading isn't known.
                    let turned = if plant { f64::from(seed >> 8) * 1e-3 } else { 0. };
                    let yaw = ((f64::from(c.yaw) * 1e-3 + turned) / std::f64::consts::TAU).rem_euclid(1.);
                    Instance {
                        foot: site.relative(c.at).to_array(),
                        turn: (yaw * 65536.) as u32 & 0xffff | mm(c.height, height) << 16,
                        width: mm(c.width, width) | (seed ^ seed >> 15) << 16,
                    }
                }));
                let copies = first..out.all.len();
                let (centre, radius) = sphere(&out.all[copies.clone()]);
                let (umbrella, home) = home(part[0]);
                out.chunks.push((if umbrella { UMBRELLA } else { index }, Chunk { part: home, centre, radius, copies }));
            }
        }
        if out.all.is_empty() { return None; }
        shelter(&mut out.all, &out.chunks);
        (out.centre, out.radius) = sphere(&out.all);
        Some(out)
    }

    pub fn bytes(&self) -> u64 {
        (self.all.len() * size_of::<Instance>()) as u64
    }

    /// The lamps near `at`, about it. `hidden` as in [`Lists::add`].
    pub fn lamps(&self, at: &Pose, hidden: u16, scope: Reach, out: &mut Vec<Light>) {
        let night = scope != Reach::Tunnels;
        let to = self.pose.to(at);
        for (model, chunk) in self.chunks.iter().filter(|c| hidden >> c.1.part & 1 == 0) {
            if !night && MODELS.get(*model) != Some(&Model::LampSuspended) { continue; }
            // How far the lens is in front of the foot and below the top, as
            // models.rs builds it.
            let (kind, [metres, share], below) = match MODELS.get(*model) {
                Some(Model::Lamp) => (Kind::Street, [0.1, 0.8], 0.),
                Some(Model::LampSuspended) => (Kind::Street, [0., 0.], 0.27),
                Some(Model::LampWall) => (Kind::Wall, [0.87, 0.], 0.08),
                Some(Model::Lantern) => (Kind::Lantern, [0., 0.], 0.4),
                _ => continue,
            };
            let radius = if scope == Reach::Horizon { VISIBLE } else { REACH };
            if to.transform_point3(chunk.centre).xz().length() - chunk.radius > radius { continue; }
            for c in &self.all[chunk.copies.clone()] {
                let (sin, cos) = ((c.turn & 0xffff) as f32 / 65536. * std::f32::consts::TAU).sin_cos();
                let (toward, high) = (Vec2::new(sin, -cos), (c.turn >> 16) as f32 * 1e-3 - below);
                // Same distinction as vs_model: long strips in tunnels,
                // short pendants on wires or under a canopy.
                let kind = if MODELS[*model] == Model::LampSuspended && c.width & 0xffff > 1000 { Kind::Tunnel } else { kind };
                if !night && kind != Kind::Tunnel { continue; }
                let reach = toward * (metres + share * (c.width & 0xffff) as f32 * 1e-3);
                let lens = to.transform_point3(Vec3::from(c.foot) + Vec3::new(reach.x, high, reach.y));
                let limit = if kind == Kind::Tunnel { REACH } else { radius };
                if lens.xz().length() < limit { out.push(Light { at: lens, high, toward: to.transform_vector3(Vec3::new(toward.x, 0., toward.y)).xz(), kind }); }
            }
        }
    }

    pub fn write(&self, out: &mut Vec<u8>) {
        put(out, &[self.pose.origin.to_array(), self.pose.axes[0].to_array(), self.pose.axes[1].to_array(), self.pose.axes[2].to_array()]);
        put(out, &[self.centre.extend(self.radius).to_array()]);
        put(out, &self.chunks.iter().map(|(model, c)| [*model as u32, c.part, c.copies.start as u32, c.copies.end as u32]).collect::<Vec<_>>());
        put(out, &self.chunks.iter().map(|(_, c)| c.centre.extend(c.radius).to_array()).collect::<Vec<_>>());
        put(out, &self.all);
    }

    pub fn read(bytes: &mut &[u8]) -> Option<Self> {
        let [origin, x, y, z]: [[f64; 3]; 4] = take(bytes)?.try_into().ok()?;
        let [[cx, cy, cz, radius]]: [[f32; 4]; 1] = take(bytes)?.try_into().ok()?;
        let (ranges, spheres): (Vec<[u32; 4]>, Vec<[f32; 4]>) = (take(bytes)?, take(bytes)?);
        let chunks = ranges.into_iter().zip(spheres).map(|([model, part, start, end], [x, y, z, radius])| {
            (model as usize, Chunk { part, centre: Vec3::new(x, y, z), radius, copies: start as usize..end as usize })
        }).collect();
        let pose = Pose { origin: DVec3::from_array(origin), axes: [x, y, z].map(DVec3::from_array) };
        Some(Self { pose, centre: Vec3::new(cx, cy, cz), radius, chunks, all: take(bytes)? })
    }
}

fn interleave(v: i32) -> u64 {
    // From -65536 to twice the tile, coarse enough for 16 bits.
    let v = (v.saturating_add(65536).clamp(0, 262_143) >> 2) as u64;
    (0..16).fold(0, |out, i| out | (v >> i & 1) << (2 * i))
}

/// Estimate the sky blocked by neighbouring crowns in four directions. A
/// grove still has a sunward edge beyond the range of the shadow maps. Use
/// the height of the trees as well as the slope they stand on. Do this once
/// in the tile worker, leaving the sun free to move.
fn shelter(all: &mut [Instance], chunks: &[(usize, Chunk)]) {
    const REACH: f32 = 21.;
    let plants = || chunks.iter().filter(|(k, _)| *k == UMBRELLA || MODELS.get(*k).is_some_and(|m| grows(*m))).flat_map(|(_, c)| c.copies.clone());
    let cell = |p: Vec3| (p.xz() / REACH).floor().to_array().map(|v| v as i32);
    let height = |c: &Instance| (c.turn >> 16) as f32 * 0.001;
    let mut tops: std::collections::HashMap<_, Vec<(Vec3, f32)>> = std::collections::HashMap::new();
    for i in plants() {
        let c = &all[i];
        let top = Vec3::from(c.foot) + Vec3::Y * height(c);
        let bucket = tops.entry(cell(top)).or_default();
        // Bound cost even on tiles with coincident or duplicated points.
        if bucket.len() < 64 { bucket.push((top, (c.width & 65535) as f32 * 0.0005)); }
    }
    for i in plants() {
        let c = &mut all[i];
        let at = Vec3::from(c.foot) + Vec3::Y * (0.67 * height(c));
        let [x, z] = cell(at);
        let mut horizon = Vec4::ZERO;
        for b in z - 1..=z + 1 {
            for a in x - 1..=x + 1 {
                let Some(near) = tops.get(&[a, b]) else { continue };
                for &(top, radius) in near {
                    let d = top - at;
                    let span = d.xz().length_squared();
                    if d.y <= 0. || !(0.25..REACH * REACH).contains(&span) { continue; }
                    let breadth = (radius * 2.4 / span.sqrt()).min(1.);
                    let slope = d.y / d.length();
                    let axes = Vec4::new(d.x, d.z, -d.x, -d.z) / span.sqrt();
                    horizon = horizon.max(axes * (slope * breadth));
                }
            }
        }
        let sky = horizon.to_array().into_iter().rev().fold(0, |v, h| v << 2 | (h * 3.).round() as u32);
        c.turn = c.turn & !255 | sky;
    }
}

fn sphere(copies: &[Instance]) -> (Vec3, f32) {
    let points = || copies.iter().map(|c| Vec3::from(c.foot));
    let lo = points().fold(Vec3::INFINITY, Vec3::min);
    let hi = points().fold(Vec3::NEG_INFINITY, Vec3::max);
    let reach = copies.iter().map(|c| (c.turn >> 16).max(c.width & 0xffff)).max().unwrap_or(0) as f32 * 1e-3;
    ((lo + hi) / 2., (hi - lo).length() / 2. + reach * 1.1)
}

/// The lists of one pass.
pub struct Lists {
    pub lists: [[Vec<Instance>; LODS]; COUNT],
}

/// How large a metre looks.
#[derive(Clone, Copy)]
pub enum Scale {
    /// Pixels at one metre's distance.
    Eye(f32),
    /// Pixels, everywhere the same.
    Flat(f32),
}

impl Default for Lists {
    fn default() -> Self {
        Self { lists: std::array::from_fn(|_| std::array::from_fn(|_| vec![])) }
    }
}

impl Lists {
    pub fn clear(&mut self) {
        self.lists.iter_mut().flatten().for_each(Vec::clear);
    }

    /// Not those in the `hidden` sixteenths, a bit for each [`Site::part`].
    pub fn add(&mut self, tile: &Copies, pose: &Pose, frustum: &Frustum, scale: Scale, hidden: u16) {
        let to = tile.pose.to(pose);
        if !frustum.sphere(to.transform_point3(tile.centre), tile.radius) { return; }
        for (model, chunk) in tile.chunks.iter().filter(|c| hidden >> c.1.part & 1 == 0) {
            let centre = to.transform_point3(chunk.centre);
            if !frustum.sphere(centre, chunk.radius) { continue; }
            // Nothing in it shows from here on.
            let nearest = (centre.length() - chunk.radius).max(0.1);
            let pixels = |size: f32, distance: f32| match scale {
                Scale::Eye(focal) => size * focal / distance,
                Scale::Flat(focal) => size * focal,
            };
            if pixels(chunk.radius.min(40.), nearest) < PIXELS[LODS - 1] { continue; }
            for copy in &tile.all[chunk.copies.clone()] {
                let foot = to.transform_point3(copy.foot.into());
                let size = (copy.turn >> 16).max(copy.width & 0xffff) as f32 * 1e-3;
                let seen = pixels(size, foot.length().max(0.1));
                let Some(lod) = PIXELS.iter().position(|p| seen >= *p) else { continue };
                self.lists[form(*model, (copy.width & 0xffff) as f32 * 1e-3, copy.width >> 16)][lod].push(Instance { foot: foot.to_array(), ..*copy });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::view::View;

    #[test]
    fn a_tall_neighbour_shades_the_lower_tree_from_only_one_side() {
        let site = Site::new(TileId::containing(0.8, 0.15, 16), 400.);
        let tree = |x, h| Copy { at: [x, 9000, 0], yaw: 0, height: h, width: 8300, crown: 0 };
        let copies = Copies::new(&site, &[
            (Model::TreeBroadleaf, vec![tree(4000, 9000), tree(65000, 10000)]),
            (Model::TreeConifer, vec![tree(4900, 18000)]),
        ]).unwrap();
        let sky = |i: usize| copies.all[i].turn & 255;
        assert!((2..=3).contains(&sky(0)));
        assert_eq!([sky(1), sky(2)], [0; 2]);
    }

    #[test]
    fn copies_stand_where_the_format_says_and_get_coarser_afar() {
        let id = TileId { z: 16, x: 34397, y: 23314 };
        let copy = |x: i32, y: i32| Copy { at: [x, y, 2500], yaw: 1571, height: 9000, width: 0, crown: 0 };
        let copies: Vec<_> = (0..100).map(|i| copy(i * 650, 60_000 - i * 590)).collect();
        let tile = Copies::new(&Site::new(id, 270.), &[(Model::TreeBroadleaf, copies.clone())]).unwrap();
        assert_eq!((tile.all.len(), tile.chunks.len()), (100, 3));
        let exact = id.place(0., 60_000. / 65536., 272.5);
        assert!(tile.all.iter().any(|c| (tile.pose.world(Vec3::from(c.foot).as_dvec3()) - exact).length() < 1e-3));
        assert_eq!((tile.all[0].turn >> 16, tile.all[0].width & 0xffff), (9000, 6500));

        let (lat, lon) = id.at(-0.01, 0.95);
        let view = View { pose: Pose::new(lat, lon, 274.), heading: 0.75, pitch: 0., fov: 1., size: [800, 600], above: 1.6 };
        let mut lists = Lists::default();
        lists.add(&tile, &view.pose, &Frustum::new(view.clip()), Scale::Eye(view.focal()), 0);
        let counts: Vec<_> = (0..LODS).map(|l| lists.lists[..form(1, 0., 0)].iter().map(|f| f[l].len()).sum::<usize>()).collect();
        assert!(counts[0] > 2 && counts[1] > counts[0] && counts.iter().sum::<usize>() > 80, "{counts:?}");
        // A lamp reaches over the street it looks at, west here.
        let lamp = Copies::new(&Site::new(id, 270.), &[(Model::Lamp, vec![Copy { at: [30_000, 30_000, 2500], yaw: 4712, height: 8000, width: 2000, crown: 0 }])]).unwrap();
        let pines = Copies::new(&Site::new(id, 270.), &[(Model::TreeConifer, vec![copy(0, 0), Copy { crown: 6000, ..copy(900, 0) }])]).unwrap();
        assert_eq!(pines.chunks.iter().map(|c| c.0).collect::<Vec<_>>(), [Model::TreeConifer as usize - 1, UMBRELLA]);
        let mut lit = vec![];
        lamp.lamps(&tile.pose, 0, Reach::Street, &mut lit);
        let off = lit[0].at - Vec3::from(lamp.all[0].foot);
        assert!(off.distance(Vec3::new(-1.7, 8., 0.)) < 0.02 && lit[0].toward.x < -0.99, "{off}");
        lamp.lamps(&tile.pose, 0xffff, Reach::Street, &mut lit);
        assert_eq!(lit.len(), 1);
        // A short lamp under an awning must not light up during the day.
        let foot = Copy { at: [30_000, 30_000, 0], yaw: 0, height: 3200, width: 700, crown: 0 };
        let strips = Copies::new(&Site::new(id, 270.), &[(Model::LampSuspended, vec![foot, Copy { height: 5500, width: 1200, ..foot }])]).unwrap();
        lit.clear();
        strips.lamps(&tile.pose, 0, Reach::Tunnels, &mut lit);
        assert_eq!(lit.len(), 1);
        assert_eq!(lit[0].kind, Kind::Tunnel);
        // Turned away, and far enough for whole chunks to be behind.
        let (lat, lon) = id.at(-0.5, 1.5);
        let behind = View { pose: Pose::new(lat, lon, 274.), heading: 0.75 + std::f32::consts::PI, ..view };
        lists.clear();
        lists.add(&tile, &behind.pose, &Frustum::new(behind.clip()), Scale::Eye(view.focal()), 0);
        assert!(lists.lists[..form(1, 0., 0)].iter().flatten().all(Vec::is_empty));

        // Those of a coarse tile go with the sixteenth they stand in.
        let coarse = Copies::new(&Site::new(id.ancestor(14), 270.), &[(Model::TreeBroadleaf, copies)]).unwrap();
        let count = |hidden| {
            let mut lists = Lists::default();
            let above = View { pose: Pose::new(lat, lon, 3000.), pitch: -1.57, fov: 2.8, ..view };
            lists.add(&coarse, &above.pose, &Frustum::new(above.clip()), Scale::Flat(100.), hidden);
            lists.lists.iter().flatten().map(Vec::len).sum::<usize>()
        };
        let parts: Vec<_> = (0..16).map(|i| 100 - count(1 << i)).collect();
        assert_eq!((count(0), count(u16::MAX), parts.iter().sum::<usize>()), (100, 0, 100));
        assert!(parts[12] > 15 && parts[0] == 0, "{parts:?}");
    }
}
