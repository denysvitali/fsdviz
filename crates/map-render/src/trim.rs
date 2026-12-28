//! What stands proud of a wall: sills, frames, shutters, balconies, cornices
//! and awnings, all boxes.
use crate::batch::Site;
use crate::facade::{dice, pick, Design, Facade, ARCADE, HINGED, STORES, TEXELS};
use crate::lamps::{Kind, Light, REACH};
use crate::view::Pose;
use map_format::wire::{put, take};
use glam::{Vec2, Vec3, Vec3Swizzles, Vec4};
use map_format::proto::Front;
use std::collections::HashMap;
use std::ops::Range;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Slab {
    /// The middle in steps of [`Slabs::step`], rounded down, then the way
    /// along the wall in 1/65536 of a turn.
    pub at: [i16; 3],
    pub yaw: i16,
    /// Millimetres along, up and out.
    pub size: [u16; 3],
    /// How far the top leans back, 1/65536 of a turn.
    pub slope: i16,
    /// The last has 1 for louvres and, from the second bit, quarters of a step
    /// east, up and south, two bits each.
    pub rgb: [u8; 4],
}

/// Boxes about a place.
#[derive(Clone, Default)]
pub struct Slabs {
    pub origin: Vec3,
    pub step: f32,
    pub all: Vec<Slab>,
}

const IRON: u32 = 0x2c3032;
const STONE: u32 = 0xd6cdbb;
const TIMBER: u32 = 0x6d5a48;
const COPPER: u32 = 0x5b4f47;
const GREY: u32 = 0xaaa9a4;
const CLOTH: [u32; 6] = [0xe9dfca, 0x9c2f2c, 0x3b5147, 0xd8cdb8, 0x39465a, 0xeeeae0];

/// A straight piece of a front.
#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Piece {
    at: Vec3,
    right: Vec2,
    from: f32,
    length: f32,
}

impl Piece {
    fn out(&self) -> Vec2 {
        Vec2::new(-self.right.y, self.right.x)
    }
}

/// How far a strip of unit depth reaches past a convex corner.
fn mitre(a: Option<Vec2>, b: Option<Vec2>) -> f32 {
    let (Some(a), Some(b)) = (a, b) else { return 0. };
    let turn = (a.y * b.x - a.x * b.y).atan2(a.dot(b));
    if turn > 0. { (turn / 2.).tan().min(1.) } else { 0. }
}

/// A front ready to be decorated.
struct Wall<'a> {
    pieces: &'a [Piece],
    kept: &'a Kept,
    design: &'a Design,
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Kept {
    design: Design,
    /// Which ways its neighbours round the corners run, zero without one.
    before: Vec2,
    after: Vec2,
    building: u32,
    /// No gable stands on it.
    level: u32,
    eaves: f32,
    /// Its pieces.
    first: u32,
    count: u32,
}

/// Neighbouring walls, decorated together.
#[derive(Clone)]
pub struct Block {
    pub centre: Vec3,
    pub radius: f32,
    walls: Range<usize>,
}

/// The walls of a tile, about its own place.
#[derive(Clone)]
pub struct Fronts {
    pub centre: Vec3,
    pub radius: f32,
    /// [`Design::texels`] by the facades' numbers, in rows of [`ROW`].
    pub texels: Vec<[f32; 4]>,
    /// What shows from far away: the edges of the roofs.
    pub crown: Slabs,
    pub blocks: Vec<Block>,
    walls: Vec<Kept>,
    pieces: Vec<Piece>,
}

/// Texels in a row of designs, as facade.wgsl counts.
pub const ROW: usize = 100 * TEXELS;
/// Walls within a square of this many metres share a [`Block`].
const BLOCK: f32 = 45.;

impl Fronts {
    pub fn new(facades: &[Facade], site: &Site) -> Option<Self> {
        if facades.is_empty() { return None; }
        let mut texels: Vec<[f32; 4]> = facades.iter().flat_map(|f| f.design.texels(f.eaves)).collect();
        texels.resize(texels.len().next_multiple_of(ROW), [0.; 4]);
        // Nobody comes near enough to a coarse tile to see its trims.
        if site.coarse { return Some(Self { centre: Vec3::ZERO, radius: f32::NEG_INFINITY, texels, crown: Slabs::new(Vec3::ZERO, 1.), blocks: vec![], walls: vec![], pieces: vec![] }); }
        let mut pieces: Vec<Piece> = vec![];
        let (mut starts, mut ends) = (HashMap::new(), HashMap::new());
        let corner = |f: &Facade, i: usize| (f.building, f.path[i].1[0], f.path[i].1[1]);
        let mut walls: Vec<(Vec3, Kept)> = facades.iter().map(|f| {
            let points: Vec<(f32, Vec3)> = f.path.iter().map(|(u, at)| ((u - f.path[0].0) as f32 * 0.01, site.relative(*at))).collect();
            let first = pieces.len();
            pieces.extend(points.windows(2).map(|w| {
                let d = w[1].1 - w[0].1;
                Piece { at: w[0].1, right: Vec2::new(d.x, d.z).normalize_or(Vec2::X), from: w[0].0, length: w[1].0 - w[0].0 }
            }));
            starts.insert(corner(f, 0), pieces[first].right);
            ends.insert(corner(f, f.path.len() - 1), pieces[pieces.len() - 1].right);
            let middle = &pieces[(first + pieces.len()) / 2];
            let middle = middle.at + Vec3::new(middle.right.x, 0., middle.right.y) * middle.length / 2.;
            (middle, Kept {
                design: f.design, before: Vec2::ZERO, after: Vec2::ZERO, building: f.building, level: f.level.into(), eaves: f.eaves,
                first: first as u32, count: (pieces.len() - first) as u32,
            })
        }).collect();
        for ((_, w), f) in walls.iter_mut().zip(facades) {
            w.before = ends.get(&corner(f, 0)).copied().unwrap_or_default();
            w.after = starts.get(&corner(f, f.path.len() - 1)).copied().unwrap_or_default();
        }
        let cell = |at: Vec3| [at.x, at.z].map(|v| (v / BLOCK).floor() as i32);
        walls.sort_by_key(|w| cell(w.0));
        let mut blocks: Vec<Block> = vec![];
        let mut first = 0;
        for part in walls.chunk_by(|a, b| cell(a.0) == cell(b.0)) {
            let centre = part.iter().map(|w| w.0).sum::<Vec3>() / part.len() as f32;
            let radius = part.iter().map(|w| w.0.distance(centre) + (w.1.design.length * 0.5).hypot(w.1.eaves)).fold(0., f32::max);
            blocks.push(Block { centre, radius, walls: first..first + part.len() });
            first += part.len();
        }
        let centre = blocks.iter().map(|b| b.centre).sum::<Vec3>() / blocks.len() as f32;
        let radius = blocks.iter().map(|b| b.centre.distance(centre) + b.radius).fold(0., f32::max);
        // Steps that let 16 bits reach across the tile.
        let mut out = Self { centre, radius, texels, crown: Slabs::new(centre, radius.max(100.) / 32_000.), blocks, walls: walls.into_iter().map(|w| w.1).collect(), pieces };
        let mut crown = std::mem::take(&mut out.crown);
        for w in &out.walls { crown.crown(&out.wall(w)); }
        out.crown = crown;
        Some(out)
    }

    fn wall<'a>(&'a self, kept: &'a Kept) -> Wall<'a> {
        Wall { pieces: &self.pieces[kept.first as usize..(kept.first + kept.count) as usize], kept, design: &kept.design }
    }

    /// What stands before the walls of a block, the bars of railings apart.
    /// About the same place and in the steps of [`Self::crown`].
    pub fn decorate(&self, block: &Block) -> [Vec<Slab>; 2] {
        let [mut out, mut bars] = [(); 2].map(|()| Slabs::new(self.crown.origin, self.crown.step));
        for w in &self.walls[block.walls.clone()] { out.front(&self.wall(w), &mut bars); }
        [out.all, bars.all]
    }

    /// Raises `horizon`, the tangents of how high walls stand in directions
    /// from east over south, to what is seen from `eye`.
    pub fn hide(&self, eye: Vec3, ways: &[Vec2], horizon: &mut [f32]) {
        for b in self.blocks.iter().filter(|b| b.centre.distance(eye) - b.radius < 60.) {
            for w in &self.walls[b.walls.clone()] {
                for p in &self.pieces[w.first as usize..(w.first + w.count) as usize] {
                    let from = Vec2::new(p.at.x - eye.x, p.at.z - eye.z);
                    let up = p.at.y + w.eaves - eye.y;
                    for (d, h) in ways.iter().zip(&mut *horizon) {
                        let turn = d.perp_dot(p.right);
                        if turn.abs() < 1e-4 { continue; }
                        let (away, along) = (from.perp_dot(p.right) / turn, from.perp_dot(*d) / turn);
                        if away > 0.3 && (0. ..p.length).contains(&along) { *h = h.max(up / away); }
                    }
                }
            }
        }
    }

    /// What is still needed once the GPU has its part. The walls themselves only
    /// for a tile that a viewer can be `near`: finer ones replace the others
    /// long before.
    pub fn kept(&self, near: bool) -> Self {
        let crown = Slabs { origin: self.crown.origin, step: self.crown.step, all: vec![] };
        let (blocks, walls, pieces) = if near { (self.blocks.clone(), self.walls.clone(), self.pieces.clone()) } else { Default::default() };
        Self { centre: self.centre, radius: self.radius, texels: vec![], crown, blocks, walls, pieces }
    }

    /// The light of the shops near `at`, about it, for walls about `site`.
    pub fn shops(&self, site: &Pose, at: &Pose, out: &mut Vec<Light>) {
        /// Metres of a front that one of them stands for.
        const WIDE: f32 = 5.;
        let to = site.to(at);
        for b in self.blocks.iter().filter(|b| to.transform_point3(b.centre).xz().length() - b.radius < REACH) {
            for w in self.walls[b.walls.clone()].iter().filter(|w| w.design.has(STORES)) {
                for p in &self.pieces[w.first as usize..(w.first + w.count) as usize] {
                    let (count, toward) = ((p.length / WIDE).round() as usize, p.out());
                    out.extend((0..count).map(|i| {
                        let flat = p.right * ((i as f32 + 0.5) / count as f32 * p.length) + toward * 0.4;
                        Light { at: to.transform_point3(p.at + Vec3::new(flat.x, 2.2, flat.y)), high: 2.2, toward: to.transform_vector3(Vec3::new(toward.x, 0., toward.y)).xz(), kind: Kind::Shop }
                    }).filter(|l| l.at.xz().length() < REACH));
                }
            }
        }
    }

    /// What it takes on the GPU while the viewer is far.
    pub fn bytes(&self) -> u64 {
        (self.texels.len() * 16 + self.crown.all.len() * size_of::<Slab>()) as u64
    }

    pub fn write(&self, out: &mut Vec<u8>) {
        put(out, &[self.centre.extend(self.radius), self.crown.origin.extend(self.crown.step)]);
        put(out, &self.texels);
        put(out, &self.crown.all);
        put(out, &self.blocks.iter().map(|b| b.centre.extend(b.radius)).collect::<Vec<_>>());
        put(out, &self.blocks.iter().map(|b| [b.walls.start as u32, b.walls.end as u32]).collect::<Vec<_>>());
        put(out, &self.walls);
        put(out, &self.pieces);
    }

    pub fn read(bytes: &mut &[u8]) -> Option<Self> {
        let [middle, crown]: [Vec4; 2] = take(bytes)?.try_into().ok()?;
        let (texels, all) = (take(bytes)?, take(bytes)?);
        let (spheres, ranges): (Vec<Vec4>, Vec<[u32; 2]>) = (take(bytes)?, take(bytes)?);
        let blocks = spheres.into_iter().zip(ranges).map(|(s, [a, b])| Block { centre: s.truncate(), radius: s.w, walls: a as usize..b as usize }).collect();
        let crown = Slabs { origin: crown.truncate(), step: crown.w, all };
        Some(Self { centre: middle.truncate(), radius: middle.w, texels, crown, blocks, walls: take(bytes)?, pieces: take(bytes)? })
    }
}

impl Slabs {
    fn new(origin: Vec3, step: f32) -> Self {
        Self { origin, step, all: vec![] }
    }

    /// Centre: metres along the wall, up and out from it.
    fn boxed(&mut self, w: &Wall, [u, y, out]: [f32; 3], size: [f32; 3], rgb: u32, louvre: bool, slope: f32) {
        let p = w.pieces.iter().find(|p| u < p.from + p.length).unwrap_or(&w.pieces[w.pieces.len() - 1]);
        let flat = p.right * (u - p.from) + p.out() * out;
        let at = (p.at + Vec3::new(flat.x, y, flat.y) - self.origin) / self.step;
        let fine = (at.map(f32::fract).map(|v| v.rem_euclid(1.)) * 4.).map(f32::floor);
        let turn = |a: f32| (a / std::f32::consts::TAU * 65536.).round() as i32 as i16;
        self.all.push(Slab {
            at: at.map(f32::floor).to_array().map(|v| v as i16), yaw: turn(p.right.y.atan2(p.right.x)),
            size: size.map(|v| (v * 1000.).round() as u16), slope: turn(slope),
            rgb: [(rgb >> 16) as u8, (rgb >> 8) as u8, rgb as u8, u8::from(louvre) | (fine.x as u8) << 1 | (fine.y as u8) << 3 | (fine.z as u8) << 5],
        });
    }

    fn put(&mut self, w: &Wall, at: [f32; 3], size: [f32; 3], rgb: u32) {
        self.boxed(w, at, size, rgb, false, 0.);
    }

    /// Along the whole front, mitred at its corners.
    fn strip(&mut self, w: &Wall, y: f32, [high, deep]: [f32; 2], rgb: u32) {
        for (i, p) in w.pieces.iter().enumerate() {
            let way = |i: usize| w.pieces.get(i).map(|p| p.right);
            let round = |v: Vec2| (v != Vec2::ZERO).then_some(v);
            let a = mitre(if i > 0 { way(i - 1) } else { round(w.kept.before) }, Some(p.right)) * deep;
            let b = mitre(Some(p.right), way(i + 1).or(round(w.kept.after))) * deep;
            self.put(w, [p.from + (p.length + b - a) / 2., y, deep / 2.], [p.length + a + b, high, deep], rgb);
        }
    }

    /// What shows from far away: the edge of the roof.
    fn crown(&mut self, w: &Wall) {
        let d = w.design;
        if w.kept.level == 0 || d.is(Front::Stone) && w.kept.eaves < 3. { return; }
        let palace = d.is(Front::Palace);
        if d.old() && d.storeys > 0 {
            let deep = if palace { 0.85 } else { 0.65 };
            self.strip(w, w.kept.eaves + 0.02, [0.1, deep], if palace { STONE } else { TIMBER });
            self.strip(w, w.kept.eaves + 0.09, [0.11, deep + 0.1], COPPER);
            self.strip(w, w.kept.eaves - 0.2, [0.28, 0.2], if palace { STONE } else { d.wall });
        } else {
            self.strip(w, w.kept.eaves + 0.03, [0.14, 0.12], GREY);
        }
    }

    /// The rest, but for the bars of railings, which go to `bars`.
    fn front(&mut self, w: &Wall, bars: &mut Self) {
        let d = w.design;
        if d.bays == 0 { return; }
        let roll = |n: u32, m: u32| dice(&[w.kept.building, n, m]);
        let (palace, old) = (d.is(Front::Palace), d.old());
        let eaves = w.kept.level != 0 && old && d.storeys > 0;
        if eaves {
            let step = if palace { 0.78 } else { 0.95 };
            for i in 0..((d.length - 0.65) / step).ceil().max(0.) as u32 {
                self.put(w, [0.45 + i as f32 * step, w.kept.eaves - 0.12, 0.3], [0.12, 0.18, 0.56], if palace { STONE } else { TIMBER });
            }
            // A rain pipe from the gutter, at one end of the longer walls.
            if d.length > 6. { self.put(w, [0.2, w.kept.eaves / 2., 0.09], [0.09, w.kept.eaves, 0.09], COPPER); }
        }
        if d.ground > 0. && d.storeys > 0 {
            if palace {
                self.strip(w, d.ground - 0.06, [0.2, 0.2], STONE);
                self.strip(w, d.ground - 0.23, [0.14, 0.11], STONE);
                if d.storeys > 2 { self.strip(w, d.ground + d.storey * (d.storeys - 1) as f32 - 0.05, [0.13, 0.12], STONE); }
            } else if d.has(STORES) {
                self.strip(w, d.ground - 0.05, [0.16, 0.08], GREY);
            }
        }
        let centre = |bay: u32| d.margin + (bay as f32 + 0.5) * d.pitch;
        // Rigid frames can't bend round a corner. The shader's flat ones do.
        let bent = |u: f32| w.pieces.iter().any(|p| p.from > 0. && (p.from - u).abs() < d.width + 0.1);
        // Some buildings run balconies along the whole front.
        let decks = d.is(Front::Modern) && roll(20, 0) < 0.6 && d.length > 7. && w.pieces.len() == 1;
        let every = 2 + (roll(21, 0) * 2.) as u32;
        let homes = d.ground > 0. && !d.has(STORES) && d.is(Front::Stucco);
        if homes && d.ground < 3.6 {
            for bay in 0..d.bays { self.window(w, centre(bay), d.ground * 0.3, d.high.min(d.ground * 0.5), [roll(30 + bay, 99), 1.], bent(centre(bay))); }
        }
        for row in 0..d.storeys {
            let floor = d.ground + row as f32 * d.storey;
            if decks { self.deck(w, floor, roll(22, 0) < 0.5, bars); }
            for bay in 0..d.bays {
                let u = centre(bay);
                self.window(w, u, floor + d.sill, d.high, [roll(30 + bay, row), if row + 1 < d.storeys { 0. } else { 1. }], bent(u));
                let balcony = old && !bent(u) && roll(23, 0) < if palace { 0.75 } else { 0.4 } && row + 1 < d.storeys && bay % every == every / 2;
                if balcony { self.balcony(w, u, floor, bars); }
            }
        }
        if !d.has(STORES) { return; }
        let cloth = pick(&CLOTH, roll(24, 0));
        for bay in 0..d.bays {
            let u = centre(bay);
            if old && !d.has(ARCADE) { self.put(w, [u - d.pitch / 2., d.ground / 2. - 0.2, 0.06], [0.46, d.ground - 0.4, 0.12], STONE); }
            // Neighbouring bays usually share a shop, so they share an awning.
            if !d.has(ARCADE) && d.ground > 2.9 && roll(25, bay >> 1) < 0.45 {
                let (wide, y) = (d.pitch - 0.3, d.ground * 0.74);
                self.boxed(w, [u, y, 0.6], [wide, 1.32, 0.025], cloth, false, 1.12);
                self.put(w, [u, y - 0.38, 1.19], [wide, 0.22, 0.02], cloth);
            }
        }
    }

    /// `luck`, then 1 where no pediment fits above.
    fn window(&mut self, w: &Wall, u: f32, sill: f32, high: f32, [luck, last]: [f32; 2], bent: bool) {
        let d = w.design;
        if bent || d.is(Front::Glass) || d.is(Front::Hall) { return; }
        let old = d.old();
        self.put(w, [u, sill - 0.06, 0.09], [d.width + 0.34, 0.1, 0.2], if old { STONE } else { 0xb9b8b3 });
        if !old {
            // Shading boxes over the punched windows.
            if d.is(Front::Plain) { self.put(w, [u, sill + high + 0.05, 0.05], [d.width + 0.12, 0.1, 0.1], 0xa5a5a0); }
            return;
        }
        for side in [-1., 1.] { self.put(w, [u + side * (d.width / 2. + 0.07), sill + high / 2., 0.025], [0.14, high, 0.05], STONE); }
        self.put(w, [u, sill + high + 0.08, 0.035], [d.width + 0.28, 0.16, 0.07], STONE);
        if d.is(Front::Palace) && last < 0.5 {
            self.put(w, [u, sill + high + 0.28, 0.13], [d.width + 0.6, 0.09, 0.26], STONE);
            self.put(w, [u, sill + high + 0.2, 0.07], [d.width + 0.4, 0.09, 0.14], STONE);
        }
        if !d.has(HINGED) { return; }
        // Mostly folded back on the wall. A few are pulled to.
        let closed = luck < 0.07;
        let leaf = d.width / 2.;
        for side in [-1., 1.] {
            let at = if closed { leaf / 2. } else { d.width / 2. + leaf / 2. + 0.05 };
            self.boxed(w, [u + side * at, sill + high / 2., if closed { 0.03 } else { 0.085 }], [leaf - 0.02, high, 0.045], d.shutter, true, 0.);
        }
    }

    fn balcony(&mut self, w: &Wall, u: f32, floor: f32, bars: &mut Self) {
        let d = w.design;
        let (wide, deep) = ((d.pitch * 0.92).min(d.width + 1.3), 0.85);
        self.put(w, [u, floor + 0.12, deep / 2.], [wide, 0.16, deep], STONE);
        for side in [-1., 1.] {
            self.put(w, [u + side * wide * 0.36, floor - 0.12, 0.24], [0.16, 0.34, 0.48], STONE);
            let end = u + side * (wide / 2. - 0.03);
            self.put(w, [end, floor + 1.14, deep / 2.], [0.045, 0.045, deep], IRON);
            for k in 0..6 { bars.put(w, [end, floor + 0.66, 0.08 + k as f32 * 0.14], [0.018, 0.94, 0.018], IRON); }
        }
        self.put(w, [u, floor + 1.14, deep - 0.03], [wide, 0.05, 0.055], IRON);
        self.put(w, [u, floor + 0.28, deep - 0.03], [wide, 0.03, 0.03], IRON);
        let count = (wide / 0.13).round() as u32;
        for k in 0..=count { bars.put(w, [u - wide / 2. + k as f32 * wide / count as f32, floor + 0.66, deep - 0.03], [0.018, 0.94, 0.018], IRON); }
    }

    /// A balcony along the whole front.
    fn deck(&mut self, w: &Wall, floor: f32, glazed: bool, bars: &mut Self) {
        let (wide, middle) = (w.design.length - 0.6, w.design.length / 2.);
        self.put(w, [middle, floor + 0.02, 0.6], [wide, 0.18, 1.2], 0xd5d4cf);
        if glazed {
            self.put(w, [middle, floor + 0.6, 1.17], [wide, 0.88, 0.03], 0xa9babd);
            self.put(w, [middle, floor + 1.08, 1.17], [wide, 0.05, 0.06], 0x8f9699);
        } else {
            for k in 1..=6 { bars.put(w, [middle, floor + 0.12 + k as f32 * 0.155, 1.17], [wide, 0.03, 0.03], IRON); }
        }
        let posts = (wide / 4.).round().max(1.) as u32;
        for k in 0..=posts { self.put(w, [0.3 + k as f32 * wide / posts as f32, floor + 0.6, 1.14], [0.05, 1., 0.05], IRON); }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_format::TileId;

    #[test]
    fn boxes_line_a_wall_on_its_outer_side() {
        let site = Site::new(TileId { z: 16, x: 34397, y: 23314 }, 270.);
        // From west to east, so it faces south.
        let design = Design {
            front: Front::Palace as i32, length: 12., ground: 4.3, storey: 3.5, storeys: 3, margin: 0.55, bays: 3, pitch: 3.6, width: 1.15, high: 2., sill: 0.75,
            shutter: 0x3d5445, bits: HINGED | STORES, ..Default::default()
        };
        let facade = |a: [i32; 3], b: [i32; 3]| Facade { building: 0, path: vec![(0, a), (1200, b)], base: 0, eaves: 15., level: true, design };
        let made = Fronts::new(&[facade([32_000, 32_000, 0], [33_850, 32_000, 0]), facade([33_850, 32_000, 0], [33_850, 30_150, 0])], &site).unwrap();
        // Three strips to a wall, past the corner by their depth.
        assert_eq!((made.crown.all.len(), made.crown.all[0].size, made.texels.len()), (6, [12_850, 100, 850], ROW));
        let mut bytes = vec![];
        made.write(&mut bytes);
        let mut rest = &bytes[..];
        let read = Fronts::read(&mut rest).unwrap();
        assert!(rest.is_empty());
        let (mut near, mut bars) = (Slabs::new(read.crown.origin, read.crown.step), Slabs::new(read.crown.origin, read.crown.step));
        near.front(&read.wall(&read.walls[0]), &mut bars);
        assert!(near.all.len() > 60, "{}", near.all.len());
        assert_eq!(read.blocks.iter().map(|b| read.decorate(b)[0].len()).sum::<usize>(), 2 * near.all.len());
        // One of the two faces south, from its line on.
        let line = site.relative([32_925, 32_000, 0]) - near.origin;
        let place = |s: &Slab| Vec3::from_array(std::array::from_fn(|k| (f32::from(s.at[k]) + f32::from(s.rgb[3] >> (1 + 2 * k) & 3) / 4.) * near.step)) - line;
        let faces = |south: bool| near.all.iter().chain(&bars.all).filter(|s| (s.yaw.unsigned_abs() < 99) == south).count();
        assert!(faces(true) > 60);
        assert!(near.all.iter().chain(&bars.all).filter(|s| s.yaw.unsigned_abs() < 99).all(|s| (-0.01..1.3).contains(&place(s).z) && place(s).x.abs() < 6.5));
        // It hides the sky from the south, not from the north-west.
        let mut horizon = [0.; 2];
        read.hide(site.relative([32_925, 32_000, 1600]) + Vec3::Z * 10., &[Vec2::NEG_Y, Vec2::Y], &mut horizon);
        assert!((horizon[0] - 1.34).abs() < 0.02 && horizon[1] == 0., "{horizon:?}");
    }
}
