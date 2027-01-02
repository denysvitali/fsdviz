//! Planned decks to triangles, in metres about the anchor (east, north, up).
use super::ends::GIRDER;
use super::{Deck, Kind, Station, Works};
use glam::{Vec2, Vec3};

/// Vertices for everything raised around the car. Farther decks are left
/// out past it. An interchange with five levels of ramps needs a third.
pub const MAX_VERTICES: usize = 72 * 1024;
/// Slab, girders below it, parapet over its edge and the rail on top.
pub const SLAB: f32 = 0.5;
const BEAM: [f32; 2] = [0.36, 0.88];
const PARAPET: [f32; 2] = [0.42, 0.83];
const RAIL: f32 = 0.73;
const COLUMN: f32 = 0.55;
/// What stands on the ground goes this far in, metres: bridges.wgsl puts it
/// where that is.
const FOOT: f32 = -0.3;
/// The soft shade reaches this far past an edge, metres.
const SHADE: f32 = 7.;
/// Past any real half width: the side runs on into a neighbouring deck.
pub const OPEN: f32 = 100.;

#[derive(Clone, Copy, Debug, bytemuck::Pod, bytemuck::Zeroable)]
#[repr(C)]
pub struct Vertex {
    pub position: [f32; 3],
    /// The shade keeps the way across the deck here.
    pub normal: [i8; 4],
    /// Metres along and across the deck, right positive. A rail has its height.
    pub local: [f32; 2],
    /// Half width on this side and height of the surface here.
    pub size: [f32; 2],
    /// Slot, then the finish from bit 8 (bridges.wgsl).
    pub kind: u32,
}

#[derive(Clone, Copy, PartialEq, Debug)]
#[repr(u8)]
pub enum Finish {
    Concrete,
    Asphalt,
    Railway,
    Rail,
    Shade,
    Edge,
    Column,
    Steel,
    Glass,
    /// Steel across the road.
    Roof,
    /// Our own lanes and the footways beside them.
    Laid,
    /// The inside of a tunnel, and the lamps on it.
    Lining,
    Lamp,
}

#[derive(Default)]
pub struct Mesh {
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
    /// The first indices are the shade, drawn on its own, up to here. Then
    /// the lanes we drive on, which our paint lies on.
    pub shade: u32,
    pub laid: u32,
}

pub struct Builder<'a> {
    pub out: &'a mut Mesh,
    pub slot: u32,
}

/// A corner: where, metres along and across, half width there and surface.
type Corner = (Vec3, [f32; 2], [f32; 2]);

impl Builder<'_> {
    /// Four corners, counterclockwise from outside.
    pub fn face(&mut self, corners: [Corner; 4], finish: Finish, normal: Option<Vec3>) {
        let [a, b, c, d] = corners.map(|c| c.0);
        let Some(normal) = normal.or_else(|| (c - a).cross(d - b).try_normalize()) else { return };
        let base = self.out.vertices.len() as u32;
        let n = (normal * 127.).round();
        self.out.vertices.extend(corners.map(|(p, local, size)| Vertex {
            position: p.to_array(), normal: [n.x as i8, n.y as i8, n.z as i8, 0], local, size, kind: self.slot | (finish as u32) << 8,
        }));
        self.out.indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    /// The four sides of a steel member from `a` to `c`, so wide and high.
    pub fn beam(&mut self, a: Vec3, c: Vec3, [width, height]: [f32; 2], finish: Finish) {
        let Some(along) = (c - a).try_normalize() else { return };
        let across = along.cross(Vec3::Z).try_normalize().unwrap_or(Vec3::X) * (width * 0.5);
        let up = across.cross(along).normalize_or_zero() * (height * 0.5);
        let ring = [across - up, across + up, -across + up, -across - up];
        for k in 0..4 {
            let (p, q) = (ring[k], ring[(k + 1) % 4]);
            self.face([a + p, c + p, c + q, a + q].map(|v| (v, [0.; 2], [OPEN, a.z.max(c.z)])), finish, None);
        }
    }

    /// A band between two cross-sections: `from` and `to` are metres across
    /// (as shares of each side's own width would tear at a neighbour) and
    /// height against the surface, seen from their left.
    fn band(&mut self, [s, t]: [&Station; 2], from: impl Fn(&Station) -> [f32; 2], to: impl Fn(&Station) -> [f32; 2], finish: Finish) {
        let corner = |s: &Station, [x, up]: [f32; 2], v: f32| -> Corner {
            // All four are of one side. The seam in the middle overlaps the
            // other, which may run on into a neighbour.
            let k = usize::from(from(s)[0] + to(s)[0] > 0.);
            let half = if s.meets[k] { OPEN } else { s.half[k] };
            ((s.at + s.side * x).extend(s.top + up), [s.along, if finish == Finish::Rail { v } else { x }], [half, s.top])
        };
        self.face([corner(s, from(s), 0.), corner(t, from(t), 0.), corner(t, to(t), 1.), corner(s, to(s), 1.)], finish, None);
    }
}

impl Builder<'_> {
    /// One side of a deck from its middle to its edge, seen from above or below.
    fn half(&mut self, pair: [&Station; 2], side: usize, up: f32, over: bool, finish: Finish) {
        // Winding: the right half runs outwards, the left inwards. They
        // overlap, or the ground shows through the seam.
        let (inner, outer) = (move |_: &Station| [if side == 0 { 0.01 } else { -0.01 }, up], move |s: &Station| [edge(s, side), up]);
        if (side == 1) == over { self.band(pair, outer, inner, finish) } else { self.band(pair, inner, outer, finish) }
    }
}

/// Metres across of a side's edge, left negative.
fn edge(s: &Station, k: usize) -> f32 {
    if k == 0 { -s.half[0] } else { s.half[1] }
}

impl Works {
    pub fn mesh(&self) -> Mesh {
        let mut out = Mesh::default();
        for (k, deck) in self.decks.iter().enumerate() {
            let mut b = Builder { out: &mut out, slot: 0 };
            deck.pairs(k, |slot, pair| {
                b.slot = slot;
                shade(&mut b, pair);
            });
        }
        for g in &self.galleries { g.film(&mut Builder { out: &mut out, slot: 0 }); }
        out.shade = out.indices.len() as u32;
        for (k, deck) in self.decks.iter().enumerate().filter(|(_, d)| d.laid) {
            let mut b = Builder { out: &mut out, slot: 0 };
            deck.pairs(k, |slot, pair| {
                b.slot = slot;
                for side in [0, 1] { b.half(pair, side, 0., true, Finish::Laid); }
            });
        }
        out.laid = out.indices.len() as u32;
        for g in &self.galleries { g.frame(&mut Builder { out: &mut out, slot: 0 }); }
        for t in self.linings() { t.mesh(&mut Builder { out: &mut out, slot: 0 }); }
        for (k, deck) in self.decks.iter().enumerate() {
            let before = (out.vertices.len(), out.indices.len());
            deck.mesh(k, &self.spare, &mut out);
            if out.vertices.len() > MAX_VERTICES {
                out.vertices.truncate(before.0);
                out.indices.truncate(before.1);
                break;
            }
        }
        out
    }
}

impl Deck {
    /// Neighbouring cross-sections with the slot of their part.
    fn pairs(&self, k: usize, mut visit: impl FnMut(u32, [&Station; 2])) {
        for (i, w) in self.stations.windows(2).enumerate() {
            let part = if i < self.mapped.start { 1 } else if i + 1 >= self.mapped.end { 2 } else { 0 };
            visit((3 * k + part) as u32, [&w[0], &w[1]]);
        }
    }

    fn mesh(&self, k: usize, spare: &[Vec2], out: &mut Mesh) {
        let mut b = Builder { out, slot: 0 };
        let top = match self.kind { Kind::Railway => Finish::Railway, _ => Finish::Asphalt };
        let mut wall = None;
        self.pairs(k, |slot, pair| {
            b.slot = slot;
            let solid = pair[0].solid;
            // The abutment where the walls begin or end.
            if wall.is_some_and(|w| w != solid) { cap(&mut b, pair[0], solid); }
            wall = Some(solid);
            for side in [0, 1] {
                let x = move |s: &Station| edge(s, side);
                if !self.laid { b.half(pair, side, 0., true, top); }
                if !solid { b.half(pair, side, -SLAB, false, Finish::Concrete); }
                let girder = if side == 0 { -GIRDER } else { GIRDER } * self.half;
                if !solid && pair.iter().all(|s| s.half[side] >= GIRDER * self.half) {
                    let (l, r) = (girder - BEAM[0], girder + BEAM[0]);
                    let (hi, lo) = (-SLAB, -SLAB - BEAM[1]);
                    b.band(pair, move |_| [l, hi], move |_| [l, lo], Finish::Concrete);
                    b.band(pair, move |_| [l, lo], move |_| [r, lo], Finish::Concrete);
                    b.band(pair, move |_| [r, lo], move |_| [r, hi], Finish::Concrete);
                }
                if pair.iter().any(|s| s.meets[side]) { continue; }
                let out = if side == 0 { -1. } else { 1. };
                let at = move |s: &Station, d: f32, up: f32| [x(s) + out * d, up];
                let whole = [*pair[0], *pair[1]];
                let parts = if self.gaps[side].is_empty() { vec![whole] } else { between(pair, &self.gaps[side]) };
                let mut strip = |from: [f32; 2], to: [f32; 2], finish| {
                    let (f, t) = if side == 1 { (from, to) } else { (to, from) };
                    for [p, q] in &parts { b.band([p, q], move |s| at(s, f[0], f[1]), move |s| at(s, t[0], t[1]), finish); }
                };
                let (inner, outer, crest) = (-0.32, 0.12, PARAPET[0]);
                strip([outer, -PARAPET[1]], [outer, crest], Finish::Edge);
                strip([outer, crest], [inner, crest], Finish::Edge);
                strip([inner, crest], [inner, -0.02], Finish::Edge);
                strip([inner, -PARAPET[1]], [outer, -PARAPET[1]], Finish::Edge);
                for (from, to) in [(crest, crest + RAIL), (crest + RAIL, crest)] { strip([-0.1, from], [-0.1, to], Finish::Rail); }
                if solid {
                    // Down into the ground, whatever the height.
                    let foot = move |s: &Station| [x(s), FOOT - s.top.max(0.)];
                    let head = move |s: &Station| [x(s), -0.05];
                    if side == 1 { b.band(pair, foot, head, Finish::Concrete) } else { b.band(pair, head, foot, Finish::Concrete) }
                }
            }
        });
        // An end without a ramp shows its cross-section.
        b.slot = 3 * k as u32;
        for (i, e) in [(0, 0), (self.stations.len() - 1, 1)] {
            if self.cut[e] || self.stations[i].top < 1. { continue; }
            end(&mut b, &self.stations[i], e == 0);
            if self.abutment[e] { [true, false].iter().for_each(|&side| cap(&mut b, &self.stations[i], side)); }
        }
        for &(at, top) in self.columns.iter().filter(|c| !spare.contains(&c.0)) { column(&mut b, at, top); }
    }
}

/// What is left of a stretch of deck between gaps.
fn between([s, t]: [&Station; 2], gaps: &[[f32; 2]]) -> Vec<[Station; 2]> {
    let long = (t.along - s.along).max(1e-3);
    let at = |along: f32| {
        let k = (along - s.along) / long;
        Station { at: s.at.lerp(t.at, k), side: s.side.lerp(t.side, k), along, half: [0, 1].map(|i| s.half[i] + (t.half[i] - s.half[i]) * k), top: s.top + (t.top - s.top) * k, ..*s }
    };
    let (mut from, mut out) = (s.along, vec![]);
    for g in gaps.iter().filter(|g| g[1] > s.along && g[0] < t.along) {
        if g[0] > from { out.push([at(from), at(g[0])]); }
        from = g[1];
    }
    if from < t.along { out.push([at(from), at(t.along)]); }
    out
}

/// The wall across the deck under one cross-section.
fn cap(b: &mut Builder, s: &Station, solid: bool) {
    let corner = |x: f32, up: f32| -> Corner { ((s.at + s.side * x).extend(up), [x, up], [OPEN, s.top]) };
    let (l, r, hi) = (-s.half[0], s.half[1], s.top - 0.02);
    // It faces the open span: back along the deck where walls begin.
    let (l, r) = if solid { (l, r) } else { (r, l) };
    b.face([corner(l, FOOT), corner(r, FOOT), corner(r, hi), corner(l, hi)], Finish::Concrete, None);
}

fn end(b: &mut Builder, s: &Station, start: bool) {
    let corner = |x: f32, up: f32| -> Corner { ((s.at + s.side * x).extend(up), [x, up], [OPEN, s.top]) };
    let (l, r) = if start { (-s.half[0], s.half[1]) } else { (s.half[1], -s.half[0]) };
    b.face([corner(l, s.top - SLAB), corner(r, s.top - SLAB), corner(r, s.top), corner(l, s.top)], Finish::Concrete, None);
}

fn column(b: &mut Builder, at: Vec2, top: f32) {
    let ring: [Vec2; 8] = std::array::from_fn(|i| Vec2::from_angle(std::f32::consts::FRAC_PI_4 * i as f32) * COLUMN);
    let hi = top - SLAB - BEAM[1] + 0.05;
    for i in 0..8 {
        let (p, q) = (ring[i], ring[(i + 1) % 8]);
        let corner = |v: Vec2, up: f32, u: usize| -> Corner { ((at + v).extend(up), [u as f32 * 0.43, up], [OPEN, top]) };
        b.face([corner(p, FOOT, i), corner(q, FOOT, i + 1), corner(q, hi, i + 1), corner(p, hi, i)], Finish::Column, None);
    }
}

/// The ground under a deck, out to where its shade ends. Two that overlapped
/// would leave a dark line.
pub fn shade(b: &mut Builder, [s, t]: [&Station; 2]) {
    if s.solid || s.top < 2. { return; }
    let side = s.side.extend(0.);
    for k in [0, 1] {
        let out = if k == 0 { -1. } else { 1. };
        let corner = |s: &Station, far: bool| -> Corner {
            let half = if s.meets[k] { OPEN } else { s.half[k] };
            let x = if !far { 0. } else if s.meets[k] { s.half[k] - s.laps[k] } else { s.half[k] + SHADE };
            let at = s.at + s.side * (out * x);
            (at.extend(0.055), [s.along, out * x], [half, s.top])
        };
        let (a, z) = (k == 0, k == 1);
        // Counterclockwise from above on either side.
        b.face([corner(s, z), corner(t, z), corner(t, a), corner(s, a)], Finish::Shade, Some(side));
    }
}
