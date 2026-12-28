//! A tile's meshes as the vertex shader reads them. Pure, so it can run
//! before the frame that uploads.
use crate::batch::{Copies, Site};
use crate::facade::{facades, Facade};
use crate::trim::Fronts;
use map_format::wire::{put, take};
use glam::Vec3;
use map_format::mesh::{Copy, Triangles};
use map_format::proto::{Material, Model};
use map_format::{geo::TileId, RENDER_EXTENT};
use std::collections::HashMap;
use std::f32::consts::PI;
use std::ops::Range;

/// 20 bytes, unpacked by `place` and `vs_tile` in tile.wgsl:
///
/// | word | low bits first |
/// |---|---|
/// | 0, 1 | x and y: 20 bits each in tile units from [`WEST`], then 12 bits each of h |
/// | 2 | normal: 10 + 10 bits octahedral, material: 5, the sixteenth it goes with ([`Site::part`]): 4 |
/// | 3 | rgb. Facades: their number in the tile |
/// | 4 | facades: 16 bits of centimetres along, 16 of those from 10 m below its base. Asphalt, paving and kerbs: the street's way in 1/65536 of half a turn, then centimetres to its kerb |
pub type Vertex = [u32; 5];

/// Tile units west and north of the tile that still fit, and metres below its
/// base.
const WEST: i32 = 7 << 16 | 1 << 15;
const DEEP: i32 = 1 << 22;

/// Drawn before the ground, which they mostly hide. Facades come first.
fn built(material: Material) -> bool {
    use Material::*;
    matches!(material, Wall | RoofTile | RoofFlat | Concrete | Rail | TunnelLining | Metal)
}

/// A tile ready for [`crate::MapRenderer::upload`].
pub struct Packed {
    pub(crate) id: TileId,
    pub(crate) base: f64,
    /// Holds, as the GPU wants them, [`Vertex`] by [`Vertex`] and the indices:
    /// facades first, from the `built`th on other solids, from the `ground`th
    /// on what lies on the ground.
    pub(crate) blob: Vec<u8>,
    pub(crate) vertices: Range<usize>,
    pub(crate) indices: Range<usize>,
    pub(crate) built: u32,
    pub(crate) ground: u32,
    /// Lowest and highest corner in tile units and millimetres.
    pub(crate) bounds: [[i32; 3]; 2],
    pub(crate) copies: Option<Copies>,
    pub(crate) fronts: Option<Fronts>,
}

impl Packed {
    pub fn new(id: TileId, base_cm: i32, meshes: Vec<(Material, Triangles)>, instances: &[(Model, Vec<Copy>)]) -> Self {
        let metres = (id.metres() / RENDER_EXTENT) as f32;
        let lanes = Lanes::new(meshes.iter().filter(|m| m.0 == Material::Kerb).map(|m| &m.1), metres);
        let base = f64::from(base_cm) * 0.01;
        let site = Site::new(id, base);
        let mut out = Vertices { lanes, site, all: Vec::with_capacity(meshes.iter().map(|m| m.1.vertices.len()).sum()), bounds: [[i32::MAX; 3], [i32::MIN; 3]], facades: vec![] };
        let mut indices: Vec<u32> = Vec::with_capacity(meshes.iter().map(|m| m.1.indices.len()).sum());
        let (mut solids, mut ground) = (0, 0);
        for pass in 0..3 {
            let turn = |m| if m == Material::Facade { 0 } else if built(m) { 1 } else { 2 };
            for (material, mesh) in meshes.iter().filter(|m| turn(m.0) == pass) {
                let first = out.all.len() as u32;
                indices.extend(out.mesh(*material, mesh, metres).iter().map(|i| first + i));
            }
            if pass == 0 { solids = indices.len() as u32; }
            if pass < 2 { ground = indices.len() as u32; }
        }
        // Tens of megabytes: gone before the next as large.
        drop(meshes);
        let middle = out.all.len() * size_of::<Vertex>();
        let mut blob: Vec<u8> = Vec::with_capacity(middle + indices.len() * 4);
        blob.extend_from_slice(bytemuck::cast_slice(&out.all));
        out.all = vec![];
        blob.extend_from_slice(bytemuck::cast_slice(&indices));
        drop(indices);
        Self { id, base, vertices: 0..middle, indices: middle..blob.len(), blob, built: solids, ground, bounds: out.bounds, copies: Copies::new(&site, instances), fronts: Fronts::new(&out.facades, &site) }
    }

    pub fn id(&self) -> TileId {
        self.id
    }

    /// What it takes on the GPU, and of memory but for a little.
    pub fn bytes(&self) -> u64 {
        (self.vertices.len() + self.indices.len()) as u64 + self.copies.as_ref().map_or(0, Copies::bytes) + self.fronts.as_ref().map_or(0, Fronts::bytes)
    }

    /// For [`Self::read`], in another memory of the same program.
    pub fn write(&self, out: &mut Vec<u8>) {
        put(out, &[u32::from(self.id.z), self.id.x, self.id.y, self.built, self.ground, u32::from(self.copies.is_some()) | u32::from(self.fronts.is_some()) << 1, self.vertices.len() as u32, self.indices.len() as u32]);
        put(out, &[self.base]);
        put(out, &self.bounds);
        if let Some(copies) = &self.copies { copies.write(out); }
        if let Some(fronts) = &self.fronts { fronts.write(out); }
        // Growing by itself would double tens of megabytes.
        out.reserve_exact(self.vertices.len() + self.indices.len());
        out.extend_from_slice(&self.blob[self.vertices.clone()]);
        out.extend_from_slice(&self.blob[self.indices.clone()]);
    }

    /// Keeps the bytes, in which it starts at `at` and ends at the end.
    pub fn read(blob: Vec<u8>, at: usize) -> Option<Self> {
        let mut rest = blob.get(at..)?;
        let [z, x, y, built, ground, more, vertices, indices] = take(&mut rest)?.try_into().ok()?;
        let [base] = take(&mut rest)?.try_into().ok()?;
        let bounds = take(&mut rest)?.try_into().ok()?;
        let copies = if more & 1 != 0 { Some(Copies::read(&mut rest)?) } else { None };
        let fronts = if more & 2 != 0 { Some(Fronts::read(&mut rest)?) } else { None };
        let start = blob.len() - rest.len();
        let middle = start + vertices as usize;
        (rest.len() == vertices as usize + indices as usize).then_some(())?;
        Some(Self { id: TileId::new(u8::try_from(z).ok()?, x, y)?, base, vertices: start..middle, indices: middle..blob.len(), blob, built, ground, bounds, copies, fronts })
    }
}

struct Vertices {
    lanes: Lanes,
    site: Site,
    all: Vec<Vertex>,
    bounds: [[i32; 3]; 2],
    facades: Vec<Facade>,
}

/// A vertex to send: which of the mesh, its sixteenth and millimetres down.
type Sent = (u32, u32, i32);

/// What to send of a mesh so that each sixteenth can go: a vertex on the edge
/// between two is sent for either.
fn parted(material: Material, mesh: &Triangles, site: &Site, metres: f32) -> (Vec<Sent>, Vec<u32>) {
    if !site.coarse { return ((0..mesh.vertices.len() as u32).map(|i| (i, 0, 0)).collect(), mesh.indices.clone()); }
    let middle = |all: &mut dyn ExactSizeIterator<Item = [i32; 3]>| {
        let n = all.len().max(1) as i64;
        site.part(all.fold([0; 2], |s, at| [s[0] + i64::from(at[0]), s[1] + i64::from(at[1])]).map(|v| (v / n) as i32))
    };
    let mut first = 0;
    let homes: Vec<Option<u32>> = mesh.runs.iter().flat_map(|r| {
        let all = &mesh.vertices[first..first + r.vertices as usize];
        first += all.len();
        // Older maps don't say. There each run of walls is a building.
        let walls = matches!(material, Material::Facade | Material::Wall);
        let home = r.part.checked_sub(1).or_else(|| walls.then(|| middle(&mut all.iter().map(|v| v.at))));
        std::iter::repeat_n(home, all.len())
    }).collect();
    let (mut out, mut indices) = (vec![], Vec::with_capacity(mesh.indices.len()));
    // Where each vertex was sent last.
    let mut sent = vec![(u32::MAX, 0); mesh.vertices.len()];
    let ground = !built(material) && material != Material::Facade;
    let drop = (metres * RENDER_EXTENT as f32 / 128. * 1000.) as i32;
    for t in mesh.indices.chunks_exact(3) {
        let at = [t[0], t[1], t[2]].map(|i| mesh.vertices[i as usize].at);
        let part = homes[t[0] as usize].unwrap_or_else(|| middle(&mut at.into_iter())) & 15;
        let ids = [t[0], t[1], t[2]].map(|i| {
            let last = &mut sent[i as usize];
            if last.0 != part {
                *last = (part, out.len() as u32);
                out.push((i, part, 0));
            }
            last.1
        });
        indices.extend(ids);
        // Along the edges between sixteenths it goes down a little, or one saw
        // through where the finer tile next to it lies lower.
        for (i, j) in [(0, 1), (1, 2), (2, 0)] {
            let inner = |k: usize| at[i][k] == at[j][k] && at[i][k] & 0x3fff == 0 && (1..4).contains(&(at[i][k] >> 14));
            if !ground || !inner(0) && !inner(1) { continue; }
            let low = out.len() as u32;
            out.extend([i, j].map(|k| (t[k], part, drop)));
            indices.extend([ids[i], low, low + 1, ids[i], low + 1, ids[j]]);
        }
    }
    (out, indices)
}

impl Vertices {
    /// Returns the indices, from its own first vertex on.
    fn mesh(&mut self, material: Material, mesh: &Triangles, metres: f32) -> Vec<u32> {
        let normals = normals(mesh, metres, !built(material) && !matches!(material, Material::Facade | Material::Kerb));
        let first = self.facades.len() as u32;
        let (mut fronts, of) = if material == Material::Facade { facades(mesh) } else { Default::default() };
        let colours: Vec<u32> = mesh.runs.iter().flat_map(|r| std::iter::repeat_n(r.rgb & 0xff_ffff, r.vertices as usize)).collect();
        let (sent, indices) = parted(material, mesh, &self.site, metres);
        for (i, part, down) in sent {
            let i = i as usize;
            let v = &mesh.vertices[i];
            for (k, at) in v.at.iter().enumerate() {
                self.bounds[0][k] = self.bounds[0][k].min(*at);
                self.bounds[1][k] = self.bounds[1][k].max(*at);
            }
            let [x, y] = [v.at[0], v.at[1]].map(|c| (c.saturating_add(WEST)).clamp(0, (1 << 20) - 1) as u32);
            let h = v.at[2].saturating_add(DEEP).saturating_sub(down).clamp(0, (1 << 24) - 1) as u32;
            let rgb = colours.get(i).copied().unwrap_or_default();
            let lane = if matches!(material, Material::Asphalt | Material::Paving | Material::Kerb | Material::PaintWhite | Material::PaintYellow | Material::PaintRed) { self.lanes.at([v.at[0], v.at[1]]) } else { 0 };
            let (look, along) = of.get(i).map_or((rgb, lane), |&f| {
                let front = &fronts[f as usize];
                let cm = |v: i32| v.clamp(0, 0xffff) as u32;
                (first + f, cm(v.uv[0] - front.path[0].0) | cm(v.uv[1] - front.base + 1000) << 16)
            });
            self.all.push([
                x | h << 20,
                y | (h >> 12) << 20,
                octahedral(normals[i]) | (material as u32) << 20 | part << 25,
                look,
                along,
            ]);
        }
        self.facades.append(&mut fronts);
        indices
    }
}

/// A place on a kerb, its own way, and the name of the street's.
#[derive(Clone, Copy)]
struct Point {
    at: [f32; 2],
    way: [f32; 2],
    name: u32,
}

/// Which way the kerbs run, so that slabs follow the street.
struct Lanes {
    /// Of a few directions, in 1/65536 of half a turn from east to south, that
    /// of the kerbs through each cell.
    cells: HashMap<[i32; 2], Vec<Point>>,
    metres: f32,
}

impl Lanes {
    /// Metres of a cell, and between the points kept of a kerb.
    const CELL: f32 = 8.;
    const STEP: f32 = 2.;

    fn new<'a>(kerbs: impl Iterator<Item = &'a Triangles>, metres: f32) -> Self {
        // The upright faces, by their longest edge: where from, how, how far.
        let mut edges: Vec<([f32; 2], f32, f32)> = kerbs.flat_map(|mesh| mesh.indices.chunks_exact(3).filter_map(move |t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.vertices[i as usize].at);
            let d = |p: [i32; 3], q: [i32; 3]| [(q[0] - p[0]) as f32 * metres, (q[1] - p[1]) as f32 * metres];
            let (u, v) = (d(a, b), d(a, c));
            let (from, d) = [(a, u), (a, v), (b, d(b, c))].into_iter().max_by(|a, b| a.1[0].hypot(a.1[1]).total_cmp(&b.1[0].hypot(b.1[1])))?;
            let long = d[0].hypot(d[1]);
            ((u[0] * v[1] - u[1] * v[0]).abs() < 0.02 * long && long > 0.3).then(|| ([from[0] as f32 * metres, from[1] as f32 * metres], d[1].atan2(d[0]), long))
        })).collect();
        // One bend of a curve would shift the slabs beyond it. The longest
        // kerbs name the few directions that all others take.
        edges.sort_by(|a, b| b.2.total_cmp(&a.2).then(a.1.total_cmp(&b.1)));
        let mut ways: Vec<f32> = vec![];
        let mut cells: HashMap<[i32; 2], Vec<Point>> = HashMap::new();
        for (from, angle, long) in edges {
            let off = |w: &f32| (angle - w).sin().abs();
            let way = match ways.iter().copied().min_by(|a, b| off(a).total_cmp(&off(b))) {
                Some(w) if off(&w) < 0.12 => w,
                _ => { ways.push(angle); angle }
            };
            let name = ((way / PI).rem_euclid(1.) * 65536.) as u32 & 0xffff;
            let (sin, cos) = angle.sin_cos();
            for k in 0..=(long / Self::STEP) as i32 {
                let p = [from[0] + cos * k as f32 * Self::STEP, from[1] + sin * k as f32 * Self::STEP];
                cells.entry(p.map(|v| (v / Self::CELL).floor() as i32)).or_default().push(Point { at: p, way: [cos, sin], name });
            }
        }
        Self { cells, metres }
    }

    fn at(&self, at: [i32; 2]) -> u32 {
        let p = at.map(|v| v as f32 * self.metres);
        let [x, y] = p.map(|v| (v / Self::CELL).floor() as i32);
        // The nearest within two cells.
        (-2..=2).flat_map(|i| (-2..=2).map(move |j| [x + i, y + j])).filter_map(|c| self.cells.get(&c)).flatten()
            .map(|q| ([p[0] - q.at[0], p[1] - q.at[1]], q)).min_by(|a, b| a.0[0].hypot(a.0[1]).total_cmp(&b.0[0].hypot(b.0[1])))
            // Beside the line, not to the point.
            .map_or(0xffff << 16, |(d, q)| q.name | (((d[0] * q.way[1] - d[1] * q.way[0]).abs() * 100.).min(65535.) as u32) << 16)
    }
}

/// Area-weighted, x east, y up, z south. On the `ground`, steep faces are the
/// skirts that hide gaps and don't bend the light.
fn normals(mesh: &Triangles, metres: f32, ground: bool) -> Vec<Vec3> {
    let mut out = vec![Vec3::ZERO; mesh.vertices.len()];
    for t in mesh.indices.chunks_exact(3) {
        let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.vertices[i as usize].at);
        let edge = |p: [i32; 3]| Vec3::new((p[0].wrapping_sub(a[0])) as f32 * metres, (p[2].wrapping_sub(a[2])) as f32 * 1e-3, (p[1].wrapping_sub(a[1])) as f32 * metres);
        let n = edge(b).cross(edge(c));
        if ground && n.y < n.length() * 0.05 { continue; }
        for &i in t { out[i as usize] += n; }
    }
    for n in &mut out { *n = n.normalize_or(Vec3::Y); }
    out
}

fn octahedral(n: Vec3) -> u32 {
    let n = n / (n.x.abs() + n.y.abs() + n.z.abs());
    let sign = |v: f32| if v < 0. { -1. } else { 1. };
    let (x, z) = if n.y < 0. { ((1. - n.z.abs()) * sign(n.x), (1. - n.x.abs()) * sign(n.z)) } else { (n.x, n.z) };
    let bits = |v: f32| ((v * 0.5 + 0.5) * 1023.).round() as u32;
    bits(x) | bits(z) << 10
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_format::mesh;
    use map_format::proto::Run;

    const TILE: TileId = TileId { z: 16, x: 34397, y: 23314 };

    fn vertex(x: i32, y: i32, h: i32, uv: [i32; 2]) -> mesh::Vertex {
        mesh::Vertex { at: [x, y, h], uv }
    }

    fn unpack(v: Vertex) -> ([i32; 3], Vec3) {
        let [x, y] = [v[0], v[1]].map(|w| (w & 0xf_ffff) as i32 - WEST);
        let n = [v[2] & 1023, v[2] >> 10 & 1023].map(|b| b as f32 / 1023. * 2. - 1.);
        let mut n = Vec3::new(n[0], 1. - n[0].abs() - n[1].abs(), n[1]);
        let t = (-n.y).max(0.);
        n.x -= t.copysign(n.x);
        n.z -= t.copysign(n.z);
        ([x, y, (v[0] >> 20 | (v[1] >> 20) << 12) as i32 - DEEP], n.normalize())
    }

    #[test]
    fn vertices_round_trip() {
        // A south wall, counterclockwise seen from the south, and a lawn.
        let wall = Triangles {
            vertices: vec![vertex(-300, 70_000, -1500, [0, 0]), vertex(1200, 70_000, -1500, [990, 0]), vertex(1200, 70_000, 7500, [990, 900]), vertex(-300, 70_000, 7500, [0, 900])],
            indices: vec![0, 1, 2, 0, 2, 3],
            runs: vec![Run { vertices: 4, rgb: 0xc0b0a0, ..Default::default() }],
        };
        let lawn = Triangles {
            vertices: vec![vertex(0, 0, 0, [0; 2]), vertex(0, 9000, 0, [0; 2]), vertex(9000, 0, 4000, [0; 2])],
            indices: vec![0, 1, 2],
            runs: vec![Run { vertices: 3, rgb: 0, ..Default::default() }],
        };
        let p = Packed::new(TILE, 27_000, vec![(Material::Grass, lawn), (Material::Facade, wall)], &[]);
        let vertices: Vec<Vertex> = bytemuck::pod_collect_to_vec(&p.blob[p.vertices.clone()]);
        let indices: Vec<u32> = bytemuck::pod_collect_to_vec(&p.blob[p.indices.clone()]);
        assert_eq!((p.ground, indices.len(), indices[6]), (6, 9, 4));
        assert_eq!(p.bounds, [[-300, 0, -1500], [9000, 70_000, 7500]]);
        let (at, n) = unpack(vertices[0]);
        assert_eq!(at, [-300, 70_000, -1500]);
        assert!(n.distance(Vec3::Z) < 0.01, "{n}");
        assert_eq!(vertices[0][2] >> 20 & 31, Material::Facade as u32);
        assert_eq!((p.built, vertices[2][3], vertices[2][4]), (6, 0, 990 | 1900 << 16));
        let (at, n) = unpack(vertices[4 + 2]);
        assert_eq!(at, [9000, 0, 4000]);
        assert!(n.y > 0.9 && n.x < -0.04 && n.z.abs() < 0.01, "{n}");
    }

    #[test]
    fn a_coarse_tile_comes_apart_in_sixteenths() {
        const Q: i32 = 1 << 14;
        // Ground over the edge between two of them, cut there. A house of the
        // left one hangs over, and an older map doesn't say whose one is.
        let ground = Triangles {
            vertices: vec![vertex(Q - 900, 0, 0, [0; 2]), vertex(Q, 0, 0, [0; 2]), vertex(Q, 900, 0, [0; 2]), vertex(Q + 900, 0, 0, [0; 2])],
            indices: vec![0, 2, 1, 1, 2, 3],
            runs: vec![Run { vertices: 4, ..Default::default() }],
        };
        let wall = |part| Triangles {
            vertices: vec![vertex(Q - 100, 50, 0, [0, 0]), vertex(Q + 500, 50, 0, [600, 0]), vertex(Q + 500, 50, 9000, [600, 900])],
            indices: vec![0, 1, 2],
            runs: vec![Run { vertices: 3, part, ..Default::default() }],
        };
        let coarse = TILE.ancestor(14);
        let parts = |id, wall| {
            let p = Packed::new(id, 0, vec![(Material::Grass, ground.clone()), (Material::Facade, wall)], &[]);
            let vertices: Vec<Vertex> = bytemuck::pod_collect_to_vec(&p.blob[p.vertices.clone()]);
            let indices: Vec<u32> = bytemuck::pod_collect_to_vec(&p.blob[p.indices.clone()]);
            indices.chunks(3).map(|t| {
                let [a, b, c] = [t[0], t[1], t[2]].map(|i| vertices[i as usize][2] >> 25);
                assert!(a == b && b == c);
                a
            }).collect::<Vec<_>>()
        };
        // The house, then each side with what goes down along the edge.
        assert_eq!(parts(coarse, wall(1)), [0, 0, 0, 0, 1, 1, 1]);
        assert_eq!(parts(coarse, wall(0))[0], 1);
        assert_eq!(parts(TILE, wall(0)), [0; 3]);
    }

    #[test]
    fn slabs_follow_the_nearest_kerb() {
        // Along x, then at 45 degrees with a bend of a degree.
        let mut mesh = Triangles::default();
        for (a, b) in [([0, 0], [4000, 0]), ([20_000, 20_000], [24_000, 24_000]), ([24_000, 24_000], [26_000, 26_060])] {
            let first = mesh.vertices.len() as u32;
            mesh.vertices.extend([(a, 0), (b, 0), (b, 120)].map(|(p, h)| vertex(p[0], p[1], h, [0; 2])));
            mesh.indices.extend([first, first + 1, first + 2]);
        }
        let lanes = Lanes::new([&mesh].into_iter(), 0.0065);
        assert_eq!([[2000, 700], [21_000, 20_500], [25_900, 26_300], [60_000, 0]].map(|p| lanes.at(p) & 0xffff), [0, 16384, 16384, 0]);
        assert_eq!([[2000, 700], [60_000, 0]].map(|p| lanes.at(p) >> 16), [455, 0xffff]);
    }

    #[test]
    fn shared_vertices_are_smooth() {
        let ridge = |shared: bool| {
            let mut vertices = vec![vertex(0, 0, 5000, [0; 2]), vertex(0, 1000, 5000, [0; 2]), vertex(1000, 0, 0, [0; 2]), vertex(-1000, 0, 0, [0; 2])];
            let mut indices = vec![0, 1, 2, 0, 3, 1];
            if !shared {
                vertices.extend_from_within(0..2);
                indices[3] = 4;
                indices[5] = 5;
            }
            let runs = vec![Run { vertices: vertices.len() as u32, rgb: 0, ..Default::default() }];
            normals(&Triangles { vertices, indices, runs }, 0.0065, false)
        };
        assert!(ridge(true)[0].distance(Vec3::Y) < 1e-3);
        let split = ridge(false);
        assert!(split[0].x > 0.5 && split[4].x < -0.5);
    }
}
