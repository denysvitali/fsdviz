//! A tile's meshes as the vertex shader reads them. Pure, so it can run
//! before the frame that uploads.
use crate::batch::Copies;
use crate::wire::{put, take};
use glam::Vec3;
use map_format::mesh::{Copy, Triangles};
use map_format::proto::{Material, Model};
use map_format::{geo::TileId, RENDER_EXTENT};
use std::ops::Range;

/// 20 bytes, unpacked by `place` and `vs_tile` in tile.wgsl:
///
/// | word | low bits first |
/// |---|---|
/// | 0, 1 | x and y: 20 bits each in tile units from [`WEST`], then 12 bits each of h |
/// | 2 | normal: 10 + 10 bits octahedral, material: 5, seed of the building: 7 |
/// | 3 | rgb: 24, storeys: 6, blind wall: 1 |
/// | 4 | facades: 16 bits of 1/256 bay along, 16 of 1/1024 storey up |
pub type Vertex = [u32; 5];

/// Tile units west and north of the tile that still fit, and metres below its
/// base.
const WEST: i32 = 7 << 16 | 1 << 15;
const DEEP: i32 = 1 << 22;

/// Drawn before the ground, which they mostly hide.
fn built(material: Material) -> bool {
    use Material::*;
    matches!(material, Facade | Wall | RoofTile | RoofFlat | Concrete | Rail | TunnelLining | Metal)
}

/// A tile ready for [`crate::MapRenderer::upload`].
pub struct Packed {
    pub(crate) id: TileId,
    pub(crate) base: f64,
    /// Holds, as the GPU wants them, [`Vertex`] by [`Vertex`] and the indices:
    /// buildings first, then from the `ground`th on what lies on the ground.
    pub(crate) blob: Vec<u8>,
    pub(crate) vertices: Range<usize>,
    pub(crate) indices: Range<usize>,
    pub(crate) ground: u32,
    /// Lowest and highest corner in tile units and millimetres.
    pub(crate) bounds: [[i32; 3]; 2],
    pub(crate) copies: Option<Copies>,
}

impl Packed {
    pub fn new(id: TileId, base_cm: i32, meshes: &[(Material, Triangles)], instances: &[(Model, Vec<Copy>)]) -> Self {
        let metres = (id.metres() / RENDER_EXTENT) as f32;
        let mut out = Vertices { all: Vec::with_capacity(meshes.iter().map(|m| m.1.vertices.len()).sum()), bounds: [[i32::MAX; 3], [i32::MIN; 3]] };
        let mut indices: Vec<u32> = Vec::with_capacity(meshes.iter().map(|m| m.1.indices.len()).sum());
        let mut ground = 0;
        for pass in [true, false] {
            for (material, mesh) in meshes.iter().filter(|m| built(m.0) == pass) {
                let first = out.all.len() as u32;
                out.mesh(*material, mesh, metres);
                indices.extend(mesh.indices.iter().map(|i| first + i));
            }
            if pass { ground = indices.len() as u32; }
        }
        let base = f64::from(base_cm) * 0.01;
        let blob = [bytemuck::cast_slice(&out.all), bytemuck::cast_slice(&indices)].concat();
        let middle = out.all.len() * size_of::<Vertex>();
        Self { id, base, vertices: 0..middle, indices: middle..blob.len(), blob, ground, bounds: out.bounds, copies: Copies::new(id, base, instances) }
    }

    pub fn id(&self) -> TileId {
        self.id
    }

    /// What it takes on the GPU, and of memory but for a little.
    pub fn bytes(&self) -> u64 {
        (self.vertices.len() + self.indices.len()) as u64 + self.copies.as_ref().map_or(0, Copies::bytes)
    }

    /// For [`Self::read`], in another memory of the same program.
    pub fn write(&self, out: &mut Vec<u8>) {
        put(out, &[u32::from(self.id.z), self.id.x, self.id.y, self.ground, self.copies.is_some().into(), self.vertices.len() as u32, self.indices.len() as u32]);
        put(out, &[self.base]);
        put(out, &self.bounds);
        if let Some(copies) = &self.copies { copies.write(out); }
        out.extend_from_slice(&self.blob[self.vertices.clone()]);
        out.extend_from_slice(&self.blob[self.indices.clone()]);
    }

    /// Keeps the bytes, in which it starts at `at` and ends at the end.
    pub fn read(blob: Vec<u8>, at: usize) -> Option<Self> {
        let mut rest = blob.get(at..)?;
        let [z, x, y, ground, copies, vertices, indices] = take(&mut rest)?.try_into().ok()?;
        let [base] = take(&mut rest)?.try_into().ok()?;
        let bounds = take(&mut rest)?.try_into().ok()?;
        let copies = if copies == 1 { Some(Copies::read(&mut rest)?) } else { None };
        let start = blob.len() - rest.len();
        let middle = start + vertices as usize;
        (rest.len() == vertices as usize + indices as usize).then_some(())?;
        Some(Self { id: TileId::new(u8::try_from(z).ok()?, x, y)?, base, vertices: start..middle, indices: middle..blob.len(), blob, ground, bounds, copies })
    }
}

struct Vertices {
    all: Vec<Vertex>,
    bounds: [[i32; 3]; 2],
}

impl Vertices {
    fn mesh(&mut self, material: Material, mesh: &Triangles, metres: f32) {
        let normals = normals(mesh, metres, !built(material) && material != Material::Kerb);
        let walls = if material == Material::Facade { walls(mesh) } else { vec![] };
        let mut runs = mesh.runs.iter().flat_map(|r| std::iter::repeat_n(r.rgb & 0xff_ffff, r.vertices as usize));
        for (i, v) in mesh.vertices.iter().enumerate() {
            for (k, at) in v.at.iter().enumerate() {
                self.bounds[0][k] = self.bounds[0][k].min(*at);
                self.bounds[1][k] = self.bounds[1][k].max(*at);
            }
            let [x, y] = [v.at[0], v.at[1]].map(|c| (c.saturating_add(WEST)).clamp(0, (1 << 20) - 1) as u32);
            let h = v.at[2].saturating_add(DEEP).clamp(0, (1 << 24) - 1) as u32;
            let wall = walls.get(i).copied().unwrap_or_default();
            self.all.push([
                x | h << 20,
                y | (h >> 12) << 20,
                octahedral(normals[i]) | (material as u32) << 20 | wall.seed << 25,
                runs.next().unwrap_or_default() | wall.storeys << 24 | u32::from(wall.blind) << 30,
                u32::from(wall.uv[0]) | u32::from(wall.uv[1]) << 16,
            ]);
        }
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

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Wall {
    uv: [u16; 2],
    seed: u32,
    storeys: u32,
    blind: bool,
}

const BAY: f32 = 2.9;
const STOREY: f32 = 3.05;

/// Fits whole bays and storeys into each wall, so that no window is cut by a
/// corner or the eaves. A wall is what shares vertices, a building a run.
fn walls(mesh: &Triangles) -> Vec<Wall> {
    let mut root: Vec<u32> = (0..mesh.vertices.len() as u32).collect();
    fn find(root: &mut [u32], mut i: u32) -> u32 {
        while root[i as usize] != i {
            root[i as usize] = root[root[i as usize] as usize];
            i = root[i as usize];
        }
        i
    }
    for t in mesh.indices.chunks_exact(3) {
        for i in [t[1], t[2]] {
            let (a, b) = (find(&mut root, t[0]), find(&mut root, i));
            root[a.max(b) as usize] = a.min(b);
        }
    }
    // The reach of u and v per wall, at the index of its root.
    let mut reach = vec![[i32::MAX, i32::MIN, i32::MAX, i32::MIN]; root.len()];
    for (i, v) in mesh.vertices.iter().enumerate() {
        let r = &mut reach[find(&mut root, i as u32) as usize];
        *r = [r[0].min(v.uv[0]), r[1].max(v.uv[0]), r[2].min(v.uv[1]), r[3].max(v.uv[1])];
    }
    let mut out = Vec::with_capacity(root.len());
    let mut first = 0;
    for run in &mesh.runs {
        let range = first..first + run.vertices as usize;
        first = range.end;
        if range.is_empty() { continue; }
        // The lowest wall that starts at the foot ends at the eaves. Higher
        // ones are gables.
        let tops = range.clone().filter(|&i| root[i] == i as u32).map(|i| reach[i]).filter(|r| r[2] < 100 && r[1] - r[0] > 150);
        let eaves = tops.map(|r| r[3]).min().unwrap_or_else(|| range.clone().map(|i| mesh.vertices[i].uv[1]).max().unwrap()).max(1) as f32 * 0.01;
        let storeys = (eaves / STOREY).round().clamp(1., 63.);
        let at = mesh.vertices[range.start].at;
        let seed = (at[0] as u32).wrapping_mul(0x9e37_79b1) ^ (at[1] as u32).wrapping_mul(0x85eb_ca77) ^ run.rgb.wrapping_mul(0xc2b2_ae3d);
        let seed = (seed ^ seed >> 15) & 127;
        for i in range {
            let [left, right, ..] = reach[find(&mut root, i as u32) as usize];
            let (along, long) = ((mesh.vertices[i].uv[0] - left) as f32 * 0.01, (right - left) as f32 * 0.01);
            let bays = (long / BAY).round().max(1.);
            out.push(Wall {
                uv: [(along / long.max(0.01) * bays * 256.) as u16, (mesh.vertices[i].uv[1] as f32 * 0.01 / eaves * storeys * 1024.).max(0.) as u16],
                seed, storeys: storeys as u32, blind: long < 1.7 || eaves < 2.1,
            });
        }
    }
    out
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
        let p = Packed::new(TILE, 27_000, &[(Material::Grass, lawn), (Material::Facade, wall)], &[]);
        let vertices: Vec<Vertex> = bytemuck::pod_collect_to_vec(&p.blob[p.vertices.clone()]);
        let indices: Vec<u32> = bytemuck::pod_collect_to_vec(&p.blob[p.indices.clone()]);
        assert_eq!((p.ground, indices.len(), indices[6]), (6, 9, 4));
        assert_eq!(p.bounds, [[-300, 0, -1500], [9000, 70_000, 7500]]);
        let (at, n) = unpack(vertices[0]);
        assert_eq!(at, [-300, 70_000, -1500]);
        assert!(n.distance(Vec3::Z) < 0.01, "{n}");
        assert_eq!(vertices[0][2] >> 20 & 31, Material::Facade as u32);
        // Three bays of 3.3 m and three storeys of 3 m.
        assert_eq!((vertices[2][4], vertices[2][3] >> 24), (3 * 256 + 3 * 1024 * 65536, 3));
        let (at, n) = unpack(vertices[4 + 2]);
        assert_eq!(at, [9000, 0, 4000]);
        assert!(n.y > 0.9 && n.x < -0.04 && n.z.abs() < 0.01, "{n}");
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

    #[test]
    fn gables_do_not_raise_the_eaves() {
        let quad = |top: i32| [[0, 0], [600, 0], [600, top], [0, top]].map(|uv| vertex(uv[0], 0, uv[1] * 10, uv));
        let mesh = Triangles {
            vertices: [quad(610), quad(990)].concat(),
            indices: vec![0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7],
            runs: vec![Run { vertices: 8, rgb: 1, ..Default::default() }],
        };
        let w = walls(&mesh);
        assert!(w.iter().all(|w| w.storeys == 2 && !w.blind));
        assert_eq!((w[2].uv, w[6].uv[1] / 1024), ([512, 2048], 3));
    }
}
