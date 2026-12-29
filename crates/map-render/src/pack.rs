//! A tile's meshes as the vertex shader reads them. Pure, so it can run
//! before the frame that uploads.
use crate::batch::{Copies, Site};
use crate::sectors::{self, Sector};
use crate::facade::{facades, Facade};
use crate::grass::{self, Plot};
use crate::trim::Fronts;
use crate::water::Patch;
use map_format::wire::{put, take};
use glam::Vec3;
use map_format::mesh::{Copy, Triangles};
use map_format::proto::{Material, Model};
use map_format::{geo::TileId, RENDER_EXTENT};
use std::collections::{BTreeMap, HashMap};
use std::f32::consts::PI;
use std::ops::Range;

/// 20 bytes, unpacked by `place` and `vs_tile` in tile.wgsl:
///
/// | word | low bits first |
/// |---|---|
/// | 0, 1 | x and y: 20 bits each in tile units from [`WEST`], then 12 bits each of h |
/// | 2 | normal: 10 + 10 bits octahedral, material: 5, the sixteenth it goes with ([`Site::part`]): 4 |
/// | 3 | rgb, then the finish for solids or the street's way in 1/256 of half a turn for paving and kerbs. Facades: their number in the tile |
/// | 3, 4 | Marked pools: lane count above rgb, signed u,v biased by 32768 as for wire mesh |
/// | 2, 4 | Site paving: bit 29 for a local grid, the finish in word 3 and signed u,v biased by 32768 |
/// | 4 | Wire mesh: two 16-bit coordinates in periods / 64, biased by 32768 |
/// | 3, 4 | Pitch: RGB ground, 8 + 16 bits RGB markings, distance in 1/256 of a half-width from -128 |
/// | 4 | facades: 16 bits of centimetres along, 16 of those from 10 m below its base. Modelled walls: same height offset, then total height in cm. Paving and kerbs: how far along its kerb, in steps of [`ALONG`], then centimetres to it. Asphalt and paint have the same offsets as paving. Water and sand: proximity to a bank in per cent there |
pub type Vertex = [u32; 5];

/// Metres along a kerb.
const ALONG: f32 = 0.02;
/// Of a slab and a kerb stone, as tile.wgsl lays them.
const SLAB: f32 = 1.25;

/// Tile units west and north of the tile that still fit, and metres below its
/// base.
pub(crate) const WEST: i32 = 7 << 16 | 1 << 15;
pub(crate) const DEEP: i32 = 1 << 22;

/// Drawn before the ground, which they mostly hide. Facades come first.
fn built(material: Material) -> bool {
    use Material::*;
    matches!(material, Wall | RoofTile | RoofFlat | Concrete | Rail | TunnelLining | Metal | Translucent)
}

/// A tile ready for [`crate::MapRenderer::upload`].
pub struct Packed {
    pub(crate) id: TileId,
    pub(crate) base: f64,
    /// Holds, as the GPU wants them, [`Vertex`] by [`Vertex`] and the indices:
    /// facades first, from the `built`th on other solids, from the `ground`th
    /// on what lies on the ground. Translucent wires follow the opaque range.
    pub(crate) blob: Vec<u8>,
    pub(crate) vertices: Range<usize>,
    pub(crate) indices: Range<usize>,
    pub(crate) built: u32,
    pub(crate) ground: u32,
    pub(crate) opaque: u32,
    /// Lowest and highest corner in tile units and millimetres.
    pub(crate) bounds: [[i32; 3]; 2],
    pub(crate) water: Vec<Patch>,
    pub(crate) grass: Vec<Plot>,
    pub(crate) sectors: Vec<Sector>,
    pub(crate) copies: Option<Copies>,
    pub(crate) fronts: Option<Fronts>,
}

impl Packed {
    pub fn new(id: TileId, base_cm: i32, meshes: Vec<(Material, Triangles)>, instances: &[(Model, Vec<Copy>)]) -> Self {
        let metres = (id.metres() / RENDER_EXTENT) as f32;
        let of = |material| meshes.iter().filter(move |m| m.0 == material).map(|m| &m.1);
        let lanes = Lanes::new(of(Material::Kerb), of(Material::Asphalt), metres);
        let base = f64::from(base_cm) * 0.01;
        let site = Site::new(id, base);
        let water = Patch::collect(of(Material::Water), &site, metres);
        let grass = grass::collect(of(Material::Grass), &site);
        let mut out = Vertices { lanes, site, all: Vec::with_capacity(meshes.iter().map(|m| m.1.vertices.len()).sum()), bounds: [[i32::MAX; 3], [i32::MIN; 3]], facades: vec![] };
        let mut indices: Vec<u32> = Vec::with_capacity(meshes.iter().map(|m| m.1.indices.len()).sum());
        let mut ends = [0; 4];
        for (pass, end) in ends.iter_mut().enumerate() {
            let turn = |m| match m {
                Material::Facade => 0,
                Material::Translucent => 3,
                _ if built(m) => 1,
                _ => 2,
            };
            for (material, mesh) in meshes.iter().filter(|m| turn(m.0) == pass) {
                let first = out.all.len() as u32;
                indices.extend(out.mesh(*material, mesh, metres).iter().map(|i| first + i));
            }
            *end = indices.len() as u32;
        }
        let [built, ground, opaque, _] = ends;
        // Tens of megabytes: gone before the next as large.
        drop(meshes);
        let sectors = sectors::partition(&site, &out.all, &mut indices, [built, ground, opaque]);
        let middle = out.all.len() * size_of::<Vertex>();
        let mut blob: Vec<u8> = Vec::with_capacity(middle + indices.len() * 4);
        blob.extend_from_slice(bytemuck::cast_slice(&out.all));
        out.all = vec![];
        blob.extend_from_slice(bytemuck::cast_slice(&indices));
        drop(indices);
        Self { id, base, vertices: 0..middle, indices: middle..blob.len(), blob, built, ground, opaque, bounds: out.bounds, water, grass, sectors, copies: Copies::new(&site, instances), fronts: Fronts::new(&out.facades, &site) }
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
        put(out, &[u32::from(self.id.z), self.id.x, self.id.y, self.built, self.ground, self.opaque, u32::from(self.copies.is_some()) | u32::from(self.fronts.is_some()) << 1, self.vertices.len() as u32, self.indices.len() as u32]);
        put(out, &[self.base]);
        put(out, &self.bounds);
        put(out, &self.water);
        put(out, &self.grass);
        put(out, &self.sectors);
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
        let [z, x, y, built, ground, opaque, more, vertices, indices] = take(&mut rest)?.try_into().ok()?;
        let [base] = take(&mut rest)?.try_into().ok()?;
        let bounds = take(&mut rest)?.try_into().ok()?;
        let water = take(&mut rest)?;
        let grass = take(&mut rest)?;
        let sectors = take(&mut rest)?;
        (built <= ground && ground <= opaque && opaque <= indices / 4).then_some(())?;
        sectors::valid(&sectors, opaque).then_some(())?;
        let copies = if more & 1 != 0 { Some(Copies::read(&mut rest)?) } else { None };
        let fronts = if more & 2 != 0 { Some(Fronts::read(&mut rest)?) } else { None };
        let start = blob.len() - rest.len();
        let middle = start + vertices as usize;
        (rest.len() == vertices as usize + indices as usize).then_some(())?;
        Some(Self { id: TileId::new(u8::try_from(z).ok()?, x, y)?, base, vertices: start..middle, indices: middle..blob.len(), blob, built, ground, opaque, bounds, water, grass, sectors, copies, fronts })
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
        use map_format::proto::Finish;
        // Slabs are only looked at from nearby.
        let paved = (material == Material::Paving && !self.site.coarse).then(|| self.lanes.paved(mesh));
        let mesh = paved.as_ref().map_or(mesh, |p| &p.mesh);
        let normals = normals(mesh, metres, !built(material) && !matches!(material, Material::Facade | Material::Kerb));
        let first = self.facades.len() as u32;
        let (mut fronts, of) = if material == Material::Facade { facades(mesh) } else { Default::default() };
        let mut colours: Vec<u32> = mesh.runs.iter().flat_map(|r| {
            let finish = if built(material) || material == Material::Paving { r.finish() as u32 }
                else if material == Material::Water && r.rgb != 0 && r.pool_lanes <= 20 { r.pool_lanes }
                else { 0 };
            std::iter::repeat_n((r.rgb & 0xff_ffff) | (finish << 24), r.vertices as usize)
        }).collect();
        if let Some(p) = &paved { for &i in &p.parents { colours.push(colours.get(i as usize).copied().unwrap_or_default()); } }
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
            let blocks = material == Material::Paving && matches!(Finish::try_from((rgb >> 24) as i32),
                Ok(Finish::Herringbone | Finish::ExposedAggregate | Finish::Setts));
            let (rgb, lane) = match material {
                Material::Paving if blocks => {
                    let [u, v] = v.uv.map(|q| (q.clamp(-32768, 32767) + 32768) as u32);
                    (rgb, u | v << 16)
                }
                Material::Paving | Material::Kerb => {
                    let (way, along, aside) = self.lanes.at([v.at[0], v.at[1]]);
                    let way = paved.as_ref().map_or(way, |p| p.ways[i]);
                    (rgb & 0xff_ffff | (way >> 8) << 24, along | aside << 16)
                }
                Material::Asphalt | Material::PaintWhite | Material::PaintYellow | Material::PaintRed => {
                    let (_, along, aside) = self.lanes.at([v.at[0], v.at[1]]);
                    (rgb, along | aside << 16)
                }
                Material::Water if rgb >> 24 == 0 => (rgb, (v.uv[0].clamp(0, 100) as u32) << 16),
                Material::Translucent | Material::Water | Material::Metal => {
                    let [u, v] = v.uv.map(|q| (q.clamp(-32768, 32767) + 32768) as u32);
                    (rgb, u | v << 16)
                }
                Material::Sand => (rgb, (v.uv[0].clamp(0, 100) as u32) << 16),
                Material::Pitch if v.uv[1] > 0 => {
                    let ink = v.uv[1] as u32;
                    let across = v.uv[0].clamp(-32768, 32767) + 32768;
                    (rgb | (ink >> 16) << 24, (ink & 0xffff) | (across as u32) << 16)
                }
                Material::Wall if rgb >> 24 == Finish::Showcase as u32 => {
                    let [u, v] = v.uv.map(|q| q.clamp(0, 65535) as u32);
                    (rgb, u | (v << 16))
                }
                Material::Wall if v.uv[1] > 0 => {
                    let height = v.uv[0].saturating_add(1000).clamp(0, 0xffff) as u32;
                    (rgb, height | (v.uv[1].min(0xffff) as u32) << 16)
                }
                _ => (rgb, 0),
            };
            let (look, along) = of.get(i).map_or((rgb, lane), |&f| {
                let front = &fronts[f as usize];
                let cm = |v: i32| v.clamp(0, 0xffff) as u32;
                (first + f, cm(v.uv[0] - front.path[0].0) | cm(v.uv[1] - front.base + 1000) << 16)
            });
            self.all.push([
                x | h << 20,
                y | (h >> 12) << 20,
                octahedral(normals[i]) | (material as u32) << 20 | part << 25 | u32::from(blocks) << 29,
                look,
                along,
            ]);
        }
        self.facades.append(&mut fronts);
        indices
    }
}

/// A straight piece of a kerb, its own way, and the name of the street's.
#[derive(Clone, Copy)]
struct Piece {
    from: [f32; 2],
    way: [f32; 2],
    long: f32,
    name: u32,
    /// Metres along the kerb at both ends.
    run: [f32; 2],
}

/// An upright face of a kerb from above: tile units.
type Edge = [[i32; 2]; 2];

/// A kerb that leaves the tile: where, which way, and its count there and on.
struct Beyond {
    from: [i32; 2],
    way: [f32; 2],
    run: f32,
    sign: f32,
}

/// Where asphalt ends. Sidewalks have upright faces toward gardens and houses
/// too, which no slab follows.
struct Rim {
    cells: HashMap<[i32; 2], Vec<Edge>>,
    metres: f32,
}

impl Rim {
    const CELL: f32 = 4.;
    /// A kerb is this wide at most, metres.
    const KERB: f32 = 0.25;

    fn new<'a>(asphalt: impl Iterator<Item = &'a Triangles>, metres: f32) -> Self {
        let mut out = Self { cells: HashMap::new(), metres };
        for mesh in asphalt {
            let plan = |i: u32| { let p = mesh.vertices[i as usize].at; [p[0], p[1]] };
            let mut edges: Vec<Edge> = mesh.indices.chunks_exact(3).flat_map(|t| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])]).map(|(a, b)| [plan(a).min(plan(b)), plan(a).max(plan(b))]).collect();
            edges.sort_unstable();
            for e in edges.chunk_by(|a, b| a == b).filter(|c| c.len() == 1).map(|c| c[0]) {
                let [lo, hi] = [0, 1].map(|side| [0, 1].map(|k| {
                    let v = if side == 0 { e[0][k].min(e[1][k]) as f32 * metres - Self::KERB } else { e[0][k].max(e[1][k]) as f32 * metres + Self::KERB };
                    (v / Self::CELL).floor() as i32
                }));
                for x in lo[0]..=hi[0] { for y in lo[1]..=hi[1] { out.cells.entry([x, y]).or_default().push(e); } }
            }
        }
        out
    }

    /// Whether a face stands along it.
    fn meets(&self, face: &Edge) -> bool {
        if self.cells.is_empty() { return true; }
        let p = [0, 1].map(|k| (face[0][k] + face[1][k]) as f32 * 0.5 * self.metres);
        self.cells.get(&p.map(|v| (v / Self::CELL).floor() as i32)).into_iter().flatten().any(|e| {
            let [a, b] = e.map(|q| q.map(|v| v as f32 * self.metres));
            let (d, u) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
            let t = ((u[0] * d[0] + u[1] * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-9)).clamp(0., 1.);
            (u[0] - d[0] * t).hypot(u[1] - d[1] * t) < Self::KERB
        })
    }
}

/// The same edges without the slivers and gaps that cutting along the ground
/// leaves: points a few centimetres apart are one, and an edge ends where
/// another begins on it.
fn joined(edges: Vec<Edge>, metres: f32) -> Vec<Edge> {
    const NEAR: f32 = 0.07;
    const CELL: f32 = 4.;
    let away = |p: [i32; 2], q: [i32; 2]| ((p[0] - q[0]) as f32).hypot((p[1] - q[1]) as f32) * metres;
    let cell = |p: [i32; 2], size: f32| p.map(|v| (v as f32 * metres / size).floor() as i32);
    let around = |c: [i32; 2]| (-1..=1).flat_map(move |x| (-1..=1).map(move |y| [c[0] + x, c[1] + y]));
    let mut kept: HashMap<[i32; 2], Vec<[i32; 2]>> = HashMap::new();
    let mut weld = |p: [i32; 2]| {
        let home = cell(p, NEAR);
        if let Some(q) = around(home).filter_map(|c| kept.get(&c)).flatten().find(|q| away(p, **q) < NEAR) { return *q; }
        kept.entry(home).or_default().push(p);
        p
    };
    let mut edges: Vec<Edge> = edges.into_iter().map(|[a, b]| [weld(a), weld(b)]).filter(|e| e[0] != e[1]).map(|[a, b]| [a.min(b), a.max(b)]).collect();
    edges.sort_unstable();
    edges.dedup();
    let mut nodes: HashMap<[i32; 2], Vec<[i32; 2]>> = HashMap::new();
    let mut points: Vec<[i32; 2]> = edges.iter().flatten().copied().collect();
    points.sort_unstable();
    points.dedup();
    for p in points { nodes.entry(cell(p, CELL)).or_default().push(p); }
    let mut out = vec![];
    for [a, b] in edges {
        let long = away(a, b);
        let way = [0, 1].map(|k| (b[k] - a[k]) as f32 * metres / long);
        let mut cells: Vec<[i32; 2]> = (0..=(long / CELL).ceil() as i32).flat_map(|k| {
            let at = (k as f32 * CELL).min(long);
            around([0, 1].map(|i| ((a[i] as f32 * metres + way[i] * at) / CELL).floor() as i32))
        }).collect();
        cells.sort_unstable();
        cells.dedup();
        let mut on: Vec<(f32, [i32; 2])> = cells.iter().filter_map(|c| nodes.get(c)).flatten().filter_map(|&p| {
            let d = [0, 1].map(|k| (p[k] - a[k]) as f32 * metres);
            let at = d[0] * way[0] + d[1] * way[1];
            (at > NEAR && at < long - NEAR && (d[0] * way[1] - d[1] * way[0]).abs() < NEAR * 0.7).then_some((at, p))
        }).collect();
        on.sort_by(|a, b| a.0.total_cmp(&b.0));
        let stops: Vec<[i32; 2]> = [a].into_iter().chain(on.into_iter().map(|o| o.1)).chain([b]).collect();
        out.extend(stops.windows(2).map(|w| [w[0].min(w[1]), w[0].max(w[1])]));
    }
    out.sort_unstable();
    out.dedup();
    out
}

/// Follows kerbs from edge to edge: metres along at both ends of each. A new
/// count starts where none goes on, and before the steps of [`ALONG`] run out.
///
/// The next tile sees another part of the same kerb. What both know is where it
/// crosses their border: there the count is a whole number of slabs, for which
/// it stretches in between. Returns also how kerbs go on beyond.
fn along(edges: &[Edge], metres: f32) -> (Vec<[f32; 2]>, Vec<Beyond>) {
    const LONGEST: f32 = 1200.;
    /// Slabs before a count begins, for what lies beyond the border.
    const FIRST: f32 = 8. * SLAB;
    let border = |p: [i32; 2]| p.iter().any(|v| [0, RENDER_EXTENT as i32].iter().any(|b| (v - b).abs() as f32 * metres < 0.2));
    let mut beyond = vec![];
    let mut at: HashMap<[i32; 2], Vec<usize>> = HashMap::new();
    for (i, e) in edges.iter().enumerate() { for p in e { at.entry(*p).or_default().push(i); } }
    let mut nodes: Vec<_> = at.iter().map(|(p, all)| (all.len() == 2, *p)).collect();
    // Ends and meetings first, then what is left of rings.
    nodes.sort_unstable();
    let mut out = vec![[f32::NAN; 2]; edges.len()];
    for (_, start) in nodes {
        for &first in &at[&start] {
            let (mut i, mut from, mut run) = (first, start, 0.);
            let mut chain: Vec<(usize, usize)> = vec![];
            let mut path = vec![(start, 0.)];
            while out[i][0].is_nan() {
                let e = edges[i];
                let back = usize::from(e[0] != from);
                let to = e[1 - back];
                let long = ((e[1][0] - e[0][0]) as f32).hypot((e[1][1] - e[0][1]) as f32) * metres;
                out[i][back] = run;
                out[i][1 - back] = run + long;
                run += long;
                chain.push((i, back));
                path.push((to, run));
                if run > LONGEST { break; }
                // Straight on where kerbs meet.
                let way = [to[0] - from[0], to[1] - from[1]].map(|v| v as f32);
                let ahead = |j: usize| {
                    let far = edges[j][usize::from(edges[j][0] == to)];
                    let d = [far[0] - to[0], far[1] - to[1]].map(|v| v as f32);
                    (way[0] * d[0] + way[1] * d[1]) / (way[0].hypot(way[1]) * d[0].hypot(d[1]))
                };
                let Some((next, turn)) = at[&to].iter().filter(|&&j| out[j][0].is_nan()).map(|&j| (j, ahead(j))).max_by(|a, b| a.1.total_cmp(&b.1)) else { break };
                if at[&to].len() > 2 && turn < 0.5 { break; }
                (i, from) = (next, to);
            }
            if chain.is_empty() { continue; }
            let ends = [path[0], path[path.len() - 1]].map(|p| border(p.0));
            let whole = (run / SLAB).round().max(1.) * SLAB;
            let (scale, shift) = match ends {
                [true, true] => (whole / run, 0.),
                [false, true] => (1., (run / SLAB).ceil() * SLAB - run),
                _ => (1., 0.),
            };
            let count = |v: f32| FIRST + shift + v * scale;
            for &(i, _) in &chain { out[i] = out[i].map(count); }
            for (at_end, _) in ends.iter().enumerate().filter(|e| *e.1) {
                let (at, sign) = if at_end == 1 { (path.len() - 1, 1.) } else { (0, -1.) };
                // The way of its last metre or two: single edges can be short.
                let back = |k: &&([i32; 2], f32)| (k.1 - path[at].1).abs() > 1.5;
                let far = if at_end == 1 { path.iter().rev().find(back) } else { path.iter().find(back) }.unwrap_or(&path[path.len() - 1 - at]);
                let d = [0, 1].map(|k| (path[at].0[k] - far.0[k]) as f32);
                let long = d[0].hypot(d[1]);
                beyond.push(Beyond { from: path[at].0, way: d.map(|v| v / long), run: count(path[at].1), sign });
            }
        }
    }
    (out, beyond)
}

/// Which way the kerbs run, so that slabs follow the street.
struct Lanes {
    /// Of a few directions, in 1/65536 of half a turn from east to south, that
    /// of the kerbs through each cell.
    cells: HashMap<[i32; 2], Vec<Piece>>,
    metres: f32,
}

impl Lanes {
    /// Metres of a cell, and of a step along a kerb to find those it passes.
    const CELL: f32 = 8.;
    const STEP: f32 = 2.;

    fn new<'a>(kerbs: impl Iterator<Item = &'a Triangles>, asphalt: impl Iterator<Item = &'a Triangles>, metres: f32) -> Self {
        // The upright faces, by their longest edge.
        let mut faces: Vec<Edge> = kerbs.flat_map(|mesh| mesh.indices.chunks_exact(3).filter_map(move |t| {
            let all = [t[0], t[1], t[2]].map(|i| mesh.vertices[i as usize].at);
            // Not a sliver of its top, however low the kerb.
            let [p, q] = [1, 2].map(|i| Vec3::new((all[i][0] - all[0][0]) as f32 * metres, (all[i][1] - all[0][1]) as f32 * metres, (all[i][2] - all[0][2]) as f32 * 1e-3));
            let n = p.cross(q);
            if n.z.abs() > 0.3 * n.length() { return None; }
            let [a, b, c] = all.map(|p| [p[0], p[1]]);
            let d = |p: [i32; 2], q: [i32; 2]| [(q[0] - p[0]) as f32 * metres, (q[1] - p[1]) as f32 * metres];
            let long = |e: &Edge| { let d = d(e[0], e[1]); d[0].hypot(d[1]) };
            let edge = [[a, b], [a, c], [b, c]].into_iter().max_by(|a, b| long(a).total_cmp(&long(b)))?;
            (edge[0] != edge[1]).then(|| [edge[0].min(edge[1]), edge[0].max(edge[1])])
        })).collect();
        // Each is two triangles.
        faces.sort_unstable();
        faces.dedup();
        let rim = Rim::new(asphalt, metres);
        faces.retain(|e| rim.meets(e));
        let faces = joined(faces, metres);
        let (runs, beyond) = along(&faces, metres);
        // Where from, how, how far, and metres along at both ends.
        let mut edges: Vec<([f32; 2], f32, f32, [f32; 2])> = faces.iter().zip(runs).map(|([a, b], run)| {
            let d = [(b[0] - a[0]) as f32 * metres, (b[1] - a[1]) as f32 * metres];
            (a.map(|v| v as f32 * metres), d[1].atan2(d[0]), d[0].hypot(d[1]), run)
        }).collect();
        // Straight on for as far as slabs follow a kerb.
        edges.extend(beyond.iter().map(|b| (b.from.map(|v| v as f32 * metres), b.way[1].atan2(b.way[0]), 6. * SLAB, [b.run, b.run + b.sign * 6. * SLAB])));
        // One bend of a curve would shift the slabs beyond it. The longest
        // kerbs name the few directions that all others take.
        edges.sort_by(|a, b| b.2.total_cmp(&a.2).then(a.1.total_cmp(&b.1)));
        let mut ways: Vec<f32> = vec![];
        let mut cells: HashMap<[i32; 2], Vec<Piece>> = HashMap::new();
        for (from, angle, long, run) in edges {
            let off = |w: &f32| (angle - w).sin().abs();
            let way = match ways.iter().copied().min_by(|a, b| off(a).total_cmp(&off(b))) {
                Some(w) if off(&w) < 0.12 || long < 0.3 => w,
                _ => { ways.push(angle); angle }
            };
            let name = ((way / PI).rem_euclid(1.) * 65536.) as u32 & 0xffff;
            let (sin, cos) = angle.sin_cos();
            // In every cell that it passes.
            let mut last = None;
            for k in 0..=(long / Self::STEP).ceil() as i32 {
                let at = (k as f32 * Self::STEP).min(long);
                let cell = [from[0] + cos * at, from[1] + sin * at].map(|v| (v / Self::CELL).floor() as i32);
                if last.replace(cell) == Some(cell) { continue; }
                cells.entry(cell).or_default().push(Piece { from, way: [cos, sin], long, name, run });
            }
        }
        Self { cells, metres }
    }

    /// The way of the nearest kerb, how far along it and centimetres to it.
    fn at(&self, at: [i32; 2]) -> (u32, u32, u32) {
        let p = at.map(|v| v as f32 * self.metres);
        let [x, y] = p.map(|v| (v / Self::CELL).floor() as i32);
        // The nearest within two cells. Of equals the first, whatever the order.
        let mut best: Option<(f32, f32, &Piece)> = None;
        for c in (-2..=2).flat_map(|i| (-2..=2).map(move |j| [x + i, y + j])) {
            for q in self.cells.get(&c).into_iter().flatten() {
                let d = [p[0] - q.from[0], p[1] - q.from[1]];
                let on = (d[0] * q.way[0] + d[1] * q.way[1]).clamp(0., q.long);
                let away = (d[0] - on * q.way[0]).hypot(d[1] - on * q.way[1]);
                if best.is_none_or(|b| away < b.0 - 1e-4) { best = Some((away, on, q)); }
            }
        }
        best.map_or((0, 0, 0xffff), |(away, on, q)| {
            let along = q.run[0] + (q.run[1] - q.run[0]) * on / q.long;
            (q.name, (along / ALONG).round().min(65535.) as u32, (away * 100.).min(65535.) as u32)
        })
    }
}

/// Paving fine enough for its slabs to follow the kerb.
struct Paved {
    mesh: Triangles,
    /// Of each vertex added at the end, one that it lies between.
    parents: Vec<u32>,
    /// The way of the slabs farther from the kerb, the same for all that hangs
    /// together, by vertex.
    ways: Vec<u32>,
}

impl Lanes {
    /// Splits triangles where the kerb bends too much for one. Only edges that
    /// two of them share: what lies beside paving keeps its corners, so no
    /// crack opens.
    fn paved(&self, mesh: &Triangles) -> Paved {
        /// Metres that a slab may be off its row, how short an edge is left
        /// alone, and how far from the kerb rows follow it (tile.wgsl).
        const OFF: f32 = 0.10;
        const SHORT: f32 = 1.;
        const WALK: f32 = 3.4;
        const ROUNDS: usize = 3;
        let mut out = Triangles { vertices: mesh.vertices.clone(), indices: mesh.indices.clone(), runs: mesh.runs.clone() };
        let mut parents = vec![];
        let place = |v: &map_format::mesh::Vertex| {
            let (way, along, aside) = self.at([v.at[0], v.at[1]]);
            (way, along as f32 * ALONG, aside as f32 * 0.01)
        };
        let mut places: Vec<_> = out.vertices.iter().map(place).collect();
        let key = |a: u32, b: u32| (a.min(b), a.max(b));
        for _ in 0..ROUNDS {
            let mut shared: HashMap<(u32, u32), u32> = HashMap::new();
            for t in out.indices.chunks_exact(3) { for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] { *shared.entry(key(a, b)).or_default() += 1; } }
            let mut edges: Vec<(u32, u32)> = shared.into_iter().filter(|e| e.1 == 2).map(|e| e.0).collect();
            edges.sort_unstable();
            let mut split: HashMap<(u32, u32), u32> = HashMap::new();
            for (a, b) in edges {
                let (p, q) = (places[a as usize], places[b as usize]);
                if p.2.min(q.2) > WALK { continue; }
                let [u, v] = [a, b].map(|i| out.vertices[i as usize]);
                let long = ((v.at[0] - u.at[0]) as f32).hypot((v.at[1] - u.at[1]) as f32) * self.metres;
                // Nor between two kerbs.
                if long < SHORT || (p.1 - q.1).abs() > 3. * long { continue; }
                let half = |i: usize| i32::midpoint(u.at[i], v.at[i]);
                let uv = [0, 1].map(|i| i32::midpoint(u.uv[i], v.uv[i]));
                let middle = map_format::mesh::Vertex { at: [half(0), half(1), half(2)], uv };
                let m = place(&middle);
                if (m.1 - (p.1 + q.1) / 2.).abs().max((m.2 - (p.2 + q.2) / 2.).abs()) < OFF { continue; }
                split.insert((a, b), out.vertices.len() as u32);
                out.vertices.push(middle);
                places.push(m);
                parents.push(a);
            }
            if split.is_empty() { break; }
            let mut indices = Vec::with_capacity(out.indices.len() * 2);
            for t in out.indices.chunks_exact(3) {
                let m = [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])].map(|(a, b)| split.get(&key(a, b)).copied());
                // Begin at an edge that is split, after one that isn't.
                let k = (0..3).find(|&k| m[k].is_some() && m[(k + 2) % 3].is_none()).unwrap_or(0);
                let ([a, b, c], [ab, bc, ca]) = ([0, 1, 2].map(|i| t[(k + i) % 3]), [0, 1, 2].map(|i| m[(k + i) % 3]));
                match (ab, bc, ca) {
                    (Some(ab), Some(bc), Some(ca)) => indices.extend([a, ab, ca, ab, b, bc, ca, bc, c, ab, bc, ca]),
                    (Some(ab), Some(bc), None) => indices.extend([ab, b, bc, a, ab, bc, a, bc, c]),
                    (Some(ab), None, None) => indices.extend([a, ab, c, ab, b, c]),
                    _ => indices.extend([a, b, c]),
                }
            }
            out.indices = indices;
        }
        // What hangs together, and the way that most of it is near to.
        let mut root: Vec<u32> = (0..out.vertices.len() as u32).collect();
        fn find(root: &mut [u32], mut i: u32) -> u32 {
            while root[i as usize] != i { root[i as usize] = root[root[i as usize] as usize]; i = root[i as usize]; }
            i
        }
        for t in out.indices.chunks_exact(3) {
            for &i in &t[1..] { let (a, b) = (find(&mut root, t[0]), find(&mut root, i)); root[a.max(b) as usize] = a.min(b); }
        }
        let mut area: BTreeMap<(u32, u32), f64> = BTreeMap::new();
        for t in out.indices.chunks_exact(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| out.vertices[i as usize].at.map(f64::from));
            if places[t[0] as usize].2 >= 600. { continue; }
            // Across the street is the same as along it.
            *area.entry((find(&mut root, t[0]), (places[t[0] as usize].0 >> 8) % 128)).or_default() += ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs();
        }
        let mut best: HashMap<u32, (f64, u32)> = HashMap::new();
        for ((part, way), size) in area { let b = best.entry(part).or_default(); if size > b.0 { *b = (size, way << 8); } }
        let ways = (0..out.vertices.len() as u32).map(|i| best.get(&find(&mut root, i)).map_or(0, |b| b.1)).collect();
        Paved { mesh: out, parents, ways }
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
    fn translucent_meshes_follow_opaque_pitch_markings_through_the_worker() {
        let triangle = |uv| Triangles {
            vertices: vec![vertex(0, 0, 0, uv), vertex(0, 500, 0, uv), vertex(500, 0, 0, uv)],
            indices: vec![0, 1, 2], runs: vec![Run { vertices: 3, rgb: 0x986c37, ..Default::default() }],
        };
        let p = Packed::new(TILE, 0, vec![
            (Material::Translucent, triangle([-128, 511])),
            (Material::Pitch, triangle([-256, 0xf9e8c7])),
        ], &[]);
        let mut bytes = vec![];
        p.write(&mut bytes);
        let p = Packed::read(bytes, 0).unwrap();
        assert_eq!((p.built, p.ground, p.opaque, p.indices.len() / 4), (0, 0, 3, 6));
        let v: Vec<Vertex> = bytemuck::pod_collect_to_vec(&p.blob[p.vertices]);
        assert_eq!(v[0][3..], [0xf9986c37, 0x7f00e8c7]);
        assert_eq!(v[3][3..], [0x986c37, 0x81ff7f80]);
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
    fn paving_can_follow_a_local_grid_instead_of_the_nearest_road() {
        use map_format::proto::Finish;
        for (finish, byte) in [(Finish::Herringbone, 15), (Finish::ExposedAggregate, 20), (Finish::Setts, 21)] {
            let mesh = Triangles {
                vertices: vec![vertex(0, 0, 0, [-256, 0]), vertex(500, 0, 0, [512, 0]), vertex(0, 500, 0, [0, 512])],
                indices: vec![0, 1, 2],
                runs: vec![Run { vertices: 3, rgb: 0x123456, finish: finish as i32, ..Default::default() }],
            };
            let p = Packed::new(TILE, 0, vec![(Material::Paving, mesh)], &[]);
            let vertices: Vec<Vertex> = bytemuck::pod_collect_to_vec(&p.blob[p.vertices]);
            assert_eq!(vertices.len(), 3);
            assert!(vertices.iter().all(|v| v[2] >> 29 == 1 && v[3] == (byte << 24 | 0x123456)));
            assert_eq!(vertices[0][4], (32768 << 16) | (32768 - 256));
        }
    }

    #[test]
    fn finishes_leave_the_base_colour_and_vertex_stride_intact() {
        use map_format::proto::Finish;
        for (finish, byte) in [(0, 0), (Finish::Ashlar as i32, 1), (Finish::Glass as i32, 2),
            (Finish::Marble as i32, 3), (Finish::Frosted as i32, 4), (Finish::Timber as i32, 5),
            (Finish::BoardFormed as i32, 6), (Finish::Luminaire as i32, 7), (Finish::VerticalTimber as i32, 8),
            (Finish::Fabric as i32, 9), (Finish::Showcase as i32, 16), (Finish::Backlit as i32, 17), (i32::MAX, 0)] {
            let mesh = Triangles {
                vertices: vec![vertex(0, 0, 0, [0; 2]), vertex(500, 0, 0, [0; 2]), vertex(0, 0, 9000, [900, 1000])],
                indices: vec![0, 1, 2],
                runs: vec![Run { vertices: 3, rgb: 0x123456, finish, ..Default::default() }],
            };
            let p = Packed::new(TILE, 0, vec![(Material::Wall, mesh)], &[]);
            let vertices: Vec<Vertex> = bytemuck::pod_collect_to_vec(&p.blob[p.vertices]);
            assert_eq!(vertices.len(), 3);
            assert_eq!(vertices[0][4], 0);
            let u = if finish == Finish::Showcase as i32 { 900 } else { 1900 };
            assert_eq!(vertices[2][4], (1000 << 16) | u);
            assert!(vertices.iter().all(|v| v[3] == (byte << 24) | 0x123456));
        }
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
        let lanes = Lanes::new([&mesh].into_iter(), [].into_iter(), 0.0065);
        assert_eq!([[2000, 700], [21_000, 20_500], [25_900, 26_300], [60_000, 0]].map(|p| lanes.at(p).0), [0, 16384, 16384, 0]);
        assert_eq!([[2000, 700], [60_000, 0]].map(|p| lanes.at(p).2), [455, 0xffff]);
        // On through the bend, 37 m to the corner and 19 beyond it.
        let along = |x, y| lanes.at([x, y]).1 as f32 * ALONG;
        let (a, corner, b) = (along(20_000, 20_000), along(24_000, 24_000), along(26_000, 26_060));
        assert!(((a - corner).abs() - 36.77).abs() < 0.1 && ((b - corner).abs() - 18.66).abs() < 0.1 && (a < corner) == (corner < b), "{a} {corner} {b}");
    }

    #[test]
    fn paving_is_split_where_the_kerb_bends() {
        // A quarter of a circle of 5 m, and coarse paving within it.
        let round = |i: usize, r: f32| { let (s, c) = (i as f32 / 16. * PI / 2.).sin_cos(); [(c * r / 0.0065) as i32, (s * r / 0.0065) as i32] };
        let mut kerb = Triangles::default();
        for i in 0..16 {
            let first = kerb.vertices.len() as u32;
            kerb.vertices.extend([(round(i, 5.), 0), (round(i + 1, 5.), 0), (round(i + 1, 5.), 120)].map(|(p, h)| vertex(p[0], p[1], h, [0; 2])));
            kerb.indices.extend([first, first + 1, first + 2]);
        }
        let lanes = Lanes::new([&kerb].into_iter(), [].into_iter(), 0.0065);
        let corner = |i: usize, r: f32| { let p = round(i, r); vertex(p[0], p[1], 0, [0; 2]) };
        let mut mesh = Triangles { vertices: vec![corner(0, 2.), corner(16, 2.)], indices: vec![], runs: vec![] };
        mesh.vertices.extend((0..=16).map(|i| corner(i, 5.)));
        for i in 0..16u32 { mesh.indices.extend([if i < 8 { 0 } else { 1 }, 2 + i, 3 + i]); }
        mesh.indices.extend([0, 10, 1]);
        let fine = lanes.paved(&mesh);
        let area = |m: &Triangles| m.indices.chunks_exact(3).map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| m.vertices[i as usize].at.map(i64::from));
            (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        }).collect::<Vec<_>>();
        let (before, after) = (area(&mesh), area(&fine.mesh));
        // Covers the same, all of it still facing up, and the rim as it was.
        assert!(after.iter().all(|a| *a > 0) && (before.iter().sum::<i64>() - after.iter().sum::<i64>()).abs() < 9000);
        assert!(after.len() > 30 && after.len() < 400 && fine.parents.len() + 19 == fine.mesh.vertices.len(), "{}", after.len());
        assert!(fine.mesh.vertices[19..].iter().all(|v| (v.at[0] as f32).hypot(v.at[1] as f32) * 0.0065 < 4.99));
        assert!(fine.ways.iter().all(|w| *w == fine.ways[0]));
    }

    /// Slabs on both sides of a border fit, whatever else of a kerb each tile
    /// knows, and also where the nearest kerb is in the other one.
    #[test]
    fn slabs_go_on_across_a_border() {
        const M: f32 = 0.0065;
        const E: i32 = RENDER_EXTENT as i32;
        // A bent kerb that crosses the border at (E, 30 000), seen by the tile
        // west of it and by the one east.
        let line = [[E - 9000, 24_000], [E - 5000, 27_000], [E, 30_000], [E + 4000, 32_400], [E + 7000, 36_000], [E + 11_000, 36_500]];
        let kerb = |points: &[[i32; 2]], by: i32| {
            let mut mesh = Triangles::default();
            for w in points.windows(2) {
                let first = mesh.vertices.len() as u32;
                mesh.vertices.extend([(w[0], 0), (w[1], 0), (w[1], 120)].map(|(p, h)| vertex(p[0] - by, p[1], h, [0; 2])));
                mesh.indices.extend([first, first + 1, first + 2]);
            }
            Lanes::new([&mesh].into_iter(), [].into_iter(), M)
        };
        let (west, east) = (kerb(&line[..3], 0), kerb(&line[2..], E));
        for y in [29_000, 29_500, 30_000, 30_300] {
            let (a, b) = (west.at([E, y]), east.at([0, y]));
            // The same row, and as far from a joint.
            assert!(a.2.abs_diff(b.2) <= 3, "{y}: {} and {} cm", a.2, b.2);
            let joint = |v: u32| { let t = (v as f32 * ALONG / SLAB).fract(); t.min(1. - t) * SLAB };
            assert!((joint(a.1) - joint(b.1)).abs() < 0.05, "{y}: {} and {} m", joint(a.1), joint(b.1));
        }
        // One that crosses the tile has a joint at both ends.
        let across = kerb(&[[0, 500], [20_000, 900], [E, 300]], 0);
        for x in [0, E] { let v = across.at([x, if x == 0 { 500 } else { 300 }]).1 as f32 * ALONG / SLAB; assert!((v - v.round()).abs() < 0.02, "{v}"); }
    }

    #[test]
    fn slivers_and_gaps_between_kerbs_are_closed() {
        // 10 m, on from 3 cm beside its end, and 4 m that lie on the first.
        let edges = joined(vec![[[0, 0], [1000, 0]], [[1002, 2], [2000, 0]], [[1000, 0], [1002, 2]], [[300, 1], [700, 1]]], 0.01);
        assert_eq!(edges, [[[0, 0], [300, 1]], [[300, 1], [700, 1]], [[700, 1], [1000, 0]], [[1000, 0], [2000, 0]]]);
    }

    #[test]
    fn a_ring_of_kerbs_is_counted_once_around() {
        let ring = [[0, 0], [1000, 0], [1000, 1000], [0, 1000]];
        let edges: Vec<Edge> = (0..4).map(|i| [ring[i], ring[(i + 1) % 4]]).collect();
        let mut runs = along(&edges, 0.01).0.concat();
        runs.sort_by(f32::total_cmp);
        assert_eq!(runs, [0., 10., 10., 20., 20., 30., 30., 40.].map(|v| v + 8. * SLAB));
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
