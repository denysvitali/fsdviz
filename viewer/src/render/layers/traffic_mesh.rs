//! Procedural meshes for road objects (riders, vehicle trim, signal heads,
//! signs) and instance placement. A [`Mesh`] batches flat-coloured
//! primitives into one palette part (colours from a 16 × 16 texture, so a
//! whole mesh is one draw) and one paint part that takes the instance's
//! track colour. Coordinates: metres, Y up, models face −Z.
use crate::log::model::Track;
use crate::render::glb::Part;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
use crate::render::gpu::texture_2d;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
use crate::render::material::Alpha;
use crate::render::material::MaterialParams;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
use crate::render::model::{GpuModel, Uploader};
#[cfg(any(target_arch = "wasm32", feature = "native"))]
use crate::render::renderer::{ModelId, Renderer};
#[cfg(any(target_arch = "wasm32", feature = "native"))]
use crate::render::texture;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
use crate::render::uniforms::Instance;
use glam::{Mat3, Mat4, Quat, Vec2, Vec3};
use std::f32::consts::{PI, TAU};

/// What colours a primitive: an sRGB hex, rough like the material, smooth
/// (glass, lacquer, lenses) or bare metal, or the instance's track colour.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ink {
    Hex(u32),
    Gloss(u32),
    Metal(u32),
    Paint,
}

pub const PAINT: Ink = Ink::Paint;

/// Shorthand for [`Ink::Hex`].
pub const fn hex(c: u32) -> Ink {
    Ink::Hex(c)
}

const PALETTE: usize = 16;
/// Edge of the cubes a distant mesh is simplified by, metres. A texel of the
/// sun's map is 6 cm.
pub const COARSE: f32 = 0.05;

#[derive(Default)]
struct Buffers {
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    uvs: Vec<[f32; 2]>,
    indices: Vec<u32>,
    far: Vec<u16>,
}

impl Buffers {
    fn part(&self) -> Part<'static> {
        Part::from_arrays(&self.positions, &self.normals, &self.uvs, &self.indices)
    }

    /// The same surface from afar and for the sun: vertices of one colour in
    /// the same cube become one, unless they face different ways. So a pole
    /// thinner than the cube keeps its sides.
    fn coarse(&self) -> Vec<u32> {
        let mut first = std::collections::HashMap::new();
        let merged: Vec<u32> = self.positions.iter().zip(&self.normals).enumerate().map(|(i, (p, n))| {
            let cube = p.map(|x| (x / COARSE).floor() as i32);
            let uv = self.uvs.get(i).map(|uv| uv.map(f32::to_bits));
            *first.entry((cube, n.map(|x| x > 0.), uv)).or_insert(i as u32)
        }).collect();
        let (triangles, _) = self.indices.as_chunks::<3>();
        triangles.iter().map(|t| t.map(|i| merged[i as usize]))
            .filter(|[a, b, c]| a != b && b != c && c != a).flatten().collect()
    }

    /// With the coarse mesh, if it saves enough.
    fn detailed(&self) -> Part<'_> {
        let mut part: Part<'_> = self.part();
        if !self.far.is_empty() {
            part.far = Some(std::borrow::Cow::Borrowed(bytemuck::cast_slice(&self.far)));
            return part;
        }
        if part.index_u32 { return part; }
        let coarse = self.coarse();
        if !coarse.is_empty() && 4 * coarse.len() < 3 * self.indices.len() {
            part.far = Some(coarse.iter().flat_map(|&i| (i as u16).to_le_bytes()).collect::<Vec<_>>().into());
        }
        part
    }
}

/// A procedural mesh under construction.
#[derive(Default)]
pub struct Mesh {
    palette: Vec<Ink>,
    solid: Buffers,
    paint: Buffers,
}

impl Mesh {
    pub fn new() -> Mesh {
        Mesh::default()
    }

    /// Positions, normals and triangles of what is [`Ink::Paint`].
    pub fn painted(&self) -> (&[[f32; 3]], &[[f32; 3]], &[u32]) {
        (&self.paint.positions, &self.paint.normals, &self.paint.indices)
    }

    pub fn is_empty(&self) -> bool {
        self.solid.indices.is_empty() && self.paint.indices.is_empty()
    }

    pub fn triangles(&self) -> usize {
        (self.solid.indices.len() + self.paint.indices.len()) / 3
    }

    #[cfg(test)]
    pub fn inks(&self) -> &[Ink] {
        &self.palette
    }

    /// Texel centre of `ink` in the palette (256 at most; extra ones reuse
    /// the last slot).
    fn uv(&mut self, ink: Ink) -> [f32; 2] {
        let i = match self.palette.iter().position(|&c| c == ink) {
            Some(i) => i,
            None if self.palette.len() < PALETTE * PALETTE => {
                self.palette.push(ink);
                self.palette.len() - 1
            }
            None => PALETTE * PALETTE - 1,
        };
        let n = PALETTE as f32;
        [((i % PALETTE) as f32 + 0.5) / n, ((i / PALETTE) as f32 + 0.5) / n]
    }

    /// Adds indexed triangles (local positions and normals) moved by `m`.
    pub fn add(&mut self, ink: Ink, m: Mat4, positions: &[Vec3], normals: &[Vec3], indices: &[u32]) {
        self.add_lod(ink, m, positions, normals, indices, None);
    }

    /// Keep the distant triangles only if they cover the whole batch.
    /// The GLB reader has checked their indices against these vertices.
    pub(super) fn add_lod(&mut self, ink: Ink, m: Mat4, positions: &[Vec3], normals: &[Vec3], indices: &[u32], far: Option<&[u8]>) {
        let uv = (ink != Ink::Paint).then(|| self.uv(ink));
        let b = if uv.is_some() { &mut self.solid } else { &mut self.paint };
        let base = b.positions.len() as u32;
        let nm = Mat3::from_mat4(m).inverse().transpose();
        for (p, n) in positions.iter().zip(normals) {
            b.positions.push(m.transform_point3(*p).to_array());
            b.normals.push((nm * *n).normalize_or(Vec3::Y).to_array());
            if let Some(uv) = uv {
                b.uvs.push(uv);
            }
        }
        if let Some(bytes) = far.filter(|_| (base == 0 || !b.far.is_empty()) && b.positions.len() <= usize::from(u16::MAX)) {
            b.far.extend(bytes.as_chunks::<2>().0.iter().map(|&i| base as u16 + u16::from_le_bytes(i)));
        } else {
            b.far.clear();
        }
        b.indices.extend(indices.iter().map(|i| base + i));
    }

    /// Triangles a-b-c and c-b-d (three.js panel order), one flat normal.
    pub fn quad(&mut self, a: Vec3, b: Vec3, c: Vec3, d: Vec3, ink: Ink) {
        let n = (b - a).cross(c - a).normalize_or(Vec3::Y);
        self.add(ink, Mat4::IDENTITY, &[a, b, c, d], &[n; 4], &[0, 1, 2, 2, 1, 3]);
    }

    /// An upright box with edges rounded by `round` (0: sharp).
    pub fn rounded_box(&mut self, center: Vec3, size: Vec3, ink: Ink, round: f32) {
        self.box_at(Mat4::from_translation(center), size, ink, round);
    }

    /// The same box in any pose: a cube cut where its rounding starts, so
    /// the faces between stay flat, and pulled onto an inner box.
    pub fn box_at(&mut self, m: Mat4, size: Vec3, ink: Ink, round: f32) {
        let half = size * 0.5;
        let r = round.min(half.min_element() * 0.995).max(0.0);
        let inner = half - Vec3::splat(r);
        // Broad curves get another cut, at half their 45° share.
        let soft = r > 0.04 && r > 0.3 * half.min_element();
        let cuts = |axis: usize| -> Vec<f32> {
            let (h, i) = (half[axis], inner[axis]);
            if r == 0.0 {
                vec![-h, h]
            } else if soft {
                let mid = i + r * (PI / 8.0).tan();
                vec![-h, -mid, -i, i, mid, h]
            } else {
                vec![-h, -i, i, h]
            }
        };
        let (mut positions, mut normals, mut indices) = (vec![], vec![], vec![]);
        for axis in 0..3 {
            let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
            let (across, up) = (cuts(u), cuts(v));
            let n = across.len() as u32;
            for sign in [-1.0f32, 1.0] {
                let mut normal = Vec3::ZERO;
                normal[axis] = sign;
                let base = positions.len() as u32;
                for &b in &up {
                    for &a in &across {
                        let mut p = Vec3::ZERO;
                        (p[axis], p[u], p[v]) = (sign * half[axis], a, b);
                        let core = p.clamp(-inner, inner);
                        let out = (p - core).normalize_or(normal);
                        positions.push(if r > 0.0 { core + out * r } else { p });
                        normals.push(if r > 0.0 { out } else { normal });
                    }
                }
                for j in 0..n - 1 {
                    for i in 0..n - 1 {
                        let a = base + j * n + i;
                        let (b, c, d) = (a + 1, a + n, a + n + 1);
                        // Counter-clockwise seen from outside.
                        if sign > 0.0 {
                            indices.extend_from_slice(&[a, b, d, a, d, c]);
                        } else {
                            indices.extend_from_slice(&[a, d, b, a, c, d]);
                        }
                    }
                }
            }
        }
        self.add(ink, m, &positions, &normals, &indices);
    }

    /// A solid through `rings`, bottom to top along Y, its ends flat. Each
    /// ring is [y, centre x, centre z, half width x, half depth z]: an oval at
    /// `power` 1, a rounded rectangle at 0.2. The surface is smooth unless a
    /// ring repeats, which leaves a crease.
    pub fn loft(&mut self, m: Mat4, rings: &[[f32; 5]], power: f32, segments: u32, ink: Ink) {
        let bent = |x: f32| x.signum() * x.abs().powf(power);
        let positions = rings.iter().flat_map(|&[y, cx, cz, hx, hz]| {
            (0..segments).map(move |i| {
                let (sin, cos) = (TAU * i as f32 / segments as f32).sin_cos();
                // Exact zeros: a small power would blow up what is left of them.
                let [x, z] = [cos, sin].map(|k| if k.abs() < 1e-5 { 0.0 } else { bent(k) });
                Vec3::new(cx + hx * x, y, cz + hz * z)
            })
        }).collect();
        self.skin(m, positions, segments, ink);
    }

    /// A limb through joints, [position, radius] each, in one smooth skin
    /// with round ends.
    pub fn tube(&mut self, joints: &[(Vec3, f32)], segments: u32, ink: Ink) {
        let end = joints.len() - 1;
        let along = |i: usize| (joints[(i + 1).min(end)].0 - joints[i.saturating_sub(1)].0).normalize_or(Vec3::Y);
        // One side to start from for all rings, or the skin would twist.
        let whole = (joints[end].0 - joints[0].0).normalize_or(Vec3::Y);
        let side = if whole.x.abs() > 0.9 { Vec3::Y } else { Vec3::X };
        let mut positions = vec![];
        let mut ring = |at: Vec3, axis: Vec3, r: f32| {
            let u = side.reject_from_normalized(axis).normalize_or(side);
            let w = u.cross(axis);
            positions.extend((0..segments).map(|i| {
                let (sin, cos) = (TAU * i as f32 / segments as f32).sin_cos();
                at + (u * cos + w * sin) * r
            }));
        };
        let cap = [(0.95, 0.31), (0.6, 0.8)];
        for (out, r) in cap { ring(joints[0].0 - along(0) * joints[0].1 * out, along(0), joints[0].1 * r); }
        for (i, &(at, r)) in joints.iter().enumerate() { ring(at, along(i), r); }
        for (out, r) in cap.into_iter().rev() { ring(joints[end].0 + along(end) * joints[end].1 * out, along(end), joints[end].1 * r); }
        self.skin(Mat4::IDENTITY, positions, segments, ink);
    }

    /// Skins rings of `segments` points each and closes both ends.
    fn skin(&mut self, m: Mat4, mut positions: Vec<Vec3>, segments: u32, ink: Ink) {
        let rows = positions.len() as u32 / segments;
        let mut normals = vec![Vec3::ZERO; positions.len()];
        let mut indices = vec![];
        for k in 0..rows - 1 {
            let ring = |k: u32| &positions[(k * segments) as usize..((k + 1) * segments) as usize];
            if ring(k) == ring(k + 1) { continue; }
            for i in 0..segments {
                let a = k * segments + i;
                let b = k * segments + (i + 1) % segments;
                for t in [[a, a + segments, b], [b, a + segments, b + segments]] {
                    let [p, q, r] = t.map(|i| positions[i as usize]);
                    // Its length weighs a face by its area: broad ones stay flat.
                    let n = (q - p).cross(r - p);
                    t.iter().for_each(|&i| normals[i as usize] += n);
                    indices.extend(t);
                }
            }
        }
        for (ring, up) in [(0, false), (rows - 1, true)] {
            let base = positions.len() as u32;
            let rim = positions[(ring * segments) as usize..][..segments as usize].to_vec();
            // Half a ring apart, so for any outline this points along the solid.
            let (quarter, half) = (segments as usize / 4, segments as usize / 2);
            let axis = (rim[quarter] - rim[quarter + half]).cross(rim[0] - rim[half]).normalize_or(Vec3::Y);
            positions.push(rim.iter().sum::<Vec3>() / segments as f32);
            positions.extend(rim);
            normals.resize(positions.len(), if up { axis } else { -axis });
            for i in 0..segments {
                let (a, b) = (base + 1 + i, base + 1 + (i + 1) % segments);
                indices.extend(if up { [base, b, a] } else { [base, a, b] });
            }
        }
        self.add(ink, m, &positions, &normals, &indices);
    }

    /// A sphere (12 × 8), squashed vertically by `squash`.
    pub fn ball(&mut self, center: Vec3, r: f32, ink: Ink, squash: f32) {
        let profile: Vec<Vec2> = (0..=8).map(|i| {
            let a = PI * i as f32 / 8.0 - PI / 2.0;
            Vec2::new(r * a.cos(), r * a.sin())
        }).collect();
        let m = Mat4::from_translation(center) * Mat4::from_scale(Vec3::new(1.0, squash, 1.0));
        self.lathe(m, &profile, 12, ink);
    }

    /// A capsule of radius `r` from `a` to `b`.
    pub fn limb(&mut self, a: Vec3, b: Vec3, r: f32, ink: Ink) {
        self.taper(a, b, [r; 2], ink);
    }

    /// A capsule whose radius changes from `ra` at `a` to `rb` at `b` (8
    /// sides, 2 cap rings).
    pub fn taper(&mut self, a: Vec3, b: Vec3, [ra, rb]: [f32; 2], ink: Ink) {
        let d = b - a;
        let length = d.length().max(ra + rb + 0.001);
        let mut profile = vec![];
        for (r, end) in [(ra, -1.0f32), (rb, 1.0)] {
            for i in 0..=2 {
                let t = PI / 4.0 * (if end < 0.0 { 2 - i } else { i }) as f32;
                profile.push(Vec2::new(r * t.cos(), end * (length / 2.0 - r + r * t.sin())));
            }
        }
        let rotation = Quat::from_rotation_arc(Vec3::Y, d.normalize_or(Vec3::Y));
        self.lathe(Mat4::from_rotation_translation(rotation, (a + b) * 0.5), &profile, 8, ink);
    }

    /// Revolves `profile` (x radius, y height, bottom to top) about Y.
    pub fn lathe(&mut self, m: Mat4, profile: &[Vec2], segments: u32, ink: Ink) {
        let (mut positions, mut normals, mut indices) = (vec![], vec![], vec![]);
        let rows = profile.len() as u32;
        for s in 0..=segments {
            let a = TAU * s as f32 / segments as f32;
            let (sin, cos) = a.sin_cos();
            for (k, p) in profile.iter().enumerate() {
                // Profile tangent → outward normal in the (radius, height) plane.
                let prev = profile[k.saturating_sub(1)];
                let next = profile[(k + 1).min(profile.len() - 1)];
                let t = (next - prev).normalize_or(Vec2::Y);
                let n2 = Vec2::new(t.y, -t.x);
                positions.push(Vec3::new(p.x * sin, p.y, p.x * cos));
                normals.push(Vec3::new(n2.x * sin, n2.y, n2.x * cos));
            }
        }
        for s in 0..segments {
            for k in 0..rows - 1 {
                let a = s * rows + k;
                let b = a + rows;
                indices.extend_from_slice(&[a, b, a + 1, a + 1, b, b + 1]);
            }
        }
        self.add(ink, m, &positions, &normals, &indices);
    }

    /// A ring tube of `radius` and `tube` about Z (three.js TorusGeometry, 6 × 28).
    pub fn torus(&mut self, m: Mat4, radius: f32, tube: f32, ink: Ink) {
        let (mut positions, mut normals, mut indices) = (vec![], vec![], vec![]);
        let (radial, tubular) = (6u32, 28u32);
        for j in 0..=radial {
            for i in 0..=tubular {
                let u = TAU * i as f32 / tubular as f32;
                let v = TAU * j as f32 / radial as f32;
                let centre = Vec3::new(radius * u.cos(), radius * u.sin(), 0.0);
                let p = Vec3::new((radius + tube * v.cos()) * u.cos(), (radius + tube * v.cos()) * u.sin(), tube * v.sin());
                positions.push(p);
                normals.push((p - centre).normalize_or(Vec3::Z));
            }
        }
        for j in 1..=radial {
            for i in 1..=tubular {
                let a = (tubular + 1) * j + i - 1;
                let b = (tubular + 1) * (j - 1) + i - 1;
                let c = (tubular + 1) * (j - 1) + i;
                let d = (tubular + 1) * j + i;
                indices.extend_from_slice(&[a, b, d, b, c, d]);
            }
        }
        self.add(ink, m, &positions, &normals, &indices);
    }

    /// A cylinder along Y, centred, with `[top, bottom]` radii,
    /// optionally capped.
    pub fn cylinder(&mut self, m: Mat4, [top, bottom]: [f32; 2], height: f32, segments: u32, ink: Ink, capped: bool) {
        let h = height / 2.0;
        self.lathe(m, &[Vec2::new(bottom, -h), Vec2::new(top, h)], segments, ink);
        if capped {
            for (y, r, up) in [(h, top, true), (-h, bottom, false)] {
                let flip = if up { Mat4::from_rotation_x(-PI / 2.0) } else { Mat4::from_rotation_x(PI / 2.0) };
                self.disc(m * Mat4::from_translation(Vec3::Y * y) * flip, r, segments, ink);
            }
        }
    }

    /// A disc facing +Z.
    pub fn disc(&mut self, m: Mat4, radius: f32, segments: u32, ink: Ink) {
        self.ring(m, 0.0, radius, segments, ink);
    }

    /// An annulus facing +Z.
    pub fn ring(&mut self, m: Mat4, inner: f32, outer: f32, segments: u32, ink: Ink) {
        let (mut positions, mut indices) = (vec![], vec![]);
        for s in 0..=segments {
            let a = TAU * s as f32 / segments as f32;
            let d = Vec3::new(a.cos(), a.sin(), 0.0);
            positions.push(d * inner);
            positions.push(d * outer);
        }
        for s in 0..segments {
            let a = 2 * s;
            indices.extend_from_slice(&[a, a + 1, a + 2, a + 2, a + 1, a + 3]);
        }
        let normals = vec![Vec3::Z; positions.len()];
        self.add(ink, m, &positions, &normals, &indices);
    }

    /// A flat simple polygon in the XY plane facing +Z (ear clipping).
    pub fn polygon(&mut self, m: Mat4, points: &[Vec2], ink: Ink) {
        let indices = triangulate(points);
        let positions: Vec<Vec3> = points.iter().map(|p| p.extend(0.0)).collect();
        let normals = vec![Vec3::Z; positions.len()];
        self.add(ink, m, &positions, &normals, &indices);
    }

    /// Moves every vertex so the mesh is centred on X/Z and stands on Y 0
    /// (the template frame tracks are placed in). Returns the new size.
    pub fn stand(&mut self) -> Vec3 {
        let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
        for p in self.solid.positions.iter().chain(&self.paint.positions) {
            lo = lo.min(Vec3::from(*p));
            hi = hi.max(Vec3::from(*p));
        }
        if lo.x > hi.x {
            return Vec3::ZERO;
        }
        let shift = Vec3::new((lo.x + hi.x) / 2.0, lo.y, (lo.z + hi.z) / 2.0);
        for p in self.solid.positions.iter_mut().chain(self.paint.positions.iter_mut()) {
            *p = (Vec3::from(*p) - shift).to_array();
        }
        hi - lo
    }

    #[cfg(any(target_arch = "wasm32", feature = "native"))]
    /// Uploads the palette part with `solid` and the paint part with
    /// `paint` (whose colour the instances replace).
    pub fn upload(self, up: &Uploader, solid: MaterialParams, paint: MaterialParams) -> GpuModel {
        let mut parts = vec![];
        let finishes = !self.palette.iter().all(|ink| matches!(ink, Ink::Hex(_)));
        if !self.solid.indices.is_empty() {
            let mut params = MaterialParams { base: [1.0; 4], base_texture: Some(0), ..solid };
            // Most meshes have one finish, and save the texture read.
            if finishes {
                (params.orm_texture, params.orm_pbr, params.metallic) = (Some(0), true, 1.0);
            }
            parts.push((self.solid.detailed(), params));
        }
        if !self.paint.indices.is_empty() {
            parts.push((self.paint.detailed(), MaterialParams { paint: true, base_texture: None, ..paint }));
        }
        let mut rgba = vec![255u8; PALETTE * PALETTE * 4];
        let mut orm = rgba.clone();
        for (i, ink) in self.palette.iter().enumerate() {
            // Share of the material's roughness, and metal.
            let (c, finish) = match *ink {
                Ink::Hex(c) => (c, [255, 0]),
                Ink::Gloss(c) => (c, [36, 0]),
                Ink::Metal(c) => (c, [96, 255]),
                Ink::Paint => unreachable!("kept out of the palette"),
            };
            rgba[i * 4..i * 4 + 3].copy_from_slice(&[(c >> 16) as u8, (c >> 8) as u8, c as u8]);
            orm[i * 4 + 1..i * 4 + 3].copy_from_slice(&finish);
        }
        let n = PALETTE as u32;
        let texture = |bytes: &[u8], format| texture::pixels(&up.device, &up.queue, n, n, bytes, format);
        let view = texture(&rgba, wgpu::TextureFormat::Rgba8UnormSrgb);
        let orm = finishes.then(|| texture(&orm, wgpu::TextureFormat::Rgba8Unorm));
        GpuModel::textured_parts(up, &parts, Some(&view), orm.as_ref())
    }
}

/// Ear clipping for a small simple polygon (either winding); indices make
/// counter-clockwise triangles.
pub fn triangulate(points: &[Vec2]) -> Vec<u32> {
    let n = points.len();
    if n < 3 {
        return vec![];
    }
    let area: f32 = (0..n).map(|i| points[i].perp_dot(points[(i + 1) % n])).sum();
    let mut ring: Vec<usize> = if area >= 0.0 { (0..n).collect() } else { (0..n).rev().collect() };
    let mut out = Vec::with_capacity((n - 2) * 3);
    let mut guard = 0;
    while ring.len() > 3 && guard < n * n {
        guard += 1;
        let m = ring.len();
        let ear = (0..m).find(|&i| {
            let (a, b, c) = (points[ring[(i + m - 1) % m]], points[ring[i]], points[ring[(i + 1) % m]]);
            if (b - a).perp_dot(c - b) <= 0.0 {
                return false;
            }
            ring.iter().all(|&k| {
                let p = points[k];
                if p == a || p == b || p == c {
                    return true;
                }
                let s = |u: Vec2, v: Vec2| (v - u).perp_dot(p - u);
                !(s(a, b) >= 0.0 && s(b, c) >= 0.0 && s(c, a) >= 0.0)
            })
        });
        let Some(i) = ear else { break };
        let m = ring.len();
        out.extend([ring[(i + m - 1) % m], ring[i], ring[(i + 1) % m]].map(|k| k as u32));
        ring.remove(i);
    }
    if ring.len() == 3 {
        out.extend(ring.iter().map(|&k| k as u32));
    }
    out
}

/// A lit, rough plastic for procedural meshes.
pub fn matte(roughness: f32) -> MaterialParams {
    MaterialParams { roughness, env: 0.6, ..Default::default() }
}

/// An unlit material (three.js MeshBasicMaterial): lamps, overlays.
pub fn unlit(double_sided: bool) -> MaterialParams {
    MaterialParams { unlit: true, double_sided, casts_shadow: false, ..Default::default() }
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
/// A soft round shadow under small objects: a decal textured with a
/// radial falloff (riders.ts `contact`), on a 1 × 1 quad.
pub fn contact_shadow(up: &Uploader, opacity: f32) -> GpuModel {
    const N: usize = 32;
    let mut rgba = vec![0u8; N * N * 4];
    for y in 0..N {
        for x in 0..N {
            let d = ((x as f32 + 0.5 - N as f32 / 2.0).hypot(y as f32 + 0.5 - N as f32 / 2.0) / (N as f32 / 2.0)).min(1.0);
            let a = if d < 0.125 { 1.0 } else { 1.0 - (d - 0.125) / 0.875 };
            rgba[(y * N + x) * 4..][..4].copy_from_slice(&[0x0b, 0x17, 0x29, (a * opacity * 255.0) as u8]);
        }
    }
    let view = texture::pixels(&up.device, &up.queue, N as u32, N as u32, &rgba, wgpu::TextureFormat::Rgba8UnormSrgb);
    let positions = [[-0.5, 0.003, -0.5], [0.5, 0.003, -0.5], [-0.5, 0.003, 0.5], [0.5, 0.003, 0.5]];
    let part = Part::from_arrays(&positions, &[[0.0, 1.0, 0.0]; 4], &[[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]], &[0, 2, 1, 1, 2, 3]);
    let params = MaterialParams {
        base: [1.0; 4],
        unlit: true,
        alpha: Alpha::Batched,
        double_sided: true,
        order: 18,
        casts_shadow: false,
        base_texture: Some(0),
        ..Default::default()
    };
    GpuModel::from_parts(up, &[(part, params)], Some(&view))
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
/// A square power-of-two texture from RGBA with a box-filtered mip chain
/// built on the CPU (baked shell textures stay crisp up close and calm
/// in the distance).
pub fn mipped_texture(up: &Uploader, size: u32, rgba: &[u8], format: wgpu::TextureFormat) -> wgpu::TextureView {
    let levels = 32 - size.max(1).leading_zeros();
    let texture = empty_texture(up, size, levels, format);
    write_mips(up, &texture, [0; 2], size, rgba);
    texture.create_view(&Default::default())
}

/// One for [`write_mips`], zero until then.
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub fn empty_texture(up: &Uploader, size: u32, levels: u32, format: wgpu::TextureFormat) -> wgpu::Texture {
    let usage = wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST;
    up.device.create_texture(&wgpu::TextureDescriptor { mip_level_count: levels, ..texture_2d("baked", [size; 2], format, usage) })
}

/// Writes a square of `size` at `corner`, both powers of two, and its
/// box-filtered smaller versions.
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub fn write_mips(up: &Uploader, texture: &wgpu::Texture, corner: [u32; 2], size: u32, rgba: &[u8]) {
    let mut level = rgba.to_vec();
    let mut edge = size as usize;
    for mip in 0..texture.mip_level_count() {
        let [x, y] = corner.map(|v| v >> mip);
        crate::render::gpu::write_texture(&up.queue,
            wgpu::TexelCopyTextureInfo { texture, mip_level: mip, origin: wgpu::Origin3d { x, y, z: 0 }, aspect: wgpu::TextureAspect::All },
            &level,
            wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(4 * edge as u32), rows_per_image: None },
            wgpu::Extent3d { width: edge as u32, height: edge as u32, depth_or_array_layers: 1 },
        );
        if edge == 1 {
            break;
        }
        let half = edge / 2;
        let mut next = vec![0u8; half * half * 4];
        for y in 0..half {
            for x in 0..half {
                for c in 0..4 {
                    let at = |dx: usize, dy: usize| u32::from(level[((2 * y + dy) * edge + 2 * x + dx) * 4 + c]);
                    next[(y * half + x) * 4 + c] = ((at(0, 0) + at(1, 0) + at(0, 1) + at(1, 1) + 2) / 4) as u8;
                }
            }
        }
        level = next;
        edge = half;
    }
}

/// A unit quad in the XZ plane (0..1 on both axes), for strips placed by
/// [`affine`] instances.
pub fn unit_quad() -> Part<'static> {
    Part::from_arrays(
        &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 1.0]],
        &[[0.0, 1.0, 0.0]; 4],
        &[],
        &[0, 2, 1, 1, 2, 3],
    )
}

/// A unit cube centred on the origin.
pub fn unit_box() -> Part<'static> {
    let mut m = Mesh::new();
    m.rounded_box(Vec3::ZERO, Vec3::ONE, PAINT, 0.0);
    m.paint.part()
}

/// Open along Z so end caps cannot show through adjacent translucent spans.
pub fn unit_strip() -> Part<'static> {
    let mut m = Mesh::new();
    for n in [Vec3::X, Vec3::Y, Vec3::NEG_X, Vec3::NEG_Y] {
        let (p, u, v) = (n * 0.5, Vec3::Z.cross(n) * 0.5, Vec3::Z * 0.5);
        m.quad(p - u - v, p + u - v, p - u + v, p + u + v, PAINT);
    }
    m.paint.part()
}

/// Maps the unit quad onto the parallelogram `origin`, `origin + u`,
/// `origin + v` (unlit strips only: the normal is not kept).
pub fn affine(origin: Vec3, u: Vec3, v: Vec3) -> Mat4 {
    Mat4::from_cols(u.extend(0.0), u.cross(v).normalize_or(Vec3::Y).extend(0.0), v.extend(0.0), origin.extend(1.0))
}

/// The scene transform of a track's box for a template of `size` (centred
/// on X/Z, standing on Y 0, nose toward −Z): scene.ts's position, heading
/// and scale.
pub fn track_matrix(t: &Track, size: Vec3) -> Mat4 {
    let scale = Vec3::new(t.width, t.height, t.length) / size.max(Vec3::splat(1e-3));
    Mat4::from_translation(Vec3::new(-t.y, 0.012, -t.x)) * Mat4::from_rotation_y(-t.yaw) * Mat4::from_scale(scale)
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
/// Sets a model's instances only when they changed (paused frames stay
/// clean) and shows it when it has any.
pub fn set_instances(r: &mut Renderer, id: ModelId, instances: &[Instance]) {
    if r.model(id).instances() != instances {
        r.model_mut(id).set_instances(instances);
    }
}

/// Converts f64 scene coordinates.
pub fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0] as f32, p[1] as f32, p[2] as f32)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distant_clothing_shares_vertices_and_never_drops_a_garment() {
        use crate::render::{glb, layers::traffic_models::pedestrian};
        let bytes = glb::models::generic("pedestrian");
        let mut data = glb::parse(&bytes, false).unwrap();
        let (m, _) = pedestrian(&data);
        for batch in [&m.solid, &m.paint] {
            let p = batch.detailed();
            assert_eq!(p.far.as_deref(), Some(bytemuck::cast_slice(batch.far.as_slice())));
            assert!(2 * batch.far.len() < batch.indices.len());
            assert!(batch.far.iter().all(|&i| u32::from(i) < p.vertex_count));
        }
        // Indices were local to each garment before it joined the palette.
        let mut start = 0;
        for part in &mut data.parts {
            let name = &data.materials[part.material].name;
            if name == "jacket" { continue; }
            let end = start + part.vertex_count;
            assert!(m.solid.far.iter().any(|&i| (start..end).contains(&u32::from(i))), "{name}");
            if name == "skin" { part.far = None; }
            start = end;
        }
        let (fallback, _) = pedestrian(&data);
        assert!(fallback.solid.far.is_empty());
        assert_eq!(fallback.solid.indices, m.solid.indices);
        assert_eq!(fallback.paint.far, m.paint.far);
    }

    #[test]
    fn a_coarse_mesh_is_simpler_but_keeps_thin_poles() {
        let mut m = Mesh::new();
        m.ball(Vec3::Y, 0.12, PAINT, 1.);
        let ball = m.paint.coarse().len();
        assert!(ball > 60 && 4 * ball < 3 * m.paint.indices.len(), "{ball} of {}", m.paint.indices.len());
        let mut pole = Mesh::new();
        pole.limb(Vec3::ZERO, Vec3::Y * 2., 0.015, PAINT);
        let kept: Vec<Vec3> = pole.paint.coarse().iter().map(|&i| Vec3::from(pole.paint.positions[i as usize])).collect();
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            let across = kept.iter().map(|p| p.dot(axis)).fold(f32::MIN, f32::max) - kept.iter().map(|p| p.dot(axis)).fold(f32::MAX, f32::min);
            assert!(across > 0.02, "{axis}: {across}");
        }
    }

    #[test]
    fn triangulates_concave_polygons_either_way_round() {
        // An arrow: 7 points, 5 triangles, area preserved.
        let arrow: Vec<Vec2> = [[0.0, 2.0], [1.0, 1.0], [0.4, 1.0], [0.4, 0.0], [-0.4, 0.0], [-0.4, 1.0], [-1.0, 1.0]]
            .iter()
            .map(|&[x, y]| Vec2::new(x, y))
            .collect();
        for points in [arrow.clone(), arrow.iter().rev().copied().collect()] {
            let t = triangulate(&points);
            assert_eq!(t.len(), 15);
            let area: f32 = t.chunks(3).map(|c| {
                let (a, b, c) = (points[c[0] as usize], points[c[1] as usize], points[c[2] as usize]);
                (b - a).perp_dot(c - a) / 2.0
            }).sum();
            assert!((area - 1.8).abs() < 1e-5, "{area}");
        }
    }

    #[test]
    fn splits_palette_and_paint_and_stands_on_the_ground() {
        let mut m = Mesh::new();
        m.rounded_box(Vec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, 1.0, 2.0), hex(0x123456), 0.1);
        m.ball(Vec3::ZERO, 0.5, PAINT, 1.0);
        assert_eq!(m.palette, vec![hex(0x123456)]);
        assert!(!m.solid.indices.is_empty() && !m.paint.indices.is_empty());
        assert_eq!(m.solid.uvs.len(), m.solid.positions.len());
        assert!(m.paint.uvs.is_empty());
        let size = m.stand();
        assert!((size.y - 3.0).abs() < 1e-4, "{size}");
        let lo = m.solid.positions.iter().chain(&m.paint.positions).map(|p| p[1]).fold(f32::MAX, f32::min);
        assert!(lo.abs() < 1e-5);
    }

    #[test]
    fn solids_are_closed_and_face_outwards() {
        type Build = fn(&mut Mesh);
        let builds: [(Build, f32); 6] = [
            (|m| m.rounded_box(Vec3::X, Vec3::new(1.0, 2.0, 3.0), PAINT, 0.0), 6.0),
            (|m| m.rounded_box(Vec3::X, Vec3::new(1.0, 2.0, 14.0), PAINT, 0.02), 27.99),
            (|m| m.rounded_box(Vec3::X, Vec3::splat(1.0), PAINT, 0.5), 0.45),
            (|m| m.loft(Mat4::from_rotation_x(1.0), &[[0.0, 0.0, 0.0, 1.0, 1.0], [1.0, 0.2, 0.0, 1.0, 1.0], [1.0, 0.2, 0.0, 1.0, 1.0], [2.0, 0.0, 0.3, 1.0, 1.0]], 1.0, 32, PAINT), 6.24),
            (|m| m.taper(Vec3::ZERO, Vec3::ONE, [0.2, 0.1], PAINT), 0.11),
            (|m| m.tube(&[(Vec3::ZERO, 0.1), (Vec3::new(0.0, 1.0, 0.2), 0.1), (Vec3::new(0.0, 2.0, 0.0), 0.1)], 12, PAINT), 0.064),
        ];
        for (i, (build, expected)) in builds.into_iter().enumerate() {
            let mut m = Mesh::new();
            build(&mut m);
            let at = |i: u32| (Vec3::from(m.paint.positions[i as usize]), Vec3::from(m.paint.normals[i as usize]));
            let mut volume = 0.0;
            for t in m.paint.indices.chunks(3) {
                let [(a, na), (b, nb), (c, nc)] = [at(t[0]), at(t[1]), at(t[2])];
                volume += a.dot(b.cross(c)) / 6.0;
                let face = (b - a).cross(c - a);
                assert!(face.length() < 1e-6 || face.dot(na + nb + nc) > 0.0, "{i}: a normal points inwards");
            }
            assert!((volume / expected - 1.0).abs() < 0.12, "{i}: {volume}");
        }
    }

    #[test]
    fn places_tracks_like_the_scene() {
        let t = Track { x: 20.0, y: 3.5, yaw: 0.0, width: 1.9, height: 1.5, length: 4.8, vx: f32::NAN, vy: 0.0, yaw_rate: 0., id: 1, kind: 1, alert: Default::default(), indicator: None };
        let m = track_matrix(&t, Vec3::new(1.0, 1.0, 2.0));
        let c = m.transform_point3(Vec3::ZERO);
        assert!((c - Vec3::new(-3.5, 0.012, -20.0)).length() < 1e-5);
        assert!((m.transform_vector3(Vec3::Z).length() - 2.4).abs() < 1e-5);
        let a = affine(Vec3::ONE, Vec3::X * 2.0, Vec3::Z * 3.0);
        assert_eq!(a.transform_point3(Vec3::new(1.0, 0.0, 1.0)), Vec3::new(3.0, 1.0, 4.0));
    }
}
