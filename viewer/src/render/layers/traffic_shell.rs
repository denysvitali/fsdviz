//! The firmware traffic GLBs turned into the replay's pools (models.ts
//! `trafficModels`, trafficBody.ts `trafficBody` and `trafficTrim`): the
//! shell merged and split so rubber never takes the track paint, mirror
//! housings and amber lenses conformed to the bumpers by ray casts, alloy
//! faces drawn per wheel so they can spin, and the pedestrian's outfit with
//! only the jacket in the track colour. Everything is moved into the
//! standing template frame (centred on X/Z, on Y 0) the tracks scale.
use super::riders::{SHOES, SKIN, TROUSERS};
use super::traffic_mesh::{hex, Mesh, PAINT};
use crate::analysis::traffic_body::Profile;
use crate::render::glb::{self, ModelData, Part};
use crate::render::wheels::Rig;
use crate::render::light::linear;
use crate::render::material::{Lamp, MaterialParams, Role};
use glam::{Mat4, Vec3};
use std::borrow::Cow;
use std::collections::HashMap;
use std::f32::consts::PI;

/// A part's triangles on the CPU, in model coordinates.
#[derive(Default)]
struct Soup {
    positions: Vec<Vec3>,
    /// snorm8×4 per vertex, copied as is.
    normals: Vec<[u8; 4]>,
    uvs: Vec<[f32; 2]>,
    indices: Vec<u32>,
}

fn f32_at(b: &[u8], i: usize) -> f32 {
    f32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]])
}

fn read(part: &Part, soup: &mut Soup) {
    let base = soup.positions.len() as u32;
    let n = part.vertex_count as usize;
    for i in 0..n {
        let p = &part.positions[i * 12..];
        soup.positions.push(Vec3::new(f32_at(p, 0), f32_at(p, 4), f32_at(p, 8)));
        let q = &part.normals[i * 4..];
        soup.normals.push([q[0], q[1], q[2], q[3]]);
        soup.uvs.push(match &part.uvs {
            Some(uv) => [f32_at(uv, i * 8), f32_at(uv, i * 8 + 4)],
            None => [0.0; 2],
        });
    }
    let idx = &part.indices;
    for i in 0..part.index_count as usize {
        let v = if part.index_u32 {
            u32::from_le_bytes([idx[i * 4], idx[i * 4 + 1], idx[i * 4 + 2], idx[i * 4 + 3]])
        } else {
            u32::from(u16::from_le_bytes([idx[i * 2], idx[i * 2 + 1]]))
        };
        soup.indices.push(base + v);
    }
}

fn snorm(n: [u8; 4]) -> Vec3 {
    Vec3::new(n[0] as i8 as f32, n[1] as i8 as f32, n[2] as i8 as f32) / 127.0
}

/// The firmware repeats many triangle corners. Index the ones used by
/// this material once, retaining every hard normal and UV seam. This
/// also avoids duplicating the painted shell in the tyre and cargo VBOs.
fn part(soup: &Soup, shift: Vec3, triangles: &[u32]) -> Part<'static> {
    let mut positions = vec![];
    let mut normals = vec![];
    let mut uvs = vec![];
    let mut vertices = HashMap::new();
    let mut indices = Vec::with_capacity(triangles.len());
    for &index in triangles {
        let i = index as usize;
        let p = (soup.positions[i] - shift).to_array();
        let n = soup.normals[i];
        let uv = soup.uvs[i];
        let key = (p.map(f32::to_bits), n, uv.map(f32::to_bits));
        indices.push(*vertices.entry(key).or_insert_with(|| {
            let j = positions.len() as u32;
            positions.push(p);
            normals.push(n);
            uvs.push(uv);
            j
        }));
    }
    let wide = positions.len() > usize::from(u16::MAX);
    Part {
        positions: Cow::Owned(bytemuck::cast_slice(&positions).to_vec()),
        normals: Cow::Owned(normals.into_flattened()),
        uvs: Some(Cow::Owned(bytemuck::cast_slice(&uvs).to_vec())),
        indices: Cow::Owned(if wide {
            bytemuck::cast_slice(&indices).to_vec()
        } else {
            indices.iter().flat_map(|&i| (i as u16).to_le_bytes()).collect()
        }),
        index_u32: wide,
        index_count: indices.len() as u32,
        vertex_count: positions.len() as u32,
        material: 0,
    }
}

/// The standing frame's offset from model coordinates.
fn stand_shift(min: Vec3, max: Vec3) -> Vec3 {
    Vec3::new((min.x + max.x) / 2.0, min.y, (min.z + max.z) / 2.0)
}

/// A vehicle pool's GPU-ready parts plus its procedural extras.
pub struct Vehicle {
    /// Painted shell, rubber and (large truck) the trailer box, standing
    /// frame; materials with a base texture take the [`bake`]d one.
    pub shell: Vec<(Part<'static>, MaterialParams)>,
    pub bake: Bake,
    pub size: Vec3,
    /// Mirror housings and (large truck) trailer hardware: unlit palette.
    pub trim: Mesh,
    /// Amber lenses per side (left, right), lit when that side flashes.
    pub lenses: [Mesh; 2],
}

/// What [`bake`] paints the shell texture from: the shell in the standing
/// frame and the triangles that take the window surround.
pub struct Bake {
    positions: Vec<Vec3>,
    normals: Vec<Vec3>,
    uvs: Vec<[f32; 2]>,
    triangles: Vec<u32>,
    profile: Profile,
    half_length: f32,
}

/// Splits one firmware vehicle (`profile` from analysis::traffic_body).
/// The pack gives the cabin its own atlas: only the material of the largest
/// part (the shell, doors included) is kept.
pub fn vehicle(data: ModelData, profile: &Profile) -> Vehicle {
    let truck = profile.name == "largetruck";
    let shell = data
        .parts
        .iter()
        .filter(|p| data.materials[p.material].role != Role::Ground)
        .max_by_key(|p| p.vertex_count)
        .map_or(0, |p| p.material);
    let mut soup = Soup::default();
    for p in data.parts.iter().filter(|p| p.material == shell) {
        read(p, &mut soup);
    }
    let (min, max) = (data.min, data.max);
    let shift = stand_shift(min, max);
    let size = max - min;
    let half_x = max.x - shift.x;
    // Wheel triangles: outboard and inside an axle's tyre circle. The large
    // truck's load box is aluminium, not paint (trafficBody's siding).
    let (mut paint, mut rubber, mut cargo) = (vec![], vec![], vec![]);
    for t in soup.indices.chunks_exact(3) {
        let c = (soup.positions[t[0] as usize] + soup.positions[t[1] as usize] + soup.positions[t[2] as usize]) / 3.0 - shift;
        let r = profile.radius;
        let wheel = c.x.abs() > half_x * 0.45 && profile.axles.iter().any(|a| (c.z - a).powi(2) + (c.y - r).powi(2) <= r * r);
        let list = if wheel {
            &mut rubber
        } else if truck && c.z > -2.87 && c.y > 1.05 {
            &mut cargo
        } else {
            &mut paint
        };
        list.extend_from_slice(t);
    }
    let shell_params = MaterialParams { metallic: 0.43, roughness: 0.27, env: 1.0, ..data.materials[shell].clone() };
    let lamp = Lamp {
        surface: Lamp::FASCIA, front_y: profile.lamps[0], rear_y: profile.lamps[1],
        rear_x: [0., half_x], ..Lamp::default()
    };
    let paint_params = MaterialParams {
        role: Role::TrafficShell, lamp, clearcoat: 0.54, base_texture: Some(0),
        orm_texture: Some(0), occlusion: 0.0, orm_pbr: false, paint: true, ..shell_params.clone()
    };
    let tyre_color = linear(0x15171c);
    let tyre = MaterialParams {
        paint: false,
        roughness: 0.88,
        metallic: 0.02,
        clearcoat: 0.0,
        base: [tyre_color.x, tyre_color.y, tyre_color.z, 1.0],
        base_texture: None,
        orm_texture: None,
        occlusion: 0.0,
        ..shell_params.clone()
    };
    let mut shell_parts = vec![(part(&soup, shift, &paint), paint_params), (part(&soup, shift, &rubber), tyre)];
    if !cargo.is_empty() {
        let silver = linear(0xc5c8c9);
        let siding = MaterialParams {
            paint: false, roughness: 0.51, metallic: 0.21, clearcoat: 0.0, base: [silver.x, silver.y, silver.z, 1.0],
            base_texture: Some(0), orm_texture: None, occlusion: 0.0, orm_pbr: false, ..shell_params
        };
        shell_parts.push((part(&soup, shift, &cargo), siding));
    }
    let tris = Triangles::new(&soup, shift);
    let mut trim = Mesh::new();
    let mut lenses = [Mesh::new(), Mesh::new()];
    for (k, side) in [-1.0f32, 1.0].into_iter().enumerate() {
        mirror(&mut trim, &mut lenses[k], size, profile, side);
        if truck {
            trailer(&mut trim, &mut lenses[k], size, side);
        }
        for end in [-1.0f32, 1.0] {
            if truck && end > 0.0 {
                continue;
            }
            let height = profile.lamps[usize::from(end > 0.0)];
            lens_strips(&mut lenses[k], &tris, size, side, end, height);
        }
    }
    let positions: Vec<Vec3> = soup.positions.iter().map(|p| *p - shift).collect();
    let normals: Vec<Vec3> = soup.normals.iter().map(|&n| snorm(n)).collect();
    paint.extend_from_slice(&cargo);
    let bake = Bake {
        positions,
        normals,
        uvs: soup.uvs,
        triangles: paint,
        profile: *profile,
        half_length: size.z * 0.5,
    };
    Vehicle { shell: shell_parts, bake, size, trim, lenses }
}

fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Bake once per vehicle type. The chassis occludes a broad patch of
/// sky, with a much tighter contact patch at each tyre. The stock black
/// oval left a visible gap below the rear wheels on light surfaces.
pub const SHADOW_EDGE: usize = 128;

pub fn footprint(size: Vec3, profile: &Profile) -> (Part<'static>, Vec<u8>) {
    let (w, l) = (size.x * 0.5, size.z * 0.5);
    let (x, z) = (w + 1.15, l + 2.35);
    let quad = Part::from_arrays(
        &[[-x, 0., -z], [x, 0., -z], [-x, 0., z], [x, 0., z]],
        &[[0., 1., 0.]; 4], &[[0., 0.], [1., 0.], [0., 1.], [1., 1.]], &[0, 2, 1, 1, 2, 3],
    );
    let mut rgba = Vec::with_capacity(SHADOW_EDGE * SHADOW_EDGE * 4);
    let coord = |i| (2. * i as f32 + 1.) / SHADOW_EDGE as f32 - 1.;
    for row in 0..SHADOW_EDGE {
        let along = coord(row) * z;
        let axle = profile.axles.iter().map(|a| (along - a).abs()).fold(f32::INFINITY, f32::min);
        for col in 0..SHADOW_EDGE {
            let across = (coord(col) * x).abs();
            let corner = (across - w + 0.44).max(0.).hypot((along.abs() - l + 0.55).max(0.));
            let chassis = 0.36 * (1. - smoothstep(0., 0.62, corner)) + 0.22 * (1. - smoothstep(0., 1.45, corner));
            let tyre = (across - w + 0.11).hypot(axle * 0.72);
            let alpha = chassis + 0.52 * (1. - smoothstep(0.085, 0.34, tyre));
            // Pack two falloffs into the same ground draw. Positive Z is
            // behind the vehicle. Leave the shadow in alpha so switching
            // the lamps off doesn't require a new texture or new geometry.
            let end = along.abs() - l;
            let width = 0.36 + 0.27 * end.max(0.);
            let d = (across - w * 0.69) / width;
            let side = 1. - smoothstep(w + 0.35, x - 0.08, across);
            let fade = side * smoothstep(-0.68, 0.26, end) * (1. - smoothstep(0.19, 2.31, end));
            let lamp = (fade * fade / (1. + 2.4 * d * d) * 255.) as u8;
            let [tail, nose] = if along > 0. { [lamp, 0] } else { [0, lamp] };
            // A compact silhouette for the Fast sun. The vertex shader
            // projects it in the light direction for each track's pose.
            let contour = (across - w + 0.75).max(0.).hypot((along.abs() - l + 0.86).max(0.));
            let cast = 1. - smoothstep(0.32, 1.02, contour);
            rgba.extend_from_slice(&[tail, nose, (cast * 255.) as u8, (alpha * 255.) as u8]);
        }
    }
    (quad, rgba)
}

fn mix(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

/// Paint value and glass coverage in body coordinates. The glazing,
/// rubber surrounds and paint have different responses to light.
fn shade(profile: &Profile, p: Vec3, n: Vec3) -> [f32; 2] {
    let (front, rear, sill, roof) = (profile.front, profile.rear, profile.sill, profile.roof);
    let (y, z) = (p.y, p.z);
    let depth = (z - front).min(rear - z);
    let height = (y - sill).min(roof - y);
    let car = matches!(profile.name, "carmidsize" | "suv");
    let half_pane = 0.79 - 0.16 * (y - sill).max(0.) - 0.074 * (z - 1.42).max(0.);
    let across = half_pane - p.x.abs();
    let rear_window = car && z > 0.84 && n.x.abs() < 0.53;
    let edge = if rear_window {
        // Leave a painted C pillar and ease the corners of the glazing.
        let top = height - 0.043 * smoothstep(0.50, 0.78, p.x.abs());
        top.min(depth).min(across)
    } else {
        depth.min(height)
    };
    let pane = smoothstep(0.0, 0.012, edge);
    let nx = n.x.abs();
    let side = smoothstep(0.55, 0.72, nx);
    let pillar = smoothstep(0.055, 0.066, (z - 0.2).abs()).max(1.0 - side);
    let glass = smoothstep(0.022, 0.036, edge) * pillar;
    let post = smoothstep(0.28, 0.34, nx) * (1.0 - smoothstep(0.56, 0.61, nx));
    let frame = smoothstep(0.04, 0.09, depth) * (1.0 - post);
    let skirt = smoothstep(profile.radius * 0.78, profile.radius * 0.81, y);
    let handle_z = (z - 0.09).abs().min((z - 1.04).abs());
    let handle = (1.0 - smoothstep(0.07, 0.085, handle_z)) * (1.0 - smoothstep(0.01, 0.02, (y - sill + 0.11).abs())) * side * smoothstep(0.0, 0.12, depth);
    // Recessed panel gaps, a silver belt line and shaded rocker panels.
    let seam = ((z - 0.20).abs().min((z - front - 0.12).abs()).min((z - rear + 0.30).abs()) - 0.005).max(0.);
    let door = side * smoothstep(0.31, 0.46, y) * (1. - smoothstep(sill - 0.035, sill, y));
    let cut = 1. - 0.68 * door * (1. - smoothstep(0., 0.016, seam));
    let belt = (1. - smoothstep(0., 0.022, (y - sill + 0.015).abs())) * frame * side;
    let arch = profile.axles.iter().map(|a| (z - a).abs()).fold(f32::INFINITY, f32::min);
    let gap = arch.hypot(y - profile.radius) - profile.radius;
    let well = side * (1. - smoothstep(0.01, 0.074, gap));
    let shoulder = (1. - smoothstep(0., 0.07, (y - sill + 0.17 - z * 0.035).abs())) * side;
    let value = (mix(0.34, 1., smoothstep(0.24, sill, y)) + 0.15 * shoulder) * cut * (1. - 0.88 * well) + 0.38 * belt;
    let base = mix(0.065, value, skirt * (1.0 - 0.90 * handle));
    let mut m = mix(base, 0.035, pane * frame);
    let mut glazing = glass * frame;
    if profile.name == "largetruck" {
        // Ribbed load box (the siding material's colour comes separately).
        let cargo = smoothstep(-2.94, -2.81, z) * smoothstep(1.0, 1.1, y);
        let flutes = ((z * 43.0).cos() * 0.09 + 0.92) * (smoothstep(1.1, 3.7, y) * 0.21 + 0.79);
        let siding = mix(0.45, flutes, smoothstep(1.12, 1.15, y));
        m = mix(m, siding, cargo);
        glazing *= 1. - cargo;
    }
    [m, glazing]
}

/// Paints the shell texture (linear, `out` × `out`): [`shade`] at every
/// texel the shell's triangles cover, rasterised in UV space. Uncovered
/// texels default to plain paint. Cargo uses the value as greyscale.
pub fn bake(b: &Bake, out: usize) -> Vec<u8> {
    let mut rgba = [255, 0, 0, 255].repeat(out * out);
    let scale = out as f32;
    for t in b.triangles.chunks_exact(3) {
        let [a, bb, c] = [0, 1, 2].map(|k| t[k] as usize);
        // The sampler repeats: bring each triangle into the 0..1 tile.
        let tile = [b.uvs[a][0].floor(), b.uvs[a][1].floor()];
        let uv = [a, bb, c].map(|i| Vec3::new((b.uvs[i][0] - tile[0]) * scale, (b.uvs[i][1] - tile[1]) * scale, 0.0));
        let (lo, hi) = (uv[0].min(uv[1]).min(uv[2]), uv[0].max(uv[1]).max(uv[2]));
        let area = (uv[1] - uv[0]).cross(uv[2] - uv[0]).z;
        if area.abs() < 1e-9 {
            continue;
        }
        let (x0, x1) = ((lo.x.floor().max(0.0)) as usize, (hi.x.ceil().max(0.0) as usize).min(out));
        let (y0, y1) = ((lo.y.floor().max(0.0)) as usize, (hi.y.ceil().max(0.0) as usize).min(out));
        for y in y0..y1 {
            for x in x0..x1 {
                let p = Vec3::new(x as f32 + 0.5, y as f32 + 0.5, 0.0);
                let w0 = (uv[2] - uv[1]).cross(p - uv[1]).z / area;
                let w1 = (uv[0] - uv[2]).cross(p - uv[2]).z / area;
                let w2 = 1.0 - w0 - w1;
                // A little past the edges, so seams never show white.
                if w0 < -0.05 || w1 < -0.05 || w2 < -0.05 {
                    continue;
                }
                let pos = b.positions[a] * w0 + b.positions[bb] * w1 + b.positions[c] * w2;
                let normal = (b.normals[a] * w0 + b.normals[bb] * w1 + b.normals[c] * w2).normalize_or(Vec3::Y);
                let [k, glass] = shade(&b.profile, pos, normal).map(|v| (v * 255.) as u8);
                let cargo = b.profile.name == "largetruck" && pos.z > -2.87 && pos.y > 1.05;
                // The B mask wraps the running lights around the actual
                // nose and tail. No extra shell copies or decal z-fighting.
                let end = smoothstep(0.73, 0.82, pos.z.abs() / b.half_length) * smoothstep(0.22, 0.45, normal.z.abs());
                let color = if cargo { [k; 3] } else { [k, glass, (end * 255.) as u8] };
                rgba[(y * out + x) * 4..][..3].copy_from_slice(&color);
            }
        }
    }
    rgba
}

/// The shell's triangles for lens ray casts (standing frame).
struct Triangles(Vec<[Vec3; 3]>);

impl Triangles {
    fn new(soup: &Soup, shift: Vec3) -> Triangles {
        Triangles(
            soup.indices
                .chunks_exact(3)
                .map(|t| [0, 1, 2].map(|k| soup.positions[t[k] as usize] - shift))
                .collect(),
        )
    }

    /// The nearest hit along `dir` from `origin` (both faces).
    fn cast(&self, origin: Vec3, dir: Vec3) -> Option<Vec3> {
        let mut best = f32::MAX;
        for [a, b, c] in &self.0 {
            let (e1, e2) = (*b - *a, *c - *a);
            let p = dir.cross(e2);
            let det = e1.dot(p);
            if det.abs() < 1e-9 {
                continue;
            }
            let inv = 1.0 / det;
            let s = origin - *a;
            let u = s.dot(p) * inv;
            if !(0.0..=1.0).contains(&u) {
                continue;
            }
            let q = s.cross(e1);
            let v = dir.dot(q) * inv;
            if v < 0.0 || u + v > 1.0 {
                continue;
            }
            let t = e2.dot(q) * inv;
            if t > 0.0 && t < best {
                best = t;
            }
        }
        (best < f32::MAX).then(|| origin + dir * best)
    }
}

/// Amber lens strips on one corner, conformed to the bumper: rays from
/// beyond the end toward the body, continued around the corner as the
/// surface turns sideways (trafficTrim `strip`).
fn lens_strips(amber: &mut Mesh, tris: &Triangles, size: Vec3, side: f32, end: f32, height: f32) {
    let dir = Vec3::new(0.0, 0.0, -end);
    let strip = |amber: &mut Mesh, start: f32, stop: f32, y: f32, h: f32, rise: f32, offset: f32, color: u32| {
        let sample = |t: f32, dy: f32| -> Option<Vec3> {
            let origin = Vec3::new(side * size.x * (start + (stop - start) * t), y + rise * t + dy, end * size.z);
            let mut p = tris.cast(origin, dir)?;
            if p.z * end < size.z * 0.34 {
                return None;
            }
            p.x += side * offset * t * t;
            p.z += end * offset;
            Some(p)
        };
        let steps = 9;
        let rows = if h > 0.09 { 3 } else { 1 };
        let column = |i: usize| -> Vec<Option<Vec3>> { (0..=rows).map(|j| sample(i as f32 / steps as f32, h * j as f32 / rows as f32)).collect() };
        let mut left = column(0);
        for i in 1..=steps {
            let right = column(i);
            for j in 0..rows {
                if let (Some(a), Some(b), Some(c), Some(d)) = (left[j], right[j], left[j + 1], right[j + 1]) {
                    amber.quad(a, b, c, d, hex(color));
                }
            }
            left = right;
        }
    };
    strip(amber, 0.27, 0.445, height - 0.04, 0.106, 0.063, 0.032, 0xff9400);
    strip(amber, 0.31, 0.43, height + 0.006, 0.032, 0.043, 0.041, 0xffde62);
}

/// A short tapered mirror housing with a recessed silver face, and the
/// repeater wrapped around its tip (trafficTrim).
fn mirror(trim: &mut Mesh, amber: &mut Mesh, size: Vec3, profile: &Profile, side: f32) {
    let truck = profile.name == "largetruck";
    let z_mirror = if truck { -5.18 } else { profile.front + 0.42 };
    let y_mirror = if truck { 2.21 } else { profile.sill + 0.049 };
    let edge = |t: f32| if truck { t.signum() * t.abs().powf(0.46) } else { t };
    let at = |angle: f32, scale: f32, dz: f32| {
        Vec3::new(
            side * (size.x / 2.0 + 0.034 + if truck { 0.115 } else { 0.122 } * scale * edge(angle.cos())),
            y_mirror + if truck { 0.256 } else { 0.064 } * scale * edge(angle.sin()),
            z_mirror + dz,
        )
    };
    let stem = |dx: f32, dy: f32| Vec3::new(side * (size.x / 2.0 + dx), y_mirror - 0.049 + dy, z_mirror - 0.01);
    if truck {
        for h in [-0.15, 0.205] {
            trim.quad(stem(-0.22, h), stem(0.0, h), stem(-0.22, h + 0.046), stem(0.0, h + 0.046), hex(0x333d46));
        }
    } else {
        trim.quad(stem(-0.29, -0.06), stem(-0.01, 0.025), stem(-0.29, 0.022), stem(-0.01, 0.073), hex(0x1d2631));
    }
    for i in 0..10 {
        let (a, b) = (i as f32 * PI / 5.0, (i + 1) as f32 * PI / 5.0);
        let shell = if truck && i < 5 { 0x4b5662 } else { 0x1d2631 };
        trim.quad(at(a, 0.0, -0.09), at(b, 0.0, -0.09), at(a, 1.0, 0.0), at(b, 1.0, 0.0), hex(shell));
        trim.quad(at(a, 1.0, 0.0), at(b, 1.0, 0.0), at(a, 0.8, 0.014), at(b, 0.8, 0.014), hex(0x151c23));
        trim.quad(at(a, 0.0, 0.01), at(b, 0.0, 0.01), at(a, 0.77, 0.014), at(b, 0.77, 0.014), hex(if i < 5 { 0x697788 } else { 0x303948 }));
    }
    let tip = |angle: f32, dz: f32| at(angle, 1.04 + dz / 0.09, dz);
    amber.quad(tip(-0.28, -0.07), tip(0.28, -0.07), tip(-0.28, 0.0), tip(0.28, 0.0), hex(0xffb124));
}

/// Rails, door hardware and clearance markers of the large truck
/// (trafficBody.ts `trailer`), in the centred template.
fn trailer(trim: &mut Mesh, amber: &mut Mesh, size: Vec3, side: f32) {
    let (x, z) = (size.x / 2.0 + 0.005, size.z / 2.0 + 0.005);
    let (nose, top) = (-2.77, size.y - 0.02);
    // face: true = back, false = side.
    let mut strip = |back: bool, a: f32, b: f32, low: f32, high: f32, color: u32, offset: f32, lit: bool| {
        let at = |u: f32, y: f32| if back { Vec3::new(side * u, y, z + offset) } else { Vec3::new(side * (x + offset), y, u) };
        let target = if lit { &mut *amber } else { &mut *trim };
        target.quad(at(a, low), at(b, low), at(a, high), at(b, high), hex(color));
    };
    let (metal, dark) = (0xa6b2bb, 0x45505c);
    let cab_offset = 1.145 - x;
    let mut cab = |a: f32, b: f32, low: f32, high: f32, color: u32, offset: f32| strip(false, a, b, low, high, color, cab_offset + offset, false);
    for end in [-5.27, -4.25] {
        cab(end, end + 0.022, 1.02, 2.34, 0x343a40, 0.0);
    }
    cab(-5.26, -4.24, 1.0, 1.025, 0x343a40, 0.0);
    cab(-4.61, -4.35, 1.67, 1.755, 0x232831, 0.0);
    cab(-4.59, -4.38, 1.71, 1.742, metal, 0.01);
    cab(-5.18, -3.15, 0.32, 0.77, 0x28313b, 0.0);
    for h in [0.33, 0.54, 0.75] {
        cab(-5.18, -3.15, h, h + 0.042, metal, 0.01);
    }
    for j in 0..5 {
        let j = j as f32;
        cab(-3.96, -3.31, 1.39 + j * 0.063, 1.42 + j * 0.063, dark, 0.0);
    }
    cab(-4.07, -4.04, 0.86, 2.92, dark, 0.0);
    cab(-4.08, -4.02, 2.56, 2.72, metal, 0.009);
    for u in [0.18, 0.76] {
        strip(true, u, u + 0.135, 2.69, 2.747, 0xffb333, -z - 5.24, false);
    }
    strip(false, nose, z, top - 0.073, top, metal, 0.0, false);
    strip(false, nose, z, 1.025, 1.16, dark, 0.0, false);
    for end in [nose, z - 0.084] {
        strip(false, end, end + 0.084, 1.16, top, metal, 0.0, false);
    }
    for i in 0..30 {
        let start = nose + 0.04 + i as f32 * 0.326;
        strip(false, start, start + 0.317, 1.06, 1.122, if i % 2 == 1 { 0xce2721 } else { 0xe4e3d8 }, 0.005, false);
        if i % 6 == 0 {
            strip(false, start, start + 0.126, 1.126, 1.169, 0xffb243, 0.009, false);
        }
    }
    strip(true, 0.0, x, 1.04, top, dark, 0.0, false);
    strip(true, 0.018, x - 0.065, 1.14, top - 0.085, 0xc1c6c7, 0.008, false);
    for u in [0.24, 0.81] {
        strip(true, u, u + 0.055, 1.11, top - 0.04, dark, 0.014, false);
        strip(true, u, u + 0.032, 1.11, top - 0.04, metal, 0.018, false);
        strip(true, u - 0.13, u + 0.08, 1.49, 1.54, dark, 0.024, false);
    }
    for y in [1.34, 2.31, 3.36] {
        strip(true, x - 0.23, x, y, y + 0.075, 0x737f89, 0.013, false);
    }
    for u in [0.035, x - 0.22] {
        strip(true, u, u + 0.13, top - 0.054, top - 0.012, 0xff2822, 0.015, false);
    }
    strip(true, 0.0, x, 0.66, 1.04, 0x424950, 0.0, false);
    strip(true, 0.0, x - 0.05, 0.98, 1.04, 0xe7ecea, 0.004, false);
    strip(true, 0.53, x - 0.09, 0.98, 1.04, 0xbe1b28, 0.008, false);
    strip(true, 0.84, 0.94, 0.38, 0.68, dark, 0.0, false);
    strip(true, 0.0, x - 0.04, 0.34, 0.46, metal, 0.006, false);
    strip(true, 0.61, 1.2, 0.705, 0.915, 0x171c22, 0.009, false);
    for u in [0.64, 0.82] {
        strip(true, u, u + 0.15, 0.74, 0.88, 0xe31722, 0.015, false);
    }
    strip(true, 1.0, 1.17, 0.74, 0.88, 0x9f3e0f, 0.015, false);
    strip(true, 1.0, 1.17, 0.74, 0.88, 0xffb02a, 0.021, true);
}

pub const ALLOY_MAP: u32 = 128;

/// Spin one disc per visible alloy. Bake the spokes once so mipmaps
/// filter them when the entire wheel face is only a few pixels wide.
pub fn alloy(truck: bool) -> (Part<'static>, Vec<u8>) {
    let (hub, rim, radius) = if truck { (0.21, 0.48, 0.59) } else { (0.15, 0.59, 0.65) };
    let mut positions = vec![[0.; 3]];
    let mut uvs = vec![[0.5; 2]];
    let mut indices = vec![];
    for j in 0..32 {
        let (s, c) = (j as f32 * PI / 16.).sin_cos();
        positions.push([0., radius * c, radius * s]);
        uvs.push([0.5 + 0.5 * c, 0.5 + 0.5 * s]);
        indices.extend_from_slice(&[0, j + 1, (j + 1) % 32 + 1]);
    }
    let disc = Part::from_arrays(&positions, &[[1., 0., 0.]; 33], &uvs, &indices);
    let coord = |i| ((i as f32 + 0.5) * 2. / ALLOY_MAP as f32 - 1.) * radius;
    let mut pixels = Vec::with_capacity((ALLOY_MAP * ALLOY_MAP * 4) as usize);
    for y in 0..ALLOY_MAP {
        for x in 0..ALLOY_MAP {
            let (u, v) = (coord(x), coord(y));
            let r = u.hypot(v);
            let color: u32 = if r < hub {
                if truck { 0x616d7a } else { 0x687480 }
            } else if r > rim {
                if truck { 0x727e88 } else { 0x7b858f }
            } else {
                let sector = (v.atan2(u) * 16. / PI).floor() as i32;
                let inks = if truck { [0x293541, 0xadb7bd, 0xadb7bd, 0xadb7bd] } else { [0x959fa9, 0x46505b, 0x1c2128, 0x1c2128] };
                inks[sector.rem_euclid(4) as usize]
            };
            pixels.extend_from_slice(&((color << 8) | 255).to_be_bytes());
        }
    }
    (disc, pixels)
}

/// Where a pool's alloy faces sit: (x offset from the side, z shift).
pub fn alloy_offset(truck: bool) -> (f32, f32) {
    if truck {
        (-0.067, 0.0235)
    } else {
        (0.002, 0.0)
    }
}

/// The trim discs face out along local ±X. Only one side can face the
/// camera, and neither can when looking directly along the centreline.
/// Project onto the scaled axle so yaw and track width are respected.
pub fn visible_alloy_x(body: Mat4, eye: Vec3, offset: f32) -> Option<f32> {
    let axis = body.x_axis.truncate();
    let side = axis.dot(eye - body.w_axis.truncate());
    (side.abs() > offset * axis.length_squared()).then_some(offset.copysign(side))
}

/// The pedestrian with a per-triangle outfit (models.ts): only the jacket
/// takes the track colour, so a reused slot never recolours skin, shoes
/// or trousers. Returns the mesh in the standing frame and its size.
pub fn pedestrian(data: &ModelData) -> (Mesh, Vec3) {
    let mut soup = Soup::default();
    for p in &data.parts {
        read(p, &mut soup);
    }
    let (min, max) = (data.min, data.max);
    let extent = (max - min).max(Vec3::splat(1e-6));
    let mut mesh = Mesh::new();
    for t in soup.indices.chunks_exact(3) {
        let p = [0, 1, 2].map(|k| soup.positions[t[k] as usize]);
        let n = [0, 1, 2].map(|k| snorm(soup.normals[t[k] as usize]));
        let c = (p[0] + p[1] + p[2]) / 3.0;
        let (x, y) = ((c.x - min.x) / extent.x, (c.y - min.y) / extent.y);
        let hand = y > 0.36 && y < 0.49 && (x - 0.5).abs() > 0.35;
        let jacket = (0.46..0.843).contains(&y) && !hand;
        let ink = if jacket {
            PAINT
        } else {
            hex(if hand {
                SKIN
            } else if y < 0.07 {
                SHOES
            } else if y < 0.46 {
                TROUSERS
            } else if y < 0.956 {
                SKIN
            } else {
                0x322e26
            })
        };
        mesh.add(ink, glam::Mat4::IDENTITY, &p, &n, &[0, 1, 2]);
    }
    let size = mesh.stand();
    (mesh, size)
}

/// Detailed exteriors (models.ts `detailedTraffic`): the Model 3 / Y
/// scene without cabin, screens, ground or the clear lamp covers.
pub const EXTERIOR_JOINTS: usize = 5; // body, LF/RF/LR/RR

pub fn exterior(bytes: &[u8], layout: (bool, bool)) -> Result<(ModelData<'_>, Rig), String> {
    let mut rig = Rig::default();
    let mut data = glb::parse_with_rig(bytes, false, Some(&mut rig))?;
    super::indicators::configure(&mut data, layout);
    let keep = |m: &MaterialParams| {
        !matches!(m.role, Role::Interior | Role::Ground)
            && !m.name.contains("Interior")
            && !m.name.to_ascii_lowercase().contains("screen")
            && m.name != "Glass_Lights"
    };
    // Keep part and mount indices aligned. Brake calipers remain fixed.
    let joints = std::mem::take(&mut rig.parts);
    let mut used = vec![false; data.materials.len()];
    data.parts = data.parts.into_iter().zip(joints).filter_map(|(p, joint)| {
        if !keep(&data.materials[p.material]) {
            return None;
        }
        used[p.material] = true;
        rig.parts.push(if joint < EXTERIOR_JOINTS { joint } else { 0 });
        Some(p)
    }).collect();
    // Don't decode discarded cabin textures or tint the tyres and trim.
    for (m, used) in data.materials.iter_mut().zip(used) {
        m.paint = m.role == Role::Paint;
        if !used {
            m.base_texture = None;
            m.orm_texture = None;
        }
    }
    Ok((data, rig))
}

/// The detailed exterior's standing shift and size (its own bounds).
pub fn standing(data: &ModelData) -> (Vec3, Vec3) {
    (stand_shift(data.min, data.max), data.max - data.min)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::traffic_body::PROFILES;

    #[test]
    fn shell_indexing_preserves_corner_attributes_and_face_order() {
        let mut soup = Soup {
            positions: vec![Vec3::X, Vec3::Y, Vec3::Z, Vec3::X, Vec3::Y, Vec3::Z, Vec3::ZERO],
            normals: vec![[0, 127, 0, 0]; 7],
            uvs: vec![[0., 0.]; 7],
            indices: vec![0, 1, 2, 4, 3, 5],
        };
        soup.normals[4][1] = 126;
        soup.uvs[5][0] = 1.;
        let shift = Vec3::splat(0.5);
        let mesh = part(&soup, shift, &soup.indices);
        assert_eq!(mesh.vertex_count, 5);
        let mut out = Soup::default();
        read(&mesh, &mut out);
        assert_eq!(out.indices.len(), soup.indices.len());
        for (&i, j) in soup.indices.iter().zip(out.indices) {
            let (a, b) = (i as usize, j as usize);
            assert_eq!(soup.positions[a] - shift, out.positions[b]);
            assert_eq!(soup.normals[a], out.normals[b]);
            assert_eq!(soup.uvs[a], out.uvs[b]);
        }
    }

    #[test]
    fn alloy_disc_preserves_tyre_clearance_and_maps_its_full_face() {
        for (truck, radius) in [(false, 0.65), (true, 0.59)] {
            let (disc, pixels) = alloy(truck);
            assert_eq!(disc.bounds().1, Vec3::new(0., radius, radius));
            assert_eq!(disc.index_count, 32 * 3);
            assert_eq!(disc.uvs.unwrap().len(), 33 * 8);
            assert_eq!(pixels.len(), (ALLOY_MAP * ALLOY_MAP * 4) as usize);
            assert!(pixels.chunks_exact(4).all(|p| p[3] == 255));
        }
    }

    #[test]
    fn only_outward_facing_alloys_are_visible() {
        let centre = Vec3::new(4., 0., -8.);
        let body = Mat4::from_translation(centre)
            * Mat4::from_rotation_y(0.8)
            * Mat4::from_scale(Vec3::new(1.6, 1., 0.9));
        let x = body.x_axis.truncate().normalize();
        let eye = centre + body.z_axis.truncate() * 12. + Vec3::Y * 4.;
        for side in [-1., 1.] {
            assert_eq!(visible_alloy_x(body, eye + x * side, 0.8), None);
            assert_eq!(visible_alloy_x(body, eye + x * side * 2., 0.8), Some(0.8 * side));
        }
    }

    use crate::render::glb::models::{generic, TRAFFIC};

    #[test]
    fn splits_every_vehicle_into_paint_rubber_and_conformed_lenses() {
        for (profile, name) in PROFILES.iter().zip(TRAFFIC) {
            let bytes = generic(name);
            let v = vehicle(glb::parse(&bytes, false).unwrap(), profile);
            // Paint, rubber (and the truck's load box); the cabin is gone.
            let truck = profile.name == "largetruck";
            assert_eq!(v.shell.len(), if truck { 3 } else { 2 }, "{}", profile.name);
            assert!(v.shell[0].1.paint && !v.shell[1].1.paint, "{}", profile.name);
            assert!(v.shell[1].0.index_count > 300, "{}: rubber {}", profile.name, v.shell[1].0.index_count);
            let (ground, rgba) = footprint(v.size, profile);
            let (min, max) = ground.bounds();
            assert_eq!(min.y, 0.);
            assert_eq!(min.x, -max.x);
            assert_eq!(rgba[3], 0);
            let alpha = |x, z| rgba[(z * SHADOW_EDGE + x) * 4 + 3];
            assert!(alpha(SHADOW_EDGE / 2, SHADOW_EDGE / 2) > 120);
            assert!(rgba.chunks_exact(4).any(|p| p[3] > 200));
            let (front, back) = rgba.split_at(rgba.len() / 2);
            assert!(front.chunks_exact(4).all(|p| p[0] == 0) && front.chunks_exact(4).any(|p| p[1] > 140));
            assert!(back.chunks_exact(4).all(|p| p[1] == 0) && back.chunks_exact(4).any(|p| p[0] > 140));
            for (i, texel) in rgba.chunks_exact(4).enumerate() {
                let edge = |k| (k as f32 + 0.5 - SHADOW_EDGE as f32 * 0.5).abs() * (2. / SHADOW_EDGE as f32);
                let x = edge(i % SHADOW_EDGE) * max.x;
                let z = edge(i / SHADOW_EDGE) * max.z;
                if x > max.x - 0.78 || z > max.z - 2.02 {
                    assert_eq!(texel[2], 0, "projected shadow must fit inside the quad");
                }
            }
            // The bake darkens the glass and keeps the doors painted.
            let texels = bake(&v.bake, 128);
            let dark = texels.chunks(4).filter(|p| p[0] < 40).count();
            assert!(dark > 200 && dark < 128 * 128 / 2, "{}: {dark} dark texels", profile.name);
            for lens in &v.lenses {
                // The mirror repeater plus front (and rear) strips hit the shell.
                assert!(lens.triangles() >= 40, "{}: {} lens triangles", profile.name, lens.triangles());
            }
            assert!(!v.trim.is_empty(), "{}", profile.name);
            assert!(texels.chunks_exact(4).any(|p| p[2] > 220 && p[1] < 10), "{}: fascia", profile.name);
            assert_eq!(v.shell[0].1.lamp.surface, Lamp::FASCIA);
            assert_eq!(v.shell[0].1.orm_texture, Some(0));
            assert!(v.shell[1..].iter().all(|(_, p)| p.orm_texture.is_none()));
        }
    }

    #[test]
    fn dresses_the_pedestrian_with_a_paintable_jacket_only() {
        let bytes = generic("pedestrian");
        let data = glb::parse(&bytes, false).unwrap();
        let (mesh, size) = pedestrian(&data);
        assert!((size.y - (data.max.y - data.min.y)).abs() < 1e-3);
        assert!(mesh.triangles() > 500, "{}", mesh.triangles());
    }

    #[test]
    fn detailed_traffic_rolls_each_wheel_and_keeps_body_and_trim_stationary() {
        {
            let bytes = generic("car");
            let (data, rig) = exterior(&bytes, (false, false)).unwrap();
            assert!(data.parts.iter().any(|p| data.materials[p.material].lamp.surface == crate::render::material::Lamp::REFLECTOR));
            let pose = rig.transforms([0.63; 4], 0.);
            assert_eq!(pose[0], glam::Mat4::IDENTITY);
            assert_eq!(data.parts.len(), rig.parts.len());
            for (i, &m) in pose.iter().enumerate().take(EXTERIOR_JOINTS).skip(1) {
                assert!(rig.parts.contains(&i));
                assert_ne!(m, glam::Mat4::IDENTITY);
            }
            for (part, &joint) in data.parts.iter().zip(&rig.parts) {
                let mat = &data.materials[part.material];
                assert_eq!(mat.paint, mat.role == Role::Paint);
                if mat.paint {
                    assert_eq!(joint, 0);
                }
            }
        }
    }

    #[test]
    fn keeps_detailed_exteriors_without_the_cabin() {
        let bytes = generic("car");
        let all = glb::parse(&bytes, false).unwrap();
        let before = all.parts.len();
        let (outside, rig) = exterior(&bytes, (false, false)).unwrap();
        assert_eq!(outside.parts.len(), rig.parts.len());
        assert!(outside.parts.len() < before);
        assert!(outside.parts.iter().all(|p| outside.materials[p.material].role != Role::Interior));
        let (shift, size) = standing(&outside);
        assert_eq!(shift.y, outside.min.y);
        assert!(size.z > 4. && size.z < 5.);
    }
}
