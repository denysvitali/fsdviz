//! The road users' models (scripts/models.mjs) made ready for their pools:
//! a vehicle's standing frame, axles and footprint, and a pedestrian whose
//! jacket alone takes the track colour.
use super::riders::{HAIR, SHOES, SKIN, TROUSERS};
use super::traffic_mesh::{hex, Mesh, PAINT};
use crate::render::glb::{self, ModelData, Part};
use crate::render::wheels::Rig;
use glam::Vec3;

pub struct Vehicle<'a> {
    pub data: ModelData<'a>,
    /// The joint of each part: the body, then one per axle.
    pub joints: Vec<usize>,
    /// Hub height and position of each axle.
    pub axles: Vec<Vec3>,
    /// The body without its mirrors: what a reported box measures.
    pub size: Vec3,
    /// Half extents around the model centre including mirrors and rolling wheels.
    pub half: Vec3,
}

pub fn vehicle(bytes: &[u8]) -> Result<Vehicle<'_>, String> {
    let mut rig = Rig::default();
    let data = glb::parse_with_rig(bytes, false, Some(&mut rig))?;
    let mut size = data.size();
    // Mirrors are the only parts beyond the sills, above mid height.
    let half = data.parts.iter().flat_map(|p| p.positions.chunks_exact(12))
        .map(bytemuck::pod_read_unaligned::<[f32; 3]>)
        .filter(|p| p[1] < 0.45 * size.y)
        .fold(0f32, |x, p| x.max(p[0].abs()));
    size.x = 2. * half;
    let centre = (data.min + data.max) * 0.5;
    let mut half = data.size() * 0.5;
    for (part, &joint) in data.parts.iter().zip(&rig.parts) {
        if joint == 0 { continue; }
        let hub = rig.axles[joint - 1];
        let r = part.positions.chunks_exact(12).map(bytemuck::pod_read_unaligned::<[f32; 3]>)
            .map(|p| (p[1] - hub.y).hypot(p[2] - hub.z)).fold(0., f32::max);
        half.y = half.y.max((hub.y - centre.y).abs() + r);
        half.z = half.z.max((hub.z - centre.z).abs() + r);
    }
    Ok(Vehicle { data, joints: rig.parts, axles: rig.axles, size, half })
}

fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Bake once per vehicle type. The chassis occludes a broad patch of
/// sky, with a much tighter contact patch at each tyre.
pub const SHADOW_EDGE: usize = 128;

/// Half the size of the patch, and its texels.
pub fn footprint(size: Vec3, axles: &[f32]) -> ([f32; 2], Vec<u8>) {
    let (w, l) = (size.x * 0.5, size.z * 0.5);
    let (x, z) = (w + 1.15, l + 2.35);
    let mut rgba = Vec::with_capacity(SHADOW_EDGE * SHADOW_EDGE * 4);
    let coord = |i| (2. * i as f32 + 1.) / SHADOW_EDGE as f32 - 1.;
    for row in 0..SHADOW_EDGE {
        let along = coord(row) * z;
        let axle = axles.iter().map(|a| (along - a).abs()).fold(f32::INFINITY, f32::min);
        for col in 0..SHADOW_EDGE {
            let across = (coord(col) * x).abs();
            // Dark up to its sills and hardly past them, or it floats.
            let corner = (across - w + 0.24).max(0.).hypot((along.abs() - l + 0.36).max(0.));
            let chassis = 0.58 * (1. - smoothstep(0., 0.36, corner)) + 0.16 * (1. - smoothstep(0., 1.15, corner));
            let tyre = (across - w + 0.11).hypot(axle * 0.72);
            let alpha = chassis + 0.26 * (1. - smoothstep(0.085, 0.34, tyre));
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
    ([x, z], rgba)
}

/// The quad it lies on, reaching this far.
pub fn patch([x, z]: [f32; 2]) -> Part<'static> {
    Part::from_arrays(
        &[[-x, 0., -z], [x, 0., -z], [-x, 0., z], [x, 0., z]],
        &[[0., 1., 0.]; 4], &[[0., 0.], [1., 0.], [0., 1.], [1., 1.]], &[0, 2, 1, 1, 2, 3],
    )
}

/// The pedestrian in an outfit whose jacket alone takes the track colour,
/// so a reused slot never recolours skin, shoes or trousers. Ours names its
/// clothes. A car's own comes in one piece, dressed by height, triangle by
/// triangle. Returns the mesh in the standing frame and its size.
pub fn pedestrian(data: &ModelData) -> (Mesh, Vec3) {
    let (min, max) = (data.min, data.max);
    let extent = (max - min).max(Vec3::splat(1e-6));
    let mut mesh = Mesh::new();
    for part in &data.parts {
        let index = |i: usize| {
            let b = &part.indices;
            if part.index_u32 { u32::from_le_bytes(std::array::from_fn(|k| b[i * 4 + k])) as usize }
            else { usize::from(u16::from_le_bytes([b[i * 2], b[i * 2 + 1]])) }
        };
        let position = |v: usize| Vec3::from(bytemuck::pod_read_unaligned::<[f32; 3]>(&part.positions[v * 12..][..12]));
        let normal = |v: usize| Vec3::from_slice(&[0, 1, 2].map(|c| f32::from(part.normals[v * 4 + c] as i8) / 127.));
        let clothing = match data.materials[part.material].name.as_str() {
            "jacket" => Some(PAINT),
            "trousers" => Some(hex(TROUSERS)),
            "skin" => Some(hex(SKIN)),
            "hair" => Some(hex(HAIR)),
            "shoes" => Some(hex(SHOES)),
            _ => None,
        };
        if let Some(ink) = clothing {
            let vertices = 0..part.vertex_count as usize;
            let (p, n): (Vec<_>, Vec<_>) = vertices.map(|v| (position(v), normal(v))).unzip();
            let indices: Vec<_> = (0..part.index_count as usize).map(|i| index(i) as u32).collect();
            mesh.add_lod(ink, glam::Mat4::IDENTITY, &p, &n, &indices, part.far.as_deref());
            continue;
        }
        for t in 0..part.index_count as usize / 3 {
            let corners = [0, 1, 2].map(|k| index(t * 3 + k));
            let (p, n) = (corners.map(position), corners.map(normal));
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
                    HAIR
                })
            };
            mesh.add(ink, glam::Mat4::IDENTITY, &p, &n, &[0, 1, 2]);
        }
    }
    let size = mesh.stand();
    (mesh, size)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::render::glb::models::{generic, MACHINES, TRAFFIC};
    use crate::render::material::Role;

    #[test]
    fn culling_box_includes_the_mirrors_and_rolling_tyres() {
        for name in TRAFFIC.into_iter().chain(MACHINES) {
            let bytes = generic(name);
            let v = vehicle(&bytes).unwrap();
            let centre = (v.data.min + v.data.max) * 0.5;
            for (part, &joint) in v.data.parts.iter().zip(&v.joints) {
                let hub = joint.checked_sub(1).map(|i| v.axles[i]);
                let rotations = if hub.is_some() { 12 } else { 1 };
                for step in 0..rotations {
                    let roll = glam::Quat::from_rotation_x(step as f32 * std::f32::consts::TAU / 12.);
                    for vertex in part.positions.chunks_exact(12) {
                        let p = Vec3::from_array(bytemuck::pod_read_unaligned(vertex));
                        let p = hub.map_or(p, |h| h + roll * (p - h));
                        assert!((p - centre).abs().cmple(v.half + 1e-5).all(), "{name} part {joint} at {p}");
                    }
                }
            }
        }
    }

    #[test]
    fn distant_vehicles_keep_their_axles_and_drop_over_half_the_triangles() {
        for name in TRAFFIC {
            let bytes = generic(name);
            let v = vehicle(&bytes).unwrap();
            let (mut near, mut far) = (0, 0);
            for p in &v.data.parts {
                near += p.index_count;
                // The trailer and other bodywork keep their few triangles.
                if p.index_count < 600 || p.far.is_none() && p.index_count < 3000 && v.data.materials.len() > 1 && p.material > 0 {
                    far += p.index_count;
                    continue;
                }
                let indices = p.far.as_ref().unwrap_or_else(|| panic!("{name} missing distant shell"));
                far += (indices.len() / 2) as u32;
                let (lo, hi) = p.bounds();
                let mut min = hi;
                let mut max = lo;
                for &i in indices.as_chunks::<2>().0 {
                    let offset = usize::from(u16::from_le_bytes(i)) * 12;
                    let point = Vec3::from_array(bytemuck::pod_read_unaligned(&p.positions[offset..offset + 12]));
                    min = min.min(point);
                    max = max.max(point);
                }
                assert!(min.abs_diff_eq(lo, 0.06) && max.abs_diff_eq(hi, 0.06), "{name} changed bounds {lo}..{hi} to {min}..{max}");
            }
            assert!(2 * far < near, "{name} {far}/{near}");
        }
    }

    #[test]
    fn every_vehicle_stands_on_its_axles_with_a_footprint_to_match() {
        for name in TRAFFIC.into_iter().chain(MACHINES) {
            let bytes = generic(name);
            let v = vehicle(&bytes).unwrap();
            assert_eq!(v.axles.len(), if name == "truck" { 5 } else { 2 }, "{name}");
            assert_eq!(v.joints.len(), v.data.parts.len());
            assert!(v.data.min.y.abs() < 0.03 && (v.data.min.z + v.data.max.z).abs() < 0.05, "{name}");
            assert!((1.5..2.7).contains(&v.size.x) && v.size.x <= v.data.size().x + 0.01, "{name} {:?}", v.size);
            assert!(v.data.materials.iter().any(|m| m.role == Role::Shell && m.base_texture.is_some() && m.orm_texture.is_some()));
            for (i, axle) in v.axles.iter().enumerate() {
                assert!((0.3..0.75).contains(&axle.y) && axle.z.abs() < v.size.z / 2., "{name} {axle}");
                let (lo, hi) = v.data.parts.iter().zip(&v.joints).filter(|(_, &j)| j == i + 1).map(|(p, _)| p.bounds())
                    .reduce(|a, b| (a.0.min(b.0), a.1.max(b.1))).unwrap();
                // Round, about the hub, so it can spin.
                assert!((lo.y + hi.y - 2. * axle.y).abs() < 0.05 && (lo.z + hi.z - 2. * axle.z).abs() < 0.05, "{name} {lo} {hi}");
                assert!((hi.y - lo.y - (hi.z - lo.z)).abs() < 0.06, "{name} {lo} {hi}");
            }
            let ([reach, along], rgba) = footprint(v.size, &v.axles.iter().map(|a| a.z).collect::<Vec<_>>());
            assert_eq!(rgba[3], 0);
            let alpha = |x, z| rgba[(z * SHADOW_EDGE + x) * 4 + 3];
            assert!(alpha(SHADOW_EDGE / 2, SHADOW_EDGE / 2) > 120);
            assert!(rgba.chunks_exact(4).any(|p| p[3] > 200));
            let (front, back) = rgba.split_at(rgba.len() / 2);
            assert!(front.chunks_exact(4).all(|p| p[0] == 0) && front.chunks_exact(4).any(|p| p[1] > 140));
            assert!(back.chunks_exact(4).all(|p| p[1] == 0) && back.chunks_exact(4).any(|p| p[0] > 140));
            for (i, texel) in rgba.chunks_exact(4).enumerate() {
                let edge = |k| (k as f32 + 0.5 - SHADOW_EDGE as f32 * 0.5).abs() * (2. / SHADOW_EDGE as f32);
                let x = edge(i % SHADOW_EDGE) * reach;
                let z = edge(i / SHADOW_EDGE) * along;
                if x > reach - 0.78 || z > along - 2.02 {
                    assert_eq!(texel[2], 0, "projected shadow must fit inside the quad");
                }
            }
        }
    }

    #[test]
    fn dresses_the_pedestrian_with_a_paintable_jacket_only() {
        let bytes = generic("pedestrian");
        let data = glb::parse(&bytes, false).unwrap();
        let (mesh, size) = pedestrian(&data);
        assert!((size.y - (data.max.y - data.min.y)).abs() < 1e-3);
        assert_eq!(mesh.triangles() as u32, data.triangles());
        assert_eq!(mesh.inks(), [SHOES, TROUSERS, SKIN, HAIR].map(hex));
        // Close to a reported box, which would otherwise flatten the head.
        assert!((size - Vec3::new(0.56, 1.75, 0.62)).abs().max_element() < 0.05, "{size}");
    }
}
