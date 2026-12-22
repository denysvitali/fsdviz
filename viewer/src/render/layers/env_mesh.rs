//! Pure geometry for the environment layers: the anchor that places
//! world-fixed content in the scene, and the meshes the TypeScript viewer
//! built with three.js geometries (unit boxes, town blocks). Tested natively.
use crate::analysis::pose::PoseSample;
use glam::{Mat4, Vec3};

/// World-fixed content lives in a local frame (x east, y up, z south,
/// metres) around an anchor (east0, north0). This places it in the scene
/// for the car's pose (town.ts / valley.ts: `group.rotation.y = π/2 −
/// heading`); local coordinates stay small, so f32 keeps millimetres.
pub fn anchor(east0: f64, north0: f64, pose: &PoseSample) -> Mat4 {
    let offset = Vec3::new((east0 - pose.east) as f32, 0.0, (pose.north - north0) as f32);
    Mat4::from_rotation_y((std::f64::consts::FRAC_PI_2 - pose.heading) as f32) * Mat4::from_translation(offset)
}

/// A scene point (x right, z back of the car) in [`anchor`]'s local frame.
pub fn to_local(east0: f64, north0: f64, pose: &PoseSample, x: f64, z: f64) -> (f64, f64) {
    let (e, n) = to_world(pose, x, z);
    (e - east0, north0 - n)
}

/// A scene point as world (east, north).
pub fn to_world(pose: &PoseSample, x: f64, z: f64) -> (f64, f64) {
    let (s, c) = pose.heading.sin_cos();
    (pose.east + x * s - z * c, pose.north - x * c - z * s)
}

/// Flat-shaded triangles: interleaved position and normal (6 floats per
/// vertex), three vertices per face, normals from the winding
/// (counterclockwise from outside).
#[derive(Clone, Debug, Default)]
pub struct Mesh {
    pub data: Vec<f32>,
}

impl Mesh {
    pub fn triangle(&mut self, a: [f32; 3], b: [f32; 3], c: [f32; 3]) {
        let (a3, b3, c3) = (Vec3::from(a), Vec3::from(b), Vec3::from(c));
        let n = (b3 - a3).cross(c3 - a3).normalize_or_zero();
        for p in [a, b, c] {
            self.data.extend_from_slice(&p);
            self.data.extend_from_slice(&n.to_array());
        }
    }

    pub fn quad(&mut self, a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3]) {
        self.triangle(a, b, c);
        self.triangle(a, c, d);
    }

    pub fn vertices(&self) -> u32 {
        (self.data.len() / 6) as u32
    }

    /// A unit cube centred on the origin (garage columns, beams, lamps).
    pub fn cube() -> Mesh {
        let mut m = Mesh::default();
        let h = 0.5;
        let p = |x: f32, y: f32, z: f32| [x * h, y * h, z * h];
        m.quad(p(-1., -1., 1.), p(1., -1., 1.), p(1., 1., 1.), p(-1., 1., 1.));
        m.quad(p(1., -1., -1.), p(-1., -1., -1.), p(-1., 1., -1.), p(1., 1., -1.));
        m.quad(p(1., -1., 1.), p(1., -1., -1.), p(1., 1., -1.), p(1., 1., 1.));
        m.quad(p(-1., -1., -1.), p(-1., -1., 1.), p(-1., 1., 1.), p(-1., 1., -1.));
        m.quad(p(-1., 1., 1.), p(1., 1., 1.), p(1., 1., -1.), p(-1., 1., -1.));
        m.quad(p(-1., -1., -1.), p(1., -1., -1.), p(1., -1., 1.), p(-1., -1., 1.));
        m
    }

    /// town.ts `block`: walls from y 0 to 1 over a unit square, plus a gable
    /// roof whose vertices sit above y = 1 (scaled by depth in the shader).
    pub fn block(pitched: bool) -> Mesh {
        let mut m = Mesh::default();
        let h = 0.5;
        m.quad([-h, 0., h], [h, 0., h], [h, 1., h], [-h, 1., h]);
        m.quad([h, 0., -h], [-h, 0., -h], [-h, 1., -h], [h, 1., -h]);
        m.quad([h, 0., h], [h, 0., -h], [h, 1., -h], [h, 1., h]);
        m.quad([-h, 0., -h], [-h, 0., h], [-h, 1., h], [-h, 1., -h]);
        if pitched {
            m.quad([-h, 1., h], [h, 1., h], [h, 2., 0.], [-h, 2., 0.]);
            m.quad([h, 1., -h], [-h, 1., -h], [-h, 2., 0.], [h, 2., 0.]);
            m.triangle([h, 1., h], [h, 1., -h], [h, 2., 0.]);
            m.triangle([-h, 1., -h], [-h, 1., h], [-h, 2., 0.]);
        } else {
            m.quad([-h, 1., h], [h, 1., h], [h, 1., -h], [-h, 1., -h]);
        }
        m
    }
}

/// A grid of `nx` × `nz` tiles over [x0, x1] × [z0, z1] at height `y`,
/// facing up (tiles of at most 25 m keep depth precise for layers
/// millimetres apart): positions and indices.
pub fn grid(x0: f32, x1: f32, z0: f32, z1: f32, y: f32, nx: u32, nz: u32) -> (Vec<[f32; 3]>, Vec<u32>) {
    let mut positions = Vec::with_capacity(((nx + 1) * (nz + 1)) as usize);
    for j in 0..=nz {
        for i in 0..=nx {
            positions.push([x0 + (x1 - x0) * i as f32 / nx as f32, y, z0 + (z1 - z0) * j as f32 / nz as f32]);
        }
    }
    let mut indices = Vec::with_capacity((nx * nz * 6) as usize);
    for j in 0..nz {
        for i in 0..nx {
            let a = j * (nx + 1) + i;
            let b = a + nx + 1;
            indices.extend_from_slice(&[a, b, a + 1, a + 1, b, b + 1]);
        }
    }
    (positions, indices)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn anchor_places_world_points_like_the_scene_frame() {
        let pose = PoseSample { east: 1000.0, north: 2000.0, heading: 0.7, ..PoseSample::default() };
        let m = anchor(990.0, 2010.0, &pose);
        // The car itself lands on the origin.
        let car = m.transform_point3(Vec3::new(10.0, 0.0, 10.0));
        assert!(car.length() < 1e-4, "{car:?}");
        // A point 5 m ahead along the heading lands at -Z.
        let (s, c) = pose.heading.sin_cos();
        let ahead = Vec3::new((10.0 + 5.0 * c) as f32, 0.0, (10.0 - 5.0 * s) as f32);
        let p = m.transform_point3(ahead);
        assert!((p - Vec3::new(0.0, 0.0, -5.0)).length() < 1e-4, "{p:?}");
        // And back again.
        let (x, z) = to_local(990.0, 2010.0, &pose, f64::from(p.x), f64::from(p.z));
        assert!((x - f64::from(ahead.x)).abs() < 1e-4 && (z - f64::from(ahead.z)).abs() < 1e-4);
    }

    #[test]
    fn meshes_face_outward() {
        for m in [Mesh::cube(), Mesh::block(false), Mesh::block(true)] {
            for v in m.data.chunks(18) {
                let centre = Vec3::new(v[0] + v[6] + v[12], v[1] + v[7] + v[13], v[2] + v[8] + v[14]) / 3.0;
                let normal = Vec3::new(v[3], v[4], v[5]);
                let inside = Vec3::new(0.0, if m.vertices() == 36 { 0.0 } else { 0.5 }, 0.0);
                assert!(normal.dot(centre - inside) > 0.0, "{centre:?} {normal:?}");
            }
        }
        assert_eq!(Mesh::block(true).vertices(), 4 * 6 + 2 * 6 + 2 * 3);
        let (p, i) = grid(-1.0, 1.0, 0.0, 4.0, 0.5, 2, 4);
        assert_eq!((p.len(), i.len()), (15, 48));
    }
}
