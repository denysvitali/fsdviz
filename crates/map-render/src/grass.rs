//! The last few metres of a lawn. Keep only the ground triangles with the
//! tile. A moving disc about the eye holds all the individual tufts, even
//! when looking across a whole park.
use crate::batch::Site;
use crate::Pose;
use glam::{Mat4, Vec2, Vec3, Vec3Swizzles};
use map_format::mesh::Triangles;

/// In the tile's own axes. Only the finest tiles carry planting surfaces.
pub type Plot = [[f32; 3]; 3];
pub type Root = [f32; 4];

pub fn collect<'a>(meshes: impl Iterator<Item = &'a Triangles>, site: &Site) -> Vec<Plot> {
    if site.coarse { return vec![]; }
    let mut plots = vec![];
    for mesh in meshes {
        let points: Vec<_> = mesh.vertices.iter().map(|v| site.relative(v.at)).collect();
        for tri in mesh.indices.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|i| points[tri[i] as usize]);
            let n = (b - a).cross(c - a);
            // A vertical return at a cut in the ground can't grow grass.
            if n.y.abs() > 0.001 && n.y.abs() > 0.68 * n.length() {
                plots.push([a, b, c].map(|p| p.to_array()));
            }
        }
    }
    plots
}

// At 7.3 cm per cell the whole disc takes about 20,500 instances. Bound
// overlapping surfaces too. Fade to the ground texture by 4.9 m in WGSL.
const STEP: f32 = 0.073;
pub const RADIUS: f32 = 5.9;
pub const STRIDE: f64 = 1.;
pub const LIMIT: usize = 21_504;

/// Jitter a lattice fixed to the tile, independent of triangle boundaries,
/// camera movement, order and level of detail of neighbouring tiles.
fn sample(x: i32, z: i32) -> (Vec2, f32) {
    let h = (x as u32).wrapping_mul(0x9e37_79b1) ^ (z as u32).wrapping_mul(0x85eb_ca77);
    let bits = (h ^ (h >> 15)).wrapping_mul(0xc2b2_ae3d);
    let j = |v: u32| (v & 1023) as f32 * (0.94 / 1024.) + 0.03;
    (Vec2::new(x as f32 + j(bits), z as f32 + j(bits >> 10)) * STEP, (bits >> 20) as f32 / 4096.)
}

pub fn scatter(plots: &[Plot], tile: Pose, eye: Pose, anchor: Pose, out: &mut Vec<Root>) {
    let at = tile.relative(eye.origin);
    let to = tile.to(&anchor);
    for &tri in plots {
        let [a, b, c] = tri.map(Vec3::from_array);
        let (lo, hi) = (a.min(b).min(c), a.max(b).max(c));
        if at.clamp(lo, hi).distance_squared(at) >= RADIUS * RADIUS { continue; }
        plant([a, b, c], lo.max(at - RADIUS), hi.min(at + RADIUS), at, to, out);
        if out.len() == LIMIT { return; }
    }
}

fn plant([a, b, c]: [Vec3; 3], lo: Vec3, hi: Vec3, eye: Vec3, to: Mat4, out: &mut Vec<Root>) {
    let (u, v) = ((b - a).xz(), (c - a).xz());
    let area = u.perp_dot(v);
    let left = -v.perp() / area;
    let right = u.perp() / area;
    let [start, end] = [lo, hi].map(|p| (p.xz() / STEP).floor().to_array().map(|v| v as i32));
    for z in start[1]..=end[1] {
        for x in start[0]..=end[0] {
            if out.len() == LIMIT { return; }
            let (p, seed) = sample(x, z);
            let (s, t) = (left.dot(p - a.xz()), right.dot(p - a.xz()));
            if s < 0. || t < 0. || s + t > 1. { continue; }
            let foot = Vec3::new(p.x, a.y + s * (b.y - a.y) + t * (c.y - a.y), p.y);
            if foot.distance_squared(eye) < RADIUS * RADIUS {
                out.push(to.transform_point3(foot).extend(seed).to_array());
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Packed;
    use map_format::{geo::TileId, mesh::Vertex, proto::{Material, Run}};

    #[test]
    fn fine_grass_survives_the_worker_but_paving_and_skirts_stay_bare() {
        let mesh = Triangles {
            vertices: [[0, 0, 0], [0, 3000, 0], [3000, 0, 500], [0, 0, -900]].map(|at| Vertex { at, uv: [0; 2] }).to_vec(),
            indices: vec![0, 1, 2, 0, 3, 1], runs: vec![Run { vertices: 4, ..Default::default() }],
        };
        for (z, material, n) in [(16, Material::Grass, 1), (16, Material::Paving, 0), (14, Material::Grass, 0)] {
            let tile = Packed::new(TileId::containing(0.8, 0.15, z), 39000, vec![(material, mesh.clone())], &[]);
            let mut packet = vec![];
            tile.write(&mut packet);
            let copy = Packed::read(packet, 0).unwrap();
            assert_eq!(copy.grass.len(), n);
            assert_eq!(copy.grass, tile.grass);
        }
    }

    #[test]
    fn feet_stay_on_the_slope_when_the_camera_moves() {
        let pose = Pose::new(0.8, 0.15, 400.);
        let lawn = [[[-12., -3., -12.], [12., 3., -12.], [12., 3., 12.]]];
        let sample = |step| {
            let eye = Pose { origin: pose.origin + pose.axes[0] * step, ..pose };
            let mut roots = vec![];
            scatter(&lawn, pose, eye, pose, &mut roots);
            assert!(roots.len() > 8000);
            for &[x, y, z, _] in &roots { assert!(x >= z - 1e-5 && (y - 0.25 * x).abs() < 1e-5); }
            roots.retain(|&[x, _, z, _]| x * x + z * z < 15.);
            roots
        };
        assert_eq!(sample(0.), sample(STRIDE));
    }
}
