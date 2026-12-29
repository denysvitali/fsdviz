//! One small picture looking up from the reflected eye. Its camera looks
//! along the horizon even when the viewer pitches: most of the reflection
//! comes from low angles, and it survives small movements of the viewer.
use crate::batch::Site;
use crate::view::{Frustum, View};
use glam::{DVec3, Mat4, Vec3};
use map_format::mesh::Triangles;
use std::collections::BTreeMap;

pub const SIZE: [u32; 2] = [512, 256];

/// Bounds and area of a patch of water. Made in the worker so that looking
/// for the dominant water level doesn't touch any triangles during a frame.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Patch {
    position: [f64; 3],
    level: f32,
    radius: f32,
    area: f32,
    mask: u32,
}

impl Patch {
    pub fn collect<'a>(meshes: impl Iterator<Item = &'a Triangles>, site: &Site, metres: f32) -> Vec<Self> {
        // Centroids alone work poorly for the long thin triangles of a
        // river. A single bounding sphere can cover several blocks of dry
        // land. Distribute the area over a 16 x 16 grid, about 27 m squares
        // in a detailed tile. Keep overlapping levels (pool and lake) apart.
        const CELL: f32 = 4096.;
        let mut cells = BTreeMap::new();
        for mesh in meshes {
            for tri in mesh.indices.chunks_exact(3) {
                let [a, b, c] = [0, 1, 2].map(|i| Vec3::from_array(mesh.vertices[tri[i] as usize].at.map(|x| x as f32)));
                let span = (a.max(b).max(c) - a.min(b).min(c)).truncate().max_element();
                let steps = (span / CELL).ceil().clamp(1., 16.) as i32;
                let (u, v) = ((b - a) / steps as f32, (c - a) / steps as f32);
                let area = u.truncate().perp_dot(v.truncate()).abs() * 0.5 * metres * metres;
                let mut add = |p: Vec3| {
                    let key = ((p.x / CELL).floor() as i32, (p.y / CELL).floor() as i32, (p.z * 0.001).round() as i32);
                    let entry = cells.entry(key).or_insert((0., 0.));
                    entry.0 += area;
                    entry.1 += area * p.z;
                };
                for i in 0..steps {
                    for j in 0..steps - i {
                        let from = a + u * i as f32 + v * j as f32;
                        add(from + (u + v) / 3.);
                        if i + j + 1 < steps { add(from + (u + v) * (2. / 3.)); }
                    }
                }
            }
        }
        let radius = CELL * metres * std::f32::consts::FRAC_1_SQRT_2;
        cells.into_iter().filter(|(_, (area, _))| *area > 1.).map(|((i, j, _), (area, height))| {
            let [x, y] = [i, j].map(|k| (k as f32 * CELL + CELL * 0.5) as i32);
            let at = site.relative([x, y, 0]);
            let position = site.pose.world(at.as_dvec3()).to_array();
            Self { position, level: height / area * 0.001, radius, area, mask: 1 << site.part([x, y]) }
        }).collect()
    }

    /// Estimate the solid angle the patch covers. An edge-on river at the
    /// far end of a street isn't worth drawing the town again for.
    pub fn visible(&self, view: &View, frustum: &Frustum, hidden: u16) -> Option<(f32, f32)> {
        if u32::from(hidden) & self.mask != 0 { return None; }
        let mut at = view.pose.relative(DVec3::from_array(self.position));
        at.y += self.level;
        let above = -at.y;
        if above < 0.08 || !frustum.sphere(at, self.radius) { return None; }
        let distance = (at.length() - self.radius * 0.55).max(above).max(self.radius * 0.32);
        let weight = self.area * above / distance.powi(3);
        Some((weight, above))
    }
}

#[derive(Clone, Copy)]
pub struct Reflection {
    view: View,
}

impl Reflection {
    pub fn new(view: &View, above: f32) -> Self {
        Self { view: View { pitch: 0.38, fov: 1.32, size: SIZE, above, ..*view } }
    }

    /// The reflected camera is the same distance below the water as the
    /// actual one is above it. Coordinates in the pass stay relative to the
    /// real eye, as for the shadows.
    pub fn clip(&self) -> Mat4 {
        // Share the pipeline of the overhead view, whose near depth is zero.
        self.view.depth_clip() * Mat4::from_translation(Vec3::Y * (2. * self.view.above))
    }

    /// Look up a reflected direction, rotating it into the cached view.
    pub fn directions(&self, view: &View) -> Mat4 {
        self.view.clip() * view.pose.to(&self.view.pose)
    }

    pub fn serves(&self, want: &Self) -> bool {
        let step = (self.view.above * 0.06).clamp(0.75, 12.);
        self.view.forward().dot(want.view.forward()) > 0.99
            && (self.view.above - want.view.above).abs() < step * 0.35
            && self.view.pose.origin.distance(want.view.pose.origin) < f64::from(step)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Packed, Pose};
    use map_format::{geo::TileId, mesh::Vertex, proto::{Material, Run}, RENDER_EXTENT};

    fn view() -> View {
        View { pose: Pose::new(0.8, 0.15, 400.), heading: 0., pitch: -0.15, fov: 1., size: [800, 500], above: 6. }
    }

    #[test]
    fn worker_keeps_water_levels_and_splits_long_triangles() {
        let id = TileId::containing(0.8, 0.15, 16);
        let surface = |height| (Material::Water, Triangles {
            vertices: [[0, 0], [0, 65536], [1600, 0]].map(|[x, y]| Vertex { at: [x, y, height], uv: [0; 2] }).to_vec(),
            indices: vec![0, 1, 2], runs: vec![Run { vertices: 3, ..Default::default() }],
        });
        let tile = Packed::new(id, 39000, vec![surface(1000), surface(3500)], &[]);
        let mut packet = vec![0; 12];
        tile.write(&mut packet);
        let copy = Packed::read(packet, 12).unwrap();
        assert_eq!(copy.water, tile.water);
        let metres = id.metres() / RENDER_EXTENT;
        for level in [1., 3.5] {
            let parts: Vec<_> = copy.water.iter().filter(|p| (p.level - level).abs() < 0.001).collect();
            assert_eq!(parts.len(), 16);
            assert!(parts.iter().all(|p| p.radius < 20.));
            let expected = 0.5 * 1600. * RENDER_EXTENT * metres * metres;
            let area: f32 = parts.iter().map(|p| p.area).sum();
            assert!((f64::from(area) - expected).abs() < 0.1);
        }
    }

    #[test]
    fn hidden_or_edge_on_water_does_not_need_a_picture() {
        let v = view();
        let cone = Frustum::new(v.clip());
        let water = |z, level| Patch { position: v.pose.world(DVec3::Z * z).to_array(), radius: 12., level, area: 200., mask: 8 };
        assert!(water(-16., -4.).visible(&v, &cone, 8).is_none());
        assert!(water(25., -4.).visible(&v, &cone, 0).is_none());
        assert!(water(-16., 0.5).visible(&v, &cone, 0).is_none());
        assert!(water(-16., -4.).visible(&v, &cone, 0).unwrap().0 > 0.1);
        assert!(water(-200., -4.).visible(&v, &cone, 0).unwrap().0 < 0.001);
    }

    #[test]
    fn the_mirrored_ray_and_the_surface_meet_at_the_same_texel() {
        let v = view();
        let r = Reflection::new(&v, 3.);
        let p = Vec3::new(2., -3., -10.);
        let seen = r.clip() * p.extend(1.);
        let ray = p.reflect(Vec3::Y).normalize();
        let reflected = r.directions(&v) * ray.extend(0.);
        assert!((seen.truncate().truncate() / seen.w - reflected.truncate().truncate() / reflected.w).length() < 1e-5);
        assert!((0. ..1.).contains(&(seen.z / seen.w)));
        assert!(r.serves(&Reflection::new(&View { pitch: -1.2, heading: 0.02, ..v }, 3.)));
        assert!(!r.serves(&Reflection::new(&v, 4.)));
        assert!(!r.serves(&Reflection::new(&View { heading: 0.4, ..v }, 3.)));
    }
}
