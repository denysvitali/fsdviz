//! Mapped overpasses. The viewer's ground plane follows the driven road.
//! Only lift ways that actually cross it: a bridge we're driving along
//! belongs at ground level too.
use super::buildings_mesh::TileFrame;
use crate::scenery::mvt::Bridge;
use glam::{Mat4, Vec2, Vec3, Vec3Swizzles};

pub const LIMIT: usize = 8;
const REACH: f32 = 175.0;
/// |sine| below which a way runs alongside the road instead of crossing it.
pub const ALONGSIDE: f32 = 0.36;

pub struct Crossing {
    start: Vec2,
    end: Vec2,
    width: f32,
    height: f32,
    pub distance: f32,
    hit: Vec2,
    road: Vec2,
    lanes: [f32; 2],
}

#[derive(Debug, Clone)]
pub struct Way {
    line: Vec<Vec2>,
    width: f32,
    height: f32,
}

impl Way {
    pub fn new(frame: &TileFrame, bridge: Bridge) -> Self {
        let line = bridge.line.into_iter().map(|[x, y]| Vec2::from(frame.local(x, y))).collect();
        // Relative drawing order only. Height includes the girders.
        Self {
            line,
            width: bridge.half_width,
            height: 6.5 * f32::from(bridge.layer),
        }
    }

    fn crossing(&self, model: Mat4, path: &[[f32; 2]]) -> Option<Crossing> {
        let scene = |p: Vec2| model.transform_point3(p.extend(0.0)).xz();
        for segment in self.line.windows(2) {
            let (a, b) = (scene(segment[0]), scene(segment[1]));
            let dir = (b - a).normalize_or_zero();
            let length = a.distance(b);
            let closest = a + dir * (-a.dot(dir)).clamp(0.0, length);
            if closest.length_squared() > REACH * REACH {
                continue;
            }
            for pair in path.windows(2) {
                let (p, q) = (Vec2::from(pair[0]), Vec2::from(pair[1]));
                let road = q - p;
                let sine = dir.perp_dot(road.normalize_or_zero()).abs();
                // Near-parallel or nearly stationary GPS jitter must never
                // lift the car's own carriageway.
                if sine < ALONGSIDE || road.length_squared() < 0.25 {
                    continue;
                }
                let t = dir.perp_dot(a - p) / dir.perp_dot(road);
                if !(0.0..=1.0).contains(&t) {
                    continue;
                }
                let hit = p + t * road;
                let along = (hit - a).dot(dir);
                if !(0.0..=length).contains(&along) || hit.length() > REACH {
                    continue;
                }
                // Approximate the local span by its crossing tangent. Keep
                // supports clear even when the map splits a way at the median.
                let clear = (15.0 + self.width) / sine;
                let left = along.max(clear).min(75.0);
                let right = (length - along).max(clear).min(75.0);
                return Some(Crossing {
                    start: hit - left * dir,
                    end: hit + right * dir,
                    width: self.width,
                    height: self.height,
                    distance: hit.length(),
                    hit,
                    road: road.normalize(),
                    lanes: [crate::analysis::world::DRIVEN_HALF_WIDTH as f32; 2],
                });
            }
        }
        None
    }
}

/// Keep the nearest crossings, merging duplicates from buffered tiles.
pub fn collect(out: &mut Vec<Crossing>, ways: &[Way], model: Mat4, path: &[[f32; 2]]) {
    for way in ways {
        let Some(span) = way.crossing(model, path) else { continue };
        if out.iter_mut().any(|s| s.merge(&span)) {
            continue;
        }
        let index = out.partition_point(|s| s.distance < span.distance);
        if index < LIMIT {
            out.insert(index, span);
            out.truncate(LIMIT);
        }
    }
}

#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
#[repr(C)]
pub struct Vertex {
    position: [f32; 3],
    normal: [f32; 3],
    local: [f32; 2],
    // Half width, deck height, fade, material (bridges.wgsl).
    params: [f32; 4],
    // Ground: displacement along the road per metre across the deck,
    // signed distance to the carriageway centre and carriageway half width.
    // Structure: the span's centre and axis in the scene.
    under: [f32; 4],
}

#[derive(Clone, Copy, PartialEq)]
#[repr(u8)]
enum Finish {
    Concrete,
    Asphalt,
    Rail,
    Shade,
}

struct Deck<'a> {
    centre: Vec3,
    axis: Vec3,
    side: Vec3,
    params: [f32; 3],
    vertices: &'a mut Vec<Vertex>,
}

impl Deck<'_> {
    fn face(&mut self, corners: [Vec3; 4], finish: Finish) {
        let world = corners.map(|v| self.centre + self.axis * v.x + self.side * v.z + Vec3::Y * v.y);
        let normal = (world[1] - world[0]).cross(world[2] - world[0]).normalize_or_zero();
        let [width, height, fade] = self.params;
        for i in [0, 1, 2, 0, 2, 3] {
            self.vertices.push(Vertex {
                position: world[i].to_array(),
                normal: normal.to_array(),
                under: [self.centre.x, self.centre.z, self.axis.x, self.axis.z],
                local: if finish == Finish::Rail {
                    [corners[i].x, f32::from(i >= 2)]
                } else {
                    corners[i].xz().to_array()
                },
                params: [width, height, fade, finish as u8 as f32],
            });
        }
    }

    /// Extrude a section along the span. The two end heights may differ
    /// for the approach ramps.
    fn section(&mut self, x: [f32; 2], y: [f32; 2], z: [f32; 2], depth: f32, top: Finish) {
        let [a, b, c, d] = [
            Vec3::new(x[0], y[0], z[0]),
            Vec3::new(x[0], y[0], z[1]),
            Vec3::new(x[1], y[1], z[1]),
            Vec3::new(x[1], y[1], z[0]),
        ];
        let drop = Vec3::Y * depth;
        self.face([a, b, c, d], top);
        self.face([d - drop, c - drop, b - drop, a - drop], Finish::Concrete);
        for (p, q) in [(a, b), (b, c), (c, d), (d, a)] {
            self.face([q, p, p - drop, q - drop], if top == Finish::Rail { top } else { Finish::Concrete });
        }
    }
}

// One shade quad, three sections of deck with two parapets and two rails,
// two abutments and two longitudinal beams.
pub const MAX_VERTICES: usize = LIMIT * (6 + 19 * 36);

impl Crossing {
    // A divided road or a footway beside a road often has multiple
    // centrelines for one structure. Avoid overlapping ramps and shadows.
    fn merge(&mut self, other: &Self) -> bool {
        let axis = (self.end - self.start).normalize();
        let aligned = axis.dot((other.end - other.start).normalize()).abs() > 0.985;
        let delta = other.hit - self.hit;
        let offset = axis.perp_dot(delta);
        if !aligned || self.height != other.height || delta.length() > 28.0 || offset.abs() > self.width + other.width + 1.0 {
            return false;
        }
        let lo = (-self.width).min(offset - other.width);
        let hi = self.width.max(offset + other.width);
        if hi - lo > 26.0 {
            return false;
        }
        let shift = axis.perp() * ((lo + hi) * 0.5);
        let sine = axis.perp_dot(self.road);
        let hit = self.hit + self.road * (axis.perp_dot(shift) / sine);
        self.width = (hi - lo) * 0.5;
        let clear = (15.0 + self.width) / sine.abs();
        self.start = hit - axis * (hit - self.start).dot(axis).max(clear);
        self.end = hit + axis * (self.end - hit).dot(axis).max(clear);
        self.hit = hit;
        true
    }

    pub fn set_lanes(&mut self, half: [f64; 2]) {
        self.lanes = half.map(|v| v as f32);
    }

    pub fn mesh(&self, fade: f32, vertices: &mut Vec<Vertex>) {
        let axis = (self.end - self.start).normalize();
        let axis = Vec3::new(axis.x, 0.0, axis.y);
        let centre = (self.start + self.end) * 0.5;
        let (w, l, h) = (self.width, self.start.distance(self.end) * 0.5, self.height);
        let mut deck = Deck {
            centre: Vec3::new(centre.x, 0.0, centre.y),
            axis,
            side: axis.cross(Vec3::Y),
            params: [w, h, fade],
            vertices,
        };
        let ground = |x, z| Vec3::new(x, 0.055, z);
        let edge = w + 7.0;
        let first = deck.vertices.len();
        deck.face([ground(-l, -edge), ground(-l, edge), ground(l, edge), ground(l, -edge)], Finish::Shade);
        let step = self.road / axis.xz().perp_dot(self.road);
        let [left, right] = self.lanes;
        for v in &mut deck.vertices[first..] {
            let lateral = self.road.perp_dot(Vec3::from(v.position).xz() - self.hit);
            v.under = [step.x, step.y, lateral - (right - left) * 0.5, (left + right) * 0.5];
        }
        for sign in [-1.0, 1.0] {
            let x = sign * (l - 0.9);
            deck.section([x - 0.8, x + 0.8], [h - 0.5; 2], [-w, w], h, Finish::Concrete);
            let z = sign * w * 0.64;
            deck.section([-l, l], [h - 0.48; 2], [z - 0.36, z + 0.36], 0.88, Finish::Concrete);
        }
        let ramp = 5.5 * h;
        // Retaining walls carry the ramps down into the ground.
        for (x, y, depth) in [([-l - ramp, -l], [-0.1, h], h), ([-l, l], [h, h], 0.5), ([l, l + ramp], [h, -0.1], h)] {
            deck.section(x, y, [-w, w], depth, Finish::Asphalt);
            for sign in [-1.0, 1.0] {
                // The parapet hangs over the edge of the slab.
                let z = sign * (w - 0.1);
                deck.section(x, y.map(|u| u + 0.42), [z - 0.22, z + 0.22], 1.25, Finish::Concrete);
                deck.section(x, y.map(|u| u + 1.15), [z - 0.05, z + 0.05], 0.73, Finish::Rail);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Map east to camera right, north to camera forward.
    fn model() -> Mat4 {
        Mat4::from_cols(Vec3::X.extend(0.), (-Vec3::Z).extend(0.), Vec3::Y.extend(0.), Vec3::ZERO.extend(1.))
    }

    fn way(at: f32) -> Way {
        Way {
            line: vec![Vec2::new(-30., at), Vec2::new(30., at)],
            width: 5.,
            height: 6.5,
        }
    }

    const DRIVE: [[f32; 2]; 2] = [[0., 100.], [0., -200.]];

    #[test]
    fn only_lift_a_crossing_not_our_own_road() {
        let bridge = way(20.);
        let span = bridge.crossing(model(), &DRIVE).unwrap();
        assert_eq!(span.distance, 20.);
        assert!(bridge.crossing(model(), &[[-12., -19.], [12., -21.]]).is_none());
        assert!(bridge.crossing(model(), &[[40., 0.], [40., -50.]]).is_none());
        assert!(bridge.crossing(model(), &[[0., 0.], [0., -10.]]).is_none());
        assert!(way(180.).crossing(model(), &DRIVE).is_none());
        assert!(way(-10.).crossing(model(), &DRIVE).is_some());
    }

    #[test]
    fn divided_decks_and_tile_copies_share_one_span() {
        let mut spans = Vec::new();
        let mut opposite = way(29.);
        opposite.line.reverse();
        collect(&mut spans, &[way(20.), opposite, way(20.)], model(), &DRIVE);
        assert_eq!(spans.len(), 1);
        let span = &mut spans[0];
        span.lanes = [2., 6.];
        assert_eq!(span.width, 9.5);
        assert_eq!(span.hit.y, -24.5);
        let mut vertices = Vec::new();
        span.mesh(1., &mut vertices);
        assert_eq!(vertices.len(), MAX_VERTICES / LIMIT);
        for v in &vertices[..6] {
            let [dx, dz, lateral, half] = v.under;
            let sample = Vec2::new(v.position[0], v.position[2]) - Vec2::new(dx, dz) * v.local[1];
            assert_eq!(sample.y, span.hit.y);
            assert_eq!(lateral, sample.x - 2.);
            assert_eq!(half, 4.);
        }
        for v in vertices {
            assert!(Vec3::from(v.normal).is_normalized());
            if v.params[3] == Finish::Asphalt as u8 as f32 {
                assert!(v.normal[1] > 0.9);
            }
        }
    }

    #[test]
    fn nearest_spans_win_the_draw_budget() {
        let mut spans = Vec::new();
        let ways: Vec<_> = (0..12).rev().map(|i| way(i as f32 * 14.)).collect();
        collect(&mut spans, &ways, model(), &DRIVE);
        assert_eq!(spans.len(), LIMIT);
        assert_eq!(spans[0].distance, 0.0);
        assert!(spans.windows(2).all(|s| s[0].distance < s[1].distance));
    }
}
