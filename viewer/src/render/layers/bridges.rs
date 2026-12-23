//! Mapped overpasses. The viewer's ground plane follows the driven road.
//! A bridge we drive along belongs at ground level too. Railways and
//! nearby narrow decks can also cross other mapped roads.
use super::buildings_mesh::TileFrame;
use crate::scenery::{mvt::Bridge, street::Line};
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
    railway: bool,
    presence: f32,
}

#[derive(Debug, Clone)]
pub struct Way {
    line: Vec<Vec2>,
    width: f32,
    height: f32,
    railway: bool,
    /// A ground road under this bridge, in tile metres.
    under: Option<[Vec2; 2]>,
}

// Crossing point, distance along the deck and sine of the crossing angle.
// Near-parallel ways and nearly stationary GPS jitter must never lift
// the car's own carriageway.
fn intersection(a: Vec2, dir: Vec2, length: f32, p: Vec2, road: Vec2) -> Option<(Vec2, f32, f32)> {
    let sine = dir.perp_dot(road.normalize_or_zero()).abs();
    if sine < ALONGSIDE || road.length_squared() < 0.25 { return None; }
    let t = dir.perp_dot(a - p) / dir.perp_dot(road);
    if !(0.0..=1.0).contains(&t) { return None; }
    let hit = p + t * road;
    let along = (hit - a).dot(dir);
    (0.0..=length).contains(&along).then_some((hit, along, sine))
}

impl Way {
    pub fn tile(frame: &TileFrame, bridges: Vec<Bridge>, streets: &[Line]) -> Vec<Self> {
        let mut budget = 256 * 1024;
        let mut ways = vec![];
        let mut paths = vec![];
        for bridge in bridges {
            let list = if bridge.path { &mut paths } else { &mut ways };
            list.push(Self::new(frame, bridge, streets, &mut budget));
        }
        paths.retain(|path| !path.on_deck(&ways, &mut budget));
        ways.extend(paths);
        ways
    }

    // Footways crossing a road on the same bridge are often themselves
    // tagged as bridges. They belong on that deck, not over the traffic.
    fn on_deck(&self, ways: &[Self], budget: &mut usize) -> bool {
        for segment in self.line.windows(2) {
            let edge = segment[1] - segment[0];
            let dir = edge.normalize_or_zero();
            for way in ways {
                if way.railway || way.height != self.height { continue; }
                for road in way.line.windows(2) {
                    if *budget == 0 { return false; }
                    *budget -= 1;
                    if intersection(segment[0], dir, edge.length(), road[0], road[1] - road[0]).is_some() {
                        return true;
                    }
                }
            }
        }
        false
    }

    fn new(frame: &TileFrame, bridge: Bridge, streets: &[Line], budget: &mut usize) -> Self {
        let line = bridge.line.into_iter().map(|[x, y]| Vec2::from(frame.local(x, y))).collect();
        // Relative drawing order only. Height includes the girders.
        let mut way = Self {
            line,
            width: bridge.half_width,
            height: 6.5 * f32::from(bridge.layer),
            railway: bridge.railway,
            under: None,
        };
        // A service road or a path can bridge the next carriageway.
        // Keep the large road junctions tied to the driven route.
        if way.railway || way.width <= 3. {
            way.under = way.underpass(streets, budget);
        }
        way
    }

    // A rail deck stays overhead through a turn. Before our short live
    // path even reaches it, find an at-grade road passing beneath it.
    // Bound the per-tile work and fall back to the observed path.
    fn underpass(&self, streets: &[Line], budget: &mut usize) -> Option<[Vec2; 2]> {
        for segment in self.line.windows(2) {
            let a = segment[0];
            let edge = segment[1] - a;
            let dir = edge.normalize_or_zero();
            let length = edge.length();
            for street in streets {
                *budget = budget.checked_sub(1)?;
                let [p, q] = street.ends;
                if !street.raised && intersection(a, dir, length, p, q - p).is_some() {
                    return Some(street.ends);
                }
            }
        }
        None
    }

    fn crossing(&self, model: Mat4, path: &[[f32; 2]]) -> Option<Crossing> {
        if self.under.is_none() { return self.span(model, path); }
        if !self.railway {
            if let Some(crossing) = self.span(model, path) { return Some(crossing); }
        }
        let mut road = self.under?.map(|v| model.transform_point3(v.extend(0.)).xz().to_array());
        if road[0][1] < road[1][1] { road.reverse(); }
        let mut span = self.span(model, &road)?;
        if !self.railway {
            // Don't raise a road the car might be on. Use distance to the
            // deck axis including the ramps. The rolling path can gain or
            // lose a long segment at once as the lane estimate changes.
            let axis = (span.end - span.start).normalize();
            let clearance = axis.perp_dot(span.hit).abs() - span.width;
            if clearance <= 6. { return None; }
            span.presence = crate::analysis::terrain::smoothstep(f64::from(clearance), 6., 16.) as f32;
        }
        Some(span)
    }

    fn span(&self, model: Mat4, path: &[[f32; 2]]) -> Option<Crossing> {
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
                let Some((hit, along, sine)) = intersection(a, dir, length, p, road) else { continue };
                if hit.length() > REACH { continue; }
                // Approximate the local span by its crossing tangent. Keep
                // supports clear even when the map splits a way at the median.
                let clear = (15.0 + self.width) / sine;
                // A bridge can cross several carriageways. Keep its
                // abutments outside the mapped span, clear of the median.
                let (left, right) = if self.under.is_some() || self.railway {
                    ((hit - scene(self.line[0])).dot(dir), (scene(*self.line.last()?) - hit).dot(dir))
                } else {
                    (along, length - along)
                };
                let left = left.max(clear).min(75.0);
                let right = right.max(clear).min(75.0);
                return Some(Crossing {
                    start: hit - left * dir,
                    end: hit + right * dir,
                    width: self.width,
                    height: self.height,
                    distance: hit.length(),
                    hit,
                    road: road.normalize(),
                    lanes: [crate::analysis::world::DRIVEN_HALF_WIDTH as f32; 2],
                    railway: self.railway,
                    presence: 1.,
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
    Railway,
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
        if !aligned || self.height != other.height || self.railway != other.railway || delta.length() > 28.0 || offset.abs() > self.width + other.width + 1.0 {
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
        self.presence = self.presence.max(other.presence);
        true
    }

    pub fn set_lanes(&mut self, half: [f64; 2]) {
        self.lanes = half.map(|v| v as f32);
    }

    fn deck<'a>(&self, fade: f32, vertices: &'a mut Vec<Vertex>) -> (Deck<'a>, f32) {
        let axis = (self.end - self.start).normalize();
        let axis = Vec3::new(axis.x, 0.0, axis.y);
        let centre = (self.start + self.end) * 0.5;
        let deck = Deck {
            centre: Vec3::new(centre.x, 0.0, centre.y),
            axis,
            side: axis.cross(Vec3::Y),
            params: [self.width, self.height, fade * self.presence],
            vertices,
        };
        (deck, self.start.distance(self.end) * 0.5)
    }

    /// The soft shade on the ground. A film over the road, never a surface:
    /// it must not hide the path, paint or light pools drawn after it.
    pub fn shade(&self, fade: f32, vertices: &mut Vec<Vertex>) {
        let (mut deck, l) = self.deck(fade, vertices);
        let ground = |x, z| Vec3::new(x, 0.055, z);
        let edge = self.width + 7.0;
        let first = deck.vertices.len();
        deck.face([ground(-l, -edge), ground(-l, edge), ground(l, edge), ground(l, -edge)], Finish::Shade);
        let step = self.road / deck.axis.xz().perp_dot(self.road);
        let [left, right] = self.lanes;
        for v in &mut deck.vertices[first..] {
            let lateral = self.road.perp_dot(Vec3::from(v.position).xz() - self.hit);
            v.under = [step.x, step.y, lateral - (right - left) * 0.5, (left + right) * 0.5];
        }
    }

    pub fn mesh(&self, fade: f32, vertices: &mut Vec<Vertex>) {
        let (mut deck, l) = self.deck(fade, vertices);
        let (w, h) = (self.width, self.height);
        for sign in [-1.0, 1.0] {
            let x = sign * (l - 0.9);
            deck.section([x - 0.8, x + 0.8], [h - 0.5; 2], [-w, w], h, Finish::Concrete);
            let z = sign * w * 0.64;
            deck.section([-l, l], [h - 0.48; 2], [z - 0.36, z + 0.36], 0.88, Finish::Concrete);
        }
        let ramp = 5.5 * h;
        // Retaining walls carry the ramps down into the ground.
        for (x, y, depth) in [([-l - ramp, -l], [-0.1, h], h), ([-l, l], [h, h], 0.5), ([l, l + ramp], [h, -0.1], h)] {
            deck.section(x, y, [-w, w], depth, if self.railway { Finish::Railway } else { Finish::Asphalt });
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
            railway: false,
            under: None,
        }
    }

    const DRIVE: [[f32; 2]; 2] = [[0., 100.], [0., -200.]];

    #[test]
    fn a_footway_across_a_bridge_does_not_make_an_extra_deck() {
        let road = Way { line: vec![Vec2::ZERO, Vec2::new(0., 20.)], ..way(0.) };
        let footway = Way { width: 1.8, ..way(19.) };
        let mut budget = 8;
        assert!(footway.on_deck(std::slice::from_ref(&road), &mut budget));
        assert!(!way(35.).on_deck(std::slice::from_ref(&road), &mut budget));
        assert!(!footway.on_deck(&[Way { height: 13., ..road }], &mut budget));
    }

    #[test]
    fn mapped_rail_deck_is_in_place_before_the_car_turns_under_it() {
        let mut rail = Way { railway: true, ..way(25.) };
        let street = Line { ends: [Vec2::ZERO, Vec2::new(0., 45.)], raised: false, oneway: true, residential: false };
        let mut budget = 2;
        rail.under = rail.underpass(&[Line { raised: true, ..street }, street], &mut budget);
        assert_eq!(rail.under, Some(street.ends));
        assert_eq!(rail.underpass(&[street], &mut budget), None);
        let before = rail.crossing(model(), &[[-20., 0.], [-10., 0.]]).unwrap();
        let after = rail.crossing(model(), &DRIVE).unwrap();
        assert!(before.hit.distance(Vec2::new(0., -25.)) < 1e-4);
        assert_eq!((before.start, before.end), (after.start, after.end));
    }

    #[test]
    fn adjacent_tracks_share_a_rail_deck_without_lane_markings() {
        let track = |at| Way { width: 2.4, railway: true, ..way(at) };
        let mut spans = Vec::new();
        collect(&mut spans, &[track(20.), track(24.)], model(), &DRIVE);
        assert_eq!(spans.len(), 1);
        assert!((spans[0].width - 4.4).abs() < 0.01);
        let mut vertices = Vec::new();
        spans[0].mesh(1., &mut vertices);
        let has = |finish: Finish| vertices.iter().any(|v| v.params[3] == finish as u8 as f32);
        assert!(has(Finish::Railway) && !has(Finish::Asphalt));
    }

    #[test]
    fn a_neighbouring_span_never_lifts_our_own_road() {
        let under = Some([Vec2::ZERO, Vec2::new(0., 50.)]);
        let side = Way { width: 2.8, under, ..way(25.) };
        assert_eq!(side.crossing(model(), &[[-20., 0.], [20., 0.]]).unwrap().presence, 1.);
        let across = [[-10., 0.], [10., 0.]];
        let shift = |z| Mat4::from_translation(Vec3::Z * z) * model();
        assert!(side.crossing(shift(25.), &across).is_none());
        let near = side.crossing(shift(10.), &across).unwrap();
        assert!(near.presence > 0. && near.presence < 1.);
        assert_eq!(side.crossing(model(), &DRIVE).unwrap().presence, 1.);
    }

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
        span.shade(1., &mut vertices);
        assert_eq!(vertices.len(), 6);
        for v in &vertices {
            let [dx, dz, lateral, half] = v.under;
            let sample = Vec2::new(v.position[0], v.position[2]) - Vec2::new(dx, dz) * v.local[1];
            assert_eq!(sample.y, span.hit.y);
            assert_eq!(lateral, sample.x - 2.);
            assert_eq!(half, 4.);
        }
        span.mesh(1., &mut vertices);
        assert_eq!(vertices.len(), MAX_VERTICES / LIMIT);
        // The shade is drawn on its own. The structure must not repeat it.
        assert!(vertices[6..].iter().all(|v| v.params[3] != Finish::Shade as u8 as f32));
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
