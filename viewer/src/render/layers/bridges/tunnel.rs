//! The tunnels we drive through: a lining of panels and a vault with lamps,
//! seen from the inside only. From the chase camera, which fits below the
//! vault, it hides the town above. From higher up one looks in through it.
//!
//! The map has to call the road a tunnel, and the route has to follow it
//! more closely than any other road. Its section and lamps are illustrative.
use super::lines::{self, Line, Street};
use super::mesh::{Builder, Finish};
use super::{apart, bounds, foot, length, Flow, Kind, Sample, Source, Station, ALONGSIDE, LIMIT, REACH};
use crate::render::layers::street_map::network::half as half_width;
use crate::scenery::details::Class;
use glam::{Vec2, Vec3};

/// Anything shorter is an underpass: the deck above it is drawn. Metres.
pub const LONG: f32 = 60.;
/// From the edge of the road to the panels, metres.
const VERGE: f32 = 1.2;
/// Height of the panels and of the crown, metres: above the chase camera, up to
/// 6.5 m (camera.rs `live_follow`).
const PANEL: f32 = 3.6;
const CROWN: f32 = 8.6;
/// The daylight goes over this stretch, metres before and past the portal.
const PORTAL: [f32; 2] = [4., 16.];
/// Metres between cross-sections, and between lamps.
const STEP: f32 = 8.;
/// Its slot in bridges.wgsl, after those of the galleries.
const SLOT: u32 = 3 * LIMIT as u32 + 2;

pub struct Tunnel {
    pub half: f32,
    stations: Vec<Station>,
    pub line: Vec<Vec2>,
    /// Ends out of sight, not where the tunnel ends.
    cut: [bool; 2],
}

/// Every tunnel on the map, and the underpasses too short for one.
pub fn find(sources: &[Source]) -> (Vec<Tunnel>, Vec<Street>) {
    let mut pieces = vec![];
    for s in sources {
        let area = [s.bounds[0].max(-REACH - s.offset), s.bounds[1].min(REACH - s.offset)];
        if area[0].cmpge(area[1]).any() { continue; }
        for r in s.roads.iter().filter(|r| r.tunnel && r.class > Class::Service) {
            let line: Vec<Vec2> = r.line.iter().map(|&p| p.into()).collect();
            for (points, cut) in lines::clip(&line, area).into_iter().filter(|(p, _)| length(p) > 0.5) {
                let points = points.into_iter().map(|p| p + s.offset).collect();
                pieces.push(Line { points, half: half_width(r), layer: 0, kind: Kind::Road, cut, flow: Flow::of(r.oneway) });
            }
        }
    }
    if pieces.is_empty() { return Default::default(); }
    let (long, short): (Vec<_>, Vec<_>) = lines::chains(pieces).into_iter().partition(|t| length(&t.points) >= LONG);
    let tubes = long.into_iter().map(|t| {
        let line = steady(even(&lines::smooth(&t.points)));
        Tunnel { half: t.half, stations: lines::stations(&line, t.half + VERGE, 0.), line, cut: t.cut }
    }).collect();
    (tubes, short.into_iter().map(|l| Street { bounds: bounds(&l.points), points: l.points, half: l.half, flow: l.flow }).collect())
}

/// Which of `tubes` the route runs through. `streets` are on the ground.
pub fn ours(tubes: &[Tunnel], streets: &[Street], route: &[Sample]) -> Vec<usize> {
    (0..tubes.len()).filter(|&k| {
        let tube = &tubes[k];
        if !lines::driven(&tube.line, tube.half, route) { return false; }
        // A street can run right above it, and a second tube beside it.
        let others: Vec<_> = tubes.iter().enumerate().filter(|(i, _)| *i != k).map(|(_, t)| (bounds(&t.line), &t.line))
            .chain(streets.iter().map(|s| (s.bounds, &s.points))).collect();
        let (mut on, mut lost) = (0, 0);
        for s in route {
            let along = |line: &[Vec2]| foot(s.at, line).filter(|f| f.2.perp_dot(s.heading).abs() < ALONGSIDE).map(|f| f.0);
            let Some(off) = along(&tube.line).filter(|d| *d < tube.half + 4.) else { continue };
            on += 1;
            lost += usize::from(others.iter().any(|(area, line)| !apart(*area, [s.at; 2], off) && along(line).is_some_and(|d| d < off)));
        }
        lost * 3 < on
    }).collect()
}

/// Without the kinks of a map drawn by hand: a wall beside us shows each. A
/// bend of 200 m moves by 0.25 m.
fn steady(mut line: Vec<Vec2>) -> Vec<Vec2> {
    for _ in 0..3 {
        let old = line.clone();
        for (p, w) in line[1..].iter_mut().zip(old.windows(3)) { *p = w[1] * 0.5 + (w[0] + w[2]) * 0.25; }
    }
    line
}

/// Points about [`STEP`] metres apart along a line.
fn even(line: &[Vec2]) -> Vec<Vec2> {
    let n = (length(line) / STEP).round().max(1.);
    let step = length(line) / n;
    let (mut out, mut left) = (vec![line[0]], step);
    for w in line.windows(2) {
        let long = w[0].distance(w[1]);
        while left < long && out.len() < n as usize {
            out.push(w[0].lerp(w[1], left / long));
            left += step;
        }
        left -= long;
    }
    out.push(line[line.len() - 1]);
    out
}

impl Tunnel {
    /// Half the way between its panels.
    pub fn room(&self) -> f32 {
        self.half + VERGE
    }

    /// How far inside a place is, 0 to 1.
    pub fn depth(&self, at: Vec2) -> f32 {
        let Some((off, _, _, along)) = foot(at, &self.line) else { return 0. };
        if off > self.stations[0].half[0] + 2. { return 0. }
        let ends = [along, length(&self.line) - along];
        (0..2).filter(|&e| !self.cut[e]).fold(1., |k: f32, e| {
            // Before the portal the nearest place on the line is its end.
            let past = if ends[e] < 0.01 { -off } else { ends[e] };
            let t = ((past + PORTAL[0]) / (PORTAL[0] + PORTAL[1])).clamp(0., 1.);
            k.min(t * t * (3. - 2. * t))
        })
    }

    /// Half the section from the foot of the panels to the crown: metres from
    /// the middle and up.
    fn section(half: f32) -> [[f32; 2]; 5] {
        [[half, -0.3], [half, PANEL], [half - 0.4, 6.4], [half * 0.55, 8.], [0., CROWN]]
    }

    pub fn mesh(&self, b: &mut Builder) {
        b.slot = SLOT;
        for (i, w) in self.stations.windows(2).enumerate() {
            for (k, sign) in [-1., 1.].into_iter().enumerate() {
                let place = |s: &Station, [x, z]: [f32; 2]| (s.at + s.side * sign * x).extend(z);
                let [near, far] = [0, 1].map(|e| Self::section(w[e].half[k]));
                for (p, q) in (0..4).map(|n| (n, n + 1)) {
                    let ring = [(&w[0], near[p]), (&w[1], far[p]), (&w[1], far[q]), (&w[0], near[q])];
                    let corners = ring.map(|(s, at)| (place(s, at), [s.along, at[1]], [super::mesh::OPEN, 0.]));
                    inwards(b, corners, w[0].at, Finish::Lining);
                }
                // A lamp over either half of the road, in every other bay.
                if i % 2 == 0 {
                    let along = (w[1].at - w[0].at).normalize_or_zero();
                    let middle = w[0].at + w[0].side * sign * w[0].half[k] * 0.55;
                    let corner = |a: f32, x: f32| ((middle + along * a + w[0].side * x).extend(7.85), [0.; 2], [super::mesh::OPEN, 0.]);
                    inwards(b, [corner(0., -0.16), corner(1.8, -0.16), corner(1.8, 0.16), corner(0., 0.16)], w[0].at, Finish::Lamp);
                }
            }
        }
    }
}

/// A face seen from the middle of the road.
fn inwards(b: &mut Builder, [p, q, r, s]: [(Vec3, [f32; 2], [f32; 2]); 4], middle: Vec2, finish: Finish) {
    let normal = (r.0 - p.0).cross(s.0 - q.0);
    let seen = normal.dot(middle.extend(1.5) - p.0) > 0.;
    b.face(if seen { [p, q, r, s] } else { [p, s, r, q] }, finish, None);
}

#[cfg(test)]
mod tests {
    use super::super::mesh::Mesh;
    use super::super::tests::{drive, road, BOX, NORTH};
    use super::*;
    use crate::scenery::{details::Road, mvt::ground::Areas};

    fn found(roads: &[Road], route: &[Sample]) -> Vec<Tunnel> {
        let land = Areas::default();
        let source = Source { offset: Vec2::ZERO, bounds: BOX, ways: &[], roads, land: &land };
        let (_, streets, _) = lines::gather(std::slice::from_ref(&source));
        let (mut all, _) = find(&[source]);
        let ours = ours(&all, &streets, route);
        ours.into_iter().rev().map(|k| all.swap_remove(k)).collect()
    }

    fn tube(line: &[[f32; 2]]) -> Road {
        Road { structure: true, tunnel: true, ..road(line) }
    }

    #[test]
    fn only_a_mapped_tunnel_on_our_route_is_drawn() {
        let route = drive(&NORTH);
        // In two pieces, on the way north.
        let ours = [tube(&[[1., -80.], [1., 10.]]), tube(&[[1., 10.], [1., 90.]])];
        let all = found(&ours, &route);
        assert_eq!(all.len(), 1);
        assert!((length(&all[0].line) - 170.).abs() < 0.1);
        // Dark well inside, in daylight before and behind it.
        let depth = |y: f32| all[0].depth(Vec2::new(0., y));
        assert!(depth(-90.) == 0. && depth(-60.) == 1. && depth(70.) == 1. && depth(100.) == 0.);
        assert!((-90..-60).all(|y| (depth(y as f32 + 1.) - depth(y as f32)).abs() < 0.12));
        // A bridge or a street is none, nor what crosses our road, a short
        // underpass, or the tunnel below the street we are on.
        assert!(found(&[Road { structure: true, ..road(&NORTH) }], &route).is_empty());
        assert!(found(&[tube(&[[-90., 0.], [90., 0.]])], &route).is_empty());
        assert!(found(&[tube(&[[1., -20.], [1., 20.]])], &route).is_empty());
        assert!(found(&[ours[0].clone(), ours[1].clone(), road(&NORTH)], &route).is_empty());
        // Of two tubes only the one we are in.
        assert_eq!(found(&[ours[0].clone(), tube(&[[6., -80.], [6., 90.]])], &route).len(), 1);
    }

    #[test]
    fn it_is_seen_from_the_inside_and_leaves_room_for_the_camera() {
        let all = found(&[tube(&[[0., -80.], [0., 90.]])], &drive(&NORTH));
        let mut mesh = Mesh::default();
        all[0].mesh(&mut Builder { out: &mut mesh, slot: 0 });
        assert!(!mesh.indices.is_empty());
        for t in mesh.indices.chunks(3) {
            let [a, b, c] = [0, 1, 2].map(|k| Vec3::from(mesh.vertices[t[k] as usize].position));
            let normal = (b - a).cross(c - a);
            for eye in [4.7, 6.6] { assert!(normal.dot(Vec3::new(0., a.y, eye) - a) > 0., "{a} {b} {c}"); }
        }
    }
}
