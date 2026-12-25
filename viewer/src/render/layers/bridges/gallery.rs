//! Galleries: a light roof on posts over a road, against noise or snow. The
//! map only says that a road is covered. Mostly that is a passage through a
//! building or the shade of a viaduct, which are drawn anyway, or a street on
//! a lower level. What is left over a long stretch is a gallery.
use super::lines::{self, Line};
use super::mesh::{Builder, Finish, OPEN};
use super::{apart, bounds, foot, length, Deck, Flow, Kind, Station, ALONGSIDE, LIMIT, REACH};
use crate::render::layers::street_map::network::half as half_width;
use crate::scenery::details::{Class, Road};
use glam::{Vec2, Vec3};

/// Shorter cover in the open is a footbridge, or a slip of the mapper. Metres.
const LONG: f32 = 100.;
/// From the edge of the road to the posts, metres.
const VERGE: f32 = 0.9;
/// Height of the roof on the side of another road and on the other, metres.
const EAVES: [f32; 2] = [6.4, 5.3];
/// Another through road this near leaves its side open, metres past the
/// posts. Behind a lane there are houses to keep quiet.
const BESIDE: f32 = 14.;
/// Metres between frames.
const BAY: f32 = 5.;
/// Its part of the slots in bridges.wgsl: the frame, then the shade below.
const SLOT: u32 = 3 * LIMIT as u32;

pub struct Gallery {
    /// One per frame. `top` is the middle of the roof.
    stations: Vec<Station>,
    /// Which sides, left and right, stand open.
    open: [bool; 2],
    /// Whether the first frame has a post on the open side: every other one.
    post: bool,
}

/// The galleries over `roads`, about the anchor. `drawn`: whether something
/// else already covers a place.
pub fn find<'a>(roads: impl Iterator<Item = (Vec2, &'a Road)> + Clone, drawn: impl Fn(Vec2) -> bool) -> Vec<Gallery> {
    let roads = roads.filter(|(_, r)| r.class > Class::Service);
    let moved = |(offset, r): (Vec2, &Road)| -> Vec<Vec2> { r.line.iter().map(|&p| Vec2::from(p) + offset).collect() };
    let pieces = roads.clone().filter(|(_, r)| r.covered).map(|road| {
        Line { points: bays(&moved(road)), half: half_width(road.1), layer: 0, kind: Kind::Road, cut: [false; 2], flow: Flow::Both }
    }).collect();
    let mut out = vec![];
    for chain in lines::chains(pieces) {
        let mut next = 0;
        for run in chain.points.chunk_by(|a, b| drawn(*a) == drawn(*b)) {
            let start = next;
            next += run.len();
            if drawn(run[0]) || length(run) < LONG { continue; }
            let stations = lines::stations(run, chain.half + VERGE, (EAVES[0] + EAVES[1]) * 0.5);
            let area = bounds(run);
            let near: Vec<_> = roads.clone().filter(|(_, r)| r.class >= Class::Tertiary).map(moved).filter(|l| !apart(bounds(l), area, BESIDE + chain.half)).collect();
            let open = [-1., 1.].map(|side| beside(&stations, side, &near));
            let mut from = start;
            for seen in stations.chunk_by(|a, b| within(a) == within(b)) {
                if within(&seen[0]) && seen.len() > 1 { out.push(Gallery { stations: seen.to_vec(), open, post: from % 2 == 0 }); }
                from += seen.len();
            }
        }
    }
    out
}

fn within(s: &Station) -> bool {
    s.at.abs().max_element() < REACH
}

/// The frames over one piece of the map. They count from its own ends, so
/// they stay where they are whatever else is loaded or in reach.
fn bays(line: &[Vec2]) -> Vec<Vec2> {
    let line = lines::smooth(line);
    // An even number, for the posts.
    let n = (length(&line) / BAY * 0.5).round().max(1.) * 2.;
    let step = length(&line) / n;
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

/// Whether one of `roads` runs along most of this side.
fn beside(stations: &[Station], side: f32, roads: &[Vec<Vec2>]) -> bool {
    let tried = stations.iter().step_by(4);
    let near = tried.clone().filter(|s| {
        let edge = s.at + s.side * side * s.half[0];
        roads.iter().filter_map(|r| foot(edge, r)).any(|(d, q, dir, _)| {
            d < BESIDE && (q - s.at).dot(s.side) * side > s.half[0] && dir.dot(s.side).abs() < ALONGSIDE
        })
    });
    near.count() * 2 > tried.count()
}

/// Every place under a deck.
pub fn below(decks: &[Deck]) -> impl Fn(Vec2) -> bool + '_ {
    let lines: Vec<_> = decks.iter().map(|d| { let l = d.line(); (bounds(&l), l, d.half + 1.) }).collect();
    move |p| lines.iter().any(|(area, l, half)| !apart(*area, [p, p], *half) && foot(p, l).is_some_and(|f| f.0 < *half))
}

impl Gallery {
    /// Where the roof ends on one side.
    fn eaves(&self, s: &Station, side: usize) -> Vec3 {
        let height = if self.open[0] == self.open[1] { (EAVES[0] + EAVES[1]) * 0.5 } else { EAVES[usize::from(!self.open[side])] };
        (s.at + s.side * if side == 0 { -s.half[0] } else { s.half[1] }).extend(height)
    }

    /// The soft shade on the ground and the panes, blended.
    pub fn film(&self, b: &mut Builder) {
        for w in self.stations.windows(2) {
            b.slot = SLOT + 1;
            super::mesh::shade(b, [&w[0], &w[1]]);
            b.slot = SLOT;
            let [p, q, r, s] = [self.eaves(&w[0], 0), self.eaves(&w[0], 1), self.eaves(&w[1], 1), self.eaves(&w[1], 0)];
            for ring in [[p, q, r, s], [p, s, r, q]] { b.face(ring.map(|v| (v, [0.; 2], [w[0].half[0], w[0].top])), Finish::Glass, None); }
        }
    }

    pub fn frame(&self, b: &mut Builder) {
        const PURLINS: usize = 4;
        b.slot = SLOT;
        for (i, s) in self.stations.iter().enumerate() {
            let [l, r] = [0, 1].map(|k| self.eaves(s, k));
            b.beam(l, r, [0.16, 0.28], Finish::Roof);
            for (k, head) in [l, r].into_iter().enumerate() {
                if self.open[k] && self.post == (i % 2 == 1) { continue; }
                b.beam(head.with_z(-0.3), head, if self.open[k] { [0.34, 0.34] } else { [0.18, 0.18] }, Finish::Steel);
            }
        }
        for w in self.stations.windows(2) {
            let ([a, b0], [c, d]) = ([0, 1].map(|k| self.eaves(&w[0], k)), [0, 1].map(|k| self.eaves(&w[1], k)));
            for k in 0..=PURLINS {
                let t = k as f32 / PURLINS as f32;
                b.beam(a.lerp(b0, t), c.lerp(d, t), [0.09, 0.12], if k % PURLINS == 0 { Finish::Steel } else { Finish::Roof });
            }
            // Slats keep the noise in, from above a car to the eaves.
            for (_, (from, to)) in self.open.iter().zip([(a, c), (b0, d)]).filter(|(open, _)| !**open) {
                for up in 0..5 {
                    let z = 1.2 + 0.78 * up as f32;
                    let ring = [from.with_z(z), to.with_z(z), to.with_z(z + 0.4), from.with_z(z + 0.4)];
                    let [p, q, r, s] = ring.map(|v| (v, [0.; 2], [OPEN, v.z]));
                    for face in [[p, q, r, s], [p, s, r, q]] { b.face(face, Finish::Steel, None); }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::mesh::Mesh;
    use super::*;

    fn road(line: &[[f32; 2]], covered: bool) -> Road {
        Road { line: line.to_vec(), class: Class::Primary, width: 8., oneway: false, link: false, structure: false, roundabout: false, unpaved: false, covered, tunnel: false }
    }

    fn over(roads: &[Road], drawn: impl Fn(Vec2) -> bool) -> Vec<Gallery> {
        find(roads.iter().map(|r| (Vec2::ZERO, r)), drawn)
    }

    fn ends(g: &Gallery) -> [f32; 2] {
        let y = |s: &Station| s.at.y;
        let (a, b) = (y(&g.stations[0]), y(&g.stations[g.stations.len() - 1]));
        [a.min(b), a.max(b)]
    }

    #[test]
    fn only_long_cover_in_the_open_is_a_gallery() {
        // Mapped in two pieces, with another road on its left.
        let roads = [road(&[[0., -100.], [0., 0.]], true), road(&[[0., 0.], [0., 90.]], true), road(&[[0., 90.], [0., 300.]], false), road(&[[-14., -150.], [-14., 200.]], false)];
        let open = over(&roads, |_| false);
        assert_eq!(open.len(), 1);
        assert_eq!(ends(&open[0]), [-100., 90.]);
        let left = usize::from(open[0].stations[0].side.x > 0.);
        assert!(open[0].open[1 - left] && !open[0].open[left]);
        // A building over the middle of it, then over all but a corner.
        assert!(over(&roads, |p| p.y.abs() < 30.).is_empty());
        assert_eq!(over(&roads, |p| p.y < -20.).iter().map(|g| ends(g)[0].round()).collect::<Vec<_>>(), [-20.]);
        // A footbridge, and a path under an arcade.
        assert!(over(&[road(&[[0., 0.], [0., 60.]], true)], |_| false).is_empty());
        assert!(over(&[Road { class: Class::Footway, ..road(&NORTH, true) }], |_| false).is_empty());
    }

    const NORTH: [[f32; 2]; 2] = [[0., -200.], [0., 200.]];

    #[test]
    fn its_frames_stay_where_they_are_as_the_car_moves() {
        let long = road(&[[0., -900.], [3., 100.], [0., 901.]], true);
        let at = |car: f32| -> Vec<f32> {
            find([(Vec2::new(0., -car), &long)].into_iter(), |_| false)[0].stations.iter().map(|s| s.at.y + car).collect()
        };
        let (a, b) = (at(0.), at(217.));
        let shared: Vec<_> = a.iter().filter(|y| b.iter().any(|z| (*y - z).abs() < 0.01)).collect();
        assert!(a.len() > 100 && shared.len() * 6 > 2 * 340 - 217 - 20, "{} {}", a.len(), shared.len());
    }

    #[test]
    fn its_roof_clears_a_truck_and_its_mesh_the_budget() {
        let mut out = Mesh::default();
        for g in over(&[road(&[[0., -900.], [0., 900.]], true)], |_| false) {
            g.film(&mut Builder { out: &mut out, slot: 0 });
            g.frame(&mut Builder { out: &mut out, slot: 0 });
        }
        let inside = |v: &&super::super::mesh::Vertex| v.position[0].abs() < 4.;
        assert!(out.vertices.iter().filter(inside).all(|v| v.position[2] > 4.5 || v.position[2] < 0.1));
        assert!((2_000..32_000).contains(&out.vertices.len()), "{}", out.vertices.len());
    }
}
