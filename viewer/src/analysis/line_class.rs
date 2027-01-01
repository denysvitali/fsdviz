//! What a traced line looked like while it was ahead of the car. A single
//! packet can flip a whole line from dashed to solid. Behind the car lines
//! lose their dashes and drift by over a metre. The packets that saw a
//! stretch ahead decide by majority, and give its place.
//! [`ShortDashes`] finds the cycle lanes.
use super::markings::{line_style, Cells, Line};
use super::pose::Relative;
use crate::log::model::BevPoints;

/// Packets this old still have a say, seconds.
pub const SPAN: f64 = 8.;
/// Lines beyond this are too vague to vote, metres.
const RANGE: f64 = 45.;
/// Votes it takes to overrule the packet itself.
const QUORUM: u32 = 3;
/// The same line in two packets is this close, metres.
const SAME: f64 = 0.5;
/// How far a line behind the car can have drifted. Lanes are wider.
const DRIFT: f64 = 1.5;

struct Stretch {
    x: f64,
    z: f64,
    dir: [f64; 2],
    /// The packet that voted here last.
    packet: u32,
    dashed: u32,
    solid: u32,
    /// Dash, gap and width of the dashed votes.
    style: [f64; 3],
}

#[derive(Default)]
pub struct Votes {
    cells: Cells<Vec<Stretch>>,
}

fn cell(x: f64, z: f64) -> [i64; 2] {
    [x.floor() as i64, z.floor() as i64]
}

fn key([x, z]: [i64; 2]) -> i64 {
    x * 4096 + z
}

fn middle(l: &Line) -> [f64; 2] {
    [l.x + l.dx * l.length * 0.5, l.z + l.dz * l.length * 0.5]
}

impl Votes {
    /// The stretch of the same line around a point.
    fn at(&self, [x, z]: [f64; 2], [dx, dz]: [f64; 2], reach: f64) -> Option<[i64; 3]> {
        let ([i, j], n) = (cell(x, z), reach.ceil() as i64);
        let mut best = (reach, None);
        for u in i - n..=i + n {
            for v in j - n..=j + n {
                for (n, s) in self.cells.get(&key([u, v])).into_iter().flatten().enumerate() {
                    let (ex, ez) = (x - s.x, z - s.z);
                    let along = ex * s.dir[0] + ez * s.dir[1];
                    let off = (ex * s.dir[1] - ez * s.dir[0]).abs();
                    if (dx * s.dir[0] + dz * s.dir[1]).abs() > 0.9 && along.abs() < 0.8 && off < best.0 {
                        best = (off, Some([u, v, n as i64]));
                    }
                }
            }
        }
        best.1
    }

    /// `lines` of an earlier packet, and its place in the frame that asks.
    pub fn add(&mut self, packet: u32, lines: &[Line], to: Relative) {
        for l in lines {
            let [x, z] = middle(l);
            if z > 0. || x.hypot(z) > RANGE { continue; }
            let p = [x * to.c + z * to.s + to.dx, z * to.c - x * to.s + to.dz];
            let dir = [l.dx * to.c + l.dz * to.s, l.dz * to.c - l.dx * to.s];
            let stretch = match self.at(p, dir, SAME) {
                Some([u, v, n]) => &mut self.cells.get_mut(&key([u, v])).expect("just found")[n as usize],
                None => {
                    let list = self.cells.entry(key(cell(p[0], p[1]))).or_default();
                    list.push(Stretch { x: p[0], z: p[1], dir, packet: u32::MAX, dashed: 0, solid: 0, style: [0.; 3] });
                    list.last_mut().expect("just added")
                }
            };
            // Short segments of one packet share a stretch, and a vote.
            if std::mem::replace(&mut stretch.packet, packet) == packet { continue; }
            if l.dash > 0. {
                stretch.dashed += 1;
                stretch.style = [l.dash, l.gap, l.width];
            } else {
                stretch.solid += 1;
            }
        }
    }

    /// Give each line the class that most packets agree on.
    pub fn settle(&self, lines: &mut [Line]) {
        for l in lines {
            let (p, dir) = (middle(l), [l.dx, l.dz]);
            let near = self.at(p, dir, SAME);
            let Some([u, v, n]) = near.or_else(|| self.at(p, dir, DRIFT).filter(|_| p[1] > 0.)) else { continue };
            let s = &self.cells[&key([u, v])][n as usize];
            if s.dashed.max(s.solid) < QUORUM { continue; }
            if near.is_none() {
                let off = (p[0] - s.x) * s.dir[1] - (p[1] - s.z) * s.dir[0];
                l.x -= off * s.dir[1];
                l.z += off * s.dir[0];
            }
            if l.dash == 0. && s.dashed > s.solid {
                [l.dash, l.gap, l.width] = s.style;
            } else if s.solid > s.dashed {
                (l.dash, l.gap) = (0., 0.);
            }
        }
    }
}

/// Which lines were traced in the short dashes of a cycle lane. APE knows
/// no cycle lanes: their broken yellow line reads as solid white, but on
/// and off as such dashes. Edge lines, parking bays and central reserves
/// can have as narrow a strip beside them, and never do.
pub struct ShortDashes {
    /// Points in short dashes and in any line, by their distance to the
    /// left.
    bins: [[u32; 2]; BINS],
}

const BINS: usize = 32;
/// Bins per metre.
const FINE: f64 = 4.;
/// Traced from the car up to so many centimetres ahead: past it lines lose
/// their dashes, and further on a bend moves them sideways.
const AHEAD: std::ops::Range<i16> = 0..2000;
/// A cycle lane runs beside the lane the car is in.
const BESIDE: f64 = 3.5;

impl ShortDashes {
    /// As seen in `packets`, best spread evenly over the road driven.
    pub fn new(points: &BevPoints, packets: impl Iterator<Item = usize>) -> Self {
        let mut bins = [[0; 2]; BINS];
        for g in packets.flat_map(|i| points.packets.items(i)) {
            let Some(style) = line_style(g.kind) else { continue };
            for p in points.points(g).iter().filter(|p| AHEAD.contains(&p.x)) {
                let bin = (f64::from(p.y) * 0.01 * FINE).floor() + 0.5 * BINS as f64;
                if !(0.0..BINS as f64).contains(&bin) { continue; }
                let [short, all] = &mut bins[bin as usize];
                *short += u32::from(style.dash == 1.5);
                *all += 1;
            }
        }
        Self { bins }
    }

    /// The share of a line `left` of the car that was.
    pub fn share(&self, left: f64) -> f64 {
        if !(-BESIDE..=BESIDE).contains(&left) { return 0.; }
        let middle = ((left * FINE).floor() + 0.5 * BINS as f64) as usize;
        // The bin at +3.5 m has only one neighbour to its right.
        let window = &self.bins[middle - 2..(middle + 3).min(BINS)];
        let [short, all] = window.iter().fold([0; 2], |a, b| [a[0] + b[0], a[1] + b[1]]);
        if short < 20 { 0. } else { f64::from(short) / f64::from(all) }
    }

    /// Whether it is short dashes, and not a few strays.
    pub fn at(&self, left: f64) -> bool {
        self.share(left) >= 0.2
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn short_dash_window_at_the_limits_of_the_histogram() {
        let dashes = ShortDashes { bins: [[20, 40]; BINS] };
        for left in [-BESIDE, BESIDE] {
            assert_eq!(dashes.share(left), 0.5);
            assert_eq!(dashes.share(left * 1.01), 0.);
        }
        assert!(!dashes.at(f64::NAN));
    }

    /// A line at `x` from `from` metres ahead to the far end, in short pieces.
    fn line(x: f64, ahead: std::ops::Range<i32>, dash: f64) -> Vec<Line> {
        ahead.map(|i| Line { x, z: -f64::from(i), dx: 0., dz: -1., length: 1., width: 0.13, dash, gap: dash * 2., yellow: false, weight: 1.0 }).collect()
    }

    /// Ten packets, one every 2 m, seen from 20 m along.
    fn votes(mut class: impl FnMut(i32) -> f64) -> Votes {
        let mut votes = Votes::default();
        for i in 0..10 {
            let moved = Relative { dz: 20. - 2. * f64::from(i), ..Relative::default() };
            votes.add(i as u32, &line(-1.8, -10..30, class(i)), moved);
        }
        votes
    }

    #[test]
    fn one_packet_cannot_turn_a_dashed_line_solid() {
        let votes = votes(|i| if i == 7 { 0. } else { 3. });
        let mut now = line(-1.8, -15..15, 0.);
        votes.settle(&mut now);
        // Also behind the car, where only earlier packets saw it ahead.
        assert!(now.iter().all(|l| l.dash == 3. && l.gap == 6.));
        let mut other = line(1.8, -15..15, 0.);
        votes.settle(&mut other);
        assert!(other.iter().all(|l| l.dash == 0.), "another line keeps its class");
    }

    #[test]
    fn views_from_behind_do_not_vote() {
        // Every packet calls the line solid once it is behind.
        let mut votes = Votes::default();
        for i in 0..10 {
            let moved = Relative { dz: 20. - 2. * f64::from(i), ..Relative::default() };
            let mut seen = line(-1.8, 1..30, 3.);
            seen.extend(line(-1.8, -20..0, 0.));
            votes.add(i as u32, &seen, moved);
        }
        let mut now = line(-1.8, -12..10, 0.);
        votes.settle(&mut now);
        assert!(now.iter().all(|l| l.dash == 3.));
    }

    #[test]
    fn a_line_that_drifts_behind_the_car_returns_to_its_place() {
        let votes = votes(|_| 3.);
        let mut now = line(-0.6, -12..12, 0.);
        votes.settle(&mut now);
        for l in &now {
            let behind = l.z >= 1.;
            assert_eq!(l.dash == 3., behind, "{l:?}");
            assert!((l.x - if behind { -1.8 } else { -0.6 }).abs() < 1e-9, "{l:?}");
        }
    }

    #[test]
    fn a_real_solid_line_stays_solid() {
        let votes = votes(|i| if i % 4 == 0 { 3. } else { 0. });
        let mut now = line(-1.8, -10..10, 3.);
        votes.settle(&mut now);
        assert!(now.iter().all(|l| l.dash == 0.));
    }
}
