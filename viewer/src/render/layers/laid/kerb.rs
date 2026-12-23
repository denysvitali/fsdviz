//! Where the laid road ends to either side: widths along the path instead of
//! an area, so that the kerb runs along the street by construction. The
//! lanes, lines and rows of vehicles beside the path widen it. Side streets
//! are the map's.
use super::{all_poses, to_plane, to_scene, Laid, Place, Span, Track, BAND, DRIVEN_HALF_WIDTH};
use crate::analysis::lane_fit::Curve;
use crate::analysis::lane_history::Fitted;
use crate::analysis::manoeuvre::manoeuvring;
use crate::analysis::pose::{drive_poses, with_poses, PoseSample};
use crate::analysis::route::{Pose, Timed};
use crate::analysis::terrain::{COL, HEIGHT, ROW, SCALE, WIDTH};
use crate::log::model::Log;
use crate::render::layers::lane_road::{span, vehicle};

/// Metres between widths, and widths in a band.
pub const GRID: f64 = 2.0;
const CELLS: usize = (BAND / GRID) as usize;
/// Left and right of the path.
pub type Widths = [[f64; 2]; CELLS];

pub const NARROW: Widths = [[DRIVEN_HALF_WIDTH; 2]; CELLS];

/// No road reaches further than this to one side of the car.
const WIDEST: f64 = 16.0;
/// A vehicle this close to the lanes stands on the same road.
const BESIDE: f64 = 2.5;
/// A line this far out has one lane before it.
const LANE: f64 = 4.2;
/// Road past the middle of a line.
const INK: f64 = 0.5;
/// Where the car cannot drive in channel 107.
const OFF: u8 = 120;
/// Vehicles are looked at from this far before a band until it is judged,
/// every few metres driven.
const WATCHED: f64 = 40.0;
const LOOK: f64 = 2.0;
/// Cells to either side: a gap up to 28 m in a row of vehicles is road, and
/// what is wider for less than 24 m, like one parked car, is not.
const GAP: usize = 7;
const LONE: usize = 6;
/// Kerbs swing out over tens of metres.
const EASE: usize = 5;

/// Ground to one side taken by a line or a vehicle: near and far edge.
type Taken = [[Vec<[f64; 2]>; 2]; CELLS];

pub(super) fn cell(index: i64, at: f64) -> Option<usize> {
    let i = ((at - index as f64 * BAND) / GRID).floor();
    (0.0..CELLS as f64).contains(&i).then_some(i as usize)
}

/// A local footprint in pose coordinates. It provides
/// ground under one car without widening the street along its whole row.
pub(super) struct Bay {
    pub ends: [[f64; 2]; 2],
    pub half: f64,
}

impl Laid {
    /// Widths of band `index` before they meet their neighbours'. `fit` holds
    /// its lines and the frame they are in.
    pub(super) fn widths(&self, log: &Log, stretch: Span, index: i64, middle: &PoseSample, track: &Track, (fit, origin): (&Fitted, &PoseSample)) -> (Widths, Vec<Bay>) {
        let mut widths = NARROW;
        // Lanes swing with a car that turns on the spot. Its path is enough.
        if manoeuvring(log, middle.time) > 0.5 {
            return (widths, vec![]);
        }
        let mut rails = [[f64::INFINITY; 2]; CELLS];
        if let Some(section) = &self.section {
            for (i, s) in section.samples.iter().enumerate() {
                let Some(c) = cell(index, s.pose.meters + 0.5 * GRID) else { continue };
                if let Some([left, right]) = span(section, i, None) {
                    widths[c] = [-left, right].map(|w| w.clamp(DRIVEN_HALF_WIDTH, WIDEST));
                }
                rails[c] = s.rail.map(|r| r.map_or(f64::INFINITY, |r| r[0].abs()));
            }
        }
        let mut taken = Taken::default();
        for n in fit.curves.iter().flatten().filter(|n| n.alpha > 0.4) {
            let p = track.locate(to_plane(origin, n.p));
            if let Some(c) = cell(index, p.at) {
                taken[c][usize::from(p.right)].push([p.off - LANE + BESIDE, p.off + INK]);
            }
        }
        let bays = self.vehicles(log, stretch, index, middle, track, &mut taken);
        for ((width, rail), taken) in widths.iter_mut().zip(rails).zip(&mut taken) {
            for side in 0..2 {
                // From the lanes outwards, as long as each stands beside the last.
                taken[side].sort_unstable_by(|a, b| a[0].total_cmp(&b[0]));
                for &[near, far] in &taken[side] {
                    if near < width[side] + BESIDE && far < WIDEST.min(rail[side]) {
                        width[side] = width[side].max(far);
                    }
                }
            }
        }
        (widths, bays)
    }

    fn vehicles(&self, log: &Log, stretch: Span, index: i64, middle: &PoseSample, track: &Track, taken: &mut Taken) -> Vec<Bay> {
        let mut bays = Vec::<Bay>::new();
        all_poses!(log, route => {
            let run = &route[stretch.first..=stretch.last];
            let mut next = middle.meters - WATCHED;
            let from = run.partition_point(|p| p.meters() < next);
            for p in run[from..].iter().take_while(|p| p.meters() <= middle.meters + super::HINDSIGHT) {
                if p.meters() < next { continue; }
                next = p.meters() + LOOK;
                let Some(packet) = log.tracks.index_at(p.time()).filter(|&i| p.time() - log.tracks.time(i) < 0.2) else { continue };
                let (sin, cos) = p.heading().sin_cos();
                for t in log.tracks.items(packet).iter().take(128).filter(|t| vehicle(t) && t.width > 1.2 && (-20.0..=WATCHED as f32 + 10.0).contains(&t.x)) {
                    let (f, l) = (f64::from(t.x), f64::from(t.y));
                    // Cheap: most vehicles are nowhere near this band.
                    if (p.meters() + f - middle.meters).abs() > BAND + 15.0 { continue; }
                    let centre = [p.east() + f * cos - l * sin, p.north() + f * sin + l * cos];
                    let Place { off, at, right, along } = track.locate(centre);
                    let (ys, yc) = (p.heading() - f64::from(t.yaw)).sin_cos();
                    let (half, long) = (0.5 * f64::from(t.width), 0.5 * f64::from(t.length));
                    // Cross traffic alone cannot establish a side street.
                    if (yc * along[0] + ys * along[1]).abs() < 0.95 * along[0].hypot(along[1]) { continue; }
                    // Two observations in the same place. Keep the actual
                    // footprint even when the driven path stops short of it.
                    if cell(index, at).is_some() && off > DRIVEN_HALF_WIDTH && off - half < 6. && half < 1.6 && (1.4..=9.).contains(&long) {
                        let ends = [-long, long].map(|d| [centre[0] + yc * d, centre[1] + ys * d]);
                        let near = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]) < 0.6;
                        if let Some(b) = bays.iter_mut().find(|b| near(b.ends[0], ends[0]) && near(b.ends[1], ends[1])) {
                            b.half = half.max(b.half);
                        } else {
                            bays.push(Bay { ends, half: 0. });
                        }
                    }
                    for (c, taken) in taken.iter_mut().enumerate() {
                        let centre = index as f64 * BAND + (c as f64 + 0.5) * GRID;
                        if (centre - at).abs() <= long + 0.5 * GRID {
                            taken[usize::from(right)].push([off - half, off + half + 0.65]);
                        }
                    }
                }
            }
        });
        bays.retain(|b| b.half > 0.);
        bays
    }
}

impl super::Band {
    /// Widens the road to the lines along it that `area`, where the car could
    /// drive, runs up to without a break. A bus bay or a turning lane is
    /// that wide for a few metres only, and maps rarely know them.
    pub(super) fn reach(&self, curves: &[Curve], area: &[u8], width: &mut Widths) {
        let drivable = |[x, z]: [f64; 2]| {
            let (u, v) = ((COL + x * SCALE).round(), (ROW + z * SCALE).round());
            (0.0..WIDTH as f64).contains(&u) && (0.0..HEIGHT as f64).contains(&v) && area[v as usize * WIDTH + u as usize] < OFF
        };
        for n in curves.iter().flatten().filter(|n| n.alpha > 0.4) {
            let p = to_plane(&self.origin, n.p);
            let Place { off, at, right, along } = self.track.locate(p);
            let Some(c) = cell(self.index, at) else { continue };
            let known = &mut width[c][usize::from(right)];
            if off + INK < *known || off + INK > WIDEST { continue; }
            // From the path straight out to the line.
            let long = along[0].hypot(along[1]).max(1e-9);
            let out = [along[1] / long, -along[0] / long].map(|v| if right { v } else { -v });
            let foot = [p[0] - out[0] * off, p[1] - out[1] * off];
            let step = to_scene(&self.origin, [foot[0] + out[0], foot[1] + out[1]]);
            let from = to_scene(&self.origin, foot);
            let out = [step[0] - from[0], step[1] - from[1]];
            // A line across the path belongs to another street.
            if (n.dir[0] * out[0] + n.dir[1] * out[1]).abs() > 0.4 { continue; }
            if (1..=(off / 0.7) as i32).all(|i| drivable([0, 1].map(|k| from[k] + out[k] * 0.7 * f64::from(i)))) {
                *known = off + INK;
            }
        }
    }
}

/// The widest or narrowest value within `reach`.
fn rank(v: &[f64], reach: usize, pick: fn(f64, f64) -> f64) -> Vec<f64> {
    (0..v.len()).map(|i| v[i.saturating_sub(reach)..(i + reach + 1).min(v.len())].iter().copied().fold(v[i], pick)).collect()
}

/// A kerb along one side: gaps in a row filled, single bulges cut, and bends
/// eased.
/// `least` is known to be road, however short.
pub fn eased(raw: &[f64], least: &[f64]) -> Vec<f64> {
    let filled = |v| rank(&rank(v, GAP, f64::max), GAP, f64::min);
    // Wider by the reach of the easing, which would cut into the ends.
    let wide = rank(&rank(&filled(raw), LONE, f64::min), LONE + EASE, f64::max);
    let mut out: Vec<_> = rank(&filled(least), 2 * EASE, f64::max).iter().zip(wide).map(|(a, b)| a.max(b)).collect();
    for _ in 0..2 {
        out = (0..out.len()).map(|i| {
            let near = &out[i.saturating_sub(EASE)..(i + EASE + 1).min(out.len())];
            near.iter().sum::<f64>() / near.len() as f64
        }).collect();
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_row_of_vehicles_is_a_lane_and_one_alone_is_not() {
        let mut raw = vec![2.25; 80];
        raw[8..11].fill(6.0);
        for car in [40, 48, 55, 61] {
            raw[car..car + 3].fill(5.5);
        }
        let kerb = eased(&raw, &[2.25; 80]);
        assert!(kerb[..20].iter().all(|w| *w < 2.3), "{kerb:?}");
        assert!(kerb[40..64].iter().all(|w| (w - 5.5).abs() < 0.5), "{kerb:?}");
        assert!(kerb.windows(2).all(|w| (w[1] - w[0]).abs() < 0.4), "{kerb:?}");
        // The same bulge is road where the car saw the line around it.
        let mut least = vec![2.25; 80];
        least[8..11].fill(6.0);
        assert!(eased(&raw, &least)[8..11].iter().all(|w| (5.5..6.5).contains(w)));
    }
}
