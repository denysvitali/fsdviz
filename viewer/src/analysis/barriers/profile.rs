//! Compare road edges at the same place in the pose plane. Only raw
//! fits vote with the latest observation. A corrected edge is never
//! fed back as evidence, so a seek can reproduce the whole decision.
use super::evidence::{CELL, SIZE};
use super::outline::Lip;
use crate::analysis::geometry::smoothstep;
use glam::Vec2;
use std::collections::VecDeque;

/// Retain a second of fits at scan rate. A seek also needs both states
/// being drawn and the incoming scan during its layout lead time.
const HISTORY: usize = 5;
pub(super) const SCANS: usize = HISTORY + 3;
/// Don't borrow from across a break in the scans, or from the far side
/// of a narrow island. Metres, seconds.
const REACH: f32 = 1.5;
// A nearby low edge can guide the position of the curb. A face or a
// change of classification still needs a tight match.
const CLOSE: f32 = 0.65;
// Fits are a metre apart. Two metres can take several seconds at
// a junction. Memory separately resets on a break in the pose plane.
const AGE: f64 = 4.;
const BUCKET: f32 = 2.;
const SIDE: usize = (CELL * SIZE as f32 / BUCKET) as usize;

struct Profile {
    corner: [i32; 2],
    time: f64,
    rows: Vec<Vec<[Lip; 2]>>,
}

impl Profile {
    fn new(corner: [i32; 2], time: f64, lines: &[Vec<Lip>]) -> Self {
        let mut rows = vec![vec![]; SIDE * SIDE];
        for pair in lines.iter().flat_map(|l| l.windows(2)) {
            let (a, b) = (pair[0], pair[1]);
            if a.sure.min(b.sure) < 0.5 { continue; }
            let [x, y] = bucket(0.5 * (a.at + b.at));
            if x < SIDE && y < SIDE { rows[y * SIDE + x].push([a, b]); }
        }
        Self { corner, time, rows }
    }

    /// Intersect the normal of the new line with the old one. A new scan
    /// usually resamples the line at a different phase. The direction is
    /// significant because land always lies on the same side.
    fn sample(&self, corner: [i32; 2], at: Vec2, along: Vec2) -> Option<Lip> {
        self.intersection(corner, at, along, 0.8)
    }

    fn intersection(&self, corner: [i32; 2], at: Vec2, along: Vec2, alignment: f32) -> Option<Lip> {
        let shift = Vec2::from([0, 1].map(|i| (corner[i] - self.corner[i]) as f32 * CELL));
        let p = at + shift;
        let [x, y] = bucket(p);
        let mut best = (REACH * REACH, None);
        let around = |i: usize| i.saturating_sub(1)..i.saturating_add(2).min(SIDE);
        for row in around(y) {
            for col in around(x) {
                for &[a, b] in &self.rows[row * SIDE + col] {
                    let d = b.at - a.at;
                    let len = d.length_squared();
                    let span = d.dot(along);
                    if len < 1e-5 || span < alignment * len.sqrt() { continue; }
                    // Projecting onto each old segment leaves holes at
                    // bends: neither perpendicular foot lies on its segment.
                    let t = (p - a.at).dot(along) / span;
                    if !(0. ..=1.).contains(&t) { continue; }
                    let foot = a.at + d * t;
                    let off = foot.distance_squared(p);
                    if off < best.0 {
                        let mix = |a: f32, b: f32| a + t * (b - a);
                        best = (off, Some(Lip {
                            at: foot - shift,
                            height: mix(a.height, b.height), kerb: mix(a.kerb, b.kerb), tall: mix(a.tall, b.tall),
                            ..if t < 0.5 { a } else { b }
                        }));
                    }
                }
            }
        }
        best.1
    }
}

fn bucket(p: Vec2) -> [usize; 2] {
    (p / BUCKET + SIDE as f32 * 0.5).to_array().map(|v| v.floor() as usize)
}

#[derive(Default)]
pub(super) struct Recent(VecDeque<Profile>);

impl Recent {
    pub fn update(&mut self, corner: [i32; 2], time: f64, lines: &mut [Vec<Lip>]) {
        let latest = Profile::new(corner, time, lines);
        let n = self.0.len();
        if n >= 2 {
            let a = &self.0[n - 2];
            let b = &self.0[n - 1];
            if time - a.time <= AGE {
                let mut shifts = vec![];
                for line in lines.iter_mut().filter(|l| l.len() >= 3) {
                    shifts.clear();
                    shifts.resize(line.len(), Vec2::ZERO);
                    // Keep joints and the closing point of an island intact.
                    let mut start = line[0].at;
                    for i in 1..line.len() - 1 {
                        let mut p = line[i];
                        let along = (line[i + 1].at - start).normalize_or_zero();
                        start = p.at;
                        if p.sure < 0.5 { continue; }
                        let normal = along.perp();
                        let far = ((p.at.length() - 4.) / 4.).clamp(0., 1.);
                        let limit = 0.15 + 0.5 * far;
                        let Some(last) = b.sample(corner, p.at, along) else {
                            // A bend can rotate an unraised edge past the angle
                            // gate. Only resist motion toward the car, for one
                            // fit. Never borrow a face or a classification.
                            if p.height == 0. && p.at.dot(normal) > 0. {
                                if let Some(q) = b.intersection(corner, p.at, along, 0.65).filter(|q| q.height <= 0.3) {
                                    let away = (q.at - p.at).dot(normal);
                                    shifts[i] = normal * (0.5 * away).clamp(0., limit);
                                }
                            }
                            continue;
                        };
                        let first = a.sample(corner, p.at, along);
                        let offset = |q: Lip| (q.at - p.at).dot(normal);
                        let close = |q: Lip| offset(q).abs() <= CLOSE;
                        let low = |q: Lip| q.height <= 0.3;
                        // Only low edges share the longer window. A clear
                        // raised lip, like a wall, settles on the third fit.
                        if low(p) && low(last) {
                            let mut sum = offset(last);
                            let mut weight = 2.;
                            // The summed grid is centred on the rear axle.
                            // Beside the body, prioritise the current fit:
                            // an old curb must not slide under the vehicle.
                            if let Some(q) = first.filter(|&q| low(q)) {
                                sum += offset(q);
                                weight += 1.;
                                // The drivable outline can rock for several
                                // scans before a raised lip pins it down.
                                // Fade the older votes, stopping at a break.
                                // Let the extra history fade out before the
                                // near-car correction limit tightens further.
                                let support = smoothstep(p.at.length(), 6., 10.)
                                    * (1. - smoothstep(p.height, 0., 0.1));
                                for (k, state) in self.0.iter().rev().enumerate().skip(2) {
                                    let age = (time - state.time) as f32;
                                    let w = support * (1. - smoothstep(k as f32, 1., HISTORY as f32))
                                        * (1. - smoothstep(age, 1., AGE as f32));
                                    if w <= 0. { break; }
                                    let Some(older) = state.sample(corner, p.at, along).filter(|&q| low(q)) else { break };
                                    sum += w * offset(older);
                                    weight += w;
                                }
                            }
                            let shift = sum / weight;
                            shifts[i] = normal * shift.clamp(-limit, limit);
                        }
                        let Some(first) = first.filter(|&q| close(q) && close(last)) else { continue };
                        if !low(p) || !low(last) || !low(first) {
                            shifts[i] = normal * ((offset(first) + offset(last)) / 3.).clamp(-0.15, 0.15);
                        }
                        // Wait for a second observation before reclassifying
                        // a continuous kerb or erasing a continuous face. An
                        // opening in the outline itself is always respected.
                        let high = |v: Lip| v.height > 0.3;
                        if high(first) == high(last) {
                            if first.face == last.face { p.face = last.face; }
                            let weight = if high(last) == high(p) { 0.45 } else { 0. };
                            let mix = |now: f32, a: f32, b: f32| weight * now + (1. - weight) * (a * 0.4 + b * 0.6);
                            p.height = mix(p.height, first.height, last.height);
                            p.kerb = mix(p.kerb, first.kerb, last.kerb);
                            p.tall = mix(p.tall, first.tall, last.tall);
                        }
                        line[i] = p;
                    }
                    // Taper corrections toward corners and openings. Never
                    // pull an unmatched point or move along the road.
                    for (p, w) in line[1..].iter_mut().zip(shifts.windows(3)) {
                        let length = w[1].length_squared();
                        if length == 0. { continue; }
                        let mean = w[1] * 0.5 + (w[0] + w[2]) * 0.25;
                        p.at += w[1] * (mean.dot(w[1]) / length).clamp(0., 1.);
                    }
                }
            }
        }
        if n == HISTORY { self.0.pop_front(); }
        self.0.push_back(latest);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::barriers::outline::Face;

    // One straight edge in a moving grid. Resample it out of phase on
    // alternate scans so a nearest-point match would pull it lengthways.
    fn edge(i: i32, height: f32) -> ([i32; 2], Vec<Lip>) {
        let x = if i % 2 == 0 { 0.06 } else { -0.06 };
        let line = (-12..=12).map(|k| Lip {
            at: Vec2::new(x - i as f32 * CELL, 0.5 * k as f32 + 0.23 * (i % 2) as f32),
            height, face: if height < 0.3 { Face::Edge } else { Face::Wall },
            sure: 1., ..Default::default()
        }).collect();
        ([i, 0], line)
    }

    #[test]
    fn the_same_edge_in_a_moving_grid_waits_for_a_second_observation() {
        let play = |from, observations: &[f32]| {
            let mut history = Recent::default();
            observations.iter().enumerate().map(|(i, &h)| {
                let i = i as i32 + from;
                let (corner, line) = edge(i, h);
                let mut lines = [line];
                let along = lines[0][12].at.y;
                history.update(corner, f64::from(i) / 4., &mut lines);
                let point = lines[0][12];
                assert_eq!(point.at.y, along);
                if i >= from + 2 { assert!((point.at.x + i as f32 * CELL).abs() < 0.021); }
                (point.height > 0.3, point.face)
            }).collect::<Vec<_>>()
        };
        let observations = [0.1, 0.1, 1.4, 0.1, 1.4, 1.4, 1.4, 0.1, 1.4, 1.4, 0.1, 0.1];
        let seen = play(0, &observations);
        assert_eq!(seen[2], (false, Face::Edge));
        assert_eq!(seen[5], (true, Face::Wall));
        assert_eq!(seen[7], (true, Face::Wall));
        assert_eq!(seen[11], (false, Face::Edge));
        assert_eq!(seen[8..], play(6, &observations[6..])[2..]);
    }

    #[test]
    fn a_bend_has_no_hole_between_the_two_projections() {
        let line = [(-0.5, 0.6), (0., 0.5), (0.5, 0.6)].map(|(x, y)| Lip {
            at: Vec2::new(x, y), sure: 1., ..Default::default()
        });
        let profile = Profile::new([0; 2], 0., &[line.to_vec()]);
        let sample = profile.sample([0; 2], Vec2::ZERO, Vec2::X).unwrap();
        assert_eq!(sample.at, Vec2::new(0., 0.5));
        assert!(profile.sample([0; 2], Vec2::ZERO, Vec2::NEG_X).is_none());
    }

    #[test]
    fn a_one_metre_outlier_is_spread_but_a_confirmed_step_settles() {
        let mut recent = Recent::default();
        let mut measured = vec![];
        for (i, x) in [0., 0., 1., 0., 0., 0., 1., 1., 1.].into_iter().enumerate() {
            let (_, mut line) = edge(i as i32, 0.1);
            for p in &mut line { p.at = Vec2::new(x, p.at.y + 12.); }
            let mut lines = [line];
            recent.update([0; 2], i as f64 * 0.2, &mut lines);
            measured.push(lines[0][12].at.x);
        }
        assert!(measured.windows(2).all(|w| (w[0] - w[1]).abs() < 0.36));
        assert!(measured[..6].iter().all(|&x| x < 0.36));
        assert_eq!(measured[8], 1.);
    }

    #[test]
    fn a_low_edge_forgets_the_same_fits_after_a_seek() {
        let play = |from, distance| {
            let mut recent = Recent::default();
            let mut positions = vec![];
            for i in from..13 {
                let (_, mut line) = edge(i, 0.);
                for p in &mut line { p.at = Vec2::new(if i < 6 { 0. } else { 0.6 }, p.at.y + distance); }
                let mut lines = [line];
                recent.update([0; 2], f64::from(i) * 0.2, &mut lines);
                positions.push(lines[0][12].at.x);
            }
            positions
        };
        let all = play(0, 12.);
        assert_eq!(play(0, 5.)[8], 0.6);
        assert!(all[8] > 0.3 && all[8] < 0.6);
        assert_eq!(all[11], 0.6);
        assert_eq!(all[8..], play(3, 12.)[HISTORY..]);
    }

    #[test]
    fn a_turning_unraised_edge_only_borrows_outward() {
        let play = |dx: f32, height: f32| {
            let mut recent = Recent::default();
            for i in 0..2 {
                let mut line: Vec<_> = (-5..=5).map(|k| {
                    let y = -k as f32 * 0.5;
                    Lip { at: Vec2::new(3. + dx + y, y), sure: 1., ..Default::default() }
                }).collect();
                recent.update([0; 2], i as f64 * 0.2, std::slice::from_mut(&mut line));
            }
            let mut line: Vec<_> = (-5..=5).map(|k| Lip {
                at: Vec2::new(3., k as f32 * 0.5), height, sure: 1., ..Default::default()
            }).collect();
            // The normal faces land, away from the car on the right.
            line.reverse();
            recent.update([0; 2], 0.4, std::slice::from_mut(&mut line));
            line[5].at.x
        };
        assert!(play(0.6, 0.) > 3.);
        assert_eq!(play(-0.6, 0.), 3.);
        assert_eq!(play(0.6, 0.2), 3.);
    }

    #[test]
    fn the_latest_edge_dominates_next_to_the_car() {
        let mut recent = Recent::default();
        for i in 0..3 {
            let (_, mut line) = edge(i, 0.1);
            for p in &mut line { p.at.x = if i == 2 { 1.8 } else { 1. }; }
            let mut lines = [line];
            recent.update([0; 2], f64::from(i) * 0.2, &mut lines);
            if i == 2 { assert!(lines[0][12].at.x >= 1.64); }
        }
    }

    #[test]
    fn a_slow_approach_does_not_replace_a_kerb_on_one_high_return() {
        let mut recent = Recent::default();
        for (i, (time, height)) in [(0., 0.1), (1., 0.1), (2.3, 0.6), (3.8, 0.6)].into_iter().enumerate() {
            let (corner, line) = edge(i as i32, height);
            let mut lines = [line];
            recent.update(corner, time, &mut lines);
            assert_eq!(lines[0][12].height > 0.3, i == 3);
        }
    }

    #[test]
    fn an_island_opening_or_scan_gap_never_inherits_a_wall() {
        for mode in 0..3 {
            let mut recent = Recent::default();
            for i in 0..3 {
                let (corner, mut line) = edge(i, if i == 2 { 0.1 } else { 1.5 });
                if i == 2 && mode == 0 { line.reverse(); }
                let time = if i == 2 && mode == 1 { 8. } else { f64::from(i) * 0.1 };
                let mut lines = if i == 2 && mode == 2 { vec![line[..6].to_vec(), line[18..].to_vec()] } else { vec![line] };
                recent.update(corner, time, &mut lines);
                if i != 2 { continue; }
                if mode == 2 {
                    assert!(lines.iter().flatten().all(|p| p.at.y.abs() > 2.));
                } else {
                    assert!(lines.iter().flatten().all(|p| p.height == 0.1));
                }
            }
        }
    }
}
