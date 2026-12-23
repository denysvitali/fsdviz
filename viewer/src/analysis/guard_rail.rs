//! The measured roadside runs of `barriers` as a finished guard rail for
//! Replay's map: one smooth line, posts on the far side and ends that dip
//! to the ground. The profile is illustrative, its place and height are not.
use super::barriers::{BoxPart, EdgePoint};
use super::smoothing::smooth;

/// Posts and beam joints, metres. `smooth` works on quarter spans.
const SPAN: f64 = 2.0;
const FINE: usize = 4;
/// Holes in one rail: returns drop out behind passing cars.
const HOLE: f64 = 8.5;
/// Shorter runs are parked cars, bins and hedges.
const SHORTEST: f64 = 14.0;
/// The end sections slope down over this length.
const DIP: f64 = 4.0;
const LIMIT: f64 = 0.45;
const CAP: usize = 900;

const BEAM: u32 = 0xaab2ba;
const RIDGE: u32 = 0xe4e9ee;
pub const POST: u32 = 0x848b93;

/// Joins runs that continue one another past a hole.
fn joined(runs: Vec<Vec<EdgePoint>>) -> Vec<Vec<EdgePoint>> {
    let mut out: Vec<Vec<EdgePoint>> = vec![];
    for run in runs {
        let Some(&first) = run.first() else { continue };
        let gap = |r: &Vec<EdgePoint>| {
            let n = r.len();
            let (a, b) = (r[n.saturating_sub(4)], r[n - 1]);
            let (dz, step) = (first.z - b.z, b.z - a.z);
            let slope = if step.abs() > 1.0 { (b.x - a.x) / step } else { 0.0 };
            b.x * first.x > 0.0 && dz.abs() <= HOLE && dz * step >= 0.0 && (b.x + slope * dz - first.x).abs() < 0.5 + 0.08 * dz.abs()
        };
        match out.last_mut().filter(|r| gap(r)) {
            Some(last) => last.extend(run),
            None => out.push(run),
        }
    }
    out
}

/// The run resampled every `SPAN / FINE` metres and smoothed.
fn centreline(run: &[EdgePoint]) -> Vec<EdgePoint> {
    let mut fine = vec![];
    for w in run.windows(2) {
        let n = (((w[1].x - w[0].x).hypot(w[1].z - w[0].z) / SPAN).round() as usize).max(1) * FINE;
        fine.extend((0..n).map(|k| {
            let t = k as f64 / n as f64;
            let mix = |a: f64, b: f64| a + (b - a) * t;
            EdgePoint { x: mix(w[0].x, w[1].x), z: mix(w[0].z, w[1].z), h: mix(w[0].h, w[1].h) }
        }));
    }
    fine.extend(run.last());
    let points: Vec<_> = fine.iter().map(|p| [p.x, p.z]).collect();
    let n = points.len();
    let path = smooth(&points, &vec![0.08; n], &vec![LIMIT; n], SPAN / FINE as f64);
    let top = fine.iter().map(|p| p.h).sum::<f64>() / n as f64;
    path.iter().zip(&fine).step_by(FINE).map(|(p, q)| EdgePoint { x: p[0], z: p[1], h: 0.5 * (top + q.h) }).collect()
}

pub fn guard_rail(runs: Vec<Vec<EdgePoint>>) -> Vec<BoxPart> {
    let mut parts = vec![];
    for run in joined(runs) {
        let mut line = centreline(&run);
        let length = (line.len() - 1) as f64 * SPAN;
        if length < SHORTEST {
            continue;
        }
        let last = line.len() - 1;
        for (i, p) in line.iter_mut().enumerate() {
            let t = (i.min(last - i) as f64 * SPAN / DIP).min(1.0);
            p.h = 0.16 + (p.h.max(0.55) - 0.16) * t * t * (3.0 - 2.0 * t);
        }
        for (i, w) in line.windows(2).enumerate() {
            if parts.len() + 3 > CAP {
                return parts;
            }
            let (a, b) = (w[0], w[1]);
            let flat = (a.x - b.x).hypot(a.z - b.z);
            let yaw = (a.x - b.x).atan2(a.z - b.z);
            let pitch = (b.h - a.h).atan2(flat);
            let side = if a.x + b.x < 0.0 { -1.0 } else { 1.0 };
            let (dx, dz) = (yaw.cos() * side, -yaw.sin() * side);
            let mid = [(a.x + b.x) / 2.0, (a.h + b.h) / 2.0 - 0.16, (a.z + b.z) / 2.0];
            let long = flat.hypot(b.h - a.h) + 0.03;
            let mut beam = |lift: f64, out: f64, w: f64, h: f64, color: u32| parts.push(BoxPart {
                position: [mid[0] - dx * out, mid[1] + lift, mid[2] - dz * out], scale: [w, h, long], yaw, pitch, roll: 0.0, color,
            });
            beam(0.0, 0.0, 0.05, 0.3, BEAM);
            // A pale upper lip. Two thin ridges would shimmer at phone size.
            beam(0.1, 0.02, 0.09, 0.12, RIDGE);
            if i > 0 {
                let top = (a.h - 0.06).max(0.1);
                parts.push(BoxPart { position: [a.x + dx * 0.1, top / 2.0, a.z + dz * 0.1], scale: [0.1, top, 0.07], yaw, pitch: 0.0, roll: 0.0, color: POST });
            }
        }
    }
    parts
}

/// Two measurements of one rail lie this close across.
const SAME: f64 = 1.3;

/// Offset of `p` from the run at its distance ahead, if the run reaches it.
fn beside(run: &[EdgePoint], p: &EdgePoint) -> Option<EdgePoint> {
    let w = run.windows(2).find(|w| (w[0].z - p.z) * (w[1].z - p.z) <= 0.0 && w[0].z != w[1].z)?;
    let t = (p.z - w[0].z) / (w[1].z - w[0].z);
    let mix = |a: f64, b: f64| a + (b - a) * t;
    let q = EdgePoint { x: mix(w[0].x, w[1].x), z: p.z, h: mix(w[0].h, w[1].h) };
    // The lower guardrail can be immediately in front of a taller wall.
    ((q.x - p.x).abs() < SAME && (q.h - p.h).abs() < 0.45 && (q.h > 1.05) == (p.h > 1.05)).then_some(q)
}

// A measured edge may run across the view or turn back on itself. Find
// the nearest perpendicular projection without extending either end.
fn nearest(runs: &[Vec<EdgePoint>], p: &EdgePoint) -> Option<EdgePoint> {
    runs.iter().flat_map(|r| r.windows(2)).filter_map(|w| {
        let (a, b) = (w[0], w[1]);
        let (x, z) = (b.x - a.x, b.z - a.z);
        let t = ((p.x - a.x) * x + (p.z - a.z) * z) / (x * x + z * z);
        if !(0.0..=1.0).contains(&t) { return None; }
        let q = EdgePoint { x: a.x + t * x, z: a.z + t * z, h: a.h + t * (b.h - a.h) };
        let d = (p.x - q.x).powi(2) + (p.z - q.z).powi(2);
        (d < 0.85 * 0.85 && (q.h - p.h).abs() < 0.45 && (q.h < 0.38) == (p.h < 0.38)).then_some((d, q))
    }).min_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, q)| q)
}

type Runs = Vec<Vec<EdgePoint>>;

/// Split a measured contour at the end of the overlap. A match on one
/// side of a bend must not put the *other* side of the new wall on the
/// old ground. At the seam both pieces use the same blended vertex.
fn transition(runs: &[Vec<EdgePoint>], other: &[Vec<EdgePoint>], weight: f64, mut shared: Option<&mut Runs>) -> Runs {
    let mut separate = vec![];
    for run in runs.iter().filter(|r| r.len() >= 2) {
        let mut line = run.clone();
        let mut start = 0;
        let mut together = false;
        let mut matched = false;
        for (i, p) in run.iter().enumerate() {
            let q = nearest(other, p);
            if let Some(q) = q {
                line[i] = EdgePoint {
                    x: p.x + weight * (q.x - p.x),
                    z: p.z + weight * (q.z - p.z),
                    h: p.h + weight * (q.h - p.h),
                };
            }
            let segment = matched && q.is_some();
            matched = q.is_some();
            if i > 1 && together != segment {
                if !together {
                    separate.push(line[start..i].to_vec());
                } else if let Some(out) = &mut shared {
                    out.push(line[start..i].to_vec());
                }
                start = i - 1;
            }
            together = segment;
        }
        if !together {
            separate.push(line[start..].to_vec());
        } else if let Some(out) = &mut shared {
            out.push(line[start..].to_vec());
        }
    }
    separate
}

/// The rails while a newer scan takes over, `u` from 0 to 1, both in the
/// newer scan's frame. A rail in both moves across as one, never doubled.
/// One in a single scan fades. Returns runs with their opacity.
pub fn turn_over(old: Runs, mut new: Runs, u: f64, mapped: bool) -> [(Runs, f64); 3] {
    if !mapped {
        let mut both = vec![];
        let fresh = transition(&new, &old, 1. - u, Some(&mut both));
        let lost = transition(&old, &new, u, None);
        return [(both, 1.), (fresh, u), (lost, 1. - u)];
    }
    let matching = |runs: &[Vec<EdgePoint>], p: &EdgePoint| runs.iter().find_map(|o| beside(o, p));
    let known: Vec<bool> = new.iter_mut().map(|run| {
        let mut shift = None;
        for p in run {
            let q = matching(&old, p);
            // Carry the offset to the end of the finished map rail.
            let delta = q.map(|q| (q.x - p.x, q.z - p.z, q.h - p.h));
            let (dx, dz, dh) = delta.or(shift).unwrap_or_default();
            shift = delta.or(shift);
            p.x += dx * (1. - u);
            p.z += dz * (1. - u);
            p.h += dh * (1. - u);
        }
        shift.is_some()
    }).collect();
    let lost = old.into_iter().filter(|o| !o.iter().any(|p| matching(&new, p).is_some())).collect();
    let (mut both, mut fresh) = (vec![], vec![]);
    for (run, known) in new.into_iter().zip(known) {
        if known { both.push(run) } else { fresh.push(run) }
    }
    [(both, 1.0), (fresh, u), (lost, 1.0 - u)]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(from: usize, to: usize, x: impl Fn(f64) -> f64) -> Vec<EdgePoint> {
        (from..to).map(|i| -2.0 * i as f64).map(|z| EdgePoint { x: x(z), z, h: 0.78 }).collect()
    }

    #[test]
    fn a_jagged_run_with_a_hole_becomes_one_straight_rail() {
        let jag = |z: f64| -5.0 + if (z / 2.0) as i64 % 2 == 0 { 0.2 } else { -0.2 };
        let parts = guard_rail(vec![run(0, 10, jag), run(12, 25, jag)]);
        let beams: Vec<_> = parts.iter().filter(|p| p.color == BEAM).collect();
        assert_eq!(beams.len(), 24);
        // 20 cm of zigzag leaves a gentle drift, no zigzag.
        for (i, p) in beams.iter().enumerate() {
            let (off, limit) = ((p.position[0] + 5.0).abs(), if (3..21).contains(&i) { 0.1 } else { 0.2 });
            assert!(off < limit && p.yaw.abs() < 0.05, "{i} {off} {}", p.yaw);
        }
        // Full height along the middle, both ends at the ground.
        assert!((beams[12].position[1] - 0.62).abs() < 0.01);
        assert!(beams[0].position[1] < 0.3 && beams[23].position[1] < 0.3);
        // Posts stand behind the beam, away from the road.
        assert!(parts.iter().filter(|p| p.color == POST).all(|p| p.position[0] < -5.0));
    }

    #[test]
    fn a_rail_in_two_scans_is_drawn_once_while_they_change_over() {
        // The older scan ends sooner ahead and lies 0.6 m further out.
        let old = || vec![run(0, 20, |_| -3.6), run(0, 12, |_| 9.0)];
        let new = || vec![run(2, 30, |_| -3.0)];
        for u in [0.0, 0.5, 1.0] {
            let [(both, solid), (fresh, _), (lost, fading)] = turn_over(old(), new(), u, true);
            assert_eq!((both.len(), solid, fresh.len(), lost.len(), fading), (1, 1.0, 0, 1, 1.0 - u));
            assert!(both[0].iter().all(|p| (p.x + 3.6 - 0.6 * u).abs() < 1e-9), "{u}");
            assert_eq!(lost[0][0].x, 9.0);
        }
        let [(both, _), (fresh, u), (lost, _)] = turn_over(vec![], new(), 0.3, true);
        assert_eq!((both.len(), fresh.len(), u, lost.len()), (0, 1, 0.3, 0));
    }

    #[test]
    fn a_wall_blends_only_with_the_same_face_inside_the_measured_overlap() {
        let wall = |n, x| {
            let mut line = run(0, n, |_| x);
            for p in &mut line { p.h = 1.5; }
            line
        };
        let old = vec![run(0, 12, |_| -2.5), wall(8, -3.5)];
        let [(both, a), (fresh, _), (lost, b)] = turn_over(old, vec![wall(12, -3.)], 0.5, false);
        assert_eq!((both.len(), a, fresh.len(), lost.len(), b), (1, 1., 1, 1, 0.5));
        assert_eq!(lost[0][0].x, -2.5);
        assert_eq!(both[0][6].x, -3.25);
        assert_eq!(both[0].len(), 8);
        assert_eq!(fresh[0][0].x, both[0][7].x);
        assert_eq!(fresh[0][1].x, -3.);
    }

    #[test]
    fn a_transverse_edge_moves_fore_and_aft_without_a_second_face() {
        let cross = |z| (0..10).map(|i| EdgePoint { x: i as f64 - 5., h: 1.4, z }).collect();
        let [(both, _), (fresh, _), (lost, _)] = turn_over(vec![cross(-9.)], vec![cross(-9.6)], 0.5, false);
        assert!(fresh.is_empty() && lost.is_empty());
        assert!(both[0].iter().all(|p| (p.z + 9.3).abs() < 1e-6));
    }

    #[test]
    fn stubs_and_the_other_side_stay_apart() {
        assert!(guard_rail(vec![run(0, 5, |_| 4.0)]).is_empty());
        let parts = guard_rail(vec![run(0, 12, |_| -4.0), run(12, 24, |_| 4.0)]);
        assert_eq!(parts.iter().filter(|p| p.color == BEAM).count(), 22);
        assert!(guard_rail(vec![]).is_empty());
    }
}

#[cfg(test)]
mod recording {
    use super::*;
    use crate::analysis::barriers::raised_edges;

    /// `FSDVIZ_FSDLOG=clip FSDVIZ_AT=31`: measured runs of the last scans and the
    /// rails drawn for each.
    #[test]
    #[ignore = "needs FSDVIZ_FSDLOG recording"]
    fn guard_rail_dump() {
        let mut builder = crate::log::LogBuilder::new();
        builder.push(&std::fs::read(std::env::var("FSDVIZ_FSDLOG").unwrap()).unwrap());
        let log = builder.finish().unwrap();
        let at: f64 = std::env::var("FSDVIZ_AT").unwrap().parse().unwrap();
        let last = log.edges.index_at(at).unwrap();
        for i in last.saturating_sub(4)..=last {
            println!("scan at {:.2}", log.edges.time(i));
            let runs = raised_edges(log.edges.items(i));
            let ends = |r: &[EdgePoint]| format!("{:.1?} to {:.1?}, {} points", (r[0].x, r[0].z), (r[r.len() - 1].x, r[r.len() - 1].z), r.len());
            for r in &runs { println!("  run {}", ends(r)); }
            for r in joined(runs) { println!("  rail {}", ends(&r)); }
        }
    }
}
