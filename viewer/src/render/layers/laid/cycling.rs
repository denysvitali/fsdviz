//! Cycle lanes, by the bicycles painted on them.
use super::marks;
use super::track::Track;
use crate::analysis::markings::line_style;
use crate::analysis::route::Pose;
use crate::analysis::signs::BICYCLE;
use crate::log::model::Log;

/// The bicycles painted along `run`, in the pose plane. Seen from a single
/// place is not enough.
pub(super) fn bicycles<P: Pose>(log: &Log, run: &[P], marks: impl Iterator<Item = usize>) -> Vec<[f64; 2]> {
    let mut found: Vec<([f64; 2], f64, u32)> = vec![];
    for i in marks {
        let p = &run[i];
        let Some(packet) = log.landmarks.index_at(p.time()).filter(|&k| p.time() - log.landmarks.time(k) < 0.3) else { continue };
        let (s, c) = p.heading().sin_cos();
        for item in log.landmarks.items(packet).iter().filter(|m| m.kind == BICYCLE && m.x.abs() < 30.) {
            let (x, y) = (f64::from(item.x), f64::from(item.y));
            let at = [p.east() + x * c - y * s, p.north() + x * s + y * c];
            // Reports from afar are the least exact.
            let weight = 1. / (1. + (x / 8.).powi(2));
            match found.iter_mut().find(|(q, ..)| (at[0] - q[0]).hypot(at[1] - q[1]) < 3.) {
                Some((q, sum, n)) => {
                    *sum += weight;
                    for k in 0..2 { q[k] += (at[k] - q[k]) * weight / *sum; }
                    *n += 1;
                }
                None => found.push((at, weight, 1)),
            }
        }
    }
    found.into_iter().filter(|f| f.2 >= 3).map(|f| f.0).collect()
}

/// The line of a cycle lane abreast of a painted bicycle, in the pose plane.
pub(super) struct CycleLine {
    pub(super) at: [f64; 2],
    /// Beyond the road's centre line.
    pub(super) outer: bool,
}

/// Which line divides the lane with a bicycle at `there` from the traffic,
/// by what was traced beside it while the car went past. To the right that
/// is the last line before the bicycle. To the left the centre line comes
/// first, which stays white.
pub(super) fn cycle_line<P: Pose>(log: &Log, run: &[P], track: &Track, there: [f64; 2]) -> Option<CycleLine> {
    const ABREAST: f64 = 16.0;
    // A bicycle further from the line is on a shared lane.
    const LANE: f64 = 1.3;
    let own = track.locate(there);
    let (along, side) = (own.unit(), if own.right { -1. } else { 1. });
    // Distance of each point beyond the path, on the bicycle's side.
    let mut offs = vec![];
    let mut seen = 0;
    for i in marks(run, own.at - ABREAST..own.at + ABREAST) {
        let p = &run[i];
        let Some(packet) = log.points.packets.index_at(p.time()) else { continue };
        seen += 1;
        let (s, c) = p.heading().sin_cos();
        for g in log.points.packets.items(packet).iter().filter(|g| line_style(g.kind).is_some()) {
            for q in log.points.points(g) {
                let (x, y) = (f64::from(q.x) * 0.01, f64::from(q.y) * 0.01);
                let d = [p.east() + x * c - y * s - there[0], p.north() + x * s + y * c - there[1]];
                if (d[0] * along[0] + d[1] * along[1]).abs() > 1. { continue; }
                let off = own.off + side * (along[0] * d[1] - along[1] * d[0]);
                if (0.2..own.off + 2.).contains(&off) { offs.push(off); }
            }
        }
    }
    offs.sort_by(f64::total_cmp);
    // About six points of a line per packet. Strays are fewer.
    let lines: Vec<f64> = offs.chunk_by(|a, b| b - a < 0.12).filter(|l| l.len() > 2 * seen).map(|l| l[l.len() / 2]).collect();
    let inside = lines.partition_point(|&l| l < own.off);
    let near = |k: usize| lines.get(k).copied().filter(|l| (0.3..LANE).contains(&(l - own.off).abs()));
    let before = inside.checked_sub(1).and_then(near);
    let off = if own.right || inside > 1 { before } else { near(inside).or(before) }?;
    let d = side * (off - own.off);
    Some(CycleLine { at: [there[0] - along[1] * d, there[1] + along[0] * d], outer: !own.right && lines[0] < off })
}
