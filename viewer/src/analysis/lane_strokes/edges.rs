//! Type 4 splines can distinguish paint that collapses to one solid
//! trace in the point stream. Borrow only the style of that stretch.
use super::{strips, Curve, Setting, STEP};
use crate::analysis::lane_fit::{GHOST, SAME};
use crate::analysis::pose::relative;
use crate::analysis::terrain::ScanRef;
use crate::analysis::world::{lane_lines, Kind};
use crate::log::Log;

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Edge {
    Double,
    Broken,
}

/// Where visible longitudinal traces cross this row. Include dashes too:
/// a pair already traced separately must stay that way.
fn across(curves: &[Curve], z: f64) -> Vec<(usize, usize, f64)> {
    curves.iter().enumerate().filter_map(|(i, c)| {
        c.windows(2).enumerate().find_map(|(j, w)| {
            let [x, a] = w[0].p;
            let [y, b] = w[1].p;
            if (a > z) == (b > z) || w[0].dir[1].abs() < 0.85 || w[0].alpha.max(w[1].alpha) < 0.5 { return None; }
            Some((i, j, x + (y - x) * (z - a) / (b - a)))
        })
    }).collect()
}

const RECENT: usize = 5;

type Row = Vec<(f64, Kind)>;

fn agreed(rows: &[Row], earlier: &[Row], x: f64, white: bool, isolated: bool) -> Option<Edge> {
    let (mut paired, mut broken) = (0, 0);
    for row in rows {
        let matches = |kind| row.iter().any(|&(at, k)| k == kind && (at - x).abs() < SAME);
        if matches(Kind::Double) {
            paired += 1;
        } else if white && matches(Kind::Broken) && row.iter().all(|&(at, _)| (at - x) * x.signum() < SAME) {
            // An outer edge: no further boundary or lane centre beyond it.
            broken += 1;
        }
    }
    // As on the estimated road, a lone style 5 never qualifies.
    let confirmed = |n: usize| n >= 3 && 10 * n >= 7 * rows.len();
    if confirmed(paired) { return Some(Edge::Double); }
    if confirmed(broken) { return Some(Edge::Broken); }

    // A shared divider can briefly lose one of its sides. Borrow votes
    // only at this same place. Two current disagreements end the hold.
    let shared = |row: &Row, reach| row.iter().any(|&(at, k)| k == Kind::Double && (at - x).abs() < reach);
    let held = paired >= 2 && paired + earlier.iter().filter(|r| shared(r, SAME)).count() >= 4;
    // On a bend the spline can drift off a solitary trace. Widen only
    // the style lookup, and only with unanimous two-sided evidence.
    let wide = isolated && rows.len() == RECENT && rows.iter().all(|r| shared(r, GHOST));
    if !held && !wide { return None; }
    let contrary = rows.iter().filter(|r| {
        r.iter().any(|&(at, k)| (at - x).abs() < SAME && matches!(k, Kind::Broken | Kind::Solid))
    }).count();
    (contrary < 2).then_some(Edge::Double)
}

pub(super) fn observed(log: &Log, scans: &[ScanRef], curves: &[Curve], set: &Setting) -> Vec<Vec<Option<Edge>>> {
    let Some(now) = scans.last() else { return vec![] };
    let mut frames = vec![];
    let mut recent = 0;
    for (age, s) in scans.iter().rev().take(RECENT + 3).enumerate() {
        if now.time - s.time > 1.6 || s.pose.is_none() { break; }
        if let Some(packet) = log.lanes.packets.sample(s.time) {
            if frames.last().is_none_or(|&(i, _)| i != packet) {
                frames.push((packet, relative(s.pose.as_ref(), now.pose.as_ref())));
            }
        }
        if age < RECENT { recent = frames.len(); }
        if s.gap { break; }
    }
    if recent < 3 { return vec![]; }
    let white = set.area.is_some() && !set.rules.yellow_lines && !set.rules.yellow_cycle_lanes
        && log.speed.sample(now.time).is_none_or(|&v| v < 70.);
    let mut strip_mask = None;
    let mut rows = vec![vec![]; frames.len()];
    // Confirm three consecutive rows (8 m). A gap, a fork or a change of
    // style breaks the run. Never extrapolate to the ends of a long fit.
    let mut history = vec![[None; 3]; curves.len()];
    let mut edges = vec![vec![]; curves.len()];
    for step in -2..=8 {
        let z = -4. * f64::from(step);
        for votes in &mut history {
            *votes = [votes[1], votes[2], None];
        }
        let hits = across(curves, z);
        if hits.is_empty() { continue; }
        let mut shared = false;
        for (age, (&(packet, to), row)) in frames.iter().zip(&mut rows).enumerate() {
            row.clear();
            if age >= recent && !shared { continue; }
            lane_lines::<true>(log, packet, to, z, |at, kind| {
                shared |= kind == Kind::Double;
                row.push((at, kind));
            });
        }
        let (current, earlier) = rows.split_at(recent);
        for &(i, j, x) in &hits {
            if curves[i][j].look.style.dash != 0. { continue; }
            let nearest = hits.iter().filter(|&&(k, _, _)| k != i).map(|&(_, _, u)| (x - u).abs()).fold(f64::INFINITY, f64::min);
            if nearest < GHOST { continue; }
            let Some(edge) = agreed(current, earlier, x, white, nearest >= 2. * GHOST) else { continue };
            if edge == Edge::Broken {
                let mask = strip_mask.get_or_insert_with(|| set.area.map_or(vec![], |a| strips(set.whole, a)));
                if mask.get(i) != Some(&true) { continue; }
            }
            history[i][2] = Some((j, edge));
            let [Some((a, first)), Some((b, second)), _] = history[i] else { continue };
            let span = a.min(j)..=a.max(j);
            // All three crossings must lie on the same longitudinal run.
            if first == edge && second == edge && span.contains(&b) && a.abs_diff(j) as f64 * STEP <= 10. {
                edges[i].resize(curves[i].len(), None);
                edges[i][span].fill(Some(edge));
            }
        }
    }
    edges
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_shared_divider_survives_missing_styles_but_yields_to_fresh_paint() {
        let pair = vec![(1.5, Kind::Double)];
        let old = vec![pair.clone(); 3];
        let mut rows = vec![vec![], vec![], vec![], pair.clone(), pair];
        let double = |rows: &[Row], earlier: &[Row]| agreed(rows, earlier, 1.5, false, true) == Some(Edge::Double);
        assert!(double(&rows, &old));
        assert!(!double(&rows, &old[..1]));
        let other = vec![vec![(2.2, Kind::Double)]; 3];
        assert!(!double(&rows, &other));
        rows[0].push((1.5, Kind::Solid));
        rows[1].push((1.5, Kind::Broken));
        assert!(!double(&rows, &old));
        rows[0].clear();
        rows[1].clear();
        rows[3].clear();
        assert!(!double(&rows, &old));
    }

    #[test]
    fn a_displaced_spline_needs_every_recent_vote_and_an_isolated_trace() {
        let mut rows = vec![vec![(2.1, Kind::Double)]; RECENT];
        assert!(agreed(&rows, &[], 1.5, false, true) == Some(Edge::Double));
        assert!(agreed(&rows, &[], 1.5, false, false).is_none());
        assert!(agreed(&rows, &[], 1., false, true).is_none());
        rows[0].clear();
        assert!(agreed(&rows, &[], 1.5, false, true).is_none());
    }
}
