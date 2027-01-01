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

fn agreed(rows: &[Vec<(f64, Kind)>], x: f64, white: bool) -> Option<Edge> {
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
    if confirmed(paired) { Some(Edge::Double) } else if confirmed(broken) { Some(Edge::Broken) } else { None }
}

pub(super) fn observed(log: &Log, scans: &[ScanRef], curves: &[Curve], set: &Setting) -> Vec<Vec<Option<Edge>>> {
    let Some(now) = scans.last() else { return vec![] };
    let mut frames = vec![];
    for s in scans.iter().rev().take(5) {
        if now.time - s.time > 1.6 || s.pose.is_none() { break; }
        if let Some(packet) = log.lanes.packets.sample(s.time) {
            if frames.last().is_none_or(|&(i, _)| i != packet) {
                frames.push((packet, relative(s.pose.as_ref(), now.pose.as_ref())));
            }
        }
        if s.gap { break; }
    }
    if frames.len() < 3 { return vec![]; }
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
        for (&(packet, to), row) in frames.iter().zip(&mut rows) {
            row.clear();
            lane_lines::<true>(log, packet, to, z, |at, kind| row.push((at, kind)));
        }
        for &(i, j, x) in &hits {
            if curves[i][j].look.style.dash != 0. || hits.iter().any(|&(k, _, u)| k != i && (x - u).abs() < GHOST) {
                continue;
            }
            let Some(edge) = agreed(&rows, x, white) else { continue };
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
