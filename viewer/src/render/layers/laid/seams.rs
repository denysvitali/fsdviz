//! Where the lines of a band meet the fits of its neighbours, and which of
//! those reported twice stay.
use super::{NEXT, PAIR};
use crate::analysis::lane_fit::{moved, turned, Curve, Node};
use crate::analysis::lane_history::Fitted;
use crate::analysis::pose::Relative;

/// A whole scan can be displaced by more than PAIR. Up to a lane marking's
/// usual distance from another, two lines that are each other's nearest are
/// one. Beyond, only relax the limit for an isolated solid with the same
/// parallel counterpart on both sides of the seam. A branch, double line or
/// end fails this test.
pub(super) fn parallel(own: &Fitted, other: &Fitted, r: &Relative, n: &Node) -> Option<f64> {
    if n.alpha < 0.5 { return None; }
    let dir = turned(r, n.dir);
    let beside = |p: [f64; 2], d: f64| [p[0] + d * n.dir[1], p[1] - d * n.dir[0]];
    if let Some(d) = other.nearest(moved(r, n.p), dir, NEXT) {
        return own.nearest(beside(n.p, d), n.dir, NEXT + 0.2).filter(|back| (d + back).abs() < 0.15).map(|_| d);
    }
    if n.look.style.dash != 0. { return None; }
    let offset = |along: f64| {
        let p = [n.p[0] + along * n.dir[0], n.p[1] + along * n.dir[1]];
        let d = other.solid(moved(r, p), dir, n.look)?;
        let back = own.solid(beside(p, d), n.dir, n.look)?;
        ((d + back).abs() < 0.15).then_some(d)
    };
    let d = offset(0.)?;
    ((offset(-2.)? - d).abs() < 0.3 && (offset(2.)? - d).abs() < 0.3).then_some(d)
}

/// The car can report one line twice, once in dashes. Where two lie on the
/// same ink, only the longer stays. The two of a double line are further apart.
pub(super) fn thin(curves: &mut [Curve]) {
    const INK: f64 = 0.12;
    let len = |c: &Curve| c.iter().filter(|n| n.alpha >= 0.5).count();
    let on = |n: &Node, main: &Curve| main.windows(2).any(|w| {
        let ([x, z], [dx, dz]) = ([n.p[0] - w[0].p[0], n.p[1] - w[0].p[1]], [w[1].p[0] - w[0].p[0], w[1].p[1] - w[0].p[1]]);
        // Every node meets every other line: squares spare the roots.
        let long2 = dx * dx + dz * dz;
        w.iter().all(|m| m.alpha >= 0.5) && (0. ..=long2).contains(&(x * dx + z * dz)) && long2 > 0.
            && (x * dz - z * dx).powi(2) < INK * INK * long2 && (n.dir[0] * dx + n.dir[1] * dz).powi(2) > 0.95 * 0.95 * long2
    });
    let mut order: Vec<_> = (0..curves.len()).collect();
    order.sort_by_key(|&i| std::cmp::Reverse(len(&curves[i])));
    for (k, &i) in order.iter().enumerate() {
        let hidden: Vec<_> = curves[i].iter().map(|n| order[..k].iter().any(|&j| on(n, &curves[j]))).collect();
        for (n, _) in curves[i].iter_mut().zip(hidden).filter(|(_, h)| *h) { n.alpha = 0.; }
    }
}

/// The part of a curve on this band's ground. A solid line ends right at the
/// seam: running on beside the next band's would show as a barb.
pub(super) fn cut(curve: &Curve, stations: &[f64], seams: [f64; 2], ours: impl Fn(f64) -> bool) -> Curve {
    // Enough for no gap to shine through.
    const LAP: f64 = 0.05;
    let mut out = Vec::with_capacity(curve.len() + 4);
    for (i, n) in curve.iter().enumerate() {
        let mine = ours(stations[i]);
        out.push(Node { alpha: if mine { n.alpha } else { 0. }, ..*n });
        let Some(next) = curve.get(i + 1).filter(|m| m.look == n.look && n.look.style.dash == 0. && ours(stations[i + 1]) != mine) else { continue };
        let (from, to) = (stations[i], stations[i + 1]);
        let Some(seam) = seams.into_iter().find(|s| (from.min(to)..=from.max(to)).contains(s)) else { continue };
        let t = ((seam - from) / (to - from) + if mine { LAP } else { -LAP }).clamp(0., 1.);
        let end = Node { p: [0, 1].map(|k| n.p[k] + (next.p[k] - n.p[k]) * t), alpha: n.alpha + (next.alpha - n.alpha) * t, ..*n };
        let gone = Node { alpha: 0., ..end };
        out.extend(if mine { [end, gone] } else { [gone, end] });
    }
    out
}

/// A displaced fit can leave a short tail beside a through line. Only
/// drop it when it stays alongside that line for most of the band and
/// neither adjacent fit confirms two distinct stripes there.
pub(super) fn spur(curve: &Curve, through: &[&Curve], neighbours: [(&Fitted, &Relative); 2]) -> bool {
    let visible = || curve.iter().filter(|n| n.alpha >= 0.5);
    let len = visible().count();
    if !(3..=9).contains(&len) || visible().any(|n| n.look.style.dash != 0. || n.dir[1].abs() < 0.9) {
        return false;
    }
    through.iter().any(|main| {
        let mut matched = 0;
        let mut confirmed = 0;
        for n in visible() {
            let Some(m) = main.iter().find(|m| {
                let [x, z] = [m.p[0] - n.p[0], m.p[1] - n.p[1]];
                m.alpha >= 0.5 && m.look == n.look
                    && (m.dir[0] * n.dir[0] + m.dir[1] * n.dir[1]).abs() > 0.98
                    && (x * n.dir[0] + z * n.dir[1]).abs() < 0.6
            }) else { continue };
            let gap = ((n.p[0] - m.p[0]) * n.dir[1] - (n.p[1] - m.p[1]) * n.dir[0]).abs();
            if !(PAIR..1.45).contains(&gap) { return false; }
            matched += 1;
            let reach = (0.45 * gap).min(0.32);
            if neighbours.iter().any(|(fit, r)| {
                [n, m].iter().all(|q| fit.at(moved(r, q.p), turned(r, q.dir), reach)
                    .is_some_and(|(_, alpha)| alpha >= 0.5))
            }) {
                confirmed += 1;
            }
        }
        // Fades at a band boundary can shorten either line by two samples.
        matched * 4 >= len * 3 && confirmed * 2 < matched
    })
}
