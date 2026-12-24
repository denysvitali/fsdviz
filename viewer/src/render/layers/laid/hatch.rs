//! Hatched ground beside the lane driven: where an exit parts, before an
//! island or a turning lane. The car records only its outline, two solid
//! lines that close into a point. The bars between them are inferred.
use super::{to_plane, Band, BAND};
use crate::analysis::lane_fit::{Curve, Node};
use crate::analysis::markings::{Paint, Stroke};
use crate::analysis::road_paint::PaintRules;
use crate::analysis::terrain::{COL, HEIGHT, ROW, SCALE, WIDTH};
use std::ops::Range;

/// How far before and after the band its lines are followed, metres.
const REACH: usize = 60;
/// The first line beside the path is at most this far away.
const BESIDE: f64 = 3.4;
/// Closer lines are one.
const SAME: f64 = 0.15;
/// The point where the outline closes.
const POINT: f64 = 0.7;
/// Bars narrower than this would merge with the lines.
const NARROW: f64 = 0.8;
/// An outline is at least this wide somewhere, and never wider than `WIDE`.
const OPEN: f64 = 1.2;
const WIDE: f64 = 4.5;
/// Traffic uses a strip that keeps a width of this and more, within
/// `STEADY`, for `LANE` metres.
const DRIVEN: f64 = 2.2;
const STEADY: f64 = 0.4;
const LANE: usize = 15;
/// Metres of it that bars fit into, at least, and the longest hole.
const LEAST: usize = 6;
const HOLE: usize = 3;
/// A lane begins or ends where the line beside it shows this many dashes.
const DASHED: f64 = 0.15;
/// Bars and their distance along the road, metres. The same all over.
const BAR: f64 = 0.6;
const PITCH: f64 = 3.0;

/// A line beside the path at one place.
#[derive(Clone, Copy)]
struct Seen {
    off: f64,
    p: [f64; 2],
    solid: bool,
    yellow: bool,
}

/// The first two lines beside the path at one place.
#[derive(Clone, Copy)]
struct Pair {
    at: usize,
    /// Metres from the path, the nearer one first.
    off: [f64; 2],
    /// In the band's scene.
    p: [[f64; 2]; 2],
    yellow: bool,
}

impl Pair {
    fn gap(&self) -> f64 {
        self.off[1] - self.off[0]
    }
}

impl Band {
    /// The bars whose middle `ours` accepts, by metres driven. `area` is
    /// the kerb raster of the band's scan. `dashed` tells how much of
    /// the line so far to the left was, on a stretch.
    pub(super) fn hatch(&self, curves: &[&Curve], area: &[u8], rules: PaintRules, ours: impl Fn(f64) -> bool, dashed: impl Fn(Range<f64>, f64) -> f64) -> Vec<Stroke> {
        let start = (self.index as f64 * BAND) as i64 - REACH as i64;
        let paved = |[x, z]: [f64; 2]| {
            let (u, v) = ((COL + x * SCALE).round(), (ROW + z * SCALE).round());
            u >= 0. && v >= 0. && u < WIDTH as f64 && v < HEIGHT as f64 && area[v as usize * WIDTH + u as usize] < 120
        };
        let mut out = vec![];
        for (side, pairs) in [1., -1.].into_iter().zip(self.pairs(curves, start)) {
            for outline in pairs.chunk_by(|a, b| b.at - a.at <= HOLE && (0..2).all(|k| (a.off[k] - b.off[k]).abs() < 0.5 * (b.at - a.at) as f64)).filter(|o| closes(o)) {
                let (from, to) = (start + outline[0].at as i64, start + outline[outline.len() - 1].at as i64);
                let first = (from as f64 / PITCH).ceil() as i64;
                let mut middles = (first..).map(|k| k as f64 * PITCH).take_while(|&m| m <= to as f64).filter(|&m| ours(m)).peekable();
                let left = side * outline.iter().map(|p| p.off[0]).sum::<f64>() / outline.len() as f64;
                if middles.peek().is_none() || dashed(from as f64..to as f64, left) > DASHED { continue; }
                let at = |s: f64| {
                    let i = outline.partition_point(|p| p.at as f64 <= s).clamp(1, outline.len() - 1);
                    let (a, b) = (&outline[i - 1], &outline[i]);
                    let t = (s - a.at as f64) / (b.at - a.at) as f64;
                    let mix = |k: usize| [0, 1].map(|j| a.p[k][j] + (b.p[k][j] - a.p[k][j]) * t);
                    (0. ..=1.).contains(&t).then(|| ([mix(0), mix(1)], a.gap() + (b.gap() - a.gap()) * t))
                };
                for middle in middles.map(|m| m - start as f64) {
                    // They lean away from the lane driven, at 45 degrees.
                    let Some((_, gap)) = at(middle).filter(|m| m.1 >= NARROW) else { continue };
                    let (Some((near, _)), Some((far, _))) = (at(middle + 0.5 * gap), at(middle - 0.5 * gap)) else { continue };
                    let (a, b) = (near[0], far[1]);
                    if !paved([0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])]) { continue; }
                    let along = [near[0][0] - far[0][0], near[0][1] - far[0][1]];
                    let long = along[0].hypot(along[1]).max(1e-9);
                    out.push(Stroke {
                        a,
                        b,
                        // Cut flush with the lines.
                        normals: [along.map(|v| v / long); 2],
                        width: BAR * std::f64::consts::SQRT_2,
                        paint: if outline[0].yellow && rules.yellow_lines { Paint::Yellow } else { Paint::White },
                        shift: [0.; 2],
                        fade: [0.; 2],
                        alpha: [1.; 2],
                    });
                }
            }
        }
        out
    }

    /// Per side and metre from `start`, the lane's own line and the next
    /// one, where both are solid.
    fn pairs(&self, curves: &[&Curve], start: i64) -> [Vec<Pair>; 2] {
        const SPAN: usize = 2 * REACH + BAND as usize;
        let mut lines = [0, 1].map(|_| vec![Vec::<Seen>::new(); SPAN]);
        for curve in curves {
            let place = |n: &Node| {
                let q = self.track.locate(to_plane(&self.origin, n.p));
                (q.at - start as f64, if q.right { q.off } else { -q.off })
            };
            let places: Vec<_> = curve.iter().map(place).collect();
            for (n, q) in curve.windows(2).zip(places.windows(2)) {
                let ([a, b], [(from, left), (to, right)]) = ([&n[0], &n[1]], [q[0], q[1]]);
                if a.alpha.min(b.alpha) < 0.5 || (to - from).abs() > 3. { continue; }
                let (low, high) = (from.min(to).max(0.), from.max(to).min(SPAN as f64 - 1.));
                for m in (low.ceil() as i64..).take_while(|&m| (m as f64) < high) {
                    let t = (m as f64 - from) / (to - from);
                    let off = left + (right - left) * t;
                    let p = [0, 1].map(|k| a.p[k] + (b.p[k] - a.p[k]) * t);
                    lines[usize::from(off > 0.)][m as usize].push(Seen { off: off.abs(), p, solid: a.look.style.dash == 0., yellow: a.look.yellow });
                }
            }
        }
        lines.map(|side| side.into_iter().enumerate().filter_map(|(at, mut here)| {
            here.sort_by(|a, b| a.off.total_cmp(&b.off));
            // Two curves can overlap where one takes over from the other.
            here.dedup_by(|b, a| b.off - a.off < SAME);
            let [a, b, ..] = here[..] else { return None };
            (a.solid && b.solid && a.off < BESIDE && b.off - a.off < WIDE).then_some(Pair { at, off: [a.off, b.off], p: [a.p, b.p], yellow: a.yellow })
        }).collect())
    }
}

/// Whether two lines enclose ground nobody drives on.
fn closes(outline: &[Pair]) -> bool {
    let gaps: Vec<f64> = outline.iter().map(Pair::gap).collect();
    let most = |g: &[f64]| g.iter().copied().fold(0., f64::max);
    let least = |g: &[f64]| g.iter().copied().fold(f64::INFINITY, f64::min);
    let n = gaps.len();
    gaps.iter().filter(|&&g| g >= NARROW).count() >= LEAST && most(&gaps) >= OPEN && least(&gaps[..3]).min(least(&gaps[n - 3..])) < POINT
        && !gaps.windows(LANE).any(|w| least(w) > DRIVEN && most(w) - least(w) < STEADY)
}

#[cfg(test)]
mod tests {
    use super::super::{tests::{at, channels, drive, line}, Laid};
    use crate::analysis::road_paint::PaintRules;

    /// The bars of the whole street, 200 m eastwards, by metres driven and
    /// left of the path: from beside the lane outwards. The lane's own right
    /// line is at -1.8 m, a fifth of it in short dashes. `lines` add to it.
    fn bars(lines: &[&[[f64; 2]]], paved: f64) -> Vec<[[f64; 2]; 2]> {
        let mut log = drive();
        for w in lines.iter().flat_map(|l| l.windows(2)) { line(&mut log, w[0], w[1]); }
        channels(&mut log, |_| paved, -500.);
        let pose = at(&log, 6.);
        let mut laid = Laid::default();
        while laid.advance(&log, &pose, PaintRules::default()) == Some(true) {}
        let (origin, strokes, _) = laid.paint(&pose).unwrap();
        let mut out: Vec<_> = strokes.iter().filter(|s| s.width > 0.5).map(|s| [s.a, s.b].map(|p| super::to_plane(&origin, p))).collect();
        out.sort_by(|a, b| a[0][0].total_cmp(&b[0][0]));
        out
    }

    #[test]
    fn two_lines_that_close_into_a_point_are_hatched() {
        let (solid, exit) = ([[0., -1.8], [200., -1.8]], [[80., -1.8], [120., -4.8]]);
        let found = bars(&[&solid, &exit], 7.);
        assert!((7..=11).contains(&found.len()), "{found:?}");
        for b in &found {
            // From line to line, leaning away from the lane.
            let outer = -1.8 - (b[1][0] - 80.) * 0.075;
            assert!((b[0][1] + 1.8).abs() < 0.15 && (b[1][1] - outer).abs() < 0.2, "{b:?}");
            assert!(((b[0][0] - b[1][0]) - (b[0][1] - b[1][1])).abs() < 0.3, "{b:?}");
        }
        // Evenly spaced, whichever band draws them.
        for w in found.windows(2) {
            let step = 0.5 * (w[1][0][0] + w[1][1][0] - w[0][0][0] - w[0][1][0]);
            assert!((step - 3.).abs() < 0.2, "{found:?}");
        }
        // On an island there is no paint.
        assert!(bars(&[&solid, &exit], 2.1).is_empty());
        // Beside dashes a lane ends.
        let apart = [[80., -2.4], [120., -5.4]];
        assert!(!bars(&[&solid, &apart], 7.).is_empty() && bars(&[&apart], 7.).is_empty());
    }

    #[test]
    fn a_lane_that_opens_is_not_hatched() {
        let solid = [[0., -1.8], [200., -1.8]];
        assert!(bars(&[&solid, &[[60., -1.8], [80., -4.6], [130., -4.6]]], 7.).is_empty());
        // Nor is a strip that never closes.
        assert!(bars(&[&solid, &[[40., -3.6], [130., -3.6]]], 7.).is_empty());
    }
}
