//! Paint quads along the fitted lane curves: shared edges at the joints,
//! dashes cut across the line, and a dash rhythm shared by all fits.
use super::lane_fit::{lines, Curve, Look, Node, STEP};
use super::line_class::ShortDashes;
use super::markings::{fitted_cycle_lanes, Line, Paint, Stroke, Style, CYCLE_LINE};
use super::road_paint::PaintRules;
use super::terrain::ScanRef;
use crate::log::Log;
use edges::Edge;
mod edges;

/// Drawn wider than the 12-15 cm of real paint so it still reads on a phone.
const WIDEN: f64 = 1.25;
const SOLID: Style = Style { dash: 0.0, ..CYCLE_LINE };
/// The shortest dash worth painting.
const STUB: f64 = 0.7;
/// Where the kerb has a say, metres along the road: from a little ahead to
/// where the raster ends behind the car. A real strip fills most of it.
const STRIP: std::ops::Range<f64> = -30.0..18.0;

/// Distance into the dash period at the start of `run`. APE traces the line
/// without its gaps, so the rhythm is illustrative: it counts the distance
/// driven, on which every scan agrees however the replay got there. Dashes
/// hold still on the ground beside a straight path and creep by a few
/// percent of the distance in a bend.
fn phase(run: &[Node], style: Style, meters: f64) -> f64 {
    // The node closest to abreast of the car.
    let i = (0..run.len()).min_by(|&a, &b| run[a].p[1].abs().total_cmp(&run[b].p[1].abs())).unwrap_or(0);
    let there = meters - run[i].p[1];
    // Seen from the other end, a dash starts where it ended.
    let here = if run[i].dir[1] <= 0.0 { there } else { style.dash - there };
    (here - i as f64 * STEP).rem_euclid(style.dash + style.gap)
}

/// What the strokes are drawn against.
#[derive(Clone, Copy)]
pub struct Setting<'a> {
    pub rules: PaintRules,
    pub motorway: bool,
    /// Distance driven at the fit's own scan.
    pub meters: f64,
    /// The kerb raster (channel 107) of the fit's own scan.
    pub area: Option<&'a [u8]>,
    /// The lines seen in short dashes, on any stretch around.
    pub dashes: &'a [ShortDashes],
    /// Per curve, whether painted bicycles show that it is a cycle lane's.
    pub bicycles: &'a [bool],
    /// Per curve, all of it, also what another band draws.
    pub whole: &'a [&'a Curve],
}

#[derive(Clone, Copy)]
struct End {
    p: [f64; 2],
    normal: [f64; 2],
    alpha: f64,
}

/// Quads for the fitted curves. No spatial index is needed after clipping.
pub fn paint(curves: &[Curve], set: &Setting) -> Vec<Stroke> {
    paint_with(curves, set, &[], |_| {})
}

/// Live paint and default replay. Match the original centre line to the
/// previous fit before separating the two strokes of a double divider.
pub fn live(curves: &[Curve], set: &Setting, log: &Log, scans: &[ScanRef], shift: impl FnMut(&mut Stroke)) -> Vec<Stroke> {
    let votes = edges::observed(log, scans, curves, set);
    paint_with(curves, set, &votes, shift)
}

fn paint_with(curves: &[Curve], set: &Setting, votes: &[Vec<Option<Edge>>], mut shift: impl FnMut(&mut Stroke)) -> Vec<Stroke> {
    let bikes = bike_runs(curves, set);
    let mut out = vec![];
    for (index, (curve, bike)) in curves.iter().zip(bikes).enumerate() {
        let look = |i: usize| {
            let Look { style, yellow } = curve[i].look;
            if let Some(broken) = bike {
                (if broken { CYCLE_LINE } else { SOLID }, true, false)
            } else if set.motorway && style.dash == 3.0 && style.gap == 6.0 {
                (Style { dash: 6.0, gap: 12.0, width: 0.15 }, yellow && set.rules.yellow_lines, false)
            } else {
                let edge = votes.get(index).and_then(|v| v.get(i)).copied().flatten().filter(|_| style.dash == 0.);
                let style = if edge == Some(Edge::Broken) { Style { dash: 1., gap: 1., ..style } } else { style };
                (style, yellow && set.rules.yellow_lines, edge == Some(Edge::Double))
            }
        };
        let ends: Vec<End> = curve.iter().map(|n| End { p: n.p, normal: [n.dir[1], -n.dir[0]], alpha: n.alpha }).collect();
        let mut i = 0;
        while i + 1 < curve.len() {
            let kind = look(i);
            let mut j = i + 1;
            while j + 1 < curve.len() && look(j) == kind {
                j += 1;
            }
            let (style, yellow, double) = kind;
            let mut quad = |a: End, b: End| {
                if a.alpha.max(b.alpha) > 0.01 && a.p != b.p {
                    let mut stroke = Stroke {
                        a: a.p,
                        b: b.p,
                        normals: [a.normal, b.normal],
                        width: style.width * WIDEN,
                        paint: if yellow { Paint::Yellow } else { Paint::White },
                        shift: [0.0; 2],
                        fade: [0.0; 2],
                        alpha: [a.alpha, b.alpha],
                    };
                    shift(&mut stroke);
                    if double {
                        for side in [-0.15, 0.15] {
                            let offset = |end: End| [0, 1].map(|k| end.p[k] + side * end.normal[k]);
                            out.push(Stroke { a: offset(a), b: offset(b), ..stroke });
                        }
                    } else {
                        out.push(stroke);
                    }
                }
            };
            if style.dash == 0.0 {
                for w in ends[i..=j].windows(2) {
                    quad(w[0], w[1]);
                }
            } else {
                let phase = phase(&curve[i..=j], style, set.meters);
                dashes(&ends[i..=j], style, phase, quad);
            }
            i = j;
        }
    }
    out
}

/// Cuts the run into dashes, each with a clean start and end.
fn dashes(run: &[End], style: Style, phase: f64, mut quad: impl FnMut(End, End)) {
    let period = style.dash + style.gap;
    let length = (run.len() - 1) as f64 * STEP;
    let at = |s: f64| {
        let i = ((s / STEP) as usize).min(run.len() - 2);
        let (a, b, t) = (run[i], run[i + 1], s / STEP - i as f64);
        let mix = |a: f64, b: f64| a + (b - a) * t;
        End {
            p: [mix(a.p[0], b.p[0]), mix(a.p[1], b.p[1])],
            normal: [mix(a.normal[0], b.normal[0]), mix(a.normal[1], b.normal[1])],
            alpha: mix(a.alpha, b.alpha),
        }
    };
    let mut start = -phase;
    while start < length {
        let (from, to) = (start.max(0.0), (start + style.dash).min(length));
        start += period;
        if to - from < STUB.min(style.dash) {
            continue;
        }
        // One opacity per dash: it never changes halfway along.
        let alpha = at(0.5 * (from + to)).alpha;
        let mut a = End { alpha, ..at(from) };
        let mut k = (from / STEP).floor() as usize + 1;
        while (k as f64) * STEP < to - 1e-6 {
            let b = End { alpha, ..run[k] };
            quad(a, b);
            a = b;
            k += 1;
        }
        quad(a, End { alpha, ..at(to) });
    }
}

/// Which curves are the line of a cycle lane, and whether it is broken. The
/// kerb votes beyond this band's own paint: a bay or a side street beside a
/// single band is not a strip.
fn bike_runs(curves: &[Curve], set: &Setting) -> Vec<Option<bool>> {
    let strips = set.area.filter(|_| set.rules.yellow_cycle_lanes && !set.motorway && !set.dashes.is_empty()).map_or(vec![], |area| strips(set.whole, area));
    curves.iter().enumerate().map(|(i, c)| {
        let own: Vec<f64> = shown(c).map(|l| l.mid().0).collect();
        if own.len() < 3 { return None; }
        let left = -own.iter().sum::<f64>() / own.len() as f64;
        let broken = set.dashes.iter().any(|d| d.at(left));
        let strip = strips.get(i) == Some(&true);
        (strip && broken || set.bicycles.get(i) == Some(&true)).then_some(broken)
    }).collect()
}

/// Which curves have the kerb a cycle lane's width beyond them.
fn strips(curves: &[&Curve], area: &[u8]) -> Vec<bool> {
    let mut segments = vec![];
    let ranges: Vec<_> = curves.iter().map(|c| {
        let start = segments.len();
        segments.extend(shown(c).filter(|l| STRIP.contains(&l.mid().1)));
        start..segments.len()
    }).collect();
    let flags = fitted_cycle_lanes(&segments, area);
    ranges.into_iter().map(|r| flags[r.clone()].iter().filter(|&&f| f != 0).count() * 2 > r.len()).collect()
}

/// The visible part of a curve.
fn shown(curve: &Curve) -> impl Iterator<Item = Line> + '_ {
    lines(curve).zip(curve.windows(2)).filter_map(|(line, w)| (w[0].alpha.max(w[1].alpha) >= 0.5).then_some(line))
}

#[cfg(test)]
mod tests {
    use super::*;

    const DASHED: Look = Look { style: Style { dash: 3.0, gap: 6.0, width: 0.13 }, yellow: false };

    fn line(from: f64, n: usize, x: f64, look: Look) -> Curve {
        (0..n).map(|i| Node { p: [x, from - i as f64 * STEP], dir: [0.0, -1.0], alpha: 1.0, look }).collect()
    }

    fn set(meters: f64) -> Setting<'static> {
        Setting { rules: PaintRules::default(), motorway: false, meters, area: None, dashes: &[], bicycles: &[], whole: &[] }
    }

    // Two adjacent lanes can both report the edge at x = 1.5.
    fn reports(styles: [u8; 2]) -> (Log, [ScanRef; 5]) {
        use crate::analysis::pose::PoseSample;
        use crate::log::{Lane, LanePoint};
        let mut log = Log::default();
        let scans = std::array::from_fn(|i| {
            let time = i as f64 * 0.2;
            for (side, style) in styles.into_iter().enumerate() {
                if style == 0 { continue; }
                let mut lane = Lane { ego: side == 1, styles: [0; 2], start: log.lanes.points.len() as u32, len: [0; 3] };
                lane.styles[side] = style;
                lane.len[side + 1] = 2;
                for x in [-10., 20.] {
                    log.lanes.points.push(LanePoint { x, y: -1.5, dx: 30., dy: 0. });
                }
                log.lanes.packets.stage(lane).unwrap();
            }
            log.lanes.packets.commit(time, ());
            ScanRef { time, pose: Some(PoseSample { time, ..Default::default() }), raster: 0, points: None, gap: false }
        });
        (log, scans)
    }

    #[test]
    fn only_a_persistent_shared_divider_splits_a_single_trace() {
        let (log, mut scans) = reports([5, 5]);
        let solid = Look { style: SOLID, yellow: false };
        let curve = [line(10., 50, 1.5, solid)];
        let setting = set(0.);
        let plain = paint(&curve, &setting);
        let pieces = live(&curve, &setting, &log, &scans, |s| s.shift = [s.a[0]; 2]);
        let near: Vec<_> = pieces.iter().filter(|s| s.a[1] == -8.).collect();
        assert_eq!(near.len(), 2);
        assert!(((near[0].a[0] - near[1].a[0]).abs() - 0.3).abs() < 1e-6);
        assert!(near.iter().all(|s| s.shift == [1.5; 2]));
        assert!(pieces.iter().filter(|s| s.a[1] < -22.).all(|s| s.a[0] == 1.5));

        let pair = [line(10., 50, 1.35, solid), line(10., 50, 1.65, solid)];
        assert_eq!(live(&pair, &setting, &log, &scans, |_| {}), paint(&pair, &setting));
        assert_eq!(live(&curve, &setting, &reports([0, 5]).0, &scans, |_| {}), plain);
        assert_eq!(live(&curve, &setting, &log, &scans[..2], |_| {}), plain);
        assert_eq!(live(&curve, &setting, &log, &[scans[0]; 5], |_| {}), plain);
        scans[3].gap = true;
        assert_eq!(live(&curve, &setting, &log, &scans, |_| {}), plain);
    }

    #[test]
    fn a_broken_outer_edge_needs_a_strip_before_the_kerb() {
        use crate::analysis::terrain::{COL, COUNT, SCALE, WIDTH};
        let (log, scans) = reports([0, 6]);
        let curve = [line(10., 50, 1.5, Look { style: SOLID, yellow: false })];
        let mut area = vec![0; COUNT];
        for row in area.chunks_mut(WIDTH) { row[(COL + 3. * SCALE) as usize..].fill(200); }
        let mut setting = Setting { whole: &[&curve[0]], ..set(0.) };
        setting.rules.yellow_lines = false;
        let draw = |s: &Setting| live(&curve, s, &log, &scans, |_| {});
        assert_eq!(draw(&setting), paint(&curve, &setting));
        setting.area = Some(&area);
        let pieces = draw(&setting);
        assert!(pieces.iter().all(|s| s.paint == Paint::White));
        let runs = spans(&pieces, 0.);
        assert!(runs.contains(&[6., 7.]) && runs.contains(&[8., 9.]));
        assert!(!runs.iter().any(|s| s[0] < 8. && s[1] > 7.));
        setting.rules.yellow_cycle_lanes = true;
        assert_eq!(draw(&setting), paint(&curve, &setting));
    }

    /// Paint start and end along the road, in ground coordinates.
    fn spans(pieces: &[Stroke], meters: f64) -> Vec<[f64; 2]> {
        let mut out: Vec<[f64; 2]> = vec![];
        for q in pieces {
            let [a, b] = [q.a, q.b].map(|p| meters - p[1]);
            match out.last_mut() {
                Some(l) if (l[1] - a).abs() < 1e-6 => l[1] = b,
                _ => out.push([a, b]),
            }
        }
        out
    }

    #[test]
    fn dashes_keep_their_length_and_their_place_on_the_ground() {
        for step in 0..6 {
            // The trace starts anywhere, unrelated to the dashes.
            let meters = 100.0 + step as f64 * 2.3;
            let curve = line(9.0 + 0.17 * step as f64, 100, 1.8, DASHED);
            let back: Curve = curve.iter().rev().map(|n| Node { dir: n.dir.map(|v| -v), ..*n }).collect();
            for (curve, reversed) in [(curve, false), (back, true)] {
                let now = spans(&paint(&[curve], &set(meters)), meters);
                for s in &now[1..now.len() - 1] {
                    assert!(((s[1] - s[0]).abs() - 3.0).abs() < 1e-6);
                    let start = if reversed { s[1] } else { s[0] };
                    assert!((start / 9.0 - (start / 9.0).round()).abs() < 1e-6, "{step} {reversed} {start}");
                }
            }
        }
    }

    #[test]
    fn a_line_that_starts_ahead_joins_the_same_rhythm() {
        let far = spans(&paint(&[line(-31.3, 80, 1.8, DASHED)], &set(50.0)), 50.0);
        assert!((far[1][0] / 9.0 - (far[1][0] / 9.0).round()).abs() < 1e-6);
    }

    #[test]
    fn a_local_cycle_lane_seen_in_short_dashes_outvotes_clipped_tails() {
        use crate::analysis::terrain::{COL, COUNT, ROW, SCALE, WIDTH};
        use crate::log::{model::BevPoints, BevPoint, PointGroup};
        // A kerb 1.5 m beyond the line, along so many metres of road.
        let kerb = |z: std::ops::Range<f64>| {
            let mut area = vec![0; COUNT];
            for (y, row) in area.chunks_mut(WIDTH).enumerate() {
                if z.contains(&((y as f64 - ROW) / SCALE)) { row[(COL + 3. * SCALE) as usize..].fill(200); }
            }
            area
        };
        let area = kerb(-20. ..9.);
        let whole = [line(35., 110, 1.5, DASHED), line(6., 13, -1.8, DASHED)];
        // The band draws a few metres of it.
        let mut curves = whole.clone();
        for n in &mut curves[0] {
            if n.p[1].abs() > 6. { n.alpha = 0.; }
        }
        let mut setting = set(0.);
        setting.rules.yellow_cycle_lanes = true;
        setting.area = Some(&area);
        let whole = [&whole[0], &whole[1]];
        setting.whole = &whole;
        // Solid and short dashed views of the line. A few strays are no lane.
        for (solid, short, bikes) in [(3, 0, [None; 2]), (2, 1, [Some(true), None]), (6, 1, [None; 2])] {
            let mut points = BevPoints::default();
            let views = std::iter::repeat_n((12, -150), solid).chain(std::iter::repeat_n((11, -150), short));
            for (kind, y) in views.chain([(11, 180)]) {
                let start = points.points.len() as u32;
                for k in 0..60 { points.points.push(BevPoint { x: k * 33, y, direction: 0, score: 0 }); }
                points.packets.stage(PointGroup { kind, color: 1, start, len: 60 }).unwrap();
            }
            points.packets.commit(0., ());
            let dashes = [ShortDashes::new(&points, 0..1)];
            assert_eq!(bike_runs(&curves, &Setting { dashes: &dashes, ..setting }), bikes);
            // A strip beside this band alone is a bay.
            let bay = kerb(-9. ..9.);
            assert_eq!(bike_runs(&curves, &Setting { dashes: &dashes, area: Some(&bay), ..setting }), [None; 2]);
            // A painted bicycle settles it, whatever the line looks like.
            let bicycles = Setting { dashes: &dashes, bicycles: &[false, true], ..setting };
            assert_eq!(bike_runs(&curves, &bicycles), [bikes[0], Some(true)]);
            assert_eq!(bike_runs(&curves, &Setting { bicycles: &[true, false], ..setting }), [Some(false), None]);
        }
    }

    #[test]
    fn joints_share_an_edge() {
        let solid = Look { style: Style { dash: 0.0, gap: 0.0, width: 0.13 }, yellow: false };
        let pieces = paint(&[line(0.0, 60, 1.8, solid)], &set(0.0));
        assert_eq!(pieces.len(), 59);
        for w in pieces.windows(2) {
            assert_eq!((w[0].b, w[0].normals[1]), (w[1].a, w[1].normals[0]));
        }
    }
}
