use super::*;

const SOLID: Style = Style { dash: 0.0, gap: 0.0, width: 0.13 };

fn polyline(points: &[[f64; 2]], style: Style) -> Vec<Line> {
    points.windows(2).map(|w| {
        let [dx, dz] = unit(w[0], w[1]);
        Line { x: w[0][0], z: w[0][1], dx, dz, length: dist(w[0], w[1]), width: style.width, dash: style.dash, gap: style.gap, yellow: false, weight: 1.0 }
    }).collect()
}

fn sources(scans: Vec<Vec<Line>>) -> Vec<Source> {
    scans.iter().enumerate().map(|(i, l)| Source {
        scan: Rc::new(Traced::new(l)),
        place: Relative::default(),
        back: Relative::default(),
        weight: 0.9f64.powi(i as i32),
        trail: false,
    }).collect()
}

/// Repeatable noise in ±1.
fn noise(i: usize) -> f64 {
    ((i as f64 * 12.9898).sin() * 43758.5453).fract()
}

fn turn(c: &Curve) -> f64 {
    c.windows(2).map(|w| (w[0].dir[0] * w[1].dir[1] - w[0].dir[1] * w[1].dir[0]).abs()).fold(0.0, f64::max)
}

#[test]
fn a_noisy_line_becomes_smooth_and_stays_on_the_observations() {
    for radius in [12.0, 40.0, 1e6] {
        let at = |s: f64, off: f64| {
            let a = s / radius;
            [2.0 + radius * (1.0 - a.cos()) + off * a.cos(), -radius * a.sin() + off * a.sin()]
        };
        let n = if radius < 20.0 { 50 } else { 160 };
        let scans: Vec<_> = (0..5).map(|k| polyline(&(0..n).map(|i| at(i as f64 * 0.33, 0.06 * noise(i + 1000 * k))).collect::<Vec<_>>(), SOLID)).collect();
        let curves = fit(sources(scans.clone()));
        assert_eq!(curves.len(), 1, "{radius}");
        let c = &curves[0];
        // A tangent turns by STEP / radius per node.
        assert!(turn(c) < STEP / radius * 1.5 + 0.012, "{radius} {}", turn(c));
        let field = Field::new(scans[0].iter().map(|l| Seg { a: [l.x, l.z], dir: [l.dx, l.dz], length: l.length }).collect());
        for q in &c[1..c.len() - 1] {
            let near = q.p[0].hypot(q.p[1]) < 20.0;
            let (d, _) = field.at(q.p, q.dir, 1.0).expect("on the line");
            assert!(!near || d.abs() <= 0.12, "{radius} {d}");
        }
    }
}

#[test]
fn persistence_weights_location_and_style_without_changing_coverage() {
    let dashed = Style { dash: 3.0, gap: 6.0, width: 0.13 };
    let scan = |x, style, weight| {
        let mut lines = polyline(&[[x, -5.0], [x, -6.0], [x, -7.0]], style);
        for l in &mut lines { l.weight = weight; }
        lines
    };
    let sources = sources(vec![scan(1.8, SOLID, 0.35), scan(1.88, dashed, 1.0)]);
    let mut piece = [5., 6., 7.].map(|d| Sample {
        p: [1.8, -d], seen: 0., by: 0, look: Look { style: SOLID, yellow: false },
    });
    pool(&mut piece, &sources);
    for s in piece {
        assert_eq!(s.seen, 1.0);
        assert_eq!(s.look.style, dashed);
        assert!((1.84..1.88).contains(&s.p[0]));
    }
}

#[test]
fn only_evenly_spaced_double_lines_survive_pooling() {
    let line = |slope: f64| (0..24).map(|i| Node {
        p: [0.32 - slope * f64::from(i), -f64::from(i)], dir: [0., -1.], alpha: 1.,
        look: Look { style: SOLID, yellow: false },
    }).collect::<Curve>();
    let mut main = line(0.);
    for n in &mut main { n.p[0] = 0.; }
    for (slope, count) in [(0., 2), (0.006, 1), (0.02, 1)] {
        let mut curves = vec![main.clone(), line(slope)];
        prune(&mut curves, &[]);
        assert_eq!(curves.len(), count);
    }
}

#[test]
fn a_distant_merge_cannot_erase_a_measured_parallel_run() {
    let stripe = |x| (0..=82).map(|i| Node {
        p: [x, -f64::from(i)], dir: [0., -1.], alpha: 1.,
        look: Look { style: SOLID, yellow: false },
    }).collect::<Curve>();
    let lines = |x| polyline(&(3..=23).map(|i| [x, -f64::from(i)]).collect::<Vec<_>>(), SOLID);
    let both = [lines(1.8), lines(3.2)].concat();
    let kept = |other| {
        let mut curves = vec![stripe(1.8), stripe(3.2)];
        prune(&mut curves, &sources(vec![both.clone(), other]));
        curves
    };
    assert_eq!(kept(lines(1.8)).len(), 1);
    let pair = kept(both.clone());
    assert_eq!(pair.len(), 2);
    assert_eq!(pair[0], stripe(1.8));
    assert!(pair[1].len() > over(12.));
    assert!(pair[1].iter().all(|n| n.p[0] == 3.2 && (-24. ..=-2.).contains(&n.p[1])));
    assert_eq!(pair[1][0].alpha, 0.);
}

#[test]
fn a_line_keeps_the_dashes_it_had_ahead() {
    let dashed = Style { dash: 3.0, gap: 6.0, width: 0.13 };
    let part = |from: i32, to: i32, style| polyline(&(from..=to).map(|i| [1.8, -f64::from(i) * 0.5]).collect::<Vec<_>>(), style);
    // The newest scan reads what it has passed as solid. The one from
    // further back still had it ahead.
    let newest = [part(-32, 0, SOLID), part(0, 12, dashed)].concat();
    let mut all = sources(vec![newest, part(-4, 40, dashed)]);
    (all[1].place.dz, all[1].back.dz) = (14.0, -14.0);
    let curves = fit(all);
    assert!(curves[0].len() > 18 && curves[0].iter().all(|n| n.look.style == dashed));
}

#[test]
fn a_branch_starts_on_the_line_it_parts_from() {
    let line = |x: &dyn Fn(f64) -> f64, from: i32, to: i32| {
        let p = |i: i32| [x(f64::from(i)), -f64::from(i)];
        (from..=to).map(|i| Node { p: p(i), dir: unit(p(i - 1), p(i + 1)), alpha: 1., look: Look { style: SOLID, yellow: false } }).collect::<Curve>()
    };
    let main = line(&|_| 1.8, 0, 60);
    // Seen apart from half a metre on, driving towards or away from it.
    let branch = line(&|m| 1.8 - 0.008 * (m - 12.).powi(2), 20, 45);
    let back: Curve = branch.iter().rev().map(|n| Node { dir: n.dir.map(|v| -v), ..*n }).collect();
    for branch in [branch, back] {
        let mut curves = vec![main.clone(), branch.clone()];
        weld(&mut curves);
        assert!(curves[0] == main);
        let nearest = curves[1].iter().map(|n| (n.p[0] - 1.8).abs()).fold(f64::INFINITY, f64::min);
        assert!(nearest < 0.02 && curves[1].len() > branch.len() + 4, "{nearest}");
        assert!(turn(&curves[1]) < 0.05, "{}", turn(&curves[1]));
    }
    // A double line, a crossing and a short trace whose proposed join
    // would be longer than the entire trace stay as they are.
    for other in [
        line(&|_| 1.2, 20, 45),
        line(&|m| 1.8 - 0.4 * (m - 20.), 20, 45),
        line(&|m| 2.5 + 0.065 * (m - 20.), 20, 28),
    ] {
        let mut curves = vec![main.clone(), other.clone()];
        weld(&mut curves);
        assert!(curves[1] == other);
    }
}

#[test]
fn duplicates_and_lone_fragments_disappear() {
    let main = |x: f64| polyline(&(0..60).map(|i| [x, -(i as f64) * 0.5]).collect::<Vec<_>>(), SOLID);
    let mut newest = main(1.8);
    // A ghost 0.6 m beside the line and a stray 3 m fragment, seen once.
    newest.extend(polyline(&(0..12).map(|i| [2.4, -5.0 - i as f64 * 0.5]).collect::<Vec<_>>(), SOLID));
    newest.extend(polyline(&(0..7).map(|i| [7.0 + i as f64 * 0.5, -9.0]).collect::<Vec<_>>(), SOLID));
    let curves = fit(sources(vec![newest.clone(), main(1.85), main(1.75), main(1.8)]));
    assert_eq!(curves.len(), 1);
    assert!(curves[0].iter().all(|n| (n.p[0] - 1.8).abs() < 0.06));
    // However long, one scan of several is not enough.
    let far = polyline(&(0..40).map(|i| [-6.0, -20.0 - i as f64 * 0.5]).collect::<Vec<_>>(), SOLID);
    let curves = fit(sources(vec![[main(1.8), far].concat(), main(1.85), main(1.75), main(1.8)]));
    assert_eq!(curves.len(), 1);
    // A second observation keeps a short line, such as a stop line.
    let curves = fit(sources(vec![newest.clone(), newest, main(1.85), main(1.75)]));
    assert!(curves.iter().any(|c| c.iter().all(|n| (n.p[1] + 9.0).abs() < 0.01)));
}

#[test]
fn the_trail_behind_continues_without_a_step() {
    // On a bend, scans taken 15 and 30 m back are registered 0.5 m and
    // a degree off. The recent ones end 17 m behind the car.
    let radius = 25.0;
    let at = |s: f64| [radius - (radius + 1.8) * (s / radius).cos(), (radius + 1.8) * (s / radius).sin()];
    let arc = |from: f64, to: f64, off: f64, turn: f64| {
        let n = ((to - from) / 0.34) as usize;
        polyline(&(0..=n).map(|i| {
            let p = at(from + (to - from) * i as f64 / n as f64);
            [p[0] + off + turn * p[1], p[1] - turn * p[0]]
        }).collect::<Vec<_>>(), SOLID)
    };
    let recent = |i: i32| Source { scan: Rc::new(Traced::new(&arc(-30.0, 20.0, 0.0, 0.0))), place: Relative::default(), back: Relative::default(), weight: 0.88f64.powi(i), trail: false };
    // Its own frame lies `back` metres behind, so it sees further back.
    let older = |back: f64, off: f64, turn: f64| {
        let local: Vec<_> = arc(-30.0, 34.0, off, turn).into_iter().map(|l| Line { z: l.z - back, ..l }).collect();
        Source {
            scan: Rc::new(Traced::new(&local)),
            place: Relative { dz: back, ..Relative::default() },
            back: Relative { dz: -back, ..Relative::default() },
            weight: 0.5,
            trail: true,
        }
    };
    let mut all: Vec<_> = (0..5).map(recent).collect();
    all.extend([older(15.0, 0.5, 0.017), older(30.0, -0.3, -0.01)]);
    let curves = fit(all);
    let line = curves.iter().max_by_key(|c| c.len()).unwrap();
    let far = line.iter().map(|n| n.p[1]).fold(f64::MIN, f64::max);
    assert!(far > 22.0, "{far}");
    // One line past the handover.
    let spans: Vec<_> = curves.iter().map(|c| (c[0].p, c[c.len() - 1].p)).collect();
    assert_eq!(curves.len(), 1, "{spans:.1?}");
    // Half a metre and a degree ease in over a few metres, without a kink.
    assert!(turn(line) < STEP / radius * 2.2, "{}", turn(line));
    // The evidence beside the car hasn't moved.
    for n in line.iter().filter(|n| n.p[1].abs() < 8.0) {
        assert!(((n.p[0] - radius).hypot(n.p[1]) - radius - 1.8).abs() < 0.05);
    }
}

#[test]
fn a_patchy_stop_line_seen_by_three_scans_stays() {
    let bar = |a: usize, b: usize| polyline(&(a..=b).map(|i| [-1.5 + i as f64 * 0.34, -15.0]).collect::<Vec<_>>(), SOLID);
    // As recorded: one scan traces it whole, the others a metre each.
    let patchy = |parts: [Vec<Line>; 3]| {
        let [a, b, c] = parts;
        fit(sources(vec![a, vec![], b, c, vec![]]))
    };
    assert_eq!(patchy([bar(0, 3), bar(0, 9), bar(5, 8)]).len(), 1);
    assert!(patchy([vec![], bar(0, 9), vec![]]).is_empty());
}

#[test]
fn a_missing_scan_or_row_leaves_no_hole() {
    let part = |a: usize, b: usize| polyline(&(a..b).map(|i| [-1.7, -(i as f64) * 0.5]).collect::<Vec<_>>(), SOLID);
    // Every scan misses 3 m; the newest also misses the last stretch.
    let holed = || [part(0, 30), part(36, 80)].concat();
    let curves = fit(sources(vec![[part(0, 30), part(36, 50)].concat(), holed(), holed()]));
    assert_eq!(curves.len(), 1);
    let ends = [curves[0][0].p[1], curves[0][curves[0].len() - 1].p[1]];
    assert!(ends[0].min(ends[1]) < -38.0 && ends[0].max(ends[1]) > -0.5);
    // Both ends ease out.
    assert!(curves[0][0].alpha < 0.3 && curves[0][curves[0].len() / 4].alpha > 0.9);
}
