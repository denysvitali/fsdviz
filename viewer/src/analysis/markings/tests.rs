use super::*;

fn pts(samples: &[[i32; 3]]) -> Vec<BevPoint> {
    samples.iter().map(|&[x, y, d]| BevPoint { x: x as i16, y: y as i16, direction: d as i16, score: 0 }).collect()
}
fn lines(samples: &[[i32; 3]]) -> Vec<[f64; 4]> {
    let mut out = vec![];
    markings(&pts(samples), |s, _| out.push(s));
    out
}
fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 0.005
}

#[test]
fn connects_scan_rows_along_each_marking_without_bridging_lanes() {
    let s = lines(&[[100, 150, 3141], [100, -150, 3141], [67, 150, 3141], [67, -150, 3141], [34, 150, 3141], [34, -150, 3141]]);
    assert_eq!(s.len(), 4);
    for [x, z, x2, z2] in s {
        assert!(close(x, x2));
        assert!(close(z2 - z, -0.33));
    }
}

#[test]
fn leaves_gaps_and_rejects_cross_traffic_even_in_the_same_cell() {
    assert!(lines(&[[0, 0, 0], [40, 0, 1571], [200, 0, 0]]).is_empty());
}

#[test]
fn connects_horizontal_markings_that_cross_the_ego_axis() {
    let s = lines(&[[0, 34, 1571], [0, 0, 1571], [0, -34, 1571]]);
    assert_eq!(s.len(), 2);
    for [x, z, x2, z2] in s {
        assert!(close(z, z2));
        assert!(close(x2 - x, 0.34));
    }
}

#[test]
fn smooths_a_one_cell_lateral_quantization_error() {
    let s = lines(&[[100, 0, 3141], [67, 0, 3141], [34, 33, 3141], [0, 0, 3141], [-33, 0, 3141]]);
    assert_eq!(s.len(), 4);
    for [x, _, end_x, _] in s {
        assert!((end_x - x).abs() < 0.12);
    }
}

#[test]
fn weak_returns_pull_less_without_removing_a_line() {
    let trace = |score| {
        let mut samples = pts(&[[0, 0, 0], [33, 10, 0], [66, 0, 0]]);
        samples[1].score = score;
        trace_lines([(12, 1, samples.as_slice())])
    };
    let neutral = trace(0);
    assert_eq!(neutral, trace(255));
    assert_eq!(neutral, trace(u16::MAX));
    let weak = trace(100);
    assert_eq!(weak.len(), 2);
    assert!(weak.iter().zip(neutral).all(|(a, b)| a.x.abs() < b.x.abs() && a.weight < b.weight));

    let mut crossing = pts(&[[0, 34, 1571], [0, 0, 1571], [0, -34, 1571]]);
    for p in &mut crossing { p.score = 90; }
    assert_eq!(trace_lines([(12, 1, crossing.as_slice())]).len(), 2);
}

#[test]
fn draws_each_interval_once_across_duplicates_and_reversed_tangents() {
    let s = lines(&[[100, 0, 3141], [67, 0, 3141], [67, 0, 3141], [34, 0, 0], [0, 0, 0]]);
    assert_eq!(s.len(), 3);
    let mut lo: Vec<i64> = s.iter().map(|[_, z, _, e]| (100.0 * z.min(*e)).round() as i64).collect();
    lo.sort();
    assert_eq!(lo, [-100, -67, -34]);
}

#[test]
fn eases_a_14_cm_lateral_raster_step() {
    let samples: Vec<[i32; 3]> = (0..25).map(|i| [33 * i, if i < 12 { -174 } else { -160 }, 3141]).collect();
    let s = lines(&samples);
    assert_eq!(s.len(), 24);
    for [x, _, x2, _] in &s {
        assert!((x2 - x).abs() < 0.018);
    }
    assert!(close(s[0][0], 1.74));
    assert!(close(s[23][2], 1.6));
}

#[test]
fn preserves_a_constant_radius_turn() {
    let samples: Vec<[i32; 3]> = (0..25)
        .map(|i| {
            let a = (i - 12) as f64 * 0.033;
            [js_round(1000.0 * a.sin()) as i32, js_round(1000.0 * (1.0 - a.cos())) as i32, js_round(1000.0 * a) as i32]
        })
        .collect();
    let s = lines(&samples);
    assert_eq!(s.len(), 24);
    for [x, z, _, _] in s {
        assert!(((10.0 + x).hypot(z) - 10.0).abs() < 0.01);
    }
}

#[test]
fn retains_both_parallel_stripes_in_one_row() {
    let rows: Vec<[i32; 3]> = [0, 33, 67, 100].iter().flat_map(|&x| [[x, 0, 0], [x, 30, 0]]).collect();
    let s = lines(&rows);
    assert_eq!(s.len(), 6);
    assert_eq!(s.iter().filter(|l| l[0].abs() < 0.01).count(), 3);
    assert_eq!(s.iter().filter(|l| (l[0] + 0.3).abs() < 0.01).count(), 3);
}

#[test]
fn clips_dashes_at_the_same_boundary_both_ways() {
    for start in [2.75, 2.91, 2.999] {
        let end = start + 0.33;
        let f = dash_interval(start, end, 3.0, 3.0).unwrap();
        let r = dash_interval(end, start, 3.0, 3.0).unwrap();
        assert!((start + f[1] * 0.33 - 3.0).abs() < 1e-9);
        assert!((end - r[0] * 0.33 - 3.0).abs() < 1e-9);
    }
    assert_eq!(dash_interval(-6.5, -5.5, 3.0, 3.0), Some([0.5, 1.0]));
    assert_eq!(dash_interval(-3.0, -2.8, 3.0, 3.0), None);
    assert_eq!(dash_interval(-3.0, -3.3, 3.0, 3.0), Some([0.0, 1.0]));
    assert_eq!(dash_interval(3.1, 3.0, 3.0, 3.0), None);
}

#[test]
fn keeps_a_missing_sample_on_a_paired_stripe_from_bending() {
    let rows: Vec<[i32; 3]> = [0, 33, 66, 99, 132]
        .iter()
        .flat_map(|&x| if x == 66 { vec![[x, 0, 0]] } else { vec![[x, 0, 0], [x, 27, 0]] })
        .collect();
    let s = lines(&rows);
    assert_eq!(s.len(), 7);
    for [x, _, end, _] in s {
        assert!(close(end, x));
    }
}

#[test]
fn styles_and_colours_independently_and_skips_crossing_boundaries() {
    let group = pts(&[[0, 0, 0], [-33, 0, 0]]);
    let kinds = [10u8, 11, 12, 13, 14, 16, 19, 20, 99];
    let paint =
        trace_lines(kinds.iter().map(|&k| (k, if k == 10 || k == 19 { 2 } else { 1 }, group.as_slice())));
    let got: Vec<(f64, bool)> = paint.iter().map(|p| (p.dash, p.yellow)).collect();
    assert_eq!(got, [(3.0, true), (1.5, false), (0.0, false), (0.0, false), (0.0, true), (0.0, false)]);
    assert!(paint[1].width > paint[0].width);
    assert_eq!(dash_interval(1.25, 1.75, paint[1].dash, paint[1].dash), Some([0.0, 0.5]));
    assert_eq!(dash_interval(1.75, 1.25, paint[1].dash, paint[1].dash), Some([0.5, 1.0]));
}

fn line(x: f64, z: f64, dx: f64, dz: f64, length: f64, dash: f64) -> Line {
    Line { x, z, dx, dz, length, width: 0.13, dash, gap: dash, yellow: false, weight: 1.0 }
}

#[test]
fn matches_a_rotated_scan_and_leaves_unmatched_paint() {
    let p = line(0.0, 0.0, 0.0, 1.0, 0.5, 0.0);
    let rotated = line(2.0, 1.0, -1.0, 0.0, 0.5, 0.0);
    let m = LineMatch::new(&[rotated], Relative { c: 0.0, s: 1.0, dx: -0.88, dz: 2.0 });
    assert!(close(m.correction(&p, 0.25).unwrap(), 0.12));
    assert_eq!(m.correction(&p, 0.6), None);
    assert_eq!(m.correction(&Line { yellow: true, ..p }, 0.25), None);
    assert_eq!(m.correction(&Line { dx: 1.0, dz: 0.0, ..p }, 0.0), None);
    assert_eq!(m.correction(&Line { x: 0.7, ..p }, 0.25), None);
}

#[test]
fn chooses_the_closer_of_two_adjacent_stripes() {
    let p = line(0.0, 0.0, 0.0, 1.0, 0.5, 3.0);
    let m = LineMatch::new(&[Line { x: 0.27, ..p }, Line { x: -0.05, z: 0.5, dz: -1.0, ..p }], Relative::default());
    assert!(close(m.correction(&p, 0.25).unwrap(), -0.05));
    assert!(close(m.correction(&Line { x: 0.23, ..p }, 0.25).unwrap(), 0.04));
}

#[test]
fn rear_paint_joins_the_front_lines_at_the_seam() {
    // The rear scan's registration puts its lines 0.6 m right of the
    // front slot's (and one colour class off): beyond a pair's reach.
    // Traced lines are short segments, bucketed by their midpoints.
    let front: Vec<_> = (0..6).flat_map(|k| [-1.8, 1.8].map(|x| line(x, f64::from(k), 0., 1., 1., 0.))).collect();
    let rear = [Line { x: -1.2, z: 1.5, length: 3., yellow: true, ..front[0] }, Line { x: 2.4, z: 1.5, length: 3., ..front[1] }];
    let drawn = strokes(&rear, None, PaintRules { yellow_lines: false, ..PaintRules::default() }, false, 0., None, false);
    let pair = LineMatch::new(&front, Relative::default());
    assert_eq!(pair.correction(&rear[1], 1.), None);
    let seam = LineMatch::new(&front, Relative::default()).reach(SEAM_REACH).any_colour(true);
    for (s, join) in drawn.iter().zip(seams(&drawn, &seam)) {
        for (end, p) in [s.a, s.b].into_iter().enumerate() {
            let d = join[end].expect("matched");
            let x = p[0] + s.normals[end][0] * d;
            assert!((x.abs() - 1.8).abs() < 1e-6, "{x}");
        }
    }
    // A stripe without a counterpart stays where its scan put it.
    let lone = strokes(&[Line { x: 5.0, ..rear[1] }], None, PaintRules::default(), false, 0., None, false);
    assert_eq!(seams(&lone, &seam), [[None, None]]);
}

#[test]
fn only_paint_missing_from_the_other_scan_fades() {
    let left = line(-1.8, 0., 0., 1., 0.5, 0.);
    let right = Line { x: 1.8, ..left };
    let both = [left, right];
    let draw = |other| strokes(&both, None, PaintRules::default(), false, 0., other, true);
    let solo = draw(None);
    let matched = LineMatch::new(&[left], Relative::default());
    let changed = draw(Some(&matched));
    assert_eq!(changed[0], solo[0]); // Zero correction is still a match.
    assert_eq!(changed[1].fade, [1.; 2]);
    assert_eq!(solo[1].fade, [0.; 2]);
    let replay = strokes(&both, None, PaintRules::default(), false, 0., Some(&matched), false);
    assert_eq!(replay, solo);
    let overlap = LineMatch::new(&[Line { z: 0.25, ..right }], Relative::default());
    assert_eq!(draw(Some(&overlap))[1], solo[1]);
}

#[test]
fn fading_segments_share_one_edge_even_with_reversed_tangents() {
    let a = line(1.8, 0., 0., 1., 0.5, 0.);
    let angle = 0.18_f64;
    let (s, c) = angle.sin_cos();
    let matcher = LineMatch::new(&[], Relative::default());
    for reverse in [false, true] {
        let b = if reverse {
            line(1.8 + s, 0.5 + c, -s, -c, 1., 0.)
        } else {
            line(1.8, 0.5, s, c, 1., 0.)
        };
        let segments = strokes(&[a, b], None, PaintRules::default(), false, 0., Some(&matcher), true);
        let first = segments[0].corners(0.35);
        let second = segments[1].corners(0.35);
        for (j, k) in if reverse { [(2, 3), (3, 2)] } else { [(2, 0), (3, 1)] } {
            for axis in 0..2 {
                assert!((first[j][axis] - second[k][axis]).abs() < 1e-9);
            }
        }
    }
}

#[test]
fn dash_intervals_support_unequal_paint_and_gaps() {
    assert_eq!(dash_interval(1.0, 2.0, 3.0, 6.0), Some([0.0, 1.0]));
    assert_eq!(dash_interval(4.0, 8.0, 3.0, 6.0), None);
    assert_eq!(dash_interval(2.0, 4.0, 3.0, 6.0), Some([0.0, 0.5]));
    assert_eq!(dash_interval(8.0, 10.0, 3.0, 6.0), Some([0.5, 1.0]));
    assert_eq!(dash_interval(-7.0, -5.0, 3.0, 6.0), Some([0.0, 0.5]));
}

fn lane(x: f64) -> Line {
    line(x, -10.0, 0.0, -1.0, 1.0, 0.0)
}
fn area(paved: impl Fn(f64) -> bool) -> Vec<u8> {
    let mut a = vec![0u8; COUNT];
    for v in 0..HEIGHT {
        for u in 0..WIDTH {
            if !paved(u as f64) {
                a[v * WIDTH + u] = 200;
            }
        }
    }
    a
}

#[test]
fn a_narrow_paved_strip_before_the_kerb_is_a_cycle_lane() {
    // Drivable everywhere except beyond 5 m left (x < -5).
    let a = area(|u| u >= js_round(COL - 5.0 * SCALE));
    assert_eq!(cycle_lanes(&[lane(-3.5), lane(-1.5), lane(1.7)], &a, None), [1, 0, 0]);
    assert_eq!(cycle_lanes(&[lane(-3.5), lane(-4.7)], &a, None), [0, 0]);
}

#[test]
fn mirrors_a_cycle_lane_across_the_centre_line() {
    let a = area(|u| (COL - 8.0 * SCALE..=COL + 3.0 * SCALE).contains(&u));
    assert_eq!(cycle_lanes(&[lane(-4.8), lane(-1.7), lane(1.5)], &a, None), [1, 0, 1]);
    assert_eq!(cycle_lanes(&[lane(-4.8), lane(-1.7)], &a, None), [0, 0]);
}

#[test]
fn registers_live_lines_into_the_scan_raster() {
    let a = area(|u| u >= js_round(COL - 5.0 * SCALE));
    let shift = Relative { c: 1.0, s: 0.0, dx: -2.0, dz: 0.0 };
    assert_eq!(cycle_lanes(&[lane(-1.5), lane(0.5)], &a, Some(shift)), [1, 0]);
    assert_eq!(cycle_lanes(&[lane(-1.5), lane(0.5)], &a, None), [0, 0]);
}

#[test]
fn strokes_clip_dashes_restyle_cycle_lanes_and_pick_colours() {
    let rules = PaintRules { yellow_lines: false, yellow_crossings: true, yellow_cycle_lanes: true };
    let solid = Line { yellow: true, ..lane(1.0) };
    // Phased by world position: z − meters runs from -11.5 to -12.5, a gap
    // of the 3/6 dash but half on the 1.5/3 cycle dash [-13.5, -12).
    let dashed = Line { dash: 3.0, gap: 6.0, ..lane(-1.0) };
    let s = strokes(&[solid, dashed, lane(-3.0)], Some(&[0, 0, 1]), rules, false, 1.5, None, false);
    assert_eq!(s.len(), 2);
    assert_eq!(s[0].paint, Paint::White);
    assert!((s[0].a[1] + 9.985).abs() < 1e-9 && (s[0].b[1] + 11.015).abs() < 1e-9);
    assert_eq!(s[1].paint, Paint::Yellow);
    assert_eq!(s[1].width, CYCLE_LINE.width);
    assert!((s[1].a[1] + 10.5).abs() < 1e-9 && (s[1].b[1] + 11.015).abs() < 1e-9);
    let motorway = strokes(&[solid, dashed], Some(&[1, 0]), rules, true, 4.0, None, false);
    assert_eq!(motorway.len(), 2);
    assert_eq!(motorway[0].paint, Paint::White);
    assert_eq!(motorway[1].width, 0.15);
    let yellow = PaintRules { yellow_lines: true, ..rules };
    assert_eq!(strokes(&[solid], None, yellow, false, 0.0, None, false)[0].paint, Paint::Yellow);
    let c = s[0].corners(1.0);
    assert!(((c[0][0] - c[1][0]).abs() - 0.13).abs() < 1e-9);
}
