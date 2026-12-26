use super::*;

/// A painted road: lane lines at `lines` metres right of the lane
/// edges' frame, displaced by `right + yaw·d`, with noise and shadows.
struct Road {
    lines: Vec<f64>,
    right: f64,
    slope: f64,
    noise: f64,
    paint: bool,
}

impl Field for Road {
    fn luma(&self, x: f64, z: f64) -> Option<f64> {
        let d = -z;
        let mut l = 70.0;
        if self.paint {
            for line in &self.lines {
                let at = line + self.right + self.slope * d;
                l += 120.0 * (1.0 - ((x - at).abs() / 0.35).min(1.0));
            }
        }
        // Deterministic grain and a shadow band across the road.
        let h = ((x * 12.9898 + z * 78.233).sin() * 43758.5453).fract();
        l += self.noise * (h - 0.5);
        if (20.0..24.0).contains(&d) {
            l *= 0.5;
        }
        Some(l)
    }
}

fn lanes(lines: &[f64]) -> Vec<Edge> {
    lines.iter().map(|&x| line(x, 0.0, -80.0)).collect()
}

fn line(x: f64, from: f64, to: f64) -> Edge {
    Edge { points: vec![[x, from], [x, to]], painted: true }
}

#[test]
fn recover_paint_runs_without_filling_dash_gaps() {
    struct Stripes;
    impl Field for Stripes {
        fn luma(&self, x: f64, z: f64) -> Option<f64> {
            let white = matches!(-z as i32, 0..=3 | 5..=8 | 11 | 14..=18);
            Some(if white && x.abs() < 0.1 { 240. } else { 90. })
        }
    }
    let fit = Estimate { right: 0., yaw: 0., confidence: 0.75 };
    let runs = paint_runs(&Stripes, &[[0., 20.], [0., -20.]], 0., fit);
    let runs = runs.as_flattened();
    assert_eq!(&runs[24..33], &[1.; 9]);
    assert_eq!(&runs[33..38], &[0.; 5]);
    assert_eq!(&runs[38..43], &[1.; 5]);
    assert_eq!(runs[44], 0.);
}

#[test]
fn reject_pavement_and_flat_lawns_for_foliage() {
    let mut pixels = [[55, 108, 40, 255]; 64];
    let sample = |rgba: &[[u8; 4]; 64]| Luma::from_rgba(8, 8, rgba.as_flattened()).foliage(0.5, 0.5, 0.25);
    assert!(!sample(&pixels));
    pixels[18] = [26, 52, 18, 255];
    assert!(sample(&pixels));
    for pixel in pixels.iter_mut().skip(19) {
        *pixel = [149, 150, 147, 255];
    }
    assert!(!sample(&pixels));
}

#[test]
fn one_consistent_divider_can_only_refine_a_nearby_street() {
    let street = Estimate { right: 3., yaw: 0., confidence: 0.75 };
    let photo = Road { lines: vec![-1.8], right: -2.5, slope: 0., noise: 0., paint: true };
    let path = [[0., 20.], [0., -20.]];
    let fit = divider(&photo, &path, -1.8, street).unwrap();
    assert_eq!(fit.right, 2.5);
    assert_eq!(fit.yaw, street.yaw);
    assert!(divider(&photo, &path, 1.8, street).is_none());
    assert!(divider(&photo, &[[0., 6.], [0., -6.]], -1.8, street).is_none());
}

#[test]
fn finds_a_known_offset_and_yaw_through_noise() {
    let lines = vec![-5.4, -1.8, 1.8];
    let road = Road { lines: lines.clone(), right: 2.5, slope: 0.02, noise: 40.0, paint: true };
    let e = estimate(&road, &lanes(&lines)).expect("a clear road");
    assert!((e.right + 2.5).abs() < 0.3, "{e:?}");
    assert!((e.yaw - 0.02).abs() < 0.006, "{e:?}");
    assert!(e.confidence > 0.5, "{e:?}");
    let aligned = Road { right: 0.0, slope: 0.0, ..road };
    let e = estimate(&aligned, &lanes(&lines)).unwrap();
    assert!(e.right.abs() < 0.3 && e.yaw.abs() < 0.005, "{e:?}");
}

#[test]
fn matches_nearby_paint_when_the_forecast_ends_at_forty_metres() {
    let lines = vec![-5.4, -1.8, 1.8];
    let edges: Vec<_> = lines.iter().map(|&x| line(x, 0.0, -40.0)).collect();
    let road = Road { lines, right: -1.12, slope: 0., noise: 0., paint: true };
    let e = estimate(&road, &edges).expect("five nearby votes");
    assert!((e.right - 1.12).abs() < 0.04, "{e:?}");
}

#[test]
fn shared_divider_and_bright_rail_beside_a_dashed_road() {
    struct Rail;
    impl Field for Rail {
        fn luma(&self, x: f64, z: f64) -> Option<f64> {
            let line = |at: f64| (1. - (x - at).abs() / 0.22).max(0.);
            let dash = if z.rem_euclid(9.) < 3. { 35. } else { 0. };
            Some(90. + 120. * line(8.5) + 22. * line(-7.3) + dash * (line(-3.7) + line(0.)))
        }
    }
    let edges: Vec<_> = [-2.1, 2.1, -5.5, -2.12].map(|x| line(x, 24., -40.)).into();
    let e = estimate(&Rail, &edges).unwrap();
    assert!((e.right - 1.85).abs() < 0.3, "{e:?}");
    // Two dashed edges agree without the third; the rail never pairs.
    let e = estimate(&Rail, &[edges[0].clone(), edges[1].clone(), edges[3].clone()]).unwrap();
    assert!((e.right - 1.85).abs() < 0.3, "{e:?}");
}

#[test]
fn bright_outliers_do_not_steer_the_fit() {
    let mut votes: Vec<_> = (0..8).map(|i| {
        let d = 4. + 8. * f64::from(i);
        (d, 1. + 0.02 * d, 3.)
    }).collect();
    votes[0] = (4., -3., 7.);
    votes[5] = (44., 5., 7.);
    votes[6] = (52., 5., 7.);
    let e = fit(&votes).unwrap();
    assert!((e.right + 1.).abs() < 0.001 && (e.yaw - 0.02).abs() < 0.001);
}

#[test]
fn no_road_or_no_lanes_means_no_correction() {
    let lines = vec![-1.8, 1.8];
    let bare = Road { lines: lines.clone(), right: 0.0, slope: 0.0, noise: 40.0, paint: false };
    assert_eq!(estimate(&bare, &lanes(&lines)), None);
    let road = Road { paint: true, ..bare };
    assert_eq!(estimate(&road, &[]), None);
    // Lanes only close to the car span too little road.
    let short: Vec<_> = lines.iter().map(|&x| line(x, 0.0, -20.0)).collect();
    assert_eq!(estimate(&road, &short), None);
    // Beyond the bounds: no answer rather than a wrong one.
    let far = Road { right: 12.0, ..road };
    assert!(estimate(&far, &lanes(&lines)).is_none_or(|e| e.right.abs() <= MAX_LATERAL));
}

/// Fields and trees: blobs at random scales, no lines along the road.
struct Clutter(f64);

impl Field for Clutter {
    fn luma(&self, x: f64, z: f64) -> Option<f64> {
        let k = self.0;
        let blobs = (x * 0.9 + k).sin() * (z * 0.7 - k).cos() + 0.5 * (x * 2.3 - z * 1.1 + 3.0 * k).sin();
        let h = ((x * 12.9898 + z * 78.233 + k).sin() * 43758.5453).fract();
        Some(100.0 + 40.0 * blobs + 30.0 * (h - 0.5))
    }
}

#[test]
fn clutter_and_dashes() {
    let lines = vec![-5.4, -1.8, 1.8];
    // Off-road texture never snaps.
    for k in 0..12 {
        assert_eq!(estimate(&Clutter(k as f64 * 0.37), &lanes(&lines)), None, "seed {k}");
    }
    // A dashed middle line (6 m on, 12 m off) between solid edges.
    struct Dashed(Road);
    impl Field for Dashed {
        fn luma(&self, x: f64, z: f64) -> Option<f64> {
            let at = -1.8 + self.0.right;
            let dash = if (-z).rem_euclid(18.0) < 6.0 { 120.0 * (1.0 - ((x - at).abs() / 0.35).min(1.0)) } else { 0.0 };
            self.0.luma(x, z).map(|l| l + dash)
        }
    }
    let road = Road { lines: vec![-5.4, 1.8], right: -1.5, slope: 0.0, noise: 30.0, paint: true };
    let e = estimate(&Dashed(road), &lanes(&lines)).expect("dashes");
    assert!((e.right - 1.5).abs() < 0.3, "{e:?}");
}

/// Aligned two-lane road with a bright 1.6 m concrete strip beside it
/// and a light verge: wide bright bands are not paint.
struct Verge;

impl Field for Verge {
    fn luma(&self, x: f64, z: f64) -> Option<f64> {
        let mut l = 70.0;
        for line in [-1.8, 1.8] {
            l += 60.0 * (1.0 - ((x - line).abs() / 0.3).min(1.0));
        }
        if (4.0..5.6).contains(&x) {
            l += 110.0;
        }
        if !(-2.5..=5.6).contains(&x) {
            l = 90.0;
        }
        let h = ((x * 12.9898 + z * 78.233).sin() * 43758.5453).fract();
        Some(l + 20.0 * (h - 0.5))
    }
}

#[test]
fn kerbs_and_concrete_strips_are_not_paint() {
    let e = estimate(&Verge, &lanes(&[-1.8, 1.8])).expect("the painted edges");
    assert!(e.right.abs() < 0.2 && e.yaw.abs() < 0.003, "{e:?}");
}

#[test]
fn a_kerb_never_pulls_the_road_a_lane_over() {
    // Two-lane road, aligned: centre line at −1.8, opposite edge at
    // −5.4, our kerb at 1.8 unpainted with grass beyond. Voting with
    // the kerb put the car on the opposite lane (right = 3.6).
    let road = Road { lines: vec![-5.4, -1.8], right: 0.0, slope: 0.0, noise: 30.0, paint: true };
    let edges = vec![line(-1.8, 0.0, -80.0), Edge { painted: false, ..line(1.8, 0.0, -80.0) }];
    assert!(estimate(&road, &edges).is_none_or(|e| e.right.abs() < 0.3), "{:?}", estimate(&road, &edges));
}

#[test]
fn a_bright_road_edge_a_lane_over_loses_to_gps() {
    // A solid road edge at −7 m, a faint dashed
    // divider at −3.3 m and no visible paint on our right edge. A
    // lane over, both our edges find a line (0.65 m apart in width).
    struct Scene;
    impl Field for Scene {
        fn luma(&self, x: f64, z: f64) -> Option<f64> {
            let line = |at: f64, w: f64| (1. - (x - at).abs() / w).max(0.);
            let dash = if z.rem_euclid(9.) < 3. { 60. } else { 0. };
            let h = ((x * 12.9898 + z * 78.233).sin() * 43758.5453).fract();
            Some(90. + 60. * line(-7., 0.3) + dash * line(-3.3, 0.4) + 10. * (h - 0.5))
        }
    }
    let edges = vec![line(-2.2, 24., -40.), line(2.15, 24., -40.)];
    let e = estimate(&Scene, &edges);
    assert!(e.is_none_or(|e| (e.right - 1.1).abs() < 0.4), "{e:?}");
}

#[test]
fn one_edge_never_aligns() {
    let road = Road { lines: vec![-1.8, 1.8], right: 0.0, slope: 0.0, noise: 10.0, paint: true };
    assert_eq!(estimate(&road, &[line(-1.8, 0.0, -80.0)]), None);
}

#[test]
fn a_lane_over_leaves_an_edge_off_paint() {
    let road = Road { lines: vec![-1.8, 1.8], right: 0.0, slope: 0.0, noise: 30.0, paint: true };
    let (a, b) = (line(-1.8, 0.0, -80.0), line(1.8, 0.0, -80.0));
    let edges = [a.points.as_slice(), b.points.as_slice()];
    let at = |right| Estimate { right, yaw: 0.0, confidence: 1.0 };
    assert_eq!(painted(&road, &edges, at(0.0)), 2);
    // A lane over, one edge keeps a line and the other lies on asphalt or grass.
    assert_eq!(painted(&road, &edges, at(-3.6)), 1);
    assert_eq!(painted(&road, &edges, at(3.6)), 1);
}

#[test]
fn luma_samples_bilinearly_inside_only() {
    let l = Luma::from_rgba(2, 2, &[0, 0, 0, 255, 255, 255, 255, 255, 0, 0, 0, 255, 255, 255, 255, 255]);
    assert_eq!(l.data, vec![0, 255, 0, 255]);
    assert!((l.sample(0.5, 0.5).unwrap() - 127.5).abs() < 1.0);
    assert_eq!(l.sample(0.0, 0.0), Some(0.0));
    assert_eq!(l.sample(1.2, 0.5), None);
}
