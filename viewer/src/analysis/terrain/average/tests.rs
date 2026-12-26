use super::*;
use crate::analysis::terrain::tests::{raster, recording};

#[test]
fn translated_scan_includes_the_last_texel_and_weights_empty_paint() {
    let mut src = vec![0; COUNT];
    src[COUNT - 1] = 255;
    let shift = Relative { c: 1., s: 0., dx: 1. / SCALE, dz: 1. / SCALE };
    let (mut sum, mut weights) = (vec![1.; COUNT], vec![2.; COUNT]);
    accumulate(&src, &shift, 0.5, &mut sum, &mut weights);
    for i in 0..COUNT {
        let covered = i % WIDTH < WIDTH - 1 && i / WIDTH < HEIGHT - 1;
        assert_eq!(weights[i], if covered { 2.5 } else { 2. });
        assert_eq!(sum[i], if i == COUNT - WIDTH - 2 { 128.5 } else { 1. });
    }
}

#[test]
fn a_turned_scan_warps_to_within_a_level_of_exact_bilinear_sampling() {
    let src: Vec<u8> = (0..COUNT).map(|i| (127.0 + 60.0 * ((i % WIDTH) as f64 / 9.0).sin() + 60.0 * ((i / WIDTH) as f64 / 7.0).cos()) as u8).collect();
    // Also so little that most of a row steps from texel to texel.
    for (yaw, dx, dz) in [(0.0, 0.4, -7.3), (0.0, -2.0, 5.0), (0.002, 0.3, -2.7), (-0.03, -0.6, -1.9), (0.2, 3.0, 5.0), (-1.4, -9.0, 20.0), (3.0, 1.0, -60.0), (0.0, 500.0, 0.0)] {
        let t = Relative { dx, dz, c: f64::cos(yaw), s: f64::sin(yaw) };
        let (mut sum, mut weights) = (vec![0.0; COUNT], vec![0.0; COUNT]);
        accumulate(&src, &t, 0.7, &mut sum, &mut weights);
        for i in 0..COUNT {
            let (x, z) = ((i % WIDTH) as f64 - COL, (i / WIDTH) as f64 - ROW);
            let (u, v) = (COL + SCALE * dx + x * t.c + z * t.s, ROW + SCALE * dz + z * t.c - x * t.s);
            let margin = u.min(v).min((WIDTH - 1) as f64 - u).min((HEIGHT - 1) as f64 - v);
            if margin.abs() < 1e-6 { continue; }
            assert_eq!(weights[i] > 0.0, margin > 0.0, "{yaw} {i}");
            if margin < 0.0 { continue; }
            let (k, fx, fy) = (v as usize * WIDTH + u as usize, u.fract(), v.fract());
            let at = |k: usize| f64::from(src[k]);
            let (top, bottom) = (at(k) + fx * (at(k + 1) - at(k)), at(k + WIDTH) + fx * (at(k + WIDTH + 1) - at(k + WIDTH)));
            let exact = top + fy * (bottom - top);
            assert!((f64::from(sum[i] / weights[i]) - exact).abs() < 0.5, "{yaw} {i}");
        }
    }
}

#[test]
fn a_window_that_grew_averages_like_a_new_one() {
    let mut log = recording(&[0., 0.7, 1.5, 2.4, 3.1, 3.9, 4.6, 5.8, 6.4]);
    let sources = Timeline::new(&log).scan_window(&Timeline::new(&log).keys[4]);
    assert_eq!(sources.len(), 7);
    let average = |filter: &mut ScanFilter, log: &Log, channel, n: usize| {
        let mut out = vec![0; COUNT];
        filter.run(log, &sources[..n], channel, &mut out).unwrap();
        out
    };
    let mut kept = ScanFilter::default();
    for n in [2, 4, 5, 5, 3, 7] {
        // Other channels and windows in between.
        average(&mut kept, &log, ScanChannel::Area, n);
        assert!(average(&mut kept, &log, ScanChannel::Pixels, n) == average(&mut ScanFilter::default(), &log, ScanChannel::Pixels, n), "{n}");
    }
    assert!(kept.sums.len() <= SUMS);
    // The area of a scan already added arrives.
    let blob = log.blobs.add(&raster(77, None));
    let last = ScanSource { raster: 8, ..sources[0] };
    let mut out = vec![0; COUNT];
    for expected in [0, 77] {
        log.raster.last_mut().unwrap().1.area = (expected > 0).then_some(blob);
        kept.run(&log, &[last], ScanChannel::Area, &mut out).unwrap();
        assert!(out.contains(&expected) && out.iter().all(|&v| v == 0 || v == expected));
    }
}

#[test]
fn evicts_the_oldest_anchor_beyond_the_cache_bound() {
    let mut r = Recent::default();
    let bytes = vec![1; COUNT];
    for id in 0..CACHED_ANCHORS as u32 + 2 {
        r.store(id, &bytes);
    }
    assert_eq!(r.entries.len(), CACHED_ANCHORS);
    assert!(r.get(0).is_none() && r.get(1).is_none() && r.get(2).is_some());
}
