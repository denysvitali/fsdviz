use super::average::*;
use super::*;
use crate::analysis::route::add_pose;
use crate::log::{BevPoint, PointGroup};

/// Literal-only LZ4 block with an optional one-pixel landmark.
pub(crate) fn raster(background: u8, landmark: Option<usize>) -> Vec<u8> {
    let n = COUNT - 15;
    let tail = 1 + n / 255;
    let mut bytes = vec![background; tail + 1 + COUNT];
    bytes[0] = 0xf0;
    bytes[1..tail].fill(255);
    bytes[tail] = (n % 255) as u8;
    if let Some(l) = landmark {
        bytes[tail + 1 + l] = 255;
    }
    bytes
}

pub(crate) fn push_raster(log: &mut Log, time: f64, value: &[u8], area: Option<&[u8]>) {
    let value = log.blobs.add(value);
    let area = area.map(|a| log.blobs.add(a));
    log.raster.push(time, Scan { frame: 0, value, area, feature: None });
}

pub(crate) fn recording(positions: &[f64]) -> Log {
    let mut log = Log::default();
    for (i, &x) in positions.iter().enumerate() {
        let t = i as f64 * 0.2;
        add_pose(&mut log.poses, t, 0, x as f32, 0.0, 0.0);
        push_raster(&mut log, t + 0.16, &raster(i as u8, None), None);
    }
    log
}

fn set_last_raster(log: &mut Log, bytes: &[u8]) {
    let blob = log.blobs.add(bytes);
    log.raster.last_mut().unwrap().1.value = blob;
}

fn points(log: &mut Log, time: f64, kind: Option<u8>) {
    let start = log.points.points.len() as u32;
    if let Some(kind) = kind {
        log.points.points.push(BevPoint { x: 0, y: 0, direction: 0, score: 0 });
        log.points.packets.stage(PointGroup { kind, color: 0, start, len: 1 }).unwrap();
    }
    log.points.packets.commit(time, ());
}

fn average(avg: &mut ScanAverages, ch: ScanChannel, log: &Log, tl: &Timeline, key: &Key) -> Vec<u8> {
    let mut out = vec![0; COUNT];
    avg.read(ch, log, tl, key, &mut out).unwrap();
    out
}

fn close(a: f64, b: f64, digits: i32) -> bool {
    (a - b).abs() < 10f64.powi(-digits) / 2.0
}

#[test]
fn live_blends_registered_scans_after_publication_and_expires() {
    let log = recording(&[0., 2.6, 5.2, 7.8, 10.4]);
    let mut tl = Timeline::default();
    for (t, expected) in [(0.47, 0.), (0.49, 0.011), (0.56, 0.5), (0.65, 1.)] {
        tl.update_at(&log, t);
        let pose = tl.pose_at(&log, t);
        let pair = tl.live_brackets(&log, t, pose.as_ref()).unwrap();
        assert_eq!((pair.a.first, pair.b.first), (0, 1));
        assert!((pair.mix - expected).abs() < 0.002, "{pair:?}");
    }
    let pose = tl.pose_at(&log, 0.55);
    tl.scans[1].gap = true;
    let pair = tl.live_brackets(&log, 0.55, pose.as_ref()).unwrap();
    assert_eq!(pair.a, pair.b);
    // Taken at 0.2 s, received at 0.36 s. The next one can be late.
    assert_eq!(tl.live_brackets(&log, 0.85, pose.as_ref()).unwrap().b.first, 1);
    assert!(tl.live_brackets(&log, 0.87, pose.as_ref()).is_none());
}

#[test]
fn closed_scans_exclude_future_packets_on_seek_and_rewind() {
    let mut log = Log::default();
    push_raster(&mut log, 0.0, &raster(1, None), None);
    push_raster(&mut log, 0.2, &raster(2, None), None);
    let mut tl = Timeline::default();
    for (time, count) in [(0.09, 0), (0.11, 1), (0.31, 2), (0.25, 1), (0.0, 0)] {
        tl.update_at(&log, time);
        assert_eq!(tl.scans.len(), count);
        assert!(tl.keys.iter().all(|k| (k.last as usize) < count));
    }
}

#[test]
fn empty_crossing_masks_still_count_in_a_mixed_window() {
    let mut log = Log::default();
    let mut filter = ScanFilter::default();
    let mut out = vec![255; COUNT];
    for (i, value) in [0, 0, 240].into_iter().enumerate() {
        push_raster(&mut log, i as f64, &raster(0, None), None);
        log.raster.last_mut().unwrap().1.feature = Some(log.blobs.add(&raster(value, None)));
        let sources = (0..=i).map(|k| ScanSource { raster: k as u32, weight: 1., transform: Relative::default() }).collect::<Vec<_>>();
        filter.run(&log, &sources, ScanChannel::Feature, &mut out).unwrap();
        assert!(out.iter().all(|&x| x == if i == 2 { 80 } else { 0 }));
    }
}

#[test]
fn warps_a_fixed_landmark_into_the_same_cell_before_averaging() {
    let mut log = Log::default();
    let landmark = 305 * WIDTH + COL as usize;
    for i in 0..6 {
        let t = i as f64 * 0.2;
        add_pose(&mut log.poses, t, 0, i as f32, 0.0, 0.0);
        push_raster(&mut log, t + 0.16, &raster(0, Some(landmark + 3 * i * WIDTH)), None);
    }
    let tl = Timeline::new(&log);
    let k = tl.keys[2];
    let pixels = average(&mut ScanAverages::new(false), ScanChannel::Pixels, &log, &tl, &k);
    let center = landmark + 6 * WIDTH;
    assert_eq!(pixels[center], 255);
    assert_eq!(pixels[center + 3 * WIDTH], 0);
    assert_eq!(pixels[center - 3 * WIDTH], 0);
    // The surface has moved halfway to the next scan before it arrives.
    let pair = tl.brackets(&log, 0.5, None).unwrap();
    assert_eq!(pair.a.id, k.id);
    assert!(close(pair.mix, 0.25, 2));
    let now = pose_at(&log.poses, 0.5);
    assert!(close(relative(now.as_ref(), tl.scan(&pair.a).pose.as_ref()).dz, -0.5, 2));
    assert!(close(relative(now.as_ref(), tl.scan(&pair.b).pose.as_ref()).dz, 1.5, 2));
}

#[test]
fn projects_a_left_turn_and_interpolates_through_the_heading_wrap() {
    let mut log = recording(&[0.0, 1.0, 2.0]);
    let from = PoseSample::of(&log.poses[0]);
    let turn = PoseSample { heading: std::f64::consts::FRAC_PI_2, ..PoseSample::of(&log.poses[1]) };
    let Relative { dx, dz, c, s } = relative(Some(&from), Some(&turn));
    // Landmark five metres ahead, now four metres to the right.
    assert!(close(dx - 5.0 * s, 4.0, 2));
    assert!(close(dz - 5.0 * c, 0.0, 2));
    log.poses[0].heading = std::f32::consts::PI - 0.1;
    log.poses[1].heading = -std::f32::consts::PI + 0.1;
    assert!(close(pose_at(&log.poses, 0.1).unwrap().heading, std::f64::consts::PI, 2));
}

#[test]
fn averages_a_bounded_set_of_stationary_scans_identically_after_appends() {
    let mut log = recording(&[0.0; 24]);
    let mut tl = Timeline::new(&log);
    let key = tl.brackets(&log, 1.0, None).unwrap().a;
    let mut avg = ScanAverages::new(false);
    assert_eq!(tl.window_for(&key).len(), 11);
    assert_eq!(average(&mut avg, ScanChannel::Pixels, &log, &tl, &key)[0], 5);
    assert_eq!(tl.brackets(&log, 4.0, None).unwrap().a.id, key.id);
    for (i, x) in [(24, 1.0), (25, 2.0), (26, 3.0)] {
        let t = i as f64 * 0.2;
        add_pose(&mut log.poses, t, 0, x, 0.0, 0.0);
        push_raster(&mut log, t + 0.16, &raster(i as u8, None), None);
    }
    tl.update(&log);
    let moving = tl.brackets(&log, 4.9, None).unwrap();
    assert!(moving.mix > 0.0);
    average(&mut avg, ScanChannel::Pixels, &log, &tl, &moving.b);
    assert_eq!(tl.brackets(&log, 2.0, None).unwrap().a.id, key.id);
    assert_eq!(average(&mut avg, ScanChannel::Pixels, &log, &tl, &key)[0], 5);
    let fresh = Timeline::new(&log);
    let shape = |t: &Timeline| t.keys.iter().map(|k| (k.time, k.end, k.first, k.last)).collect::<Vec<_>>();
    assert_eq!(shape(&tl), shape(&fresh));
    assert_eq!(tl.scans, fresh.scans);
}

#[test]
fn does_not_freeze_creeping_motion_or_mix_across_gaps() {
    let mut log = recording(&[0.0, 0.01, 0.02, 0.03, 0.04, 0.05, 0.06]);
    log.poses[5].gap = true;
    let tl = Timeline::new(&log);
    assert!(tl.keys.len() > 2);
    let previous = tl.brackets(&log, 0.7, None).unwrap().a;
    assert!(tl.window_for(&previous).iter().all(|&(i, _)| tl.scans[i].time < 1.0));
    let mut split = Log { poses: log.poses.clone(), ..Log::default() };
    for i in [0, 4] {
        push_raster(&mut split, log.raster.time(i), &raster(i as u8, None), None);
    }
    let st = Timeline::new(&split);
    assert_eq!(st.window_for(&st.keys[0]).len(), 1);
    assert!(st.brackets(&split, 0.6, None).is_none());
    assert!(tl.brackets(&log, 10.0, None).is_none());
}

#[test]
fn uses_one_unshifted_observation_without_poses_and_picks_the_paint_packet() {
    let mut log = recording(&[0.0, 1.0, 2.0]);
    log.poses.clear();
    points(&mut log, 0.15, None);
    points(&mut log, 0.163, Some(12));
    let tl = Timeline::new(&log);
    let key = tl.brackets(&log, 0.3, None).unwrap().a;
    assert_eq!(tl.scan(&key).points, Some(1));
    assert_eq!(key.time, 0.16);
    assert!(tl.scan(&key).pose.is_none());
    assert_eq!(tl.window_for(&key).len(), 1);
}

#[test]
fn blends_a_slow_departure_by_distance() {
    let log = recording(&[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.05, 0.1, 0.2, 0.5, 1.0, 1.5, 2.0, 3.0]);
    let tl = Timeline::new(&log);
    let midway = tl.brackets(&log, 1.6, None).unwrap();
    assert_eq!((midway.a.first, midway.b.first), (0, 12));
    assert!(midway.mix < 0.15);
    assert!(close(tl.brackets(&log, 2.0, None).unwrap().mix, 0.5, 1));
}

#[test]
fn refreshes_the_trailing_window_when_a_paint_packet_completes() {
    let mut log = recording(&[0.0, 1.0, 2.0]);
    let mut tl = Timeline::new(&log);
    let first = tl.keys[0];
    points(&mut log, 0.564, Some(10));
    tl.update(&log);
    assert_eq!(tl.scans.last().unwrap().points, Some(0));
    assert_ne!(tl.keys[0].id, first.id);
    assert_eq!(tl.scans.len(), 3);
}

#[test]
fn blends_historical_road_by_distance_and_stops_at_scan_gaps() {
    let positions: Vec<f64> = (0..19).map(|i| i as f64 * 3.0).collect();
    let log = recording(&positions);
    let mut tl = Timeline::new(&log);
    let end = PoseSample::of(log.poses.last().unwrap());
    let pair = tl.rear_window(Some(&end)).unwrap();
    assert_eq!(pair.mix, 0.5);
    assert!(tl.scan(&pair.a).pose.unwrap().meters <= 12.0);
    assert!(tl.scan(&pair.b).pose.unwrap().meters <= 24.0);
    assert!(pair.a.time < pair.b.time);
    let i = tl.anchors[tl.anchors.len() - 2].first as usize;
    tl.scans[i].gap = true;
    assert!(tl.rear_window(Some(&end)).is_none());
}

#[test]
fn aligns_the_area_channel_separately_skipping_missing_samples() {
    let base = recording(&[0.0, 0.0, 0.0]);
    let mut log = Log { poses: base.poses.clone(), ..Log::default() };
    for i in 0..3 {
        let area = raster(180, None);
        push_raster(&mut log, base.raster.time(i), &raster(i as u8, None), (i != 1).then_some(&area[..]));
    }
    let tl = Timeline::new(&log);
    let k = tl.keys[0];
    assert_eq!(average(&mut ScanAverages::new(false), ScanChannel::Area, &log, &tl, &k)[100], 180);
    assert_eq!(average(&mut ScanAverages::new(false), ScanChannel::Pixels, &log, &tl, &k)[100], 1);
}

#[test]
fn live_rollover_cannot_read_a_previous_windows_surface() {
    let mut timeline = Timeline::default();
    let mut averages = ScanAverages::new(false);
    for value in [31, 170, 0] {
        let mut log = Log::default();
        push_raster(&mut log, 0.2, &raster(value, None), None);
        timeline.reset_history();
        timeline.update_at(&log, 0.4);
        let pixels = average(&mut averages, ScanChannel::Pixels, &log, &timeline, &timeline.keys[0]);
        assert_eq!(pixels[COUNT / 2], value);
    }
}

#[test]
fn keeps_cached_scans_clean_and_refreshes_the_streaming_tail() {
    let mut log = recording(&[0.0, 1.0, 2.0]);
    let mut tl = Timeline::new(&log);
    let mut avg = ScanAverages::new(false);
    let key = tl.keys[1];
    let mut out = vec![0; COUNT];
    avg.read(ScanChannel::Pixels, &log, &tl, &key, &mut out).unwrap();
    let value = out[2000];
    out[2000] = 234;
    average(&mut avg, ScanChannel::Pixels, &log, &tl, &tl.keys[0].clone());
    assert_eq!(average(&mut avg, ScanChannel::Pixels, &log, &tl, &key)[2000], value);
    set_last_raster(&mut log, &raster(150, None));
    tl.update(&log);
    assert!(average(&mut avg, ScanChannel::Pixels, &log, &tl, &tl.keys[1].clone())[2000] > value);
}

#[test]
fn decodes_an_unaveraged_anchor_in_fast_rendering() {
    let mut log = Log { poses: recording(&[0.0, 1.0, 2.0]).poses, ..Log::default() };
    for (i, v) in [0u8, 190, 2].into_iter().enumerate() {
        push_raster(&mut log, i as f64 * 0.2 + 0.16, &raster(v, None), None);
    }
    let tl = Timeline::new(&log);
    let mut direct = ScanAverages::new(true);
    let key = tl.keys[1];
    assert_eq!(average(&mut direct, ScanChannel::Pixels, &log, &tl, &key)[100], 190);
    assert!(direct.read(ScanChannel::Area, &log, &tl, &key, &mut vec![0; COUNT]).is_err());
    assert!(average(&mut ScanAverages::new(false), ScanChannel::Pixels, &log, &tl, &key)[100] < 190);
}

#[test]
fn prefetches_the_same_bytes_and_isolates_a_late_result_from_the_tail() {
    let mut log = recording(&[0.0, 1.0, 2.0, 3.0, 4.0]);
    let mut tl = Timeline::new(&log);
    let key = tl.keys[3];
    let mut pixels = vec![0; COUNT];
    let mut cached = ScanAverages::new(false);
    cached.read(ScanChannel::Pixels, &log, &tl, &key, &mut pixels).unwrap();
    let fresh = average(&mut ScanAverages::new(false), ScanChannel::Pixels, &log, &tl, &key);
    assert_eq!(average(&mut cached, ScanChannel::Pixels, &log, &tl, &key), fresh);
    set_last_raster(&mut log, &raster(240, None));
    tl.update(&log);
    let replacement = tl.keys[3];
    assert!(!cached.has(ScanChannel::Pixels, &replacement));
    assert!(average(&mut cached, ScanChannel::Pixels, &log, &tl, &replacement)[100] > pixels[100]);
}

#[test]
fn paint_waits_for_its_scan_without_borrowing_an_adjacent_frame() {
    let mut log = Log::default();
    for t in [0., 0.2, 0.29, 0.5, 0.7] {
        push_raster(&mut log, t, &raster(0, None), None);
    }
    for t in [0.002, 0.242, 0.291, 0.81] {
        points(&mut log, t, Some(12));
    }
    let mut tl = Timeline::default();
    tl.update_at(&log, 0.23);
    assert_eq!(tl.scans.len(), 1);
    tl.update_at(&log, 0.31);
    assert_eq!(tl.scans[1].points, Some(1));
    tl.update_at(&log, 1.);
    let pairs = |t: &Timeline| t.scans.iter().map(|s| s.points).collect::<Vec<_>>();
    assert_eq!(pairs(&tl), [Some(0), Some(1), Some(2), None, None]);
    assert_eq!(pairs(&tl), pairs(&Timeline::new(&log)));
    tl.update_at(&log, 0.23);
    assert_eq!(pairs(&tl), [Some(0)]);
}
