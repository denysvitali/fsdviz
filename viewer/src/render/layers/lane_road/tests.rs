use super::*;
use crate::log::model::{Lane, LanePoint};
use crate::log::parity::recording;

#[test]
fn road_discs_clip_at_both_edges_without_wrapping_to_another_row() {
    let mut area = vec![240; WIDTH * HEIGHT];
    let row = ROW as usize;
    for (edge, other) in [(0, WIDTH - 1), (WIDTH - 1, 0)] {
        area.fill(240);
        disk(&mut area, (edge as f64 - COL) / SCALE, (row as f64 - ROW) / SCALE, 2.);
        assert_eq!(area[row * WIDTH + edge], 0);
        assert_eq!(area[(row - 6) * WIDTH + edge], 120);
        assert!(area.chunks_exact(WIDTH).all(|r| r[other] == 240));
    }
}

#[test]
fn cropped_coverage_keeps_the_full_blur_at_either_edge_and_clears_old_pixels() {
    let mut log = Log::default();
    crate::analysis::route::add_pose(&mut log.poses, 0., 0, 0., 0., 0.);
    let mut shown = None;
    crate::analysis::world::World::default().section(&log, 0., &mut shown);
    let section = shown.unwrap();
    let mut scratch = vec![99; WIDTH * HEIGHT];
    let mut image = vec![255; 4 * WIDTH * HEIGHT];
    for col in [0, WIDTH / 2, WIDTH - 1, WIDTH] {
        let mut area = vec![240; WIDTH * HEIGHT];
        if col < WIDTH {
            for row in area.chunks_exact_mut(WIDTH) { row[col] = 0; }
        }
        let span = filter_coverage(&mut area, &mut scratch);
        let centre = &area[WIDTH * 8..WIDTH * 9];
        for (x, &v) in centre.iter().enumerate() {
            let want = if col < WIDTH && (2..WIDTH - 2).contains(&x) && x.abs_diff(col) <= 2 {
                [90, 60, 15][x.abs_diff(col)]
            } else { 0 };
            assert_eq!(v, want, "line at {col}, sample {x}");
        }
        surroundings(&mut image, &area, &section, &mut scratch, span);
        let mut full = vec![0; image.len()];
        surroundings(&mut full, &area, &section, &mut scratch, 0..WIDTH);
        assert!(full == image, "line at {col}");
    }
}

#[test]
fn overlapping_discs_match_a_distance_per_texel() {
    let plain = |area: &mut [u8], x: f64, z: f64, r: f64| {
        let (x, z, r) = (COL + SCALE * x, ROW + SCALE * z, r * SCALE);
        for (i, v) in area.iter_mut().enumerate() {
            let d = ((i % WIDTH) as f64 - x).hypot((i / WIDTH) as f64 - z) - r;
            *v = (*v).min((120.5 + 70. * d) as u8);
        }
    };
    let (mut fast, mut slow) = (vec![240; WIDTH * HEIGHT], vec![240; WIDTH * HEIGHT]);
    for i in 0..120 {
        let k = f64::from(i);
        let (x, z, r) = (50. * (k * 1.7).sin(), -50. + 75. * (k * 0.9).cos(), 0.02 * k * (k * 0.31).cos().abs() * 6.);
        disk(&mut fast, x, z, r);
        plain(&mut slow, x, z, r);
    }
    assert!(fast == slow);
}

#[test]
fn a_line_runs_on_where_its_style_is_missing_for_a_few_metres() {
    let mut log = Log::default();
    for i in 0..60 {
        crate::analysis::route::add_pose(&mut log.poses, f64::from(i) * 0.1, 0, i as f32 * 2., 0., 0.);
    }
    let mut shown = None;
    crate::analysis::world::World::default().section(&log, 5.9, &mut shown);
    let mut section = shown.unwrap();
    for (missing, chains) in [(8, vec![40]), (9, vec![10, 21])] {
        for (i, s) in section.samples.iter_mut().enumerate() {
            let kind = if (20..20 + missing).contains(&i) { Kind::Unknown } else { Kind::Solid };
            s.lines = if (10..50).contains(&i) { vec![Line { x: 2., kind, confidence: 0.9 }] } else { vec![] };
        }
        let lines = lines(&section);
        assert_eq!(lines.iter().map(Vec::len).collect::<Vec<_>>(), chains);
        assert!(lines.iter().flatten().all(|p| p.1.kind == Kind::Solid));
    }
}

#[test]
fn stopping_between_stations_keeps_pavement_under_the_car_after_a_gap() {
    let mut log = Log::default();
    for (time, x) in [(0., 0.), (0.1, 1.), (1., 10.), (1.1, 10.)] {
        crate::analysis::route::add_pose(&mut log.poses, time, 0, x, 0., 0.);
    }
    let mut shown = None;
    crate::analysis::world::World::default().section(&log, 1.1, &mut shown);
    let section = shown.unwrap();
    assert!(section.samples.iter().all(|s| !s.driven));
    let mut area = vec![0; WIDTH * HEIGHT];
    roads(&mut area, &section);
    let centre = ROW as usize * WIDTH + COL as usize;
    assert_eq!(area[centre], 0);
    assert_eq!(area[centre - 8 * WIDTH], 240);
}

#[test]
fn shoulder_definition_is_local_to_a_supported_outer_edge() {
    let mut samples = vec![];
    let line = |x, kind| Line { x, kind, confidence: 1. };
    for i in -12..=12 {
        samples.push(Station {
            pose: PoseSample { east: f64::from(i) * 2., ..Default::default() },
            extent: [-2.5, 6.5],
            lines: vec![line(0., Kind::Centre), line(4., Kind::Centre), line(2., Kind::Solid)],
            ..Default::default()
        });
    }
    let at = |x| (COL + SCALE * x) as f32;
    let row = ROW as usize;
    let weak = shoulders(&PoseSample::default(), &samples);
    assert!(weak[row][0].strength(at(-2.)) < 0.3);
    assert!(weak[row][1].strength(at(6.)) < 0.3);
    for s in &mut samples { s.lines.push(line(-2., Kind::Solid)); }
    let strong = shoulders(&PoseSample::default(), &samples);
    assert!(strong[row][0].strength(at(-2.)) > 0.98);
    assert!(strong[row][0].strength(at(-15.)) < 0.01);
    assert_eq!(strong[row][1].weight, weak[row][1].weight);
    assert_eq!(strong[0][0].weight, 0.);
}

#[test]
fn shoulders_are_drawn_wherever_they_have_strength() {
    for k in 0..400 {
        let at = |s: f32| Shoulder { position: 128. + 190. * (k as f32 * s).sin(), weight: (k % 7) as f32 / 6. };
        let edges = [at(1.3), at(0.7)];
        let mut row = vec![0; 4 * WIDTH];
        define(&mut row, edges);
        for (i, p) in row.chunks_exact(4).enumerate() {
            let [a, b] = edges.map(|e| e.strength(i as f32));
            assert_eq!(p, [0, 0, 0, (255. * a.max(b)) as u8]);
        }
    }
}

#[test]
fn aprons_change_nothing_outside_the_part_they_report() {
    let mut layer = crate::analysis::surface::Layer::coverage();
    let (mut previous, mut apron) = (vec![0; WIDTH * HEIGHT], vec![0; WIDTH * HEIGHT]);
    let mut resident = layer.data.clone();
    for k in 0..12 {
        let x = 10. + 0.3 * k as f32;
        let tracks = [crate::analysis::velocity::test_track(1, 1, x, 8., 0.), crate::analysis::velocity::test_track(2, 1, 40., -9., 0.)];
        let part = aprons(&mut layer, &tracks[..k % 3], &mut previous, &mut apron);
        if let Some([columns, rows]) = part {
            for j in rows {
                let row = 4 * (j * WIDTH + columns.start)..4 * (j * WIDTH + columns.end);
                resident[row.clone()].copy_from_slice(&layer.data[row]);
            }
        }
        assert!(resident == layer.data && previous == apron);
        assert!(layer.data.chunks_exact(4).zip(&apron).all(|(p, &v)| p[1] == v));
    }
}

#[test]
fn draws_lane_splines_without_creating_observations() {
    let mut log = Log::default();
    for y in [0.0, 2.0, -2.0] {
        for x in [-10.0, 30.0] {
            log.lanes.points.push(LanePoint { x, y, dx: 40.0, dy: 0.0 });
        }
    }
    log.lanes.packets.stage(Lane { ego: true, start: 0, len: [2; 3], styles: [4, 6] }).unwrap();
    log.lanes.packets.commit(0.0, ());
    crate::analysis::route::add_pose(&mut log.poses, 0., 0, 0., 0., 0.);
    let mut world = crate::analysis::world::World::default();
    let mut section = None;
    world.section(&log, 0., &mut section);
    let mut area = vec![0; WIDTH * HEIGHT];
    let mut scratch = area.clone();
    let mut section = section.unwrap();
    estimate(&mut area, &log, &section);
    let i = (ROW - 10. * SCALE).round() as usize * WIDTH + COL as usize;
    assert_eq!((area[i], area[i + 15]), (0, 240));
    let mut surface = crate::analysis::surface::Surface::new(false);
    let layer = &mut surface.layers[0];
    encode(layer, &area, &mut scratch);
    assert!(layer.data[4 * i + 1] < 10 && layer.data[4 * (i + 15) + 1] > 100);
    // A separate carriageway gets asphalt while the gap stays clear.
    let o = &section.origin;
    let point = |f: f64| [
        o.east + f * o.heading.cos() + 8. * o.heading.sin(),
        o.north + f * o.heading.sin() - 8. * o.heading.cos(),
    ];
    section.branches.push(crate::analysis::world::Branch { a: point(5.), b: point(15.), radius: 2. });
    flat(layer, &log, &section, &mut area, &mut scratch);
    assert_eq!(layer.data[4 * i], 240);
    assert_eq!(layer.data[4 * (i + 24)], 240);
    assert_eq!(layer.data[4 * (i + 12)], 0);
    assert!(log.raster.is_empty());
    let painted = |meters| {
        let mut hit = false;
        boundaries(&log, 0, meters, false, |a, b| {
            hit |= a[0] > 0.0 && a[1] >= -2.0 && b[1] <= -2.0;
        });
        hit
    };
    assert!(painted(0.0));
    assert!(!painted(4.0));
    assert!(painted(9.0));
}

#[test]
fn stationary_and_crossing_cars_support_asphalt_without_paint_or_a_bridge() {
    use crate::analysis::velocity::test_track;
    let mut log = Log::default();
    crate::analysis::route::add_pose(&mut log.poses, 0., 0, 0., 0., 0.);
    let stopped = test_track(1, 1, 7., -3.7, 0.);
    let crossing = test_track(2, 8, 20., 12., std::f32::consts::FRAC_PI_2);
    let walker = test_track(3, 7, 10., 8., 0.);
    for t in [stopped, crossing, walker] {
        log.tracks.stage(t).unwrap();
    }
    log.tracks.commit(0., ());
    let mut section = None;
    crate::analysis::world::World::default().section(&log, 0., &mut section);
    let section = section.unwrap();
    let mut surface = crate::analysis::surface::Surface::new(false);
    let layer = &mut surface.layers[0];
    let mut area = vec![0; WIDTH * HEIGHT];
    let mut scratch = area.clone();
    flat(layer, &log, &section, &mut area, &mut scratch);
    aprons(layer, log.tracks.items(0), &mut area, &mut scratch);
    let coverage = |x: f64, y: f64| {
        let row = (ROW - x * SCALE).round() as usize;
        let col = (COL - y * SCALE).round() as usize;
        let idx = 4 * (row * WIDTH + col);
        layer.data[idx].max(layer.data[idx + 1])
    };
    for x in [-1., 1.] {
        for y in [-1., 1.] {
            assert!(coverage(7. + x * 1.7, -3.7 + y * 0.85) > 150);
            assert!(coverage(20. + x * 0.85, 12. + y * 1.7) > 150);
        }
    }
    assert_eq!(coverage(10., 8.), 0);
    assert_eq!(coverage(20., 4.), 0);
    // Repeated frames don't upload the texture again. Removing the
    // packet must also remove its support, even within a section.
    let version = layer.version;
    aprons(layer, log.tracks.items(0), &mut area, &mut scratch);
    assert_eq!(layer.version, version);
    aprons(layer, &[], &mut area, &mut scratch);
    assert_eq!(layer.version, version + 1);
    let i = (ROW - 20. * SCALE).round() as usize * WIDTH + (COL - 12. * SCALE) as usize;
    assert_eq!(layer.data[4 * i + 1], 0);
    markings(&section, |_, _, _| panic!("traffic inferred a lane marking"));
}

/// Display consistency, not an independent prediction. Check points
/// near all four wheels on the actual flat mask, including stopped cars.
#[test]
#[ignore = "needs FSDVIZ_FSDLOG recording"]
fn road_coverage_display() {
    use crate::analysis::pose::{display_pose, through, Poses};
    use crate::analysis::traffic_body::shape;
    use crate::analysis::velocity::velocity;
    use crate::analysis::world::World;

    let (_, log) = recording();
    assert!(log.warning.is_empty());
    let mut world = World::default();
    let mut shown = None;
    let mut area = vec![0; WIDTH * HEIGHT];
    let mut scratch = area.clone();
    let mut surface = crate::analysis::surface::Surface::new(false);
    let layer = &mut surface.layers[0];
    let mut bins = [(0usize, 0usize); 2];
    for i in 0..(log.duration * 2.) as usize {
        let time = i as f64 / 2. + 0.25;
        let Some(idx) = log.tracks.sample(time) else { continue };
        if log.raster.sample(time).is_some() || log.lanes.packets.index_at(time).is_none() { continue; }
        let Some(p) = display_pose(&log, Poses::Local(through(&log.poses, time)), time, false) else { continue };
        let changed = world.section(&log, time, &mut shown);
        let Some(section) = &shown else { continue };
        if changed {
            flat(layer, &log, section, &mut area, &mut scratch);
        }
        let r = relative(Some(&p), Some(&section.origin));
        layer.transform = [r.c, r.s, r.dx, r.dz];
        let drawn = crate::analysis::track_motion::display_tracks(
            &log.tracks, through(&log.poses, time), time, Some(&p), crate::analysis::pose::Sampling::Live, false,
        );
        let tracks = drawn.as_ref();
        let raw = log.tracks.items(idx);
        assert_eq!(tracks.len(), raw.len());
        for (a, b) in tracks.iter().zip(raw) {
            assert_eq!(a.id, b.id);
            assert!((a.x - b.x).hypot(a.y - b.y) <= 0.1201);
        }
        aprons(layer, tracks, &mut area, &mut scratch);
        let speed = log.speed.sample(time).map(|&v| f64::from(v));
        let yaw = log.motion.sample(time).map(|v| f64::from(v.yaw_rate));
        for t in tracks {
            if shape(t).vehicle().is_none() || !(-10.0..55.).contains(&t.x) || t.y.abs() > 25. { continue; }
            let (s, c) = f64::from(t.yaw).sin_cos();
            let paved = |(side, end): (f64, f64)| {
                let x = side * 0.4 * f64::from(t.width);
                let z = end * 0.34 * f64::from(t.length);
                let (x, z) = (-f64::from(t.y) + x * c - z * s, -f64::from(t.x) + z * c + x * s);
                let col = (COL + (r.dx + x * r.c + z * r.s) * SCALE).round();
                let row = (ROW + (r.dz + z * r.c - x * r.s) * SCALE).round();
                if !(0.0..WIDTH as f64).contains(&col) || !(0.0..HEIGHT as f64).contains(&row) { return false; }
                let j = 4 * (row as usize * WIDTH + col as usize);
                // At least 80% asphalt from one channel before fog or tile fade.
                layer.data[j] >= 125 || layer.data[j + 1] >= 204
            };
            let moving = velocity(t, speed, yaw).speed.is_some_and(|v| v >= 7.);
            let bin = &mut bins[usize::from(moving)];
            bin.0 += usize::from([(-1., -1.), (-1., 1.), (1., -1.), (1., 1.)].into_iter().all(paved));
            bin.1 += 1;
        }
    }
    assert!(bins.iter().any(|(_, count)| *count > 0), "needs vehicle tracks and local poses outside raster coverage");
    for (label, (hits, total)) in ["slow or unknown", "moving"].into_iter().zip(bins) {
        eprintln!("{label}: {hits}/{total} nearby vehicle samples with all four wheel areas on asphalt");
    }
}

/// Sample twice per second and remove 200 ms of traffic around
/// each sample from reconstruction. Coverage is a consistency check,
/// not surveyed road truth. Report area too so expansion is visible.
#[test]
#[ignore = "needs FSDVIZ_FSDLOG recording"]
fn road_coverage() {
    use crate::analysis::pose::pose_at;
    use crate::analysis::velocity::velocity;
    use crate::analysis::world::World;
    let (_, mut log) = recording();
    assert!(log.warning.is_empty());
    let tracks = std::mem::take(&mut log.tracks);
    for i in 0..tracks.len() {
        let time = tracks.time(i);
        if ((time * 2.).fract() - 0.5).abs() >= 0.2 {
            for &item in tracks.items(i) {
                log.tracks.stage(item).unwrap();
            }
            log.tracks.commit(time, ());
        }
    }
    let mut world = World::default();
    let mut shown = None;
    let mut area = vec![0; WIDTH * HEIGHT];
    let mut elapsed = Vec::new();
    let mut ranges = [(0usize, 0usize); 3];
    let (mut misses, mut total, mut paved, mut sections) = (0, 0, 0usize, 0);
    for i in 0..(log.duration * 2.) as usize {
        let time = i as f64 / 2. + 0.25;
        let Some(idx) = tracks.sample(time) else { continue };
        let ts = tracks.time(idx);
        if time - ts >= 0.1 || log.raster.sample(ts).is_some() { continue; }
        let Some(p) = pose_at(crate::analysis::pose::through(&log.poses, ts), ts) else { continue };
        let start = std::time::Instant::now();
        let changed = world.section(&log, ts, &mut shown);
        let Some(section) = &shown else { continue };
        if changed {
            estimate(&mut area, &log, section);
            elapsed.push(start.elapsed().as_secs_f64() * 1000.);
            paved += area.iter().filter(|&&v| v < 120).count();
            sections += 1;
        }
        let r = relative(Some(&p), Some(&section.origin));
        let speed = log.speed.sample(ts).map(|&v| f64::from(v));
        let yaw = log.motion.sample(ts).map(|v| f64::from(v.yaw_rate));
        for t in tracks.items(idx) {
            if !matches!(t.kind, 1..=5 | 8..=18) || !velocity(t, speed, yaw).speed.is_some_and(|v| (7.0..185.).contains(&v)) {
                continue;
            }
            let (f, l) = (f64::from(t.x), f64::from(t.y));
            let x = (COL + (r.dx - l * r.c - f * r.s) * SCALE).round();
            let z = (ROW + (r.dz - f * r.c + l * r.s) * SCALE).round();
            if (0.0..WIDTH as f64).contains(&x) && (0.0..HEIGHT as f64).contains(&z) {
                total += 1;
                let miss = usize::from(area[z as usize * WIDTH + x as usize] >= 120);
                misses += miss;
                let bin = &mut ranges[usize::from(f >= 40.) + usize::from(f >= 80.)];
                bin.0 += miss;
                bin.1 += 1;
            }
        }
    }
    assert!(total > 0, "needs moving tracks and local poses outside raster coverage");
    elapsed.sort_unstable_by(f64::total_cmp);
    let ms = |percent| elapsed[elapsed.len() * percent / 100];
    eprintln!("Road rebuild including mask, median {:.2} ms, p95 {:.2} ms", ms(50usize), ms(95usize));
    for (label, (n, count)) in ["behind or <40 m", "40–80 m", "≥80 m"].into_iter().zip(ranges) {
        eprintln!("{label}: {n}/{count} misses");
    }
    eprintln!("{misses}/{total} held-out moving centres outside road, {paved} road pixels across {sections} sections");
}
