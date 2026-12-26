use super::{residency::FRAME_CHUNKS, tile::{Detail, LOADING_MS}, *};
use crate::render::layers::buildings_mesh::{Plan, CHUNK_VERTICES};

fn slot(chunk: usize, distance: f64) -> Slot {
    Slot { tile: TileId { z: 14, x: 1, y: 1 }, chunk, distance, fine: false }
}

#[test]
fn only_full_recorded_maps_extend_the_skyline() {
    for mode in DisplayMode::ALL {
        let full = SceneryDetail::Full;
        let radius = building_radius(full, Quality::Full, mode, true);
        assert_eq!(radius > full.radius(), mode.uses_map());
        assert_eq!(building_radius(full, Quality::Full, mode, false), full.radius());
        assert_eq!(building_radius(full, Quality::Fast, mode, true), full.radius());
        for detail in [SceneryDetail::Near, SceneryDetail::Off] {
            assert_eq!(building_radius(detail, Quality::Full, mode, true), detail.radius());
        }
    }
}

#[test]
fn late_buildings_replace_the_plain_ones_only_while_loading_or_at_a_cut() {
    let mut tile = Detail::Awaited(None);
    assert!(tile.welcome(500., 900., false) && tile.welcome(1400., 900., false));
    assert_eq!(tile, Detail::Awaited(Some(500.)));
    // Drawn without them from here on, and still welcome for a while.
    assert!(tile.welcome(1401., 900., false));
    assert_eq!(tile, Detail::Late(1401.));
    assert!(tile.welcome(1401. + LOADING_MS, 900., false));
    // Driving on, nothing changes in view. A pause or a seek hides it.
    assert!(!tile.welcome(1402. + LOADING_MS, 900., false));
    assert!(tile.welcome(1e6, 900., true) && !tile.welcome(1e6, 900., false));
    assert!(!Detail::Settled.welcome(0., 900., true));
}

#[test]
fn residency_meshes_nearest_first_within_frame_and_total_budgets() {
    let mut res = Residency::default();
    let mut at: Vec<f64> = (0..8).map(|i| 10.0 + 50.0 * i as f64).collect();
    let wanted = |at: &[f64]| {
        let mut w: Vec<Slot> = at.iter().enumerate().map(|(i, &d)| slot(i, d)).collect();
        w.sort_by(|a, b| a.distance.total_cmp(&b.distance));
        w
    };
    let (total, frame) = (100_000, 48 * 1024);
    let mut built = Vec::new();
    let step = |res: &mut Residency, at: &[f64], built: &mut Vec<usize>| {
        let mut dropped = Vec::new();
        let wanted: Vec<Slot> = wanted(at).into_iter().filter(|s| s.distance <= 400.0).collect();
        res.step(&wanted, |s| Some(at[s.chunk]), 500.0, (total, frame), |s, cap| {
            built.push(s.chunk);
            cap.min(30_000)
        }, |s| dropped.push(s.chunk));
        assert!(res.vertices() <= total);
        dropped
    };
    // Two chunks fill the frame budget, nearest first.
    step(&mut res, &at, &mut built);
    assert_eq!(built, [0, 1]);
    // Then up to the total; a full store stops instead of thrashing.
    for _ in 0..4 {
        step(&mut res, &at, &mut built);
    }
    assert!(res.vertices() > 90_000 && built.len() < 8);
    // Driving on: the far chunks come near, the near ones fall behind.
    at.reverse();
    let before = built.len();
    let dropped = step(&mut res, &at, &mut built);
    assert_eq!(built[before], 7);
    assert!(dropped.contains(&0));
    // Past the keep distance everything goes.
    let gone = step(&mut res, &[900.0; 8], &mut built);
    assert!(res.is_empty() && !gone.is_empty());
}

#[test]
fn a_nearer_chunk_is_meshed_again_with_its_details_once() {
    let mut res = Residency::default();
    let mut made = Vec::new();
    for (distance, fine) in [(200., false), (100., true), (100., true), (200., false)] {
        let wanted = [Slot { fine, ..slot(0, distance) }];
        res.step(&wanted, |_| Some(distance), 500., (100_000, 48 * 1024), |s, _| {
            made.push(s.fine);
            if s.fine { 9_000 } else { 4_000 }
        }, |_| {});
    }
    assert_eq!((made, res.len(), res.vertices()), (vec![false, true], 1, 9_000));
}

#[test]
fn residency_skips_held_chunks_and_bounds_empty_ones() {
    let mut res = Residency::default();
    let wanted: Vec<Slot> = (0..64).map(|i| slot(i, i as f64)).collect();
    let mut calls = 0;
    res.step(&wanted, |s| Some(s.distance), 1e9, (1 << 20, 48 * 1024), |_, _| {
        calls += 1;
        0
    }, |_| {});
    // Empty chunks still count, so one frame tries a bounded number.
    assert_eq!(calls, FRAME_CHUNKS);
    res.step(&wanted, |s| Some(s.distance), 1e9, (1 << 20, 48 * 1024), |s, _| {
        assert!(s.chunk >= FRAME_CHUNKS);
        0
    }, |_| {});
    assert_eq!(res.len(), 2 * FRAME_CHUNKS);
}

/// Load and meshing time of dense cities. `FSDVIZ_TILES` holds Overture
/// building tiles as `14-x-y.pbf`, `ofm/` the OpenFreeMap ones for roads.
#[test]
#[ignore = "needs FSDVIZ_TILES"]
fn city_centres_fit_the_vertex_budget() {
    let dir = std::path::PathBuf::from(std::env::var("FSDVIZ_TILES").unwrap());
    for entry in std::fs::read_dir(&dir).unwrap().map(|e| e.unwrap().path()).filter(|p| p.is_file()) {
        let name = entry.file_stem().unwrap().to_str().unwrap().to_owned();
        let at: Vec<u32> = name.split('-').map(|n| n.parse().unwrap()).collect();
        let id = TileId { z: 14, x: at[1], y: at[2] };
        let bytes = std::fs::read(&entry).unwrap();
        let mut plan = Plan::new(id, &crate::scenery::mvt::overture::buildings(&bytes).unwrap());
        plan.roads = Plan::decode(id, &std::fs::read(dir.join("ofm").join(format!("{name}.pbf"))).unwrap()).unwrap().roads;
        let mut ec = earcut::Earcut::new();
        for mapped in [false, true] {
            let mut mesh = ChunkMesh::default();
            let [chunks, far] = [true, false].map(|fine| (0..CHUNKS * CHUNKS).map(|c| {
                // The best of ten: other work disturbs the clock.
                let time = (0..10).map(|_| {
                    let start = std::time::Instant::now();
                    if mapped { map::mesh_chunk(&plan, c, CHUNK_VERTICES, fine, &mut ec, &mut mesh); } else { mesh_chunk(&plan, c, CHUNK_VERTICES, &mut ec, &mut mesh); }
                    start.elapsed().as_secs_f64() * 1e3
                }).fold(f64::MAX, f64::min);
                (mesh.vertices.len(), time)
            }).collect::<Vec<_>>());
            let slowest = chunks.iter().map(|c| c.1).fold(0., f64::max);
            println!("{name} mapped {mapped}: {} parts, {} vertices, chunk ≤ {} vertices, ≤ {slowest:.2} ms, far ≤ {:.2} ms",
                plan.parts.len(), chunks.iter().map(|c| c.0).sum::<usize>(), chunks.iter().map(|c| c.0).max().unwrap(), far.iter().map(|c| c.1).fold(0., f64::max));
            for detail in [SceneryDetail::Full, SceneryDetail::Near] {
                let (total, radius) = (total_vertices(detail), detail.radius());
                // (vertices wanted, resident, nearest chunk short of room, worst frame)
                let mut worst = (0, 0, f64::MAX, 0f64);
                for spot in 0..49 {
                    let car = [(spot % 7 - 3) as f64 * 75., (spot / 7 - 3) as f64 * 75.];
                    let mut wanted: Vec<Slot> = (0..CHUNKS * CHUNKS).filter(|&c| !plan.chunks[c].is_empty())
                        .map(|chunk| Slot { tile: id, chunk, distance: to_box(car, plan.chunk_bounds[chunk]), fine: true })
                        .map(|s| Slot { fine: !mapped || s.distance <= FINE, ..s })
                        .filter(|s| s.distance <= radius).collect();
                    wanted.sort_by(|a, b| a.distance.total_cmp(&b.distance));
                    let mut res = Residency::default();
                    loop {
                        let (mut frame, mut short) = (0., f64::MAX);
                        let changed = res.step(&wanted, |s| Some(to_box(car, plan.chunk_bounds[s.chunk])), radius + HYSTERESIS, (total, if mapped { MAP_FRAME_VERTICES } else { FRAME_VERTICES }), |s, cap| {
                            let (vertices, time) = if s.fine { chunks[s.chunk] } else { far[s.chunk] };
                            frame += time;
                            if vertices > cap { short = short.min(s.distance); }
                            vertices.min(cap)
                        }, |_| {});
                        worst.2 = worst.2.min(short);
                        worst.3 = worst.3.max(frame);
                        if !changed { break; }
                    }
                    if let Some(s) = wanted.iter().find(|s| !res.holds(s)) { worst.2 = worst.2.min(s.distance); }
                    worst.0 = worst.0.max(wanted.iter().map(|s| if s.fine { chunks[s.chunk].0 } else { far[s.chunk].0 }).sum());
                    worst.1 = worst.1.max(res.vertices());
                }
                println!("  {detail:?} {radius} m: wanted {} resident {} of {total}, short from {:.0} m, frame ≤ {:.2} ms", worst.0, worst.1, worst.2.min(9999.), worst.3);
                // Whatever is dropped is already faint in the haze.
                assert!(worst.2 > 150., "{name} {detail:?}: buildings missing from {:.0} m", worst.2);
            }
        }
    }
}
