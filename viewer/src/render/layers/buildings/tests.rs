use super::{residency::FRAME_CHUNKS, tile::{Detail, LOADING_MS}, *};
use crate::render::layers::buildings_mesh::{Plan, TileFrame, CHUNK_VERTICES};
use crate::scenery::{details::{Class, Details, Road}, mvt::{ground::{Patch, Surface}, overture::Roof, region::Region, Bridge, Buildings, Footprint}};

fn zurich() -> TileId {
    TileId::containing(47.3716_f64.to_radians(), 8.5412_f64.to_radians(), ZOOM)
}

fn blocks(squares: &[(f32, f32)]) -> Buildings {
    let mut b = Buildings::default();
    for &(x, height) in squares {
        let r = b.rings.len();
        let i = b.points.len();
        b.points.extend([[x, 0.4], [x + 0.02, 0.4], [x + 0.02, 0.42], [x, 0.42]]);
        b.rings.push(i..i + 4);
        b.footprints.push(Footprint {
            rings: r..r + 1, height, min_height: 0., colour: Some([80, 110, 140]), design: Default::default(),
        });
    }
    b
}

fn surveyed(blocks: Buildings) -> Details {
    let mut d = Details {
        regional: Some(Region {
            bounds: [[0., 0.], [0.5, 1.]], buildings: Some(blocks.into()), ..Region::default()
        }),
        roads: vec![Road {
            line: vec![[0.1, 0.55], [0.5, 0.55]], width: 6.8, class: Class::Residential, oneway: false,
            link: false, structure: false, roundabout: false, unpaved: false, covered: false, tunnel: false,
        }],
        ..Details::default()
    };
    d.land.points.extend([[0.2, 0.5], [0.2, 0.6], [0.3, 0.6], [0.3, 0.5]]);
    d.land.rings.push(0..4);
    d.land.patches.push(Patch::new(0..1, Surface::Grass));
    d
}

#[test]
fn region_without_basemap_registers_roads_and_places_land_in_tile_metres() {
    let id = zurich();
    let mut b = blocks(&[(0.2, 19.)]);
    b.footprints[0].design.floors = 5;
    b.footprints[0].design.roof = Roof::Hip;
    let plan = Plan::regional(id, None, &surveyed(b)).unwrap();
    let frame = TileFrame::new(id);
    assert_eq!(plan.roads.len(), 1);
    assert_eq!(plan.roads[0].line[0], frame.local(0.1, 0.55));
    assert_eq!(plan.roads[0].width, 6.8);
    assert_eq!(plan.streets.len(), 1);
    assert_eq!(plan.streets[0].ends[1].to_array(), frame.local(0.5, 0.55));
    assert_eq!(plan.land.points[2], frame.local(0.3, 0.6));
    assert!(plan.inside(0, frame.local(0.21, 0.41)));
    let part = &plan.parts[0];
    assert_eq!((part.height, part.design.floors, part.design.roof), (19., 5, Roof::Hip));
    assert_eq!(part.colour, Some([80, 110, 140]));
}

#[test]
fn a_region_without_basemap_carries_marked_roads_over_those_on_the_ground() {
    let id = zurich();
    let mut details = surveyed(blocks(&[(0.2, 19.)]));
    let street = details.roads[0].clone();
    let mut marked = |line: &[[f32; 2]]| details.roads.push(Road { line: line.to_vec(), structure: true, width: 8., ..street.clone() });
    marked(&[[0.3, 0.5], [0.3, 0.6]]);
    // It goes on, beyond the street. One only meets the street, one passes
    // below or above another marked one, and one is nowhere near.
    marked(&[[0.3, 0.6], [0.3, 0.65]]);
    marked(&[[0.2, 0.55], [0.2, 0.6]]);
    marked(&[[0.25, 0.63], [0.35, 0.63]]);
    marked(&[[0.1, 0.1], [0.2, 0.1]]);
    let plan = Plan::regional(id, None, &details).unwrap();
    let frame = TileFrame::new(id);
    let decks: Vec<_> = plan.bridges.iter().flat_map(|b| b.pieces()).collect();
    let at = |x, y| glam::Vec2::from(frame.local(x, y));
    assert_eq!(decks, [([at(0.3, 0.5), at(0.3, 0.6)], 4.), ([at(0.3, 0.6), at(0.3, 0.65)], 4.)]);
    // The base map knows better.
    let base = Plan::regional(id, None, &surveyed(Buildings::default())).unwrap();
    assert!(Plan::regional(id, Some(base), &details).unwrap().bridges.is_empty());
}

#[test]
fn regional_bridge_trams_survive_a_base_network_without_duplication() {
    use crate::scenery::mvt::ground::TrackBed;
    let id = zurich();
    let mut region = surveyed(Buildings::default());
    region.land.track(vec![[0.15, 0.55], [0.35, 0.55]], 1., TrackBed::Bridge, 1.);
    let mut base = Plan::new(id, &Buildings::default());
    base.land.track(vec![[10., 20.], [12., 20.]], 1.435, TrackBed::Street, 1.);
    for _ in 0..2 {
        base = Plan::regional(id, Some(base), &region).unwrap();
        let beds: Vec<_> = base.land.tracks.iter().map(|t| t.bed).collect();
        assert_eq!(beds, [TrackBed::Street, TrackBed::Bridge]);
    }
}

#[test]
fn regional_trams_fill_missing_tracks_once_and_preserve_base_rails() {
    let id = zurich();
    let frame = TileFrame::new(id);
    let mut region = surveyed(Buildings::default());
    region.land.track(vec![[0.15, 0.55], [0.35, 0.55]], 1., crate::scenery::mvt::ground::TrackBed::Street, 1.);
    for with_track in [false, true] {
        let mut base = Plan::new(id, &Buildings::default());
        base.land.points.extend([[0., 0.], [0., 8.], [8., 0.]]);
        base.land.rings.push(0..3);
        base.land.patches.push(Patch::new(0..1, Surface::Water));
        if with_track { base.land.track(vec![[10., 20.], [12., 20.]], 1.435, crate::scenery::mvt::ground::TrackBed::Street, 1.); }
        let mut ground = None;
        for _ in 0..2 {
            base = Plan::regional(id, Some(base), &region).unwrap();
            assert_eq!(*ground.get_or_insert(base.ground_key), base.ground_key);
            assert_eq!(base.land.patches[0].surface, Surface::Water);
            assert_eq!(base.land.tracks.len(), 1);
            let track = &base.land.tracks[0];
            assert_eq!(track.gauge, if with_track { 1.435 } else { 1. });
            assert_eq!(base.land.points[track.line.start], if with_track { [10., 20.] } else { frame.local(0.15, 0.55) });
        }
    }
}

#[test]
fn partial_survey_replaces_crossing_footprints_once_and_preserves_the_base_context() {
    let id = zurich();
    let frame = TileFrame::new(id);
    let mut base = Plan::new(id, &blocks(&[(0.19, 7.), (0.495, 8.), (0.74, 9.)]));
    base.bridges = super::super::bridges::Way::tile(&frame, vec![Bridge {
        line: vec![[0.1, 0.75], [0.9, 0.75]], half_width: 4., layer: 1,
        railway: false, path: false, oneway: false,
    }]);
    let mut road = surveyed(Buildings::default()).roads.remove(0);
    road.line = vec![[-24., -20.], [44., -20.]];
    base.streets.push(street::Line {
        ends: [road.line[0].into(), road.line[1].into()], oneway: true, raised: false, residential: false,
    });
    base.roads.push(road.clone());
    base.shops.push([400., 30.]);
    let mut region = surveyed(blocks(&[(0.20, 17.), (0.494, 22.)]));
    region.land = Default::default();
    let ground = base.ground_key;
    for _ in 0..2 {
        base = Plan::regional(id, Some(base), &region).unwrap();
        assert_eq!(base.ground_key, ground);
        assert_eq!(base.parts.iter().map(|p| p.height).collect::<Vec<_>>(), [17., 22., 9.]);
        assert_eq!(base.chunks.iter().flatten().count(), 3);
        assert_eq!(base.bridges.len(), 1);
        assert_eq!(base.roads, std::slice::from_ref(&road));
        assert!(base.streets.len() == 1 && base.streets[0].oneway);
        assert_eq!(base.shops, [[400., 30.]]);
        assert!(base.inside(2, frame.local(0.75, 0.41)));
        assert_eq!(base.clearance(frame.local(0.75, 0.41), 10.), 0.);
    }
}

#[test]
#[cfg(feature = "native")]
fn worker_keeps_the_base_visible_and_queues_a_third_survey() {
    use std::time::{Duration, Instant};
    let mut decoder = decode::Decoder::default();
    let (mut raw, mut ready) = (Vec::new(), Vec::new());
    let ids = [0, 1, 2].map(|offset| TileId { x: zurich().x + offset, ..zurich() });
    let survey = Rc::new(surveyed(blocks(&[(0.2, 19.)])));
    let mut broken = surveyed(Buildings::default());
    broken.regional.as_mut().unwrap().buildings = None;
    for id in ids {
        let base = Plan::new(id, &blocks(&[(0.2, 6.), (0.75, 11.)]));
        let mut tile = Tile {
            id, base: Base::Finished, regional: None, data: Data::Planned(base.into()),
            fit: TileFit::default(), raised: Default::default(), to_local: None,
        };
        assert!(tile.remember(&survey));
        assert!(!tile.remember(&survey));
        assert!(!tile.remember(&Rc::new(broken.clone())));
        decoder.finish(&tile, None, &mut ready);
        let Data::Planned(old) = tile.data else { panic!("the displayed tile disappeared") };
        assert_eq!(old.parts[0].height, 6.);
    }
    let deadline = Instant::now() + Duration::from_secs(5);
    while ready.len() < ids.len() {
        assert!(Instant::now() < deadline);
        decoder.poll(&ids, &mut raw, &mut ready);
        std::thread::yield_now();
    }
    assert!(raw.is_empty());
    for id in ids {
        assert!(!decoder.pending(id));
        let updated = ready.iter().find(|r| r.0 == id).unwrap().1.as_ref().unwrap();
        assert_eq!(updated.parts.iter().map(|p| p.height).collect::<Vec<_>>(), [19., 11.]);
    }
}

#[test]
fn measured_empty_area_and_failed_decode_are_distinct() {
    let id = zurich();
    let base = Plan::new(id, &blocks(&[(0.2, 4.), (0.8, 6.)]));
    let mut failed = surveyed(Buildings::default());
    failed.regional.as_mut().unwrap().buildings = None;
    let base = Plan::regional(id, Some(base), &failed).unwrap();
    assert_eq!(base.parts.len(), 2);
    let plan = Plan::regional(id, Some(base), &surveyed(Buildings::default())).unwrap();
    assert_eq!(plan.parts.len(), 1);
    assert_eq!(plan.parts[0].height, 6.);
}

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
