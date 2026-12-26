use super::super::{tests::plan_of, CHUNKS};
use super::*;

fn mesh(plan: &Plan, cap: usize) -> (ChunkMesh, bool) {
    let mut out = ChunkMesh::default();
    let whole = mesh_chunk(plan, plan.parts[0].chunk as usize, cap, true, &mut earcut::Earcut::new(), &mut out);
    for t in out.indices.chunks_exact(3) {
        let [a, b, c] = [0, 1, 2].map(|k| out.vertices[t[k] as usize]);
        let [p, q, r] = [a, b, c].map(|v| Vec3::from(v.position));
        let n = Vec3::new(f32::from(a.normal[0]), f32::from(a.normal[1]), f32::from(a.normal[2])) / 127.;
        assert!((q - p).cross(r - p).normalize().dot(n) > 0.95, "{a:?} {b:?} {c:?}");
    }
    (out, whole)
}

#[test]
fn a_gabled_house_keeps_its_peak_and_overhangs_its_walls() {
    let mut plan = plan_of(&[[0., 0.], [12., 0.], [12., 8.], [0., 8.]], 9.);
    plan.parts[0].design.roof = Roof::Gable;
    plan.parts[0].design.rise = 2.5;
    let (out, whole) = mesh(&plan, CHUNK_VERTICES);
    assert!(whole);
    let kind = |k: u32| out.vertices.iter().filter(move |v| (v.id >> 20) & 15 == k);
    // The chimney is trim: tiles peak at the mapped height.
    assert!((kind(TILES).map(|v| v.position[2]).fold(0., f32::max) - 9.).abs() < 1e-3);
    assert_eq!((kind(TILES).count(), kind(GABLE).count()), (8, 6));
    assert!(kind(TILES).any(|v| v.position[1] < -0.4) && kind(TILES).any(|v| v.position[1] > 8.4));
    assert!(kind(1).all(|v| v.position[2] <= 6.5));
    // From below, the boards run all the way out to the fascia
    // on both slopes at both ends.
    let soffits: Vec<_> = kind(TRIM).filter(|v| v.normal[2] < -1 && v.normal[1] != 0).collect();
    assert_eq!(soffits.len(), 16);
    for end in [-VERGE, 12. + VERGE] {
        assert_eq!(soffits.iter().filter(|v| (v.position[0] - end).abs() < 1e-4).count(), 4);
    }
    // The two short walls run on into the gables.
    assert_eq!(kind(1).filter(|v| v.id & UNDER_GABLE != 0).count(), 8);
}

#[test]
fn mapped_orientation_and_mansard_rise_shape_the_roof() {
    let mut plan = plan_of(&[[0., 0.], [18., 0.], [18., 9.], [0., 9.]], 15.);
    plan.parts[0].design.roof = Roof::Gable;
    plan.parts[0].design.across = true;
    let [p, q] = ridged(&plan, &plan.parts[0]).unwrap()[0].0.ridge();
    assert!((p.x - q.x).abs() < 0.01 && (p.y - q.y).abs() > 8.);
    plan.parts[0].design.roof = Roof::Mansard;
    plan.parts[0].design.rise = 3.2;
    let (out, _) = mesh(&plan, CHUNK_VERTICES);
    let tiles = out.vertices.iter().filter(|v| (v.id >> 20) & 15 == TILES);
    assert!(tiles.clone().any(|v| (v.position[2] - 11.8).abs() < 0.01));
    assert!(tiles.clone().any(|v| (v.position[2] - 15.).abs() < 0.01 && v.normal[2] == 127));
    assert!(tiles.filter(|v| v.colour[3] == 0).all(|v| v.normal[2] < 80));
}

#[test]
fn every_roof_slope_starts_at_its_own_walls_eaves_and_moves_with_them() {
    use crate::render::layers::buildings_mesh::{bounds, segment_distance, tests::plan_of_ring};
    let plans: [&[[f32; 2]]; 6] = [
        &[[0., 0.], [14., 0.], [14., 8.], [0., 8.]],
        // L, T and U.
        &[[0., 0.], [20., 0.], [20., 8.], [8., 8.], [8., 18.], [0., 18.]],
        &[[0., 0.], [20., 0.], [20., 8.], [13., 8.], [13., 15.], [6., 15.], [6., 8.], [0., 8.]],
        &[[0., 0.], [24., 0.], [24., 15.], [17., 15.], [17., 8.], [7., 8.], [7., 15.], [0., 15.]],
        // A shallow strip across part of the house's end, and past it.
        &[[0., 0.], [14., 0.], [14., 4.], [15.4, 4.], [15.4, 12.], [14., 12.], [14., 8.], [0., 8.]],
        // The main ridge ends in a cross wing, and a porch is elsewhere.
        &[[0., 0.], [16., 0.], [16., -3.], [23., -3.], [23., 11.], [16., 11.], [16., 8.], [6., 8.], [6., 9.4], [4., 9.4], [4., 8.], [0., 8.]],
    ];
    for (n, ring) in plans.into_iter().enumerate() {
        for roof in [Roof::Gable, Roof::Hip] {
            let mut plan = plan_of_ring(ring, 8.4);
            (plan.parts[0].min, plan.parts[0].max) = bounds(ring);
            plan.parts[0].design.roof = roof;
            let (out, _) = mesh(&plan, CHUNK_VERTICES);
            let kind = |k: u32| out.vertices.iter().filter(move |v| (v.id >> 20) & 15 == k);
            let eaves = out.vertices.iter().filter(|v| (v.id >> 20) & 15 < 5).map(|v| v.position[2]).fold(0., f32::max);
            let low: Vec<_> = kind(TILES).filter(|v| v.colour[3] == 0).collect();
            assert!(low.len() >= 4 && eaves > 4., "{n} {roof:?}: {} slopes, eaves {eaves}", low.len());
            for v in low {
                let [x, y, z] = v.position;
                assert!((eaves - 0.7..=eaves).contains(&z), "{n} {roof:?}: {z} under {eaves}");
                // Over a wall, or where it runs on inside the house.
                let away = (0..ring.len()).map(|i| segment_distance([x, y], ring[i], ring[(i + 1) % ring.len()])).fold(f32::MAX, f32::min);
                assert!(away < 0.8 || plan.distance(0, [x, y]) == 0., "{n} {roof:?}: {away} m off the walls");
            }
            assert!(kind(TILES).all(|v| v.position[2] <= 8.401));
            // Walls and roof find the same shift in buildings.wgsl.
            assert!(out.vertices.iter().all(|v| v.id & 0xfffff == 0));
        }
    }
}

#[test]
fn flat_roofs_get_a_parapet_and_full_chunks_drop_whole_buildings() {
    let mut plan = plan_of(&[[0., 0.], [20., 0.], [20., 14.], [0., 14.]], 12.);
    plan.parts[0].design.roof = Roof::Flat;
    let (out, _) = mesh(&plan, CHUNK_VERTICES);
    let deck: Vec<_> = out.vertices.iter().filter(|v| (v.id >> 20) & 15 == DECK).collect();
    assert_eq!(deck.len(), 4);
    assert!(deck.iter().all(|v| (v.position[2] - (12. - PARAPET)).abs() < 1e-3));
    let (none, whole) = mesh(&plan, 30);
    assert!(!whole && none.vertices.is_empty() && none.indices.is_empty());
}

#[test]
fn shops_face_the_main_street_only() {
    let mut plan = plan_of(&[[0., 0.], [20., 0.], [20., 12.], [0., 12.]], 14.);
    plan.parts[0].design.usage = Use::Apartments;
    let spill = |plan: &Plan| mesh(plan, CHUNK_VERTICES).0.vertices.iter().filter(|v| (v.id >> 20) & 15 == SPILL).map(|v| v.position[1]).fold(f32::NAN, f32::min);
    assert!(spill(&plan).is_nan());
    plan.roads.push(crate::scenery::details::Road {
        line: vec![[-40., -9.], [60., -9.]], class: Class::Primary, width: 0., oneway: false,
        link: false, structure: false, roundabout: false, unpaved: false, covered: false, tunnel: false,
    });
    assert!((spill(&plan) + 3.2).abs() < 0.01);
    // Where shops are mapped, only near them. One off the street has its own window.
    plan.shops = vec![[500., 500.]; MAPPED];
    assert!(spill(&plan).is_nan());
    plan.shops[0] = [10., 6.];
    assert!((spill(&plan) + 3.2).abs() < 0.01);
    plan.parts[0].design.usage = Use::House;
    plan.roads.clear();
    plan.shops[0] = [10., 12.5];
    assert!(spill(&plan) > 0.);
}

#[test]
fn walls_know_their_balconies_and_rails_their_size() {
    let mut plan = plan_of(&[[0., 0.], [20., 0.], [20., 5.], [0., 5.]], 12.);
    plan.parts[0].design.usage = Use::Apartments;
    plan.parts[0].design.roof = Roof::Flat;
    let mut seen = 0;
    for east in 0..20 {
        // The look follows the place.
        plan.parts[0].min[0] = 8. * east as f32;
        plan.parts[0].max[0] = plan.parts[0].min[0] + 20.;
        let (out, _) = mesh(&plan, CHUNK_VERTICES);
        let walls = out.vertices.iter().filter(|v| (v.id >> 20) & 15 == BALCONIES).count();
        let rails: Vec<_> = out.vertices.iter().filter(|v| (v.id >> 20) & 15 == TRIM && v.wall[1] == 80).collect();
        // The two long walls, three storeys each, three sides of a rail.
        assert!(matches!((walls, rails.len()), (0, 0) | (8, 72)), "{walls} {}", rails.len());
        assert!(rails.iter().all(|v| [99, 800].contains(&v.wall[0])));
        seen += walls;
    }
    assert!((8..160).contains(&seen));
}

#[test]
fn balconies_never_reach_over_a_street_or_its_sidewalk() {
    // Two storeys of rails on the south side, by the street's distance.
    let south = |street: f32| (0..20).any(|east| {
        let mut plan = plan_of(&[[0., 0.], [20., 0.], [20., 5.], [0., 5.]], 12.);
        plan.parts[0].design.usage = Use::Apartments;
        plan.parts[0].design.roof = Roof::Flat;
        (plan.parts[0].min[0], plan.parts[0].max[0]) = (8. * east as f32, 8. * east as f32 + 20.);
        plan.roads.push(crate::scenery::details::Road {
            line: vec![[-200., street], [400., street]], class: Class::Residential, width: 6., oneway: false,
            link: false, structure: false, roundabout: false, unpaved: false, covered: false, tunnel: false,
        });
        mesh(&plan, CHUNK_VERTICES).0.vertices.iter().any(|v| v.wall[1] == 80 && v.position[1] < -0.5)
    });
    assert!(!south(-5.) && south(-9.));
}

#[test]
fn a_real_tile_fits_the_budget_with_sound_geometry() {
    let tile = crate::scenery::TileId { z: 14, x: 8549, y: 5810 };
    let plan = Plan::decode(tile, include_bytes!("../../../../scenery/testdata/14-8549-5810.pbf")).unwrap();
    let (mut out, mut plain, mut ec) = (ChunkMesh::default(), ChunkMesh::default(), earcut::Earcut::new());
    let mut total = (0, 0);
    for c in 0..CHUNKS * CHUNKS {
        mesh_chunk(&plan, c, CHUNK_VERTICES, false, &mut ec, &mut out);
        let far = out.vertices.len();
        assert!(mesh_chunk(&plan, c, CHUNK_VERTICES, true, &mut ec, &mut out));
        assert!(far <= out.vertices.len());
        super::super::mesh_chunk(&plan, c, CHUNK_VERTICES, &mut ec, &mut plain);
        total = (total.0 + out.vertices.len(), total.1 + plain.vertices.len());
        assert!(out.indices.iter().all(|&i| (i as usize) < out.vertices.len()));
        assert!(out.vertices.iter().all(|v| v.position.iter().all(|x| x.is_finite())));
    }
    assert!(total.0 < 5 * total.1, "{total:?}");
}
