use super::*;
use crate::scenery::mvt::overture::{Height, Roof};
use crate::scenery::mvt::{self, Footprint};

const TILE: &[u8] = include_bytes!("../../../scenery/testdata/14-8549-5810.pbf");

fn tile() -> TileId {
    TileId { z: 14, x: 8549, y: 5810 }
}

/// Squares in tile units (u, v down, clockwise from above like MVT).
fn square(b: &mut Buildings, u: f32, v: f32, s: f32, height: f32, min_height: f32) {
    let start = b.rings.len();
    let at = b.points.len();
    b.points.extend_from_slice(&[[u, v], [u + s, v], [u + s, v + s], [u, v + s]]);
    b.rings.push(at..at + 4);
    b.footprints.push(Footprint { rings: start..start + 1, height, min_height, colour: None, design: Default::default() });
}

/// One building with this outline, in local metres.
pub fn plan_of(outline: &[[f32; 2]; 4], height: f32) -> Plan {
    let mut b = Buildings::default();
    square(&mut b, 0.51, 0.51, 0.01, height, 0.0);
    let mut plan = Plan::new(tile(), &b);
    plan.points.copy_from_slice(outline);
    (plan.parts[0].min, plan.parts[0].max) = bounds(outline);
    plan
}

/// The same for any outline, counterclockwise.
pub fn plan_of_ring(ring: &[[f32; 2]], height: f32) -> Plan {
    let mut plan = plan_of(&[[0.; 2]; 4], height);
    plan.points = ring.to_vec();
    plan.rings = std::iter::once(0..ring.len()).collect();
    plan
}

#[test]
fn tile_frame_matches_exact_tile_coordinates() {
    let frame = TileFrame::new(tile());
    for (u, v) in [(0.0, 0.0), (0.5, 0.5), (0.13, 0.77), (1.0, 1.0), (-0.05, 1.04)] {
        let (e, n) = tile().local(f64::from(u), f64::from(v));
        let p = frame.local(u, v);
        assert!((f64::from(p[0]) - e).abs() < 0.01 && (f64::from(p[1]) - n).abs() < 0.01, "{u} {v}: {p:?} vs {e} {n}");
    }
    assert!(frame.local(0.5, 0.5)[0].abs() < 1e-3);
    // v grows southward.
    assert!(frame.local(0.5, 0.0)[1] > 0.0 && frame.local(1.0, 0.5)[0] > 0.0);
}

#[test]
fn both_views_estimate_unspecified_heights_from_the_footprint() {
    let mut b = Buildings::default();
    square(&mut b, 0.4, 0.4, 0.003, mvt::DEFAULT_HEIGHT, 0.);
    square(&mut b, 0.5, 0.5, 0.015, mvt::DEFAULT_HEIGHT, 0.);
    square(&mut b, 0.6, 0.6, 0.015, 13., 0.);
    b.footprints[0].design.height = Height::Missing;
    b.footprints[1].design.height = Height::Missing;
    let plan = Plan::new(tile(), &b);
    assert!(plan.parts[0].height < 3.5);
    assert!(plan.parts[1].height > 8.);
    assert_eq!(plan.parts[2].height, 13.);
    for part in &plan.parts {
        assert_eq!(style::Style::of(part, 500., plan.palette).height, part.height);
    }
}

#[test]
fn keeps_only_footprints_whose_centroid_is_inside_the_tile() {
    let mut b = Buildings::default();
    square(&mut b, 0.4, 0.4, 0.01, 10.0, 0.0); // inside
    square(&mut b, -0.008, 0.2, 0.01, 10.0, 0.0); // straddles the west edge, centroid outside
    square(&mut b, 0.995, 0.6, 0.008, 10.0, 0.0); // straddles the east edge, centroid inside
    square(&mut b, 0.3, 1.01, 0.01, 10.0, 0.0); // buffer only
    let plan = Plan::new(tile(), &b);
    assert_eq!(plan.parts.len(), 2);
    // The neighbour to the east drops the one this tile kept, and keeps none twice.
    let east = TileId { x: tile().x + 1, ..tile() };
    let mut shifted = b.clone();
    for p in &mut shifted.points {
        p[0] -= 1.0;
    }
    assert!(Plan::new(east, &shifted).parts.is_empty());
    // Chunks follow the centroid: (0.405, 0.405) → chunk (3, 3).
    assert_eq!(plan.parts[0].chunk as usize, 3 * CHUNKS + 3);
    assert_eq!(plan.chunks[3 * CHUNKS + 3], vec![0]);
}

#[test]
fn meshes_walls_roofs_and_undersides_facing_out() {
    let mut b = Buildings::default();
    square(&mut b, 0.5, 0.5, 0.001, 12.0, 0.0);
    square(&mut b, 0.501, 0.5, 0.001, 20.0, 6.0);
    b.footprints[0].design.roof = Roof::Flat;
    let plan = Plan::new(tile(), &b);
    // Normalised to counterclockwise in (east, north).
    assert!(area(&plan.points[plan.rings[0].clone()]) > 0.0);
    let mut mesh = ChunkMesh::default();
    let mut ec = earcut::Earcut::new();
    assert!(mesh_chunk(&plan, plan.parts[0].chunk as usize, CHUNK_VERTICES, &mut ec, &mut mesh));
    // 4 walls × 4 + roof 4, then 16 + roof 4 + underside 4.
    assert_eq!(mesh.vertices.len(), 20 + 24);
    assert_eq!(mesh.indices.len(), 3 * (8 + 2) + 3 * (8 + 2 + 2));
    let centre = |id: u32| {
        let p = &plan.points[plan.rings[plan.parts[id as usize].rings.start].clone()];
        [p.iter().map(|q| q[0]).sum::<f32>() / 4.0, p.iter().map(|q| q[1]).sum::<f32>() / 4.0]
    };
    for t in mesh.indices.chunks_exact(3) {
        let [a, b, c] = [0, 1, 2].map(|k| glam::Vec3::from(mesh.vertices[t[k] as usize].position));
        let face = (b - a).cross(c - a).normalize();
        let v = mesh.vertices[t[0] as usize];
        let n = glam::Vec3::new(f32::from(v.normal[0]), f32::from(v.normal[1]), f32::from(v.normal[2])) / 127.0;
        // Winding matches the stored normal (front faces outward)...
        assert!(face.dot(n) > 0.99, "{face} vs {n}");
        // ...and walls point away from the footprint centre.
        if n.z.abs() < 0.5 {
            let mid = (a + b + c) / 3.0;
            let o = centre(v.id);
            assert!((mid.x - o[0]) * n.x + (mid.y - o[1]) * n.y > 0.0);
        }
    }
    let heights: Vec<f32> = mesh.vertices.iter().filter(|v| v.id == 1).map(|v| v.position[2]).collect();
    assert!(heights.iter().all(|&h| h == 6.0 || h == 20.0));
}

#[test]
fn mapped_roofs_and_balconies_respect_placement_and_budget() {
    let mut b = Buildings::default();
    square(&mut b, 0.51, 0.51, 0.01, 9.0, 0.0);
    let mut plan = Plan::new(tile(), &b);
    plan.points.copy_from_slice(&[[0., 0.], [12., 0.], [12., 8.], [0., 8.]]);
    let chunk = plan.parts[0].chunk as usize;
    let mut mesh = ChunkMesh::default();
    let mut ec = earcut::Earcut::new();
    plan.parts[0].design.roof = Roof::Gable;
    plan.parts[0].design.rise = 2.;
    assert!(mesh_chunk(&plan, chunk, 30, &mut ec, &mut mesh));
    assert_eq!(mesh.vertices[2].position[2], 7.);
    assert_eq!(mesh.vertices[18].position[2], 9.);
    assert_eq!(mesh.vertices[18].normal[2], 0);
    plan.parts[0].design.roof = Roof::Flat;
    plan.parts[0].design.usage = Use::Apartments;
    plan.parts[0].design.floors = 3;
    assert!(mesh_chunk(&plan, chunk, 91, &mut ec, &mut mesh));
    assert_eq!(mesh.vertices.len(), 20);
    assert!(mesh_chunk(&plan, chunk, 92, &mut ec, &mut mesh));
    assert_eq!(mesh.vertices.len(), 92);
    assert!(mesh.vertices.iter().all(|v| v.id & 0xfffff == 0));
    assert!(mesh.vertices[20..].iter().all(|v| v.id >> 20 == 5));
    assert!(mesh.vertices.iter().all(|v| v.position[2] <= 9.));
}

#[test]
fn hip_roof_preserves_peak_and_fits_whole_walls_within_budget() {
    let mut b = Buildings::default();
    square(&mut b, 0.51, 0.51, 0.01, 5.0, 0.0);
    let mut plan = Plan::new(tile(), &b);
    plan.points.copy_from_slice(&[[0., 0.], [12., 0.], [12., 8.], [0., 8.]]);
    plan.parts[0].design.roof = Roof::Hip;
    plan.parts[0].design.rise = 1.6;
    let chunk = plan.parts[0].chunk as usize;
    let mut mesh = ChunkMesh::default();
    let mut ec = earcut::Earcut::new();
    assert!(!mesh_chunk(&plan, chunk, 29, &mut ec, &mut mesh));
    assert!(mesh.vertices.is_empty());
    assert!(mesh_chunk(&plan, chunk, 30, &mut ec, &mut mesh));
    assert_eq!(mesh.vertices.len(), 30);
    assert_eq!(std::mem::size_of::<Vertex>(), 28);
    for (i, wall) in mesh.vertices[..16].chunks_exact(4).enumerate() {
        let width = if i % 2 == 0 { 1200 } else { 800 };
        assert_eq!(wall[0].wall, [width, 340]);
        assert_eq!(wall[0].normal[3], 0);
        assert_eq!(wall[1].normal[3], if i == 0 { -127 } else { 127 });
        assert_eq!((wall[0].colour[3], wall[2].colour[3]), (0, 255));
    }
    for v in &mesh.vertices[16..] {
        let centre = [0, 1].map(|i| v.position[i] + (f32::from(v.wall[i]) - 32768.) * 0.01);
        assert!((centre[0] - 6.).abs() < 0.01 && (centre[1] - 4.).abs() < 0.01);
    }
    let mut area = 0.0;
    for t in mesh.indices[24..].chunks_exact(3) {
        let [a, b, c] = [0, 1, 2].map(|k| glam::Vec3::from(mesh.vertices[t[k] as usize].position));
        let cross = (b - a).cross(c - a);
        assert!(cross.z > 0.0 && c.z == 5.0);
        area += cross.z * 0.5;
    }
    assert!((area - 96.0).abs() < 0.001);
    plan.parts[0].min_height = 1.0;
    assert!(map::ridged(&plan, &plan.parts[0]).is_none());
    plan.parts[0].min_height = 0.0;
    plan.parts[0].design.roof = Roof::Flat;
    assert!(map::ridged(&plan, &plan.parts[0]).is_none());
}

#[test]
fn an_l_shaped_house_has_ridges_in_satellite_too() {
    let ring = [[0., 0.], [16., 0.], [16., 8.], [8., 8.], [8., 15.], [0., 15.]];
    let mut plan = plan_of_ring(&ring, 8.4);
    plan.parts[0].design.roof = Roof::Gable;
    let mut mesh = ChunkMesh::default();
    assert!(mesh_chunk(&plan, plan.parts[0].chunk as usize, CHUNK_VERTICES, &mut earcut::Earcut::new(), &mut mesh));
    let (walls, roof) = mesh.vertices.split_at(4 * ring.len());
    let eaves = walls.iter().map(|v| v.position[2]).fold(0., f32::max);
    // Two storeys below the ridge, not a flat block of three.
    assert!((5.0..7.2).contains(&eaves), "{eaves}");
    let (lo, hi) = roof.iter().map(|v| v.position[2]).fold((f32::MAX, 0f32), |(a, b), z| (a.min(z), b.max(z)));
    assert!((lo - eaves).abs() < 0.01 && (hi - 8.4).abs() < 0.01);
    // Seen from above it covers the whole plan.
    let slopes = |p: glam::Vec2| mesh.indices.chunks_exact(3).any(|t| {
        let [a, b, c] = [0, 1, 2].map(|k| mesh.vertices[t[k] as usize]);
        a.normal[2] > 0 && winds(&[a, b, c].map(|v| [v.position[0], v.position[1]]), p.to_array())
    });
    for x in 0..16 {
        for y in 0..15 {
            let p = glam::Vec2::new(x as f32 + 0.43, y as f32 + 0.57);
            assert!(!winds(&ring, p.to_array()) || slopes(p), "{p}");
        }
    }
}

#[test]
fn roofs_leave_courtyards_open() {
    let mut b = Buildings::default();
    // 40 m square with a 20 m courtyard (hole counterclockwise in u, v).
    let s = 40.0 / tile().width_m() as f32;
    b.points.extend_from_slice(&[[0.5, 0.5], [0.5 + s, 0.5], [0.5 + s, 0.5 + s], [0.5, 0.5 + s]]);
    let q = s / 4.0;
    b.points.extend_from_slice(&[[0.5 + q, 0.5 + q], [0.5 + q, 0.5 + 3.0 * q], [0.5 + 3.0 * q, 0.5 + 3.0 * q], [0.5 + 3.0 * q, 0.5 + q]]);
    b.rings = vec![0..4, 4..8];
    b.footprints.push(Footprint { rings: 0..2, height: 10.0, min_height: 0.0, colour: Some([255, 0, 0]), design: Default::default() });
    let plan = Plan::new(tile(), &b);
    assert_eq!(plan.parts[0].rings.len(), 2);
    let mut mesh = ChunkMesh::default();
    mesh_chunk(&plan, plan.parts[0].chunk as usize, CHUNK_VERTICES, &mut earcut::Earcut::new(), &mut mesh);
    // Roof area = 40² − 20² (to 1%).
    let roof: f32 = mesh
        .indices
        .chunks_exact(3)
        .filter(|t| mesh.vertices[t[0] as usize].normal[2] > 100)
        .map(|t| {
            let [a, b, c] = [0, 1, 2].map(|k| glam::Vec3::from(mesh.vertices[t[k] as usize].position));
            (b - a).cross(c - a).length() * 0.5
        })
        .sum();
    assert!((roof - 1200.0).abs() < 12.0, "{roof}");
    // 8 walls (outer and courtyard).
    assert_eq!(mesh.vertices.iter().filter(|v| v.normal[2] == 0).count(), 32);
    // The OSM colour is softened toward the palette.
    let c = mesh.vertices[0].colour;
    assert!(c[0] > c[1] && c[1] > 50);
    // A point in the courtyard is outside the building; walls are at 0.
    let centre = [plan.points[0][0] + 20.0, plan.points[0][1] + 20.0];
    assert!(plan.distance(0, centre) > 4.0);
    assert_eq!(plan.distance(0, [plan.points[0][0] + 5.0, plan.points[0][1] + 5.0]), 0.0);
}

#[test]
fn chunk_budget_drops_parts_instead_of_overflowing() {
    let mut b = Buildings::default();
    for k in 0..30 {
        square(&mut b, 0.51 + k as f32 * 0.003, 0.51, 0.002, 10.0, 0.0);
    }
    let plan = Plan::new(tile(), &b);
    let mut mesh = ChunkMesh::default();
    let mut ec = earcut::Earcut::new();
    assert!(!mesh_chunk(&plan, plan.parts[0].chunk as usize, 200, &mut ec, &mut mesh));
    assert!(mesh.vertices.len() <= 200 && !mesh.vertices.is_empty());
    assert!(mesh.indices.iter().all(|&i| (i as usize) < mesh.vertices.len()));
}

#[test]
fn real_tile_meshes_within_budget_and_finds_parts_near_points() {
    let plan = Plan::decode(tile(), TILE).unwrap();
    assert!(plan.land.patches.iter().any(|p| p.surface == mvt::ground::Surface::Water));
    assert!(plan.parts.len() > 20);
    let mut mesh = ChunkMesh::default();
    let mut ec = earcut::Earcut::new();
    let mut total = 0;
    for c in 0..CHUNKS * CHUNKS {
        mesh_chunk(&plan, c, CHUNK_VERTICES, &mut ec, &mut mesh);
        assert!(mesh.indices.len() % 3 == 0 && mesh.indices.iter().all(|&i| (i as usize) < mesh.vertices.len()));
        assert!(mesh.vertices.iter().all(|v| v.position.iter().all(|x| x.is_finite())));
        total += mesh.vertices.len();
    }
    assert!(total > 100);
    // Every part is found from its own first point, and the box test holds.
    for (id, part) in plan.parts.iter().enumerate() {
        let p = plan.points[plan.rings[part.rings.start].start];
        let mut found = false;
        plan.near(p, 1.0, |i| found |= i as usize == id);
        assert!(found && plan.distance(id as u32, p) < 0.01);
    }
}
