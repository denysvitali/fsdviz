//! Spares the road shader most of the path.
use crate::render::layers::aerial::MAX_POINTS;
#[cfg(test)]
use crate::render::layers::aerial::RoadMask;

/// Bounds on the nearest path segment per 4 m square around the car.
/// See road_at in aerial.wgsl for the matching grid and byte packing.
pub fn segments(points: &[[f32; 2]]) -> [[u32; 4]; 64] {
    use glam::Vec4;
    let mut grid = [[0; 4]; 64];
    if points.len() <= 8 { return grid; }

    // Project four adjacent cells together.
    let mut offsets = [[Vec4::ZERO; 3]; MAX_POINTS - 1];
    let offsets = &mut offsets[..points.len() - 1];
    for (i, cells) in grid.iter_mut().enumerate() {
        let x = Vec4::new(-30., -26., -22., -18.) + (i % 4) as f32 * 16.;
        let z = (i / 4) as f32 * 4. - 42.;
        let mut best = [Vec4::splat(f32::INFINITY); 3];
        for (offset, pair) in offsets.iter_mut().zip(points.windows(2)) {
            let [ax, az] = pair[0];
            let (dx, dz) = (pair[1][0] - ax, pair[1][1] - az);
            let norm = (dx * dx + dz * dz).max(1e-6);
            let t = (((x - ax) * dx + (z - az) * dz) / norm).clamp(Vec4::ZERO, Vec4::ONE);
            let (u, v) = (x - ax - dx * t, (z - az) - dz * t);
            let d = u * u + v * v;
            *offset = [u, v, d];
            let nearer = d.cmplt(best[2]);
            best = std::array::from_fn(|j| Vec4::select(nearer, offset[j], best[j]));
        }
        // For a move h from the centre, squared distance to a segment
        // with offset a grows by at least 2 a·h (convexity), and to
        // the winner b by at most 2 b·h + |h|² (keep its old point).
        // Each component of h is at most 2 m. Allow 0.1 m² for roundoff.
        let [u, v, d] = best;
        let mut first = Vec4::splat(points.len() as f32);
        let mut last = Vec4::ZERO;
        for (k, &[a, b, r]) in offsets.iter().enumerate() {
            let candidate = r.cmple(d + 8.1 + 4. * ((a - u).abs() + (b - v).abs()));
            let index = Vec4::splat(k as f32);
            first = Vec4::select(candidate, first.min(index), first);
            last = Vec4::select(candidate, index, last);
        }
        // A malformed path with no finite distances falls back to the full scan.
        let span = first + (last + 2.) * 256.;
        *cells = Vec4::select(first.cmple(last), span, Vec4::splat((points.len() << 8) as f32)).to_array().map(|v| v as u32);
    }
    grid
}

#[test]
fn path_grid_keeps_ties_and_limits_the_search_even_far_from_a_straight() {
    let points: Vec<_> = (0..MAX_POINTS).map(|i| [0., i as f32 - 32.]).collect();
    let grid = segments(&points);
    // The same longitudinal span at the verge and 30 metres to the side.
    for &cell in &grid.as_flattened()[128..144] {
        let range = (cell & 255)..(cell >> 8);
        // The row spans z = -12..-8, including both segments at each end.
        assert!(range.contains(&19) && range.contains(&25));
        assert!(range.len() < 16);
    }
    let repeated = segments(&[[1., 2.]; MAX_POINTS]);
    assert!(repeated.iter().flatten().all(|&span| span == (MAX_POINTS as u32) << 8));
}

#[test]
fn path_grid_keeps_nearest_segments_at_corners_and_on_a_hairpin() {
    let points: Vec<_> = (0..MAX_POINTS).map(|i| {
        let angle = i as f32 * 0.17;
        [angle.sin() * 13., (angle * 2.).sin() * 27. - 12.]
    }).collect();
    let path = RoadMask { points, half: [2., 4.] };
    let grid = segments(&path.points);
    let mut saved = 0;
    for (i, &cell) in grid.iter().flatten().enumerate() {
        let range = (cell & 255) as usize..(cell >> 8) as usize;
        saved += MAX_POINTS - range.len();
        let local = RoadMask { points: path.points[range].to_vec(), half: path.half };
        for x in 0..=4 {
            for z in 0..=4 {
                let p = ((i % 16 * 4 + x) as f32 - 32., (i / 16 * 4 + z) as f32 - 44.);
                assert_eq!(local.beyond(p.0, p.1), path.beyond(p.0, p.1));
            }
        }
    }
    assert!(saved > MAX_POINTS * 64);
}
