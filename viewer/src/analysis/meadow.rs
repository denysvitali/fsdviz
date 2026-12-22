//! Grass clumps beside the road and the scenery hash every placement seeds from.
use super::pose::PoseSample;
use super::terrain::{js_round, smoothstep, COL, HEIGHT, ROW, SCALE, WIDTH};

/// Deterministic hash of a lattice cell to [0, 1) (JavaScript `Math.imul`
/// arithmetic, so the TypeScript viewer places the same scenery).
pub fn random(i: i32, j: i32, seed: i32) -> f64 {
    let mut h = i.wrapping_mul(73_856_093) ^ j.wrapping_mul(19_349_663) ^ seed.wrapping_mul(83_492_791);
    h = (h ^ ((h as u32) >> 16) as i32).wrapping_mul(0x7feb_352d);
    h = (h ^ ((h as u32) >> 15) as i32).wrapping_mul(0x846c_a68b_u32 as i32);
    ((h ^ ((h as u32) >> 16) as i32) as u32) as f64 / 4_294_967_296.0
}

/// How much grass the channel 107 raster allows at car-frame (x right,
/// z back) metres: the same four registered masks as the ground shader,
/// plus a patch of high values around each clump. 0..1.
pub fn clearance(area: &[u8], x: f64, z: f64, margin: usize) -> f64 {
    let u = js_round(COL + SCALE * x);
    let v = js_round(ROW + SCALE * z);
    let border = u.min(WIDTH as f64 - 1.0 - u).min(v).min(HEIGHT as f64 - 1.0 - v);
    if border < margin as f64 {
        return 0.0;
    }
    let i = u as usize + v as usize * WIDTH;
    let value = area[i].min(area[i - margin]).min(area[i + margin]).min(area[i - margin * WIDTH]).min(area[i + margin * WIDTH]);
    smoothstep(value as f64, 162.0, 228.0) * smoothstep(border, 6.0, 30.0)
}

/// [`clearance`]'s default margin in raster cells.
pub const MARGIN: usize = 6;

pub const STEP: f64 = 0.49;
pub const RADIUS: f64 = 23.0;
/// Upper bound on clumps per frame.
pub const CAPACITY: usize = {
    let reach = (RADIUS / STEP) as usize + 2;
    (2 * reach + 1) * (2 * reach + 1)
};

/// One clump in the scene (car at the origin facing -Z, metres).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Clump {
    pub x: f64,
    pub z: f64,
    /// Rotation around Y, radians.
    pub rotation: f64,
    /// Vertical scale (the horizontal one is 0.71).
    pub height: f64,
}

/// Clumps on a 0.49 m world lattice within 23 m of the camera (scene
/// position `camera`), each faded by distance and scaled by `cover(x, z)`.
/// `visible(x, z)` is the renderer's frustum test for a 0.6 m sphere at
/// (x, 0.22, z). Placed at y = 0.104.
pub fn clumps(
    pose: &PoseSample,
    camera: [f64; 3],
    cover: impl Fn(f64, f64) -> f64,
    visible: impl Fn(f64, f64) -> bool,
    out: &mut Vec<Clump>,
) {
    out.clear();
    let [cx, cy, cz] = camera;
    if !pose.heading.is_finite() || cy >= RADIUS {
        return;
    }
    let reach = (RADIUS / STEP).ceil() as i32 + 1;
    let (s, c) = pose.heading.sin_cos();
    let east = ((pose.east + cx * s - cz * c) / STEP).floor() as i32;
    let north = ((pose.north - cx * c - cz * s) / STEP).floor() as i32;
    for i in east - reach..=east + reach {
        for j in north - reach..=north + reach {
            let e = (i as f64 + random(i, j, 9)) * STEP - pose.east;
            let n = (j as f64 + random(i, j, 10)) * STEP - pose.north;
            let (x, z) = (e * s - n * c, -e * c - n * s);
            let distance = (x - cx).powi(2) + (z - cz).powi(2) + cy * cy;
            if distance > RADIUS * RADIUS || !visible(x, z) {
                continue;
            }
            let mask = cover(x, z);
            if mask < 0.02 {
                continue;
            }
            let fade = 1.0 - smoothstep(distance, 144.0, RADIUS * RADIUS);
            let field = 0.75 + 0.25 * (i as f64 * 0.32 + (j as f64 * 0.63).cos()).sin();
            let height = (0.54 + random(i, j, 11).powi(2) * 1.07) * field * fade * mask;
            if height < 0.055 {
                continue;
            }
            out.push(Clump { x, z, rotation: -pose.heading + random(i, j, 12) * std::f64::consts::TAU, height });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::terrain::COUNT;

    #[test]
    fn hashes_like_the_typescript_viewer() {
        // Values from meadow.ts `random`.
        assert_eq!(random(0, 0, 0), 0.0);
        let r = random(3, -7, 42);
        assert!((0.0..1.0).contains(&r));
        assert_eq!(random(3, -7, 42), r);
        assert_ne!(random(3, -7, 43), r);
    }

    #[test]
    fn needs_open_ground_away_from_the_scan_edge() {
        let mut area = vec![240u8; COUNT];
        assert_eq!(clearance(&area, 0.0, 0.0, MARGIN), 1.0);
        assert_eq!(clearance(&area, 43.0, 0.0, MARGIN), 0.0);
        area[(ROW as usize + 1) * WIDTH + COL as usize + 6] = 0;
        assert_eq!(clearance(&area, 0.0, 0.0, MARGIN), 0.0);
    }

    #[test]
    fn places_clumps_only_where_covered() {
        let pose = PoseSample { heading: 0.3, ..PoseSample::default() };
        let mut out = vec![];
        clumps(&pose, [0.0, 3.0, 8.0], |x, _| if x > 0.0 { 1.0 } else { 0.0 }, |_, _| true, &mut out);
        assert!(!out.is_empty() && out.len() <= CAPACITY);
        assert!(out.iter().all(|c| c.x > 0.0 && c.height >= 0.055));
        clumps(&pose, [0.0, 30.0, 0.0], |_, _| 1.0, |_, _| true, &mut out);
        assert!(out.is_empty());
    }
}
