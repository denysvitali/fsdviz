//! Parking scans, Autopark bays and the 360° contour. The
//! browser decodes the JPEG tiles; these functions turn the pixels into
//! geometry. Road paint from the surface scans is in the submodules: `feed`
//! picks the scans, `memory` accumulates them, `marks` reads the markings. Coordinates: tile points in the keyframe's car frame
//! (forward, left, up); contour and bays in Three's car frame (x right,
//! y up, z back).
use crate::log::model::{Bay, Tile};

/// Surface mask size in pixels (3.75 cm cells).
pub const SURFACE: [usize; 2] = [510, 622];
/// Dense tile size in pixels per slice (7.5 cm cells).
pub const DENSE: [usize; 2] = [255, 311];
/// Most voxels drawn per keyframe.
pub const MAX_VOXELS: usize = 50_000;
/// Contour colour (gold) and bay outline colour (cyan), sRGB hex.
pub const CONTOUR_COLOR: u32 = 0xffac22;
pub const BAY_COLOR: u32 = 0x00dfdd;

fn step(tile: &Tile) -> f64 {
    if tile.dense {
        0.075
    } else {
        0.0375
    }
}

/// Voxels of a dense tile's RGBA pixels (`255 × 311·layers`). Each JPEG
/// stacks two or three height slices; the first row is the far forward
/// bound and columns run left to right. Samples every other row and column
/// above 10 cm, intensity under 85. Emits (forward, left, height).
pub fn voxels(tile: &Tile, pixels: &[u8], mut emit: impl FnMut(f64, f64, f64)) {
    let (w, h) = (DENSE[0], DENSE[1]);
    let step = step(tile);
    for layer in 0..tile.layers as usize {
        let z = tile.z as f64 + layer as f64 * step;
        if z < 0.1 {
            continue;
        }
        for row in (0..h).step_by(2) {
            for col in (0..w).step_by(2) {
                if pixels.get(((layer * h + row) * w + col) * 4).is_some_and(|&p| p < 85) {
                    emit(tile.x as f64 - row as f64 * step, tile.y as f64 - col as f64 * step, z);
                }
            }
        }
    }
}

/// A voxel's colour by height (HSL 0.63 − 0.19z, 0.86, 0.38 + 0.095z) as
/// RGB 0–1 floats (Three's `setHSL`, before colour management).
pub fn voxel_color(z: f64) -> [f32; 3] {
    hsl(0.63 - 0.19 * z, 0.86, 0.38 + z * 0.095)
}

// Three's Color.setHSL (hue wraps, saturation and lightness clamp).
fn hsl(h: f64, s: f64, l: f64) -> [f32; 3] {
    let h = h.rem_euclid(1.0);
    let (s, l) = (s.clamp(0.0, 1.0), l.clamp(0.0, 1.0));
    if s == 0.0 {
        return [l as f32; 3];
    }
    let p = if l <= 0.5 { l * (1.0 + s) } else { l + s - l * s };
    let q = 2.0 * l - p;
    let hue = |t: f64| {
        let t = t.rem_euclid(1.0);
        if t < 1.0 / 6.0 {
            q + (p - q) * 6.0 * t
        } else if t < 0.5 {
            p
        } else if t < 2.0 / 3.0 {
            q + (p - q) * 6.0 * (2.0 / 3.0 - t)
        } else {
            q
        }
    };
    [hue(h + 1.0 / 3.0) as f32, hue(h) as f32, hue(h - 1.0 / 3.0) as f32]
}

pub mod bars;
pub mod feed;
pub mod marks;
pub mod memory;
pub mod symbol;
pub mod trace;
pub mod tracer;
#[cfg(any(test, target_arch = "wasm32"))]
pub(crate) mod worker;
#[cfg(test)]
#[path = "parking/tests.rs"]
mod paint_tests;
/// The recorded mask as it is, for the diagnostic layers: white, with the
/// reported red − 20 as opacity.
pub fn raw_mask(mut rgba: Vec<u8>) -> Vec<u8> {
    for p in rgba.chunks_exact_mut(4) {
        let alpha = p[0].saturating_sub(20);
        p.copy_from_slice(&[255, 255, 255, alpha]);
    }
    rgba
}

/// Centre of the surface plane (510 × 622 cells, 3.75 cm) in the
/// keyframe's Three frame, 8.1 cm above the road.
pub fn surface_center(tile: &Tile) -> [f64; 3] {
    let s = step(tile);
    [-(tile.y as f64) + (509.0 * s) / 2.0, 0.081, -(tile.x as f64) + (621.0 * s) / 2.0]
}

/// The 360° contour reference point: 1.45 m ahead of the rear axle (x, z).
pub const CONTOUR_ORIGIN: [f64; 2] = [0.0, -1.45];

/// The 360° contour (type 15, 360 forward/left cm pairs from the rear
/// axle, cast around a point 1.45 m ahead): adjacent returns as (index
/// of `a`, `[a, b]` in x, z), skipping the 7 m sensor horizon and jumps
/// over 35 cm.
pub fn ring_segments(ring: &[i16]) -> impl Iterator<Item = (usize, [[f64; 2]; 2])> + '_ {
    let n = ring.len() & !1;
    let at = move |i: usize| (ring[i] as f64, ring[i + 1] as f64);
    // Integer centimetres and their squared differences fit exactly in f64.
    let squared = |x: f64, y: f64| x * x + y * y;
    (0..n).step_by(2).filter_map(move |i| {
        let j = (i + 2) % n;
        let ((a0, a1), (b0, b1)) = (at(i), at(j));
        if squared(a0 - 145., a1) >= 695. * 695. || squared(a0 - b0, a1 - b1) > 35. * 35. {
            return None;
        }
        Some((i / 2, [[-a1 / 100.0, -a0 / 100.0], [-b1 / 100.0, -b0 / 100.0]]))
    })
}

/// [`ring_segments`] as bands `[outer a, inner a, outer b, inner b]`, the
/// inner edge 3.2 % closer to [`CONTOUR_ORIGIN`]; outer edges sit 7.5 cm
/// up, inner 23.5 cm (triangles 0-1-2, 2-1-3).
pub fn contour(ring: &[i16]) -> Vec<[[f64; 2]; 4]> {
    let [ox, oz] = CONTOUR_ORIGIN;
    let inner = |[x, z]: [f64; 2]| [ox + (x - ox) * 0.968, oz + (z - oz) * 0.968];
    ring_segments(ring).map(|(_, [a, b])| [a, inner(a), b, inner(b)]).collect()
}

/// Contour band heights: outer and inner edge.
pub const CONTOUR_HEIGHTS: [f64; 2] = [0.075, 0.235];

/// A bay's outline as four 9 cm bands (one per side), each `[a outer,
/// a inner, b outer, b inner]` in (x, z) at 10.4 cm. The rectangle is
/// traced without inferring availability from its code.
pub fn bay_outline(bay: &Bay) -> [[[f64; 2]; 4]; 4] {
    let (x, y, dx, dy) = (bay.x as f64, bay.y as f64, bay.dx as f64, bay.dy as f64);
    let (length, width) = (bay.length as f64, bay.width as f64);
    let mut sides = [[[0.0; 2]; 4]; 4];
    for (side, quad) in sides.iter_mut().enumerate() {
        let sign = if side < 2 { 1.0 } else { -1.0 };
        // Vertex order k = 0, 1, 2, 3 of the six-vertex strip [0, 1, 2, 2, 1, 3].
        for (k, v) in quad.iter_mut().enumerate() {
            let inner = (k % 2) as f64;
            let end = if k < 2 { -1.0 } else { 1.0 };
            let u = if side % 2 == 0 { sign } else { end } * (length / 2.0 - inner * 0.09);
            let w = if side % 2 == 1 { sign } else { end } * (width / 2.0 - inner * 0.09);
            *v = [-y - dy * u - dx * w, -x - dx * u + dy * w];
        }
    }
    sides
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::log::model::{compose, Blob, Transform};

    #[test]
    fn rotates_a_named_keyframe_translation_into_the_car_frame() {
        let pose = compose(
            Transform { x: 5.0, y: -2.0, angle: std::f64::consts::FRAC_PI_2 },
            Transform { x: 4.0, y: 1.0, angle: -std::f64::consts::FRAC_PI_2 },
        );
        assert!((pose.x - 4.0).abs() < 1e-9 && (pose.y - 2.0).abs() < 1e-9 && pose.angle.abs() < 1e-9);
    }

    fn tile(dense: bool, layers: u8) -> Tile {
        Tile { jpeg: Blob::Memory { chunk: 0, start: 0, len: 0 }, x: 14.0, y: 9.0, z: 0.0, layers, dense }
    }

    #[test]
    fn maps_stacked_rows_to_forward_left_and_height_skipping_ground() {
        let mut pixels = vec![255u8; 255 * 311 * 3 * 4];
        for layer in 0..3 {
            pixels[((311 * layer + 4) * 255 + 2) * 4] = 0;
        }
        let mut points = vec![];
        voxels(&tile(true, 3), &pixels, |x, y, z| points.push([x, y, z]));
        assert_eq!(points.len(), 1);
        let [x, y, z] = points[0];
        assert!((x - 13.7).abs() < 1e-9 && (y - 8.85).abs() < 1e-9 && (z - 0.15).abs() < 1e-9);
    }

    #[test]
    fn contour_skips_the_horizon_and_jumps() {
        // A 2 m circle around the reference point, one return at the horizon.
        let mut ring = vec![0i16; 720];
        for k in 0..360 {
            let a = (k as f64).to_radians();
            ring[2 * k] = (145.0 + 200.0 * a.cos()).round() as i16;
            ring[2 * k + 1] = (200.0 * a.sin()).round() as i16;
        }
        assert_eq!(contour(&ring).len(), 360);
        ring[10] = 145 + 700;
        assert_eq!(contour(&ring).len(), 358);
        let band = contour(&ring)[0];
        // The first return sits 2 m ahead of the reference, 1.45 m ahead of the origin.
        assert!((band[0][1] + 3.45).abs() < 1e-9 && (band[1][1] + 1.45 + 2.0 * 0.968).abs() < 1e-9);
    }

    #[test]
    fn bay_outline_traces_the_rectangle() {
        let bay = Bay { x: 5.0, y: 2.0, dx: 1.0, dy: 0.0, length: 5.0, width: 2.5 };
        let sides = bay_outline(&bay);
        // Side 0: the far end (u = +2.5) across the full width.
        assert_eq!(sides[0][0], [-2.0 + 1.25, -7.5]);
        assert_eq!(sides[0][2], [-2.0 - 1.25, -7.5]);
        assert!((sides[0][1][1] + 7.41).abs() < 1e-9);
        assert!(sides.iter().flatten().all(|p| (p[0] + 2.0).abs() <= 1.25 + 1e-9 && (p[1] + 5.0).abs() <= 2.5 + 1e-9));
        let mask = raw_mask(vec![10, 0, 0, 0, 255, 0, 0, 0]);
        assert_eq!(mask, [255, 255, 255, 0, 255, 255, 255, 235]);
        assert!(voxel_color(0.5)[2] > voxel_color(0.5)[0]);
        let c = surface_center(&tile(false, 1));
        assert!((c[0] - (-9.0 + 509.0 * 0.0375 / 2.0)).abs() < 1e-9);
    }
}
