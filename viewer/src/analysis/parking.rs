//! Parking scans, Autopark bays and the 360° contour. The
//! browser decodes the JPEG tiles; these functions turn the pixels into
//! geometry. Coordinates: tile points in the keyframe's car frame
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

mod stripes;
mod triangles;
pub use stripes::Bars;
pub use triangles::Triangle;

const CELL: f32 = 0.0375;
const ORIGIN: glam::Vec2 = glam::Vec2::new((SURFACE[0] - 1) as f32 / 2., (SURFACE[1] - 1) as f32 / 2.);

/// Register a pixel offset from the centre of an earlier surface.
fn reproject(p: glam::Vec2, placement: glam::Mat4) -> glam::Vec2 {
    let q = placement.transform_point3(glam::Vec3::new(p.x * CELL, 0., p.y * CELL));
    glam::Vec2::new(q.x, q.z) / CELL
}

/// Reuse the decoded pixels for the paint mask. Alpha is always the
/// reported red − 20. The blue channel identifies possible zebra bars
/// for regional colouring. Red stencils fitted paint in the live view.
pub fn paint_mask(rgba: Vec<u8>) -> Vec<u8> {
    fitted_mask(rgba).0
}

pub fn fitted_mask(mut rgba: Vec<u8>) -> (Vec<u8>, Option<Bars>) {
    for p in rgba.chunks_exact_mut(4) {
        let alpha = p[0].saturating_sub(20);
        p.copy_from_slice(&[255, 255, 255, alpha]);
    }
    let [w, h] = SURFACE;
    if rgba.len() == w * h * 4 {
        // Overlapping cuts revisit the same core many times. One bit
        // per centre avoids repainting its whole neighbourhood.
        let mut bars = vec![0_u64; (w * h).div_ceil(64)];
        zebra(&mut rgba, &mut bars, w, h, false, |x, y| Some(y * w + x));
        zebra(&mut rgba, &mut bars, h, w, false, |x, y| Some(x * w + y));
        // A turn puts the bars up to 45° from either axis. Walk both
        // diagonals without resampling the image or its opacity.
        let n = (w + h) / 2;
        for flip in [false, true] {
            zebra(&mut rgba, &mut bars, n, n, true, |x, y| {
                let u = (x + y).wrapping_sub(h / 2);
                let v = (x + h / 2).wrapping_sub(y);
                (u < w && v < h).then(|| v * w + if flip { w - 1 - u } else { u })
            });
        }
        if bars.iter().any(|&b| b != 0) {
            let fit = stripes::refine(&mut rgba);
            return (rgba, fit);
        }
    }
    (rgba, None)
}

/// Find at least three broad, regularly spaced bars in two cuts about
/// a metre apart. A cell is 3.75 cm, a diagonal step sqrt(2) times that.
/// Test centre spacing as well as the gap to reject hatched islands.
fn zebra(mask: &mut [u8], bars: &mut [u64], width: usize, height: usize, diagonal: bool, at: impl Fn(usize, usize) -> Option<usize>) {
    // Centres are doubled to keep the half-cell for odd widths.
    let (bar, gap, pitch, depth, overlap) = if diagonal {
        (6..=16, 4..=17, 26..=52, 16, 32)
    } else {
        (9..=22, 6..=24, 36..=72, 20, 45)
    };
    let mut bands = Vec::new();
    for y in (0..height).step_by(4) {
        let ink = |x| at(x, y).is_some_and(|i| mask[i * 4 + 3] > 96);
        let (mut x, mut start, mut end, mut centre, mut count) = (0, 0, 0, 0, 0);
        while x < width {
            if !ink(x) { x += 1; continue; }
            let left = x;
            while x < width && ink(x) { x += 1; }
            if !bar.contains(&(x - left)) { continue; }
            if count == 0 || !gap.contains(&(left - end)) || !pitch.contains(&(left + x - centre)) {
                if count >= 3 { bands.push((y, start, end)); }
                start = left;
                count = 0;
            }
            end = x;
            centre = left + x;
            count += 1;
        }
        if count >= 3 { bands.push((y, start, end)); }
    }
    // Prefer the widest baseline. Rounded ends or merged outer bars
    // can leave only a few matching cuts in the middle of a crossing.
    let mut next = 0;
    for &(y, left, right) in &bands {
        while next < bands.len() && bands[next].0 < y + depth { next += 1; }
        let end = next + bands[next..].partition_point(|r| r.0 <= y + depth + 12);
        let Some(&(z, a, b)) = bands[next..end].iter().rev()
            .find(|&&(_, a, b)| right.min(b) >= left.max(a) + overlap)
        else { continue };
        // Include the outer strokes, but follow the measured paint only
        // to its first gap. A nearby white arrow must keep its own colour.
        let mid = (y + z) / 2;
        let (pad, reach) = if diagonal { (44, 32) } else { (48, 48) };
        for u in (left.min(a).saturating_sub(pad)..(right.max(b) + pad).min(width)).step_by(3) {
            let ink = |v| at(u, v).is_some_and(|i| mask[i * 4 + 3] > 64);
            if !ink(mid) { continue; }
            let (mut lo, mut hi) = (mid, mid);
            while lo > y.saturating_sub(reach) && ink(lo - 1) { lo -= 1; }
            while hi < (z + reach).min(height) && ink(hi) { hi += 1; }
            if hi - lo < depth { continue; }
            for v in (lo..hi).step_by(3) {
                if let Some(i) = at(u, v) { colour_bar(mask, bars, i); }
            }
        }
    }
}

/// A 7 × 7 core (26 cm) excludes thin lines. Cover its antialiased
/// fringe too, including cells between the two diagonal sample grids.
fn colour_bar(mask: &mut [u8], bars: &mut [u64], i: usize) {
    let [w, h] = SURFACE;
    let (x, y) = (i % w, i / w);
    let bit = 1 << (i % 64);
    let word = &mut bars[i / 64];
    if *word & bit != 0 || x < 3 || y < 3 || x + 3 >= w || y + 3 >= h || !broad_ink(mask, i, 64) { return; }
    *word |= bit;
    for row in y.saturating_sub(9)..(y + 10).min(h) {
        for col in x.saturating_sub(9)..(x + 10).min(w) {
            mask[(row * w + col) * 4 + 2] = 0;
        }
    }
}

/// The caller leaves a three-pixel margin on each side.
pub(crate) fn broad_ink(mask: &[u8], i: usize, threshold: u8) -> bool {
    let stride = SURFACE[0] * 3;
    let ink = |j: usize| mask[j * 4 + 3] > threshold;
    [i - stride, i, i + stride].into_iter().all(|p| ink(p - 3) && ink(p) && ink(p + 3))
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
    fn turning_keeps_the_crossing_colour_but_not_on_widely_spaced_hatching() {
        let [w, h] = SURFACE;
        for angle in [-60_f32, -45., -30., 30., 45., 60.] {
            let (s, c) = angle.to_radians().sin_cos();
            let mut scan = vec![0; w * h * 4];
            let at = |x: usize, y: usize| (y * w + x) * 4;
            for y in 0..h {
                for x in 0..w {
                    let (dx, dy) = (x as f32 - 255., y as f32 - 311.);
                    let (u, v) = (dx * c + dy * s, dy * c - dx * s);
                    if v.abs() < 42. && [-52., -26., 0., 26., 52.].iter().any(|p| (u - p).abs() <= 7.) {
                        scan[at(x, y)] = 220;
                    }
                }
            }
            let mask = paint_mask(scan.clone());
            for (p, m) in scan.chunks_exact(4).zip(mask.chunks_exact(4)) {
                assert_eq!(m[3], p[0].saturating_sub(20));
                if p[0] > 0 { assert_eq!(m[2], 0, "bar at {angle} degrees"); }
            }
        }

        let mut island = vec![0; w * h * 4];
        for y in 100..180 {
            for x in [104, 144, 184, 224] {
                for u in x..x + 18 { island[4 * (y * w + u)] = 220; }
            }
        }
        assert!(paint_mask(island).chunks_exact(4).all(|p| p[2] == 255));
    }

    #[test]
    fn zebra_colour_needs_repeated_broad_strokes_and_never_adds_opacity() {
        let [w, h] = SURFACE;
        for across in [false, true] {
            let mut scan = vec![0; w * h * 4];
            let at = |x: usize, y: usize| 4 * if across { x * w + y } else { x + y * w };
            let mut stripe = |x, width, height| {
                for y in 0..height {
                    for u in x..x + width { scan[at(u + y / 8, y)] = 235; }
                }
            };
            for x in [0, 28, 56, 84] { stripe(x, 14, 88); }
            // Only two bars, a thin parking grid and a short pattern.
            for x in [160, 188] { stripe(x, 14, 88); }
            for x in [230, 258, 286] { stripe(x, 5, 88); }
            for x in [340, 368, 396] { stripe(x, 14, 20); }
            for y in 95..152 {
                for x in 43..49 { scan[at(x, y)] = 235; }
            }
            let mask = paint_mask(scan.clone());
            assert!(mask.chunks_exact(4).zip(scan.chunks_exact(4)).all(|(m, s)| m[3] == s[0].saturating_sub(20)));
            for x in [10, 38, 66, 94] { assert_eq!(mask[at(x, 40) + 2], 0); }
            assert_eq!(mask[at(45, 95) + 2], 255);
            for x in [166, 194, 232, 260, 288, 346, 374, 402] { assert_eq!(mask[at(x, 10) + 2], 255); }
        }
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
        let mask = paint_mask(vec![10, 0, 0, 0, 255, 0, 0, 0]);
        assert_eq!(mask, [255, 255, 255, 0, 255, 255, 255, 235]);
        assert!(voxel_color(0.5)[2] > voxel_color(0.5)[0]);
        let c = surface_center(&tile(false, 1));
        assert!((c[0] - (-9.0 + 509.0 * 0.0375 / 2.0)).abs() < 1e-9);
    }
}
