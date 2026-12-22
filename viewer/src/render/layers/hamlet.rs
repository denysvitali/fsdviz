//! Farmhouses over the countryside (hamlet.ts's renderer half; placement
//! in analysis/hamlet.rs), drawn by valley.rs in its shader module.
//!
//! Pure (tested natively): the farmhouse mesh, the instance data and the
//! baked ground shadows. Far buildings stand outside the sun's shadow
//! camera, so their shadows are rasterised into a 512² mask over the
//! valley tile (±512 m at 2 m per texel) whenever the tile moves or the
//! light changes. The TypeScript viewer drew it on a canvas; here a small
//! CPU rasteriser fills the same strokes and footprints.
use crate::analysis::hamlet::House;

/// Mask edge in texels; one texel is 2 m (hamlet.ts `setTransform(0.5, …)`).
pub const MASK: usize = 512;
const BACKGROUND: u8 = 255;
const STROKE: u8 = 0x66;
const FOOTPRINT: u8 = 0x33;

type P = [f32; 3];

/// hamlet.ts `face`: two triangles (a, c, b), (c, d, b) with a texel rect.
#[allow(clippy::too_many_arguments)] // the TypeScript signature
fn face(xyz: &mut Vec<P>, tex: &mut Vec<[f32; 2]>, a: P, b: P, c: P, d: P, u: f32, v: f32, w: f32, h: f32) {
    xyz.extend_from_slice(&[a, c, b, c, d, b]);
    tex.extend_from_slice(&[[u, v], [u, v + h], [u + w, v], [u, v + h], [u + w, v + h], [u + w, v]]);
}

/// hamlet.ts `farmhouse`: interleaved position, normal and atlas uv
/// (8 floats per vertex, uv in texels / 1024), flat-shaded triangles.
pub fn farmhouse() -> Vec<f32> {
    let (mut xyz, mut tex): (Vec<P>, Vec<[f32; 2]>) = (vec![], vec![]);
    for s in [-1.0f32, 1.0] {
        let (a, b) = (0.5 * s, 0.56 * s);
        face(&mut xyz, &mut tex, [-a, 0.64, a], [a, 0.64, a], [-a, -0.15, a], [a, -0.15, a], 5., 82., 429., 165.);
        face(&mut xyz, &mut tex, [a, 0.64, a], [a, 0.64, -a], [a, -0.15, a], [a, -0.15, -a], 450., 82., 307., 165.);
        xyz.extend_from_slice(&[[a, 0.64, a], [a, 0.64, -a], [a, 1.0, 0.0]]);
        tex.extend_from_slice(&[[450., 82.], [757., 82.], [604., 6.]]);
        face(&mut xyz, &mut tex, [-b, 1., 0.], [b, 1., 0.], [-b, 0.6, b], [b, 0.6, b], 776., 6., 239., 210.);
        face(&mut xyz, &mut tex, [-b, 0.6, b], [b, 0.6, b], [-b, 0.57, b], [b, 0.57, b], 887., 230., 10., 12.);
        let (cx, cz, dx, dz) = (0.24, 0.14, a * 0.065, a * 0.083);
        face(&mut xyz, &mut tex, [cx - dx, 1.05, cz + dz], [cx + dx, 1.05, cz + dz], [cx - dx, 0.77, cz + dz], [cx + dx, 0.77, cz + dz], 814., 232., 18., 15.);
        face(&mut xyz, &mut tex, [cx + dx, 1.05, cz + dz], [cx + dx, 1.05, cz - dz], [cx + dx, 0.77, cz + dz], [cx + dx, 0.77, cz - dz], 812., 230., 18., 15.);
    }
    let mut out = Vec::with_capacity(xyz.len() * 8);
    for (t, uv) in xyz.chunks(3).zip(tex.chunks(3)) {
        let (a, b, c) = (glam::Vec3::from(t[0]), glam::Vec3::from(t[1]), glam::Vec3::from(t[2]));
        // three.js computeVertexNormals on a non-indexed geometry: (c − b) × (a − b).
        let n = (c - b).cross(a - b).normalize_or_zero();
        for (p, uv) in t.iter().zip(uv) {
            out.extend_from_slice(p);
            out.extend_from_slice(&n.to_array());
            out.extend_from_slice(&[uv[0] / 1024.0, uv[1] / 1024.0]);
        }
    }
    out
}

/// One farmhouse instance: (x, y, z, rotation), (width, height, depth, row).
pub fn instance(h: &House) -> [f32; 8] {
    [h.x as f32, h.y as f32, h.z as f32, h.rotation as f32, h.scale[0] as f32, h.scale[1] as f32, h.scale[2] as f32, f32::from(h.style)]
}

/// Fills a convex quad (texel coordinates, any winding) with `value`,
/// sampling texel centres; clipped to the mask.
fn fill_quad(mask: &mut [u8], q: [[f64; 2]; 4], value: u8) {
    let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for p in q {
        x0 = x0.min(p[0]);
        y0 = y0.min(p[1]);
        x1 = x1.max(p[0]);
        y1 = y1.max(p[1]);
    }
    let last = (MASK - 1) as f64;
    let (x0, x1) = ((x0 - 0.5).ceil().max(0.0), (x1 - 0.5).floor().min(last));
    let (y0, y1) = ((y0 - 0.5).ceil().max(0.0), (y1 - 0.5).floor().min(last));
    if x0 > x1 || y0 > y1 {
        return;
    }
    // Orientation of the quad, so "inside" is the same side of every edge.
    let area: f64 = (0..4).map(|i| q[i][0] * q[(i + 1) % 4][1] - q[(i + 1) % 4][0] * q[i][1]).sum();
    let sign = if area < 0.0 { -1.0 } else { 1.0 };
    for y in y0 as usize..=y1 as usize {
        let py = y as f64 + 0.5;
        for x in x0 as usize..=x1 as usize {
            let px = x as f64 + 0.5;
            let inside = (0..4).all(|i| {
                let (a, b) = (q[i], q[(i + 1) % 4]);
                sign * ((b[0] - a[0]) * (py - a[1]) - (b[1] - a[1]) * (px - a[0])) >= 0.0
            });
            if inside {
                mask[y * MASK + x] = value;
            }
        }
    }
}

/// Valley-local metres (x east, z south, centre at 0) to mask texels.
fn texel(x: f64, z: f64) -> [f64; 2] {
    [x * 0.5 + 256.0, z * 0.5 + 256.0]
}

/// hamlet.ts `populate`'s canvas: per house a square-capped stroke away
/// from the sun (`angle`, `slope`: env_light::Sun) and the footprint on top.
/// `mask` is [`MASK`]² bytes, 255 = lit.
pub fn bake_shadows(houses: &[House], angle: f64, slope: f64, mask: &mut [u8]) {
    mask[..MASK * MASK].fill(BACKGROUND);
    for h in houses {
        let (end, width) = h.shadow(angle, slope);
        let (dx, dz) = (end[0] - h.x, end[1] - h.z);
        let length = dx.hypot(dz);
        let (ux, uz) = if length > 0.0 { (dx / length, dz / length) } else { (1.0, 0.0) };
        let (hw, nx, nz) = (width / 2.0, -uz, ux);
        // Square caps extend half the width past both ends.
        let (sx, sz) = (h.x - ux * hw, h.z - uz * hw);
        let (ex, ez) = (end[0] + ux * hw, end[1] + uz * hw);
        fill_quad(
            mask,
            [texel(sx + nx * hw, sz + nz * hw), texel(ex + nx * hw, ez + nz * hw), texel(ex - nx * hw, ez - nz * hw), texel(sx - nx * hw, sz - nz * hw)],
            STROKE,
        );
        // ctx.rotate(−rotation): local (u, v) → (u cos r + v sin r, −u sin r + v cos r).
        let (s, c) = h.rotation.sin_cos();
        let corner = |u: f64, v: f64| texel(h.x + u * c + v * s, h.z - u * s + v * c);
        let half = h.scale[0] * 0.55;
        fill_quad(mask, [corner(-half, -5.0), corner(half, -5.0), corner(half, 5.0), corner(-half, 5.0)], FOOTPRINT);
    }
}

#[cfg(target_arch = "wasm32")]
pub use gpu::elevations;

#[cfg(target_arch = "wasm32")]
mod gpu {
    use crate::analysis::meadow::random;
    use crate::render::layers::env_gpu::{canvas, fill, Kit};

    /// hamlet.ts `elevations`: four rows, each a long elevation, gable end
    /// and roof, baked so shutters and frames filter into the distance.
    /// 1024², sRGB with mips.
    pub fn elevations(kit: &Kit) -> wgpu::TextureView {
        let Some((tile, ctx)) = canvas(1024, 1024) else { return kit.solid([200, 190, 170, 255]) };
        let f = |c: &str, x: f64, y: f64, w: f64, h: f64| fill(&ctx, c, x, y, w, h);
        let rows = [
            ("#e5d7bf", "#365458", "#72443a"),
            ("#ab866d", "#473430", "#524848"),
            ("#ded8ca", "#71423c", "#505257"),
            ("#ead3ac", "#403b3a", "#984f39"),
        ];
        for (i, (wall, shutters, roof)) in rows.into_iter().enumerate() {
            let eave = if i == 1 { 144 } else { 80 };
            f(wall, 0., 0., 768., 256.);
            f("#574338", 0., 0., 768., f64::from(eave));
            for y in (3..eave).step_by(6) {
                f("#362a27", 0., f64::from(y), 768., 1.);
            }
            f("#3a312954", 0., 80., 768., 12.);
            f("#28283180", 0., 209., 768., 47.);
            let window = |x: i32, y: i32, door: bool| {
                let (xf, yf) = (f64::from(x), f64::from(y));
                let h = if door { 52. } else { 29. };
                for d in [-25., 15.] {
                    f(shutters, xf + d, yf, 10., h);
                }
                f("#3a302b", xf - 15., yf - 3., 31., h + 7.);
                f("#e2d6c1", xf - 13., yf, 27., h);
                f(if random(x, y, i as i32) < 0.115 { "#ffc270" } else { "#263345" }, xf - 11., yf + 1., 23., h - 3.);
                f("#b4ada0", xf - 1., yf, 2., h);
                f("#ccc4b4", xf - 12., yf + 10., 24., 2.);
                f("#463a3659", xf - 14., yf, 28., 7.);
                f("#eee4d3", xf - 17., yf + h + 1., 35., 3.);
            };
            for k in 0..6 {
                let x = 45 + k * 71;
                window(x, 102, false);
                window(x, 162, k == 2);
            }
            window(604, 43, false);
            for x in [514, 604, 694] {
                window(x, 103, false);
                window(x, 162, x == 604);
            }
            if i != 2 {
                for left in [20, 465] {
                    let span = if left == 20 { 402 } else { 278 };
                    let (l, s) = (f64::from(left), f64::from(span));
                    f("#3a2927a0", l, 145., s, 9.);
                    f("#49332b", l, 118., s, 4.);
                    for x in (left..left + span).step_by(7) {
                        f("#5c4237", f64::from(x), 120., 5., 21.);
                    }
                    f("#412f28", l - 2., 139., s + 4., 6.);
                }
            }
            if i == 1 {
                // A longer timber shed with sliding doors and clerestory windows.
                f("#755343", 0., 0., 768., 218.);
                for x in (4..768).step_by(7) {
                    f("#452c2799", f64::from(x), 0., 2., 218.);
                }
                for x in [26., 228., 510.] {
                    f("#32282a", x, 115., 181., 102.);
                    f("#67453a", x + 7., 121., 166., 94.);
                    f("#392d2c", x + 88., 122., 4., 94.);
                    f("#172532", x + 8., 91., 164., 15.);
                    for k in 0..6 {
                        f("#94837a", x + 6. + f64::from(k) * 28., 90., 2., 17.);
                    }
                }
            }
            f(roof, 768., 0., 256., 256.);
            for y in (1..256).step_by(9) {
                f("#261e2257", 768., f64::from(y), 256., 2.);
            }
            for x in (773..1024).step_by(11) {
                f("#edcca929", f64::from(x), 0., 2., 256.);
            }
            f("#c7c0b5", 800., 224., 54., 32.);
            f("#302e2d", 864., 224., 58., 32.);
            ctx.translate(0., 256.).ok();
        }
        kit.canvas_texture(&tile, true, true).create_view(&Default::default())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn farmhouse_matches_the_typescript_mesh() {
        let v = farmhouse();
        // Per side: 6 faces of 6 vertices and the gable triangle.
        assert_eq!(v.len(), 2 * (6 * 6 + 3) * 8);
        for p in v.chunks(8) {
            let n = glam::Vec3::new(p[3], p[4], p[5]);
            assert!((n.length() - 1.0).abs() < 1e-5);
            assert!((0.0..=1.0).contains(&p[6]) && (0.0..=0.25).contains(&p[7]));
        }
    }

    #[test]
    fn bakes_strokes_away_from_the_sun_under_each_footprint() {
        let house = House { x: 100.0, y: 2.0, z: -40.0, rotation: 0.3, style: 1, scale: [12.0, 7.0, 8.0] };
        let mut mask = vec![0u8; MASK * MASK];
        // Sun along +x: the shadow runs toward −x.
        bake_shadows(&[house], 0.0, 0.25, &mut mask);
        let at = |x: f64, z: f64| {
            let t = texel(x, z);
            mask[t[1] as usize * MASK + t[0] as usize]
        };
        assert_eq!(at(100.0, -40.0), FOOTPRINT);
        assert_eq!(at(100.0 - 15.0, -40.0), STROKE);
        assert_eq!(at(100.0 + 15.0, -40.0), BACKGROUND);
        assert_eq!(at(-300.0, 300.0), BACKGROUND);
        // Houses past the edge are clipped, not wrapped.
        let far = House { x: 600.0, ..house };
        bake_shadows(&[far], 0.0, 0.25, &mut mask);
        assert!(mask.iter().filter(|&&m| m != BACKGROUND).count() < 400);
    }
}
