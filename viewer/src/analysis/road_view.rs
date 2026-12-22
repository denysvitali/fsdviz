//! Fast rendering's projected road and sky:
//! a CPU ray/plane walk for the Y-up, roll-free replay cameras into a small
//! RGBA image (rows bottom to top, sRGB) the renderer draws as background.
//! Along one scanline the elevation is constant, so only additions walk
//! across the ground.
use super::pose::PoseSample;
use super::surface::{Layer, Surface};
use super::terrain::{js_round, smoothstep, to_u8, COL, HEIGHT, ROW, SCALE, WIDTH};

/// The scenery images, decoded RGBA: sky panorama 2048 × 1024, asphalt and
/// turf 512 × 512 (the same assets as the full renderer).
pub struct Scenery<'a> {
    pub sky: &'a [u8],
    pub tar: &'a [u8],
    pub lawn: &'a [u8],
}

/// One frame's camera and scene state.
#[derive(Clone, Copy, Debug)]
pub struct View {
    /// Camera world matrix, column-major (`camera.matrixWorld.elements`).
    pub world: [f64; 16],
    pub position: [f64; 3],
    /// `projectionMatrix.elements[5]` (1 / tan(fov/2) / zoom).
    pub focal: f64,
    /// Canvas size; the image is 73 % of it.
    pub width: usize,
    pub height: usize,
    pub pose: Option<PoseSample>,
    pub scenery: bool,
    /// Built-up share (settlement) and per side, left/right (town).
    pub urban: f64,
    pub sides: [f64; 2],
    /// Indoor fade (garage haze).
    pub inside: f64,
    /// Panorama alignment (`daylight.skyAlignment`: rotation, lift).
    pub sky_rotation: f64,
    pub sky_lift: f64,
    /// The road surface is shown (relief layers visible).
    pub active: bool,
}

#[derive(Default)]
pub struct RoadView {
    image: Vec<u8>,
    width: usize,
    height: usize,
}

// Collapsed edge profile: 0..3 road, 4..5 paving, 6+ turf. Beyond the scan
// the border texel repeats, as in the shader.
fn sample(layer: &Layer, x: f64, z: f64) -> f64 {
    let [c, s, dx, dz] = layer.transform;
    let u = (WIDTH as f64 - 1.001).min(0f64.max(COL + SCALE * (x * c + z * s + dx)));
    let v = (HEIGHT as f64 - 1.001).min(0f64.max(ROW + SCALE * (z * c - x * s + dz)));
    if !(u >= 0.0 && v >= 0.0) || layer.profile.is_empty() {
        return 0.0;
    }
    let (i, j) = (u as usize, v as usize);
    let p = i + j * WIDTH;
    let (fx, fy) = (u - i as f64, v - j as f64);
    let d = |k: usize| layer.profile[k] as f64;
    let a = d(p) + fx * (d(p + 1) - d(p));
    let b = d(p + WIDTH) + fx * (d(p + WIDTH + 1) - d(p + WIDTH));
    a + (b - a) * fy
}

fn pair(a: &Layer, b: &Layer, mix: f64, x: f64, z: f64) -> f64 {
    sample(a, x, z) * (1.0 - mix) + sample(b, x, z) * mix
}

/// The blended profile at scene (`x`, `z`) (Fast rendering's layers).
pub fn profile(g: &Surface, x: f64, z: f64) -> f64 {
    let l = &g.layers;
    if g.rear_weight == 0.0 || z <= 6.0 {
        return pair(&l[0], &l[1], g.front, x, z);
    }
    let back = pair(&l[2], &l[3], g.rear_blend, x, z);
    if z >= 12.0 {
        return back;
    }
    let k = (z - 6.0) / 6.0;
    let front = pair(&l[0], &l[1], g.front, x, z);
    front + (back - front) * (k * k * (3.0 - 2.0 * k))
}

/// JavaScript `ToInt32` for the bit masks below.
fn int32(x: f64) -> i32 {
    x as i64 as i32
}

impl RoadView {
    /// Renders and returns the image (RGBA) with its width and height.
    pub fn render(&mut self, maps: &Scenery<'_>, ground: &Surface, view: &View) -> (&[u8], usize, usize) {
        let w = js_round(view.width as f64 * 0.73).max(1.0) as usize;
        let h = js_round(view.height as f64 * 0.73).max(1.0) as usize;
        if (self.width, self.height) != (w, h) {
            self.image = vec![0; w * h * 4];
            (self.width, self.height) = (w, h);
        }
        let dst = &mut self.image;
        let m = &view.world;
        let [px, py, pz] = view.position;
        let (wf, hf) = (w as f64, h as f64);
        let f = hf * view.focal * 0.5;
        let heading = view.pose.map_or(0.0, |p| p.heading);
        let (s, c) = heading.sin_cos();
        let (east, north) = view.pose.map_or((0.0, 0.0), |p| (p.east, p.north));
        let (rotation, lift) = (view.sky_rotation, view.sky_lift);
        let inside = view.inside;
        // Indoors the haze and the backdrop turn garage grey.
        let open = 1.0 - inside;
        let haze = [[173.0, 38.0], [187.0, 39.0], [202.0, 42.0]].map(|[a, b]: [f64; 2]| a + (b - a) * inside);
        let (sky, tar, lawn) = (maps.sky, maps.tar, maps.lawn);
        let tau = 2.0 * std::f64::consts::PI;
        let mut p = 0;
        for j in 0..h {
            let y = j as f64 + 0.5 - hf * 0.5;
            let left = 0.5 - wf * 0.5;
            let rx = left * m[0] + y * m[4] - f * m[8];
            let ry = y * m[5] - f * m[9];
            let rz = left * m[2] + y * m[6] - f * m[10];
            let t = if ry < 0.0 { -py / ry } else { f64::INFINITY };
            // Horizontal range for high orbit and overhead views, so zooming
            // out never turns the ground under the camera into sky.
            let range = if py > 20.0 && ry < 0.0 {
                (px + (rx + (wf - 1.0) * 0.5 * m[0]) * t).hypot(pz + (rz + (wf - 1.0) * 0.5 * m[2]) * t)
            } else {
                t * f
            };
            if range >= 104.0 {
                // Interpolate panorama coordinates over short runs of sky.
                for a in (0..w).step_by(16) {
                    let end = (a + 16).min(w);
                    let n = (end - a) as f64;
                    let (x, z) = (rx + a as f64 * m[0], rz + a as f64 * m[2]);
                    let (u, v) = (rx + end as f64 * m[0], rz + end as f64 * m[2]);
                    let mut tx = (0.5 + rotation + z.atan2(x) / tau) * 2048.0;
                    let next = (0.5 + rotation + v.atan2(u) / tau) * 2048.0;
                    let dx = (next - tx - 2048.0 * ((next - tx) / 2048.0 + 0.5).floor()) / n;
                    let pi = std::f64::consts::PI;
                    let mut ty = 512.0 - (lift + ry.atan2(x.hypot(z)) / pi) * 1024.0;
                    let dy = (512.0 - (lift + ry.atan2(u.hypot(v)) / pi) * 1024.0 - ty) / n;
                    for _ in a..end {
                        let idx = ((int32(tx) & 2047) as usize + int32(ty).clamp(0, 1023) as usize * 2048) * 4;
                        let fade = if view.scenery { smoothstep(1.0 - ty / 1024.0, 0.452, 0.523) * 0.94 } else { 0.0 };
                        for k in 0..3 {
                            dst[p + k] = to_u8(haze[k] + (sky[idx + k] as f64 - haze[k]) * fade * open);
                        }
                        dst[p + 3] = 255;
                        tx += dx;
                        ty += dy;
                        p += 4;
                    }
                }
                continue;
            }
            let (mut x, mut z) = (px + rx * t, pz + rz * t);
            let (dx, dz) = (m[0] * t, m[2] * t);
            let fog0 = smoothstep(range, 20.0, 104.0);
            let fog = fog0 + (smoothstep(range, 5.0, 44.0) * 0.94 - fog0) * inside;
            let grain = 0f64.max(1.0 - t * f / 60.0);
            for _ in 0..w {
                let d = if view.active { profile(ground, x, z) } else { 0.0 };
                let e = east + x * s - z * c;
                let n = north - x * c - z * s;
                let k = (((int32((e * 38.0).floor()) & 511) + ((int32((n * 38.0).floor()) & 511) << 9)) << 2) as usize;
                let curb = (d - 3.25).clamp(0.0, 1.0);
                let turf = (d - 5.0).clamp(0.0, 1.0);
                let noise = (tar[k] as f64 - 96.0) * 0.38 * grain;
                let road = 77.0 + noise - 24.0 * 0f64.max(1.0 - (d - 3.0).abs());
                let grass = 119.0 + (lawn[k + 1] as f64 - 115.0) * 0.47 * grain;
                let stone = 172.0 + noise;
                let mut r = road + (stone - road) * curb + (grass - stone) * turf;
                let mut g = r + 4.0 + 4.0 * turf;
                let mut bl = r + 11.0 - 19.0 * curb - 48.0 * turf;
                let side = ((x + 2.0) / 4.0).clamp(0.0, 1.0);
                let [s0, s1] = view.sides;
                let built = view.urban * (s0 + (s1 - s0) * side * side * (3.0 - 2.0 * side));
                if built > 0.0 {
                    // Sidewalk to profile 8.05 (see surface), then forecourts
                    // and lawn patches chosen by a coarse cell of the turf.
                    let front = ((d - 8.05) * 4.0).clamp(0.0, 1.0);
                    let cell = (((int32((e / 9.0).floor()) & 511) + ((int32((n / 7.0).floor()) & 511) << 9)) << 2) as usize;
                    let patch = if lawn[cell] > 120 { 1.0 } else { 0.0 };
                    let yard = if patch != 0.0 { 84.0 + noise * 0.5 } else { 116.0 + noise };
                    let paved = road + (stone - road) * curb + (yard - stone) * front;
                    r += (paved - r) * built;
                    g += (paved + 4.0 + 16.0 * patch * front - g) * built;
                    bl += (paved + 11.0 - 19.0 * curb - 30.0 * patch * front - bl) * built;
                }
                dst[p] = to_u8(r + (haze[0] - r) * fog);
                dst[p + 1] = to_u8(g * (1.0 - fog) + haze[1] * fog);
                dst[p + 2] = to_u8(bl * (1.0 - fog) + haze[2] * fog);
                dst[p + 3] = 255;
                p += 4;
                x += dx;
                z += dz;
            }
        }
        (&self.image, w, h)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::terrain::COUNT;

    /// `THREE.Object3D.lookAt` for a camera (−z towards the target, y up).
    fn look_at(eye: [f64; 3], target: [f64; 3]) -> [f64; 16] {
        let norm = |v: [f64; 3]| {
            let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            v.map(|c| c / l)
        };
        let cross = |a: [f64; 3], b: [f64; 3]| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
        let z = norm([eye[0] - target[0], eye[1] - target[1], eye[2] - target[2]]);
        let x = norm(cross([0.0, 1.0, 0.0], z));
        let y = cross(z, x);
        [x[0], x[1], x[2], 0.0, y[0], y[1], y[2], 0.0, z[0], z[1], z[2], 0.0, eye[0], eye[1], eye[2], 1.0]
    }

    #[test]
    fn projects_the_front_and_rear_masks_and_restores_plain_ground_without_relief() {
        let tile = vec![96u8; 512 * 512 * 4];
        let sky = vec![96u8; 2048 * 1024 * 4];
        let maps = Scenery { sky: &sky, tar: &tile, lawn: &tile };
        let mut ground = Surface::new(true);
        let asphalt = vec![0u8; COUNT];
        let grass = vec![240u8; COUNT];
        for i in 0..4 {
            ground.update(i, &asphalt, &[], None, Some(if i == 0 || i == 3 { &grass } else { &asphalt }));
        }
        let mut rv = RoadView::default();
        let focal = 1.0 / (22f64.to_radians()).tan();
        let mut center = |ground: &Surface, z: f64, altitude: f64, active: bool| {
            let eye = [0.0, altitude, z + 0.001];
            let view = View {
                world: look_at(eye, [0.0, 0.0, z]),
                position: eye,
                focal,
                width: 100,
                height: 100,
                pose: None,
                scenery: false,
                urban: 0.0,
                sides: [1.0, 1.0],
                inside: 0.0,
                sky_rotation: 0.0,
                sky_lift: 0.0,
                active,
            };
            let (img, w, h) = rv.render(&maps, ground, &view);
            let i = 4 * (w * h / 2);
            img[i + 1] as i32 - img[i + 2] as i32
        };
        ground.blend(0.0, 1.0, 0.0);
        assert!(center(&ground, -8.0, 12.0, true) > 0);
        assert!(center(&ground, 14.0, 12.0, true) > 0);
        ground.blend(1.0, 1.0, 1.0);
        assert!(center(&ground, -8.0, 12.0, true) < 0);
        assert!(center(&ground, 14.0, 12.0, true) > 0);
        ground.blend(0.0, 0.0, 1.0);
        assert!(center(&ground, 14.0, 12.0, true) < 0);
        assert!(center(&ground, 0.0, 125.0, true) > 0);
        assert!(center(&ground, -8.0, 12.0, false) < 0);
    }
}
