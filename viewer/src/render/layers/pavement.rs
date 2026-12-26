//! Lanes the car has seen, as a tile of distances to their outline for the
//! map (aerial.wgsl `observed_edge`, street_paint.wgsl). Both lane estimates
//! and live scans carry coverage. A replay lays its whole road (laid/course.rs).
use super::env_gpu::Kit;
use super::laid::{course::{self, Course}, Laid};
use super::live_lanes::Fit;
use super::street_map::seen::{stations, Outline};
use crate::analysis::lane_fit::{moved, turned};
use crate::analysis::lane_history::Fitted;
use crate::analysis::pose::{relative, PoseSample, Relative};
use crate::analysis::surface::Surface;
use crate::analysis::terrain::{COL, COUNT, HEIGHT, ROW, SCALE, WIDTH};
use std::rc::Rc;

pub struct Paved {
    /// Front slot and its version. The two scan slots count independently.
    adopted: Option<(usize, u32, Option<f64>)>,
    outline: Outline,
    pub pixels: Rc<Vec<u8>>,
    texture: wgpu::Texture,
    pub view: wgpu::TextureView,
    pub laid: Option<Road>,
}

/// A recording's road, made when the first one is laid.
pub struct Road {
    pub course: Rc<Course>,
    texture: wgpu::Texture,
    pub view: wgpu::TextureView,
}

impl Paved {
    pub fn new(kit: &Kit) -> Self {
        let texture = kit.field_texture(WIDTH as u32, HEIGHT as u32, wgpu::TextureFormat::Rgba8Unorm, None);
        Self {
            adopted: None,
            outline: Outline::default(),
            pixels: Rc::new(vec![0; 4 * COUNT]),
            view: texture.create_view(&Default::default()),
            texture,
            laid: None,
        }
    }

    /// Follows a recording's laid road, a band and then while `more`. Returns the
    /// scene's place on it and whether more work is left.
    pub fn lay(&mut self, kit: &Kit, laid: &Laid, pose: &PoseSample, more: impl Fn() -> bool) -> Option<([f32; 4], bool)> {
        let road = self.laid.get_or_insert_with(|| {
            let course = Rc::new(Course::default());
            let texture = kit.field_texture(course::SIZE as u32, course::SIZE as u32, wgpu::TextureFormat::Rgba8Unorm, None);
            Road { course, view: texture.create_view(&Default::default()), texture }
        });
        let course = Rc::make_mut(&mut road.course);
        let mut left = course.follow(laid, pose)?;
        while left && more() { left = course.follow(laid, pose)?; }
        for [x, y, width, height] in course.dirty.drain(..) {
            let mut dst = road.texture.as_image_copy();
            dst.origin = wgpu::Origin3d { x: x as u32, y: y as u32, z: 0 };
            let row = 4 * course::SIZE;
            kit.queue.write_texture(
                dst, &course.texels[y * row + 4 * x..],
                wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row as u32), rows_per_image: None },
                wgpu::Extent3d { width: width as u32, height: height as u32, depth_or_array_layers: 1 },
            );
        }
        Some((Course::placement(pose), left))
    }

    /// Use the same registered scan as the foreground paint. The outline
    /// stays in scan coordinates between uploads, even as the car turns.
    pub fn adopt(&mut self, kit: &Kit, surface: &Surface, path: impl FnOnce() -> Vec<[f32; 2]>, paint: Option<(&Fit, &PoseSample)>, profile: bool) -> [f32; 4] {
        let slot = usize::from(surface.front > 0.5);
        let layer = &surface.layers[slot];
        let placement = layer.transform.map(|v| v as f32);
        let key = (slot, layer.version, paint.map(|(fit, _)| fit.origin.time));
        if self.adopted != Some(key) {
            self.adopted = Some(key);
            let path = path();
            let pixels = Rc::make_mut(&mut self.pixels).as_mut_slice();
            // Car scans already carry coverage in red. A recording
            // replayed at the live edge has the height profile in green.
            let coverage = layer.data.chunks_exact(4).map(|c| if profile { u8::from(c[1] < 4 * 17) * 255 } else { c[0] });
            self.outline.trace(coverage, &placed(placement, &path), pixels, 0);
            pixels.chunks_exact_mut(4).for_each(|p| { (p[1], p[2], p[3]) = (p[0], 0, 0); });
            if let Some((fit, pose)) = paint {
                let to_fit = relative(Some(pose), Some(&fit.origin));
                protect(pixels, &path, &fit.curves, &to_fit, placement);
            }
            kit.write_mask(&self.texture, &self.pixels);
        }
        placement
    }
}

/// Scene points in the tile's own metres.
fn placed([c, s, dx, dz]: [f32; 4], path: &[[f32; 2]]) -> Vec<[f32; 2]> {
    path.iter().map(|&[x, z]| [x * c + z * s + dx, z * c - x * s + dz]).collect()
}

/// Reserve asphalt between visible longitudinal stripes bracketing the
/// current path. A lane estimate alone or a stripe crossing the road cannot
/// widen it. Blue has the same signed-distance scale as a laid road.
fn protect(pixels: &mut [u8], path: &[[f32; 2]], fit: &Fitted, to_fit: &Relative, [c, s, dx, dz]: [f32; 4]) {
    for ([x, z], [nx, nz]) in stations(path) {
        if !(-50. ..=10.).contains(&z) || x.abs() > 25. { continue; }
        let dir = turned(to_fit, [f64::from(nz), -f64::from(nx)]);
        // nearest returns the shift to the left of the search point.
        let edge = |side: f32| {
            let p = moved(to_fit, [f64::from(x + side * nx), f64::from(z + side * nz)]);
            fit.nearest(p, dir, 1.35).map(|d| side - d as f32)
        };
        let (Some(left), Some(right)) = (edge(-2.4), edge(2.4)) else { continue };
        let mid = (left + right) * 0.5;
        let half = (right - left) * 0.5;
        if mid.abs() > 0.9 || !(1.35..=3.1).contains(&half) { continue; }

        // One disc per metre. Leave room for the line and the short
        // transition between fits. Never touch the underlying scan.
        let (x, z) = (x + mid * nx, z + mid * nz);
        let scale = SCALE as f32;
        let u = (x * c + z * s + dx) * scale + COL as f32;
        let v = (z * c - x * s + dz) * scale + ROW as f32;
        let radius = (half + 0.6) * scale;
        let reach = radius + 2.2 * scale;
        for j in (v - reach) as usize..((v + reach).ceil() as usize).min(HEIGHT) {
            for i in (u - reach) as usize..((u + reach).ceil() as usize).min(WIDTH) {
                let d = (i as f32 - u).powi(2) + (j as f32 - v).powi(2);
                if d >= reach * reach { continue; }
                let past = (d.sqrt() - radius) / scale;
                let blue = &mut pixels[4 * (j * WIDTH + i) + 2];
                *blue = (*blue).max(((4. - past) * (255. / 5.8) + 0.5) as u8);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::lane_fit::{Curve, Look, Node};
    use crate::analysis::markings::Style;

    fn stripe(x: f64, frame: &Relative) -> Curve {
        let style = Style { dash: 0., gap: 0., width: 0.12 };
        (0..=40).map(|i| Node {
            p: moved(frame, [x, -f64::from(i)]),
            dir: turned(frame, [0., -1.]),
            alpha: 1.,
            look: Look { style, yellow: false },
        }).collect()
    }

    #[test]
    fn live_pavement_keeps_both_stripes_in_a_different_scan_frame() {
        let to_fit = Relative { c: 0., s: 1., dx: 7., dz: 4. };
        let fit = Fitted::new(vec![stripe(-1.8, &to_fit), stripe(2.9, &to_fit)]);
        let mut pixels = vec![0; 4 * COUNT];
        protect(&mut pixels, &[[0., 0.], [0., -35.]], &fit, &to_fit, [0., -1., 1., -3.]);
        // The section 25 m ahead is at (26, x - 3) in the scan.
        let past = |x: f64| {
            let texel = (ROW + (x - 3.) * SCALE).round() as usize * WIDTH + (COL + 26. * SCALE) as usize;
            4. - f64::from(pixels[texel * 4 + 2]) * (5.8 / 255.)
        };
        for x in [-1.8, 0., 2.9] { assert!(past(x) < -0.3); }
        for x in [-3., 4.] { assert!(past(x) > 0.2); }
        assert!(pixels.chunks_exact(4).all(|p| p[0] == 0 && p[1] == 0 && p[3] == 0));
    }

    #[test]
    fn a_single_line_or_a_crossing_cannot_pave_a_side_street() {
        let frame = Relative::default();
        let across = Relative { s: 1., c: 0., dx: 15., dz: -12. };
        for other in [stripe(1.5, &frame), stripe(-2., &across)] {
            let fit = Fitted::new(vec![stripe(2., &frame), other]);
            let mut pixels = vec![0; 4 * COUNT];
            protect(&mut pixels, &[[0., 0.], [0., -35.]], &fit, &frame, [1., 0., 0., 0.]);
            assert!(pixels.iter().all(|&p| p == 0));
        }
    }
}
