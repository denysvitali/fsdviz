//! Lanes the car has seen, as a tile of distances to their outline for the
//! map (aerial.wgsl `observed_edge`, street_paint.wgsl). Both lane estimates
//! and live scans carry coverage. A replay lays its whole road (laid/course.rs).
use super::env_gpu::Kit;
use super::laid::{course::{self, Course}, Laid};
use super::live_lanes::Fit;
use super::street_map::seen::{stations, Outline};
use crate::analysis::geometry::smoothstep;
use crate::analysis::lane_fit::{moved, turned};
use crate::analysis::lane_history::Fitted;
use crate::analysis::pose::{relative, PoseSample, Relative};
use crate::analysis::surface::Surface;
use crate::analysis::terrain::{COL, COUNT, HEIGHT, ROW, SCALE, WIDTH};
use glam::Vec2;
use std::rc::Rc;

pub struct Paved {
    /// Front slot and its version. The two scan slots count independently.
    adopted: Option<(usize, u32, Option<f64>, bool)>,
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
            crate::render::gpu::write_texture(&kit.queue,
                dst, &course.texels[y * row + 4 * x..],
                wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row as u32), rows_per_image: None },
                wgpu::Extent3d { width: width as u32, height: height as u32, depth_or_array_layers: 1 },
            );
        }
        Some((Course::placement(pose), left))
    }

    /// Use the same registered scan as the foreground paint. The outline
    /// stays in scan coordinates between uploads, even as the car turns.
    pub fn adopt(&mut self, kit: &Kit, surface: &Surface, path: impl FnOnce() -> Vec<[f32; 2]>, paint: Option<(&Fit, &PoseSample, bool)>, profile: bool) -> [f32; 4] {
        let slot = usize::from(surface.front > 0.5);
        let layer = &surface.layers[slot];
        let placement = layer.transform.map(|v| v as f32);
        let key = (slot, layer.version, paint.map(|(fit, ..)| fit.origin.time), paint.is_some_and(|(_, _, single)| single));
        if self.adopted != Some(key) {
            self.adopted = Some(key);
            let path = path();
            let pixels = Rc::make_mut(&mut self.pixels).as_mut_slice();
            // Car scans already carry coverage in red. A recording
            // replayed at the live edge has the height profile in green.
            let coverage = layer.data.chunks_exact(4).map(|c| if profile { u8::from(c[1] < 4 * 17) * 255 } else { c[0] });
            self.outline.trace(coverage, &placed(placement, &path), pixels, 0);
            pixels.chunks_exact_mut(4).for_each(|p| { (p[1], p[2], p[3]) = (p[0], 0, 0); });
            if let Some((fit, pose, single)) = paint {
                let to_fit = relative(Some(pose), Some(&fit.origin));
                protect(pixels, &path, &fit.curves, &to_fit, placement, single);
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

/// Metres from the outline of the lanes seen to scene (x, z), up to 4, as
/// aerial.wgsl `observed_edge`. None off the tile.
pub fn past_outline(pixels: &[u8], [c, s, dx, dz]: [f32; 4], [x, z]: [f32; 2]) -> Option<f32> {
    if c == 0. && s == 0. { return None; }
    let (u, v) = (COL as f32 + SCALE as f32 * (x * c + z * s + dx), ROW as f32 + SCALE as f32 * (z * c - x * s + dz));
    if !(0. ..WIDTH as f32 - 1.).contains(&u) || !(0. ..HEIGHT as f32 - 1.).contains(&v) { return None; }
    let at = |i: usize, j: usize| f32::from(pixels[4 * (j * WIDTH + i)]);
    let (i, j) = (u as usize, v as usize);
    let row = |j| at(i, j) * (1. - u.fract()) + at(i + 1, j) * u.fract();
    Some(4. - (8. / 255.) * (row(j) * (1. - v.fract()) + row(j + 1) * v.fract()))
}

/// Centre and half-width between two visible stripes at a station.
#[derive(Clone, Copy)]
struct Pair {
    centre: Vec2,
    half: f32,
}

impl Pair {
    fn follows(&self, next: &Pair) -> bool {
        self.centre.distance_squared(next.centre) < 4. && (self.half - next.half).abs() < 0.45
    }
}

fn protect(pixels: &mut [u8], path: &[[f32; 2]], fit: &Fitted, to_fit: &Relative, [c, s, dx, dz]: [f32; 4], single: bool) {
    let pair = |at: Vec2, normal: Vec2| {
        let dir = turned(to_fit, [f64::from(normal.y), -f64::from(normal.x)]);
        // nearest returns the shift to the left of the search point.
        let edge = |side: f32| {
            let p = moved(to_fit, (at + side * normal).to_array().map(f64::from));
            fit.nearest(p, dir, 1.35).map(|d| side - d as f32)
        };
        let (left, right) = (edge(-2.4)?, edge(2.4)?);
        let mid = (left + right) * 0.5;
        let half = (right - left) * 0.5;
        (mid.abs() <= 0.9 && (1.35..=3.1).contains(&half)).then_some(Pair { centre: at + mid * normal, half })
    };
    let mut pairs: Vec<_> = stations(path).filter_map(|([x, z], n)| {
        if !(-70. ..=10.).contains(&z) || x.abs() > 25. { return None; }
        pair(Vec2::new(x, z), n.into())
    }).collect();
    // APE can trace stripes beyond the end of its lane estimate. Use
    // the last few metres only to aim the search. Stop at either gap.
    if let Some(&[x, z]) = path.last().filter(|p| p[1] < -12.) {
        let tip = Vec2::new(x, z);
        if pairs.last().is_some_and(|p| p.centre.distance_squared(tip) < 4.) {
            for _ in 0..36 {
                let [.., a, b, c, d] = pairs.as_slice() else { break };
                if !a.follows(b) || !b.follows(c) || !c.follows(d) || d.centre.y < -70. { break; }
                let forward = (d.centre - a.centre).normalize_or_zero();
                let Some(next) = pair(d.centre + forward, forward.perp()) else { break };
                if !d.follows(&next) { break; }
                pairs.push(next);
            }
        }
    }
    // In the scan's frame, join the samples with continuous strips.
    // Multiple lanes and short fragments can reserve pavement under the
    // paint but cannot displace the outer road edge.
    for p in &mut pairs {
        let Vec2 { x, y } = p.centre;
        p.centre = Vec2::new(x * c + y * s + dx, y * c - x * s + dz);
    }
    for run in pairs.chunk_by(Pair::follows) {
        let replace = single && run.len() >= 9;
        // The far map can be several metres to one side. Hand back
        // gradually, before the last observed station, to avoid a step.
        let taper = (0.35 * run.len() as f32).clamp(8., 25.);
        let confidence = |i: usize| if replace {
            smoothstep(i as f32, 0., 6.) * smoothstep((run.len() - 1 - i) as f32, 0., taper)
        } else { 0. };
        for (i, w) in run.windows(2).enumerate() {
            let beside = [i.checked_sub(1).map(|i| run[i]), run.get(i + 2).copied()];
            strip(pixels, [w[0], w[1]], beside, [confidence(i), confidence(i + 1)]);
        }
    }
}

const SHOULDER: f32 = 0.6;

/// Does a VisionLanes edge in the pose plane land on a sustained
/// stripe in the registered BEVPoints pair? Allow one raster cell
/// for quantisation and the difference between the two observations.
pub(super) fn stripe_at(pixels: &[u8], [c, s, dx, dz]: [f32; 4], pose: &PoseSample, [e, n]: [f64; 2]) -> bool {
    let (sin, cos) = pose.heading.sin_cos();
    let (e, n) = (e - pose.east, n - pose.north);
    let (x, z) = ((e * sin - n * cos) as f32, (-e * cos - n * sin) as f32);
    let i = (COL + SCALE * f64::from(x * c + z * s + dx)).round();
    let j = (ROW + SCALE * f64::from(z * c - x * s + dz)).round();
    if !(0. ..WIDTH as f64).contains(&i) || !(0. ..HEIGHT as f64).contains(&j) { return false; }
    let k = 4 * (j as usize * WIDTH + i as usize);
    let inside = f32::from(pixels[k + 2]) * (5.8 / 255.) - 4.;
    pixels[k + 3] >= 230 && (inside - SHOULDER).abs() <= 1. / SCALE as f32
}

/// The x at height `y` with (x, y) · `along` of at least `least`, from and to.
fn beyond(along: Vec2, least: f32, y: f32) -> [f32; 2] {
    let x = (least - y * along.y) / along.x;
    if along.x > 1e-6 { [x, f32::INFINITY] }
    else if along.x < -1e-6 { [f32::NEG_INFINITY, x] }
    else if y * along.y >= least { [f32::NEG_INFINITY, f32::INFINITY] }
    else { [f32::INFINITY, f32::NEG_INFINITY] }
}

/// Blue stores signed distance, compressed beyond 2 m. Alpha tells
/// the shader where both edges can replace the mapped ones. The pairs before
/// and after go on with the same road: what lies past this end is nearer to
/// theirs, and the wedge outside a bend goes to the later strip. A strip is a
/// metre long and reaches 11 m to either side.
fn strip(pixels: &mut [u8], [a, b]: [Pair; 2], [before, after]: [Option<Pair>; 2], [start, end]: [f32; 2]) {
    let scale = SCALE as f32;
    let origin = Vec2::new(COL as f32, ROW as f32);
    let p = origin + a.centre * scale;
    let q = origin + b.centre * scale;
    let along = q - p;
    let inv = 1. / along.length_squared().max(1e-6);
    let margin = SHOULDER;
    // Include the old sidewalk too, or it reappears beyond the moved one.
    let outer = if start.max(end) > 0. { 8. } else { 3.8 };
    let reach = Vec2::splat((a.half.max(b.half) + margin + outer) * scale);
    let lo = p.min(q) - reach;
    let hi = p.max(q) + reach;
    let came = before.map(|c| a.centre - c.centre);
    for j in lo.y as usize..(hi.y.ceil() as usize).min(HEIGHT) {
        let y = j as f32 - p.y;
        let [mut from, mut to] = [lo.x, hi.x.ceil()];
        if let Some(came) = came {
            let ([l, r], [m, s]) = (beyond(along, 0., y), beyond(came, 0., y));
            (from, to) = (from.max(p.x + l.min(m) - 1.), to.min(p.x + r.max(s) + 2.));
        }
        if after.is_some() {
            let [l, r] = beyond(-along, -along.length_squared(), y);
            (from, to) = (from.max(p.x + l - 1.), to.min(p.x + r + 2.));
        }
        for i in from as usize..(to as usize).min(WIDTH) {
            let offset = Vec2::new(i as f32, j as f32) - p;
            let t = (offset.dot(along) * inv).clamp(0., 1.);
            let past = (offset - t * along).length() / scale - (a.half + t * (b.half - a.half) + margin);
            if past >= outer { continue; }
            // Preserve the gradient across the old footway as well.
            // The street probe in map_edge needs it for its direction.
            let packed = past.min(2.) + (past - 2.).max(0.) / 3.;
            let blue = ((4. - packed) * (255. / 5.8) + 0.5) as u8;
            let k = 4 * (j * WIDTH + i);
            if blue >= pixels[k + 2] {
                let weight = (start + t * (end - start)) * (1. - smoothstep(past, 5.5, 8.));
                let alpha = (255. * weight + 0.5) as u8;
                if blue > pixels[k + 2] || alpha > pixels[k + 3] {
                    pixels[k + 2] = blue;
                    pixels[k + 3] = alpha;
                }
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
        (0..=75).map(|i| Node {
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
        protect(&mut pixels, &[[0., 0.], [0., -35.]], &fit, &to_fit, [0., -1., 1., -3.], true);
        let pose = crate::analysis::pose::test_pose(0., 10., 20., 0., false);
        let matches = |x: f64| stripe_at(&pixels, [0., -1., 1., -3.], &pose, [35., 20. - x]);
        assert!(matches(-1.8) && matches(2.9));
        assert!(!matches(0.) && !matches(4.) && !matches(-200.));
        // The section 25 m ahead is at (26, x - 3) in the scan.
        let past = |x: f64| {
            let texel = (ROW + (x - 3.) * SCALE).round() as usize * WIDTH + (COL + 26. * SCALE) as usize;
            4. - f64::from(pixels[texel * 4 + 2]) * (5.8 / 255.)
        };
        for x in [-1.8, 0., 2.9] { assert!(past(x) < -0.3); }
        for x in [-3., 4.] { assert!(past(x) > 0.2); }
        assert!(pixels.chunks_exact(4).all(|p| p[0] == 0 && p[1] == 0));
    }

    #[test]
    fn a_kerb_goes_on_as_measured_where_no_map_has_the_road() {
        use super::super::barriers::onward::Carry;
        use crate::analysis::barriers::outline::Lip;
        // The outline of the lanes lies 5 m to either side, the kerb on the
        // right 4 m. Measured up to 20 m ahead.
        let coverage = (0..COUNT).map(|i| if (((i % WIDTH) as f64 - COL) / SCALE).abs() < 5. { 240 } else { 0 });
        let mut pixels = vec![0; 4 * COUNT];
        Outline::default().trace(coverage, &[], &mut pixels, 0);
        let past = |p: Vec2| past_outline(&pixels, [1., 0., 0., 0.], p.to_array());
        assert!((past(Vec2::new(5., -30.)).unwrap()).abs() < 0.3);
        assert!(past(Vec2::new(0., -500.)).is_none() && past_outline(&pixels, [0.; 4], [0.; 2]).is_none());
        let kerb: Vec<_> = (-20..=40).map(|i| Lip { at: Vec2::new(4., -0.5 * i as f32), height: 0.14, kerb: 1., sure: 1., ..Default::default() }).collect();
        let Carry([[left, right], _]) = Carry::new(&[kerb], Vec2::NEG_Y, &past);
        assert!(left == 0. && (-1.3..-0.6).contains(&right), "{left} {right}");
        // Moved by that, the outline meets the kerb where the returns end.
        assert!((past(Vec2::new(4., -25.)).unwrap() - right).abs() < 0.4);
    }

    fn read(pixels: &[u8], x: f64, ahead: f64) -> (f32, u8) {
        let k = (ROW - ahead * SCALE).round() as usize * WIDTH + (COL + x * SCALE).round() as usize;
        (4. - f32::from(pixels[4 * k + 2]) * (5.8 / 255.), pixels[4 * k + 3])
    }

    #[test]
    fn a_bending_pair_replaces_both_edges_past_the_path_only_while_visible() {
        let frame = Relative::default();
        let bend = |x| {
            let mut nodes = stripe(x, &frame);
            for n in &mut nodes {
                n.p[0] += n.p[1].powi(2) / 400.;
            }
            nodes
        };
        let mut right = bend(2.5);
        right.truncate(33);
        let fit = Fitted::new(vec![bend(-2.5), right]);
        let mut pixels = vec![0; 4 * COUNT];
        let path = [[0., 0.], [0.25, -10.], [1., -20.]];
        protect(&mut pixels, &path, &fit, &frame, [1., 0., 0., 0.], true);
        // At 24 m the road has moved right ~1.4 m. The old straight
        // street's left edge is now outside, its right edge well inside.
        let (left, l) = read(&pixels, -2.5, 24.);
        let (right, r) = read(&pixels, 2.5, 24.);
        assert!(left > 0.45 && right < -1.4 && l > 65 && r > 65, "{left} {right} {l} {r}");
        assert!(read(&pixels, 4., 20.).1 > r);
        assert!(read(&pixels, 5., 30.).1 < r);
        assert_eq!(read(&pixels, 5., 36.).1, 0);
    }

    #[test]
    fn a_long_observed_pair_outlasts_the_lane_spline_and_tapers_to_the_map() {
        let frame = Relative::default();
        let fit = Fitted::new(vec![stripe(-2.5, &frame), stripe(2.5, &frame)]);
        let mut pixels = vec![0; 4 * COUNT];
        protect(&mut pixels, &[[0., 0.], [0., -37.]], &fit, &frame, [1., 0., 0., 0.], true);
        let weight = |ahead| read(&pixels, -3., ahead).1;
        assert_eq!(weight(45.), 255);
        assert!(weight(50.) > weight(55.) && weight(55.) > weight(60.) && weight(60.) > weight(65.));
        assert_eq!(weight(72.), 0);
    }

    #[test]
    fn multiple_lanes_and_short_fragments_can_only_widen_the_road() {
        let frame = Relative::default();
        let fit = Fitted::new(vec![stripe(-2., &frame), stripe(2., &frame)]);
        for (single, end) in [(false, -25.), (true, -6.)] {
            let mut pixels = vec![0; 4 * COUNT];
            protect(&mut pixels, &[[0., 0.], [0., end]], &fit, &frame, [1., 0., 0., 0.], single);
            assert!(read(&pixels, 2., 3.).0 < 0.);
            assert!(pixels.chunks_exact(4).all(|p| p[3] == 0));
        }
    }

    #[test]
    fn a_single_line_or_a_crossing_cannot_pave_a_side_street() {
        let frame = Relative::default();
        let across = Relative { s: 1., c: 0., dx: 15., dz: -12. };
        for other in [stripe(1.5, &frame), stripe(-2., &across)] {
            let fit = Fitted::new(vec![stripe(2., &frame), other]);
            let mut pixels = vec![0; 4 * COUNT];
            protect(&mut pixels, &[[0., 0.], [0., -35.]], &fit, &frame, [1., 0., 0., 0.], true);
            assert!(pixels.iter().all(|&p| p == 0));
        }
    }
}
