//! A local signed distance field for the ground and plant layers. Keep
//! the two live scans in their own frames like the vertical faces, so
//! moving the camera only changes their texture coordinates.
use crate::analysis::barriers::EdgePoint;
use glam::{Mat4, Vec2};
use std::rc::Rc;

pub const SIZE: usize = 256;
const SPAN: f32 = 64.;
const UNIT: f32 = SPAN / SIZE as f32;
const RADIUS: f32 = 4.;
const MIN_BANK: f32 = 4.2;
pub type Mask = Rc<[[u8; 4]]>;

pub struct Placement {
    pub mask: Mask,
    pub banks: Rc<[Bank]>,
    pub frame: Mat4,
    pub opacity: f32,
}

impl Placement {
    /// Scene (x, z, 1) to texture u and v. The spare components carry
    /// opacity and the distance scale in metres.
    pub fn rows(&self) -> [[f32; 4]; 2] {
        let m = self.frame.inverse() * (1. / SPAN);
        [
            [m.x_axis.x, m.z_axis.x, m.w_axis.x + 0.5, self.opacity],
            [m.x_axis.z, m.z_axis.z, m.w_axis.z + 0.5, RADIUS],
        ]
    }

    /// Only show a continuous length of planting. A single green patch
    /// behind a wall may be a lawn between two driveways.
    pub fn plant(&self, out: &mut Vec<Bank>, green: impl Fn(Vec2, Vec2) -> bool) {
        let mut first = out.len();
        let mut distance = 0.;
        let finish = |out: &mut Vec<Bank>, start: usize, distance: f32| {
            if distance < MIN_BANK {
                out.truncate(start);
                return;
            }
            // A clipped hedge has a continuous crown even if the
            // individual returns making up the wall are uneven.
            let run = &mut out[start..];
            let mean = run.iter().map(|p| p.height).sum::<f32>() / run.len() as f32;
            for p in run {
                p.height = mean.clamp(p.height - 0.35, p.height + 0.35);
            }
        };
        for bank in self.banks.iter() {
            let q = bank.placed(self.frame);
            let centre = (q.a + q.b) * 0.5;
            let fits = green(centre, centre + 1.25 * q.outward);
            if !fits || out[first..].last().is_some_and(|last| last.b.distance(q.a) > 0.1) {
                finish(out, first, distance);
                first = out.len();
                distance = 0.;
            }
            if fits {
                distance += q.a.distance(q.b);
                out.push(q);
            }
        }
        finish(out, first, distance);
    }
}

fn point(p: EdgePoint) -> Vec2 {
    Vec2::new(p.x as f32, p.z as f32)
}

/// The visible side faces the scanner. Vote once per run, favouring
/// nearby segments. The far side of a hairpin island faces away from
/// the car but must still have positive distance *inside* the island.
fn outside(line: &[EdgePoint]) -> f32 {
    let mut vote = 0.;
    for w in line.windows(2) {
        let (a, b) = (point(w[0]), point(w[1]));
        let mid = (a + b) * 0.5;
        vote += (b - a).perp_dot(mid) / (1. + mid.length_squared()).powi(2);
    }
    vote.signum()
}

/// Room for low planting immediately behind a sustained high face.
/// This is a candidate only. The land or the photo must also be green.
#[derive(Clone, Copy)]
pub struct Bank {
    pub a: Vec2,
    pub b: Vec2,
    pub height: f32,
    pub along: f32,
    outward: Vec2,
}

impl Bank {
    fn placed(&self, frame: Mat4) -> Self {
        let at = |v: Vec2| {
            let q = frame.transform_point3(glam::Vec3::new(v.x, 0., v.y));
            Vec2::new(q.x, q.z)
        };
        Self { a: at(self.a), b: at(self.b), outward: at(self.outward) - at(Vec2::ZERO), ..*self }
    }
}

pub fn banks(runs: &[Vec<EdgePoint>]) -> Rc<[Bank]> {
    let mut banks = vec![];
    for line in runs {
        let sign = outside(line);
        let mut along = 0.;
        let mut previous = None;
        for pair in line.windows(2) {
            let (a, b) = (point(pair[0]), point(pair[1]));
            let h = ((pair[0].h + pair[1].h) * 0.5) as f32;
            let outward = (b - a).normalize_or_zero().perp() * sign;
            let offset = outward * 0.63;
            let end = b + offset;
            if h > 0.56 && a.distance(b) > 0.25 {
                banks.push(Bank { a: previous.unwrap_or(a + offset), b: end, height: h + 0.85, along, outward });
            }
            along += a.distance(b);
            previous = Some(end);
        }
    }
    banks.into()
}

/// Store signed distance, confidence and height. Only trace a four
/// metre neighbourhood of each segment. No continuation past an end.
pub fn raster(runs: &[Vec<EdgePoint>]) -> Mask {
    let mut out = vec![[128, 0, 0, 0]; SIZE * SIZE];
    for line in runs {
        let sign = outside(line);
        let length: f32 = line.windows(2).map(|w| point(w[0]).distance(point(w[1]))).sum();
        let mut station = 0.;
        for w in line.windows(2) {
            let (a, b) = (point(w[0]), point(w[1]));
            let ab = b - a;
            let len = ab.length();
            if len < 0.05 { continue; }
            let scale = ab / ab.length_squared();
            let cell = |p: Vec2| (p / UNIT + SIZE as f32 * 0.5).clamp(Vec2::ZERO, Vec2::splat(SIZE as f32));
            let lo = cell(a.min(b) - RADIUS);
            let hi = cell(a.max(b) + (RADIUS + UNIT));
            for y in lo.y as usize..hi.y as usize {
                for x in lo.x as usize..hi.x as usize {
                    let p = (Vec2::new(x as f32, y as f32) + 0.5) * UNIT - SPAN * 0.5;
                    let t = (p - a).dot(scale).clamp(0., 1.);
                    let delta = p - (a + ab * t);
                    let d2 = delta.length_squared();
                    if d2 >= RADIUS * RADIUS { continue; }
                    let s = station + len * t;
                    let confidence = (s.min(length - s) / 1.65).clamp(0., 1.);
                    // A zero weight still wins the distance test here.
                    // Otherwise the penultimate segment projects a
                    // second lip into the opening past the endpoint.
                    let d = d2.sqrt();
                    let texel: &mut [u8; 4] = &mut out[y * SIZE + x];
                    let units = d * (127. / RADIUS);
                    if texel[3] != 0 && texel[0].abs_diff(128) as f32 <= units { continue; }
                    let h = w[0].h as f32 + (w[1].h - w[0].h) as f32 * t;
                    let side = ab.perp_dot(delta).signum() * sign;
                    let fade = ((RADIUS - d) * 0.5).min(1.) * confidence;
                    *texel = [(128. + side * units).round() as u8, (fade * 255.) as u8, (h * 127.).round() as u8, 255];
                }
            }
            station += len;
        }
    }
    // Ease confidence over half a metre. The distance stays sharp.
    let mut taps = vec![0_u8; SIZE * SIZE];
    for (src, dst) in out.chunks_exact(SIZE).zip(taps.chunks_exact_mut(SIZE)) {
        for (patch, tap) in src.windows(5).zip(&mut dst[2..]) {
            let g = |j: usize| patch[j][1] as u16;
            *tap = ((g(0) + g(1) * 4 + g(2) * 6 + g(3) * 4 + g(4) + 8) / 16) as u8;
        }
    }
    for i in 2 * SIZE..out.len() - 2 * SIZE {
        if out[i][1] == 0 { continue; }
        let g = |j: usize| taps[j] as u16;
        let mean = (g(i-2*SIZE) + g(i-SIZE) * 4 + g(i) * 6 + g(i+SIZE) * 4 + g(i+2*SIZE) + 8) / 16;
        out[i][1] = mean as u8;
    }
    out.into()
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Vec3, Vec4};

    fn sample(mask: &Mask, x: f32, z: f32) -> (f32, u8, u8) {
        let cell = |x: f32| (SIZE as f32 * 0.5 + x / UNIT) as usize;
        let [d, strength, height, _] = mask[cell(x) + SIZE * cell(z)];
        ((d as f32 - 128.) * RADIUS / 127., strength, height)
    }

    #[test]
    fn across_a_turn_the_carriageway_is_outside_the_island_on_both_sides() {
        let mut line: Vec<_> = (0..=20).map(|i| {
            let (s, c) = (i as f64 * std::f64::consts::PI / 20.).sin_cos();
            EdgePoint { x: 4. - 2. * c, h: 0.14, z: -3. - 2. * s }
        }).collect();
        line.insert(0, EdgePoint { x: 2., z: 6., h: 0.14 });
        line.push(EdgePoint { x: 6., z: 6., h: 0.14 });
        for _ in 0..2 {
            let map = raster(std::slice::from_ref(&line));
            for (x, z) in [(1., 0.), (7., 0.), (4., -6.)] {
                let (d, a, h) = sample(&map, x, z);
                assert!((d + 1.).abs() < 0.2 && a == 255 && h == 18);
            }
            assert!(sample(&map, 4., 0.).0 > 1.75);
            assert_eq!(sample(&map, 1., 7.).1, 0);
            line.reverse();
        }
    }

    #[test]
    fn planting_needs_an_extended_green_strip_on_the_far_side_of_a_high_face() {
        let mut line: Vec<_> = (-6..=6).map(|z| EdgePoint { x: 4., h: 1., z: z.into() }).collect();
        for _ in 0..2 {
            let frame = Mat4::from_rotation_y(std::f32::consts::FRAC_PI_2);
            let placement = Placement { mask: raster(&[]), banks: banks(std::slice::from_ref(&line)), frame, opacity: 1. };
            let mut planted = vec![];
            placement.plant(&mut planted, |_, p| p.y > -5. || p.x.abs() < 1.);
            assert!(planted.is_empty());
            placement.plant(&mut planted, |c, p| c.y < -4. && p.y < -5. && p.x > 1.);
            assert_eq!(planted.len(), 5);
            line.reverse();
        }
        line.iter_mut().for_each(|p| p.h = 0.14);
        assert!(banks(&[line]).is_empty());
    }

    #[test]
    fn registration_is_in_the_scan_frame() {
        let frame = Mat4::from_translation(Vec3::new(-5., 0., 9.)) * Mat4::from_rotation_y(1.4);
        let placement = Placement { mask: raster(&[]), banks: banks(&[]), frame, opacity: 0.4 };
        let [u, v] = placement.rows();
        let p = frame.transform_point3(Vec3::new(8., 0., -9.));
        let w = Vec4::new(p.x, p.z, 1., 0.);
        assert!((w.dot(u.into()) - 0.625).abs() < 1e-5 && (w.dot(v.into()) - (0.5 - 9. / SPAN)).abs() < 1e-5);
        assert_eq!(u[3], 0.4);
    }
}
