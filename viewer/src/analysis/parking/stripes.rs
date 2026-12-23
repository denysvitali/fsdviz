//! Sharpen a confirmed crossing in the live view. The fitted stencil can
//! only remove paint. Leave the captured opacity intact for diagnostics.
use super::{ORIGIN, SURFACE};
use glam::Vec2;
use std::f32::consts::TAU;

// Half the diagonal of the scan, rounded up. At the minimum pitch
// the full diagonal fits in 40 bars, plus room for both partial ends.
const RADIUS: usize = 410;
const BANDS: usize = 44;

#[derive(Default, Clone, Copy)]
struct Row {
    angle: f32,
    pitch: f32,
    phase: f32,
    score: f32,
}

// Peaks in the projection of the broad strokes repeat once per bar.
// A single Fourier coefficient measures this without fitting outlines
// to each fuzzy or merged component.
fn fit(points: &[Vec2]) -> Row {
    let mut row = Row::default();
    // Coarse search, then just the best five-degree neighbourhood.
    // Test pitches of 79–124 cm at the scan's 3.75 cm resolution.
    for step in [5., 1.] {
        let centre = row.angle;
        let (range, sample) = if step > 1. { (-18..18, 3) } else { (-4..5, 1) };
        for i in range {
            let angle = centre + (i as f32 * step).to_radians();
            let axis = Vec2::from_angle(angle);
            let mut bins = [0_u16; RADIUS * 2 + 1];
            let (mut lo, mut hi) = (bins.len(), 0);
            for p in points {
                let u = (p.dot(axis) + RADIUS as f32).round() as usize;
                bins[u] += 1;
                lo = lo.min(u);
                hi = hi.max(u);
            }
            for j in (21..=33).step_by(sample) {
                let pitch = j as f32;
                let rot = Vec2::from_angle(TAU / pitch);
                let mut sum = Vec2::ZERO;
                for &n in bins[lo..=hi].iter().rev() {
                    sum = rot.rotate(sum) + Vec2::X * n as f32;
                }
                let score = sum.length() / (1. + 0.008 * (pitch - 26.7).powi(2));
                if score > row.score {
                    let phase = sum.y.atan2(sum.x) / TAU + (lo as f32 - RADIUS as f32) / pitch;
                    row = Row { angle, pitch, phase, score };
                }
            }
        }
    }
    row
}

/// Metres would lose subpixel phase when rounded in a mask. Store bar
/// centres in scan cells relative to the centre of the texture.
#[derive(Clone, Copy)]
pub struct Bars {
    first: Vec2,
    axis: Vec2,
    pitch: f32,
    half: f32,
    count: usize,
}


impl Bars {
    /// In a turn, broad paint at the back of the scan can blur together.
    /// Try a recent crossing only when the new scan still has broad paint
    /// at three of the same bar centres, in the same registered plane.
    pub fn restore(&self, mask: &mut [u8], placement: glam::Mat4) -> bool {
        if mask.len() != SURFACE[0] * SURFACE[1] * 4 { return false; }
        let point = |p| super::reproject(p, placement);
        let first = point(self.first);
        let axis = (point(self.first + self.axis * self.pitch) - first).normalize_or_zero();
        let row = Self { first, axis, ..*self };
        let [w, h] = SURFACE;
        let found = (0..row.count)
            .filter(|&i| {
                let mid = first + ORIGIN + axis * (row.pitch * i as f32);
                [-0.55, 0., 0.55]
                    .iter()
                    .filter(|&&offset| {
                        let p = mid + axis.perp() * (row.half * offset);
                        let (x, y) = (p.x.round() as usize, p.y.round() as usize);
                        (3..w - 3).contains(&x) && (3..h - 3).contains(&y) && super::broad_ink(mask, y * w + x, 55)
                    })
                    .count()
                    >= 2
            })
            .take(3)
            .count();
        if found < 3 {
            return false;
        }
        row.trim(mask, true);
        true
    }

    fn trim(&self, mask: &mut [u8], registered: bool) {
        let [w, h] = SURFACE;
        let last = (self.count - 1) as f32 * self.pitch;
        let start = ORIGIN + self.first;
        let end = start + self.axis * last;
        let pad = self.axis.abs() * (self.pitch * 0.5) + self.axis.perp().abs() * (self.half + 19.);
        let lo = start.min(end) - pad;
        let hi = start.max(end) + pad + 1.;
        for y in lo.y as usize..(hi.y as usize).min(h) {
            for x in lo.x as usize..(hi.x as usize).min(w) {
                let i = 4 * (y * w + x);
                if mask[i + 3] == 0 || !registered && mask[i + 2] != 0 {
                    continue;
                }
                let p = Vec2::new(x as f32, y as f32) - start;
                let u = p.dot(self.axis);
                let v = p.dot(self.axis.perp()).abs() - self.half;
                let k = (u / self.pitch).round();
                if k < 0. || k >= self.count as f32 || v > if registered { 6. } else { 19. } {
                    continue;
                }
                let dx = (u - k * self.pitch).abs() - self.pitch * 0.245;
                let d = dx.max(v);
                // The paint texture is sRGB, alpha is linear.
                mask[i] = (255. * (0.5 - 0.6 * d).clamp(0., 1.).sqrt()) as u8;
                mask[i + 2] = 0;
            }
        }
    }
}

pub(super) fn refine(mask: &mut [u8]) -> Option<Bars> {
    let [w, h] = SURFACE;
    let mut points = vec![];
    for y in (0..h).step_by(3) {
        for x in (0..w).step_by(3) {
            let i = 4 * (y * w + x);
            if mask[i + 2] == 0 && mask[i + 3] > 96 {
                points.push(Vec2::new(x as f32, y as f32) - ORIGIN);
            }
        }
    }
    if !(105..=6000).contains(&points.len()) {
        return None;
    }
    let row = fit(&points);
    if row.score < 0.175 * points.len() as f32 {
        return None;
    }
    let mut best: Option<Bars> = None;
    for bars in extents(&points, row) {
        bars.trim(mask, false);
        if best.is_none_or(|b| bars.count > b.count) {
            best = Some(bars);
        }
    }
    best
}

fn extents(points: &[Vec2], row: Row) -> Vec<Bars> {
    let axis = Vec2::from_angle(row.angle);
    // Reject oblique rows and ambiguous boundaries. Neighbouring crossings
    // need not be parallel, or even cross the same road.
    let mut bands: [Vec<f32>; BANDS] = std::array::from_fn(|_| Vec::new());
    let mut aligned = [0; BANDS];
    for &p in points {
        let k = (p.dot(axis) / row.pitch - row.phase).round() as i32;
        let i = (k + 1) as usize;
        if let Some(b) = bands.get_mut(i) {
            b.push(p.dot(axis.perp()));
            if (p.dot(axis) / row.pitch - row.phase - k as f32).abs() < 0.29 {
                aligned[i] += 1;
            }
        }
    }
    let mut ranges = [None; BANDS];
    for (i, v) in bands.iter_mut().enumerate() {
        let n = v.len();
        if n < 38 {
            continue;
        }
        v.sort_unstable_by(f32::total_cmp);
        let a = v[n / 32];
        let b = v[n - 1 - n / 32];
        if (31. ..=142.).contains(&(b - a)) {
            ranges[i] = Some((a, b));
        }
    }
    // Work on consecutive bars with comparable extents only. Keep the
    // original pixels around a traffic island or a crossing on a skew.
    let mut rows = vec![];
    let median = |mut arr: Vec<f32>| {
        arr.sort_unstable_by(f32::total_cmp);
        (arr[arr.len() / 2] + arr[(arr.len() - 1) / 2]) * 0.5
    };
    let mut i = 0;
    while i < ranges.len() {
        let first = i;
        i += 1;
        let Some((a, b)) = ranges[first] else {
            continue;
        };
        while let Some(Some((u, v))) = ranges.get(i) {
            if (u - a).abs() > 20. || (v - b).abs() > 20. {
                break;
            }
            i += 1;
        }
        if i - first < 3 {
            continue;
        }
        // A merged pair is less distinct than its neighbours. Require at
        // least three separate bars, or two very clear ones in a longer row.
        let clear = |pct| (first..i).filter(|&j| aligned[j] * 100 >= bands[j].len() * pct).count();
        if clear(70) < 3 && (i - first < 4 || clear(83) < 2) {
            continue;
        }
        let segment = ranges[first..i].iter().flatten();
        let start = median(segment.clone().map(|r| r.0).collect());
        let end = median(segment.map(|r| r.1).collect());
        let u = (first as f32 - 1. + row.phase) * row.pitch;
        rows.push(Bars {
            first: axis * u + axis.perp() * ((start + end) * 0.5),
            axis,
            pitch: row.pitch,
            half: (end - start) * 0.5,
            count: i - first,
        });
    }
    rows
}


#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_registered_row_cuts_blur_only_where_the_new_scan_still_sees_paint() {
        let [w, h] = SURFACE;
        let i = |x: usize, y: usize| (y * w + x) * 4;
        let mut mask = vec![0; 4 * w * h];
        for y in 270..352 {
            for x in 180..333 {
                let d = ((x + 5) % 26) as i32 - 13;
                if d.abs() < 9 { mask[i(x, y)] = 245; }
            }
        }
        let (fit, bars) = crate::analysis::parking::fitted_mask(mask);
        let bars = bars.unwrap();
        assert!(fit.chunks_exact(4).any(|p| p[0] == 0 && p[3] != 0));
        let mut blurred = vec![255; 4 * w * h];
        for p in blurred.chunks_exact_mut(4) { p[3] = 0; }
        let shift = glam::Mat4::from_rotation_y(std::f32::consts::FRAC_PI_2);
        assert!(!bars.restore(&mut blurred, shift));
        for y in 233..386 {
            for x in 214..296 { blurred[i(x,y) + 3] = 225; }
        }
        let alpha = blurred.clone();
        assert!(bars.restore(&mut blurred, shift));
        assert!(blurred.chunks_exact(4).zip(alpha.chunks_exact(4)).all(|(p, a)| p[3] == a[3]));
        let retained = (240..380).filter(|&y| blurred[i(255,y)] == 255).count();
        assert!((45..95).contains(&retained));
        assert!(!bars.restore(&mut blurred, glam::Mat4::from_translation(glam::Vec3::X * 8.)));
    }
}
