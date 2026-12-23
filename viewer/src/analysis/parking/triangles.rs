//! The surface scan can blur an isolated give-way outline into a solid
//! wedge. Stencil its centre only when both converging edges and a wide
//! base are visible. Never add pixels or change the original opacity.
use super::{reproject, ORIGIN, SURFACE};
use glam::{Mat4, Vec2};

const STEP: usize = 3;
const W: usize = SURFACE[0] / STEP + 2;
const H: usize = SURFACE[1] / STEP + 2;

#[derive(Clone, Copy)]
pub struct Triangle {
    base: Vec2,
    tip: Vec2,
    width: f32,
}

impl Triangle {
    pub fn registered(self, placement: Mat4) -> Self {
        let point = |p| reproject(p - ORIGIN, placement) + ORIGIN;
        Self { base: point(self.base), tip: point(self.tip), ..self }
    }

    /// The surface owns the markings around a yield. Fitted lanes
    /// sometimes run straight through it and on into a driveway.
    pub fn cells(self) -> [u32; 32] {
        let mut rows = [0u32; 32];
        let axis = (self.tip - self.base).normalize();
        let length = self.tip.distance(self.base);
        for (y, row) in rows.iter_mut().enumerate() {
            for x in 0..SURFACE[0].div_ceil(20) {
                let p = Vec2::new(x as f32, y as f32) * 20. + 9.5 - self.base;
                if (-27. ..length + 40.).contains(&p.dot(axis)) && p.dot(axis.perp()).abs() < self.width * 0.5 + 25. {
                    *row |= 1 << x;
                }
            }
        }
        rows
    }

    pub fn refine(mask: &mut [u8], prior: Option<Self>) -> Option<Self> {
        if mask.len() != SURFACE[0] * SURFACE[1] * 4 { return None; }
        // Sample every 11 cm. A clear rim keeps the flood fill bounded.
        let mut ink = vec![false; W * H];
        let pixel = |i| (i - 1) * STEP + 1;
        for y in 1..H - 1 {
            for x in 1..W - 1 {
                let i = 4 * (pixel(y) * SURFACE[0] + pixel(x));
                ink[y * W + x] = mask[i + 3] > 96 && mask[i + 2] != 0;
            }
        }
        let mut queue = vec![];
        let mut best = None;
        for i in W..W * (H - 1) {
            if !std::mem::take(&mut ink[i]) { continue; }
            queue.clear();
            queue.push(i);
            let mut k = 0;
            while k < queue.len() {
                let p = queue[k];
                for j in [p-W-1, p-W, p-W+1, p-1, p+1, p+W-1, p+W, p+W+1] {
                    if std::mem::take(&mut ink[j]) { queue.push(j); }
                }
                k += 1;
            }
            if !(65..580).contains(&queue.len()) { continue; }
            let points: Vec<_> = queue.iter().map(|&j| Vec2::new(pixel(j % W) as f32, pixel(j / W) as f32)).collect();
            let Some((shape, error)) = fit(&points) else { continue };
            // Allow a little more blur only for another observation of the
            // same symbol, within half a metre of both registered ends.
            let repeats = prior.filter(|p| p.base.distance(shape.base) < 13. && p.tip.distance(shape.tip) < 13.);
            if error > if repeats.is_some() { 0.11 } else { 0.093 } { continue; }
            let shape = if let Some(p) = repeats {
                Self { base: p.base.lerp(shape.base, 0.5), tip: p.tip.lerp(shape.tip, 0.5), width: (p.width + shape.width) * 0.5 }
            } else { shape };
            shape.trim(mask);
            if best.is_none_or(|(_, e)| error < e) { best = Some((shape, error)); }
        }
        best.map(|(t, _)| t)
    }

    fn trim(self, mask: &mut [u8]) {
        let axis = (self.tip - self.base).normalize();
        let length = self.base.distance(self.tip);
        let pad = axis.perp().abs() * self.width * 0.5;
        let lo = (self.base - pad).min(self.tip);
        let hi = (self.base + pad).max(self.tip);
        for y in lo.y as usize..(hi.y as usize).min(SURFACE[1]) {
            for x in lo.x as usize..(hi.x as usize).min(SURFACE[0]) {
                let i = 4 * (y * SURFACE[0] + x);
                if mask[i + 2] == 0 { continue; }
                let p = Vec2::new(x as f32, y as f32) - self.base;
                let along = p.dot(axis);
                let inside = 0.5 * self.width * (1. - along / length) - p.dot(axis.perp()).abs();
                let d = (along - 10.).min(inside - 5.5);
                if d > -1. {
                    mask[i] = mask[i].min((255. * (0.5 - 0.55 * d).clamp(0., 1.).sqrt()) as u8);
                }
            }
        }
    }
}

fn fit(points: &[Vec2]) -> Option<(Triangle, f32)> {
    // Major axis of the component, oriented towards its thinner end.
    let mean = points.iter().sum::<Vec2>() / points.len() as f32;
    let moment = points.iter().map(|&p| (p - mean).rotate(p - mean)).sum::<Vec2>();
    let mut axis = Vec2::from_angle(0.5 * moment.to_angle());
    let (lo, hi) = points.iter().map(|&p| (p - mean).dot(axis)).fold((0f32, 0f32), |(a,b), x| (a.min(x), b.max(x)));
    if !(58. ..=122.).contains(&(hi - lo)) { return None; }
    if -lo > hi { axis = -axis; }
    let mut best = None;
    for k in -6..=6 {
        let u = axis.rotate(Vec2::from_angle(k as f32 * 0.04));
        let project = |p: Vec2| Vec2::new(p.dot(u), p.dot(u.perp()));
        let (lo, hi) = points.iter().copied().map(project)
            .fold((Vec2::MAX, Vec2::MIN), |(a, b), p| (a.min(p), b.max(p)));
        let size = hi - lo;
        // Roughly 2.5–4.2 m by 1–1.9 m. Exclude a long shaft, zebra
        // stripes, and arrowheads whose tail may be off the scan.
        let coverage = 2. * (points.len() * STEP * STEP) as f32 / (size.x * size.y);
        if !(66. ..=111.).contains(&size.x) || !(27. ..=50.).contains(&size.y)
            || !(0.28..0.65).contains(&(size.y / size.x)) || !(0.7..=1.46).contains(&coverage) { continue; }
        let base = u * lo.x + u.perp() * (lo.y + hi.y) * 0.5;
        let tip = base + u * size.x;
        if (ORIGIN - (base - ORIGIN).abs().max((tip - ORIGIN).abs())).min_element() < 30. { continue; }

        // Both sides must follow a taper along the entire component.
        let mut low = [1f32; 8];
        let mut high = [-1f32; 8];
        let (mut foot, mut outside) = (0, 0);
        for &p in points {
            let t = project(p - base) / size;
            let i = ((t.x * 8.) as usize).min(7);
            low[i] = low[i].min(t.y);
            high[i] = high[i].max(t.y);
            if t.x < 0.16 && t.y.abs() < 0.32 { foot += 1; }
            if t.y.abs() > 0.5 * (1. - t.x) + 0.14 { outside += 1; }
        }
        if foot < 21 { continue; }
        let residual: f32 = (0..8).map(|i| {
            let r = 0.5 * (1. - i as f32 / 8.);
            (low[i] + r).abs() + (high[i] - r).abs()
        }).sum();
        let error = residual / 16. + 0.4 * outside as f32 / points.len() as f32;
        if best.is_none_or(|(_, e)| error < e) {
            best = Some((Triangle { base, tip, width: size.y }, error));
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    fn draw(base: Vec2, u: Vec2, shaft: bool) -> Vec<u8> {
        let mut mask = [255u8, 255, 255, 0].repeat(SURFACE[0] * SURFACE[1]);
        for (i, px) in mask.chunks_exact_mut(4).enumerate() {
            let p = Vec2::new((i % SURFACE[0]) as f32, (i / SURFACE[0]) as f32) - base;
            let x = p.dot(u);
            let y = p.dot(u.perp()).abs();
            if (x >= 0. && y < 20. * (1. - x / 84.)) || (shaft && (-90. ..0.).contains(&x) && y < 4.) {
                px[3] = 210;
            }
        }
        mask
    }

    #[test]
    fn a_blurred_triangle_keeps_its_rim_and_original_opacity_at_any_heading() {
        let base = Vec2::new(210., 310.);
        for angle in [0., 0.8, 1.6, -2.4, 3.1] {
            let u = Vec2::from_angle(angle);
            let original = draw(base, u, false);
            let mut mask = original.clone();
            assert!(Triangle::refine(&mut mask, None).is_some(), "{angle}");
            let trim = |p: Vec2| mask[4 * (p.y.round() as usize * SURFACE[0] + p.x.round() as usize)];
            assert_eq!(trim(base + u * 22.), 0);
            assert_eq!(trim(base + u * 4.), 255);
            assert_eq!(trim(base + u * 22. + u.perp() * 13.), 255);
            assert!(mask.chunks_exact(4).zip(original.chunks_exact(4)).all(|(a, b)| a[1..] == b[1..]));
        }
    }

    #[test]
    fn arrows_clipped_shapes_and_zebra_bars_keep_their_ink() {
        let mut zebra = draw(ORIGIN, Vec2::X, false);
        for p in zebra.chunks_exact_mut(4) { p[2] = 0; }
        for mut mask in [draw(ORIGIN, Vec2::X, true), draw(Vec2::new(9., 80.), Vec2::X, false), zebra] {
            assert!(Triangle::refine(&mut mask, None).is_none());
            assert!(mask.chunks_exact(4).all(|px| px[0] == 255));
        }
        assert!(Triangle::refine(&mut [], None).is_none());
    }
}
