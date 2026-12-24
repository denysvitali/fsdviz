//! The large give-way triangle painted ahead of a junction. Scans blur its
//! outline into a wedge, so the hollow middle is an inference from the shape.
use super::memory::{Field, CELL};
use glam::Vec2;

#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(any(test, target_arch = "wasm32"), derive(serde::Serialize, serde::Deserialize))]
pub struct Yield {
    /// Middle of the short side.
    pub base: Vec2,
    pub tip: Vec2,
    pub width: f32,
    /// Overlap of the triangle with the paint, 0–1.
    pub fit: f32,
}

impl Yield {
    fn inside(&self, p: Vec2) -> bool {
        let along = self.tip - self.base;
        let length = along.length();
        let d = p - self.base;
        let u = d.dot(along) / length;
        u >= 0. && d.perp_dot(along).abs() / length <= self.width * 0.5 * (1. - u / length)
    }

    pub fn covers(&self, p: Vec2, margin: f32) -> bool {
        let axis = (self.tip - self.base).normalize_or(Vec2::X);
        let grown = Self { base: self.base - axis * margin, tip: self.tip + axis * margin * 3., width: self.width + 3. * margin, ..*self };
        grown.inside(p)
    }

    /// Outer and inner corners: the short side, then the tip.
    pub fn outline(&self) -> [[Vec2; 3]; 2] {
        let axis = self.tip - self.base;
        let side = axis.normalize_or(Vec2::X).perp() * self.width * 0.5;
        let outer = [self.base - side, self.base + side, self.tip];
        // The short side is painted about twice as heavy as the long ones.
        let (length, heavy, slim) = (axis.length(), self.width * 0.24, self.width * 0.12);
        let half = self.width * 0.5;
        let slant = slim * length.hypot(half) / length;
        let at = |u: f32| (half * (1. - u / length) - slant).max(0.);
        let dir = axis / length;
        let [a, b] = [-1., 1.].map(|s| self.base + dir * heavy + dir.perp() * s * at(heavy));
        [outer, [a, b, self.base + dir * (length * (1. - slant / half))]]
    }

    /// Fit one connected patch of paint, given its cells.
    pub fn fit(field: &Field, cells: &[usize]) -> Option<Self> {
        let area = cells.len() as f32 * CELL * CELL;
        let sure = cells.iter().filter(|&&i| field.ink[i] > 0.65).count();
        if !(1.2..=5.).contains(&area) || sure * 2 < cells.len() { return None; }
        let points: Vec<_> = cells.iter().step_by(cells.len().div_ceil(500)).map(|&i| field.point(i)).collect();
        let mean = points.iter().sum::<Vec2>() / points.len() as f32;
        let moment = points.iter().map(|&p| (p - mean).rotate(p - mean)).sum::<Vec2>();
        let mut axis = Vec2::from_angle(0.5 * moment.to_angle());
        let span = |axis: Vec2| points.iter().map(|&p| (p - mean).dot(axis)).fold((0f32, 0f32), |(a, b), u| (a.min(u), b.max(u)));
        let (mut lo, mut hi) = span(axis);
        if !(1.8..=5.).contains(&(hi - lo)) { return None; }
        // The thin end lies further from the middle of the paint.
        if -lo > hi { axis = -axis; (lo, hi) = (-hi, -lo); }
        // The scan loses the needle-thin tip. Its area doesn't lie: an
        // outline blurred solid covers half its length times its width.
        let mut shape = Self { base: mean + axis * lo, tip: mean + axis * (hi + 0.3), width: 0., fit: 0. };
        shape.width = (2. * area / (hi + 0.3 - lo)).clamp(0.7, 2.2);
        shape.fit = shape.overlap(&points, area);
        let mut step = 0.2;
        while step > 0.02 {
            let mut better = false;
            for (i, sign) in (0..5).flat_map(|i| [(i, step), (i, -step)]) {
                let mut s = shape;
                match i {
                    0 => s.base.x += sign,
                    1 => s.base.y += sign,
                    2 => s.tip.x += sign,
                    3 => s.tip.y += sign,
                    _ => s.width += sign,
                }
                s.fit = s.overlap(&points, area);
                if s.fit > shape.fit + 1e-4 { (shape, better) = (s, true); }
            }
            if !better { step *= 0.5; }
        }
        let length = shape.tip.distance(shape.base);
        (shape.fit > 0.75 && (2.2..=5.).contains(&length) && (0.28..=0.7).contains(&(shape.width / length))).then_some(shape)
    }

    /// Intersection over union. A hole in the paint is part of the symbol.
    fn overlap(&self, points: &[Vec2], area: f32) -> f32 {
        let own = 0.5 * self.width * self.tip.distance(self.base);
        if self.width < 0.5 || own < 0.5 { return 0.; }
        let shared = points.iter().filter(|&&p| self.inside(p)).count() as f32 / points.len() as f32 * area;
        shared / (area + own - shared)
    }
}
