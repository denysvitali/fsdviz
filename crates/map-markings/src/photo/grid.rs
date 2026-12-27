//! Numbers on a small grid.

#[derive(Clone)]
pub struct Grid {
    pub rows: usize,
    pub cols: usize,
    pub v: Vec<f32>,
}

/// The mean of `n` neighbours, an odd number, mirrored at the ends.
pub fn smooth(v: &[f32], n: usize) -> Vec<f32> {
    let half = (n / 2) as i64;
    let len = v.len() as i64;
    let at = |i: i64| {
        let i = i.rem_euclid(2 * len);
        v[if i < len { i } else { 2 * len - 1 - i } as usize]
    };
    let mut sum: f32 = (-half - 1..half).map(at).sum();
    (0..len).map(|i| {
        sum += at(i + half) - at(i - half - 1);
        sum / (2 * half + 1) as f32
    }).collect()
}

/// Slope and value at 0 of the line through points, by least squares.
pub fn fit(points: &[(f64, f64)]) -> (f64, f64) {
    let n = points.len() as f64;
    let (x, y) = points.iter().fold((0., 0.), |s, p| (s.0 + p.0 / n, s.1 + p.1 / n));
    let (xy, xx) = points.iter().fold((0., 0.), |s, p| (s.0 + (p.0 - x) * (p.1 - y), s.1 + (p.0 - x).powi(2)));
    let slope = if xx > 1e-9 { xy / xx } else { 0. };
    (slope, y - slope * x)
}

/// Sorts. The middle value, 0 for none.
pub fn median(v: &mut [f64]) -> f64 {
    v.sort_by(f64::total_cmp);
    if v.is_empty() { 0. } else { (v[(v.len() - 1) / 2] + v[v.len() / 2]) / 2. }
}

impl Grid {
    pub fn at(&self, row: usize, col: usize) -> f32 {
        self.v[row * self.cols + col]
    }

    pub fn row(&self, row: usize) -> &[f32] {
        &self.v[row * self.cols..(row + 1) * self.cols]
    }

    /// Between the four nearest samples, those at the rim beyond it.
    pub fn between(&self, row: f64, col: f64) -> f32 {
        let (r, c) = (row.clamp(0., (self.rows - 1) as f64), col.clamp(0., (self.cols - 1) as f64));
        let (i, j) = ((r as usize).min(self.rows.max(2) - 2), (c as usize).min(self.cols.max(2) - 2));
        let (fr, fc) = ((r - i as f64) as f32, (c - j as f64) as f32);
        let line = |i| self.at(i, j) + (self.at(i, j + 1) - self.at(i, j)) * fc;
        line(i) + (line(i + 1) - line(i)) * fr
    }

    pub fn smooth_across(&self, n: usize) -> Self {
        Self { v: (0..self.rows).flat_map(|r| smooth(self.row(r), n)).collect(), ..*self }
    }

    pub fn smooth_along(&self, n: usize) -> Self {
        let mut out = self.clone();
        for c in 0..self.cols {
            let column: Vec<f32> = (0..self.rows).map(|r| self.at(r, c)).collect();
            for (r, v) in smooth(&column, n).into_iter().enumerate() { out.v[r * self.cols + c] = v; }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn means_mirror_at_the_ends() {
        assert_eq!(smooth(&[0., 3., 6., 9.], 3), [1., 3., 6., 8.]);
        assert_eq!(fit(&[(0., 1.), (1., 3.), (2., 5.)]), (2., 1.));
        let g = Grid { rows: 2, cols: 2, v: vec![0., 1., 2., 3.] };
        assert_eq!((g.between(0.5, 0.5), g.between(9., 9.)), (1.5, 3.));
    }
}
