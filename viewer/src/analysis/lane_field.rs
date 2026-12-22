//! Flat spatial indexes for lane paint. They are searched tens of
//! thousands of times per scan, so no hashing: [`Field`] finds how far
//! sideways the matching stripe of another scan lies, [`Taken`] whether a
//! line already covers a spot.

/// One segment from `a` along the unit vector `dir`.
#[derive(Clone, Copy, Debug)]
pub struct Seg {
    pub a: [f64; 2],
    pub dir: [f64; 2],
    pub length: f64,
}

/// 1 m cells over the ±96 m that perception covers.
const HALF: i32 = 96;
const SIDE: usize = 2 * HALF as usize;
/// The last part of the reach eases to no shift, so lines that part at a
/// fork don't jump.
const TAPER: f64 = 0.18;

/// Segments up to 1.1 m long, bucketed by their midpoints.
#[derive(Default)]
pub struct Field {
    segs: Vec<Seg>,
    /// `order[starts[c]..starts[c + 1]]` lists cell c's segments.
    starts: Vec<u16>,
    order: Vec<u16>,
}

fn cell(p: [f64; 2]) -> Option<usize> {
    let [u, v] = p.map(|v| v.floor() as i32 + HALF);
    ((0..2 * HALF).contains(&u) && (0..2 * HALF).contains(&v)).then(|| v as usize * SIDE + u as usize)
}

/// First and last column and row of the cells under a box along `dir`.
fn covered(p: [f64; 2], dir: [f64; 2], along: f64, across: f64) -> [[usize; 2]; 2] {
    [0, 1].map(|k| {
        let half = along * dir[k].abs() + across * dir[1 - k].abs();
        [p[k] - half, p[k] + half].map(|x| (x.floor() as i32 + HALF).clamp(0, 2 * HALF - 1) as usize)
    })
}

impl Field {
    pub fn new(mut segs: Vec<Seg>) -> Field {
        segs.truncate(usize::from(u16::MAX));
        let cells: Vec<_> = segs.iter().map(|s| cell([0, 1].map(|k| s.a[k] + s.dir[k] * s.length * 0.5))).collect();
        let mut starts = vec![0u16; SIDE * SIDE + 1];
        for &c in cells.iter().flatten() {
            starts[c + 1] += 1;
        }
        for i in 1..starts.len() {
            starts[i] += starts[i - 1];
        }
        let mut next = starts.clone();
        let mut order = vec![0; usize::from(starts[SIDE * SIDE])];
        for (i, c) in cells.iter().enumerate() {
            if let Some(c) = *c {
                order[usize::from(next[c])] = i as u16;
                next[c] += 1;
            }
        }
        Field { segs, starts, order }
    }

    /// Shift along the normal `(dir.z, -dir.x)` from `p` onto the closest
    /// aligned segment within `reach`, and that segment.
    pub fn at(&self, p: [f64; 2], dir: [f64; 2], reach: f64) -> Option<(f64, usize)> {
        let (shift, k) = self.nearest(p, dir, reach)?;
        let t = ((reach - shift.abs()) / TAPER.min(reach)).min(1.0);
        Some((shift * t * t * (3.0 - 2.0 * t), k))
    }

    /// Signed distance before the edge taper, for reciprocal matching.
    pub(super) fn nearest(&self, p: [f64; 2], dir: [f64; 2], reach: f64) -> Option<(f64, usize)> {
        let mut best = (reach, 0.0, None);
        // Midpoints lie within half a segment along and a little over
        // `reach` across.
        let [u, v] = covered(p, dir, 0.7, reach + 0.2);
        for j in v[0]..=v[1] {
            for i in u[0]..=u[1] {
                let c = j * SIDE + i;
                for &k in &self.order[usize::from(self.starts[c])..usize::from(self.starts[c + 1])] {
                    let s = &self.segs[usize::from(k)];
                    let along = s.dir[0] * dir[0] + s.dir[1] * dir[1];
                    if along.abs() < 0.94 {
                        continue;
                    }
                    let u = ((p[0] - s.a[0]) * dir[0] + (p[1] - s.a[1]) * dir[1]) / along;
                    if !(-0.03..=s.length + 0.03).contains(&u) {
                        continue;
                    }
                    let d = (s.a[0] + u * s.dir[0] - p[0]) * dir[1] - (s.a[1] + u * s.dir[1] - p[1]) * dir[0];
                    if d.abs() < best.0 {
                        best = (d.abs(), d, Some(usize::from(k)));
                    }
                }
            }
        }
        best.2.map(|k| (best.1, k))
    }
}

const NONE: u16 = u16::MAX;

/// Points on lines with the direction there, chained per cell.
pub struct Taken {
    heads: Vec<u16>,
    marks: Vec<([f64; 2], [f64; 2], u16)>,
}

impl Default for Taken {
    fn default() -> Taken {
        Taken { heads: vec![NONE; SIDE * SIDE], marks: vec![] }
    }
}

impl Taken {
    pub fn add(&mut self, p: [f64; 2], dir: [f64; 2]) {
        if let (Some(c), true) = (cell(p), self.marks.len() < usize::from(NONE)) {
            self.marks.push((p, dir, self.heads[c]));
            self.heads[c] = (self.marks.len() - 1) as u16;
        }
    }

    /// Sideways offsets of lines along `dir` within `reach`.
    fn offsets(&self, p: [f64; 2], dir: [f64; 2], reach: f64) -> impl Iterator<Item = f64> + '_ {
        // A mark at most 0.6 m along and `reach` across: only the cells of
        // the box around that.
        let [u, v] = covered(p, dir, 0.6, reach);
        (v[0]..=v[1]).flat_map(move |j| (u[0]..=u[1]).map(move |i| j * SIDE + i)).flat_map(move |c| {
            let mut at = self.heads[c];
            std::iter::from_fn(move || {
                let mark = self.marks.get(usize::from(at))?;
                at = mark.2;
                Some(mark)
            })
        }).filter_map(move |(q, along, _)| {
            let d = [q[0] - p[0], q[1] - p[1]];
            let across = d[0] * dir[1] - d[1] * dir[0];
            let aligned = (along[0] * dir[0] + along[1] * dir[1]).abs() > 0.94;
            (across.abs() < reach && aligned && (d[0] * dir[0] + d[1] * dir[1]).abs() < 0.6).then_some(across)
        })
    }

    pub fn near(&self, p: [f64; 2], dir: [f64; 2], reach: f64) -> bool {
        self.offsets(p, dir, reach).next().is_some()
    }

    /// Offset of the closest line.
    pub fn gap(&self, p: [f64; 2], dir: [f64; 2], reach: f64) -> Option<f64> {
        self.offsets(p, dir, reach).min_by(|a, b| a.abs().total_cmp(&b.abs()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_the_closest_aligned_stripe_and_ignores_cross_traffic() {
        let seg = |x: f64, z: f64, dir| Seg { a: [x, z], dir, length: 0.5 };
        let f = Field::new(vec![seg(0.1, 0., [0., -1.]), seg(-0.2, 0., [0., 1.]), seg(-0.1, -0.2, [1., 0.])]);
        let (d, k) = f.at([0., -0.2], [0., -1.], 0.45).unwrap();
        assert!((d + 0.1).abs() < 1e-9 && k == 0);
        assert!(f.at([0., -3.], [0., -1.], 0.45).is_none());
        assert!(f.at([500., 0.], [0., -1.], 0.45).is_none());
        assert_eq!(f.at([0., -0.4], [1., 0.], 0.05), None);
    }

    #[test]
    fn covered_ground_is_found_across_cells_and_only_along_the_line() {
        let mut t = Taken::default();
        t.add([1.95, -3.0], [0., -1.]);
        t.add([3.4, -3.1], [0., 1.]);
        assert!(t.near([2.3, -3.4], [0., -1.], 0.45));
        assert!(!t.near([2.3, -3.4], [1., 0.], 0.45) && !t.near([2.3, -3.8], [0., -1.], 0.45));
        // The closest of two, signed along (dir.z, -dir.x).
        assert!((t.gap([2.3, -3.0], [0., -1.], 1.8).unwrap() - 0.35).abs() < 1e-9);
        t.add([500., 0.], [0., 1.]);
        assert!(!t.near([500., 0.], [0., 1.], 0.45));
    }
}
