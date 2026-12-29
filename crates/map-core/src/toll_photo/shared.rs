//! A long canopy can span the motorway and a separate entrance or
//! exit on each side. Fit one physical row first. Only then partition
//! it among the carriageways, keeping every tagged through lane.
use super::{dividers, islands, Channels};
use crate::{Photo, Polygon, P};

#[derive(Clone, Copy, Debug)]
struct Grid {
    first: f64,
    pitch: f64,
    count: u32,
}

fn grid(tips: &[Vec<f64>; 2], width: f64) -> Option<Grid> {
    // Allow an outside island to extend a little beyond the eave,
    // but every passage centre must actually fit under the canopy.
    let hit = |xs: &[f64], x: f64| xs.iter().fold(0_f64, |s, &y| s.max(1. - ((x - y) / 1.08).powi(2)));
    let mut best = None;
    let mut score = 0.;
    for count in 10..=24 {
        let n = f64::from(count);
        for p in (410..=600).step_by(2) {
            let pitch = f64::from(p) / 100.;
            let span = n * pitch;
            if span > width + pitch * 0.25 || span < width - pitch { continue; }
            for step in -36..=36 {
                let shift = 0.1 * f64::from(step);
                if 2. * shift.abs() + span - pitch > width { continue; }
                let first = shift - span * 0.5;
                let mut value = 0.;
                let mut both = 0;
                let mut either = 0;
                for k in 0..=count {
                    let y = first + f64::from(k) * pitch;
                    let [a, b] = tips.each_ref().map(|xs| hit(xs, y));
                    if a.max(b) < 0.35 && (k == 0 || k == count) { value = 0.; break; }
                    both += u32::from(a.min(b) > 0.);
                    either += u32::from(a.max(b) > 0.);
                    value += a + b;
                }
                if value > score && value > n && both * 2 >= count && either * 10 >= 9 * (count + 1) {
                    score = value;
                    best = Some(Grid { first, count, pitch });
                }
            }
        }
    }
    best
}

impl Grid {
    fn split(&self, roads: [(f64, u32); 4]) -> Option<[u32; 5]> {
        let mut best = None;
        let mut score = f64::INFINITY;
        for a in 1..self.count {
            for b in a + 1..self.count {
                for c in b + 1..self.count {
                    let bounds = [0, a, b, c, self.count];
                    let mut value = 0.;
                    for (r, (at, lanes)) in bounds.windows(2).zip(roads) {
                        let delta = (self.centre(r[0], r[1]) - at).abs();
                        if r[1] - r[0] < lanes || delta > self.pitch * 0.55 {
                            value = f64::INFINITY;
                            break;
                        }
                        value += delta * delta;
                    }
                    if value < score {
                        best = Some(bounds);
                        score = value;
                    }
                }
            }
        }
        best
    }

    fn centre(&self, a: u32, b: u32) -> f64 {
        self.first + f64::from(a + b) * self.pitch / 2.
    }
}

/// The two main carriageways and their links in any order, each with a
/// position, a unit direction with traffic, and a minimum lane count.
/// An unrepresented carriageway or a site with poor evidence gets no fit.
pub fn shared(photo: &Photo, roof: &Polygon, ways: [(P, P, u32); 4]) -> Option<[Channels; 4]> {
    let [ring] = roof.rings.as_slice() else { return None };
    let left = ring.iter().zip(ring.iter().cycle().skip(1)).map(|(&u, &v)| v - u)
        .max_by(|u, v| u.length_squared().total_cmp(&v.length_squared()))?.try_normalize()?;
    let along = -left.perp();
    let origin = roof.centroid();
    let x = |p: P| (p - origin).dot(left);
    let (lo, hi) = ring.iter().fold((0_f64, 0_f64), |(lo, hi), &p| (lo.min(x(p)), hi.max(x(p))));
    let width = hi - lo;
    if !(44. ..=124.).contains(&width) || (hi + lo).abs() > 1. || !(7. ..=23.).contains(&(roof.area() / width)) { return None; }
    for &(p, dir, count) in &ways {
        if !roof.contains(p) || !dir.is_normalized() || (p - origin).dot(along).abs() > 3.
            || dir.dot(along).abs() < 0.98 || count == 0 { return None; }
    }
    let mut order = [0, 1, 2, 3];
    order.sort_by(|&i, &j| x(ways[i].0).total_cmp(&x(ways[j].0)));
    for (k, i) in order.into_iter().enumerate() {
        if (k < 2) != (ways[i].1.dot(along) > 0.) { return None; }
    }
    let tips = [-1., 1.].map(|s| islands(photo, origin, along, [width * 0.5 + 4.; 2], &[s]));
    let grid = grid(&tips, width)?;
    let bounds = grid.split(order.map(|i| (x(ways[i].0), ways[i].2)))?;
    let mut result = [Channels { centre: origin, along, count: 0, pitch: grid.pitch }; 4];
    for (r, i) in bounds.windows(2).zip(order) {
        let (a, b) = (r[0], r[1]);
        let dir = along * along.dot(ways[i].1).signum();
        let centre = origin + left * grid.centre(a, b);
        let half = grid.pitch * f64::from(b - a - 1) / 2.;
        if !roof.contains(centre + left * half) || !roof.contains(centre - left * half) { return None; }
        result[i] = Channels { centre, along: dir, pitch: grid.pitch, count: b - a };
    }
    // Check the island grid against the independent divider classifier.
    // Demand a four-metre trace on every approach, including the links.
    let mut seen = vec![false; grid.count as usize + 1];
    for sign in [-1., 1.] {
        let mut begin = vec![None; seen.len()];
        for d in (30..=56).step_by(2) {
            for line in dividers(photo, origin + along * f64::from(d) * sign, along, width) {
                if line.confidence < 0.95 { continue; }
                let k = ((line.left - grid.first) / grid.pitch).round() as u32;
                if k > grid.count || (grid.first + grid.pitch * f64::from(k) - line.left).abs() > 0.9 { continue; }
                let j = k as usize;
                seen[j] |= d - *begin[j].get_or_insert(d) >= 4;
            }
        }
    }
    if seen.iter().filter(|v| **v).count() * 4 < grid.count as usize { return None; }
    for w in bounds.windows(2) {
        if !seen[w[0] as usize..=w[1] as usize].contains(&true) { return None; }
    }
    Some(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_grid_across_four_roads_keeps_each_through_lane() {
        let a: Vec<_> = (0..=16).map(|i| f64::from(i) * 5. - 40.).collect();
        let mut b = a.clone();
        b.remove(7);
        b.remove(2);
        let g = grid(&[a.clone(), b], 81.).unwrap();
        assert_eq!(g.count, 16);
        assert!((g.pitch - 5.).abs() < 0.05);
        let roads = [(-35., 1), (-20., 4), (7.5, 3), (32.5, 1)];
        assert_eq!(g.split(roads), Some([0, 2, 6, 13, 16]));
        let mut crowded = roads;
        crowded[1].1 = 9;
        assert!(g.split(crowded).is_none());
        assert!(grid(&[a.clone(), vec![]], 81.).is_none());
        let sparse = a.iter().copied().take(6).collect::<Vec<_>>();
        assert!(grid(&[sparse.clone(), sparse], 81.).is_none());
    }
}
