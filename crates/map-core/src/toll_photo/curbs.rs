//! On a small divided plaza the outside boundary can be just paint.
//! Fit a complete row of internal islands between two classified edge
//! lines on each approach. Only a continuous median can split that row.
use super::{dividers, Channels};
use crate::{Photo, Polygon, P};

const SCALE: f64 = 5.; // samples per metre across the plaza
const HALF: i32 = 36 * 5;

fn grey(photo: &Photo, p: P) -> Option<f32> {
    let [r, g, b] = photo.at(p)?;
    Some((r + g + b) / 3.)
}

fn island(xs: &[Option<f32>]) -> bool {
    let [Some(a), Some(b), Some(mid), Some(e), Some(f)] = [xs[0], xs[7], xs[9], xs[11], xs[18]] else { return false };
    let base = a.max(f);
    // A tapering white nose or the two bright rims beside a darker
    // island. Measure against both adjacent paths, 1.8 m either side.
    if mid > 181. && mid > base + 15. && b.min(e) > base + 8. { return true; }
    [4, 5].into_iter().any(|k| matches!((xs[9 - k], xs[9 + k]),
        (Some(l), Some(r)) if l.min(r) > 168_f32.max(base.max(mid) + 6.)))
}

struct Profile {
    votes: Vec<u8>,
    lines: Vec<f64>,
}

#[derive(Clone, Copy)]
struct Row {
    start: f64,
    pitch: f64,
    count: u32,
}

impl Profile {
    fn new(photo: &Photo, p: P, along: P, sign: f64) -> Self {
        let left = along.perp();
        let mut votes = vec![0; (HALF * 2 + 1) as usize];
        let mut paint = vec![];
        for i in 0..=88 {
            let d = 11. + f64::from(i) * 0.25;
            let at = p + along * (d * sign);
            if i % 8 == 0 && (13. ..=25.).contains(&d) {
                paint.push(dividers(photo, at, along, 70.));
            }
            let cross: Vec<_> = (-HALF - 9..=HALF + 9)
                .map(|k| grey(photo, at + left * (f64::from(k) / SCALE))).collect();
            for (xs, v) in cross.windows(19).zip(&mut votes) { *v += u8::from(island(xs)); }
        }
        // Require at least four metres of support for each edge line.
        let mut lines = vec![];
        for x in paint.iter().flatten() {
            let near: Vec<_> = paint.iter().filter_map(|xs| xs.iter().find(|y| (y.left - x.left).abs() < 0.5)).collect();
            if near.len() < 3 { continue; }
            let y = near.iter().map(|l| l.left).sum::<f64>() / near.len() as f64;
            if lines.iter().all(|&t: &f64| (t - y).abs() > 0.6) { lines.push(y); }
        }
        Self { votes, lines }
    }

    fn support(&self, y: f64) -> Option<f64> {
        let i = usize::try_from((y * SCALE).round() as i32 + HALF).ok()?;
        let [a, b, c] = self.votes.get(i.checked_sub(1)?..=i + 1)? else { return None };
        let votes = (f64::from(*a) + 2. * f64::from(*b) + f64::from(*c)) / 4.;
        // Require over two metres on every boundary. A long, bright
        // stripe must never compensate for a missing neighbour.
        (votes >= 9.).then(|| votes.sqrt())
    }

    fn fit(&self, a: f64, b: f64, count: u32) -> Option<Row> {
        let mut best = None;
        let mut score = 0.;
        // The outside stripe sits inboard of the equivalent end
        // island. Allow different shoulder widths on the two edges.
        for i in 3..=14 {
            for j in 3..=14 {
                let start = a - f64::from(i) * 0.1;
                let pitch = (b + f64::from(j) * 0.1 - start) / f64::from(count);
                if !(4.2..=6.).contains(&pitch) { continue; }
                let hits: Option<f64> = (1..count).map(|k| self.support(start + pitch * f64::from(k))).sum();
                if let Some(value) = hits.filter(|v| *v > score) {
                    score = value;
                    best = Some(Row { start, pitch, count });
                }
            }
        }
        best
    }

    fn rows(&self, gap: f64) -> Vec<Row> {
        let mut rows = vec![];
        for &a in self.lines.iter().filter(|&&y| y < -gap * 0.55) {
            for &b in self.lines.iter().filter(|&&y| y > gap * 0.55) {
                if !(0.74 * gap..=1.53 * gap).contains(&((b - a) * 0.5)) { continue; }
                rows.extend((5..=12).filter_map(|n| self.fit(a, b, n)));
            }
        }
        rows
    }
}

// A lane stripe is bright in the middle. A raised median has a shaded
// spine between two bright edges. Test the 16 m beyond the other noses.
// Allow 1.6 m of initial offset and a bend of up to 0.2 m per metre.
fn marks(xs: &[Option<f32>]) -> bool {
    let [Some(a), Some(l0), Some(l1), Some(mid), Some(r0), Some(r1), Some(b)]
        = [xs[0], xs[4], xs[5], xs[8], xs[11], xs[12], xs[16]] else { return false };
    let l = l0.max(l1);
    let r = r0.max(r1);
    l.min(r) > mid + 14. && l.max(r) > 177. && (l > a + 7. || r > b + 7.)
}

fn fit(photo: &Photo, p: P, along: P) -> Option<(P, P)> {
    let left = along.perp();
    let mut masks = [[false; 49]; 32];
    for (k, mask) in masks.iter_mut().enumerate() {
        let at = p + along * (31. + k as f64 * 0.5);
        let cross: Vec<_> = (-32..=32).map(|i| grey(photo, at + left * (f64::from(i) / SCALE))).collect();
        for (hit, xs) in mask.iter_mut().zip(cross.windows(17)) { *hit = marks(xs); }
    }
    let mut best = (0, i32::MIN, 0, 0);
    for offset in -8_i32..=8 {
        for slope in -10_i32..=10 {
            let count = masks.iter().enumerate().filter(|(k, mask)| {
                let i = 24 + offset + (f64::from(slope) * 0.05 * *k as f64).round() as i32;
                mask[i as usize]
            }).count();
            best = best.max((count, -offset.abs() - slope.abs(), offset, slope));
        }
    }
    let (hits, _, offset, slope) = best;
    (hits >= 20).then_some((p + along * 31. + left * (f64::from(offset) / SCALE),
                            along + left * (f64::from(slope) * 0.02)))
}

/// Near and far points of the divider outside a confirmed toll bank.
/// Follow the fitted direction only while both rims remain visible.
/// Allow short gaps at shadows or a sign on the divider.
pub fn median(photo: &Photo, p: P, along: P) -> Option<[P; 2]> {
    let (start, dir) = fit(photo, p, along)?;
    let mut last = 0;
    for i in 0..=58 {
        let at = start + dir * (f64::from(i) * 0.5);
        let cross: Vec<_> = (-10..=10).map(|k| grey(photo, at + along.perp() * (f64::from(k) / SCALE))).collect();
        if cross.windows(17).any(marks) { last = i; }
        if i >= 32 && i - last >= 5 { break; }
    }
    (last >= 20).then_some([start, start + dir * (f64::from(last) * 0.5)])
}

pub(super) fn divided(photo: &Photo, roof: &Polygon, ways: [(P, P); 2], origin: P, along: P, gap: f64) -> Option<[Channels; 2]> {
    let [before, after] = [-1., 1.].map(|s| Profile::new(photo, origin, along, s).rows(gap));
    let mut found = None;
    for a in before {
        for b in &after {
            let n = a.count;
            if n != b.count || (a.pitch - b.pitch).abs() > 0.18 { continue; }
            let pitch = (a.pitch + b.pitch) * 0.5;
            let start = (a.start + b.start) * 0.5;
            // The two island profiles are centred about 42 m apart.
            let shift = b.start - a.start + (b.pitch - a.pitch) * f64::from(n) / 2.;
            if shift.abs() > 3.6 { continue; }
            let axis = (along + along.perp() * (shift / 42.)).normalize();
            for k in 2..=n - 2 {
                let split = origin + along.perp() * (start + pitch * f64::from(k));
                if fit(photo, split, -axis).is_none() || fit(photo, split, axis).is_none() { continue; }
                let banks = [(k, axis), (n - k, -axis)].map(|(count, along)| {
                    let centre = split - along.perp() * (pitch * f64::from(count) * 0.5);
                    Channels { centre, along, count, pitch }
                });
                let valid = banks.iter().zip(ways).all(|(row, (p, u))| {
                    let half = (f64::from(row.count) - 1.) * pitch * 0.5;
                    let d = row.along.perp() * half;
                    u.dot(row.along) > 0.98 && roof.contains(row.centre - d) && roof.contains(row.centre + d)
                        && (p - row.centre).dot(row.along.perp()).abs() <= half + pitch * 0.75
                });
                if !valid { continue; }
                if found.is_some() { return None; }
                found = Some(banks);
            }
        }
    }
    found
}
