//! White tapers on a divided forecourt. The entrance may have just one
//! internal island. Measure it in the same row as the opposing exit,
//! independently on each side of the roof.
use map_core::{Photo, TollFan, TollNose, P};

/// A worn centre or a small dark insert need not split a broad marking.
/// Ignore isolated parallel lines, the raised rims and missing pixels.
fn width(sample: impl Fn(i32) -> Option<f32>) -> Option<f64> {
    let edge = |s| -> Option<f32> {
        let mut total = 0.;
        for i in 16..=20 { total += sample(i * s)?; }
        Some(total / 5.)
    };
    let white = (edge(-1)?.max(edge(1)?) + 17.).max(179.);
    let (mut first, mut last, mut count) = (15, -15, 0);
    for k in -14..=14 {
        if sample(k)? >= white {
            first = first.min(k);
            last = k;
            count += 1;
        }
    }
    if last - first + 1 - count > 6 || i32::abs(last + first) > 16 { return Some(0.); }
    Some(f64::from(count) * 0.1)
}

#[derive(Clone, Copy)]
struct Fit {
    start: f64,
    end: f64,
    half: f64,
    support: f64,
    score: f64,
}

fn fit(rows: &[Option<f64>; 77]) -> Option<Fit> {
    let mean = |r: &[Option<f64>]| r.iter().copied().sum::<Option<f64>>().map(|s| s / r.len() as f64);
    let mut best: Option<Fit> = None;
    for i in 12..=50 {
        if rows[i].is_none_or(|w| w < 0.8) { continue; }
        let Some(base) = mean(&rows[i..i + 4]) else { continue };
        if !(1. ..=2.5).contains(&base) { continue; }
        let Some(before) = mean(&rows[i - 6..i]) else { continue };
        for n in (10..=28).step_by(2) {
            let end = i + n;
            let Some(after) = rows.get(end..end + 4).and_then(mean) else { continue };
            if after > 0.65 { continue; }
            let Some(tip) = mean(&rows[end - 4..end]) else { continue };
            if !(0.14..=1.1).contains(&tip) || base - tip <= 0.54 { continue; }
            if rows[i..end].iter().any(Option::is_none) { continue; }
            let mut hits = 0;
            for (k, &w) in rows[i..end].iter().enumerate() {
                let expected = base + (0.22 - base) * k as f64 / (n - 1) as f64;
                if w.is_some_and(|x| x > 0.05 && (x - expected).abs() <= 0.55) { hits += 1; }
            }
            let support = f64::from(hits) / n as f64;
            if support < 0.68 { continue; }
            // Prefer the full taper, starting where the concrete ends.
            let score = support + 0.025 * n as f64 + 0.15 * base + 0.4 * (1. - before / base).max(0.);
            if best.is_none_or(|b| b.score < score) {
                best = Some(Fit { start: 8. + i as f64 * 0.5, end: 8. + end as f64 * 0.5, half: base * 0.5, support, score });
            }
        }
    }
    best
}

fn sample(photo: &Photo, from: P, along: P) -> Option<Fit> {
    // Stations at half-metre intervals from 8 to 46 metres.
    let rows = std::array::from_fn(|i| {
        let p = from + along * (8. + i as f64 * 0.5);
        width(|k| {
            let [r, g, b] = photo.at(p + along.perp() * (f64::from(k) * 0.1))?;
            Some(r.min(g).min(b))
        })
    });
    fit(&rows)
}

// The two banks already passed the full divider, median and edge tests.
// A row needs three tapers, each corroborated by a neighbour. Both sides
// of the median can have staggered islands, especially ahead of a fork.
pub(super) fn measure(photo: &Photo, fans: &mut [TollFan; 2]) {
    for sign in [-1., 1.] {
        let along = fans[0].along * sign;
        let mut row = vec![];
        for (i, f) in fans.iter().enumerate() {
            for k in 1..f.channels {
                let from = f.centre + f.along.perp() * ((f64::from(f.channels) * 0.5 - f64::from(k)) * f.pitch);
                if let Some(taper) = sample(photo, from, along) { row.push((i, k, taper)); }
            }
        }
        let confirmed: Vec<_> = row.iter().filter(|(_, _, taper)| {
            row.iter().filter(|(_, _, t)| (t.start - taper.start).abs() <= 4. && (t.end - taper.end).abs() <= 6.).count() >= 2
        }).collect();
        if confirmed.len() < 3 { continue; }
        for &(i, divider, taper) in confirmed {
            let f = &mut fans[i];
            let side = if i == 0 { sign } else { -sign };
            f.noses.push(TollNose {
                divider, start: side * taper.start, end: side * taper.end,
                half_width: taper.half.min((f.pitch - 3.) * 0.5), confidence: taper.support,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_worn_taper_needs_a_wide_base_a_narrow_tip_and_open_pavement() {
        let mut rows = std::array::from_fn(|i| {
            let d = 8. + i as f64 / 2.;
            let half = if (21. ..31.).contains(&d) { (31. - d) * 0.1 } else { 0. };
            width(|k| {
                let y = f64::from(k).abs() * 0.1;
                let insert = (22. ..23.).contains(&d) && y < 0.21;
                Some(if y < half && !insert { 234. } else { 135. })
            })
        });
        let n = fit(&rows).expect("short dark insert in the paint");
        assert!((n.start - 21.).abs() <= 0.5 && (n.end - 31.).abs() <= 1.5);
        rows[36..49].fill(None);
        assert!(fit(&rows).is_none(), "no interpolation across missing imagery");
        assert!(fit(&[Some(1.65); 77]).is_none(), "constant width trailer");
        assert_eq!(width(|k| Some(if (7..=9).contains(&k.abs()) { 230. } else { 150. })), Some(0.));
    }
}
