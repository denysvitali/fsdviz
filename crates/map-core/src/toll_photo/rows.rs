//! Repeated islands under a single toll canopy. Use both sides of the
//! roof and the longitudinal paint classifier before filling in a pair
//! of missing channel counts.
use super::{dividers, Photo, P};
use crate::{Feature, Polygon, TollEdges};

/// Both links can describe the single lane that continues beyond the
/// plaza. Preserve those lanes. Only the apron may fan out, and only on
/// independent evidence from both ends of both banks. A count on just
/// one side, a width or a lane assignment makes that interpretation unsafe.
pub fn single_approaches(ways: [&Feature; 2]) -> bool {
    let counts = ways.map(|w| w.tag("lanes").map(str::trim));
    if counts == [Some("1"); 2] {
        if !ways.iter().all(|w| matches!(w.tag("highway"), Some("motorway_link" | "trunk_link"))
            && w.is("oneway", "yes") && w.tag("maxspeed").and_then(|v| v.trim().parse::<u32>().ok()).is_some_and(|v| (1..=50).contains(&v))) {
            return false;
        }
    } else if counts != [None; 2] { return false; }
    ways.iter().all(|w| {
        !w.tags.keys().any(|k| k != "lanes" && k.split(':').any(|s| s == "lanes" || s == "width"))
            && w.tag("est_width").is_none() && !w.is("lane_markings", "no")
            && matches!(w.tag("toll"), None | Some("yes")) && !matches!(w.tag("access"), Some("private" | "no"))
    })
}

/// Centres of wide white patches against darker asphalt. The offsets
/// are positive to the left. Supply the distance to the eave on each
/// side and the directions to inspect along the road (−1 or 1).
pub fn islands(photo: &Photo, centre: P, along: P, reach: [f64; 2], sides: &[f64]) -> Vec<f64> {
    scan(photo, centre, along, reach, sides, 15)
}

fn scan(photo: &Photo, centre: P, along: P, reach: [f64; 2], sides: &[f64], near: i32) -> Vec<f64> {
    if !centre.is_finite() || !along.is_normalized() || sides.is_empty()
        || !reach.iter().all(|&r| (0. ..=crate::MARGIN).contains(&r)) { return vec![]; }
    let mut peaks = vec![];
    let left = along.perp();
    // On just one side a short outer tip can fall between samples when
    // the inferred gate is a metre farther into the canopy.
    let (per_metre, minimum) = if sides.len() == 1 { (4, 8) } else { (2, 5) };
    for k in -(reach[1] * 5.).floor() as i32..=(reach[0] * 5.).floor() as i32 {
        let y = f64::from(k) * 0.2;
        let mut score = 0;
        for d in near * per_metre..=45 * per_metre {
            for &sign in sides {
                let p = centre + left * y + along * (f64::from(d) / f64::from(per_metre) * sign);
                let value = |x| photo.at(p + left * x).map(|[r, g, b]| r.min(g).min(b));
                let Some(middle) = value(0.) else { continue };
                if middle < 185. { continue; }
                let (Some(a), Some(b)) = (value(1.6), value(-1.6)) else { continue };
                let base = a.max(b);
                if middle < base + 20. { continue; }
                let (Some(l), Some(r)) = (value(-0.4), value(0.4)) else { continue };
                if l.min(r) >= base + 12. { score += 1; }
            }
        }
        if score >= minimum { peaks.push((score, y)); }
    }
    peaks.sort_by_key(|v| std::cmp::Reverse(v.0));
    let mut out = vec![];
    for (_, y) in peaks {
        if out.iter().all(|&x: &f64| (x - y).abs() > 2.8) { out.push(y); }
    }
    out.sort_by(f64::total_cmp);
    out
}

/// A measured row of channels in one direction.
#[derive(Clone, Copy, Debug)]
pub struct Channels {
    pub centre: P,
    pub along: P,
    pub count: u32,
    pub pitch: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Pair {
    pub banks: [Channels; 2],
    pub edges: TollEdges,
}

/// Require the two painted approaches to agree at *every* boundary.
/// A large roof may also span offices, shoulders or a bypass. Neither
/// the eaves nor the distance between roads can supply a count alone.
pub fn paired(photo: &Photo, roof: &Polygon, ways: [(P, P); 2]) -> Option<Pair> {
    let [(p, a), (q, b)] = ways;
    if !(p.is_finite() && q.is_finite() && a.is_normalized() && b.is_normalized()) || a.dot(b) > -0.98 { return None; }
    let ring = roof.rings.first()?;
    let edge = ring.iter().zip(ring.iter().cycle().skip(1)).map(|(&u, &v)| v - u)
        .max_by(|u, v| u.length_squared().total_cmp(&v.length_squared()))?.try_normalize()?;
    let left = edge * edge.dot(a.perp()).signum();
    let along = -left.perp();
    let gap = (q - p).dot(left);
    if a.dot(along).min(-b.dot(along)) < 0.98 || !(12. ..=36.).contains(&gap)
        || (q - p).dot(along).abs() > 6. { return None; }
    let origin = (p + q) / 2.;
    if let Some(banks) = enclosed(photo, roof, ways, origin, along, gap) {
        return Some(Pair { banks, edges: TollEdges::Both });
    }
    let banks = super::curbs::divided(photo, roof, ways, origin, along, gap)?;
    Some(Pair { banks, edges: TollEdges::Median })
}

fn enclosed(photo: &Photo, roof: &Polygon, [(p, _), (q, _)]: [(P, P); 2], origin: P, along: P, gap: f64) -> Option<[Channels; 2]> {
    let left = along.perp();
    let reach = [gap * 1.45; 2];
    // At a compact plaza a short tip can start just twelve metres
    // from the roof midpoint. Require the opposite tip as well.
    let [before, after] = [-1., 1.].map(|s| scan(photo, origin, along, reach, &[s], 12));
    let peaks: Vec<_> = before.into_iter().filter_map(|y| {
        let z = after.iter().find(|&&z| (z - y).abs() < 1.25)?;
        Some((y + z) * 0.5)
    }).collect();
    let [first, second] = layout(&peaks, gap)?;
    let banks = [(p, first, along), (q, second, -along)].map(|(at, row, along)| {
        Channels { centre: at + left * (row.mid - (at - origin).dot(left)), along, count: row.n as u32, pitch: row.pitch }
    });
    for bank in &banks {
        let half = bank.pitch * (f64::from(bank.count) - 1.) / 2.;
        if !roof.contains(bank.centre + left * half) || !roof.contains(bank.centre - left * half) { return None; }
    }
    // Confirm internal lines on both carriageways. A median line can
    // persist through a bare two-way road long after the booths go.
    let split = first.n;
    let n = split + second.n;
    let width = first.pitch * n as f64;
    let middle = first.mid + first.pitch * second.n as f64 / 2.;
    // A tapered white island can itself look like paint at its tip.
    // Require support over four metres on a single approach, so two
    // short tips on opposite sides cannot confirm one another.
    let mut supported = vec![false; n - 1];
    for sign in [-1., 1.] {
        let mut starts = vec![None; n - 1];
        for d in (29..=45).step_by(2) {
            let at = origin + left * middle + along * (sign * f64::from(d));
            let lines = dividers(photo, at, along, width);
            for (i, start) in starts.iter_mut().enumerate() {
                let y = (i + 1) as f64 * first.pitch - width / 2.;
                if lines.iter().any(|l| (l.left - y).abs() < 0.95) {
                    supported[i] |= d - *start.get_or_insert(d) >= 4;
                }
            }
        }
    }
    let hits = |seen: &[bool]| seen.iter().filter(|&&s| s).count();
    let (u, v) = (hits(&supported[..split - 1]), hits(&supported[split..]));
    (u > 0 && v > 0 && u + v >= 3.max(n / 3)).then_some(banks)
}

#[derive(Clone, Copy)]
struct Row {
    n: usize,
    mid: f64,
    pitch: f64,
}

fn layout(peaks: &[f64], gap: f64) -> Option<[Row; 2]> {
    let mut found = None;
    for strip in peaks.chunk_by(|a, b| (3.8..=6.25).contains(&(b - a))) {
        if !(7..=13).contains(&strip.len()) { continue; }
        let n = strip.len() - 1;
        let x = |i: usize| i as f64 - n as f64 / 2.;
        let mid = strip.iter().sum::<f64>() / strip.len() as f64;
        let pitch = strip.iter().enumerate().map(|(i, &p)| x(i) * (p - mid)).sum::<f64>()
            / (0..=n).map(|i| x(i).powi(2)).sum::<f64>();
        if !(4. ..=6.).contains(&pitch)
            || strip.iter().enumerate().any(|(i, &p)| (p - mid - pitch * x(i)).abs() > 0.13 * pitch) { continue; }
        for k in 3..=n - 3 {
            let first = Row { n: k, mid: mid - pitch * (n - k) as f64 / 2., pitch };
            let second = Row { n: n - k, mid: mid + pitch * k as f64 / 2., pitch };
            if (first.mid + gap / 2.).abs().max((second.mid - gap / 2.).abs()) > 0.42 * pitch { continue; }
            if found.is_some() { return None; }
            found = Some([first, second]);
        }
    }
    found
}
