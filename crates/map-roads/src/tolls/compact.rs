//! Short payment aprons. At some stops the only visible part of the
//! painted islands is the last few metres next to the entrance eave.
//! Require both ends of the row as well as trained divider detections.
use map_core::{toll_photo, Photo, P};

#[derive(Clone, Copy)]
struct Trace {
    y: f64,
    paint: usize,
    edge: bool,
}

fn traces(photo: &Photo, origin: P, along: P, reach: [f64; 2]) -> Vec<Trace> {
    let left = along.perp();
    let mut candidates = vec![];
    let [a, b] = reach.map(|r| (5. * r).floor() as i32);
    for j in -b..=a {
        let y = f64::from(j) * 0.2;
        let mut paint = 0;
        let mut verge = 0;
        for k in 16..=56 {
            let p = origin + left * y - along * (f64::from(k) * 0.25);
            let value = |x| photo.at(p + left * x).map(|[r, g, b]| r.min(g).min(b));
            let (Some(c), Some(l), Some(r)) = (value(0.), value(-1.), value(1.)) else { continue };
            // Omit saturated highlights on waiting vehicles.
            if (174. ..233.).contains(&c) && c > l.max(r) + 5. && c > 0.5 * (l + r) + 10. { paint += 1; }
            // A sustained transition to a grassy verge can delimit the
            // apron where there is no stripe outside the last channel.
            let sign = y.signum();
            if let (Some(inside), Some([r, g, b])) = (value(-sign * 0.9), photo.at(p + left * (sign * 1.2))) {
                if inside > 154. && inside > r.min(g).min(b) + 22. && g > b + 7. && g > r + 3. { verge += 1; }
            }
        }
        if paint >= 17 || verge >= 30 { candidates.push(Trace { y, paint, edge: verge >= 30 || paint >= 31 }); }
    }
    candidates.sort_by_key(|t| std::cmp::Reverse((t.edge, t.paint)));
    let mut peaks = vec![];
    for t in candidates {
        if peaks.iter().all(|p: &Trace| (p.y - t.y).abs() > 1.5) { peaks.push(t); }
    }
    peaks.sort_by(|a, b| a.y.total_cmp(&b.y));
    peaks
}

/// The outer two internal dividers fix the span. Accept only a unique
/// channel count with repeated support across it, including classifier
/// responses on independently sampled longitudinal paint.
pub(super) fn row(photo: &Photo, origin: P, along: P, reach: [f64; 2], lanes: u32) -> Option<(f64, u32, f64)> {
    let peaks = traces(photo, origin, along, reach);
    if peaks.len() < 6 { return None; }
    let guides: Vec<_> = (14..=24).step_by(2).map(|d| {
        toll_photo::dividers(photo, origin - along * f64::from(d) * 0.5, along, 2. * reach[0].max(reach[1]))
    }).collect();
    let edge = |y: f64| peaks.iter().any(|t| t.edge && (t.y - y).abs() <= 1.8);
    let mut found = None;
    for a in peaks.iter().filter(|t| t.paint >= 17 && t.y < 0.) {
        for b in peaks.iter().filter(|t| t.paint >= 17 && t.y > 0.) {
            for count in (lanes + 1).max(5)..=lanes + 5 {
                let pitch = (b.y - a.y) / f64::from(count - 2);
                if !(4. ..=6.).contains(&pitch) || pitch - a.y > reach[1] || b.y + pitch > reach[0]
                    || !edge(a.y - pitch) || !edge(b.y + pitch) { continue; }
                let mut painted = 0;
                let mut confirmed = 0;
                for i in 0..count - 1 {
                    let y = a.y + f64::from(i) * pitch;
                    if !peaks.iter().any(|t| t.paint >= 17 && (t.y - y).abs() < 1.) { continue; }
                    painted += 1;
                    if guides.iter().filter(|lines| lines.iter().any(|l| (l.left - y).abs() < 0.65)).count() >= 2 { confirmed += 1; }
                }
                if painted * 3 < (count - 1) * 2 || painted < 4 || confirmed < 2 { continue; }
                if found.is_some() { return None; }
                found = Some(((a.y + b.y) * 0.5, count, pitch));
            }
        }
    }
    found
}
