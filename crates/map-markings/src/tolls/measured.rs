//! Match aerial detections to the dividers of a known bank, separately
//! before and after the canopy. Unobserved lengths retain inferred guides.
use crate::{Evidence, Ink, Marking, Material, Track};
use map_core::{Photo, Road};

#[derive(Clone, Copy)]
pub struct Stroke {
    pub start: f64,
    pub end: f64,
    pub left: f64,
    pub ink: Ink,
    pub rgb: u32,
}

/// Colour evidence takes precedence on the measured interval only.
/// Preserve the monochrome strokes on either side, including their gaps.
pub fn overlay(strokes: &mut Vec<Stroke>, guide: Stroke) {
    let mut after = vec![];
    for s in strokes.iter_mut() {
        if s.end > guide.end { after.push(Stroke { start: s.start.max(guide.end), ..*s }); }
        s.end = s.end.min(guide.start);
    }
    strokes.retain(|s| s.end > s.start);
    strokes.push(guide);
    strokes.extend(after);
}

struct Hit {
    d: f64,
    left: f64,
    yellow: bool,
    score: f64,
}

fn strokes(hits: &[Hit]) -> Vec<Stroke> {
    let mut runs = vec![];
    for group in hits.chunk_by(|a, b| b.d - a.d < 1.1 && (a.left - b.left).abs() <= 0.32 && a.yellow == b.yellow) {
        if group.len() < 2 { continue; }
        let first = &group[0];
        let last = &group[group.len() - 1];
        let left = group.iter().map(|p| p.left).sum::<f64>() / group.len() as f64;
        // A diagonal or a merge is not a stripe between two parallel lanes.
        if group.iter().any(|p| (p.left - left).abs() > 0.35) { continue; }
        let material = if first.yellow { Material::PaintYellow } else { Material::PaintWhite };
        let confidence = group.iter().map(|p| p.score).fold(1., f64::min);
        runs.push(Stroke {
            start: first.d - 0.5, end: last.d + 0.5, left, rgb: 0,
            ink: Ink { kind: Marking::Lane, material, evidence: Evidence::Detected, confidence, deck: None },
        });
    }
    // An isolated glint, including on a cabin roof, cannot displace paint.
    if runs.len() == 1 && runs[0].end - runs[0].start < 4. { runs.clear(); }
    runs
}

pub fn lines(photo: &Photo, track: &Track, road: &Road, gate: f64, sign: f64, [near, far]: [f64; 2]) -> Vec<Vec<Stroke>> {
    let mut hits: Vec<Vec<Hit>> = (1..road.lanes).map(|_| vec![]).collect();
    let pitch = road.width / f64::from(road.lanes);
    let mut d = near.max(14.).ceil() + 0.5;
    while d < far && !hits.is_empty() {
        let s = gate + sign * d;
        let centre = track.at(s, 0.);
        let scale = super::scale(track, s);
        let stripes = map_core::toll_photo::dividers(photo, centre, track.along(s), road.width * scale);
        for (k, row) in hits.iter_mut().enumerate() {
            let centre = road.width * 0.5 - (k + 1) as f64 * pitch;
            let mut candidates = stripes.iter().filter(|h| h.confidence >= 0.95 && (h.left / scale - centre).abs() < pitch * 0.23);
            let Some(h) = candidates.next() else { continue };
            // Paired lines around an island have separate geometry.
            if candidates.next().is_some() { continue; }
            row.push(Hit { d, left: h.left / scale, yellow: h.yellow, score: h.confidence });
        }
        d += 1.;
    }
    hits.iter().map(|row| strokes(row)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn measured_strokes_keep_the_gaps_colour_and_weakest_score() {
        let mut hits: Vec<_> = [1,2,5,9,10,11].into_iter().map(|d| Hit {
            d: f64::from(d) + 0.5, left: 1.2, yellow: d > 8, score: 0.99,
        }).collect();
        assert!(strokes(&hits[..3]).is_empty());
        hits[4].score = 0.965;
        let found = strokes(&hits);
        assert_eq!(found.len(), 2);
        assert_eq!((found[0].start, found[0].end, found[0].ink.material), (1., 3., Material::PaintWhite));
        assert_eq!((found[1].start, found[1].end, found[1].ink.material), (9., 12., Material::PaintYellow));
        assert_eq!(found[1].ink.confidence, 0.965);
    }
}
