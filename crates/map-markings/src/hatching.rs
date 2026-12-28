//! White diagonal bars in a painted median or where the carriageways split.
use crate::canvas::{Canvas, Ink};
use crate::photo::{metres, Patch, STEP};
use crate::{track::Spot, Scene};
use map_core::{geom, Evidence, Marking, Material, Structure, P};

const REACH: f64 = 17.;

/// Every bar must cross the middle. Read this single column before
/// sampling the full width along kilometres of ordinary road.
fn candidates(photo: &map_core::Photo, frame: Spot) -> bool {
    const ROWS: usize = 2 * (REACH / STEP) as usize + 1;
    let light = |i| photo.at(frame.point(metres(i, ROWS), 0.)).map_or(0., |[r, g, b]| r.min(g).min(b));
    let mut next = 20;
    let mut count = 0;
    for row in 20..ROWS - 20 {
        if row < next { continue; }
        let base = light(row - 11).max(light(row + 11));
        if base >= 60. && light(row) - base >= 38. {
            count += 1;
            if count == 4 { return true; }
            next = row + 18;
        }
    }
    false
}

/// Ends of parallel bars in a patch centred on the median, in metres.
fn bars(patch: &Patch) -> Vec<[P; 2]> {
    let white = patch.map(|[r, g, b]| r.min(g).min(b));
    let middle = P::new((patch.rows / 2) as f64, (patch.cols / 2) as f64);
    let mut best = vec![];
    let mut score = 0.;
    // Each candidate must cross the middle and have asphalt on both sides.
    // A row of parked cars or the bars of a zebra won't share this slope.
    for slope in [-2., -1.75, -1.5, -1.25, -1., -0.75, 0.75, 1., 1.25, 1.5, 1.75, 2.] {
        let mut hits = vec![];
        for row in 20..patch.rows - 20 {
            let point = |x: i32| P::new(row as f64 + slope * f64::from(x), middle.y + f64::from(x));
            let contrast = |x| {
                let p = point(x);
                let at = |by: f64| white.between(p.x + by, p.y);
                // Sample 1.1 m before and after the bar on the same strip.
                if p.x < 11. || p.x + 11. >= patch.rows as f64 { return 0.; }
                let base = at(-11.).max(at(11.));
                if base < 60. { return 0.; }
                (at(0.) - base).min(100.)
            };
            if contrast(0) < 38. { continue; }
            let ends = [-1, 1].map(|sign| sign * (1..=22).take_while(|&k| contrast(sign * k) > 28.).count() as i32);
            if ends[1] - ends[0] < 11 { continue; }
            let strength: f32 = (ends[0]..=ends[1]).map(contrast).sum();
            hits.push((row, strength, ends.map(|x| (point(x) - middle) * STEP)));
        }
        // Keep the strongest response per bar. Require three or more
        // at a pitch of 1.8–4.5 m, regular to within 40 cm.
        hits.sort_by(|a, b| b.1.total_cmp(&a.1));
        let mut peaks = vec![];
        for hit in hits {
            if peaks.iter().all(|&(row, _, _)| hit.0.abs_diff(row) >= 18) { peaks.push(hit); }
        }
        peaks.sort_by_key(|p| p.0);
        for group in peaks.chunk_by(|a, b| b.0 - a.0 <= 45) {
            if group.len() < 3 { continue; }
            let pitch = (group.last().unwrap().0 - group[0].0) as f64 / (group.len() - 1) as f64;
            if group.windows(2).any(|w| ((w[1].0 - w[0].0) as f64 - pitch).abs() > 4.) { continue; }
            let strength: f32 = group.iter().map(|p| p.1).sum();
            if strength > score {
                score = strength;
                best = group.iter().map(|p| p.2).collect();
            }
        }
    }
    // Paint to a common pitch between two straight borders. A shadow
    // can shorten a measured bar without changing the shape of the gore.
    if best.is_empty() { return best; }
    let fit = |values: Vec<f64>| {
        crate::photo::grid::fit(&values.into_iter().enumerate().map(|(i, y)| (i as f64, y)).collect::<Vec<_>>())
    };
    let borders = [0, 1].map(|side| fit(best.iter().map(|line| line[side].y).collect()));
    let slope = (best[0][1].x - best[0][0].x) / (best[0][1].y - best[0][0].y);
    let (pitch, start) = fit(best.iter().map(|[a, _]| a.x - slope * a.y).collect());
    for (i, line) in best.iter_mut().enumerate() {
        *line = borders.map(|(rate, offset)| {
            let y = offset + rate * i as f64;
            P::new(start + pitch * i as f64 + slope * y, y)
        });
    }
    best
}

pub fn paint(scene: &Scene, canvas: &mut Canvas) {
    let Some(photo) = &scene.inputs.photo else { return };
    let mut medians = vec![];
    for arms in scene.junctions.arms.values().filter(|a| a.len() >= 3) {
        let candidates = |out| arms.iter().filter_map(move |&(i, start)| {
            let r = &scene.roads.roads[i];
            let t = scene.tracks[i].as_ref()?;
            if start != out || !r.oneway || r.roundabout || r.structure != Structure::Ground || t.length() < 18. { return None; }
            let at = |s| t.at(if start { s } else { t.length() - s }, 0.);
            Some((at(0.), at(16.)))
        });
        for (origin, a) in candidates(true) {
            if !scene.near(origin) { continue; }
            for (_, b) in candidates(false) {
                if !(4. ..12.).contains(&a.distance(b)) { continue; }
                let along = ((a + b) / 2. - origin).normalize_or_zero();
                let frame = Spot { at: origin + along * 8., along };
                let patch = Patch::of(photo, frame, [11., 3.]);
                draw(canvas, &mut medians, frame, &bars(&patch));
            }
        }
    }
    // A painted median need not split the road graph. Follow the border
    // between directions, looking past way ends so short ways can share
    // evidence. Away from a fork require at least four regular bars.
    for (i, road) in scene.roads.roads.iter().enumerate() {
        if road.structure != Structure::Ground || road.roundabout || road.unpaved || crate::rules::access(road) { continue; }
        let (Some(track), Some(divider)) = (&scene.tracks[i], crate::lines::middle(road)) else { continue };
        let left = crate::lines::borders(road)[divider as usize];
        let count = (track.length() / 18.).ceil();
        for k in 0..count as usize {
            let station = (k as f64 + 0.5) * track.length() / count;
            let frame = Spot { at: track.at(station, left), along: track.along(station) };
            if !scene.near(frame.at) || !candidates(photo, frame) { continue; }
            let patch = Patch::of(photo, frame, [REACH, 3.]);
            let lines = bars(&patch);
            if lines.len() >= 4 { draw(canvas, &mut medians, frame, &lines); }
        }
    }
    // Overlapping windows must finish the borders before we reserve
    // space for the fit error against the longitudinal ridge detector.
    for median in medians { canvas.block(None, median.buffer(0.35)); }
}

fn draw(canvas: &mut Canvas, medians: &mut Vec<map_core::Shape>, frame: Spot, lines: &[[P; 2]]) {
    let ink = Ink { deck: None, material: Material::PaintWhite, kind: Marking::Hatch, evidence: Evidence::Detected, confidence: 0.8 };
    let stroke = |canvas: &mut Canvas, path: [P; 2], width| {
        for p in geom::stroke(&path, width, geom::Cap::Butt).0 { canvas.put(ink, p, 0.65); }
    };
    let path = |line: &[P; 2]| line.map(|p| frame.point(p.x, p.y));
    for line in lines { stroke(canvas, path(line), 0.5); }
    // The road's ordinary divider must not run through the open gaps.
    for pair in lines.windows(2) {
        let [a, b] = path(&pair[0]);
        let [c, d] = path(&pair[1]);
        stroke(canvas, [a, c], 0.14);
        stroke(canvas, [b, d], 0.14);
    }
    if let (Some(first), Some(last)) = (lines.first(), lines.last()) {
        let [a, b] = path(first);
        let [c, d] = path(last);
        let median = map_core::Shape::from(map_core::Polygon::new(vec![vec![a, b, d, c]]));
        canvas.block(None, median.clone());
        medians.push(median);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_regular_diagonal_bars_mark_a_median() {
        let scan = |slope: f64, centres: &[f64]| {
            let patch = Patch::sample([11., 3.], |along, left| {
                let paint = left.abs() < 1. && centres.iter().any(|c| (along + slope * left - c).abs() < 0.4);
                Some([if paint { 220. } else { 135. }; 3])
            });
            bars(&patch)
        };
        for slope in [-1.5, 1.5] {
            let found = scan(slope, &[-6., -3., 0., 3.]);
            assert_eq!(found.len(), 4);
            for [a, b] in found {
                assert!(a.y < -0.7 && b.y > 0.7);
                assert!(((b.x - a.x) / (b.y - a.y) + slope).abs() < 0.3);
            }
        }
        assert!(scan(0., &[-3., 0., 3.]).is_empty());
        assert!(scan(1.5, &[-4., 0., 2.]).is_empty());
    }
}
