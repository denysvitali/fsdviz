//! White diagonal bars in a painted median or where the carriageways split.
use crate::canvas::{Canvas, Ink};
use crate::photo::{metres, Patch, STEP};
use crate::{track::Spot, Scene};
use map_core::{geom, Evidence, Marking, Material, Structure, P};

const REACH: f64 = 17.;

/// Every bar must cross the middle. Read this single column before
/// sampling the full width along kilometres of ordinary road.
fn candidates(photo: &map_core::Photo, frame: Spot, threshold: f32) -> bool {
    const ROWS: usize = 2 * (REACH / STEP) as usize + 1;
    let light = |i| photo.at(frame.point(metres(i, ROWS), 0.)).map_or(0., |[r, g, b]| r.min(g).min(b));
    let mut next = 20;
    let mut count = 0;
    for row in 20..ROWS - 20 {
        if row < next { continue; }
        let base = light(row - 11).max(light(row + 11));
        if base >= 60. && light(row) - base >= threshold {
            count += 1;
            if count == 4 { return true; }
            next = row + 18;
        }
    }
    false
}

/// Keep the strongest response per stroke. Its neighbours must have the
/// same pitch to within 40 cm.
fn regular<T: Copy>(mut hits: Vec<(usize, f32, T)>, max_pitch: usize, score: &mut f32, best: &mut Vec<T>) {
    hits.sort_by(|a, b| b.1.total_cmp(&a.1));
    let mut peaks = vec![];
    for hit in hits {
        if peaks.iter().all(|&(row, _, _)| hit.0.abs_diff(row) >= 18) { peaks.push(hit); }
    }
    peaks.sort_by_key(|p| p.0);
    for group in peaks.chunk_by(|a, b| b.0 - a.0 <= max_pitch) {
        if group.len() < 3 { continue; }
        let pitch = (group.last().unwrap().0 - group[0].0) as f64 / (group.len() - 1) as f64;
        if group.windows(2).any(|w| ((w[1].0 - w[0].0) as f64 - pitch).abs() > 4.) { continue; }
        let strength: f32 = group.iter().map(|p| p.1).sum();
        if strength > *score {
            *score = strength;
            *best = group.iter().map(|p| p.2).collect();
        }
    }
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
        regular(hits, 45, &mut score, &mut best);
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

/// Look for a row of Vs. Both arms must be visible all the way from a
/// shared tip, with asphalt on either side. A string of dashes, a diagonal
/// shoulder hatch or two parallel lines cannot supply the second arm.
fn chevrons(patch: &Patch) -> (Vec<[P; 3]>, f64) {
    let white = patch.map(|[r, g, b]| r.min(g).min(b));
    let chroma = patch.map(|[r, g, b]| r.max(g).max(b) - r.min(g).min(b));
    let middle = P::new((patch.rows / 2) as f64, (patch.cols / 2) as f64);
    let mut best = vec![];
    let mut score = 0.;
    let contrast = |p: P| {
        if p.x < 11. || p.x + 11. >= patch.rows as f64 { return 0.; }
        let base = white.between(p.x - 11., p.y).max(white.between(p.x + 11., p.y));
        if base < 45. { return 0.; }
        (white.between(p.x, p.y) - base).min(100.)
    };
    // Lane tags and the centrelines need not agree to the decimetre.
    for shift in -15..=15 {
        let column = middle.y + f64::from(shift);
        let tips: Vec<_> = (20..patch.rows - 20).map(|r| P::new(r as f64, column)).filter(|&p| contrast(p) >= 18.).collect();
        if tips.len() < 3 { continue; }
        for slope in [-1.5, -1.25, -1., -0.8, -0.65, 0.65, 0.8, 1., 1.25, 1.5] {
            let mut hits = vec![];
            for &tip in &tips {
                let point = |x: i32| tip + P::new(slope * f64::from(x.abs()), f64::from(x));
                // Allow a single faded sample only if both of its
                // neighbours on the same wing are bright.
                let painted = |k| {
                    let c = contrast(point(k));
                    c > 13. || c > 6. && contrast(point(k - 1)) > 14. && contrast(point(k + 1)) > 14.
                };
                let ends = [-1, 1].map(|sign| sign * (1..=32).take_while(|&k| painted(sign * k)).count() as i32);
                if ends[0] > -8 || ends[1] < 8 { continue; }
                // A transverse bar is wide enough to fit a shallow V from
                // one edge to the other. Both wings must actually turn.
                if ends.iter().any(|&x| {
                    let p = point(x - x.signum());
                    contrast(p) < contrast(P::new(tip.x, p.y)) + 10.
                }) { continue; }
                // A thin coloured line can cross a white V. An arm
                // that is itself coloured belongs to a different marking.
                if ends.iter().any(|&end| {
                    let coloured = (1..=end.abs()).filter(|&k| {
                        let p = point(k * end.signum());
                        chroma.between(p.x, p.y) > 24.
                    }).count();
                    3 * coloured > end.unsigned_abs() as usize
                }) { continue; }
                // Prefer the centre of broad paint to its first bright row.
                let strength: f32 = (ends[0]..=ends[1]).map(|k| {
                    let p = point(k);
                    contrast(p) + contrast(p - 3. * P::X).min(contrast(p + 3. * P::X))
                }).sum();
                hits.push((tip.x as usize, strength, [ends[0], 0, ends[1]].map(|x| (point(x) - middle) * STEP)));
            }
            regular(hits, 60, &mut score, &mut best);
        }
    }
    // Measure the thickness perpendicular to the stroke, away from
    // the apex and edge lines. Use one robust width for the whole row.
    let mut widths = vec![];
    for &[a, tip, b] in &best {
        for end in [a, b] {
            let normal = (end - tip).normalize().perp();
            let p = middle + tip.lerp(end, 0.55) / STEP;
            let at = |i: f64| {
                let q = p + normal * i;
                white.between(q.x, q.y)
            };
            let half = (at(0.) + at(-8.).max(at(8.))) / 2.;
            let run = |sign: f64| (1..=7).take_while(|&k| at(sign * f64::from(k)) > half).count();
            widths.push((1 + run(-1.) + run(1.)) as f64 * STEP);
        }
    }
    (best, crate::photo::grid::median(&mut widths).clamp(0.3, 1.))
}

/// A single white band around the middle of a 10 m cross section. Measure
/// it at half contrast against the asphalt on both sides. In deep shade
/// white paint can have the same blue cast as the road.
fn band(row: &[[f32; 3]]) -> Option<[f64; 2]> {
    let asphalt = |start: usize| {
        let mut samples: [_; 14] = std::array::from_fn(|i| row[start + i]);
        samples.select_nth_unstable_by(4, |a, b| a[1].total_cmp(&b[1]));
        samples[4]
    };
    let (a, b) = (asphalt(0), asphalt(row.len() - 14));
    if a.iter().chain(&b).any(|&c| c < 40.) { return None; }
    let base = [0, 1, 2].map(|k| a[k].max(b[k]));
    let contrast = |i: usize| {
        let rgb = row[i];
        let ratio = [0, 1, 2].map(|k| rgb[k] / base[k]);
        let range = |v: [f32; 3]| (v[0].min(v[1]).min(v[2]), v[0].max(v[1]).max(v[2]));
        let (low, high) = range(rgb);
        let (dark, bright) = range(ratio);
        if high - low > 16. && bright > 1.25 * dark { return 0.; }
        range([0, 1, 2].map(|k| rgb[k] - base[k])).0
    };
    let middle = row.len() / 2;
    let peak = (middle - 8..=middle + 8).max_by(|&i, &j| contrast(i).total_cmp(&contrast(j)))?;
    let half = contrast(peak) / 2.;
    if half < 12. { return None; }
    let left = (0..peak).rev().take_while(|&c| contrast(c) > half).last().unwrap_or(peak);
    let right = (peak..row.len()).take_while(|&c| contrast(c) > half).last()?;
    let ends = [left, right].map(|c| metres(c, row.len()));
    ((ends[0] + ends[1]).abs() <= 2.).then_some(ends)
}

/// A solid nose may precede the hatching. Require both edges to diverge
/// steadily over 6–12 m, a gap, then another bar. Measure only the filled
/// part, never extrapolating a tip into the traffic lanes.
fn nose(patch: &Patch, widening: bool) -> Option<[P; 4]> {
    let row = |i| {
        let r = if widening { i } else { patch.rows - 1 - i };
        (metres(r, patch.rows), &patch.rgb[r * patch.cols..(r + 1) * patch.cols])
    };
    let sections: Vec<_> = (0..patch.rows).step_by(5).map(|i| {
        let (s, pixels) = row(i);
        (s, band(pixels))
    }).collect();
    for end in 12..sections.len() - 6 {
        let (b, Some(far)) = sections[end] else { continue };
        if !(1.8..=4.4).contains(&(far[1] - far[0])) || sections[end + 1].1.is_some() || sections[end + 2].1.is_some()
            || !sections[end + 3..=end + 6].iter().any(|&(_, band)| band.is_some_and(|[l, h]| h - l >= 0.9)) { continue; }
        // Missing imagery is not the dark break before the first bar.
        let col = (patch.cols as f64 / 2. + (far[0] + far[1]) / (2. * STEP)) as usize;
        let light = |k| {
            let [r, g, b] = row(k * 5).1[col];
            r.min(g).min(b)
        };
        if [end + 1, end + 2].iter().any(|&k| light(k) < 40. || light(k) > light(end) - 16.) { continue; }
        for start in end.saturating_sub(24)..=end - 12 {
            let (a, Some(near)) = sections[start] else { continue };
            if !(0.2..=0.9).contains(&(near[1] - near[0])) || far[1] - far[0] - (near[1] - near[0]) < 1.5
                || near[0] - far[0] < 0.4 || far[1] - near[1] < 0.4 { continue; }
            if sections[start..=end].iter().all(|&(s, edges)| edges.is_some_and(|measured| {
                [0, 1].into_iter().all(|k| {
                    let fit = near[k] + (far[k] - near[k]) * (s - a) / (b - a);
                    (fit - measured[k]).abs() < 0.3
                })
            })) {
                return Some([P::new(a, near[0]), P::new(b, far[0]), P::new(b, far[1]), P::new(a, near[1])]);
            }
        }
    }
    None
}

/// The split node can be well before the actual painted nose. Search the
/// gap between co-directed ramps and carriageways locally, on ground only.
fn gores(scene: &Scene, canvas: &mut Canvas, photo: &map_core::Photo) {
    let arms = |class: &str, lanes| scene.roads.roads.iter().enumerate().filter_map(|(i, r)| {
        if r.class != class || r.lanes > lanes || r.structure != Structure::Ground { return None; }
        let edges = scene.motorway.edges(i)?;
        let t = scene.tracks[i].as_ref()?;
        let bounds = t.bounds();
        geom::overlaps(bounds, scene.within).then_some((i, t, bounds, edges))
    }).collect::<Vec<_>>();
    let main = arms("motorway", 5);
    if main.is_empty() { return; }
    let ink = Ink { deck: None, material: Material::PaintWhite, kind: Marking::Hatch, evidence: Evidence::Detected, confidence: 0.8 };
    // The photo shows the upper deck even if the bridge only crosses
    // the middle of a long marking. Check the whole measured footprint.
    let put = |canvas: &mut Canvas, polygon: map_core::Polygon| {
        let bounds = polygon.bounds();
        if scene.roads.decks.iter().any(|d| d.structure == Structure::Bridge && geom::overlaps(bounds, d.outline.bounds())
            && !d.outline.and(&polygon.clone().into()).is_empty()) { return false; }
        canvas.put(ink, polygon, 0.85)
    };
    let mut found = vec![];
    for (i, link, _, edges) in arms("motorway_link", 3) {
        let metre = scene.inputs.frame.metre(link.at(link.length() / 2., 0.));
        let count = (link.length() / (12. * metre)).ceil();
        for k in 0..count as usize {
            let s = (k as f64 + 0.5) * link.length() / count;
            let p = link.at(s, 0.);
            if !scene.near(p) { continue; }
            for &(j, track, bounds, outer) in &main {
                if !geom::overlaps(bounds, [p - 24., p + 24.]) || scene.countries[i] != scene.countries[j]
                    || scene.roads.roads[i].layer != scene.roads.roads[j].layer { continue; }
                let (at, off) = track.locate_extended(p);
                if !(0. ..=track.length()).contains(&at) || link.along(s).dot(track.along(at)) < 0.9 { continue; }
                let side = usize::from(off < 0.);
                let gap = off.abs() - outer[side].abs() - edges[1 - side].abs();
                if !(0.5..=8.).contains(&gap) { continue; }
                let mid = (track.at(at, outer[side]) + link.at(s, edges[1 - side])) / 2.;
                let frame = Spot { at: mid, along: (link.along(s) + track.along(at)).normalize() };
                if !canvas.paved(None, mid) { continue; }
                let between = |p| (track.locate_extended(p).1 - outer[side]) * off >= 0.
                    && (link.locate_extended(p).1 - edges[1 - side]) * off <= 0.;
                // Pale asphalt can leave little contrast. Only search at
                // this threshold where the gap and both wings corroborate it.
                let repeated = candidates(photo, frame, 18.);
                let spread = track.along(at).perp_dot(link.along(s)) * off.signum();
                let tapered = gap <= 5. && spread.abs() >= 0.08;
                if !repeated && !tapered { continue; }
                let patch = Patch::of(photo, frame, [REACH, 5.]);
                if tapered {
                    if let Some(shape) = nose(&patch, spread > 0.) {
                        let path = shape.map(|v| frame.point(v.x, v.y));
                        // An outer corner can overhang the pavement mask.
                        // Require the full axis and clip the sides to asphalt.
                        let axis = [(path[0] + path[3]) / 2., (path[1] + path[2]) / 2.];
                        if (0..=12).all(|k| {
                            let p = axis[0].lerp(axis[1], f64::from(k) / 12.);
                            between(p) && canvas.paved(None, p)
                        }) {
                            put(canvas, map_core::Polygon::new(vec![path.to_vec()]));
                        }
                    }
                }
                if !repeated { continue; }
                let (strokes, width) = chevrons(&patch);
                for stroke in strokes {
                    let path = stroke.map(|v| frame.point(v.x, v.y));
                    // The gap narrows along the window. A tip must still
                    // sit between the two facing edges at its own station.
                    if between(path[1]) && path.iter().all(|&v| canvas.paved(None, v)) { found.push((path, width)); }
                }
            }
        }
    }
    // Overlapping windows can see the same V. Prefer the one in
    // which even the shorter wing is well resolved.
    let span = |[a, tip, b]: &[P; 3]| a.distance(*tip).min(b.distance(*tip));
    found.sort_by(|a, b| span(&b.0).total_cmp(&span(&a.0)));
    let mut seen = vec![];
    for (path, width) in found {
        let tip = path[1];
        if seen.iter().any(|&q| tip.distance(q) < 1.2) { continue; }
        for polygon in geom::stroke(&path, width, geom::Cap::Butt).0 {
            if put(canvas, polygon) { seen.push(tip); }
        }
    }
}

pub fn paint(scene: &Scene, canvas: &mut Canvas) {
    let Some(photo) = &scene.inputs.photo else { return };
    gores(scene, canvas, photo);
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
            if !scene.near(frame.at) || !candidates(photo, frame, 38.) { continue; }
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

    fn hatches(inputs: &map_core::Inputs, roads: &map_core::Roads) -> Vec<map_core::Paint> {
        let scene = Scene::new(inputs, roads);
        let mut canvas = Canvas::new(roads, scene.within);
        paint(&scene, &mut canvas);
        canvas.paint
    }

    fn bridge(outline: map_core::Shape) -> map_core::Deck {
        map_core::Deck {
            structure: Structure::Bridge, layer: 1, line: vec![], heights: vec![], roads: vec![], bore: map_core::Bore::STREET,
            asphalt: outline.clone(), outline,
        }
    }

    #[test]
    fn a_filled_nose_needs_a_continuous_taper_and_a_visible_break_before_a_bar() {
        let white = [98., 126., 140.];
        let sample = |sign: f64, width: fn(f64) -> f64, colour, bar, missing| {
            Patch::sample([REACH, 5.], |s, y| {
                let x = s * sign;
                if missing && x > 4. && x < 5.5 { return None; }
                let fill = (-4. ..=4.).contains(&x) && y.abs() < width(x);
                let stripe = bar && (x - 6. - 0.7 * y.abs()).abs() < 0.45 && y.abs() < 1.6;
                Some(if fill || stripe { colour } else { [54., 64., 77.] })
            })
        };
        let triangle = |s| 0.8 + 0.14 * s;
        for sign in [-1., 1.] {
            let good = sample(sign, triangle, white, true, false);
            let [a, b, c, d] = nose(&good, sign > 0.).unwrap();
            assert!(a.x * sign <= -3.5 && b.x * sign == 4.);
            assert!(d.y - a.y < 0.6 && c.y - b.y > 2.5);
            assert!(nose(&good, sign < 0.).is_none());
        }
        for decoy in [
            sample(1., triangle, white, false, false),
            sample(1., triangle, white, true, true),
            sample(1., triangle, [210., 185., 120.], true, false),
            sample(1., |_| 1.4, white, true, false),
            sample(1., |s| if s > 0. { 1.4 } else { 0.2 }, white, true, false),
            sample(1., |s| if s.abs() < 0.5 { 0. } else { 0.8 + 0.14 * s }, white, true, false),
        ] { assert!(nose(&decoy, true).is_none()); }
    }

    #[test]
    fn the_filled_nose_stays_in_the_paved_gap_in_both_directions() {
        use crate::tests::{road, town};
        use map_core::{fixture, Country, Inputs, Photo, Polygon, Road};

        for sign in [-1., 1.] {
            let main = Road { class: "motorway".into(), width: 7.5, oneway: true, forward: 2,
                ..road(&[[-20., -4.45 + 2.2 * sign], [20., -4.45 - 2.2 * sign]]) };
            let link = Road { class: "motorway_link".into(), width: 4., lanes: 1, oneway: true,
                ..road(&[[-20., 2.7 - 2.2 * sign], [20., 2.7 + 2.2 * sign]]) };
            let mut roads = town(vec![main, link], vec![]);
            let pixels: Vec<_> = (0..500 * 500).map(|i| {
                let x = sign * (f64::from(i % 500) - 249.5) / 10.;
                let y = (249.5 - f64::from(i / 500)) / 10.;
                let solid = (-4. ..=4.).contains(&x) && y.abs() < 0.8 + 0.14 * x;
                let bar = (x - 6. - 0.7 * y.abs()).abs() < 0.45 && y.abs() < 1.6;
                if solid || bar { [225; 3] } else { [124; 3] }
            }).collect();
            let photo = Photo::new(500, &pixels, P::splat(250.), glam::DMat2::from_diagonal(P::new(10., -10.)), 0.1, 0);
            let input = Inputs { country: Country::IT, photo: Some(photo), features: vec![], ..fixture::town() };
            assert!(hatches(&input, &roads).is_empty());
            roads.asphalt = Polygon::rectangle([P::splat(-20.), P::new(20., 0.95)]).into();
            let m = hatches(&input, &roads);
            assert_eq!(m.len(), 1);
            let mark = &m[0];
            assert_eq!((mark.kind, mark.evidence), (Marking::Hatch, Evidence::Detected));
            assert!(mark.polygon.contains(P::new(3. * sign, 0.8)) && !mark.polygon.contains(P::new(-3. * sign, 0.8)));
            assert!(mark.polygon.bounds()[1].y <= 0.951);
            roads.decks.push(bridge(Polygon::rectangle([P::new(-1., -5.), P::new(1., 5.)]).into()));
            assert!(hatches(&input, &roads).is_empty());
            roads.decks.clear();
            roads.roads[1].layer = 1;
            assert!(hatches(&input, &roads).is_empty());
        }
    }

    #[test]
    fn a_tapered_row_needs_both_wings_and_a_regular_pitch() {
        let scan = |shape: fn(f64) -> f64, tips: &[f64]| {
            let patch = Patch::sample([REACH, 5.], |along, left| {
                let y = left - 0.8;
                let paint = tips.iter().any(|&x| y.abs() < 1.7 + 0.05 * x && (along - x - shape(y)).abs() < 0.34);
                Some([if paint { 220. } else { 130. }; 3])
            });
            chevrons(&patch).0
        };
        let tips = [-6., -2., 2., 6.];
        for shape in [f64::abs, |v: f64| -v.abs()] {
            let row = scan(shape, &tips);
            assert_eq!(row.len(), 4);
            for ([a, tip, b], expected) in row.into_iter().zip(tips) {
                assert!(tip.distance(P::new(expected, 0.8)) < 0.25, "{tip:?} at {expected}");
                assert!((b.y - a.y - (3.4 + 0.1 * expected)).abs() < 0.4);
                assert!((b.x - tip.x - shape(b.y - tip.y)).abs() < 0.2);
            }
        }
        for decoy in [std::convert::identity::<f64>, |x: f64| x.max(0.), |_| 0.] { assert!(scan(decoy, &tips).is_empty()); }
        assert!(scan(f64::abs, &[-6., -2., 1., 6.]).is_empty());
        for (colour, span) in [([231., 202., 160.], 2.), ([155., 190., 228.], 2.), ([231., 202., 160.], 0.1)] {
            let patch = Patch::sample([REACH, 5.], |along, left| {
                let paint = left.abs() < 1.5 && tips.iter().any(|&x| (along - x - left.abs()).abs() < 0.4);
                Some(if !paint { [90.; 3] } else if (left - 0.45).abs() <= span { colour } else { [190.; 3] })
            });
            assert_eq!(chevrons(&patch).0.len(), if span < 1. { 4 } else { 0 });
        }
    }

    #[test]
    fn overlapping_windows_find_pale_chevrons_only_in_a_paved_ground_gap() {
        use crate::tests::{road, town};
        use map_core::{fixture, Country, Inputs, Photo, Polygon, Road};

        let main = Road { class: "motorway".into(), width: 7.5, oneway: true, forward: 2, ..road(&[[-18., -5.45], [18., -5.45]]) };
        let link = Road { class: "motorway_link".into(), width: 4., lanes: 1, oneway: true, ..road(&[[-18., 3.7], [18., 3.7]]) };
        let mut roads = town(vec![main, link], vec![]);
        let tips = [-8., -4., 0., 4., 8.];
        let pixels: Vec<_> = (0..600 * 600).map(|i| {
            let x = (f64::from(i % 600) - 299.5) / 10.;
            let y = (299.5 - f64::from(i / 600)) / 10.;
            let v = tips.iter().any(|&t| (x - t - 0.8 * y.abs()).abs() < 0.55 && y.abs() < 1.65);
            [if v { 207 } else { 179 }; 3]
        }).collect();
        let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
        let mut input = Inputs { country: Country::CH, features: vec![], ..fixture::town() };
        input.photo = Some(Photo::new(600, &pixels, P::splat(300.), matrix, 0.1, 0));
        assert!(hatches(&input, &roads).is_empty());
        roads.asphalt = Polygon::rectangle([P::new(-20., -10.), P::new(20., 6.)]).into();
        let paint = hatches(&input, &roads);
        assert_eq!(paint.len(), tips.len());
        for t in tips {
            let v = paint.iter().find(|v| v.polygon.contains(P::new(t, 0.))).unwrap();
            assert_eq!((v.kind, v.evidence, v.material), (Marking::Hatch, Evidence::Detected, Material::PaintWhite));
            assert!(v.polygon.contains(P::new(t + 0.8, -1.)) && v.polygon.contains(P::new(t + 0.8, 1.)));
            assert!(!v.polygon.contains(P::new(t + 0.9, 0.)));
            assert!((3. ..4.3).contains(&v.polygon.area()), "{:?}", v.polygon.area());
        }
        roads.roads[1].layer = 1;
        assert!(hatches(&input, &roads).is_empty());
        roads.roads[1].layer = 0;
        roads.roads[1].line.reverse();
        assert!(hatches(&input, &roads).is_empty());
        roads.roads[1].line.reverse();
        roads.decks.push(bridge(roads.asphalt.clone()));
        assert!(hatches(&input, &roads).is_empty());
        roads.decks.clear();
        input.photo = None;
        assert!(hatches(&input, &roads).is_empty());
    }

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
