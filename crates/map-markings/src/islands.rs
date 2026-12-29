//! At a crossing the edge of a painted island can look like an arrow, and
//! the teeth across the lane like a stop bar. Read the group before either.
use crate::canvas::{Canvas, Ink};
use crate::photo::{grid::Grid, metres, Patch, STEP};
use crate::{track::Spot, Scene};
use map_core::{geom, Country, Evidence, Marking, Material, Polygon, Shape, Structure, P};

/// Starting at one bright pixel, follow the line at a fixed pitch. Samples
/// here are in pixels. A tooth has a broad base, a narrow tip and dark gaps
/// on either side. A stop bar fails at the gaps, dashes at the taper.
fn row(white: &Grid, at: P, step: P, direction: P) -> Option<(usize, f32)> {
    let light = |p: P| white.between(p.x, p.y);
    let across = direction.perp();
    let shoulders = |q| (light(q + across * 2.) + light(q - across * 2.)) / 2.;
    let mut score = 0.;
    let mut count = 0;
    for k in 0..32 {
        let p = at + step * f64::from(k);
        let base = p + direction;
        let tip = p - 2. * direction;
        let inside = light(p).min(light(base + across)).min(light(base - across)).min(light(tip));
        let gap = if k == 0 { p + step * 0.5 } else { p - step * 0.5 };
        let outside = light(gap).max(light(p + direction * 4.));
        let strength = (inside - outside).min(shoulders(base) - shoulders(tip));
        if strength < 15. { break; }
        score += strength;
        count += 1;
    }
    (count >= 4 && score >= 30. * count as f32).then_some((count, score))
}

/// Swiss give-way triangles normally have a 75 cm pitch. The base
/// is on the far side from approaching traffic.
fn teeth(white: &Grid) -> Vec<(Spot, usize, f64)> {
    let mut rows = vec![];
    let light = |p: P| white.between(p.x, p.y);
    let origin = P::new(metres(0, white.rows), metres(0, white.cols));
    let poses: Vec<_> = (-31..=31).map(|a| P::from_angle(f64::from(a) * 0.05)).collect();
    for i in 7..white.rows - 7 {
        for j in 5..white.cols - 5 {
            let centre = white.at(i, j);
            if centre < 150. || centre < white.at(i, j - 4).min(white.at(i, j + 4)).min(white.at(i - 4, j)).min(white.at(i + 4, j)) + 25. { continue; }
            let at = P::new(i as f64, j as f64);
            for &along in &poses {
                // Look for a second tooth across a dark gap before fitting the row.
                let next = along.perp() * 7.;
                if centre - light(at + next * 0.5) < 20. || light(at + next) < 140. { continue; }
                for pitch in [0.75, 0.65, 0.8] {
                    let step = along.perp() * (pitch / STEP);
                    for direction in [along, -along] {
                        let Some((count, score)) = row(white, at, step, direction) else { continue };
                        let mid = at + step * (count - 1) as f64 / 2. + direction * 2.5;
                        rows.push((score, Spot { at: origin + mid * STEP, along: direction }, count, pitch));
                    }
                }
            }
        }
    }
    rows.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut out: Vec<(Spot, usize, f64)> = vec![];
    for (_, row, count, pitch) in rows {
        if out.iter().all(|(other, n, other_pitch)| {
            let d = row.at - other.at;
            d.dot(row.along).abs() > 0.9 || d.perp_dot(row.along).abs() > (count as f64 * pitch + *n as f64 * other_pitch) / 2.
        }) { out.push((row, count, pitch)); }
    }
    out
}

/// A painted splitter encloses multiple asphalt gaps between diagonal
/// bars. Trace the connected paint, keeping those holes in its outline.
fn hatches(white: &Grid, minimum: f32, max_width: f64) -> Vec<Polygon> {
    let mut bright: Vec<_> = white.v.iter().map(|&v| v >= minimum).collect();
    let cols = white.cols;
    let mut out = vec![];
    for start in 0..bright.len() {
        if !bright[start] { continue; }
        let mut stack = vec![start];
        let mut spans = vec![];
        let mut size = 0;
        while let Some(i) = stack.pop() {
            if !bright[i] { continue; }
            let (mut a, mut b) = (i, i);
            while !a.is_multiple_of(cols) && bright[a - 1] { a -= 1; }
            while !(b + 1).is_multiple_of(cols) && bright[b + 1] { b += 1; }
            bright[a..=b].fill(false);
            size += b + 1 - a;
            spans.push((a, b));
            for j in a..=b {
                if j >= cols && bright[j - cols] { stack.push(j - cols); }
                if j + cols < bright.len() && bright[j + cols] { stack.push(j + cols); }
            }
        }
        if !(250..=2000).contains(&size) { continue; }
        let shape = Shape::union(spans.into_iter().map(|(a, b)| {
            let x = metres(a / cols, white.rows);
            Polygon::rectangle([P::new(x, metres(a % cols, cols)) - STEP / 2., P::new(x, metres(b % cols, cols)) + STEP / 2.])
        }));
        for p in shape.0 {
            let [a, b] = p.bounds();
            if !(5. ..=15.).contains(&(b.x - a.x)) || !(1.5..=max_width).contains(&(b.y - a.y)) { continue; }
            let rings: Vec<_> = p.rings.into_iter().filter(|r| geom::ring_area(r).abs() > 0.45).map(|mut r| {
                r.push(r[0]);
                let mut line = geom::simplify(&r, 0.12);
                line.pop();
                line
            }).filter(|r| r.len() >= 3).collect();
            if rings.len() >= 3 { out.push(Polygon::new(rings)); }
        }
    }
    out
}

fn paint_row(canvas: &mut Canvas, photo: &map_core::Photo, country: Country, spot: Spot, row: Spot, count: usize, pitch: f64) -> bool {
    let frame = Spot { at: spot.point(row.at.x, row.at.y), along: spot.along.rotate(row.along) };
    // Bus lanes can have yellow teeth. Check the colour down the row,
    // so a shadow or a single faded tooth cannot change it.
    let offsets = (0..count).map(|i| (i as f64 - (count - 1) as f64 / 2.) * pitch);
    let yellow = offsets.clone().filter_map(|y| photo.at(frame.point(-0.25, y)))
        .filter(|&[r, g, b]| r.min(g) - b > 10. + 0.05 * g).count();
    let material = if country == Country::CH && yellow * 2 > count { Material::PaintYellow } else { Material::PaintWhite };
    let ink = Ink { deck: None, material, kind: Marking::GiveWay, evidence: Evidence::Detected, confidence: 0.8 };
    let mut placed = false;
    for y in offsets {
        let mark = if crate::rules::teeth(country) { crate::symbols::tooth(frame, y) }
            else { frame.rectangle([-0.5, 0.], [y - pitch / 3., y + pitch / 3.]) };
        placed |= canvas.put(ink, mark, 0.8);
    }
    if placed {
        let w = count as f64 * pitch / 2.;
        canvas.block(None, frame.rectangle([-0.8, 0.1], [-w, w]).into());
    }
    placed
}

/// Even without a zebra, a mapped sign or a roundabout tells us where to
/// look. The row follows the edge of the roundabout, often obliquely.
pub fn give_way(scene: &Scene, canvas: &mut Canvas, road: usize, centre: Spot, half: f64) -> bool {
    let Some(photo) = scene.inputs.photo.as_ref() else { return false };
    if scene.countries[road] != Country::CH || scene.roads.roads[road].structure != Structure::Ground { return false; }
    // Recover the contrast of yellow against pale asphalt.
    let paint = Patch::of(photo, centre, [8., half + 4.]).map(contrast);
    teeth(&paint).into_iter().any(|(row, count, pitch)| {
        row.along.x > 0.5 && row.at.x.abs() < 5. && row.at.y.abs() < half + 0.5
            && paint_row(canvas, photo, Country::CH, centre, row, count, pitch)
    })
}

fn contrast([r, g, b]: [f32; 3]) -> f32 {
    let light = r.min(g);
    (light + 1.5 * (light - b)).clamp(0., 255.)
}

/// A flared entrance can put the give-way row several metres from the
/// mapped junction. Knowing its direction and approximate position lets
/// us read fainter paint than in an undirected search around a crossing.
pub fn entry(scene: &Scene, canvas: &mut Canvas, road: usize, spot: Spot, half: f64) -> bool {
    let Some(photo) = scene.inputs.photo.as_ref() else { return false };
    let blocks = match scene.countries[road] {
        Country::AT => true,
        Country::CH | Country::IT | Country::SI => false,
        _ => return false,
    };
    let half = half.min(8.);
    let white = Patch::of(photo, spot, [7., half + 2.]).map(|[r, g, b]| r.min(g).min(b));
    let one_way = scene.roads.roads[road].oneway;
    let Some((row, count, pitch)) = entry_row(&white, blocks, half, one_way) else { return false };
    paint_row(canvas, photo, scene.countries[road], spot, row, count, pitch)
}

/// Test each repeat at a possible pitch. Coordinates are patch pixels.
fn repeats(white: &Grid, at: P, step: P, along: P, blocks: bool) -> Option<(i32, f32)> {
    let light = |p: P| white.between(p.x, p.y);
    let across = along.perp();
    let (mut n, mut sum, mut shape) = (0, 0., 0.);
    for k in 0..24 {
        let p = at + step * f64::from(k);
        // Require dark gaps between repeats and asphalt on
        // both ends. A zebra continues well past the row.
        let gaps = [light(p + step * 0.5), light(p - step * 0.5), light(p + along * 5.), light(p - along * 6.)];
        if gaps.iter().any(|&v| v < 30.) { break; }
        let outside = gaps.into_iter().fold(0., f32::max);
        let sides = |d| (light(p + along * d + across * 1.6) + light(p + along * d - across * 1.6)) / 2.;
        let gain = light(p).min(light(p - along)) - outside;
        let taper = if blocks { sides(-1.).min(sides(1.)) - outside } else { sides(1.) - sides(-2.) };
        if gain < 5. || sides(1.) < outside + 1. || taper < -3. { break; }
        if [-7., 7.].iter().any(|&d| [-3., 0., 3.].iter().any(|&e| {
            light(p + along * d + across * e) > outside + 0.6 * gain
        })) { break; }
        n += 1;
        // Favour a longer row over a few bright marks,
        // breaking ties with the sharper fit.
        sum += gain.min(24.) + 0.05 * (gain + taper);
        shape += taper.min(14.);
    }
    (n >= 4 && sum >= 10. * n as f32 && shape >= 4. * n as f32).then_some((n, sum))
}

fn entry_row(white: &Grid, blocks: bool, half: f64, one_way: bool) -> Option<(Spot, usize, f64)> {
    let origin = P::new(metres(0, white.rows), metres(0, white.cols));
    let light = |p: P| white.between(p.x, p.y);
    let poses: Vec<_> = (-19..=19).map(|a| P::from_angle(f64::from(a) * 0.05)).collect();
    let pitches = if blocks { [0.75, 0.8, 0.85, 0.9, 1.] } else { [0.65, 0.7, 0.75, 0.8, 0.85] };
    let mut best = None;
    let mut score = 0.;
    for i in 6..white.rows - 6 {
        for j in 6..white.cols - 6 {
            let v = white.at(i, j);
            if v < 100. || v < white.at(i - 5, j).min(white.at(i + 5, j)).min(white.at(i, j - 5)).min(white.at(i, j + 5)) + 10. { continue; }
            let at = P::new(i as f64, j as f64);
            for &along in &poses {
                let across = along.perp();
                if v - light(at + across * 3.8) < 7. || v - light(at + along * 5.) < 7. { continue; }
                for pitch in pitches {
                    let step = across * (pitch / STEP);
                    let Some((n, sum)) = repeats(white, at, step, along, blocks) else { continue };
                    if sum <= score { continue; }
                    let mid = at + step * f64::from(n - 1) / 2. + along * 2.5;
                    let row = Spot { at: origin + mid * STEP, along };
                    let side = f64::from(n) * pitch * along.x / 2.;
                    // A flare to the outside is common. Never extend it
                    // into the opposite direction of a two-way street.
                    if row.at.x.abs() > 5. || row.at.y.abs() > half || row.at.y.abs() + side > half + 1.5
                        || !one_way && row.at.y + side + (-0.7 * along.y).max(0.) > half { continue; }
                    score = sum;
                    best = Some((row, n as usize, pitch));
                }
            }
        }
    }
    // Confirm the shape on the best alignment. Across a triangle a
    // slice 19 cm off centre is less than half as long. Across a block
    // it is as long. Average over the row to allow for blur and wear.
    let (row, n, pitch) = best?;
    let along = row.along;
    let mid = (row.at - origin) / STEP - along * 2.5;
    let (mut centre, mut edge) = (0., 0.);
    for i in 0..n {
        let at = mid + along.perp() * ((i as f64 - (n - 1) as f64 / 2.) * pitch / STEP);
        for k in -5..=5 {
            let p = at + along * f64::from(k);
            let sides = |d| (light(p + along.perp() * d) + light(p - along.perp() * d)) * 0.5;
            let gap = sides(0.5 * pitch / STEP);
            centre += (light(p) - gap).max(0.);
            edge += (sides(1.9) - gap).max(0.);
        }
    }
    ((edge > 0.6 * centre) == blocks).then_some((row, n, pitch))
}

pub fn paint(scene: &Scene, canvas: &mut Canvas, road: usize, spot: Spot) {
    let Some(photo) = scene.inputs.photo.as_ref() else { return };
    let r = &scene.roads.roads[road];
    if scene.countries[road] != Country::CH || r.structure != Structure::Ground { return; }
    // A curved slip lane can yield well beyond the approach kerb.
    let patch = Patch::of(photo, spot, [16., r.width / 2. + 15.]);
    let white = patch.map(|[r, g, b]| r.min(g).min(b));
    for (row, count, pitch) in teeth(&patch.map(contrast)) { paint_row(canvas, photo, Country::CH, spot, row, count, pitch); }
    paint_hatches(canvas, spot, hatches(&white, 190., 8.));
}

// In a flared lane the bicycle pocket can abut a triangular splitter.
// Align the grid with the pocket to keep thin borders connected. Permit
// faded white paint only around two substantial pockets of bare asphalt.
pub(super) fn beside_cycle(photo: &map_core::Photo, canvas: &mut Canvas, bike: Spot) {
    let spot = Spot { at: bike.point(0., -4.), ..bike };
    let patch = Patch::of(photo, spot, [11., 4.5]);
    let white = patch.map(|[r, g, b]| if r.min(g) - b > 15. { 0. } else { r.min(g).min(b) });
    for minimum in [190., 184., 178., 174., 172., 168.] {
        let hatches: Vec<_> = hatches(&white, minimum, 9.).into_iter().filter(|p| {
            let [a, b] = p.bounds();
            a.x < 0. && b.x > 0. && b.y > 2.8 && p.rings.iter().skip(1).filter(|r| geom::ring_area(r).abs() > 1.).count() >= 2
        }).collect();
        if !hatches.is_empty() {
            paint_hatches(canvas, spot, hatches);
            break;
        }
    }
}

fn paint_hatches(canvas: &mut Canvas, spot: Spot, hatches: Vec<Polygon>) {
    let ink = Ink { deck: None, material: Material::PaintWhite, kind: Marking::Hatch, evidence: Evidence::Detected, confidence: 0.8 };
    let point = |p: P| spot.point(p.x, p.y);
    for hatch in hatches {
        let polygon = Polygon::new(hatch.rings.into_iter().map(|r| r.into_iter().map(point).collect()).collect());
        let outline = Polygon::new(vec![polygon.rings[0].clone()]);
        if canvas.put(ink, polygon, 0.8) {
            canvas.block(None, Shape::from(outline).buffer(0.2));
        }
    }
}

/// A measured piece of a circulating divider, in metres along the ring.
pub struct Stripe {
    pub from: f64,
    pub to: f64,
    pub slope: f64,
    pub intercept: f64,
}

/// A dash on a bend can drift a couple of metres from the way. Look
/// across the expected border for a narrow white crest with asphalt on
/// both sides. Comparing channels separately keeps out yellow paint.
fn crest(photo: &map_core::Photo, at: P, normal: P, reach: f64) -> Option<f64> {
    let n = (reach / STEP).round() as i32;
    let samples: Vec<_> = (-n - 4..=n + 4).map(|i| photo.at(at + normal * (f64::from(i) * STEP))).collect();
    let mut best = None;
    let mut score = 0.;
    for (i, w) in samples.windows(9).enumerate() {
        let (Some(a), Some(v), Some(b)) = (w[0], w[4], w[8]) else { continue };
        if v[0].min(v[1]) - v[2] > 10. + 0.05 * v[1] { continue; }
        let high = a[1].max(b[1]);
        if a[1].min(b[1]) < 28. || (a[1] - b[1]).abs() > 6. + 0.16 * high { continue; }
        let gain = (0..3).map(|c| v[c] - a[c].max(b[c])).fold(f32::INFINITY, f32::min);
        if gain > score && gain > 2.5 + 0.015 * high {
            score = gain;
            best = Some((i as f64 - f64::from(n)) * STEP);
        }
    }
    best
}

/// A long solid stripe can stand alone. Dashes need a second piece at
/// about the same offset. The fit must stay local even on a long solid:
/// only 60 m of photography extends beyond the edge of a unit.
pub fn stripes(photo: &map_core::Photo, track: &crate::Track, metre: f64, border: impl Fn(f64) -> Option<(f64, f64)>) -> Vec<Stripe> {
    let length = track.length() / metre;
    let count = (length / STEP).ceil() as usize;
    let step = length / count as f64;
    let samples: Vec<_> = (0..count).map(|i| {
        let s = (i as f64 + 0.5) * step;
        let (left, reach) = border(s)?;
        let p = track.at(s * metre, left * metre);
        let normal = track.at(s * metre, (left + 1.) * metre) - p;
        Some(left + crest(photo, p, normal, reach)?)
    }).collect();
    // A 20 m section sees 20 m to either side, including across lap zero.
    const WINDOW: usize = 200;
    let mut out = vec![];
    for first in (0..count).step_by(WINDOW) {
        let last = (first + WINDOW).min(count);
        let mut runs: Vec<Vec<(f64, f64)>> = vec![];
        for k in first as i32 - WINDOW as i32..(last + WINDOW) as i32 {
            let Some(x) = samples[k.rem_euclid(count as i32) as usize] else { continue };
            let s = (f64::from(k) + 0.5) * step;
            if let Some(run) = runs.last_mut().filter(|r| r.last().is_some_and(|&(t, y)| s - t < 0.36 && (x - y).abs() < 0.17)) {
                run.push((s, x));
            } else {
                runs.push(vec![(s, x)]);
            }
        }
        let length = |r: &[(f64, f64)]| r[r.len() - 1].0 - r[0].0 + step;
        let middle = |r: &[(f64, f64)]| r[r.len() / 2];
        runs.retain(|r| length(r) >= 1.1 && step * r.len() as f64 >= 0.7 * length(r));
        for run in &runs {
            let (s, x) = middle(run);
            if length(run) < 7. && !runs.iter().any(|other| {
                let (t, y) = middle(other);
                let d = (s - t).abs();
                (2. ..=16.).contains(&d) && (length(run) - length(other)).abs() < 0.8 + 0.2 * length(run)
                    && (x - y).abs() < 0.4 + 0.06 * d
            }) { continue; }
            // A crossing or a turning arrow bends away.
            for part in run.chunks(50) {
                let from = (part[0].0 - step / 2.).max(first as f64 * step);
                let to = (part[part.len() - 1].0 + step / 2.).min(last as f64 * step);
                if to - from < 0.12 || part.len() < 7 { continue; }
                let (slope, intercept) = crate::photo::grid::fit(part);
                let fits = part.iter().filter(|&&(s, x)| (x - slope * s - intercept).abs() < 0.12).count();
                if slope.abs() < 0.22 && fits * 5 >= part.len() * 4 { out.push(Stripe { from, to, slope, intercept }); }
            }
        }
    }
    out
}

/// On a circular roundabout the outside line is concentric with the
/// surveyed island. Use the repeated short dashes to distinguish it from
/// a kerb and keep only the sections visible in the photograph.
pub fn rims(scene: &Scene, canvas: &mut Canvas) {
    let Some(photo) = &scene.inputs.photo else { return };
    for island in &scene.roads.island.0 {
        let centre = island.centroid();
        if !scene.near(centre) { continue; }
        let radius = (island.area() / std::f64::consts::PI).sqrt();
        if !(2. ..=20.).contains(&radius) || island.rings[0].iter().any(|p| (p.distance(centre) - radius).abs() > 0.5) { continue; }
        if !scene.roads.roads.iter().enumerate().any(|(i, r)| r.roundabout && r.structure == Structure::Ground
            && scene.countries[i] == Country::CH && geom::project(&r.line, centre).1 < radius + 9.) { continue; }
        let ink = Ink { deck: None, material: Material::PaintWhite, kind: Marking::Edge, evidence: Evidence::Detected, confidence: 0.8 };
        for line in arcs(centre, radius, photo) {
            for polygon in geom::stroke(&line, 0.18, geom::Cap::Butt).0 { canvas.put(ink, polygon, 0.8); }
        }
    }
}

fn arcs(centre: P, island: f64, photo: &map_core::Photo) -> Vec<Vec<P>> {
    let circumference = std::f64::consts::TAU * (island + 8.);
    let count = (circumference / STEP).ceil() as usize;
    let point = |i: usize, r| centre + P::from_angle(std::f64::consts::TAU * i as f64 / count as f64) * r;
    let bright = |i, r| {
        let light = |r| photo.at(point(i, r)).map_or(0., |[r, g, b]| r.min(g).min(b));
        let v = light(r);
        v > 155. && v - light(r - 0.35).max(light(r + 0.35)) > 32.
    };
    let radius = (45..=115).map(|k| island + f64::from(k) * STEP)
        .max_by_key(|&r| (0..count).step_by(2).filter(|&i| bright(i, r)).count()).unwrap();
    let visible: Vec<_> = (0..count).map(|i| [0., -0.1, 0.1].iter().any(|d| bright(i, radius + d))).collect();
    let Some(start) = visible.iter().position(|v| !v) else { return vec![] };
    let samples: Vec<_> = (start..start + count).collect();
    let length = std::f64::consts::TAU * radius / count as f64;
    let runs: Vec<_> = samples.split(|i| !visible[i % count]).filter(|run| run.len() as f64 * length >= 0.25).collect();
    let dashes = runs.iter().filter(|run| run.len() as f64 * length < 0.8).count();
    if dashes < 6 || runs.iter().map(|r| r.len()).sum::<usize>() < count / 8 { return vec![]; }
    runs.into_iter().map(|run| {
        let mut path: Vec<_> = run.iter().step_by(4).map(|&i| point(i, radius)).collect();
        path.push(point(run[0] + run.len(), radius));
        path
    }).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(marked: impl Fn(f64, f64) -> bool) -> Grid {
        Patch::sample([7., 5.], |x, y| Some([if marked(x, y) { 230. } else { 100. }; 3])).map(|rgb| rgb[0])
    }

    #[test]
    fn an_outlined_splitter_needs_open_asphalt_between_bars() {
        let island = |bars| sample(|x, y| {
            let s = x + 5.;
            let edge = s * 0.32;
            (0. ..=10.).contains(&s) && (0. ..=edge).contains(&y)
                && (y < 0.22 || edge - y < 0.22 || s > 9.7 || bars && (s - 0.6 * y - 5.).abs() < 0.3)
        });
        let polygons = hatches(&island(true), 190., 8.);
        assert_eq!(polygons.len(), 1);
        assert_eq!(polygons[0].rings.len(), 3);
        assert!(polygons[0].contains(P::new(0.5, 0.8)));
        assert!(!polygons[0].contains(P::new(2., 0.8)));
        assert!(hatches(&island(false), 190., 8.).is_empty());
    }

    #[test]
    fn a_wide_faded_splitter_needs_the_cycle_pocket_search() {
        let white = sample(|x, y| {
            let s = x + 5.;
            let t = y + 4.1;
            (0. ..=10.).contains(&s) && (0. ..=0.82 * s).contains(&t)
                && (t < 0.25 || 0.82 * s - t < 0.25 || s > 9.7 || (s + t * 0.5 - 7.).abs() < 0.3)
        });
        assert!(hatches(&white, 174., 8.).is_empty());
        assert_eq!(hatches(&white, 174., 9.).len(), 1);
    }

    #[test]
    fn four_teeth_at_an_angle_are_neither_a_stop_bar_nor_dashes() {
        let along = P::from_angle(-0.25);
        let row = |width: fn(f64) -> f64| sample(|x, y| {
            let p = P::new(x, y);
            let s = p.dot(along);
            let d = p.dot(along.perp());
            (-0.7..=0.).contains(&s) && [-1.125, -0.375, 0.375, 1.125].iter().any(|y| (d - y).abs() < width(s))
        });
        let found = teeth(&row(|s| 0.3 * (1. + s / 0.7)));
        assert_eq!(found.len(), 1, "{found:?}");
        let (spot, count, _) = found[0];
        assert_eq!(count, 4);
        assert!(spot.at.length() < 0.2 && spot.along.dot(along) > 0.99, "{spot:?}");
        assert!(teeth(&row(|_| 0.5)).is_empty());
        assert!(teeth(&row(|_| 0.25)).is_empty());
    }

    #[test]
    fn a_skewed_row_keeps_its_shape() {
        for angle in [-0.7, 0., 0.4] {
            let along = P::from_angle(angle);
            for blocks in [false, true] {
                let row = sample(|x, y| {
                    let p = P::new(x + 2., y + 0.1);
                    let (s, d) = (p.dot(along), p.dot(along.perp()));
                    let (depth, width) = if blocks { (0.5, 0.3) } else { (0.7, 0.3 * (1. + s / 0.7)) };
                    (-depth..=0.).contains(&s) && (-3..=3).any(|k| (d - 0.8 * f64::from(k)).abs() < width)
                });
                let (found, count, _) = entry_row(&row, blocks, 3.4, true).unwrap();
                assert_eq!(count, 7);
                assert!(found.along.dot(along) > 0.99);
                assert!(entry_row(&row, !blocks, 3.4, true).is_none());
            }
        }
    }
}
