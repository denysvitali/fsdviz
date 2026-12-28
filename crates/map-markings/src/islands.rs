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
fn hatches(white: &Grid) -> Vec<Polygon> {
    let mut bright: Vec<_> = white.v.iter().map(|&v| v >= 190.).collect();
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
            if !(5. ..=15.).contains(&(b.x - a.x)) || !(1.5..=8.).contains(&(b.y - a.y)) { continue; }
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

pub fn paint(scene: &Scene, canvas: &mut Canvas, road: usize, spot: Spot) {
    let Some(photo) = scene.inputs.photo.as_ref() else { return };
    let r = &scene.roads.roads[road];
    if scene.countries[road] != Country::CH || r.structure != Structure::Ground { return; }
    // A curved slip lane can yield well beyond the approach kerb.
    let patch = Patch::of(photo, spot, [16., r.width / 2. + 15.]);
    let white = patch.map(|[r, g, b]| r.min(g).min(b));
    let ink = Ink { deck: None, material: Material::PaintWhite, kind: Marking::GiveWay, evidence: Evidence::Detected, confidence: 0.8 };
    let point = |p: P| spot.point(p.x, p.y);
    for (row, count, pitch) in teeth(&white) {
        let frame = Spot { at: point(row.at), along: spot.along.rotate(row.along) };
        let mut placed = 0;
        for i in 0..count {
            let y = (i as f64 - (count - 1) as f64 / 2.) * pitch;
            let tooth = crate::symbols::tooth(frame, y);
            if canvas.put(ink, tooth, 0.8) { placed += 1; }
        }
        if placed > 0 {
            let w = count as f64 * pitch / 2.;
            canvas.block(None, frame.rectangle([-0.8, 0.1], [-w, w]).into());
        }
    }
    for hatch in hatches(&white) {
        let polygon = Polygon::new(hatch.rings.into_iter().map(|r| r.into_iter().map(point).collect()).collect());
        let outline = Polygon::new(vec![polygon.rings[0].clone()]);
        if canvas.put(Ink { kind: Marking::Hatch, ..ink }, polygon, 0.8) {
            canvas.block(None, Shape::from(outline).buffer(0.2));
        }
    }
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
        let polygons = hatches(&island(true));
        assert_eq!(polygons.len(), 1);
        assert_eq!(polygons[0].rings.len(), 3);
        assert!(polygons[0].contains(P::new(0.5, 0.8)));
        assert!(!polygons[0].contains(P::new(2., 0.8)));
        assert!(hatches(&island(false)).is_empty());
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
}
