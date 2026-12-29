//! Off-street parking. A mapped space gives the sides of a bay, sometimes
//! of a single row. Leave entrances open, also on long drive-through bays.
//! Derived dividers are inferred. Where just a lot is mapped, use only rows
//! of paint visible in the aerial photo.
use crate::{geom, Evidence, Feature, Geometry, Marking, Material, Polygon, Scene, Spot, P};
use map_core::{Paint, Shape};
use std::collections::BTreeSet;

/// A mapped row must fit inside the input margin. Larger lots are read in
/// several patches, each with its own margin for recognising neighbours.
const REACH: f64 = 150.;
const HALF: f64 = 0.06;
/// Keep the edges inside the pavement even after clipping and rounding to
/// tile coordinates (about 7 mm).
const INSET: f64 = 0.02;

/// One row of spaces. The two sides run in the same direction,
/// from one mouth to the other. Either mouth can be oblique to the sides.
struct Row {
    sides: [[P; 2]; 2],
    across: u32,
    inline: u32,
}

fn surface(f: &Feature) -> bool {
    matches!(f.evidence, Evidence::Mapped | Evidence::Surveyed)
        && matches!(f.tag("parking"), None | Some("surface" | "street_side" | "layby"))
        && matches!(f.tag("location"), None | Some("surface" | "outdoor" | "overground"))
        && matches!(f.tag("surface"), None | Some("asphalt" | "paved" | "concrete" | "concrete:plates" | "paving_stones"))
        && ["indoor", "covered", "building", "building:part", "bridge", "tunnel", "construction", "disused"]
            .iter().all(|k| f.tag(k).is_none_or(|v| v == "no"))
        && ["layer", "level"].iter().all(|k| f.tag(k).is_none_or(|v| v.parse::<f64>() == Ok(0.)))
        && !matches!(f.tag("markings"), Some("no" | "none"))
        && matches!(f.tag("markings:colour"), None | Some("white" | "yellow" | "blue"))
        && !matches!(f.tag("parking_space"), Some("bicycle" | "motorcycle"))
}

/// Shared nodes can split a side anywhere, including at the first point.
fn corners(p: &Polygon, m: f64) -> Option<[P; 4]> {
    let [ring] = &p.rings[..] else { return None };
    if !(4..=32).contains(&ring.len()) { return None; }
    let mut q = ring.clone();
    while q.len() > 4 {
        let n = q.len();
        let i = (0..n).find(|&i| geom::project(&[q[(i + n - 1) % n], q[(i + 1) % n]], q[i]).1 < 0.12 * m)?;
        q.remove(i);
    }
    q.try_into().ok()
}

fn row(f: &Feature, p: &Polygon, m: f64) -> Option<Row> {
    let count = f.tag("capacity").unwrap_or("1").parse::<u32>().ok()?;
    let orientation = f.tag("orientation").or_else(|| f.tag("parking:orientation"));
    if !(1..=64).contains(&count) { return None; }
    let (across, inline) = if orientation == Some("parallel") { (1, count) } else { (count, 1) };
    let large = matches!(f.tag("parking_space"), Some("hgv" | "bus" | "coach" | "truck" | "trailer"))
        || f.is("hgv", "designated") || f.is("bus", "designated");
    let [a, b, c, d] = corners(p, m)?;
    let fits = |[a, b, c, d]: [P; 4]| {
        let (l, r) = (b - a, c - d);
        let along = (l + r).try_normalize()?;
        let depths = [l, r].map(|v| v.dot(along) / (m * f64::from(inline)));
        let length = depths[0].min(depths[1]);
        // A group two cars deep does not imply a row for trucks. Individual
        // long, narrow spaces are unambiguous even without a vehicle tag.
        if count > 1 && length > 8. && !large { return None; }
        let width = if length > 8. { 2.55..=4.8 } else { 1.75..=4.8 };
        // Measure pitch normal to the sides, not along the aisle. A 4 m
        // truck space can take up over 6 m of an aisle at a shallow angle.
        let pitch = [d - a, c - b].map(|v| along.perp_dot(v) / (m * f64::from(across)));
        let skew = along.dot((d - a).normalize()).abs();
        if depths.iter().any(|d| !(3.6..=30.).contains(d)) || (depths[0] - depths[1]).abs() > 0.2 * length
            || pitch.iter().any(|w| !width.contains(w))
            || (pitch[0] - pitch[1]).abs() > 0.6 || l.normalize().dot(r.normalize()) < 0.985
            || [d - a, c - b].iter().any(|v| along.perp_dot(v.normalize()) < 0.42)
            || inline > 1 && length < 4.5
            || count > 1 && orientation == Some("diagonal") && skew < 0.2
            || count > 1 && orientation == Some("perpendicular") && skew > 0.35
        { return None; }
        Some(Row { sides: [[a, b], [d, c]], across, inline })
    };
    match (fits([a, b, c, d]), fits([b, c, d, a])) {
        (Some(r), None) | (None, Some(r)) => Some(r),
        // For individual spaces the longer sides separate the cars.
        (Some(x), Some(y)) if count == 1 => {
            let [u, v] = [(b - a).length() + (c - d).length(), (c - b).length() + (d - a).length()];
            if u > v * 1.15 { Some(x) } else if v > u * 1.15 { Some(y) } else { None }
        }
        // Two credible layouts for the same group. Capacity can't decide.
        _ => None,
    }
}

impl Row {
    fn stripes(&self, m: f64, pads: &geom::Rows, ends: &mut BTreeSet<[[u64; 2]; 2]>, out: &mut Vec<Polygon>) {
        let mut stripe = |a: P, b: P, edge: f64| {
            let span = a.distance(b);
            let spot = Spot { at: a, along: (b - a) / span };
            // Centre each shared stripe on the mapped edge. At the end of
            // a row keep its full width within the footprint instead.
            let half = HALF * m;
            let shift = if edge != 0. && !pads.contains(spot.point(span / 2., edge * half)) { -edge * (half + INSET) } else { 0. };
            out.push(spot.rectangle([0.1 * m, span - 0.1 * m], [shift - half, shift + half]));
        };
        for i in 0..=self.across {
            let [a, b] = [0, 1].map(|k| self.sides[0][k].lerp(self.sides[1][k], f64::from(i) / f64::from(self.across)));
            stripe(a, b, if i == 0 { -1. } else if i == self.across { 1. } else { 0. });
        }
        for i in 1..self.inline {
            let [a, b] = self.sides.map(|[a, b]| a.lerp(b, f64::from(i) / f64::from(self.inline)));
            stripe(a, b, 0.);
        }
        // Back-to-back or nose-to-tail. Only divide the ends if the next
        // space shares the exact same two vertices, in reverse order.
        let [[a, b], [d, c]] = self.sides;
        for [a, b] in [[d, a], [b, c]] {
            let [u, v] = [a, b].map(|p| p.to_array().map(f64::to_bits));
            if ends.remove(&[v, u]) { stripe(a, b, 0.); } else { ends.insert([u, v]); }
        }
    }
}

/// Paths, platforms and tracks can be land layers too. Surveys can extend
/// beyond the asphalt selected around road centrelines. Keep both clear.
fn obstacles(scene: &Scene, bounds: &[[P; 2]], mut blocked: Vec<Polygon>) -> Shape {
    let near = |b| bounds.iter().any(|&a| geom::overlaps(a, b));
    blocked.extend(scene.houses.iter().filter(|(_, b)| near(*b)).map(|(p, _)| (*p).clone()));
    blocked.extend(scene.roads.decks.iter().flat_map(|d| &d.outline.0).filter(|p| near(p.bounds())).cloned());
    for f in &scene.inputs.features {
        if f.is("bridge", "yes") || f.is("tunnel", "yes") { continue; }
        match &f.geometry {
            Geometry::Area(p) if f.is("natural", "water") || f.is("public_transport", "platform") || f.is("railway", "platform")
                || matches!(f.tag("survey:surface"), Some("road" | "walk" | "island" | "rail" | "bus" | "lake" | "crossing"))
                || f.tag("area:highway").is_some()
                || !matches!(f.tag("highway"), None | Some("services" | "rest_area")) => {
                if near(p.bounds()) { blocked.push(p.clone()); }
            }
            Geometry::Line(nodes) if nodes.len() > 1 => {
                let usual = match f.tag("highway") {
                    Some("footway" | "steps") => 1.8,
                    Some("path" | "bridleway") => 1.2,
                    Some("pedestrian" | "platform") => 4.,
                    Some("cycleway") => 2.4,
                    Some("track") => 2.6,
                    _ if matches!(f.tag("railway"), Some("rail" | "light_rail" | "narrow_gauge" | "funicular" | "tram")) => 4.4,
                    _ => continue,
                };
                let width = f.tag("width").and_then(|w| w.trim().trim_end_matches('m').trim().replace(',', ".").parse::<f64>().ok())
                    .filter(|w| w.is_finite() && *w > 0.).unwrap_or(usual).clamp(0.8, 12.);
                let [lo, hi] = geom::bounds(nodes.iter().map(|n| &n.1));
                if !near([lo - width / 2., hi + width / 2.]) { continue; }
                let line: Vec<_> = nodes.iter().map(|n| n.1).collect();
                blocked.extend(geom::stroke(&line, width, geom::Cap::Round).0);
            }
            _ => {}
        }
    }
    Shape::union(blocked)
}

pub fn paint(scene: &Scene, out: &mut Vec<Paint>) {
    let mut pads = vec![];
    let mut rows = vec![];
    let mut lots = vec![];
    let mut colours = vec![];
    let mut excluded = vec![];
    for f in &scene.inputs.features {
        let Geometry::Area(p) = &f.geometry else { continue };
        if !matches!(f.tag("amenity"), Some("parking" | "parking_space")) { continue; }
        let [lo, hi] = p.bounds();
        if !geom::overlaps(scene.within, [lo, hi]) { continue; }
        if !surface(f) {
            excluded.push(p.clone());
            continue;
        }
        if let Some(c) = f.tag("markings:colour") { colours.push((p, c)); }
        else if f.is("parking_space", "blue_zone") { colours.push((p, "blue_zone")); }
        let m = scene.inputs.frame.metre((lo + hi) / 2.);
        if f.is("amenity", "parking_space") {
            if !(0. ..=REACH).contains(&(lo.distance(hi) / m)) { continue; }
            if let Some(row) = row(f, p, m) { rows.push((row, m)); }
            pads.push(p.clone());
        } else if scene.inputs.photo.is_some() && p.area() >= 25. * m * m {
            lots.push(p);
        }
    }
    if rows.is_empty() && lots.is_empty() { return; }

    // Parking is land. Road paint's Canvas would keep only the portions on
    // a road, exactly what must stay clear here. Merge shared edges once.
    let roads = scene.roads;
    let pads = Shape::union(pads);
    let bounds: Vec<_> = pads.0.iter().chain(lots.iter().copied()).map(Polygon::bounds).collect();
    let blocked = obstacles(scene, &bounds, excluded);
    let clear = |s: &Shape| s.minus(&roads.asphalt).minus(&roads.sidewalk).minus(&roads.island).minus(&blocked).buffer(-INSET);
    // A space's own tag before its lot's. Never assume that a disabled
    // or charging bay has a particular paint colour.
    colours.sort_by(|a, b| a.0.area().total_cmp(&b.0.area()));
    let mut add = |stripes: Vec<Polygon>, open: &Shape, evidence, confidence| {
        let (mut yellow, mut blue, mut white) = (vec![], vec![], vec![]);
        for p in stripes {
            let at = p.centroid();
            let tag = colours.iter().find(|(area, _)| area.contains(at)).map(|&(_, c)| c);
            // A zone alone describes a restriction. Look for its paint.
            let measured = || scene.inputs.photo.as_ref().and_then(|photo| aerial::colour(photo, &p));
            match tag.filter(|&c| c != "blue_zone").or_else(measured) {
                Some("yellow") => yellow.push(p),
                Some("blue") => blue.push(p),
                None if tag == Some("blue_zone") => continue,
                _ => white.push(p),
            }
        }
        let yellow = Shape::union(yellow).and(open);
        let blue = Shape::union(blue).and(open).minus(&yellow);
        let white = Shape::union(white).and(open).minus(&yellow).minus(&blue);
        for (shape, material, rgb) in [(white, Material::PaintWhite, 0), (yellow, Material::PaintYellow, 0), (blue, Material::PaintWhite, 0x248abc)] {
            out.extend(shape.0.into_iter().filter(|p| p.area() > 0.08).map(|polygon| Paint {
                kind: Marking::Parking, material, rgb, evidence, confidence, deck: None, polygon,
            }));
        }
    };
    if !rows.is_empty() {
        let index = geom::Rows::new(&pads);
        let (mut ends, mut stripes) = (BTreeSet::new(), vec![]);
        for (r, m) in rows { r.stripes(m, &index, &mut ends, &mut stripes); }
        add(stripes, &clear(&pads), Evidence::Inferred, 0.);
    }
    if let Some(photo) = scene.inputs.photo.as_ref().filter(|_| !lots.is_empty()) {
        let [lo, hi] = scene.within;
        let local = Polygon::rectangle([lo - 40., hi + 40.]).into();
        let ground = Shape::union(lots.iter().copied().cloned()).and(&local);
        let open = clear(&ground).minus(&pads.buffer(0.3));
        if open.is_empty() { return; }
        let index = geom::Rows::new(&open);
        let stripes = lots.into_iter().flat_map(|p| aerial::stripes(photo, p, &scene.inputs.frame, &index)).collect();
        add(stripes, &open, Evidence::Detected, 0.8);
    }
}

/// In a lot with no individual spaces, require at least three actual stripes.
/// Work in true metres on the same patch in either unit at a seam. The
/// longest search across a mapped lot fits well inside the input margin.
mod aerial {
    use super::*;
    use crate::photo::{grid::fit, metres, STEP};
    use map_core::{Frame, Photo};

    type Line = [P; 2];

    fn tint([r, g, b]: [f32; 3]) -> [f32; 2] {
        let yellow = if r.min(g) > 125. && (r - g).abs() < 40. { (r.min(g) - b).max(0.) } else { 0. };
        let blue = if b > 120. && g - r > 10. && b - g > 12. { b - r } else { 0. };
        [yellow, blue]
    }

    /// A narrow coloured stripe, with a little room for the registration of
    /// the map to the photo. Test the rectangle before merging shared edges.
    pub fn colour(photo: &Photo, stripe: &Polygon) -> Option<&'static str> {
        let [a, b, _, d] = stripe.rings[0][..] else { return None };
        let left = (b - a).normalize().perp();
        let value = |p| photo.at(p).map_or([0.; 2], tint);
        for i in -2..=2 {
            let start = (a + d) / 2. + left * (f64::from(i) * STEP);
            let mut hits = [0; 2];
            for j in 0..15 {
                let p = start + (b - a) * ((f64::from(j) + 0.5) / 15.);
                for (k, v) in value(p).into_iter().enumerate() {
                    if v > 35. && v - value(p - left * 0.32)[k].max(value(p + left * 0.32)[k]) > 27. {
                        hits[k] += 1;
                        if hits[k] >= 9 { return Some(["yellow", "blue"][k]); }
                    }
                }
            }
        }
        None
    }

    /// Follow a narrow bright peak between two similar patches of asphalt.
    /// Read in both directions to cover diagonals of either handedness.
    fn lines(size: [usize; 2], light: &[f32], swap: bool) -> Vec<Line> {
        let [rows, cols] = if swap { [size[1], size[0]] } else { size };
        let at = |r: usize, c: usize| light[if swap { c * rows + r } else { r * cols + c }];
        let mut active: Vec<Vec<(f64, f64)>> = vec![];
        let mut found = vec![];
        for r in (0..rows + 4).step_by(2) {
            let x = metres(r, rows);
            let mut peaks = vec![];
            if r < rows {
                for c in 3..cols - 3 {
                    let v = at(r, c);
                    if v < 125. || v < at(r, c - 1) || v <= at(r, c + 1) { continue; }
                    let (a, b) = (at(r, c - 3), at(r, c + 3));
                    if a.min(b) < 48. || v - a.max(b) < 25. || (a - b).abs() > 28. { continue; }
                    // Estimate the peak between pixels. Rounding to the
                    // brighter pixel makes an oblique stripe jump sideways.
                    let left = v - at(r, c - 1);
                    let right = v - at(r, c + 1);
                    peaks.push(metres(c, cols) + STEP * 0.5 * f64::from((left - right) / (left + right)));
                }
            }
            active.retain_mut(|points| {
                let &(u, v) = points.last().unwrap();
                let (a, b) = points[0];
                let slope = (v - b) / (u - a).max(0.2);
                let target = v + slope * (x - u);
                let miss = |&i: &usize| (peaks[i] - target).abs();
                let k = peaks.partition_point(|&p| p < target);
                let best = (k.saturating_sub(1)..(k + 1).min(peaks.len())).min_by(|i, j| miss(i).total_cmp(&miss(j)));
                if let Some(i) = best.filter(|i| miss(i) < if points.len() == 1 { 0.27 } else { 0.17 }) {
                    points.push((x, peaks.remove(i)));
                    return true;
                }
                if x - u < 0.3 { return true; }
                // A little wear, never join two separate rows across an aisle.
                let (slope, start) = fit(points);
                // Apply the 12 cm tolerance normal to the fitted line.
                let scale = slope.hypot(1.);
                let span = (u - a) * scale;
                if (3.2..=28.).contains(&span) && slope.abs() <= 1. && 0.2 * points.len() as f64 >= (u - a) * 0.85
                    && points.iter().filter(|&&(x, y)| (slope * x + start - y).abs() < 0.12 * scale).count() * 20 >= 19 * points.len() {
                    found.push([a, u].map(|x| {
                        let y = slope * x + start;
                        if swap { P::new(y, x) } else { P::new(x, y) }
                    }));
                }
                false
            });
            active.extend(peaks.into_iter().map(|y| vec![(x, y)]));
        }
        found
    }

    /// Three neighbouring stripes at the same pitch. A diagonal row can
    /// stagger the ends by several metres.
    fn repeated(lines: &[Line]) -> Vec<Line> {
        // Bound pair comparisons even on a very busy texture. More stripes
        // than this cannot fit side by side in the largest patch.
        if lines.len() > 2048 { return vec![]; }
        let mut keep = vec![false; lines.len()];
        for (i, &[a, b]) in lines.iter().enumerate() {
            let along = (b - a).normalize();
            let length = b.distance(a);
            // Only immediate neighbours count. Otherwise every third stripe
            // of a narrow hatch or zebra could look like a row of bays.
            let mut sides = [None; 2];
            let mut nearest = [4.5; 2];
            for (j, &[mut c, mut d]) in lines.iter().enumerate() {
                if (d - c).dot(along) < 0. { std::mem::swap(&mut c, &mut d); }
                let shift = ((c - a) + (d - b)) / 2.;
                let pitch = along.perp_dot(shift);
                let side = usize::from(pitch > 0.);
                let reach = ((length + c.distance(d)) / 2. + 3.).min(9.);
                if !(0.3..=nearest[side]).contains(&pitch.abs()) || shift.dot(along).abs() > reach
                    || (d - c).normalize().dot(along) < 0.999 { continue; }
                nearest[side] = pitch.abs();
                sides[side] = Some((j, c - a, d - b));
            }
            let [Some((j, c, d)), Some((k, e, f))] = sides else { continue };
            let pitch = nearest[0].min(nearest[1]);
            let neighbours = [j, k].map(|n| lines[n][1] - lines[n][0]);
            let regular = pitch >= 1.95 && neighbours.iter().all(|v| (v.length() - length).abs() < 1.)
                && [c + e, d + f].iter().all(|&s| along.perp_dot(s).abs() < 0.3 && along.dot(s).abs() < 0.9);
            // On long, wide bays parked trucks often hide one end. Require
            // closer agreement in direction and keep only the visible parts.
            let trucks = pitch >= 3. && (nearest[0] - nearest[1]).abs() < 0.35
                && (length > 6. || neighbours.iter().any(|v| v.length() > 6.))
                && neighbours.iter().all(|v| v.normalize().dot(along).abs() > 0.9997);
            if regular || trucks { for n in [i, j, k] { keep[n] = true; } }
        }
        lines.iter().zip(keep).filter_map(|(&l, yes)| yes.then_some(l)).collect()
    }

    pub fn stripes(photo: &Photo, lot: &Polygon, frame: &Frame, open: &geom::Rows) -> Vec<Polygon> {
        let [lo, hi] = lot.bounds();
        let m = frame.metre((lo + hi) / 2.);
        if lo.distance(hi) <= REACH * m { return patch(photo, lot, m, open, [lo, hi], [lo, hi]); }

        // About 100 m a side. Only cells of this unit or touching it. Each
        // midpoint belongs to one cell, even at a seam. Up to two neighbour
        // pitches (10 m each, including stagger) and half a stripe (14 m)
        // beyond it can decide whether to keep a line.
        let side = frame.side / 16.;
        let cells = |a: f64, b: f64| ((a / side).floor() as i32).max(-9)..=((b / side).floor() as i32).min(8);
        let mut out = vec![];
        for x in cells(lo.x, hi.x) {
            for y in cells(lo.y, hi.y) {
                let a = P::new(f64::from(x), f64::from(y)) * side;
                let b = a + side;
                let window = [lo.max(a - 36. * m), hi.min(b + 36. * m)];
                out.extend(patch(photo, lot, m, open, window, [a, b]));
            }
        }
        out
    }

    fn patch(photo: &Photo, lot: &Polygon, m: f64, open: &geom::Rows, [lo, hi]: [P; 2], [from, to]: [P; 2]) -> Vec<Polygon> {
        // Adjacent windows must sample the same pixels. Even the two-row
        // stride of the scan has the same phase relative to the lot.
        let [a, b] = lot.bounds();
        let origin = (a + b) / 2.;
        let stride = 2. * STEP * m;
        let centre = origin + (((lo + hi) / 2. - origin) / stride).round() * stride;
        let extent = (hi - lo) / m;
        let [rows, cols] = extent.to_array().map(|s| 4 * (s / (4. * STEP)).ceil() as usize + 13);
        let sample = |i, j| centre + P::new(metres(i, rows), metres(j, cols)) * m;
        let covered = (0..rows).step_by(20).any(|i| (0..cols).step_by(20).any(|j| {
            let p = sample(i, j);
            open.contains(p) && photo.at(p).is_some()
        }));
        if !covered { return vec![]; }
        let light: Vec<_> = (0..rows * cols).map(|i| {
            let p = sample(i / cols, i % cols);
            photo.at(p).map_or(0., |[r, g, b]| {
                let light = r.min(g).min(b);
                let [yellow, blue] = tint([r, g, b]);
                if yellow > 35. { r.min(g) + 0.45 * yellow }
                else if blue > 35. { b + 0.45 * blue }
                else if r.max(g).max(b) - light <= 40. { light }
                else { 0. }
            })
        }).collect();
        let lines: Vec<_> = [false, true].into_iter().flat_map(|swap| lines([rows, cols], &light, swap))
            .filter_map(|[a, b]| {
                // Trim ends at the lot boundaries or kerbs. Reject a line
                // crossing an aisle, even if both ends look convincing.
                let steps = (a.distance(b) / 0.2).ceil() as usize;
                let at = |k| a.lerp(b, k as f64 / steps as f64);
                let inside = |k| {
                    let p = centre + at(k) * m;
                    lot.contains(p) && open.contains(p)
                };
                let start = (0..=steps).find(|&k| inside(k))?;
                let end = (start..=steps).rfind(|&k| inside(k))?;
                (at(start).distance(at(end)) >= 3.2 && (start..=end).all(inside)).then(|| [at(start), at(end)])
            }).collect();
        repeated(&lines).into_iter().filter(|&[a, b]| {
            let p = centre + (a + b) * (m / 2.);
            from.cmple(p).all() && to.cmpgt(p).all()
        }).map(|[a, b]| {
            let spot = Spot { at: centre + a * m, along: (b - a).normalize() };
            spot.rectangle([0., a.distance(b) * m], [-HALF * m, HALF * m])
        }).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{fixture, Country, Frame, Id, Inputs, Kind, Photo, Roads};

    fn feature(id: u64, tags: &str, geometry: Geometry) -> Feature {
        let tags = tags.split_whitespace().filter_map(|t| t.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect();
        Feature { id: Id::new(Kind::OsmWay, id), evidence: Evidence::Mapped, source: 0, tags, geometry }
    }

    fn area(id: u64, tags: &str, w: f64, h: f64) -> Feature {
        feature(id, tags, Geometry::Area(Polygon::rectangle([P::ZERO, P::new(w, h)])))
    }

    fn inputs(features: Vec<Feature>) -> Inputs {
        Inputs { features, ..fixture::town() }
    }

    fn painted(inputs: &Inputs, roads: &Roads) -> Shape {
        let m = crate::build(inputs, roads);
        Shape(m.paint.into_iter().filter(|p| p.kind == Marking::Parking).map(|p| {
            assert_eq!((p.deck, p.evidence, p.confidence), (None, Evidence::Inferred, 0.));
            p.polygon
        }).collect())
    }

    #[test]
    fn long_diagonal_bays_share_a_single_divider_and_both_mouths_stay_open() {
        let along = P::from_angle(0.37);
        let across = 4. * (along + along.perp());
        let stall = |i| {
            let a = across * i as f64;
            let b = a + 25. * along;
            // The way starts at an extra node midway down a side.
            let p = Polygon::new(vec![vec![a.lerp(b, 0.5), b, b + across, a + across, a]]);
            feature(i, "amenity=parking_space", Geometry::Area(p))
        };
        let mut lot = inputs(vec![stall(0), stall(1), stall(2)]);
        for country in [Country::CH, Country::IT, Country::AT, Country::SI] {
            lot.country = country;
            let (roads, _) = map_roads::build(&lot);
            assert!(roads.roads.is_empty() && roads.asphalt.is_empty());
            let stripes = painted(&lot, &roads);
            assert_eq!(stripes.0.len(), 4);
            let shared = stripes.0.iter().find(|p| p.contains(across + 12. * along)).unwrap();
            assert!((shared.area() - 24.8 * 0.12).abs() < 0.02);
            for i in 0..3 {
                let middle = across * (i as f64 + 0.5);
                assert!(!stripes.contains(middle) && !stripes.contains(middle + 25. * along));
            }
        }
    }

    #[test]
    fn only_an_unambiguous_row_of_spaces_uses_capacity() {
        let group = area(1, "amenity=parking_space capacity=6", 15., 5.);
        let stripes = painted(&inputs(vec![group]), &Roads::default());
        assert_eq!(stripes.0.len(), 7);
        for i in 1..6 { assert!(stripes.contains(P::new(i as f64 * 2.5, 2.5))); }
        for f in [
            area(1, "amenity=parking capacity=6", 15., 5.),
            area(1, "amenity=parking hgv=designated capacity:hgv=8", 32., 20.),
            area(1, "highway=rest_area capacity=6", 15., 5.),
            area(1, "amenity=parking_space capacity=2", 5., 5.),
            area(1, "amenity=parking_space capacity=5", 16., 10.),
            area(1, "amenity=parking_space capacity=5 orientation=parallel", 12., 5.),
            area(1, "amenity=parking_space capacity=5 orientation=diagonal", 12., 5.),
            area(1, "amenity=parking_space capacity=3000000000", 15., 5.),
            area(1, "amenity=parking_space capacity=unknown", 2.5, 5.),
            feature(1, "amenity=parking_space", Geometry::Point(P::ZERO)),
        ] { assert!(painted(&inputs(vec![f]), &Roads::default()).is_empty()); }
    }

    #[test]
    fn two_inline_trucks_share_a_short_edge() {
        let pair = vec![
            area(1, "amenity=parking_space parking_space=hgv", 20., 3.6),
            feature(2, "amenity=parking_space", Geometry::Area(Polygon::rectangle([P::new(20., 0.), P::new(40., 3.6)]))),
        ];
        let grouped = vec![area(1, "amenity=parking_space parking_space=hgv orientation=parallel capacity=2", 40., 3.6)];
        for spaces in [pair, grouped] {
            let stripes = painted(&inputs(spaces), &Roads::default());
            assert!(stripes.contains(P::new(20., 1.8)));
            for x in [0.05, 10., 30., 39.95] { assert!(!stripes.contains(P::new(x, 1.8))); }
        }
    }

    #[test]
    fn no_paint_on_an_aisle_or_surveyed_refuge() {
        let lot = inputs(vec![
            area(1, "amenity=parking_space parking_space=hgv capacity=4", 16., 21.),
            feature(2, "highway=service service=parking_aisle", Geometry::Line(vec![(1, P::new(-10., 10.)), (2, P::new(30., 10.))])),
            Feature { evidence: Evidence::Surveyed, ..area(3, "survey:surface=island", 5., 4.) },
            Feature { evidence: Evidence::Surveyed, ..area(4, "survey:surface=walk", 10., 2.) },
        ]);
        let (roads, _) = map_roads::build(&lot);
        let stripes = painted(&lot, &roads);
        assert!(stripes.contains(P::new(4., 6.)) && stripes.contains(P::new(4., 18.)));
        for surface in [&roads.asphalt, &roads.sidewalk, &roads.island] {
            assert!(!surface.is_empty() && stripes.and(surface).is_empty());
        }
        assert!(!stripes.contains(P::new(4., 10.)));
    }

    #[test]
    fn a_separate_cycleway_and_platform_overrule_a_stall() {
        let lot = inputs(vec![
            area(1, "amenity=parking_space parking_space=hgv", 4., 22.),
            feature(2, "highway=cycleway width=3,0m", Geometry::Line(vec![(1, P::new(-4., 10.)), (2, P::new(10., 10.))])),
            area(3, "public_transport=platform", 5., 3.),
        ]);
        let (roads, _) = map_roads::build(&lot);
        assert!(roads.asphalt.is_empty());
        let stripes = painted(&lot, &roads);
        for y in [1., 8.6, 10., 11.4] { assert!(!stripes.contains(P::new(0.08, y))); }
        for y in [4., 8., 12., 20.] { assert!(stripes.contains(P::new(0.08, y))); }
    }

    #[test]
    fn a_mapped_or_surveyed_lane_needs_no_centreline_to_stay_clear() {
        for tag in ["highway=service area=yes", "area:highway=service", "survey:surface=road", "survey:surface=bus"] {
            let mut lane = area(2, tag, 10., 3.);
            if tag.starts_with("survey") { lane.evidence = Evidence::Surveyed; }
            let lot = inputs(vec![
                area(1, "amenity=parking_space parking_space=hgv", 4., 22.), lane,
                area(3, "highway=services", 60., 60.),
            ]);
            let (roads, _) = map_roads::build(&lot);
            assert!(roads.asphalt.is_empty());
            let stripes = painted(&lot, &roads);
            assert!(stripes.contains(P::new(0.08, 4.)) && !stripes.contains(P::new(0.08, 2.)), "{tag}");
        }
    }

    #[test]
    fn respects_negative_tags_on_space_or_parent_and_unmapped_holes() {
        for tag in ["markings=no", "markings:colour=unknown", "indoor=yes", "covered=yes", "parking=underground", "parking=multi-storey", "surface=gravel",
            "surface=grass_paver", "layer=1", "level=-1", "bridge=yes", "location=roof", "building=garage"] {
            let parent = area(1, &format!("amenity=parking {tag}"), 20., 20.);
            let child = area(2, "amenity=parking_space", 2.5, 5.);
            let single = area(1, &format!("amenity=parking_space {tag}"), 2.5, 5.);
            for lot in [inputs(vec![parent, child]), inputs(vec![single])] {
                assert!(painted(&lot, &Roads::default()).is_empty(), "{tag}");
            }
        }
        let ring = |size| Polygon::rectangle([P::ZERO, P::new(2.5, 5.) * size]).rings.remove(0);
        let hole = ring(0.5).into_iter().map(|p| p + 0.5).collect();
        let p = Polygon::new(vec![ring(1.), hole]);
        let space = feature(1, "amenity=parking_space", Geometry::Area(p));
        assert!(painted(&inputs(vec![space]), &Roads::default()).is_empty());
    }

    #[test]
    fn two_units_agree_on_a_truck_bay_at_their_edge() {
        let south = fixture::town().frame;
        let north = Frame::new(map_format::TileId { y: south.tile.y - 1, ..south.tile });
        let at = P::new(30., south.side / 2.);
        let m = south.metre(at);
        let across = |frame: Frame, p| {
            let (lat, lon) = south.unproject(at + m * p);
            frame.project(lat, lon)
        };
        // Very close to the pitch limit in true metres.
        for frame in [south, north] {
            let p = Polygon::rectangle([across(frame, P::new(0., -11.)), across(frame, P::new(2.5501, 11.))]);
            let lot = Inputs { frame, ..inputs(vec![feature(1, "amenity=parking_space", Geometry::Area(p))]) };
            let stripes = painted(&lot, &Roads::default());
            assert_eq!(stripes.0.len(), 2);
            for x in [0.03, 2.52] { assert!(stripes.contains(across(frame, P::new(x, 0.)))); }
        }
    }

    fn photograph(pixel: impl Fn(P) -> [u8; 3]) -> Inputs {
        let rgb: Vec<_> = (0..320 * 320).map(|i| {
            let p = (P::new((i % 320) as f64, (i / 320) as f64) - 159.5) * P::new(0.1, -0.1);
            pixel(p)
        }).collect();
        let lot = Polygon::rectangle([P::splat(-15.), P::splat(15.)]);
        let mut input = inputs(vec![feature(1, "amenity=parking", Geometry::Area(lot))]);
        input.photo = Some(Photo::new(320, &rgb, P::splat(160.), glam::DMat2::from_diagonal(P::new(10., -10.)), 0.1, 0));
        input
    }

    fn lot_photo(along: P, centres: &[f64], length: f64, width: f64) -> Inputs {
        // The ends stagger by a pitch, as on a 45 degree aisle.
        photograph(|p| {
            let ink = centres.iter().any(|&c| (along.perp_dot(p) - c).abs() < width / 2. && (along.dot(p) - c).abs() < length / 2.);
            if ink { [227; 3] } else { [90; 3] }
        })
    }

    #[test]
    fn an_aerial_row_measures_only_the_visible_dividers() {
        for (angle, pitch, length) in [(0.37, 3.7, 19.), (-1.2, 2.5, 5.), (std::f64::consts::FRAC_PI_4, 3.6, 16.)] {
            let along = P::from_angle(angle);
            let lot = lot_photo(along, &[-pitch, 0., pitch], length, 0.16);
            let marks = crate::build(&lot, &Roads::default());
            assert_eq!(marks.paint.len(), 3);
            for c in [-pitch, 0., pitch] {
                let at = (along + along.perp()) * c;
                let stripe = marks.paint.iter().find(|p| p.polygon.contains(at)).unwrap();
                assert_eq!((stripe.kind, stripe.evidence), (Marking::Parking, Evidence::Detected));
                assert!((stripe.polygon.area() / 0.12 - length).abs() < 0.6);
            }
        }
    }

    #[test]
    fn oblique_rows_keep_their_colour_between_pixels() {
        for (degrees, width, paint, rgb) in [
            (34_f64, 0.12, [225; 3], 0), (46., 0.16, [225; 3], 0), (81., 0.12, [130, 157, 205], 0x248abc),
        ] {
            let along = P::from_angle(degrees.to_radians());
            let lot = photograph(|p| {
                let p = p - P::new(0.035, -0.025);
                let ink = [-2.5, 0., 2.5].iter().any(|&c| {
                    (along.perp_dot(p) - c).abs() < width / 2. && (along.dot(p) - c).abs() < 2.5
                });
                if ink { paint } else { [110; 3] }
            });
            let marks = crate::build(&lot, &Roads::default());
            assert_eq!(marks.paint.len(), 3, "{degrees}");
            assert!(marks.paint.iter().all(|p| p.rgb == rgb && p.material == Material::PaintWhite), "{degrees}");
        }
    }

    #[test]
    fn adjacent_units_find_the_same_row_across_four_photo_windows() {
        let along = P::from_angle(0.43);
        let centres = [-3.7, 0., 3.7];
        let south = fixture::town().frame;
        let north = Frame::new(map_format::TileId { y: south.tile.y - 1, ..south.tile });
        for (frame, sign) in [(south, 1.), (north, -1.)] {
            let mut lot = lot_photo(along, &centres, 19., 0.16);
            lot.frame = frame;
            let at = P::new(0., sign * frame.side / 2.);
            let m = frame.metre(at);
            let sheet = &mut lot.photo.as_mut().unwrap().sheets[0];
            sheet.matrix *= 1. / m;
            sheet.origin -= sheet.matrix * at;
            let bounds = [P::new(-128., -41.), P::new(158., 54.)].map(|p| at + p * m);
            lot.features[0].geometry = Geometry::Area(Polygon::rectangle(bounds));
            let marks = crate::build(&lot, &Roads::default());
            assert_eq!(marks.paint.len(), 3);
            for c in centres {
                let point = at + m * c * (along + along.perp());
                let p = marks.paint.iter().find(|p| p.polygon.contains(point)).unwrap();
                assert!((p.polygon.area() / (0.12 * m * m) - 19.).abs() < 0.6);
            }
        }
    }

    #[test]
    fn long_parallel_stripes_stop_at_missing_imagery_and_never_cross_an_aisle() {
        let lot = photograph(|p| {
            if p.y.abs() < 1. && p.x > 1. { return [0; 3]; }
            let ink = [-4., 0., 4.].iter().any(|&y| (p.y - y).abs() < 0.08 && p.x.abs() < 10.);
            if ink { [230; 3] } else { [90; 3] }
        });
        let stripes = crate::build(&lot, &Roads::default());
        assert_eq!(stripes.paint.len(), 3);
        let seen = |x, y| stripes.paint.iter().any(|p| p.polygon.contains(P::new(x, y)));
        assert!(seen(-6., 0.) && !seen(6., 0.) && seen(6., 4.));
        let aisle = Polygon::rectangle([P::new(-6., -12.), P::new(-2., 12.)]);
        let roads = Roads { asphalt: aisle.into(), ..Roads::default() };
        assert!(crate::build(&lot, &roads).paint.is_empty());
    }

    #[test]
    fn only_tags_or_narrow_yellow_paint_give_yellow_dividers() {
        let mut lot = photograph(|p| {
            if p.x.abs() > 3. { return [90; 3]; }
            if p.y.abs() < 0.08 { [230, 217, 83] } else if (p.y.abs() - 2.5).abs() < 0.08 { [225; 3] } else { [90; 3] }
        });
        let marks = crate::build(&lot, &Roads::default());
        assert_eq!(marks.paint.len(), 3);
        for p in marks.paint {
            assert_eq!(p.material, if p.polygon.contains(P::ZERO) { Material::PaintYellow } else { Material::PaintWhite });
        }
        lot.features = vec![area(1, "amenity=parking_space", 5., 2.5)];
        let marks = crate::build(&lot, &Roads::default());
        assert_eq!(marks.paint.iter().filter(|p| p.material == Material::PaintYellow).count(), 1);
        for (tag, colour) in [("markings:colour=yellow", Material::PaintYellow), ("parking_space=disabled", Material::PaintWhite)] {
            let lot = inputs(vec![area(1, &format!("amenity=parking_space {tag}"), 2.5, 5.)]);
            let marks = crate::build(&lot, &Roads::default());
            assert_eq!(marks.paint.len(), 2);
            assert!(marks.paint.iter().all(|p| p.material == colour));
        }
    }

    #[test]
    fn blue_paint_needs_a_tag_or_a_narrow_blue_stripe() {
        let mut lot = photograph(|p| {
            if p.x.abs() < 3. && [-2.5, 0., 2.5].iter().any(|&y| (p.y - y).abs() < 0.08) {
                [130, 157, 205]
            } else { [140; 3] }
        });
        let marks = crate::build(&lot, &Roads::default());
        assert_eq!(marks.paint.len(), 3);
        assert!(marks.paint.iter().all(|p| p.evidence == Evidence::Detected && p.rgb == 0x248abc));
        lot.features = vec![area(1, "amenity=parking_space parking_space=blue_zone", 5., 2.5)];
        let marks = crate::build(&lot, &Roads::default());
        assert_eq!(marks.paint.len(), 2);
        assert!(marks.paint.iter().all(|p| p.evidence == Evidence::Inferred && p.rgb == 0x248abc));
        lot.photo = None;
        assert!(painted(&lot, &Roads::default()).is_empty());
        lot.features = vec![area(1, "amenity=parking_space markings:colour=blue", 5., 2.5)];
        let marks = crate::build(&lot, &Roads::default());
        assert_eq!(marks.paint.len(), 2);
        assert!(marks.paint.iter().all(|p| p.rgb == 0x248abc));
        lot.photo = photograph(|_| [66, 139, 188]).photo;
        lot.features = vec![area(1, "amenity=parking_space", 5., 2.5)];
        assert!(crate::build(&lot, &Roads::default()).paint.iter().all(|p| p.rgb == 0));
    }

    #[test]
    fn a_photo_needs_a_row_on_open_pavement() {
        for (positions, width) in [
            (&[][..], 0.16), (&[-3., 0.][..], 0.16), (&[-2., 0., 4.][..], 0.16), (&[-3., 0., 3.][..], 1.8),
            (&[-3., -2., -1., 0., 1., 2., 3.][..], 0.16),
        ] {
            let lot = lot_photo(P::X, positions, 5., width);
            assert!(crate::build(&lot, &Roads::default()).paint.is_empty());
        }
        let mut lot = lot_photo(P::X, &[-3., 0., 3.], 5., 0.16);
        let aisle = Polygon::rectangle([P::new(-10., -1.), P::new(10., 1.)]);
        let roads = Roads { asphalt: aisle.into(), ..Roads::default() };
        assert!(crate::build(&lot, &roads).paint.is_empty());
        lot.features.push(area(2, "amenity=parking_space", 5., 2.5));
        assert_eq!(painted(&lot, &Roads::default()).0.len(), 2);
        lot.features.clear();
        assert!(crate::build(&lot, &Roads::default()).paint.is_empty());
    }
}
