//! Heights on existing footprints only. A nearby roof, tree or basement
//! mustn't become the height of a street. Accept a simple roof only if its
//! planes agree with most of the building returns across the footprint.
use super::{Cell, Raster, SIDE};
use crate::areas::{Item, Shape};
use crate::crs::Crs;
use crate::Error;
use map_core::{geom::oriented_box, Id, Polygon, P};
use std::collections::BTreeMap;
use std::path::Path;

pub(super) fn list(region: &str) -> String {
    format!("regions/{region}/roofs.tsv")
}

/// Each outline belongs to just one sheet, even at a corner shared by four.
pub(super) fn outlines(items: &[Item]) -> BTreeMap<Cell, Vec<(Id, Polygon)>> {
    let mut out = BTreeMap::<_, Vec<_>>::new();
    for item in items {
        let Shape::Area(rings) = &item.shape else { continue };
        if !item.tags.contains_key("building") || rings.len() != 1 || rings[0].len() > 80 { continue; }
        if ["building:part", "height", "building:height", "min_height", "roof:height", "roof:levels", "roof:angle", "roof:shape"].iter().any(|k| item.tags.contains_key(*k)) { continue; }
        let ring = rings[0].iter().map(|&[lat, lon]| P::from(Crs::Lv95.project(lat, lon))).collect();
        let polygon = Polygon::new(vec![ring]);
        let [lo, hi] = polygon.bounds();
        if !(28. ..12_000.).contains(&polygon.area()) || (hi - lo).max_element() > 180. { continue; }
        let centre = (lo + hi) / 2000.;
        out.entry((centre.x.floor() as i64, centre.y.floor() as i64)).or_default().push((item.id, polygon));
    }
    out
}

pub(super) fn measure(houses: &[(Id, Polygon)], sheets: &BTreeMap<Cell, Raster>, text: &mut String) {
    let sample = |x: i64, y: i64| {
        let n = SIDE as i64;
        let sheet = sheets.get(&(x.div_euclid(n), y.div_euclid(n)))?;
        Some(sheet.roofs[(y.rem_euclid(n) * n + x.rem_euclid(n)) as usize])
    };
    for (id, outline) in houses {
        if let Some((shape, height, rise)) = fit(outline, sample) {
            text.push_str(&format!("{}\t{shape}\t{height:.2}\t{rise:.2}\n", id.0));
        }
    }
}

/// Apply the locked measurements by ID, before projection and tile hashing.
pub(crate) fn attach<'a>(cache: &Path, region: &str, items: impl Iterator<Item = &'a mut Item>) -> Result<(), Error> {
    let path = cache.join(list(region));
    let text = std::fs::read_to_string(&path).map_err(Error::at(&path))?;
    let bad = || Error(format!("{}: unexpected roof", path.display()));
    let mut roofs = BTreeMap::new();
    for line in text.lines() {
        let mut values = line.split('\t');
        let (Some(id), Some(shape @ ("flat" | "gabled" | "hipped")), Some(height), Some(rise), None) =
            (values.next(), values.next(), values.next(), values.next(), values.next()) else { return Err(bad()); };
        roofs.insert(Id(id.parse().map_err(|_| bad())?), [shape, height, rise]);
    }
    for item in items {
        let Some(values) = roofs.get(&item.id) else { continue };
        for (name, value) in ["scan:roof", "scan:height", "scan:rise"].into_iter().zip(values) {
            item.tags.insert(name.into(), (*value).into());
        }
    }
    Ok(())
}

fn fit(outline: &Polygon, sample: impl Fn(i64, i64) -> Option<u8>) -> Option<(&'static str, f64, f64)> {
    let (centre, along, half) = oriented_box(&outline.rings[0]);
    if half.y < 2. { return None; }
    let [[west, south], [east, north]] = outline.bounds().map(|p| (p * 2.).floor().to_array().map(|v| v as i64));
    // Decimate large buildings. Count missing cells as holes in the
    // evidence and reject a footprint that runs off the available sheets.
    let step = (half.x / 12.).ceil() as usize;
    let mut count = 0;
    let mut hits = vec![];
    for y in (south..=north).step_by(step) {
        for x in (west..=east).step_by(step) {
            let p = (P::new(x as f64, y as f64) + 0.5) * 0.5;
            if !outline.contains(p) { continue; }
            count += 1;
            match sample(x, y)? {
                0 => continue,
                255 => return None,
                h => {
                    let d = p - centre;
                    let edge = half - P::new(d.dot(along), d.dot(along.perp())).abs();
                    hits.push(([edge.y, edge.min_element()], f64::from(h) * 0.25));
                }
            }
        }
    }
    if hits.len() < 36 || hits.len() * 4 < count * 3 { return None; }
    hits.sort_unstable_by(|a, b| a.1.total_cmp(&b.1));
    let n = hits.len();
    let median = hits[n / 2].1;
    if median < 2.6 { return None; }
    if hits[n * 9 / 10].1 - hits[n / 10].1 <= 0.75 { return Some(("flat", median, 0.)); }

    // As in the builder, a gable rises with distance from the long walls,
    // a hip with distance from the nearest of the four walls. A single
    // pitch is meaningful only on a nearly rectangular building.
    if outline.area() < 0.80 * 4. * half.x * half.y { return None; }
    let mut best = None;
    let mut error = 0.40;
    for (i, kind) in ["gabled", "hipped"].into_iter().enumerate() {
        // Trim chimneys and low returns from the sides for the initial
        // line fit. Judge it on all returns, including the ends.
        let fit = &hits[n / 20..n - n / 20];
        let mut sum = P::ZERO;
        let mut cross = P::ZERO;
        for &(dist, h) in fit {
            let p = P::new(dist[i], h);
            sum += p;
            cross += p * p.x;
        }
        let mean = sum / fit.len() as f64;
        let diff = cross - sum * mean.x;
        if diff.x <= 1e-5 { continue; }
        let slope = diff.y / diff.x;
        let base = mean.y - mean.x * slope;
        let rise = half.y * slope;
        if !(0.17..1.2).contains(&slope) || !(1. ..8.).contains(&rise) || base < 2.35 || rise > base { continue; }
        let mut residuals: Vec<_> = hits.iter().map(|(d, h)| (h - (base + d[i] * slope)).abs()).collect();
        let residual = *residuals.select_nth_unstable_by(n * 4 / 5, f64::total_cmp).1;
        if residual < error {
            best = Some((kind, base + rise, rise));
            error = residual;
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn footprints_need_a_consistent_complete_roof() {
        // The north-east quarter lies on the next sheet in both directions.
        let building = Polygon::rectangle([P::new(990., 995.), P::new(1010., 1005.)]);
        let read = |kind: u32| fit(&building, |x, y| {
            let dx = 20. - (x as f64 + 0.5 - 2000.).abs();
            let dy = 10. - (y as f64 + 0.5 - 2000.).abs();
            Some(match kind {
                0 if x == 1991 && y < 1998 => 54, // one chimney
                0 => 40,
                1 => 40 + dy.ceil() as u8,
                2 => 40 + dx.min(dy).ceil() as u8,
                3 => if x <= 2000 { 64 } else { 28 },
                4 => if x < 2003 { 0 } else { 32 },
                _ => 255,
            })
        });
        assert_eq!(read(0), Some(("flat", 10., 0.)));
        for (i, shape) in [(1, "gabled"), (2, "hipped")] {
            let (kind, h, rise) = read(i).unwrap();
            assert_eq!(kind, shape);
            assert!((h - 12.625).abs() < 0.01 && (rise - 2.5).abs() < 0.01);
        }
        for i in 3..=5 { assert!(read(i).is_none()); }
        assert!(fit(&building, |x, y| (x < 2000 || y < 2000).then_some(25)).is_none());
    }
}
