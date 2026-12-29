//! Broad warning bars ahead of a bank. The bar ends give a second
//! measurement of the paved width where the through road has narrowed.
use super::tapers;
use crate::graph::Network;
use map_core::{geom, Geometry, Inputs, Photo, Polygon, Road, Shape, TollFan, P};

#[derive(Clone, Copy, Debug)]
struct Row {
    d: f64,
    low: f64,
    high: f64,
    depth: f64,
    support: f64,
}

impl Row {
    fn width(self) -> f64 { self.high - self.low }

    fn middle(self) -> f64 { 0.5 * (self.low + self.high) }

    fn polygon(self, centre: P, along: P) -> Polygon {
        let at = centre - self.d * along;
        let (a, b) = (at + self.low * along.perp(), at + self.high * along.perp());
        let half = along * (self.depth * 0.5);
        Polygon::quad([a - half, a + half, b + half, b - half])
    }
}

/// Along the direction of travel a bar is substantially brighter than
/// both adjacent strips. Allow a few metres of occlusion across the bar.
fn scan(photo: &Photo, centre: P, along: P, width: f64, d: f64) -> Option<Row> {
    let half = (width * 1.3).min(54.) as i32;
    let mut spans = vec![];
    let mut last = -half - 10;
    for k in -half..=half {
        let p = centre - along * d + along.perp() * (f64::from(k) * 0.5);
        let Some([r, g, b]) = photo.at(p) else { continue };
        let light = r.min(g).min(b);
        if light < 189. || r.max(g).max(b) - light > 38. { continue; }
        let flank = |x| photo.at(p + along * x).map(|[r, g, b]| r.min(g).min(b));
        let (Some(before), Some(after)) = (flank(-1.65), flank(1.65)) else { continue };
        if light - before.max(after) < 10. || light - (before + after) * 0.5 < 13. { continue; }
        if k - last > 7 { spans.push((k, k, 0)); }
        if let Some((_, end, n)) = spans.last_mut() {
            *end = k;
            *n += 1;
        }
        last = k;
    }
    let (a, b, n) = spans.into_iter().filter(|&(a, b, n)| {
        b - a >= 16 && n * 3 >= 2 * (b - a + 1) && a > -half && b < half
    }).max_by_key(|&(_, _, n)| n)?;
    let support = f64::from(n) / f64::from(b - a + 1);
    Some(Row { d, low: f64::from(a) * 0.5 - 0.25, high: f64::from(b) * 0.5 + 0.25, depth: 0.25, support })
}

fn rows(photo: &Photo, centre: P, along: P, width: f64) -> Vec<Row> {
    let mut rows = vec![];
    let mut group = vec![];
    let mut flush = |group: &mut Vec<Row>| {
        if (3..=10).contains(&group.len()) {
            let d = (group[0].d + group[group.len() - 1].d) * 0.5;
            let depth = group.len() as f64 * 0.25;
            group.sort_by(|a, b| a.width().total_cmp(&b.width()));
            rows.push(Row { d, depth, ..group[group.len() / 2] });
        }
        group.clear();
    };
    for i in 136..=352 {
        let d = f64::from(i) * 0.25;
        let Some(row) = scan(photo, centre, along, width, d) else { flush(&mut group); continue };
        if group.last().is_some_and(|prev| (row.middle() - prev.middle()).abs() > 4.) { flush(&mut group); }
        group.push(row);
    }
    flush(&mut group);
    rows
}

/// Require repeated transverse paint within a single taper. This excludes
/// a crossing, two stop lines or one bright row of waiting vehicles.
fn taper(strips: &[Row], width: f64, near: f64) -> Option<&[Row]> {
    let mut matches = strips.windows(3).filter(|rows| {
        let (first, last) = (rows[0], rows[2]);
        if first.d <= near + 2. || !(0.7..=1.2).contains(&(first.width() / width))
            || last.width() > first.width() * 0.92 || first.middle().abs() > 0.2 * width { return false; }
        let step = rows[1].d - first.d;
        rows.windows(2).all(|w| {
            let (a, b) = (w[0], w[1]);
            let gap = b.d - a.d;
            (7. ..=20.).contains(&gap) && (gap - step).abs() < 4.
                && b.low >= a.low - 1. && b.high <= a.high + 1.
                && (b.middle() - a.middle()).abs() < gap * 0.35
                && (b.depth - a.depth).abs() <= 0.5
        })
    });
    let strip = matches.next()?;
    matches.next().is_none().then_some(strip)
}

pub(super) fn extend(inputs: &Inputs, net: &Network, road: &Road, fan: &mut TollFan) {
    let Some(photo) = &inputs.photo else { return };
    let (centre, along) = (fan.centre, fan.along);
    let width = fan.pitch * f64::from(fan.channels);
    let strips = rows(photo, centre, along, width);
    let near = fan.approach[0];
    let Some(taper) = taper(&strips, width, near) else { return };

    // Follow the main approach even if a service slip branches off at
    // the shoulder. Keep the through lane count and merge unchanged.
    let at = |d: f64, y: f64| centre - along * d + along.perp() * y;
    for row in taper {
        let p = at(row.d, row.middle());
        if !net.roads.iter().any(|r| {
            if !r.oneway || !super::valid(r) || road.class != r.class || road.layer != r.layer { return false; }
            let (s, distance) = geom::project(&r.line, p);
            distance < r.width / 2. && geom::at(&r.line, s).is_some_and(|(_, h)| h.dot(along) > 0.92)
        }) { return; }
    }

    // Join the measured ends of the bars to the near apron. Where a
    // barrier or kerb rules this out leave the original surface alone.
    let mut low = vec![at(near, -0.5 * width)];
    let mut high = vec![at(near, 0.5 * width)];
    for row in taper {
        for d in [row.d - row.depth / 2., row.d + row.depth / 2.] {
            low.push(at(d, row.low - 0.3));
            high.push(at(d, row.high + 0.3));
        }
    }
    low.extend(high.into_iter().rev());
    let extra = Polygon::new(vec![low]);
    if tapers::obstructed(inputs, &extra, &road.line, road.width)
        || inputs.features.iter().any(|f| matches!(f.geometry, Geometry::Point(p) if f.toll_stop() && extra.contains(p))) { return; }
    let combined = Shape::union([fan.apron.clone(), extra]);
    let [area] = combined.0.as_slice() else { return };
    fan.apron = area.clone();
    fan.bars = taper.iter().map(|row| (row.polygon(centre, along), row.support)).collect();
}
