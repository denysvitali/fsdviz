//! Recover the pitch between payment lanes where only the lane count or
//! carriageway width is known. Require a row of repeated stripes across
//! the bank. A single line, or a vehicle, is insufficient.
use crate::{graph::Network, tags};
use map_core::{geom, Divider, Evidence, Geometry, Inputs, Note, Road, Shape, Structure, P};

struct Row {
    station: f64,
    offsets: Vec<f64>,
}

#[derive(Clone, Copy, Debug)]
struct Layout {
    lanes: u32,
    width: f64,
    score: f64,
}

/// Test regularly spaced dividers. A small common displacement accounts
/// for the alignment between OSM and the orthophoto. Return a score only
/// when the outer lanes on both sides have independent support.
fn support(rows: &[Row], lanes: u32, pitch: f64, shift: f64) -> Option<f64> {
    let mut stripes = 0;
    let mut quality = 0.;
    let mut sides = [false; 2];
    for i in 1..lanes {
        let k = f64::from(lanes) * 0.5 - f64::from(i);
        let expected = k * pitch + shift;
        let mut score = 0.;
        let mut hits = 0;
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for row in rows {
            let d = row.offsets.iter().map(|x| (x - expected).abs()).fold(f64::INFINITY, f64::min);
            if d > 0.42 { continue; }
            lo = lo.min(row.station);
            hi = hi.max(row.station);
            score += 1. - (d / 0.5).powi(2);
            hits += 1;
        }
        if hi - lo < 5. { continue; }
        if i * 3 <= lanes { sides[0] = true; }
        if i * 3 >= 2 * lanes { sides[1] = true; }
        stripes += 1;
        // Long solid stripes get no more votes than five independent
        // samples. Keep their residuals so a wider fit can still win.
        quality += score * 5. / f64::from(hits.max(5));
    }
    if !sides[0] || !sides[1] || stripes < 2 || stripes * 2 < lanes - 1 { return None; }
    Some(quality / f64::from(lanes - 1) - shift.abs() * 0.08)
}

/// Fit one missing dimension. If the width alone was supplied, exclude
/// harmonic aliases where e.g. every other line could be a divider.
fn fit(rows: &[Row], count: Option<u32>, width: Option<f64>, limit: f64) -> Option<Layout> {
    if count.is_some() == width.is_some() || rows.len() < 4 { return None; }
    let mut best: Option<Layout> = None;
    let mut second = 0f64;
    for lanes in 3..=24 {
        if count.is_some_and(|n| n != lanes) { continue; }
        let mut candidate: Option<Layout> = None;
        let ticks = if width.is_some() { 0..=0 } else { 74..=110 };
        for tick in ticks {
            let pitch = width.map_or(f64::from(tick) * 0.05, |w| w / f64::from(lanes));
            let w = pitch * f64::from(lanes);
            if !(3.4..=5.5).contains(&pitch) || w > limit + 0.01 { continue; }
            for by in -5..=5 {
                let Some(score) = support(rows, lanes, pitch, f64::from(by) * 0.15) else { continue };
                if candidate.is_none_or(|c| c.score < score) { candidate = Some(Layout { lanes, width: w, score }); }
            }
        }
        let Some(layout) = candidate else { continue };
        if best.is_none_or(|b| b.score < layout.score) {
            if let Some(b) = best { second = b.score; }
            best = Some(layout);
        } else {
            second = second.max(layout.score);
        }
    }
    best.filter(|b| b.score > 1.4 && b.score > second * 1.25)
}

fn valid(r: &Road) -> bool {
    r.structure == Structure::Ground && !r.unpaved && !r.roundabout && r.speed <= 80
        && matches!(r.class.as_str(), "motorway" | "motorway_link" | "trunk" | "trunk_link")
}

fn pieces(net: &Network, origin: usize, at: f64) -> Vec<(usize, f64)> {
    let mut out = vec![(origin, at)];
    for sign in [-1., 1.] {
        let (mut i, mut station) = (origin, at);
        loop {
            let r = &net.roads[i];
            let node = if sign < 0. { r.from } else { r.to };
            let distance = if sign < 0. { station } else { geom::length(&r.line) - station };
            if distance >= 56. { break; }
            let Some(arms) = net.arms.get(&node) else { break };
            if arms.len() != 2 { break; }
            let Some(next) = arms.iter().find(|a| a.road != i && a.start == (sign > 0.)) else { break };
            let o = &net.roads[next.road];
            if out.iter().any(|p| p.0 == next.road) || !valid(o) || o.oneway != r.oneway || o.lanes != r.lanes
                || o.forward != r.forward || o.layer != r.layer || o.width_evidence != r.width_evidence
                || (r.width - o.width).abs() > 0.25 || arms[0].away.dot(arms[1].away) > -0.96 { break; }
            i = next.road;
            station = if sign < 0. { geom::length(&o.line) + distance } else { -distance };
            out.push((i, station));
        }
    }
    out
}

/// Cap widening at the nearer eave or parallel carriageway. The calibrated
/// width is centred on the mapped road, just like a tagged one.
fn room(inputs: &Inputs, net: &Network, at: P, along: P, parts: &[(usize, f64)]) -> f64 {
    let across = along.perp();
    let road = &net.roads[parts[0].0];
    let mut half = tags::width_limit(&road.class, road.lanes) * 0.5;
    for f in &inputs.features {
        let Geometry::Area(a) = &f.geometry else { continue };
        if !f.is("building", "roof") || !a.contains(at) { continue; }
        for cut in Shape::from(a.clone()).clip(&[at - across * 90., at + across * 90.], true) {
            if geom::project(&cut, at).1 > 0.01 { continue; }
            half = half.min(at.distance(cut[0])).min(at.distance(cut[cut.len()-1]));
        }
    }
    for (i, other) in net.roads.iter().enumerate() {
        if other.structure != Structure::Ground || parts.iter().any(|p| p.0 == i) { continue; }
        let (s, d) = geom::project(&other.line, at);
        if d >= half + other.width * 0.5 { continue; }
        let Some((p, dir)) = geom::at(&other.line, s) else { continue };
        if (p - at).dot(along).abs() < 4. && dir.dot(along).abs() > 0.9 {
            half = half.min(d - other.width * 0.5);
        }
    }
    2. * half
}

pub fn measure(inputs: &Inputs, net: &mut Network, notes: &mut Vec<Note>) {
    let Some(photo) = &inputs.photo else { return };
    for f in &inputs.features {
        let Geometry::Point(point) = f.geometry else { continue };
        if !f.is("barrier", "toll_booth") || f.is("access", "no") || f.is("location", "underground") || f.is("indoor", "yes") { continue; }
        let Some((i, at, _)) = net.roads.iter().enumerate().filter(|(_, r)| valid(r)).filter_map(|(i,r)| {
            let (s, d) = geom::project(&r.line, point);
            (d < 0.6).then_some((i, s, d))
        }).min_by(|a,b| a.2.total_cmp(&b.2)) else { continue };
        let r = &net.roads[i];
        let count = (r.lanes >= 3).then_some(r.lanes);
        let width = (r.width_evidence == Evidence::Mapped).then_some(r.width);
        if count.is_some() == width.is_some() || !matches!(r.width_evidence, Evidence::Mapped | Evidence::Inferred) { continue; }
        let parts = pieces(net, i, at);
        // Never split a mapped lane. A default lane count carries no such
        // guarantee, but the width must then be known on every piece.
        if count.is_none() && !r.oneway { continue; }
        if parts.iter().any(|&(j, gate)| {
            let way = &net.roads[j];
            // Don't change a long road outside the next tile's margin.
            if gate.abs().max((geom::length(&way.line) - gate).abs()) > 175. { return true; }
            let Some(tagged) = inputs.features.iter().find(|w| w.id == way.id) else { return true };
            tagged.is("lane_markings", "no") || count.is_none() &&
                tagged.tags.keys().any(|k| k.split(':').any(|part| part == "lanes"))
        }) { continue; }
        let Some((p, along)) = geom::at(&r.line, at) else { continue };
        let limit = width.unwrap_or_else(|| room(inputs, net, p, along, &parts).min(f64::from(r.lanes) * 5.5));
        if limit < 10.2 { continue; }
        let parts = pieces(net, i, at);
        let mut rows = vec![];
        for &(j, gate) in &parts {
            let line = &net.roads[j].line;
            let len = geom::length(line);
            for station in (-54..=54).step_by(3).map(f64::from) {
                if station.abs() < 18. || !(0. ..len).contains(&(gate + station)) { continue; }
                let Some((p, dir)) = geom::at(line, gate + station) else { continue };
                let hits = map_core::toll_photo::dividers(photo, p, dir, limit);
                let offsets = hits.into_iter().filter(|hit| hit.confidence >= 0.95).map(|hit| hit.left).collect();
                rows.push(Row { station, offsets });
            }
        }
        let Some(layout) = fit(&rows, count, width, limit) else { continue };
        if width.is_none() && layout.width < r.width + 0.5 { continue; }
        for (j, _) in parts {
            let way = &mut net.roads[j];
            if count.is_none() {
                way.lanes = layout.lanes;
                way.forward = layout.lanes;
                way.divider = Divider::Dashed;
            } else {
                way.width = layout.width;
                way.width_evidence = Evidence::Detected;
            }
        }
        notes.push(Note { stage: "toll-photo", at: point, text: format!("{} lanes across {:.1} m from repeated dividers", layout.lanes, layout.width) });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bank(n: u32, pitch: f64) -> Vec<Row> {
        (0..8).map(|j| {
            let mut offsets: Vec<_> = (1..n).filter(|&k| (k + j) % 4 != 0).map(|k| {
                (f64::from(n) * 0.5 - f64::from(k)) * pitch + 0.3 + f64::from((k + 3 * j) % 7) * 0.02 - 0.06
            }).collect();
            offsets.push(-0.9 + f64::from(j) * 0.37);
            Row { station: 19. + f64::from(j) * 3., offsets }
        }).collect()
    }

    #[test]
    fn repeated_dividers_can_supply_a_missing_count_or_pitch() {
        for (lanes, pitch) in [(4, 4.1), (5, 4.25), (11, 5.1), (22, 5.)] {
            let rows = bank(lanes, pitch);
            let width = f64::from(lanes) * pitch;
            let count = fit(&rows, None, Some(width), width).expect("regular bank");
            assert_eq!(count.lanes, lanes);
            let measured = fit(&rows, Some(lanes), None, 120.).unwrap();
            assert!((measured.width - width).abs() < 0.2, "{measured:?}");
            assert!(fit(&rows, Some(lanes), Some(width), 120.).is_none());
        }
    }

    #[test]
    fn isolated_or_one_sided_paint_cannot_widen_a_plaza() {
        let mut rows = bank(8, 5.);
        assert!(fit(&rows, Some(8), None, 30.).is_none());
        assert!(fit(&rows, None, None, 50.).is_none());
        assert!(fit(&rows[..2], Some(8), None, 50.).is_none());
        for r in &mut rows { r.offsets.retain(|&x| x < 0.); }
        assert!(fit(&rows, Some(8), None, 50.).is_none());
    }
}
