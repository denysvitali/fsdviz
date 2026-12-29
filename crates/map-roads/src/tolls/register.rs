//! Operators sometimes publish a rebuilt plaza before the new markings
//! are visible in an orthophoto. Use those counts only for a whole pair
//! of banks that fits the mapped canopy and both approaches.
use super::{apron, banks::{Bank, Gate}, pieces, tapers};
use crate::graph::Network;
use map_core::toll_photo::Channels;
use map_core::{geom, Evidence, Geometry, Inputs, P, Polygon, Shape, Structure, TollFan, TollMerge};

pub(super) fn fit(inputs: &Inputs, net: &Network, gates: &[Gate; 2], roof: &Polygon) -> Option<([Bank; 2], Vec<TollFan>)> {
    let mut records = inputs.features.iter().filter(|f| f.evidence == Evidence::Surveyed
        && f.is("survey:register", "toll_plaza") && matches!(f.geometry, Geometry::Point(p) if roof.contains(p)));
    let record = records.next()?;
    if records.next().is_some() { return None; }
    let [(i, s, _), (j, t, _)] = *gates;
    let (a, b) = (&net.roads[i], &net.roads[j]);
    if !a.oneway || !b.oneway || a.speed.max(b.speed) > 60 || a.layer != b.layer || a.lanes.min(b.lanes) < 2 { return None; }
    let (p, dir) = geom::at(&a.line, s)?;
    let (q, other) = geom::at(&b.line, t)?;
    let along = (dir - other).try_normalize()?;
    if dir.dot(other) > -0.98 || (q - p).dot(along).abs() > 6. || along.perp_dot(q - p) <= 0. { return None; }
    let bearing = record.tag("direction")?.parse::<f64>().ok()?.to_radians();
    let dot = along.x * bearing.sin() + along.y * bearing.cos();
    if dot.abs() < 0.96 { return None; }
    let count = |key| record.tag(key)?.parse::<u32>().ok();
    let mut counts = [count("channels:forward")?, count("channels:backward")?];
    if dot < 0. { counts.reverse(); }
    // A published clear width does not include an island. The width
    // of the island and the central divider are estimates.
    let pitch = record.tag("clear_width")?.parse::<f64>().ok()? + TollFan::ISLAND;
    let median = 1.6;
    let widths = counts.map(|n| pitch * f64::from(n));
    let total = widths[0] + widths[1] + median;
    let origin = (p + q) * 0.5;
    let across = along.perp();
    let span = Shape::from(roof.clone()).clip(&[origin - across * 120., origin + across * 120.], true);
    let [span] = span.as_slice() else { return None };
    let (left, right) = (*span.first()?, *span.last()?);
    let length = left.distance(right);
    if !(total..=total + 20.).contains(&length) { return None; }
    let middle = (left + right) * 0.5;
    let plan = |k: usize, along: P| {
        let (i, s, id) = gates[k];
        let road = &net.roads[i];
        let count = counts[k];
        if !(road.lanes..=road.lanes + 2).contains(&count) { return None; }
        let centre = middle - along.perp() * (0.5 * (total - widths[k]));
        let row = Channels { centre, along, count, pitch };
        let mut fan = apron::spread(inputs, net, &pieces(net, i, s), id, row, apron::Approach::Short)?;
        if tapers::obstructed(inputs, &fan.apron, &road.line, road.width) { return None; }
        fan.register = Some(record.id);
        Some((Bank::compact(inputs, net, gates[k], &fan)?, fan))
    };
    let (first, x) = plan(0, along)?;
    let (second, y) = plan(1, -along)?;
    Some(([first, second], vec![x, y]))
}
/// Join a measured concrete pad to the next ordinary cross-section of
/// asphalt. Follow the actual connected ways, preserving the lane count
/// and the bend there. Never continue across a fork, an island or a wall.
fn connection(net: &Network, mut i: usize, at: f64, direction: f64, reach: f64) -> Option<(TollMerge, Vec<usize>)> {
    let mut path = vec![];
    let mut station = at;
    let mut distance = 0.;
    let target = reach + 62.;
    loop {
        if path.contains(&i) { return None; }
        path.push(i);
        let r = &net.roads[i];
        let length = geom::length(&r.line);
        let s = (station + direction * (target - distance)).clamp(0., length);
        distance += (s - station).abs();
        if let Some(next) = tapers::next(net, i, direction > 0.).filter(|_| distance + 0.01 < target) {
            i = next.road;
            station = if next.start { 0. } else { geom::length(&net.roads[i].line) };
            continue;
        }
        if distance < reach + 30. { return None; }
        let (centre, dir) = geom::at(&r.line, s)?;
        return Some((TollMerge { centre, side: dir.perp() * (r.width / 2.), lanes: r.lanes }, path));
    }
}

pub(super) fn extend(inputs: &Inputs, net: &Network, fan: &mut TollFan, through: P, slab: &Polygon) {
    let Some((i, station, _)) = net.roads.iter().enumerate().filter_map(|(i,r)| {
        if !r.oneway || !super::valid(r) { return None; }
        let (s, d) = geom::project(&r.line, through);
        (d < 0.3).then_some((i, s, d))
    }).min_by(|a,b| a.2.total_cmp(&b.2)) else { return };
    let half = fan.pitch * f64::from(fan.channels) / 2.;
    let axis = fan.along;
    let side = axis.perp() * half;
    for (k, sign) in [-1., 1.].into_iter().enumerate() {
        let reach = slab.rings[0].iter().map(|&p| sign * axis.dot(p - fan.centre)).fold(0., f64::max);
        if !(fan.approach[k]..=80.).contains(&reach) { continue; }
        let Some((join, path)) = connection(net, i, station, sign, reach) else { continue };
        if join.lanes < 2 || join.lanes > fan.channels || join.side.normalize_or_zero().dot(axis.perp()) < 0.96 { continue; }
        let end = fan.centre + axis * (sign * reach);
        // Allow the two edges to converge at different rates. A very
        // sharp turn or a lane on the opposite bank is not a merge.
        if [-1., 1.].into_iter().any(|s| {
            let d = join.centre - end + (join.side - side) * s;
            axis.perp_dot(d).abs() > sign * axis.dot(d) * 0.45
        }) { continue; }
        let far = [join.centre + join.side, join.centre - join.side];
        let points = [fan.centre + side, end + side, far[0], far[1], end - side, fan.centre - side];
        let area = Polygon::new(vec![points.to_vec()]);
        if tapers::obstructed(inputs, &area, &net.roads[i].line, net.roads[i].width) { continue; }
        let bounds = area.bounds();
        let occupied = Shape::from(area.clone());
        if net.roads.iter().enumerate().any(|(j,r)| {
            !path.contains(&j) && r.layer == net.roads[i].layer && r.structure == Structure::Ground
                && geom::overlaps(bounds, geom::bounds(&r.line)) && !occupied.clip(&r.line, true).is_empty()
        }) { continue; }
        let combined = Shape::union([fan.apron.clone(), area]);
        let [polygon] = combined.0.as_slice() else { continue };
        fan.apron = polygon.clone();
        fan.approach[k] = reach;
        fan.merges[k] = Some(join);
    }
}
