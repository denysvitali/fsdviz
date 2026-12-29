//! Operators sometimes publish a rebuilt plaza before the new markings
//! are visible in an orthophoto. Use those counts only for a whole pair
//! of banks that fits the mapped canopy and both approaches.
use super::{apron, banks::{Bank, Gate}, pieces, tapers};
use crate::graph::Network;
use map_core::toll_photo::Channels;
use map_core::{geom, Evidence, Geometry, Inputs, Polygon, Shape, TollFan};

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
    let pitch = record.tag("clear_width")?.parse::<f64>().ok()? + 1.36;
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
    let plan = |k: usize, along: map_core::P| {
        let (i, s, id) = gates[k];
        let road = &net.roads[i];
        let count = counts[k];
        if !(road.lanes..=road.lanes + 2).contains(&count) { return None; }
        let centre = middle - along.perp() * (0.5 * (total - widths[k]));
        let row = Channels { centre, along, count, pitch };
        let mut fan = apron::spread(inputs, net, &pieces(net, i, s), id, row, true)?;
        if tapers::obstructed(inputs, &fan.apron, &road.line, road.width) { return None; }
        fan.register = Some(record.id);
        Some((Bank::compact(inputs, net, gates[k], &fan)?, fan))
    };
    let (first, x) = plan(0, along)?;
    let (second, y) = plan(1, -along)?;
    Some(([first, second], vec![x, y]))
}
