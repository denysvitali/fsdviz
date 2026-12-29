//! A short bridge often ends level with the edge of the street below it.
//! At an oblique crossing its outer lane can still be over the cutting.
use super::{Arm, Network};
use crate::grade::EDGE;
use crate::index::{cross, Index};
use map_core::{geom, Structure};

pub(super) fn fit(net: &mut Network) {
    let mut moves = vec![];
    let mut ground = None;
    for arms in net.arms.values() {
        let [a, b] = arms[..] else { continue };
        let (deck, bank) = if net.roads[a.road].structure == Structure::Bridge { (a, b) } else { (b, a) };
        let upper = &net.roads[deck.road];
        let approach = &net.roads[bank.road];
        if upper.structure != Structure::Bridge || approach.structure != Structure::Ground
            || !matches!(upper.class.as_str(), "motorway" | "motorway_link" | "trunk" | "trunk_link")
            // A climbing lane or shoulder lane often ends at the bridge.
            // Clear the wider bank, but leave large flares alone.
            || upper.class != approach.class || upper.lanes.abs_diff(approach.lanes) > 1 || deck.away.dot(bank.away) > -0.96 { continue; }
        let index = ground.get_or_insert_with(|| Index::new(net.roads.iter().map(|r| if r.structure == Structure::Ground { &r.line[..] } else { &[] })));
        let line = net.outward(deck);
        let m = net.frame.metre(line[0]);
        let mut extra = 0f64;
        for w in geom::slice(&line, 0., 24. * m).windows(2) {
            for (i, j) in index.segments(geom::bounds(w)) {
                if i == bank.road { continue; }
                let lower = &net.roads[i];
                let segment = [lower.line[j], lower.line[j + 1]];
                if cross([w[0], w[1]], segment).is_none() { continue; }
                let dir = (segment[1] - segment[0]).normalize_or_zero();
                let sin = bank.away.perp_dot(dir).abs();
                if sin < 0.4 { continue; }
                let wall = lower.width / 2. + lower.left.sidewalk.max(lower.right.sidewalk) + EDGE;
                let corner = upper.width.max(approach.width) * 0.5 * bank.away.dot(dir).abs();
                let distance = (line[0] - segment[0]).perp_dot(dir).abs();
                if distance < wall + corner {
                    extra = extra.max((wall + corner + 0.6 * m - distance) / sin);
                }
            }
        }
        if (0.05 * m..=8. * m).contains(&extra) { moves.push((deck, bank, extra)); }
    }
    for (deck, bank, extra) in moves { extend(net, deck, bank, extra); }
}

/// Move only the shared end of two ways. Keep the original path and the
/// stations of every other mapped node, including a nearby second bridge.
fn extend(net: &mut Network, deck: Arm, bank: Arm, extra: f64) {
    let road = net.outward(bank);
    let len = geom::length(&road);
    let nodes = &net.nodes[bank.road];
    let nearest = if bank.start { nodes[1].1 } else { len - nodes[nodes.len() - 2].1 };
    if nearest < extra + 1. { return; }
    let mut span = geom::slice(&road, 0., extra);
    span.reverse();
    span.pop();
    span.extend(net.outward(deck));
    let bank_line = geom::slice(&road, extra, len);
    for (arm, mut line, change) in [(deck, span, extra), (bank, bank_line, -extra)] {
        let nodes = &mut net.nodes[arm.road];
        if arm.start {
            for (_, s) in &mut nodes[1..] { *s += change; }
        } else {
            line.reverse();
            nodes.last_mut().unwrap().1 += change;
        }
        net.roads[arm.road].line = line;
    }
}
