//! A short bridge often ends level with the edge of the street below it.
//! At an oblique crossing its outer lane can still be over the cutting.
//! The same problem occurs where an underpass opens below a surface road.
use super::{Arm, Network};
use crate::grade::EDGE;
use crate::index::{cross, Index};
use map_core::{geom, Road, Structure};

pub(super) fn fit(net: &mut Network) {
    let mut moves = vec![];
    let mut ground = None;
    for arms in net.arms.values() {
        let [a, b] = arms[..] else { continue };
        let (deck, bank) = if net.roads[a.road].structure == Structure::Ground { (b, a) } else { (a, b) };
        let span = &net.roads[deck.road];
        let approach = &net.roads[bank.road];
        if span.structure == Structure::Ground || approach.structure != Structure::Ground
            || span.class != approach.class || span.lanes.abs_diff(approach.lanes) > 1 || deck.away.dot(bank.away) > -0.96 { continue; }
        let index = ground.get_or_insert_with(|| Index::new(net.roads.iter().map(|r| if r.structure == Structure::Ground { &r.line[..] } else { &[] })));
        if span.structure == Structure::Tunnel {
            if let Some(extra) = portal(net, index, deck, bank) { moves.push((deck, bank, extra)); }
            continue;
        }
        // A climbing lane or shoulder lane often ends at the bridge.
        // Clear the wider bank, but leave large flares alone.
        let line = net.outward(deck);
        let m = net.frame.metre(line[0]);
        let mut extra = 0f64;
        for w in geom::slice(&line, 0., 24. * m).windows(2) {
            for (i, j) in index.segments(geom::bounds(w)) {
                if i == bank.road { continue; }
                let lower = &net.roads[i];
                if !highway(span) && !highway(lower) { continue; }
                let segment = [lower.line[j], lower.line[j + 1]];
                if cross([w[0], w[1]], segment).is_none() { continue; }
                let dir = (segment[1] - segment[0]).normalize_or_zero();
                let sin = bank.away.perp_dot(dir).abs();
                if sin < 0.4 { continue; }
                let wall = lower.width / 2. + lower.left.sidewalk.max(lower.right.sidewalk) + EDGE;
                let corner = span.width.max(approach.width) * 0.5 * bank.away.dot(dir).abs();
                let distance = (line[0] - segment[0]).perp_dot(dir).abs();
                if distance < wall + corner {
                    extra = extra.max((wall + corner + 0.6 * m - distance) / sin);
                }
            }
        }
        if (0.05 * m..=24. * m).contains(&extra) { moves.push((deck, bank, extra)); }
    }
    for (deck, bank, extra) in moves { extend(net, deck, bank, extra); }
}

fn highway(road: &Road) -> bool {
    matches!(crate::tags::kind(&road.class), "motorway" | "trunk")
}

/// An uncovered approach cuts a trench across everything at ground level.
/// Only move a portal when the bore actually crosses a highway near that end.
/// At a shallow angle even the footpath can reach into the upper lanes long
/// after the lower centreline is clear. Trace the whole mouth along the bend.
fn portal(net: &Network, ground: &Index, bore: Arm, bank: Arm) -> Option<f64> {
    let line = net.outward(bore);
    let m = net.frame.metre(line[0]);
    let mut above = vec![];
    for w in geom::slice(&line, 0., 30. * m).windows(2) {
        for (i, j) in ground.segments(geom::bounds(w)) {
            let r = &net.roads[i];
            if i != bank.road && highway(r) && r.layer >= net.roads[bore.road].layer && !above.contains(&i)
                && cross([w[0], w[1]], [r.line[j], r.line[j + 1]]).is_some() { above.push(i); }
        }
    }
    if above.is_empty() { return None; }
    let line = net.outward(bank);
    let approach = &net.roads[bank.road];
    let half = approach.width.max(net.roads[bore.road].width) / 2. + approach.left.sidewalk.max(approach.right.sidewalk) + EDGE;
    let steps = (half / m).ceil() as i32;
    let clear = |d: &f64| {
        let Some((p, dir)) = geom::at(&line, *d) else { return false };
        above.iter().all(|&i| {
            let r = &net.roads[i];
            (-steps..=steps).all(|k| {
                let q = p + dir.perp() * (half * f64::from(k) / f64::from(steps));
                geom::project(&r.line, q).1 >= r.width / 2. + 0.7 * m
            })
        })
    };
    let extra = (0..=48).map(|k| f64::from(k) * 0.5 * m).find(clear)?;
    (extra > 0. && geom::length(&line) > extra + 5. * m).then_some(extra)
}

/// Move only the shared end of two ways. Keep the original path and the
/// stations of every other mapped node, including a nearby second bridge.
fn extend(net: &mut Network, deck: Arm, bank: Arm, extra: f64) {
    let road = net.outward(bank);
    let len = geom::length(&road);
    let nodes = &net.nodes[bank.road];
    let nearest = if bank.start { nodes[1].1 } else { len - nodes[nodes.len() - 2].1 };
    // A wide street skew to a motorway can need most of its short
    // approach. Keep at least a metre before the next mapped node.
    let m = net.frame.metre(road[0]);
    let extra = match net.roads[deck.road].structure {
        Structure::Bridge => extra.min(nearest - m),
        _ if nearest < extra + m => return,
        _ => extra,
    };
    if extra < 0.05 * m { return; }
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
        net.refresh_arms(arm.road);
    }
}
