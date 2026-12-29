//! A short bridge often ends level with the edge of the street below it.
//! At an oblique crossing its outer lane can still be over the cutting.
//! The same problem occurs where an underpass opens below a surface road.
use super::{Arm, Network};
use crate::grade::EDGE;
use crate::index::{cross, Index};
use map_core::{geom, Road, Structure, P};

impl Network {
    /// A two-way bridge can meet the two carriageways of a divided
    /// street at the same node. Each must continue its share of the lanes.
    pub(crate) fn divided_bank(&self, deck: Arm, a: Arm, b: Arm) -> bool {
        let span = &self.roads[deck.road];
        span.structure == Structure::Bridge && !span.oneway && a.start != b.start
            && span.lanes == self.roads[a.road].lanes + self.roads[b.road].lanes
            && [a, b].iter().all(|arm| {
                let bank = &self.roads[arm.road];
                bank.structure == Structure::Ground && bank.oneway && bank.class == span.class
                    && arm.away.dot(deck.away) < -0.7
            })
    }
}

fn approach(net: &Network, arms: &[Arm]) -> Option<(Arm, Arm, Option<Arm>)> {
    let deck = *arms.iter().find(|a| net.roads[a.road].structure != Structure::Ground)?;
    let mut rest = arms.iter().copied().filter(|a| a.road != deck.road);
    let bank = rest.next()?;
    let span = &net.roads[deck.road];
    let road = &net.roads[bank.road];
    // A local street may change class at the portal while the same
    // lanes carry straight on. Check the whole mouth against the road above.
    let local = |r: &Road| matches!(r.class.as_str(), "residential" | "unclassified" | "road");
    let continuation = span.structure == Structure::Tunnel && local(span) && local(road)
        && span.lanes == road.lanes && span.oneway == road.oneway && (!road.oneway || deck.start != bank.start);
    let other = match arms.len() {
        2 if road.structure == Structure::Ground && (span.class == road.class || continuation)
            && span.lanes.abs_diff(road.lanes) <= 1 && deck.away.dot(bank.away) <= -0.96 => None,
        3 => {
            let other = rest.next()?;
            if !net.divided_bank(deck, bank, other) || bank.away.dot(other.away) < 0.9 { return None; }
            Some(other)
        }
        _ => return None,
    };
    Some((deck, bank, other))
}

pub(super) fn fit(net: &mut Network) {
    circles(net);
    let mut moves = vec![];
    let mut ground = None;
    for arms in net.arms.values() {
        let Some((deck, bank, other)) = approach(net, arms) else { continue };
        let span = &net.roads[deck.road];
        let approach = &net.roads[bank.road];
        let along = other.map_or(bank.away, |arm| (arm.away + bank.away).normalize());
        let index = ground.get_or_insert_with(|| Index::new(net.roads.iter().map(|r| if r.structure == Structure::Ground { &r.line[..] } else { &[] })));
        if span.structure == Structure::Tunnel {
            if let Some(extra) = portal(net, index, deck, bank) { moves.push((deck, bank, other, extra)); }
            continue;
        }
        // A climbing lane or shoulder lane often ends at the bridge.
        // Clear the wider bank, but leave large flares alone.
        let line = net.outward(deck);
        let m = net.frame.metre(line[0]);
        let mut extra = 0f64;
        for w in geom::slice(&line, 0., 24. * m).windows(2) {
            for (i, j) in index.segments(geom::bounds(w)) {
                if i == bank.road || other.is_some_and(|arm| i == arm.road) { continue; }
                let lower = &net.roads[i];
                if !highway(span) && !highway(lower) { continue; }
                let segment = [lower.line[j], lower.line[j + 1]];
                if cross([w[0], w[1]], segment).is_none() { continue; }
                let dir = (segment[1] - segment[0]).normalize_or_zero();
                let sin = along.perp_dot(dir).abs();
                let wall = lower.width / 2. + lower.left.sidewalk.max(lower.right.sidewalk) + EDGE;
                let corner = span.width.max(approach.width) * 0.5 * along.dot(dir).abs();
                let distance = (line[0] - segment[0]).perp_dot(dir).abs();
                // A shallow crossing can still clear the entire footway
                // within the available approach. Test the projected run
                // before dividing, which also rules out parallel roads.
                let short = wall + corner - distance;
                if short > 0. && short + 0.6 * m <= 24. * m * sin {
                    extra = extra.max((short + 0.6 * m) / sin);
                }
            }
        }
        if extra >= 0.05 * m { moves.push((deck, bank, other, extra)); }
    }
    for (deck, bank, other, extra) in moves {
        if let Some(b) = other { divide(net, deck, bank, b, extra); }
        else { extend(net, deck, bank, extra); }
    }
}

fn highway(road: &Road) -> bool {
    matches!(crate::tags::kind(&road.class), "motorway" | "trunk")
}

/// An uncovered approach cuts a trench across everything at ground level.
/// Only move a portal next to a crossing near that end of the bore.
/// At a shallow angle even the footpath can reach into the upper lanes long
/// after the lower centreline is clear. Trace the whole mouth along the bend.
fn portal(net: &Network, ground: &Index, bore: Arm, bank: Arm) -> Option<f64> {
    let line = net.outward(bore);
    let m = net.frame.metre(line[0]);
    let span = &net.roads[bore.road];
    let mut above = vec![];
    for w in geom::slice(&line, 0., 30. * m).windows(2) {
        for (i, j) in ground.segments(geom::bounds(w)) {
            let r = &net.roads[i];
            let major = highway(r) || highway(span) && matches!(crate::tags::kind(&r.class), "primary" | "secondary");
            if i != bank.road && major && r.layer >= span.layer && !above.contains(&i)
                && cross([w[0], w[1]], [r.line[j], r.line[j + 1]]).is_some() { above.push(i); }
        }
    }
    if above.is_empty() { return None; }
    // The upper road can be split at a junction on the roof. Include
    // the next piece of the same street when measuring the far edge.
    let crossings = above.len();
    for k in 0..crossings {
        let road = &net.roads[above[k]];
        for node in [road.from, road.to] {
            for arm in &net.arms[&node] {
                let next = &net.roads[arm.road];
                if next.id == road.id && next.structure == Structure::Ground && !above.contains(&arm.road) {
                    above.push(arm.road);
                }
            }
        }
    }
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
    if let Some(extra) = (0..=48).map(|k| f64::from(k) * 0.5 * m).find(clear) {
        if extra == 0. { return None; }
        if geom::length(&line) > extra + 5. * m { return Some(extra); }
    }
    // A few metres of common pavement can remain under the upper
    // street until the fork. Leave the fork and both branches in place
    // and continue the roof to the junction.
    let n = geom::length(&line);
    let fork = if bank.start { approach.to } else { approach.from };
    let arms = &net.arms[&fork];
    (highway(span) && span.oneway && approach.oneway && n <= 12. * m && arms.len() == 3
        && arms.iter().all(|a| {
            let road = &net.roads[a.road];
            road.structure == Structure::Ground && road.oneway && highway(road)
                && (a.road == bank.road || a.start == bank.start)
        })).then_some(n)
}

/// Move the shared end of two ways. Keep the original path and the
/// position of every other mapped node, including a nearby second bridge.
fn extend(net: &mut Network, deck: Arm, bank: Arm, extra: f64) {
    let road = net.outward(bank);
    let len = geom::length(&road);
    // Preserve a completely covered piece and its source nodes rather
    // than collapsing them into the end of the longer bore.
    if net.roads[deck.road].structure == Structure::Tunnel && extra == len {
        net.roads[bank.road].structure = Structure::Tunnel;
        net.roads[bank.road].layer = net.roads[deck.road].layer;
        return;
    }
    // A wide street skew to a motorway can need most of its short
    // approach. Keep bridges short of the next mapped node. A tunnel
    // mouth has to clear the whole crossing even on a winding approach.
    let m = net.frame.metre(road[0]);
    let extra = match net.roads[deck.road].structure {
        Structure::Bridge => extra.min(available(net, bank) - m),
        _ if len < extra + m => return,
        _ => extra,
    };
    if extra < 0.05 * m { return; }
    let mut span = geom::slice(&road, 0., extra);
    span.reverse();
    span.pop();
    span.extend(net.outward(deck));
    let bank_line = geom::slice(&road, extra, len);
    // Junctions split the approach, but shape points and crossings
    // can lie inside it. Rebase their stations on the extended bore.
    let mut covered = vec![];
    if extra > available(net, bank) {
        let old = geom::length(&net.roads[deck.road].line);
        let join = if bank.start { net.roads[bank.road].from } else { net.roads[bank.road].to };
        net.nodes[bank.road].retain(|&(node, station)| {
            let d = if bank.start { station } else { len - station };
            if node == join || d >= extra { return true; }
            covered.push((node, if deck.start { extra - d } else { old + d }));
            false
        });
        if bank.start == deck.start { covered.reverse(); }
    }
    update(net, deck, span, extra);
    update(net, bank, bank_line, -extra);
    if !covered.is_empty() {
        let nodes = &mut net.nodes[deck.road];
        let at = if deck.start { 1 } else { nodes.len() - 1 };
        nodes.splice(at..at, covered);
    }
}

fn available(net: &Network, arm: Arm) -> f64 {
    let nodes = &net.nodes[arm.road];
    if arm.start { nodes[1].1 } else { geom::length(&net.roads[arm.road].line) - nodes[nodes.len() - 2].1 }
}

/// Carry the common bridge to the centre of the two approaches. Stop
/// before either carriageway has diverged by more than half a lane,
/// and leave at least half the run to its next mapped point for the taper.
fn divide(net: &mut Network, deck: Arm, a: Arm, b: Arm, extra: f64) {
    let mut span = net.outward(deck);
    let m = net.frame.metre(span[0]);
    let distance = extra.min(0.5 * available(net, a).min(available(net, b))).min(10. * m);
    if distance < m { return; }
    let [mut left, mut right] = [a, b].map(|arm| {
        let road = net.outward(arm);
        geom::slice(&road, distance, geom::length(&road))
    });
    if left[0].distance(right[0]) > 3. * m { return; }
    let at = (left[0] + right[0]) * 0.5;
    left[0] = at;
    right[0] = at;
    span.insert(0, at);
    for (arm, line) in [(a, left), (b, right), (deck, span)] {
        let change = geom::length(&line) - geom::length(&net.roads[arm.road].line);
        update(net, arm, line, change);
    }
}

fn update(net: &mut Network, arm: Arm, mut line: Vec<P>, change: f64) {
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

/// A bridge can finish on the lip of a small roundabout, with too little
/// ground between the mapped end and the ring for the approach to touch
/// down. Carry the two adjoining arcs on the slab if they overlap the cut.
fn circles(net: &mut Network) {
    let mut raised = vec![];
    let mut ground = None;
    for arms in net.arms.values() {
        let Some((deck, bank, None)) = approach(net, arms) else { continue };
        let bridge = &net.roads[deck.road];
        let stub = &net.roads[bank.road];
        let m = net.frame.metre(stub.line[0]);
        if bridge.structure != Structure::Bridge || geom::length(&stub.line) > 6. * m || stub.roundabout { continue; }
        let node = if bank.start { stub.to } else { stub.from };
        let ring = &net.arms[&node];
        if ring.len() != 3 { continue; }
        let mut arcs = ring.iter().filter(|a| a.road != bank.road).map(|a| a.road);
        let (Some(a), Some(b)) = (arcs.next(), arcs.next()) else { continue };
        if a == b || ![a, b].iter().all(|&i| {
            let r = &net.roads[i];
            r.structure == Structure::Ground && r.roundabout && geom::length(&r.line) < 24. * m
        }) { continue; }
        let index = ground.get_or_insert_with(|| Index::roads(&net.roads));
        let line = net.outward(deck);
        let overlap = geom::slice(&line, 0., 12. * m).windows(2).any(|w| {
            index.segments(geom::bounds(w)).into_iter().any(|(i, j)| {
                let r = &net.roads[i];
                if !highway(r) || r.structure != Structure::Ground || cross([w[0], w[1]], [r.line[j], r.line[j + 1]]).is_none() { return false; }
                [a, b].iter().all(|&k| {
                    let arc = &net.roads[k];
                    let (near, far) = if arc.from == node { (arc.line[0], *arc.line.last().unwrap()) } else { (*arc.line.last().unwrap(), arc.line[0]) };
                    let reach = (arc.width + r.width) / 2. + EDGE * m;
                    geom::project(&r.line, near).1 < reach && geom::project(&r.line, far).1 > reach
                })
            })
        });
        if overlap { raised.push(([bank.road, a, b], bridge.layer)); }
    }
    for (group, layer) in raised {
        for i in group {
            net.roads[i].structure = Structure::Bridge;
            net.roads[i].layer = layer;
        }
    }
}
