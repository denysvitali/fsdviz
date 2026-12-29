//! One measured row across the main carriageways and flanking links.
//! Compute every footprint and transition before changing any of the roads.
use super::{apron, pieces, Bank, Fit, Gate};
use crate::graph::{Arm, Network};
use map_core::{geom, toll_photo, Evidence, Inputs, Polygon, Roads, TollTaper, P};

struct LaneDrop {
    exit: usize,
    node: usize,
    lanes: u32,
    width: f64,
}

impl LaneDrop {
    /// A lane reduction tagged at the booth itself otherwise puts a
    /// centre lane on top of an island. Keep the entry layout through
    /// the payment area and return to the exit count at the next
    /// suitable unshared OSM node, never beyond another junction.
    fn plan(net: &Network, gate: Gate, ways: &mut Vec<(usize, f64)>) -> Option<Option<Self>> {
        let (i, at, _) = gate;
        let entry = &net.roads[i];
        if geom::length(&entry.line) - at > 0.6 || ways.len() != 1 { return Some(None); }
        let arms = net.arms.get(&entry.to)?;
        if arms.len() != 2 { return None; }
        let exit = arms.iter().find(|a| a.start && a.road != i)?.road;
        let r = &net.roads[exit];
        if r.lanes + 1 != entry.lanes || r.width_evidence != Evidence::Inferred
            || !r.turns.is_empty() || !r.turns_back.is_empty() { return None; }
        let node = net.nodes[exit].iter().position(|&(id, s)| {
            (38. ..=65.).contains(&s) && !net.arms.contains_key(&id)
        })?;
        ways.push((exit, 0.));
        Some(Some(Self { exit, node, lanes: entry.lanes, width: entry.width }))
    }

    fn taper(&self, s: f64, pitch: f64) -> TollTaper {
        let extra = (f64::from(self.lanes) * pitch - self.width) / 2.;
        TollTaper::new([extra * s / (s - 18.), 0.], Some(extra))
    }

    fn fits(&self, inputs: &Inputs, net: &Network, bank: &Bank, pitch: f64) -> bool {
        let Some(part) = bank.parts.iter().find(|p| p.index == self.exit) else { return false };
        let end = part.stations[self.node];
        if !(36. ..=68.).contains(&end) || geom::length(&part.line) - end < 6. { return false; }
        let line = geom::slice(&part.line, 0., end);
        let pavement = super::tapers::bank(&line, self.width, self.taper(end, pitch));
        let exit = &net.roads[self.exit];
        !super::tapers::obstructed(inputs, &pavement, &exit.line, exit.width)
    }

    fn apply(self, net: &mut Network, out: &mut Roads, pitch: f64) {
        let Self { exit, node, lanes, width } = self;
        let (middle, s) = net.nodes[exit][node];
        let mut nodes = net.nodes[exit].split_off(node);
        net.nodes[exit].push((middle, s));
        for (_, u) in &mut nodes { *u -= s; }
        let next = net.roads.len();
        let road = &mut net.roads[exit];
        let last = geom::length(&road.line);
        let tail = geom::slice(&road.line, s, last);
        let after = map_core::Road { from: middle, line: tail, ..road.clone() };
        for arm in net.arms.get_mut(&road.to).into_iter().flatten().filter(|a| a.road == exit) {
            arm.road = next;
        }
        road.line = geom::slice(&road.line, 0., s);
        road.to = middle;
        road.lanes = lanes;
        road.forward = lanes;
        road.width = width;
        net.nodes.push(nodes);
        net.roads.push(after);
        net.arms.insert(middle, vec![Arm { road: exit, start: false, away: P::ZERO }, Arm { road: next, start: true, away: P::ZERO }]);
        net.refresh_arms(exit);
        net.refresh_arms(next);
        out.toll_tapers.insert(exit, self.taper(s, pitch));
    }
}

pub(super) fn align(inputs: &Inputs, net: &mut Network, out: &mut Roads, gates: &[Gate; 4], roof: &Polygon) -> Option<()> {
    let mut ways = [(P::ZERO, P::ZERO, 0); 4];
    let mut links = 0;
    for (&(i, at, _), way) in gates.iter().zip(&mut ways) {
        let r = &net.roads[i];
        let f = inputs.features.iter().find(|f| f.id == r.id)?;
        if !r.oneway || r.width_evidence != Evidence::Inferred || f.is("toll", "no") { return None; }
        let (p, dir) = geom::at(&r.line, at)?;
        *way = (p, dir, r.lanes);
        links += usize::from(r.class.ends_with("_link"));
    }
    if links != 2 { return None; }
    let rows = toll_photo::shared(inputs.photo.as_ref()?, roof, ways)?;
    let mut fitted = vec![];
    let mut occupied = std::collections::BTreeSet::new();
    for (&gate, row) in gates.iter().zip(rows) {
        let (i, at, id) = gate;
        let r = &net.roads[i];
        let (p, _) = geom::at(&r.line, at)?;
        let mut parts = pieces(net, i, at);
        let drop = LaneDrop::plan(net, gate, &mut parts)?;
        let mut fan = apron::spread(inputs, net, &parts, id, row, apron::Approach::Short)?;
        fan.edges = map_core::TollEdges::Both;
        let across = row.along.perp();
        let extra = f64::from(row.count - r.lanes) / 2.;
        let k = ((p - row.centre).dot(across) / row.pitch + extra).round().clamp(0., 2. * extra);
        let through = p + across * ((row.centre - p).dot(across) + (k - extra) * row.pitch);
        let width = row.pitch * f64::from(r.lanes);
        let bank = Bank::layout(inputs, net, gate, through, row.along, width, Fit::Shared)?;
        if drop.as_ref().is_some_and(|d| !d.fits(inputs, net, &bank, row.pitch)) { return None; }
        if bank.parts.iter().any(|p| !occupied.insert(p.index)) { return None; }
        fitted.push((bank, fan, drop));
    }
    for (bank, fan, drop) in fitted {
        bank.apply(net, out);
        if let Some(change) = drop { change.apply(net, out, fan.pitch); }
        out.toll_fans.push(fan);
    }
    Some(())
}
