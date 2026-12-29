//! Sometimes two OSM centrelines put opposing lanes on top of one
//! another. Use a complete row of islands across a shared canopy, checked
//! against independent lane paint. Preserve the mapped lane counts, widths
//! and junctions. Without this evidence use the original ways unchanged.
use super::{apron, pieces, tapers};
use crate::graph::Network;
use map_core::{geom, Evidence, Geometry, Id, Inputs, Note, Polygon, Roads, Shape, Structure, P};

type Gate = (usize, f64, Id);

struct Bank {
    id: Id,
    centre: P,
    width: f64,
    parts: Vec<Part>,
}

struct Part {
    index: usize,
    line: Vec<P>,
    stations: Vec<f64>,
    widen: bool,
}

/// Fit internal dividers. End islands and the central reservation may
/// be wider than ordinary islands and shouldn't bias the result.
fn centre(peaks: &[f64], pitch: f64) -> Option<f64> {
    let mid = peaks.iter().sum::<f64>() / peaks.len() as f64;
    let index = |i: usize| i as f64 - (peaks.len() - 1) as f64 / 2.;
    // Test regularity against the measured pitch. A few centimetres'
    // difference from a rounded OSM width adds up across a long bank.
    let slope = peaks.iter().enumerate().map(|(i, &p)| index(i) * (p - mid)).sum::<f64>()
        / (0..peaks.len()).map(|i| index(i).powi(2)).sum::<f64>();
    if (slope - pitch).abs() > 0.05 * pitch { return None; }
    peaks.iter().enumerate().all(|(i, &p)| (p - mid - index(i) * slope).abs() <= pitch * 0.23).then_some(mid)
}

fn fit(inputs: &Inputs, net: &Network, gates: &[Gate; 2], roof: &Polygon) -> Option<[Bank; 2]> {
    let photo = inputs.photo.as_ref()?;
    let [(i, s, _), (j, t, _)] = *gates;
    let (a, b) = (&net.roads[i], &net.roads[j]);
    if a.lanes.min(b.lanes) < 4 || !a.oneway || !b.oneway || a.layer != b.layer || a.speed.max(b.speed) > 60 { return None; }
    let (p, dir) = geom::at(&a.line, s)?;
    let (q, other) = geom::at(&b.line, t)?;
    let lanes = a.lanes + b.lanes;
    let tagged = [a, b].into_iter().find(|r| r.width_evidence == Evidence::Mapped)?;
    let pitch = tagged.width / f64::from(tagged.lanes);
    if !(4. ..=6.).contains(&pitch) || dir.dot(other) > -0.98 || (q - p).dot(dir).abs() > 8.
        || (q - p).dot(dir.perp()) >= (a.width + b.width) / 2. { return None; }
    let ring = roof.rings.first()?;
    let edge = ring.iter().zip(ring.iter().cycle().skip(1)).map(|(&a, &b)| b - a)
        .max_by(|a, b| a.length_squared().total_cmp(&b.length_squared()))?.try_normalize()?;
    let across = edge * edge.dot(dir.perp()).signum();
    let along = -across.perp();
    if dir.dot(along) < 0.98 || (q - p).dot(across) <= 0. { return None; }
    let slice = Shape::from(roof.clone()).clip(&[p - across * 120., p + across * 120.], true);
    let [span] = slice.as_slice() else { return None };
    let x = (span[0] - p).dot(across);
    let y = (*span.last()? - p).dot(across);
    let (left, right) = (x.max(y), -x.min(y));
    if left.min(right) <= 0. { return None; }
    let width = f64::from(lanes) * pitch;
    if !(0. ..=2.5 * pitch).contains(&(left + right - width)) { return None; }
    let peaks = apron::noses(photo, p, along, [left, right]);
    if peaks.len() != lanes as usize + 1 { return None; }
    let split = a.lanes as usize;
    let first = centre(&peaks[1..split], pitch)?;
    let second = centre(&peaks[split + 1..peaks.len() - 1], pitch)?;
    let gap = second - first - width / 2.;
    if !(1. ..=5.).contains(&gap) { return None; }
    // Place the reservation halfway between its nearest internal
    // dividers. Keep both banks together and reject a large discrepancy.
    let median = (peaks[split - 1] + peaks[split + 1]) / 2.;
    let shift = median - (first + (f64::from(a.lanes) * pitch + gap) / 2.);
    if shift.abs() > pitch * 0.2 || first + shift - pitch * f64::from(a.lanes) / 2. < -right
        || second + shift + pitch * f64::from(b.lanes) / 2. > left { return None; }
    let prepare = |gate: Gate, at: P, y: f64, sign: f64| {
        let r = &net.roads[gate.0];
        let measured = at + across * (y - (at - p).dot(across));
        let centre = measured + across * shift;
        if centre.distance(at) > 1.6 * pitch || !apron::confirms_lanes(photo, measured, sign * along, pitch, r.lanes) { return None; }
        Bank::new(inputs, net, gate, centre, sign * along, pitch * f64::from(r.lanes))
    };
    Some([prepare(gates[0], p, first, 1.)?, prepare(gates[1], q, second, -1.)?])
}

impl Bank {
    fn new(inputs: &Inputs, net: &Network, (i, at, id): Gate, centre: P, along: P, width: f64) -> Option<Self> {
        let main = &net.roads[i];
        if width < main.width - 0.01 || main.width_evidence == Evidence::Mapped && (width - main.width).abs() > 0.01 { return None; }
        let mut indices: Vec<_> = pieces(net, i, at).into_iter().map(|(j, _)| j).collect();
        let n = indices.len();
        let station = |p: P| (p - centre).dot(along);
        // Carry the transition through one adjacent lane reduction if
        // necessary. Stop before a fork or a different traffic direction.
        let mut reach = [0_f64; 2];
        for (end, sign) in reach.iter_mut().zip([-1., 1.]) {
            let far = |j: usize| {
                let r = &net.roads[j];
                if sign < 0. { (-station(r.line[0]), r.from) } else { (station(*r.line.last().unwrap()), r.to) }
            };
            let (mut d, node) = indices[..n].iter().map(|&j| far(j)).max_by(|a, b| a.0.total_cmp(&b.0))?;
            if d < 80. {
                let arms = net.arms.get(&node)?;
                if arms.len() != 2 { return None; }
                let next = arms.iter().find(|a| !indices.contains(&a.road) && a.start == (sign > 0.))?;
                let r = &net.roads[next.road];
                if r.structure != Structure::Ground || r.roundabout || r.unpaved || !r.oneway || r.class != main.class || r.layer != main.layer || r.lanes > main.lanes { return None; }
                indices.push(next.road);
                d = far(next.road).0;
            }
            if !(80. ..=160.).contains(&d) { return None; }
            *end = d;
        }
        let shift = |p: P| {
            let d = station(p);
            let limit = reach[usize::from(d > 0.)];
            if d.abs() >= limit { return p; }
            let straight = (limit - 52.).min(52.);
            let t = ((d.abs() - straight) / (limit - straight)).max(0.);
            (centre + along * d).lerp(p, t * t * (3. - 2. * t))
        };
        let mut parts = vec![];
        for (k, index) in indices.into_iter().enumerate() {
            let road = &net.roads[index];
            let f = inputs.features.iter().find(|f| f.id == road.id)?;
            if f.is("lane_markings", "no") || road.left.sidewalk + road.right.sidewalk + road.left.cycle + road.right.cycle > 0. { return None; }
            let mut line = vec![shift(road.line[0])];
            for w in road.line.windows(2) {
                let steps = (w[0].distance(w[1]) / 4.).ceil().max(1.) as usize;
                for j in 1..=steps {
                    let p = w[0].lerp(w[1], j as f64 / steps as f64);
                    let q = shift(p);
                    if q.distance(p) > 13. || (q - *line.last()?).normalize_or_zero().dot(along) < 0.9 { return None; }
                    line.push(q);
                }
            }
            let widen = k < n && road.width_evidence == Evidence::Inferred;
            let pavement = geom::stroke(&line, if widen { width } else { road.width }, geom::Cap::Butt);
            if pavement.0.iter().any(|a| tapers::obstructed(inputs, a, &road.line, road.width)) { return None; }
            let stations = net.nodes[index].iter().map(|&(_, s)| {
                Some(geom::project(&line, shift(geom::at(&road.line, s)?.0)).0)
            }).collect::<Option<_>>()?;
            parts.push(Part { index, line, stations, widen });
        }
        Some(Self { id, centre, width, parts })
    }

    fn apply(self, net: &mut Network, out: &mut Roads) {
        for part in self.parts {
            let road = &mut net.roads[part.index];
            for ((_, old), s) in net.nodes[part.index].iter_mut().zip(part.stations) { *old = s; }
            road.line = part.line;
            if part.widen {
                road.width = self.width;
                road.width_evidence = Evidence::Detected;
            }
            net.refresh_arms(part.index);
        }
        out.toll_centres.insert(self.id, self.centre);
        out.notes.push(Note { stage: "toll-photo", at: self.centre, text: format!("aligned {:.1} m bank with measured islands", self.width) });
    }
}

pub(super) fn align(inputs: &Inputs, net: &mut Network, out: &mut Roads, gates: &[Gate]) {
    if gates.len() < 2 { return; }
    for f in inputs.features.iter().filter(|f| f.is("building", "roof")) {
        let Geometry::Area(roof) = &f.geometry else { continue };
        let under: Vec<_> = gates.iter().copied().filter(|&(i, s, _)| {
            geom::at(&net.roads[i].line, s).is_some_and(|(p, _)| roof.contains(p))
        }).collect();
        let Ok(pair) = <[Gate; 2]>::try_from(under) else { continue };
        if pair.iter().any(|g| out.toll_centres.contains_key(&g.2)) { continue; }
        if let Some(banks) = fit(inputs, net, &pair, roof) {
            for bank in banks { bank.apply(net, out); }
        }
    }
}
